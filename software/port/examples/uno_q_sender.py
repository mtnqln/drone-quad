#!/usr/bin/env python3
"""Simulated Linux-side sender/receiver for software/port over a COBS byte stream.

Designed for the Linux (MPU) side of an Arduino UNO Q (or any Linux host).
Pure Python standard library; never opens a hardware serial port.
The port protocol can never arm the drone or command motors directly.
"""

from __future__ import annotations

import argparse
import binascii
import math
import struct
import sys
from dataclasses import dataclass
from typing import BinaryIO

VERSION = 0x10
MAX_PAYLOAD = 32
MAX_RAW = 13 + MAX_PAYLOAD  # 45 bytes
MAX_ENCODED = MAX_RAW + 1   # 46 bytes
DELIMITER = 0x00

TYPE_ASSIST = 1
TYPE_REMOVE = 2
TYPE_CAPABILITIES = 3
TYPE_STATE = 128
TYPE_CAPABILITIES_REPLY = 131

MODES = {0: "idle", 1: "pilot", 2: "descent", 3: "cut", 4: "stop"}
SOURCES = {0: "none", 1: "radio", 2: "ai", 3: "descent"}


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)."""
    return binascii.crc_hqx(data, 0xFFFF)


def build_frame(
    kind: int,
    sequence: int,
    payload: bytes = b"",
    ttl_ms: int = 100,
    version: int = VERSION,
) -> bytes:
    """Builds a raw software/port frame (13..=45 bytes)."""
    if not (0 <= kind <= 0xFF):
        raise ValueError(f"frame kind out of range: {kind}")
    if not (0 <= sequence <= 0xFFFF_FFFF):
        raise ValueError(f"sequence out of u32 range: {sequence}")
    if not (1 <= ttl_ms <= 200):
        raise ValueError(f"ttl_ms must be in 1..=200, got {ttl_ms}")
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload length {len(payload)} exceeds {MAX_PAYLOAD}")
    body = struct.pack("<BBIHB", version, kind, sequence, ttl_ms, len(payload)) + payload
    crc = crc16_ccitt_false(body)
    return b"\xaa\x55" + body + struct.pack("<H", crc)


def cobs_encode(data: bytes, leading_delimiter: bool = False) -> bytes:
    """COBS-encodes 1..=MAX_RAW bytes and appends a 0x00 delimiter."""
    if not (1 <= len(data) <= MAX_RAW):
        raise ValueError(f"COBS input length must be 1..={MAX_RAW}, got {len(data)}")
    out = bytearray()
    if leading_delimiter:
        out.append(DELIMITER)
    code_idx = len(out)
    out.append(0)
    code = 1
    for b in data:
        if b == DELIMITER:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
    out[code_idx] = code
    out.append(DELIMITER)
    return bytes(out)


def cobs_decode(encoded: bytes) -> bytes:
    """Decodes a single COBS frame (without trailing 0x00 delimiter)."""
    if not encoded or len(encoded) > MAX_ENCODED:
        raise ValueError("invalid COBS length")
    out = bytearray()
    idx = 0
    while idx < len(encoded):
        code = encoded[idx]
        if code == 0:
            raise ValueError("unexpected zero code byte")
        idx += 1
        count = code - 1
        if idx + count > len(encoded):
            raise ValueError("COBS code points past end of frame")
        chunk = encoded[idx : idx + count]
        if DELIMITER in chunk:
            raise ValueError("embedded delimiter inside COBS chunk")
        out.extend(chunk)
        idx += count
        if code < 0xFF and idx < len(encoded):
            out.append(DELIMITER)
    if not out:
        raise ValueError("empty decoded COBS payload")
    return bytes(out)


@dataclass(frozen=True)
class ParsedFrame:
    version: int
    kind: int
    sequence: int
    ttl_ms: int
    payload: bytes


@dataclass(frozen=True)
class DroneState:
    sequence: int
    mode: int
    source: int
    last_accepted_type: int
    last_error: int
    angles_rad: tuple[float, float, float]
    gyro_rad_s: tuple[float, float, float]


def parse_frame(raw: bytes) -> ParsedFrame:
    """Validates sync, version major, length, and CRC-16 of a raw software/port frame."""
    if len(raw) < 13 or len(raw) > MAX_RAW:
        raise ValueError(f"invalid raw frame length: {len(raw)}")
    if raw[0] != 0xAA or raw[1] != 0x55:
        raise ValueError("missing AA 55 sync")
    version, kind, seq, ttl_ms, length = struct.unpack("<BBIHB", raw[2:11])
    if (version >> 4) != (VERSION >> 4):
        raise ValueError(f"unsupported major version: 0x{version:02x}")
    if length > MAX_PAYLOAD or len(raw) != 13 + length:
        raise ValueError(f"payload length mismatch: header={length}, total={len(raw)}")
    expected_crc = crc16_ccitt_false(raw[2 : 11 + length])
    (got_crc,) = struct.unpack("<H", raw[11 + length : 13 + length])
    if got_crc != expected_crc:
        raise ValueError(f"CRC mismatch: got 0x{got_crc:04x}, expected 0x{expected_crc:04x}")
    return ParsedFrame(version, kind, seq, ttl_ms, raw[11 : 11 + length])


def decode_state(frame: ParsedFrame) -> DroneState:
    """Decodes a type 128 drone state frame."""
    if frame.kind != TYPE_STATE or len(frame.payload) != 28:
        raise ValueError("not a valid type 128 state frame")
    mode, source, last_type, last_err = struct.unpack("<4B", frame.payload[:4])
    floats = struct.unpack("<6f", frame.payload[4:28])
    return DroneState(
        sequence=frame.sequence,
        mode=mode,
        source=source,
        last_accepted_type=last_type,
        last_error=last_err,
        angles_rad=(floats[0], floats[1], floats[2]),
        gyro_rad_s=(floats[3], floats[4], floats[5]),
    )


class StreamDecoder:
    """Incremental COBS + software/port frame decoder with resync on loss/noise."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._discard_until_delim = False
        self.bad_frames = 0
        self.overflows = 0

    def feed(self, data: bytes) -> list[ParsedFrame]:
        frames: list[ParsedFrame] = []
        for b in data:
            if b == DELIMITER:
                if self._discard_until_delim:
                    self._discard_until_delim = False
                    self._buf.clear()
                    continue
                if not self._buf:
                    continue
                try:
                    raw = cobs_decode(bytes(self._buf))
                    frames.append(parse_frame(raw))
                except ValueError:
                    self.bad_frames += 1
                self._buf.clear()
                continue
            if self._discard_until_delim:
                continue
            if len(self._buf) < MAX_ENCODED:
                self._buf.append(b)
            else:
                self._buf.clear()
                self._discard_until_delim = True
                self.overflows += 1
        return frames


class Sender:
    """Stateful Linux-side command sender writing COBS-framed bytes to a binary stream.

    Only emits valid software/port requests (assist, remove, capabilities).
    Cannot arm the drone or command motors directly.
    """

    def __init__(self, start_sequence: int = 1) -> None:
        self.sequence = start_sequence & 0xFFFF_FFFF

    def _next_seq(self) -> int:
        seq = self.sequence
        self.sequence = (self.sequence + 1) & 0xFFFF_FFFF
        return seq

    def assist_wire(
        self,
        roll_rad: float,
        pitch_rad: float,
        yaw_rad_s: float,
        throttle: float,
        ttl_ms: int = 100,
        leading_delimiter: bool = False,
    ) -> bytes:
        values = (roll_rad, pitch_rad, yaw_rad_s, throttle)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("assist values must be finite floats")
        if not (0.0 <= throttle <= 1.0):
            raise ValueError(f"throttle must be in 0.0..=1.0, got {throttle}")
        payload = struct.pack("<4f", *values)
        raw = build_frame(TYPE_ASSIST, self._next_seq(), payload, ttl_ms=ttl_ms)
        return cobs_encode(raw, leading_delimiter=leading_delimiter)

    def remove_wire(self, ttl_ms: int = 100, leading_delimiter: bool = False) -> bytes:
        raw = build_frame(TYPE_REMOVE, self._next_seq(), b"", ttl_ms=ttl_ms)
        return cobs_encode(raw, leading_delimiter=leading_delimiter)

    def capabilities_wire(self, ttl_ms: int = 100, leading_delimiter: bool = False) -> bytes:
        raw = build_frame(TYPE_CAPABILITIES, self._next_seq(), b"", ttl_ms=ttl_ms)
        return cobs_encode(raw, leading_delimiter=leading_delimiter)

    def write_assist(
        self,
        stream: BinaryIO,
        roll_rad: float,
        pitch_rad: float,
        yaw_rad_s: float,
        throttle: float,
        ttl_ms: int = 100,
        leading_delimiter: bool = False,
    ) -> int:
        wire = self.assist_wire(
            roll_rad, pitch_rad, yaw_rad_s, throttle, ttl_ms, leading_delimiter
        )
        return stream.write(wire)

    def write_remove(
        self, stream: BinaryIO, ttl_ms: int = 100, leading_delimiter: bool = False
    ) -> int:
        return stream.write(self.remove_wire(ttl_ms, leading_delimiter))

    def write_capabilities(
        self, stream: BinaryIO, ttl_ms: int = 100, leading_delimiter: bool = False
    ) -> int:
        return stream.write(self.capabilities_wire(ttl_ms, leading_delimiter))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Emit COBS-framed software/port messages to stdout for simulated testing. "
            "Never opens a serial port."
        )
    )
    parser.add_argument(
        "--demo-stream",
        action="store_true",
        help="Write a 3-frame demo sequence (capabilities, assist, remove) to stdout.",
    )
    args = parser.parse_args(argv)
    if not args.demo_stream:
        parser.print_help(sys.stderr)
        return 2

    sender = Sender(start_sequence=1)
    out = sys.stdout.buffer
    sender.write_capabilities(out, leading_delimiter=True)
    sender.write_assist(out, 0.125, -0.125, 1.0, 0.5)
    sender.write_remove(out)
    out.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
