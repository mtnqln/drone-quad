"""Tests for the Linux-side UNO Q Python sender (no hardware, no serial ports)."""

from __future__ import annotations

import io
import math
import os
import struct
import subprocess
import sys
import unittest
from pathlib import Path

EXAMPLES_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(EXAMPLES_DIR))

import uno_q_sender as uqs  # noqa: E402


class UnoQSenderTests(unittest.TestCase):
    def test_raw_frames_match_readme_examples(self) -> None:
        readme = (EXAMPLES_DIR.parent / "README.md").read_text(encoding="utf-8")
        f1 = uqs.build_frame(
            1, 1, struct.pack("<4f", 0.125, -0.125, 1.0, 0.5), ttl_ms=100
        )
        f2 = uqs.build_frame(2, 2, b"", ttl_ms=100)
        f3 = uqs.build_frame(3, 3, b"", ttl_ms=100)
        for frame in (f1, f2, f3):
            self.assertIn(frame.hex(), readme)
            parsed = uqs.parse_frame(frame)
            self.assertEqual(parsed.version, 0x10)

    def test_cobs_roundtrip_and_errors(self) -> None:
        for length in range(1, uqs.MAX_RAW + 1):
            payload = bytes((i * 37) % 256 for i in range(length))
            wire = uqs.cobs_encode(payload)
            self.assertEqual(len(wire), length + 2)
            self.assertEqual(wire[-1], 0)
            self.assertNotIn(0, wire[:-1])
            self.assertEqual(uqs.cobs_decode(wire[:-1]), payload)

        with self.assertRaises(ValueError):
            uqs.cobs_encode(b"")
        with self.assertRaises(ValueError):
            uqs.cobs_encode(b"\x01" * (uqs.MAX_RAW + 1))
        for bad in (b"", b"\x00\x01", b"\x05\x01\x02", b"\x02\x00", b"\x01"):
            with self.assertRaises(ValueError):
                uqs.cobs_decode(bad)

    def test_sender_rejects_invalid_commands(self) -> None:
        sender = uqs.Sender()
        for bad_throttle in (-0.01, 1.01, math.nan, math.inf, -math.inf):
            with self.assertRaises(ValueError):
                sender.assist_wire(0.0, 0.0, 0.0, bad_throttle)
        with self.assertRaises(ValueError):
            sender.assist_wire(math.nan, 0.0, 0.0, 0.5)
        with self.assertRaises(ValueError):
            sender.assist_wire(0.0, 0.0, 0.0, 0.5, ttl_ms=0)
        with self.assertRaises(ValueError):
            sender.assist_wire(0.0, 0.0, 0.0, 0.5, ttl_ms=201)

    def test_stream_decoder_resyncs_after_noise_and_overflow(self) -> None:
        sender = uqs.Sender(start_sequence=10)
        dec = uqs.StreamDecoder()
        # Overflowing non-zero run, delimiter, garbage COBS, then valid frame with leading 0x00.
        stream = (
            b"\x55" * 100
            + b"\x00"
            + b"\x05\x01\x02\x00"
            + sender.capabilities_wire(leading_delimiter=True)
            + sender.assist_wire(0.1, -0.2, 0.3, 0.4)
        )
        frames = dec.feed(stream)
        self.assertEqual(dec.overflows, 1)
        self.assertEqual(dec.bad_frames, 1)
        self.assertEqual([f.kind for f in frames], [uqs.TYPE_CAPABILITIES, uqs.TYPE_ASSIST])
        self.assertEqual([f.sequence for f in frames], [10, 11])

    def test_sender_stream_writing_never_opens_serial_port(self) -> None:
        buf = io.BytesIO()
        sender = uqs.Sender(start_sequence=1)
        n1 = sender.write_capabilities(buf, leading_delimiter=True)
        n2 = sender.write_assist(buf, 0.125, -0.125, 1.0, 0.5)
        n3 = sender.write_remove(buf)
        self.assertEqual(len(buf.getvalue()), n1 + n2 + n3)
        frames = uqs.StreamDecoder().feed(buf.getvalue())
        self.assertEqual([f.kind for f in frames], [3, 1, 2])
        self.assertEqual([f.sequence for f in frames], [1, 2, 3])

    def test_cross_language_rust_serial_loopback(self) -> None:
        """Pipes Python-encoded COBS frames into the Rust SerialLink example and decodes its replies."""
        software_dir = EXAMPLES_DIR.parent.parent
        bin_path = software_dir / "target" / "debug" / "examples" / "serial_loopback"
        if not bin_path.exists():
            self.skipTest(f"build Rust example first: {bin_path}")

        sender = uqs.Sender(start_sequence=1)
        # Prepend noise + leading delimiter to prove cross-language resync.
        tx = (
            b"\xff\xaa\x55\x10\x01"
            + sender.capabilities_wire(leading_delimiter=True)
            + sender.assist_wire(0.125, -0.125, 1.0, 0.5)
            + sender.remove_wire()
        )
        proc = subprocess.run(
            [str(bin_path)],
            input=tx,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=True,
            timeout=10,
        )
        dec = uqs.StreamDecoder()
        replies = dec.feed(proc.stdout)
        self.assertEqual(dec.bad_frames, 0)
        self.assertEqual(dec.overflows, 0)
        self.assertEqual(
            [f.kind for f in replies],
            [uqs.TYPE_CAPABILITIES_REPLY, uqs.TYPE_STATE],
        )
        self.assertEqual(replies[0].sequence, 1)
        self.assertEqual(replies[0].payload, bytes([0x10, 1, 2, 3]))
        state = uqs.decode_state(replies[1])
        self.assertEqual(state.mode, 0)  # Idle
        self.assertEqual(state.source, 0)  # None
        self.assertEqual(state.last_accepted_type, uqs.TYPE_REMOVE)
        self.assertEqual(state.last_error, 0)
        self.assertEqual(state.sequence, 3)


if __name__ == "__main__":
    unittest.main()
