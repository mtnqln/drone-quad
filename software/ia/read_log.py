"""Turn a flight log into CSV and print a short summary. Format: software/log/README.md."""
import csv
import math
from pathlib import Path
import struct
import sys
import zlib

BLOCK = 256
HEADER = struct.Struct("<4sBBHII")
RECORD = struct.Struct("<I12h6BHhH")
SCALES = [900] * 3 + [200] * 3 + [10_000] * 3 + [1000] * 3
SPECIAL = {-32768: math.nan, -32767: -math.inf, 32767: math.inf}
MODES = ["idle", "pilot", "descent", "cut", "stop"]
COLUMNS = (
    "flight block date_us gyro_x gyro_y gyro_z accel_x accel_y accel_z roll pitch yaw "
    "pilot_roll pilot_pitch pilot_yaw_rate pilot_throttle motor_1 motor_2 motor_3 motor_4 "
    "mode battery_raw load dropped"
).split()


def signed(code, scale):
    return SPECIAL[code] if code in SPECIAL else code / scale


def level(code):
    return math.nan if code == 255 else code / 250


def decode(data):
    """One record in the order of COLUMNS, without flight and block."""
    date, *codes, mode, battery, load, dropped = RECORD.unpack(data)
    values = [signed(c, s) for c, s in zip(codes[:12], SCALES)]
    return [date, *values, *map(level, codes[12:]), mode, battery, signed(load, 1000), dropped]


def parse(data, at):
    """(flight, number, records) of the block at this offset, or None."""
    block = data[at:at + BLOCK]
    if len(block) < BLOCK:
        return None
    magic, version, count, flight, number, crc = HEADER.unpack_from(block)
    if magic != b"FLOG" or version != 1 or not 1 <= count <= 6:
        return None
    if zlib.crc32(block[:12], zlib.crc32(block[16:])) != crc:
        return None
    return flight, number, [decode(block[i:i + 40]) for i in range(16, 16 + 40 * count, 40)]


def read(data):
    """Good blocks in file order, and (offset, bytes) of the parts without any."""
    blocks, skipped = [], []
    at = start = 0
    while at < len(data):
        block = parse(data, at)
        if block is None:
            # A cut can shift the blocks that follow.
            at = data.find(b"FLOG", at + 1)
            if at < 0:
                break
            continue
        if at > start:
            skipped.append((start, at - start))
        blocks.append(block)
        at = start = at + BLOCK
    if start < len(data):
        skipped.append((start, len(data) - start))
    return blocks, skipped


def unwrap(blocks):
    """CSV rows. Dates keep growing when the 32-bit clock wraps."""
    last = {}
    for flight, number, records in blocks:
        for date, *values in records:
            before = last.get(flight, date)
            step = (date - before + 2**31) % 2**32 - 2**31
            last[flight] = before + step
            yield [flight, number, last[flight], *values]


def summary(rows, skipped):
    lines = []
    for flight in dict.fromkeys(row[0] for row in rows):
        mine = dict(zip(COLUMNS, zip(*(row for row in rows if row[0] == flight))))
        order = list(dict.fromkeys(mine["block"]))
        dates = mine["date_us"]
        loads = [x for x in mine["load"] if math.isfinite(x)]
        volts = [x for x in mine["battery_raw"] if x != 65535]
        names = [MODES[m] if m < len(MODES) else f"unknown {m}" for m in dict.fromkeys(mine["mode"])]
        lines += [
            f"flight {flight}: {len(dates)} records in {len(order)} blocks, "
            f"{(max(dates) - min(dates)) / 1e6:.3f} s",
            f"  missing blocks before the last one: {max(order) + 1 - len(order)}, "
            f"out of order: {sum(b < a for a, b in zip(order, order[1:]))}, "
            f"dropped records: {max(mine['dropped'])}",
            f"  modes: {', '.join(names)}",
            f"  peak load: {max(loads) if loads else 'none'}, "
            f"raw battery: {f'{min(volts)} to {max(volts)}' if volts else 'none'}",
        ]
    lines.append(f"bytes without a good block: {sum(n for _, n in skipped)} in {len(skipped)} places")
    return "\n".join(lines)


def main(args):
    if len(args) != 2:
        print("usage: read_log.py LOG.bin OUT.csv", file=sys.stderr)
        return 2
    blocks, skipped = read(Path(args[0]).read_bytes())
    rows = list(unwrap(blocks))
    with open(args[1], "w", newline="", encoding="utf-8") as out:
        writer = csv.writer(out)
        writer.writerow(COLUMNS)
        writer.writerows([f"{v:.6g}" if isinstance(v, float) else v for v in r] for r in rows)
    print(summary(rows, skipped))
    return 0 if blocks else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
