"""Flight log reader, on the same known bytes as the Rust tests."""
import contextlib
import csv
import io
import math
from pathlib import Path
import random
import struct
import tempfile
import unittest
import zlib

from software.ia import read_log

HEX = Path(__file__).parents[1] / "log/tests/known.hex"
KNOWN = bytes.fromhex("".join(line.split("#")[0] for line in HEX.read_text().splitlines()))


def block(number, flight=7, date=None, dropped=0):
    """Known block with other numbers and a new CRC."""
    b = bytearray(KNOWN)
    struct.pack_into("<HI", b, 6, flight, number)
    if date is not None:
        struct.pack_into("<I", b, 16, date % 2**32)
        struct.pack_into("<I", b, 56, (date + 125) % 2**32)
    struct.pack_into("<H", b, 94, dropped)
    struct.pack_into("<I", b, 12, zlib.crc32(b[:12], zlib.crc32(b[16:])))
    return bytes(b)


def run(data):
    """Exit code, CSV rows and summary of the real command."""
    with tempfile.TemporaryDirectory() as folder:
        log, out = Path(folder, "log.bin"), Path(folder, "out.csv")
        log.write_bytes(data)
        text = io.StringIO()
        with contextlib.redirect_stdout(text):
            code = read_log.main([str(log), str(out)])
        with out.open(newline="") as f:
            return code, list(csv.DictReader(f)), text.getvalue()


class ReadLog(unittest.TestCase):
    def test_known_bytes(self):
        code, (plain, extreme), text = run(KNOWN)
        self.assertEqual(code, 0)
        self.assertEqual(
            list(plain.values()),
            "7 0 1000000 1 -1 0.5 0 0 9.8 0.1 -0.1 3 0.25 -0.25 1 0.5 0.2 0.4 0.6 1 1 2048 0.25 0".split(),
        )
        self.assertEqual(
            list(extreme.values()),
            "7 0 1000125 nan inf -inf 163.83 -163.83 0 0 0 0 nan nan nan nan 1.016 0 nan 0 4 65535 nan 0".split(),
        )
        self.assertIn("flight 7: 2 records in 1 blocks", text)
        self.assertIn("modes: pilot, stop", text)
        self.assertIn("peak load: 0.25, raw battery: 2048 to 2048", text)
        self.assertIn("without a good block: 0", text)

    def test_every_flipped_bit(self):
        for bit in range(256 * 8):
            bad = bytearray(KNOWN)
            bad[bit // 8] ^= 1 << bit % 8
            blocks, skipped = read_log.read(bytes(bad) + block(1))
            self.assertEqual([b[1] for b in blocks], [1], bit)
            self.assertEqual(skipped, [(0, 256)], bit)

    def test_cut_file(self):
        data = block(0) + block(1)
        for end in range(256, 512):
            blocks, skipped = read_log.read(data[:end])
            self.assertEqual(len(blocks), 1)
            self.assertEqual(skipped, [(256, end - 256)] if end > 256 else [])
        self.assertEqual(read_log.read(data[100:])[1], [(0, 156)])

    def test_order_gaps_drops_and_two_flights(self):
        data = block(0) + block(4) + block(2, dropped=9) + block(0, flight=8) + b"\xff" * 1000
        code, rows, text = run(data)
        self.assertEqual((code, len(rows)), (0, 8))
        self.assertIn("missing blocks before the last one: 2, out of order: 1, dropped records: 9", text)
        self.assertIn("flight 8: 2 records in 1 blocks", text)
        self.assertIn("without a good block: 1000 in 1 places", text)

    def test_clock_wrap(self):
        _, rows, text = run(block(0, date=2**32 - 100) + block(1, date=2**32 + 400))
        dates = [int(r["date_us"]) - 2**32 for r in rows]
        self.assertEqual(dates, [-100, 25, 400, 525])
        self.assertIn("0.001 s", text)

    def test_hostile_valid_crc_headers(self):
        """Every header with a correct CRC follows the documented rule."""
        rng = random.Random(0x0334)
        for magic in [b"FLOG", b"FLOH", b"\0\0\0\0"]:
            for version in [0, 1, 2, 3, 255]:
                for count in [0, 1, 2, 6, 7, 38, 255]:
                    block = bytearray(rng.randbytes(256))
                    block[:4] = magic
                    block[4] = version
                    block[5] = count
                    block[12:16] = struct.pack(
                        "<I", zlib.crc32(block[:12], zlib.crc32(block[16:]))
                    )
                    parsed = read_log.parse(bytes(block), 0)
                    expected = (
                        magic == b"FLOG"
                        and version == 1
                        and 1 <= count <= 6
                    )
                    self.assertEqual(parsed is not None, expected,
                                     (magic, version, count))
                    if parsed is not None:
                        self.assertEqual(len(parsed[2]), count)
        for _ in range(2000):
            raw = rng.randbytes(40)
            record = read_log.decode(raw)
            self.assertEqual(record[0], struct.unpack_from("<I", raw)[0])
            self.assertEqual(record[-4], raw[33])
            self.assertEqual(record[-3], struct.unpack_from("<H", raw, 34)[0])
            self.assertEqual(record[-1], struct.unpack_from("<H", raw, 38)[0])

    def test_bad_crc_is_refused(self):
        good = block(0)
        self.assertIsNotNone(read_log.parse(good, 0))
        for index in [0, 6, 12, 13, 14, 15, 16, 50, 255]:
            bad = bytearray(good)
            bad[index] ^= 1
            self.assertIsNone(read_log.parse(bytes(bad), 0), index)
            self.assertEqual(read_log.read(bytes(bad))[0], [], index)
        body_only = bytearray(good)
        struct.pack_into("<I", body_only, 12, zlib.crc32(bytes(body_only[16:])))
        self.assertIsNone(read_log.parse(bytes(body_only), 0))
        header_only = bytearray(good)
        struct.pack_into("<I", header_only, 12, zlib.crc32(bytes(header_only[:12])))
        self.assertIsNone(read_log.parse(bytes(header_only), 0))

    def test_random_bytes(self):
        rng = random.Random(62)
        for _ in range(300):
            noise = rng.randbytes(rng.randrange(1500))
            self.assertEqual(read_log.read(noise)[0], [])
            blocks, _ = read_log.read(noise + KNOWN + b"FLOG" * 20 + block(1))
            self.assertEqual([b[1] for b in blocks], [0, 1])
            record = read_log.decode(rng.randbytes(40))
            self.assertEqual(len(record) + 2, len(read_log.COLUMNS))
            self.assertFalse(math.isnan(record[0]))
        self.assertEqual(run(b"")[0], 1)


if __name__ == "__main__":
    unittest.main()
