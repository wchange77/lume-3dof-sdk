# SPDX-License-Identifier: MIT
"""No USB access, including on Linux. Simulate both lost ACK and restore failure."""
from pathlib import Path
import io
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "firmware"))
import aoc_aca5251_hid as hid


class Fake:
    def __init__(self, original=1, fail_restore=False):
        self.current = original
        self.writes = []
        self.fail_restore = fail_restore

    def get_type(self):
        return self.current

    def set_type(self, value):
        self.writes.append(value)
        self.current = value
        if value == 20:
            raise RuntimeError("lost ack")
        if self.fail_restore:
            raise RuntimeError("restore failed")
        return value

    def read_data_frame(self):
        raise OSError("read failed")


class TestHelper(unittest.TestCase):
    def test_product_guard(self):
        self.assertTrue(hid.raw_product_allowed("AOC Glasses"))
        self.assertTrue(hid.raw_product_allowed("LUMIGlasses"))
        for name in ("PGlass2P","LUMIGlasses PGlass","unknown","AOC","AOC Glasses clone",""):
            self.assertFalse(hid.raw_product_allowed(name))

    def test_offline(self):
        src = Path(__file__).resolve().parents[1] / "firmware/evidence/agm-uncal-report7-5s.log"
        with patch.object(hid, "Device", side_effect=AssertionError("touched a device")), \
             patch.object(sys, "argv", ["helper", "decode", str(src)]), \
             patch("sys.stdout", io.StringIO()) as output:
            self.assertEqual(hid.main(), 0)
            self.assertIn("2501 rejected: 0", output.getvalue())

    def test_discontinuities(self):
        log = Path(__file__).resolve().parents[1] / "firmware/evidence/agm-uncal-report7-5s.log"
        a, b = [line.split()[1] for line in log.read_text().splitlines()[:2]]
        for stamp, packet in ((2, a), (50_000_002, b)):
            with patch("builtins.open", return_value=io.StringIO(f"1 {a}\n{stamp} {packet}\n")), \
                 patch("sys.stdout", io.StringIO()) as output:
                self.assertEqual(hid.decode_file("fixture"), 2)
                self.assertIn("2 rejected: 0 discontinuities: 1", output.getvalue())

    def test_capture_interruption(self):
        log = Path(__file__).resolve().parents[1] / "firmware/evidence/agm-uncal-report7-5s.log"
        frame = bytes.fromhex(log.read_text().splitlines()[0].split()[1])
        for next_frame in (None, b"\x02", frame):
            with patch.object(Fake, "read_data_frame", side_effect=[frame, next_frame]):
                out = io.StringIO()
                with self.assertRaises(RuntimeError):
                    hid.capture(Fake(original=20), 1, out)
                self.assertEqual(len(out.getvalue().splitlines()), 1)

    def test_lost_ack(self):
        d = Fake()
        with self.assertRaisesRegex(RuntimeError, "lost ack"):
            hid.capture(d, 1, io.StringIO())
        self.assertEqual(d.writes, [20, 1])

    def test_restore_failure(self):
        d = Fake(fail_restore=True)
        with self.assertRaisesRegex(RuntimeError, "restore failed"):
            hid.capture(d, 1, io.StringIO())

    def test_original_raw(self):
        d = Fake(original=20)
        with self.assertRaises(OSError):
            hid.capture(d, 1, io.StringIO())
        self.assertEqual(d.writes, [])

    def test_unknown_type(self):
        d = Fake(original=6)
        with self.assertRaises(RuntimeError):
            hid.capture(d, 1, io.StringIO())
        self.assertEqual(d.writes, [])

    def test_strict_reply(self):
        b = bytearray([5, 170, 15, 3, 249, 12, 1] + [0]*17)
        b[23] = sum(b[:23]) & 255
        self.assertIsNotNone(hid.reply_payload(b, 249, 12, b"\1"))
        self.assertIsNone(hid.reply_payload(b, 249, 12, b"\0"))
        self.assertIsNone(hid.reply_payload(b, 249, 13, b"\1"))
        for i in range(24):
            damaged = b.copy()
            damaged[i] ^= 1
            self.assertIsNone(hid.reply_payload(damaged, 249, 12, b"\1"))


if __name__ == "__main__":
    unittest.main()
