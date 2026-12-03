#!/usr/bin/env python3
"""LD19 纯逻辑单元测试（不需要硬件）。运行：.venv/bin/python -m unittest tests/test_ld19_parse.py"""
import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import ld19  # noqa: E402


def make_packet(start_cdeg, end_cdeg, dists, intens=None, speed=3600, ts=1234):
    intens = intens or [200] * 12
    body = struct.pack("<BBHH", 0x54, 0x2C, speed, start_cdeg)
    for d, i in zip(dists, intens):
        body += struct.pack("<HB", d, i)
    body += struct.pack("<HH", end_cdeg % 36000, ts)
    return body + bytes([ld19.crc8(body)])


class TestCRC(unittest.TestCase):
    def test_table_matches_manual(self):
        # LD19 手册 CrcTable 的开头
        self.assertEqual(list(ld19.CRC_TABLE[:8]), [0x00, 0x4D, 0x9A, 0xD7, 0x79, 0x34, 0xE3, 0xAE])

    def test_real_packet(self):
        # 本机 LD19 实际抓到的一个包的头部字段与 CRC 校验在 L1 中已验证；此处验证自洽
        p = make_packet(1000, 1880, [500] * 12)
        self.assertIsNotNone(ld19.parse_packet(p))
        bad = bytearray(p); bad[10] ^= 0xFF
        self.assertIsNone(ld19.parse_packet(bytes(bad)))


class TestParse(unittest.TestCase):
    def test_fields_and_interp(self):
        p = make_packet(1000, 2100, list(range(100, 1300, 100)))
        speed, ts, pts = ld19.parse_packet(p)
        self.assertEqual((speed, ts), (3600, 1234))
        self.assertAlmostEqual(pts[0][0], 10.0)
        self.assertAlmostEqual(pts[11][0], 21.0)
        self.assertAlmostEqual(pts[1][0], 11.0)
        self.assertEqual(pts[3][1], 400)

    def test_wraparound(self):
        p = make_packet(35500, 500, [800] * 12)   # 355° → 5°
        _, _, pts = ld19.parse_packet(p)
        angs = [a for a, _, _ in pts]
        self.assertAlmostEqual(angs[0], 355.0)
        self.assertAlmostEqual(angs[-1], 5.0)
        self.assertTrue(all(0 <= a < 360 for a in angs))


class TestStream(unittest.TestCase):
    def test_garbage_and_split(self):
        p1 = make_packet(0, 800, [500] * 12)
        p2 = make_packet(800, 1600, [600] * 12)
        data = b"\x54\x2c\x00garbage" + p1 + b"\x54" + p2
        s = ld19.PacketStream()
        out = []
        for k in range(0, len(data), 7):          # 任意切碎
            out += s.feed(data[k:k + 7])
        self.assertEqual(len(out), 2)
        self.assertEqual(out[1][2][0][1], 600)
        self.assertLess(len(s.buf), ld19.PACKET_LEN)


class TestScan(unittest.TestCase):
    def test_bins_handedness(self):
        # 左手系 90°（右侧）→ 右手系 270°；左手系 270°（左侧）→ 右手系 90°
        bins = ld19.points_to_bins([(90.0, 1000, 200), (270.0, 2000, 200), (0.2, 300, 200)])
        self.assertEqual(bins[270], 1000)
        self.assertEqual(bins[90], 2000)
        self.assertEqual(bins[0], 300)
        self.assertEqual((bins > 0).sum(), 3)

    def test_bins_yaw_offset(self):
        # 雷达 0° 指向车左侧（offset=+90）：雷达正前方的点落在车体 90°；
        # 雷达左手系 270°（雷达左侧）→ 车体 180°（后方）
        bins = ld19.points_to_bins([(0.0, 500, 200), (270.0, 800, 200), (90.0, 900, 200)],
                                   yaw_offset_deg=90)
        self.assertEqual(bins[90], 500)
        self.assertEqual(bins[180], 800)
        self.assertEqual(bins[0], 900)

    def test_xy(self):
        # offset 90：雷达 0° → 车左（+y）；雷达左手系 90°（雷达右侧）→ 车前（+x）
        xy = ld19.points_to_xy([(0.0, 1000, 200), (90.0, 2000, 200), (45.0, 5, 200)], yaw_offset_deg=90)
        self.assertEqual(xy.shape, (2, 2))
        self.assertEqual(tuple(xy[0]), (0, 1000))
        self.assertEqual(tuple(xy[1]), (2000, 0))

    def test_bins_filter_and_min(self):
        bins = ld19.points_to_bins([(10.0, 5, 200), (20.0, 900, 200), (20.2, 700, 200), (30.0, 800, 3)],
                                   min_intensity=10)
        self.assertEqual(bins[350], 0)       # 太近
        self.assertEqual(bins[340], 700)     # 同格取最近
        self.assertEqual(bins[330], 0)       # 强度太低

    def test_builder_emits_on_wrap(self):
        b = ld19.ScanBuilder()
        scans = []
        for rev in range(3):
            for k in range(40):
                s, e = k * 900, k * 900 + 880
                _, _, pts = ld19.parse_packet(make_packet(s, e, [1000] * 12))
                r = b.add(3600, 0, pts)
                if r:
                    scans.append(r)
        self.assertEqual(len(scans), 2)
        self.assertEqual(scans[0]["n_points"], 480)
        self.assertTrue((scans[0]["bins"] == 1000).sum() >= 355)


if __name__ == "__main__":
    unittest.main()
