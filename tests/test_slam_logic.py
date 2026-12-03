#!/usr/bin/env python3
"""SLAM 封装的纯逻辑测试。运行：.venv/bin/python -m unittest tests/test_slam_logic.py"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import slam_main  # noqa: E402


class TestBreezyScan(unittest.TestCase):
    def test_index_map(self):
        idx = slam_main.BREEZY_IDX
        self.assertEqual(len(idx), 360)
        self.assertEqual(idx[0], 180)            # −180° = 正后方
        self.assertEqual(idx[180], 0)            # 正前方
        self.assertEqual(idx[270], 90)           # 左
        self.assertEqual(idx[359], 180)          # +180° = 正后方
        self.assertEqual(set(range(360)) - set(idx.tolist()), {179})   # 只丢正后方一格

    def test_front_left(self):
        bins = np.zeros(360, dtype=np.int32)
        bins[0] = 1000        # 前
        bins[90] = 2000       # 左
        b = slam_main.bins_to_breezy(bins)
        self.assertEqual(b[180], 1000)
        self.assertEqual(b[270], 2000)

    def test_invalid_becomes_skip(self):
        b = slam_main.bins_to_breezy(np.zeros(360, dtype=np.int32))
        self.assertTrue(all(v == slam_main.INVALID_MM for v in b))

    def test_static_scan_pose_stable(self):
        # 正方形房间（4 m × 4 m），车在中心静止：多帧后位姿应几乎不动
        ang = np.radians(np.arange(360))
        r = 2000 / np.maximum(np.abs(np.cos(ang)), np.abs(np.sin(ang)))
        bins = np.rint(r).astype(np.int32)
        s = slam_main.Slam(map_px=200, map_m=8.0, seed=1)
        p0 = s.update(bins)
        for _ in range(20):
            p = s.update(bins)
        self.assertLess(abs(p[0] - p0[0]) + abs(p[1] - p0[1]), 60)
        self.assertLess(abs(p[2] - p0[2]), 3)


if __name__ == "__main__":
    unittest.main()
