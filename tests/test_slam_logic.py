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



def _square_room_points(th_end_deg, w_deg_frame, half=2000.0, notch=True):
    """车在方形房间中心原地转，扫描期间转了 w_deg_frame°，返回 ld19 原始点（左手系角）。"""
    import config
    a = np.arange(0.1, 360, 0.75)    # 避开 x.5° 取整边界
    th = np.radians(th_end_deg - w_deg_frame * (1 - a / 360.0))     # 测该点时的车航向
    world = th + np.radians(config.LIDAR_YAW_OFFSET_DEG - a)
    r = half / np.maximum(np.abs(np.cos(world)), np.abs(np.sin(world)))
    if notch:   # 一面墙上加个凸起，打破方形对称
        wd = np.degrees(world) % 360
        r = np.where((wd > 20) & (wd < 35), r * 0.7, r)
    return [(float(x), int(round(d)), 200) for x, d in zip(a, r)]


class TestDeskew(unittest.TestCase):
    def test_no_motion_equals_plain_bins(self):
        import ld19, config
        pts = _square_room_points(0, 0)
        plain = ld19.points_to_bins(pts, 0, config.LIDAR_YAW_OFFSET_DEG)
        d = slam_main.deskew_bins(pts, 0.0, 0.0)
        self.assertLessEqual(np.max(np.abs(plain.astype(int) - d.astype(int))), 1)

    def test_rotation_removed(self):
        import ld19, config
        static = ld19.points_to_bins(_square_room_points(30, 0), 0, config.LIDAR_YAW_OFFSET_DEG)
        pts = _square_room_points(30, 12)           # 120 °/s 转动中扫的一圈
        skewed = ld19.points_to_bins(pts, 0, config.LIDAR_YAW_OFFSET_DEG)
        fixed = slam_main.deskew_bins(pts, 0.0, 12.0)
        err = lambda b: np.median(np.abs(b.astype(int) - static.astype(int)))
        self.assertGreater(err(skewed), 30)
        self.assertLess(err(fixed), 10)

    def test_translation_sign(self):
        # 车向前 30 mm/帧，正前方 1 m 的墙：圈首（雷达角 0 = 车左）测到的点在圈末应更近
        import config
        a_front = (config.LIDAR_YAW_OFFSET_DEG - 0) % 360       # 车体 0° 对应的雷达角
        pts = [(float(a_front), 1000, 200)]
        b = slam_main.deskew_bins(pts, 30.0, 0.0)
        rem = 1 - a_front / 360.0
        self.assertAlmostEqual(int(b[0]), round(1000 - 30 * rem), delta=1)

    def test_fast_spin_slam_heading(self):
        # 120 °/s 原地转 30 帧再转回：去畸变后 SLAM 航向误差应很小（不去畸变约 20°+）
        s = slam_main.Slam(map_px=250, map_m=10.0, seed=1)
        th = 0.0
        for k in range(60):
            w = 0.0 if k == 0 else (12.0 if k < 30 else -12.0)
            th += w
            pts = _square_room_points(th, w)
            import ld19, config
            bins = ld19.points_to_bins(pts, 0, config.LIDAR_YAW_OFFSET_DEG)
            pose = s.update(bins, None if k == 0 else (0.0, w, 0.1), points=pts)
        self.assertLess(abs(pose[2] - th), 2.0)


if __name__ == "__main__":
    unittest.main()
