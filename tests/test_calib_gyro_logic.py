#!/usr/bin/env python3
"""tests/calib_gyro.py 纯逻辑测试。运行：.venv/bin/python -m unittest tests/test_calib_gyro_logic.py"""
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_gyro as cg  # noqa: E402
import config  # noqa: E402


def room_points(heading_deg, x=0.0, y=0.0, person=False, seed=0):
    """不规则房间（5×3.6 m + 两根柱子）里车在 (x, y)、航向 heading 时的一圈 ld19 原始点（带 ±5 mm 噪声）。"""
    rng = np.random.default_rng(seed)
    a_lh = np.arange(0.2, 360, 0.72)
    world = np.radians(heading_deg + config.LIDAR_YAW_OFFSET_DEG - a_lh)
    c, s = np.cos(world), np.sin(world)
    ts = []
    for val, comp, p in ((2600, c, x), (-2400, c, x), (1900, s, y), (-1700, s, y)):
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (val - p) / comp
        ts.append(np.where(t > 0, t, np.inf))
    for cx, cy, r in ((1200, 700, 250), (-900, -1000, 180)) + (((-600, 300, 200),) if person else ()):
        dx, dy = cx - x, cy - y
        b = dx * c + dy * s
        d2 = dx * dx + dy * dy - b * b
        ts.append(np.where((d2 < r * r) & (b > 0), b - np.sqrt(np.maximum(0, r * r - d2)), np.inf))
    d = np.min(ts, axis=0) + rng.normal(0, 5, len(a_lh))
    return [(float(a), int(round(v)), 200) for a, v in zip(a_lh, d)]


def profile(heading, **kw):
    return cg.scans_to_profile([room_points(heading, seed=k, **kw) for k in range(8)])


class TestResidual(unittest.TestCase):
    def test_zero(self):
        d, tr, rms = cg.residual_angle(profile(0), profile(0))
        self.assertAlmostEqual(d, 0, delta=0.1)
        self.assertLess(tr, 10)

    def test_known_rotation_sign(self):
        for extra in (7.3, -12.6, 25.0, -0.4):
            d, _, _ = cg.residual_angle(profile(30), profile(30 + extra))
            self.assertAlmostEqual(d, extra, delta=0.15, msg=f"extra={extra}")

    def test_with_translation(self):
        a = profile(0)
        b = cg.scans_to_profile([room_points(-4.2, x=60, y=-40, seed=k) for k in range(8)])
        d, tr, _ = cg.residual_angle(a, b)
        self.assertAlmostEqual(d, -4.2, delta=0.15)
        self.assertAlmostEqual(tr, 72, delta=15)

    def test_person_occlusion(self):
        # 转前有人站在旁边，转后人走了：裁剪外点后仍准确
        d, _, _ = cg.residual_angle(profile(0, person=True), profile(3.0))
        self.assertAlmostEqual(d, 3.0, delta=0.2)


class TestTrueRotation(unittest.TestCase):
    def test_turns(self):
        self.assertAlmostEqual(cg.true_rotation(1780.0, 3.0), 1803.0)      # 陀螺少读 23°
        self.assertAlmostEqual(cg.true_rotation(-1810.0, -2.5), -1802.5)
        self.assertAlmostEqual(cg.true_rotation(1795.0, -4.0), 1796.0)

    def test_end_to_end_scale(self):
        true = 5 * 360 + 6.0
        gyro = true / 1.0123
        d, _, _ = cg.residual_angle(profile(10), profile(10 + true))
        self.assertAlmostEqual(cg.true_rotation(gyro, d) / gyro, 1.0123, delta=0.0002)


class TestWriteConfig(unittest.TestCase):
    def test_write(self):
        with tempfile.NamedTemporaryFile("w+", suffix=".py", delete=False) as f:
            f.write("A = 1\nIMU_GYRO_SCALE = 1.0       # old\nB = 2\n")
        cg.write_config_scale(1.01234, f.name)
        txt = open(f.name).read()
        os.unlink(f.name)
        self.assertIn("IMU_GYRO_SCALE = 1.01234", txt)
        self.assertIn("A = 1\n", txt)
        self.assertIn("B = 2\n", txt)


if __name__ == "__main__":
    unittest.main()
