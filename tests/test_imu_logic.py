#!/usr/bin/env python3
"""IMU 纯逻辑单元测试（不需要硬件）。运行：.venv/bin/python -m unittest tests/test_imu_logic.py"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import imu  # noqa: E402


class TestIMULogic(unittest.TestCase):
    def test_s16(self):
        self.assertEqual(imu._s16(0x00, 0x83), 131)
        self.assertEqual(imu._s16(0xFF, 0xFF), -1)
        self.assertEqual(imu._s16(0x80, 0x00), -32768)

    def test_bias(self):
        m, s = imu.calibrate_bias([-30, -40, -35, -35])
        self.assertAlmostEqual(m, -35)
        self.assertGreater(s, 0)

    def test_integrate_constant_rate(self):
        # 零偏 -35，真实角速度 +10 °/s，200 Hz × 9 s → +90°
        h = imu.HeadingIntegrator(bias_raw=-35)
        raw = -35 + 10 * imu.GYRO_LSB_PER_DPS
        for i in range(1801):
            h.step(raw, i / 200.0)
        self.assertAlmostEqual(h.heading, 90.0, places=6)

    def test_sign_and_gap(self):
        h = imu.HeadingIntegrator(bias_raw=0, sign=-1, lsb_per_dps=131)
        h.step(131, 0.0)
        h.step(131, 0.01)
        self.assertAlmostEqual(h.heading, -0.01)
        h.step(131, 0.5)               # 丢样 490 ms：不积分
        self.assertAlmostEqual(h.heading, -0.01)

    def test_scale(self):
        h = imu.HeadingIntegrator(bias_raw=0, lsb_per_dps=100, scale=1.05)
        for i in range(101):
            h.step(100, i / 100.0)          # 1 °/s × 1 s，修正后 1.05°
        self.assertAlmostEqual(h.heading, 1.05)

    def test_window_spread_ignores_vibration(self):
        import math
        fs = 200
        # 零偏 −42 raw + 10 Hz 振动幅值 35 raw：0.5 s 窗口均值几乎相同
        xs = [-42 + 35 * math.sin(2 * math.pi * 10 * k / fs) for k in range(600)]
        self.assertLess(imu.window_mean_spread(xs, 100), 0.5)
        # 中途被碰一下（1 s 内多了 +100 raw）：极差明显
        xs2 = xs[:200] + [x + 100 for x in xs[200:400]] + xs[400:]
        self.assertGreater(imu.window_mean_spread(xs2, 100), 50)

    def test_wrap(self):
        self.assertAlmostEqual(imu.wrap180(190), -170)
        self.assertAlmostEqual(imu.wrap180(-190), 170)
        self.assertAlmostEqual(imu.wrap180(45), 45)


if __name__ == "__main__":
    unittest.main()
