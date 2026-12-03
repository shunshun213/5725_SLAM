#!/usr/bin/env python3
"""O1 里程计 / M2 驾驶层纯逻辑测试（含带编码器量化的电机仿真，不碰硬件）。
运行：.venv/bin/python -m unittest tests/test_odom_drive_logic.py"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import drive  # noqa: E402
import encoder  # noqa: E402
import odometry  # noqa: E402


class TestOdom(unittest.TestCase):
    def test_straight(self):
        o = odometry.OdomCore(5.0, 5.0, 150, "gyro")
        self.assertEqual(o.step(0, 0, 0.0, 0.0), (0.0, 0.0, 0.0))
        dxy, dth, dt = o.step(40, 40, 0.0, 1.0)
        self.assertAlmostEqual(dxy, 200)
        self.assertAlmostEqual(dth, 0)
        self.assertAlmostEqual(dt, 1.0)
        self.assertAlmostEqual(o.x, 200)
        self.assertAlmostEqual(o.y, 0)

    def test_gyro_vs_encoder_heading(self):
        # 原地左转：左轮 −, 右轮 +；轮差给 dθ_enc，陀螺给真实 dθ
        o = odometry.OdomCore(5.0, 5.0, 150, "gyro")
        o.step(0, 0, 0.0, 0)
        arc = math.radians(90) * 75            # 原地转 90° 每轮走 L/2·θ
        ticks = round(arc / 5.0)
        dxy, dth, _ = o.step(-ticks, ticks, 88.0, 1)
        self.assertAlmostEqual(dxy, 0)
        self.assertAlmostEqual(dth, 88.0)      # 用陀螺
        self.assertAlmostEqual(o.enc_theta, 90, delta=2)   # 轮差校验值

        o2 = odometry.OdomCore(5.0, 5.0, 150, "encoder")
        o2.step(0, 0, None, 0)
        _, dth2, _ = o2.step(-ticks, ticks, None, 1)
        self.assertAlmostEqual(dth2, 90, delta=2)

    def test_square_path_closes(self):
        # 走 1 m × 4 边、每边后左转 90°，航迹推算应回到原点
        o = odometry.OdomCore(5.0, 5.0, 150, "gyro")
        cl = cr = 0
        h = 0.0
        t = 0
        o.step(cl, cr, h, t)
        for _ in range(4):
            for _ in range(20):
                cl += 10; cr += 10; t += 0.1
                o.step(cl, cr, h, t)
            for _ in range(10):
                h += 9; t += 0.1
                o.step(cl, cr, h, t)
        self.assertLess(math.hypot(o.x, o.y), 1.0)
        self.assertAlmostEqual(o.theta, 360)
        self.assertAlmostEqual(o.dist_mm, 4000)


class TestKinematics(unittest.TestCase):
    def test_roundtrip(self):
        vl, vr = drive.wheel_targets(200, 30, 150)
        v, w = drive.body_velocity(vl, vr, 150)
        self.assertAlmostEqual(v, 200)
        self.assertAlmostEqual(w, 30)
        self.assertLess(vl, vr)                 # 左转：右轮快

    def test_spin(self):
        vl, vr = drive.wheel_targets(0, 90, 150)
        self.assertAlmostEqual(vl, -vr)


class TestRateLimiter(unittest.TestCase):
    def test_ramp(self):
        r = drive.RateLimiter(400)
        for _ in range(10):
            r.step(200, 0.02)
        self.assertAlmostEqual(r.value, 80)
        for _ in range(100):
            r.step(200, 0.02)
        self.assertAlmostEqual(r.value, 200)


class TestHeadingHold(unittest.TestCase):
    def test_hold(self):
        h = drive.HeadingHold(kp=3, max_corr=30)
        self.assertEqual(h.step(200, 0, 10.0), 0.0)          # 锁定 10°
        self.assertAlmostEqual(h.step(200, 0, 8.0), 6.0)     # 偏右 2° → 左转修正
        self.assertAlmostEqual(h.step(200, 0, 30.0), -30.0)  # 限幅
        self.assertEqual(h.step(200, 20, 30.0), 0.0)         # 转弯时不保持
        self.assertEqual(h.step(200, 0, 50.0), 0.0)          # 重新锁定 50°


class SimWheel:
    """一阶电机模型 + 编码器量化：速度 → τ 收敛到 gain·(|duty| − 死区)；
    边沿按 5.1 mm 一个产生，用真实的 TickCounter 估速度。"""

    def __init__(self, gain=650.0, dead=0.10, tau=0.12, mm_per_tick=5.105):
        self.gain, self.dead, self.tau, self.k = gain, dead, tau, mm_per_tick
        self.v = 0.0
        self.pos = 0.0
        self.t_us = 0
        self.tc = encoder.TickCounter(min_interval_us=1000, window_s=0.2, stop_timeout_s=0.3)
        self._next_edge = mm_per_tick

    def step(self, duty, dt):
        mag = max(0.0, abs(duty) - self.dead) * self.gain
        target = math.copysign(mag, duty) if duty else 0.0
        self.v += (target - self.v) * dt / self.tau
        sub = 20
        for _ in range(sub):
            self.pos += abs(self.v) * dt / sub
            self.t_us += int(dt * 1e6 / sub)
            while self.pos >= self._next_edge:
                self.tc.direction = 1 if duty >= 0 else -1
                self.tc.edge(self.t_us)
                self._next_edge += self.k

    def measured(self):
        return self.tc.ticks_per_s(self.t_us) * self.k


class TestWheelPI(unittest.TestCase):
    def run_sim(self, target, wheel, secs=4.0, dt=0.02):
        pi = drive.WheelPI(max_duty=0.9)
        rl = drive.RateLimiter(400)
        hist = []
        t = 0.0
        while t < secs:
            tg = rl.step(target, dt)
            d = pi.step(tg, wheel.measured(), dt)
            wheel.step(d, dt)
            t += dt
            hist.append(wheel.v)
        return hist

    def test_reaches_200(self):
        # 真实电机增益比前馈假设低 15%、死区不同：靠积分补偿
        w = SimWheel(gain=580, dead=0.14)
        h = self.run_sim(200, w)
        tail = h[-50:]                          # 最后 1 s
        mean = sum(tail) / len(tail)
        self.assertLess(abs(mean - 200) / 200, 0.10, f"稳态 {mean:.0f} mm/s")
        self.assertLess(max(tail) - min(tail), 60)

    def test_zero_target_zero_duty(self):
        pi = drive.WheelPI()
        self.assertEqual(pi.step(0, 150, 0.02), 0.0)

    def test_never_opposite_sign(self):
        pi = drive.WheelPI(kp=0.01)
        d = pi.step(50, 400, 0.02)              # 远超目标也不反向驱动
        self.assertGreaterEqual(d, 0.0)

    def test_saturation_antiwindup(self):
        pi = drive.WheelPI(max_duty=0.3)
        for _ in range(500):
            pi.step(600, 100, 0.02)             # 长期饱和
        self.assertLessEqual(abs(pi.i), pi.i_limit + 1e-9)


if __name__ == "__main__":
    unittest.main()
