#!/usr/bin/env python3
"""电机 / 编码器纯逻辑测试（用假 pigpio，不碰硬件）。
运行：.venv/bin/python -m unittest tests/test_motor_encoder_logic.py"""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import config  # noqa: E402
import encoder  # noqa: E402
import motor  # noqa: E402


class FakePi:
    def __init__(self):
        self.level = {}
        self.duty = {}
        self.freq = {}
        self.range = {}

    def set_mode(self, g, m): pass
    def write(self, g, v): self.level[g] = v
    def read(self, g): return self.level.get(g, 0)
    def set_PWM_frequency(self, g, f): self.freq[g] = f
    def set_PWM_range(self, g, r): self.range[g] = r
    def set_PWM_dutycycle(self, g, d): self.duty[g] = d
    def stop(self): pass


P = config.PINS


def state(pi, side):
    p = P[side]
    return pi.level.get(p["in1"]), pi.level.get(p["in2"]), pi.duty.get(p["pwm"])


class TestMotor(unittest.TestCase):
    def setUp(self):
        self.pi = FakePi()
        self.m = motor.MotorDriver(pi=self.pi, max_duty=0.3, timeout_s=0, install_signals=False, daemon_wd=False)

    def tearDown(self):
        self.m.close()

    def test_init_stopped(self):
        for s in ("left", "right"):
            self.assertEqual(state(self.pi, s), (0, 0, 0))

    def test_forward_reverse_clamp(self):
        l, r = self.m.set(0.2, -0.5)
        self.assertAlmostEqual(l, 0.2)
        self.assertAlmostEqual(r, -0.3)                 # 限幅
        # 引脚方向取决于 config.MOTOR_INVERT（正逻辑占空比 = 车轮向前）
        pins = lambda sign, side: (1, 0) if (sign > 0) != config.MOTOR_INVERT[side] else (0, 1)
        self.assertEqual(state(self.pi, "left"), (*pins(+1, "left"), 200))
        self.assertEqual(state(self.pi, "right"), (*pins(-1, "right"), 300))
        self.assertEqual(self.m.left.direction(), 1)
        self.assertEqual(self.m.right.direction(), -1)

    def test_zero_is_coast(self):
        self.m.set(0.2, 0.2)
        self.m.set(0, 0)
        self.assertEqual(state(self.pi, "left"), (0, 0, 0))

    def test_stop_and_close(self):
        self.m.set(0.3, 0.3)
        self.m.close()
        for s in ("left", "right"):
            self.assertEqual(state(self.pi, s), (0, 0, 0))
        self.assertEqual(self.m.set(0.3, 0.3), (0.0, 0.0))   # 关闭后拒绝指令
        self.assertEqual(state(self.pi, "left"), (0, 0, 0))

    def test_invert(self):
        mo = motor.Motor(self.pi, 7, 8, 9, invert=True, max_duty=1.0, freq=1000, pwm_range=1000)
        mo.set(0.5)
        self.assertEqual((self.pi.level[7], self.pi.level[8], self.pi.duty[9]), (0, 1, 500))
        self.assertEqual(mo.direction(), 1)              # 逻辑方向仍为“向前”

    def test_atexit_hook_stops(self):
        self.m.set(0.3, -0.3)
        motor._stop_all_drivers()
        for s in ("left", "right"):
            self.assertEqual(state(self.pi, s), (0, 0, 0))


class TestWatchdog(unittest.TestCase):
    def test_trips(self):
        pi = FakePi()
        m = motor.MotorDriver(pi=pi, max_duty=0.3, timeout_s=0.15, install_signals=False, daemon_wd=False)
        try:
            m.set(0.2, 0.2)
            time.sleep(0.05)
            self.assertEqual(state(pi, "left"), (1, 0, 200))
            time.sleep(0.3)
            self.assertEqual(state(pi, "left"), (0, 0, 0))
            self.assertEqual(m.watchdog_trips, 1)
        finally:
            m.close()


class TestTickCounter(unittest.TestCase):
    def test_debounce(self):
        tc = encoder.TickCounter(min_interval_us=1000, window_s=0.2, stop_timeout_s=0.3)
        for t in (0, 300, 900, 1000, 2500):
            tc.edge(t)
        self.assertEqual(tc.edges, 3)          # 0、1000、2500
        self.assertEqual(tc.rejected, 2)

    def test_direction_and_speed(self):
        tc = encoder.TickCounter(min_interval_us=500, window_s=0.2, stop_timeout_s=0.3)
        for k in range(20):
            tc.edge(k * 10000)                 # 每 10 ms 一个边沿 = 100 tick/s
        self.assertEqual(tc.count, 20)
        self.assertAlmostEqual(tc.ticks_per_s(190000 + 2000), 100.0, delta=1)
        tc.direction = -1
        for k in range(20, 40):
            tc.edge(k * 10000)
        self.assertEqual(tc.count, 0)
        self.assertAlmostEqual(tc.ticks_per_s(390000 + 2000), -100.0, delta=1)

    def test_decay_and_stop(self):
        tc = encoder.TickCounter(min_interval_us=500, window_s=0.2, stop_timeout_s=0.3)
        for k in range(10):
            tc.edge(k * 10000)                 # 最后边沿在 90 ms
        v_run = tc.ticks_per_s(92000)
        v_slow = tc.ticks_per_s(150000)        # 停了 60 ms：应低于 100
        self.assertAlmostEqual(v_run, 100, delta=1)
        self.assertLess(v_slow, 70)
        self.assertEqual(tc.ticks_per_s(90000 + 400000), 0.0)   # 超时归零

    def test_wraparound(self):
        tc = encoder.TickCounter(min_interval_us=500, window_s=0.2, stop_timeout_s=0.3)
        start = encoder.U32 - 50000
        ticks = [(start + k * 10000) % encoder.U32 for k in range(10)]
        for t in ticks:
            tc.edge(t)
        self.assertEqual(tc.edges, 10)
        self.assertAlmostEqual(tc.ticks_per_s((ticks[-1] + 1000) % encoder.U32), 100, delta=1)


if __name__ == "__main__":
    unittest.main()
