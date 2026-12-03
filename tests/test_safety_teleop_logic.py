#!/usr/bin/env python3
"""安全过滤 / 指令仲裁 / 按键解析的纯逻辑测试。
运行：.venv/bin/python -m unittest tests/test_safety_teleop_logic.py"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import config  # noqa: E402
import safety  # noqa: E402
import teleop  # noqa: E402


def room(d=3000):
    return np.full(360, d, dtype=np.int32)


class TestSafety(unittest.TestCase):
    def test_clear(self):
        v, w, st = safety.limit(200, 10, room(), 0.05)
        self.assertEqual((v, w, st["level"]), (200, 10, "ok"))

    def test_front_stop_allows_turn_and_reverse(self):
        b = room()
        b[[0, 1, 359]] = 200                       # 前方 200 mm
        v, w, st = safety.limit(200, 0, b, 0.05)
        self.assertEqual((v, st["level"]), (0.0, "stop"))
        v, w, st = safety.limit(0, 45, b, 0.05)    # 原地转不限制
        self.assertEqual((v, w), (0, 45))
        v, w, st = safety.limit(-150, 0, b, 0.05)  # 倒车：后方空
        self.assertEqual(v, -150)

    def test_slow_zone(self):
        b = room()
        b[[10, 11]] = 425                          # 扇区内，STOP–SLOW 中点
        v, _, st = safety.limit(400, 0, b, 0.05, v_max=400)
        self.assertAlmostEqual(v, 200, delta=1)
        self.assertEqual(st["level"], "slow")

    def test_single_noise_point_ignored(self):
        b = room()
        b[5] = 150                                 # 只有 1 格
        v, _, st = safety.limit(200, 0, b, 0.05)
        self.assertEqual(v, 200)

    def test_self_occlusion_ignored(self):
        b = room()
        b[[0, 1, 2]] = 80                          # < IGNORE：车身
        v, _, _ = safety.limit(200, 0, b, 0.05)
        self.assertEqual(v, 200)

    def test_outside_sector(self):
        b = room()
        b[[60, 61, 62]] = 100                      # 侧面，不在 ±30°
        v, _, _ = safety.limit(200, 0, b, 0.05)
        self.assertEqual(v, 200)

    def test_rear(self):
        b = room()
        b[[178, 180, 182]] = 200
        v, _, st = safety.limit(-200, 0, b, 0.05)
        self.assertEqual((v, st["level"]), (0.0, "stop"))

    def test_blind(self):
        v, w, st = safety.limit(200, 30, room(), 1.0)
        self.assertEqual((v, w, st["level"]), (0.0, 0.0, "blind"))
        v, w, st = safety.limit(200, 30, None, None)
        self.assertEqual(st["level"], "blind")


class TestCommander(unittest.TestCase):
    def test_web_deadman(self):
        c = teleop.Commander(web_timeout_s=0.3)
        c.set("web", 100, 0, now=10.0)
        self.assertEqual(c.get(now=10.2)[:2], (100, 0))
        self.assertEqual(c.get(now=10.4), (0.0, 0.0, None))

    def test_keyboard_latched(self):
        c = teleop.Commander()
        c.set("keyboard", 100, 0, now=10.0)
        self.assertEqual(c.get(now=100.0), (100, 0, "keyboard"))

    def test_switch_clears_other(self):
        c = teleop.Commander(web_timeout_s=0.3)
        c.set("keyboard", 150, 0, now=1.0)
        c.set("web", 50, 0, now=2.0)
        self.assertEqual(c.get(now=2.1), (50, 0, "web"))
        # 网页松手超时后不能恢复成键盘的旧指令
        self.assertEqual(c.get(now=3.0), (0.0, 0.0, None))

    def test_estop_latch(self):
        c = teleop.Commander()
        c.set("keyboard", 150, 0)
        c.estop("web")
        self.assertEqual(c.get()[:2], (0.0, 0.0))
        c.set("keyboard", 150, 0)                  # 急停中下指令无效
        self.assertEqual(c.get()[:2], (0.0, 0.0))
        c.release()
        self.assertEqual(c.get()[:2], (0.0, 0.0))  # 解除后不自动恢复旧指令
        c.set("keyboard", 100, 0)
        self.assertEqual(c.get()[:2], (100, 0))

    def test_clip(self):
        c = teleop.Commander()
        c.set_limits(max_v=200, max_w=60)
        self.assertEqual(c.set("web", 999, -999), (200, -60))
        c.set_limits(max_v=99999)
        self.assertEqual(c.max_v, config.DRIVE_MAX_V_MM_S)


class TestKeys(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(teleop.parse_keys("w\x1b[Ad x"), ["up", "up", "right", "stop", "estop"])
        self.assertEqual(teleop.parse_keys("W?q"), ["up", "quit"])

    def test_keyboard_handle(self):
        c = teleop.Commander()
        kb = teleop.KeyboardTeleop(c)
        for k in ("up", "up", "left"):
            kb.handle(k)
        self.assertEqual(c.get()[:2], (2 * config.TELEOP_V_STEP, config.TELEOP_W_STEP))
        kb.handle("stop")
        self.assertEqual(c.get()[:2], (0.0, 0.0))
        kb.handle("estop")
        self.assertTrue(c.estopped)
        kb.handle("estop")
        self.assertFalse(c.estopped)


if __name__ == "__main__":
    unittest.main()
