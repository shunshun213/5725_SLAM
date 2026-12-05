#!/usr/bin/env python3
"""motor_pin_probe 推断逻辑测试（不碰硬件）。
运行：.venv/bin/python -m unittest tests/test_motor_probe_logic.py"""
import itertools
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import motor_pin_probe as mp  # noqa: E402


def simulate(wiring):
    """wiring[side] = (in1, in2, pwm) 实际接到该通道的 GPIO。模拟“一根拉高、一根 PWM”的 15 种组合。"""
    moves = {}
    for a, b in itertools.combinations(mp.MOTOR_PINS, 2):
        high = {a, b}
        moved = set()
        for side, (i1, i2, pwm) in wiring.items():
            if pwm in high and ((i1 in high) != (i2 in high)):
                moved.add(side)
        moves[frozenset(high)] = moved
    return moves


class TestDeduce(unittest.TestCase):
    def test_correct_wiring(self):
        w = {s: (mp.P[s]["in1"], mp.P[s]["in2"], mp.P[s]["pwm"]) for s in mp.SIDES}
        mapping, problems = mp.deduce(simulate(w))
        self.assertEqual(problems, [])
        self.assertEqual(mapping["left"], {"pwm": mp.P["left"]["pwm"], "ins": {5, 6}})
        self.assertIn("一致", mp.compare(mapping)[-1])

    def test_pwm_swapped(self):
        lp, rp = mp.P["left"]["pwm"], mp.P["right"]["pwm"]
        w = {"left": (5, 6, rp), "right": (13, 26, lp)}
        mapping, problems = mp.deduce(simulate(w))
        self.assertEqual(problems, [])
        self.assertEqual(mapping["left"]["pwm"], rp)
        self.assertEqual(mapping["right"]["pwm"], lp)
        self.assertTrue(any("不符" in l for l in mp.compare(mapping)))

    def test_one_in_crossed(self):
        # 左通道 IN2 接到了 GPIO26，右通道 IN2 接到了 GPIO6
        lp, rp = mp.P["left"]["pwm"], mp.P["right"]["pwm"]
        w = {"left": (5, 26, lp), "right": (13, 6, rp)}
        mapping, _ = mp.deduce(simulate(w))
        self.assertEqual(mapping["left"], {"pwm": lp, "ins": {5, 26}})
        self.assertEqual(mapping["right"], {"pwm": rp, "ins": {13, 6}})

    def test_loose_in_wire(self):
        w = {"left": (5, None, mp.P["left"]["pwm"]), "right": (13, 26, mp.P["right"]["pwm"])}
        mapping, problems = mp.deduce(simulate(w))
        self.assertNotIn("left", mapping)
        self.assertTrue(any("只有" in p for p in problems))

    def test_dead_wheel(self):
        moves = simulate({"right": (13, 26, mp.P["right"]["pwm"])})
        mapping, problems = mp.deduce(moves)
        self.assertNotIn("left", mapping)
        self.assertTrue(any("都不转" in p for p in problems))


if __name__ == "__main__":
    unittest.main()
