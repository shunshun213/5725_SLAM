#!/usr/bin/env python3
"""急停：把两路电机的 IN1 / IN2 / PWM 全部拉低。程序被 kill -9 或卡死后用。
用法：.venv/bin/python tests/stop_motors.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import pigpio  # noqa: E402
import config  # noqa: E402

pi = pigpio.pi()
if not pi.connected:
    sys.exit("连不上 pigpiod")
for side in ("left", "right"):
    p = config.PINS[side]
    pi.set_PWM_dutycycle(p["pwm"], 0)
    pi.write(p["pwm"], 0)
    pi.write(p["in1"], 0)
    pi.write(p["in2"], 0)
print("已停车:", {g: pi.read(g) for g in config.MOTOR_DIR_PINS + config.MOTOR_PWM_PINS})
pi.stop()
