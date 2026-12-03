#!/usr/bin/env python3
"""让接在 GPIO16 / GPIO20（物理脚 36 / 38）上的两个外接 LED 长亮，按 Ctrl-C 退出。

这两个脚也是 TB6612 的 PWM 脚。为防电机转动，运行期间 4 个方向脚
（GPIO5/6/13/26）始终保持低电平（IN1=IN2=0 → 滑行）。
退出（Ctrl-C、SIGTERM、异常）时全部拉低。

用法：  .venv/bin/python tests/test_led_16_20.py
需要：  pigpiod 正在运行
"""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import pigpio  # noqa: E402
import config  # noqa: E402

LED_PINS = config.MOTOR_PWM_PINS          # [16, 20]
DIR_PINS = config.MOTOR_DIR_PINS          # [5, 6, 13, 26]


def main():
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit("连不上 pigpiod：先 sudo systemctl start pigpiod")

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    try:
        for g in DIR_PINS:
            pi.set_mode(g, pigpio.OUTPUT)
            pi.write(g, 0)
        for g in LED_PINS:
            pi.set_mode(g, pigpio.OUTPUT)
            pi.write(g, 1)

        print("方向脚电平:", {g: pi.read(g) for g in DIR_PINS}, "（应全为 0）")
        print("LED 脚电平:", {g: pi.read(g) for g in LED_PINS}, "（应全为 1）")
        print("GPIO16（脚 36）和 GPIO20（脚 38）已长亮，按 Ctrl-C 退出")
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        for g in LED_PINS + DIR_PINS:
            pi.write(g, 0)
        print("\n已全部拉低:", {g: pi.read(g) for g in LED_PINS + DIR_PINS})
        pi.stop()


if __name__ == "__main__":
    main()
