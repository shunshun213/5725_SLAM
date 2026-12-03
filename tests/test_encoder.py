#!/usr/bin/env python3
"""E1 编码器硬件测试：用手转车轮，实时显示两轮计数与速度。

  .venv/bin/python tests/test_encoder.py            实时显示，Ctrl-C 结束
  .venv/bin/python tests/test_encoder.py calib      标定 tick/圈：在轮胎上做记号，手转整数圈后 Ctrl-C，输入圈数

单通道编码器没有方向，这里方向固定为 +1（手转时无电机指令）。
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import pigpio  # noqa: E402
import config  # noqa: E402
from encoder import WheelEncoder  # noqa: E402


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "live"
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit("连不上 pigpiod")
    encs = {s: WheelEncoder(pi, config.ENCODER_PINS[s]) for s in ("left", "right")}
    print("电平: " + "  ".join(f"{s}(GPIO{e.gpio})={pi.read(e.gpio)}" for s, e in encs.items()))
    print(f"当前参数：{config.ENCODER_TICKS_PER_REV} tick/圈，轮径 {config.WHEEL_DIAMETER_MM} mm "
          f"→ {encs['left'].mm_per_tick:.2f} mm/tick")
    print("用手转车轮… Ctrl-C 结束")
    t0 = time.monotonic()
    try:
        while True:
            time.sleep(0.2)
            parts = []
            for s, e in encs.items():
                st = e.stats()
                parts.append(f"{'左' if s == 'left' else '右'} {st['count']:5d} tick "
                             f"{e.ticks_per_s():6.1f} tick/s {e.speed_mm_s():6.0f} mm/s "
                             f"(去抖丢弃 {st['rejected']})")
            print(f"\r{time.monotonic()-t0:5.1f}s  " + "   ".join(parts) + "  ", end="", flush=True)
    except KeyboardInterrupt:
        print()
    counts = {s: e.count for s, e in encs.items()}
    stats = {s: e.stats() for s, e in encs.items()}
    for e in encs.values():
        e.close()
    pi.stop()
    print("结束:", stats)
    if mode == "calib":
        for s, name in (("left", "左"), ("right", "右")):
            if counts[s] == 0:
                continue
            try:
                turns = float(input(f"{name}轮转了几圈？（没转直接回车）"))
            except ValueError:
                continue
            if turns > 0:
                print(f"  {name}轮：{counts[s]} tick / {turns:g} 圈 = {counts[s] / turns:.2f} tick/圈")


if __name__ == "__main__":
    main()
