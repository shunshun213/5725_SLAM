#!/usr/bin/env python3
"""找编码器接在哪个 GPIO：按提示分别转左轮 / 右轮，报告哪些脚有跳变。只读，不改上下拉。
用法：.venv/bin/python tests/find_encoder_pins.py"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import pigpio  # noqa: E402
import config  # noqa: E402

SKIP = {0, 1, 2, 3, 14, 15} | set(config.MOTOR_DIR_PINS) | set(config.MOTOR_PWM_PINS)
PHYS = {4: 7, 7: 26, 8: 24, 9: 21, 10: 19, 11: 23, 12: 32, 17: 11, 18: 12, 19: 35, 21: 40,
        22: 15, 23: 16, 24: 18, 25: 22, 27: 13}


def watch(pi, pins, secs=8):
    cnt = {g: 0 for g in pins}

    def cb(g, level, tick):
        if level != 2:
            cnt[g] += 1

    cbs = [pi.callback(g, pigpio.EITHER_EDGE, cb) for g in pins]
    t0 = time.time()
    while time.time() - t0 < secs:
        time.sleep(0.25)
        live = {g: c for g, c in cnt.items() if c}
        print(f"\r  {secs - (time.time() - t0):4.1f}s  跳变: {live}        ", end="", flush=True)
    for c in cbs:
        c.cancel()
    print()
    return {g: c for g, c in cnt.items() if c}


def main():
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit("连不上 pigpiod")
    pins = [g for g in range(28) if g not in SKIP]
    print("当前电平:", {g: pi.read(g) for g in pins})
    print(f"配置：左 = GPIO{config.ENCODER_PINS['left']}，右 = GPIO{config.ENCODER_PINS['right']}\n")
    res = {}
    for name in ("左轮", "右轮"):
        input(f"准备好后按回车，然后在 8 秒内持续用手转【{name}】（另一个轮子别动）…")
        res[name] = watch(pi, pins)
    pi.stop()
    print("\n结果：")
    for name, r in res.items():
        if not r:
            print(f"  {name}：没有任何脚跳变 → 码盘没挡到光电槽 / 传感器没电 / 线没接上")
        else:
            desc = "，".join(f"GPIO{g}（物理脚 {PHYS.get(g, '?')}）{c} 次" for g, c in r.items())
            print(f"  {name}：{desc}")


if __name__ == "__main__":
    main()
