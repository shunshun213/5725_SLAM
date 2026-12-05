#!/usr/bin/env python3
"""电机接线交叉测试：判断 TB6612 左右通道的方向线 / PWM 线有没有接反。

症状：左轮或右轮单独都转不动，两轮一起才转 → 左右某一组线交叉了。
本脚本逐个试 4 种组合（直接写引脚，不经过 MOTOR_INVERT），每种转 1.5 s，问你哪个轮子动了：
  1. 左方向脚 GPIO5/6  + 左 PWM GPIO16     （接线正确时：左轮动）
  2. 右方向脚 GPIO13/26 + 右 PWM GPIO20    （接线正确时：右轮动）
  3. 左方向脚 GPIO5/6  + 右 PWM GPIO20     （接线正确时：不动）
  4. 右方向脚 GPIO13/26 + 左 PWM GPIO16    （接线正确时：不动）
最后自动给出结论。

  .venv/bin/python tests/find_motor_wiring.py              # 占空比 30%
  .venv/bin/python tests/find_motor_wiring.py --duty 0.4   # 改占空比（≤ MOTOR_MAX_DUTY）
先把车轮架空。Ctrl-C / 异常都会停车；kill -9 时 pigpiod 看门狗 0.5 s 内拉低全部电机脚。
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
import config  # noqa: E402

P = config.PINS
CASES = [
    ("左方向 + 左 PWM", "left", "left"),
    ("右方向 + 右 PWM", "right", "right"),
    ("左方向 + 右 PWM", "left", "right"),
    ("右方向 + 左 PWM", "right", "left"),
]


def all_off(pi):
    for s in ("left", "right"):
        pi.set_PWM_dutycycle(P[s]["pwm"], 0)
        pi.write(P[s]["in1"], 0)
        pi.write(P[s]["in2"], 0)


def ask(prompt):
    while True:
        a = input(prompt).strip().lower()
        if a in ("l", "r", "b", "n"):
            return a
        print("  请输入 l（左轮）/ r（右轮）/ b（两轮都动）/ n（都没动）")


def main():
    duty = float(sys.argv[sys.argv.index("--duty") + 1]) if "--duty" in sys.argv else 0.3
    duty = min(duty, config.MOTOR_MAX_DUTY)
    ans = input(f"安全确认：两个车轮都已架空？每种组合 {duty:.0%} 占空比转 1.5 s。继续 [y/N] ")
    if ans.strip().lower() != "y":
        sys.exit("已取消")

    from motor import MotorDriver
    seen = {}
    with MotorDriver(max_duty=duty) as m:     # 用它来初始化引脚、装看门狗、保证退出停车
        pi = m.pi
        rng = m.left.range
        try:
            for i, (name, dir_side, pwm_side) in enumerate(CASES, 1):
                input(f"\n[{i}/4] {name}：dir GPIO{P[dir_side]['in1']}=1 GPIO{P[dir_side]['in2']}=0，"
                      f"PWM GPIO{P[pwm_side]['pwm']}。看着两个轮子，按回车开始…")
                all_off(pi)
                pi.write(P[dir_side]["in2"], 0)
                pi.write(P[dir_side]["in1"], 1)
                pi.set_PWM_dutycycle(P[pwm_side]["pwm"], int(round(duty * rng)))
                t0 = time.monotonic()
                while time.monotonic() - t0 < 1.5:
                    m.keepalive()                  # 喂 pigpiod 看门狗
                    time.sleep(0.05)
                all_off(pi)
                seen[i] = ask("  哪个轮子动了？l 左 / r 右 / b 两个 / n 都没动：")
        except KeyboardInterrupt:
            print("\nCtrl-C")
        finally:
            all_off(pi)
            m.stop()

    if len(seen) < 4:
        sys.exit("没测完，无法判断")
    name = {"l": "左轮", "r": "右轮", "b": "两轮", "n": "不动"}
    print("\n结果：")
    for i, (n, _, _) in enumerate(CASES, 1):
        print(f"  {i}. {n:<14} → {name[seen[i]]}")

    s = (seen[1], seen[2], seen[3], seen[4])
    if s == ("l", "r", "n", "n"):
        print("结论：接线正确。单独转不动可能是占空比太低（试 --duty 0.4）或软件问题，把结果发给 Claude。")
    elif s == ("n", "n", "l", "r"):
        print("结论：两根 PWM 线接反了——GPIO16（物理脚 36）实际接到右轮通道的 PWM，GPIO20（脚 38）接到左轮通道。"
              "\n  修法：断电后把 Pi 脚 36、38 上的两根杜邦线对调。")
    elif s == ("n", "n", "r", "l"):
        print("结论：两组方向线接反了——GPIO5/6（脚 29/31）实际接到右轮通道 IN，GPIO13/26（脚 33/37）接到左轮通道。"
              "\n  修法：断电后把脚 29↔33、31↔37 的杜邦线对调。")
    else:
        print("结论：不是简单的整组对调，可能只有一根线接错或接触不良。把上面结果发给 Claude，"
              "或断电后逐根核对：脚 29/31/36 → 左通道 IN1/IN2/PWM，脚 33/37/38 → 右通道 IN1/IN2/PWM。")
    print("改完接线后重新用 tests/motor_keyboard.py 确认方向：config.MOTOR_INVERT 的右轮反转可能不再需要。")


if __name__ == "__main__":
    main()
