#!/usr/bin/env python3
"""M1 电机驱动硬件测试。默认占空比上限 30%（config.MOTOR_TEST_MAX_DUTY）。

  .venv/bin/python tests/test_motor.py              pwm 模式：左、右各正转 / 反转渐变，最后两轮一起
  .venv/bin/python tests/test_motor.py hold 0.2 5   两轮恒定 20% 占空比 5 秒
  选项：--yes 跳过安全确认；--max 0.5 提高上限（仍受 MOTOR_MAX_DUTY 限制）

没接电池时电机不会转，PWM 可从 GPIO16 / 20 上的 LED 亮度观察（亮度 ∝ 占空比）。
接了电池：先把车轮架空！Ctrl-C / SIGTERM / 异常都会停车；kill -9 后用 tests/stop_motors.py。
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import config  # noqa: E402
from motor import MotorDriver  # noqa: E402


def opt(name, default):
    if name in sys.argv:
        return sys.argv[sys.argv.index(name) + 1]
    return default


def pins_str(m):
    pi = m.pi
    out = []
    for side, mo in (("左", m.left), ("右", m.right)):
        out.append(f"{side} IN1={pi.read(mo.in1)} IN2={pi.read(mo.in2)} "
                   f"PWM={pi.get_PWM_dutycycle(mo.pwm) / mo.range * 100:4.0f}%")
    return "  ".join(out)


def ramp(m, side, sign, max_duty, secs=3.0):
    steps = 30
    seq = [k / steps for k in range(steps + 1)] + [k / steps for k in range(steps - 1, -1, -1)]
    for f in seq:
        d = sign * f * max_duty
        if side == "左":
            m.set(d, 0)
        elif side == "右":
            m.set(0, d)
        else:
            m.set(d, d)
        time.sleep(secs / len(seq))
    m.set(0, 0)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    mode = args[0] if args else "pwm"
    max_duty = min(float(opt("--max", config.MOTOR_TEST_MAX_DUTY)), config.MOTOR_MAX_DUTY)

    if "--yes" not in sys.argv:
        ans = input(f"安全确认：电池未接，或车轮已架空？占空比上限 {max_duty:.0%}。继续 [y/N] ")
        if ans.strip().lower() != "y":
            sys.exit("已取消")

    with MotorDriver(max_duty=max_duty) as m:
        print(f"PWM 频率 {m.pi.get_PWM_frequency(m.left.pwm)} Hz，实际分辨率 {m.pi.get_PWM_real_range(m.left.pwm)} 级")
        print("初始:", pins_str(m))
        try:
            if mode == "pwm":
                for side, sign, name in (("左", 1, "左轮正转"), ("左", -1, "左轮反转"),
                                         ("右", 1, "右轮正转"), ("右", -1, "右轮反转"),
                                         ("两", 1, "两轮正转"), ("两", -1, "两轮反转")):
                    print(f"{time.strftime('%H:%M:%S')}  {name}：0 → {max_duty:.0%} → 0（3 s）")
                    # 在峰值附近打印一次引脚状态
                    d = sign * max_duty
                    m.set(d if side != "右" else 0, d if side != "左" else 0)
                    print("    峰值:", pins_str(m))
                    m.set(0, 0)
                    ramp(m, side, sign, max_duty)
                    time.sleep(0.5)
            elif mode == "hold":
                duty = float(args[1]) if len(args) > 1 else 0.2
                secs = float(args[2]) if len(args) > 2 else 5
                l, r = m.set(duty, duty)
                print(f"两轮 {l:+.0%} 保持 {secs:.0f} s：", pins_str(m))
                t0 = time.monotonic()
                while time.monotonic() - t0 < secs:
                    time.sleep(0.1)
                    m.keepalive()
            else:
                sys.exit(__doc__)
        except KeyboardInterrupt:
            print("\nCtrl-C")
        finally:
            m.stop()
            print("停车:", pins_str(m), f" 看门狗触发 {m.watchdog_trips} 次")


if __name__ == "__main__":
    main()
