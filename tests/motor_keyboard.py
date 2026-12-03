#!/usr/bin/env python3
"""纯电机键盘测试（SSH 终端）：直接设占空比，不用雷达 / 陀螺 / 编码器 / 速度闭环，没有避障。

  .venv/bin/python tests/motor_keyboard.py            # 占空比上限默认 60%（按用户要求，高于其它测试脚本的 30%）
  .venv/bin/python tests/motor_keyboard.py --max 0.3  # 改上限（仍受 MOTOR_MAX_DUTY 90% 限制）
  选项：--yes 跳过安全确认

按键：
  w / s   前进 / 后退方向加一档（两轮同时，每档 5%）
  a / d   左转 / 右转加一档（左右轮差速）
  空格    停车（占空比清零）
  q       退出（Ctrl-C 也行）
左轮 = 速度 − 转向，右轮 = 速度 + 转向，各自截到 ±上限。
正占空比 = 车轮向前；接线反向的轮由 config.MOTOR_INVERT 在驱动层翻转（当前右轮反转）。
停车保护照常：退出 / Ctrl-C / SIGTERM / 异常都会停车；Python 卡死或 kill -9 时 pigpiod 看门狗 0.5 s 内拉低电机脚。
不会因障碍停车——先把车轮架空，或在空旷处低速试。
"""
import os
import select
import sys
import termios
import time
import tty

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
import config  # noqa: E402
from motor import MotorDriver  # noqa: E402

STEP = 0.05
DEFAULT_MAX_DUTY = 0.6               # 本脚本默认上限（2026-12-03 用户要求 60%）


def opt(name, default):
    if name in sys.argv:
        return sys.argv[sys.argv.index(name) + 1]
    return default


def clip(x, lim):
    return max(-lim, min(lim, x))


def main():
    max_duty = min(float(opt("--max", DEFAULT_MAX_DUTY)), config.MOTOR_MAX_DUTY)
    if not sys.stdin.isatty():
        sys.exit("需要在终端（SSH）里运行")
    if "--yes" not in sys.argv:
        ans = input(f"安全确认：车轮已架空或周围空旷？没有避障，占空比上限 {max_duty:.0%}。继续 [y/N] ")
        if ans.strip().lower() != "y":
            sys.exit("已取消")

    print(__doc__.split("按键：")[1].split("左轮 =")[0])
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    speed = turn = 0.0
    inv = config.MOTOR_INVERT
    print(f"方向反转（config.MOTOR_INVERT）：左 {'是' if inv['left'] else '否'}，右 {'是' if inv['right'] else '否'}")
    with MotorDriver(max_duty=max_duty) as m:
        def pins(mo):
            return f"{m.pi.read(mo.in1)}{m.pi.read(mo.in2)}"
        try:
            tty.setcbreak(fd)
            while True:
                r, _, _ = select.select([sys.stdin], [], [], 0.1)
                if r:
                    k = os.read(fd, 1).decode(errors="ignore").lower()
                    if k == "q":
                        break
                    elif k == "w":
                        speed = clip(speed + STEP, max_duty)
                    elif k == "s":
                        speed = clip(speed - STEP, max_duty)
                    elif k == "a":
                        turn = clip(turn + STEP, max_duty)
                    elif k == "d":
                        turn = clip(turn - STEP, max_duty)
                    elif k == " ":
                        speed = turn = 0.0
                left = clip(speed - turn, max_duty)
                right = clip(speed + turn, max_duty)
                l, r_ = m.set(left, right)          # 每 0.1 s 重发一次，同时喂看门狗
                sys.stdout.write(f"\r速度 {speed:+.0%}  转向 {turn:+.0%}  →  左 {l:+.0%}  右 {r_:+.0%}"
                                 f"   IN1IN2 左 {pins(m.left)} 右 {pins(m.right)}\x1b[K")
                sys.stdout.flush()
        except KeyboardInterrupt:
            pass
        finally:
            m.stop()
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            print(f"\n已停车，看门狗触发 {m.watchdog_trips} 次")


if __name__ == "__main__":
    main()
