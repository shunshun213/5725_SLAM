#!/usr/bin/env python3
"""只测右轮：开环直接给占空比（左轮保持 0），同时看右轮引脚电平和右编码器，用来定位右轮 drive 问题。

  .venv/bin/python tests/test_right_wheel.py              sweep：正转 20%→上限、反转同样，每档 2 s
  .venv/bin/python tests/test_right_wheel.py hold 0.4 5   恒定 40% 占空比 5 秒（负数 = 反转）
  .venv/bin/python tests/test_right_wheel.py key          键盘：w/s 加减 5%，空格停，q 退出
  选项：--max 0.6 占空比上限（默认 60%，仍受 MOTOR_MAX_DUTY 限制）；--yes 跳过安全确认

每行显示：指令占空比 | 右 IN1 IN2 电平 + PWM 实际占空比 | 编码器累计 tick、边沿数、去抖丢弃数、速度 mm/s
怎么看：
  - 引脚随指令变（正转 IN1IN2 = 01，因右轮 MOTOR_INVERT=True；反转 = 10）但轮子不转
      → 电机 / TB6612 右通道（AO/BO）/ VM 电池 / 接线问题，不是代码
  - 轮子转了但 tick 不增加 → 右编码器（GPIO23）接线、供电或码盘位置
  - tick 增加但“丢弃”很多 / 速度跳 → 编码器抖动，看去抖参数
  - 只有某一方向不转 → TB6612 该方向（IN1 或 IN2 脚）或 GPIO13 / 26 接触不良
没有避障。先把车轮架空。Ctrl-C / q / 异常都会停车；kill -9 时 pigpiod 看门狗 0.5 s 内停车。
"""
import os
import select
import sys
import termios
import time
import tty

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
import config  # noqa: E402

DEFAULT_MAX_DUTY = 0.6


def opt(name, default):
    if name in sys.argv:
        return sys.argv[sys.argv.index(name) + 1]
    return default


def status(m, enc, cmd):
    pi, mo = m.pi, m.right
    pwm = pi.get_PWM_dutycycle(mo.pwm) / mo.range
    st = enc.stats()
    return (f"指令 {cmd:+.0%} | 右 IN1 {pi.read(mo.in1)} IN2 {pi.read(mo.in2)} PWM {pwm:4.0%}"
            f" | tick {st['count']:+5d} 边沿 {st['edges']:5d} 丢弃 {st['rejected']:3d}"
            f" 速度 {enc.speed_mm_s():+6.1f} mm/s | 编码器脚电平 {pi.read(enc.gpio)}")


def run_duty(m, enc, duty, secs, live=True):
    """保持 duty secs 秒，返回 (该段 tick 增量, 末段平均速度)。"""
    enc.set_direction(1 if duty >= 0 else -1)
    c0 = enc.count
    t0 = time.monotonic()
    speeds = []
    while time.monotonic() - t0 < secs:
        m.set(0, duty)                      # 左轮 0，右轮 duty；同时喂看门狗
        time.sleep(0.05)
        if time.monotonic() - t0 > secs * 0.6:
            speeds.append(enc.speed_mm_s())
        if live:
            sys.stdout.write("\r" + status(m, enc, duty) + "\x1b[K")
            sys.stdout.flush()
    m.set(0, 0)
    if live:
        print()
    return enc.count - c0, (sum(speeds) / len(speeds) if speeds else 0.0)


def sweep(m, enc, max_duty):
    steps = [round(0.2 + 0.1 * k, 2) for k in range(9) if 0.2 + 0.1 * k <= max_duty + 1e-9]
    rows = []
    for sign, name in ((1, "正转"), (-1, "反转")):
        print(f"== {name}")
        for d in steps:
            dt, v = run_duty(m, enc, sign * d, 2.0)
            rows.append((sign * d, dt, v))
            time.sleep(0.5)
    print("\n汇总（每档 2 s）：")
    print(" 占空比   tick 增量   稳态速度 mm/s")
    for d, dt, v in rows:
        flag = "" if abs(dt) > 5 else "  ← 几乎没 tick"
        print(f" {d:+5.0%}   {dt:+8d}   {v:+10.1f}{flag}")
    fwd = [r for r in rows if r[0] > 0]
    rev = [r for r in rows if r[0] < 0]
    if fwd and all(abs(r[1]) <= 5 for r in fwd) and rev and all(abs(r[1]) <= 5 for r in rev):
        print("两个方向都没有 tick：轮子转没转？没转 → 查电池 / TB6612 右通道 / 电机线；转了 → 查 GPIO23 编码器")
    elif fwd and all(abs(r[1]) <= 5 for r in fwd):
        print("只有正转没 tick：查 TB6612 右 IN2（GPIO26）方向那一路")
    elif rev and all(abs(r[1]) <= 5 for r in rev):
        print("只有反转没 tick：查 TB6612 右 IN1（GPIO13）方向那一路")


def keyboard(m, enc, max_duty):
    if not sys.stdin.isatty():
        sys.exit("key 模式需要在终端里运行")
    print("w/s 加减 5%  空格 停  q 退出")
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    duty = 0.0
    try:
        tty.setcbreak(fd)
        while True:
            if select.select([sys.stdin], [], [], 0.1)[0]:
                k = os.read(fd, 1).decode(errors="ignore").lower()
                if k == "q":
                    break
                if k == "w":
                    duty = min(max_duty, duty + 0.05)
                elif k == "s":
                    duty = max(-max_duty, duty - 0.05)
                elif k == " ":
                    duty = 0.0
                duty = round(duty, 2)
            enc.set_direction(1 if duty >= 0 else -1)
            m.set(0, duty)
            sys.stdout.write("\r" + status(m, enc, duty) + "\x1b[K")
            sys.stdout.flush()
    finally:
        m.set(0, 0)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()


def main():
    args, skip = [], False
    for a in sys.argv[1:]:
        if skip:
            skip = False
        elif a == "--max":
            skip = True                     # 跳过 --max 的值
        elif not a.startswith("--"):
            args.append(a)
    mode = args[0] if args else "sweep"
    if mode not in ("sweep", "hold", "key"):
        sys.exit(__doc__)
    max_duty = min(float(opt("--max", DEFAULT_MAX_DUTY)), config.MOTOR_MAX_DUTY)
    if "--yes" not in sys.argv:
        ans = input(f"安全确认：车轮已架空？只转右轮，占空比上限 {max_duty:.0%}。继续 [y/N] ")
        if ans.strip().lower() != "y":
            sys.exit("已取消")

    import pigpio
    from encoder import WheelEncoder
    from motor import MotorDriver
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit("连不上 pigpiod：sudo systemctl start pigpiod")
    enc = WheelEncoder(pi, config.ENCODER_PINS["right"])
    print(f"右轮：IN1 GPIO{config.PINS['right']['in1']}  IN2 GPIO{config.PINS['right']['in2']}  "
          f"PWM GPIO{config.PINS['right']['pwm']}  编码器 GPIO{config.ENCODER_PINS['right']}  "
          f"反转 {config.MOTOR_INVERT['right']}")
    try:
        with MotorDriver(pi=pi, max_duty=max_duty) as m:
            print("初始：" + status(m, enc, 0.0))
            try:
                if mode == "sweep":
                    sweep(m, enc, max_duty)
                elif mode == "hold":
                    duty = float(args[1]) if len(args) > 1 else 0.4
                    secs = float(args[2]) if len(args) > 2 else 5
                    dt, v = run_duty(m, enc, duty, secs)
                    print(f"{duty:+.0%} {secs:.0f} s：tick 增量 {dt:+d}，稳态速度 {v:+.1f} mm/s")
                else:
                    keyboard(m, enc, max_duty)
            except KeyboardInterrupt:
                print("\nCtrl-C")
            finally:
                m.stop()
                print("停车：" + status(m, enc, 0.0) + f"  看门狗触发 {m.watchdog_trips} 次")
    finally:
        enc.close()
        pi.stop()


if __name__ == "__main__":
    main()
