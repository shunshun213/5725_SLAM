#!/usr/bin/env python3
"""M2 驾驶层硬件测试（需要电池；先把车轮架空！默认占空比上限 config.MOTOR_TEST_MAX_DUTY）。

  ff                    开环扫描：占空比 0.05→上限，每档 2 s，测两轮稳态速度
                        → 每轮拟合 MOTOR_START_DUTY（起转）、MOTOR_MIN_DUTY（截距）、SPEED_KF（斜率）
  step  [v=150] [秒=5]  速度阶跃：两轮目标 v mm/s，打印目标 / 实测 / 占空比（无航向保持）
  straight [v=200] [秒=10]  直行 + 航向 PID（陀螺；--no-imu 时用编码器里程差）
                        车放地上跑 2 m 量侧偏；架空时也可看控制量
  spin  [w=60] [秒=6]   原地转：角速度 w °/s
  gyrocheck [占空比=0.4] [秒=10]  架空！电机转动时陀螺零偏会不会变：
                        先电机停 N 秒记航向漂移，再两轮开环转 N 秒记漂移（车身没转，理应都 ≈ 0）

选项：--yes 跳过安全确认；--max 0.5 提高占空比上限（≤ MOTOR_MAX_DUTY）；--no-imu 不用陀螺
每次运行把 50 Hz 遥测存到 data/drive_<模式>_<时间>.csv。
"""
import csv
import os
import sys
import time

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "src"))
import config  # noqa: E402


def opt(name, default):
    if name in sys.argv:
        return sys.argv[sys.argv.index(name) + 1]
    return default


def confirm(max_duty, what):
    if "--yes" in sys.argv:
        return
    ans = input(f"安全确认：{what}占空比上限 {max_duty:.0%}。继续 [y/N] ")
    if ans.strip().lower() != "y":
        sys.exit("已取消")


def ff_sweep(max_duty):
    """开环：直接用 MotorDriver 给占空比，编码器测速。"""
    import pigpio
    from encoder import WheelEncoder
    from motor import MotorDriver
    pi = pigpio.pi()
    el = WheelEncoder(pi, config.ENCODER_PINS["left"])
    er = WheelEncoder(pi, config.ENCODER_PINS["right"])
    rows = []
    duties = [round(0.05 + 0.025 * k, 3) for k in range(40) if 0.05 + 0.025 * k <= max_duty + 1e-9]
    try:
        with MotorDriver(pi=pi, max_duty=max_duty) as m:
            for d in duties:
                el.set_direction(1)
                er.set_direction(1)
                t0 = time.monotonic()
                vl = vr = 0.0
                while time.monotonic() - t0 < 2.0:
                    m.set(d, d)
                    time.sleep(0.05)
                    if time.monotonic() - t0 > 1.2:          # 后 0.8 s 取稳态
                        vl = 0.8 * vl + 0.2 * el.speed_mm_s() if vl else el.speed_mm_s()
                        vr = 0.8 * vr + 0.2 * er.speed_mm_s() if vr else er.speed_mm_s()
                print(f"占空比 {d:5.3f}  左 {vl:6.1f} mm/s  右 {vr:6.1f} mm/s")
                rows.append((d, vl, vr))
            m.set(0, 0)
    finally:
        el.close()
        er.close()
        pi.stop()
    fit = {}
    for side, idx in (("左", 1), ("右", 2)):
        pts = [(d, r[idx]) for r in rows for d in [r[0]] if r[idx] > 20]
        if len(pts) < 2:
            print(f"{side}轮：转动的档位太少，无法拟合（提高 --max？电池有电？）")
            continue
        start = min(d for d, _ in pts)
        n = len(pts)
        mx = sum(v for _, v in pts) / n
        my = sum(d for d, _ in pts) / n
        sxx = sum((v - mx) ** 2 for _, v in pts)
        kf = sum((v - mx) * (d - my) for d, v in pts) / sxx if sxx else float("nan")
        d0 = my - kf * mx
        print(f"{side}轮：起转占空比 ≈ {start:.3f}；拟合 duty = {d0:.3f} + {kf:.5f}·v")
        fit["left" if side == "左" else "right"] = (start, d0, kf)
    if len(fit) == 2:
        print("建议写入 config.py：")
        print(f'  SPEED_KF = {{"left": {fit["left"][2]:.5f}, "right": {fit["right"][2]:.5f}}}')
        print(f'  MOTOR_MIN_DUTY = {{"left": {max(0, fit["left"][1]):.3f}, "right": {max(0, fit["right"][1]):.3f}}}')
        print(f'  MOTOR_START_DUTY = {{"left": {fit["left"][0]:.2f}, "right": {fit["right"][0]:.2f}}}')
    return rows


def gyro_check(max_duty):
    """架空：电机停 / 转 各 secs 秒，比较陀螺航向漂移 → 判断电机振动 / 电磁干扰是否改变零偏。"""
    args = [a for a in sys.argv[2:] if not a.startswith("--")]
    duty = min(float(args[0]) if args else 0.4, max_duty)
    secs = float(args[1]) if len(args) > 1 else 10
    from imu import MPU9250, HeadingEstimator
    from motor import MotorDriver
    est = HeadingEstimator(MPU9250())
    print("陀螺静止标定 3 s（电机停），别碰车…")
    b, n = est.calibrate()
    print(f"  零偏 {b:+.3f} °/s，噪声 {n:.3f} °/s")
    est.start(calibrate=False)
    res = {}
    try:
        with MotorDriver(max_duty=max(duty, 0.01)) as m:
            for name, d in (("电机停", 0.0), (f"电机转 {duty:.0%}", duty), ("电机停（复查）", 0.0)):
                h0 = est.get()[0]
                t0 = time.monotonic()
                rates = []
                while time.monotonic() - t0 < secs:
                    m.set(d, d)
                    time.sleep(0.05)
                    rates.append(est.get()[1])
                    sys.stdout.write(f"\r  {name}：{time.monotonic() - t0:4.1f} s 航向漂移 {est.get()[0] - h0:+6.2f}°")
                    sys.stdout.flush()
                m.set(0, 0)
                drift = est.get()[0] - h0
                res[name] = drift
                print(f"\r  {name}：{secs:.0f} s 航向漂移 {drift:+6.2f}°（等效零偏误差 {drift / secs:+.3f} °/s）")
                time.sleep(1.0)
    finally:
        est.stop()
    names = list(res)
    off = (abs(res[names[0]]) + abs(res[names[2]])) / 2
    on = res[names[1]]
    print(f"\n电机停时平均漂移 {off:.2f}°，电机转时 {on:+.2f}°")
    if abs(on) > max(1.0, 3 * off):
        # 车身没转而读数漂 +X → 地面直行时 PID 把读数拉回 0，车真实朝相反方向转
        real = "右" if on > 0 else "左"
        print(f"结论：电机转动时陀螺零偏改变 ≈ {on / secs:+.2f} °/s。地面直行时 PID 把读数保持在 0，"
              f"车会真实地慢慢向{real}转。"
              "\n  处理：IMU 加软垫减振、远离电机和电机线；或在电机运行时重新标定零偏。")
    else:
        print("结论：电机转动不影响陀螺零偏 → 地面偏 10 cm 更可能是起步没摆正（2.7° 就偏 10 cm），"
              "或陀螺标度因子 / 万向轮问题。贴直边起步重复跑几次看偏差是否一致。")


def closed_loop(mode, max_duty):
    args = [a for a in sys.argv[2:] if not a.startswith("--")]
    est = None
    if mode in ("straight", "spin") and "--no-imu" not in sys.argv:
        from imu import MPU9250, HeadingEstimator
        est = HeadingEstimator(MPU9250())
        print("陀螺静止标定 3 s，别碰车…")
        b, n = est.calibrate()
        print(f"  零偏 {b:+.3f} °/s，噪声 {n:.3f} °/s")
        est.start(calibrate=False)
    from drive import Drive
    if mode == "step":
        v, w, secs = float(args[0]) if args else 150, 0.0, float(args[1]) if len(args) > 1 else 5
        hd = None
    elif mode == "straight":
        v, w, secs = float(args[0]) if args else 200, 0.0, float(args[1]) if len(args) > 1 else 10
        hd = est                      # None 时 Drive 用编码器航向（HEADING_ENCODER_FALLBACK）
    else:
        v, w, secs = 0.0, float(args[0]) if args else 60, float(args[1]) if len(args) > 1 else 6
        hd = est
    os.makedirs(os.path.join(ROOT, "data"), exist_ok=True)
    path = os.path.join(ROOT, "data", time.strftime(f"drive_{mode}_%Y%m%d_%H%M%S.csv"))
    tel_rows = []
    # step 只测速度环：关掉航向保持（否则没陀螺时编码器航向 PID 会改两轮目标）
    with Drive(heading_est=hd, max_duty=max_duty, heading_fallback=(mode != "step")) as d:
        h0 = est.get()[0] if est else None
        t0 = time.monotonic()
        try:
            d.set_velocity(v, w)
            last_print = 0
            while time.monotonic() - t0 < secs:
                time.sleep(1.0 / config.DRIVE_RATE_HZ)
                t = time.monotonic() - t0
                tel = d.telemetry()
                if tel:
                    tel_rows.append({"t": round(t, 3), **tel})
                if t - last_print >= 0.25 and tel:
                    last_print = t
                    hs = ""
                    if est and tel["heading"] is not None:
                        hs = f" 航向 {tel['heading'] - h0:+6.1f}°"
                    if mode == "straight" and tel.get("heading_src"):
                        hs += (f" | {tel['heading_src']} 误差 {tel['hold_err']:+5.2f}° "
                               f"I {tel['hold_i']:+5.1f} 修正 {tel['w_corr']:+5.1f}°/s")
                    print(f"{t:5.2f}s 目标 L{tel['target_l']:6.0f} R{tel['target_r']:6.0f}  "
                          f"实测 L{tel['meas_l']:6.0f} R{tel['meas_r']:6.0f} mm/s  "
                          f"占空比 L{tel['duty_l']:+.2f} R{tel['duty_r']:+.2f}{hs}")
            d.stop()
            t1 = time.monotonic()
            while time.monotonic() - t1 < 1.0:          # 减速段也记录
                time.sleep(1.0 / config.DRIVE_RATE_HZ)
                tel = d.telemetry()
                tel_rows.append({"t": round(time.monotonic() - t0, 3), **tel})
        except KeyboardInterrupt:
            print("\nCtrl-C")
        finally:
            d.emergency_stop()
            print(f"控制循环 {d.loop_count} 次，最大间隔 {d.max_loop_dt*1000:.1f} ms，"
                  f"看门狗触发 {d.motors.watchdog_trips} 次")
    if est:
        est.stop()
    if tel_rows:
        with open(path, "w", newline="") as f:
            w_ = csv.DictWriter(f, fieldnames=list(tel_rows[-1].keys()))
            w_.writeheader()
            for r in tel_rows:
                w_.writerow({k: r.get(k) for k in w_.fieldnames})
        # 稳态统计：后半段
        half = [r for r in tel_rows if secs / 2 <= r["t"] <= secs]
        if half and mode != "spin":
            for side in ("l", "r"):
                tg = sum(r[f"target_{side}"] for r in half) / len(half)
                ms = sum(r[f"meas_{side}"] for r in half) / len(half)
                if tg:
                    print(f"{'左' if side == 'l' else '右'}轮后半段：目标 {tg:.0f}，实测均值 {ms:.0f} mm/s，"
                          f"误差 {abs(ms - tg) / abs(tg) * 100:.1f}%")
        if mode == "straight":
            last = tel_rows[-1]
            sl = last["count_l"] * 3.14159265 * config.WHEEL_DIAMETER_MM / config.ENCODER_TICKS_PER_REV
            sr = last["count_r"] * 3.14159265 * config.WHEEL_DIAMETER_MM / config.ENCODER_TICKS_PER_REV
            errs = [abs(r["hold_err"]) for r in tel_rows if r.get("heading_src") and r["t"] <= secs]
            print(f"里程 左 {sl:.0f} mm 右 {sr:.0f} mm（差 {sr - sl:+.0f} mm）"
                  + (f"；航向误差最大 {max(errs):.2f}°，末段 {errs[-1]:.2f}°" if errs else ""))
        print(f"遥测 → {path}")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if not args:
        sys.exit(__doc__)
    mode = args[0]
    max_duty = min(float(opt("--max", config.MOTOR_TEST_MAX_DUTY)), config.MOTOR_MAX_DUTY)
    if mode == "ff":
        confirm(max_duty, "车轮已架空？")
        ff_sweep(max_duty)
    elif mode == "gyrocheck":
        confirm(max_duty, "车轮已架空（车身不能动）？")
        gyro_check(max_duty)
    elif mode in ("step", "straight", "spin"):
        confirm(max_duty, "车轮已架空（step / spin）或车已放在空地上（straight）？")
        closed_loop(mode, max_duty)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
