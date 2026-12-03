"""A1 主程序：实时 SLAM + 网页（地图 + 遥控）+ SSH 键盘遥控 + 雷达安全过滤，安全退出。

    .venv/bin/python src/main.py                 # 启动后静止 3 s 标定陀螺
    浏览器打开启动时打印的 http://<Pi 的 IP>:8000  # 地图、位姿、雷达点、遥控面板

选项：
  --no-slam      只看雷达 + 遥控（不建图）
  --no-imu       不用陀螺（航向保持关闭，SLAM 纯扫描匹配 + 编码器）
  --no-keyboard  不读 SSH 键盘（只用网页遥控）
  --no-web       不开网页（只用 SSH 键盘）
  --record       同时录原始数据 jsonl（可用 tests/slam_offline.py --enc 回放）
  --max-duty X   占空比上限，默认 config.MAIN_MAX_DUTY
  --no-safety    关闭雷达避障（不减速、不拦截、雷达无数据也不停车）；
                 急停、网页 0.3 s 松手即停、pigpiod 看门狗仍有效。测试用，小心撞车
  --seconds N    运行 N 秒后自动退出（测试用）

线程：
  ld19（串口解包） imu（200 Hz 积分） drive（50 Hz 速度闭环 + 看门狗心跳）
  slam（每圈雷达一次） control（20 Hz：指令仲裁 → 安全过滤 → drive）
  web（Flask） keyboard（SSH 终端）  主线程：等待退出 + 状态行
退出（Ctrl-C、q、SIGTERM、SIGHUP、任一线程出错、--seconds 到时）：
  急停 → 关闭电机（删 pigpiod 看门狗脚本）→ 停各线程 → 保存地图。
  即使 Python 被 kill -9，pigpiod 内的看门狗也会在 0.5 s 内拉低电机脚。
"""
import json
import os
import signal
import sys
import threading
import time

import config


def main():
    from venv_check import ensure_venv
    ensure_venv()
    argv = sys.argv[1:]
    has = lambda f: f in argv
    secs = float(argv[argv.index("--seconds") + 1]) if has("--seconds") else None
    max_duty = float(argv[argv.index("--max-duty") + 1]) if has("--max-duty") else config.MAIN_MAX_DUTY
    max_duty = min(max_duty, config.MOTOR_MAX_DUTY)

    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    os.makedirs(os.path.join(root, "data"), exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(root, "data", f"map_{stamp}")

    stop_evt = threading.Event()
    errors = []

    def guarded(name, fn):
        """线程包装：任何异常都会让整个程序安全退出。"""
        def run():
            try:
                fn()
            except Exception as e:
                errors.append(f"{name}: {e!r}")
                stop_evt.set()
        t = threading.Thread(target=run, name=name, daemon=True)
        t.start()
        return t

    import pigpio
    from drive import Drive
    from ld19 import LD19
    from odometry import Odometry
    import safety
    from teleop import Commander, KeyboardTeleop, HELP

    # 1. 陀螺（必须静止）
    est = None
    if not has("--no-imu"):
        from imu import MPU9250, HeadingEstimator
        est = HeadingEstimator(MPU9250())
        print(f"陀螺静止标定 {est.calib_s:.0f} s，别碰车…")
        b, nz, still = est.calibrate_still()
        print(f"  零偏 {b:+.3f} °/s，噪声 σ {nz:.3f} °/s（含雷达 10 Hz 振动），0.5 s 均值相差 {est.motion_dps:.3f} °/s"
              + ("" if still else "  ⚠ 3 次都没静止，用最稳的一次；航向可能漂移较快"))
        est.start(calibrate=False)

    pi = pigpio.pi()
    if not pi.connected:
        sys.exit("连不上 pigpiod：sudo systemctl start pigpiod")
    drive = lidar = kb = None
    state = runner = None
    rec_f = None
    try:
        # 2. 驱动层（电机 + 编码器 + 50 Hz 闭环），先于一切会下指令的东西
        drive = Drive(pi=pi, heading_est=est, max_duty=max_duty)

        def on_signal(signum, frame):
            drive.emergency_stop()
            stop_evt.set()

        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, on_signal)

        # 3. 雷达、里程计、共享状态、指令
        lidar = LD19().start()
        odom = Odometry(drive.enc_l, drive.enc_r, est)
        commander = Commander()
        ctl_status = {"value": commander.status()}

        if not has("--no-web"):
            from web_viewer import SharedState, WebViewer, web_url
            state = SharedState()
            WebViewer(state, commander=commander, control_status=lambda: ctl_status["value"]).start()
            print(f"网页：{web_url()}")

        # 4. SLAM（或只看雷达）线程
        recorder = None
        if has("--record"):
            rec_path = os.path.join(root, "data", f"lidar_{stamp}.jsonl")
            rec_f = open(rec_path, "w")
            t_rec0 = [None]

            def recorder(scan, pc, pose):
                if t_rec0[0] is None:
                    t_rec0[0] = scan["t"]
                r = {"t": round(scan["t"] - t_rec0[0], 4), "speed": scan["speed_deg_s"],
                     "bins": scan["bins"].tolist(),
                     "pts": [[round(a, 2), d, i] for a, d, i in scan["points"]],
                     "enc": [drive.enc_l.count, drive.enc_r.count],
                     "pose": [round(v, 2) for v in pose], "drive": drive.telemetry()}
                if est is not None:
                    r["imu"] = round(est.get()[0], 3)
                rec_f.write(json.dumps(r, separators=(",", ":")) + "\n")
            print(f"录制原始数据 → {rec_path}")

        if not has("--no-slam"):
            from slam_main import SlamRunner
            runner = SlamRunner(lidar, odom, state, recorder=recorder)
            last_save = [time.monotonic()]

            def on_tick(r):
                if time.monotonic() - last_save[0] >= 30:
                    last_save[0] = time.monotonic()
                    r.slam.save(base)
            guarded("slam", lambda: runner.run(stop_evt, on_tick))
        elif state is not None:
            def lidar_only():
                seq = 0
                while not stop_evt.is_set():
                    if lidar.error:
                        raise RuntimeError(f"雷达线程出错：{lidar.error}")
                    scan, seq = lidar.wait_scan(seq, 0.5)
                    if scan is not None:
                        state.set_scan(scan, lidar.stats())
                        state.set_rates(lidar=lidar.scan_rate_hz())
            guarded("lidar-view", lidar_only)

        # 5. 控制循环：仲裁 → 安全 → drive
        def control_loop():
            # 普通松手：目标置 0，drive 按加速度限幅平顺减速。
            # 急停 / 雷达失明 / 朝障碍方向被拦：立即断电（不走减速斜坡，否则还会冲出几厘米）。
            period = 1.0 / config.CONTROL_RATE_HZ
            no_safety = has("--no-safety")
            NO_SAFETY_ST = {"level": "off", "msg": "避障已关闭（--no-safety）", "front_mm": None, "rear_mm": None}
            if no_safety:
                print("⚠ 避障已关闭：不会因障碍减速 / 停车，注意别撞")
            hard = False
            while not stop_evt.is_set():
                v, w, src = commander.get()
                scan = lidar.get_scan()
                age = time.monotonic() - scan["t"] if scan is not None else None
                if no_safety:
                    v2, w2, st = v, w, NO_SAFETY_ST
                else:
                    v2, w2, st = safety.limit(v, w, scan["bins"] if scan is not None else None, age)
                need_hard = commander.estopped or st["level"] in ("stop", "blind")
                if need_hard and not hard:
                    drive.emergency_stop()
                hard = need_hard
                drive.set_velocity(v2, w2)
                tel = drive.telemetry()
                ctl_status["value"] = {
                    **commander.status(), "safety": st,
                    "out_v": round(v2, 1), "out_w": round(w2, 1),
                    "drive": {k: tel.get(k) for k in ("meas_l", "meas_r", "duty_l", "duty_r")} if tel else None,
                }
                time.sleep(period)
        guarded("control", control_loop)

        # 6. SSH 键盘
        if not has("--no-keyboard"):
            def kb_status():
                c = ctl_status["value"]
                sf = c.get("safety", {})
                return (f"[键盘] 指令 v {kb.v:+5.0f} ω {kb.w:+4.0f} → 下发 v {c.get('out_v', 0):+5.0f} "
                        f"ω {c.get('out_w', 0):+4.0f}  {'急停 ' if c['estopped'] else ''}{sf.get('msg', '')}")
            kb = KeyboardTeleop(commander, on_quit=stop_evt.set, on_status=kb_status)
            if kb.start() is not None:
                print(HELP)
            else:
                kb = None
                print("stdin 不是终端，不读键盘（用网页遥控）")

        # 7. 主线程：等待退出，定时打印状态
        t0 = time.monotonic()
        last_print = 0.0
        while not stop_evt.wait(0.2):
            now = time.monotonic()
            if secs is not None and now - t0 >= secs:
                break
            if now - last_print >= 2.0:
                last_print = now
                c = ctl_status["value"]
                sf = c.get("safety", {})
                parts = [f"{now - t0:6.1f}s"]
                if runner is not None and runner.slam.traj:
                    x, y, th = runner.slam.traj[-1]
                    half = runner.slam.map_m * 500
                    parts.append(f"位姿 ({(x - half) / 1000:+.2f}, {(y - half) / 1000:+.2f}) m {th:+.0f}°")
                    parts.append(f"SLAM {runner.rate_hz():.1f} Hz")
                parts.append(f"雷达 {lidar.scan_rate_hz():.1f} Hz")
                parts.append(f"来源 {c.get('source') or '-'}{' 急停' if c['estopped'] else ''}")
                parts.append(f"下发 v {c.get('out_v', 0):+.0f} ω {c.get('out_w', 0):+.0f}")
                parts.append(f"安全 {sf.get('level', '-')}")
                line = "  ".join(parts)
                if kb is not None:
                    sys.stdout.write("\r" + line + "\x1b[K")
                    sys.stdout.flush()
                else:
                    print(line)
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()
        if drive is not None:
            drive.emergency_stop()
        if kb is not None:
            kb.stop()
        print()
        if drive is not None:
            print(f"驱动：控制循环 {drive.loop_count} 次，最大间隔 {drive.max_loop_dt * 1000:.1f} ms，"
                  f"看门狗触发 {drive.motors.watchdog_trips} 次")
            drive.close()
        if lidar is not None:
            lidar.stop()
        if est is not None:
            est.stop()
        if rec_f is not None:
            rec_f.close()
        if runner is not None and runner.frames:
            png = runner.slam.save(base)
            print(f"SLAM {runner.stats()}\n地图 → {png}（另有 _map.npz、_traj.csv）")
        for e in errors:
            print("错误:", e)
        pi.stop()


if __name__ == "__main__":
    main()
