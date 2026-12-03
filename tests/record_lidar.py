#!/usr/bin/env python3
"""录制 LD19 整圈数据 + 陀螺航向，供 S1 离线建图（同时开网页实时看点云）。

用法：.venv/bin/python tests/record_lidar.py [秒数，默认 60] [--no-web] [--no-imu]
开始时先静止标定陀螺零偏 3 s，期间别碰车。
输出：data/lidar_YYYYmmdd_HHMMSS.jsonl，每行一圈：
  {"t": 相对秒, "speed": °/s, "bins": [360 个 mm], "pts": [[角度(雷达左手系), mm, 强度], ...],
   "imu": 陀螺航向°（连续，逆时针为正，起点 0）, "imu_t": 该航向的相对时刻,
   "enc": [左计数, 右计数]（单通道无方向：手持录制时一律按 +1 计，只有小车自己跑时可信）}
pts 保留原始点，以后改安装偏移 / 滤波时可重新分格。Ctrl-C 提前结束，已录部分有效。
"""
import json
import os
import sys
import time

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "src"))
from ld19 import LD19  # noqa: E402


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    dur = float(args[0]) if args else 60
    web = "--no-web" not in sys.argv
    use_imu = "--no-imu" not in sys.argv

    os.makedirs(os.path.join(ROOT, "data"), exist_ok=True)
    path = os.path.join(ROOT, "data", time.strftime("lidar_%Y%m%d_%H%M%S.jsonl"))
    est = None
    if use_imu:
        from imu import MPU9250, HeadingEstimator
        est = HeadingEstimator(MPU9250())
        print(f"陀螺静止标定 {est.calib_s:.0f} s，别碰车…")
        b, nz = est.calibrate()
        print(f"  零偏 {b:+.3f} °/s，噪声 σ {nz:.3f} °/s" + ("  ⚠ 噪声偏大，车可能在动" if nz > 0.2 else ""))
        est.start(calibrate=False)
    encs = None
    try:
        import pigpio
        from encoder import WheelEncoder
        import config
        _pi = pigpio.pi()
        if _pi.connected:
            encs = (_pi, WheelEncoder(_pi, config.ENCODER_PINS["left"]),
                    WheelEncoder(_pi, config.ENCODER_PINS["right"]))
    except Exception as e:
        print("编码器不可用:", e)
    lidar = LD19().start()
    state = None
    if web:
        import socket
        from web_viewer import SharedState, WebViewer, WEB_PORT
        state = SharedState()
        WebViewer(state).start()
        print(f"网页：http://{socket.gethostname()}.local:{WEB_PORT}")

    n = 0
    t0 = None
    last = None
    print(f"录制 {dur:.0f} s → {path}（Ctrl-C 提前结束）")
    try:
        with open(path, "w") as f:
            while True:
                time.sleep(0.01)
                if lidar.error:
                    print("雷达线程出错:", lidar.error)
                    break
                scan = lidar.get_scan()
                if scan is None or scan is last:
                    continue
                last = scan
                if t0 is None:
                    t0 = scan["t"]
                    if est is not None:
                        est.reset(0.0)
                rec = {
                    "t": round(scan["t"] - t0, 4),
                    "speed": scan["speed_deg_s"],
                    "bins": scan["bins"].tolist(),
                    "pts": [[round(a, 2), d, i] for a, d, i in scan["points"]],
                }
                if est is not None:
                    h, _, ht = est.get()
                    rec["imu"] = round(h, 3)
                    rec["imu_t"] = round(ht - t0, 4)
                if encs is not None:
                    rec["enc"] = [encs[1].count, encs[2].count]
                f.write(json.dumps(rec, separators=(",", ":")) + "\n")
                n += 1
                if state is not None:
                    state.set_scan(scan, lidar.stats())
                    state.set_rates(lidar=lidar.scan_rate_hz())
                if n % 50 == 0:
                    imu_s = f"  陀螺航向 {rec['imu']:+7.1f}°" if "imu" in rec else ""
                    print(f"  {rec['t']:6.1f} s  {n} 圈{imu_s}  {lidar.stats()}")
                if rec["t"] >= dur:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()
        if encs is not None:
            encs[1].close()
            encs[2].close()
            encs[0].stop()
        if est is not None:
            est.stop()
            print("陀螺:", est.stats())
    size = os.path.getsize(path) / 1e6
    print(f"完成：{n} 圈，{size:.1f} MB → {path}")


if __name__ == "__main__":
    main()
