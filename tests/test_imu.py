#!/usr/bin/env python3
"""IMU 硬件测试 / 标定。

  .venv/bin/python tests/test_imu.py info          芯片、原始读数、温度
  .venv/bin/python tests/test_imu.py drift [秒]     静止漂移（默认 300 s = 验收的 5 分钟）
  .venv/bin/python tests/test_imu.py turn          标定后实时显示航向，手转 90° 看误差，Ctrl-C 结束

drift / turn 开始时会静止标定零偏，期间不要碰车。
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from imu import MPU9250, HeadingEstimator, wrap180  # noqa: E402


def info(dev):
    print(f"芯片 {dev.chip}（WHO_AM_I=0x{dev.who:02x}），地址 0x{dev.addr:02x}")
    for _ in range(5):
        r = dev.read_all()
        a, g = r["accel_g"], r["gyro_dps"]
        print(f"加速度 g ({a[0]:+.3f}, {a[1]:+.3f}, {a[2]:+.3f})  "
              f"陀螺 °/s ({g[0]:+7.2f}, {g[1]:+7.2f}, {g[2]:+7.2f})  温度 {r['temp_c']:.1f} °C")
        time.sleep(0.2)


def calib(est):
    print(f"静止标定 {est.calib_s:.0f} s，别碰车…")
    b, n = est.calibrate()
    print(f"Z 零偏 {b:+.4f} °/s，噪声 σ {n:.4f} °/s")
    if n > 0.2:
        print("⚠ 噪声偏大（静止时约 0.05–0.1），标定期间车可能在动；建议松手重跑")


def drift(est, dur):
    calib(est)
    est.start(calibrate=False)
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < dur:
            time.sleep(5)
            h, r, _ = est.get()
            print(f"{time.monotonic()-t0:5.0f}s  航向 {h:+8.3f}°  角速度 {r:+7.3f} °/s  {est.stats()}")
    except KeyboardInterrupt:
        pass
    h, _, _ = est.get()
    el = time.monotonic() - t0
    print(f"\n静止 {el:.0f} s 漂移 {h:+.3f}°（{h/el*60:+.3f} °/min）  {est.stats()}")


def turn(est):
    calib(est)
    est.start(calibrate=False)
    print("开始转动；逆时针为正。Ctrl-C 结束")
    try:
        while True:
            h, r, _ = est.get()
            print(f"\r航向 {h:+8.2f}°（回绕 {wrap180(h):+7.2f}°）  角速度 {r:+8.2f} °/s   ", end="", flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        h, _, _ = est.get()
        print(f"\n最终航向 {h:+.2f}°；与 ±90° 的差 {abs(h) - 90:+.2f}°  {est.stats()}")


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "info"
    dev = MPU9250()
    est = HeadingEstimator(dev)
    try:
        if mode == "info":
            info(dev)
        elif mode == "drift":
            drift(est, float(sys.argv[2]) if len(sys.argv) > 2 else 300)
        elif mode == "turn":
            turn(est)
        else:
            sys.exit(__doc__)
    finally:
        est.stop()
        dev.close()


if __name__ == "__main__":
    main()
