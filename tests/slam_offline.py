#!/usr/bin/env python3
"""S1：用录好的雷达数据离线跑 BreezySLAM，输出地图 PNG。

录制里有陀螺航向（"imu" 字段）时，每帧把陀螺转角作为 pose_change=(0, dθ, dt) 传给 SLAM；
没有或加 --no-imu 时为纯扫描匹配。

用法：
  .venv/bin/python tests/slam_offline.py data/lidar_xxx.jsonl            尽快跑完，存图
  .venv/bin/python tests/slam_offline.py data/lidar_xxx.jsonl --web      按原速回放到网页（SLAM 模式）
选项：--seed N      随机种子（RMHC 搜索有随机性，固定后可复现）
      --mask A:B    屏蔽车体系 A°–B° 扇区（如手持录制时人体挡住的方向），可重复
      --no-imu      不用陀螺，纯扫描匹配（对比用）
      --enc         用编码器位移作 dxy（O1 里程计；只对小车自己跑的录制有意义）
      --no-deskew   不按运动对每圈去畸变（对比用；默认按 config.SLAM_DESKEW）

输出：data/lidar_xxx_map.png（y 朝上，绿 = 轨迹，蓝 = 末位姿）与位姿 CSV。
"""
import json
import os
import sys
import time

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "src"))
import config  # noqa: E402
from slam_main import Slam  # noqa: E402


def opt(name, default=None):
    if name in sys.argv:
        i = sys.argv.index(name)
        return sys.argv[i + 1]
    return default


def main():
    files = [a for a in sys.argv[1:] if a.endswith(".jsonl")]
    if not files:
        sys.exit(__doc__)
    path = files[0]
    web = "--web" in sys.argv
    seed = int(opt("--seed", "1"))
    no_imu = "--no-imu" in sys.argv
    use_enc = "--enc" in sys.argv
    if "--no-deskew" in sys.argv:
        config.SLAM_DESKEW = False
    masks = [tuple(int(v) for v in sys.argv[i + 1].split(":"))
             for i, a in enumerate(sys.argv) if a == "--mask"]

    scans = []
    with open(path) as f:
        for line in f:
            r = json.loads(line)
            bins = r["bins"]
            pts = r.get("pts")
            for a, b in masks:
                for j in range(a, b + 1):
                    bins[j % 360] = 0
                if pts is not None:      # 车体角 = 偏航 − 雷达角
                    pts = [p for p in pts
                           if (round(config.LIDAR_YAW_OFFSET_DEG - p[0]) - a) % 360 > (b - a) % 360]
            scans.append((r["t"], bins, pts, None if no_imu else r.get("imu"),
                          r.get("enc") if use_enc else None))
    use_imu = scans[0][3] is not None
    if use_enc and scans[0][4] is None:
        sys.exit("录制里没有编码器数据（enc 字段）")
    odo = None
    if use_enc:
        from odometry import OdomCore
        odo = OdomCore(heading_source="gyro" if use_imu else "encoder")
    print(f"读入 {len(scans)} 圈，时长 {scans[-1][0]:.1f} s，" + ("用陀螺 dθ" if use_imu else "纯扫描匹配") + ("，编码器 dxy" if use_enc else ""))

    slam = Slam(seed=seed)
    state = None
    if web:
        from web_viewer import SharedState, WebViewer, web_url
        state = SharedState()
        WebViewer(state).start()
        print(f"网页：{web_url()}（按原速回放）")

    t_wall0 = time.monotonic()
    last_map = 0.0
    try:
        prev = None
        for k, (t, bins, pts, imu_h, enc) in enumerate(scans):
            if web:
                delay = t - (time.monotonic() - t_wall0)
                if delay > 0:
                    time.sleep(delay)
            pc = None
            if odo is not None:
                pc = odo.step(enc[0], enc[1], imu_h, t)
                if k == 0:
                    pc = None
            elif use_imu and prev is not None:
                pc = (0.0, imu_h - prev[1], t - prev[0])
            prev = (t, imu_h)
            x, y, th = slam.update(bins, pc, points=pts)
            if state is not None:
                if pts is not None:
                    state.set_scan({"points": [tuple(p) for p in pts], "n_points": len(pts),
                                    "speed_deg_s": 3600, "t": time.monotonic()})
                state.set_pose(x, y, th)
                state.set_rates(slam=slam.updates / max(1e-6, time.monotonic() - t_wall0))
                if time.monotonic() - last_map > 0.5:
                    state.set_map(slam.get_map(), slam.map_px, slam.map_m)
                    last_map = time.monotonic()
            if (k + 1) % 100 == 0:
                print(f"  {k+1:5d}/{len(scans)}  位姿 ({x/1000:6.3f}, {y/1000:6.3f}) m  {th:+7.1f}°")
    except KeyboardInterrupt:
        pass

    n = slam.updates
    per = slam.update_time_s / max(1, n) * 1000
    print(f"\nSLAM {n} 帧，每帧 {per:.1f} ms（上限约 {1000/per:.0f} Hz）")
    x0, y0, th0 = slam.traj[0]
    x1, y1, th1 = slam.traj[-1]
    print(f"起点 ({x0/1000:.3f}, {y0/1000:.3f}) m {th0:+.1f}°   终点 ({x1/1000:.3f}, {y1/1000:.3f}) m {th1:+.1f}°")
    print(f"起终点距离 {((x1-x0)**2+(y1-y0)**2)**0.5:.0f} mm，航向差 {th1-th0:+.1f}°")
    if use_imu:
        d = [th - sc[3] for sc, (_, _, th) in zip(scans, slam.traj)]
        print(f"SLAM θ − 陀螺航向：末帧 {d[-1]:+.1f}°，全程最大 |差| {max(abs(v) for v in d):.1f}°")

    base = (os.path.splitext(path)[0] + ("_mask" if masks else "") + ("_noimu" if no_imu else "")
            + ("_enc" if use_enc else "") + ("" if config.SLAM_DESKEW else "_nodeskew"))
    png = slam.save_png(base + "_map.png")
    with open(base + "_poses.csv", "w") as f:
        f.write("t,x_mm,y_mm,theta_deg,imu_deg\n")
        for (t, _, _, ih, _), (x, y, th) in zip(scans, slam.traj):
            f.write(f"{t},{x:.1f},{y:.1f},{th:.2f},{'' if ih is None else ih}\n")
    print(f"地图 → {png}\n位姿 → {base}_poses.csv")

    if web:
        state.set_map(slam.get_map(), slam.map_px, slam.map_m)
        print("回放结束，网页保留最终地图；Ctrl-C 退出")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
