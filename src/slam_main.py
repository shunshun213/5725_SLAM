"""BreezySLAM 封装（S1 离线建图与 S2 实时 SLAM 共用）。

扫描格式转换：
  ld19 输出 bins[j] = 车体右手系 j°（0 = 正前方，逆时针为正），0 = 无效。
  BreezySLAM 第 i 格的角度是 −180° + i·360/359（见 coreslam.c scan_update_xy），
  所以 breezy[i] = bins[floor(−180 + i·360/359) mod 360]（丢 179°，见 _breezy_index_map）。
  无效格不能传 0：BreezySLAM 把 0 当作“该方向无障碍”，会沿整条射线清空地图；
  改传 1 mm（< hole_width/2），BreezySLAM 会直接跳过该格，地图保持未知。

世界系：BreezySLAM 位姿 (x_mm, y_mm, θ°)，起点在地图中心、θ=0 朝 +x；
地图 bytes 第 row 行第 col 列对应 (x = col, y = row)（像素）。显示时上下翻转得 y 朝上。
"""
import time

import numpy as np

import config

SCAN_SIZE = 360
INVALID_MM = 1


def _breezy_index_map(n=SCAN_SIZE):
    # 360 格跨 360·360/359°，必有一格雷达数据用不上。取 floor 时第 i 格 → (i − 180)°，
    # 只有最后一格 → 180°：丢的是 179°（正后方），正前方 0° 保留。用 rint 会丢 0°。
    ang = -180.0 + np.arange(n) * 360.0 / (n - 1)
    return np.floor(ang + 1e-9).astype(np.int64) % 360


BREEZY_IDX = _breezy_index_map()


def bins_to_breezy(bins):
    """360 格车体系距离（mm，0 无效）→ BreezySLAM 扫描列表（int）。"""
    b = np.asarray(bins, dtype=np.int64)[BREEZY_IDX]
    b[b <= 0] = INVALID_MM
    return b.tolist()


def deskew_bins(points, dxy_mm, dtheta_deg, frac_of_frame=1.0, yaw_offset_deg=None):
    """按扫描期间的运动把一圈原始点校正到“扫描结束时刻”的车体系，返回 360 格 bins。

    LD19 一圈 0.1 s，点按雷达原生角 0→360° 依次测得（ScanBuilder 在回绕处切圈），
    所以第 i 点距离圈末的时间比例 = 1 − angle_lh/360。假设这一帧内匀速：
      该点时刻到圈末，车又转了 Δθ_i = dθ·(1 − f)·k、又前进了 Δs_i = dxy·(1 − f)·k，
      k = frac_of_frame（一圈时长 / 这帧里程计 dt，跳帧时 < 1）。
    该点在圈末车体系中的坐标 = 平移(−Δs_i 沿中点航向) + 旋转(−Δθ_i)·原坐标。
    不校正时，原地以 90 °/s 转动，一圈首尾点相差 9°，墙会被扫成弧线、扫描匹配给出错误航向。
    """
    import ld19
    if yaw_offset_deg is None:
        yaw_offset_deg = config.LIDAR_YAW_OFFSET_DEG
    if not len(points):
        return np.zeros(360, dtype=np.int32)
    a = np.asarray(points, dtype=np.float64)
    ang, dist = a[:, 0], a[:, 1]
    ok = (dist >= ld19.MIN_RANGE_MM) & (dist <= ld19.MAX_RANGE_MM)
    ang, dist = ang[ok], dist[ok]
    rem = (1.0 - ang / 360.0) * frac_of_frame          # 距圈末的剩余比例
    dth = np.radians(dtheta_deg) * rem
    ds = dxy_mm * rem
    phi = np.radians(yaw_offset_deg - ang)             # 测量时刻的车体角
    # 测量时刻车体在圈末车体系中的位姿：航向 −dth，位置 −ds 沿中点航向 −dth/2
    px = -ds * np.cos(-0.5 * dth) + dist * np.cos(phi - dth)
    py = -ds * np.sin(-0.5 * dth) + dist * np.sin(phi - dth)
    r = np.hypot(px, py)
    idx = np.rint(np.degrees(np.arctan2(py, px))).astype(np.int64) % 360
    bins = np.full(360, np.iinfo(np.int64).max, dtype=np.int64)
    np.minimum.at(bins, idx, np.rint(r).astype(np.int64))
    bins[bins == np.iinfo(np.int64).max] = 0
    return bins.astype(np.int32)


def make_laser():
    from breezyslam.sensors import Laser
    return Laser(SCAN_SIZE, 10, 360, 12000, 0, config.LIDAR_OFFSET_MM)


class Slam:
    def __init__(self, map_px=None, map_m=None, seed=None):
        from breezyslam.algorithms import RMHC_SLAM
        self.map_px = map_px or config.SLAM_MAP_SIZE_PIXELS
        self.map_m = map_m or config.SLAM_MAP_SIZE_M
        self.slam = RMHC_SLAM(
            make_laser(), self.map_px, self.map_m,
            map_quality=config.SLAM_MAP_QUALITY,
            hole_width_mm=config.SLAM_HOLE_WIDTH_MM,
            random_seed=seed,
            sigma_xy_mm=config.SLAM_SIGMA_XY_MM,
            sigma_theta_degrees=config.SLAM_SIGMA_THETA_DEG,
            max_search_iter=config.SLAM_MAX_SEARCH_ITER,
        )
        self.mapbytes = bytearray(self.map_px * self.map_px)
        self.traj = []
        self.last_bins = None
        self.updates = 0
        self.update_time_s = 0.0

    def update(self, bins, pose_change=None, points=None, scan_period_s=0.1):
        """points：这一圈的原始点（ld19 左手系），给了且有 pose_change 时先按运动去畸变（deskew_bins）。
        pose_change = (dxy_mm, dtheta_deg, dt_s)，来自里程计；None = 纯扫描匹配。返回位姿。

        传给 BreezySLAM 时把 dt 置 0：dt > 0 会触发它的扫描畸变修正，而它假设扫描按格序
        （逆时针、从 −180° 开始）进行；LD19 是顺时针扫、起点在雷达 0°，修正方向相反，
        反而放大畸变。实测（S1 原地转动录制）：dt>0 末航向误差 −3.6°/−4.8°，dt=0 为 −1.1°/0.0°。
        dt=0 时 BreezySLAM 只关掉畸变修正，dxy / dθ 仍用于位姿预测。
        改为自己做：传入 points 时由 deskew_bins 按里程计（陀螺 dθ + 编码器 dxy）校正。
        """
        t0 = time.perf_counter()
        if pose_change is not None:
            if points is not None and config.SLAM_DESKEW:
                dt = pose_change[2]
                k = min(1.0, scan_period_s / dt) if dt > 0 else 1.0
                bins = deskew_bins(points, pose_change[0], pose_change[1], k)
            pose_change = (pose_change[0], pose_change[1], 0.0)
        self.last_bins = np.asarray(bins)
        self.slam.update(bins_to_breezy(bins), pose_change)
        self.update_time_s += time.perf_counter() - t0
        self.updates += 1
        pose = self.slam.getpos()
        self.traj.append(pose)
        return pose

    def get_map(self):
        self.slam.getmap(self.mapbytes)
        return self.mapbytes

    def mm_per_px(self):
        return self.map_m * 1000.0 / self.map_px

    def save_png(self, path, draw_traj=True):
        """保存地图 PNG（y 朝上），叠加轨迹（绿）、最后一圈雷达点（红）与当前位姿（蓝）。"""
        from PIL import Image, ImageDraw
        n = self.map_px
        img = Image.frombuffer("L", (n, n), bytes(self.get_map()), "raw", "L", 0, 1).convert("RGB")
        img = img.transpose(Image.FLIP_TOP_BOTTOM)
        d = ImageDraw.Draw(img)
        k = 1.0 / self.mm_per_px()
        to_px = lambda x, y: (x * k, n - 1 - y * k)
        if draw_traj and len(self.traj) > 1:
            d.line([to_px(x, y) for x, y, _ in self.traj], fill=(45, 164, 78), width=2)
        if self.traj and self.last_bins is not None:
            # 最后一圈雷达点（车体系 bins 第 j 格 = j°）按末位姿变换到世界系，红色叠加
            x, y, th = self.traj[-1]
            b = self.last_bins
            j = np.nonzero(b > 0)[0]
            a = np.radians(th + j)
            for X, Y in zip(x + b[j] * np.cos(a), y + b[j] * np.sin(a)):
                px, py = to_px(X, Y)
                d.rectangle([px - 1, py - 1, px + 1, py + 1], fill=(220, 30, 60))
        if self.traj:
            x, y, th = self.traj[-1]
            cx, cy = to_px(x, y)
            r = 8
            a = np.radians(th)
            tip = (cx + r * np.cos(a), cy - r * np.sin(a))
            d.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], outline=(31, 111, 235), width=2)
            d.line([(cx, cy), tip], fill=(31, 111, 235), width=2)
        img.save(path)
        return path

    def save(self, base):
        """保存 base_map.png、base_map.npz（地图字节 + 参数 + 轨迹，可重新加载）、base_traj.csv。"""
        png = self.save_png(base + "_map.png")
        m = np.frombuffer(bytes(self.get_map()), dtype=np.uint8).reshape(self.map_px, self.map_px)
        np.savez_compressed(base + "_map.npz", map=m, map_px=self.map_px, map_m=self.map_m,
                            traj=np.array(self.traj, dtype=np.float64))
        with open(base + "_traj.csv", "w") as f:
            f.write("x_mm,y_mm,theta_deg\n")
            for x, y, th in self.traj:
                f.write(f"{x:.1f},{y:.1f},{th:.2f}\n")
        return png


# ---------------------------------------------------------------------------
# S2：实时 SLAM
# ---------------------------------------------------------------------------

class SlamRunner:
    """把 LD19、里程计、BreezySLAM、网页共享状态串起来。

    每来一圈雷达：odom.update() → Slam.update(bins, pose_change) → 发布位姿 / 点；
    地图每 MAP_PUBLISH_S 发布一次给网页（PNG 编码在网页线程做）。
    本类不碰电机；A1 主程序里 Drive 与它共用同一对编码器即可（方向由 Drive 设置）。
    """

    MAP_PUBLISH_S = 0.5

    def __init__(self, lidar, odom=None, state=None, slam=None, recorder=None):
        self.lidar = lidar
        self.odom = odom
        self.state = state
        self.slam = slam or Slam()
        self.recorder = recorder
        self.frames = 0
        self.skipped = 0                # 处理不过来时跳过的圈数
        self.latency_max_ms = 0.0       # 一圈到手 → SLAM 更新完成
        self._seq = 0
        self._last_map_pub = 0.0
        self._t_start = None
        self._frame_times = []

    def step(self, scan):
        t_now = time.monotonic()
        pc = self.odom.update() if self.odom is not None else None
        if pc is not None and self.frames == 0:
            pc = None                   # 第一帧里程计只是建立基准
        sp = scan.get("speed_deg_s") or 0
        pose = self.slam.update(scan["bins"], pc, points=scan.get("points"),
                                scan_period_s=360.0 / sp if sp > 0 else 0.1)
        self.frames += 1
        t_done = time.monotonic()
        self.latency_max_ms = max(self.latency_max_ms, (t_done - scan["t"]) * 1000)
        self._frame_times.append(t_done)
        if len(self._frame_times) > 30:
            del self._frame_times[0]
        if self.state is not None:
            st = self.state
            st.set_scan(scan, self.lidar.stats())
            st.set_pose(*pose)
            st.set_rates(slam=self.rate_hz(), lidar=self.lidar.scan_rate_hz())
            if self.odom is not None:
                st.extra["odom_pose"] = [round(v, 1) for v in self.odom.pose()]
            if t_done - self._last_map_pub >= self.MAP_PUBLISH_S:
                st.set_map(self.slam.get_map(), self.slam.map_px, self.slam.map_m)
                self._last_map_pub = t_done
        if self.recorder is not None:
            self.recorder(scan, pc, pose)
        return pose

    def rate_hz(self):
        t = self._frame_times
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) >= 2 and t[-1] > t[0] else 0.0

    def run(self, stop_evt, on_tick=None):
        """阻塞循环，直到 stop_evt 置位。on_tick(runner) 每帧后调用（打印 / 自动保存）。"""
        self._t_start = time.monotonic()
        while not stop_evt.is_set():
            if self.lidar.error:
                raise RuntimeError(f"雷达线程出错：{self.lidar.error}")
            scan, seq = self.lidar.wait_scan(self._seq, timeout=0.5)
            if scan is None:
                continue
            if seq > self._seq + 1 and self._seq:
                self.skipped += seq - self._seq - 1
            self._seq = seq
            self.step(scan)
            if on_tick is not None:
                on_tick(self)

    def stats(self):
        s = self.slam
        return {
            "frames": self.frames,
            "slam_hz": round(self.rate_hz(), 2),
            "skipped": self.skipped,
            "update_ms": round(s.update_time_s / max(1, s.updates) * 1000, 1),
            "latency_max_ms": round(self.latency_max_ms, 1),
        }


def main():
    """S2 实时 SLAM（不驱动电机）。

    用法：.venv/bin/python src/slam_main.py [--no-web] [--no-imu] [--no-enc] [--record] [--seconds N]
      启动时静止 3 s 标定陀螺；之后可以手推 / 原地转动小车，浏览器实时看地图。
      Ctrl-C / SIGTERM 退出时保存 data/map_<时间>_map.png / .npz / _traj.csv；每 30 s 自动保存一次。
      --no-enc：手推时编码器方向未知（单通道），建议手推且有倒退时关掉；车静止 / 原地转时无影响。
      --record：同时把原始数据写成 jsonl（同 tests/record_lidar.py 格式），可用 tests/slam_offline.py 回放。
    """
    import json
    import os
    import signal
    import sys
    import threading

    from venv_check import ensure_venv
    ensure_venv()
    argv = sys.argv[1:]
    secs = float(argv[argv.index("--seconds") + 1]) if "--seconds" in argv else None
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    os.makedirs(os.path.join(root, "data"), exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(root, "data", f"map_{stamp}")

    stop_evt = threading.Event()

    def on_signal(signum, frame):
        stop_evt.set()

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGHUP, on_signal)

    from ld19 import LD19
    est = pi = enc_l = enc_r = None
    if "--no-imu" not in argv:
        from imu import MPU9250, HeadingEstimator
        est = HeadingEstimator(MPU9250())
        print(f"陀螺静止标定 {est.calib_s:.0f} s，别碰车…")
        b, nz, still = est.calibrate_still()
        print(f"  零偏 {b:+.3f} °/s，噪声 σ {nz:.3f} °/s（含雷达 10 Hz 振动），0.5 s 均值相差 {est.motion_dps:.3f} °/s"
              + ("" if still else "  ⚠ 3 次都没静止，用最稳的一次；航向可能漂移较快"))
        est.start(calibrate=False)
    if "--no-enc" not in argv:
        import pigpio
        from encoder import WheelEncoder
        pi = pigpio.pi()
        if pi.connected:
            enc_l = WheelEncoder(pi, config.ENCODER_PINS["left"])
            enc_r = WheelEncoder(pi, config.ENCODER_PINS["right"])
        else:
            print("pigpiod 不可用，不用编码器")
            pi = None
    odom = None
    if enc_l is not None or est is not None:
        from odometry import Odometry, OdomCore
        if enc_l is not None:
            odom = Odometry(enc_l, enc_r, est)
        else:
            # 只有陀螺：位移为 0，只给 dθ
            class _GyroOnly:
                def __init__(self, est):
                    self.est, self.core = est, OdomCore(heading_source="gyro")
                def update(self):
                    return self.core.step(0, 0, self.est.get()[0], time.monotonic())
                def pose(self):
                    return self.core.pose()
            odom = _GyroOnly(est)

    state = None
    if "--no-web" not in argv:
        from web_viewer import SharedState, WebViewer, web_url
        state = SharedState()
        WebViewer(state).start()
        print(f"网页：{web_url()}")

    rec_f = None
    recorder = None
    if "--record" in argv:
        rec_path = os.path.join(root, "data", f"lidar_{stamp}.jsonl")
        rec_f = open(rec_path, "w")
        t_rec0 = [None]

        def recorder(scan, pc, pose):
            if t_rec0[0] is None:
                t_rec0[0] = scan["t"]
            r = {"t": round(scan["t"] - t_rec0[0], 4), "speed": scan["speed_deg_s"],
                 "bins": scan["bins"].tolist(),
                 "pts": [[round(a, 2), d, i] for a, d, i in scan["points"]],
                 "pose": [round(v, 2) for v in pose]}
            if est is not None:
                r["imu"] = round(est.get()[0], 3)
            if enc_l is not None:
                r["enc"] = [enc_l.count, enc_r.count]
            rec_f.write(json.dumps(r, separators=(",", ":")) + "\n")
        print(f"同时录制原始数据 → {rec_path}")

    lidar = LD19().start()
    runner = SlamRunner(lidar, odom, state, recorder=recorder)
    t0 = time.monotonic()
    last = {"print": t0, "save": t0}

    def on_tick(r):
        now = time.monotonic()
        if secs is not None and now - t0 >= secs:
            stop_evt.set()
        if now - last["print"] >= 2.0:
            last["print"] = now
            x, y, th = r.slam.traj[-1]
            extra = ""
            if est is not None:
                extra += f"  陀螺 {est.get()[0]:+7.1f}°"
            if enc_l is not None:
                extra += f"  编码器 L{enc_l.count} R{enc_r.count}"
            print(f"{now - t0:6.1f}s  位姿 ({(x - r.slam.map_m * 500) / 1000:+6.2f}, "
                  f"{(y - r.slam.map_m * 500) / 1000:+6.2f}) m {th:+7.1f}°{extra}  {r.stats()}")
        if now - last["save"] >= 30.0:
            last["save"] = now
            r.slam.save(base)

    print("SLAM 运行中，Ctrl-C 结束并保存地图")
    try:
        runner.run(stop_evt, on_tick)
    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()
        if est is not None:
            est.stop()
        if enc_l is not None:
            enc_l.close()
            enc_r.close()
        if pi is not None:
            pi.stop()
        if rec_f is not None:
            rec_f.close()
        if runner.frames:
            png = runner.slam.save(base)
            print(f"\n{runner.stats()}\n地图 → {png}（另有 _map.npz、_traj.csv）")


if __name__ == "__main__":
    main()
