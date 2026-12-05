#!/usr/bin/env python3
"""陀螺标度因子转圈标定（结果填 config.IMU_GYRO_SCALE），顺带给出有效轮距参考值。

原理：真实转角 = 360°·N + δ。δ 是转圈前后两次静止扫描之间的剩余角，由雷达 ICP 求得，精度约 0.1°，
不需要贴直边对齐。N = round((陀螺读数 − δ) / 360)。标度因子 = 真实转角 / 陀螺读数
（标定时强制 scale = 1，算出的是绝对值，直接填进 config）。转 5 圈 = 1800°，0.1° 的误差只占 0.006%。

用法：
  .venv/bin/python tests/calib_gyro.py                 电机原地转：逆时针 5 圈、顺时针 5 圈各一次
  .venv/bin/python tests/calib_gyro.py --hand          不开电机，手拿着车转（转完放回原地附近）
选项：--turns N    每次转几圈（默认 5）
      --speed W    电机模式角速度 °/s（默认 90，≤ DRIVE_MAX_W_DEG_S）
      --dir ccw|cw|both   电机模式方向（默认 both）
      --write      把结果写进 src/config.py 的 IMU_GYRO_SCALE
      --yes        电机模式不再询问确认

电机模式：车放地上，周围 0.5 m 无障碍，人站开 1 m 以外（人也会出现在扫描里）。Ctrl-C 随时停车。
"""
import os
import re
import sys
import time

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "src"))
import config  # noqa: E402

PROFILE_RES_DEG = 0.5
STILL_SCANS = 15                 # 每次静止测量取 1.5 s 的扫描


# ---------------------------------------------------------------------------
# 纯逻辑（tests/test_calib_gyro_logic.py 覆盖）
# ---------------------------------------------------------------------------

def scans_to_profile(scans_points, yaw_offset_deg=None, res=PROFILE_RES_DEG, min_frac=0.5):
    """多圈静止扫描（每圈为 ld19 原始点列表）→ 车体系角度剖面 (dist, ang)，各长 360/res。
    每格取每圈最近点，再对各圈取中位数（距离与该点的真实角度都取，不用格中心角，免得量化偏差）。
    NaN = 无数据或少于 min_frac 的圈有数据。"""
    if yaw_offset_deg is None:
        yaw_offset_deg = config.LIDAR_YAW_OFFSET_DEG
    n = int(round(360 / res))
    centers = (np.arange(n) + 0.5) * res
    per_d = np.full((len(scans_points), n), np.nan)
    per_a = np.full((len(scans_points), n), np.nan)
    for k, pts in enumerate(scans_points):
        a = np.asarray(pts, dtype=np.float64)
        if not len(a):
            continue
        a = a[(a[:, 1] >= 150) & (a[:, 1] <= 11000)]
        ang = (yaw_offset_deg - a[:, 0]) % 360
        idx = np.floor(ang / res).astype(int) % n
        order = np.lexsort((a[:, 1], idx))              # 每格内按距离升序，取第一个
        first = np.ones(len(order), bool)
        first[1:] = idx[order][1:] != idx[order][:-1]
        sel = order[first]
        per_d[k, idx[sel]] = a[sel, 1]
        # 角度存成相对格中心的偏移，避免 0/360 处取中位数出错
        per_a[k, idx[sel]] = (ang[sel] - centers[idx[sel]] + 180) % 360 - 180
    valid = np.sum(~np.isnan(per_d), axis=0) >= max(1, int(min_frac * len(scans_points)))
    dist = np.full(n, np.nan)
    angle = np.full(n, np.nan)
    if valid.any():
        dist[valid] = np.nanmedian(per_d[:, valid], axis=0)
        angle[valid] = centers[valid] + np.nanmedian(per_a[:, valid], axis=0)
    return dist, angle


def profile_xy(prof):
    dist, ang = prof
    ok = ~np.isnan(dist)
    a = np.radians(ang[ok])
    return np.stack([dist[ok] * np.cos(a), dist[ok] * np.sin(a)], axis=1)


def coarse_rotation(prof_a, prof_b, max_deg=60, res=PROFILE_RES_DEG):
    """剖面循环相关：返回 δ（°），使 b 车体系转 δ 后与 a 对齐（车在 a→b 之间多逆时针转了 δ）。
    物体在 b 里的车体角 = a 里的角 − δ，所以把 b 往正方向挪 δ 与 a 比。"""
    best = (np.inf, 0.0)
    for k in range(-int(max_deg / res), int(max_deg / res) + 1):
        bb = np.roll(prof_b, k)
        ok = ~np.isnan(prof_a) & ~np.isnan(bb)
        if ok.sum() < 50:
            continue
        err = np.median(np.abs(prof_a[ok] - bb[ok]))
        if err < best[0]:
            best = (err, k * res)
    return best[1]


def _nn(src, dst):
    """src 每点在 dst 中的最近点下标与距离（暴力分块，几百点够快）。"""
    idx = np.empty(len(src), dtype=int)
    dist = np.empty(len(src))
    for s in range(0, len(src), 256):
        d2 = ((src[s:s + 256, None, :] - dst[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1)
        idx[s:s + 256] = j
        dist[s:s + 256] = np.sqrt(d2[np.arange(len(j)), j])
    return idx, dist


def line_normals(xy, max_gap_mm=150):
    """按角度顺序排列的点 → 每点的单位法向（用前后各 2 点拟合方向）；跳变边缘处为 NaN。"""
    n = len(xy)
    prev, nxt = np.roll(xy, 2, axis=0), np.roll(xy, -2, axis=0)
    tang = nxt - prev
    gap = np.maximum(np.linalg.norm(xy - prev, axis=1), np.linalg.norm(nxt - xy, axis=1))
    L = np.linalg.norm(tang, axis=1)
    nrm = np.stack([-tang[:, 1], tang[:, 0]], axis=1) / np.maximum(L, 1e-9)[:, None]
    bad = (gap > max_gap_mm) | (L < 1e-6)
    nrm[bad] = np.nan
    return nrm


def icp_rotation(xy_a, xy_b, init_deg=0.0, iters=50, keep=0.8, max_dist_mm=300):
    """点到线 ICP，求 (δ°, t, rms)：R(δ)·b + t ≈ a（a 的点按角度顺序，用来估法向）。
    点到点 ICP 在两次扫描采样位置不同时有约 0.2° 偏差，点到线没有。去掉最远的 (1 − keep) 点抗人 / 动态物体。"""
    na = line_normals(xy_a)
    good = ~np.isnan(na[:, 0])
    A, NA = xy_a[good], na[good]
    th = np.radians(init_deg)
    t = np.zeros(2)
    rms = np.inf
    for _ in range(iters):
        c, s = np.cos(th), np.sin(th)
        bb = xy_b @ np.array([[c, s], [-s, c]]) + t
        j, d = _nn(bb, A)
        m = d <= min(max_dist_mm, np.quantile(d, keep))
        if m.sum() < 30:
            break
        p, q, nq = bb[m], A[j[m]], NA[j[m]]
        r = np.sum((p - q) * nq, axis=1)                 # 点到线距离
        # 线性化：绕原点小角 dθ + 平移 dt：r + nq·(dθ·[−py, px] + dt) = 0
        J = np.stack([nq[:, 0] * -p[:, 1] + nq[:, 1] * p[:, 0], nq[:, 0], nq[:, 1]], axis=1)
        x = np.linalg.lstsq(J, -r, rcond=None)[0]
        dth, dt = x[0], x[1:]
        c2, s2 = np.cos(dth), np.sin(dth)
        th += dth
        t = t @ np.array([[c2, s2], [-s2, c2]]) + dt     # 新变换 = R(dθ)·(R b + t) + dt
        rms = float(np.sqrt(np.mean(r ** 2)))
        if abs(dth) < 1e-7 and np.linalg.norm(dt) < 0.01:
            break
    return float(np.degrees(th)), t, rms


def residual_angle(prof_a, prof_b):
    """静止剖面 a（转前）、b（转后）→ (δ°, 平移 mm, ICP rms mm)。"""
    init = coarse_rotation(prof_a[0], prof_b[0])
    d, t, rms = icp_rotation(profile_xy(prof_a), profile_xy(prof_b), init)
    return d, float(np.linalg.norm(t)), rms


def true_rotation(gyro_deg, delta_deg):
    """陀螺读数 + 雷达剩余角 → 真实转角（°）。陀螺误差须 < 180°（转 10 圈也只需 < 5%）。"""
    n = round((gyro_deg - delta_deg) / 360.0)
    return 360.0 * n + delta_deg


def write_config_scale(scale, path=None):
    path = path or os.path.join(ROOT, "src", "config.py")
    src = open(path).read()
    stamp = time.strftime("%Y-%m-%d")
    new, k = re.subn(r"^IMU_GYRO_SCALE = .*$",
                     f"IMU_GYRO_SCALE = {scale:.5f}     # 实转 / 读数，tests/calib_gyro.py 雷达参考标定（{stamp}）",
                     src, flags=re.M)
    if k != 1:
        raise RuntimeError("config.py 里没找到唯一的 IMU_GYRO_SCALE 行")
    open(path, "w").write(new)


# ---------------------------------------------------------------------------
# 硬件流程
# ---------------------------------------------------------------------------

def still_profile(lidar, n=STILL_SCANS):
    seq = lidar.scan_count
    pts = []
    t_end = time.monotonic() + n * 0.1 * 3
    while len(pts) < n and time.monotonic() < t_end:
        scan, seq = lidar.wait_scan(seq, timeout=0.5)
        if scan is not None:
            pts.append(scan["points"])
    if len(pts) < n // 2:
        raise RuntimeError("雷达没数据")
    return scans_to_profile(pts)


def wait_still(est, rate_dps=1.0, hold_s=1.0, timeout_s=8.0):
    t0 = time.monotonic()
    calm = None
    while time.monotonic() - t0 < timeout_s:
        r = abs(est.get()[1])
        now = time.monotonic()
        if r < rate_dps:
            calm = calm or now
            if now - calm >= hold_s:
                return True
        else:
            calm = None
        time.sleep(0.02)
    return False


def measure(label, est, lidar, prof0, h0, extra=None):
    """转完后：静止剖面 + 陀螺读数 → 一次结果 dict。"""
    if not wait_still(est):
        print("  ⚠ 车没完全静止（陀螺 > 1 °/s），结果可能偏差")
    prof1 = still_profile(lidar)
    h1 = est.get()[0]
    gyro = h1 - h0
    d, tr, rms = residual_angle(prof0, prof1)
    true = true_rotation(gyro, d)
    res = {"label": label, "gyro": gyro, "delta": d, "true": true, "scale": true / gyro,
           "shift_mm": tr, "rms": rms, "prof1": prof1, "h1": h1}
    if extra:
        res.update(extra)
    flag = "" if rms < 40 else "  ⚠ ICP 残差大：扫描对不齐，可能有人走动 / 车被挪远"
    print(f"  {label}：陀螺 {gyro:+9.2f}°  雷达剩余角 {d:+6.2f}°  → 实转 {true:+9.2f}°  "
          f"scale = {true / gyro:.5f}   （车心偏移 {tr:.0f} mm，ICP rms {rms:.0f} mm）{flag}")
    return res


def spin(drive, est, target_deg, speed, timeout_s):
    """原地转到陀螺读数达到 target_deg（带符号）附近停。返回是否正常完成。"""
    h0 = est.get()[0]
    sign = 1 if target_deg > 0 else -1
    stop_at = abs(target_deg) - speed * 0.25      # 预留减速量；停不准没关系，剩余角靠雷达
    t0 = last_print = time.monotonic()
    last_h, last_move = h0, t0
    drive.set_velocity(0, sign * speed)
    while True:
        h = est.get()[0]
        done = abs(h - h0)
        now = time.monotonic()
        if done >= stop_at:
            break
        if abs(h - last_h) > 5:
            last_h, last_move = h, now
        if now - last_move > 2.0:
            print("\n  ⚠ 2 s 没转动（堵转 / 电池没电？），停车")
            drive.stop()
            return False
        if now - t0 > timeout_s:
            print("\n  ⚠ 超时，停车")
            drive.stop()
            return False
        if now - last_print > 0.5:
            last_print = now
            print(f"\r  已转 {done:7.1f}° / {abs(target_deg):.0f}°", end="", flush=True)
        time.sleep(0.01)
    drive.stop()
    print(f"\r  已转 {abs(est.get()[0] - h0):7.1f}°，停车        ")
    return True


def summarize(results):
    print("\n=== 结果 ===")
    sc = [r["scale"] for r in results]
    for r in results:
        line = f"  {r['label']:6s} scale {r['scale']:.5f}（陀螺 {r['gyro']:+.1f}° / 实转 {r['true']:+.1f}°）"
        if "track_mm" in r:
            line += f"   有效轮距 {r['track_mm']:.1f} mm"
        print(line)
    scale = float(np.mean(sc))
    print(f"\n  建议 IMU_GYRO_SCALE = {scale:.5f}（当前 config：{config.IMU_GYRO_SCALE}）")
    if len(sc) > 1 and (max(sc) - min(sc)) / scale > 0.005:
        print(f"  ⚠ 各次相差 {(max(sc) - min(sc)) / scale * 100:.2f}% > 0.5%：顺 / 逆时针不对称或有一次测得不好，建议重测")
    tracks = [r["track_mm"] for r in results if "track_mm" in r]
    if tracks:
        print(f"  有效轮距参考 {np.mean(tracks):.1f} mm（config TRACK_WIDTH_MM = {config.TRACK_WIDTH_MM}；"
              "原地转打滑会偏大，仅作参考，未写入）")
    return scale


def main():
    argv = sys.argv[1:]
    if "-h" in argv or "--help" in argv:
        sys.exit(__doc__)

    def opt(name, default):
        return argv[argv.index(name) + 1] if name in argv else default

    hand = "--hand" in argv
    turns = int(opt("--turns", "5"))
    speed = min(float(opt("--speed", "90")), config.DRIVE_MAX_W_DEG_S)
    dirs = {"ccw": [1], "cw": [-1], "both": [1, -1]}[opt("--dir", "both")]

    from venv_check import ensure_venv
    ensure_venv()
    from imu import MPU9250, HeadingEstimator
    from ld19 import LD19

    lidar = LD19().start()
    est = HeadingEstimator(MPU9250())
    est.scale = 1.0                       # 标定必须用原始读数
    drive = None
    results = []
    try:
        print(f"陀螺静止标定 {est.calib_s:.0f} s，别碰车…")
        b, nz, still = est.calibrate_still()
        print(f"  零偏 {b:+.3f} °/s" + ("" if still else "  ⚠ 车可能在动"))
        est.start(calibrate=False)
        time.sleep(0.5)

        if hand:
            print(f"\n手转模式：每次转 {turns} 圈（方向随意），转完放回原地附近、朝向大致不变。")
            k = 0
            while True:
                prof0 = still_profile(lidar)
                h0 = est.get()[0]
                k += 1
                if input(f"\n第 {k} 次：按 Enter 开始（q + Enter 结束）> ").strip().lower() == "q":
                    break
                input(f"  转 {turns} 圈，放下松手后按 Enter > ")
                results.append(measure(f"手转{k}", est, lidar, prof0, h0))
        else:
            if "--yes" not in argv:
                print(f"\n电机模式：原地转 {turns} 圈 × {len(dirs)} 次，{speed:.0f} °/s。"
                      "车放地上，周围 0.5 m 无障碍，人站开 1 m。")
                if input("确认后按 Enter 开始（其它键 + Enter 取消）> ").strip():
                    return
            from drive import Drive
            drive = Drive(heading_est=est, max_duty=config.MAIN_MAX_DUTY)
            prof0 = still_profile(lidar)
            h0 = est.get()[0]
            for sgn in dirs:
                label = "逆时针" if sgn > 0 else "顺时针"
                print(f"\n{label} {turns} 圈…")
                cl, cr = drive.enc_l.count, drive.enc_r.count
                if not spin(drive, est, sgn * 360 * turns, speed, timeout_s=360 * turns / speed * 3 + 10):
                    break
                # 编码器单通道、方向取自指令，原地转时两轮反向：|dl| + |dr| = 轮距 × |转角|
                dl = abs(drive.enc_l.count - cl) * drive.enc_l.mm_per_tick * config.WHEEL_SCALE["left"]
                dr = abs(drive.enc_r.count - cr) * drive.enc_r.mm_per_tick * config.WHEEL_SCALE["right"]
                r = measure(label, est, lidar, prof0, h0)
                r["track_mm"] = (dl + dr) / np.radians(abs(r["true"]))
                results.append(r)
                prof0, h0 = r["prof1"], r["h1"]
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        if drive is not None:
            drive.close()             # 停车
        est.stop()
        lidar.stop()

    if not results:
        return
    scale = summarize(results)
    if "--write" in argv:
        write_config_scale(scale)
        print(f"  已写入 src/config.py：IMU_GYRO_SCALE = {scale:.5f}")
    else:
        print("  加 --write 可直接写入 config.py")


if __name__ == "__main__":
    main()
