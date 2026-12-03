"""雷达扇区安全过滤：在指令进入 Drive 之前限制线速度。

规则（距离从雷达中心算）：
  - 前进（v > 0）：看车前 ±SAFETY_HALF_ANGLE_DEG 扇区的障碍距离 d
      d < STOP → v = 0；STOP ≤ d < SLOW → v ≤ MAX_V·(d − STOP)/(SLOW − STOP)
  - 倒车（v < 0）且 SAFETY_REAR：同样看车后扇区
  - 原地转（v = 0）不限制
  - 雷达数据过期（> SAFETY_SCAN_TIMEOUT_S）或没有数据：v = w = 0
扇区距离取“第 SAFETY_MIN_POINTS 近”的格，单个噪点不会触发急停；
比 SAFETY_IGNORE_MM 近的点当作车身 / 线缆自遮挡忽略。
"""
import numpy as np

import config


def sector_indices(center_deg, half_deg):
    return np.arange(center_deg - half_deg, center_deg + half_deg + 1) % 360


FRONT_IDX = sector_indices(0, config.SAFETY_HALF_ANGLE_DEG)
REAR_IDX = sector_indices(180, config.SAFETY_HALF_ANGLE_DEG)


def sector_distance(bins, idx, ignore_mm=None, min_points=None):
    """扇区内第 min_points 近的有效距离（mm）；没有足够的有效点返回 inf。"""
    ignore = config.SAFETY_IGNORE_MM if ignore_mm is None else ignore_mm
    k = config.SAFETY_MIN_POINTS if min_points is None else min_points
    d = np.asarray(bins)[idx]
    d = np.sort(d[d > ignore])
    if len(d) < k:
        return float("inf")
    return float(d[k - 1])


def speed_cap(dist_mm, v_max, stop_mm=None, slow_mm=None):
    """障碍距离 → 该方向允许的最大速度（≥ 0）。"""
    stop = config.SAFETY_STOP_MM if stop_mm is None else stop_mm
    slow = config.SAFETY_SLOW_MM if slow_mm is None else slow_mm
    if dist_mm < stop:
        return 0.0
    if dist_mm < slow:
        return v_max * (dist_mm - stop) / (slow - stop)
    return v_max


def limit(v, w, bins, scan_age_s, v_max=None):
    """返回 (v, w, 状态字典)。状态 level：ok / slow / stop / blind。"""
    v_max = config.DRIVE_MAX_V_MM_S if v_max is None else v_max
    if bins is None or scan_age_s is None or scan_age_s > config.SAFETY_SCAN_TIMEOUT_S:
        return 0.0, 0.0, {"level": "blind", "msg": "雷达无数据，停车", "front_mm": None, "rear_mm": None}
    front = sector_distance(bins, FRONT_IDX)
    rear = sector_distance(bins, REAR_IDX)
    st = {"level": "ok", "msg": "", "front_mm": None if front == float("inf") else round(front),
          "rear_mm": None if rear == float("inf") else round(rear)}
    if v > 0:
        cap = speed_cap(front, v_max)
        where = "前方"
        d = front
    elif v < 0 and config.SAFETY_REAR:
        cap = speed_cap(rear, v_max)
        where = "后方"
        d = rear
    else:
        return v, w, st
    if abs(v) > cap:
        v = cap if v > 0 else -cap
        if cap == 0:
            st.update(level="stop", msg=f"{where} {d:.0f} mm 有障碍，禁止{'前进' if where == '前方' else '后退'}")
        else:
            st.update(level="slow", msg=f"{where} {d:.0f} mm，限速 {cap:.0f} mm/s")
    return v, w, st
