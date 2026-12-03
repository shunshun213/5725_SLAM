"""O1 里程计：编码器位移 + 陀螺航向 → BreezySLAM 的 pose_change (dxy_mm, dθ_deg, dt_s)。

- 位移：左右轮带方向计数的增量 × mm/tick（含左右轮径修正 WHEEL_SCALE），取平均
- 航向：以陀螺为主（万向轮换向会让车身偏航，轮差不可靠）；轮差 (dR − dL) / 轮距 只作校验
- 同时积分一份航迹推算位姿 (x, y, θ)，用于调试 / 网页显示 / 与 SLAM 对比

OdomCore 是纯逻辑（输入计数与航向），可单元测试；Odometry 负责从硬件对象取数。
"""
import math

import config


def mm_per_tick(side):
    return (math.pi * config.WHEEL_DIAMETER_MM / config.ENCODER_TICKS_PER_REV
            * config.WHEEL_SCALE[side])


class OdomCore:
    def __init__(self, mm_per_tick_l=None, mm_per_tick_r=None, track_mm=None, heading_source=None):
        self.kl = mm_per_tick_l if mm_per_tick_l is not None else mm_per_tick("left")
        self.kr = mm_per_tick_r if mm_per_tick_r is not None else mm_per_tick("right")
        self.track = track_mm or config.TRACK_WIDTH_MM
        self.source = heading_source or config.ODOM_HEADING_SOURCE
        self._last = None               # (count_l, count_r, heading, t)
        self.x = self.y = 0.0           # 航迹推算位姿（mm），起点 0
        self.theta = 0.0                # 度，连续
        self.dist_mm = 0.0              # 累计路程（绝对值）
        self.enc_theta = 0.0            # 纯轮差积分的航向（校验用）

    def step(self, count_l, count_r, heading_deg, t):
        """输入当前累计计数、陀螺航向（连续角，可为 None）、时间。
        返回 (dxy_mm, dtheta_deg, dt_s)；第一次调用返回 (0, 0, 0)。"""
        if self._last is None:
            self._last = (count_l, count_r, heading_deg, t)
            if heading_deg is not None:
                self.theta = 0.0
            return 0.0, 0.0, 0.0
        cl0, cr0, h0, t0 = self._last
        dl = (count_l - cl0) * self.kl
        dr = (count_r - cr0) * self.kr
        dxy = 0.5 * (dl + dr)
        dth_enc = math.degrees((dr - dl) / self.track)
        if self.source == "gyro" and heading_deg is not None and h0 is not None:
            dth = heading_deg - h0
        else:
            dth = dth_enc
        dt = t - t0
        # 中点法积分位姿：用这段的平均航向
        mid = math.radians(self.theta + 0.5 * dth)
        self.x += dxy * math.cos(mid)
        self.y += dxy * math.sin(mid)
        self.theta += dth
        self.enc_theta += dth_enc
        self.dist_mm += abs(dxy)
        self._last = (count_l, count_r, heading_deg, t)
        return dxy, dth, dt

    def pose(self):
        return self.x, self.y, self.theta


class Odometry:
    """从 WheelEncoder ×2 与 HeadingEstimator（可选）取数。

        odo = Odometry(enc_l, enc_r, heading_est)
        dxy, dth, dt = odo.update()          # 每帧雷达调用一次，传给 Slam.update
    """

    def __init__(self, enc_left, enc_right, heading_est=None, core=None):
        self.el, self.er, self.hd = enc_left, enc_right, heading_est
        self.core = core or OdomCore(enc_left.mm_per_tick * config.WHEEL_SCALE["left"],
                                     enc_right.mm_per_tick * config.WHEEL_SCALE["right"])
        if heading_est is None:
            self.core.source = "encoder"

    def read(self):
        import time
        h = self.hd.get()[0] if self.hd is not None else None
        return self.el.count, self.er.count, h, time.monotonic()

    def update(self):
        return self.core.step(*self.read())

    def pose(self):
        return self.core.pose()
