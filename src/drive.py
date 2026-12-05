"""M2 驾驶层：set_velocity(v_mm_s, w_deg_s) → 两轮速度 PI 闭环 → MotorDriver。

结构（每 1/DRIVE_RATE_HZ 秒一次，独立线程）：
  1. 目标 (v, ω) → 若直行（ω = 0 且 v ≠ 0）：航向 PID，ω += Kp·e + Ki·∫e − Kd·θ̇，e = θ_hold − θ
     航向来源：陀螺（主）；没有陀螺时用编码器里程差 θ = (sR − sL)/L（HEADING_ENCODER_FALLBACK）
  2. 差速运动学：vL = v − ω·L/2，vR = v + ω·L/2
  3. 加速度限幅（目标每轮速度的变化率）
  4. 每轮速度 PI + 各自前馈（MIN_DUTY + KF·v）+ 起转助推（静止时 ≥ START_DUTY）→ 占空比
     速度环不加 D：编码器 5 mm/tick 量化测速，微分只会放大噪声；阻尼放在航向环（陀螺角速度干净）
  5. 编码器方向 = 实际下发占空比的符号（单通道编码器无方向）
  6. MotorDriver.set()（同时刷新进程内与 pigpiod 看门狗）

纯逻辑 WheelPI / wheel_targets / HeadingHold / RateLimiter 可单元测试；Drive 组装硬件。
已知限制：单通道编码器反向瞬间，轮子惯性还在旧方向转时会被计成新方向；加速度限幅让
目标先降到 0 再反向，可减小但无法消除。
"""
import math
import threading
import time
from collections import deque

import config


def wheel_targets(v_mm_s, w_deg_s, track_mm=None):
    """差速运动学：车体 (v, ω) → 左右轮线速度 (mm/s)。ω 逆时针为正。"""
    L = track_mm or config.TRACK_WIDTH_MM
    w = math.radians(w_deg_s)
    return v_mm_s - w * L / 2.0, v_mm_s + w * L / 2.0


def body_velocity(vl, vr, track_mm=None):
    """反算：左右轮速 → (v mm/s, ω °/s)。"""
    L = track_mm or config.TRACK_WIDTH_MM
    return 0.5 * (vl + vr), math.degrees((vr - vl) / L)


class RateLimiter:
    def __init__(self, rate_per_s):
        self.rate = rate_per_s
        self.value = 0.0

    def step(self, target, dt):
        d = self.rate * dt
        self.value += max(-d, min(d, target - self.value))
        return self.value

    def reset(self, v=0.0):
        self.value = v


def _per_wheel(value, side):
    """config 里的参数可以是标量或 {"left": .., "right": ..}。"""
    return value[side] if isinstance(value, dict) else value


class WheelPI:
    """单轮速度环：duty = MIN·sign + KF·target + KP·e + I，I += KI·e·dt（限幅、条件积分抗饱和）。
    e = target(t − lag) − measured：编码器滑动窗口测速约滞后 lag 秒。
    前馈参数每轮各一组（side）。轮子静止（测速 0）时输出至少 START_DUTY，克服静摩擦起转；
    目标为 0 时直接输出 0 并清积分。"""

    def __init__(self, kf=None, kp=None, ki=None, i_limit=None, min_duty=None, max_duty=None,
                 meas_lag_s=None, side="left", start_duty=None):
        self.side = side
        self.kf = _per_wheel(config.SPEED_KF, side) if kf is None else kf
        self.kp = config.SPEED_KP if kp is None else kp
        self.ki = config.SPEED_KI if ki is None else ki
        self.i_limit = config.SPEED_I_LIMIT if i_limit is None else i_limit
        self.min_duty = _per_wheel(config.MOTOR_MIN_DUTY, side) if min_duty is None else min_duty
        self.start_duty = _per_wheel(config.MOTOR_START_DUTY, side) if start_duty is None else start_duty
        self.max_duty = config.MOTOR_MAX_DUTY if max_duty is None else max_duty
        self.lag = config.SPEED_MEAS_LAG_S if meas_lag_s is None else meas_lag_s
        self.i = 0.0
        self._hist = deque()            # (累计时间, 目标)
        self._t = 0.0

    def reset(self):
        self.i = 0.0
        self._hist.clear()

    def _delayed(self, target, dt):
        """返回 lag 秒之前的目标（测速有滞后，误差要和同一时刻的目标比）。"""
        self._t += dt
        self._hist.append((self._t, target))
        while len(self._hist) > 1 and self._t - self._hist[1][0] >= self.lag:
            self._hist.popleft()
        return self._hist[0][1]

    def step(self, target, measured, dt):
        if abs(target) < 1e-6:
            self.i = 0.0
            self._hist.clear()
            return 0.0
        e = self._delayed(target, dt) - measured
        ff = self.kf * target
        sign = 1.0 if target > 0 else -1.0
        ff += sign * self.min_duty
        u = ff + self.kp * e + self.i
        # 条件积分：输出未饱和、或误差方向能让输出离开饱和时才积分
        sat = abs(u) >= self.max_duty
        if not sat or (u > 0) != (e > 0):
            self.i += self.ki * e * dt
            self.i = max(-self.i_limit, min(self.i_limit, self.i))
        u = ff + self.kp * e + self.i
        # 不允许输出与目标方向相反（会和单通道编码器方向假设冲突）
        if (u > 0) != (target > 0):
            u = 0.0
        # 起转助推：轮子没在转时，动摩擦前馈不够克服静摩擦
        if abs(measured) < 1e-6 and abs(u) < self.start_duty:
            u = sign * self.start_duty
        return max(-self.max_duty, min(self.max_duty, u))


class HeadingHold:
    """直行航向 PID：进入直行时锁定当前航向，之后输出角速度修正 (°/s)。

    corr = Kp·e + I − Kd·rate，e = 锁定航向 − 当前航向，I += Ki·e·dt
      - D 作用在测得的角速度上（直行时期望角速度为 0），没有设定值跳变冲击；rate 为 None 时不用 D
      - dt 为 None 时不积分（兼容只要 P 的调用）
      - 积分限幅 + 总输出饱和时停止同向积分（抗饱和）；离开直行即清零
    倒车同样适用：ω 始终是车体逆时针为正。"""

    def __init__(self, kp=None, max_corr=None, ki=None, kd=None, i_limit=None):
        self.kp = config.HEADING_KP if kp is None else kp
        self.ki = config.HEADING_KI if ki is None else ki
        self.kd = config.HEADING_KD if kd is None else kd
        self.i_limit = config.HEADING_I_LIMIT_DEG_S if i_limit is None else i_limit
        self.max_corr = config.HEADING_MAX_CORR_DEG_S if max_corr is None else max_corr
        self.target = None
        self.i = 0.0
        self.err = 0.0

    def reset(self):
        self.target = None
        self.i = 0.0
        self.err = 0.0

    def step(self, v, w, heading, rate=None, dt=None):
        straight = abs(w) < 1e-6 and abs(v) > 1e-6
        if not straight or heading is None:
            self.reset()
            return 0.0
        if self.target is None:
            self.target = heading
            return 0.0
        e = self.target - heading
        self.err = e
        d = -self.kd * rate if rate is not None else 0.0
        if dt:
            u = self.kp * e + self.i + d
            if abs(u) < self.max_corr or (u > 0) != (e > 0):
                self.i = max(-self.i_limit, min(self.i_limit, self.i + self.ki * e * dt))
        corr = self.kp * e + self.i + d
        return max(-self.max_corr, min(self.max_corr, corr))


class Drive:
    """组装：MotorDriver + 两个 WheelEncoder + HeadingEstimator（可选）。

        with Drive(heading_est=est) as d:
            d.set_velocity(200, 0)       # 200 mm/s 直行（带航向保持）
            ...
            d.telemetry()                # 目标 / 实测轮速、占空比、航向
    控制线程必须持续运行才会刷新看门狗；主程序只需要在需要改变目标时调用 set_velocity。
    """

    def __init__(self, pi=None, heading_est=None, max_duty=None, rate_hz=None, heading_fallback=None):
        import pigpio
        from encoder import WheelEncoder
        from motor import MotorDriver
        self._own_pi = pi is None
        self.pi = pi or pigpio.pi()
        if not self.pi.connected:
            raise RuntimeError("连不上 pigpiod")
        self.motors = MotorDriver(pi=self.pi, max_duty=max_duty)
        self.enc_l = WheelEncoder(self.pi, config.ENCODER_PINS["left"])
        self.enc_r = WheelEncoder(self.pi, config.ENCODER_PINS["right"])
        self.hd = heading_est
        md = self.motors.left.max_duty
        self.pi_l = WheelPI(max_duty=md, side="left")
        self.pi_r = WheelPI(max_duty=md, side="right")
        if heading_fallback is None:
            heading_fallback = config.HEADING_ENCODER_FALLBACK
        self.enc_heading = heading_est is None and heading_fallback
        acc = config.DRIVE_ACCEL_MM_S2
        self.rl_l, self.rl_r = RateLimiter(acc), RateLimiter(acc)
        self.hold = HeadingHold()
        self.rate_hz = rate_hz or config.DRIVE_RATE_HZ
        self._lock = threading.Lock()
        self._cmd = (0.0, 0.0)
        self._tel = {}
        self._stop = threading.Event()
        self.loop_count = 0
        self.max_loop_dt = 0.0
        self._thread = threading.Thread(target=self._run, name="drive", daemon=True)
        self._thread.start()

    def set_velocity(self, v_mm_s, w_deg_s=0.0):
        v = max(-config.DRIVE_MAX_V_MM_S, min(config.DRIVE_MAX_V_MM_S, float(v_mm_s)))
        w = max(-config.DRIVE_MAX_W_DEG_S, min(config.DRIVE_MAX_W_DEG_S, float(w_deg_s)))
        with self._lock:
            self._cmd = (v, w)

    def stop(self):
        """软停车：目标置 0（按加速度限幅减速）。急停用 emergency_stop。"""
        self.set_velocity(0, 0)

    def emergency_stop(self):
        with self._lock:
            self._cmd = (0.0, 0.0)
            self.rl_l.reset()
            self.rl_r.reset()
            self.pi_l.reset()
            self.pi_r.reset()
            self.hold.reset()
        self.motors.stop()

    def _run(self):
        period = 1.0 / self.rate_hz
        nxt = time.monotonic()
        last = nxt
        while not self._stop.is_set():
            now = time.monotonic()
            dt = now - last
            last = now
            if self.loop_count:
                self.max_loop_dt = max(self.max_loop_dt, dt)
            try:
                self._step(dt)
            except Exception as e:      # 控制线程绝不能悄悄死掉而电机还在转
                self.motors.stop()
                self._tel["error"] = repr(e)
                raise
            self.loop_count += 1
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()

    def _step(self, dt):
        with self._lock:
            v, w = self._cmd
        rate = None
        if self.hd is not None:
            heading, rate, _ = self.hd.get()
            src = "gyro"
        elif self.enc_heading:
            heading = self.encoder_heading()
            src = "encoder"
        else:
            heading, src = None, None
        w_corr = self.hold.step(v, w, heading, rate, dt)
        tl, tr = wheel_targets(v, w + w_corr)
        tl = self.rl_l.step(tl, dt)
        tr = self.rl_r.step(tr, dt)
        ml, mr = self.enc_l.speed_mm_s(), self.enc_r.speed_mm_s()
        dl = self.pi_l.step(tl, ml, dt)
        dr = self.pi_r.step(tr, mr, dt)
        if dl:
            self.enc_l.set_direction(1 if dl > 0 else -1)
        if dr:
            self.enc_r.set_direction(1 if dr > 0 else -1)
        dl, dr = self.motors.set(dl, dr)
        self._tel = {
            "cmd_v": v, "cmd_w": w, "w_corr": round(w_corr, 2),
            "target_l": round(tl, 1), "target_r": round(tr, 1),
            "meas_l": round(ml, 1), "meas_r": round(mr, 1),
            "duty_l": round(dl, 3), "duty_r": round(dr, 3),
            "count_l": self.enc_l.count, "count_r": self.enc_r.count,
            "heading": None if heading is None else round(heading, 2),
            "heading_src": src, "hold_err": round(self.hold.err, 2), "hold_i": round(self.hold.i, 2),
        }

    def encoder_heading(self):
        """编码器航向 (°，逆时针为正)：两轮里程差 / 轮距。只在没有陀螺时用来做直行保持。"""
        sl = self.enc_l.distance_mm() * config.WHEEL_SCALE["left"]
        sr = self.enc_r.distance_mm() * config.WHEEL_SCALE["right"]
        return math.degrees((sr - sl) / config.TRACK_WIDTH_MM)

    def telemetry(self):
        return dict(self._tel)

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1)
        self.motors.close()           # 停车 + 删 pigpiod 看门狗脚本
        self.enc_l.close()
        self.enc_r.close()
        if self._own_pi:
            self.pi.stop()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False
