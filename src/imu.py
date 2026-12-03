"""MPU9250 / MPU6050 驱动 + 航向估计。

只用陀螺 Z 轴积分得航向（右手系，逆时针为正，单位度），不做加速度位移积分。
MPU9250 的加速度 / 陀螺寄存器与 MPU6050 相同，差别只在 WHO_AM_I 与温度公式。

    imu = MPU9250()
    est = HeadingEstimator(imu).start()     # 内部先静止标定零偏，再起 200 Hz 积分线程
    heading_deg, rate_deg_s, t = est.get()
    est.stop()
"""
import math
import threading
import time

import config

# 寄存器
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_CONFIG2 = 0x1D
INT_PIN_CFG = 0x37
ACCEL_XOUT_H = 0x3B
GYRO_ZOUT_H = 0x47
PWR_MGMT_1 = 0x6B
WHO_AM_I = 0x75

CHIPS = {0x68: "MPU6050", 0x70: "MPU6500", 0x71: "MPU9250", 0x73: "MPU9255"}
GYRO_LSB_PER_DPS = 32.8        # ±1000 °/s 档（小车原地全速转约 550 °/s，手转也可能 >250）
GYRO_SAT_RAW = 32700           # |raw| 超过此值视为饱和
ACCEL_LSB_PER_G = 16384.0      # ±2 g 档


def _s16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


class MPU9250:
    def __init__(self, bus=None, addr=None):
        from smbus2 import SMBus
        self.addr = addr if addr is not None else config.IMU_ADDR
        self.bus = SMBus(bus if bus is not None else config.IMU_I2C_BUS)
        who = self.bus.read_byte_data(self.addr, WHO_AM_I)
        if who not in CHIPS:
            raise RuntimeError(f"未知 IMU，WHO_AM_I=0x{who:02x}")
        self.who = who
        self.chip = CHIPS[who]
        w = lambda r, v: self.bus.write_byte_data(self.addr, r, v)
        w(PWR_MGMT_1, 0x80)            # 复位
        time.sleep(0.1)
        w(PWR_MGMT_1, 0x01)            # 唤醒，时钟取陀螺 PLL
        time.sleep(0.05)
        w(CONFIG, 0x03)                # DLPF：陀螺 41 Hz 带宽，内部 1 kHz
        w(SMPLRT_DIV, 4)               # 1 kHz / (1+4) = 200 Hz
        w(GYRO_CONFIG, 0x10)           # ±1000 °/s
        w(ACCEL_CONFIG, 0x00)          # ±2 g
        if who != 0x68:
            w(ACCEL_CONFIG2, 0x03)     # 加速度 DLPF 41 Hz（6050 无此寄存器）
        time.sleep(0.05)

    def read_gyro_z_raw(self):
        hi, lo = self.bus.read_i2c_block_data(self.addr, GYRO_ZOUT_H, 2)
        return _s16(hi, lo)

    def read_all(self):
        """返回 dict：accel_g (x,y,z)、gyro_dps (x,y,z)、temp_c。"""
        d = self.bus.read_i2c_block_data(self.addr, ACCEL_XOUT_H, 14)
        v = [_s16(d[i], d[i + 1]) for i in range(0, 14, 2)]
        if self.who == 0x68:
            temp = v[3] / 340.0 + 36.53
        else:
            temp = v[3] / 333.87 + 21.0
        return {
            "accel_g": tuple(x / ACCEL_LSB_PER_G for x in v[0:3]),
            "gyro_dps": tuple(x / GYRO_LSB_PER_DPS for x in v[4:7]),
            "temp_c": temp,
        }

    def close(self):
        self.bus.close()


def calibrate_bias(samples):
    """静止采样（raw）→ (零偏 raw, 噪声标准差 raw)。纯函数。"""
    n = len(samples)
    if n < 2:
        raise ValueError("样本太少")
    mean = sum(samples) / n
    var = sum((s - mean) ** 2 for s in samples) / (n - 1)
    return mean, math.sqrt(var)


class HeadingIntegrator:
    """纯逻辑：输入 (raw, t) 序列，梯形积分得航向。可单元测试。"""

    def __init__(self, bias_raw=0.0, sign=1, lsb_per_dps=GYRO_LSB_PER_DPS, scale=1.0):
        self.bias = bias_raw
        self.sign = sign
        self.k = lsb_per_dps / scale     # scale：标度因子修正（实测转 360° 标定）
        self.heading = 0.0             # 连续角，不回绕（度）
        self.rate = 0.0                # °/s
        self.t = None

    def step(self, raw, t):
        rate = self.sign * (raw - self.bias) / self.k
        if self.t is not None:
            dt = t - self.t
            if 0 < dt < 0.1:           # 丢样太久（>100 ms）时不积分，避免跳变
                self.heading += 0.5 * (rate + self.rate) * dt
        self.rate = rate
        self.t = t
        return self.heading


def window_mean_spread(samples, win):
    """把样本按 win 个一段求均值，返回各段均值的极差（max − min）。纯函数。"""
    if win < 1 or len(samples) < 2 * win:
        return float("inf")
    means = [sum(samples[k:k + win]) / win for k in range(0, len(samples) - win + 1, win)]
    return max(means) - min(means)


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


class HeadingEstimator:
    def __init__(self, imu, rate_hz=None, calib_s=None, sign=None):
        self.imu = imu
        self.rate_hz = rate_hz or config.IMU_RATE_HZ
        self.calib_s = calib_s if calib_s is not None else config.IMU_CALIB_S
        self.sign = sign if sign is not None else config.IMU_GYRO_Z_SIGN
        self.scale = getattr(config, "IMU_GYRO_SCALE", 1.0)
        self.saturated = 0
        self.peak_dps = 0.0
        self.integ = None
        self.bias_raw = None
        self.noise_raw = None
        self.motion_dps = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self.samples = 0
        self.i2c_errors = 0
        self.max_dt = 0.0
        self._t_start = None

    def calibrate(self):
        """车必须静止。返回 (零偏 °/s, 噪声 °/s)。"""
        n = max(2, int(self.calib_s * self.rate_hz))
        period = 1.0 / self.rate_hz
        xs = []
        nxt = time.monotonic()
        while len(xs) < n:
            try:
                xs.append(self.imu.read_gyro_z_raw())
            except OSError:
                self.i2c_errors += 1
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
        self.bias_raw, self.noise_raw = calibrate_bias(xs)
        self.motion_dps = window_mean_spread(xs, int(0.5 * self.rate_hz)) / GYRO_LSB_PER_DPS
        return self.bias_raw / GYRO_LSB_PER_DPS, self.noise_raw / GYRO_LSB_PER_DPS

    def calibrate_still(self, max_tries=3, motion_limit_dps=0.05, log=print):
        """标定零偏；车在动就等 1 s 重试，最多 max_tries 次。返回 (零偏 °/s, 噪声 °/s, 是否静止)。

        “在动”看 0.5 s 窗口均值的极差（motion_dps），不看原始 σ：雷达转子 10 Hz 振动会让
        原始 σ 到 0.7 °/s，但它零均值、0.5 s（5 个周期）内抵消，不影响零偏；有人碰车时
        各窗口均值才明显不同。都不合格时用 motion 最小的一次。"""
        best = None
        for k in range(max_tries):
            if k:
                log(f"  车可能在动（0.5 s 均值相差 {self.motion_dps:.3f} °/s）；"
                    f"1 s 后重新标定（第 {k + 1}/{max_tries} 次）…")
                time.sleep(1.0)
            b, n = self.calibrate()
            if best is None or self.motion_dps < best[0]:
                best = (self.motion_dps, b, n, self.bias_raw, self.noise_raw)
            if self.motion_dps <= motion_limit_dps:
                return b, n, True
        self.motion_dps, b, n, self.bias_raw, self.noise_raw = best
        return b, n, False

    def start(self, calibrate=True):
        if calibrate or self.bias_raw is None:
            self.calibrate()
        self.integ = HeadingIntegrator(self.bias_raw, self.sign, scale=self.scale)
        self._thread = threading.Thread(target=self._run, name="imu", daemon=True)
        self._thread.start()
        return self

    def _run(self):
        period = 1.0 / self.rate_hz
        nxt = time.monotonic()
        self._t_start = nxt
        last = None
        while not self._stop.is_set():
            try:
                raw = self.imu.read_gyro_z_raw()
            except OSError:
                self.i2c_errors += 1
                raw = None
            t = time.monotonic()
            if raw is not None:
                with self._lock:
                    self.integ.step(raw, t)
                    self.samples += 1
                    self.peak_dps = max(self.peak_dps, abs(self.integ.rate))
                if abs(raw) >= GYRO_SAT_RAW:
                    self.saturated += 1
                if last is not None:
                    self.max_dt = max(self.max_dt, t - last)
                last = t
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()  # 落后了就重新对齐，不追赶

    def get(self):
        """(航向 °（连续，不回绕）, 角速度 °/s, 时间戳 monotonic)。"""
        with self._lock:
            return self.integ.heading, self.integ.rate, self.integ.t

    def reset(self, heading=0.0):
        with self._lock:
            self.integ.heading = heading

    def stats(self):
        el = time.monotonic() - self._t_start if self._t_start else 0
        return {
            "loop_hz": round(self.samples / el, 1) if el > 0 else 0.0,
            "max_dt_ms": round(self.max_dt * 1000, 1),
            "i2c_errors": self.i2c_errors,
            "saturated": self.saturated,
            "peak_dps": round(self.peak_dps, 1),
            "bias_dps": round(self.bias_raw / GYRO_LSB_PER_DPS, 4) if self.bias_raw is not None else None,
            "noise_dps": round(self.noise_raw / GYRO_LSB_PER_DPS, 4) if self.noise_raw is not None else None,
        }

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1)
