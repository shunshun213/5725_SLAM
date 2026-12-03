"""单通道轮式编码器（码盘 + T-Slot 光电开关），pigpio 双边沿回调。

单通道无方向：方向取自电机指令符号（set_direction），由 drive / main 在每次下指令时更新。
去抖两级：pigpio glitch filter（硬件采样级，电平须稳定 ENCODER_GLITCH_US）
          + 软件最小间隔（ENCODER_MIN_INTERVAL_US）。
pigpio 的 tick 是 32 位微秒计数，约 71.6 分钟回绕一次，差值按 2^32 取模。

    enc = WheelEncoder(pi, config.ENCODER_PINS["left"])
    enc.set_direction(+1)
    enc.count, enc.distance_mm(), enc.speed_mm_s()
"""
import math
import threading
import time
from collections import deque

import config

U32 = 1 << 32


def tick_diff(a, b):
    """pigpio tick 差 b − a（微秒），处理 32 位回绕。"""
    return (b - a) % U32


class TickCounter:
    """纯逻辑：处理边沿事件（tick 微秒），做去抖、带方向计数、算速度。可单元测试。"""

    def __init__(self, min_interval_us=None, window_s=None, stop_timeout_s=None):
        self.min_interval_us = config.ENCODER_MIN_INTERVAL_US if min_interval_us is None else min_interval_us
        self.window_us = int((window_s or config.ENCODER_SPEED_WINDOW_S) * 1e6)
        self.stop_timeout_us = int((stop_timeout_s or config.ENCODER_STOP_TIMEOUT_S) * 1e6)
        self.count = 0              # 带方向累计
        self.edges = 0              # 接受的边沿总数（无方向）
        self.rejected = 0           # 被软件去抖丢弃的边沿
        self.direction = 1
        self._last_tick = None
        self._hist = deque()        # (tick, 方向) 最近窗口内的边沿

    def edge(self, tick):
        if self._last_tick is not None and tick_diff(self._last_tick, tick) < self.min_interval_us:
            self.rejected += 1
            return False
        self._last_tick = tick
        self.count += self.direction
        self.edges += 1
        self._hist.append((tick, self.direction))
        return True

    def ticks_per_s(self, now_tick):
        """带方向的 tick 速率。窗口内边沿 < 2 个或最后一个边沿太久远时返回 0。"""
        h = self._hist
        while h and tick_diff(h[0][0], now_tick) > self.window_us and len(h) > 2:
            h.popleft()
        if not h or tick_diff(h[-1][0], now_tick) > self.stop_timeout_us:
            return 0.0
        if len(h) < 2:
            return 0.0
        span = tick_diff(h[0][0], h[-1][0])
        if span <= 0:
            return 0.0
        n = len(h) - 1
        # 减速 / 刚停车时，最后一个边沿之后已等了比平均间隔更久：用“首个边沿到现在”作分母，
        # 速度平滑下降，而不是卡在旧值直到 stop_timeout
        if tick_diff(h[-1][0], now_tick) > span / n:
            span = tick_diff(h[0][0], now_tick)
        sign = h[-1][1]
        return sign * n * 1e6 / span


class WheelEncoder:
    def __init__(self, pi, gpio, ticks_per_rev=None, wheel_diam_mm=None, glitch_us=None):
        import pigpio
        self.pi = pi
        self.gpio = gpio
        self.ticks_per_rev = ticks_per_rev or config.ENCODER_TICKS_PER_REV
        self.wheel_diam_mm = wheel_diam_mm or config.WHEEL_DIAMETER_MM
        self.mm_per_tick = math.pi * self.wheel_diam_mm / self.ticks_per_rev
        self.tc = TickCounter()
        self._lock = threading.Lock()
        pi.set_mode(gpio, pigpio.INPUT)
        pi.set_pull_up_down(gpio, pigpio.PUD_OFF)    # 光电模块推挽输出
        g = config.ENCODER_GLITCH_US if glitch_us is None else glitch_us
        if g:
            pi.set_glitch_filter(gpio, g)
        self._cb = pi.callback(gpio, pigpio.EITHER_EDGE, self._on_edge)

    def _on_edge(self, gpio, level, tick):
        if level == 2:              # pigpio 看门狗超时事件，不是边沿
            return
        with self._lock:
            self.tc.edge(tick)

    def set_direction(self, sign):
        with self._lock:
            self.tc.direction = 1 if sign >= 0 else -1

    @property
    def count(self):
        with self._lock:
            return self.tc.count

    def distance_mm(self):
        return self.count * self.mm_per_tick

    def ticks_per_s(self):
        now = self.pi.get_current_tick()
        with self._lock:
            return self.tc.ticks_per_s(now)

    def speed_mm_s(self):
        return self.ticks_per_s() * self.mm_per_tick

    def stats(self):
        with self._lock:
            return {"count": self.tc.count, "edges": self.tc.edges, "rejected": self.tc.rejected}

    def reset(self):
        with self._lock:
            self.tc.count = 0

    def close(self):
        self._cb.cancel()
        self.pi.set_glitch_filter(self.gpio, 0)
