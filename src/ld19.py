"""LDROBOT LD19 激光雷达驱动。

分三层，前两层是纯逻辑（不依赖硬件，可单元测试）：
  1. crc8 / parse_packet      ：47 字节包 → (转速, 时间戳, [(角度, 距离, 强度) × 12])
  2. PacketStream / ScanBuilder：字节流切包（同步 + CRC）；按角度回绕拼成整圈
  3. LD19                      ：串口读取线程，对外给最新一整圈

坐标约定（输出）：车体右手系，0° = 车头正前方，逆时针为正。
LD19 原生是左手系（顺时针增大），先取反，再加安装偏航：
angle_car = (config.LIDAR_YAW_OFFSET_DEG − angle_lh) % 360。
整圈输出为 360 格的距离数组（mm，int），第 i 格 = 右手系 i°，0 表示无效；
一格内有多个点时取最近距离。BreezySLAM 的排列（第 i 格 = −180° + i·360/359）
在 slam 侧再转换，这里不处理。
"""
import struct
import threading
import time

import numpy as np

HEADER = 0x54
VER_LEN = 0x2C
PACKET_LEN = 47
POINTS_PER_PACK = 12

MIN_RANGE_MM = 20
MAX_RANGE_MM = 12000


def _make_crc_table(poly=0x4D):
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return bytes(table)


CRC_TABLE = _make_crc_table()


def crc8(data):
    c = 0
    for b in data:
        c = CRC_TABLE[c ^ b]
    return c


def parse_packet(pkt):
    """解析一个 47 字节包。CRC 或包头不对返回 None。

    返回 (speed_deg_s, timestamp_ms, points)，points 为 12 个 (angle_lh_deg, dist_mm, intensity)，
    角度为 LD19 原生左手系，范围 [0, 360)。
    """
    if len(pkt) != PACKET_LEN or pkt[0] != HEADER or pkt[1] != VER_LEN:
        return None
    if crc8(pkt[:46]) != pkt[46]:
        return None
    speed, start = struct.unpack_from("<HH", pkt, 2)
    end, ts = struct.unpack_from("<HH", pkt, 42)
    if end < start:                      # 359° → 0° 跨越
        end += 36000
    step = (end - start) / (POINTS_PER_PACK - 1)
    points = []
    for i in range(POINTS_PER_PACK):
        dist, inten = struct.unpack_from("<HB", pkt, 6 + 3 * i)
        ang = ((start + step * i) % 36000) / 100.0
        points.append((ang, dist, inten))
    return speed, ts, points


class PacketStream:
    """把任意切分的字节流切成合法包。统计包数与 CRC 错误。"""

    def __init__(self):
        self.buf = bytearray()
        self.packets = 0
        self.crc_errors = 0

    def feed(self, data):
        """喂入字节，返回本次解析出的包列表（parse_packet 的结果）。"""
        self.buf += data
        out = []
        buf = self.buf
        i = 0
        n = len(buf)
        while i + PACKET_LEN <= n:
            if buf[i] != HEADER or buf[i + 1] != VER_LEN:
                i += 1
                continue
            res = parse_packet(bytes(buf[i:i + PACKET_LEN]))
            if res is None:
                if self.packets:         # 启动时从包中间开始读的残片不计
                    self.crc_errors += 1
                i += 1                   # 假包头，往后挪一字节重新同步
                continue
            out.append(res)
            self.packets += 1
            i += PACKET_LEN
        del buf[:i]
        if len(buf) > 4 * PACKET_LEN:    # 防御：不让缓冲无限增长
            del buf[:-PACKET_LEN]
        return out


class ScanBuilder:
    """把包里的点拼成整圈。当包的起始角比上一包小（回绕过 0°）时输出一圈。"""

    def __init__(self, min_intensity=0, yaw_offset_deg=0.0):
        self.min_intensity = min_intensity
        self.yaw_offset_deg = yaw_offset_deg
        self._pts = []
        self._last_start = None

    def add(self, speed, ts, points):
        """加入一个包；完成一圈时返回 dict，否则返回 None。"""
        start = points[0][0]
        done = None
        if self._last_start is not None and start < self._last_start and self._pts:
            done = self._finish(speed, ts)
        self._last_start = start
        self._pts.extend(points)
        return done

    def _finish(self, speed, ts):
        pts = self._pts
        self._pts = []
        return {
            "bins": points_to_bins(pts, self.min_intensity, self.yaw_offset_deg),
            "points": pts,               # 原始点（左手系），给可视化 / 调试
            "n_points": len(pts),
            "speed_deg_s": speed,
            "timestamp_ms": ts,
        }


def points_to_bins(points, min_intensity=0, yaw_offset_deg=0.0):
    """(angle_lh, dist, inten) 列表 → 360 格车体右手系距离数组（mm，0 = 无效，同格取最近）。

    yaw_offset_deg：雷达 0° 在车体系中的角度（安装偏航），车体角 = (−angle_lh + offset)。
    """
    if not points:
        return np.zeros(360, dtype=np.int32)
    a = np.array(points, dtype=np.float64)
    ang, dist, inten = a[:, 0], a[:, 1], a[:, 2]
    ok = (dist >= MIN_RANGE_MM) & (dist <= MAX_RANGE_MM) & (inten >= min_intensity)
    idx = np.rint((yaw_offset_deg - ang[ok]) % 360.0).astype(np.int64) % 360
    d = dist[ok]
    bins = np.full(360, np.iinfo(np.int32).max, dtype=np.int64)
    np.minimum.at(bins, idx, d.astype(np.int64))
    bins[bins == np.iinfo(np.int32).max] = 0
    return bins.astype(np.int32)


def points_to_xy(points, min_intensity=0, yaw_offset_deg=0.0):
    """原始点 → 车体系 (x 前, y 左) 坐标，单位 mm，返回 (N,2) int32 数组。给可视化用。"""
    if not points:
        return np.zeros((0, 2), dtype=np.int32)
    a = np.array(points, dtype=np.float64)
    ang, dist, inten = a[:, 0], a[:, 1], a[:, 2]
    ok = (dist >= MIN_RANGE_MM) & (dist <= MAX_RANGE_MM) & (inten >= min_intensity)
    th = np.radians(yaw_offset_deg - ang[ok])
    d = dist[ok]
    return np.stack([d * np.cos(th), d * np.sin(th)], axis=1).astype(np.int32)


class LD19:
    """串口读取线程。用法：
        lidar = LD19(); lidar.start()
        scan = lidar.get_scan()      # 最新一圈 dict 或 None
        lidar.stop()
    """

    def __init__(self, port=None, baud=None, min_intensity=0, yaw_offset_deg=None):
        import config
        self.port = port or config.LIDAR_PORT
        self.baud = baud or config.LIDAR_BAUD
        if yaw_offset_deg is None:
            yaw_offset_deg = config.LIDAR_YAW_OFFSET_DEG
        self.stream = PacketStream()
        self.builder = ScanBuilder(min_intensity, yaw_offset_deg)
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._scan = None
        self.scan_count = 0
        self._scan_times = []            # 最近若干圈的到达时刻，算频率
        self._stop = threading.Event()
        self._thread = None
        self._ser = None
        self.error = None

    def start(self):
        import serial
        # exclusive：防止两个进程同时读雷达串口互相抢字节
        self._ser = serial.Serial(self.port, self.baud, timeout=0.1, exclusive=True)
        self._ser.reset_input_buffer()
        self._thread = threading.Thread(target=self._run, name="ld19", daemon=True)
        self._thread.start()
        return self

    def _run(self):
        try:
            while not self._stop.is_set():
                data = self._ser.read(max(1, self._ser.in_waiting or PACKET_LEN))
                if not data:
                    continue
                for speed, ts, pts in self.stream.feed(data):
                    scan = self.builder.add(speed, ts, pts)
                    if scan is not None:
                        now = time.monotonic()
                        scan["t"] = now
                        with self._lock:
                            self._scan = scan
                            self.scan_count += 1
                            self._scan_times.append(now)
                            if len(self._scan_times) > 20:
                                del self._scan_times[0]
                            self._cond.notify_all()
        except Exception as e:           # 记下来，主程序可查询
            self.error = e

    def get_scan(self):
        with self._lock:
            return self._scan

    def wait_scan(self, after_count, timeout=0.5):
        """等到 scan_count > after_count（有新的一圈）后返回 (scan, scan_count)；超时返回 (None, 当前计数)。"""
        with self._cond:
            self._cond.wait_for(lambda: self.scan_count > after_count, timeout)
            if self.scan_count > after_count:
                return self._scan, self.scan_count
            return None, self.scan_count

    def scan_rate_hz(self):
        with self._lock:
            t = self._scan_times
            if len(t) < 2:
                return 0.0
            return (len(t) - 1) / (t[-1] - t[0])

    def stats(self):
        return {
            "packets": self.stream.packets,
            "crc_errors": self.stream.crc_errors,
            "scans": self.scan_count,
            "scan_hz": round(self.scan_rate_hz(), 2),
        }

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1)
        if self._ser:
            self._ser.close()
