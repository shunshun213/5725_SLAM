#!/usr/bin/env python3
"""LD19 硬件测试：读 N 秒，报告包率、CRC 错误、圈频、每圈点数、四个方向的距离。

用法：.venv/bin/python tests/test_ld19.py [秒数，默认 10]
长稳测试：.venv/bin/python tests/test_ld19.py 600   （同时看内存是否增长）
"""
import os
import resource
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from ld19 import LD19  # noqa: E402


def near(bins, center, half=3):
    vals = [bins[(center + k) % 360] for k in range(-half, half + 1)]
    vals = [v for v in vals if v > 0]
    return min(vals) if vals else 0


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 10
    lidar = LD19().start()
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < dur:
            time.sleep(1)
            s = lidar.get_scan()
            st = lidar.stats()
            rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss // 1024
            if lidar.error:
                print("读取线程出错:", lidar.error); break
            if s is None:
                print("等待第一圈…", st); continue
            b = s["bins"]
            print(f"{time.monotonic()-t0:5.0f}s  {st['scan_hz']:5.2f} Hz  圈数 {st['scans']:4d}  "
                  f"包 {st['packets']:6d}  CRC错 {st['crc_errors']}  点/圈 {s['n_points']}  "
                  f"有效格 {(b > 0).sum():3d}/360  转速 {s['speed_deg_s']/360:.2f} r/s  "
                  f"前 {near(b,0)} 左 {near(b,90)} 后 {near(b,180)} 右 {near(b,270)} mm  "
                  f"RSS {rss} MB")
    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()
    el = time.monotonic() - t0
    st = lidar.stats()
    print(f"\n总计 {el:.0f}s：包 {st['packets']}（{st['packets']/el:.0f}/s），CRC 错误 {st['crc_errors']}，"
          f"圈 {st['scans']}（{st['scans']/el:.2f} Hz）")


if __name__ == "__main__":
    main()
