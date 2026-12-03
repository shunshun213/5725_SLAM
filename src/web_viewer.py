"""网页显示：电脑浏览器远程看雷达点 / 地图 / 位姿（只读，不提供电机控制）。

架构：
  SharedState   各循环（雷达、SLAM、控制）往里写，写入只是加锁换引用，开销极小。
  WebViewer     Flask 跑在独立 daemon 线程；请求里加锁取快照后立即释放，
                JSON 序列化、PNG 编码都在网页线程做，不拖慢雷达 / SLAM 循环。

接口：
  /           页面（src/web/index.html + app.js + control.js）
  /state      JSON：模式、雷达点（车体系 mm）、位姿、轨迹、频率、CPU 温度；
              开了遥控时另有 "control"（指令来源、急停、安全状态、实际下发速度）
  /map.png    SLAM 地图（灰度 PNG）；未变化时用缓存；无地图返回 204
遥控接口（只有传入 commander 时才注册；不传则网页只读）：
  POST /api/cmd      {"v": mm/s, "w": °/s}   按住才走：WEB_CMD_TIMEOUT_S 内没有新指令即停
  POST /api/limits   {"max_v": mm/s, "max_w": °/s}
  POST /api/estop    急停（锁定）       POST /api/release  解除急停
  只在局域网使用，无鉴权。

单独运行（只看雷达模式，L3）：
  .venv/bin/python src/web_viewer.py
  电脑浏览器打开启动时打印的 http://<Pi 的 IP>:8000（始终用 IP：eduroam 等校园网不支持 .local）
"""
import io
import logging
import os
import threading
import time

import config

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")
WEB_PORT = getattr(config, "WEB_PORT", 8000)
TRAJ_MAX = 2000                       # 网页只发最近这么多个轨迹点


def lan_ip():
    """本机当前局域网 IP（默认路由出口）。UDP connect 不发包；没网时退回 127.0.0.1。"""
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def web_url():
    """网页地址，始终用 IP（不用 <主机名>.local：eduroam 等网络拦截 mDNS）。"""
    return f"http://{lan_ip()}:{WEB_PORT}"


def cpu_temp_c():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return int(f.read()) / 1000.0
    except OSError:
        return None


class SharedState:
    """线程间共享状态。写入方只换引用（数据对象发布后视为只读），读取方拿快照。"""

    def __init__(self):
        self._lock = threading.Lock()
        self.scan = None              # ld19 整圈 dict（发布后不再修改）
        self.lidar_stats = {}
        self.pose = None              # (x_mm, y_mm, theta_deg)，SLAM 世界系
        self.traj = []                # [(x_mm, y_mm), ...]
        self.map_bytes = None         # BreezySLAM 地图 bytes（N×N，0 黑 = 障碍，255 白 = 空闲）
        self.map_size_px = 0
        self.map_size_m = 0.0
        self.map_version = 0
        self.rates = {}               # 各循环频率 {"slam": 9.8, ...}
        self.extra = {}

    def set_scan(self, scan, lidar_stats=None):
        with self._lock:
            self.scan = scan
            if lidar_stats is not None:
                self.lidar_stats = lidar_stats

    def set_pose(self, x_mm, y_mm, theta_deg, traj_append=True):
        with self._lock:
            self.pose = (x_mm, y_mm, theta_deg)
            if traj_append:
                if not self.traj or abs(self.traj[-1][0] - x_mm) + abs(self.traj[-1][1] - y_mm) > 20:
                    self.traj.append((x_mm, y_mm))

    def set_map(self, map_bytes, size_px, size_m):
        with self._lock:
            self.map_bytes = bytes(map_bytes)
            self.map_size_px = size_px
            self.map_size_m = size_m
            self.map_version += 1

    def set_rates(self, **rates):
        with self._lock:
            self.rates.update(rates)

    def snapshot(self):
        with self._lock:
            return {
                "scan": self.scan,
                "lidar_stats": dict(self.lidar_stats),
                "pose": self.pose,
                "traj": self.traj[-TRAJ_MAX:],
                "map_version": self.map_version,
                "map_size_px": self.map_size_px,
                "map_size_m": self.map_size_m,
                "rates": dict(self.rates),
                "extra": dict(self.extra),
            }

    def map_snapshot(self):
        with self._lock:
            return self.map_bytes, self.map_size_px, self.map_version


class WebViewer:
    def __init__(self, state, host="0.0.0.0", port=WEB_PORT, commander=None, control_status=None):
        self.state = state
        self.commander = commander            # teleop.Commander；None = 只读
        self.control_status = control_status  # 可调用，返回安全 / 实际下发等状态 dict
        self.host = host
        self.port = port
        self._png_cache = (None, None)        # (version, png bytes)
        self._req_times = []
        self._thread = None

    def _make_app(self):
        from flask import Flask, Response, jsonify, send_from_directory
        import numpy as np
        from ld19 import points_to_xy

        app = Flask(__name__, static_folder=None)
        st = self.state
        yaw = config.LIDAR_YAW_OFFSET_DEG

        @app.route("/")
        def index():
            return send_from_directory(WEB_DIR, "index.html")

        @app.route("/web/<path:name>")
        def static_files(name):
            return send_from_directory(WEB_DIR, name)

        @app.route("/state")
        def state():
            now = time.monotonic()
            self._req_times = [t for t in self._req_times if now - t < 2.0] + [now]
            snap = st.snapshot()
            scan = snap.pop("scan")
            pts = []
            scan_age = None
            if scan is not None:
                pts = points_to_xy(scan["points"], yaw_offset_deg=yaw).tolist()
                scan_age = round(now - scan.get("t", now), 3)
                snap["lidar_stats"]["rpm"] = round(scan["speed_deg_s"] / 6.0, 1)
                snap["lidar_stats"]["n_points"] = scan["n_points"]
            snap.update({
                "mode": "slam" if snap["map_version"] > 0 else "lidar",
                "points": pts,                 # 车体系 [x 前, y 左] mm
                "scan_age_s": scan_age,
                "cpu_temp_c": cpu_temp_c(),
                "web_hz": round((len(self._req_times) - 1) / 2.0, 1),
                "server_time": time.time(),
            })
            if self.commander is not None:
                snap["control"] = self.control_status() if self.control_status else self.commander.status()
            return jsonify(snap)

        if self.commander is not None:
            from flask import request
            cmd = self.commander

            def _num(d, k, default=0.0):
                try:
                    x = float(d.get(k, default))
                except (TypeError, ValueError):
                    return default
                return x if x == x and abs(x) != float("inf") else default   # 拒绝 NaN / inf

            @app.route("/api/cmd", methods=["POST"])
            def api_cmd():
                d = request.get_json(silent=True) or {}
                v, w = cmd.set("web", _num(d, "v"), _num(d, "w"))
                return jsonify({"ok": True, "v": v, "w": w, "estopped": cmd.estopped})

            @app.route("/api/limits", methods=["POST"])
            def api_limits():
                d = request.get_json(silent=True) or {}
                cmd.set_limits(d.get("max_v") and _num(d, "max_v"), d.get("max_w") and _num(d, "max_w"))
                return jsonify({"ok": True, "max_v": cmd.max_v, "max_w": cmd.max_w})

            @app.route("/api/estop", methods=["POST"])
            def api_estop():
                cmd.estop("web")
                return jsonify({"ok": True, "estopped": True})

            @app.route("/api/release", methods=["POST"])
            def api_release():
                cmd.release()
                return jsonify({"ok": True, "estopped": False})

        @app.route("/map.png")
        def map_png():
            data, n, ver = st.map_snapshot()
            if data is None:
                return Response(status=204)
            cver, cpng = self._png_cache
            if cver != ver:
                from PIL import Image
                img = Image.frombuffer("L", (n, n), data, "raw", "L", 0, 1)
                buf = io.BytesIO()
                img.save(buf, format="PNG", compress_level=1)
                cpng = buf.getvalue()
                self._png_cache = (ver, cpng)
            r = Response(cpng, mimetype="image/png")
            r.headers["Cache-Control"] = "no-store"
            return r

        return app

    def start(self):
        logging.getLogger("werkzeug").setLevel(logging.WARNING)
        app = self._make_app()
        self._thread = threading.Thread(
            target=lambda: app.run(host=self.host, port=self.port, threaded=True, use_reloader=False),
            name="web", daemon=True)
        self._thread.start()
        return self


def main():
    """只看雷达模式（L3）。"""
    from ld19 import LD19

    state = SharedState()
    lidar = LD19().start()
    WebViewer(state).start()
    print(f"网页：{web_url()}  （Ctrl-C 退出）")
    try:
        last = None
        while True:
            time.sleep(0.02)
            if lidar.error:
                print("雷达线程出错:", lidar.error)
                break
            scan = lidar.get_scan()
            if scan is not None and scan is not last:
                state.set_scan(scan, lidar.stats())
                state.set_rates(lidar=lidar.scan_rate_hz())
                last = scan
    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()


if __name__ == "__main__":
    main()
