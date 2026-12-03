"""遥控：指令仲裁 Commander + SSH 键盘 KeyboardTeleop。

Commander（线程安全）
  - 来源 "web"：按住才走，超过 WEB_CMD_TIMEOUT_S 没有新指令视为 0
  - 来源 "keyboard"：增量式、保持（SSH 终端收不到松键事件）；SSH 断开（EOF / SIGHUP）→ 0
  - 以最后发指令的来源为准；任一来源发指令时清零其它来源的保持值，
    避免切换来源后车按旧指令突然跑出去
  - 急停：任何来源都能触发，锁定为 0，必须显式 release() 才解除

KeyboardTeleop（SSH 终端）
  w/↑ 加速  s/↓ 减速（可倒车）  a/← 左转  d/→ 右转  空格 停（v=w=0）
  x 急停 / 解除   q 退出
单独运行 `python src/teleop.py` 只打印指令，不驱动电机（检查按键用）。
"""
import os
import select
import sys
import threading
import time

import config


class Commander:
    def __init__(self, web_timeout_s=None):
        self.web_timeout = config.WEB_CMD_TIMEOUT_S if web_timeout_s is None else web_timeout_s
        self._lock = threading.Lock()
        self._src = {"web": (0.0, 0.0, 0.0), "keyboard": (0.0, 0.0, 0.0)}   # (v, w, t)
        self._last = None
        self.estopped = False
        self.estop_by = None
        self.max_v = config.TELEOP_MAX_V
        self.max_w = config.TELEOP_MAX_W

    def _clip(self, v, w):
        return (max(-self.max_v, min(self.max_v, float(v))),
                max(-self.max_w, min(self.max_w, float(w))))

    def set(self, source, v, w, now=None):
        now = time.monotonic() if now is None else now
        v, w = self._clip(v, w)
        with self._lock:
            if self.estopped:            # 急停期间的指令丢弃，解除后不会“补发”
                return 0.0, 0.0
            for k in self._src:
                if k != source:
                    self._src[k] = (0.0, 0.0, self._src[k][2])
            self._src[source] = (v, w, now)
            self._last = source
        return v, w

    def set_limits(self, max_v=None, max_w=None):
        with self._lock:
            if max_v is not None:
                self.max_v = max(0.0, min(config.DRIVE_MAX_V_MM_S, float(max_v)))
            if max_w is not None:
                self.max_w = max(0.0, min(config.DRIVE_MAX_W_DEG_S, float(max_w)))

    def estop(self, source):
        with self._lock:
            self.estopped = True
            self.estop_by = source
            for k in self._src:
                self._src[k] = (0.0, 0.0, self._src[k][2])

    def release(self):
        with self._lock:
            self.estopped = False
            self.estop_by = None

    def get(self, now=None):
        """返回 (v, w, 来源)。"""
        now = time.monotonic() if now is None else now
        with self._lock:
            if self.estopped or self._last is None:
                return 0.0, 0.0, None
            v, w, t = self._src[self._last]
            if self._last == "web" and now - t > self.web_timeout:
                return 0.0, 0.0, None
            if v == 0 and w == 0:
                return 0.0, 0.0, None
            return v, w, self._last

    def status(self):
        v, w, src = self.get()
        return {"estopped": self.estopped, "estop_by": self.estop_by, "source": src,
                "cmd_v": round(v, 1), "cmd_w": round(w, 1),
                "max_v": self.max_v, "max_w": self.max_w}


# ---------------------------------------------------------------------------

KEYS = {
    "w": "up", "\x1b[A": "up", "s": "down", "\x1b[B": "down",
    "a": "left", "\x1b[D": "left", "d": "right", "\x1b[C": "right",
    " ": "stop", "x": "estop", "q": "quit",
}


def parse_keys(buf):
    """把读到的字节串拆成按键名列表（处理方向键的 ESC 序列）。纯函数。"""
    out = []
    i = 0
    while i < len(buf):
        if buf[i] == "\x1b" and buf[i:i + 3] in KEYS:
            out.append(KEYS[buf[i:i + 3]])
            i += 3
            continue
        k = buf[i].lower()
        if k in KEYS:
            out.append(KEYS[k])
        i += 1
    return out


class KeyboardTeleop:
    """在独立线程读 SSH 终端按键，写入 Commander。stdin 不是终端时不启动。"""

    def __init__(self, commander, on_quit=None, on_status=None):
        self.cmd = commander
        self.on_quit = on_quit
        self.on_status = on_status       # 每次按键后回调，返回一行状态文字
        self.v = 0.0
        self.w = 0.0
        self._stop = threading.Event()
        self._thread = None
        self._old = None

    def available(self):
        return sys.stdin.isatty()

    def start(self):
        if not self.available():
            return None
        import termios
        import tty
        fd = sys.stdin.fileno()
        self._old = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        self._thread = threading.Thread(target=self._run, name="keyboard", daemon=True)
        self._thread.start()
        return self

    def handle(self, key):
        if key == "up":
            self.v += config.TELEOP_V_STEP
        elif key == "down":
            self.v -= config.TELEOP_V_STEP
        elif key == "left":
            self.w += config.TELEOP_W_STEP
        elif key == "right":
            self.w -= config.TELEOP_W_STEP
        elif key == "stop":
            self.v = self.w = 0.0
        elif key == "estop":
            if self.cmd.estopped:
                self.cmd.release()
            else:
                self.cmd.estop("keyboard")
            self.v = self.w = 0.0
            return
        elif key == "quit":
            self.v = self.w = 0.0
            self.cmd.set("keyboard", 0, 0)
            if self.on_quit:
                self.on_quit()
            return
        self.v, self.w = self.cmd.set("keyboard", self.v, self.w)

    def _run(self):
        fd = sys.stdin.fileno()
        while not self._stop.is_set():
            r, _, _ = select.select([fd], [], [], 0.2)
            if not r:
                continue
            data = os.read(fd, 64)
            if not data:                 # EOF：SSH 断开
                self.cmd.set("keyboard", 0, 0)
                if self.on_quit:
                    self.on_quit()
                return
            for key in parse_keys(data.decode(errors="ignore")):
                self.handle(key)
            if self.on_status:
                line = self.on_status()
                sys.stdout.write("\r" + line + "\x1b[K")
                sys.stdout.flush()

    def stop(self):
        self._stop.set()
        if self._old is not None:
            import termios
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old)
            self._old = None


HELP = "w/↑ 加速  s/↓ 减速/倒车  a/← 左转  d/→ 右转  空格 停  x 急停/解除  q 退出"


def main():
    """只测按键：打印 Commander 的输出，不驱动电机。"""
    cmd = Commander()
    done = threading.Event()
    kb = KeyboardTeleop(cmd, on_quit=done.set,
                        on_status=lambda: f"指令 {cmd.status()}")
    if kb.start() is None:
        sys.exit("stdin 不是终端（需要在 SSH 终端里运行）")
    print(HELP)
    try:
        done.wait()
    except KeyboardInterrupt:
        pass
    finally:
        kb.stop()
        print()


if __name__ == "__main__":
    main()
