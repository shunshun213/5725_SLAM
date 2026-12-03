"""TB6612FNG 双电机驱动（pigpio DMA PWM）。

真值表（STBY 常接 3.3 V，不受 GPIO 控制）：
  IN1/IN2 = 1/0 正转，0/1 反转，1/1 刹车，0/0 滑行；PWM 高有效。
停车 = IN1 = IN2 = 0 且 PWM = 0。所有退出路径都必须执行：
  - MotorDriver.close() / with 语句
  - atexit（正常退出、未捕获异常）
  - SIGTERM / SIGHUP → 转成 SystemExit，走 finally 与 atexit
  - 看门狗线程：超过 MOTOR_CMD_TIMEOUT_S 没有新指令自动停车（主循环卡死时保护）
  - pigpiod 守护进程内的看门狗脚本（DaemonWatchdog）：每次下指令刷新心跳，
    心跳停止超过 MOTOR_CMD_TIMEOUT_S 由 pigpiod 自己拉低电机脚。
    Python 被 kill -9、整个进程卡死（连看门狗线程都不跑）时仍然有效。
tests/stop_motors.py 仍可手动急停。

    with MotorDriver() as m:
        m.set(0.2, 0.2)          # 左、右占空比 −1..1（正 = 车轮向前）
        ...
"""
import atexit
import os
import signal
import threading
import time

import config


class Motor:
    """单个电机。duty ∈ [−1, 1]，正 = 车轮向前（已考虑 invert）。"""

    def __init__(self, pi, in1, in2, pwm, invert=False, max_duty=None,
                 freq=None, pwm_range=None):
        self.pi = pi
        self.in1, self.in2, self.pwm = in1, in2, pwm
        self.invert = invert
        self.max_duty = config.MOTOR_MAX_DUTY if max_duty is None else max_duty
        self.range = pwm_range or config.MOTOR_PWM_RANGE
        self.duty = 0.0
        import pigpio
        for g in (in1, in2, pwm):
            pi.set_mode(g, pigpio.OUTPUT)
        pi.write(in1, 0)
        pi.write(in2, 0)
        pi.set_PWM_frequency(pwm, freq or config.MOTOR_PWM_FREQ)
        pi.set_PWM_range(pwm, self.range)
        pi.set_PWM_dutycycle(pwm, 0)

    def set(self, duty):
        """设置占空比，返回实际生效值（限幅后）。"""
        d = max(-self.max_duty, min(self.max_duty, float(duty)))
        hw = -d if self.invert else d
        if hw > 0:
            self.pi.write(self.in2, 0)
            self.pi.write(self.in1, 1)
        elif hw < 0:
            self.pi.write(self.in1, 0)
            self.pi.write(self.in2, 1)
        else:
            self.pi.write(self.in1, 0)
            self.pi.write(self.in2, 0)
        self.pi.set_PWM_dutycycle(self.pwm, int(round(abs(hw) * self.range)))
        self.duty = d
        return d

    def stop(self):
        """滑行停车：IN1 = IN2 = 0，PWM = 0。"""
        self.pi.set_PWM_dutycycle(self.pwm, 0)
        self.pi.write(self.in1, 0)
        self.pi.write(self.in2, 0)
        self.duty = 0.0

    def direction(self):
        """当前指令方向（给单通道编码器用）：+1 / −1 / 0。"""
        return (self.duty > 0) - (self.duty < 0)


WD_ID_FILE = os.path.join(os.path.expanduser("~"), ".cache", "slam_motor_wd_id")


class DaemonWatchdog:
    """跑在 pigpiod 里的看门狗脚本。

    p0 = 剩余心跳数。脚本每 100 ms 把 p0 减 1；p0 < 0 时拉低全部电机脚一次，
    然后等待 p0 被重新设为非负（新的心跳）再恢复监视。
    主机每次下指令调用 feed() 把 p0 设回 N（限频 20 Hz，避免多余的 socket 往返）。
    脚本 id 记在 WD_ID_FILE：进程被 kill -9 后脚本留在 pigpiod 里继续保护，
    下次启动时先删掉旧脚本再装新的。
    """

    PERIOD_MS = 100

    def __init__(self, pi, timeout_s):
        self.pi = pi
        self.n = max(1, int(round(timeout_s * 1000 / self.PERIOD_MS)) - 1)
        P = config.PINS
        stop = " ".join(
            f"pwm {P[s]['pwm']} 0 w {P[s]['in1']} 0 w {P[s]['in2']} 0" for s in ("left", "right"))
        self.text = (
            f"tag 1 mils {self.PERIOD_MS} dcr p0 jp 1 "     # 有心跳：继续倒数
            f"{stop} "                                      # 超时：停车（只做一次）
            f"tag 2 mils {self.PERIOD_MS} lda p0 jm 2 "     # 等新的心跳
            f"jmp 1"
        )
        self._remove_stale()
        self.id = pi.store_script(self.text.encode())
        t0 = time.monotonic()
        import pigpio
        while pi.script_status(self.id)[0] == pigpio.PI_SCRIPT_INITING:
            if time.monotonic() - t0 > 2:
                raise RuntimeError("pigpiod 看门狗脚本初始化超时")
            time.sleep(0.01)
        pi.run_script(self.id, [self.n])
        self._last_feed = time.monotonic()
        os.makedirs(os.path.dirname(WD_ID_FILE), exist_ok=True)
        with open(WD_ID_FILE, "w") as f:
            f.write(str(self.id))

    def _remove_stale(self):
        try:
            with open(WD_ID_FILE) as f:
                old = int(f.read().strip())
        except (OSError, ValueError):
            return
        for fn in (self.pi.stop_script, self.pi.delete_script):
            try:
                fn(old)
            except Exception:
                pass

    def feed(self, force=False):
        now = time.monotonic()
        if force or now - self._last_feed >= 0.05:
            self.pi.update_script(self.id, [self.n])
            self._last_feed = now

    def status(self):
        st, params = self.pi.script_status(self.id)
        return st, params[0]

    def close(self):
        for fn in (self.pi.stop_script, self.pi.delete_script):
            try:
                fn(self.id)
            except Exception:
                pass
        try:
            with open(WD_ID_FILE) as f:
                if f.read().strip() == str(self.id):
                    os.remove(WD_ID_FILE)
        except OSError:
            pass


_ALL_DRIVERS = []


def _stop_all_drivers():
    for d in list(_ALL_DRIVERS):
        try:
            d.stop()
        except Exception:
            pass


def _signal_to_exit(signum, frame):
    _stop_all_drivers()
    raise SystemExit(128 + signum)


class MotorDriver:
    def __init__(self, pi=None, max_duty=None, timeout_s=None, install_signals=True, daemon_wd=None):
        if pi is None:
            import pigpio
            pi = pigpio.pi()
            if not pi.connected:
                raise RuntimeError("连不上 pigpiod：sudo systemctl start pigpiod")
            self._own_pi = True
        else:
            self._own_pi = False
        self.pi = pi
        inv = config.MOTOR_INVERT
        P = config.PINS
        self.left = Motor(pi, P["left"]["in1"], P["left"]["in2"], P["left"]["pwm"],
                          inv["left"], max_duty)
        self.right = Motor(pi, P["right"]["in1"], P["right"]["in2"], P["right"]["pwm"],
                           inv["right"], max_duty)
        self.timeout_s = config.MOTOR_CMD_TIMEOUT_S if timeout_s is None else timeout_s
        self._last_cmd = time.monotonic()
        self._lock = threading.Lock()
        self._closed = False
        self.watchdog_trips = 0
        if daemon_wd is None:
            daemon_wd = config.MOTOR_DAEMON_WD
        self.dwd = DaemonWatchdog(pi, self.timeout_s) if daemon_wd and self.timeout_s else None
        _ALL_DRIVERS.append(self)
        if len(_ALL_DRIVERS) == 1:
            atexit.register(_stop_all_drivers)
            if install_signals and threading.current_thread() is threading.main_thread():
                for sig in (signal.SIGTERM, signal.SIGHUP):
                    signal.signal(sig, _signal_to_exit)
        self._stop_evt = threading.Event()
        self._wd = None
        if self.timeout_s and self.timeout_s > 0:
            self._wd = threading.Thread(target=self._watchdog, name="motor-wd", daemon=True)
            self._wd.start()

    def set(self, left, right):
        """左右占空比 −1..1。返回限幅后的 (left, right)。"""
        with self._lock:
            if self._closed:
                return 0.0, 0.0
            self._last_cmd = time.monotonic()
            if self.dwd:
                self.dwd.feed()
            return self.left.set(left), self.right.set(right)

    def stop(self):
        with self._lock:
            self.left.stop()
            self.right.stop()

    def keepalive(self):
        """保持当前输出、只刷新看门狗（用于需要长时间恒定占空比的测试）。"""
        with self._lock:
            self._last_cmd = time.monotonic()
            if self.dwd:
                self.dwd.feed()

    def _watchdog(self):
        while not self._stop_evt.wait(0.05):
            with self._lock:
                moving = self.left.duty != 0 or self.right.duty != 0
                stale = time.monotonic() - self._last_cmd > self.timeout_s
                if moving and stale:
                    self.left.stop()
                    self.right.stop()
                    self.watchdog_trips += 1

    def close(self):
        self._stop_evt.set()
        self.stop()
        with self._lock:
            self._closed = True
            if self.dwd:
                self.dwd.close()
                self.dwd = None
        if self in _ALL_DRIVERS:
            _ALL_DRIVERS.remove(self)
        if self._own_pi:
            self.pi.stop()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False
