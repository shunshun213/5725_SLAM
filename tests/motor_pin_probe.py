#!/usr/bin/env python3
"""电机引脚自动探测：诊断“单独驱动一个轮子不转，两轮一起才转”。

原理：TB6612 一个通道要转，必须 PWM 脚为高 且 IN1 / IN2 恰好一个为高。
两轮一起时 6 根脚全部有效，接错也能转；单独一个轮时只有 3 根脚有效，
如果左右某几根线交叉了（例如两根 PWM 对调），这 3 根脚落在两个不同通道上，哪个都不转。

步骤（每步用两个编码器自动判断哪个轮子转了，不用人看）：
  1. 复现：经 MotorDriver 分别 只转左 / 只转右 / 两轮一起
  2. 探测：6 根电机脚两两组合（15 种），一根拉高、一根给 PWM，其余全低。
     每个轮子应恰好被 2 种组合驱动，两组合的公共脚 = 它真正的 PWM 脚，另外两根 = 它的 IN 脚。
     → 自动算出实际接线、和 config.PINS 对比、给出改线 / 改配置建议
  3. 若某个轮子两两组合都不转，再试三根脚组合（20 种），用来发现 STBY 接到 GPIO 等异常

  .venv/bin/python tests/motor_pin_probe.py              # 全部步骤，占空比 30%
  .venv/bin/python tests/motor_pin_probe.py probe        # 只做探测
  .venv/bin/python tests/motor_pin_probe.py repro        # 只做复现
  选项：--duty 0.4   占空比（默认 30%，≤ MOTOR_MAX_DUTY；静摩擦大转不起来时调高）
        --ask        每步再问你哪个轮子动了（编码器不可靠时用，以你的回答为准）
        --yes        跳过安全确认

先把两个车轮架空。Ctrl-C / 异常都会停车；kill -9 时 pigpiod 看门狗 0.5 s 内拉低全部电机脚。
"""
import itertools
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
import config  # noqa: E402

P = config.PINS
SIDES = ("left", "right")
NAME = {"left": "左轮", "right": "右轮"}
MOTOR_PINS = [P[s][k] for s in SIDES for k in ("in1", "in2", "pwm")]
PHYS = {5: 29, 6: 31, 13: 33, 26: 37, 16: 36, 20: 38}        # BCM → 物理脚
ROLE = {P[s][k]: f"{'左' if s == 'left' else '右'}{k.upper()}" for s in SIDES for k in ("in1", "in2", "pwm")}

DRIVE_S = 1.2           # 每步驱动时长
SETTLE_S = 0.6          # 停车后等轮子停稳（滑行的 tick 也算进本步）
MOVE_EDGES = 4          # 一步内编码器边沿数 ≥ 此值视为“转了”


def pin_name(g):
    return f"GPIO{g}(脚{PHYS.get(g, '?')}, 配置中={ROLE.get(g, '?')})"


# ---------------- 纯逻辑（tests/test_motor_probe_logic.py 覆盖） ----------------

def deduce(pair_moves):
    """pair_moves: {frozenset({a, b}): set(动了的轮)}。
    返回 (mapping, problems)：mapping[side] = {"pwm": g, "ins": {g1, g2}}，推不出的轮不在其中。"""
    mapping, problems = {}, []
    for side in SIDES:
        pairs = [p for p, moved in pair_moves.items() if side in moved]
        if len(pairs) == 2:
            common = pairs[0] & pairs[1]
            if len(common) == 1:
                pwm = next(iter(common))
                mapping[side] = {"pwm": pwm, "ins": (pairs[0] | pairs[1]) - {pwm}}
                continue
        if not pairs:
            problems.append(f"{NAME[side]}：任何两根脚组合都不转（电源 / 电机线 / 需要三根脚？见第 3 步）")
        elif len(pairs) == 1:
            a, b = sorted(pairs[0])
            problems.append(f"{NAME[side]}：只有 GPIO{a}+GPIO{b} 能驱动 → 其中一根是 PWM，"
                            f"另一根是一个 IN；它的另一根 IN 线可能松了 / 没接到这 6 根 GPIO 上（只能单向转）")
        else:
            problems.append(f"{NAME[side]}：被 {len(pairs)} 种组合驱动（"
                            + "、".join("+".join(f"GPIO{g}" for g in sorted(p)) for p in pairs)
                            + "）→ 不符合单通道规律，可能有线短路 / 两根 GPIO 接在同一个输入上")
    return mapping, problems


def compare(mapping):
    """把推断结果和 config.PINS 对比，返回建议文字行。"""
    lines = []
    ok = True
    for side in SIDES:
        if side not in mapping:
            ok = False
            continue
        got, cfg = mapping[side], P[side]
        cfg_ins = {cfg["in1"], cfg["in2"]}
        if got["pwm"] == cfg["pwm"] and got["ins"] == cfg_ins:
            lines.append(f"  {NAME[side]}：与配置一致（PWM GPIO{cfg['pwm']}，IN GPIO{cfg['in1']}/{cfg['in2']}）")
            continue
        ok = False
        lines.append(f"  {NAME[side]}：实际 PWM = {pin_name(got['pwm'])}")
        lines.append(f"         实际 IN  = " + "、".join(pin_name(g) for g in sorted(got["ins"])))
    if ok:
        lines.append("结论：接线与 config.PINS 一致。若第 1 步单轮仍不转，那不是接线问题 → 试更高 --duty，或把输出发给 Claude。")
    elif len(mapping) == 2:
        new = {s: {"in1": min(mapping[s]["ins"]), "in2": max(mapping[s]["ins"]), "pwm": mapping[s]["pwm"]}
               for s in SIDES}
        lines.append("结论：接线与配置不符。两种修法任选其一：")
        lines.append("  A. 改线（推荐，CLAUDE.md 引脚已锁定）：断电后按上面“实际”一栏，把杜邦线挪到配置要求的物理脚：")
        for s in SIDES:
            c = P[s]
            lines.append(f"     {NAME[s]}通道 PWM → 脚{PHYS[c['pwm']]}，IN1/IN2 → 脚{PHYS[c['in1']]}/脚{PHYS[c['in2']]}")
        lines.append("  B. 不动线、改 config.PINS 为实测：")
        lines.append(f"     PINS = {new}")
        lines.append("  IN1 / IN2 谁是谁测不出（单通道编码器无方向），改完用 tests/motor_keyboard.py 看方向，"
                     "再调 config.MOTOR_INVERT。")
    return lines


# ---------------- 硬件 ----------------

def all_off(pi):
    for g in MOTOR_PINS:
        pi.write(g, 0)          # write 同时停掉该脚上的 PWM


def ask_moved():
    while True:
        a = input("  哪个轮子动了？l 左 / r 右 / b 两个 / n 都没动：").strip().lower()
        if a in ("l", "r", "b", "n"):
            return {"l": {"left"}, "r": {"right"}, "b": {"left", "right"}, "n": set()}[a]


class Runner:
    def __init__(self, m, encs, ask):
        self.m, self.pi, self.encs, self.ask = m, m.pi, encs, ask

    def step(self, label, start, keep=None):
        """start() 开始驱动；keep() 在驱动期间周期调用（默认喂看门狗）。返回 (动了的轮, 各轮边沿数)。"""
        e0 = {s: self.encs[s].stats()["edges"] for s in SIDES}
        start()
        t0 = time.monotonic()
        while time.monotonic() - t0 < DRIVE_S:
            (keep or self.m.keepalive)()
            time.sleep(0.05)
        all_off(self.pi)
        self.m.stop()
        time.sleep(SETTLE_S)
        de = {s: self.encs[s].stats()["edges"] - e0[s] for s in SIDES}
        moved = {s for s in SIDES if de[s] >= MOVE_EDGES}
        mark = "、".join(NAME[s] for s in SIDES if s in moved) or "都没动"
        print(f"  {label:<34} 编码器边沿 左 {de['left']:4d} 右 {de['right']:4d} → {mark}")
        if self.ask:
            moved = ask_moved()
        return moved, de


def repro(r, duty):
    print(f"\n== 1. 复现（经 MotorDriver，{duty:.0%}，各 {DRIVE_S} s）")
    res = {}
    for label, l, rr in (("只转左轮", duty, 0), ("只转右轮", 0, duty), ("两轮一起", duty, duty)):
        res[label], _ = r.step(label, lambda l=l, rr=rr: r.m.set(l, rr),
                               keep=lambda l=l, rr=rr: r.m.set(l, rr))
    if res["只转左轮"] == {"left"} and res["只转右轮"] == {"right"}:
        print("  单轮都能单独转 → 正常")
    elif not res["两轮一起"]:
        print("  两轮一起编码器也没反应：车轮真没转 → 查电池 / VM；转了 → 编码器不工作，加 --ask 重跑")
    else:
        print("  已复现：单轮不正常，两轮一起能转")
    return res


def probe_pairs(r, duty, rng):
    print(f"\n== 2. 两两组合探测（15 种，一根拉高、一根 {duty:.0%} PWM，其余全低）")
    moves = {}
    for a, b in itertools.combinations(MOTOR_PINS, 2):
        def start(a=a, b=b):
            all_off(r.pi)
            r.pi.write(a, 1)
            r.pi.set_PWM_dutycycle(b, int(round(duty * rng)))
        label = f"GPIO{a:<2}({ROLE[a]}) + GPIO{b:<2}({ROLE[b]})"
        moves[frozenset((a, b))], _ = r.step(label, start)
    return moves


def probe_triples(r, duty, rng):
    print(f"\n== 3. 三根脚组合（20 种，两根拉高、一根 {duty:.0%} PWM）")
    hits = []
    for a, b, c in itertools.combinations(MOTOR_PINS, 3):
        def start(a=a, b=b, c=c):
            all_off(r.pi)
            r.pi.write(a, 1)
            r.pi.write(b, 1)
            r.pi.set_PWM_dutycycle(c, int(round(duty * rng)))
        moved, _ = r.step(f"GPIO{a}+GPIO{b}+GPIO{c}", start)
        if moved:
            hits.append(((a, b, c), moved))
    if hits:
        print("  能驱动的三根脚组合：")
        for pins, moved in hits:
            print("    " + " + ".join(pin_name(g) for g in pins) + " → " + "、".join(NAME[s] for s in moved))
    else:
        print("  三根脚也不转 → 不是 GPIO 接线问题：查该轮电机线（AO/BO）、VM 电池、TB6612 STBY 是否接 3.3 V")


def main():
    args, skip = [], False
    for a in sys.argv[1:]:
        if skip:
            skip = False
        elif a == "--duty":
            skip = True                     # 跳过 --duty 的值
        elif not a.startswith("--"):
            args.append(a)
    mode = args[0] if args else "all"
    if mode not in ("all", "repro", "probe"):
        sys.exit(__doc__)
    duty = float(sys.argv[sys.argv.index("--duty") + 1]) if "--duty" in sys.argv else config.MOTOR_TEST_MAX_DUTY
    duty = min(duty, config.MOTOR_MAX_DUTY)
    ask = "--ask" in sys.argv
    if "--yes" not in sys.argv:
        a = input(f"安全确认：两个车轮都已架空？占空比 {duty:.0%}，每步 {DRIVE_S} s，共约 "
                  f"{(18 if mode == 'all' else 15 if mode == 'probe' else 3) * (DRIVE_S + SETTLE_S):.0f} s。继续 [y/N] ")
        if a.strip().lower() != "y":
            sys.exit("已取消")

    import pigpio
    from encoder import WheelEncoder
    from motor import MotorDriver
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit("连不上 pigpiod：sudo systemctl start pigpiod")
    encs = {s: WheelEncoder(pi, config.ENCODER_PINS[s]) for s in SIDES}
    try:
        with MotorDriver(pi=pi, max_duty=duty) as m:     # 初始化引脚、看门狗、退出必停车
            rng = config.MOTOR_PWM_RANGE
            for g in MOTOR_PINS:                         # IN 脚也可能被当 PWM 脚用
                pi.set_PWM_frequency(g, config.MOTOR_PWM_FREQ)
                pi.set_PWM_range(g, rng)
            all_off(pi)
            r = Runner(m, encs, ask)
            try:
                if mode in ("all", "repro"):
                    repro(r, duty)
                if mode in ("all", "probe"):
                    moves = probe_pairs(r, duty, rng)
                    mapping, problems = deduce(moves)
                    print("\n== 推断结果")
                    for p in problems:
                        print("  " + p)
                    for line in compare(mapping):
                        print(line)
                    if any(s not in mapping for s in SIDES):
                        probe_triples(r, duty, rng)
                    if not any(moves.values()):
                        print("提示：所有组合编码器都没反应。若轮子其实转了 → 编码器问题，加 --ask 重跑；"
                              "没转 → 试 --duty 0.4 或查电池")
            except KeyboardInterrupt:
                print("\nCtrl-C")
            finally:
                all_off(pi)
                m.stop()
    finally:
        for e in encs.values():
            e.close()
        pi.stop()


if __name__ == "__main__":
    main()
