# -*- coding: utf-8 -*-
"""arm_gid.py — R2 机械臂（2x 宇树 6014 + 灵足 05）重力辨识 / 验收

为什么不用 tools/arm_lab.py 的 sweep：那套是 R1 灵足臂的位姿表（q1 增大=抬起、
q2 减小=展开），本臂方向相反、行程也不同。这里按本臂实测方向重写：

    q1 只能减小（向前/向下），竖直死点在 q1≈1.57
    q2 只能增大（与 q1 反向），硬死点在 q2≈0.00

做法（与 arm_task.md §6 一致）：
    1. 双向扫描同一组位姿（fwd + rev）
    2. 同一目标点正反两次取平均 —— 输出侧静摩擦 ~0.6 N·m 正好抵消
    3. 6 参数相位形式最小二乘
    4. 下发 SET_GRAVITY，在**没参与拟合**的位姿上做开/关对比

用法：
    python tools/arm_gid.py --step sweep     # 扫描 + 拟合，打印系数
    python tools/arm_gid.py --step apply     # 下发拟合值
    python tools/arm_gid.py --step verify    # 开/关对比（用固件里的系数）
    python tools/arm_gid.py --step all       # 一条跑完
"""
import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import arm_lab as A                     # Ocd / Arm / settle / _solve_ls

FIT_JSON = os.path.join(HERE, "logs", "arm_gid_r2_fit.json")

Q1 = [1.40, 1.30, 1.20, 1.10, 1.00, 0.90, 0.80, 0.70]
Q2 = [0.15, 0.50, 0.85]
SKIP = lambda q1, q2: (q1 > 1.32 and q2 > 0.75)
VERIFY = [(1.45, 0.15), (1.30, 0.50), (1.15, 0.25), (1.00, 0.70), (0.90, 0.40), (0.75, 0.80)]


def connect(ocd_addr):
    host, _, port = ocd_addr.partition(":")
    ocd = A.Ocd(host, int(port or 4444), timeout=10)
    arm = A.Arm(ocd, A.load_symbols())
    arm.widen_online(3000000)          # SWD halts would trip the 200 ms offline window
    arm.calibrated(True)
    arm.gains(150.0, 3.0, 150.0, 3.0)
    arm.set_traj(0.40, 1.8)
    arm.mode("JOINT")
    A.wait_until(arm, lambda x: x["state"] == 3 and (x["flags"] & 0x04), timeout=15.0, where="enable")
    return arm


def goto(arm, t1, t2, tmo=9.0):
    arm.joint(t1, t2)
    t0 = time.time()
    while time.time() - t0 < tmo:
        o = arm.read_obs()
        if o["fault"]:
            return None
        if abs(o["q1"] - t1) < 0.06 and abs(o["q2"] - t2) < 0.06 \
           and abs(o["dq1"]) < 0.45 and abs(o["dq2"]) < 0.45:
            return o
        time.sleep(0.08)
    return None


def avg(arm, n=8, dt=0.05):
    acc = {}
    for _ in range(n):
        o = arm.read_obs()
        for k in ("q1", "q2", "tau1", "tau2"):
            acc[k] = acc.get(k, 0.0) + o[k]
        time.sleep(dt)
    return {k: v / n for k, v in acc.items()}


def fit6(paired):
    M, y = [], []
    for r in paired:
        q1, q2 = r["q1"], r["q2"]
        s = q1 + q2
        M.append([math.cos(q1), -math.sin(q1), math.cos(s), -math.sin(s), 1.0, 0.0]); y.append(r["tau1"])
        M.append([0.0, 0.0, math.cos(s), -math.sin(s), 0.0, 1.0]); y.append(r["tau2"])
    x, rms, _ = A._solve_ls(M, y)
    return x, rms


def do_sweep(arm):
    poses = [(q1, q2) for q1 in Q1 for q2 in Q2 if not SKIP(q1, q2)]
    by = {}
    for name, seq in (("fwd", poses), ("rev", poses[::-1])):
        print("=== %s (%d) ===" % (name, len(seq)))
        for (t1, t2) in seq:
            o = goto(arm, t1, t2)
            if o is None:
                o = arm.read_obs()
                print("  skip (%.2f,%.2f) q=(%.3f,%.3f) flt=%d" % (t1, t2, o["q1"], o["q2"], o["fault"]))
                if o["fault"]:
                    arm.clear(); time.sleep(0.4); arm.mode("JOINT"); time.sleep(0.6)
                continue
            by.setdefault((t1, t2), []).append(avg(arm))
            m = by[(t1, t2)][-1]
            print("  (%.2f,%.2f) q=(%.4f,%.4f) tau=(%+.3f,%+.3f)"
                  % (t1, t2, m["q1"], m["q2"], m["tau1"], m["tau2"]))

    paired = []
    for key in sorted(by):
        g = by[key]
        if len(g) < 2:
            continue
        paired.append({"q1": sum(r["q1"] for r in g) / len(g),
                       "q2": sum(r["q2"] for r in g) / len(g),
                       "tau1": sum(r["tau1"] for r in g) / len(g),
                       "tau2": sum(r["tau2"] for r in g) / len(g)})
    x, rms = fit6(paired)
    gac, gas, gbc, gbs, gc1, gc2 = x
    print("\npaired %d poses, rms=%.4f N.m" % (len(paired), rms))
    print("  gac=%+.5f gas=%+.5f gbc=%+.5f gbs=%+.5f gc1=%+.5f gc2=%+.5f" % x)
    print("  ga=%.3f N.m phase1=%+.1f deg | gb=%.3f N.m phase2=%+.1f deg"
          % (math.hypot(gac, gas), math.degrees(math.atan2(gas, gac)),
             math.hypot(gbc, gbs), math.degrees(math.atan2(gbs, gbc))))
    os.makedirs(os.path.dirname(FIT_JSON), exist_ok=True)
    json.dump({"coef": list(x), "rms": rms, "paired": paired}, open(FIT_JSON, "w"), indent=2)
    print("saved %s" % FIT_JSON)
    return x, rms


def load_fit():
    if not os.path.exists(FIT_JSON):
        raise SystemExit("no fit yet: run --step sweep")
    return json.load(open(FIT_JSON))["coef"]


def do_verify(arm):
    def run(tag):
        rows = []
        for (t1, t2) in VERIFY:
            if goto(arm, t1, t2) is None:
                print("  %s FAULT at (%.2f,%.2f)" % (tag, t1, t2)); continue
            time.sleep(4.0)                     # let the integrator settle
            m = avg(arm, 12, 0.08)
            rows.append((m["q1"] - t1, m["q2"] - t2))
            print("  [%-3s] (%.2f,%.2f) err=(%+.4f,%+.4f) tau=(%+.2f,%+.2f)"
                  % (tag, t1, t2, m["q1"] - t1, m["q2"] - t2, m["tau1"], m["tau2"]))
        return rows

    print("--- ff OFF ---")
    arm.gravity(0, 0, 0, 0, 0, 0)
    off = run("off")
    print("--- ff ON (fitted) ---")
    x = load_fit()
    arm.mode("DAMP"); time.sleep(0.4)
    arm.gravity(*x)
    arm.mode("JOINT"); time.sleep(0.6)
    on = run("on")
    f = lambda rows: sum(abs(a) + abs(b) for a, b in rows) / max(1, len(rows))
    print("\nmean |err|: off %.4f -> on %.4f rad" % (f(off), f(on)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ocd", default="127.0.0.1:4444")
    ap.add_argument("--step", default="all", choices=["sweep", "apply", "verify", "all"])
    a = ap.parse_args()
    arm = connect(a.ocd)
    if a.step in ("sweep", "all"):
        do_sweep(arm)
    if a.step in ("apply", "all"):
        x = load_fit()
        arm.gravity(*x)
        print("applied SET_GRAVITY %s" % (["%+.5f" % v for v in x],))
        print("  (bake these into arm_task.h ARM_GRAV_*_DEFAULT to make it survive reboot)")
    if a.step in ("verify", "all"):
        do_verify(arm)
    o = arm.read_obs()
    print("final: state=%s fault=%d q=(%.4f,%.4f)"
          % (A.STATE.get(o["state"]), o["fault"], o["q1"], o["q2"]))


if __name__ == "__main__":
    main()
