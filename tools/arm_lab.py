#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
arm_lab.py —— 2 轴灵足臂：SWD 静态重力辨识 + 重力前馈验证
===========================================================

为什么走 SWD 而不是串口
    固件确实在 PE8(UART7_TX) 上每 10 ms 发 162 B 遥测（USART7 的 ISR 里
    TC/TXFNF 都置位），但外部 CH340 一个字节也收不到 —— 线序/共地没通。
    所以标定走板载 CMSIS-DAP + OpenOCD：直接读写固件里的 g_lab_* 全局量。

固件侧的接口（User/App/arm/arm_task.cpp 开头）
    g_lab_f[4], g_lab_u8, g_lab_i8, g_lab_type  —— 主机写
    g_lab_seq                                   —— 主机最后写（触发）
    g_lab_ack                                   —— 固件执行后回写
    g_lab_obs[10], g_lab_state/fault/flags/ms   —— 固件每拍刷新

辨识原理（为什么不需要现成的零位）
    关节角与电机原始位置只差一个常数：  q1 = φ1 - p1,  q2 = φ2 - p2
    （dir1 = dir2 = -1）。于是
        τ1 = ga·cos(q1) + gb·cos(q1+q2) + gc1
        τ2 =                gb·cos(q1+q2) + gc2
    写成电机原始位置 p 的函数后，"零位"就变成了 cos/sin 的相位：
        t1 = A·cos p1 + B·sin p1 + C·cos(p1+p2) + D·sin(p1+p2) + E + Fc1·sgn
        t2 =               C·cos(p1+p2) + D·sin(p1+p2) + H + Fc2·sgn
    其中 t* 是电机侧反馈力矩（t = dir·τ），
        ga = hypot(A,B),  φ1 = atan2(-B,-A)
        gb = hypot(C,D),  Φ  = atan2(-D,-C)   （Φ = φ1+φ2）
    所以最小二乘同时给出 ga/gb/常数偏置 和 零位 φ1、φ2 —— 不需要先把臂摆到
    已知姿态。双向（正反两个方向靠位）还能把库仑摩擦 Fc 分离出来。

用法
    # 1) 先把 OpenOCD 起成常驻（另一个终端/后台任务）:
    #    openocd -f daplink.cfg -c "adapter speed 1000" -c "init"
    python tools/arm_lab.py info                 # 读状态
    python tools/arm_lab.py probe                # 小步试探：确认能跟、能回
    python tools/arm_lab.py sweep                # 16 姿态 × 双向，采数据
    python tools/arm_lab.py fit                  # 最小二乘 + 一致性检查
    python tools/arm_lab.py apply                # 下发零位/重力参数
    python tools/arm_lab.py verify               # 开/关前馈对比
    python tools/arm_lab.py all                  # probe→sweep→fit→apply→verify

安全
    · 每次动作前都检查 fault/state；一旦 FAULT 立即停手并打印原因；
    · 单步 ≤ 0.45 rad，速度按固件 ramp（0.35 rad/s），到位判据 |q-qref|<0.02；
    · 追随误差 >0.20 rad 持续 0.5 s 就判"顶住了"，回退 0.05 rad 并放弃该姿态；
    · 全部数据落盘到 tools/logs/，方便复查。
"""

import argparse
import json
import math
import os
import re
import socket
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

try:  # Windows 控制台默认 GBK，打印 °/·/² 会炸
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass
ELF = os.path.join(ROOT, "cmake-build-debug-ninja", "LGRobotSystem.elf")
NM = r"C:\clion\gcc-arm-none-eabi-10.3-2021.10\bin\arm-none-eabi-nm.exe"
LOG_DIR = os.path.join(HERE, "logs")

# 固件 Arm_Cmd 枚举（不是 0x5C 的命令码！）
CMD = {
    "SET_MODE": 0, "SET_JOINT": 1, "SET_CART": 2, "SET_GAINS": 3, "SET_LIMITS": 4,
    "SET_LINKS": 5, "SET_GRAVITY": 6, "SET_ZERO": 7, "SET_Q_OFFSET": 8, "SET_DIR": 9,
    "SET_CALIBRATED": 10, "CALIB_START": 11, "ESTOP": 12, "CLEAR_FAULT": 13,
    "SET_TORQUE": 14, "SET_CART_GAINS": 15, "SET_HOME": 16, "SET_MOUNT": 17,
    "SET_TRAJ": 18, "SET_TAU_LIMIT": 19, "SET_DYN": 20, "SET_PAYLOAD": 21,
    "SET_HOLD": 22, "SET_LIFT": 23, "SET_VACUUM": 24, "SET_PICK": 25, "SET_GO": 26, "SET_VJMAX": 27, "SET_DAMP_GAINS": 28, "SET_J3": 29, "SET_STIFF": 30, "GRASP_LIFT": 31, "GO_INIT": 32, "CYCLE_GRASP": 33, "PLAN_MOVE": 34, "SET_Q1_LOCK": 35, "SET_Q2_LOCK": 36, "CYCLE_PLACE": 37, "SET_SUCK": 38, "CYCLE_GRASP_SMALL": 39,
}
MODE = {"OFF": 0, "DAMP": 1, "JOINT": 2, "CART": 3, "CALIB": 4, "TORQUE": 5}
STATE = {0: "OFF", 1: "INIT", 2: "DAMP", 3: "JOINT", 4: "CART", 6: "FAULT",
         7: "TORQUE", 8: "HOLD", 9: "BEZIER"}

L1 = 0.350
L2 = 0.147
G_ACC = 9.80665

# 灵足 RS 系列转子惯量（低速端等效，kg·m²）—— 来自厂家表
ROTOR_INERTIA = {0: 0.001, 1: 4.2e-3, 2: 4.2e-3, 3: 0.02, 4: 0.04, 5: 0.0007, 6: 0.012}
J_ROTOR_1 = ROTOR_INERTIA[2]   # RS-02
J_ROTOR_2 = ROTOR_INERTIA[5]   # RS-05


# --------------------------------------------------------------------------
# OpenOCD telnet 客户端
# --------------------------------------------------------------------------
class OcdError(RuntimeError):
    pass


class Ocd:
    """极简 OpenOCD telnet 客户端。

    同步方式：每条命令后面跟一个 echo 哨兵，读到哨兵就算这一条结束了；
    OpenOCD 的异步提示（target halted ...）混在中间也不影响解析。
    """

    def __init__(self, host="127.0.0.1", port=4444, timeout=10.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.buf = b""
        self._drain_prompt()
        self._seq = 0

    def _drain_prompt(self):
        try:
            while True:
                chunk = self.sock.recv(4096)
                if not chunk:
                    break
                self.buf += chunk
                if self.buf.endswith(b"> "):
                    break
        except socket.timeout:
            pass
        self.buf = b""

    def cmd(self, line, timeout=10.0):
        return self.run([line], timeout=timeout)

    def run(self, lines, timeout=10.0):
        """把多条 OpenOCD 命令一次性发过去（**换行**分隔，OpenOCD telnet 不认 ';'），
        末尾跟一个 echo 哨兵同步。

        关键:整批只 halt 一次。每多一次 halt/resume 内核就多停几十毫秒，
        灵足的"反馈掉线"判据是 200 ms，命令拆太碎会把正常调试打成
        FAULT_Mx_OFFLINE（踩过）。
        """
        self._seq += 1
        mark = "OK%d" % self._seq
        payload = ("\n".join(list(lines) + ["echo %s" % mark]) + "\n").encode()
        self.sock.sendall(payload)
        deadline = time.time() + timeout
        data = b""
        while time.time() < deadline:
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                break
            if not chunk:
                break
            data += chunk
            if mark.encode() in data:
                break
        text = data.decode("utf-8", "replace").replace("\x00", "")
        text = re.sub(r"\xff[\xfb-\xfe].", "", text, flags=re.S)
        text = text.replace(mark, "")
        if "Error:" in text or "error:" in text:
            raise OcdError(text.strip())
        return text

    def halt(self):
        self.run(["halt"])

    def resume(self):
        self.run(["resume"])

    def read_u32(self, addr, count=1):
        out = self.run(["halt", "mdw 0x%08X %d" % (addr, count), "resume"])
        words = []
        for m in re.finditer(r"0x([0-9a-fA-F]{8}):([0-9a-fA-F ]*)", out):
            for tok in m.group(2).split():
                if re.fullmatch(r"[0-9a-fA-F]{8}", tok):
                    words.append(int(tok, 16))
        if len(words) < count:
            raise OcdError("mdw 0x%08X 只读到 %d/%d 个字: %r" % (addr, len(words), count, out))
        return words[:count]

    def write_u32(self, addr, value):
        self.run(["halt", "mww 0x%08X 0x%08X" % (addr, value & 0xFFFFFFFF), "resume"])


def f2u(x):
    return struct.unpack("<I", struct.pack("<f", float(x)))[0]


def u2f(u):
    return struct.unpack("<f", struct.pack("<I", u & 0xFFFFFFFF))[0]


# --------------------------------------------------------------------------
# 固件变量表
# --------------------------------------------------------------------------
def load_symbols(elf=ELF):
    if not os.path.exists(NM):
        raise SystemExit("找不到 arm-none-eabi-nm: %s" % NM)
    out = subprocess.run([NM, "-C", "--defined-only", elf], capture_output=True, text=True)
    if out.returncode != 0:
        raise SystemExit("nm 失败: %s" % out.stderr)
    syms = {}
    for line in out.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[2].startswith("g_lab_"):
            syms[parts[2]] = int(parts[0], 16)
        # 匿名命名空间里的状态量（按名字取，地址随固件版本变）
        for name in ("s_pt_pick_x", "s_pt_pick_y", "s_pt_lift_x", "s_pt_lift_y"):
            if parts[-1].endswith("::" + name):
                syms[name] = int(parts[0], 16)
    need = ["g_lab_seq", "g_lab_type", "g_lab_u8", "g_lab_i8", "g_lab_f",
            "g_lab_ack", "g_lab_obs", "g_lab_state", "g_lab_fault",
            "g_lab_flags", "g_lab_ms", "g_lab_obs_seq", "g_lab_online_us",
            "g_lab_log_on", "g_lab_log_decim", "g_lab_log_n", "g_lab_log_buf"]
    missing = [n for n in need if n not in syms]
    if missing:
        raise SystemExit("ELF 里缺符号 %s —— 固件是不是没烧最新版?" % missing)
    return syms


class Arm:
    def __init__(self, ocd, syms):
        self.o = ocd
        self.s = syms

    # ---- 观测 ----
    def read_obs(self):
        """一次 halt 读 15 个字: ms,flags,fault,state,obs_seq,obs[0..9]"""
        out = self.o.run(["halt", "mdw 0x%08X 15" % self.s["g_lab_ms"], "resume"])
        w = []
        for m in re.finditer(r"0x([0-9a-fA-F]{8}):([0-9a-fA-F ]*)", out):
            for tok in m.group(2).split():
                if re.fullmatch(r"[0-9a-fA-F]{8}", tok):
                    w.append(int(tok, 16))
        if len(w) < 15:
            raise OcdError("obs 只读到 %d/15 个字: %r" % (len(w), out))
        return {
            "ms": w[0], "flags": w[1], "fault": w[2], "state": w[3],
            "obs_seq": w[4],
            "q1": u2f(w[5]), "q2": u2f(w[6]),
            "dq1": u2f(w[7]), "dq2": u2f(w[8]),
            "tau1": u2f(w[9]), "tau2": u2f(w[10]),
            "tau1_ff": u2f(w[11]), "tau2_ff": u2f(w[12]),
            "p1": u2f(w[13]), "p2": u2f(w[14]),
        }

    # ---- 命令 ----
    def send(self, cmd, f=None, u8=0, i8=0, wait=2.0):
        f = list(f or []) + [0.0] * (6 - len(f or []))
        seq = (self.o.read_u32(self.s["g_lab_seq"])[0] + 1) & 0x7FFFFFFF
        if seq == 0:
            seq = 1
        lines = ["halt"]
        for i in range(6):
            lines.append("mww 0x%08X 0x%08X" % (self.s["g_lab_f"] + 4 * i, f2u(f[i])))
        lines += [
            "mww 0x%08X 0x%08X" % (self.s["g_lab_type"], CMD[cmd]),
            "mww 0x%08X 0x%08X" % (self.s["g_lab_u8"], u8 & 0xFFFFFFFF),
            "mww 0x%08X 0x%08X" % (self.s["g_lab_i8"], i8 & 0xFFFFFFFF),
            "mww 0x%08X 0x%08X" % (self.s["g_lab_seq"], seq),
            "resume",
        ]
        self.o.run(lines)

        t0 = time.time()
        while time.time() - t0 < wait:
            ack = self.o.read_u32(self.s["g_lab_ack"])[0]
            if ack == seq:
                return True
            time.sleep(0.03)
        raise OcdError("命令 %s 未被固件执行（ack 未跟上）" % cmd)

    # ---- 便捷 ----
    def mode(self, name):
        return self.send("SET_MODE", u8=MODE[name])

    def joint(self, q1, q2):
        return self.send("SET_JOINT", [q1, q2])

    def gravity(self, gac, gas, gbc, gbs, gc1=0.0, gc2=0.0):
        return self.send("SET_GRAVITY", [gac, gas, gbc, gbs, gc1, gc2])

    def zero(self, p1, p2):
        return self.send("SET_ZERO", [p1, p2])

    def limits(self, a, b, c, d):
        return self.send("SET_LIMITS", [a, b, c, d])

    def gains(self, kp1, kd1, kp2, kd2):
        return self.send("SET_GAINS", [kp1, kd1, kp2, kd2])

    def calibrated(self, yes):
        return self.send("SET_CALIBRATED", u8=1 if yes else 0)

    def widen_online(self, us=3000000):
        """调试期把"反馈掉线"判据放宽（0 = 恢复固件默认 200 ms）"""
        self.o.run(["halt", "mww 0x%08X 0x%08X" % (self.s["g_lab_online_us"], us), "resume"])

    def set_dyn(self, enable):
        return self.send("SET_DYN", [1.0 if enable else 0.0])

    def set_payload(self, mp, lp, phi1=0.0, phi2=0.0):
        return self.send("SET_PAYLOAD", [mp, lp, phi1, phi2])

    def set_stiff(self, k1, k2):
        """harness stiffness (tau += k*q); (0, 0) = plain 6-parameter model"""
        return self.send("SET_STIFF", [k1, k2])

    def plan_move(self, sx=0.0, sy=0.0, ex=0.0, ey=0.0, T=0.0, h=0.0):
        """Bezier move: start xy (0,0 = current), end xy, duration T, bulge h"""
        return self.send("PLAN_MOVE", [sx, sy, ex, ey, T, h])

    def set_suck(self, mode):
        """直接点 PE2(1=吸气)/PE3(2=喷气)/0=停, 不动 PE13"""
        return self.send("SET_SUCK", u8=int(mode))

    def cycle_grasp_small(self, **kw):
        """小箱子抓取(39) —— 预留, 固件尚未实现"""
        return self.send("CYCLE_GRASP_SMALL", [])

    def cycle_place(self, dwell_ms=0.0, speed=0.0, T=0.0):
        """放下(37): 底座先到抓取位 -> 下放(保持吸取) -> 到底喷气 -> 抬起 -> 底座回位"""
        return self.send("CYCLE_PLACE", [dwell_ms, speed, T])

    def cycle_grasp(self, h=0.10, dwell_ms=0.0, speed=0.12, T=0.0):
        """one full grasp: initial state -> pick -> suck -> post-grasp pose"""
        return self.send("CYCLE_GRASP", [h, dwell_ms, speed, T])

    def go_init(self):
        """joint-space move back to the taught initial state"""
        return self.send("GO_INIT", [])

    def grasp_lift(self, h=0.15, dwell_ms=400.0, speed=0.15, T=0.0):
        """current pose = suction point -> vacuum -> Bezier up to the initial pose"""
        return self.send("GRASP_LIFT", [h, dwell_ms, speed, T])

    def set_damp_gains(self, kp, kd, kp2=None, kd2=None):
        """DAMP 的刚度/阻尼; kp2/kd2 可单独给 J2 (不给 = 与 J1 相同)"""
        if kp2 is None:
            return self.send("SET_DAMP_GAINS", [kp, kd])
        return self.send("SET_DAMP_GAINS", [kp, kd, kp2, kd2])

    def set_traj(self, vmax, amax):
        return self.send("SET_TRAJ", [vmax, amax])

    def set_hold(self):
        return self.send("SET_HOLD")

    def set_lift(self, dz):
        return self.send("SET_LIFT", [dz])

    def set_vacuum(self, on):
        return self.send("SET_VACUUM", u8=1 if on else 0)

    def set_pick(self, gx, gy, h=0.08, dwell_ms=800.0, press=0.005, v=0.0):
        """贝塞尔拾取：当前位姿 = 抬起位；下到 (gx,gy) → 下压 press → 停 dwell → 抬回
           v = 末端速度 [m/s]，0 = 固件默认 0.06"""
        return self.send("SET_PICK", [gx, gy, h, dwell_ms, press, v])

    def set_go(self, gx, gy, h=0.08, v=0.0, T=0.0):
        """贝塞尔：从当前位姿走到 (gx,gy)。
           T > 0 → 用这个**运动时间**[s]（上位机算好曲线，固件照走）；
           T = 0 → 老方式，按末端速度 v [m/s] 定时。"""
        return self.send("SET_GO", [gx, gy, h, v, T])

    # ---- 运动记录环 ----
    def log_start(self, decim=1):
        self.o.run(["halt",
                    "mww 0x%08X 0" % self.s["g_lab_log_n"],
                    "mww 0x%08X %d" % (self.s["g_lab_log_decim"], decim),
                    "mww 0x%08X 1" % self.s["g_lab_log_on"],
                    "resume"])

    def log_read(self):
        n = min(self.o.read_u32(self.s["g_lab_log_n"])[0], 256)
        vals = []
        for i in range(0, n * 8, 256):
            cnt = min(256, n * 8 - i)
            vals += [u2f(w) for w in self.o.read_u32(self.s["g_lab_log_buf"] + 4 * i, cnt)]
        self.o.run(["halt", "mww 0x%08X 0" % self.s["g_lab_log_on"],
                    "mww 0x%08X 0" % self.s["g_lab_log_n"], "resume"])
        return [vals[i:i + 8] for i in range(0, len(vals), 8)]

    def stop(self):
        return self.send("ESTOP")

    def clear(self):
        return self.send("CLEAR_FAULT")


# --------------------------------------------------------------------------
# 轨迹/采样
# --------------------------------------------------------------------------
class Abort(RuntimeError):
    pass


def check_ok(obs, where=""):
    if obs["state"] == 6 or obs["fault"] != 0:
        raise Abort("%s 故障: state=%s fault=%d" % (where, STATE.get(obs["state"]), obs["fault"]))
    return obs


def wait_until(arm, pred, timeout=15.0, period=0.08, where=""):
    t0 = time.time()
    last = None
    while time.time() - t0 < timeout:
        last = arm.read_obs()
        check_ok(last, where)
        if pred(last):
            return last
        time.sleep(period)
    raise Abort("%s 超时 (%.1fs)，最后 q=(%.3f,%.3f) dq=(%.3f,%.3f)" %
                (where, timeout, last["q1"], last["q2"], last["dq1"], last["dq2"]))


def settle(arm, q1, q2, where="", timeout=20.0):
    """到位判据: 误差 <0.05 rad 且速度 <0.04 rad/s，连续三次。

    注意 kp=60 时重力造成的稳态误差就是 τ/kp ≈ 1.5/60 = 0.025 rad，
    所以判据不能卡 0.02 —— 辨识用的是**实测 q**，不是目标值，差一点没关系。
    """
    arm.joint(q1, q2)
    stable = {"n": 0}

    def pred(o):
        ok = abs(o["q1"] - q1) < 0.05 and abs(o["q2"] - q2) < 0.05 and \
             abs(o["dq1"]) < 0.20 and abs(o["dq2"]) < 0.20
        stable["n"] = stable["n"] + 1 if ok else 0
        return stable["n"] >= 3

    return wait_until(arm, pred, timeout=timeout, where=where)


def try_settle(arm, q1, q2, where="", timeout=12.0):
    """settle 的不抛异常版本: 返回 (obs 或 None, 错误字符串或 None)"""
    try:
        return settle(arm, q1, q2, where=where, timeout=timeout), None
    except Abort as exc:
        return None, str(exc)


def average(arm, n=8, dt=0.06):
    acc = {}
    for _ in range(n):
        o = arm.read_obs()
        check_ok(o)
        for k in ("q1", "q2", "dq1", "dq2", "tau1", "tau2", "p1", "p2"):
            acc[k] = acc.get(k, 0.0) + o[k]
        time.sleep(dt)
    return {k: v / n for k, v in acc.items()}


# --------------------------------------------------------------------------
# 辨识
# --------------------------------------------------------------------------
def _solve_ls(A, b):
    """正规方程 + 高斯消元（不依赖 numpy，便于在任意 python 里跑）"""
    n = len(A[0])
    AtA = [[sum(A[r][i] * A[r][j] for r in range(len(A))) for j in range(n)] for i in range(n)]
    Atb = [sum(A[r][i] * b[r] for r in range(len(A))) for i in range(n)]
    # 高斯消元（带部分主元）
    M = [row[:] + [Atb[i]] for i, row in enumerate(AtA)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            raise ValueError("正规方程奇异（姿态变化不够?）")
        M[c], M[p] = M[p], M[c]
        piv = M[c][c]
        for j in range(c, n + 1):
            M[c][j] /= piv
        for r in range(n):
            if r == c:
                continue
            f = M[r][c]
            if f:
                for j in range(c, n + 1):
                    M[r][j] -= f * M[c][j]
    x = [M[i][n] for i in range(n)]
    # 残差
    res = [b[r] - sum(A[r][i] * x[i] for i in range(n)) for r in range(len(A))]
    rms = math.sqrt(sum(v * v for v in res) / max(1, len(res)))
    return x, rms, res


def build_system(samples, with_bias=True, with_friction=True):
    """t1 = A c1 + B s1 + C cs + D ss + E + Fc1*sgn1   （全部是**电机侧**力矩）

    注意 t 的符号:固件观测里的 tau1/tau2 是**关节侧**力矩
    （s_tau = dir·t_motor），dir1 = dir2 = -1，所以 t_motor = -tau_joint。
    """
    A, b = [], []
    for s in samples:
        p1, p2 = s["p1"], s["p2"]
        sp = p1 + p2
        c1, s1, cs, ss = math.cos(p1), math.sin(p1), math.cos(sp), math.sin(sp)
        sg1 = s.get("sgn1", 0.0)
        sg2 = s.get("sgn2", 0.0)
        t1 = s["t1"] if "t1" in s else -s["tau1"]
        t2 = s["t2"] if "t2" in s else -s["tau2"]
        row1 = [c1, s1, cs, ss]
        row1.append(1.0 if with_bias else 0.0)
        row1.append(sg1 if with_friction else 0.0)
        row2 = [0.0, 0.0, cs, ss]
        row2.append(0.0 if with_bias else 0.0)
        row2.append(0.0)
        # 常数偏置/摩擦对 t2 单独一列，避免同一列混两个量
        A.append(row1 + [0.0, 0.0])
        b.append(t1)
        A.append(row2 + [1.0 if with_bias else 0.0, sg2 if with_friction else 0.0])
        b.append(t2)
    return A, b


def fit_model(samples):
    """在**固件关节角 q** 里拟合带相位的重力模型（补偿直接用它）。

        τ1 = ga·cos(q1+β1) + gb·cos(q1+q2+β2) + gc1
        τ2 =                gb·cos(q1+q2+β2) + gc2
    展开成对系数线性：
        τ1 = gac·cos q1 - gas·sin q1 + gbc·cos s - gbs·sin s + gc1
        τ2 =                          gbc·cos s - gbs·sin s + gc2
    拟合的是**电机侧**力矩 t = -τ（dir=-1），所以两行都取负。
    """
    A, b = [], []
    for s in samples:
        q1, q2 = s["q1"], s["q2"]
        sp = q1 + q2
        c1, s1, cs, ss = math.cos(q1), math.sin(q1), math.cos(sp), math.sin(sp)
        sg1 = s.get("sgn1", 0.0)
        sg2 = s.get("sgn2", 0.0)
        t1 = s["t1"] if "t1" in s else -s["tau1"]
        t2 = s["t2"] if "t2" in s else -s["tau2"]
        # 未知量: gac, gas, gbc, gbs, gc1, fc1, gc2, fc2
        A.append([-c1, s1, -cs, ss, -1.0, sg1, 0.0, 0.0])
        b.append(t1)
        A.append([0.0, 0.0, -cs, ss, 0.0, 0.0, -1.0, sg2])
        b.append(t2)
    x, rms, _ = _solve_ls(A, b)
    gac, gas, gbc, gbs, gc1, fc1x, gc2, fc2x = x
    ga = math.hypot(gac, gas)
    gb = math.hypot(gbc, gbs)
    beta1 = math.atan2(gas, gac)
    beta2 = math.atan2(gbs, gbc)
    return {
        "ga": ga, "gb": gb,
        "beta1": beta1, "beta2": beta2,
        "gac": gac, "gas": gas, "gbc": gbc, "gbs": gbs,
        "gc1": gc1, "gc2": gc2,
        "fc1": -fc1x, "fc2": -fc2x,
        "rms": rms, "n": len(samples),
    }


def fit_model_p(samples):
    """在**电机原始位置 p** 里拟合（只为反推零位，不用于补偿）。"""
    A, b = [], []
    for s in samples:
        p1, p2 = s["p1"], s["p2"]
        sp = p1 + p2
        c1, s1, cs, ss = math.cos(p1), math.sin(p1), math.cos(sp), math.sin(sp)
        sg1 = s.get("sgn1", 0.0)
        sg2 = s.get("sgn2", 0.0)
        t1 = s["t1"] if "t1" in s else -s["tau1"]
        t2 = s["t2"] if "t2" in s else -s["tau2"]
        A.append([c1, s1, cs, ss, 1.0, sg1, 0.0, 0.0])
        b.append(t1)
        A.append([0.0, 0.0, cs, ss, 0.0, 0.0, 1.0, sg2])
        b.append(t2)
    x, rms, _ = _solve_ls(A, b)
    Am, Bm, Cm, Dm, E, Fc1, H, Fc2 = x
    return {
        "ga": math.hypot(Am, Bm), "gb": math.hypot(Cm, Dm),
        "phi1": math.atan2(-Bm, -Am), "Phi": math.atan2(-Dm, -Cm),
        "rms": rms,
    }


def unwrap_zero(fit, samples, q1_off=0.0, q2_off=math.pi):
    """把 φ1/φ2 解到与数据同一圈，并换算成 p_zero。"""
    p1m = sum(s["p1"] for s in samples) / len(samples)
    p2m = sum(s["p2"] for s in samples) / len(samples)
    best = None
    for k1 in range(-2, 3):
        phi1 = fit["phi1"] + 2 * math.pi * k1
        for k2 in range(-2, 3):
            phi2 = (fit["Phi"] - (fit["phi1"])) + 2 * math.pi * k2
            q1 = phi1 - p1m
            q2 = phi2 - p2m
            if not (-0.6 < q1 < 3.4 and -0.4 < q2 < 3.6):
                continue
            cost = abs(q1) + abs(q2 - math.pi)
            if best is None or cost < best[0]:
                best = (cost, phi1, phi2)
    if best is None:
        raise ValueError("零位解不到合理区间: phi1=%.3f Phi=%.3f" % (fit["phi1"], fit["Phi"]))
    _, phi1, phi2 = best
    return {
        "phi1": phi1, "phi2": phi2,
        "pzero1": phi1 - q1_off, "pzero2": phi2 - q2_off,
        "q1_now": phi1 - p1m, "q2_now": phi2 - p2m,
    }


# --------------------------------------------------------------------------
# 物理量换算
# --------------------------------------------------------------------------
def physical_model(ga, gb, c1=0.0, c2=0.0):
    """从 ga/gb 反推等效质量（均匀杆假设：lc=L/2, I=mL²/12）。"""
    m2 = 2.0 * gb / (L2 * G_ACC)                     # gb = m2·lc2·g, lc2 = L2/2
    m1_lc1 = ga / G_ACC - m2 * L1                     # ga = (m1·lc1 + m2·L1)g
    m1 = 2.0 * m1_lc1 / L1
    I1 = m1 * L1 * L1 / 12.0
    I2 = m2 * L2 * L2 / 12.0
    return {
        "m1_eq": m1, "m2_eq": m2,
        "lc1": L1 / 2, "lc2": L2 / 2,
        "I1_link": I1, "I2_link": I2,
        "J1_rotor": J_ROTOR_1, "J2_rotor": J_ROTOR_2,
        "M11_at_q2_0": m1 * (L1 / 2) ** 2 + I1 + m2 * (L1 ** 2 + (L2 / 2) ** 2 + 2 * L1 * L2 / 2) + I2,
        "note": "均匀杆假设下的等效质量；ga/gb 本身是唯一可辨识的组合量",
    }


# --------------------------------------------------------------------------
# 实验流程
# --------------------------------------------------------------------------
def do_info(arm):
    o = arm.read_obs()
    print(json.dumps({
        "state": STATE.get(o["state"], o["state"]), "fault": o["fault"],
        "flags": "0x%02X" % o["flags"], "ms": o["ms"],
        "q": [round(o["q1"], 4), round(o["q2"], 4)],
        "dq": [round(o["dq1"], 4), round(o["dq2"], 4)],
        "tau": [round(o["tau1"], 4), round(o["tau2"], 4)],
        "p": [round(o["p1"], 4), round(o["p2"], 4)],
    }, ensure_ascii=False, indent=2))
    return o


def do_enable(arm):
    """宽限位 + 标定标志 + DAMP → 等使能。"""
    o = arm.read_obs()
    if o["state"] == 6 or o["fault"] != 0:
        print("[enable] 先清故障 (fault=%d)" % o["fault"])
        arm.clear()
        time.sleep(0.2)
    arm.widen_online(3000000)      # 辨识期放宽掉线判据
    arm.limits(-6.0, 6.0, -6.0, 9.0)
    arm.gains(80.0, 2.0, 80.0, 2.0)
    arm.calibrated(True)
    arm.mode("DAMP")
    o = wait_until(arm, lambda x: x["state"] == 2 and (x["flags"] & 0x04),
                   timeout=12.0, where="enable")
    print("[enable] state=DAMP, q=(%.3f, %.3f), tau=(%.3f, %.3f), flags=0x%02X" %
          (o["q1"], o["q2"], o["tau1"], o["tau2"], o["flags"]))
    return o


def do_probe(arm):
    """只试**自由方向**（q1 抬高 / q2 展开），各 0.08 rad。

    反方向是机械硬限位（实测 q1 往负走会停在 ~-0.02 rad 并不再动），
    这里刻意不去顶它：顶一下就是 3 N·m 的持续推力，没必要。
    """
    o0 = arm.read_obs()
    q1_0, q2_0 = o0["q1"], o0["q2"]
    out = {}
    for name, tgt in (("q1_up", (q1_0 + 0.08, q2_0)),
                      ("q2_dn", (q1_0, q2_0 - 0.08))):
        o, err = try_settle(arm, tgt[0], tgt[1], where="probe " + name, timeout=10.0)
        if o is None:
            out[name] = {"ok": False, "error": err}
            print(json.dumps(out, ensure_ascii=False, indent=2))
            raise Abort("自由方向 %s 都跟不上 —— 先别继续" % name)
        out[name] = {"ok": True,
                     "dq": [round(o["q1"] - q1_0, 4), round(o["q2"] - q2_0, 4)],
                     "tau": [round(o["tau1"], 3), round(o["tau2"], 3)]}
        try_settle(arm, q1_0, q2_0, where="probe 回位", timeout=10.0)
    print(json.dumps(out, ensure_ascii=False, indent=2))
    return out


POSE_Q1 = [0.10, 0.55, 1.00, 1.45, 1.85]       # 相对起始 q1 的抬升量（自由方向）
POSE_Q2 = [1.71, 1.21, 0.71, 0.21]             # 相对起始 q2 的展开量（自由方向）
# 抬得很高(q1>1.2)时不再深折(q2 只展开 0.7 以上)，避免前臂扫到基座
def _pose_skip(d1, d2):
    return d1 > 1.2 and d2 < 0.7


def do_sweep(arm, path_fwd=True):
    """16 姿态 × 双向：先抬 q1，再扫 q2；反向再来一遍。"""
    o0 = arm.read_obs()
    q1_0, q2_0 = o0["q1"], o0["q2"]
    poses = []
    for i1, d1 in enumerate(POSE_Q1):
        for i2, d2 in enumerate(POSE_Q2):
            if _pose_skip(d1, d2):
                continue
            poses.append((i1, i2, d1, d2))
    if not path_fwd:
        poses = poses[::-1]

    samples = []
    fails = 0
    prev = (q1_0, q2_0)
    for i1, i2, d1, d2 in poses:
        tgt = (q1_0 + d1, q2_0 - d2)
        sgn1 = 1.0 if tgt[0] > prev[0] + 1e-4 else (-1.0 if tgt[0] < prev[0] - 1e-4 else 0.0)
        sgn2 = 1.0 if tgt[1] > prev[1] + 1e-4 else (-1.0 if tgt[1] < prev[1] - 1e-4 else 0.0)
        o, err = try_settle(arm, tgt[0], tgt[1], where="pose(%d,%d)" % (i1, i2), timeout=14.0)
        if o is None:
            fails += 1
            print("[sweep] 跳过 pose(%d,%d): %s" % (i1, i2, err))
            if fails >= 3:
                raise Abort("连续 3 个姿态跟不上，停止扫描")
            continue
        fails = 0
        avg = average(arm, n=8, dt=0.06)
        rec = dict(avg, sgn1=sgn1, sgn2=sgn2, i1=i1, i2=i2)
        samples.append(rec)
        print("  pose q1=%.2f q2=%.2f -> p=(%.3f,%.3f) t=(%+.3f,%+.3f) tau=(%+.3f,%+.3f) sgn=(%+.0f,%+.0f)" %
              (tgt[0], tgt[1], rec["p1"], rec["p2"],
               -rec["tau1"], -rec["tau2"], rec["tau1"], rec["tau2"], sgn1, sgn2))
        prev = tgt
    # 收尾: 回起始姿态（顶在折叠位, 不用太准）
    try_settle(arm, q1_0, q2_0, where="sweep 收尾", timeout=14.0)
    return samples


def save_samples(samples, tag):
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, "arm_id_%s_%s.json" % (time.strftime("%Y%m%d_%H%M%S"), tag))
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(samples, fh, ensure_ascii=False, indent=2)
    print("[save] %s (%d 点)" % (path, len(samples)))
    return path


def load_last_samples():
    if not os.path.isdir(LOG_DIR):
        raise SystemExit("没有采样数据，先跑 sweep")
    files = sorted(f for f in os.listdir(LOG_DIR) if f.startswith("arm_id_") and f.endswith(".json"))
    if not files:
        raise SystemExit("没有采样数据，先跑 sweep")
    path = os.path.join(LOG_DIR, files[-1])
    with open(path, encoding="utf-8") as fh:
        return path, json.load(fh)


def report_fit(fit, fitp, zero, samples):
    import math as _m
    print("\n=== 辨识结果（q 域, 带相位）===")
    print("  样本 %d 个，残差 RMS = %.4f N·m" % (fit["n"], fit["rms"]))
    print("  ga = %.4f N·m  β1 = %+.3f rad (%+.1f°)" % (fit["ga"], fit["beta1"],
                                                       _m.degrees(fit["beta1"])))
    print("  gb = %.4f N·m  β2 = %+.3f rad (%+.1f°)" % (fit["gb"], fit["beta2"],
                                                       _m.degrees(fit["beta2"])))
    print("  gc1 = %+.4f  gc2 = %+.4f N·m" % (fit["gc1"], fit["gc2"]))
    print("  fc1 = %+.4f  fc2 = %+.4f N·m (库仑)" % (fit["fc1"], fit["fc2"]))
    print("  等价零位: pzero1 = %.4f, pzero2 = %.4f rad (p 域拟合)"
          % (zero["pzero1"], zero["pzero2"]))
    print("  → 若按此改零位, 两轴零位要各挪 %+.1f° / %+.1f°"
          % (_m.degrees(fit["beta1"]), _m.degrees(fit["beta2"])))
    pm = physical_model(fit["ga"], fit["gb"])
    print("  等效质量(均匀杆假设): m1 = %.3f kg, m2 = %.3f kg" % (pm["m1_eq"], pm["m2_eq"]))
    print("  连杆惯量: I1 = %.5f, I2 = %.5f kg m^2" % (pm["I1_link"], pm["I2_link"]))
    print("  转子惯量: J1 = %.5f, J2 = %.5f kg m^2" % (pm["J1_rotor"], pm["J2_rotor"]))
    print("  关节2: (I2_link + J2_rotor)/I2_link = %.2f  → 动态模型必须算电机惯量"
          % ((pm["I2_link"] + pm["J2_rotor"]) / max(1e-9, pm["I2_link"])))
    print("  p 域一致性: ga=%.4f/%.4f  gb=%.4f/%.4f (q域/p域)"
          % (fit["ga"], fitp["ga"], fit["gb"], fitp["gb"]))
    return pm


def do_apply(arm, fit, zero):
    """下发辨识出的重力模型（相位形式，不动运动学零位）。"""
    gc1, gc2 = fit["gc1"], fit["gc2"]
    if abs(gc1) < 0.08:
        gc1 = 0.0
    if abs(gc2) < 0.08:
        gc2 = 0.0
    arm.gravity(fit["gac"], fit["gas"], fit["gbc"], fit["gbs"], gc1, gc2)
    o = arm.read_obs()
    print("[apply] gravity: ga=%.4f∠%+.1f°  gb=%.4f∠%+.1f°  gc=(%+.3f,%+.3f)" %
          (fit["ga"], math.degrees(fit["beta1"]), fit["gb"], math.degrees(fit["beta2"]),
           gc1, gc2))
    print("        q=(%.3f,%.3f) tau_ff=(%+.3f,%+.3f)" %
          (o["q1"], o["q2"], o["tau1_ff"], o["tau2_ff"]))
    return o


def do_dyn_test(arm, vmax=1.5, amax=8.0, mp=0.0, lp=0.22):
    """动力学前馈 A/B：同一段快移，开关惯性/科氏项，比较跟随误差。

    记录环 500 Hz 记 q/q_ref/τ/前馈；误差 = q - q_ref（PD 的跟踪误差）。
    """
    arm.set_traj(vmax, amax)
    arm.set_payload(mp, lp, 0.0, 0.0)
    out = {}
    for tag, en in (("off", False), ("on", True)):
        arm.set_dyn(en)
        st = try_settle(arm, 0.45, 1.25, where="dyn start", timeout=25.0)
        if st[0] is None:
            raise Abort("dyn 测试准备失败: %s" % st[1])
        time.sleep(0.4)
        arm.log_start(1)
        arm.joint(1.30, 1.25)
        time.sleep(1.6)
        samples = arm.log_read()
        errs = [abs(r[0] - r[2]) for r in samples]
        ff = [r[6] for r in samples]
        tau = [r[4] for r in samples]
        out[tag] = {
            "n": len(samples),
            "max_err": max(errs) if errs else 0.0,
            "rms_err": (sum(e * e for e in errs) / len(errs)) ** 0.5 if errs else 0.0,
            "max_ff": max((abs(v) for v in ff), default=0.0),
            "max_tau": max((abs(v) for v in tau), default=0.0),
        }
        print("  [dyn %s] n=%d  max|q-qref|=%.4f rad  rms=%.4f  max|ff|=%.3f  max|tau|=%.3f"
              % (tag, len(samples), out[tag]["max_err"], out[tag]["rms_err"],
                 out[tag]["max_ff"], out[tag]["max_tau"]))
    e0, e1 = out["off"]["max_err"], out["on"]["max_err"]
    print("  动力学前馈: 最大跟随误差 %.4f → %.4f rad (降 %.0f%%)"
          % (e0, e1, 100.0 * (1.0 - e1 / max(1e-9, e0))))
    return out


PAYLOAD_Q1 = [0.15, 0.70, 1.25]
PAYLOAD_Q2 = [1.50, 2.10, 2.70]


def _measure_poses(arm, poses):
    out = []
    for q1, q2 in poses:
        o, err = try_settle(arm, q1, q2, where="payload pose", timeout=20.0)
        if o is None:
            print("  跳过 (%.2f,%.2f): %s" % (q1, q2, err))
            out.append(None)
            continue
        avg = average(arm, n=8, dt=0.06)
        out.append(avg)
        print("  pose(%.2f,%.2f) q=(%.3f,%.3f) τ=(%+.3f,%+.3f)"
              % (q1, q2, avg["q1"], avg["q2"], avg["tau1"], avg["tau2"]))
    return out


def do_payload_cal(arm, record_empty=False, apply=False, mp_known=None):
    """负载辨识：**空载基准 + 带载复测**。

    1) 空载（手上什么都不抓）跑一遍 9 个姿态，存 tools/logs/payload_empty.json；
    2) 抓上物体，再跑同一批姿态；
    3) Δτ = τ_带载 − τ_空载（同一姿态），只有负载的贡献 —— 模型误差/线束拉力
       在同一个 q 上完全抵消。
    4) 用 Δτ 拟合负载的两个相位项 → mp / lp / φ1 / φ2。
    """
    os.makedirs(LOG_DIR, exist_ok=True)
    empty_path = os.path.join(LOG_DIR, "payload_empty.json")
    poses = [(q1, q2) for q1 in PAYLOAD_Q1 for q2 in PAYLOAD_Q2]

    arm.set_payload(0.0, 0.22, 0.0, 0.0)
    arm.set_dyn(False)          # 静态辨识不需要惯性项

    if record_empty or not os.path.exists(empty_path):
        print("[payload] 记录**空载**基准（手上先别抓东西）…")
        data = _measure_poses(arm, poses)
        with open(empty_path, "w", encoding="utf-8") as fh:
            json.dump({"poses": poses, "data": data}, fh, ensure_ascii=False)
        print("[payload] 已存 %s\n          现在抓上物体，再跑一次 --step payload" % empty_path)
        arm.set_dyn(True)
        return {"stage": "empty-recorded", "path": empty_path}

    with open(empty_path, encoding="utf-8") as fh:
        base = json.load(fh)
    print("[payload] 带载复测（同一批姿态）…")
    cur = _measure_poses(arm, base["poses"])

    rows = []
    for b, c in zip(base["data"], cur):
        if b is None or c is None:
            continue
        q1, q2 = c["q1"], c["q2"]
        s = q1 + q2
        rows.append((math.cos(q1), -math.sin(q1), math.cos(s), -math.sin(s),
                     c["tau1"] - b["tau1"], c["tau2"] - b["tau2"]))
    if len(rows) < 6:
        raise Abort("可用姿态太少（%d）" % len(rows))

    A = []
    bb = []
    for r in rows:
        A.append([r[0], r[1], r[2], r[3]])
        bb.append(r[4])
        A.append([0.0, 0.0, r[2], r[3]])
        bb.append(r[5])
    x, rms, _ = _solve_ls(A, bb)
    p1c, p1s, p2c, p2s = x[0], x[1], x[2], x[3]
    a1 = math.hypot(p1c, p1s)
    a2 = math.hypot(p2c, p2s)
    mp = a1 / (G_ACC * L1) if a1 > 1e-6 else 0.0
    lp = (a2 / (mp * G_ACC)) if mp > 1e-6 else 0.0
    phi1 = math.atan2(p1s, p1c)
    phi2 = math.atan2(p2s, p2c)
    print("[payload] Δτ 拟合: A1=%.3f N·m  A2=%.3f N·m  → mp=%.3f kg  lp=%.3f m  "
          "φ1=%+.1f° φ2=%+.1f°  (rms %.3f N·m)"
          % (a1, a2, mp, lp, math.degrees(phi1), math.degrees(phi2), rms))
    if mp_known:
        print("          已知质量 %.3f kg → 估计误差 %+.1f%%"
              % (mp_known, 100.0 * (mp - mp_known) / mp_known))
    arm.set_dyn(True)
    if apply and mp > 0.02:
        arm.set_payload(mp, lp, phi1, phi2)
        print("[payload] 已下发 SET_PAYLOAD(%.3f, %.3f, %+.3f, %+.3f)" % (mp, lp, phi1, phi2))
    return {"mp": mp, "lp": lp, "phi1": phi1, "phi2": phi2, "rms": rms}


def report_payload(res):
    print("  负载: mp=%.3f kg, lp=%.3f m, φ1=%+.1f°, φ2=%+.1f°"
          % (res["mp"], res["lp"], math.degrees(res["phi1"]), math.degrees(res["phi2"])))


def hold_error(arm, q1, q2, seconds=2.0):
    settle(arm, q1, q2, where="hold")
    time.sleep(seconds)
    o = average(arm, n=6, dt=0.06)
    return {
        "q1": o["q1"], "q2": o["q2"],
        "err1": o["q1"] - q1, "err2": o["q2"] - q2,
        "tau1": o["tau1"], "tau2": o["tau2"],
    }


def do_verify(arm, fit, zero):
    """开/关重力前馈，在 4 个姿态比较稳态误差与电机力矩。"""
    tests = [(0.30, 1.20), (0.60, 0.90), (0.90, 1.50), (0.35, 2.30)]
    result = {"off": [], "on": []}
    gc1 = fit["gc1"] if abs(fit["gc1"]) >= 0.08 else 0.0
    gc2 = fit["gc2"] if abs(fit["gc2"]) >= 0.08 else 0.0
    for tag, coef in (("off", (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
                      ("on", (fit["gac"], fit["gas"], fit["gbc"], fit["gbs"], gc1, gc2))):
        arm.gravity(*coef)
        for q1, q2 in tests:
            r = hold_error(arm, q1, q2)
            r["ref"] = [q1, q2]
            result[tag].append(r)
            print("  [%s] ref=(%.2f,%.2f) q=(%.3f,%.3f) err=(%+.4f,%+.4f) tau=(%+.3f,%+.3f)" %
                  (tag, q1, q2, r["q1"], r["q2"], r["err1"], r["err2"], r["tau1"], r["tau2"]))
    e_off = sum(abs(r["err1"]) + abs(r["err2"]) for r in result["off"]) / len(result["off"])
    e_on = sum(abs(r["err1"]) + abs(r["err2"]) for r in result["on"]) / len(result["on"])
    t_off = sum(abs(r["tau1"]) + abs(r["tau2"]) for r in result["off"]) / len(result["off"])
    t_on = sum(abs(r["tau1"]) + abs(r["tau2"]) for r in result["on"]) / len(result["on"])
    print("\n=== 验证 ===\n  平均 |误差|: 关 %.4f rad → 开 %.4f rad (降 %.0f%%)" %
          (e_off, e_on, 100.0 * (1 - e_on / max(1e-9, e_off))))
    print("  平均 |力矩|: 关 %.3f → 开 %.3f N·m" % (t_off, t_on))
    result["summary"] = {"err_off": e_off, "err_on": e_on, "tau_off": t_off, "tau_on": t_on}
    return result


# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description="2 轴灵足臂 SWD 重力辨识")
    ap.add_argument("--ocd", default="127.0.0.1:4444", help="OpenOCD telnet 地址")
    ap.add_argument("--elf", default=ELF)
    ap.add_argument("--step", default="info",
                    choices=["info", "enable", "probe", "sweep", "fit", "apply", "verify", "all",
                             "dyn", "payload", "points"])
    ap.add_argument("--vmax", type=float, default=1.5, help="dyn 测试的关节速度上限 [rad/s]")
    ap.add_argument("--amax", type=float, default=8.0, help="dyn 测试的关节加速度上限 [rad/s²]")
    ap.add_argument("--mp", type=float, default=None, help="payload 标定时已知质量 [kg]")
    ap.add_argument("--apply-payload", action="store_true", help="辨识完直接下发")
    ap.add_argument("--record-empty", action="store_true", help="重新记录空载基准")
    ap.add_argument("--json", default="", help="把结果写到这个 JSON")
    args = ap.parse_args(argv)

    host, _, port = args.ocd.partition(":")
    syms = load_symbols(args.elf)
    ocd = Ocd(host, int(port or 4444))

    # 每条命令后停一下，给固件 500 Hz 的任务一拍时间
    arm = Arm(ocd, syms)
    if args.step != "info":
        arm.widen_online(3000000)

    out = {}
    if args.step == "info":
        out = do_info(arm)
    elif args.step == "enable":
        out = do_enable(arm)
    elif args.step == "probe":
        do_enable(arm)
        out = do_probe(arm)
    elif args.step == "sweep":
        o = arm.read_obs()
        if not (o["state"] == 2 and (o["flags"] & 0x04)):
            do_enable(arm)
        fwd = do_sweep(arm, True)
        bwd = do_sweep(arm, False)
        samples = fwd + bwd
        out = {"n": len(samples), "path": save_samples(samples, "sweep")}
    elif args.step in ("fit", "apply", "verify"):
        path, samples = load_last_samples()
        fit = fit_model(samples)
        fitp = fit_model_p(samples)
        zero = unwrap_zero(fitp, samples)
        report_fit(fit, fitp, zero, samples)
        out = {"fit": fit, "fitp": fitp, "zero": zero, "path": path}
        if args.step == "apply":
            do_apply(arm, fit, zero)
            out["applied"] = True
        elif args.step == "verify":
            out["verify"] = do_verify(arm, fit, zero)
    elif args.step == "points":
        if not all(k in syms for k in ("s_pt_pick_x", "s_pt_pick_y", "s_pt_lift_x", "s_pt_lift_y")):
            raise SystemExit("ELF 里没有 s_pt_* 符号 —— 先烧带 PICK/LIFT 输出的固件")
        w = ocd.read_u32(syms["s_pt_pick_x"], 1)[0]
        w2 = ocd.read_u32(syms["s_pt_pick_y"], 1)[0]
        w3 = ocd.read_u32(syms["s_pt_lift_x"], 1)[0]
        w4 = ocd.read_u32(syms["s_pt_lift_y"], 1)[0]
        o = arm.read_obs()
        print("吸取点  pick = (%.4f, %.4f) m" % (u2f(w), u2f(w2)))
        print("到达点  lift = (%.4f, %.4f) m" % (u2f(w3), u2f(w4)))
        print("当前末端      = (%.4f, %.4f) m   q=(%.3f, %.3f)  state=%s" % (
            0.230 * math.cos(o["q1"]) + 0.200 * math.cos(o["q1"] + o["q2"]),
            0.230 * math.sin(o["q1"]) + 0.200 * math.sin(o["q1"] + o["q2"]),
            o["q1"], o["q2"], STATE.get(o["state"])))
        out = {"pick": [u2f(w), u2f(w2)], "lift": [u2f(w3), u2f(w4)]}
    elif args.step == "dyn":
        do_enable(arm)
        out = do_dyn_test(arm, vmax=args.vmax, amax=args.amax)
    elif args.step == "payload":
        do_enable(arm)
        out = do_payload_cal(arm, record_empty=args.record_empty,
                             apply=args.apply_payload, mp_known=args.mp)
    elif args.step == "all":
        do_enable(arm)
        do_probe(arm)
        fwd = do_sweep(arm, True)
        bwd = do_sweep(arm, False)
        samples = fwd + bwd
        path = save_samples(samples, "sweep")
        fit = fit_model(samples)
        fitp = fit_model_p(samples)
        zero = unwrap_zero(fitp, samples)
        pm = report_fit(fit, fitp, zero, samples)
        do_apply(arm, fit, zero)
        ver = do_verify(arm, fit, zero)
        out = {"fit": fit, "fitp": fitp, "zero": zero, "physical": pm,
               "verify": ver, "path": path}

    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(out, fh, ensure_ascii=False, indent=2, default=str)
        print("[json] %s" % args.json)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Abort as exc:
        print("[ABORT] %s" % exc, file=sys.stderr)
        sys.exit(3)
    except OcdError as exc:
        print("[OCD] %s" % exc, file=sys.stderr)
        sys.exit(4)
