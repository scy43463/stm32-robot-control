# stair_motor — 腿部 LZ(灵足 rs-05)上层 + 绝对位置环

## 0. 调试助手怎么看灵足数据（2026-11-08）

台架只接 1 台时，`debug_task.h` 里 `DEBUG_LZ_HIJACK_POSFB = 1`，表格里这三行就是灵足 1 号电机：

| 表格行 | 含义 |
|---|---|
| **位置反馈** | 电机**绝对角** [rad]（上电 0 点起算）|
| **位置目标** | 当前**目标** [rad] |
| **位置误差** | 目标 − 实际 |

同时每秒打印一行诊断（只在非 IDLE 时）：

```
[LOG] STAIR s=1 p=1 c=0 | L1:1/1/+3.542/+3.542 | L2:1/1 | L3:1/1 | L4:1/1 | n=120,120,120,120 u=00000000 f=0
```

| 字段 | 含义 |
|---|---|
| `s/p/c` | 状态号 / 相位 / ch1 模式 |
| `L1:在线/零点/实际角/目标` | 1 号电机（其余三台只打 在线/零点）|
| `n=a,b,c,d` | **每台收到的帧数** —— 某台一直是 0 说明它没在回 |
| `u=` | 最近一帧分发失败的原始 CAN id（0 = 没有失败过）|
| `f=` | 运行模式补写次数 |

接满 4 台后：payload 偏移 **120** 起有 24 字节的腿部块（4 × 6B：i16 角度×0.001、i16 目标×0.001、
u8 状态位、u8 运行模式），新版 `调试助手.py` 可用它显示 L1~L4。

## 0.1 在位掩码（很重要）

```c
/* stair_motor.h */
#define STAIR_LEG_ACTIVE_MASK   0x0Fu   /* bit0~bit3 = ID1~ID4 */
```

只对掩码里的电机发帧。**对空节点发帧没有 ACK，会不停重发，严重时把总线拖进 bus-off**，
所以台架只接 1 台时务必改成 `0x01`，接满 4 台才用 `0x0F`。

## 0.2 三条"不转"的排查顺序

1. **在不在位**：`n=` 该台是否在涨（不涨 ⇒ 没反馈 ⇒ 查 ID/接线/终端电阻/供电）；
2. **零点**：`Lx:` 第二个数是否 1（0 ⇒ 还没收到过反馈）；
3. **运行模式**：`f=` 是否一直涨（涨 ⇒ 写 0x7005 没通）＋ 电机是否有力矩。

> 三关都过还不转：看 `位置目标` 是否真下发、`位置反馈` 是否在变，再查 Kp 与量程。

## 0.3 平地保持（上电即架住腿，2026-11-08）

```c
/* stair_motor.h */
#define STAIR_HOLD_AT_BOOT   1        /* 1 = 上电就使能 + 保持档 + 目标 0 */
#define STAIR_GAIN_HOLD_KP   30.0f    /* 小力矩:架空不掉,手还能掰 */
#define STAIR_GAIN_HOLD_KD   1.0f
```

三个档位：

| `s_gain_mode` | 档位 | Kp / Kd | 用在哪 |
|---|---|---|---|
| 0 | 平地（动作中）| 60 / 1.0 | 保留 |
| 1 | 上台阶 | 120 / 1.5 | 状态 1~14 |
| **2** | **平地保持** | **30 / 1.0** | **上电 / IDLE / 结束 / 中止** |

效果：底盘在平地跑、或整机被架空时，四条腿被"小力矩"顶住不会自己掉下来；
用手仍掰得动（顶不住时会缓慢下垂，把 `STAIR_GAIN_HOLD_KP` 一次加 10）。

### 0.3.1 目标斜坡（限速 + 到位柔和，2026-11-08）

```c
#define STAIR_TARGET_RAMP_RAD_S   4.0f   /* 0 = 关闭;≥3.65 才能走完 970 ms 的槽 */
```

目标不再一步跳过去，而是每 2 ms 逼近 `rate × dt`：

- **转速被钉死在 4 rad/s ≈ 0.64 圈/秒**（之前 Kp=120 时峰值可到 2~3 圈/秒）；
- 起步和到位都是斜线，不会"砸"到目标；
- 想在驱动端更软/更硬，调 `STAIR_GAIN_STEP_KP`（现在 55）—— 它只影响"顶多紧"，不影响速度。

⚠️ 必须 ≥ 3.65 rad/s：规格里 970 ms 的槽要跨 3.54 rad。想更慢就必须同时改数据表的 slot。

⚠️ 零点仍然是**上电后第一帧反馈**抓的 ⇒ **上电前**就要把腿摆到想要的姿态。

## 1. 定位

| 项 | 值 |
|---|---|
| 层 | **App**（`User/App/stair/`）|
| 外设 | **FDCAN2**（FDCAN1 已被 4 台 3508 占用）|
| 电机 | 4 × 灵足 **rs-05**，CAN ID = **1 / 2 / 3 / 4** |
| 位置环 | **电机内置**（MIT 运控帧：Pos + Kp + Kd），App 只下发与判到位 |
| 调用 | `Robot_Init()` 调 `Stair_Motor_Init()`；`Robot_Task()`（2 ms）调 `Stair_Motor_Task()` |

## 2. 绝对角约定（最重要）

```
上电姿态(腿收回) = 0 点
   零点 s_zero[i] = 上电后第一帧反馈的电机绝对角
   对外 Pos / Target 全部 = 电机绝对角 − s_zero[i]
   下发    = s_zero[i] + Target
```

- 好处：不依赖电机内部零点是否精确，严格“上电 0 点起算”；
- **前提**：上电时腿必须是**收回姿态**（当前机械设计如此）；
- 若上电时腿是伸出的，零点就错，所有目标整体偏移。

## 3. API

```c
void Stair_Motor_Init(void);          /* Robot_Init() 里调 */
void Stair_Motor_Task(void);          /* Robot_Task() 2ms 调 */
const Stair_Leg_Data_t *Stair_Motor_Get(void);

void Stair_Motor_Set_Target(uint8_t idx, float rad);   /* 上电0点起算 */
void Stair_Motor_Set_Targets(const float *pos);

void Stair_Motor_Enable(bool on);     /* 使能/失能(4 台) */
bool Stair_Motor_Is_Enabled(void);

void Stair_Motor_Set_Gain_Mode(uint8_t mode);   /* 0=平地 1=上台阶 */
uint8_t Stair_Motor_Get_Gain_Mode(void);

void Stair_Motor_Hold(uint8_t idx);   /* 以当前绝对角为目标(保持) */
void Stair_Motor_Hold_All(void);
bool Stair_Motor_All_In_Position(void);
bool Stair_Motor_All_Ready(void);     /* 4 台在线且零点已抓 */
```

`Stair_Leg_Data_t`：`Pos / W / Target / Online / Enabled / In_Position / Zero_Valid / Error`。

## 4. 参数（都在 `stair_motor.h` 顶部）

| 宏 | 值 | 含义 |
|---|---|---|
| `STAIR_POS_LIMIT_RAD` | **7.2** | 软限位（规格最大目标 7.083186 + 余量）|
| `STAIR_POS_DEVICE_LIMIT_RAD` | 12.57 | rs-05 编码量程 ±4π（兜底夹紧）|
| `STAIR_GAIN_GROUND_KP/KD` | **60 / 1.0** | 平地：柔，防抖 |
| `STAIR_GAIN_STEP_KP/KD` | **120 / 1.5** | 上台阶：跟踪更紧 |
| `STAIR_INPOS_TOL_RAD` | 0.02 | 到位角度阈值 |
| `STAIR_INPOS_W_RAD_S` | 0.2 | 到位速度阈值 |
| `STAIR_INPOS_HOLD_MS` | 50 | 去抖时间 |
| `STAIR_ONLINE_TIMEOUT_MS` | 100 | 掉线判定 |
| `STAIR_CONTROL_FREQ_HZ` | 500 | 运控帧下发频率 |

## 5. 量程结论（规格第 1 步 / 最大 7.083）

| 项目 | 数值 | 结论 |
|---|---|---|
| rs-05 编码量程 | ±12.57 rad | ✅ 够 |
| 规格最大目标 | 7.083186 rad（≈406°）| ✅ 在软限位 7.2 内 |
| 规格第 1 步最大 | 3.541593 rad | ✅ 更宽裕 |
| **真正约束** | 绝对角 = `s_zero + Target` 必须 ≤ 12.57 | ⚠️ 需 `|s_zero| ≤ 5.49 rad` |

> 也就是说：**只要上电零点 |zero| ≤ 5.49 rad，第 3/6/9/12 步的 7.083186 就可达**。
> 若实测零点偏大（机械装配导致），需要先把机械零位对齐（电机 `zero()` 或调安装），否则电机编码会夹在 12.57 上限。

## 6. 限位 / 到位 / 保持

- **限位**：`Set_Target()` 写入后，Task 里先夹到 ±7.2，再夹到 ±12.57；
- **到位**：`|Pos - Target| ≤ 0.02` 且 `|W| ≤ 0.2`，持续 50 ms 才置 `In_Position`（去抖）；
- **保持**：`Stair_Motor_Hold()` 把目标设成当前角 ⇒ 电机以当前角持续 PID（不是断使能）。

## 7. 使能/失能/上报

| 动作 | 实现 | 说明 |
|---|---|---|
| 使能 | `enable()`（类型 0x03）| 同时把命令位置 ENABLE；实际状态看反馈 pattern |
| 失能 | `lose()`（类型 0x04）| 同时把命令位置 DISABLE（不会自动恢复）|
| 主动上报 | `active_recv(1)`（类型 0x18）| 默认 10 ms 周期，掉线判定更灵敏 |
| 运行模式 | `set_run_mode(0)`（0x7005=运控）| **必须**，否则运控帧被静默忽略 |

> 初始化时**不使能**：`s_enabled=false`，`Stair_Motor_Task()` 只读反馈、不下发。

## 8. 台架自检（单台，架空！）

打开 `stair_motor.h`：

```c
#define STAIR_BENCH_MODE   1     /* ⚠️ 必须架空/腿收起 */
#define STAIR_BENCH_IDX    0u    /* 只让 ID1 动 */
#define STAIR_BENCH_STEP1  0     /* 先做 0 → 90° → 0;做第 1 步目标时再改 1 */
```

时间线（上电即开始）：

| 时间 | 目标 | 期望 |
|---|---|---|
| 0 ~ 3 s | **0 rad** | 保持收回位（若不在此位会先回零，注意安全）|
| 3 ~ 6 s | **1.5708 rad**（90°）| 平缓转到 90°，`In_Position` 在到位 50 ms 后置位 |
| 6 ~ 9 s | **0 rad** | 回 0 |
| 9 s 之后 | 0（或 `STAIR_BENCH_STEP1=1` 时 → 3.541593）| 保持 |

步骤：

```
① 架空,腿收起,确认不会撞到东西
② 改 STAIR_BENCH_MODE = 1,编译烧录
③ 看 ID1:0 → 90° → 0,每次都在 3 s 内到位且无抖动
④ 把 STAIR_BENCH_STEP1 改 1,重烧:最后一步应停在 3.541593 rad(≈202.9°)
⑤ 用调试助手的关节角/或直接读 Get()->Pos 核对角度误差 ≤ 0.02 rad
⑥ 台架测完把 STAIR_BENCH_MODE 改回 0
```

## 9. 坑

1. **运控帧被忽略**：电机不在运控模式时，帧发出去没人理（不报错）。所以 Init 里写 0x7005=0。若电机被别的上位机改过，重上电后可能又变回去 → 现象是“不动”，先查 `RunMode`。
2. **零点必须在收回姿态抓**：上电瞬间的反馈就是零点，之后不会再重抓。
3. **`lose()` 之后不会自动恢复**：必须显式 `enable()`（`can_send()` 的闸门看命令位）。
4. **Kp/Kd 会被夹**：rs-05 上限 Kp 500 / Kd 5，超了电机端夹紧，不报错。
5. **零点偏大时目标不可达**：绝对角超过 ±12.57 会被编码夹紧（见第 5 节）。
6. **FDCAN2 只给腿用**：`bsp_can_init(&hfdcan2, ...)` 会启动总线；不要再往 FDCAN2 挂其它品牌。
