# stair_ch1 — 上楼梯底盘前后通道(ch1)接管

## 1. 定位

| 项 | 值 |
|---|---|
| 层 | **App**（`User/App/stair/`）|
| 覆盖点 | `cmd_task.cpp` 算出三轴之后、`Msg_Publish(MSG_TOPIC_CMD)` 之前（**唯一读 ch1 的下游**）|
| 三个模式 | `PASS`（不接管）/ `AUTO`（自动前进）/ `HOLD`（中位，保持接管）|
| 不碰 | 状态机 / 继电器 / 拨杆 |

## 2. 规格映射

| 阶段 | 模式 | ch1(Vx) | Vy | W |
|---|---|---|---|---|
| 第一部分 | `PASS` | **真实遥控** | 真实遥控 | 真实遥控 |
| 第二部分 | `AUTO` | **+0.6 m/s** | 0 | 0 |
| 状态 14 / 结束 / 中止后 | `HOLD` | 0（中位）| 0 | 0 |
| 解除接管 | `PASS` | 真实遥控 | 真实遥控 | 真实遥控 |

> 关键：`PASS` 模式下 `Stair_Ch1_Apply()` **一个字节都不改**，所以平时/第一部分完全等同没有这个模块。

## 3. 本工程"ch1"的量纲（为什么是 0.6 m/s）

```c
/* cmd_task.cpp:163 */
s_cmd.Chassis_Vx = Apply_Dead_Zone(Remote_Get_Ch_Norm(CMD_CH_VX), CMD_DEAD_ZONE) * CMD_MAX_VX;
                                  └─ 归一化 -1~+1 ─┘                              └─ 1.0 m/s ─┘
```

⇒ ch1 在这里已经是**速度量 m/s**，不是摇杆原始值（±660）。

所以规格里两种写法在本工程等价：

| 规格写法 | 本工程取值 |
|---|---|
| 摇杆量：中位 + 60% 行程 | 归一化 0 + 0.6×1.0 |
| 速度量：0.6 × 手动最大前进 | **0.6 × 1.0 m/s = 0.6 m/s** |

```c
#define STAIR_FORWARD_SPEED   0.6f     /* m/s */
```

## 4. API

```c
void Stair_Ch1_Init(void);                       /* 默认 PASS */
void Stair_Ch1_Set_Mode(Enum_Stair_Ch1_Mode);    /* PASS / AUTO / HOLD */
Enum_Stair_Ch1_Mode Stair_Ch1_Get_Mode(void);
void Stair_Ch1_Release(void);                    /* = Set_Mode(PASS) */
bool Stair_Ch1_Is_Taking_Over(void);
void Stair_Ch1_Apply(float *vx, float *vy, float *w);
```

状态机将来只需要：进入第二部分 `Set_Mode(AUTO)`，结束/中止 `Set_Mode(HOLD)`，解除 `Release()`。

## 5. 标定步骤

### 5.1 先测"手动最大前进"（真实值）

1. 右拨杆打到**上**（REMOTE），右摇杆推到底；
2. 在平坦地面量 **5 m** 距离（胶带标起点/终点）；
3. 秒表计时跑完 5 m 的时间 `t`；
4. 手动最大前进 `V_manual = 5 / t`（m/s）。

> 期望值 ≈ `CMD_MAX_VX` = **1.0 m/s**（即 5 m 约 5 s）。
> 若实测明显不是 1.0（例如 0.8 或 1.2），把 `STAIR_FORWARD_SPEED` 按 **0.6 × 实测值** 重算。

### 5.2 台架标定 (AUTO 模式)

```c
/* stair_ch1.h */
#define STAIR_CH1_BENCH_FORCE_AUTO   1     /* ⚠️ 只用于标定 */
```

烧录后：**不需要任何拨杆操作**，底盘会一直按 0.6 m/s 前进（其它轴 0）。

| 检查 | 期望 |
|---|---|
| 方向 | 与"手动推前"**同向**（车头前进）；反了就把 `STAIR_FORWARD_SPEED` 取负 |
| 速度 | 5 m 用时 ≈ **8.3 s**（0.6 m/s）；明显偏快/偏慢就按 5.1 重算 |
| 其它轴 | 车不应横移、不应自转（Vy=0、W=0）|

标定完把 `STAIR_CH1_BENCH_FORCE_AUTO` 改回 **0**。

### 5.3 正式流程验证（状态机接上后）

| 步骤 | 现象 |
|---|---|
| 第一部分运行时推摇杆 | 底盘**跟着走**（PASS，真实遥控）|
| 第二部分启动的同一拍 | 底盘开始以 0.6 m/s 前进（摇杆此时无效）|
| 第二部分运行中推摇杆 | 底盘**速度不变**（仍 0.6 m/s）|
| 状态 14 / 结束后 | 底盘**停住**且摇杆无效（HOLD）|
| 状态机调 `Release()` 后 | 摇杆恢复控制 |

## 6. 坑

1. **覆盖点在发布之前**：如果放在上位机覆盖（`:226`）之前，AUTO 模式下上位机会把值改回去。当前放在其后 ⇒ 上楼梯优先。
2. **`HOLD` 是"保持接管"**：结束后必须由上层显式 `Release()`，否则摇杆一直无效（这是规格要求，不是 bug）。
3. **方向符号**：本工程 `+Vx` = 手动推前方向（底盘另有 180° 旋转档，已在 chassis 里处理），所以自动值取 **正**；实测反了再取负。
4. 台架 `FORCE_AUTO` 会让车**一直前进**，必须在架空或空旷场地使用。
