# chassis_lift — 底盘四腿独立抬升/降落状态机（上位机解耦调用）

## 1. 定位与解耦方式
- **层**：App（`User/App/chassis_lift/chassis_lift.{h,cpp,md}`）
- **职责**：把底盘四条抬升腿（灵足 RS-05 × 4）的“原地最大安全高度抬升保持”与“平稳降回平地”拆成两个独立状态，与 14 步爬楼梯状态机（`stair_climb`）彻底解耦，专供上位机在高平台放箱等场景单独调用。
- **通信解耦**：通过 `msg_center` 话题 **`MSG_TOPIC_CHASSIS_LIFT`**（`Msg_Chassis_Lift_Cmd_t`）接收指令；调用方无需 `#include "chassis_lift.h"`。

## 2. 两个独立状态
| 状态 | 触发 `action` | 行为 |
|---|---|---|
| **状态 1：`RAISE`** | `MSG_CHASSIS_LIFT_RAISE (1)` | 中段极速（`20.0 rad/s, 95 rad/s²`）+ 末端 `3.4 cm` 柔着陆缓冲（`4.2 rad/s, 24 rad/s²`），约 **0.63 s** 柔和抬升至 **`CHASSIS_LIFT_MAX_RAD = 7.00 rad`（≈ `31.6 cm`）**（或自定义 `height_m`）并**持续保持**（支持 10~20 s+ 放双箱，无超时下落）；不接管底盘、不动继电器 `PA0/PA2`。 |
| **状态 2：`LOWER`** | `MSG_CHASSIS_LIFT_LOWER (2)` | 中段极速下降 + 离地最后 `3.4 cm` 柔着陆轻落至 `0 rad`（约 **0.61 s**），到位（或 2.5 s 兜底）后自动切回平地保持档并回到 `IDLE`。 |
| **急停：`STOP`** | `MSG_CHASSIS_LIFT_STOP (3)` | 立即锁死当前高度（`Stair_Motor_Hold_All()`）。 |

## 3. 安全互锁
- 当 `Stair_Climb_Is_Active()`（正在爬楼梯）时，`chassis_lift` 拒绝接管并递增 `Rejected_Count`；
- 当 `Chassis_Lift_Is_Active()` 时，`stair_climb` 不会抢占四腿电机。

## 4. 上板自检
1. **SWD 单测**：写 `g_chassis_lift_lab.action = 1, height_m = 0.0f` 后递增 `g_chassis_lift_lab.seq` → 四腿约 1.3 s 平稳升至 `~31.6 cm` 并稳态保持，`In_Position == true`；
2. 保持 15 s 后写 `g_chassis_lift_lab.action = 2` 并递增 `seq` → 四腿同步平稳降回 `0 cm` 并回归 `State == IDLE(0)`；
3. **上位机/话题调用**：发布 `MSG_TOPIC_CHASSIS_LIFT`（`action = 1` / `action = 2`），验证与机械臂放双箱并行无冲突。
