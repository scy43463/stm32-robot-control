# motor_task — 电机应用层(C++)

**位置**：`User/App/motor_task/`
**一句话**：持有电机实例、注册 CAN 接收、每拍写目标 → 算 PID → 按各自频率发帧；对 C 侧只暴露 `motor_task_init()` / `motor_task()`。

| 文件 | 说明 |
|---|---|
| `motor_task.h` | 纯 C 声明（`extern "C"`），C 文件可安全 include |
| `motor_task.cpp` | C++ 实现：实例 + 初始化 + 接收分发 + 跑一拍 |
| `motor_task.md` | 本文件 |

---

## 1. 当前接的电机

| 注册表下标 | 轮位 | 总线 | 反馈 ID | 型号 | 减速比 | 模式 |
|---|---|---|---|---|---|---|
| 0 | 右前 | FDCAN1 | `0x202`（ID 2） | `MOTOR_DJ_M3508` | 19.2 | 速度 |
| 1 | 左前 | FDCAN1 | `0x201`（ID 1） | `MOTOR_DJ_M3508` | 19.2 | 速度 |
| 2 | 左后 | FDCAN1 | `0x204`（ID 4） | `MOTOR_DJ_M3508` | 19.2 | 速度 |
| 3 | 右后 | FDCAN1 | `0x203`（ID 3） | `MOTOR_DJ_M3508` | 19.2 | 速度 |

- **4 台挂在同一组**：反馈 `0x201~0x204`、控制帧 `0x200`（一拖四，一帧带 4 台）。
- **下标按“轮位”排、不按 CAN ID 大小排**（`s_dj_ids` 的顺序），这样底盘 `s_m4_init` 的轮序不用动：
  `s_motor_index` 保持 `{0,1,2,3}` = 右前/左前/左后/右后。
- 达妙：`DM_MOTOR_N = 0`，代码用 `#if` 屏蔽，不占数组、不进回调。
- 宇树 485：`MOTOR_485_ENABLE = 0`（在 `robot_def.h`），代码整段编译掉。
- 所以 `motor_task_get_count()` 当前返回 **4**。

### 电机总开关

```cpp
#define MOTOR_TASK_ENABLE 1   // 0 = 系统里没有电机:不初始化、不驱动、不报电机错误码
#define MOTOR_DJ_N        4u  // 台数(必须 = MOTOR_DJ_UNIT_MAX)
#define MOTOR_POS_LOOP_ENABLE 0   // 麦轮只跑速度环;舵轮才需要位置环
```

为 0 时：`motor_task_init()` 不碰 DJI、`motor_task()` 不写目标/不发帧、`motor_task_get_count()` 返回 0，`error_task` 不会报 `20+/40+/60+`。

---

## 2. 数据流

```
3508 电调 ──(1kHz 自动反馈 0x201)──► FDCAN1 RX FIFO0
                                        │ RX FIFO0 中断
                                        ▼
                         bsp_fdcan: HAL_FDCAN_RxFifo0Callback
                                        ▼
                         CAN1_Callback()  (ISR,只解析)
                                        ▼
                         dj_motor.recv() → Now_Pos/W/T
                         dj_rx_us = 收到时刻

MOTOR 任务 1kHz
  motor_task()
    ├─ 写目标:速度 Set_W(rpm×π/30) / 位置 Set_Pos(rad)
    ├─ 到点:dj_motor.Calculate()  → out(电流刻度)
    └─      dj_motor.send()       → 0x200 广播帧
```

> ⚠️ **不要在 `motor_task()` 里轮询 `HAL_FDCAN_GetRxMessage()`**：接收已经由
> `bsp_fdcan` 的 FIFO0 中断分发；任务里再读会跟中断抢同一个 FIFO。

---

## 3. 配置（`motor_task.cpp` 顶部）

| 宏 | 当前值 | 含义 |
|---|---|---|
| `MOTOR_TASK_ENABLE` | `1` | 电机总开关 |
| `MOTOR_DJ_N` | `4` | 麦轮台数（必须 = `MOTOR_DJ_UNIT_MAX`，有 `static_assert`） |
| `MOTOR_POS_LOOP_ENABLE` | `0` | 麦轮不需要舵向位置环 |
| `DM_MOTOR_N` | `0` | 达妙台数（0 = 不编译 DM 相关代码） |
| `MOTOR_ONLINE_TIMEOUT_US` | `100000` | 100 ms 没反馈 = 离线 |
| `DJ_GEAR_RATIO` | `19.2` | 3508 标准版自带减速箱（有外部减速就 × 外部比） |
| `DJ_KP` / `DJ_KI` / `DJ_KD` | `0.40` / `0.002` / `0` | 速度环，**轮侧 rad/s → 轮侧 N·m** |
| `DJ_SPEED_MAX_OUT` / `MAX_IOUT` | `6.0` / `0.50` | 力矩上限 / 积分限幅 [N·m] |

> 上电默认目标 0，不会自己转。台架试转：`motor_task_set_target_rpm(100)`（**只对 0 号/右前**）。
> 速度环 Kp 从 **0.40** 起（12 rad/s 误差 ≈ 4.8 N·m）；抖就把 Kp/Ki 减半，跑不动就加 Kp。

---

## 4. `motor_task_init()`

```
① dj_group.Init(&hfdcan1, ids[4], M3508, motor_speed, 1000Hz)
     ids = {0x202, 0x201, 0x204, 0x203}   ← 下标 0..3 = 右前/左前/左后/右后
     失败(非法 id / 不同组)⇒ dbg_init_step = 0xE1,整组不动
② 逐台 Set_Gearbox_Rate(19.2)
③ 逐台 PID_speed.Init(DJ_KP, DJ_KI, …)
④ (位置环关闭,PID_Angle 不初始化)
⑤ bsp_can_init(&hfdcan1, CAN1_Callback)   ← 注册回调 + Start + 开 RX FIFO0 中断
⑥ 逐台 enable()                            ← 只置命令位；之后每拍持续发帧
```

顺序原因：**先 Init 对象，再启动总线/开中断**，避免第一帧反馈在对象配置好之前进回调。
组对象 `Class_Motor_DJ_Group` 在 `motor_DJ.h`：一个对象持有 4 台，专门解决“一拖四只发一帧”。

---

## 5. `motor_task()` 每拍

```
① for i in 0..3:
     不在线 ⇒ 目标清零 + lose()(只做一次,防积分)
     在线   ⇒ Set_W(target_rpm[i] × π/30)      （位置环关闭,始终速度模式）
② if (dj_group.Is_Send_Due()) { PID_Calculate_All(); Send(); }
```

- `PID_Calculate_All()`：4 台各自算速度环，把 `out` 写进**本组共用的**帧缓冲。
- `Send()`：**整组只发一帧 `0x200`**，并给 4 台都记发送时刻。
  ⚠️ 不要逐台 `send()` —— 会把同一帧发 4 次（TX 白占 + 相位乱）。
- `send()`：命令位 DISABLE 时**仍继续发**，但强制 `out=0`（大疆没有失能帧，停发会让电调保持上一拍电流）；TX FIFO 满时不 `Mark_Sent()`，下一拍重试，并累加 `Tx_Fail`。

---

## 6. API

| 接口 | 说明 |
|---|---|
| `motor_task_init()` | 初始化 + 注册接收 + 使能（不建任务） |
| `motor_task()` | 跑一拍；MOTOR 任务 1kHz 调 |
| `motor_task_get_count()` | 台数（当前 **4**；总开关为 0 时 0） |
| `motor_task_is_init_ok(i)` | 是否收到过反馈（`dj_rx_us != 0`） |
| `motor_task_is_online(i)` | 100ms 内是否收到过反馈 |
| `motor_task_get_m_error(i)` | 故障码（DJI 反馈里没有，恒 0） |
| `motor_task_get_name(i)` | `"CAN1-DJ-3508"` |
| `motor_task_set_wheel_rpm(i, rpm, kd)` | 切速度模式 + 写目标（kd 保留不用） |
| `motor_task_get_wheel_rpm(i)` | 实测转速，换算成 rpm |
| `motor_task_get_now_w(i)` | 实测转速 [rad/s，关节侧] |
| `motor_task_get_now_pos(i)` | 实测位置 [rad，关节侧] |
| `motor_task_get_now_torque(i)` | 实测力矩 [N·m，关节侧] |
| `motor_task_set_steer_rad(rad)` | 切位置模式 + 写角度目标（**麦轮下 `MOTOR_POS_LOOP_ENABLE=0`，恒返回 false**） |
| `motor_task_get_steer_rad()` | 实测角度（只对 0 号，麦轮下无意义） |
| `motor_task_set_mit(i, pos, w, t, kp, kd)` | 只缓存位置/速度目标；`t/kp/kd` 忽略 |
| `motor_task_set_target_rpm(rpm)` | 只改 **0 号(右前)** 的速度目标，不切模式 |
| `motor_task_get_target_rpm()` | 读速度目标 |

### 单位

- 对外底盘/调试：**rpm**（`set_wheel_rpm` / `get_wheel_rpm`）。
- 电机接口：**关节侧 rad、rad/s、N·m**。
- 换算只在 `motor_task.cpp` 做一次：`rpm × MATH_RPM_TO_RADPS`、`rad/s ÷ MATH_RPM_TO_RADPS`。

---

## 7. 坑

1. **`Motor_Status` 不能当反馈标志**  
   大疆没有状态回读，`enable()/lose()` 会把命令值镜像进 `Motor_Status`；  
   判断“是否收到反馈”用 `dj_rx_us[i]`（`is_init_ok` / `is_online` 已经这么做）。

2. **一拖四只能发一帧**  
   4 台共用 `0x200`。逐台 `send()` 会把同一帧发 4 次，TX 白白占满、相位也乱。  
   ⇒ 一律走 `dj_group.PID_Calculate_All()` + `dj_group.Send()`。

3. **减速比别乘两次**  
   3508 标准版 `MOTOR_DJ_M3508` 类内已经是 19.2，`Set_Gearbox_Rate(19.2)` 只是显式确认；
   **不要**再在 App 里把 rpm 除一遍减速比。

4. **串口调试只对 0 号，而且会锁死底盘**  
   `motor_task_debug_*`（0x5C）只作用于 0 号（右前），并且一用就把 `s_manual_override` 置 true，
   之后底盘 500 Hz 的写入全部被忽略，**直到复位**。
   ⇒ 调完 PID 要整车跑，必须重新上电（或以后自己加一个清标志的接口）。

5. **轮子转反不要去改接线**  
   在 `chassis_task.cpp` 的 `s_motor_dir[4]` 里把对应项改成 `-1`（正向目标 → 反向转），
   目标与反馈会一起翻转，里程计不会跟着错。

6. **`DJ_KP=0.40` 只是首跑值**  
   轮侧 12 rad/s 误差 ≈ 4.8 N·m。跑起来发抖就把 Kp/Ki 减半；起步无力就加 Kp（别一次加太多）。

7. **TX 失败要可诊断**  
   `dj_group[i].Get_Tx_Fail_Count()` 持续增长 ⇒ TX FIFO 满/总线没起来；当前没接进遥测。

8. **达妙/485 是“预留路径”**  
   `DM_MOTOR_N > 0` 时才会编译 DM 代码，但 `Initialize` 里还没有逐台 `Init`（接实物时要补）；
   485 需要 `MOTOR_485_ENABLE=1` 并确认串口/帧长。

---

## 8. 上板自检

```
① 不接电机:error_task 报 20/21/22/23(四台都没反馈)，电机不转
② 接 1 台(比如 ID1/左前):只有 index 1 的 is_init_ok 变 true，其余仍报 20+n
   ⇒ 顺便验证"下标 ↔ CAN ID"表没填错
③ 四台全接:20~23 消失；拔任意一台上电顺序不同也能各自恢复
④ 台架架空、先别落地:
   · 推 vx>0(右杆向前) ⇒ 四轮都应"让车往前"的方向转(按 s_motor_dir 归一后)
   · 推 vy>0(右杆向左) ⇒ 左前+右后一组、右前+左后一组,方向相反
   · 给 w>0 ⇒ 左侧两轮向前、右侧两轮向后(逆时针)
   · (小陀螺已停用:`CMD_SPIN_ENABLE = 0`,S2 打到上也不会旋指令;恢复后再测这条)
⑤ 拔 CAN:100ms 内对应 is_online 变 false ⇒ 报 40+n
⑥ Tx_Fail 不持续增长；增长 ⇒ 查总线/TX FIFO
```

> ⚠️ `debug_task` 的遥测一帧最多带 **2 台**电机信息(`DEBUG_MAX_MOTORS = 2`,改了会动上位机协议)，
> 所以遥测面板只能看到下标 0/1(右前/左前)。要看另外两台,用调试器看 `dj_group[2]/[3]` 或底盘快照。
