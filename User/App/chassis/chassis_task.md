# chassis_task — 底盘任务（麦轮：指令 + IMU → 四轮目标 + 里程计）

文件：`chassis_task.h` / `chassis_task.cpp`
任务：**500 Hz（2 ms）**、优先级 `osPriorityNormal`、栈 2048 B（`robot_def.h` 里改）

---

## 1. 它在流程图里的位置

```
MSG_TOPIC_CMD          ─┐
MSG_TOPIC_IMU_CHASSIS  ─┴─► Chassis_Task() ─┬─► 写电机目标(motor_task_set_wheel_rpm)
                            Class_chassis_M4  ├─► MSG_TOPIC_CHASSIS ─► gimbal / highRise / error
                            (麦轮解算+里程计) └─► error_task 关键数据快照(底盘指令 + 实际)
```

## 2. 每拍做什么（500 Hz）

```
① 收 CMD(广播:Msg_Is_New + Msg_Latest)       ← 遥控器/裁判系统给的指令
② 收 IMU_CHASSIS                              ← 连续 yaw
③ 小陀螺"上升沿" ⇒ s_m4.Set_Top_Yaw(yaw)      ★ 记下启动那一刻的 yaw 作 0 位
④ 反解:x/y/w(m/s,m/s,rad/s) → 四轮 rpm
     小陀螺 ⇒ count_run2(xyv, yaw)(内部按 yaw-top_yaw 旋到机体系)
     普通   ⇒ count_run1(xyv)
⑤ 读实测轮速(电机反馈 rad/s → rpm)+ forward_count() 正解里程计
⑥ 限功率:Power_Est = Σ|实测力矩|×|实测转速|,超裁判系统上限就按比例回退速度指令
⑦ 写电机:motor_task_set_wheel_rpm(i, rpm*scale*s_motor_dir[i], kd)   ← 内部做 rpm → rad/s
⑧ 发布 CHASSIS + 写 error 快照(Chassis_Cmd / Chassis_Now)
```

## 3. ★ 单位约定（统一在一处换算）

| 环节 | 单位 |
|---|---|
| `Cmd_Data_t.Chassis_Vx/Vy/W` | **m/s、m/s、rad/s** |
| `Class_chassis_M4` 输入 `X_Y_W[3]` | 同上 ✓ |
| `Class_chassis_M4` 输出 `Get_Speed(i)` | **rpm**（`|V|·cos/r × 30/π`）|
| `motor_task_set_wheel_rpm(i, rpm, kd)` | 收 **rpm** ⇒ 内部 ×`MATH_RPM_TO_RADPS` ⇒ 关节侧 rad/s |
| 电机接口(`Set_W` / `Get_Now_W`) | **关节侧 rad/s**（按《电机使用说明.md》✓）|

⇒ **换算只在 `motor_task` 里做一次** ✓，底盘任务全程用 rpm ✓

## 4. 参数（★ 按实车改，都在 `chassis_task.cpp` 顶部）

```c
#define CHASSIS_HALF_A      0.30f   // 半轴距 a/2 [m]  ← 占位,按实车量
#define CHASSIS_HALF_B      0.30f   // 半轮距 b/2 [m]  ← 占位,按实车量
#define CHASSIS_WHEEL_R     0.06f   // 轮半径 [m]      ← 占位,按实车量
#define CHASSIS_WHEEL_KD    1.0f    // MIT 速度控制阻尼(大疆这条路径不用)
#define CHASSIS_POWER_KP    0.5f    // 限功率回退快慢

// ★★ 车体坐标系相对算法坐标系的旋转档位(90° 整数倍):0/1/2/3 = 0°/90°/180°/270°
//    只旋平移 (vx,vy),不改变 ω ⇒ 专门用来修"整体转了几度",不会把自转串坏
#define CHASSIS_FRAME_QUARTER_TURNS   2      // 当前:180°

// 辊子方向(A/B)+ 方位(±1):按**真实轮位**填,下标 = 电机注册表下标
static chassis_M_wheel_init s_m4_init[4] = {
    {CHASSIS_A, {+1, -1}},   // 0 右前 A
    {CHASSIS_B, {+1, +1}},   // 1 左前 B
    {CHASSIS_A, {-1, +1}},   // 2 左后 A
    {CHASSIS_B, {-1, -1}},   // 3 右后 B
};
static const uint8_t s_motor_index[4] = {0,1,2,3};          // 轮 → 电机注册表下标
static const float   s_motor_dir[4]   = {+1,-1,+1,-1};      // ★ 实测左右镜像装法
```

**坐标系（算法层约定，不能改）**：x 向前、y 向左、ω 逆时针。
`wheel_xy` 的 ±1 就是“这个轮子在 +x/-x、+y/-y 哪一侧”。

**A/B 是辊子方向（±45°）**，不是电机/ID：`alg_chassis_control.cpp` 里
`chassis_M_math_sin_cos` = `A:(0.707,+0.707)`、`B:(0.707,-0.707)`。
标准 X 型麦轮一定是**相邻相反、对角相同**（当前 A 在 右前/左后，B 在 左前/右后）。

> ★★ **两个旋钮，分工明确，一次只动一个：**
>
> | 旋钮 | 在哪里 | 修什么 | 会不会影响自转 |
> |---|---|---|---|
> | **A：帧旋转** `CHASSIS_FRAME_QUARTER_TURNS` | `chassis_task.cpp` | 平移整体转 0/90/180/270 | **不会**（ω 不参与）|
> | **B：装向** `s_motor_dir[4]` | 同上 | 自转变“前后分组”、某个轮子反转 | 会 |
>
> 当前实车：**A = 2（180°）**、**B = {+1,-1,+1,-1}**（左侧电机镜像装法）。
> 判据：架空推前后 → 四轮同向且车往**前**；推左杆左右 → **左列一组 / 右列一组**。
>
> ✗ **不要**用“换 Vx/Vy 通道”凑方向：那是镜像（行列式 −1），会翻手性，自转必坏。
>
> ⚠️ 宏名注意：轮子方位用的是枚举 `CHASSIS_A` / `CHASSIS_B`（辊子方向），
> 几何参数叫 `CHASSIS_HALF_A/B` —— **别撞名** ✗（我一开始就撞了 ✗）

### ★ 台架自检开关（查"自转不动"用）

```c
#define CHASSIS_SELFTEST_W_ENABLE   0      /* 1 = 忽略遥控,固定给自转;测完必须改回 0 */
#define CHASSIS_SELFTEST_W_RAD_S    1.0f   /* 1 rad/s ⇒ 四轮约 ±67 rpm */
```

打开后**架空上电**，车会以 1 rad/s 一直自转。三种现象直接定位：

| 现象 | 结论 | 下一步 |
|---|---|---|
| 左两轮一个方向、右两轮相反 | 解算 + 电机都正常 | 问题在遥控通道（见 `cmd_task.md` 的 `CMD_CH_W`）|
| 四轮两两抵消 / 方向不对 | A/B 或装配 | 先量机械，再校准 `s_m4_init` |
| 四个都不转 | 电机没写进去 | 看 `Chassis.Unit_Count`、错误码 20+n |

> 这个开关只改 `xyv[]` 的输入，**不动算法、不动电机**，测完改回 0 即可。

## 5. 现在的接线现状（重要）
* 当前实车：**4 台 3508 麦轮**，全挂 FDCAN1，`motor_task_get_count() == 4`。
* 注册表下标（`motor_task.cpp` 的 `s_dj_ids`）与表里的轮位（现在按**真实轮位**填）：

  | 下标 | 注册表 CAN ID | 表里轮位 | A/B |
  |---|---|---|---|
  | 0 | 2（`0x202`）| 右前 | A |
  | 1 | 1（`0x201`）| 左前 | B |
  | 2 | 4（`0x204`）| 左后 | A |
  | 3 | 3（`0x203`）| 右后 | B |

  > 表按真实轮位填；“平移歪 90° / 自转变前后分组”由 `s_motor_dir = {+1,-1,+1,-1}`
  > （左侧电机镜像装法）修正。通道保持标准（Vx←ch1、Vy←ch0），**不做坐标旋转**。

* `s_motor_index` 保持 `{0,1,2,3}`：算法第 i 个轮子 → 注册表第 i 台。
* 台架单轮测试时，把 `s_motor_index[i]` 临时改成 `0xFF`（该轮不写），或停掉底盘任务。

### 2 舵轮 + 2 全向轮（D Q / Q D）

* 解算类 `Class_chassis_D2Q2` 已加在 `alg_chassis_control.h/.cpp`；
* `chassis_task.cpp` 里已放好 `s_d2q2` / `s_d2q2_init` 的预留配置，并在 `Chassis_Init()` 里初始化；
* **但 `Chassis_Task()` 目前仍走 `s_m4`**，D2Q2 还没有接入控制回路。
* 启用前需要：
  1. 2 个转向 + 2 个驱动电机（共 4 台）注册进 `motor_task`；
  2. 每拍把两个 D 轮的实测转向角喂给 `s_d2q2.Set_Seat_Now()`；
  3. 用 `s_d2q2.count_run1/count_run2` 替换 `s_m4` 的反解；
  4. 用 `s_d2q2.forward_count()` 替换 `s_m4.forward_count()`。
* Q 轮只承重，**不需要电机/编码器**，也不参与解算。

## 6. 发布的数据 `Chassis_Data_t`

| 字段 | 单位 | 说明 |
|---|---|---|
| `Vx` / `Vy` / `W` | m/s, m/s, rad/s | **里程计正解**的车体速度 |
| `Wheel_Speed[4]` | rpm | 各轮目标（已含限功率回退）|
| `Wheel_Now_Speed[4]` | rpm | 各轮实测 |
| `Wheel_Seat[4]` | rad | 舵轮转向目标（麦轮恒 0）|
| `Yaw_Total` | rad | 本拍用的连续 yaw |
| `Top_Yaw` | rad | 小陀螺零位 |
| `Power_Est` / `Power_Limit` | W | 估计功率 / 裁判系统上限 |
| `Mode` / `Spin` / `Unit_Count` / `Online` / `Seq` | — | 状态 |

## 7. API

| 接口 | 说明 |
|---|---|
| `Chassis_Init()` | 初始化解算层（`Robot_Init()` 里调）|
| `Chassis_Task()` | 跑一拍（CHASSIS 任务 500 Hz 调）|
| `Chassis_Get()` | 读 `const Chassis_Data_t*` |
| `Chassis_Is_Online()` | IMU 在线 + 至少一路电机可用 |
| `Chassis_Get_Wheel_Rpm(i)` | 某路目标轮速 |
| `Chassis_Set_Top_Yaw_Now()` | 手动对齐小陀螺零位（调试）|

## 8. 坑

1. **小陀螺零位只在"上升沿"对齐一次** ✗ ⇒ 一直按着不会反复重置 ✓；要重新对齐就用 `Chassis_Set_Top_Yaw_Now()` ✓
2. **A/B 填错 = 走斜线** ✗ —— 推前后走斜线、推左右也走斜线，都是 `s_m4_init` 的 A/B 错位；
   标准 X 型一定"相邻相反、对角相同"✓
3. **某个轮子反转 ⇒ 改 `s_motor_dir`，不要改接线** ✗
   算法里有 `speed *= wheel_xy[0]`（前/后半轴符号固定反向），如果实车四个电机装法一致，
   就会有一半轮子方向不对 —— `s_motor_dir[i] = -1` 同时翻转目标与反馈，里程计也跟着一致 ✓
4. **限功率是"按实测力矩估计"的近似** ✗ —— 不是裁判系统的真实功率；要更准得用裁判系统的功率缓冲/电流反馈 ✓
5. **`Msg_Latest` 是广播式** ✓ ⇒ 别用 `Msg_Pop`（会把指令从环形里拿走，别的任务就没了 ✗）
6. 电机没初始化成功（`is_init_ok == false`）时本任务**不写那一路** ✓ ⇒ 现象是"某个轮子不动"，看 `Unit_Count` 和错误码 20+n ✓
7. **已知问题：里程计 `Vy` 可能恒 0** ⚠️
   `Class_chassis_M4::forward_count()` 里的组合符号（`sum_y = -s0+s1-s2+s3`）与反解的速度符号对不上，
   推着车横移时 `Chassis.Vy` 也可能读到 0。**只影响遥测，不影响驱动**；
   修它要动 `User/algorithm/`（算法层），按规矩没动，需要时再说。

## 9. 上板自检

```
① 上电:Chassis_Get()->Unit_Count == 4(四台都收到过反馈);Online == true
② 架空、遥控器 S1 打到上(REMOTE):
   · 推 vx>0 ⇒ 四轮都朝"让车往前"的方向转(若某个反了 ⇒ 改 s_motor_dir)
   · 推 vy>0 ⇒ 左前+右后 vs 右前+左后 两组反向
   · 给 w>0 ⇒ 左侧两轮向前、右侧两轮向后(逆时针)
③ 小陀螺**已停用**（`cmd_task.cpp` 的 `CMD_SPIN_ENABLE = 0`）:S2 打到上，`Top_Yaw` 应保持 0、指令不被旋转
   （恢复小陀螺后再测:Top_Yaw 变成当前 yaw，车自转但平移仍按遥控器）
④ 落地低速(0.2 m/s)试:方向对、不跑偏、不抖;再逐步加到正常速度
⑤ 手动推车:Vx 应能读出来(注意：Vy 可能是 0，见坑 7)
⑥ 某轮堵转:Power_Est 上升 ⇒ 超过 Power_Limit 时 Wheel_Speed 会被回退
⑦ Msg_Get_Published(MSG_TOPIC_CHASSIS) ≈ 500/s
```

---

## 斜坡（加速度）限制（2026-11-07 新增）

| 轴 | 每 1 ms 最大变化 | 等效最大加/减速度 | 宏 |
|---|---|---|---|
| X（前后）| 0.001 m/s | **1.0 m/s²** | `CHASSIS_RAMP_VX_PER_MS` |
| Y（左右）| 0.001 m/s | **1.0 m/s²** | `CHASSIS_RAMP_VY_PER_MS` |
| W（自旋）| 0.001 rad/s | **1.0 rad/s²** | `CHASSIS_RAMP_W_PER_MS` |

* 位置：`Chassis_Task()` 的 **③.5**（门控之后、反解之前），把 `s_cmd.Chassis_Vx/Vy/W` 换成斜坡后的值。
* 按**真实 dt** 积分（`Timestamp_Get_Ms()`），单次最多按 100 ms 补偿（`CHASSIS_RAMP_DT_MAX_MS`），
  防止任务卡顿后一步跳完。
* 掉线 / `Motion_Allowed=false` 时目标为 0，**同样按斜坡刹停**（1 m/s → 0 约 1 s），不是瞬间断。
* 台架自检（`CHASSIS_SELFTEST_W_ENABLE=1`）**绕过**斜坡，直接给固定自转。

调参：

| 想要 | 改法 |
|---|---|
| 更跟手 | 三个宏调大，如 `0.003f`（= 3 m/s²，0→1 m/s 约 0.33 s）|
| 更柔 | 调小，如 `0.0005f`（= 0.5 m/s²，0→1 m/s 约 2 s）|
| 刹车比加速急 | 把 `Chassis_Slope_Limit` 改成加速/减速用两个不同上限 |
