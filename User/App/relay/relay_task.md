# relay_task — 上楼梯两路继电器输出(PA0 / PA2)

## 1. 定位

| 项 | 值 |
|---|---|
| 层 | **App**（`User/App/relay/`）|
| 引脚 | **PA0**、**PA2**（上楼梯支撑）、**PE9**（夹爪气动阀；高电平吸合=闭合夹紧，默认低电平=张开）、**PE13**（机械臂吸盘继电器；高电平吸合=吸盘开，默认低电平=关闭）|
| **有效电平** | **高电平吸合**（`RELAY_PA0_ACTIVE_LOW = 0`、`RELAY_PA2_ACTIVE_LOW = 0`、`RELAY_PE9_ACTIVE_LOW = 0`、`RELAY_PE13_ACTIVE_LOW = 0`）|
| 上电默认 | **断开**（输出低）|
| 每拍行为 | 无条件重写期望电平（幂等）|
| 驱动方式 | 直接写 GPIO；`RELAY_USE_ELECTRIC=1` 时可切到 `dev_electric` |
| 调用 | `Robot_Init()` 调 `Relay_Init()`；`Robot_Task()`（2 ms）调 `Relay_Task()` |

## 2. 配置（全在 `relay_task.h` 顶部）

```c
#define RELAY_PA0_GPIO_Port   GPIOA
#define RELAY_PA0_Pin         GPIO_PIN_0
#define RELAY_PA2_GPIO_Port   GPIOA
#define RELAY_PA2_Pin         GPIO_PIN_2
#define RELAY_PE9_GPIO_Port   GPIOE
#define RELAY_PE9_Pin         GPIO_PIN_9
#define RELAY_PE13_GPIO_Port  GPIOE
#define RELAY_PE13_Pin        GPIO_PIN_13

#define RELAY_PA0_ACTIVE_LOW  0     /* 0 = 高电平吸合（本车继电器模块） */
#define RELAY_PA2_ACTIVE_LOW  0
#define RELAY_PE9_ACTIVE_LOW  0     /* 0 = 低电平默认张开，高电平吸合闭合夹爪 */
#define RELAY_PE13_ACTIVE_LOW 0     /* 0 = 低电平默认关闭，高电平吸合开启机械臂吸盘 */

#define RELAY_USE_ELECTRIC    0     /* 1 = 走 dev_electric（需 CubeMX 里 RELAY_x 标签） */
#define RELAY_BENCH_MODE      0     /* 1 = 台架演示：2 s 节拍 A吸/A断/B吸/B断 */
```

电平换算（代码里就一行）：

```c
level = (on == active_low) ? GPIO_PIN_RESET : GPIO_PIN_SET;
```

| 高电平吸合（active_low = 0）| 输出 |
|---|---|
| 吸合（on = true）| **高 3.3 V** |
| 断开（on = false）| **低 0 V** |

## 3. 状态映射（规格的唯一实现）

`Relay_Apply_Stair_State(state)`，`state = 0` 表示“非上楼梯”：

| 状态 | PA0 | PA2 |
|---|---|---|
| 0（平地/空闲/中止后）| 断开 | 断开 |
| 1 | **吸合** | 断开 |
| 2 ~ 6 | **吸合** | **吸合** |
| 7 | **断开** | **吸合** |
| 8 ~ 11 | **吸合** | **吸合** |
| 12（含 800 ms 停顿）| **吸合** | **吸合** |
| 13（含之后 1 s）| **吸合** | **吸合** |
| 14 | 断开 | 断开 |

```c
pa0 = (state >= 1 && state <= 6) || (state >= 8 && state <= 13);
pa2 = (state >= 2 && state <= 13);
```

> 集成约定：状态机在“13 之后的 1 s”里必须**保持 state = 13**，进入 14 才切，否则 PA2 会提前断开。`Relay_Apply_Stair_State()` **不改 `RELAY_OUT_PE9` 与 `RELAY_OUT_PE13`**，避免上楼梯时误动夹爪或机械臂吸盘。

## 4. API

```c
void Relay_Init(void);
void Relay_Task(void);                              /* 每拍幂等重写 */
void Relay_Set(Enum_Relay_Out idx, bool on);
bool Relay_Get(Enum_Relay_Out idx);
void Relay_All_Off(void);
void Relay_Apply_Stair_State(uint8_t state);        /* ★ 状态机只调这个 */
```

## 5. 接线与极性

```
PA0 → 继电器模块 IN1      模块 VCC = 5V（右上舵机口现成）, GND = 板 GND
PA2 → 继电器模块 IN2
```

- **高电平吸合**：上电 / 非上楼梯 ⇒ 输出**低** ⇒ 断开；
- 若换成低电平触发的模块：把对应的 `RELAY_PAx_ACTIVE_LOW` 改成 **1**；
- 不要用 MCU 引脚直接驱动裸线圈（必须经过模块上的三极管/光耦）。

## 6. 台架步骤

### 6.1 上电电平（静态）

| 步骤 | 测量 | 期望（高电平吸合）|
|---|---|---|
| 上电，不进上楼梯 | PA0 对 GND | **≈0 V（低）** = 断开 |
| 同上 | PA2 对 GND | **≈0 V（低）** = 断开 |
| 看模块 | 指示灯 | 两路都灭、无吸合声 |

> 高电平吸合的好处：CubeMX 里 PA0/PA2 初始电平就是 **Low** ⇒ 上电天然断开，**不存在毛刺**
> （低电平吸合的模块才需要把初始电平改成 High）。

### 6.2 两路分别吸合/断开（动态）

**方式 A：台架演示模式**

```c
/* relay_task.h */
#define RELAY_BENCH_MODE   1
```

| 时间 | PA0 | PA2 | 现象（高电平吸合）|
|---|---|---|---|
| 0~2 s | 吸合（高）| 断开（低）| IN1 灯亮、“哒”一声 |
| 2~4 s | 断开 | 断开 | 都灭 |
| 4~6 s | 断开 | 吸合（高）| IN2 灯亮 |
| 6~8 s | 断开 | 断开 | 都灭 |

测完改回 **0**。

**方式 B：调 API**

```c
Relay_Set(RELAY_OUT_PA0, true);   Relay_Get(RELAY_OUT_PA0);   // 应回 true，PA0 变高
Relay_Set(RELAY_OUT_PA0, false);
Relay_Set(RELAY_OUT_PA2, true);
Relay_Set(RELAY_OUT_PA2, false);
```

### 6.3 状态映射（状态机就绪后）

`Relay_Apply_Stair_State(0..14)` 逐个调，对照第 3 节表格核对。

### 6.4 临时测试模式（500 ms 高 / 500 ms 低）—— ✅ 已测完，代码已注释

2026-11-07 台架验证通过：两路同步、500 ms 吸合 / 500 ms 断开、循环正常。

代码现状（已关闭）：

```c
/* relay_task.h */
// #define RELAY_TEST_500MS        1        ← 已注释

/* relay_task.cpp */
// #if RELAY_TEST_500MS
// static void Relay_Test_Tick(...) { ... }
// #endif                                    ← 整段已注释
```

以后要再测：解开上面两处注释即可（不需要改别的）。

## 7. 坑

1. **不要随手把 `RELAY_USE_ELECTRIC` 改 1**：`dev_electric` 里这两路是**低有效**（`active_low = false`），
   与本车的高电平模块**相反**。真要切过去，必须同步改 `User/Device/electric/dev_electric.cpp` 的通道表
   （禁止层，需单独申请）。
2. **PA0 原是 TIM2_CH1_ETR、PA2 原是 TIM2_CH3**：CubeMX 里已改成纯输出，不要再配回 TIM2。
3. 新增 `.cpp` 后必须重新 configure（除非给 `file(GLOB_RECURSE ...)` 加 `CONFIGURE_DEPENDS`）。
