# suck_io —— PE2/PE3 改作吸盘/喷气继电器输出

> 位置：`User/App/suck/`　层：App　改代码时同步改本文件

## 1. 干什么

把原来 USART10 的两个脚（**PE2 = RX、PE3 = TX**）改成普通 GPIO 输出，驱动吸盘气路：

| 模式 | `SUCK_MODE_*` | PE2（吸气阀） | PE3（喷气阀） |
|---|---|---|---|
| 停止 | `SUCK_MODE_OFF (0)` | 0 | 0 |
| 吸气 | `SUCK_MODE_VACUUM (1)` | **1** | 0 |
| 喷气 | `SUCK_MODE_BLOW (2)` | 0 | **1** |

两路**互斥**，不会同时打开。极性由 `SUCK_IO_ACTIVE_HIGH` 决定（默认 1 = 高有效）。

## 2. 接口

```c
void    Suck_IO_Init(void);          // Robot_Init() 里调
void    Suck_Set_Mode(uint8_t mode); // 0/1/2，见上表
void    Suck_Set(bool on);           // 兼容旧写法：on -> 吸气, off -> 停止
uint8_t Suck_Get_Mode(void);
uint8_t Suck_Get_Level(void);        // bit0 = PE2, bit1 = PE3 实际电平
```

调试通道（机械臂 LAB 命令 **38**）：

```python
arm.set_suck(0)   # 全停
arm.set_suck(1)   # 只点 PE2（吸气）
arm.set_suck(2)   # 只点 PE3（喷气）
```

该命令**只驱动 PE2/PE3，不碰 PE13**（PE13 是机械臂吸盘的另一路，由 `s_vacuum` 控制）。
发送 `SET_SUCK` 后会置"手动标志"，`s_vacuum` 不再覆盖；发抓取/放下命令会自动恢复自动模式。

自动联动（`arm_task.cpp` 的 `Sync_Suck_Output()`）：

| 动作 | 输出 |
|---|---|
| 抓取（`s_vacuum = 1`） | 吸气 |
| 放下且已到底/抬起（`s_place_mode != 0 && !s_vacuum`） | 喷气 |
| 其它（待机） | 停止 |

## 3. 两种接法（关键开关）

头文件里两个开关决定"谁管这两个脚"：

```c
#define SUCK_IO_ENABLE          1   // 1 = 接管 PE2/PE3；0 = 完全不碰（激光/串口可用）
#define SUCK_IO_TAKEOVER_UART   1   // 1 = 运行时从 USART10 抢（不改 CubeMX）
                                    // 0 = 已在 CubeMX 里把 PE2/PE3 配成 GPIO_Output
```

### 3.1 现在（不改 CubeMX）

- `SUCK_IO_ENABLE = 1`、`SUCK_IO_TAKEOVER_UART = 1`
- `Suck_IO_Init()` 会 `HAL_UART_DeInit(&huart10)`，再把 PE2/PE3 配成推挽输出。
- `laser_task.h` 的 `LASER_ENABLE` 必须是 0（否则激光模块会去初始化这个串口）。

### 3.2 去 CubeMX 改成 GPIO 之后（**必须同步改代码**）

1. CubeMX：`USART10` 关闭 → PE2、PE3 设为 `GPIO_Output`（推挽、低速、初始电平 Low）；
2. 生成代码后，把 `SUCK_IO_TAKEOVER_UART` 改成 **0**；
3. 编译。

为什么必须改 0：CubeMX 删掉 USART10 之后，`huart10` 这个变量就不存在了，
`SUCK_IO_TAKEOVER_UART = 1` 会引用它 → **编译报错**。改成 0 后本模块不再引用 `huart10`，
只写电平（引脚已由 `MX_GPIO_Init()` 配好）。

### 3.3 以后想改回激光测距

```c
// suck_io.h
#define SUCK_IO_ENABLE          0
// laser_task.h
#define LASER_ENABLE            1
```
并在 CubeMX 里把 PE2/PE3 配回 `USART10_RX/TX`（19200 8N1）。

## 4. 上板自检

| 步骤 | 期望 |
|---|---|
| 上电 | PE2=0、PE3=0（不吸不喷） |
| `arm.set_suck(1)` | PE2=1、PE3=0，吸盘吸气 |
| `arm.set_suck(0)` | 两路 0，松开 |
| `arm.set_suck(2)` | PE3=1、PE2=0，喷气 |
| 读 `GPIOE->MODER` | PE2/PE3 的 2 位 = `01`（输出） |
| 读 `suck_io_s_level` | bit0/bit1 与实测电平一致 |

SWD 直接看引脚（GPIOE 基址 `0x58021000`）：

```
mdw 0x58021000 1     # MODER
mdw 0x58021014 1     # ODR: bit2 = PE2, bit3 = PE3
```

## 5. 坑

1. **PE13 不是这两个脚**：PE13 是机械臂吸盘的另一路继电器（`RELAY_OUT_PE13`，`s_vacuum` 控制），
   和 PE2/PE3 完全独立。调试时别把两者搞混（用 `SET_SUCK` 才不会动 PE13）。
2. `HAL_UART_DeInit()` 必须在引脚重配之前，否则 USART10 的复用功能会把 GPIO 配置顶回去。
3. `laser_task` 与本节共用 USART10：`LASER_ENABLE = 1` 和 `SUCK_IO_ENABLE = 1` **不能同时为 1**。
4. 若继电器是低电平触发，把 `SUCK_IO_ACTIVE_HIGH` 改 0 即可（无需改其它逻辑）。
