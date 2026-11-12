# stair_switch — 拨杆读取 + 上楼梯两个组合识别

## 1. 定位

| 项 | 值 |
|---|---|
| 层 | **App**（`User/App/stair/`）|
| 数据源 | `Remote_Get()->Switch[0]`（右/S1）、`Switch[1]`（左/S2）|
| 档位 | 上 = **1**、中 = **2**、下 = **3**（0 = 遥控器离线/无效）|
| 事件 | `(2,2)` 按住 1 s = **第一部分启动**；`(1,1)` 按住 1 s = **第二部分确认**（仅第一部分期间）|
| 调用 | `Robot_Init()` 调 `Stair_Switch_Init()`；`Robot_Task()`（2 ms）调 `Stair_Switch_Task()` |
| 不碰 | 状态机 / ch1 / 继电器 |

## 2. 组合 → 数值 → 占用

| 逻辑 | 左 `Switch[1]` | 右 `Switch[0]` | 现有代码占用 |
|---|---|---|---|
| **(2,2)** 第一部分启动 | 中 = 2 | 中 = 2 | ⚠️ 右=2 ⇒ `cmd_task.cpp:148` 进 **CMD_MODE_AUTO** |
| **(1,1)** 第二部分确认 | 上 = 1 | 上 = 1 | 右=1 ⇒ REMOTE；左=1 ⇒ 小陀螺（已关，无动作）|
| (1,2) / (2,1) | 上/中 | 中/上 | **忽略**，不触发 |
| (3,·) | 下 | — | 右=3 ⇒ IDLE |

> (2,2) 与 AUTO 模式冲突，等做状态机那一轮再决定：抢占 或 换组合。

## 3. API

```c
void Stair_Switch_Init(void);
void Stair_Switch_Task(void);                 /* 2ms 跑一拍 */

uint8_t Stair_Switch_Left(void);              /* 1/2/3,0=无效 */
uint8_t Stair_Switch_Right(void);
uint32_t Stair_Switch_Hold_Ms(void);          /* 当前组合已稳定多久 */

void Stair_Switch_Set_Part1_Active(bool on);  /* 状态机进入/退出第一部分时调 */
bool Stair_Switch_Is_Part1_Active(void);

Enum_Stair_Sw_Event Stair_Switch_Take_Event(void);   /* 取走即清(一次性) */
const char *Stair_Switch_Combo_Name(uint8_t l, uint8_t r);
```

`Enum_Stair_Sw_Event`：`STAIR_SW_EVT_NONE / _PART1 / _PART2`。

## 4. 判据细节

```
① 遥控器离线(Remote_Is_Online()==false) ⇒ 左右都记 0,不触发任何事件
② 组合一变(左或右任一变化)            ⇒ 计时清零、允许重新触发
③ 稳定按住 ≥ 1000 ms                  ⇒ 产生一次事件(同一组合不会重复触发)
④ (1,1) 额外要求 Stair_Switch_Set_Part1_Active(true)
⑤ (1,2)/(2,1) 等过渡组合              ⇒ 与目标组合不匹配,天然忽略
```

## 5. 逐档位实测方法（记录原始值）

**不用改代码**：调试助手已经在上报这两个值。

1. 打开调试助手（新脚本那个窗口），连接后看表格里的「**拨杆**」行：

```
拨杆    左=2  右=2
```

- **左** = `Switch[1]`（S2）
- **右** = `Switch[0]`（S1）

2. 逐档位拨动，记录数值：

| 左拨杆位置 | 记录「左=」 | 右拨杆位置 | 记录「右=」 |
|---|---|---|---|
| 上 | ___ | 上 | ___ |
| 中 | ___ | 中 | ___ |
| 下 | ___ | 下 | ___ |

3. 期望值：

| 位置 | 期望 |
|---|---|
| 上 | **1** |
| 中 | **2** |
| 下 | **3** |

4. 组合验证（看事件是否按预期产生，需要临时观察变量或用调试器）：

| 操作 | 期望 |
|---|---|
| 左中+右中 按住 1 s | 产生 `STAIR_SW_EVT_PART1` |
| 只按 0.5 s 就松开 | **不产生**事件 |
| 从 (2,2) 拨到 (1,2) 再回 (2,2) | 计时重置，需重新满 1 s |
| 无第一部分情况下按住 (1,1) 1 s | **不产生** `PART2`（`part1_active=false`）|
| 先 `Stair_Switch_Set_Part1_Active(true)`，再按住 (1,1) 1 s | 产生 `STAIR_SW_EVT_PART2` |

> 若某个档位实测不是 1/2/3（例如两位拨杆只出 1/2），把实测值记下来告诉我，
> 判据表要按实测改（`STAIR_SW_UP/MID/DOWN` 三个宏即可）。

## 6. 坑

1. **左右容易搞反**：代码按 `Switch[1]=左 / Switch[0]=右`（与 `cmd_task.cpp:169/148` 一致），
   但物理丝印 S1/S2 与"左/右"的对应关系要用第 5 节实测确认。
2. **组合一变就清零**：拨杆在中间抖动（比如中位触点抖）会导致计时反复重来 —— 现象是"怎么按都不触发"，
   先看 `Stair_Switch_Hold_Ms()` 是不是总是很小。
3. **(2,2) 与 AUTO 模式重叠**：本轮只做识别，不处理冲突；接状态机时必须先解决。
