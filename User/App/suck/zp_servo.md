# zp_servo — 众灵 ZP 系列末端翻转总线舵机（USART1 / PA9）

## 1. 定位与接线
- **层**：App（`User/App/suck/`）
- **串口**：`huart1`（`PA9 = TX / PA10 = RX`，板子丝印 `USART3` 座，115200 bps 8N1）
- **接线**：舵机信号线 → `PA09`，舵机 `GND` → `GND`，舵机正极 → 外部 6~8.4 V 供电

## 2. 联动逻辑（机械臂末端 180° 翻转）
1. **上电校准（仅一次）**：`Zp_Servo_Init()` 上电立即发送回 `0°`（`ZP_SERVO_HOME_POS = 500`, `600 ms`）并置 `s_boot_home_done = 1`，抓取后绝不重复校准。
2. **抓起后极速转 180°**：大箱子（`phase 7`）/ 小箱子（`phase 35`）完全抬起到 `POST` 进入 `HOLD` 时，非阻塞触发 `Zp_Servo_Goto_180()` → 极速转至 `1833`（`+180°`, `ZP_SERVO_FAST_MS = 350 ms`）。
3. **放下后极速回 0°**：大箱子地面放下 / 第 2 层放下 / 小箱子放下完成并抬离回 `POST` 时，非阻塞触发 `Zp_Servo_Goto_Home()` → 原路极速转回 `500`（`0°`, `350 ms`）。
4. **不阻塞 500 Hz 机械臂与主控环**：`arm_task` 经 `msg_center` (`MSG_TOPIC_END_SERVO`) 发布指令；`Zp_Servo_Init()` 上电校准阶段用同步发，运行期 `Zp_Servo_Task()` 改用非阻塞 `HAL_UART_Transmit_IT`（静态缓冲 `s_tx_buf`），避免 1.3 ms 串口阻塞拖慢 `Robot_Task`。

## 3. 上板自检
1. 上电复位：观察舵机自动回 `0°`（`500`），`g_zp_lab.tx_count == 1, last_err == 0`。
2. 跑一轮 `big_grasp → big_place`（或 `small_grasp → small_place`）：确认抓起到顶后快速转 `180°`（`tx_count + 1`），放下抬离后快速回 `0°`（`tx_count + 1`），机械臂全程 `flt = 0`。
