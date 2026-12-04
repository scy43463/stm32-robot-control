# probe_task — 机械臂电机存在性探测（临时台架工具）

> 一句话：只发“锁定/零力矩”帧和参数读帧，不使能、不出力，用来判断
> `2×宇树 6014（485，ID 1/2） + 1×灵足 05（CAN2，ID 5）` 是否真的挂在板子上。

## 1. 开关

`User/App/robot/robot_def.h`：

```c
#define ROBOT_PROBE_ONLY   1   /* 1 = 只跑探测任务；0 = 正常整车固件 */
```

置 1 后：

* `Robot_Init()` 只做 `Msg_Init / Timestamp_Init / can_filter_init / Power_5V_Enable / Probe_Init`，其余子系统全部跳过；
* `OSTaskInit()` 只创建 `probe` 任务（2 ms 周期），底盘/云台/末端/调试任务都不建。

## 2. 探测方法

| 目标 | 端口 | 发什么 | 怎么判“在” |
|---|---|---|---|
| 宇树 6014 ID 1 | USART3（PD8/PD9，DE=PB14，4 Mbps） | 20 B 命令帧，STATUS=0 锁定、力矩/刚度全 0，ID 1/2 交替 | 收到 26 B 回帧（`FC EE` + CRC32 通过） |
| 宇树 6014 ID 2 | USART2（PD5/PD6，DE=PD4，4 Mbps） | 同上 | 同上 |
| 灵足 05 ID 5 | FDCAN2，1 Mbps，扩展帧 | `read_param(0x7005)`（类型 0x11，只读） | 收到 0x11 参数应答或 0x02 反馈帧；另外看 CAN 的 ECR/PSR：

* `ECR.TEC` 一直涨到 ~248、`PSR.EP=1`（error-passive）⇒ 总线上**没有第二个节点 ACK**（电机没上电/没接）；
* 只要有一个上电的 CAN 节点，它就会 ACK，TEC 不会涨。

## 3. 输出（UART7，921600）

```text
[PROBE] u3 ok=0 bad=0 tx=3250/0/0 v=0 t=0 u2 ok=0 bad=0 tx=3250/0/0 v=0 t=0 | lz pa=0 fb=0 o=0 tx=1300 ecr=0x000000F8 psr=0x000007E7
[PROBE] RESULT u3=NO u2=NO lz5=NO
```

* `ok` 有效回帧数、`bad` 校验/帧长错、`tx=HAL_OK/HAL_BUSY/其它`
* `v`/`t` 回帧里的电压（V）和壳体温度（℃）
* `lz pa/fb/o` 0x11 参数应答 / 0x02·0x18 反馈 / 其它类型帧；`ecr/psr` 是 FDCAN2 的 ECR/PSR 原始值

## 4. 上板自检

1. 不接电机：`tx` 在涨，`ok=0`、`ecr` 的 TEC 涨到 ~248 —— 说明“发得出去、没人应答”。
2. 接一台 6014 并上电：对应端口的 `ok` 开始涨，`v≈24~60`、`t` 合理。
3. 接灵足 05 并上电：`lz pa>0`（或 `fb>0`），ECR 的 TEC 不再涨（被 ACK）。

## 5. 注意

* 6014 用 **STATUS=0 锁定帧**探测，不会让电机出力；灵足只发**参数读**，不使能。
* 485 是半双工一问一答：本模块每 20 ms 才发一帧到同一端口，不会撞总线。
* 探测完把 `ROBOT_PROBE_ONLY` 改回 0，重新编译烧录即恢复整车固件。
