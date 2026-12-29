/* ============================================================================
 * robot_def.h — 这台机器人的配置(子系统开关 + 任务周期/优先级/栈)
 *
 * 仿 basic_framework 的 application/robot_def.h:
 *   换机器人、换任务频率、去掉没装的子系统,都只改这一个文件。
 *
 * ⚠️ 加任务前先看这里:栈单位是**字节**,优先级 osPriorityXxx(数值越大越高)。
 *    优先级别都设成一样的最高:1kHz 的电机任务要能抢占,否则频率会抖。
 * ========================================================================== */

#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "cmsis_os2.h"

/* ---------------- 这台机器人装了哪些子系统 ----------------
   没装的注释掉:省 RAM(每个任务一份栈)也省 CPU */
#define ROBOT_HAVE_MOTOR        1

/* 1 = 把 USART10 的两个脚(PE2/PE3)改成 GPIO 输入,读两路光电找零;
   0 = PE2/PE3 保持 USART10,原串口功能不变。
   ★★ 现在改成 0:USART10(PE2/PE3, 19200 8N1)给**激光测距模块**用,
      代价是放弃光电找零(两者物理上是同一对引脚,不能同时用)。 */
#define CHASSIS_PHOTO_ENABLE    0
// #define ROBOT_HAVE_INS       1       // 姿态解算(以后加)
// #define ROBOT_HAVE_REFEREE   1       // 裁判系统(以后加)

/* ---------------- 任务参数 ----------------
   周期:osDelayUntil 用它换算成 tick(RTOS tick = 1ms)
   栈  :字节。对象都在全局,栈上只有局部变量,2KB 一般够;有浮点大数组再加 */

//电机控制任务:1kHz —— 写目标、算闭环、按各自频率发帧
#define MOTOR_TASK_PERIOD_MS    1u
#define MOTOR_TASK_PRIORITY     osPriorityHigh
#define MOTOR_TASK_STACK        2048u

//机器人高层任务:500Hz —— 读遥控/视觉,给各子系统发参考值(整机共存含 Gantry/Arm 500Hz 调度)
#define ROBOT_TASK_PERIOD_MS    2u
#define ROBOT_TASK_PRIORITY     osPriorityNormal
#define ROBOT_TASK_STACK        2048u

//错误处理/记录任务:100Hz —— 最低优先级,评估错误级别(蜂鸣器+RGB)并按 50Hz 记关键数据
//  优先级刻意最低:它被别的任务挤掉也不影响控制;里面只往日志内存环形里塞,不阻塞
#define ERROR_TASK_PERIOD_MS    10u
#define ERROR_TASK_PRIORITY     osPriorityLow
#define ERROR_TASK_STACK        4096u       //snprintf/vsnprintf 很吃栈(3072 实测偏紧)⇒ 给到 4KB

//指令任务:100Hz —— 遥控器/键鼠 + 裁判系统 + 上位机 → 统一控制指令(给 chassis/gimbal/highRise)
#define CMD_TASK_PERIOD_MS      10u
#define CMD_TASK_PRIORITY       osPriorityNormal
#define CMD_TASK_STACK          3072u

//姿态解算任务:1kHz —— BMI088 + 四元数 EKF,产出 IMU 话题(底盘/云台)
//  ⚠️ 1kHz 跑 EKF 偏重:若 imu_task_overrun 一直涨,就把周期改成 2(500Hz)
#define IMU_TASK_PERIOD_MS      1u
#define IMU_TASK_PRIORITY       osPriorityHigh
#define IMU_TASK_STACK          2048u

//底盘任务:500Hz —— 收 CMD + IMU_CHASSIS → 麦轮解算 → 写电机目标 → 正解里程计 → 发 CHASSIS
#define CHASSIS_TASK_PERIOD_MS  2u
#define CHASSIS_TASK_PRIORITY   osPriorityNormal
#define CHASSIS_TASK_STACK      2048u

/* ---------------- 电机分配(注册表下标 → 用途;★ 按实车接线改) ----------------
   ⚠️ 同一路电机只能归一个任务。现在是 **4 台 3508 麦轮**,全部挂在 FDCAN1:
      注册表下标按**轮位**排(不是按 CAN ID 大小),见 motor_task.cpp 的 s_dj_ids:
        0 = 右前(0x202)  1 = 左前(0x201)  2 = 左后(0x204)  3 = 右后(0x203)
      云台默认**未分配**(0xFF);接上云台电机后,把它改成实际下标即可 ✓ */
#define CHASSIS_MOTOR_0         0u      /* 右前轮(CAN 0x202) */
#define CHASSIS_MOTOR_1         1u      /* 左前轮(CAN 0x201) */
#define CHASSIS_MOTOR_2         2u      /* 左后轮(CAN 0x204) */
#define CHASSIS_MOTOR_3         3u      /* 右后轮(CAN 0x203) */
#define GIMBAL_MOTOR_YAW        0xFFu   /* 云台 yaw:0xFF = 未分配 */
#define GIMBAL_MOTOR_PITCH      0xFFu   /* 云台 pitch:0xFF = 未分配 */

//云台任务:500Hz —— 收 CMD + IMU_GIMBAL + CHASSIS → yaw/pitch 关节角 MIT 控制 + 小陀螺前馈
#define GIMBAL_TASK_PERIOD_MS   2u
#define GIMBAL_TASK_PRIORITY    osPriorityNormal
#define GIMBAL_TASK_STACK       2048u

/* ---------------- 末端机构(highRise;★ 这是 RC(ROBOCON) 与 RM 的"app 层差异点" ----------------
   本系统两个比赛共用:RM 用发射(默认),RC 只改这一个宏 + 对应分支(升降)即可 ✓ */
#define HIGHRISE_MECH_SHOOT     0u      /* 发射:2 个摩擦轮 + 1 个拨弹 */
#define HIGHRISE_MECH_LIFT      1u      /* 升降/抬升(接口已预留) */
#define HIGHRISE_MECH           HIGHRISE_MECH_SHOOT

#define HIGHRISE_MOTOR_FRICTION_L   0xFFu   /* 摩擦轮左:0xFF = 未分配 */
#define HIGHRISE_MOTOR_FRICTION_R   0xFFu   /* 摩擦轮右 */
#define HIGHRISE_MOTOR_TRIGGER      0xFFu   /* 拨弹盘 */
#define HIGHRISE_MOTOR_LIFT         0xFFu   /* 升降电机(预留) */

//末端机构任务:500Hz —— 收 CMD(+CHASSIS/GIMBAL 联锁)→ 摩擦轮/拨弹(或升降)→ 发 HIGHRISE
#define HIGHRISE_TASK_PERIOD_MS 2u
#define HIGHRISE_TASK_PRIORITY  osPriorityNormal
#define HIGHRISE_TASK_STACK     2048u


/* ---------------- 调试台开关(★ 上板前确认) ----------------
   裸板/调试时只靠 ST-LINK 供电:WS2812 与蜂鸣器可能挂在 5V 上 ⇒ 5V 不开就没声音没灯 ✗
   想让它上电就打开 5V ⇒ 把下面改成 1(正式上电仍然默认关 ✓) */
#define POWER_5V_ON_AT_BOOT     1

//调试遥测任务:100Hz —— USART3(或 UART7)向上位机发电机数据/姿态/故障现场
//  ★ 优先级可给最低:它是诊断用途,被别的任务挤掉没关系(丢帧只会计到 Debug_Get_Tx_Skip)
#define DEBUG_TASK_PERIOD_MS    10u
#define DEBUG_TASK_PRIORITY     osPriorityLow
#define DEBUG_TASK_STACK        4096u   //snprintf/newlib 很吃栈,给足(踩过)✗


/* ---------------- RS485 电机(宇树 YS 系列)----------------
   USART3(PD8/PD9, DE=PB14 硬件驱动, 4Mbps)/ USART2(DE=PD4) 都可用于 485 电机 ✓
   配置表在 User/Device/motor/dev_motor_485.cpp 里(串口/ID/型号/模式/频率)✓
   MOTOR_485_AUTO_ENABLE = 1 时上电就使能(台架调试用;上实车请保持 0)✗ */
#define MOTOR_485_ENABLE        0       /* 实车只有大疆舵向, 无 485 电机 ✓ */
#define MOTOR_485_AUTO_ENABLE   0

/* ---- PROBE (temporary bench bring-up): check if the 3 arm motors are there.
   1 = only the probe task runs (no chassis / stair / arm control).           */
#define ROBOT_PROBE_ONLY        0
#define PROBE_TASK_PERIOD_MS    2u
#define PROBE_TASK_PRIORITY     osPriorityHigh
#define PROBE_TASK_STACK        2048u

/* ---- 上装综合单测模式(0 = 整机全共存: 遥控底盘 + 上楼梯 + 龙门架 + 夹爪PE9 + 机械臂) ---- */
#define ROBOT_UPPER_BODY_ONLY   0       /* 0 = 整机共存模式; 1 = 仅上装单测 */
#define ROBOT_HAVE_GANTRY       1       /* 整机模式下启用龙门架三轴(FDCAN3) + 夹爪(PE9) */
#define ROBOT_HAVE_ARM          1       /* 整机模式下启用机械臂(USART2 RS485 J1/J2) */

/* ---- ARM (2x Unitree 6014 on RS485 + RS-05 on CAN2) ----
   1 = only the arm task runs (no chassis / gimbal / highRise / DJI motors). */
#define ROBOT_ARM_ONLY          0
#define ARM_TASK_PERIOD_MS      2u      /* 500 Hz: one 6014 frame per tick, alternating */
#define ARM_TASK_PRIORITY       osPriorityHigh
#define ARM_TASK_STACK          3072u

/* ---- GANTRY (3x LingZu RS-05 on FDCAN3: M1=Z, M2=Flip, M3=X-base) ----
   1 = only the gantry task runs. */
#define ROBOT_GANTRY_ONLY       0
#define GANTRY_TASK_PERIOD_MS   2u      /* 500 Hz */
#define GANTRY_TASK_PRIORITY    osPriorityHigh
#define GANTRY_TASK_STACK       2048u

#endif // ROBOT_DEF_H