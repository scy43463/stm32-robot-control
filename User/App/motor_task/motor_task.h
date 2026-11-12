/* ============================================================================
 * motor_task.h — 电机子系统入口(给 C 文件/机器人层用的纯声明头)
 *
 * 【分工】(与 basic_framework 的分层一致)
 *   · 本模块:**初始化电机 + 注册接收回调** + 提供"跑一拍"的 motor_task()
 *   · 机器人层(User/App/robot/):决定**谁在什么频率下调用 motor_task()**
 *   · main.c:只调 Robot_Init()
 *
 * 【为什么单独有这个头】
 *   电机的类(Class_Motor_DM/DJ/YS/LZ)都是 **C++**,而 main.c / freertos.c 是 **C** ——
 *   C 编译器解析不了 `class`/`motor_mit`。所以电机对象、任务体、接收回调都放在
 *   motor_task.cpp(C++),对 C 侧只暴露下面这些 `extern "C"` 函数。
 *   ⚠️ C 文件只能包这个头,**绝不能** include motor_XX/xxx.h。
 * ========================================================================== */

#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#include <stdbool.h>
#include <stdint.h>


#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 电机初始化:每个电机 Init + 注册 CAN/485 接收回调
 * @note 只初始化,**不建任务**(任务由机器人层 User/App/robot/robot_task.cpp 的
 *       OSTaskInit() 统一创建);调用前要先 Timestamp_Init(&htim5)(电机频率排程用 TIM5 的微秒时间戳)。
 */
void motor_task_init(void);

/**
 * @brief 电机控制,**跑一拍**(不含循环)
 *
 * 由机器人层的 MOTOR 任务按 robot_def.h 的 MOTOR_TASK_PERIOD_MS 周期调用。
 * 内部:写目标 → 需要主机闭环的电机算 PID → 各电机按自己的频率(Is_Send_Due)发帧。
 */
void motor_task(void);

/* ============================================================================
 * 逐台状态查询 —— 给 error_task 量化报错用(到底是哪个电机没初始化成功/离线/报错)
 *   下标 i 从 0 起,对应电机 id = i+1
 * ========================================================================== */

/**
 * @brief 电机总数
 * @return 台数
 */
uint8_t motor_task_get_count(void);

/**
 * @brief 第 i 台"初始化成功"了吗
 * @param __index 下标(0 起)
 * @return true = 成功
 * @note 判据:收到过至少一帧反馈(dj_rx_us != 0)。
 *       大疆的 Motor_Status 只是命令镜像(enable/lose 改它),不能用它判断反馈。
 */
bool motor_task_is_init_ok(uint8_t __index);

/**
 * @brief 第 i 台现在在线吗(最近 MOTOR_ONLINE_TIMEOUT_US 内收到过反馈)
 * @param __index 下标(0 起)
 * @return true = 在线
 */
bool motor_task_is_online(uint8_t __index);

/**
 * @brief 第 i 台的电机错误码(反馈帧里的 MError;0 = 无错)
 * @param __index 下标(0 起)
 * @return 错误码
 */
uint8_t motor_task_get_m_error(uint8_t __index);

/**
 * @brief 第 i 台的名字(调试/日志用,如 "CAN1-DJ-3508")
 * @param __index 下标(0 起)
 * @return 名字;越界返回 "N/A"
 */
const char *motor_task_get_name(uint8_t __index);

/* ============================================================================
 * 给上层写目标 / 读反馈(★ 单位:电机接口一律**关节侧** rad / rad·s⁻¹ / N·m;
 *   底盘算法用的是 rpm ⇒ 换算只在 motor_task_set/get_wheel_rpm 里做一次 ✓)
 * ========================================================================== */

/**
 * @brief 写一路电机的 MIT 目标(单位:关节侧 rad, rad/s, N·m)
 * @note 单台大疆没有 MIT 帧:__t/__kp/__kd 会被忽略;速度模式用 __w,位置模式用 __pos。
 *       当前模式由 set_wheel_rpm/set_steer_rad 决定。
 */
bool motor_task_set_mit(uint8_t __index, float __pos, float __w, float __t, float __kp, float __kd);

/**
 * @brief 以"轮速"驱动一路电机:rpm → 关节侧 rad/s,并置 speed 模式(大疆由主机算速度环)
 * @param __index 电机下标(0 起)
 * @param __rpm   目标轮速(rpm,正负 = 转向)
 * @param __kd    保留参数(大疆不用;兼容底盘接口)
 * @return true = 成功
 */
bool motor_task_set_wheel_rpm(uint8_t __index, float __rpm, float __kd);

/**
 * @brief 读一路电机的实测转速(**换算成 rpm** 返回,和底盘算法单位一致)
 */
float motor_task_get_wheel_rpm(uint8_t __index);

/**
 * @brief 读一路电机的实测力矩(N·m,关节侧)
 */
float motor_task_get_now_torque(uint8_t __index);

/**
 * @brief 读一路电机的实测位置(rad,关节侧)
 */
float motor_task_get_now_pos(uint8_t __index);

/**
 * @brief 读电机实测转速(关节侧,rad/s)
 * @param __index 注册表下标(0 起),>= motor_task_get_count() 时返回 0
 */
float motor_task_get_now_w(uint8_t __index);

/** @brief 读速度环 PID 输出力矩(关节侧,N·m) */
float motor_task_get_pid_out(uint8_t __index);

/**
 * @brief 舵向角度目标(切到位置模式)
 * @param __rad 关节侧角度 [rad](已除总减速比)
 */
bool motor_task_set_steer_rad(float __rad);

/** @brief 读关节侧实测角度 [rad] */
float motor_task_get_steer_rad(void);

/**
 * @brief 设目标转速 [rpm]
 * @note 只改目标,不切模式;要确保处于速度模式请用 motor_task_set_wheel_rpm()
 */
void  motor_task_set_target_rpm(float __rpm);

/** @brief 读当前目标转速 [rpm] */
float motor_task_get_target_rpm(void);

/** @brief 读速度环实际目标 [rpm](位置模式下是角度环输出,不是 g_dj_target_rpm) */
float motor_task_get_pid_target_rpm(void);

/** @brief 读关节侧位置目标 [rad](位置模式) */
float motor_task_get_target_rad(void);

/* ============================================================================
 * 串口调试接口(上位机“电机调试”窗口,0x5C 帧)
 *   当前只调速度环(MOTOR_POS_LOOP_ENABLE=0);
 *   调试命令一旦生效会锁住底盘对 0 号电机的写入,直到复位。
 * ========================================================================== */

/** @brief 调试:速度目标 [rpm](切 speed 模式 + 使能) */
void motor_task_debug_set_speed_rpm(int16_t __rpm);

/** @brief 调试:位置目标 [0.001°](当前位置环关闭,忽略) */
void motor_task_debug_set_pos_mdeg(int32_t __mdeg);

/** @brief 调试:写 PID(速度环 Kp/Ki/Kd + 位置环 Kp/Ki/Kd;位置环当前不参与控制) */
void motor_task_debug_set_pid(float __skp, float __ski, float __skd,
                              float __pkp, float __pki, float __pkd);

/** @brief 调试:读当前 PID(6 个 float:速度 Kp/Ki/Kd,位置 Kp/Ki/Kd) */
void motor_task_debug_get_pid(float *__pid6);

/** @brief 调试:停止输出(目标 0 + lose,继续发 0 电流) */
void motor_task_debug_stop(void);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_TASK_H
