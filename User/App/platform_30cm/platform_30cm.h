/* ============================================================================
 * platform_30cm.h — 上/下 30cm 高台独立解耦状态机(供上位机单独调用)
 *
 * 【定位】App 层; 订阅 msg_center 话题 MSG_TOPIC_PLATFORM_30CM,
 *   将「上 30cm 高台 (L1->L2)」与「下 30cm 高台 (L2->L1)」解耦为两个独立可单独调用的动作,
 *   内置 PA0 继电器配合、四腿平滑规划、防撞沿分段调速及夹爪自动收起。
 *
 * 说明 / 时序 / 上板自检 见同目录 platform_30cm.md
 * ========================================================================== */

#ifndef PLATFORM_30CM_H
#define PLATFORM_30CM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- MuJoCo 实测调优参数(L1=0.625m <-> L2=0.925m, 30.0cm 垂直高差) ---- */
#define PLAT30_LIFT_RAD             7.0200f  /* 抬升目标 [rad](≈ 31.7 cm, 越过 30cm 高台留 +1.7cm 余量) */
#define PLAT30_LEG_VMAX             16.0f    /* 上/下高台腿部主段限速 [rad/s] */
#define PLAT30_LEG_AMAX             75.0f    /* 上/下高台腿部主段限加速度 [rad/s^2] */
#define PLAT30_SOFT_ZONE_RAD        0.75f    /* 末端柔着陆缓冲区 [rad](≈ 3.4 cm, 消除到位硬砸与抖动) */
#define PLAT30_SOFT_VMAX            4.2f     /* 缓冲段限速 [rad/s] */
#define PLAT30_SOFT_AMAX            24.0f    /* 缓冲段限加速度 [rad/s^2] */

/* 上 30cm 高台(UP)时序与速度 */
#define PLAT30_UP_U1_MS             950u     /* U1: 四腿柔着陆升至 31.7cm (750ms 伸出 PA0, 850ms 起步前推) */
#define PLAT30_UP_PA0_DELAY_MS      750u     /* U1 内抬过 30cm 后再伸出 PA0 [ms] */
#define PLAT30_UP_U2_MS             1500u    /* U2: PA0 托住车头压台, 收前腿 FL/FR 上高台并推过重心 */
#define PLAT30_UP_U3_MS             950u     /* U3: 收 PA0 + 前腿微撑 0.30rad 过沿 + 收后腿 RL/RR 上高台 */
#define PLAT30_UP_U4_ROLL_MS        400u     /* U4: 四腿归 0 并在高台停稳 */
#define PLAT30_UP_U3_FL_CLR_RAD     0.30f    /* U3 前腿微抬 1.3cm, 让后轮与底盘轻松越过 30cm 平台沿 */
#define PLAT30_UP_VX_ADV            0.55f    /* 前推速度 [m/s] */
#define PLAT30_UP_VX_U3_FAST        0.72f    /* U3 后腿过沿拉上高台速度 [m/s] */
#define PLAT30_UP_VX_U4             0.20f    /* U4 滚入稳停速度 [m/s] */

/* 下 30cm 高台(DOWN, 倒车 + PA0 前伸继电器托车头防摔)时序与速度 */
#define PLAT30_DN_D1_EXT_MS         550u     /* D1: 倒车至后轮离沿后伸后腿 RL/RR + 弹出 PA0 搭台 [ms] */
#define PLAT30_DN_D1_BRAKE_MS       670u     /* D1: 停轮等待后腿稳踩 L1 防擦墙 [ms] */
#define PLAT30_DN_D1_MS             1400u    /* D1 总时长 [ms] */
#define PLAT30_DN_D2_EXT_MS         1000u    /* D2: PA0 托头倒车至前轮离沿, 停轮伸前腿 FL/FR 触地 [ms] */
#define PLAT30_DN_D2_PA0_OFF_MS     1800u    /* D2: 四轮全稳踩 L1 后收回 PA0 [ms] */
#define PLAT30_DN_D2_MS             1900u    /* D2 总时长 [ms] */
#define PLAT30_DN_D3_CLEAR_MS       400u     /* D3: 倒离高台沿防落腿擦沿 [ms] */
#define PLAT30_DN_D3_TIMEOUT_MS     2000u    /* D3: 四腿同步柔着陆降回 0 rad 超时兜底 [ms] */
#define PLAT30_DN_VX_REV            (-0.45f) /* 倒车下高台稳速 [m/s] */
#define PLAT30_DN_VX_CLEAR          (-0.35f) /* D3 离沿速度 [m/s] */

typedef enum
{
    PLAT30_STATE_IDLE   = 0u,   /* 空闲(不占用四腿/继电器/ch1) */
    PLAT30_STATE_UP_U1  = 1u,   /* 上台 1/4: 四腿柔着陆升至 31.7cm + 伸 PA0 */
    PLAT30_STATE_UP_U2  = 2u,   /* 上台 2/4: PA0 压台 + 前推 + 收前腿上台 */
    PLAT30_STATE_UP_U3  = 3u,   /* 上台 3/4: 收 PA0 + 前腿微撑 + 收后腿上台 */
    PLAT30_STATE_UP_U4  = 4u,   /* 上台 4/4: 四腿归 0 稳停在 L2 */
    PLAT30_STATE_DN_D1  = 5u,   /* 下台 1/3: 倒车 + 后轮离沿后伸后腿触地 + 弹出 PA0 搭台 */
    PLAT30_STATE_DN_D2  = 6u,   /* 下台 2/3: PA0 托头防摔倒车 + 停轮伸前腿触地 + 收 PA0 */
    PLAT30_STATE_DN_D3  = 7u,   /* 下台 3/3: 倒离高台沿 + 四腿同步柔着陆降回 0 rad */
    PLAT30_STATE_STOP   = 8u,   /* 急停锁当前角 */
} Enum_Platform_30cm_State;

typedef struct
{
    uint8_t  State;             /* Enum_Platform_30cm_State */
    bool     Relay_PA0;
    bool     Relay_PA2;
    uint32_t State_Ms;
    uint32_t Total_Ms;
    uint32_t Cmd_Count;
    uint32_t Rejected_Count;    /* 与爬楼梯/原地抬升互锁拒绝次数 */
} Platform_30cm_Data_t;

/* SWD 在线单测槽: 写 action(1=UP, 2=DOWN, 3=STOP) 后递增 seq */
typedef struct
{
    uint32_t seq;
    uint32_t action;
    uint32_t ack_seq;
} Platform_30cm_Lab_t;

extern volatile Platform_30cm_Lab_t g_platform_30cm_lab;

void Platform_30cm_Init(void);
void Platform_30cm_Task(void);

bool Platform_30cm_Up(void);
bool Platform_30cm_Down(void);
void Platform_30cm_Stop(void);

bool Platform_30cm_Is_Active(void);
const Platform_30cm_Data_t *Platform_30cm_Get(void);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_30CM_H */
