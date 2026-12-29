//
// stair_ch1.cpp — 上楼梯"底盘前后通道(ch1)"接管
//
// 三个模式:
//   PASS : 不接管(第一部分 / 平时)      —— 一个字节都不改
//   AUTO : 接管,前进 STAIR_FORWARD_SPEED —— 第二部分
//   HOLD : 接管,前后 0                    —— 状态14 / 结束 / 中止后
//
// 不碰:状态机 / 继电器 / 拨杆
//

#include "stair/stair_ch1.h"
#include "bsp_timestamp.h"

/* ============================================================================
 * 一、内部状态
 * ========================================================================== */

static Enum_Stair_Ch1_Mode s_mode = STAIR_CH1_PASS;
static float               s_auto_speed = STAIR_FORWARD_SPEED;
static float               s_vx_smooth  = 0.0f;
static uint32_t            s_last_ms    = 0u;

/* ============================================================================
 * 二、对外接口
 * ========================================================================== */

void Stair_Ch1_Init(void)
{
    s_mode       = STAIR_CH1_PASS;
    s_auto_speed = STAIR_FORWARD_SPEED;
    s_vx_smooth  = 0.0f;
    s_last_ms    = (uint32_t)Timestamp_Get_Ms();
}

void Stair_Ch1_Set_Mode(Enum_Stair_Ch1_Mode __mode)
{
    if ((__mode != STAIR_CH1_PASS) &&
        (__mode != STAIR_CH1_AUTO) &&
        (__mode != STAIR_CH1_HOLD))
    {
        return;
    }
    if (__mode != STAIR_CH1_AUTO)
    {
        s_vx_smooth = 0.0f;
    }
    s_mode = __mode;
}

void Stair_Ch1_Set_Auto_Speed(float __vx_mps)
{
    s_auto_speed = __vx_mps;
}

float Stair_Ch1_Get_Auto_Speed(void)
{
    return s_auto_speed;
}

Enum_Stair_Ch1_Mode Stair_Ch1_Get_Mode(void)
{
    return s_mode;
}

void Stair_Ch1_Release(void)
{
    s_mode = STAIR_CH1_PASS;
}

bool Stair_Ch1_Is_Taking_Over(void)
{
    return (s_mode != STAIR_CH1_PASS);
}

void Stair_Ch1_Apply(float *__vx, float *__vy, float *__w)
{
    Enum_Stair_Ch1_Mode mode = s_mode;

    if ((__vx == nullptr) || (__vy == nullptr) || (__w == nullptr))
    {
        return;
    }

#if STAIR_CH1_BENCH_FORCE_AUTO
    mode = STAIR_CH1_AUTO;      /* 台架标定:强制自动前进 */
#endif

    switch (mode)
    {
    case STAIR_CH1_PASS:
        /* 第一部分/平时:**不接管**,真实遥控值原样通过(什么都不改) */
        s_vx_smooth = 0.0f;
        s_last_ms   = (uint32_t)Timestamp_Get_Ms();
        return;

    case STAIR_CH1_AUTO:
    {
        /* 第二部分:ch1 = 分段自动前进(带加减速斜坡防翘头);其它轴(Vy/W)置 0 */
        const uint32_t now   = (uint32_t)Timestamp_Get_Ms();
        uint32_t       dt_ms = (uint32_t)(now - s_last_ms);
        float          dt_s;
        float          tgt   = s_auto_speed;

        if (dt_ms > 50u) { dt_ms = 50u; }
        s_last_ms = now;
        dt_s = (float)dt_ms * 0.001f;

        if (tgt <= 0.01f && tgt >= -0.01f)
        {
            s_vx_smooth = 0.0f;
        }
        else if (tgt > s_vx_smooth)
        {
            s_vx_smooth += STAIR_CH1_ACCEL_MPS2 * dt_s;
            if (s_vx_smooth > tgt) { s_vx_smooth = tgt; }
        }
        else
        {
            s_vx_smooth -= STAIR_CH1_DECEL_MPS2 * dt_s;
            if (s_vx_smooth < tgt) { s_vx_smooth = tgt; }
        }

        *__vx = s_vx_smooth;
        *__vy = 0.0f;
        *__w  = 0.0f;
        return;
    }

    case STAIR_CH1_HOLD:
    default:
        /* 状态14 / 结束 / 中止后:ch1 = 中位(0),其它轴 0;保持接管直到上层解除 */
        s_vx_smooth = 0.0f;
        s_last_ms   = (uint32_t)Timestamp_Get_Ms();
        *__vx = 0.0f;
        *__vy = 0.0f;
        *__w  = 0.0f;
        return;
    }
}
