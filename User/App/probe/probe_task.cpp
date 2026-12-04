/* ============================================================================
 * probe_task.cpp - 3-axis arm bring-up / gravity identification (bench only)
 *
 *   J1 = Unitree IM6014, ID 1, RS485 (USART2, 4 Mbps)
 *   J2 = Unitree IM6014, ID 2, RS485 (same bus, polled one at a time)
 *   J3 = LingZu RS-05,   ID 5, CAN2 (kept disabled for now)
 *
 * Step 1 (this build):  read q/tau at the initial pose, then +-0.05 rad nudges
 * on J1 and J2 to learn direction / limits / gravity torque. Every move is
 * bounded (torque and following error); on violation both joints are disabled.
 *
 * Units: joint side rad / N.m (same convention as motor_YS / motor_LZ).
 * ========================================================================== */

#include "probe_task.h"

#include "robot_def.h"

#include "bsp_uart.h"
#include "bsp_fdcan.h"
#include "bsp_power.h"
#include "motor_LZ.h"
#include "crc32.h"

#include <string.h>
#include <math.h>

/* ---------------------------------------------------------------- constants */
#define YS_RATIO          (38.0f / 3.0f)
#define YS_TOR_SCALE      2560.0f
#define YS_SPD_SCALE      64.0f
#define YS_POS_SCALE      32768.0f
#define YS_PI             3.14159265358979323846f

#define YS_RECV_LEN       26u
#define YS_SEND_LEN       20u

#define CTRL_TICK_MS      5u        /* one frame per tick, J1/J2 alternating */

/* safety limits */
#define ARM_KP            80.0f
#define ARM_KD            2.0f
#define ARM_STEP_RAD      0.05f
#define ARM_MAX_TAU       12.0f     /* N.m  */
#define ARM_MAX_ERR       0.35f     /* rad  */
#define REST_Q1           0.50f     /* vertical rest angle (mech. limit side) */
#define Q1_MAX            1.20f     /* forward sweep limit (model range) */

/* ------------------------------------------------------------------- state */
static volatile float    s_tg1, s_tg2;   /* last commanded targets */
static volatile float    s_q1, s_q2;
static volatile float    s_t1, s_t2;
static volatile uint32_t s_rx1, s_rx2;
static volatile uint8_t  s_st1, s_st2;      /* feedback STATUS: 0 lock / 1 FOC */
static volatile uint8_t  s_md1, s_md2;      /* raw feedback mode byte */
static volatile uint32_t s_err1, s_err2;    /* MError32 */
static volatile uint8_t  s_wt1, s_wt2;      /* winding temp  */
static volatile uint8_t  s_v1, s_v2;        /* voltage x2    */

static float    s_q1_0, s_q2_0;
static float    s_tgt1, s_tgt2;
static uint8_t  s_state;
static uint32_t s_state_ms;
static uint8_t  s_foc;
static uint8_t  s_step;
static uint8_t  s_frozen;

static Class_Motor_LZ s_lz;

/* --------------------------------------------------------------- 6014 I/O */
static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int16_t rd_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int32_t rd_i32(const uint8_t *p)
{
    return (int32_t)rd_u32(p);
}

static int16_t sat_i16(int32_t v)
{
    if (v > 32767)  { return (int16_t)32767; }
    if (v < -32768) { return (int16_t)(-32768); }
    return (int16_t)v;
}

static void Ys_Rx(uint8_t *buf, uint16_t size)
{
    uint8_t id;
    float   t, pos;

    if (size < YS_RECV_LEN) { return; }
    if (buf[0] != 0xFCu || buf[1] != 0xEEu) { return; }
    if (crc32_mpeg2(&buf[2], 20u) != rd_u32(&buf[22])) { return; }

    id  = (uint8_t)(buf[2] & 0x0Fu);
    t   = (float)rd_i16(&buf[6]) / YS_TOR_SCALE * YS_RATIO;
    pos = (2.0f * YS_PI) * (float)rd_i32(&buf[10]) / YS_POS_SCALE / YS_RATIO;

    if (id == 1u)
    {
        s_q1 = pos; s_t1 = t; s_rx1++;
        s_md1 = buf[2];
        s_st1 = (uint8_t)((buf[2] >> 4) & 0x07u);
        s_err1 = rd_u32(&buf[14]);
        s_wt1 = buf[4];
        s_v1  = buf[5];
    }
    else if (id == 2u)
    {
        s_q2 = pos; s_t2 = t; s_rx2++;
        s_md2 = buf[2];
        s_st2 = (uint8_t)((buf[2] >> 4) & 0x07u);
        s_err2 = rd_u32(&buf[14]);
        s_wt2 = buf[4];
        s_v2  = buf[5];
    }
}

static void Ys2_Rx(UART_HandleTypeDef *__h, uint8_t *__b, uint16_t __n)
{
    (void)__h;
    Ys_Rx(__b, __n);
}

static void Ys_Send(uint8_t id, float pos, float kp, float kd, float tff, uint8_t foc)
{
    uint8_t  b[YS_SEND_LEN];
    uint32_t crc;
    const int16_t tor  = sat_i16((int32_t)((tff / YS_RATIO) * YS_TOR_SCALE));
    const int32_t p    = (int32_t)(pos * YS_RATIO * YS_POS_SCALE / (2.0f * YS_PI));
    const int16_t kp_i = sat_i16((int32_t)((kp / (YS_RATIO * YS_RATIO)) * 12800.0f));
    const int16_t kd_i = sat_i16((int32_t)((kd / (YS_RATIO * YS_RATIO)) * 51200.0f));

    memset(b, 0, sizeof(b));
    b[0] = 0xFEu;
    b[1] = 0xEEu;
    b[2] = (uint8_t)((id & 0x0Fu) | (foc ? 0x10u : 0x00u)); /* timeout OFF: 0x80 blocks FOC */

    b[4] = (uint8_t)(tor & 0xFF);          b[5] = (uint8_t)((tor >> 8) & 0xFF);
    b[6] = 0u;                             b[7] = 0u;   /* speed target = 0 */
    b[8]  = (uint8_t)(p & 0xFF);
    b[9]  = (uint8_t)((p >> 8) & 0xFF);
    b[10] = (uint8_t)((p >> 16) & 0xFF);
    b[11] = (uint8_t)((p >> 24) & 0xFF);
    b[12] = (uint8_t)(kp_i & 0xFF);        b[13] = (uint8_t)((kp_i >> 8) & 0xFF);
    b[14] = (uint8_t)(kd_i & 0xFF);        b[15] = (uint8_t)((kd_i >> 8) & 0xFF);

    crc = crc32_mpeg2(b, 16u);
    b[16] = (uint8_t)(crc & 0xFF);
    b[17] = (uint8_t)((crc >> 8) & 0xFF);
    b[18] = (uint8_t)((crc >> 16) & 0xFF);
    b[19] = (uint8_t)((crc >> 24) & 0xFF);

    (void)UART_Transmit_Data(&huart2, b, YS_SEND_LEN);
}

/* ------------------------------------------------------------------ report */
static char *Put_Str(char *p, const char *s)
{
    while (*s != '\0') { *p++ = *s++; }
    return p;
}

static char *Put_U32(char *p, uint32_t v)
{
    char    t[10];
    uint8_t n = 0u;

    if (v == 0u) { *p++ = '0'; return p; }
    while (v != 0u) { t[n++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (n > 0u)  { *p++ = t[--n]; }
    return p;
}

static char *Put_F3(char *p, float v)
{
    int32_t x = (int32_t)(v * 1000.0f);

    if (x < 0) { *p++ = '-'; x = -x; }
    p = Put_U32(p, (uint32_t)(x / 1000));
    *p++ = '.';
    {
        uint32_t f = (uint32_t)(x % 1000);
        *p++ = (char)('0' + (f / 100u));
        *p++ = (char)('0' + ((f / 10u) % 10u));
        *p++ = (char)('0' + (f % 10u));
    }
    return p;
}

static void Arm_Text(const char *tag)
{
    char  buf[320];
    char *p = buf;

    p = Put_Str(p, "[ARM] ");
    p = Put_Str(p, tag);
    p = Put_Str(p, " q1=");
    p = Put_F3(p, s_q1);
    p = Put_Str(p, " t1=");
    p = Put_F3(p, s_t1);
    p = Put_Str(p, " q2=");
    p = Put_F3(p, s_q2);
    p = Put_Str(p, " t2=");
    p = Put_F3(p, s_t2);
    p = Put_Str(p, " e1=");
    p = Put_F3(p, s_q1 - s_tg1);
    p = Put_Str(p, " e2=");
    p = Put_F3(p, s_q2 - s_tg2);
    p = Put_Str(p, " md=0x");
    {
        static const char hex[] = "0123456789ABCDEF";
        *p++ = hex[(s_md1 >> 4) & 0x0F]; *p++ = hex[s_md1 & 0x0F];
        *p++ = '/';
        *p++ = hex[(s_md2 >> 4) & 0x0F]; *p++ = hex[s_md2 & 0x0F];
    }
    p = Put_Str(p, " e=");
    p = Put_U32(p, s_err1 & 0xFFu);
    p = Put_Str(p, "/");
    p = Put_U32(p, s_err2 & 0xFFu);
    p = Put_Str(p, " wt=");
    p = Put_U32(p, (uint32_t)s_wt1);
    p = Put_Str(p, "/");
    p = Put_U32(p, (uint32_t)s_wt2);
    p = Put_Str(p, " v=");
    p = Put_U32(p, (uint32_t)s_v1 / 2u);
    p = Put_Str(p, "/");
    p = Put_U32(p, (uint32_t)s_v2 / 2u);
    p = Put_Str(p, "\r\n");
    (void)HAL_UART_Transmit(&huart7, (uint8_t *)buf, (uint16_t)(p - buf), 20u);
}

/* -------------------------------------------------------------------- init */
extern "C" void Probe_Init(void)
{
    USART_RX485_init_Ex(&huart2, YS_RECV_LEN, Ys2_Rx);

    s_lz.Init(&hfdcan2, 5u, MOTOR_LZ_05, motor_T, Motor_Control_Freq_100HZ);
    bsp_can_init(&hfdcan2, [](FDCAN_RxHeaderTypeDef h, uint8_t *b) { (void)h; (void)b; });
    s_lz.lose();

    s_state    = 0u;
    s_state_ms = HAL_GetTick();
    s_foc      = 0u;
}

/* --------------------------------------------------------------- main tick */
extern "C" void Probe_Task(void)
{
    static uint32_t t_ctrl  = 0u;
    static uint8_t  sel     = 0u;
    static uint32_t t_done  = 0u;
    const uint32_t  now     = HAL_GetTick();
    uint32_t        el;

    /* LZ05: keep disabled, never command motion (10 Hz) */
    {
        static uint32_t t_lz = 0u;
        if ((uint32_t)(now - t_lz) >= 100u) { t_lz = now; s_lz.lose(); }
    }

    /* ---- safety watchdog while enabled ---- */
    if ((s_state >= 1u) && (s_state < 90u))
    {
        const float e1 = s_q1 - s_tgt1;
        const float e2 = s_q2 - s_tgt2;

        if ((s_t1 > ARM_MAX_TAU) || (s_t1 < -ARM_MAX_TAU) ||
            (s_t2 > ARM_MAX_TAU) || (s_t2 < -ARM_MAX_TAU) ||
            (e1 > ARM_MAX_ERR) || (e1 < -ARM_MAX_ERR) ||
            (e2 > ARM_MAX_ERR) || (e2 < -ARM_MAX_ERR))
        {
            s_state = 99u;
            s_foc   = 0u;
            Arm_Text("ABORT");
        }
    }

    /* ---- state transitions ---- */
    el = (uint32_t)(now - s_state_ms);

    /* frozen = a limit was hit; keep holding, do not move further */
    if ((s_state >= 1u) && (s_state < 90u))
    {
        const float e1 = s_q1 - s_tgt1;
        const float e2 = s_q2 - s_tgt2;

        if ((s_t1 > ARM_MAX_TAU) || (s_t1 < -ARM_MAX_TAU) ||
            (s_t2 > ARM_MAX_TAU) || (s_t2 < -ARM_MAX_TAU) ||
            (e1 > ARM_MAX_ERR) || (e1 < -ARM_MAX_ERR) ||
            (e2 > ARM_MAX_ERR) || (e2 < -ARM_MAX_ERR))
        {
            s_frozen = 1u;
        }
    }

    if (s_frozen != 0u)
    {
        if ((uint32_t)(now - t_done) >= 1000u)
        {
            t_done = now;
            Arm_Text("FROZEN");
        }
        goto send_frames;
    }

    switch (s_state)
    {
    case 0u:                                  /* lock: read pose, do not move */
        if (el >= 1000u)
        {
            s_q1_0 = s_q1; s_q2_0 = s_q2;
            s_tgt1 = s_q1_0; s_tgt2 = s_q2_0;
            s_foc = 1u; s_state = 1u; s_state_ms = now;
            Arm_Text("HOLD0");
        }
        break;

    case 1u:                                  /* hold current pose with compensation */
        if (el >= 1500u)
        {
            Arm_Text("HELD");
            s_state = 10u; s_state_ms = now;   /* stay here, keep holding */
        }
        break;

    case 2u:                                  /* ramp J1 to vertical rest */
        if (el >= 800u)
        {
            Arm_Text("TO_REST");
            s_state_ms = now;
            if (s_q1 > (REST_Q1 + 0.08f))       { s_tgt1 = s_q1 - 0.08f; }
            else if (s_q1 < (REST_Q1 - 0.08f))  { s_tgt1 = s_q1 + 0.08f; }
            else
            {
                s_tgt1 = REST_Q1;
                s_state = 3u;
            }
        }
        break;

    case 3u:                                  /* J1 up sweep */
        if (el >= 800u)
        {
            Arm_Text("G1U");
            s_state_ms = now;
            if (s_tgt1 >= (Q1_MAX - 0.04f)) { s_state = 4u; }
            else { s_tgt1 += 0.08f; }
        }
        break;

    case 4u:                                  /* J1 down sweep back to rest */
        if (el >= 800u)
        {
            Arm_Text("G1D");
            s_state_ms = now;
            if (s_tgt1 <= (REST_Q1 + 0.04f))
            {
                s_tgt1 = REST_Q1;
                s_state = 5u;
                s_step = 1u;
                s_tgt2 = s_q2_0 - ARM_STEP_RAD * (float)s_step;
            }
            else { s_tgt1 -= 0.08f; }
        }
        break;

    case 5u:                                  /* J2 sweep (only the free direction) */
        if (el >= 900u)
        {
            Arm_Text("G2");
            s_state_ms = now;
            if (s_step >= 6u) { s_tgt2 = s_q2_0; s_state = 6u; s_state_ms = now; }
            else
            {
                s_step++;
                s_tgt2 = s_q2_0 - ARM_STEP_RAD * (float)s_step;
            }
        }
        break;

    case 6u:                                  /* settle then hold forever */
        if (el >= 1500u)
        {
            Arm_Text("DONE");
            s_state = 10u; s_state_ms = now;
        }
        break;

    default:
        if ((uint32_t)(now - t_done) >= 1000u)
        {
            t_done = now;
            Arm_Text("HOLD");
        }
        break;
    }

send_frames:
    /* ---- 5 ms: one 6014 frame, alternating J1/J2 (half-duplex) ---- */
    if ((uint32_t)(now - t_ctrl) >= CTRL_TICK_MS)
    {
        t_ctrl = now;
        /* gravity feed-forward fitted from the sweep (joint side, N.m) */
        {
            const float tff1 = -5.0275f * sinf(s_q1) + 1.6186f * cosf(s_q1) + 0.8405f;
            const float tff2 =  0.1699f * sinf(s_q1 + s_q2) + 1.2410f * cosf(s_q1 + s_q2) - 0.6610f;

            if (sel == 0u)
            {
                s_tg1 = s_tgt1;
                Ys_Send(1u, s_tgt1, ARM_KP * s_foc, ARM_KD * s_foc, tff1 * s_foc, s_foc);
            }
            else
            {
                s_tg2 = s_tgt2;
                Ys_Send(2u, s_tgt2, ARM_KP * s_foc, ARM_KD * s_foc, tff2 * s_foc, s_foc);
            }
        }
        sel ^= 1u;
    }
}
