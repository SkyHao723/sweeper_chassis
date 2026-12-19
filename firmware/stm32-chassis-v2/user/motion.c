#include "stm32f10x.h"
#include "motion.h"
#include "can_dm.h"
#include "mode.h"
#include "proto.h"

/**
  ******************************************************************************
  * @file    motion.c
  * @brief   模式选择指令源 -> 缓起缓停 -> 差速逆解 -> 下发达妙速度帧
  *
  * 与旧底盘固件 (firmware/stm32-chassis/user/main.c 的 Control_Tick +
  * Motors_Startup + Ramp_Step) 行为保持一致, 只是把"指令源"接到 v2 的
  * 模式上:
  *   HOST : 上位机 0x7B 速度帧 (锁存, 不会自己超时归零, 与 fw-v8.0 一致)
  *   REMOTE: 遥控模式, 具体指令源待实现, 当前目标为 0 并按斜坡停车
  *   PUSH : 先按减速斜坡把当前速度降到 0, 再切 MIT 并持续下发 0 扭矩
  ******************************************************************************
  */

#define MOTION_DT_S ((float)MOTION_PERIOD_MS / 1000.0f)

static float   s_ramp_vx;               /* 斜坡后的线速度 m/s */
static float   s_ramp_wz;               /* 斜坡后的角速度 rad/s */
static float   s_target_omega[2];       /* 下发给驱动器的目标 rad/s (已乘 DIR) */
static uint8_t s_push_mode;             /* 1 = 当前 PUSH (减速中或已切 MIT) */
static uint8_t s_push_mit;              /* 1 = 已切 MIT 并下发 0 扭矩 */
static uint8_t s_mode_last;             /* 上一拍的模式, 用来检测切换 */

/* 浮点取绝对值 (不引 math.h, 与旧固件一致) */
static float AbsF(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float ClampF(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

/* 同向加大走 acc_step; 减小/归零/反号一律走 dec_step (反向时穿过零点) */
static float Ramp_Step(float cur, float target, float acc_step, float dec_step)
{
    float diff = target - cur;
    float step;
    float direction;

    if (diff > 0.0f)
    {
        direction = 1.0f;
    }
    else if (diff < 0.0f)
    {
        direction = -1.0f;
    }
    else
    {
        return target;
    }

    /* 同号且绝对值在变大 -> 加速; 否则(往零走/过零) -> 减速 */
    if ((cur * direction) > 0.0f)
    {
        step = (AbsF(target) > AbsF(cur)) ? acc_step : dec_step;
    }
    else
    {
        step = dec_step;
    }

    if (AbsF(diff) <= step)
    {
        return target;
    }
    return cur + (direction * step);
}

void Motion_Init(void)
{
    uint8_t index;

    s_ramp_vx = 0.0f;
    s_ramp_wz = 0.0f;
    s_push_mode = 0u;
    s_push_mit = 0u;
    s_mode_last = Mode_Get();

    for (index = 0; index < 2u; index++)
    {
        s_target_omega[index] = 0.0f;
    }
}

static void Push_EnterMitZero(void)
{
    uint8_t index;

    /* 模式切换会把电机内部命令值清零, 随后每拍持续发 MIT 0 扭矩 */
    for (index = 0; index < 2u; index++)
    {
        CanDm_ParamWrite(index, CAN_DM_RID_CTRL_MODE, CAN_DM_MODE_MIT);
    }
    s_push_mit = 1u;
}

void Motion_Tick(uint32_t now_ms)
{
    float vx;
    float wz;
    float v_left;
    float v_right;
    float track_m = (float)MOTION_TRACK_WIDTH_MM / 1000.0f;
    int16_t cmd_vx = 0;
    int16_t cmd_wz = 0;
    uint8_t mode = Mode_Get();
    uint8_t heartbeat_ok = Proto_HeartbeatOk();
    uint8_t online;

    /* -------------------- 模式切换: PUSH <-> 其它 -------------------- */
    if (mode != s_mode_last)
    {
        if (mode == MODE_PUSH)
        {
            /* 进 PUSH: 保持速度模式, 先把当前斜坡速度按减速斜坡降到 0 */
            s_push_mode = 1u;
            s_push_mit = 0u;
        }
        else if (s_push_mode != 0u)
        {
            /* 出 PUSH: 重新写速度模式 + 使能, 从 0 斜坡开始 */
            s_push_mode = 0u;
            s_push_mit = 0u;
            s_ramp_vx = 0.0f;
            s_ramp_wz = 0.0f;
            CanDm_Startup();
        }
        s_mode_last = mode;
    }

    /* -------------------- 取本拍原始指令 -------------------- */
    if ((mode == MODE_HOST) && (heartbeat_ok != 0u))
    {
        Proto_GetHostCmd(&cmd_vx, &cmd_wz);
    }
    else
    {
        cmd_vx = 0;
        cmd_wz = 0;
    }

    vx = (float)cmd_vx / 1000.0f;           /* mm/s -> m/s */
    wz = (float)cmd_wz / 1000.0f;           /* mrad/s -> rad/s */

    /* -------------------- 缓起缓停 -------------------- */
    online = (uint8_t)((CanDm_Online(0u) != 0u) && (CanDm_Online(1u) != 0u)) ? 1u : 0u;

#if MOTION_RAMP_ENABLE
    if ((online == 0u) || (heartbeat_ok == 0u))
    {
        /* 电机掉线 / 心跳超时: 直接清斜坡 (车可能正在动) */
        s_ramp_vx = 0.0f;
        s_ramp_wz = 0.0f;
    }
    else if (s_push_mode != 0u)
    {
        if (s_push_mit == 0u)
        {
            /* PUSH 减速段: 目标 0, 按规定的减速斜坡降下来 */
            s_ramp_vx = Ramp_Step(s_ramp_vx, 0.0f,
                                  MOTION_RAMP_VX_DEC * MOTION_DT_S,
                                  MOTION_RAMP_VX_DEC * MOTION_DT_S);
            s_ramp_wz = Ramp_Step(s_ramp_wz, 0.0f,
                                  MOTION_RAMP_WZ_DEC * MOTION_DT_S,
                                  MOTION_RAMP_WZ_DEC * MOTION_DT_S);
        }
        else
        {
            s_ramp_vx = 0.0f;
            s_ramp_wz = 0.0f;
        }
    }
    else
    {
        s_ramp_vx = Ramp_Step(s_ramp_vx, vx,
                              MOTION_RAMP_VX_ACC * MOTION_DT_S,
                              MOTION_RAMP_VX_DEC * MOTION_DT_S);
        s_ramp_wz = Ramp_Step(s_ramp_wz, wz,
                              MOTION_RAMP_WZ_ACC * MOTION_DT_S,
                              MOTION_RAMP_WZ_DEC * MOTION_DT_S);
    }
#else
    if (s_push_mode != 0u)
    {
        s_ramp_vx = 0.0f;
        s_ramp_wz = 0.0f;
    }
    else
    {
        s_ramp_vx = vx;
        s_ramp_wz = wz;
    }
#endif

    /* 减速到 0 后切换 MIT 模式, 后续持续下发 0 扭矩 */
    if ((s_push_mode != 0u) && (s_push_mit == 0u) &&
        (s_ramp_vx == 0.0f) && (s_ramp_wz == 0.0f))
    {
        Push_EnterMitZero();
    }

    /* -------------------- 差速逆解 + 限幅 -------------------- */
    v_left = s_ramp_vx - (s_ramp_wz * (track_m * 0.5f));
    v_right = s_ramp_vx + (s_ramp_wz * (track_m * 0.5f));

    s_target_omega[0] = MOTION_DIR_LEFT * ClampF(v_left / MOTION_WHEEL_R_M,
                                                 -MOTION_MAX_OMEGA_RAD_S,
                                                 MOTION_MAX_OMEGA_RAD_S);
    s_target_omega[1] = MOTION_DIR_RIGHT * ClampF(v_right / MOTION_WHEEL_R_M,
                                                  -MOTION_MAX_OMEGA_RAD_S,
                                                  MOTION_MAX_OMEGA_RAD_S);

    /* 离线轮的目的一律 0: 驱动器可能已经掉线, 继续发旧目标没有意义,
       而且它重新上线时会立刻执行一个过期目标。 */
    if (CanDm_Online(0u) == 0u)
    {
        s_target_omega[0] = 0.0f;
    }
    if (CanDm_Online(1u) == 0u)
    {
        s_target_omega[1] = 0.0f;
    }

    /* -------------------- 下发 -------------------- */
    if (s_push_mit == 0u)
    {
        CanDm_SendSpeed(0u, s_target_omega[0]);
        CanDm_SendSpeed(1u, s_target_omega[1]);
    }
    else
    {
        CanDm_SendMitZero(0u);
        CanDm_SendMitZero(1u);
    }
    (void)now_ms;
}

void Motion_GetCmd(int16_t *vx_mm_s, int16_t *wz_mrad_s)
{
    if (vx_mm_s != 0)
    {
        *vx_mm_s = (int16_t)(s_ramp_vx * 1000.0f);
    }
    if (wz_mrad_s != 0)
    {
        *wz_mrad_s = (int16_t)(s_ramp_wz * 1000.0f);
    }
}

float Motion_TargetOmega(uint8_t index)
{
    return (index < 2u) ? s_target_omega[index] : 0.0f;
}

float Motion_ActualOmega(uint8_t index)
{
    /* 驱动器反馈方向 -> 车前进方向: 乘同一个安装系数 */
    float dir;

    if (index >= 2u)
    {
        return 0.0f;
    }
    dir = (index == 0u) ? MOTION_DIR_LEFT : MOTION_DIR_RIGHT;
    return dir * CanDm_GetState(index)->vel_rad_s;
}

uint8_t Motion_PushMode(void)
{
    return s_push_mode;
}
