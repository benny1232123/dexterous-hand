#include "gripper_task.h"
#include "gm6020.h"
#include "can_bsp.h"
#include "vofa.h"
#include "bsp_user_key.h"
#include "pid.h"
#include "tim.h"

/* ===================== control period ===================== */
#define T_CTRL_S              0.001f     /* TIM1 update, 1 kHz, matches reference */

/* ============ speed loop (loaded bench tuning) ============ */
#define KP_OMEGA              1000.0f
#define KI_OMEGA              3.0f
#define KD_OMEGA              0.3f
#define OMEGA_INTEG_LIMIT     200.0f
#define OMEGA_OUT_LIMIT       2000.0f    /* mA */
#define FRICTION_FF_MA        400.0f     /* breakaway + loaded friction */

/* ============ angle loop (design Kp=50 rad/s per rad = 0.139 rps/deg) ============ */
#define KP_ANGLE              0.1389f
#define KI_ANGLE              0.0f
#define KD_ANGLE              0.0f
#define ANGLE_INTEG_LIMIT     0.0f
#define ANGLE_OUT_LIMIT_RPS   0.3f      /* slower first loaded test */
#define ANGLE_DEADBAND_DEG    0.1f      /* small deadband: keep holding torque */
#define ANGLE_DAMPING         0.5f      /* velocity feedback for damping */
#define SPEED_SLEW_RPS_PER_S  3.0f      /* limit speed-command slope */
#define FRICTION_FF_RAMP_RPS  0.1f      /* fade feedforward near zero speed */
#define FF_ERROR_GATE_DEG     2.0f      /* feedforward only during a move */

/* ===================== protections (design doc) ===================== */
#define CUR_LIMIT_MA          2000.0f
#define CUR_SLEW_MA_PER_S     200000.0f /* 200 A/s: 2000 mA in 10 ms, transparent at 5 Hz */
#define ANGLE_LIMIT_DEG       180.0f
#define STALL_TIME_MS         1000
#define STALL_SPEED_RPS       0.03f    /* loaded slow motion is still motion */
#define STALL_ARM_DEG         5.0f     /* ignore holding torque near target */
#define TEMP_LIMIT_C          80
#define FB_TIMEOUT_MS         500

/* ============== angle rotation test sequence ============== */
#define SEQ_MIN_STEP_MS       1000
#define SEQ_STEP_MARGIN_MS    400    /* settle margin on top of travel time */
#define SEQ_SETTLE_DEG        2.0f   /* loaded holding error is ~1-2 deg */
#define SEQ_SETTLE_RPS        0.05f
#define SEQ_DWELL_MS          2000   /* hold each settled target this long */
#define SEQ_TIMEOUT_EXTRA_MS  6000   /* loaded moves can be slow */
#define SEQ_STEPS             3
/* Both poses are independent constants. HOME 121.00 (a phone level read 0 at 116.98,
   then nudged up by eye), VERT 212.96 (hand-set vertical that looks straight). They are
   97 deg apart, not 90, so never derive one from the other. */
#define HOME_ANGLE_DEG        116.00f
#define VERT_ANGLE_DEG        212.96f
/* HOME -> up -> HOME; then hold HOME. The up endpoint is HOME + 90 = vertical. */
static const float seq_target_deg[SEQ_STEPS] = { HOME_ANGLE_DEG, VERT_ANGLE_DEG, HOME_ANGLE_DEG };

/* ============== emergency jog over USB CDC ============== */
#define JOG_RATE_DEG_PER_S    25.0f
#define JOG_TIMEOUT_MS        150
#define JOG_LIMIT_DEG         170.0f   /* inside the +-180 veto */

/* ============== telemetry (reference main loop cadence) ============== */
#define TELEMETRY_MS          10

typedef enum
{
    ST_IDLE = 0,
    ST_RUN,
    ST_FAULT,      /* comms lost; auto-recovers when feedback returns */
    ST_STALL       /* stall latched; needs a new key press */
} GrpState_t;

/* reference-style controller state */
static PID          pid_angle;
static PID          pid_omega;

/* written by the TIM1 ISR, read by the telemetry task */
static volatile GrpState_t st               = ST_IDLE;
static volatile uint32_t   st_tick          = 0;
static volatile uint8_t    seq_idx          = 0;
static volatile float      target_angle_deg = 0.0f;
static volatile float      target_omega_rps = 0.0f;
static volatile float      cmd_ma           = 0.0f;

/* TIM1 ISR only */
static uint8_t  stall_active   = 0;
static uint32_t stall_start_ms = 0;
static uint32_t seq_step_ms    = SEQ_MIN_STEP_MS;
static float    speed_cmd_slew = 0.0f;
static uint8_t  seq_settled    = 0;
static uint32_t seq_settle_ms  = 0;
static float    cmd_ma_slew    = 0.0f;
static float    seq_base_deg   = 0.0f;   /* fixed horizontal home angle */
static uint8_t  hold_mode      = 0;      /* 0 = sequence, 1 = hold HOME, 2 = hold VERT, 3 = return HOME then release */

/* written by the USB interrupt, consumed by the TIM1 ISR */
static volatile int8_t   jog_dir    = 0;
static volatile uint32_t jog_tick   = 0;
static uint8_t           jog_active = 0;

static float abss(float v)
{
    return (v < 0.0f) ? -v : v;
}

static float clampf(float v, float lim)
{
    if (v >  lim) return  lim;
    if (v < -lim) return -lim;
    return v;
}

/* forbid driving more than +-180 deg away from the test start angle */
static float limit_angle_command(float angle_deg, float base_deg, float cmd)
{
    float rel = angle_deg - base_deg;
    if (rel >=  ANGLE_LIMIT_DEG && cmd > 0.0f) return 0.0f;
    if (rel <= -ANGLE_LIMIT_DEG && cmd < 0.0f) return 0.0f;
    return cmd;
}

/* shortest time the angle loop can cover delta_deg at its speed cap */
static uint32_t seq_step_duration(float from_deg, float to_deg)
{
    float delta = abss(to_deg - from_deg);
    float deg_per_ms = ANGLE_OUT_LIMIT_RPS * 360.0f / 1000.0f;
    uint32_t step_ms = (uint32_t)(delta / deg_per_ms) + SEQ_STEP_MARGIN_MS;

    if (step_ms < SEQ_MIN_STEP_MS)
        step_ms = SEQ_MIN_STEP_MS;
    return step_ms;
}

/* one-time init, runs before TIM1 is started */
static void gripper_controllers_init(void)
{
    PID_Init(&pid_omega, KP_OMEGA, KI_OMEGA, KD_OMEGA, OMEGA_INTEG_LIMIT, OMEGA_OUT_LIMIT);
    PID_Init(&pid_angle, KP_ANGLE, KI_ANGLE, KD_ANGLE, ANGLE_INTEG_LIMIT, ANGLE_OUT_LIMIT_RPS);
    PID_SetTarget(&pid_angle, target_angle_deg);
}

/* soft reset between runs: clear integral, seed Last_measured to avoid derivative kick */
static void gripper_controllers_reset(void)
{
    pid_omega.integral = 0.0f;
    pid_angle.integral = 0.0f;
    pid_omega.Last_measured = gm6020.speed_rps;
    pid_angle.Last_measured = gm6020.angle_unwrap;
    PID_SetTarget(&pid_angle, target_angle_deg);
}

/* start / stop the test sequence (called from the TIM1 ISR) */
static void gripper_start_sequence(uint32_t now)
{
    st               = ST_RUN;
    seq_idx          = 0;
    st_tick          = now;
    seq_base_deg     = HOME_ANGLE_DEG;
    hold_mode        = 0;
    target_angle_deg = seq_target_deg[0];
    seq_step_ms      = seq_step_duration(gm6020.angle_unwrap, target_angle_deg);
    speed_cmd_slew   = 0.0f;
    seq_settled      = 0;
    seq_settle_ms    = now;
    cmd_ma_slew      = 0.0f;
    gripper_controllers_reset();
}

static void gripper_stop_sequence(void)
{
    st               = ST_IDLE;
    cmd_ma           = 0.0f;
    target_omega_rps = 0.0f;
    stall_active     = 0;
    speed_cmd_slew   = 0.0f;
    cmd_ma_slew      = 0.0f;
    hold_mode        = 0;
}

/* park at a pose without running the sequence: hold_mode 1 = HOME, 2 = VERT */
static void gripper_enter_hold(uint32_t now, float target_deg, uint8_t mode)
{
    st               = ST_RUN;
    st_tick          = now;
    seq_base_deg     = HOME_ANGLE_DEG;
    hold_mode        = mode;
    target_angle_deg = target_deg;
    seq_step_ms      = seq_step_duration(gm6020.angle_unwrap, target_deg);
    speed_cmd_slew   = 0.0f;
    seq_settled      = 0;
    seq_settle_ms    = now;
    gripper_controllers_reset();
}

/* outer angle loop -> inner speed loop -> current (reference omiga_loopControl) */
static void gripper_loop_control(void)
{
    float angle_deg = gm6020.angle_unwrap;
    float omega_rps = gm6020.speed_rps;      /* Kalman-filtered in the RX callback */
    float speed_cmd;
    float cur;
    float ff;
    float mag;

    speed_cmd = PID_compute(&pid_angle, angle_deg, T_CTRL_S);

    /* velocity feedback damps the approach and the settle */
    speed_cmd -= ANGLE_DAMPING * omega_rps;

    /* stop hunting when already at the target */
    if (abss(target_angle_deg - angle_deg) < ANGLE_DEADBAND_DEG)
        speed_cmd = 0.0f;

    /* slew-limit the speed command so reversals are not a step */
    if (speed_cmd > speed_cmd_slew + SPEED_SLEW_RPS_PER_S * T_CTRL_S)
        speed_cmd_slew += SPEED_SLEW_RPS_PER_S * T_CTRL_S;
    else if (speed_cmd < speed_cmd_slew - SPEED_SLEW_RPS_PER_S * T_CTRL_S)
        speed_cmd_slew -= SPEED_SLEW_RPS_PER_S * T_CTRL_S;
    else
        speed_cmd_slew = speed_cmd;

    speed_cmd = limit_angle_command(angle_deg, seq_base_deg, speed_cmd_slew);
    target_omega_rps = speed_cmd;
    PID_SetTarget(&pid_omega, speed_cmd);

    cur = PID_compute(&pid_omega, omega_rps, T_CTRL_S);

    /* friction feedforward, faded out near zero so the settle is smooth */
    ff = FRICTION_FF_MA;
    mag = abss(speed_cmd);
    if (mag < FRICTION_FF_RAMP_RPS)
        ff *= mag / FRICTION_FF_RAMP_RPS;

    /* feedforward is for breakaway, not for holding at the target */
    if (abss(target_angle_deg - angle_deg) < FF_ERROR_GATE_DEG)
        ff = 0.0f;

    if (speed_cmd > 0.0f)
        cur += ff;
    else if (speed_cmd < 0.0f)
        cur -= ff;

    cmd_ma = clampf(cur, CUR_LIMIT_MA);

    /* slew-limit the current command to soften the startup inrush */
    if (cmd_ma > cmd_ma_slew + CUR_SLEW_MA_PER_S * T_CTRL_S)
        cmd_ma_slew += CUR_SLEW_MA_PER_S * T_CTRL_S;
    else if (cmd_ma < cmd_ma_slew - CUR_SLEW_MA_PER_S * T_CTRL_S)
        cmd_ma_slew -= CUR_SLEW_MA_PER_S * T_CTRL_S;
    else
        cmd_ma_slew = cmd_ma;

    cmd_ma = cmd_ma_slew;
}

/* Called from the USB interrupt for every received 'L' / 'R' byte. */
void GripperJog_Command(int8_t dir)
{
    jog_dir  = dir;
    jog_tick = HAL_GetTick();
}

/* 1 kHz control step, called from HAL_TIM_PeriodElapsedCallback(TIM1) */
void GripperControl_OnTimer(void){
    uint32_t now = HAL_GetTick();

    /* ---- key: short = run / stop (and back to HOME while holding vertical),
       long = hold the vertical pose ---- */
    {
        uint8_t key_ev = BSP_UserKey_TakeEvent();

        if (key_ev != BUTTON_NOT_PRESSED)
            jog_dir = 0;                     /* a key press wins over an active jog */

        if (key_ev == KEY_EVT_LONG)
        {
            if (st == ST_FAULT)              /* commanding without feedback is pointless */
                gripper_stop_sequence();
            else if ((st == ST_RUN) && (hold_mode == 2))
                gripper_enter_hold(now, HOME_ANGLE_DEG, 3);   /* back to HOME, then release */
            else if ((st == ST_RUN) && (hold_mode == 3))
                gripper_stop_sequence();                      /* already returning: release now */
            else
                gripper_enter_hold(now, VERT_ANGLE_DEG, 2);
        }
        else if (key_ev == KEY_EVT_SHORT)
        {
            if ((st == ST_RUN) && (hold_mode == 2))
                gripper_enter_hold(now, HOME_ANGLE_DEG, 1);
            else if ((st == ST_RUN) || (st == ST_FAULT))
                gripper_stop_sequence();
            else if ((st == ST_IDLE) || (st == ST_STALL))
                gripper_start_sequence(now);
        }
    }

    /* ---- emergency jog: the host streams 'L' / 'R' while an arrow key is held ---- */
    if ((jog_dir != 0) && ((now - jog_tick) < JOG_TIMEOUT_MS) &&
        (st != ST_FAULT) && GM6020_IsOnline(FB_TIMEOUT_MS))
    {
        if (!jog_active)
        {
            /* take over from wherever the arm is, so there is no jump */
            gripper_enter_hold(now, gm6020.angle_unwrap, 1);
            jog_active = 1;
        }
        else if (st == ST_RUN)
        {
            float t = target_angle_deg + (float)jog_dir * JOG_RATE_DEG_PER_S * T_CTRL_S;

            if (t > HOME_ANGLE_DEG + JOG_LIMIT_DEG) t = HOME_ANGLE_DEG + JOG_LIMIT_DEG;
            if (t < HOME_ANGLE_DEG - JOG_LIMIT_DEG) t = HOME_ANGLE_DEG - JOG_LIMIT_DEG;
            target_angle_deg = t;
            PID_SetTarget(&pid_angle, t);
        }
    }
    else
    {
        jog_active = 0;                      /* stream stopped: park on the last target */
    }

    /* ---- communication watchdog: guards an active run, never starts one ---- */
    if (!GM6020_IsOnline(FB_TIMEOUT_MS))
    {
        if (st == ST_RUN)
        {
            st           = ST_FAULT;
            cmd_ma       = 0.0f;
            stall_active = 0;
        }
    }
    else if (st == ST_FAULT)
    {
        st      = ST_RUN;
        st_tick = now;
        gripper_controllers_reset();
    }

    if (st == ST_RUN)
    {
        /* ---- stall detection: commanded to rotate, but not rotating ---- */
        if ((abss(target_angle_deg - gm6020.angle_unwrap) > STALL_ARM_DEG) &&
            (abss(target_omega_rps) > STALL_SPEED_RPS) &&
            (abss(gm6020.speed_rps) < STALL_SPEED_RPS))
        {
            if (!stall_active)
            {
                stall_active   = 1;
                stall_start_ms = now;
            }
            else if ((now - stall_start_ms) >= STALL_TIME_MS)
            {
                st           = ST_STALL;   /* latched: needs a new key press */
                cmd_ma       = 0.0f;
                stall_active = 0;
            }
        }
        else
        {
            stall_active = 0;
        }

        if (st == ST_RUN)
        {
            gripper_loop_control();

            /* ---- hold the settled target, then advance ---- */
            {
                uint8_t at_target = (abss(gm6020.angle_unwrap - target_angle_deg) < SEQ_SETTLE_DEG) &&
                                    (abss(gm6020.speed_rps) < SEQ_SETTLE_RPS);
                uint8_t dwell_done = 0;

                if (at_target)
                {
                    if (!seq_settled)
                    {
                        seq_settled   = 1;
                        seq_settle_ms = now;
                    }
                    dwell_done = ((now - seq_settle_ms) >= SEQ_DWELL_MS);
                }
                else
                {
                    seq_settled = 0;
                }

                if (hold_mode == 3)
                {
                    /* returning to HOME for a release: cut torque once it settles,
                       or once the arrival budget is spent */
                    if (at_target || ((now - st_tick) >= (seq_step_ms + SEQ_DWELL_MS)))
                        gripper_stop_sequence();
                }
                else if (hold_mode)
                {
                    /* park and keep holding */
                }
                else if (dwell_done || ((now - st_tick) >= (seq_step_ms + SEQ_DWELL_MS + SEQ_TIMEOUT_EXTRA_MS)))
                {
                    seq_idx++;
                    seq_settled = 0;
                    if (seq_idx >= SEQ_STEPS)
                    {
                        hold_mode        = 1;
                        target_angle_deg = HOME_ANGLE_DEG;
                        PID_SetTarget(&pid_angle, target_angle_deg);
                    }
                    else
                    {
                        st_tick = now;
                        target_angle_deg = seq_target_deg[seq_idx];
                        seq_step_ms = seq_step_duration(seq_target_deg[seq_idx - 1], target_angle_deg);
                        PID_SetTarget(&pid_angle, target_angle_deg);
                    }
                }
            }
        }
    }
    else
    {
        cmd_ma      = 0.0f;
        cmd_ma_slew = 0.0f;
    }

    /* ---- over-temperature protection (always active) ---- */
    if (gm6020.temp >= TEMP_LIMIT_C)
        cmd_ma = 0.0f;

    GM6020_SendCurrentMA(cmd_ma);
}

void GripperTask_Entry(void const *argument)
{
    uint32_t last_tx;

    (void)argument;

    target_angle_deg = 0.0f;
    gripper_controllers_init();
    can_bsp_init();

    /* TIM1 update interrupt drives the 1 kHz control loop */
    HAL_NVIC_SetPriority(TIM1_UP_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    HAL_TIM_Base_Start_IT(&htim1);

    last_tx = HAL_GetTick();

    for (;;)
    {
        uint32_t now;

        osDelay(1);

        now = HAL_GetTick();
        if ((now - last_tx) >= TELEMETRY_MS)
        {
            last_tx = now;

            /* ---- VOFA+: state / target angle / angle / target speed / speed / cmd mA / measured mA / fb age ms ---- */
            vofa_send_data(0, (float)st);
            vofa_send_data(1, target_angle_deg);
            vofa_send_data(2, gm6020.angle_unwrap);
            vofa_send_data(3, target_omega_rps);
            vofa_send_data(4, gm6020.speed_rps);
            vofa_send_data(5, cmd_ma);
            vofa_send_data(6, gm6020.current_ma);
            vofa_send_data(7, (float)(HAL_GetTick() - gm6020.last_rx_ms));
            vofa_sendframetail();
        }
    }
}
