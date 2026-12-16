/**
 * @file    App/SpeedController.c
 * @brief   AUTOSAR Application SW-C: Mechanical Speed PI Controller (Q15).
 *
 * Layering & Isolation:
 *   - Communicates exclusively through Rte/Rte_SpeedController.h (AUTOSAR SR ports).
 *   - Zero direct dependencies on CplxDrv/, Bsp/, Bsw/, or Os/.
 *   - Pure ISO C99 fixed-point Q15 arithmetic (zero float / double).
 *   - Conditional-integration anti-windup + Q30 sub-LSB integrator accumulator
 *     (eliminates steady-state quantization deadzone down to 1 RPM).
 *   - Bumpless startup tracking during IPD / Align / Open-Loop states.
 */

#include "Rte_SpeedController.h"
#include "SpeedController.h"
#include "SpeedController_Cfg.h"
#include <stddef.h>

/* --------------------------------------------------------------------------
 * Local Pure-Integer Q15 Helpers (Zero Dependency on CplxDrv/Core/Math)
 * -------------------------------------------------------------------------- */
#define SC_Q15_SHIFT        (15U)
#define SC_Q15_SCALE        (32768L)
#define SC_Q15_ROUND        (16384LL)

static inline int32_t SC_Q15Mul(int32_t a_q15, int32_t b_q15)
{
    int64_t prod = (int64_t)a_q15 * (int64_t)b_q15;
    if (prod >= 0)
    {
        return (int32_t)((prod + SC_Q15_ROUND) >> SC_Q15_SHIFT);
    }
    return (int32_t)((prod - SC_Q15_ROUND) >> SC_Q15_SHIFT);
}

static inline int32_t SC_RpmErrToQ15(int32_t err_rpm)
{
    int64_t scaled = (int64_t)err_rpm * (int64_t)SC_Q15_SCALE;
    if (scaled >= 0)
    {
        return (int32_t)((scaled + ((int64_t)SPEEDCTRL_MAX_RPM / 2)) /
                         (int64_t)SPEEDCTRL_MAX_RPM);
    }
    return (int32_t)((scaled - ((int64_t)SPEEDCTRL_MAX_RPM / 2)) /
                     (int64_t)SPEEDCTRL_MAX_RPM);
}

static inline int32_t SC_DutyToQ15(uint16_t duty_permille)
{
    uint32_t d = (duty_permille > SPEEDCTRL_DUTY_MAX)
               ? (uint32_t)SPEEDCTRL_DUTY_MAX
               : (uint32_t)duty_permille;
    return (int32_t)(((uint64_t)d * (uint64_t)SC_Q15_SCALE +
                      ((uint64_t)SPEEDCTRL_DUTY_MAX / 2ULL)) /
                     (uint64_t)SPEEDCTRL_DUTY_MAX);
}

static inline uint16_t SC_Q15ToDuty(int32_t u_q15)
{
    uint32_t duty;
    if (u_q15 <= 0)
    {
        return SPEEDCTRL_DUTY_MIN;
    }
    if (u_q15 >= SC_Q15_SCALE)
    {
        return SPEEDCTRL_DUTY_MAX;
    }
    duty = (uint32_t)(((uint64_t)(uint32_t)u_q15 * (uint64_t)SPEEDCTRL_DUTY_MAX +
                       (uint64_t)SC_Q15_ROUND) >> SC_Q15_SHIFT);
    if (duty > SPEEDCTRL_DUTY_MAX)
    {
        duty = SPEEDCTRL_DUTY_MAX;
    }
    return (uint16_t)duty;
}

static inline int32_t SC_Q30ToQ15(int64_t val_q30)
{
    if (val_q30 >= 0)
    {
        return (int32_t)((val_q30 + SC_Q15_ROUND) >> SC_Q15_SHIFT);
    }
    return (int32_t)((val_q30 - SC_Q15_ROUND) >> SC_Q15_SHIFT);
}

/* --------------------------------------------------------------------------
 * Module Instance State
 * -------------------------------------------------------------------------- */
static SpeedController_State_t g_speed_ctrl;

/* --------------------------------------------------------------------------
 * Pure Q15 PI Step with Conditional-Integration Anti-Windup
 * -------------------------------------------------------------------------- */
uint16_t SpeedController_ComputePiStep(SpeedController_State_t *p_state,
                                       uint16_t target_rpm,
                                       uint16_t meas_rpm,
                                       uint16_t duty_min,
                                       uint16_t duty_max)
{
    uint16_t clamped_target;
    uint16_t clamped_meas;
    int32_t  err_rpm;
    int32_t  err_q15;
    int32_t  p_term_q15;
    int64_t  delta_i_q30;
    int64_t  i_cand_q30;
    int32_t  i_cand_q15;
    int32_t  u_unsat_q15;
    int32_t  u_min_q15;
    int32_t  u_max_q15;
    int64_t  i_min_q30;
    int64_t  i_max_q30;
    int32_t  u_sat_q15;
    uint8_t  sat_flag = 0U;

    if (p_state == NULL)
    {
        return SPEEDCTRL_DUTY_MIN;
    }

    if (duty_max > SPEEDCTRL_DUTY_MAX)
    {
        duty_max = SPEEDCTRL_DUTY_MAX;
    }
    if (duty_min > duty_max)
    {
        duty_min = duty_max;
    }

    /* 1. Clamp mechanical speeds to [0 .. SPEEDCTRL_MAX_RPM] (8000 RPM) */
    clamped_target = (target_rpm > SPEEDCTRL_MAX_RPM) ? SPEEDCTRL_MAX_RPM : target_rpm;
    clamped_meas   = (meas_rpm   > SPEEDCTRL_MAX_RPM) ? SPEEDCTRL_MAX_RPM : meas_rpm;

    /* 2. Compute speed error in RPM and normalized Q15 */
    err_rpm = (int32_t)clamped_target - (int32_t)clamped_meas;
    err_q15 = SC_RpmErrToQ15(err_rpm);

    /* 3. Proportional term in Q15 */
    p_term_q15 = SC_Q15Mul(p_state->kp_q15, err_q15);

    /* 4. Candidate integral increment in Q30 (zero sub-LSB deadzone) */
    delta_i_q30 = (int64_t)p_state->ki_ts_q15 * (int64_t)err_q15;
    i_cand_q30  = p_state->i_acc_q30 + delta_i_q30;
    i_cand_q15  = SC_Q30ToQ15(i_cand_q30);

    /* 5. Unsaturated PI output in Q15 */
    u_min_q15   = SC_DutyToQ15(duty_min);
    u_max_q15   = SC_DutyToQ15(duty_max);
    u_unsat_q15 = p_term_q15 + i_cand_q15;

    /* 6. Saturation + Conditional-Integration Anti-Windup */
    if (u_unsat_q15 > u_max_q15)
    {
        u_sat_q15 = u_max_q15;
        sat_flag  = 1U;
        /* Only integrate if error pulls output back out of upper saturation */
        if (err_q15 < 0)
        {
            p_state->i_acc_q30 = i_cand_q30;
        }
    }
    else if (u_unsat_q15 < u_min_q15)
    {
        u_sat_q15 = u_min_q15;
        sat_flag  = 1U;
        /* Only integrate if error pulls output back out of lower saturation */
        if (err_q15 > 0)
        {
            p_state->i_acc_q30 = i_cand_q30;
        }
    }
    else
    {
        u_sat_q15          = u_unsat_q15;
        p_state->i_acc_q30 = i_cand_q30;
    }

    /* Hard-clamp integrator accumulator to output bounds in Q30 */
    i_min_q30 = ((int64_t)u_min_q15) << SC_Q15_SHIFT;
    i_max_q30 = ((int64_t)u_max_q15) << SC_Q15_SHIFT;
    if (p_state->i_acc_q30 > i_max_q30)
    {
        p_state->i_acc_q30 = i_max_q30;
    }
    else if (p_state->i_acc_q30 < i_min_q30)
    {
        p_state->i_acc_q30 = i_min_q30;
    }

    p_state->last_error_rpm    = (int16_t)err_rpm;
    p_state->last_error_q15    = err_q15;
    p_state->saturated         = sat_flag;
    p_state->out_duty_permille = SC_Q15ToDuty(u_sat_q15);

    return p_state->out_duty_permille;
}

/* --------------------------------------------------------------------------
 * Public Calibration & Diagnostic Helpers
 * -------------------------------------------------------------------------- */

void SpeedController_SetGains(int32_t kp_q15, int32_t ki_ts_q15)
{
    g_speed_ctrl.kp_q15    = (kp_q15    >= 0) ? kp_q15    : 0;
    g_speed_ctrl.ki_ts_q15 = (ki_ts_q15 >= 0) ? ki_ts_q15 : 0;
}

void SpeedController_Reset(void)
{
    g_speed_ctrl.i_acc_q30         = 0;
    g_speed_ctrl.last_error_q15    = 0;
    g_speed_ctrl.last_error_rpm    = 0;
    g_speed_ctrl.out_duty_permille = SPEEDCTRL_DUTY_MIN;
    g_speed_ctrl.saturated         = 0U;
}

void SpeedController_GetState(SpeedController_State_t *p_out)
{
    if (p_out != NULL)
    {
        *p_out = g_speed_ctrl;
    }
}

/* --------------------------------------------------------------------------
 * AUTOSAR SW-C Runnables
 * -------------------------------------------------------------------------- */

FUNC(void, SpeedController_CODE) R_SpeedController_Init(void)
{
    g_speed_ctrl.kp_q15      = SPEEDCTRL_KP_Q15_DEFAULT;
    g_speed_ctrl.ki_ts_q15   = SPEEDCTRL_KI_TS_Q15_DEFAULT;
    g_speed_ctrl.initialized = 1U;
    SpeedController_Reset();

    (void)Rte_Write_PP_MotorCmd_DutyPermille(SPEEDCTRL_DUTY_MIN);
    (void)Rte_Write_PP_MotorCmd_Direction(RTE_MOTOR_DIR_FORWARD);
    (void)Rte_Write_PP_SpeedCtrlDiag_ErrorRpm(0);
    (void)Rte_Write_PP_SpeedCtrlDiag_OutputDuty(SPEEDCTRL_DUTY_MIN);
    (void)Rte_Write_PP_SpeedCtrlDiag_Saturated(0U);
}

FUNC(void, SpeedController_CODE) R_SpeedController_Cyclic_5ms(void)
{
    uint16_t         target_rpm  = 0U;
    Rte_MotorDir_t   target_dir  = RTE_MOTOR_DIR_FORWARD;
    uint16_t         meas_rpm    = 0U;
    Rte_MotorState_t motor_state = RTE_MTR_STATE_STANDSTILL;
    uint16_t         duty_cmd    = SPEEDCTRL_DUTY_MIN;

    if (g_speed_ctrl.initialized == 0U)
    {
        R_SpeedController_Init();
    }

    /* 1. Read Sender-Receiver inputs exclusively from AUTOSAR RTE */
    (void)Rte_Read_RP_SpeedTarget_TargetRpm(&target_rpm);
    (void)Rte_Read_RP_SpeedTarget_Direction(&target_dir);
    (void)Rte_Read_RP_MotorFeedback_SpeedRpm(&meas_rpm);
    (void)Rte_Read_RP_MotorFeedback_State(&motor_state);

    if (target_rpm > SPEEDCTRL_MAX_RPM)
    {
        target_rpm = SPEEDCTRL_MAX_RPM;
    }

    /* 2. State-aware Q15 PI execution with bumpless startup & safe stop */
    if ((target_rpm == 0U) ||
        (motor_state == RTE_MTR_STATE_STALL) ||
        (motor_state == RTE_MTR_STATE_FAULT))
    {
        SpeedController_Reset();
        duty_cmd = SPEEDCTRL_DUTY_MIN;
    }
    else if (motor_state != RTE_MTR_STATE_RUNNING)
    {
        /* Motor is in STANDSTILL / IPD / ALIGN / OPEN_LOOP:
         * Command a bounded feedforward startup duty and preload integrator
         * for bumpless transfer upon entering RUNNING (no startup windup). */
        uint16_t ff_duty = (uint16_t)(((uint32_t)target_rpm * (uint32_t)SPEEDCTRL_DUTY_MAX) /
                                      (uint32_t)SPEEDCTRL_MAX_RPM);
        if (ff_duty < SPEEDCTRL_START_DUTY_MIN)
        {
            ff_duty = SPEEDCTRL_START_DUTY_MIN;
        }
        else if (ff_duty > SPEEDCTRL_START_DUTY_MAX)
        {
            ff_duty = SPEEDCTRL_START_DUTY_MAX;
        }

        g_speed_ctrl.i_acc_q30         = ((int64_t)SC_DutyToQ15(ff_duty)) << SC_Q15_SHIFT;
        g_speed_ctrl.last_error_rpm    = (int16_t)((int32_t)target_rpm - (int32_t)meas_rpm);
        g_speed_ctrl.last_error_q15    = SC_RpmErrToQ15(g_speed_ctrl.last_error_rpm);
        g_speed_ctrl.out_duty_permille = ff_duty;
        g_speed_ctrl.saturated         = 0U;
        duty_cmd                       = ff_duty;
    }
    else
    {
        /* Closed-loop RUNNING: execute Q15 PI with conditional anti-windup */
        duty_cmd = SpeedController_ComputePiStep(&g_speed_ctrl,
                                                 target_rpm,
                                                 meas_rpm,
                                                 SPEEDCTRL_RUN_DUTY_MIN,
                                                 SPEEDCTRL_DUTY_MAX);
    }

    /* 3. Publish duty command and diagnostics back to AUTOSAR RTE */
    (void)Rte_Write_PP_MotorCmd_Direction(target_dir);
    (void)Rte_Write_PP_MotorCmd_DutyPermille(duty_cmd);
    (void)Rte_Write_PP_SpeedCtrlDiag_ErrorRpm(g_speed_ctrl.last_error_rpm);
    (void)Rte_Write_PP_SpeedCtrlDiag_OutputDuty(duty_cmd);
    (void)Rte_Write_PP_SpeedCtrlDiag_Saturated(g_speed_ctrl.saturated);
}
