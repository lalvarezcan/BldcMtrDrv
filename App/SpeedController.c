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
#define SC_Q15_SHIFT        (15U)     /**< Fractional bit width for Q15 format (2^15 = 32768) */
#define SC_Q15_SCALE        (32768L)  /**< Unity (1.0) represented in Q15 fixed-point         */
#define SC_Q15_ROUND        (16384LL) /**< Half-LSB offset (0.5 * 2^15) for nearest rounding  */

/**
 * @brief  Multiply two signed Q15 fixed-point values with symmetric half-LSB rounding.
 * @param[in] a_q15  First Q15 operand (may exceed +/-1.0 in int32_t container).
 * @param[in] b_q15  Second Q15 operand.
 * @return Rounded product in Q15 format.
 */
static inline int32_t SC_Q15Mul(int32_t a_q15, int32_t b_q15)
{
    /* Widen to int64_t to prevent intermediate Q30 overflow before shifting */
    int64_t prod = (int64_t)a_q15 * (int64_t)b_q15;
    if (prod >= 0)
    {
        /* Round-to-nearest away from zero for non-negative Q30 products */
        return (int32_t)((prod + SC_Q15_ROUND) >> SC_Q15_SHIFT);
    }
    /* Symmetric round-to-nearest away from zero for negative Q30 products */
    return (int32_t)((prod - SC_Q15_ROUND) >> SC_Q15_SHIFT);
}

/**
 * @brief  Normalize a signed mechanical speed error [RPM] into Q15 [-32768 .. +32768].
 * @param[in] err_rpm  Speed error (target_rpm - meas_rpm) in mechanical RPM.
 * @return Normalized speed error in Q15 where SPEEDCTRL_MAX_RPM maps to 32768 (1.0).
 */
static inline int32_t SC_RpmErrToQ15(int32_t err_rpm)
{
    int64_t scaled = (int64_t)err_rpm * (int64_t)SC_Q15_SCALE;
    if (scaled >= 0)
    {
        /* Symmetric half-divisor rounding before integer division */
        return (int32_t)((scaled + ((int64_t)SPEEDCTRL_MAX_RPM / 2)) /
                         (int64_t)SPEEDCTRL_MAX_RPM);
    }
    return (int32_t)((scaled - ((int64_t)SPEEDCTRL_MAX_RPM / 2)) /
                     (int64_t)SPEEDCTRL_MAX_RPM);
}

/**
 * @brief  Convert a PWM duty command in permille [0 .. 1000] to normalized Q15 [0 .. 32768].
 * @param[in] duty_permille  Duty cycle in 0.1% increments (clamped to SPEEDCTRL_DUTY_MAX).
 * @return Equivalent duty command in Q15 format.
 */
static inline int32_t SC_DutyToQ15(uint16_t duty_permille)
{
    uint32_t d = (duty_permille > SPEEDCTRL_DUTY_MAX)
               ? (uint32_t)SPEEDCTRL_DUTY_MAX
               : (uint32_t)duty_permille;
    /* Add half of SPEEDCTRL_DUTY_MAX for nearest-integer rounding */
    return (int32_t)(((uint64_t)d * (uint64_t)SC_Q15_SCALE +
                      ((uint64_t)SPEEDCTRL_DUTY_MAX / 2ULL)) /
                     (uint64_t)SPEEDCTRL_DUTY_MAX);
}

/**
 * @brief  Convert a normalized Q15 controller output [0 .. 32768] to duty permille [0 .. 1000].
 * @param[in] u_q15  Signed Q15 control output (values outside [0, 32768] are clamped).
 * @return Clamped duty cycle in permille [SPEEDCTRL_DUTY_MIN .. SPEEDCTRL_DUTY_MAX].
 */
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
    /* Scale Q15 to permille with half-LSB rounding before right shift */
    duty = (uint32_t)(((uint64_t)(uint32_t)u_q15 * (uint64_t)SPEEDCTRL_DUTY_MAX +
                       (uint64_t)SC_Q15_ROUND) >> SC_Q15_SHIFT);
    if (duty > SPEEDCTRL_DUTY_MAX)
    {
        duty = SPEEDCTRL_DUTY_MAX;
    }
    return (uint16_t)duty;
}

/**
 * @brief  Down-scale a Q30 integrator accumulator value to Q15 with symmetric rounding.
 * @param[in] val_q30  Signed Q30 fixed-point value (product of Q15 gain and Q15 error).
 * @return Rounded Q15 representation of the accumulator.
 */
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
/** Singleton PI controller state owned by the App/SpeedController SW-C. */
static SpeedController_State_t g_speed_ctrl;

/* --------------------------------------------------------------------------
 * Pure Q15 PI Step with Conditional-Integration Anti-Windup
 * -------------------------------------------------------------------------- */

/**
 * @brief  Execute one deterministic Q15 PI control step with conditional-integration anti-windup.
 * @param[in,out] p_state     Pointer to controller state (gains read; accumulator and diagnostics updated).
 * @param[in]     target_rpm  Requested mechanical speed [RPM].
 * @param[in]     meas_rpm    Measured mechanical speed [RPM].
 * @param[in]     duty_min    Lower duty clamp in permille [0 .. 1000].
 * @param[in]     duty_max    Upper duty clamp in permille [0 .. 1000].
 * @return Saturated duty command in permille [duty_min .. duty_max], or SPEEDCTRL_DUTY_MIN if p_state is NULL.
 */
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

    /* Hard-clamp integrator accumulator to output bounds in Q30 so it cannot drift beyond [u_min, u_max] */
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

    /* Persist diagnostic telemetry and convert final saturated Q15 command to permille */
    p_state->last_error_rpm    = (int16_t)err_rpm;
    p_state->last_error_q15    = err_q15;
    p_state->saturated         = sat_flag;
    p_state->out_duty_permille = SC_Q15ToDuty(u_sat_q15);

    return p_state->out_duty_permille;
}

/* --------------------------------------------------------------------------
 * Public Calibration & Diagnostic Helpers
 * -------------------------------------------------------------------------- */

/**
 * @brief  Update proportional and integral Q15 gains at runtime (clamped non-negative).
 * @param[in] kp_q15     Proportional gain in Q15 (32768 = 1.0); negative values clamped to 0.
 * @param[in] ki_ts_q15  Discrete integral gain (Ki * Ts) in Q15; negative values clamped to 0.
 * @return None.
 */
void SpeedController_SetGains(int32_t kp_q15, int32_t ki_ts_q15)
{
    g_speed_ctrl.kp_q15    = (kp_q15    >= 0) ? kp_q15    : 0;
    g_speed_ctrl.ki_ts_q15 = (ki_ts_q15 >= 0) ? ki_ts_q15 : 0;
}

/**
 * @brief  Clear the PI integrator accumulator, error history, output duty, and saturation flag.
 * @return None.
 */
void SpeedController_Reset(void)
{
    g_speed_ctrl.i_acc_q30         = 0;
    g_speed_ctrl.last_error_q15    = 0;
    g_speed_ctrl.last_error_rpm    = 0;
    g_speed_ctrl.out_duty_permille = SPEEDCTRL_DUTY_MIN;
    g_speed_ctrl.saturated         = 0U;
}

/**
 * @brief  Copy the internal PI controller state snapshot for diagnostics or unit testing.
 * @param[out] p_out  Destination buffer to receive the state copy (ignored if NULL).
 * @return None.
 */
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

/**
 * @brief  AUTOSAR Init Runnable: load default Q15 gains, reset state, and publish safe RTE outputs.
 * @return None.
 */
FUNC(void, SpeedController_CODE) R_SpeedController_Init(void)
{
    g_speed_ctrl.kp_q15      = SPEEDCTRL_KP_Q15_DEFAULT;
    g_speed_ctrl.ki_ts_q15   = SPEEDCTRL_KI_TS_Q15_DEFAULT;
    g_speed_ctrl.initialized = 1U;
    SpeedController_Reset();

    /* Publish safe zero-duty defaults on all Provided Ports before cyclic execution starts */
    (void)Rte_Write_PP_MotorCmd_DutyPermille(SPEEDCTRL_DUTY_MIN);
    (void)Rte_Write_PP_MotorCmd_Direction(RTE_MOTOR_DIR_FORWARD);
    (void)Rte_Write_PP_SpeedCtrlDiag_ErrorRpm(0);
    (void)Rte_Write_PP_SpeedCtrlDiag_OutputDuty(SPEEDCTRL_DUTY_MIN);
    (void)Rte_Write_PP_SpeedCtrlDiag_Saturated(0U);
}

/**
 * @brief  AUTOSAR 5 ms Cyclic Runnable: execute state-aware Q15 speed PI control over RTE ports.
 * @return None.
 */
FUNC(void, SpeedController_CODE) R_SpeedController_Cyclic_5ms(void)
{
    uint16_t         target_rpm  = 0U;
    Rte_MotorDir_t   target_dir  = RTE_MOTOR_DIR_FORWARD;
    uint16_t         meas_rpm    = 0U;
    Rte_MotorState_t motor_state = RTE_MTR_STATE_STANDSTILL;
    uint16_t         duty_cmd    = SPEEDCTRL_DUTY_MIN;

    /* Lazy-init safeguard in case cyclic runnable is invoked before Rte_Start() */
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
        /* Zero target or fault/stall condition: clear integrator and command 0% duty */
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

        /* Preload Q30 integrator with ff_duty in Q15 shifted left by 15 for bumpless handoff */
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
