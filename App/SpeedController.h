/**
 * @file    App/SpeedController.h
 * @brief   Public diagnostic & calibration API for the App/ Q15 PI mechanical
 *          speed controller. Normal runtime communication occurs exclusively
 *          through Rte/Rte_SpeedController.h.
 */

#ifndef APP_SPEEDCONTROLLER_H
#define APP_SPEEDCONTROLLER_H

#include <stdint.h>

/** Pure integer / Q15 PI controller internal state snapshot. */
typedef struct
{
    int32_t  kp_q15;            /**< Proportional gain in Q15 (32768 = 1.0)      */
    int32_t  ki_ts_q15;         /**< Integral gain * Ts in Q15                   */
    int32_t  b_q15;             /**< 2-DOF setpoint weight b in Q15 (0..32768)   */
    int64_t  i_acc_q30;         /**< Integrator accumulator in Q30 (Q15 * Q15)   */
    int32_t  last_error_q15;    /**< Last normalized speed error in Q15          */
    int16_t  last_error_rpm;    /**< Last speed error in mechanical RPM          */
    uint16_t out_duty_permille; /**< Last computed duty command [0..1000]        */
    uint16_t ramped_target_rpm; /**< Slew-limited speed reference [RPM]          */
    uint8_t  saturated;         /**< 1 = output saturated (anti-windup active)   */
    uint8_t  was_running;       /**< 1 = previous 5 ms tick was in RUNNING       */
    uint8_t  use_2dof;          /**< 1 = apply b_q15 setpoint weighting on P     */
    uint8_t  initialized;       /**< 1 = R_SpeedController_Init() executed       */
} SpeedController_State_t;

/**
 * @brief  Update PI gains (Q15 fixed-point) at runtime for calibration or testing.
 * @param[in] kp_q15     Proportional gain in Q15 (32768 = 1.0); negative values clamped to 0.
 * @param[in] ki_ts_q15  Discrete integral gain (Ki * Ts) in Q15; negative values clamped to 0.
 * @return None.
 */
void SpeedController_SetGains(int32_t kp_q15, int32_t ki_ts_q15);

/**
 * @brief  Reset PI integrator accumulator, error history, output duty, and saturation state.
 * @return None.
 */
void SpeedController_Reset(void);

/**
 * @brief  Read internal PI state snapshot (for unit tests and calibration).
 * @param[out] p_out  Destination pointer to receive the state snapshot (ignored if NULL).
 * @return None.
 */
void SpeedController_GetState(SpeedController_State_t *p_out);

/**
 * @brief  Pure Q15 PI step helper (deterministic, zero side effects on RTE).
 *         Exposed so unit tests can directly verify Q15 scaling and anti-windup.
 * @param[in,out] p_state     Pointer to controller state updated in place.
 * @param[in]     target_rpm  Target mechanical speed [RPM].
 * @param[in]     meas_rpm    Measured mechanical speed [RPM].
 * @param[in]     duty_min    Lower duty output limit in permille [0 .. 1000].
 * @param[in]     duty_max    Upper duty output limit in permille [0 .. 1000].
 * @return Saturated duty command in permille [duty_min .. duty_max], or SPEEDCTRL_DUTY_MIN if p_state is NULL.
 */
uint16_t SpeedController_ComputePiStep(SpeedController_State_t *p_state,
                                       uint16_t target_rpm,
                                       uint16_t meas_rpm,
                                       uint16_t duty_min,
                                       uint16_t duty_max);

#endif /* APP_SPEEDCONTROLLER_H */
