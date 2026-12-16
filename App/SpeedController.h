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
    int64_t  i_acc_q30;         /**< Integrator accumulator in Q30 (Q15 * Q15)   */
    int32_t  last_error_q15;    /**< Last normalized speed error in Q15          */
    int16_t  last_error_rpm;    /**< Last speed error in mechanical RPM          */
    uint16_t out_duty_permille; /**< Last computed duty command [0..1000]        */
    uint8_t  saturated;         /**< 1 = output saturated (anti-windup active)   */
    uint8_t  initialized;       /**< 1 = R_SpeedController_Init() executed       */
} SpeedController_State_t;

/** Update PI gains (Q15 fixed-point) at runtime for calibration or testing. */
void SpeedController_SetGains(int32_t kp_q15, int32_t ki_ts_q15);

/** Reset PI integrator and saturation state cleanly. */
void SpeedController_Reset(void);

/** Read internal PI state snapshot (for unit tests / calibration). */
void SpeedController_GetState(SpeedController_State_t *p_out);

/**
 * @brief  Pure Q15 PI step helper (deterministic, zero side effects on RTE).
 *         Exposed so unit tests can directly verify Q15 scaling and anti-windup.
 */
uint16_t SpeedController_ComputePiStep(SpeedController_State_t *p_state,
                                       uint16_t target_rpm,
                                       uint16_t meas_rpm,
                                       uint16_t duty_min,
                                       uint16_t duty_max);

#endif /* APP_SPEEDCONTROLLER_H */
