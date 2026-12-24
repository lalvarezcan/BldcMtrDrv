/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_pwm.h
 * @brief   Hardware-agnostic 3-phase half-bridge PWM interface supporting
 *          selectable 6-PWM (default trapezoidal) and 3-PWM (future FOC) modes,
 *          complementary HS/LS switching, and configurable hardware dead-time.
 */

#ifndef INTERFACES_HAL_PWM_H
#define INTERFACES_HAL_PWM_H

#include "BldcMtrDrv_Hal_types.h"

/**
 * @brief  Initialize 3-phase PWM channels and hardware trigger to ADC. Outputs start off.
 * @return HAL_OK on success, or HAL_ERR_HW on timer/PWM peripheral failure.
 */
Hal_Status_t BldcMtrDrv_Hal_Pwm_Init(void);

/**
 * @brief     Configure PWM interface mode (HAL_PWM_MODE_6PWM default or HAL_PWM_MODE_3PWM).
 * @param[in] mode  Target PWM modulation mode.
 * @return    HAL_OK on success, or HAL_ERR_UNSUPPORTED if the port does not support @p mode.
 */
Hal_Status_t BldcMtrDrv_Hal_Pwm_SetMode(Hal_PwmMode_t mode);

/**
 * @brief  Return the currently configured PWM interface mode.
 * @return Active Hal_PwmMode_t value.
 */
Hal_PwmMode_t BldcMtrDrv_Hal_Pwm_GetMode(void);

/**
 * @brief     Configure the master PWM carrier frequency.
 *            Supported options: HAL_PWM_FREQ_16KHZ (16000 Hz),
 *            HAL_PWM_FREQ_20KHZ (20000 Hz), and HAL_PWM_FREQ_24KHZ (24000 Hz).
 * @param[in] freq_hz  Target PWM carrier frequency in Hz.
 * @return    HAL_OK on success, or HAL_ERR_PARAM if @p freq_hz is not supported.
 */
Hal_Status_t BldcMtrDrv_Hal_Pwm_SetFreqHz(uint32_t freq_hz);

/**
 * @brief  Return the active master PWM carrier frequency in Hz.
 * @return Active PWM carrier frequency (16000, 20000, or 24000 Hz).
 */
uint32_t BldcMtrDrv_Hal_Pwm_GetFreqHz(void);

/**
 * @brief     Configure hardware dead-time inserted between complementary HS and LS edges.
 * @param[in] dead_time_ns  Desired dead-time duration in nanoseconds.
 */
void BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(uint32_t dead_time_ns);

/**
 * @brief  Return the active hardware dead-time duration.
 * @return Configured dead-time in nanoseconds.
 */
uint32_t BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(void);

/**
 * @brief     Command a single half-bridge leg into FLOAT, complementary PWM,
 *            LOW (GND), or HIGH mode.
 *            In HAL_HB_PWM mode, HS switches at @p duty_permille (0..1000) and LS
 *            switches with the complementary inverted duty cycle with dead-time.
 * @param[in] phase          Target 3-phase leg identifier (A, B, or C).
 * @param[in] hb_mode        Target half-bridge operating state.
 * @param[in] duty_permille  PWM duty cycle in permille (0..1000, used in HAL_HB_PWM).
 */
void BldcMtrDrv_Hal_Pwm_SetHalfBridge(Hal_PwmPhase_t phase,
                           Hal_HalfBridgeMode_t hb_mode,
                           uint16_t duty_permille);

/**
 * @brief     Update the PWM duty cycle of a single phase leg directly.
 * @param[in] phase          Target 3-phase leg identifier (A, B, or C).
 * @param[in] duty_permille  PWM duty cycle in permille (0..1000).
 */
void BldcMtrDrv_Hal_Pwm_SetDuty(Hal_PwmPhase_t phase, uint16_t duty_permille);

/**
 * @brief     Enable PWM output on a single phase leg.
 * @param[in] phase  Target 3-phase leg identifier (A, B, or C).
 */
void BldcMtrDrv_Hal_Pwm_Enable(Hal_PwmPhase_t phase);

/**
 * @brief     Disable (tri-state) PWM output on a single phase leg.
 * @param[in] phase  Target 3-phase leg identifier (A, B, or C).
 */
void BldcMtrDrv_Hal_Pwm_Disable(Hal_PwmPhase_t phase);

/**
 * @brief  Immediately force all six MOSFET gate outputs OFF (ISR-safe).
 */
void BldcMtrDrv_Hal_Pwm_AllOff(void);

#endif /* INTERFACES_HAL_PWM_H */
