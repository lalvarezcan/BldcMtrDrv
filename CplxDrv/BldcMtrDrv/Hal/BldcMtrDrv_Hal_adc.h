/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_adc.h
 * @brief   Hardware-agnostic event-driven ADC interface.
 *          PWM underflow triggers hardware-delayed ADC conversion; the port
 *          invokes the registered EOC callback with fresh raw samples so Core
 *          never busy-waits inside an ISR.
 */

#ifndef INTERFACES_HAL_ADC_H
#define INTERFACES_HAL_ADC_H

#include "BldcMtrDrv_Hal_types.h"

/**
 * @brief  End-of-Conversion ISR callback signature.
 * @param  raw_current  Raw ADC count for phase/shunt current channel.
 * @param  raw_vbus     Raw ADC count for DC bus voltage channel.
 * @param  p_user_ctx   Opaque pointer supplied during registration.
 */
typedef void (*Hal_Adc_EocCb_t)(uint16_t raw_current,
                                uint16_t raw_vbus,
                                void *p_user_ctx);

/**
 * @brief  Initialize the ADC peripheral and hardware scan trigger path.
 */
Hal_Status_t BldcMtrDrv_Hal_Adc_Init(void);

/**
 * @brief  Register the callback invoked on ADC scan completion (ISR context).
 *         Inverts the dependency so Ports never hardcode Core function names.
 */
void BldcMtrDrv_Hal_Adc_RegisterEocCb(Hal_Adc_EocCb_t cb, void *p_user_ctx);

/**
 * @brief  Trigger a software ADC scan (used for diagnostics or targets
 *         without hardware PWM-to-ADC triggering).
 */
void BldcMtrDrv_Hal_Adc_TriggerScan(void);

#endif /* INTERFACES_HAL_ADC_H */
