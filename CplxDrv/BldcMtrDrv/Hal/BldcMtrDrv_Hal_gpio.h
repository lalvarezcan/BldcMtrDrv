/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_gpio.h
 * @brief   Hardware-agnostic GPIO, external fault IRQ, and BEMF XOR
 *          rising/falling edge capture interface.
 *          Uses opaque logical pin IDs mapped in Bsp/<board>/.
 */

#ifndef INTERFACES_HAL_GPIO_H
#define INTERFACES_HAL_GPIO_H

#include "BldcMtrDrv_Hal_types.h"

/** External fault interrupt callback signature (ISR context). */
typedef void (*Hal_Gpio_FaultCb_t)(void *p_user_ctx);

/**
 * @brief  BEMF XOR zero-crossing edge-capture callback signature (ISR context).
 * @param  edge             Detected edge (HAL_GPIO_EDGE_RISING or FALLING).
 * @param  timestamp_ticks  Free-running CPU/timer tick capture at edge instant.
 * @param  p_user_ctx       Opaque user pointer supplied at registration.
 */
typedef void (*Hal_Gpio_ZcCb_t)(Hal_Gpio_Edge_t edge,
                                uint32_t timestamp_ticks,
                                void *p_user_ctx);

/** Initialize motor-control GPIO pins (inputs/outputs in safe state). */
Hal_Status_t BldcMtrDrv_Hal_Gpio_Init(void);

/** Read a logical GPIO input pin (ISR-safe, deterministic latency). */
uint8_t BldcMtrDrv_Hal_Gpio_Read(Hal_PinId_t pin);

/** Write a logical GPIO output pin (0 = low, non-zero = high). */
void BldcMtrDrv_Hal_Gpio_Write(Hal_PinId_t pin, uint8_t level);

/** Register an external fault interrupt callback for a logical pin. */
void BldcMtrDrv_Hal_Gpio_RegisterFaultCb(Hal_PinId_t pin,
                              Hal_Gpio_FaultCb_t cb,
                              void *p_user_ctx);

/** Enable the external fault interrupt after system initialization. */
void BldcMtrDrv_Hal_Gpio_EnableFaultIrq(Hal_PinId_t pin);

/**
 * @brief  Select BEMF sensing topology inside HAL:
 *         - HAL_BEMF_MODE_HW_XOR:      1-pin external physical XOR gate.
 *         - HAL_BEMF_MODE_SW_XOR_3PIN: 3 comparator pins (COMP_A/B/C) combined
 *           via software XOR (A ^ B ^ C) in HAL so Core receives identical
 *           alternating rising/falling ZC callbacks on HAL_PIN_BEMF_XOR.
 */
void BldcMtrDrv_Hal_Gpio_SetBemfMode(Hal_BemfMode_t mode);

/** Return currently active HAL BEMF sensing mode. */
Hal_BemfMode_t BldcMtrDrv_Hal_Gpio_GetBemfMode(void);

/**
 * @brief  Select BEMF digital pin sampling trigger inside HAL:
 *         - HAL_BEMF_SAMPLE_EXT_IRQ (default): external pin rising/falling IRQ.
 *         - HAL_BEMF_SAMPLE_PWM_16KHZ: synchronous pin read inside the 16 kHz
 *           master PWM period ISR (external pin IRQs remain masked).
 */
void BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(Hal_BemfSampleMode_t sample_mode);

/** Return currently active HAL BEMF sampling trigger mode. */
Hal_BemfSampleMode_t BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(void);

/** Register the BEMF XOR rising/falling edge capture callback. */
void BldcMtrDrv_Hal_Gpio_RegisterZcCb(Hal_PinId_t pin,
                           Hal_Gpio_ZcCb_t cb,
                           void *p_user_ctx);

/** Enable/disable edge capture interrupts on the BEMF XOR input pin. */
void BldcMtrDrv_Hal_Gpio_EnableZcIrq(Hal_PinId_t pin);
void BldcMtrDrv_Hal_Gpio_DisableZcIrq(Hal_PinId_t pin);

/**
 * @brief  Notify HAL from inside a ZC callback that the sampled edge fell
 *         inside a post-commutation blanking or glitch window and was ignored,
 *         allowing synchronous 16 kHz PWM sampling to re-evaluate the pin
 *         state on the next PWM period instead of swallowing a persistent ZC.
 */
void BldcMtrDrv_Hal_Gpio_RejectZcEdge(void);

#endif /* INTERFACES_HAL_GPIO_H */
