/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_gpio.h
 * @brief   Hardware-agnostic GPIO, external fault IRQ, and BEMF XOR
 *          rising/falling edge capture interface.
 *          Uses opaque logical pin IDs mapped in Bsp/<board>/.
 */

#ifndef INTERFACES_HAL_GPIO_H
#define INTERFACES_HAL_GPIO_H

#include "BldcMtrDrv_Hal_types.h"

/**
 * @brief         External fault interrupt callback signature (ISR context).
 * @param[in,out] p_user_ctx  Opaque user pointer supplied at registration.
 */
typedef void (*Hal_Gpio_FaultCb_t)(void *p_user_ctx);

/**
 * @brief         BEMF XOR zero-crossing edge-capture callback signature (ISR context).
 * @param[in]     edge             Detected edge (HAL_GPIO_EDGE_RISING or FALLING).
 * @param[in]     timestamp_ticks  Free-running CPU/timer tick capture at edge instant.
 * @param[in,out] p_user_ctx       Opaque user pointer supplied at registration.
 */
typedef void (*Hal_Gpio_ZcCb_t)(Hal_Gpio_Edge_t edge,
                                uint32_t timestamp_ticks,
                                void *p_user_ctx);

/**
 * @brief  Initialize motor-control GPIO pins (inputs/outputs in safe default state).
 * @return HAL_OK on success, or HAL_ERR_HW on pin configuration failure.
 */
Hal_Status_t BldcMtrDrv_Hal_Gpio_Init(void);

/**
 * @brief     Read a logical GPIO input pin (ISR-safe, deterministic latency).
 * @param[in] pin  Logical GPIO pin identifier.
 * @return    0U for logic low, 1U for logic high.
 */
uint8_t BldcMtrDrv_Hal_Gpio_Read(Hal_PinId_t pin);

/**
 * @brief     Write a logical GPIO output pin.
 * @param[in] pin    Logical GPIO pin identifier.
 * @param[in] level  Output logic level (0 = low, non-zero = high).
 */
void BldcMtrDrv_Hal_Gpio_Write(Hal_PinId_t pin, uint8_t level);

/**
 * @brief     Register an external fault interrupt callback for a logical pin.
 * @param[in] pin         Logical fault input pin identifier.
 * @param[in] cb          Fault ISR callback function pointer (may be NULL to unregister).
 * @param[in] p_user_ctx  Opaque context pointer forwarded to @p cb.
 */
void BldcMtrDrv_Hal_Gpio_RegisterFaultCb(Hal_PinId_t pin,
                              Hal_Gpio_FaultCb_t cb,
                              void *p_user_ctx);

/**
 * @brief     Enable the external fault interrupt after system initialization.
 * @param[in] pin  Logical fault input pin identifier.
 */
void BldcMtrDrv_Hal_Gpio_EnableFaultIrq(Hal_PinId_t pin);

/**
 * @brief     Select BEMF sensing topology inside HAL:
 *            - HAL_BEMF_MODE_HW_XOR:      1-pin external physical XOR gate.
 *            - HAL_BEMF_MODE_SW_XOR_3PIN: 3 comparator pins (COMP_A/B/C) combined
 *              via software XOR (A ^ B ^ C) in HAL so Core receives identical
 *              alternating rising/falling ZC callbacks on HAL_PIN_BEMF_XOR.
 * @param[in] mode  Target BEMF sensing topology.
 */
void BldcMtrDrv_Hal_Gpio_SetBemfMode(Hal_BemfMode_t mode);

/**
 * @brief  Return the currently active HAL BEMF sensing topology mode.
 * @return Active Hal_BemfMode_t setting.
 */
Hal_BemfMode_t BldcMtrDrv_Hal_Gpio_GetBemfMode(void);

/**
 * @brief     Select BEMF digital pin sampling trigger inside HAL:
 *            - HAL_BEMF_SAMPLE_EXT_IRQ (default): external pin rising/falling IRQ.
 *            - HAL_BEMF_SAMPLE_PWM_16KHZ: synchronous pin read inside the 16 kHz
 *              master PWM period ISR (external pin IRQs remain masked).
 * @param[in] sample_mode  Target BEMF sampling trigger mode.
 */
void BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(Hal_BemfSampleMode_t sample_mode);

/**
 * @brief  Return the currently active HAL BEMF sampling trigger mode.
 * @return Active Hal_BemfSampleMode_t setting.
 */
Hal_BemfSampleMode_t BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(void);

/**
 * @brief     Register the BEMF XOR rising/falling edge capture callback.
 * @param[in] pin         Logical BEMF XOR pin identifier (HAL_PIN_BEMF_XOR).
 * @param[in] cb          Zero-crossing ISR callback function pointer.
 * @param[in] p_user_ctx  Opaque context pointer forwarded to @p cb.
 */
void BldcMtrDrv_Hal_Gpio_RegisterZcCb(Hal_PinId_t pin,
                           Hal_Gpio_ZcCb_t cb,
                           void *p_user_ctx);

/**
 * @brief     Enable edge capture interrupts (or synchronous ZC dispatch) on the BEMF XOR pin.
 * @param[in] pin  Logical BEMF XOR pin identifier.
 */
void BldcMtrDrv_Hal_Gpio_EnableZcIrq(Hal_PinId_t pin);

/**
 * @brief     Disable edge capture interrupts (or synchronous ZC dispatch) on the BEMF XOR pin.
 * @param[in] pin  Logical BEMF XOR pin identifier.
 */
void BldcMtrDrv_Hal_Gpio_DisableZcIrq(Hal_PinId_t pin);

/**
 * @brief  Notify HAL from inside a ZC callback that the sampled edge fell
 *         inside a post-commutation blanking or glitch window and was ignored,
 *         allowing synchronous 16 kHz PWM sampling to re-evaluate the pin
 *         state on the next PWM period instead of swallowing a persistent ZC.
 */
void BldcMtrDrv_Hal_Gpio_RejectZcEdge(void);

#endif /* INTERFACES_HAL_GPIO_H */
