/**
 * @file    CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/Bsp_NucleoG431Pins.h
 * @brief   Board-specific pinout, clock, timer, ADC, SPI, and UART parameters
 *          for STMicroelectronics NUCLEO-G431RB (STM32G431RBT6, 170 MHz)
 *          mated with an Infineon TLE9563-3QX BLDC shield or discrete 6-MOSFET stage.
 *          Strictly confined to Bsp/stm32g431rb/ and Bsw/stm32g431rb/ (never in Core/).
 *
 * NUCLEO-G431RB (MB1367 / UM2505) Signal Map:
 *  - TIM1 Advanced 6-PWM Complementary Outputs (AF6, 16 kHz center-aligned + hardware DT):
 *      * Phase A (U): HS1 = PA8  (D7,  TIM1_CH1),  LS1 = PB13 (CN10-30, TIM1_CH1N)
 *      * Phase B (V): HS2 = PA9  (D8,  TIM1_CH2),  LS2 = PB14 (CN10-28, TIM1_CH2N)
 *      * Phase C (W): HS3 = PA10 (D2,  TIM1_CH3),  LS3 = PB15 (CN10-26, TIM1_CH3N)
 *  - BEMF Zero-Crossing Comparators (distinct EXTI lines -> both EXT_IRQ & PWM_16KHZ):
 *      * BEMF_COMP_A / HW_XOR = PB4  (D5, EXTI4)
 *      * BEMF_COMP_B          = PB10 (D6, EXTI10)
 *      * BEMF_COMP_C          = PB5  (D4, EXTI5)
 *  - Gate Driver / SBC Control & SPI1 (Mode 1, LSB-first, 2.66 MHz):
 *      * INTN Fault  = PC7 (D9, EXTI7 falling-edge)
 *      * GATEDRV_EN  = PC6 (CN10-4, GPIO output)
 *      * SPI1 CSN    = PB6 (D10, software GPIO chip-select, active-low)
 *      * SPI1 SCK    = PA5 (D13, AF5)
 *      * SPI1 MISO   = PA6 (D12, AF5)
 *      * SPI1 MOSI   = PA7 (D11, AF5)
 *  - Analog Front-End (ADC1, 12-bit, VREF+ = 3.3 V):
 *      * CSA (CSO)   = PC0 (A5, ADC1_IN6)
 *      * VBUS sense  = PC1 (A4, ADC1_IN7)
 *  - Timers:
 *      * TIM2 (32-bit): Free-running 170 MHz CPU-tick counter + CCR1 commutation countdown
 *      * SysTick:       1 ms periodic OS tick (Os_Port_StartTick1ms)
 *  - Telemetry UART:
 *      * USART2 (ST-LINK VCP): PA2 (TX, AF7) / PA3 (RX, AF7), 115200 8N1
 *  - Debug SWD:
 *      * PA13 (SWDIO) / PA14 (SWCLK) preserved untouched for ST-LINK/V3E
 */

#ifndef BSP_NUCLEO_G431_PINS_H
#define BSP_NUCLEO_G431_PINS_H

#include <stdint.h>

/* Core & peripheral clock frequencies (STM32G431RB PLL from HSI16).
 * Supported PWM carrier frequencies (center-aligned TIM1 @ 170 MHz):
 *   - 16 kHz -> 170 MHz / (2 * 16000) = 5312 counts (16001.5 Hz)
 *   - 20 kHz -> 170 MHz / (2 * 20000) = 4250 counts (exact 20000.0 Hz)
 *   - 24 kHz -> 170 MHz / (2 * 24000) = 3541 counts (24004.5 Hz) */
#define BSP_SYSCLK_HZ               (170000000U)
#ifndef BSP_PWM_FREQ_HZ
#define BSP_PWM_FREQ_HZ             (16000U)
#endif
#if ((BSP_PWM_FREQ_HZ != 16000U) && (BSP_PWM_FREQ_HZ != 20000U) && (BSP_PWM_FREQ_HZ != 24000U))
#error "BSP_PWM_FREQ_HZ must be 16000U, 20000U, or 24000U"
#endif
#define BSP_PWM_DEAD_TIME_NS        (250U)
#define BSP_PWM_PERIOD_COUNTS       (BSP_SYSCLK_HZ / (2U * BSP_PWM_FREQ_HZ))
#define BSP_TMR_TICK_FREQ_HZ        (170000000U)

/* Analog front-end & Gate Driver / TLE9563 parameters (NUCLEO-G431RB 3.3 V ADC):
 *   CSA calibration: I_mA = (V_cso_mV - VCC1/5 - Vos) * 1000 / (60 * 5 mOhm)
 *                         = (V_cso_mV - 1000) * 10 / 3 mA/mV (unidirectional, 300 mV/A).
 *   VBUS scaling:    V_bus_mV = (raw * 3300 / 4095) * (11 / 1)
 *                    => raw = 2087 yields ~18499 mV (~18.5 V nominal). */
#define BSP_ADC_REF_MV              (3300)     /**< NUCLEO-G431RB VDDA/VREF+ = 3.3 V  */
#define BSP_ADC_COUNTS_MAX          (4095U)    /**< 12-bit ADC1 full-scale            */
#define BSP_ADC_CH_CSA              (6U)       /**< PC0 (A5) = ADC1_IN6 (CSO)         */
#define BSP_ADC_CH_VBUS             (7U)       /**< PC1 (A4) = ADC1_IN7 (VBUS)        */
#define BSP_HAS_VBUS_ADC            (0U)       /**< 0 when TLE956x shield has no VBUS ADC pin */
#define BSP_NOMINAL_VBUS_RAW        (2087U)    /**< ~18.5 V nominal raw count @ 3.3 V / 11x   */
#define BSP_VBUS_DIV_NUM            (11U)      /**< External VBUS divider ratio 11:1  */
#define BSP_VBUS_DIV_DEN            (1U)
#define BSP_TLE9563_VCC1_MV         (5000)     /**< TLE9563 5 V SBC rail (VCC1)       */
#define BSP_SHUNT_MOHM              (5)        /**< 5 mOhm current-sense shunt        */
#define BSP_CSA_VOS_MV              (0)
#define BSP_CSA_INIT_GAIN_VV        (60U)      /**< 60 V/V CSA gain (300 mV/A) for high SNR at low current */

/* BEMF comparator polarity (non-inverted) */
#define BSP_BEMF_COMP_INVERTED      (0U)

/* Logical port indices: 0 = GPIOA, 1 = GPIOB, 2 = GPIOC */
#define BSP_PORT_A                  (0U)
#define BSP_PORT_B                  (1U)
#define BSP_PORT_C                  (2U)

/* GPIO pin mapping on NUCLEO-G431RB */
#define BSP_BEMF_XOR_PORT           BSP_PORT_B /**< D5 = PB4 (EXTI4)                  */
#define BSP_BEMF_XOR_PIN            (4U)
#define BSP_BEMF_COMP_A_PORT        BSP_PORT_B /**< D5 = PB4 (EXTI4) -> BEMF_U        */
#define BSP_BEMF_COMP_A_PIN         (4U)
#define BSP_BEMF_COMP_B_PORT        BSP_PORT_B /**< D6 = PB10 (EXTI10) -> BEMF_V      */
#define BSP_BEMF_COMP_B_PIN         (10U)
#define BSP_BEMF_COMP_C_PORT        BSP_PORT_B /**< D4 = PB5 (EXTI5) -> BEMF_W        */
#define BSP_BEMF_COMP_C_PIN         (5U)
#define BSP_SPI_CS_PORT             BSP_PORT_B /**< D10 = PB6 -> CSN (active-low)     */
#define BSP_SPI_CS_PIN              (6U)
#define BSP_INTN_PORT               BSP_PORT_C /**< D9 = PC7 (EXTI7) -> INTN fault    */
#define BSP_INTN_PIN                (7U)
#define BSP_GATEDRV_EN_PORT         BSP_PORT_C /**< CN10-4 = PC6 -> GateDrv EN        */
#define BSP_GATEDRV_EN_PIN          (6U)

/* Non-blocking telemetry UART on USART2 (ST-LINK VCP: PA2 TX / PA3 RX) */
#define BSP_UART_BAUD_HZ            (115200U)
#define BSP_UART_TX_RING_SIZE       (128U)

#endif /* BSP_NUCLEO_G431_PINS_H */
