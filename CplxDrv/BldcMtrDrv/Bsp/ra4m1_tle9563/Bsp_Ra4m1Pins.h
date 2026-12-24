/**
 * @file    CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Pins.h
 * @brief   Board-specific pinout, clock, timer, ADC, SPI, and UART parameters
 *          for the Arduino UNO R4 Minima (Renesas RA4M1 R7FA4M1AB3CFM) mated
 *          with the Infineon BLDC Shield TLE9563-3QX.
 *          Strictly confined to Bsp/ and Ports/ra4m1_fsp/ (never in Core/).
 *
 * Arduino UNO R4 Minima <-> Infineon BLDC Shield TLE9563-3QX Signal Map:
 *  - D3  (P104 / GPT1 GTIOC1B) -> PWM1 (HS1, Phase U high-side)
 *  - D0  (P301 / GPT4 GTIOC4B) -> PWM6 (LS3, Phase W low-side)
 *  - D9  (P303 / GPT7 GTIOC7B) -> PWM3 (HS2, Phase V high-side)
 *  - D1  (P302 / GPT4 GTIOC4A) -> PWM4 (LS2, Phase V low-side)
 *  - D10 (P112 / GPT3 GTIOC3B) -> PWM5 (HS3, Phase W high-side)
 *  - D4  (P103 / GPT2 GTIOC2A) -> PWM2 (LS1, Phase U low-side)
 *  - D5  (P102 / GPIO input)   -> BEMF_U_IO (active-low LM339 comparator)
 *  - D6  (P106 / GPIO input)   -> BEMF_V_IO (active-low LM339 comparator)
 *  - D7  (P107 / GPIO input)   -> BEMF_W_IO (active-low LM339 comparator)
 *  - D2  (P105 / ICU IRQ0)     -> INTN (TLE9563 active-low open-drain fault)
 *  - D8  (P304 / GPIO output)  -> CSN  (SPI1 software chip-select, active-low)
 *  - D11 (P109 / SPI1 MOSIB)   -> SDI  (via 33R R41)
 *  - D12 (P110 / SPI1 MISOB)   -> SDO  (via 33R R42)
 *  - D13 (P111 / SPI1 RSPCKB)  -> CLK  (via 33R R43)
 *  - A5  (P100 / ADC0 AN022)   -> CSO  (TLE9563 Current Sense Amplifier output)
 *  - VIN (P500 / ADC0 AN016)   -> UNO R4 Minima onboard VIN divider (8.33x)
 *  - SWD Header TX/RX (P501/P502 / SCI1) -> Telemetry UART (115200 8N1)
 *  - SWD Debug (P108 SWDIO, P300 SWCLK)  -> Preserved untouched for E2 Lite
 */

#ifndef BSP_RA4M1_PINS_H
#define BSP_RA4M1_PINS_H

#include <stdint.h>

/* PWM & high-resolution CPU-tick timer timing (RA4M1 HOCO / PCLKD = 48 MHz).
 * Supported PWM carrier frequencies:
 *   - 16 kHz -> 48 MHz / (2 * 16000) = 1500 counts (exact 16000.0 Hz)
 *   - 20 kHz -> 48 MHz / (2 * 20000) = 1200 counts (exact 20000.0 Hz)
 *   - 24 kHz -> 48 MHz / (2 * 24000) = 1000 counts (exact 24000.0 Hz) */
#ifndef BSP_PWM_FREQ_HZ
#define BSP_PWM_FREQ_HZ             (16000U)
#endif
#if ((BSP_PWM_FREQ_HZ != 16000U) && (BSP_PWM_FREQ_HZ != 20000U) && (BSP_PWM_FREQ_HZ != 24000U))
#error "BSP_PWM_FREQ_HZ must be 16000U, 20000U, or 24000U"
#endif
#define BSP_PWM_DEAD_TIME_NS        (250U)
#define BSP_PWM_BLANK_DELAY_US      (2U)
#define BSP_PWM_TIMER_CLOCK_HZ      (48000000U)
#define BSP_PWM_PERIOD_COUNTS       (BSP_PWM_TIMER_CLOCK_HZ / (2U * BSP_PWM_FREQ_HZ))
#define BSP_TMR_TICK_FREQ_HZ        (48000000U)

/* Analog front-end & TLE9563-3QX BLDC Shield parameters (UNO R4 Minima 5 V):
 *   CSA calibration: I_mA = (V_cso_mV - VCC1/5 - Vos) * 1000 / (60 * 5 mOhm)
 *                         = (V_cso_mV - 1000) * 10 / 3 mA/mV (unidirectional, 300 mV/A).
 *   VBUS fallback:   V_bus_mV = (raw * 5000 / 4095) * (833 / 100)
 *                    => raw = 1819 yields ~18501 mV (18.5 V nominal). */
#define BSP_ADC_REF_MV              (5000)    /**< UNO R4 Minima AVCC0 = 5.0 V  */
#define BSP_ADC_COUNTS_MAX          (4095U)   /**< 12-bit ADC0 full-scale       */
#define BSP_ADC_CH_CSA              (22U)     /**< A5 = P100 = ADC0 AN022 (CSO) */
#define BSP_ADC_CH_VBUS             (16U)     /**< P500 = ADC0 AN016 (5V AVCC)  */
#define BSP_HAS_VBUS_ADC            (0U)      /**< TLE956x shield has no VBUS ADC pin (TLE9563 supervises VS internally) */
#define BSP_NOMINAL_VBUS_RAW        (1819U)   /**< 18.5 V nominal raw count when BSP_HAS_VBUS_ADC == 0 */
#define BSP_VBUS_DIV_NUM            (833U)    /**< UNO R4 Minima AVCC factor    */
#define BSP_VBUS_DIV_DEN            (100U)
#define BSP_TLE9563_VCC1_MV         (5000)    /**< TLE9563 5 V SBC rail (VCC1)  */
#define BSP_SHUNT_MOHM              (5)       /**< BLDC Shield R33 = 5 mOhm/2W  */
#define BSP_CSA_VOS_MV              (-10)     /**< Cancels ~-32 mA standstill CSA offset at 60 V/V */
#define BSP_CSA_INIT_GAIN_VV        (60U)     /**< 60 V/V CSA gain (300 mV/A) for high SNR at low current */

/* BEMF comparator polarity: match bldc-legacy CtnHwAb_getBemfPinLevel (non-inverted). */
#define BSP_BEMF_COMP_INVERTED      (0U)

/* GPIO pin mapping (RA4M1 port & pin indices for Arduino UNO R4 Minima) */
#define BSP_BEMF_XOR_PORT           (1U)  /**< D5 = P102 (fallback HW_XOR)      */
#define BSP_BEMF_XOR_PIN            (2U)
#define BSP_BEMF_COMP_A_PORT        (1U)  /**< D5 = P102 -> BEMF_U_IO           */
#define BSP_BEMF_COMP_A_PIN         (2U)
#define BSP_BEMF_COMP_B_PORT        (1U)  /**< D6 = P106 -> BEMF_V_IO           */
#define BSP_BEMF_COMP_B_PIN         (6U)
#define BSP_BEMF_COMP_C_PORT        (1U)  /**< D7 = P107 -> BEMF_W_IO           */
#define BSP_BEMF_COMP_C_PIN         (7U)
#define BSP_SPI_CS_PORT             (3U)  /**< D8 = P304 -> CSN (active-low)    */
#define BSP_SPI_CS_PIN              (4U)
#define BSP_INTN_PORT               (1U)  /**< D2 = P105 -> INTN (ICU IRQ0)     */
#define BSP_INTN_PIN                (5U)
#define BSP_GATEDRV_EN_PORT         (0U)  /**< P012 (onboard TX LED / unused)   */
#define BSP_GATEDRV_EN_PIN          (12U)

/* Non-blocking telemetry UART on SCI1 (SWD header P501 TXD1 / P502 RXD1) */
#define BSP_UART_BAUD_HZ            (115200U)
#define BSP_UART_TX_RING_SIZE       (128U)

/* SPI1 clock frequency for TLE9563-3QX (Mode 1, LSB-first, max 6.0 MHz) */
#define BSP_SPI_BITRATE_HZ          (4000000U)

#endif /* BSP_RA4M1_PINS_H */
