/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_types.h
 * @brief   Common hardware-agnostic types, status codes, opaque logical IDs,
 *          and generic analog sensor calibration structure.
 *          Pure ISO C99, integer/Q15-only, zero MCU or SBC dependencies.
 */

#ifndef INTERFACES_HAL_TYPES_H
#define INTERFACES_HAL_TYPES_H

#include <stdint.h>

/** Maximum normalized PWM duty cycle (1000 = 100.0%, 0.1% resolution). */
#define HAL_PWM_DUTY_MAX    (1000U)

/** Generic operation status codes returned across HAL, Drivers, and Core. */
typedef enum
{
    HAL_OK              = 0,
    HAL_ERR_PARAM       = 1,
    HAL_ERR_BUSY        = 2,
    HAL_ERR_TIMEOUT     = 3,
    HAL_ERR_HW          = 4,
    HAL_ERR_UNSUPPORTED = 5
} Hal_Status_t;

/** Logical 3-phase PWM channel identifiers. */
typedef enum
{
    HAL_PWM_PHASE_A     = 0,
    HAL_PWM_PHASE_B     = 1,
    HAL_PWM_PHASE_C     = 2,
    HAL_PWM_PHASE_COUNT = 3
} Hal_PwmPhase_t;

/** Supported master PWM carrier frequencies in Hz. */
typedef enum
{
    HAL_PWM_FREQ_16KHZ = 16000U, /**< 16 kHz PWM carrier (62.5 us period, default) */
    HAL_PWM_FREQ_20KHZ = 20000U, /**< 20 kHz PWM carrier (50.0 us period)          */
    HAL_PWM_FREQ_24KHZ = 24000U  /**< 24 kHz PWM carrier (41.67 us period)         */
} Hal_PwmFreq_t;

/** PWM modulation interface mode between MCU and Gate Driver / SBC. */
typedef enum
{
    HAL_PWM_MODE_6PWM = 0,  /**< Default: 6 independent HS/LS signals (Trapezoidal) */
    HAL_PWM_MODE_3PWM = 1   /**< 3 PWM signals; SBC generates complementary HS/LS (FOC) */
} Hal_PwmMode_t;

/** Operating state of a single half-bridge leg (HS + LS MOSFET pair). */
typedef enum
{
    HAL_HB_FLOAT = 0,  /**< Tri-state: HS OFF, LS OFF (floating BEMF sense leg)       */
    HAL_HB_PWM   = 1,  /**< Complementary PWM: HS = duty, LS = (1000-duty) + deadtime */
    HAL_HB_LOW   = 2,  /**< GND mode: HS OFF, LS ON continuously (return path)        */
    HAL_HB_HIGH  = 3   /**< High clamp: HS ON continuously, LS OFF                    */
} Hal_HalfBridgeMode_t;

/** Digital signal edge type for BEMF XOR zero-crossing capture. */
typedef enum
{
    HAL_GPIO_EDGE_FALLING = 0,
    HAL_GPIO_EDGE_RISING  = 1,
    HAL_GPIO_EDGE_BOTH    = 2
} Hal_Gpio_Edge_t;

/** BEMF zero-crossing sensing mode selected in HAL/BSP (transparent to Core). */
typedef enum
{
    HAL_BEMF_MODE_HW_XOR      = 0,  /**< Single pin from external physical XOR gate */
    HAL_BEMF_MODE_SW_XOR_3PIN = 1   /**< 3 comparator pins combined via SW XOR in HAL */
} Hal_BemfMode_t;

/**
 * @brief  BEMF digital pin sampling trigger mode selected in HAL/BSP
 *         (transparent to Core; both modes invoke identical Hal_Gpio_ZcCb_t).
 */
typedef enum
{
    HAL_BEMF_SAMPLE_EXT_IRQ   = 0,  /**< Asynchronous external GPIO edge IRQ (default) */
    HAL_BEMF_SAMPLE_PWM_16KHZ = 1   /**< Synchronous pin sampling in 16 kHz PWM ISR    */
} Hal_BemfSampleMode_t;

/** Opaque logical GPIO pin identifiers (mapped to physical pins in Bsp/). */
typedef enum
{
    HAL_PIN_BEMF_XOR      = 0,  /**< Virtual/physical BEMF XOR signal (1-pin HW or SW XOR) */
    HAL_PIN_BEMF_COMP_A   = 1,  /**< Phase A BEMF comparator digital output (SW XOR mode)  */
    HAL_PIN_BEMF_COMP_B   = 2,  /**< Phase B BEMF comparator digital output (SW XOR mode)  */
    HAL_PIN_BEMF_COMP_C   = 3,  /**< Phase C BEMF comparator digital output (SW XOR mode)  */
    HAL_PIN_SPI_CS        = 4,  /**< SBC / Gate-driver SPI chip-select                     */
    HAL_PIN_GATEDRV_FAULT = 5,  /**< External SBC / Gate-driver fault input (INTN)         */
    HAL_PIN_GATEDRV_EN    = 6,  /**< Power-stage enable output (discrete/ECU)              */
    HAL_PIN_COUNT         = 7
} Hal_PinId_t;

/** Logical ADC channel identifiers. */
typedef enum
{
    HAL_ADC_CH_CURRENT = 0,
    HAL_ADC_CH_VBUS    = 1,
    HAL_ADC_CH_COUNT   = 2
} Hal_AdcCh_t;

/** Logical SPI bus/device identifiers. */
typedef enum
{
    HAL_SPI_DEV_GATEDRV = 0,
    HAL_SPI_DEV_COUNT   = 1
} Hal_SpiDev_t;

/** Logical UART port identifiers. */
typedef enum
{
    HAL_UART_PORT_TELEMETRY = 0,
    HAL_UART_PORT_COUNT     = 1
} Hal_UartPort_t;

/**
 * @brief  Hardware-agnostic linear integer calibration for current & VBUS sensing.
 */
typedef struct
{
    int32_t  vadc_ref_mV;        /**< MCU ADC reference voltage in mV (e.g. 3300)    */
    uint16_t adc_counts_max;     /**< ADC full-scale raw count (e.g. 4095 for 12-bit)*/
    int32_t  current_vref_mV;    /**< Zero-current bias voltage in mV                */
    int32_t  current_vos_mV;     /**< Signed sensor input offset in mV               */
    int32_t  current_scale_num;  /**< Numerator converting mV diff to mA (e.g. 1000) */
    int32_t  current_scale_den;  /**< Denominator (e.g. gain_vv * shunt_mOhm)        */
    uint32_t vbus_div_num;       /**< VBUS resistor divider numerator (e.g. 11)      */
    uint32_t vbus_div_den;       /**< VBUS resistor divider denominator (e.g. 1)     */
} Sense_Cal_t;

#endif /* INTERFACES_HAL_TYPES_H */
