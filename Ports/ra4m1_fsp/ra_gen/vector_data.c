/**
 * @file    Ports/ra4m1_fsp/ra_gen/vector_data.c
 * @brief   RA4M1 ICU application vector table and ELC event link table.
 */

#include "bsp_api.h"
#include "vector_data.h"

BSP_DONT_REMOVE const fsp_vector_t g_vector_table[BSP_ICU_VECTOR_MAX_ENTRIES] BSP_PLACE_IN_SECTION(BSP_SECTION_APPLICATION_VECTORS) =
{
    [0]  = gpt1_pwm_underflow_isr,     /* GPT1 COUNTER UNDERFLOW (16 kHz master PWM) */
    [1]  = gpt5_blanking_overflow_isr, /* GPT5 COUNTER OVERFLOW  (2 us ADC blanking) */
    [2]  = gpt0_comm_compare_a_isr,    /* GPT0 CAPTURE COMPARE A (commutation timer) */
    [3]  = adc_scan_end_isr,           /* ADC0 SCAN END          (CSO + VBUS EOC)    */
    [4]  = r_icu_isr,                  /* ICU IRQ0               (TLE9563 INTN D2)   */
    [5]  = spi_rxi_isr,                /* SPI1 RXI               (TLE9563 SPI RX)    */
    [6]  = spi_txi_isr,                /* SPI1 TXI               (TLE9563 SPI TX)    */
    [7]  = spi_tei_isr,                /* SPI1 TEI               (TLE9563 SPI End)   */
    [8]  = spi_eri_isr,                /* SPI1 ERI               (TLE9563 SPI Err)   */
    [9]  = sci_uart_rxi_isr,           /* SCI1 RXI               (Telemetry UART RX) */
    [10] = sci_uart_txi_isr,           /* SCI1 TXI               (Telemetry UART TX) */
    [11] = sci_uart_tei_isr,           /* SCI1 TEI               (Telemetry UART TE) */
    [12] = sci_uart_eri_isr,           /* SCI1 ERI               (Telemetry UART ER) */
};

const bsp_interrupt_event_t g_interrupt_event_link_select[BSP_ICU_VECTOR_MAX_ENTRIES] =
{
    [0]  = BSP_PRV_IELS_ENUM(EVENT_GPT1_COUNTER_UNDERFLOW),
    [1]  = BSP_PRV_IELS_ENUM(EVENT_GPT5_COUNTER_OVERFLOW),
    [2]  = BSP_PRV_IELS_ENUM(EVENT_GPT0_CAPTURE_COMPARE_A),
    [3]  = BSP_PRV_IELS_ENUM(EVENT_ADC0_SCAN_END),
    [4]  = BSP_PRV_IELS_ENUM(EVENT_ICU_IRQ0),
    [5]  = BSP_PRV_IELS_ENUM(EVENT_SPI1_RXI),
    [6]  = BSP_PRV_IELS_ENUM(EVENT_SPI1_TXI),
    [7]  = BSP_PRV_IELS_ENUM(EVENT_SPI1_TEI),
    [8]  = BSP_PRV_IELS_ENUM(EVENT_SPI1_ERI),
    [9]  = BSP_PRV_IELS_ENUM(EVENT_SCI1_RXI),
    [10] = BSP_PRV_IELS_ENUM(EVENT_SCI1_TXI),
    [11] = BSP_PRV_IELS_ENUM(EVENT_SCI1_TEI),
    [12] = BSP_PRV_IELS_ENUM(EVENT_SCI1_ERI),
};
