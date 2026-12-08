/**
 * @file    Ports/ra4m1_fsp/ra_gen/vector_data.h
 * @brief   RA4M1 ICU IELSR interrupt vector table definitions for BldcMtrDrv.
 */

#ifndef VECTOR_DATA_H
#define VECTOR_DATA_H

#include "bsp_api.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef VECTOR_DATA_IRQ_COUNT
#define VECTOR_DATA_IRQ_COUNT    (13)
#endif

/* ISR prototypes */
void gpt1_pwm_underflow_isr(void);
void gpt5_blanking_overflow_isr(void);
void gpt0_comm_compare_a_isr(void);
void adc_scan_end_isr(void);
void r_icu_isr(void);
void spi_rxi_isr(void);
void spi_txi_isr(void);
void spi_tei_isr(void);
void spi_eri_isr(void);
void sci_uart_rxi_isr(void);
void sci_uart_txi_isr(void);
void sci_uart_tei_isr(void);
void sci_uart_eri_isr(void);

/* Vector table slot allocations (IELSR0..IELSR12) */
#define VECTOR_NUMBER_GPT1_COUNTER_UNDERFLOW  ((IRQn_Type) 0)
#define GPT1_COUNTER_UNDERFLOW_IRQn           ((IRQn_Type) 0)

#define VECTOR_NUMBER_GPT5_COUNTER_OVERFLOW   ((IRQn_Type) 1)
#define GPT5_COUNTER_OVERFLOW_IRQn            ((IRQn_Type) 1)

#define VECTOR_NUMBER_GPT0_CAPTURE_COMPARE_A  ((IRQn_Type) 2)
#define GPT0_CAPTURE_COMPARE_A_IRQn           ((IRQn_Type) 2)

#define VECTOR_NUMBER_ADC0_SCAN_END           ((IRQn_Type) 3)
#define ADC0_SCAN_END_IRQn                    ((IRQn_Type) 3)

#define VECTOR_NUMBER_ICU_IRQ0                ((IRQn_Type) 4)
#define ICU_IRQ0_IRQn                         ((IRQn_Type) 4)

#define VECTOR_NUMBER_SPI1_RXI                ((IRQn_Type) 5)
#define SPI1_RXI_IRQn                         ((IRQn_Type) 5)

#define VECTOR_NUMBER_SPI1_TXI                ((IRQn_Type) 6)
#define SPI1_TXI_IRQn                         ((IRQn_Type) 6)

#define VECTOR_NUMBER_SPI1_TEI                ((IRQn_Type) 7)
#define SPI1_TEI_IRQn                         ((IRQn_Type) 7)

#define VECTOR_NUMBER_SPI1_ERI                ((IRQn_Type) 8)
#define SPI1_ERI_IRQn                         ((IRQn_Type) 8)

#define VECTOR_NUMBER_SCI1_RXI                ((IRQn_Type) 9)
#define SCI1_RXI_IRQn                         ((IRQn_Type) 9)

#define VECTOR_NUMBER_SCI1_TXI                ((IRQn_Type) 10)
#define SCI1_TXI_IRQn                         ((IRQn_Type) 10)

#define VECTOR_NUMBER_SCI1_TEI                ((IRQn_Type) 11)
#define SCI1_TEI_IRQn                         ((IRQn_Type) 11)

#define VECTOR_NUMBER_SCI1_ERI                ((IRQn_Type) 12)
#define SCI1_ERI_IRQn                         ((IRQn_Type) 12)

#ifdef __cplusplus
}
#endif

#endif /* VECTOR_DATA_H */
