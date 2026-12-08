/**
 * @file    Ports/ra4m1_fsp/ra_gen/hal_data.h
 * @brief   FSP peripheral instance declarations for RA4M1 UNO R4 Minima port.
 */

#ifndef HAL_DATA_H_
#define HAL_DATA_H_

#include <stdint.h>
#include "bsp_api.h"
#include "common_data.h"
#include "r_adc.h"
#include "r_adc_api.h"
#include "r_sci_uart.h"
#include "r_uart_api.h"
#include "r_spi.h"
#include "r_spi_api.h"
#include "r_wdt.h"
#include "r_wdt_api.h"

FSP_HEADER

/* ADC0: AN022 (A5=CSO) + AN016 (P500=VIN/VBUS) */
extern adc_instance_ctrl_t      g_adc0_ctrl;
extern const adc_cfg_t          g_adc0_cfg;
extern const adc_channel_cfg_t  g_adc0_channel_cfg;
extern const adc_instance_t     g_adc0;

void adc_callback(adc_callback_args_t *p_args);

/* SPI1: TLE9563-3QX (D11 MOSIB, D12 MISOB, D13 RSPCKB, D8 SW CSN) */
extern spi_instance_ctrl_t      g_spi1_ctrl;
extern const spi_cfg_t          g_spi1_cfg;
extern const spi_instance_t     g_spi1;

void spi_callback(spi_callback_args_t *p_args);

/* SCI1 UART: Telemetry on SWD header (P501 TXD1, P502 RXD1, 115200 8N1) */
extern sci_uart_instance_ctrl_t g_uart1_ctrl;
extern const uart_cfg_t         g_uart1_cfg;
extern const uart_instance_t    g_uart1;

void uart_callback(uart_callback_args_t *p_args);

/* WDT0: Register-start MCU watchdog */
extern wdt_instance_ctrl_t      g_wdt0_ctrl;
extern const wdt_cfg_t          g_wdt0_cfg;
extern const wdt_instance_t     g_wdt0;

void hal_entry(void);

FSP_FOOTER

#endif /* HAL_DATA_H_ */
