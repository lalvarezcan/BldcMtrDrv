/**
 * @file    Ports/ra4m1_fsp/ra_gen/hal_data.c
 * @brief   FSP peripheral configurations for Arduino UNO R4 Minima (RA4M1) +
 *          Infineon BLDC Shield TLE9563-3QX.
 */

#include "hal_data.h"
#include "vector_data.h"
#include "../../../Bsp/ra4m1_tle9563/Bsp_Ra4m1Pins.h"
#include <stddef.h>

/* --------------------------------------------------------------------------
 * IOPORT Instance
 * -------------------------------------------------------------------------- */
ioport_instance_ctrl_t g_ioport_ctrl;

const ioport_instance_t g_ioport =
{
    .p_api  = &g_ioport_on_ioport,
    .p_ctrl = &g_ioport_ctrl,
    .p_cfg  = &g_bsp_pin_cfg
};

/* --------------------------------------------------------------------------
 * ICU IRQ0: TLE9563 INTN on D2 (P105), active-low falling edge
 * -------------------------------------------------------------------------- */
icu_instance_ctrl_t g_external_irq_intn_ctrl;

const external_irq_cfg_t g_external_irq_intn_cfg =
{
    .channel       = 0U,
    .trigger       = EXTERNAL_IRQ_TRIG_FALLING,
    .filter_enable = true,
    .pclk_div      = EXTERNAL_IRQ_PCLK_DIV_BY_64,
    .p_callback    = intn_fault_callback,
    .p_context     = NULL,
    .p_extend      = NULL,
    .ipl           = (2U),
    .irq           = VECTOR_NUMBER_ICU_IRQ0
};

const external_irq_instance_t g_external_irq_intn =
{
    .p_ctrl = &g_external_irq_intn_ctrl,
    .p_cfg  = &g_external_irq_intn_cfg,
    .p_api  = &g_external_irq_on_icu
};

/* --------------------------------------------------------------------------
 * ADC0: 12-bit single-scan on AN022 (A5=CSO) and AN016 (P500=VIN/VBUS)
 * -------------------------------------------------------------------------- */
adc_instance_ctrl_t g_adc0_ctrl;

static const adc_extended_cfg_t g_adc0_cfg_extend =
{
    .add_average_count   = ADC_ADD_OFF,
    .clearing            = ADC_CLEAR_AFTER_READ_ON,
    .trigger_group_b     = ADC_TRIGGER_SYNC_ELC,
    .double_trigger_mode = ADC_DOUBLE_TRIGGER_DISABLED,
    .adc_vref_control    = ADC_VREF_CONTROL_AVCC0_AVSS0,
    .enable_adbuf        = 0U,
    .window_a_irq        = FSP_INVALID_VECTOR,
    .window_a_ipl        = BSP_IRQ_DISABLED,
    .window_b_irq        = FSP_INVALID_VECTOR,
    .window_b_ipl        = BSP_IRQ_DISABLED
};

const adc_cfg_t g_adc0_cfg =
{
    .unit             = 0U,
    .mode             = ADC_MODE_SINGLE_SCAN,
    .resolution       = ADC_RESOLUTION_12_BIT,
    .alignment        = ADC_ALIGNMENT_RIGHT,
    .trigger          = ADC_TRIGGER_SOFTWARE,
    .p_callback       = adc_callback,
    .p_context        = NULL,
    .p_extend         = &g_adc0_cfg_extend,
    .scan_end_irq     = VECTOR_NUMBER_ADC0_SCAN_END,
    .scan_end_ipl     = (3U),
    .scan_end_b_irq   = FSP_INVALID_VECTOR,
    .scan_end_b_ipl   = BSP_IRQ_DISABLED
};

const adc_channel_cfg_t g_adc0_channel_cfg =
{
    .scan_mask          = ((uint32_t)ADC_MASK_CHANNEL_22 | (uint32_t)ADC_MASK_CHANNEL_16),
    .scan_mask_group_b  = 0U,
    .priority_group_a   = ADC_GROUP_A_PRIORITY_OFF,
    .add_mask           = 0U,
    .sample_hold_mask   = 0U,
    .sample_hold_states = 24U,
    .p_window_cfg       = NULL
};

const adc_instance_t g_adc0 =
{
    .p_ctrl        = &g_adc0_ctrl,
    .p_cfg         = &g_adc0_cfg,
    .p_channel_cfg = &g_adc0_channel_cfg,
    .p_api         = &g_adc_on_adc
};

/* --------------------------------------------------------------------------
 * SPI1: TLE9563-3QX (Mode 1: CPOL=0, CPHA=1, LSB-first, 4 MHz, SW CSN on D8)
 *   PCLKA = 48 MHz -> spbr = 5, brdv = 0 => 48 MHz / (2 * (5 + 1)) = 4.0 MHz
 * -------------------------------------------------------------------------- */
spi_instance_ctrl_t g_spi1_ctrl;

static const spi_extended_cfg_t g_spi1_ext_cfg =
{
    .spi_clksyn         = SPI_SSL_MODE_CLK_SYN, /* 3-wire SPI + software CSN on D8 (P304) */
    .spi_comm           = SPI_COMMUNICATION_FULL_DUPLEX,
    .ssl_polarity       = SPI_SSLP_LOW,
    .ssl_select         = SPI_SSL_SELECT_SSL0,
    .mosi_idle          = SPI_MOSI_IDLE_VALUE_FIXING_DISABLE,
    .parity             = SPI_PARITY_MODE_DISABLE,
    .byte_swap          = SPI_BYTE_SWAP_DISABLE,
    .spck_div           = { .spbr = 5U, .brdv = 0U },
    .spck_delay         = SPI_DELAY_COUNT_1,
    .ssl_negation_delay = SPI_DELAY_COUNT_1,
    .next_access_delay  = SPI_DELAY_COUNT_1
};

const spi_cfg_t g_spi1_cfg =
{
    .channel        = 1U,
    .rxi_irq        = VECTOR_NUMBER_SPI1_RXI,
    .txi_irq        = VECTOR_NUMBER_SPI1_TXI,
    .tei_irq        = VECTOR_NUMBER_SPI1_TEI,
    .eri_irq        = VECTOR_NUMBER_SPI1_ERI,
    .rxi_ipl        = (5U),
    .txi_ipl        = (5U),
    .tei_ipl        = (5U),
    .eri_ipl        = (5U),
    .operating_mode = SPI_MODE_MASTER,
    .clk_phase      = SPI_CLK_PHASE_EDGE_EVEN,    /* CPHA = 1 (sample on falling edge) */
    .clk_polarity   = SPI_CLK_POLARITY_LOW,       /* CPOL = 0 (clock idle LOW)         */
    .mode_fault     = SPI_MODE_FAULT_ERROR_DISABLE,
    .bit_order      = SPI_BIT_ORDER_LSB_FIRST,    /* TLE9563 transmits LSB first       */
    .p_transfer_tx  = NULL,
    .p_transfer_rx  = NULL,
    .p_callback     = spi_callback,
    .p_context      = NULL,
    .p_extend       = &g_spi1_ext_cfg
};

const spi_instance_t g_spi1 =
{
    .p_ctrl = &g_spi1_ctrl,
    .p_cfg  = &g_spi1_cfg,
    .p_api  = &g_spi_on_spi
};

/* --------------------------------------------------------------------------
 * SCI1 UART: 115200 8N1 on SWD header (P501 TXD1, P502 RXD1)
 *   PCLKA = 48 MHz -> BGDM = 1, ABCS = 0, CKS = 0, BRR = 25 => 115384 bps (+0.16%)
 * -------------------------------------------------------------------------- */
sci_uart_instance_ctrl_t g_uart1_ctrl;

static baud_setting_t g_uart1_baud_setting =
{
    .semr_baudrate_bits_b.abcse = 0U,
    .semr_baudrate_bits_b.abcs  = 0U,
    .semr_baudrate_bits_b.bgdm  = 1U,
    .cks                        = 0U,
    .brr                        = 25U,
    .mddr                       = 255U,
    .semr_baudrate_bits_b.brme  = 0U
};

static const sci_uart_extended_cfg_t g_uart1_cfg_extend =
{
    .clock                = SCI_UART_CLOCK_INT,
    .rx_edge_start        = SCI_UART_START_BIT_FALLING_EDGE,
    .noise_cancel         = SCI_UART_NOISE_CANCELLATION_DISABLE,
    .rx_fifo_trigger      = SCI_UART_RX_FIFO_TRIGGER_MAX,
    .p_baud_setting       = &g_uart1_baud_setting,
    .flow_control         = SCI_UART_FLOW_CONTROL_RTS,
    .flow_control_pin     = (bsp_io_port_pin_t) UINT16_MAX,
    .rs485_setting        =
    {
        .enable           = SCI_UART_RS485_DISABLE,
        .polarity         = SCI_UART_RS485_DE_POLARITY_HIGH,
        .de_control_pin   = (bsp_io_port_pin_t) UINT16_MAX
    }
};

const uart_cfg_t g_uart1_cfg =
{
    .channel       = 1U,
    .data_bits     = UART_DATA_BITS_8,
    .parity        = UART_PARITY_OFF,
    .stop_bits     = UART_STOP_BITS_1,
    .p_callback    = uart_callback,
    .p_context     = NULL,
    .p_extend      = &g_uart1_cfg_extend,
    .p_transfer_tx = NULL,
    .p_transfer_rx = NULL,
    .rxi_ipl       = (6U),
    .txi_ipl       = (6U),
    .tei_ipl       = (6U),
    .eri_ipl       = (6U),
    .rxi_irq       = VECTOR_NUMBER_SCI1_RXI,
    .txi_irq       = VECTOR_NUMBER_SCI1_TXI,
    .tei_irq       = VECTOR_NUMBER_SCI1_TEI,
    .eri_irq       = VECTOR_NUMBER_SCI1_ERI
};

const uart_instance_t g_uart1 =
{
    .p_ctrl = &g_uart1_ctrl,
    .p_cfg  = &g_uart1_cfg,
    .p_api  = &g_uart_on_sci
};

/* --------------------------------------------------------------------------
 * WDT0: Register-start MCU Watchdog (~175 ms timeout on PCLKB = 24 MHz)
 * -------------------------------------------------------------------------- */
wdt_instance_ctrl_t g_wdt0_ctrl;

const wdt_cfg_t g_wdt0_cfg =
{
    .timeout             = WDT_TIMEOUT_16384,
    .clock_division      = WDT_CLOCK_DIVISION_256,
    .window_start        = WDT_WINDOW_START_100,
    .window_end          = WDT_WINDOW_END_0,
    .reset_control       = WDT_RESET_CONTROL_RESET,
    .stop_control        = WDT_STOP_CONTROL_ENABLE,
    .p_callback          = NULL
};

const wdt_instance_t g_wdt0 =
{
    .p_ctrl = &g_wdt0_ctrl,
    .p_cfg  = &g_wdt0_cfg,
    .p_api  = &g_wdt_on_wdt
};
