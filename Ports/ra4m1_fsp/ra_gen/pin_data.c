/**
 * @file    Ports/ra4m1_fsp/ra_gen/pin_data.c
 * @brief   RA4M1 IOPORT pin muxing for Arduino UNO R4 Minima + Infineon
 *          BLDC Shield TLE9563-3QX.
 *
 * IMPORTANT: P108 (SWDIO) and P300 (SWCLK) are intentionally NOT listed here
 * so their reset SWD peripheral state is preserved for Renesas E2 Lite.
 */

#include "bsp_api.h"
#include "r_ioport_api.h"

const ioport_pin_cfg_t g_bsp_pin_cfg_data[] =
{
    /* ---- 6-PWM Gate-Driver Outputs (TLE9563-3QX) ---- */
    /* D3  = P104 -> PWM1 (HS1 / Phase U) = GPT1 GTIOC1B */
    {
        .pin     = BSP_IO_PORT_01_PIN_04,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_GPT1)
    },
    /* D0  = P301 -> PWM2 (LS1 / Phase U) = GPT4 GTIOC4B */
    {
        .pin     = BSP_IO_PORT_03_PIN_01,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_GPT1)
    },
    /* D9  = P303 -> PWM3 (HS2 / Phase V) = GPT7 GTIOC7B */
    {
        .pin     = BSP_IO_PORT_03_PIN_03,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_GPT1)
    },
    /* D1  = P302 -> PWM4 (LS2 / Phase V) = GPT4 GTIOC4A */
    {
        .pin     = BSP_IO_PORT_03_PIN_02,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_GPT1)
    },
    /* D10 = P112 -> PWM5 (HS3 / Phase W) = GPT3 GTIOC3B */
    {
        .pin     = BSP_IO_PORT_01_PIN_12,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_GPT1)
    },
    /* D4  = P103 -> PWM6 (LS3 / Phase W) = GPT2 GTIOC2A */
    {
        .pin     = BSP_IO_PORT_01_PIN_03,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_GPT1)
    },

    /* ---- 3-Phase BEMF Comparator Digital Inputs (LM339QT open-drain + 10k pull-up) ---- */
    /* D5  = P102 -> BEMF_U_IO */
    {
        .pin     = BSP_IO_PORT_01_PIN_02,
        .pin_cfg = ((uint32_t) IOPORT_CFG_PORT_DIRECTION_INPUT)
    },
    /* D6  = P106 -> BEMF_V_IO */
    {
        .pin     = BSP_IO_PORT_01_PIN_06,
        .pin_cfg = ((uint32_t) IOPORT_CFG_PORT_DIRECTION_INPUT)
    },
    /* D7  = P107 -> BEMF_W_IO */
    {
        .pin     = BSP_IO_PORT_01_PIN_07,
        .pin_cfg = ((uint32_t) IOPORT_CFG_PORT_DIRECTION_INPUT)
    },

    /* ---- TLE9563-3QX Fault Interrupt Input ---- */
    /* D2  = P105 -> INTN (ICU IRQ0, active-low open-drain, pull-up enabled) */
    {
        .pin     = BSP_IO_PORT_01_PIN_05,
        .pin_cfg = ((uint32_t) IOPORT_CFG_IRQ_ENABLE |
                    (uint32_t) IOPORT_CFG_PULLUP_ENABLE |
                    (uint32_t) IOPORT_CFG_PORT_DIRECTION_INPUT)
    },

    /* ---- TLE9563-3QX SPI1 Bus (Mode 1, LSB-first, 4 MHz) ---- */
    /* D8  = P304 -> CSN (software chip-select, idle HIGH) */
    {
        .pin     = BSP_IO_PORT_03_PIN_04,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PORT_DIRECTION_OUTPUT |
                    (uint32_t) IOPORT_CFG_PORT_OUTPUT_HIGH)
    },
    /* D11 = P109 -> SDI (SPI1 MOSIB) */
    {
        .pin     = BSP_IO_PORT_01_PIN_09,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_SPI)
    },
    /* D12 = P110 -> SDO (SPI1 MISOB) */
    {
        .pin     = BSP_IO_PORT_01_PIN_10,
        .pin_cfg = ((uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_SPI)
    },
    /* D13 = P111 -> CLK (SPI1 RSPCKB) */
    {
        .pin     = BSP_IO_PORT_01_PIN_11,
        .pin_cfg = ((uint32_t) IOPORT_CFG_DRIVE_MID |
                    (uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_SPI)
    },

    /* ---- Analog Inputs (ADC0 12-bit, AVCC0 = 5.0 V) ---- */
    /* A5  = P100 -> CSO (ADC0 AN022, TLE9563 CSA output) */
    {
        .pin     = BSP_IO_PORT_01_PIN_00,
        .pin_cfg = ((uint32_t) IOPORT_CFG_ANALOG_ENABLE)
    },
    /* VIN = P500 -> UNO R4 Minima VIN divider (ADC0 AN016) */
    {
        .pin     = BSP_IO_PORT_05_PIN_00,
        .pin_cfg = ((uint32_t) IOPORT_CFG_ANALOG_ENABLE)
    },

    /* ---- Telemetry UART on SCI1 (SWD Header TX/RX, 115200 8N1) ---- */
    /* P501 -> SCI1 TXD1 */
    {
        .pin     = BSP_IO_PORT_05_PIN_01,
        .pin_cfg = ((uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_SCI1_3_5_7_9)
    },
    /* P502 -> SCI1 RXD1 */
    {
        .pin     = BSP_IO_PORT_05_PIN_02,
        .pin_cfg = ((uint32_t) IOPORT_CFG_PERIPHERAL_PIN |
                    (uint32_t) IOPORT_PERIPHERAL_SCI1_3_5_7_9)
    },

    /* ---- Onboard Status LED (UNO R4 Minima TX LED = P012, active-low) ---- */
    {
        .pin     = BSP_IO_PORT_00_PIN_12,
        .pin_cfg = ((uint32_t) IOPORT_CFG_PORT_DIRECTION_OUTPUT |
                    (uint32_t) IOPORT_CFG_PORT_OUTPUT_HIGH)
    }
};

const ioport_cfg_t g_bsp_pin_cfg =
{
    .number_of_pins = (uint16_t)(sizeof(g_bsp_pin_cfg_data) / sizeof(ioport_pin_cfg_t)),
    .p_pin_cfg_data = &g_bsp_pin_cfg_data[0]
};
