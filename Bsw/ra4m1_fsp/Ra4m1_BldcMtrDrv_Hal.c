/**
 * @file    Bsw/ra4m1_fsp/Ra4m1_BldcMtrDrv_Hal.c
 * @brief   Renesas RA4M1 (Arduino UNO R4 Minima, Cortex-M4 + FSP) implementation
 *          of Interfaces/hal_*.h for the Infineon BLDC Shield TLE9563-3QX.
 *
 * Timer & Peripheral mapping on Arduino UNO R4 Minima (48 MHz HOCO / PCLKD):
 *  - GPT1/2/3/4/7: Synchronized 16 kHz center-aligned 6-PWM complementary outputs
 *      * Phase A (U): HS1 = D3  (P104 / GPT1 GTIOC1B), LS1 = D4  (P103 / GPT2 GTIOC2A)
 *      * Phase B (V): HS2 = D9  (P303 / GPT7 GTIOC7B), LS2 = D1  (P302 / GPT4 GTIOC4A)
 *      * Phase C (W): HS3 = D10 (P112 / GPT3 GTIOC3B), LS3 = D0  (P301 / GPT4 GTIOC4B)
 *  - GPT1 underflow ISR (16 kHz): triggers 2 us ADC blanking (GPT5) and samples
 *      the 3 BEMF comparator inputs (D5/D6/D7 = P102/P106/P107) synchronously.
 *  - GPT5 (16-bit): 2 us blanking one-shot triggering ADC0 scan (AN022 CSO + AN016 VBUS).
 *  - GPT0 (32-bit): Free-running 48 MHz CPU-tick counter + GTCCRA one-shot
 *      commutation countdown timer (30 deg - phaseAdvance).
 *  - ICU IRQ0: Falling-edge external fault interrupt on TLE9563 INTN (D2 = P105).
 *  - SPI1: Mode 1 (CPOL=0, CPHA=1), LSB-first, 4 MHz (D11/D12/D13 + SW CSN on D8).
 *  - SCI1: Non-blocking 115200 8N1 telemetry UART on SWD header (P501/P502).
 *  - WDT0: Register-start MCU watchdog refreshed from 1 ms cyclic runnable.
 */

#include "BldcMtrDrv_Hal_adc.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include "BldcMtrDrv_Hal_irq.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "BldcMtrDrv_Hal_spi.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include "Os_Port.h"
#include "BldcMtrDrv_Hal_uart.h"
#include "BldcMtrDrv_Hal_wdog.h"
#include "Bsp_Ra4m1Pins.h"

#include <stddef.h>

/* RA4M1 FSP hardware headers (confined strictly to Ports/ra4m1_fsp/). */
#include "hal_data.h"
#include "vector_data.h"
#include "r_adc.h"
#include "r_icu.h"
#include "r_ioport.h"
#include "r_sci_uart.h"
#include "r_spi.h"
#include "r_wdt.h"

#define UART_RING_MASK          (BSP_UART_TX_RING_SIZE - 1U)

/* GPT GTIOR.GTIOx[4:0] pin action encodings for triangle-wave PWM mode 1
 * (configured ONCE while stopped; never rewritten during operation):
 *   0x03 (00011b): Initial LOW,  retain at trough, TOGGLE on compare match (HS)
 *   0x13 (10011b): Initial HIGH, retain at trough, TOGGLE on compare match (LS) */
#define GPT_GTIO_PWM_HS         (0x03UL) /* LOW at trough, HIGH around crest */
#define GPT_GTIO_PWM_LS         (0x13UL) /* HIGH at trough, LOW around crest */

#define GPT_GTIOR_OAE_BIT       (1UL << 8U)
#define GPT_GTIOR_OBE_BIT       (1UL << 24U)
#define GPT_GTIOR_A_MASK        (0x0000FFFFUL)
#define GPT_GTIOR_B_MASK        (0xFFFF0000UL)

/* GTUDDTYC synchronous output duty forcing (OADTY[1:0] / OBDTY[1:0]):
 *   00b = compare-match PWM, 10b = 0% (LOW), 11b = 100% (HIGH).
 *   OADTYR (b19) = 1 & OBDTYR (b27) = 1 restore masked internal compare state
 *   at trough so releasing 0%/100% NEVER inverts the toggle flip-flop. */
#define GPT_DTY_PWM             (0UL)
#define GPT_DTY_LOW             (2UL)
#define GPT_DTY_HIGH            (3UL)
#define GPT_GTUDDTYC_BASE       ((1UL << 0U) | (1UL << 19U) | (1UL << 27U))
#define GPT_GTUDDTYC_FORCE_BITS ((1UL << 18U) | (1UL << 26U))
#define GPT_GTUDDTYC_OADTY_MASK (3UL << 16U)
#define GPT_GTUDDTYC_OBDTY_MASK (3UL << 24U)

/* Synchronized PWM GPT timer bitmask (GPT1, GPT2, GPT3, GPT4, GPT7) */
#define PWM_GPT_SYNC_MASK       ((1UL << 1U) | (1UL << 2U) | (1UL << 3U) | \
                                 (1UL << 4U) | (1UL << 7U))

/* GPT channel descriptor for an individual HS or LS PWM output pin. */
typedef struct
{
    R_GPT0_Type *p_reg;
    uint8_t      is_pin_b; /* 0 = GTIOCA (GTCCR[0]/buf[2]), 1 = GTIOCB (GTCCR[1]/buf[3]) */
} Ra4m1_PwmPin_t;

typedef struct
{
    Ra4m1_PwmPin_t hs;
    Ra4m1_PwmPin_t ls;
} Ra4m1_PhaseHw_t;

/* Exact Arduino UNO R4 Minima + BLDC Shield TLE956x 6-PWM mapping:
 *   Phase A (U): HS1 = D3  (P104 / GPT1 GTIOC1B), LS1 = D4  (P103 / GPT2 GTIOC2A)
 *   Phase B (V): HS2 = D9  (P303 / GPT7 GTIOC7B), LS2 = D1  (P302 / GPT4 GTIOC4A)
 *   Phase C (W): HS3 = D10 (P112 / GPT3 GTIOC3B), LS3 = D0  (P301 / GPT4 GTIOC4B) */
static const Ra4m1_PhaseHw_t k_phase_hw[HAL_PWM_PHASE_COUNT] =
{
    /* HAL_PWM_PHASE_A */ { { R_GPT1, 1U }, { R_GPT2, 0U } },
    /* HAL_PWM_PHASE_B */ { { R_GPT7, 1U }, { R_GPT4, 0U } },
    /* HAL_PWM_PHASE_C */ { { R_GPT3, 1U }, { R_GPT4, 1U } }
};

typedef struct
{
    uint8_t port;
    uint8_t pin;
} Ra4m1_PinMap_t;

static const Ra4m1_PinMap_t k_pin_map[HAL_PIN_COUNT] =
{
    /* HAL_PIN_BEMF_XOR      */ { BSP_BEMF_XOR_PORT,    BSP_BEMF_XOR_PIN    },
    /* HAL_PIN_BEMF_COMP_A   */ { BSP_BEMF_COMP_A_PORT, BSP_BEMF_COMP_A_PIN },
    /* HAL_PIN_BEMF_COMP_B   */ { BSP_BEMF_COMP_B_PORT, BSP_BEMF_COMP_B_PIN },
    /* HAL_PIN_BEMF_COMP_C   */ { BSP_BEMF_COMP_C_PORT, BSP_BEMF_COMP_C_PIN },
    /* HAL_PIN_SPI_CS        */ { BSP_SPI_CS_PORT,      BSP_SPI_CS_PIN      },
    /* HAL_PIN_GATEDRV_FAULT */ { BSP_INTN_PORT,        BSP_INTN_PIN        },
    /* HAL_PIN_GATEDRV_EN    */ { BSP_GATEDRV_EN_PORT,  BSP_GATEDRV_EN_PIN  }
};

/* Callback & HAL runtime state */
static Hal_Adc_EocCb_t      g_adc_eoc_cb         = NULL;
static void                *g_adc_eoc_ctx        = NULL;
static Hal_Gpio_FaultCb_t   g_intn_cb            = NULL;
static void                *g_intn_ctx           = NULL;
static Hal_Gpio_ZcCb_t      g_zc_cb              = NULL;
static void                *g_zc_ctx             = NULL;
static Hal_BemfMode_t       g_bemf_mode          = HAL_BEMF_MODE_SW_XOR_3PIN;
static Hal_BemfSampleMode_t g_bemf_sample_mode   = HAL_BEMF_SAMPLE_PWM_16KHZ;
static volatile uint8_t     g_zc_monitor_en      = 0U;
static volatile uint8_t     g_sw_xor_prev        = 0U;
static volatile uint8_t     g_sw_sample_prev     = 0U;
static volatile uint8_t     g_sw_sample_rollback = 0U;
static Hal_Tmr_CommCb_t     g_comm_cb            = NULL;
static void                *g_comm_ctx           = NULL;

static volatile uint8_t     g_adc_ready          = 0U;
volatile uint16_t           g_dbg_adc_max_raw_i  = 0U; /**< Peak raw AN022 (CSO) count seen in ISR */
volatile uint16_t           g_dbg_adc_last_raw_i = 0U; /**< Latest raw AN022 (CSO) count           */
volatile uint32_t           g_dbg_pwm_isr_cnt    = 0U; /**< 16 kHz PWM crest ISR counter           */
static volatile uint8_t     g_spi_done           = 0U;
static volatile uint8_t     g_spi_err            = 0U;
static volatile uint8_t     g_spi_async_busy     = 0U;
static volatile uint32_t    g_spi_csn_high_tick  = 0U;
static uint8_t              g_spi_csn_stamp_ok   = 0U;
static Hal_Spi_DoneCb_t     g_spi_async_cb       = NULL;
static void                *g_spi_async_ctx      = NULL;
static Hal_PwmMode_t        g_pwm_mode           = HAL_PWM_MODE_6PWM;
static uint32_t             g_dead_time_ns       = BSP_PWM_DEAD_TIME_NS;

static uint8_t              g_uart_ring[BSP_UART_TX_RING_SIZE];
static volatile uint16_t    g_uart_head          = 0U;
static volatile uint16_t    g_uart_tail          = 0U;
static volatile uint8_t     g_uart_tx_busy       = 0U;
static uint8_t              g_uart_tx_byte       = 0U;

static inline bsp_io_port_pin_t Ra4m1_FspPin(Hal_PinId_t pin)
{
    return (bsp_io_port_pin_t)(((uint16_t)k_pin_map[pin].port << 8U) |
                                (uint16_t)k_pin_map[pin].pin);
}

static uint8_t Ra4m1_ReadRawPin(Hal_PinId_t pin)
{
    uint8_t lvl = (uint8_t)(R_BSP_PinRead(Ra4m1_FspPin(pin)) & 0x01U);

#if (BSP_BEMF_COMP_INVERTED != 0U)
    if ((pin == HAL_PIN_BEMF_COMP_A) ||
        (pin == HAL_PIN_BEMF_COMP_B) ||
        (pin == HAL_PIN_BEMF_COMP_C) ||
        (pin == HAL_PIN_BEMF_XOR))
    {
        lvl ^= 0x01U;
    }
#endif
    return lvl;
}

static uint8_t Ra4m1_ComputeSwXor(void)
{
    uint8_t a = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_A);
    uint8_t b = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_B);
    uint8_t c = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_C);
    return (uint8_t)((a ^ b ^ c) & 0x01U);
}

static uint8_t Ra4m1_ReadBemfXorLevel(void)
{
    return (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
         ? Ra4m1_ComputeSwXor()
         : Ra4m1_ReadRawPin(HAL_PIN_BEMF_XOR);
}

static uint8_t Ra4m1_ReadBemfSampleToken(void)
{
    if (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
    {
        uint8_t a = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_A);
        uint8_t b = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_B);
        uint8_t c = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_C);
        return (uint8_t)((a << 2U) | (b << 1U) | c);
    }
    return Ra4m1_ReadRawPin(HAL_PIN_BEMF_XOR);
}

static void Ra4m1_SampleBemfPinsAndNotify(void)
{
    uint32_t        ts_ticks = BldcMtrDrv_Hal_Tmr_GetTicks();
    uint8_t         xor_lvl;
    Hal_Gpio_Edge_t edge;

#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
    /* Exact bldc-legacy CtnGetBemfPinLevelDebounced(): 3-sample majority vote
     * on (BEMF_U ^ BEMF_V ^ BEMF_W), delivered every 16 kHz PWM period. */
    {
        uint8_t sum = Ra4m1_ComputeSwXor();
        __NOP(); __NOP();
        sum = (uint8_t)(sum + Ra4m1_ComputeSwXor());
        __NOP(); __NOP();
        sum = (uint8_t)(sum + Ra4m1_ComputeSwXor());
        xor_lvl = (sum >= 2U) ? 1U : 0U;
    }
    edge = (xor_lvl != 0U) ? HAL_GPIO_EDGE_RISING : HAL_GPIO_EDGE_FALLING;
    if (g_zc_cb != NULL)
    {
        g_zc_cb(edge, ts_ticks, g_zc_ctx);
    }
#else
    xor_lvl = Ra4m1_ReadBemfXorLevel();
    if (g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        uint8_t token = Ra4m1_ReadBemfSampleToken();
        if (token == g_sw_sample_prev)
        {
            return;
        }
        g_sw_sample_rollback = g_sw_sample_prev;
        g_sw_sample_prev     = token;
        g_sw_xor_prev        = xor_lvl;
    }
    else
    {
        if (xor_lvl == g_sw_xor_prev)
        {
            return;
        }
        g_sw_xor_prev = xor_lvl;
    }
    edge = (xor_lvl != 0U) ? HAL_GPIO_EDGE_RISING : HAL_GPIO_EDGE_FALLING;

    if (g_zc_cb != NULL)
    {
        g_zc_cb(edge, ts_ticks, g_zc_ctx);
    }
#endif
}

/* --------------------------------------------------------------------------
 * Low-level GPT Pin Action & Compare Helpers
 * -------------------------------------------------------------------------- */

static void Ra4m1_GptInitPinRole(const Ra4m1_PwmPin_t *p_pin, uint32_t gtio)
{
    uint32_t gtior = p_pin->p_reg->GTIOR;

    if (p_pin->is_pin_b != 0U)
    {
        gtior &= GPT_GTIOR_A_MASK;
        gtior |= ((gtio & 0x1FUL) << 16U) | GPT_GTIOR_OBE_BIT;
    }
    else
    {
        gtior &= GPT_GTIOR_B_MASK;
        gtior |= (gtio & 0x1FUL) | GPT_GTIOR_OAE_BIT;
    }
    p_pin->p_reg->GTIOR = gtior;
}

static void Ra4m1_GptSetDutyMode(const Ra4m1_PwmPin_t *p_pin, uint32_t dty_mode)
{
    uint32_t reg = (p_pin->p_reg->GTUDDTYC & ~GPT_GTUDDTYC_FORCE_BITS) | GPT_GTUDDTYC_BASE;

    if (p_pin->is_pin_b != 0U)
    {
        reg = (reg & ~GPT_GTUDDTYC_OBDTY_MASK) | ((dty_mode & 3UL) << 24U);
    }
    else
    {
        reg = (reg & ~GPT_GTUDDTYC_OADTY_MASK) | ((dty_mode & 3UL) << 16U);
    }
    p_pin->p_reg->GTUDDTYC = reg;
}

static void Ra4m1_GptSetCompare(const Ra4m1_PwmPin_t *p_pin, uint32_t cmp_val)
{
    /* Write to single-buffered compare register (RA4M1 HW Manual 22.2.19:
     * GTCCRD and GTCCRE are reversed from alphabetical order in memory!):
     *   GTIOCA (GTCCR[0] @ 0x4C) buffer is GTCCRC = GTCCR[2] (@ 0x54)
     *   GTIOCB (GTCCR[1] @ 0x50) buffer is GTCCRE = GTCCR[3] (@ 0x58)
     * Transfers occur glitch-free at the next triangle-wave trough. */
    if (p_pin->is_pin_b != 0U)
    {
        p_pin->p_reg->GTCCR[3] = cmp_val;
    }
    else
    {
        p_pin->p_reg->GTCCR[2] = cmp_val;
    }
}

static void Ra4m1_GptConfigurePwmTimer(R_GPT0_Type *p_gpt, uint32_t channel)
{
    const uint32_t mid = BSP_PWM_PERIOD_COUNTS / 2U;

    R_BSP_MODULE_START(FSP_IP_GPT, channel);

    p_gpt->GTWP     = 0xA500UL;            /* Disable write protection            */
    p_gpt->GTCR     = 0UL;                 /* Stop timer, TPCS = PCLKD/1 (48 MHz) */
    p_gpt->GTSSR    = (1UL << 31U);        /* CSTRT = 1: enable start via GTSTR   */
    p_gpt->GTCR     = (4UL << 16U);        /* MD = 4: Triangle-wave PWM mode 1    */
    p_gpt->GTPR     = BSP_PWM_PERIOD_COUNTS;
    p_gpt->GTPBR    = BSP_PWM_PERIOD_COUNTS;
    p_gpt->GTCNT    = 0UL;
    /* Enable single buffer: BD=0, CCRA=01b (GTCCRC->GTCCRA), CCRB=01b (GTCCRE->GTCCRB) */
    p_gpt->GTBER    = (1UL << 16U) | (1UL << 18U);
    p_gpt->GTCCR[0] = mid;                 /* GTCCRA (0x4C) */
    p_gpt->GTCCR[1] = mid;                 /* GTCCRB (0x50) */
    p_gpt->GTCCR[2] = mid;                 /* GTCCRC (0x54) -> single buffer for GTCCRA */
    p_gpt->GTCCR[3] = mid;                 /* GTCCRE (0x58) -> single buffer for GTCCRB */
    p_gpt->GTCCR[4] = mid;                 /* GTCCRD (0x5C) */
    p_gpt->GTCCR[5] = mid;                 /* GTCCRF (0x60) */

    /* Force both A and B to 0% duty immediately at count start (OmDTYF = 1) */
    p_gpt->GTUDDTYC = GPT_GTUDDTYC_BASE |
                      GPT_GTUDDTYC_FORCE_BITS |
                      (GPT_DTY_LOW << 16U) |
                      (GPT_DTY_LOW << 24U);
    p_gpt->GTIOR    = 0UL;
}

/* --------------------------------------------------------------------------
 * Direct Interrupt Service Routines (registered in vector_data.c)
 * -------------------------------------------------------------------------- */

/**
 * @brief  Master 16 kHz PWM crest ISR (GPT1 overflow at GTCNT = 1500).
 *         Fires at the exact center of the active high-side PWM ON-pulse:
 *          1) Triggers ADC0 single-scan so CSO measures true phase current
 *             through the low-side shunt R33 after turn-on ringing has settled.
 *          2) Samples the 3 BEMF comparators while virtual neutral = VBUS/2.
 */
void gpt1_pwm_crest_isr(void)
{
    R_GPT1->GTST_b.TCFPO = 0U;
    R_BSP_IrqStatusClear(GPT1_COUNTER_OVERFLOW_IRQn);
    g_dbg_pwm_isr_cnt++;

    if (g_adc_ready != 0U)
    {
        (void)R_ADC_ScanStart(&g_adc0_ctrl);
    }

    if ((g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ) &&
        (g_zc_monitor_en != 0U))
    {
        Ra4m1_SampleBemfPinsAndNotify();
    }
}

/** Unused placeholder kept in vector_data.c slot 1 for GPT5 blanking. */
void gpt5_blanking_overflow_isr(void)
{
    R_GPT5->GTCR_b.CST   = 0U;
    R_GPT5->GTST_b.TCFPO = 0U;
    R_BSP_IrqStatusClear(GPT5_COUNTER_OVERFLOW_IRQn);
}

/** 32-bit one-shot commutation countdown expiry ISR (GPT0 GTCCRA compare match). */
void gpt0_comm_compare_a_isr(void)
{
    NVIC_DisableIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
    R_GPT0->GTST_b.TCFA = 0U;
    R_BSP_IrqStatusClear(GPT0_CAPTURE_COMPARE_A_IRQn);

    if (g_comm_cb != NULL)
    {
        g_comm_cb(g_comm_ctx);
    }
}

/* --------------------------------------------------------------------------
 * FSP Peripheral Callbacks
 * -------------------------------------------------------------------------- */

void adc_callback(adc_callback_args_t *p_args)
{
    uint16_t raw_i    = 0U;
    uint16_t raw_vbus = 0U;

    if ((p_args != NULL) && (p_args->event == ADC_EVENT_SCAN_COMPLETE))
    {
        (void)R_ADC_Read(&g_adc0_ctrl, (adc_channel_t)BSP_ADC_CH_CSA, &raw_i);
        g_dbg_adc_last_raw_i = raw_i;
        if (raw_i > g_dbg_adc_max_raw_i)
        {
            g_dbg_adc_max_raw_i = raw_i;
        }
#if (BSP_HAS_VBUS_ADC != 0U)
        (void)R_ADC_Read(&g_adc0_ctrl, (adc_channel_t)BSP_ADC_CH_VBUS, &raw_vbus);
#else
        /* Infineon BLDC Shield TLE9563-3QX has no analog VBUS divider routed
         * to the Arduino header (TLE9563 supervises VS UV/OV in hardware). */
        raw_vbus = BSP_NOMINAL_VBUS_RAW;
#endif

        if (g_adc_eoc_cb != NULL)
        {
            g_adc_eoc_cb(raw_i, raw_vbus, g_adc_eoc_ctx);
        }
    }
}

void intn_fault_callback(external_irq_callback_args_t *p_args)
{
    (void)p_args;
    if (g_intn_cb != NULL)
    {
        g_intn_cb(g_intn_ctx);
    }
}

void spi_callback(spi_callback_args_t *p_args)
{
    Hal_Status_t st = HAL_OK;

    if (p_args != NULL)
    {
        if (p_args->event == SPI_EVENT_TRANSFER_COMPLETE)
        {
            g_spi_done = 1U;
            st         = HAL_OK;
        }
        else
        {
            g_spi_err  = 1U;
            g_spi_done = 1U;
            st         = HAL_ERR_HW;
        }
    }

    if (g_spi_async_busy != 0U)
    {
        Hal_Spi_DoneCb_t cb  = g_spi_async_cb;
        void            *ctx = g_spi_async_ctx;

        (void)R_IOPORT_PinWrite(&g_ioport_ctrl, Ra4m1_FspPin(HAL_PIN_SPI_CS), BSP_IO_LEVEL_HIGH);
        g_spi_csn_high_tick = R_GPT0->GTCNT;
        g_spi_csn_stamp_ok  = 1U;
        g_spi_async_busy    = 0U;
        g_spi_async_cb      = NULL;
        g_spi_async_ctx     = NULL;
        if (cb != NULL)
        {
            cb(st, ctx);
        }
    }
}

void uart_callback(uart_callback_args_t *p_args)
{
    if ((p_args != NULL) && (p_args->event == UART_EVENT_TX_COMPLETE))
    {
        if (g_uart_tail != g_uart_head)
        {
            g_uart_tx_byte = g_uart_ring[g_uart_tail];
            g_uart_tail    = (uint16_t)((g_uart_tail + 1U) & UART_RING_MASK);
            (void)R_SCI_UART_Write(&g_uart1_ctrl, &g_uart_tx_byte, 1U);
        }
        else
        {
            g_uart_tx_busy = 0U;
        }
    }
}

/* --------------------------------------------------------------------------
 * HAL Implementations: PWM
 * -------------------------------------------------------------------------- */

Hal_Status_t BldcMtrDrv_Hal_Pwm_Init(void)
{
    uint8_t p;

    /* Configure all 5 GPT timers hosting the 6 UNO R4 Minima PWM pins. */
    Ra4m1_GptConfigurePwmTimer(R_GPT1, 1U);
    Ra4m1_GptConfigurePwmTimer(R_GPT2, 2U);
    Ra4m1_GptConfigurePwmTimer(R_GPT3, 3U);
    Ra4m1_GptConfigurePwmTimer(R_GPT4, 4U);
    Ra4m1_GptConfigurePwmTimer(R_GPT7, 7U);

    /* Assign static GTIOR toggle roles ONCE while stopped (never touched again). */
    for (p = 0U; p < (uint8_t)HAL_PWM_PHASE_COUNT; p++)
    {
        Ra4m1_GptInitPinRole(&k_phase_hw[p].hs, GPT_GTIO_PWM_HS);
        Ra4m1_GptInitPinRole(&k_phase_hw[p].ls, GPT_GTIO_PWM_LS);
    }

    /* Start GPT1, GPT2, GPT3, GPT4, GPT7 in exact hardware lockstep! */
    R_GPT0->GTSTR = PWM_GPT_SYNC_MASK;

    /* Release OmDTYF force bits before first period ends (RA4M1 HW Manual 22.2.13),
     * keeping all 6 outputs synchronously at 0% (LOW) until commanded. */
    R_GPT1->GTUDDTYC &= ~GPT_GTUDDTYC_FORCE_BITS;
    R_GPT2->GTUDDTYC &= ~GPT_GTUDDTYC_FORCE_BITS;
    R_GPT3->GTUDDTYC &= ~GPT_GTUDDTYC_FORCE_BITS;
    R_GPT4->GTUDDTYC &= ~GPT_GTUDDTYC_FORCE_BITS;
    R_GPT7->GTUDDTYC &= ~GPT_GTUDDTYC_FORCE_BITS;

    /* Enable master 16 kHz PWM crest ISR (GPT1 overflow at GTCNT = 1500). */
    R_BSP_IrqCfgEnable(GPT1_COUNTER_OVERFLOW_IRQn, 2U, NULL);
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Pwm_SetMode(Hal_PwmMode_t mode)
{
    g_pwm_mode = mode;
    return HAL_OK;
}

Hal_PwmMode_t BldcMtrDrv_Hal_Pwm_GetMode(void)
{
    return g_pwm_mode;
}

void BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(uint32_t dead_time_ns)
{
    g_dead_time_ns = dead_time_ns;
}

uint32_t BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(void)
{
    return g_dead_time_ns;
}

void BldcMtrDrv_Hal_Pwm_SetHalfBridge(Hal_PwmPhase_t phase,
                           Hal_HalfBridgeMode_t hb_mode,
                           uint16_t duty_permille)
{
    const Ra4m1_PhaseHw_t *p_hw;
    Hal_IrqState_t irq_state;
    uint32_t duty_counts;
    uint32_t dt_counts;
    uint32_t cmp_hs;
    uint32_t cmp_ls;

    if (phase >= HAL_PWM_PHASE_COUNT) { return; }
    p_hw = &k_phase_hw[phase];

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    switch (hb_mode)
    {
        case HAL_HB_FLOAT:
            /* Tri-state: HS = 0% (LOW), LS = 0% (LOW) -> TLE9563 turns both OFF. */
            Ra4m1_GptSetDutyMode(&p_hw->hs, GPT_DTY_LOW);
            Ra4m1_GptSetDutyMode(&p_hw->ls, GPT_DTY_LOW);
            break;

        case HAL_HB_LOW:
            /* GND return leg: HS = 0% (LOW), LS = 100% (HIGH) continuously. */
            Ra4m1_GptSetDutyMode(&p_hw->hs, GPT_DTY_LOW);
            Ra4m1_GptSetDutyMode(&p_hw->ls, GPT_DTY_HIGH);
            break;

        case HAL_HB_HIGH:
            /* High clamp: HS = 100% (HIGH) continuously, LS = 0% (LOW). */
            Ra4m1_GptSetDutyMode(&p_hw->ls, GPT_DTY_LOW);
            Ra4m1_GptSetDutyMode(&p_hw->hs, GPT_DTY_HIGH);
            break;

        case HAL_HB_PWM:
        default:
            if (duty_permille == 0U)
            {
                Ra4m1_GptSetDutyMode(&p_hw->hs, GPT_DTY_LOW);
                Ra4m1_GptSetDutyMode(&p_hw->ls,
                    (g_pwm_mode == HAL_PWM_MODE_3PWM) ? GPT_DTY_LOW : GPT_DTY_HIGH);
                break;
            }
            if (duty_permille >= HAL_PWM_DUTY_MAX)
            {
                Ra4m1_GptSetDutyMode(&p_hw->ls, GPT_DTY_LOW);
                Ra4m1_GptSetDutyMode(&p_hw->hs, GPT_DTY_HIGH);
                break;
            }

            duty_counts = ((uint32_t)duty_permille * BSP_PWM_PERIOD_COUNTS) / HAL_PWM_DUTY_MAX;
            dt_counts   = (uint32_t)(((uint64_t)g_dead_time_ns * (uint64_t)BSP_PWM_TIMER_CLOCK_HZ) / 1000000000ULL);

            /* HS is HIGH when GTCNT >= cmp_hs; LS is HIGH when GTCNT < cmp_ls.
             * Both GTCCR buffers and GTUDDTYC update synchronously at trough. */
            cmp_hs = BSP_PWM_PERIOD_COUNTS - duty_counts;
            if (cmp_hs < (dt_counts + 1U))
            {
                cmp_hs = dt_counts + 1U;
            }
            if (cmp_hs >= BSP_PWM_PERIOD_COUNTS)
            {
                cmp_hs = BSP_PWM_PERIOD_COUNTS - 1U;
            }
            cmp_ls = (cmp_hs > dt_counts) ? (cmp_hs - dt_counts) : 1U;

            Ra4m1_GptSetCompare(&p_hw->hs, cmp_hs);
            Ra4m1_GptSetDutyMode(&p_hw->hs, GPT_DTY_PWM);

            if (g_pwm_mode == HAL_PWM_MODE_3PWM)
            {
                Ra4m1_GptSetDutyMode(&p_hw->ls, GPT_DTY_LOW);
            }
            else
            {
                Ra4m1_GptSetCompare(&p_hw->ls, cmp_ls);
                Ra4m1_GptSetDutyMode(&p_hw->ls, GPT_DTY_PWM);
            }
            break;
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

void BldcMtrDrv_Hal_Pwm_SetDuty(Hal_PwmPhase_t phase, uint16_t duty_permille)
{
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(phase, HAL_HB_PWM, duty_permille);
}

void BldcMtrDrv_Hal_Pwm_Enable(Hal_PwmPhase_t phase)
{
    if (phase < HAL_PWM_PHASE_COUNT)
    {
        Hal_IrqState_t irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
        Ra4m1_GptSetDutyMode(&k_phase_hw[phase].hs, GPT_DTY_PWM);
        if (g_pwm_mode == HAL_PWM_MODE_6PWM)
        {
            Ra4m1_GptSetDutyMode(&k_phase_hw[phase].ls, GPT_DTY_PWM);
        }
        BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
    }
}

void BldcMtrDrv_Hal_Pwm_Disable(Hal_PwmPhase_t phase)
{
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(phase, HAL_HB_FLOAT, 0U);
}

void BldcMtrDrv_Hal_Pwm_AllOff(void)
{
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(HAL_PWM_PHASE_A, HAL_HB_FLOAT, 0U);
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(HAL_PWM_PHASE_B, HAL_HB_FLOAT, 0U);
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(HAL_PWM_PHASE_C, HAL_HB_FLOAT, 0U);
}

/* --------------------------------------------------------------------------
 * HAL Implementations: ADC
 * -------------------------------------------------------------------------- */

Hal_Status_t BldcMtrDrv_Hal_Adc_Init(void)
{
    g_adc_ready = 0U;
    if (R_ADC_Open(&g_adc0_ctrl, &g_adc0_cfg) != FSP_SUCCESS)
    {
        return HAL_ERR_HW;
    }
    if (R_ADC_ScanCfg(&g_adc0_ctrl, &g_adc0_channel_cfg) != FSP_SUCCESS)
    {
        return HAL_ERR_HW;
    }
    g_adc_ready = 1U;
    return HAL_OK;
}

void BldcMtrDrv_Hal_Adc_RegisterEocCb(Hal_Adc_EocCb_t cb, void *p_user_ctx)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_adc_eoc_cb  = cb;
    g_adc_eoc_ctx = p_user_ctx;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

void BldcMtrDrv_Hal_Adc_TriggerScan(void)
{
    (void)R_ADC_ScanStart(&g_adc0_ctrl);
}

/* --------------------------------------------------------------------------
 * HAL Implementations: GPIO & BEMF Zero-Crossing Capture
 * -------------------------------------------------------------------------- */

Hal_Status_t BldcMtrDrv_Hal_Gpio_Init(void)
{
    /* Open ICU IRQ0 for TLE9563 INTN on D2 (P105). */
    if (R_ICU_ExternalIrqOpen(&g_external_irq_intn_ctrl, &g_external_irq_intn_cfg) != FSP_SUCCESS)
    {
        return HAL_ERR_HW;
    }
    return HAL_OK;
}

uint8_t BldcMtrDrv_Hal_Gpio_Read(Hal_PinId_t pin)
{
    if (pin >= HAL_PIN_COUNT) { return 0U; }
    if ((pin == HAL_PIN_BEMF_XOR) && (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN))
    {
        return Ra4m1_ComputeSwXor();
    }
    return Ra4m1_ReadRawPin(pin);
}

void BldcMtrDrv_Hal_Gpio_SetBemfMode(Hal_BemfMode_t mode)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_bemf_mode          = mode;
    g_sw_xor_prev        = Ra4m1_ReadBemfXorLevel();
    g_sw_sample_prev     = Ra4m1_ReadBemfSampleToken();
    g_sw_sample_rollback = g_sw_sample_prev;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

Hal_BemfMode_t BldcMtrDrv_Hal_Gpio_GetBemfMode(void)
{
    return g_bemf_mode;
}

void BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(Hal_BemfSampleMode_t sample_mode)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_bemf_sample_mode   = sample_mode;
    g_sw_xor_prev        = Ra4m1_ReadBemfXorLevel();
    g_sw_sample_prev     = Ra4m1_ReadBemfSampleToken();
    g_sw_sample_rollback = g_sw_sample_prev;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

Hal_BemfSampleMode_t BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(void)
{
    return g_bemf_sample_mode;
}

void BldcMtrDrv_Hal_Gpio_Write(Hal_PinId_t pin, uint8_t level)
{
    if (pin >= HAL_PIN_COUNT) { return; }
    (void)R_IOPORT_PinWrite(&g_ioport_ctrl,
                            Ra4m1_FspPin(pin),
                            (level != 0U) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

void BldcMtrDrv_Hal_Gpio_RegisterFaultCb(Hal_PinId_t pin, Hal_Gpio_FaultCb_t cb, void *p_user_ctx)
{
    if (pin == HAL_PIN_GATEDRV_FAULT)
    {
        Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
        g_intn_cb  = cb;
        g_intn_ctx = p_user_ctx;
        BldcMtrDrv_Hal_Irq_ExitCritical(s);
    }
}

void BldcMtrDrv_Hal_Gpio_EnableFaultIrq(Hal_PinId_t pin)
{
    if (pin == HAL_PIN_GATEDRV_FAULT)
    {
        (void)R_ICU_ExternalIrqEnable(&g_external_irq_intn_ctrl);
    }
}

void BldcMtrDrv_Hal_Gpio_RegisterZcCb(Hal_PinId_t pin, Hal_Gpio_ZcCb_t cb, void *p_user_ctx)
{
    if (pin == HAL_PIN_BEMF_XOR)
    {
        Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
        g_zc_cb  = cb;
        g_zc_ctx = p_user_ctx;
        BldcMtrDrv_Hal_Irq_ExitCritical(s);
    }
}

void BldcMtrDrv_Hal_Gpio_EnableZcIrq(Hal_PinId_t pin)
{
    if (pin == HAL_PIN_BEMF_XOR)
    {
        Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
        g_sw_xor_prev        = Ra4m1_ReadBemfXorLevel();
        g_sw_sample_prev     = Ra4m1_ReadBemfSampleToken();
        g_sw_sample_rollback = g_sw_sample_prev;
        g_zc_monitor_en      = 1U;
        BldcMtrDrv_Hal_Irq_ExitCritical(s);
    }
}

void BldcMtrDrv_Hal_Gpio_RejectZcEdge(void)
{
    if (g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        g_sw_sample_prev = g_sw_sample_rollback;
    }
}

void BldcMtrDrv_Hal_Gpio_DisableZcIrq(Hal_PinId_t pin)
{
    if (pin == HAL_PIN_BEMF_XOR)
    {
        Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
        g_zc_monitor_en = 0U;
        BldcMtrDrv_Hal_Irq_ExitCritical(s);
    }
}

/* --------------------------------------------------------------------------
 * HAL Implementations: SPI1 (TLE9563-3QX)
 * -------------------------------------------------------------------------- */

Hal_Status_t BldcMtrDrv_Hal_Spi_Init(Hal_SpiDev_t dev)
{
    (void)dev;
    if (R_SPI_Open(&g_spi1_ctrl, &g_spi1_cfg) != FSP_SUCCESS)
    {
        return HAL_ERR_HW;
    }
    g_spi_done         = 0U;
    g_spi_err          = 0U;
    g_spi_async_busy   = 0U;
    g_spi_csn_stamp_ok = 0U;
    g_spi_async_cb     = NULL;
    g_spi_async_ctx    = NULL;
    (void)R_IOPORT_PinWrite(&g_ioport_ctrl, Ra4m1_FspPin(HAL_PIN_SPI_CS), BSP_IO_LEVEL_HIGH);
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Spi_TransferAsync(Hal_SpiDev_t dev,
                                              const uint8_t *p_tx,
                                              uint8_t *p_rx,
                                              uint16_t len,
                                              Hal_Spi_DoneCb_t cb,
                                              void *p_user_ctx)
{
    fsp_err_t err;
    (void)dev;

    if ((p_tx == NULL) || (len == 0U))
    {
        return HAL_ERR_PARAM;
    }
    if (g_spi_async_busy != 0U)
    {
        return HAL_ERR_BUSY;
    }
    /* Enforce TLE956x t_CSN(high) >= 3.5 us (168 ticks @ 48 MHz) non-blockingly. */
    if ((g_spi_csn_stamp_ok != 0U) && (R_GPT0->GTCR_b.CST != 0U))
    {
        if ((uint32_t)(R_GPT0->GTCNT - g_spi_csn_high_tick) < 168U)
        {
            return HAL_ERR_BUSY;
        }
    }

    g_spi_done       = 0U;
    g_spi_err        = 0U;
    g_spi_async_cb   = cb;
    g_spi_async_ctx  = p_user_ctx;
    g_spi_async_busy = 1U;

    (void)R_IOPORT_PinWrite(&g_ioport_ctrl, Ra4m1_FspPin(HAL_PIN_SPI_CS), BSP_IO_LEVEL_LOW);
    err = R_SPI_WriteRead(&g_spi1_ctrl, (void *)p_tx, (void *)p_rx, (uint32_t)len, SPI_BIT_WIDTH_8_BITS);
    if (err != FSP_SUCCESS)
    {
        (void)R_IOPORT_PinWrite(&g_ioport_ctrl, Ra4m1_FspPin(HAL_PIN_SPI_CS), BSP_IO_LEVEL_HIGH);
        g_spi_csn_high_tick = R_GPT0->GTCNT;
        g_spi_csn_stamp_ok  = 1U;
        g_spi_async_busy    = 0U;
        g_spi_async_cb      = NULL;
        g_spi_async_ctx     = NULL;
        return HAL_ERR_HW;
    }
    return HAL_OK;
}

uint8_t BldcMtrDrv_Hal_Spi_IsBusy(Hal_SpiDev_t dev)
{
    (void)dev;
    return g_spi_async_busy;
}

Hal_Status_t BldcMtrDrv_Hal_Spi_Transfer(Hal_SpiDev_t dev,
                              const uint8_t *p_tx,
                              uint8_t *p_rx,
                              uint16_t len)
{
    uint32_t timeout = 100000U;
    fsp_err_t err;
    (void)dev;

    if ((p_tx == NULL) || (len == 0U))
    {
        return HAL_ERR_PARAM;
    }

    g_spi_done = 0U;
    g_spi_err  = 0U;

    (void)R_IOPORT_PinWrite(&g_ioport_ctrl, Ra4m1_FspPin(HAL_PIN_SPI_CS), BSP_IO_LEVEL_LOW);
    err = R_SPI_WriteRead(&g_spi1_ctrl, (void *)p_tx, (void *)p_rx, (uint32_t)len, SPI_BIT_WIDTH_8_BITS);
    if (err != FSP_SUCCESS)
    {
        (void)R_IOPORT_PinWrite(&g_ioport_ctrl, Ra4m1_FspPin(HAL_PIN_SPI_CS), BSP_IO_LEVEL_HIGH);
        return HAL_ERR_HW;
    }

    while ((g_spi_done == 0U) && (timeout > 0U))
    {
        timeout--;
    }
    (void)R_IOPORT_PinWrite(&g_ioport_ctrl, Ra4m1_FspPin(HAL_PIN_SPI_CS), BSP_IO_LEVEL_HIGH);

    if (g_spi_done == 0U)
    {
        return HAL_ERR_TIMEOUT;
    }
    return (g_spi_err == 0U) ? HAL_OK : HAL_ERR_HW;
}

/* --------------------------------------------------------------------------
 * HAL Implementations: High-Resolution 32-Bit Timer (GPT0 @ 48 MHz)
 * -------------------------------------------------------------------------- */

Hal_Status_t BldcMtrDrv_Hal_Tmr_Init(void)
{
    /* GPT0: 32-bit free-running 48 MHz counter + GTCCRA commutation compare. */
    R_BSP_MODULE_START(FSP_IP_GPT, 0U);
    R_GPT0->GTWP     = 0xA500UL;
    R_GPT0->GTCR     = 0UL;           /* Saw-wave up-count, PCLKD/1 = 48 MHz */
    R_GPT0->GTPR     = 0xFFFFFFFFUL;  /* Full 32-bit range (~89.48 s wrap)   */
    R_GPT0->GTCNT    = 0UL;
    R_GPT0->GTCCR[0] = 0UL;

    /* Configure GPT0 Compare-Match A IRQ priority (leave disabled until armed). */
    R_BSP_IrqCfg(GPT0_CAPTURE_COMPARE_A_IRQn, 1U, NULL);
    NVIC_DisableIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);

    /* Start GPT0 free-running counter. */
    R_GPT0->GTCR_b.CST = 1U;
    return HAL_OK;
}

uint32_t BldcMtrDrv_Hal_Tmr_GetTicks(void)
{
    return R_GPT0->GTCNT;
}

uint32_t BldcMtrDrv_Hal_Tmr_GetUs(void)
{
    static uint32_t s_prev_cnt  = 0U;
    static uint64_t s_acc_ticks = 0ULL;
    Hal_IrqState_t  s           = BldcMtrDrv_Hal_Irq_EnterCritical();
    uint32_t        now_cnt     = R_GPT0->GTCNT;
    uint64_t        ticks;

    s_acc_ticks += (uint64_t)(uint32_t)(now_cnt - s_prev_cnt);
    s_prev_cnt   = now_cnt;
    ticks        = s_acc_ticks;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return (uint32_t)(ticks / (uint64_t)(BSP_TMR_TICK_FREQ_HZ / 1000000U));
}

uint32_t BldcMtrDrv_Hal_Tmr_GetTickFreqHz(void)
{
    return BSP_TMR_TICK_FREQ_HZ;
}

void BldcMtrDrv_Hal_Tmr_RegisterCommCb(Hal_Tmr_CommCb_t cb, void *p_user_ctx)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_comm_cb  = cb;
    g_comm_ctx = p_user_ctx;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

void BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(uint32_t ticks)
{
    Hal_IrqState_t s;

    if (ticks == 0U)
    {
        if (g_comm_cb != NULL) { g_comm_cb(g_comm_ctx); }
        return;
    }

    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    NVIC_DisableIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
    R_GPT0->GTCCR[0]    = R_GPT0->GTCNT + ticks;
    R_GPT0->GTST_b.TCFA = 0U;
    R_BSP_IrqStatusClear(GPT0_CAPTURE_COMPARE_A_IRQn);
    NVIC_ClearPendingIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
    NVIC_EnableIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

void BldcMtrDrv_Hal_Tmr_StopCommCountdown(void)
{
    NVIC_DisableIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
    R_GPT0->GTST_b.TCFA = 0U;
    R_BSP_IrqStatusClear(GPT0_CAPTURE_COMPARE_A_IRQn);
    NVIC_ClearPendingIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
}

static Os_TickCb_t g_os_tick_cb = NULL;

void SysTick_Handler(void);

void SysTick_Handler(void)
{
    if (g_os_tick_cb != NULL)
    {
        g_os_tick_cb();
    }
}

uint8_t Os_Port_StartTick1ms(Os_TickCb_t cb)
{
    if (cb == NULL)
    {
        return 1U;
    }
    g_os_tick_cb = cb;
    /* Cortex-M4 SysTick configured for 1 kHz (1 ms) tick on 48 MHz ICLK. */
    if (SysTick_Config(BSP_TMR_TICK_FREQ_HZ / 1000U) != 0U)
    {
        g_os_tick_cb = NULL;
        return 2U;
    }
    return 0U;
}

void Os_Port_StopTick1ms(void)
{
    SysTick->CTRL &= ~(SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk);
    g_os_tick_cb   = NULL;
}

void BldcMtrDrv_Hal_Tmr_DelayNs(uint32_t ns)
{
    uint32_t start_ticks = R_GPT0->GTCNT;
    uint32_t wait_ticks  = (uint32_t)(((uint64_t)ns * (uint64_t)BSP_TMR_TICK_FREQ_HZ) / 1000000000ULL);
    if (wait_ticks == 0U) { wait_ticks = 1U; }
    while ((uint32_t)(R_GPT0->GTCNT - start_ticks) < wait_ticks)
    {
        /* Deterministic 48 MHz hardware-tick wait */
    }
}

/* --------------------------------------------------------------------------
 * HAL Implementations: Non-Blocking Telemetry UART (SCI1 @ 115200 8N1)
 * -------------------------------------------------------------------------- */

Hal_Status_t BldcMtrDrv_Hal_Uart_Init(Hal_UartPort_t port)
{
    (void)port;
    g_uart_head    = 0U;
    g_uart_tail    = 0U;
    g_uart_tx_busy = 0U;
    if (R_SCI_UART_Open(&g_uart1_ctrl, &g_uart1_cfg) != FSP_SUCCESS)
    {
        return HAL_ERR_HW;
    }
    return HAL_OK;
}

uint16_t BldcMtrDrv_Hal_Uart_TxFreeSpace(Hal_UartPort_t port)
{
    uint16_t used;
    (void)port;
    used = (uint16_t)((g_uart_head - g_uart_tail) & UART_RING_MASK);
    return (uint16_t)(UART_RING_MASK - used);
}

uint16_t BldcMtrDrv_Hal_Uart_Write(Hal_UartPort_t port, const uint8_t *p_data, uint16_t len)
{
    Hal_IrqState_t s;
    uint16_t       written = 0U;
    uint16_t       next;
    (void)port;

    if ((p_data == NULL) || (len == 0U)) { return 0U; }

    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    while (written < len)
    {
        next = (uint16_t)((g_uart_head + 1U) & UART_RING_MASK);
        if (next == g_uart_tail) { break; }
        g_uart_ring[g_uart_head] = p_data[written];
        g_uart_head = next;
        written++;
    }
    if ((g_uart_tx_busy == 0U) && (g_uart_tail != g_uart_head))
    {
        g_uart_tx_busy = 1U;
        g_uart_tx_byte = g_uart_ring[g_uart_tail];
        g_uart_tail    = (uint16_t)((g_uart_tail + 1U) & UART_RING_MASK);
        (void)R_SCI_UART_Write(&g_uart1_ctrl, &g_uart_tx_byte, 1U);
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return written;
}

/* --------------------------------------------------------------------------
 * HAL Implementations: Critical Sections & Watchdog
 * -------------------------------------------------------------------------- */

Hal_IrqState_t BldcMtrDrv_Hal_Irq_EnterCritical(void)
{
    uint32_t primask = 0U;
    __asm volatile ("MRS %0, primask" : "=r" (primask) :: "memory");
    __asm volatile ("CPSID i" ::: "memory");
    return primask;
}

void BldcMtrDrv_Hal_Irq_ExitCritical(Hal_IrqState_t state)
{
    __asm volatile ("MSR primask, %0" :: "r" (state) : "memory");
}

Hal_Status_t BldcMtrDrv_Hal_Wdog_Init(void)
{
    /* Register-start WDT0; safe with OFS0 = 0xFFFFFFFF and E2 Lite SWD debugging. */
    (void)R_WDT_Open(&g_wdt0_ctrl, &g_wdt0_cfg);
    return HAL_OK;
}

void BldcMtrDrv_Hal_Wdog_Refresh(void)
{
    (void)R_WDT_Refresh(&g_wdt0_ctrl);
}
