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
static uint32_t             g_pwm_freq_hz        = BSP_PWM_FREQ_HZ;
static uint32_t             g_pwm_period_counts  = BSP_PWM_PERIOD_COUNTS;
static uint8_t              g_pwm_initialized    = 0U;
static uint32_t             g_dead_time_ns       = BSP_PWM_DEAD_TIME_NS;
static Hal_HalfBridgeMode_t g_phase_hb_mode[HAL_PWM_PHASE_COUNT] = {
    HAL_HB_FLOAT, HAL_HB_FLOAT, HAL_HB_FLOAT
};
static uint16_t             g_phase_duty[HAL_PWM_PHASE_COUNT] = { 0U, 0U, 0U };

static uint8_t              g_uart_ring[BSP_UART_TX_RING_SIZE];
static volatile uint16_t    g_uart_head          = 0U;
static volatile uint16_t    g_uart_tail          = 0U;
static volatile uint8_t     g_uart_tx_busy       = 0U;
static uint8_t              g_uart_tx_byte       = 0U;

/**
 * @brief  Convert a logical HAL pin ID into a Renesas FSP port-pin bitfield.
 *
 * @param[in]  pin  Logical HAL pin identifier from @ref Hal_PinId_t.
 * @return     Packed 16-bit FSP @c bsp_io_port_pin_t value (port << 8 | pin).
 */
static inline bsp_io_port_pin_t Ra4m1_FspPin(Hal_PinId_t pin)
{
    return (bsp_io_port_pin_t)(((uint16_t)k_pin_map[pin].port << 8U) |
                                (uint16_t)k_pin_map[pin].pin);
}

/**
 * @brief  Read a digital input pin with optional BEMF comparator polarity inversion.
 *
 * Reads the raw IOPORT PIDR state via FSP @c R_BSP_PinRead() and applies
 * compile-time inversion when @c BSP_BEMF_COMP_INVERTED is non-zero.
 *
 * @param[in]  pin  Logical HAL pin identifier.
 * @return     Logic level (0 or 1) after optional comparator polarity normalization.
 */
static uint8_t Ra4m1_ReadRawPin(Hal_PinId_t pin)
{
    /* Read single-bit pin input state from RA4M1 PFS/PIDR register. */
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

/**
 * @brief  Compute the software XOR of the three BEMF comparator inputs (U ^ V ^ W).
 *
 * @return     1-bit XOR parity (0 or 1) representing combined zero-crossing state.
 */
static uint8_t Ra4m1_ComputeSwXor(void)
{
#if ((BSP_BEMF_COMP_A_PORT == 1U) && (BSP_BEMF_COMP_B_PORT == 1U) && (BSP_BEMF_COMP_C_PORT == 1U))
    /* Fast single-register atomic read of all 3 BEMF comparators on Port 1
     * (P102, P106, P107). Critical at 20/24 kHz (especially in -O0 Debug builds)
     * so sampling completes well inside the narrow high-side ON pulse at crest. */
    uint16_t pidr = R_PORT1->PIDR;
    uint8_t  a    = (uint8_t)((pidr >> BSP_BEMF_COMP_A_PIN) & 0x01U);
    uint8_t  b    = (uint8_t)((pidr >> BSP_BEMF_COMP_B_PIN) & 0x01U);
    uint8_t  c    = (uint8_t)((pidr >> BSP_BEMF_COMP_C_PIN) & 0x01U);
#if (BSP_BEMF_COMP_INVERTED != 0U)
    a ^= 0x01U;
    b ^= 0x01U;
    c ^= 0x01U;
#endif
    return (uint8_t)((a ^ b ^ c) & 0x01U);
#else
    uint8_t a = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_A);
    uint8_t b = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_B);
    uint8_t c = Ra4m1_ReadRawPin(HAL_PIN_BEMF_COMP_C);
    return (uint8_t)((a ^ b ^ c) & 0x01U);
#endif
}

/**
 * @brief  Read the effective BEMF XOR logic level according to the active BEMF mode.
 *
 * @return     1-bit BEMF XOR level (0 or 1) from either 3-pin software XOR or
 *             a single hardware-XORed input pin.
 */
static uint8_t Ra4m1_ReadBemfXorLevel(void)
{
    return (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
         ? Ra4m1_ComputeSwXor()
         : Ra4m1_ReadRawPin(HAL_PIN_BEMF_XOR);
}

/**
 * @brief  Pack the current BEMF comparator input(s) into a change-detection token.
 *
 * In 3-pin software-XOR mode, encodes all three comparator bits (A<<2 | B<<1 | C)
 * so transitions on individual phases are distinguished even if parity repeats.
 *
 * @return     3-bit comparator state token (3-pin mode) or 1-bit XOR level (HW-XOR mode).
 */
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

/**
 * @brief  Sample BEMF comparator pins, detect zero-crossing transitions, and
 *         dispatch the registered ZC callback with a 48 MHz GPT0 timestamp.
 *
 * Invoked from the 16 kHz GPT1 crest ISR while high-side PWM is active and the
 * motor virtual neutral sits near VBUS/2. Supports both legacy 3-sample majority
 * voting and token-based edge detection with rollback support.
 */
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
        /* Save previous token so upper layer can roll back rejected/blanked edges. */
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

/**
 * @brief  Program static GTIOR pin action and output-enable bits for a GPT pin.
 *
 * Called once while the GPT counter is stopped so triangle-wave toggle polarity
 * is locked in hardware and never disturbed during live commutation.
 *
 * @param[in]  p_pin  Pointer to GPT channel/pin descriptor (GTIOCA or GTIOCB).
 * @param[in]  gtio   5-bit GTIOA/GTIOB output-control encoding (HS or LS toggle).
 */
static void Ra4m1_GptInitPinRole(const Ra4m1_PwmPin_t *p_pin, uint32_t gtio)
{
    uint32_t gtior = p_pin->p_reg->GTIOR;

    if (p_pin->is_pin_b != 0U)
    {
        /* Preserve GTIOCA half [15:0]; program GTIOB [20:16] and OBE (bit 24). */
        gtior &= GPT_GTIOR_A_MASK;
        gtior |= ((gtio & 0x1FUL) << 16U) | GPT_GTIOR_OBE_BIT;
    }
    else
    {
        /* Preserve GTIOCB half [31:16]; program GTIOA [4:0] and OAE (bit 8). */
        gtior &= GPT_GTIOR_B_MASK;
        gtior |= (gtio & 0x1FUL) | GPT_GTIOR_OAE_BIT;
    }
    p_pin->p_reg->GTIOR = gtior;
}

/**
 * @brief  Select synchronous trough-latched output duty forcing in GTUDDTYC.
 *
 * Updates OADTY[1:0] or OBDTY[1:0] while keeping OADTYR/OBDTYR set so releasing
 * a forced 0% or 100% output restores the internal compare toggle state cleanly.
 *
 * @param[in]  p_pin     Pointer to GPT channel/pin descriptor.
 * @param[in]  dty_mode  2-bit duty mode: @c GPT_DTY_PWM (0), @c GPT_DTY_LOW (2),
 *                       or @c GPT_DTY_HIGH (3).
 */
static void Ra4m1_GptSetDutyMode(const Ra4m1_PwmPin_t *p_pin, uint32_t dty_mode)
{
    /* Clear immediate-force bits (OmDTYF) and preserve UD=1 and OmDTYR=1. */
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

/**
 * @brief  Write the single-buffered compare register for a GPT PWM pin.
 *
 * Writes GTCCRC (@c GTCCR[2]) for GTIOCA or GTCCRE (@c GTCCR[3]) for GTIOCB,
 * respecting the RA4M1 hardware register order where GTCCRE precedes GTCCRD.
 *
 * @param[in]  p_pin    Pointer to GPT channel/pin descriptor.
 * @param[in]  cmp_val  Compare threshold in 48 MHz GPT timer counts.
 */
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

/**
 * @brief  Configure one RA4M1 GPT channel for synchronized 16 kHz triangle-wave PWM.
 *
 * Enables the GPT module clock, unlocks GTWP, selects Triangle-wave PWM mode 1
 * (MD = 4) at 48 MHz PCLKD/1, enables single-buffered compare transfers
 * (GTCCRC->GTCCRA, GTCCRE->GTCCRB), enables hardware GTSTR lockstep start,
 * and forces both outputs LOW until commanded.
 *
 * @param[in]  p_gpt    Pointer to the target GPT peripheral register block.
 * @param[in]  channel  Hardware GPT channel index (1, 2, 3, 4, or 7).
 */
static void Ra4m1_GptConfigurePwmTimer(R_GPT0_Type *p_gpt, uint32_t channel)
{
    const uint32_t period = g_pwm_period_counts;
    const uint32_t mid    = period / 2U;

    /* Release module-stop state for this GPT channel in MSTPCRD. */
    R_BSP_MODULE_START(FSP_IP_GPT, channel);

    p_gpt->GTWP     = 0xA500UL;            /* Disable write protection            */
    p_gpt->GTCR     = 0UL;                 /* Stop timer, TPCS = PCLKD/1 (48 MHz) */
    p_gpt->GTSSR    = (1UL << 31U);        /* CSTRT = 1: enable start via GTSTR   */
    p_gpt->GTPSR    = (1UL << 31U);        /* CSTOP = 1: enable stop via GTSTP    */
    p_gpt->GTCR     = (4UL << 16U);        /* MD = 4: Triangle-wave PWM mode 1    */
    p_gpt->GTPR     = period;
    p_gpt->GTPBR    = period;
    p_gpt->GTCNT    = 0UL;
    /* Enable single buffer: BD=0, CCRA=01b (GTCCRC->GTCCRA), CCRB=01b (GTCCRE->GTCCRB),
     * PR=01b (GTPBR->GTPR) so period and compare updates latch synchronously at trough. */
    p_gpt->GTBER    = (1UL << 16U) | (1UL << 18U) | (1UL << 20U);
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
 *
 * Fires at the exact center of the active high-side PWM ON-pulse:
 *  1) Triggers ADC0 single-scan so CSO measures true phase current
 *     through the low-side shunt R33 after turn-on ringing has settled.
 *  2) Samples the 3 BEMF comparators while virtual neutral = VBUS/2.
 */
void gpt1_pwm_crest_isr(void)
{
    /* Clear GPT1 crest overflow flag and ICU IELSR interrupt status. */
    R_GPT1->GTST_b.TCFPO = 0U;
    R_BSP_IrqStatusClear(GPT1_COUNTER_OVERFLOW_IRQn);
    g_dbg_pwm_isr_cnt++;

    if (g_adc_ready != 0U)
    {
        /* Direct 1-cycle ADC0 scan trigger at exact PWM crest (avoids FSP call
         * latency so both ADC0 and BEMF pins sample inside the narrow HS-ON window
         * at 20/24 kHz, including -O0 Debug builds). */
        R_ADC0->ADCSR_b.ADST = 1U;
    }

    if ((g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ) &&
        (g_zc_monitor_en != 0U))
    {
        Ra4m1_SampleBemfPinsAndNotify();
    }
}

/**
 * @brief  GPT5 blanking overflow ISR placeholder retained in vector_data.c slot 1.
 *
 * Stops GPT5 and clears both the timer overflow flag and ICU interrupt flag.
 */
void gpt5_blanking_overflow_isr(void)
{
    R_GPT5->GTCR_b.CST   = 0U;
    R_GPT5->GTST_b.TCFPO = 0U;
    R_BSP_IrqStatusClear(GPT5_COUNTER_OVERFLOW_IRQn);
}

/**
 * @brief  32-bit one-shot commutation countdown expiry ISR (GPT0 GTCCRA compare match).
 *
 * Masks the GPT0 Compare-Match A NVIC line to enforce one-shot semantics,
 * clears GTST.TCFA and the ICU flag, and invokes the registered commutation callback.
 */
void gpt0_comm_compare_a_isr(void)
{
    /* Disable IRQ first to guarantee strictly one-shot commutation firing. */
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

/**
 * @brief  FSP ADC0 scan-complete callback delivering CSA and VBUS raw counts.
 *
 * Reads AN022 (CSO shunt current) and optional VBUS channel (or nominal raw
 * constant when no analog divider is populated), updates peak/latest debug
 * counters, and forwards the sample pair to the registered HAL EOC callback.
 *
 * @param[in]  p_args  FSP ADC callback arguments structure.
 */
void adc_callback(adc_callback_args_t *p_args)
{
    uint16_t raw_i    = 0U;
    uint16_t raw_vbus = 0U;

    if ((p_args != NULL) && (p_args->event == ADC_EVENT_SCAN_COMPLETE))
    {
        /* Direct 1-cycle ADC0 result register read (avoids FSP call overhead at 20/24 kHz). */
        raw_i = R_ADC0->ADDR[BSP_ADC_CH_CSA];
        g_dbg_adc_last_raw_i = raw_i;
        if (raw_i > g_dbg_adc_max_raw_i)
        {
            g_dbg_adc_max_raw_i = raw_i;
        }
#if (BSP_HAS_VBUS_ADC != 0U)
        raw_vbus = R_ADC0->ADDR[BSP_ADC_CH_VBUS];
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

/**
 * @brief  FSP ICU IRQ0 callback for TLE9563 active-low INTN fault assertion.
 *
 * @param[in]  p_args  FSP external IRQ callback arguments (unused).
 */
void intn_fault_callback(external_irq_callback_args_t *p_args)
{
    (void)p_args;
    if (g_intn_cb != NULL)
    {
        g_intn_cb(g_intn_ctx);
    }
}

/**
 * @brief  FSP SPI1 transfer-completion callback for both sync and async transfers.
 *
 * Records completion/error status flags; if an asynchronous transfer is active,
 * deasserts software CSN (D8), timestamps the rising edge in 48 MHz GPT0 ticks
 * to enforce TLE956x t_CSN(high) >= 3.5 us, and invokes the user callback.
 *
 * @param[in]  p_args  FSP SPI callback arguments containing transfer event status.
 */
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

        /* Deassert CSN high and capture GPT0 timestamp for t_CSN(high) guard. */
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

/**
 * @brief  FSP SCI1 UART TX-complete callback draining the software ring buffer.
 *
 * Dequeues and starts the next byte from @c g_uart_ring until empty, then clears
 * @c g_uart_tx_busy.
 *
 * @param[in]  p_args  FSP UART callback arguments structure.
 */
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

/**
 * @brief  Initialize synchronized 16 kHz 6-PWM complementary outputs on GPT1/2/3/4/7.
 *
 * Configures all five GPT timers in Triangle-wave PWM mode 1, locks static HS/LS
 * GTIOR toggle roles while stopped, starts all five counters in hardware lockstep
 * via @c R_GPT0->GTSTR, clears immediate force bits while keeping outputs LOW,
 * and enables the GPT1 crest overflow ISR at NVIC priority 2.
 *
 * @return HAL_OK on success.
 */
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

    /* Enable master PWM crest ISR (GPT1 overflow at GTCNT = g_pwm_period_counts). */
    R_BSP_IrqCfgEnable(GPT1_COUNTER_OVERFLOW_IRQn, 2U, NULL);
    g_pwm_initialized = 1U;
    return HAL_OK;
}

/**
 * @brief  Select 3-PWM or complementary 6-PWM modulation mode.
 *
 * @param[in]  mode  Target PWM modulation mode (@c HAL_PWM_MODE_3PWM or @c HAL_PWM_MODE_6PWM).
 * @return     HAL_OK.
 */
Hal_Status_t BldcMtrDrv_Hal_Pwm_SetMode(Hal_PwmMode_t mode)
{
    g_pwm_mode = mode;
    return HAL_OK;
}

/**
 * @brief  Query the currently active PWM modulation mode.
 *
 * @return Active @ref Hal_PwmMode_t setting.
 */
Hal_PwmMode_t BldcMtrDrv_Hal_Pwm_GetMode(void)
{
    return g_pwm_mode;
}

/**
 * @brief  Configure the master GPT triangle-wave PWM carrier frequency.
 *
 * Supports 16 kHz (1500 counts), 20 kHz (1200 counts), and 24 kHz (1000 counts)
 * at PCLKD = 48 MHz. When the GPT timers are already running, stops all five
 * channels synchronously via @c GTSTP, updates @c GTPR/@c GTPBR and resets
 * @c GTCNT = 0, then restarts them in exact hardware lockstep via @c GTSTR.
 *
 * @param[in]  freq_hz  Target PWM carrier frequency in Hz (16000, 20000, or 24000).
 * @return     HAL_OK on success, or HAL_ERR_PARAM if @p freq_hz is not supported.
 */
Hal_Status_t BldcMtrDrv_Hal_Pwm_SetFreqHz(uint32_t freq_hz)
{
    uint32_t new_period;
    uint32_t irq_state;

    if ((freq_hz != (uint32_t)HAL_PWM_FREQ_16KHZ) &&
        (freq_hz != (uint32_t)HAL_PWM_FREQ_20KHZ) &&
        (freq_hz != (uint32_t)HAL_PWM_FREQ_24KHZ))
    {
        return HAL_ERR_PARAM;
    }

    if (freq_hz == g_pwm_freq_hz)
    {
        return HAL_OK;
    }

    new_period = BSP_PWM_TIMER_CLOCK_HZ / (2U * freq_hz);

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_pwm_freq_hz       = freq_hz;
    g_pwm_period_counts = new_period;

    if (g_pwm_initialized != 0U)
    {
        uint8_t  p;
        uint32_t dt_counts = (uint32_t)(((uint64_t)g_dead_time_ns *
                                         (uint64_t)BSP_PWM_TIMER_CLOCK_HZ) / 1000000000ULL);
        uint8_t  upd_mask  = 0U;
        uint32_t cmp_hs_arr[HAL_PWM_PHASE_COUNT];
        uint32_t cmp_ls_arr[HAL_PWM_PHASE_COUNT];

        /* Precompute rescaled compare thresholds BEFORE touching any GPT register
         * so the critical hardware staging burst completes in < 0.3 us. */
        for (p = 0U; p < (uint8_t)HAL_PWM_PHASE_COUNT; p++)
        {
            if ((g_phase_hb_mode[p] == HAL_HB_PWM) &&
                (g_phase_duty[p] > 0U) &&
                (g_phase_duty[p] < HAL_PWM_DUTY_MAX))
            {
                uint32_t duty_counts = ((uint32_t)g_phase_duty[p] * new_period) / HAL_PWM_DUTY_MAX;
                uint32_t cmp_hs      = new_period - duty_counts;
                uint32_t cmp_ls;
                if (cmp_hs < (dt_counts + 1U)) { cmp_hs = dt_counts + 1U; }
                if (cmp_hs >= new_period)      { cmp_hs = new_period - 1U; }
                cmp_ls = (cmp_hs > dt_counts) ? (cmp_hs - dt_counts) : 1U;

                cmp_hs_arr[p] = cmp_hs;
                cmp_ls_arr[p] = cmp_ls;
                upd_mask      = (uint8_t)(upd_mask | (uint8_t)(1U << p));
            }
        }

        /* Wait until GPT1 is counting UP (TUCF == 1) and safely past trough
         * (GTCNT >= 48) so the next trough is guaranteed > 20..30 us away.
         * This prevents a trough from occurring mid-write and skewing GPT1..7! */
        while ((R_GPT1->GTST_b.TUCF == 0U) || (R_GPT1->GTCNT < 48UL))
        {
            /* Bounded wait <= half PWM period (~20..30 us max). */
        }

        R_GPT1->GTPBR  = new_period;
        R_GPT2->GTPBR  = new_period;
        R_GPT3->GTPBR  = new_period;
        R_GPT4->GTPBR  = new_period;
        R_GPT7->GTPBR  = new_period;

        for (p = 0U; p < (uint8_t)HAL_PWM_PHASE_COUNT; p++)
        {
            if ((upd_mask & (uint8_t)(1U << p)) != 0U)
            {
                Ra4m1_GptSetCompare(&k_phase_hw[p].hs, cmp_hs_arr[p]);
                if (g_pwm_mode != HAL_PWM_MODE_3PWM)
                {
                    Ra4m1_GptSetCompare(&k_phase_hw[p].ls, cmp_ls_arr[p]);
                }
            }
        }
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    return HAL_OK;
}

/**
 * @brief  Query the active master PWM carrier frequency in Hz.
 *
 * @return Active PWM carrier frequency (16000, 20000, or 24000 Hz).
 */
uint32_t BldcMtrDrv_Hal_Pwm_GetFreqHz(void)
{
    return g_pwm_freq_hz;
}

/**
 * @brief  Set the software-computed dead-time inserted between HS and LS compare thresholds.
 *
 * @param[in]  dead_time_ns  Dead-time duration in nanoseconds.
 */
void BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(uint32_t dead_time_ns)
{
    g_dead_time_ns = dead_time_ns;
}

/**
 * @brief  Query the configured dead-time duration in nanoseconds.
 *
 * @return Configured dead-time in nanoseconds.
 */
uint32_t BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(void)
{
    return g_dead_time_ns;
}

/**
 * @brief  Command a single half-bridge phase to FLOAT, LOW, HIGH, or PWM with dead-time.
 *
 * Atomically updates single-buffered GTCCRC/GTCCRE compare thresholds and
 * trough-latched GTUDDTYC duty forcing inside a PRIMASK critical section.
 *
 * @param[in]  phase          Target motor phase (A, B, or C).
 * @param[in]  hb_mode        Desired half-bridge drive state.
 * @param[in]  duty_permille  PWM duty cycle in permille (0..1000); used in @c HAL_HB_PWM.
 */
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
    g_phase_hb_mode[phase] = hb_mode;
    g_phase_duty[phase]    = duty_permille;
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

            duty_counts = ((uint32_t)duty_permille * g_pwm_period_counts) / HAL_PWM_DUTY_MAX;
            dt_counts   = (uint32_t)(((uint64_t)g_dead_time_ns * (uint64_t)BSP_PWM_TIMER_CLOCK_HZ) / 1000000000ULL);

            /* HS is HIGH when GTCNT >= cmp_hs; LS is HIGH when GTCNT < cmp_ls.
             * Both GTCCR buffers and GTUDDTYC update synchronously at trough. */
            cmp_hs = g_pwm_period_counts - duty_counts;
            if (cmp_hs < (dt_counts + 1U))
            {
                cmp_hs = dt_counts + 1U;
            }
            if (cmp_hs >= g_pwm_period_counts)
            {
                cmp_hs = g_pwm_period_counts - 1U;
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

/**
 * @brief  Update PWM duty cycle on a phase in active @c HAL_HB_PWM mode.
 *
 * @param[in]  phase          Target motor phase (A, B, or C).
 * @param[in]  duty_permille  PWM duty cycle in permille (0..1000).
 */
void BldcMtrDrv_Hal_Pwm_SetDuty(Hal_PwmPhase_t phase, uint16_t duty_permille)
{
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(phase, HAL_HB_PWM, duty_permille);
}

/**
 * @brief  Release compare-match PWM output on the specified phase.
 *
 * @param[in]  phase  Target motor phase (A, B, or C).
 */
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

/**
 * @brief  Tri-state (float) a single phase half-bridge by forcing HS and LS LOW.
 *
 * @param[in]  phase  Target motor phase (A, B, or C).
 */
void BldcMtrDrv_Hal_Pwm_Disable(Hal_PwmPhase_t phase)
{
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(phase, HAL_HB_FLOAT, 0U);
}

/**
 * @brief  Immediately tri-state all three inverter half-bridges (safe coast state).
 */
void BldcMtrDrv_Hal_Pwm_AllOff(void)
{
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(HAL_PWM_PHASE_A, HAL_HB_FLOAT, 0U);
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(HAL_PWM_PHASE_B, HAL_HB_FLOAT, 0U);
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(HAL_PWM_PHASE_C, HAL_HB_FLOAT, 0U);
}

/* --------------------------------------------------------------------------
 * HAL Implementations: ADC
 * -------------------------------------------------------------------------- */

/**
 * @brief  Open and configure RA4M1 ADC0 for 12-bit single-scan CSA/VBUS sampling.
 *
 * Sets @c g_adc_ready once FSP @c R_ADC_Open() and @c R_ADC_ScanCfg() succeed
 * so the 16 kHz GPT1 crest ISR can trigger conversions safely.
 *
 * @return HAL_OK on success, or HAL_ERR_HW if FSP ADC initialization fails.
 */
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

/**
 * @brief  Register the end-of-conversion callback invoked from @c adc_callback().
 *
 * @param[in]  cb          Callback function pointer (or NULL to unregister).
 * @param[in]  p_user_ctx  Opaque user context forwarded to @p cb.
 */
void BldcMtrDrv_Hal_Adc_RegisterEocCb(Hal_Adc_EocCb_t cb, void *p_user_ctx)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_adc_eoc_cb  = cb;
    g_adc_eoc_ctx = p_user_ctx;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Software-trigger a single ADC0 scan conversion.
 */
void BldcMtrDrv_Hal_Adc_TriggerScan(void)
{
    (void)R_ADC_ScanStart(&g_adc0_ctrl);
}

/* --------------------------------------------------------------------------
 * HAL Implementations: GPIO & BEMF Zero-Crossing Capture
 * -------------------------------------------------------------------------- */

/**
 * @brief  Initialize external fault IRQ (ICU IRQ0 on P105 / D2) for TLE9563 INTN.
 *
 * @return HAL_OK on success, or HAL_ERR_HW if FSP ICU open fails.
 */
Hal_Status_t BldcMtrDrv_Hal_Gpio_Init(void)
{
    /* Open ICU IRQ0 for TLE9563 INTN on D2 (P105). */
    if (R_ICU_ExternalIrqOpen(&g_external_irq_intn_ctrl, &g_external_irq_intn_cfg) != FSP_SUCCESS)
    {
        return HAL_ERR_HW;
    }
    return HAL_OK;
}

/**
 * @brief  Read the logic level of a logical HAL GPIO pin.
 *
 * Returns the software XOR parity when reading @c HAL_PIN_BEMF_XOR in 3-pin
 * software-XOR mode; otherwise reads the mapped physical pin.
 *
 * @param[in]  pin  Logical HAL pin identifier.
 * @return     Pin logic level (0 or 1), or 0 if @p pin is out of range.
 */
uint8_t BldcMtrDrv_Hal_Gpio_Read(Hal_PinId_t pin)
{
    if (pin >= HAL_PIN_COUNT) { return 0U; }
    if ((pin == HAL_PIN_BEMF_XOR) && (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN))
    {
        return Ra4m1_ComputeSwXor();
    }
    return Ra4m1_ReadRawPin(pin);
}

/**
 * @brief  Configure BEMF sensing mode (3-pin software XOR vs single hardware XOR)
 *         and resynchronize edge-detection baselines atomically.
 *
 * @param[in]  mode  Target @ref Hal_BemfMode_t selection.
 */
void BldcMtrDrv_Hal_Gpio_SetBemfMode(Hal_BemfMode_t mode)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_bemf_mode          = mode;
    g_sw_xor_prev        = Ra4m1_ReadBemfXorLevel();
    g_sw_sample_prev     = Ra4m1_ReadBemfSampleToken();
    g_sw_sample_rollback = g_sw_sample_prev;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Query the active BEMF sensing mode.
 *
 * @return Active @ref Hal_BemfMode_t value.
 */
Hal_BemfMode_t BldcMtrDrv_Hal_Gpio_GetBemfMode(void)
{
    return g_bemf_mode;
}

/**
 * @brief  Configure BEMF sampling mode (16 kHz PWM-synchronized vs external IRQ)
 *         and refresh edge-detection baselines atomically.
 *
 * @param[in]  sample_mode  Target @ref Hal_BemfSampleMode_t selection.
 */
void BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(Hal_BemfSampleMode_t sample_mode)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_bemf_sample_mode   = sample_mode;
    g_sw_xor_prev        = Ra4m1_ReadBemfXorLevel();
    g_sw_sample_prev     = Ra4m1_ReadBemfSampleToken();
    g_sw_sample_rollback = g_sw_sample_prev;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Query the active BEMF sampling mode.
 *
 * @return Active @ref Hal_BemfSampleMode_t value.
 */
Hal_BemfSampleMode_t BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(void)
{
    return g_bemf_sample_mode;
}

/**
 * @brief  Drive a logical HAL output pin HIGH or LOW via FSP IOPORT.
 *
 * @param[in]  pin    Logical HAL pin identifier.
 * @param[in]  level  Output logic level (0 = LOW, non-zero = HIGH).
 */
void BldcMtrDrv_Hal_Gpio_Write(Hal_PinId_t pin, uint8_t level)
{
    if (pin >= HAL_PIN_COUNT) { return; }
    (void)R_IOPORT_PinWrite(&g_ioport_ctrl,
                            Ra4m1_FspPin(pin),
                            (level != 0U) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

/**
 * @brief  Register the gate-driver fault callback for the INTN external IRQ.
 *
 * @param[in]  pin         Logical pin ID (must be @c HAL_PIN_GATEDRV_FAULT).
 * @param[in]  cb          Fault callback function pointer.
 * @param[in]  p_user_ctx  Opaque user context forwarded to @p cb.
 */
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

/**
 * @brief  Enable the ICU IRQ0 external fault interrupt on the INTN pin.
 *
 * @param[in]  pin  Logical pin ID (must be @c HAL_PIN_GATEDRV_FAULT).
 */
void BldcMtrDrv_Hal_Gpio_EnableFaultIrq(Hal_PinId_t pin)
{
    if (pin == HAL_PIN_GATEDRV_FAULT)
    {
        (void)R_ICU_ExternalIrqEnable(&g_external_irq_intn_ctrl);
    }
}

/**
 * @brief  Register the BEMF zero-crossing callback.
 *
 * @param[in]  pin         Logical pin ID (must be @c HAL_PIN_BEMF_XOR).
 * @param[in]  cb          Zero-crossing callback function pointer.
 * @param[in]  p_user_ctx  Opaque user context forwarded to @p cb.
 */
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

/**
 * @brief  Arm BEMF zero-crossing monitoring and snapshot current comparator state.
 *
 * @param[in]  pin  Logical pin ID (must be @c HAL_PIN_BEMF_XOR).
 */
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

/**
 * @brief  Roll back the last 16 kHz BEMF sample token after a rejected/blanked edge.
 *
 * Ensures a valid transition that occurred during commutation blanking is
 * re-detected on the next 16 kHz PWM crest once blanking expires.
 */
void BldcMtrDrv_Hal_Gpio_RejectZcEdge(void)
{
    if (g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        g_sw_sample_prev = g_sw_sample_rollback;
    }
}

/**
 * @brief  Disable BEMF zero-crossing monitoring.
 *
 * @param[in]  pin  Logical pin ID (must be @c HAL_PIN_BEMF_XOR).
 */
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

/**
 * @brief  Open RA4M1 SPI1 (Mode 1: CPOL=0, CPHA=1, LSB-first, 4 MHz) and
 *         initialize software CSN (D8) HIGH.
 *
 * @param[in]  dev  Logical SPI device identifier (unused; single TLE9563 bus).
 * @return     HAL_OK on success, or HAL_ERR_HW if @c R_SPI_Open() fails.
 */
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

/**
 * @brief  Start a non-blocking full-duplex SPI1 transfer with software CSN control.
 *
 * Enforces TLE956x minimum inter-frame CSN high time (t_CSN(high) >= 3.5 us =
 * 168 ticks at 48 MHz) without spinning; returns @c HAL_ERR_BUSY if a transfer
 * is already in progress or the CSN quiet window has not yet elapsed.
 *
 * @param[in]  dev         Logical SPI device identifier (unused).
 * @param[in]  p_tx        Pointer to transmit byte buffer (must be non-NULL).
 * @param[out] p_rx        Pointer to receive byte buffer (may be NULL).
 * @param[in]  len         Number of bytes to exchange (must be > 0).
 * @param[in]  cb          Completion callback invoked from @c spi_callback().
 * @param[in]  p_user_ctx  Opaque user context forwarded to @p cb.
 * @return     HAL_OK if started, HAL_ERR_PARAM on invalid args, HAL_ERR_BUSY if
 *             busy or in CSN guard interval, or HAL_ERR_HW on FSP error.
 */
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

    /* Assert CSN low and start interrupt-driven FSP SPI1 transfer. */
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

/**
 * @brief  Check whether an asynchronous SPI1 transfer is currently in progress.
 *
 * @param[in]  dev  Logical SPI device identifier (unused).
 * @return     Non-zero if busy, 0 if idle.
 */
uint8_t BldcMtrDrv_Hal_Spi_IsBusy(Hal_SpiDev_t dev)
{
    (void)dev;
    return g_spi_async_busy;
}

/**
 * @brief  Perform a blocking full-duplex SPI1 transfer with software CSN control.
 *
 * Intended for initialization and diagnostic readbacks outside the real-time loop.
 *
 * @param[in]  dev   Logical SPI device identifier (unused).
 * @param[in]  p_tx  Pointer to transmit byte buffer (must be non-NULL).
 * @param[out] p_rx  Pointer to receive byte buffer (may be NULL).
 * @param[in]  len   Number of bytes to exchange (must be > 0).
 * @return     HAL_OK on success, HAL_ERR_PARAM on invalid args, HAL_ERR_TIMEOUT
 *             if completion callback does not arrive, or HAL_ERR_HW on error.
 */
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

    /* Poll for spi_callback() completion with bounded spin timeout. */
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

/**
 * @brief  Initialize GPT0 as a 32-bit free-running 48 MHz timebase and
 *         GTCCRA one-shot commutation countdown timer.
 *
 * Configures GPT0 in saw-wave up-count mode with full 32-bit period (0xFFFFFFFF),
 * configures the Compare-Match A IRQ at NVIC priority 1 (initially masked),
 * and starts the counter.
 *
 * @return HAL_OK on success.
 */
Hal_Status_t BldcMtrDrv_Hal_Tmr_Init(void)
{
    /* GPT0: 32-bit free-running 48 MHz counter + GTCCRA commutation compare. */
    R_BSP_MODULE_START(FSP_IP_GPT, 0U);
    R_GPT0->GTWP     = 0xA500UL;      /* Unlock GPT0 register write protection */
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

/**
 * @brief  Read the raw 32-bit 48 MHz hardware counter value from GPT0.
 *
 * @return Current @c R_GPT0->GTCNT tick count.
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetTicks(void)
{
    return R_GPT0->GTCNT;
}

/**
 * @brief  Return a monotonic microsecond timestamp accumulated in 64-bit ticks.
 *
 * Extends the 32-bit 48 MHz GPT0 counter (which wraps every ~89.48 s) into a
 * 64-bit accumulator inside a critical section so microsecond deltas remain
 * glitch-free across 32-bit counter wraparound.
 *
 * @return Monotonic elapsed time in microseconds (truncated to 32 bits).
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetUs(void)
{
    static uint32_t s_prev_cnt  = 0U;
    static uint64_t s_acc_ticks = 0ULL;
    Hal_IrqState_t  s           = BldcMtrDrv_Hal_Irq_EnterCritical();
    uint32_t        now_cnt     = R_GPT0->GTCNT;
    uint64_t        ticks;

    /* Unsigned 32-bit subtraction handles GTCNT wraparound seamlessly. */
    s_acc_ticks += (uint64_t)(uint32_t)(now_cnt - s_prev_cnt);
    s_prev_cnt   = now_cnt;
    ticks        = s_acc_ticks;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return (uint32_t)(ticks / (uint64_t)(BSP_TMR_TICK_FREQ_HZ / 1000000U));
}

/**
 * @brief  Return the hardware timer tick frequency in Hertz (48 MHz).
 *
 * @return Timer clock frequency in Hz (@c BSP_TMR_TICK_FREQ_HZ).
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetTickFreqHz(void)
{
    return BSP_TMR_TICK_FREQ_HZ;
}

/**
 * @brief  Register the callback invoked when the one-shot commutation countdown expires.
 *
 * @param[in]  cb          Commutation callback function pointer.
 * @param[in]  p_user_ctx  Opaque user context forwarded to @p cb.
 */
void BldcMtrDrv_Hal_Tmr_RegisterCommCb(Hal_Tmr_CommCb_t cb, void *p_user_ctx)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_comm_cb  = cb;
    g_comm_ctx = p_user_ctx;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Arm the GPT0 GTCCRA one-shot commutation countdown timer.
 *
 * Programs @c GTCCR[0] = GTCNT + ticks atomically, clears stale GTST.TCFA,
 * ICU, and NVIC pending flags, and enables the Compare-Match A interrupt.
 * If @p ticks is 0, fires the callback immediately.
 *
 * @param[in]  ticks  Countdown delay in 48 MHz GPT0 timer ticks.
 */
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
    /* Schedule absolute 32-bit compare match relative to current GTCNT. */
    R_GPT0->GTCCR[0]    = R_GPT0->GTCNT + ticks;
    R_GPT0->GTST_b.TCFA = 0U;
    R_BSP_IrqStatusClear(GPT0_CAPTURE_COMPARE_A_IRQn);
    NVIC_ClearPendingIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
    NVIC_EnableIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

/**
 * @brief  Disarm any pending GPT0 GTCCRA commutation countdown and clear flags.
 */
void BldcMtrDrv_Hal_Tmr_StopCommCountdown(void)
{
    NVIC_DisableIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
    R_GPT0->GTST_b.TCFA = 0U;
    R_BSP_IrqStatusClear(GPT0_CAPTURE_COMPARE_A_IRQn);
    NVIC_ClearPendingIRQ(GPT0_CAPTURE_COMPARE_A_IRQn);
}

static Os_TickCb_t g_os_tick_cb = NULL;

void SysTick_Handler(void);

/**
 * @brief  Cortex-M4 SysTick exception handler firing every 1 ms for the OS scheduler.
 */
void SysTick_Handler(void)
{
    if (g_os_tick_cb != NULL)
    {
        g_os_tick_cb();
    }
}

/**
 * @brief  Configure and start the 1 kHz (1 ms) Cortex-M4 SysTick OS timer.
 *
 * @param[in]  cb  1 ms OS tick callback invoked from @c SysTick_Handler().
 * @return     0 on success, 1 if @p cb is NULL, or 2 if @c SysTick_Config() fails.
 */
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

/**
 * @brief  Stop the 1 ms Cortex-M4 SysTick timer and unregister the OS callback.
 */
void Os_Port_StopTick1ms(void)
{
    SysTick->CTRL &= ~(SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk);
    g_os_tick_cb   = NULL;
}

/**
 * @brief  Busy-wait for at least @p ns nanoseconds using the 48 MHz GPT0 counter.
 *
 * @param[in]  ns  Minimum delay duration in nanoseconds.
 */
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

/**
 * @brief  Initialize SCI1 UART (115200 8N1) and reset the TX software ring buffer.
 *
 * @param[in]  port  Logical UART port identifier (unused; single SCI1 telemetry port).
 * @return     HAL_OK on success, or HAL_ERR_HW if @c R_SCI_UART_Open() fails.
 */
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

/**
 * @brief  Query the number of free bytes available in the UART TX ring buffer.
 *
 * @param[in]  port  Logical UART port identifier (unused).
 * @return     Available byte capacity before the ring buffer fills.
 */
uint16_t BldcMtrDrv_Hal_Uart_TxFreeSpace(Hal_UartPort_t port)
{
    uint16_t used;
    (void)port;
    used = (uint16_t)((g_uart_head - g_uart_tail) & UART_RING_MASK);
    return (uint16_t)(UART_RING_MASK - used);
}

/**
 * @brief  Enqueue bytes into the non-blocking SCI1 TX ring buffer and kick TX if idle.
 *
 * @param[in]  port    Logical UART port identifier (unused).
 * @param[in]  p_data  Pointer to source byte buffer.
 * @param[in]  len     Number of bytes requested to enqueue.
 * @return     Actual number of bytes enqueued (may be less than @p len if full).
 */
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
        /* Prime the first byte; subsequent bytes are chained in uart_callback(). */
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

/**
 * @brief  Enter a nestable critical section by saving PRIMASK and masking IRQs.
 *
 * @return Previous Cortex-M4 PRIMASK register value to restore on exit.
 */
Hal_IrqState_t BldcMtrDrv_Hal_Irq_EnterCritical(void)
{
    uint32_t primask = 0U;
    __asm volatile ("MRS %0, primask" : "=r" (primask) :: "memory");
    __asm volatile ("CPSID i" ::: "memory");
    return primask;
}

/**
 * @brief  Exit a critical section by restoring the saved PRIMASK value.
 *
 * @param[in]  state  PRIMASK value previously returned by @c BldcMtrDrv_Hal_Irq_EnterCritical().
 */
void BldcMtrDrv_Hal_Irq_ExitCritical(Hal_IrqState_t state)
{
    __asm volatile ("MSR primask, %0" :: "r" (state) : "memory");
}

/**
 * @brief  Initialize RA4M1 register-start watchdog timer (WDT0) via FSP.
 *
 * @return HAL_OK.
 */
Hal_Status_t BldcMtrDrv_Hal_Wdog_Init(void)
{
    /* Register-start WDT0; safe with OFS0 = 0xFFFFFFFF and E2 Lite SWD debugging. */
    (void)R_WDT_Open(&g_wdt0_ctrl, &g_wdt0_cfg);
    return HAL_OK;
}

/**
 * @brief  Refresh (kick) RA4M1 WDT0 to prevent watchdog reset.
 */
void BldcMtrDrv_Hal_Wdog_Refresh(void)
{
    (void)R_WDT_Refresh(&g_wdt0_ctrl);
}
