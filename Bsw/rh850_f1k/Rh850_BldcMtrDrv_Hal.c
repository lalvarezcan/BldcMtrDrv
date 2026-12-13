/**
 * @file    Bsw/rh850_f1k/Rh850_BldcMtrDrv_Hal.c
 * @brief   Renesas RH850/F1K direct-register implementation of Interfaces/hal_*.h
 *          for sensorless BEMF XOR edge capture (INTP) and OSTM0/OSTM1 CPU-tick
 *          commutation countdown timer (80 MHz PCLK).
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

#include <stddef.h>
#include "iodefine.h"

#define RH850_PWM_PERIOD_COUNTS    (2500U)
#define RH850_TICK_FREQ_HZ         (80000000U)
#define RH850_UART_RING_SIZE       (128U)
#define RH850_UART_RING_MASK       (RH850_UART_RING_SIZE - 1U)

static Hal_Adc_EocCb_t    g_adc_eoc_cb   = NULL;
static void              *g_adc_eoc_ctx  = NULL;
static Hal_Gpio_FaultCb_t g_intn_cb      = NULL;
static void              *g_intn_ctx     = NULL;
static Hal_Gpio_ZcCb_t      g_zc_cb            = NULL;
static void                *g_zc_ctx           = NULL;
static Hal_BemfMode_t       g_bemf_mode        = HAL_BEMF_MODE_HW_XOR;
static Hal_BemfSampleMode_t g_bemf_sample_mode = HAL_BEMF_SAMPLE_EXT_IRQ;
static volatile uint8_t     g_zc_monitor_en    = 0U;
static volatile uint8_t     g_sw_xor_prev      = 0U;
static Hal_Tmr_CommCb_t     g_comm_cb          = NULL;
static void                *g_comm_ctx         = NULL;
static Os_TickCb_t          g_os_tick_cb       = NULL;
static Hal_PwmMode_t        g_pwm_mode         = HAL_PWM_MODE_6PWM;
static uint32_t             g_dead_time_ns     = 250U;

static uint8_t Rh850_ComputeSwXor(void)
{
    uint8_t a = (uint8_t)((PPR2 >> 0U) & 1U);
    uint8_t b = (uint8_t)((PPR2 >> 1U) & 1U);
    uint8_t c = (uint8_t)((PPR2 >> 2U) & 1U);
    return (uint8_t)((a ^ b ^ c) & 0x01U);
}

static uint8_t Rh850_ReadBemfXorLevel(void)
{
    return (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
         ? Rh850_ComputeSwXor()
         : (uint8_t)((PPR2 >> 0U) & 1U);
}

static volatile uint8_t g_sw_sample_prev     = 0U;
static volatile uint8_t g_sw_sample_rollback = 0U;

static uint8_t Rh850_ReadBemfSampleToken(void)
{
    if (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
    {
        uint8_t a = (uint8_t)((PPR2 >> 0U) & 1U);
        uint8_t b = (uint8_t)((PPR2 >> 1U) & 1U);
        uint8_t c = (uint8_t)((PPR2 >> 2U) & 1U);
        return (uint8_t)((a << 2U) | (b << 1U) | c);
    }
    return (uint8_t)((PPR2 >> 0U) & 1U);
}

static void Rh850_SampleBemfPinsAndNotify(void)
{
    uint32_t        ts_ticks = BldcMtrDrv_Hal_Tmr_GetTicks();
    uint8_t         xor_lvl  = Rh850_ReadBemfXorLevel();
    Hal_Gpio_Edge_t edge;

    if (g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        uint8_t token = Rh850_ReadBemfSampleToken();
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
            return; /* No net change since previous sample */
        }
        g_sw_xor_prev = xor_lvl;
    }
    edge = (xor_lvl != 0U) ? HAL_GPIO_EDGE_RISING : HAL_GPIO_EDGE_FALLING;

    if (g_zc_cb != NULL)
    {
        g_zc_cb(edge, ts_ticks, g_zc_ctx);
    }
}

static uint8_t            g_uart_ring[RH850_UART_RING_SIZE];
static volatile uint16_t  g_uart_head    = 0U;
static volatile uint16_t  g_uart_tail    = 0U;

/* --------------------------------------------------------------------------
 * RH850 Interrupt Handlers
 * -------------------------------------------------------------------------- */

void Rh850_Adca0_EocIsr(void)
{
    uint16_t raw_i    = (uint16_t)(ADCA0DR00 >> 4U);
    uint16_t raw_vbus = (uint16_t)(ADCA0DR02 >> 4U);
    ADCA0SGSR1 &= (uint8_t)(~0x01U);

    if (g_adc_eoc_cb != NULL) { g_adc_eoc_cb(raw_i, raw_vbus, g_adc_eoc_ctx); }
}

/** Master 16 kHz TAUD0 channel-0 PWM period ISR (synchronous BEMF sampling). */
void Rh850_Taud0_MasterPwmIsr(void)
{
    if ((g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ) &&
        (g_zc_monitor_en != 0U))
    {
        Rh850_SampleBemfPinsAndNotify();
    }
}

void Rh850_BemfXor_EdgeIsr(void)
{
    if ((g_bemf_sample_mode != HAL_BEMF_SAMPLE_EXT_IRQ) ||
        (g_zc_monitor_en == 0U))
    {
        return; /* Ignored when synchronous 16 kHz PWM sampling is active */
    }
    Rh850_SampleBemfPinsAndNotify();
}

void Rh850_Ostm1_CommIsr(void)
{
    OSTM1TT = 1U; /* One-shot stop */
    if (g_comm_cb != NULL) { g_comm_cb(g_comm_ctx); }
}

/** Periodic 1 ms RH850 OSTM2 OS tick interrupt handler. */
void Rh850_Ostm2_OsTickIsr(void)
{
    if (g_os_tick_cb != NULL) { g_os_tick_cb(); }
}

void Rh850_Intn_FaultIsr(void)
{
    if (g_intn_cb != NULL) { g_intn_cb(g_intn_ctx); }
}

void Rh850_Rlin30_TxIsr(void)
{
    if (g_uart_tail != g_uart_head)
    {
        RLIN30LUTDR = g_uart_ring[g_uart_tail];
        g_uart_tail = (uint16_t)((g_uart_tail + 1U) & RH850_UART_RING_MASK);
    }
}

/* --------------------------------------------------------------------------
 * HAL Implementations
 * -------------------------------------------------------------------------- */

Hal_Status_t BldcMtrDrv_Hal_Pwm_Init(void)
{
    BldcMtrDrv_Hal_Pwm_AllOff();
    TAUD0TS = 0x0155U;
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Pwm_SetMode(Hal_PwmMode_t mode) { g_pwm_mode = mode; return HAL_OK; }
Hal_PwmMode_t BldcMtrDrv_Hal_Pwm_GetMode(void)              { return g_pwm_mode; }
void BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(uint32_t ns)          { g_dead_time_ns = ns; }
uint32_t BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(void)             { return g_dead_time_ns; }

void BldcMtrDrv_Hal_Pwm_SetHalfBridge(Hal_PwmPhase_t phase,
                           Hal_HalfBridgeMode_t hb_mode,
                           uint16_t duty_permille)
{
    switch (hb_mode)
    {
        case HAL_HB_FLOAT:
            BldcMtrDrv_Hal_Pwm_Disable(phase);
            break;
        case HAL_HB_LOW:
            BldcMtrDrv_Hal_Pwm_SetDuty(phase, 0U);
            BldcMtrDrv_Hal_Pwm_Enable(phase);
            break;
        case HAL_HB_HIGH:
            BldcMtrDrv_Hal_Pwm_SetDuty(phase, HAL_PWM_DUTY_MAX);
            BldcMtrDrv_Hal_Pwm_Enable(phase);
            break;
        case HAL_HB_PWM:
        default:
            BldcMtrDrv_Hal_Pwm_SetDuty(phase, duty_permille);
            BldcMtrDrv_Hal_Pwm_Enable(phase);
            break;
    }
}

void BldcMtrDrv_Hal_Pwm_SetDuty(Hal_PwmPhase_t phase, uint16_t duty_permille)
{
    uint16_t cmp;
    if (duty_permille > HAL_PWM_DUTY_MAX) { duty_permille = HAL_PWM_DUTY_MAX; }
    cmp = (uint16_t)(((uint32_t)duty_permille * RH850_PWM_PERIOD_COUNTS) / HAL_PWM_DUTY_MAX);
    switch (phase)
    {
        case HAL_PWM_PHASE_A: TAUD0CDR2 = cmp; break;
        case HAL_PWM_PHASE_B: TAUD0CDR4 = cmp; break;
        case HAL_PWM_PHASE_C: TAUD0CDR6 = cmp; break;
        default: break;
    }
}

void BldcMtrDrv_Hal_Pwm_Enable(Hal_PwmPhase_t phase)
{
    switch (phase)
    {
        case HAL_PWM_PHASE_A: TAUD0TOE |= (uint16_t)(1U << 2U); break;
        case HAL_PWM_PHASE_B: TAUD0TOE |= (uint16_t)(1U << 4U); break;
        case HAL_PWM_PHASE_C: TAUD0TOE |= (uint16_t)(1U << 6U); break;
        default: break;
    }
}

void BldcMtrDrv_Hal_Pwm_Disable(Hal_PwmPhase_t phase)
{
    switch (phase)
    {
        case HAL_PWM_PHASE_A: TAUD0TOE &= (uint16_t)(~(1U << 2U)); break;
        case HAL_PWM_PHASE_B: TAUD0TOE &= (uint16_t)(~(1U << 4U)); break;
        case HAL_PWM_PHASE_C: TAUD0TOE &= (uint16_t)(~(1U << 6U)); break;
        default: break;
    }
}

void BldcMtrDrv_Hal_Pwm_AllOff(void)
{
    TAUD0TOE &= (uint16_t)(~((1U << 2U) | (1U << 4U) | (1U << 6U)));
    TAUD0CDR2 = 0U;
    TAUD0CDR4 = 0U;
    TAUD0CDR6 = 0U;
}

Hal_Status_t BldcMtrDrv_Hal_Adc_Init(void)
{
    ADCA0SGCR1 |= 0x10U;
    return HAL_OK;
}

void BldcMtrDrv_Hal_Adc_RegisterEocCb(Hal_Adc_EocCb_t cb, void *p_user_ctx)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_adc_eoc_cb  = cb;
    g_adc_eoc_ctx = p_user_ctx;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

void BldcMtrDrv_Hal_Adc_TriggerScan(void) { ADCA0SGSTCR1 = 1U; }

Hal_Status_t BldcMtrDrv_Hal_Gpio_Init(void)
{
    PORTPMC8 &= (uint16_t)(~(1U << 6U));
    PORTPM8  &= (uint16_t)(~(1U << 6U));
    PORTP8   &= (uint16_t)(~(1U << 6U));
    return HAL_OK;
}

uint8_t BldcMtrDrv_Hal_Gpio_Read(Hal_PinId_t pin)
{
    switch (pin)
    {
        case HAL_PIN_BEMF_XOR:
            return (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
                 ? Rh850_ComputeSwXor()
                 : (uint8_t)((PPR2 >> 0U) & 1U);
        case HAL_PIN_BEMF_COMP_A:   return (uint8_t)((PPR2 >> 0U) & 1U);
        case HAL_PIN_BEMF_COMP_B:   return (uint8_t)((PPR2 >> 1U) & 1U);
        case HAL_PIN_BEMF_COMP_C:   return (uint8_t)((PPR2 >> 2U) & 1U);
        case HAL_PIN_GATEDRV_FAULT: return (uint8_t)((PPR10 >> 4U) & 1U);
        default:                    return 0U;
    }
}

void BldcMtrDrv_Hal_Gpio_SetBemfMode(Hal_BemfMode_t mode)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_bemf_mode          = mode;
    g_sw_xor_prev        = Rh850_ReadBemfXorLevel();
    g_sw_sample_prev     = Rh850_ReadBemfSampleToken();
    g_sw_sample_rollback = g_sw_sample_prev;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

Hal_BemfMode_t BldcMtrDrv_Hal_Gpio_GetBemfMode(void) { return g_bemf_mode; }

void BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(Hal_BemfSampleMode_t sample_mode)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_bemf_sample_mode   = sample_mode;
    g_sw_xor_prev        = Rh850_ReadBemfXorLevel();
    g_sw_sample_prev     = Rh850_ReadBemfSampleToken();
    g_sw_sample_rollback = g_sw_sample_prev;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

Hal_BemfSampleMode_t BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(void) { return g_bemf_sample_mode; }

void BldcMtrDrv_Hal_Gpio_Write(Hal_PinId_t pin, uint8_t level)
{
    switch (pin)
    {
        case HAL_PIN_SPI_CS:
            if (level != 0U) { P10 |= (uint16_t)(1U << 3U); }
            else             { P10 &= (uint16_t)(~(1U << 3U)); }
            break;
        case HAL_PIN_GATEDRV_EN:
            if (level != 0U) { PORTP8 |= (uint16_t)(1U << 6U); }
            else             { PORTP8 &= (uint16_t)(~(1U << 6U)); }
            break;
        default: break;
    }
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

void BldcMtrDrv_Hal_Gpio_EnableFaultIrq(Hal_PinId_t pin) { (void)pin; }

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
        g_sw_xor_prev        = Rh850_ReadBemfXorLevel();
        g_sw_sample_prev     = Rh850_ReadBemfSampleToken();
        g_sw_sample_rollback = g_sw_sample_prev;
        g_zc_monitor_en      = 1U;
        BldcMtrDrv_Hal_Irq_ExitCritical(s);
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

void BldcMtrDrv_Hal_Gpio_RejectZcEdge(void)
{
    if (g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        g_sw_sample_prev = g_sw_sample_rollback;
    }
}

Hal_Status_t BldcMtrDrv_Hal_Spi_Init(Hal_SpiDev_t dev)
{
    (void)dev;
    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 1U);
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Spi_Transfer(Hal_SpiDev_t dev, const uint8_t *p_tx, uint8_t *p_rx, uint16_t len)
{
    uint16_t i;
    uint32_t timeout;
    (void)dev;
    if ((p_tx == NULL) || (len == 0U)) { return HAL_ERR_PARAM; }

    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 0U);
    for (i = 0U; i < len; i++)
    {
        CSIH0TX0W = (uint32_t)p_tx[i];
        timeout = 50000U;
        while (((CSIH0STR0 & 0x00000080UL) != 0UL) && (timeout > 0U)) { timeout--; }
        if (timeout == 0U)
        {
            BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 1U);
            return HAL_ERR_TIMEOUT;
        }
        if (p_rx != NULL) { p_rx[i] = (uint8_t)(CSIH0RX0 & 0xFFU); }
    }
    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 1U);
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Tmr_Init(void)
{
    OSTM0TS = 1U; /* Free-running 80 MHz CPU-tick timer */
    OSTM1TT = 1U; /* One-shot commutation down-counter initially stopped */
    return HAL_OK;
}

uint32_t BldcMtrDrv_Hal_Tmr_GetTicks(void)      { return (uint32_t)OSTM0CNT; }
uint32_t BldcMtrDrv_Hal_Tmr_GetUs(void)         { return (uint32_t)(OSTM0CNT / (RH850_TICK_FREQ_HZ / 1000000U)); }
uint32_t BldcMtrDrv_Hal_Tmr_GetTickFreqHz(void) { return RH850_TICK_FREQ_HZ; }

void BldcMtrDrv_Hal_Tmr_RegisterCommCb(Hal_Tmr_CommCb_t cb, void *p_user_ctx)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_comm_cb  = cb;
    g_comm_ctx = p_user_ctx;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

void BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(uint32_t ticks)
{
    if (ticks == 0U)
    {
        if (g_comm_cb != NULL) { g_comm_cb(g_comm_ctx); }
        return;
    }
    OSTM1TT  = 1U;
    OSTM1CMP = ticks;
    OSTM1TS  = 1U;
}

void BldcMtrDrv_Hal_Tmr_StopCommCountdown(void) { OSTM1TT = 1U; }

void BldcMtrDrv_Hal_Tmr_DelayNs(uint32_t ns)
{
    volatile uint32_t iters = ns / 50U;
    while (iters > 0U) { iters--; }
}

uint8_t Os_Port_StartTick1ms(Os_TickCb_t cb)
{
    if (cb == NULL) { return 1U; }
    g_os_tick_cb = cb;
    /* Configure RH850/F1K OSTM2 in interval timer mode for 1 ms (80 MHz PCLK). */
    OSTM2TT  = 1U;
    OSTM2CTL = 0x00U;
    OSTM2CMP = (RH850_TICK_FREQ_HZ / 1000U) - 1U;
    OSTM2TS  = 1U;
    return 0U;
}

void Os_Port_StopTick1ms(void)
{
    OSTM2TT      = 1U;
    g_os_tick_cb = NULL;
}

Hal_Status_t BldcMtrDrv_Hal_Uart_Init(Hal_UartPort_t port)
{
    (void)port;
    g_uart_head = 0U;
    g_uart_tail = 0U;
    return HAL_OK;
}

uint16_t BldcMtrDrv_Hal_Uart_TxFreeSpace(Hal_UartPort_t port)
{
    uint16_t used;
    (void)port;
    used = (uint16_t)((g_uart_head - g_uart_tail) & RH850_UART_RING_MASK);
    return (uint16_t)(RH850_UART_RING_MASK - used);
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
        next = (uint16_t)((g_uart_head + 1U) & RH850_UART_RING_MASK);
        if (next == g_uart_tail) { break; }
        g_uart_ring[g_uart_head] = p_data[written];
        g_uart_head = next;
        written++;
    }
    if (((RLIN30LST & 0x02U) != 0U) && (g_uart_tail != g_uart_head))
    {
        RLIN30LUTDR = g_uart_ring[g_uart_tail];
        g_uart_tail = (uint16_t)((g_uart_tail + 1U) & RH850_UART_RING_MASK);
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
    return written;
}

Hal_IrqState_t BldcMtrDrv_Hal_Irq_EnterCritical(void)
{
    uint32_t psw = __stsr(5, 0);
    __DI();
    return psw;
}

void BldcMtrDrv_Hal_Irq_ExitCritical(Hal_IrqState_t state) { __ldsr(5, 0, state); }
Hal_Status_t BldcMtrDrv_Hal_Wdog_Init(void)                { return HAL_OK; }
void BldcMtrDrv_Hal_Wdog_Refresh(void)                     { WDTA0WDTE = 0xACU; }
