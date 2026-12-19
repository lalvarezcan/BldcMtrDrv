/**
 * @file    Bsw/stm32g431rb/Stm32g431_BldcMtrDrv_Hal.c
 * @brief   STMicroelectronics NUCLEO-G431RB (STM32G431RBT6, Cortex-M4F @ 170 MHz)
 *          implementation of CplxDrv/BldcMtrDrv/Hal/ and Os/Os_Port.h using
 *          official STMicroelectronics CMSIS Device G4 + LL Drivers.
 *
 * Peripheral mapping (170 MHz SYSCLK / HCLK / PCLK1 / PCLK2):
 *  - TIM1:    16 kHz center-aligned 6-PWM complementary outputs (PA8/PB13, PA9/PB14,
 *             PA10/PB15, AF6) with hardware dead-time (BDTR.DTG) and 16 kHz update ISR
 *             for synchronous BEMF sampling and ADC1 scan trigger.
 *  - ADC1:    12-bit regular sequence (CH6 PC0 CSA, optional CH7 PC1 VBUS) with EOC ISR.
 *  - TIM2:    32-bit free-running 170 MHz CPU-tick counter + CCR1 one-shot commutation
 *             countdown interrupt (30 deg - phaseAdvance).
 *  - SysTick: 1 ms periodic OS tick (Os_Port_StartTick1ms -> Os_Tick1msIsr).
 *  - EXTI:    PB4 (EXTI4), PB10 (EXTI10), PB5 (EXTI5) BEMF comparator edge capture
 *             and PC7 (EXTI7) active-low INTN fault interrupt.
 *  - SPI1:    Mode 1 (CPOL=0, CPHA=1), LSB-first, 8-bit, 2.66 MHz (PA5/PA6/PA7 + PB6 CSN).
 *  - USART2:  Non-blocking 115200 8N1 telemetry UART on ST-LINK VCP (PA2 TX / PA3 RX).
 *  - IWDG:    Independent watchdog refreshed from 1 ms cyclic runnable (RM0440 §35.3.2).
 */

#include "BldcMtrDrv_Hal_adc.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include "BldcMtrDrv_Hal_irq.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "BldcMtrDrv_Hal_spi.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include "BldcMtrDrv_Hal_uart.h"
#include "BldcMtrDrv_Hal_wdog.h"
#include "Os_Port.h"
#include "Bsp_NucleoG431Pins.h"

/* Official STMicroelectronics CMSIS + STM32G4 LL headers (confined to Bsw/stm32g431rb/) */
#include "stm32g4xx.h"
#include "stm32g4xx_ll_adc.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_cortex.h"
#include "stm32g4xx_ll_exti.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_iwdg.h"
#include "stm32g4xx_ll_rcc.h"
#include "stm32g4xx_ll_spi.h"
#include "stm32g4xx_ll_system.h"
#include "stm32g4xx_ll_tim.h"
#include "stm32g4xx_ll_usart.h"

#include <stddef.h>

#define UART_RING_MASK  (BSP_UART_TX_RING_SIZE - 1U)

/* --------------------------------------------------------------------------
 * Static HAL state
 * -------------------------------------------------------------------------- */
static Hal_Adc_EocCb_t      g_adc_eoc_cb         = NULL;
static void                *g_adc_eoc_ctx        = NULL;
static Hal_Gpio_FaultCb_t   g_intn_cb            = NULL;
static void                *g_intn_ctx           = NULL;
static Hal_Gpio_ZcCb_t      g_zc_cb              = NULL;
static void                *g_zc_ctx             = NULL;
static Hal_BemfMode_t       g_bemf_mode          = HAL_BEMF_MODE_HW_XOR;
static Hal_BemfSampleMode_t g_bemf_sample_mode   = HAL_BEMF_SAMPLE_EXT_IRQ;
static volatile uint8_t     g_zc_monitor_en      = 0U;
static volatile uint8_t     g_sw_xor_prev        = 0U;
static volatile uint8_t     g_sw_sample_prev     = 0U;
static volatile uint8_t     g_sw_sample_rollback = 0U;
static Hal_Tmr_CommCb_t     g_comm_cb            = NULL;
static void                *g_comm_ctx           = NULL;
static Os_TickCb_t          g_os_tick_cb         = NULL;
static Hal_PwmMode_t        g_pwm_mode           = HAL_PWM_MODE_6PWM;
static uint32_t             g_dead_time_ns       = BSP_PWM_DEAD_TIME_NS;

static uint8_t              g_uart_ring[BSP_UART_TX_RING_SIZE];
static volatile uint16_t    g_uart_head          = 0U;
static volatile uint16_t    g_uart_tail          = 0U;

/* --------------------------------------------------------------------------
 * GPIO & AF Helpers (via official ST LL_GPIO)
 * -------------------------------------------------------------------------- */
static GPIO_TypeDef *Stm32_GetPort(uint8_t port_idx)
{
    switch (port_idx)
    {
        case BSP_PORT_A: return GPIOA;
        case BSP_PORT_B: return GPIOB;
        case BSP_PORT_C: return GPIOC;
        default:         return GPIOA;
    }
}

static void Stm32_ConfigAfPin(GPIO_TypeDef *p_gpio, uint32_t ll_pin, uint32_t af)
{
    LL_GPIO_SetPinMode(p_gpio, ll_pin, LL_GPIO_MODE_ALTERNATE);
    LL_GPIO_SetPinSpeed(p_gpio, ll_pin, LL_GPIO_SPEED_FREQ_VERY_HIGH);
    LL_GPIO_SetPinOutputType(p_gpio, ll_pin, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinPull(p_gpio, ll_pin, LL_GPIO_PULL_NO);
    if (ll_pin < LL_GPIO_PIN_8)
    {
        LL_GPIO_SetAFPin_0_7(p_gpio, ll_pin, af);
    }
    else
    {
        LL_GPIO_SetAFPin_8_15(p_gpio, ll_pin, af);
    }
}

static uint8_t Stm32_ReadPinRaw(uint8_t port_idx, uint8_t pin)
{
    return (LL_GPIO_IsInputPinSet(Stm32_GetPort(port_idx), (1UL << pin)) != 0UL) ? 1U : 0U;
}

static void Stm32_WritePinRaw(uint8_t port_idx, uint8_t pin, uint8_t level)
{
    GPIO_TypeDef *p_gpio = Stm32_GetPort(port_idx);
    if (level != 0U)
    {
        LL_GPIO_SetOutputPin(p_gpio, (1UL << pin));
    }
    else
    {
        LL_GPIO_ResetOutputPin(p_gpio, (1UL << pin));
    }
}

/* --------------------------------------------------------------------------
 * BEMF Sampling Helpers
 * -------------------------------------------------------------------------- */
static uint8_t Stm32_ReadCompBit(uint8_t port_idx, uint8_t pin)
{
    uint8_t v = Stm32_ReadPinRaw(port_idx, pin);
#if (BSP_BEMF_COMP_INVERTED != 0U)
    v ^= 1U;
#endif
    return v;
}

static uint8_t Stm32_ComputeSwXor(void)
{
    uint8_t a = Stm32_ReadCompBit(BSP_BEMF_COMP_A_PORT, BSP_BEMF_COMP_A_PIN);
    uint8_t b = Stm32_ReadCompBit(BSP_BEMF_COMP_B_PORT, BSP_BEMF_COMP_B_PIN);
    uint8_t c = Stm32_ReadCompBit(BSP_BEMF_COMP_C_PORT, BSP_BEMF_COMP_C_PIN);
    return (uint8_t)((a ^ b ^ c) & 0x01U);
}

static uint8_t Stm32_ReadBemfXorLevel(void)
{
    return (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
         ? Stm32_ComputeSwXor()
         : Stm32_ReadCompBit(BSP_BEMF_XOR_PORT, BSP_BEMF_XOR_PIN);
}

static uint8_t Stm32_ReadBemfSampleToken(void)
{
    if (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
    {
        uint8_t a = Stm32_ReadCompBit(BSP_BEMF_COMP_A_PORT, BSP_BEMF_COMP_A_PIN);
        uint8_t b = Stm32_ReadCompBit(BSP_BEMF_COMP_B_PORT, BSP_BEMF_COMP_B_PIN);
        uint8_t c = Stm32_ReadCompBit(BSP_BEMF_COMP_C_PORT, BSP_BEMF_COMP_C_PIN);
        return (uint8_t)((a << 2U) | (b << 1U) | c);
    }
    return Stm32_ReadCompBit(BSP_BEMF_XOR_PORT, BSP_BEMF_XOR_PIN);
}

static void Stm32_SampleBemfPinsAndNotify(void)
{
    uint32_t        ts_ticks = BldcMtrDrv_Hal_Tmr_GetTicks();
    uint8_t         xor_lvl  = Stm32_ReadBemfXorLevel();
    Hal_Gpio_Edge_t edge;

    if (g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        uint8_t token = Stm32_ReadBemfSampleToken();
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
}

/* --------------------------------------------------------------------------
 * STM32G431 Interrupt Service Routines
 * -------------------------------------------------------------------------- */
void SysTick_Handler(void)
{
    if (g_os_tick_cb != NULL)
    {
        g_os_tick_cb();
    }
}

void TIM1_UP_TIM16_IRQHandler(void)
{
    if (LL_TIM_IsActiveFlag_UPDATE(TIM1) != 0U)
    {
        LL_TIM_ClearFlag_UPDATE(TIM1);

        /* Trigger synchronous ADC1 conversion at PWM valley/crest */
        BldcMtrDrv_Hal_Adc_TriggerScan();

        /* Optional synchronous 16 kHz BEMF comparator sampling */
        if ((g_bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ) &&
            (g_zc_monitor_en != 0U))
        {
            Stm32_SampleBemfPinsAndNotify();
        }
    }
}

void TIM2_IRQHandler(void)
{
    if (LL_TIM_IsActiveFlag_CC1(TIM2) != 0U)
    {
        LL_TIM_ClearFlag_CC1(TIM2);
        LL_TIM_DisableIT_CC1(TIM2); /* One-shot commutation countdown */
        if (g_comm_cb != NULL)
        {
            g_comm_cb(g_comm_ctx);
        }
    }
}

void ADC1_2_IRQHandler(void)
{
    if (LL_ADC_IsActiveFlag_EOC(ADC1) != 0U)
    {
        uint16_t raw_i    = LL_ADC_REG_ReadConversionData12(ADC1);
        uint16_t raw_vbus = BSP_NOMINAL_VBUS_RAW;

        LL_ADC_ClearFlag_EOC(ADC1);
        LL_ADC_ClearFlag_EOS(ADC1);
        if (g_adc_eoc_cb != NULL)
        {
            g_adc_eoc_cb(raw_i, raw_vbus, g_adc_eoc_ctx);
        }
    }
}

void EXTI4_IRQHandler(void)
{
    if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_4) != 0U)
    {
        LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_4);
        if ((g_bemf_sample_mode == HAL_BEMF_SAMPLE_EXT_IRQ) && (g_zc_monitor_en != 0U))
        {
            Stm32_SampleBemfPinsAndNotify();
        }
    }
}

void EXTI9_5_IRQHandler(void)
{
    if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_7) != 0U)
    {
        LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_7);
        if (g_intn_cb != NULL)
        {
            g_intn_cb(g_intn_ctx);
        }
    }
    if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_5) != 0U)
    {
        LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_5);
        if ((g_bemf_sample_mode == HAL_BEMF_SAMPLE_EXT_IRQ) && (g_zc_monitor_en != 0U))
        {
            Stm32_SampleBemfPinsAndNotify();
        }
    }
}

void EXTI15_10_IRQHandler(void)
{
    if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_10) != 0U)
    {
        LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_10);
        if ((g_bemf_sample_mode == HAL_BEMF_SAMPLE_EXT_IRQ) && (g_zc_monitor_en != 0U))
        {
            Stm32_SampleBemfPinsAndNotify();
        }
    }
}

void USART2_IRQHandler(void)
{
    if (LL_USART_IsActiveFlag_TXE(USART2) != 0U)
    {
        if (g_uart_tail != g_uart_head)
        {
            LL_USART_TransmitData8(USART2, g_uart_ring[g_uart_tail]);
            g_uart_tail = (uint16_t)((g_uart_tail + 1U) & UART_RING_MASK);
        }
        else
        {
            LL_USART_DisableIT_TXE(USART2);
        }
    }
}

/* --------------------------------------------------------------------------
 * PWM HAL (TIM1 16 kHz Center-Aligned 6-PWM with Hardware Dead-Time via LL_TIM)
 * -------------------------------------------------------------------------- */
static uint32_t Stm32_PhaseToLlChannel(Hal_PwmPhase_t phase)
{
    switch (phase)
    {
        case HAL_PWM_PHASE_A: return LL_TIM_CHANNEL_CH1;
        case HAL_PWM_PHASE_B: return LL_TIM_CHANNEL_CH2;
        case HAL_PWM_PHASE_C: return LL_TIM_CHANNEL_CH3;
        default:              return LL_TIM_CHANNEL_CH1;
    }
}

static uint32_t Stm32_PhaseToLlChannelsMask(Hal_PwmPhase_t phase)
{
    switch (phase)
    {
        case HAL_PWM_PHASE_A:
            return (g_pwm_mode == HAL_PWM_MODE_6PWM)
                 ? (LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N)
                 : LL_TIM_CHANNEL_CH1;
        case HAL_PWM_PHASE_B:
            return (g_pwm_mode == HAL_PWM_MODE_6PWM)
                 ? (LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N)
                 : LL_TIM_CHANNEL_CH2;
        case HAL_PWM_PHASE_C:
            return (g_pwm_mode == HAL_PWM_MODE_6PWM)
                 ? (LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N)
                 : LL_TIM_CHANNEL_CH3;
        default:
            return 0U;
    }
}

Hal_Status_t BldcMtrDrv_Hal_Pwm_Init(void)
{
    uint32_t dtg;

    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA | LL_AHB2_GRP1_PERIPH_GPIOB);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);

    /* TIM1_CH1/2/3 on PA8/PA9/PA10 (AF6) and TIM1_CH1N/2N/3N on PB13/PB14/PB15 (AF6) */
    Stm32_ConfigAfPin(GPIOA, LL_GPIO_PIN_8,  LL_GPIO_AF_6);
    Stm32_ConfigAfPin(GPIOA, LL_GPIO_PIN_9,  LL_GPIO_AF_6);
    Stm32_ConfigAfPin(GPIOA, LL_GPIO_PIN_10, LL_GPIO_AF_6);
    Stm32_ConfigAfPin(GPIOB, LL_GPIO_PIN_13, LL_GPIO_AF_6);
    Stm32_ConfigAfPin(GPIOB, LL_GPIO_PIN_14, LL_GPIO_AF_6);
    Stm32_ConfigAfPin(GPIOB, LL_GPIO_PIN_15, LL_GPIO_AF_6);

    LL_TIM_SetCounterMode(TIM1, LL_TIM_COUNTERMODE_CENTER_UP);
    LL_TIM_EnableARRPreload(TIM1);
    LL_TIM_SetPrescaler(TIM1, 0U);
    LL_TIM_SetAutoReload(TIM1, BSP_PWM_PERIOD_COUNTS);
    LL_TIM_SetRepetitionCounter(TIM1, 1U); /* 1 update ISR per center-aligned period (16 kHz) */

    LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH1, LL_TIM_OCMODE_PWM1);
    LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH2, LL_TIM_OCMODE_PWM1);
    LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH3, LL_TIM_OCMODE_PWM1);
    LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH1);
    LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH2);
    LL_TIM_OC_EnablePreload(TIM1, LL_TIM_CHANNEL_CH3);
    LL_TIM_OC_SetCompareCH1(TIM1, 0U);
    LL_TIM_OC_SetCompareCH2(TIM1, 0U);
    LL_TIM_OC_SetCompareCH3(TIM1, 0U);

    LL_TIM_CC_DisableChannel(TIM1,
        LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
        LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
        LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);

    dtg = __LL_TIM_CALC_DEADTIME(BSP_SYSCLK_HZ, LL_TIM_CLOCKDIVISION_DIV1, g_dead_time_ns);
    LL_TIM_OC_SetDeadTime(TIM1, dtg);
    LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE);
    LL_TIM_EnableAllOutputs(TIM1);

    LL_TIM_GenerateEvent_UPDATE(TIM1);
    LL_TIM_ClearFlag_UPDATE(TIM1);
    LL_TIM_EnableIT_UPDATE(TIM1);
    NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 2U);
    NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
    LL_TIM_EnableCounter(TIM1);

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
    uint32_t dtg;
    g_dead_time_ns = dead_time_ns;
    dtg = __LL_TIM_CALC_DEADTIME(BSP_SYSCLK_HZ, LL_TIM_CLOCKDIVISION_DIV1, dead_time_ns);
    LL_TIM_OC_SetDeadTime(TIM1, dtg);
}

uint32_t BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(void)
{
    return g_dead_time_ns;
}

void BldcMtrDrv_Hal_Pwm_SetDuty(Hal_PwmPhase_t phase, uint16_t duty_permille)
{
    uint32_t cmp;
    if (duty_permille > HAL_PWM_DUTY_MAX) { duty_permille = HAL_PWM_DUTY_MAX; }
    cmp = ((uint32_t)duty_permille * BSP_PWM_PERIOD_COUNTS) / HAL_PWM_DUTY_MAX;
    switch (phase)
    {
        case HAL_PWM_PHASE_A: LL_TIM_OC_SetCompareCH1(TIM1, cmp); break;
        case HAL_PWM_PHASE_B: LL_TIM_OC_SetCompareCH2(TIM1, cmp); break;
        case HAL_PWM_PHASE_C: LL_TIM_OC_SetCompareCH3(TIM1, cmp); break;
        default: break;
    }
}

void BldcMtrDrv_Hal_Pwm_Enable(Hal_PwmPhase_t phase)
{
    if (phase < HAL_PWM_PHASE_COUNT)
    {
        LL_TIM_CC_EnableChannel(TIM1, Stm32_PhaseToLlChannelsMask(phase));
    }
}

void BldcMtrDrv_Hal_Pwm_Disable(Hal_PwmPhase_t phase)
{
    switch (phase)
    {
        case HAL_PWM_PHASE_A:
            LL_TIM_CC_DisableChannel(TIM1, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N);
            break;
        case HAL_PWM_PHASE_B:
            LL_TIM_CC_DisableChannel(TIM1, LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N);
            break;
        case HAL_PWM_PHASE_C:
            LL_TIM_CC_DisableChannel(TIM1, LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
            break;
        default:
            break;
    }
}

void BldcMtrDrv_Hal_Pwm_SetHalfBridge(Hal_PwmPhase_t phase,
                                      Hal_HalfBridgeMode_t hb_mode,
                                      uint16_t duty_permille)
{
    uint32_t ch;
    if (phase >= HAL_PWM_PHASE_COUNT) { return; }
    ch = Stm32_PhaseToLlChannel(phase);

    switch (hb_mode)
    {
        case HAL_HB_FLOAT:
            BldcMtrDrv_Hal_Pwm_Disable(phase);
            break;
        case HAL_HB_LOW:
            LL_TIM_OC_SetMode(TIM1, ch, LL_TIM_OCMODE_PWM1);
            BldcMtrDrv_Hal_Pwm_SetDuty(phase, 0U);
            BldcMtrDrv_Hal_Pwm_Enable(phase);
            break;
        case HAL_HB_HIGH:
            LL_TIM_OC_SetMode(TIM1, ch, LL_TIM_OCMODE_FORCED_ACTIVE);
            BldcMtrDrv_Hal_Pwm_Enable(phase);
            break;
        case HAL_HB_PWM:
        default:
            LL_TIM_OC_SetMode(TIM1, ch, LL_TIM_OCMODE_PWM1);
            BldcMtrDrv_Hal_Pwm_SetDuty(phase, duty_permille);
            BldcMtrDrv_Hal_Pwm_Enable(phase);
            break;
    }
}

void BldcMtrDrv_Hal_Pwm_AllOff(void)
{
    LL_TIM_CC_DisableChannel(TIM1,
        LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH1N |
        LL_TIM_CHANNEL_CH2 | LL_TIM_CHANNEL_CH2N |
        LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH3N);
    LL_TIM_OC_SetCompareCH1(TIM1, 0U);
    LL_TIM_OC_SetCompareCH2(TIM1, 0U);
    LL_TIM_OC_SetCompareCH3(TIM1, 0U);
}

/* --------------------------------------------------------------------------
 * ADC HAL (ADC1 12-bit, PC0 = ADC1_IN6 CSA via LL_ADC)
 * -------------------------------------------------------------------------- */
Hal_Status_t BldcMtrDrv_Hal_Adc_Init(void)
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOC | LL_AHB2_GRP1_PERIPH_ADC12);
    LL_RCC_SetADCClockSource(LL_RCC_ADC12_CLKSOURCE_SYSCLK);

    /* PC0 (CSA) and PC1 (VBUS) analog inputs */
    LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_0, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_1, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_0, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_1, LL_GPIO_PULL_NO);

    /* ADC12 common clock prescaler /4 -> 170 MHz / 4 = 42.5 MHz (<= 60 MHz max) */
    LL_ADC_SetCommonClock(ADC12_COMMON, LL_ADC_CLOCK_ASYNC_DIV4);

    /* Exit deep-power-down and wait deterministic 25 us (> 20 us tADCVREG_STUP) */
    LL_ADC_DisableDeepPowerDown(ADC1);
    LL_ADC_EnableInternalRegulator(ADC1);
    BldcMtrDrv_Hal_Tmr_DelayNs(25000U);

    /* Single-ended calibration */
    LL_ADC_StartCalibration(ADC1, LL_ADC_SINGLE_ENDED);
    while (LL_ADC_IsCalibrationOnGoing(ADC1) != 0U) { /* wait */ }

    /* RM0440 §21.4.9: mandatory >= 4 ADC clock cycles (~95 ns @ 42.5 MHz)
     * after ADCAL clears before setting ADEN = 1. */
    BldcMtrDrv_Hal_Tmr_DelayNs(500U);

    /* Regular 1-channel sequence: CH6 (PC0 = CSA), 12.5 ADC cycles */
    LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_6, LL_ADC_SAMPLINGTIME_12CYCLES_5);
    LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_DISABLE);
    LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_6);

    /* Enable ADC1 and wait ADRDY */
    LL_ADC_ClearFlag_ADRDY(ADC1);
    LL_ADC_Enable(ADC1);
    while (LL_ADC_IsActiveFlag_ADRDY(ADC1) == 0U) { /* wait */ }

    LL_ADC_EnableIT_EOC(ADC1);
    NVIC_SetPriority(ADC1_2_IRQn, 3U);
    NVIC_EnableIRQ(ADC1_2_IRQn);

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
    if (LL_ADC_IsEnabled(ADC1) != 0U)
    {
        LL_ADC_REG_StartConversion(ADC1);
    }
}

/* --------------------------------------------------------------------------
 * GPIO & EXTI HAL (via LL_GPIO + LL_SYSCFG + LL_EXTI)
 * -------------------------------------------------------------------------- */
Hal_Status_t BldcMtrDrv_Hal_Gpio_Init(void)
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA |
                             LL_AHB2_GRP1_PERIPH_GPIOB |
                             LL_AHB2_GRP1_PERIPH_GPIOC);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);

    /* BEMF comparator inputs: PB4 (A), PB10 (B), PB5 (C) */
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_4,  LL_GPIO_MODE_INPUT);
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_10, LL_GPIO_MODE_INPUT);
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_5,  LL_GPIO_MODE_INPUT);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_4,  LL_GPIO_PULL_NO);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_10, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_5,  LL_GPIO_PULL_NO);

    /* INTN active-low open-drain fault input: PC7 with pull-up */
    LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_7, LL_GPIO_MODE_INPUT);
    LL_GPIO_SetPinPull(GPIOC, LL_GPIO_PIN_7, LL_GPIO_PULL_UP);

    /* SPI1 software CSN output: PB6 high (inactive) */
    LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_6);
    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_6, LL_GPIO_MODE_OUTPUT);
    LL_GPIO_SetPinSpeed(GPIOB, LL_GPIO_PIN_6, LL_GPIO_SPEED_FREQ_VERY_HIGH);
    LL_GPIO_SetPinOutputType(GPIOB, LL_GPIO_PIN_6, LL_GPIO_OUTPUT_PUSHPULL);

    /* Gate-driver enable output: PC6 low (safe) */
    LL_GPIO_ResetOutputPin(GPIOC, LL_GPIO_PIN_6);
    LL_GPIO_SetPinMode(GPIOC, LL_GPIO_PIN_6, LL_GPIO_MODE_OUTPUT);
    LL_GPIO_SetPinOutputType(GPIOC, LL_GPIO_PIN_6, LL_GPIO_OUTPUT_PUSHPULL);

    /* Route BEMF and INTN pins to EXTI lines */
    LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTB, LL_SYSCFG_EXTI_LINE4);
    LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTB, LL_SYSCFG_EXTI_LINE10);
    LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTB, LL_SYSCFG_EXTI_LINE5);
    LL_SYSCFG_SetEXTISource(LL_SYSCFG_EXTI_PORTC, LL_SYSCFG_EXTI_LINE7);

    /* Both edges for BEMF comparators; falling edge for INTN fault */
    LL_EXTI_EnableRisingTrig_0_31(LL_EXTI_LINE_4 | LL_EXTI_LINE_5 | LL_EXTI_LINE_10);
    LL_EXTI_EnableFallingTrig_0_31(LL_EXTI_LINE_4 | LL_EXTI_LINE_5 | LL_EXTI_LINE_10 | LL_EXTI_LINE_7);
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_4 | LL_EXTI_LINE_5 | LL_EXTI_LINE_7 | LL_EXTI_LINE_10);

    NVIC_SetPriority(EXTI4_IRQn,     1U);
    NVIC_SetPriority(EXTI9_5_IRQn,   1U);
    NVIC_SetPriority(EXTI15_10_IRQn, 1U);
    NVIC_EnableIRQ(EXTI4_IRQn);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
    NVIC_EnableIRQ(EXTI15_10_IRQn);

    return HAL_OK;
}

uint8_t BldcMtrDrv_Hal_Gpio_Read(Hal_PinId_t pin)
{
    switch (pin)
    {
        case HAL_PIN_BEMF_XOR:
            return Stm32_ReadBemfXorLevel();
        case HAL_PIN_BEMF_COMP_A:
            return Stm32_ReadCompBit(BSP_BEMF_COMP_A_PORT, BSP_BEMF_COMP_A_PIN);
        case HAL_PIN_BEMF_COMP_B:
            return Stm32_ReadCompBit(BSP_BEMF_COMP_B_PORT, BSP_BEMF_COMP_B_PIN);
        case HAL_PIN_BEMF_COMP_C:
            return Stm32_ReadCompBit(BSP_BEMF_COMP_C_PORT, BSP_BEMF_COMP_C_PIN);
        case HAL_PIN_GATEDRV_FAULT:
            return Stm32_ReadPinRaw(BSP_INTN_PORT, BSP_INTN_PIN);
        default:
            return 0U;
    }
}

void BldcMtrDrv_Hal_Gpio_Write(Hal_PinId_t pin, uint8_t level)
{
    switch (pin)
    {
        case HAL_PIN_SPI_CS:
            Stm32_WritePinRaw(BSP_SPI_CS_PORT, BSP_SPI_CS_PIN, level);
            break;
        case HAL_PIN_GATEDRV_EN:
            Stm32_WritePinRaw(BSP_GATEDRV_EN_PORT, BSP_GATEDRV_EN_PIN, level);
            break;
        default:
            break;
    }
}

void BldcMtrDrv_Hal_Gpio_SetBemfMode(Hal_BemfMode_t mode)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_bemf_mode          = mode;
    g_sw_xor_prev        = Stm32_ReadBemfXorLevel();
    g_sw_sample_prev     = Stm32_ReadBemfSampleToken();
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
    g_sw_xor_prev        = Stm32_ReadBemfXorLevel();
    g_sw_sample_prev     = Stm32_ReadBemfSampleToken();
    g_sw_sample_rollback = g_sw_sample_prev;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

Hal_BemfSampleMode_t BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(void)
{
    return g_bemf_sample_mode;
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
        LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_7);
        LL_EXTI_EnableIT_0_31(LL_EXTI_LINE_7);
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
        Hal_IrqState_t s    = BldcMtrDrv_Hal_Irq_EnterCritical();
        uint32_t       mask = (g_bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
                            ? (LL_EXTI_LINE_4 | LL_EXTI_LINE_5 | LL_EXTI_LINE_10)
                            : LL_EXTI_LINE_4;
        g_sw_xor_prev        = Stm32_ReadBemfXorLevel();
        g_sw_sample_prev     = Stm32_ReadBemfSampleToken();
        g_sw_sample_rollback = g_sw_sample_prev;
        g_zc_monitor_en      = 1U;
        if (g_bemf_sample_mode == HAL_BEMF_SAMPLE_EXT_IRQ)
        {
            LL_EXTI_ClearFlag_0_31(mask);
            LL_EXTI_EnableIT_0_31(mask);
        }
        BldcMtrDrv_Hal_Irq_ExitCritical(s);
    }
}

void BldcMtrDrv_Hal_Gpio_DisableZcIrq(Hal_PinId_t pin)
{
    if (pin == HAL_PIN_BEMF_XOR)
    {
        Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
        g_zc_monitor_en = 0U;
        LL_EXTI_DisableIT_0_31(LL_EXTI_LINE_4 | LL_EXTI_LINE_5 | LL_EXTI_LINE_10);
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

/* --------------------------------------------------------------------------
 * SPI1 HAL (Mode 1: CPOL=0, CPHA=1, LSB-first, 8-bit, 2.66 MHz via LL_SPI)
 * -------------------------------------------------------------------------- */
static const uint8_t       *g_spi_tx_ptr        = NULL;
static uint8_t             *g_spi_rx_ptr        = NULL;
static volatile uint16_t    g_spi_tx_idx        = 0U;
static volatile uint16_t    g_spi_rx_idx        = 0U;
static volatile uint16_t    g_spi_len           = 0U;
static volatile uint8_t     g_spi_async_busy    = 0U;
static volatile uint32_t    g_spi_csn_high_tick = 0U;
static uint8_t              g_spi_csn_stamp_ok  = 0U;
static Hal_Spi_DoneCb_t     g_spi_async_cb      = NULL;
static void                *g_spi_async_ctx     = NULL;

void SPI1_IRQHandler(void)
{
    while ((LL_SPI_IsActiveFlag_RXNE(SPI1) != 0U) && (g_spi_rx_idx < g_spi_len))
    {
        uint8_t rx = LL_SPI_ReceiveData8(SPI1);
        if (g_spi_rx_ptr != NULL)
        {
            g_spi_rx_ptr[g_spi_rx_idx] = rx;
        }
        g_spi_rx_idx++;
    }

    while ((LL_SPI_IsActiveFlag_TXE(SPI1) != 0U) && (g_spi_tx_idx < g_spi_len))
    {
        LL_SPI_TransmitData8(SPI1, g_spi_tx_ptr[g_spi_tx_idx]);
        g_spi_tx_idx++;
    }

    if (g_spi_tx_idx >= g_spi_len)
    {
        LL_SPI_DisableIT_TXE(SPI1);
    }

    if ((g_spi_async_busy != 0U) && (g_spi_rx_idx >= g_spi_len))
    {
        Hal_Spi_DoneCb_t cb      = g_spi_async_cb;
        void            *ctx     = g_spi_async_ctx;
        uint32_t         bsy_cap = 256U;

        LL_SPI_DisableIT_RXNE(SPI1);
        LL_SPI_DisableIT_TXE(SPI1);
        while ((LL_SPI_IsActiveFlag_BSY(SPI1) != 0U) && (bsy_cap > 0U)) { bsy_cap--; }
        /* TLE956x Table 86: t_lag >= 160 ns (last SCLK edge to CSN HIGH) */
        BldcMtrDrv_Hal_Tmr_DelayNs(200U);
        BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 1U);
        g_spi_csn_high_tick = LL_TIM_GetCounter(TIM2);
        g_spi_csn_stamp_ok  = 1U;
        g_spi_async_busy    = 0U;
        g_spi_async_cb      = NULL;
        g_spi_async_ctx     = NULL;
        if (cb != NULL)
        {
            cb(HAL_OK, ctx);
        }
    }
}

Hal_Status_t BldcMtrDrv_Hal_Spi_Init(Hal_SpiDev_t dev)
{
    (void)dev;
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SPI1);

    /* PA5 (SCK), PA6 (MISO), PA7 (MOSI) -> AF5 */
    Stm32_ConfigAfPin(GPIOA, LL_GPIO_PIN_5, LL_GPIO_AF_5);
    Stm32_ConfigAfPin(GPIOA, LL_GPIO_PIN_6, LL_GPIO_AF_5);
    Stm32_ConfigAfPin(GPIOA, LL_GPIO_PIN_7, LL_GPIO_AF_5);

    LL_SPI_Disable(SPI1);
    LL_SPI_SetMode(SPI1, LL_SPI_MODE_MASTER);
    LL_SPI_SetTransferDirection(SPI1, LL_SPI_FULL_DUPLEX);
    LL_SPI_SetClockPolarity(SPI1, LL_SPI_POLARITY_LOW);
    LL_SPI_SetClockPhase(SPI1, LL_SPI_PHASE_2EDGE); /* Mode 1: CPOL=0, CPHA=1 */
    LL_SPI_SetTransferBitOrder(SPI1, LL_SPI_LSB_FIRST);
    LL_SPI_SetBaudRatePrescaler(SPI1, LL_SPI_BAUDRATEPRESCALER_DIV64); /* 170/64 = 2.66 MHz */
    LL_SPI_SetDataWidth(SPI1, LL_SPI_DATAWIDTH_8BIT);
    LL_SPI_SetRxFIFOThreshold(SPI1, LL_SPI_RX_FIFO_TH_QUARTER); /* 8-bit RXNE threshold */
    LL_SPI_SetNSSMode(SPI1, LL_SPI_NSS_SOFT);
    LL_SPI_DisableIT_RXNE(SPI1);
    LL_SPI_DisableIT_TXE(SPI1);
    LL_SPI_Enable(SPI1);

    g_spi_async_busy   = 0U;
    g_spi_csn_stamp_ok = 0U;
    g_spi_async_cb     = NULL;
    g_spi_async_ctx    = NULL;

    NVIC_SetPriority(SPI1_IRQn, 3U);
    NVIC_EnableIRQ(SPI1_IRQn);

    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 1U);
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Spi_TransferAsync(Hal_SpiDev_t dev,
                                              const uint8_t *p_tx,
                                              uint8_t *p_rx,
                                              uint16_t len,
                                              Hal_Spi_DoneCb_t cb,
                                              void *p_user_ctx)
{
    uint16_t prime;
    (void)dev;

    if ((p_tx == NULL) || (len == 0U))
    {
        return HAL_ERR_PARAM;
    }
    if (g_spi_async_busy != 0U)
    {
        return HAL_ERR_BUSY;
    }
    /* Enforce TLE956x t_CSN(high) >= 3.5 us (595 ticks @ 170 MHz) non-blockingly. */
    if (g_spi_csn_stamp_ok != 0U)
    {
        if ((uint32_t)(LL_TIM_GetCounter(TIM2) - g_spi_csn_high_tick) < 595U)
        {
            return HAL_ERR_BUSY;
        }
    }

    /* Flush any stale bytes in RX FIFO. */
    while (LL_SPI_IsActiveFlag_RXNE(SPI1) != 0U)
    {
        (void)LL_SPI_ReceiveData8(SPI1);
    }

    g_spi_tx_ptr     = p_tx;
    g_spi_rx_ptr     = p_rx;
    g_spi_tx_idx     = 0U;
    g_spi_rx_idx     = 0U;
    g_spi_len        = len;
    g_spi_async_cb   = cb;
    g_spi_async_ctx  = p_user_ctx;
    g_spi_async_busy = 1U;

    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 0U);
    /* TLE956x Table 86: t_lead >= 160 ns (CSN LOW to first SCLK rising edge) */
    BldcMtrDrv_Hal_Tmr_DelayNs(200U);
    /* Prime up to 4 bytes into hardware TX FIFO (full 32-bit TLE956x frame). */
    prime = (len < 4U) ? len : 4U;
    while (g_spi_tx_idx < prime)
    {
        LL_SPI_TransmitData8(SPI1, g_spi_tx_ptr[g_spi_tx_idx]);
        g_spi_tx_idx++;
    }

    LL_SPI_EnableIT_RXNE(SPI1);
    if (g_spi_tx_idx < g_spi_len)
    {
        LL_SPI_EnableIT_TXE(SPI1);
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
    uint16_t i;
    uint32_t timeout;
    (void)dev;

    if ((p_tx == NULL) || (len == 0U)) { return HAL_ERR_PARAM; }

    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 0U);
    /* TLE9563 Table 86: t_lead >= 160 ns (CSN LOW to first SCLK rising edge) */
    BldcMtrDrv_Hal_Tmr_DelayNs(200U);
    for (i = 0U; i < len; i++)
    {
        timeout = 100000U;
        while ((LL_SPI_IsActiveFlag_TXE(SPI1) == 0U) && (timeout > 0U)) { timeout--; }
        if (timeout == 0U)
        {
            BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 1U);
            return HAL_ERR_TIMEOUT;
        }
        LL_SPI_TransmitData8(SPI1, p_tx[i]);

        timeout = 100000U;
        while ((LL_SPI_IsActiveFlag_RXNE(SPI1) == 0U) && (timeout > 0U)) { timeout--; }
        if (timeout == 0U)
        {
            BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 1U);
            return HAL_ERR_TIMEOUT;
        }
        {
            uint8_t rx = LL_SPI_ReceiveData8(SPI1);
            if (p_rx != NULL) { p_rx[i] = rx; }
        }
    }
    timeout = 100000U;
    while ((LL_SPI_IsActiveFlag_BSY(SPI1) != 0U) && (timeout > 0U)) { timeout--; }
    /* TLE9563 Table 86: t_lag >= 160 ns (last SCLK falling edge to CSN HIGH) */
    BldcMtrDrv_Hal_Tmr_DelayNs(200U);
    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_SPI_CS, 1U);
    /* TLE9563 Table 86: t_CSN(high) >= 3 us between consecutive SPI frames */
    BldcMtrDrv_Hal_Tmr_DelayNs(3500U);
    return HAL_OK;
}

/* --------------------------------------------------------------------------
 * Timer HAL (TIM2 32-bit 170 MHz Tick Counter + CCR1 Countdown via LL_TIM)
 * -------------------------------------------------------------------------- */
Hal_Status_t BldcMtrDrv_Hal_Tmr_Init(void)
{
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);

    LL_TIM_DisableCounter(TIM2);
    LL_TIM_SetPrescaler(TIM2, 0U);
    LL_TIM_SetAutoReload(TIM2, 0xFFFFFFFFUL);
    LL_TIM_SetCounter(TIM2, 0U);
    LL_TIM_DisableIT_CC1(TIM2);
    LL_TIM_ClearFlag_CC1(TIM2);
    LL_TIM_GenerateEvent_UPDATE(TIM2);
    LL_TIM_EnableCounter(TIM2);

    NVIC_SetPriority(TIM2_IRQn, 1U);
    NVIC_EnableIRQ(TIM2_IRQn);

    return HAL_OK;
}

uint32_t BldcMtrDrv_Hal_Tmr_GetTicks(void)
{
    return LL_TIM_GetCounter(TIM2);
}

uint32_t BldcMtrDrv_Hal_Tmr_GetUs(void)
{
    return LL_TIM_GetCounter(TIM2) / (BSP_TMR_TICK_FREQ_HZ / 1000000U);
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
    uint32_t       target;
    uint8_t        fire_now = 0U;

    if (ticks == 0U)
    {
        if (g_comm_cb != NULL) { g_comm_cb(g_comm_ctx); }
        return;
    }
    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    LL_TIM_DisableIT_CC1(TIM2);
    target = LL_TIM_GetCounter(TIM2) + ticks;
    LL_TIM_OC_SetCompareCH1(TIM2, target);
    LL_TIM_ClearFlag_CC1(TIM2);
    if ((int32_t)(target - LL_TIM_GetCounter(TIM2)) <= 0)
    {
        /* Counter already passed target on a very short countdown */
        fire_now = 1U;
    }
    else
    {
        LL_TIM_EnableIT_CC1(TIM2);
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(s);

    if ((fire_now != 0U) && (g_comm_cb != NULL))
    {
        g_comm_cb(g_comm_ctx);
    }
}

void BldcMtrDrv_Hal_Tmr_StopCommCountdown(void)
{
    LL_TIM_DisableIT_CC1(TIM2);
    LL_TIM_ClearFlag_CC1(TIM2);
}

void BldcMtrDrv_Hal_Tmr_DelayNs(uint32_t ns)
{
    uint32_t start = LL_TIM_GetCounter(TIM2);
    uint32_t ticks = (ns * (BSP_TMR_TICK_FREQ_HZ / 1000000U)) / 1000U;
    while ((uint32_t)(LL_TIM_GetCounter(TIM2) - start) < ticks)
    {
        /* Busy-wait using 170 MHz hardware counter */
    }
}

/* --------------------------------------------------------------------------
 * Os_Port 1 ms OS Tick (Cortex-M4 SysTick @ 1 kHz via CMSIS + LL_SYSTICK)
 * -------------------------------------------------------------------------- */
uint8_t Os_Port_StartTick1ms(Os_TickCb_t cb)
{
    if (cb == NULL) { return 1U; }
    g_os_tick_cb = cb;
    LL_SYSTICK_DisableIT();
    SysTick->CTRL = 0UL;
    SysTick->LOAD = (BSP_SYSCLK_HZ / 1000U) - 1UL;
    SysTick->VAL  = 0UL;
    LL_SYSTICK_SetClkSource(LL_SYSTICK_CLKSOURCE_HCLK);
    LL_SYSTICK_EnableIT();
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
    return 0U;
}

void Os_Port_StopTick1ms(void)
{
    SysTick->CTRL = 0UL;
    g_os_tick_cb  = NULL;
}

/* --------------------------------------------------------------------------
 * UART HAL (USART2 on ST-LINK VCP PA2 TX / PA3 RX, 115200 8N1 via LL_USART)
 * -------------------------------------------------------------------------- */
Hal_Status_t BldcMtrDrv_Hal_Uart_Init(Hal_UartPort_t port)
{
    (void)port;
    g_uart_head = 0U;
    g_uart_tail = 0U;

    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_USART2);

    /* PA2 (TX) and PA3 (RX) -> AF7 */
    Stm32_ConfigAfPin(GPIOA, LL_GPIO_PIN_2, LL_GPIO_AF_7);
    Stm32_ConfigAfPin(GPIOA, LL_GPIO_PIN_3, LL_GPIO_AF_7);

    LL_USART_Disable(USART2);
    LL_USART_SetDataWidth(USART2, LL_USART_DATAWIDTH_8B);
    LL_USART_SetParity(USART2, LL_USART_PARITY_NONE);
    LL_USART_SetStopBitsLength(USART2, LL_USART_STOPBITS_1);
    LL_USART_SetTransferDirection(USART2, LL_USART_DIRECTION_TX_RX);
    LL_USART_SetBaudRate(USART2,
                         BSP_SYSCLK_HZ,
                         LL_USART_PRESCALER_DIV1,
                         LL_USART_OVERSAMPLING_16,
                         BSP_UART_BAUD_HZ);
    LL_USART_Enable(USART2);

    NVIC_SetPriority(USART2_IRQn, 5U);
    NVIC_EnableIRQ(USART2_IRQn);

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
    if (g_uart_tail != g_uart_head)
    {
        LL_USART_EnableIT_TXE(USART2);
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(s);

    return written;
}

/* --------------------------------------------------------------------------
 * Critical Sections (CMSIS PRIMASK) & Watchdog (LL_IWDG, RM0440 §35.3.2)
 * -------------------------------------------------------------------------- */
Hal_IrqState_t BldcMtrDrv_Hal_Irq_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void BldcMtrDrv_Hal_Irq_ExitCritical(Hal_IrqState_t state)
{
    __set_PRIMASK(state);
}

Hal_Status_t BldcMtrDrv_Hal_Wdog_Init(void)
{
    uint32_t timeout = 100000U;

    /* RM0440 §35.3.2 sequence (~250 ms timeout from 32 kHz LSI: /16 -> 2 kHz, RLR=500) */
    LL_IWDG_Enable(IWDG);
    LL_IWDG_EnableWriteAccess(IWDG);
    LL_IWDG_SetPrescaler(IWDG, LL_IWDG_PRESCALER_16);
    LL_IWDG_SetReloadCounter(IWDG, 500U);
    while ((LL_IWDG_IsReady(IWDG) == 0U) && (timeout > 0U)) { timeout--; }
    LL_IWDG_ReloadCounter(IWDG);
    return HAL_OK;
}

void BldcMtrDrv_Hal_Wdog_Refresh(void)
{
    LL_IWDG_ReloadCounter(IWDG);
}
