/**
 * @file    Bsw/host_sim/HostSim_BldcMtrDrv_Hal.c
 * @brief   Host PC simulation implementation of Interfaces/hal_*.h for
 *          sensorless BEMF XOR edge capture, 48 MHz CPU-tick countdown timer,
 *          CRC8-H2F TLE9563 SPI responder, and non-blocking UART ring buffer.
 */

#include "HostSim_BldcMtrDrv_Hal.h"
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
#include <string.h>

#define SIM_UART_RING_SIZE    (256U)
#define SIM_UART_RING_MASK    (SIM_UART_RING_SIZE - 1U)

typedef struct
{
    uint16_t             pwm_duty[HAL_PWM_PHASE_COUNT];
    uint8_t              pwm_en[HAL_PWM_PHASE_COUNT];
    Hal_HalfBridgeMode_t hb_mode[HAL_PWM_PHASE_COUNT];
    Hal_PwmMode_t        pwm_mode;
    uint32_t             dead_time_ns;
    uint32_t             pwm_alloff_cnt;
    uint32_t             pwm_16khz_isr_cnt;
    uint32_t             plant_pwm_accum_ticks;
    uint8_t              plant_prev_xor;
    uint8_t              plant_comp_inverted;   /**< Test knob: invert all 3 comparators  */
    uint8_t              plant_comp_terminal;   /**< Test knob: driven phases read driven */

    uint8_t            pin_in[HAL_PIN_COUNT];
    uint8_t            pin_out[HAL_PIN_COUNT];
    Hal_Gpio_FaultCb_t fault_cb[HAL_PIN_COUNT];
    void              *fault_ctx[HAL_PIN_COUNT];
    uint8_t            fault_irq_en[HAL_PIN_COUNT];

    Hal_Gpio_ZcCb_t      zc_cb;
    void                *zc_ctx;
    uint8_t              zc_irq_en;
    Hal_BemfMode_t       bemf_mode;
    Hal_BemfSampleMode_t bemf_sample_mode;
    uint8_t              sw_xor_prev;
    uint8_t              sw_sample_prev;
    uint8_t              sw_sample_rollback;

    Hal_Adc_EocCb_t    adc_cb;
    void              *adc_ctx;

    uint64_t           time_ticks;
    Hal_Tmr_CommCb_t   comm_cb;
    void              *comm_ctx;
    uint8_t            comm_armed;
    uint64_t           comm_expire_tick;
    uint32_t           last_countdown_ticks;
    Os_TickCb_t        os_tick_cb;
    uint8_t            os_tick_running;
    uint64_t           os_tick_next_tick;

    uint8_t            spi_force_bad_crc;
    uint8_t            spi_force_err;
    uint8_t            spi_async_defer;
    uint8_t            spi_async_busy;
    uint8_t            spi_responder_sif;
    uint16_t           spi_regs[128];
    uint8_t            spi_async_tx[4];
    uint8_t           *spi_async_rx_ptr;
    uint16_t           spi_async_len;
    Hal_Spi_DoneCb_t   spi_async_cb;
    void              *spi_async_ctx;
    uint32_t           spi_tx_cnt;
    uint8_t            spi_last_tx[4];
    uint8_t            spi_last_write_tx[4];

    uint8_t            uart_ring[SIM_UART_RING_SIZE];
    uint16_t           uart_head;
    uint16_t           uart_tail;

    uint32_t           wdog_refresh_cnt;
    uint32_t           irq_nest;
} HostSim_State_t;

static HostSim_State_t g_sim;

static uint8_t Sim_BitReverse8(uint8_t v)
{
    uint8_t out = 0U;
    uint8_t i;
    for (i = 0U; i < 8U; i++)
    {
        out = (uint8_t)((out >> 1U) | (v & 0x80U));
        v = (uint8_t)(v << 1U);
    }
    return out;
}

static uint8_t Sim_CalcTleCrc8(const uint8_t data[3])
{
    uint8_t crc = 0xFFU;
    uint8_t i;
    uint8_t b;

    for (i = 0U; i < 3U; i++)
    {
        crc ^= Sim_BitReverse8(data[i]);
        for (b = 0U; b < 8U; b++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((uint8_t)(crc << 1U) ^ 0x2FU);
            }
            else
            {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    crc ^= 0xFFU;
    return Sim_BitReverse8(crc);
}

/* --------------------------------------------------------------------------
 * Test harness control API
 * -------------------------------------------------------------------------- */

void HostSim_Reset(void)
{
    memset(&g_sim, 0, sizeof(g_sim));
    g_sim.pin_in[HAL_PIN_GATEDRV_FAULT] = 1U;
    g_sim.pwm_mode                      = HAL_PWM_MODE_6PWM;
    g_sim.dead_time_ns                  = 250U;
    g_sim.spi_regs[0x70U]               = 0x0402U; /* Default: TLE9563-3QX 5V */
}

void HostSim_AdvanceTicks(uint32_t delta_ticks)
{
    const uint64_t ticks_per_ms = (uint64_t)HOSTSIM_TICKS_PER_US * 1000ULL;

    g_sim.time_ticks += (uint64_t)delta_ticks;

    if ((g_sim.comm_armed != 0U) && (g_sim.time_ticks >= g_sim.comm_expire_tick))
    {
        g_sim.comm_armed = 0U;
        if (g_sim.comm_cb != NULL)
        {
            g_sim.comm_cb(g_sim.comm_ctx);
        }
    }

    while ((g_sim.os_tick_running != 0U) &&
           (g_sim.os_tick_cb != NULL) &&
           (g_sim.time_ticks >= g_sim.os_tick_next_tick))
    {
        g_sim.os_tick_next_tick += ticks_per_ms;
        g_sim.os_tick_cb();
    }
}

void HostSim_AdvanceTimeUs(uint32_t delta_us)
{
    HostSim_AdvanceTicks(delta_us * HOSTSIM_TICKS_PER_US);
}

void HostSim_SetPinInput(Hal_PinId_t pin, uint8_t level)
{
    if (pin < HAL_PIN_COUNT)
    {
        g_sim.pin_in[pin] = (level != 0U) ? 1U : 0U;
    }
}

uint8_t HostSim_GetPinOutput(Hal_PinId_t pin)
{
    return (pin < HAL_PIN_COUNT) ? g_sim.pin_out[pin] : 0U;
}

static uint8_t Sim_ReadBemfXorLevel(void)
{
    if (g_sim.bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
    {
        return (uint8_t)((g_sim.pin_in[HAL_PIN_BEMF_COMP_A] ^
                          g_sim.pin_in[HAL_PIN_BEMF_COMP_B] ^
                          g_sim.pin_in[HAL_PIN_BEMF_COMP_C]) & 0x01U);
    }
    return g_sim.pin_in[HAL_PIN_BEMF_XOR] & 0x01U;
}

static uint8_t Sim_ReadBemfSampleToken(void)
{
    if (g_sim.bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
    {
        return (uint8_t)(((g_sim.pin_in[HAL_PIN_BEMF_COMP_A] & 0x01U) << 2U) |
                         ((g_sim.pin_in[HAL_PIN_BEMF_COMP_B] & 0x01U) << 1U) |
                          (g_sim.pin_in[HAL_PIN_BEMF_COMP_C] & 0x01U));
    }
    return g_sim.pin_in[HAL_PIN_BEMF_XOR] & 0x01U;
}

void HostSim_TriggerBemfZcEdge(Hal_Gpio_Edge_t edge)
{
    g_sim.pin_in[HAL_PIN_BEMF_XOR] = (edge == HAL_GPIO_EDGE_RISING) ? 1U : 0U;
    if ((g_sim.bemf_mode == HAL_BEMF_MODE_HW_XOR) &&
        (g_sim.bemf_sample_mode == HAL_BEMF_SAMPLE_EXT_IRQ) &&
        (g_sim.zc_irq_en != 0U) &&
        (g_sim.zc_cb != NULL))
    {
        g_sim.sw_xor_prev = g_sim.pin_in[HAL_PIN_BEMF_XOR];
        g_sim.zc_cb(edge, (uint32_t)g_sim.time_ticks, g_sim.zc_ctx);
    }
}

void HostSim_SetBemfComparators(uint8_t comp_a, uint8_t comp_b, uint8_t comp_c)
{
    uint8_t a       = (comp_a != 0U) ? 1U : 0U;
    uint8_t b       = (comp_b != 0U) ? 1U : 0U;
    uint8_t c       = (comp_c != 0U) ? 1U : 0U;
    uint8_t xor_lvl = (uint8_t)((a ^ b ^ c) & 0x01U);

    g_sim.pin_in[HAL_PIN_BEMF_COMP_A] = a;
    g_sim.pin_in[HAL_PIN_BEMF_COMP_B] = b;
    g_sim.pin_in[HAL_PIN_BEMF_COMP_C] = c;

    if ((g_sim.bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN) &&
        (g_sim.bemf_sample_mode == HAL_BEMF_SAMPLE_EXT_IRQ))
    {
        if (xor_lvl != g_sim.sw_xor_prev)
        {
            Hal_Gpio_Edge_t edge = (xor_lvl != 0U)
                                 ? HAL_GPIO_EDGE_RISING
                                 : HAL_GPIO_EDGE_FALLING;
            g_sim.sw_xor_prev = xor_lvl;
            if ((g_sim.zc_irq_en != 0U) && (g_sim.zc_cb != NULL))
            {
                g_sim.zc_cb(edge, (uint32_t)g_sim.time_ticks, g_sim.zc_ctx);
            }
        }
    }
}

void HostSim_TriggerPwm16kHzIsr(void)
{
    g_sim.pwm_16khz_isr_cnt++;

    if ((g_sim.bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ) &&
        (g_sim.zc_irq_en != 0U) &&
        (g_sim.zc_cb != NULL))
    {
        uint8_t token   = Sim_ReadBemfSampleToken();
        uint8_t xor_lvl = Sim_ReadBemfXorLevel();
        if (token != g_sim.sw_sample_prev)
        {
            Hal_Gpio_Edge_t edge = (xor_lvl != 0U)
                                 ? HAL_GPIO_EDGE_RISING
                                 : HAL_GPIO_EDGE_FALLING;
            g_sim.sw_sample_rollback = g_sim.sw_sample_prev;
            g_sim.sw_sample_prev     = token;
            g_sim.sw_xor_prev        = xor_lvl;
            g_sim.zc_cb(edge, (uint32_t)g_sim.time_ticks, g_sim.zc_ctx);
        }
    }
}

uint32_t HostSim_GetPwm16kHzIsrCount(void)
{
    return g_sim.pwm_16khz_isr_cnt;
}

void HostSim_TriggerAdcEoc(uint16_t raw_current, uint16_t raw_vbus)
{
    if (g_sim.adc_cb != NULL)
    {
        g_sim.adc_cb(raw_current, raw_vbus, g_sim.adc_ctx);
    }
}

void HostSim_TriggerFaultIrq(Hal_PinId_t pin)
{
    if ((pin < HAL_PIN_COUNT) &&
        (g_sim.fault_irq_en[pin] != 0U) &&
        (g_sim.fault_cb[pin] != NULL))
    {
        g_sim.fault_cb[pin](g_sim.fault_ctx[pin]);
    }
}

uint16_t HostSim_GetPwmDuty(Hal_PwmPhase_t phase)
{
    return (phase < HAL_PWM_PHASE_COUNT) ? g_sim.pwm_duty[phase] : 0U;
}

uint8_t HostSim_GetPwmEnabled(Hal_PwmPhase_t phase)
{
    return (phase < HAL_PWM_PHASE_COUNT) ? g_sim.pwm_en[phase] : 0U;
}

Hal_HalfBridgeMode_t HostSim_GetHalfBridgeMode(Hal_PwmPhase_t phase)
{
    return (phase < HAL_PWM_PHASE_COUNT) ? g_sim.hb_mode[phase] : HAL_HB_FLOAT;
}

uint32_t HostSim_GetPwmAllOffCount(void)
{
    return g_sim.pwm_alloff_cnt;
}

void HostSim_StepPlantClosedLoop(MotorPlant_t *p_plant,
                                 const Sense_Cal_t *p_cal,
                                 uint8_t stage_en,
                                 uint32_t total_us,
                                 uint32_t step_us)
{
    uint32_t elapsed = 0U;
    double   dt_s;

    if ((p_plant == NULL) || (p_cal == NULL) || (step_us == 0U))
    {
        return;
    }

    while (elapsed < total_us)
    {
        uint32_t dt_us = ((total_us - elapsed) < step_us)
                       ? (total_us - elapsed) : step_us;
        dt_s = (double)dt_us * 1.0e-6;

        /* 1. Step 6-MOSFET inverter + Maxon EC-i 40 physical dynamics. */
        MotorPlant_Step(p_plant,
                        g_sim.hb_mode,
                        g_sim.pwm_duty,
                        g_sim.pwm_mode,
                        g_sim.dead_time_ns,
                        stage_en,
                        dt_s);

        /* 2. Advance 48 MHz timer & fire Q15 commutation countdown ISR if due. */
        HostSim_AdvanceTimeUs(dt_us);

        /* 3. Fire hardware fault IRQ if MOSFET shoot-through or VDS OV tripped. */
        if ((p_plant->inv.shoot_through_fault != 0U) ||
            (p_plant->inv.vds_ov_fault != 0U))
        {
            HostSim_SetPinInput(HAL_PIN_GATEDRV_FAULT, 0U);
            HostSim_TriggerFaultIrq(HAL_PIN_GATEDRV_FAULT);
        }

        /* 4. Feed BEMF comparator outputs into HW_XOR or SW_XOR_3PIN HAL path. */
        if (p_plant->bemf_valid != 0U)
        {
            if (g_sim.bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN)
            {
                uint8_t comp[3];
                uint8_t ph;
                for (ph = 0U; ph < 3U; ph++)
                {
                    comp[ph] = p_plant->comp_out[ph];
                    /* Real shield sampled at the high-side ON centre: a driven
                     * phase terminal reads as driven, not as its BEMF sign. */
                    if (g_sim.plant_comp_terminal != 0U)
                    {
                        if ((g_sim.hb_mode[ph] == HAL_HB_PWM) && (g_sim.pwm_duty[ph] > 0U))
                        {
                            comp[ph] = 1U;
                        }
                        else if ((g_sim.hb_mode[ph] == HAL_HB_LOW) ||
                                 (g_sim.hb_mode[ph] == HAL_HB_PWM))
                        {
                            comp[ph] = 0U;
                        }
                        else if (g_sim.hb_mode[ph] == HAL_HB_HIGH)
                        {
                            comp[ph] = 1U;
                        }
                        else
                        {
                            /* Floating phase: BEMF sign vs. virtual neutral. */
                        }
                    }
                    if (g_sim.plant_comp_inverted != 0U)
                    {
                        comp[ph] ^= 1U;
                    }
                }
                HostSim_SetBemfComparators(comp[0], comp[1], comp[2]);
            }
            else if (p_plant->comp_xor != g_sim.plant_prev_xor)
            {
                g_sim.plant_prev_xor = p_plant->comp_xor;
                HostSim_TriggerBemfZcEdge((p_plant->comp_xor != 0U)
                                          ? HAL_GPIO_EDGE_RISING
                                          : HAL_GPIO_EDGE_FALLING);
            }
        }

        /* 5. Fire 16 kHz (every 3000 ticks = 62.5 us) master PWM ISR (synchronous
         *    BEMF pin sampling if selected) and PWM-triggered ADC EOC callback. */
        g_sim.plant_pwm_accum_ticks += (dt_us * HOSTSIM_TICKS_PER_US);
        while (g_sim.plant_pwm_accum_ticks >= HOSTSIM_PWM_PERIOD_TICKS)
        {
            uint16_t raw_i;
            uint16_t raw_v;
            g_sim.plant_pwm_accum_ticks -= HOSTSIM_PWM_PERIOD_TICKS;
            HostSim_TriggerPwm16kHzIsr();
            raw_i = MotorPlant_GetAdcRawCurrent(p_plant, p_cal);
            raw_v = MotorPlant_GetAdcRawVbus(p_plant, p_cal);
            HostSim_TriggerAdcEoc(raw_i, raw_v);
        }

        elapsed += dt_us;
    }
}

void HostSim_SetPlantCompInverted(uint8_t inverted)
{
    g_sim.plant_comp_inverted = (inverted != 0U) ? 1U : 0U;
}

void HostSim_SetPlantCompTerminalModel(uint8_t enabled)
{
    g_sim.plant_comp_terminal = (enabled != 0U) ? 1U : 0U;
}

uint32_t HostSim_GetLastCountdownTicks(void)
{
    return g_sim.last_countdown_ticks;
}

uint8_t HostSim_IsCountdownArmed(void)
{
    return g_sim.comm_armed;
}

void HostSim_SetSpiForceBadCrc(uint8_t bad_crc)
{
    g_sim.spi_force_bad_crc = (bad_crc != 0U) ? 1U : 0U;
}

void HostSim_SetSpiForceError(uint8_t err)
{
    g_sim.spi_force_err = (err != 0U) ? 1U : 0U;
}

uint32_t HostSim_GetSpiTxCount(void)
{
    return g_sim.spi_tx_cnt;
}

void HostSim_GetLastSpiTx(uint8_t out_4bytes[4])
{
    if (out_4bytes != NULL)
    {
        memcpy(out_4bytes, g_sim.spi_last_tx, 4U);
    }
}

void HostSim_GetLastSpiWriteTx(uint8_t out_4bytes[4])
{
    if (out_4bytes != NULL)
    {
        memcpy(out_4bytes, g_sim.spi_last_write_tx, 4U);
    }
}

uint16_t HostSim_PopUartTx(uint8_t *p_out, uint16_t max_len)
{
    uint16_t popped = 0U;
    while ((popped < max_len) && (g_sim.uart_tail != g_sim.uart_head))
    {
        if (p_out != NULL)
        {
            p_out[popped] = g_sim.uart_ring[g_sim.uart_tail];
        }
        g_sim.uart_tail = (uint16_t)((g_sim.uart_tail + 1U) & SIM_UART_RING_MASK);
        popped++;
    }
    return popped;
}

uint32_t HostSim_GetWdogRefreshCount(void)
{
    return g_sim.wdog_refresh_cnt;
}

/* --------------------------------------------------------------------------
 * Interfaces/hal_*.h implementations
 * -------------------------------------------------------------------------- */

Hal_Status_t BldcMtrDrv_Hal_Pwm_Init(void)
{
    g_sim.pwm_mode     = HAL_PWM_MODE_6PWM;
    g_sim.dead_time_ns = 250U;
    BldcMtrDrv_Hal_Pwm_AllOff();
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Pwm_SetMode(Hal_PwmMode_t mode)
{
    g_sim.pwm_mode = mode;
    return HAL_OK;
}

Hal_PwmMode_t BldcMtrDrv_Hal_Pwm_GetMode(void)
{
    return g_sim.pwm_mode;
}

void BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(uint32_t dead_time_ns)
{
    g_sim.dead_time_ns = dead_time_ns;
}

uint32_t BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(void)
{
    return g_sim.dead_time_ns;
}

void BldcMtrDrv_Hal_Pwm_SetHalfBridge(Hal_PwmPhase_t phase,
                           Hal_HalfBridgeMode_t hb_mode,
                           uint16_t duty_permille)
{
    if (phase >= HAL_PWM_PHASE_COUNT) { return; }
    if (duty_permille > HAL_PWM_DUTY_MAX) { duty_permille = HAL_PWM_DUTY_MAX; }

    g_sim.hb_mode[phase] = hb_mode;
    switch (hb_mode)
    {
        case HAL_HB_FLOAT:
            g_sim.pwm_en[phase]   = 0U;
            g_sim.pwm_duty[phase] = 0U;
            break;
        case HAL_HB_LOW:
            g_sim.pwm_en[phase]   = 1U;
            g_sim.pwm_duty[phase] = 0U;
            break;
        case HAL_HB_HIGH:
            g_sim.pwm_en[phase]   = 1U;
            g_sim.pwm_duty[phase] = HAL_PWM_DUTY_MAX;
            break;
        case HAL_HB_PWM:
        default:
            g_sim.pwm_en[phase]   = 1U;
            g_sim.pwm_duty[phase] = duty_permille;
            break;
    }
}

void BldcMtrDrv_Hal_Pwm_SetDuty(Hal_PwmPhase_t phase, uint16_t duty_permille)
{
    if (phase < HAL_PWM_PHASE_COUNT)
    {
        g_sim.pwm_duty[phase] = (duty_permille > HAL_PWM_DUTY_MAX)
                              ? HAL_PWM_DUTY_MAX : duty_permille;
    }
}

void BldcMtrDrv_Hal_Pwm_Enable(Hal_PwmPhase_t phase)
{
    if (phase < HAL_PWM_PHASE_COUNT)
    {
        g_sim.pwm_en[phase]  = 1U;
        g_sim.hb_mode[phase] = HAL_HB_PWM;
    }
}

void BldcMtrDrv_Hal_Pwm_Disable(Hal_PwmPhase_t phase)
{
    if (phase < HAL_PWM_PHASE_COUNT)
    {
        g_sim.pwm_en[phase]  = 0U;
        g_sim.hb_mode[phase] = HAL_HB_FLOAT;
    }
}

void BldcMtrDrv_Hal_Pwm_AllOff(void)
{
    uint8_t i;
    for (i = 0U; i < HAL_PWM_PHASE_COUNT; i++)
    {
        g_sim.pwm_en[i]   = 0U;
        g_sim.pwm_duty[i] = 0U;
        g_sim.hb_mode[i]  = HAL_HB_FLOAT;
    }
    g_sim.pwm_alloff_cnt++;
}

Hal_Status_t BldcMtrDrv_Hal_Adc_Init(void)
{
    return HAL_OK;
}

void BldcMtrDrv_Hal_Adc_RegisterEocCb(Hal_Adc_EocCb_t cb, void *p_user_ctx)
{
    g_sim.adc_cb  = cb;
    g_sim.adc_ctx = p_user_ctx;
}

void BldcMtrDrv_Hal_Adc_TriggerScan(void)
{
    /* Tests drive ADC completion via HostSim_TriggerAdcEoc(). */
}

Hal_Status_t BldcMtrDrv_Hal_Gpio_Init(void)
{
    g_sim.pin_out[HAL_PIN_SPI_CS]     = 1U;
    g_sim.pin_out[HAL_PIN_GATEDRV_EN] = 0U;
    return HAL_OK;
}

uint8_t BldcMtrDrv_Hal_Gpio_Read(Hal_PinId_t pin)
{
    if ((pin == HAL_PIN_BEMF_XOR) && (g_sim.bemf_mode == HAL_BEMF_MODE_SW_XOR_3PIN))
    {
        return (uint8_t)((g_sim.pin_in[HAL_PIN_BEMF_COMP_A] ^
                          g_sim.pin_in[HAL_PIN_BEMF_COMP_B] ^
                          g_sim.pin_in[HAL_PIN_BEMF_COMP_C]) & 0x01U);
    }
    return (pin < HAL_PIN_COUNT) ? g_sim.pin_in[pin] : 0U;
}

void BldcMtrDrv_Hal_Gpio_Write(Hal_PinId_t pin, uint8_t level)
{
    if (pin < HAL_PIN_COUNT)
    {
        g_sim.pin_out[pin] = (level != 0U) ? 1U : 0U;
    }
}

void BldcMtrDrv_Hal_Gpio_SetBemfMode(Hal_BemfMode_t mode)
{
    g_sim.bemf_mode          = mode;
    g_sim.sw_xor_prev        = Sim_ReadBemfXorLevel();
    g_sim.sw_sample_prev     = Sim_ReadBemfSampleToken();
    g_sim.sw_sample_rollback = g_sim.sw_sample_prev;
}

Hal_BemfMode_t BldcMtrDrv_Hal_Gpio_GetBemfMode(void)
{
    return g_sim.bemf_mode;
}

void BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(Hal_BemfSampleMode_t sample_mode)
{
    g_sim.bemf_sample_mode   = sample_mode;
    g_sim.sw_xor_prev        = Sim_ReadBemfXorLevel();
    g_sim.sw_sample_prev     = Sim_ReadBemfSampleToken();
    g_sim.sw_sample_rollback = g_sim.sw_sample_prev;
}

Hal_BemfSampleMode_t BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(void)
{
    return g_sim.bemf_sample_mode;
}

void BldcMtrDrv_Hal_Gpio_RegisterFaultCb(Hal_PinId_t pin,
                              Hal_Gpio_FaultCb_t cb,
                              void *p_user_ctx)
{
    if (pin < HAL_PIN_COUNT)
    {
        g_sim.fault_cb[pin]  = cb;
        g_sim.fault_ctx[pin] = p_user_ctx;
    }
}

void BldcMtrDrv_Hal_Gpio_EnableFaultIrq(Hal_PinId_t pin)
{
    if (pin < HAL_PIN_COUNT)
    {
        g_sim.fault_irq_en[pin] = 1U;
    }
}

void BldcMtrDrv_Hal_Gpio_RegisterZcCb(Hal_PinId_t pin,
                           Hal_Gpio_ZcCb_t cb,
                           void *p_user_ctx)
{
    if (pin == HAL_PIN_BEMF_XOR)
    {
        g_sim.zc_cb  = cb;
        g_sim.zc_ctx = p_user_ctx;
    }
}

void BldcMtrDrv_Hal_Gpio_EnableZcIrq(Hal_PinId_t pin)
{
    if (pin == HAL_PIN_BEMF_XOR)
    {
        g_sim.sw_xor_prev        = Sim_ReadBemfXorLevel();
        g_sim.sw_sample_prev     = Sim_ReadBemfSampleToken();
        g_sim.sw_sample_rollback = g_sim.sw_sample_prev;
        g_sim.zc_irq_en          = 1U;
    }
}

void BldcMtrDrv_Hal_Gpio_DisableZcIrq(Hal_PinId_t pin)
{
    if (pin == HAL_PIN_BEMF_XOR)
    {
        g_sim.zc_irq_en = 0U;
    }
}

void BldcMtrDrv_Hal_Gpio_RejectZcEdge(void)
{
    if (g_sim.bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        g_sim.sw_sample_prev = g_sim.sw_sample_rollback;
    }
}

static void Sim_ProcessSpiFrame(const uint8_t *p_tx, uint8_t *p_rx, uint16_t len)
{
    uint8_t  addr;
    uint8_t  is_write;
    uint16_t tx_val;
    uint16_t resp_val;

    g_sim.spi_tx_cnt++;
    if (len >= 4U)
    {
        memcpy(g_sim.spi_last_tx, p_tx, 4U);
        addr     = (uint8_t)(p_tx[0] & 0x7FU);
        is_write = (uint8_t)((p_tx[0] & 0x80U) != 0U ? 1U : 0U);
        tx_val   = (uint16_t)(((uint16_t)p_tx[2] << 8U) | (uint16_t)p_tx[1]);

        if (is_write != 0U)
        {
            memcpy(g_sim.spi_last_write_tx, p_tx, 4U);
            if ((addr >= 0x40U) && (addr <= 0x60U))
            {
                /* Status register clear: writing 1 clears bits (or full clear on 0x0000). */
                if (tx_val == 0x0000U)
                {
                    g_sim.spi_regs[addr] = 0U;
                }
                else
                {
                    g_sim.spi_regs[addr] = (uint16_t)(g_sim.spi_regs[addr] & (uint16_t)(~tx_val));
                }
            }
            else if (addr < 128U)
            {
                g_sim.spi_regs[addr] = tx_val;
            }
            resp_val = tx_val;
        }
        else
        {
            resp_val = (addr < 128U) ? g_sim.spi_regs[addr] : 0U;
        }

        if ((p_rx != NULL) && (len == 4U))
        {
            p_rx[0] = g_sim.spi_responder_sif;
            p_rx[1] = (uint8_t)(resp_val & 0xFFU);
            p_rx[2] = (uint8_t)((resp_val >> 8U) & 0xFFU);
            p_rx[3] = Sim_CalcTleCrc8(p_rx);
            if (g_sim.spi_force_bad_crc != 0U)
            {
                p_rx[3] ^= 0xFFU;
            }
        }
    }
}

Hal_Status_t BldcMtrDrv_Hal_Spi_Init(Hal_SpiDev_t dev)
{
    (void)dev;
    g_sim.pin_out[HAL_PIN_SPI_CS] = 1U;
    g_sim.spi_async_busy          = 0U;
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Spi_Transfer(Hal_SpiDev_t dev,
                              const uint8_t *p_tx,
                              uint8_t *p_rx,
                              uint16_t len)
{
    (void)dev;
    if ((p_tx == NULL) || (len == 0U))
    {
        return HAL_ERR_PARAM;
    }
    if (g_sim.spi_force_err != 0U)
    {
        return HAL_ERR_HW;
    }

    Sim_ProcessSpiFrame(p_tx, p_rx, len);
    return HAL_OK;
}

Hal_Status_t BldcMtrDrv_Hal_Spi_TransferAsync(Hal_SpiDev_t dev,
                                              const uint8_t *p_tx,
                                              uint8_t *p_rx,
                                              uint16_t len,
                                              Hal_Spi_DoneCb_t cb,
                                              void *p_user_ctx)
{
    (void)dev;
    if ((p_tx == NULL) || (len == 0U) || (len > 4U))
    {
        return HAL_ERR_PARAM;
    }
    if (g_sim.spi_async_busy != 0U)
    {
        return HAL_ERR_BUSY;
    }
    if (g_sim.spi_force_err != 0U)
    {
        return HAL_ERR_HW;
    }

    if (g_sim.spi_async_defer != 0U)
    {
        memcpy(g_sim.spi_async_tx, p_tx, len);
        g_sim.spi_async_rx_ptr = p_rx;
        g_sim.spi_async_len    = len;
        g_sim.spi_async_cb     = cb;
        g_sim.spi_async_ctx    = p_user_ctx;
        g_sim.spi_async_busy   = 1U;
        return HAL_OK;
    }

    Sim_ProcessSpiFrame(p_tx, p_rx, len);
    if (cb != NULL)
    {
        cb(HAL_OK, p_user_ctx);
    }
    return HAL_OK;
}

uint8_t BldcMtrDrv_Hal_Spi_IsBusy(Hal_SpiDev_t dev)
{
    (void)dev;
    return g_sim.spi_async_busy;
}

void HostSim_SetSpiAsyncDefer(uint8_t defer)
{
    g_sim.spi_async_defer = (defer != 0U) ? 1U : 0U;
}

void HostSim_CompleteSpiAsync(void)
{
    if (g_sim.spi_async_busy != 0U)
    {
        Hal_Spi_DoneCb_t cb  = g_sim.spi_async_cb;
        void            *ctx = g_sim.spi_async_ctx;

        Sim_ProcessSpiFrame(g_sim.spi_async_tx, g_sim.spi_async_rx_ptr, g_sim.spi_async_len);
        g_sim.spi_async_busy   = 0U;
        g_sim.spi_async_cb     = NULL;
        g_sim.spi_async_ctx    = NULL;
        g_sim.spi_async_rx_ptr = NULL;
        if (cb != NULL)
        {
            cb(HAL_OK, ctx);
        }
    }
}

void HostSim_SetSpiResponderSif(uint8_t sif)
{
    g_sim.spi_responder_sif = sif;
}

void HostSim_SetSpiRegValue(uint8_t addr, uint16_t val)
{
    if (addr < 128U)
    {
        g_sim.spi_regs[addr] = val;
    }
}

uint16_t HostSim_GetSpiRegValue(uint8_t addr)
{
    return (addr < 128U) ? g_sim.spi_regs[addr] : 0U;
}

void HostSim_SetSpiDeviceId(uint16_t fam_prod)
{
    g_sim.spi_regs[0x70U] = fam_prod;
}

Hal_Status_t BldcMtrDrv_Hal_Tmr_Init(void)
{
    g_sim.comm_armed = 0U;
    return HAL_OK;
}

uint32_t BldcMtrDrv_Hal_Tmr_GetUs(void)
{
    return (uint32_t)(g_sim.time_ticks / HOSTSIM_TICKS_PER_US);
}

uint32_t BldcMtrDrv_Hal_Tmr_GetTicks(void)
{
    return (uint32_t)g_sim.time_ticks;
}

uint32_t BldcMtrDrv_Hal_Tmr_GetTickFreqHz(void)
{
    return HOSTSIM_TICK_FREQ_HZ;
}

void BldcMtrDrv_Hal_Tmr_RegisterCommCb(Hal_Tmr_CommCb_t cb, void *p_user_ctx)
{
    g_sim.comm_cb  = cb;
    g_sim.comm_ctx = p_user_ctx;
}

void BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(uint32_t ticks)
{
    g_sim.last_countdown_ticks = ticks;
    if (ticks == 0U)
    {
        g_sim.comm_armed = 0U;
        if (g_sim.comm_cb != NULL)
        {
            g_sim.comm_cb(g_sim.comm_ctx);
        }
        return;
    }
    g_sim.comm_expire_tick = g_sim.time_ticks + (uint64_t)ticks;
    g_sim.comm_armed       = 1U;
}

void BldcMtrDrv_Hal_Tmr_StopCommCountdown(void)
{
    g_sim.comm_armed = 0U;
}

void BldcMtrDrv_Hal_Tmr_DelayNs(uint32_t ns)
{
    (void)ns;
}

uint8_t Os_Port_StartTick1ms(Os_TickCb_t cb)
{
    if (cb == NULL)
    {
        return 1U;
    }
    g_sim.os_tick_cb        = cb;
    g_sim.os_tick_next_tick = g_sim.time_ticks + ((uint64_t)HOSTSIM_TICKS_PER_US * 1000ULL);
    g_sim.os_tick_running   = 1U;
    return 0U;
}

void Os_Port_StopTick1ms(void)
{
    g_sim.os_tick_running = 0U;
    g_sim.os_tick_cb      = NULL;
}

Hal_Status_t BldcMtrDrv_Hal_Uart_Init(Hal_UartPort_t port)
{
    (void)port;
    g_sim.uart_head = 0U;
    g_sim.uart_tail = 0U;
    return HAL_OK;
}

uint16_t BldcMtrDrv_Hal_Uart_TxFreeSpace(Hal_UartPort_t port)
{
    uint16_t used;
    (void)port;
    used = (uint16_t)((g_sim.uart_head - g_sim.uart_tail) & SIM_UART_RING_MASK);
    return (uint16_t)(SIM_UART_RING_MASK - used);
}

uint16_t BldcMtrDrv_Hal_Uart_Write(Hal_UartPort_t port,
                        const uint8_t *p_data,
                        uint16_t len)
{
    uint16_t written = 0U;
    uint16_t next;
    (void)port;

    if ((p_data == NULL) || (len == 0U))
    {
        return 0U;
    }

    while (written < len)
    {
        next = (uint16_t)((g_sim.uart_head + 1U) & SIM_UART_RING_MASK);
        if (next == g_sim.uart_tail)
        {
            break;
        }
        g_sim.uart_ring[g_sim.uart_head] = p_data[written];
        g_sim.uart_head = next;
        written++;
    }
    return written;
}

Hal_IrqState_t BldcMtrDrv_Hal_Irq_EnterCritical(void)
{
    return g_sim.irq_nest++;
}

void BldcMtrDrv_Hal_Irq_ExitCritical(Hal_IrqState_t state)
{
    g_sim.irq_nest = state;
}

Hal_Status_t BldcMtrDrv_Hal_Wdog_Init(void)
{
    return HAL_OK;
}

void BldcMtrDrv_Hal_Wdog_Refresh(void)
{
    g_sim.wdog_refresh_cnt++;
}
