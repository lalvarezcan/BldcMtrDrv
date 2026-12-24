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
    uint32_t             pwm_freq_hz;
    uint32_t             pwm_period_ticks;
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

/**
 * @brief   Reverse the bit order of an 8-bit byte (MSB <-> LSB) to match the
 *          TLE956x LSB-first SPI wire shift order used by its CRC8 engine.
 * @param[in] v  Input byte to bit-reverse.
 * @return  Bit-reversed 8-bit value.
 */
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

/**
 * @brief   Compute the AUTOSAR / Infineon TLE956x CRC8-H2F checksum over the
 *          first 3 bytes of a 32-bit SPI frame (polynomial 0x2F, init 0xFF,
 *          final XOR 0xFF, with LSB-first input/output bit reflection).
 * @param[in] data  3-byte SPI payload (byte 0: SIF/addr, bytes 1..2: 16-bit data).
 * @return  Computed 8-bit CRC matching the TLE956x hardware SPI slave.
 */
static uint8_t Sim_CalcTleCrc8(const uint8_t data[3])
{
    uint8_t crc = 0xFFU;
    uint8_t i;
    uint8_t b;

    /* TLE956x shifts bits LSB-first through the CRC8-H2F (0x2F) LFSR; reflect
     * each byte on entry and reflect the final inverted CRC on exit. */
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

/**
 * @brief   Reset all simulated peripheral state, virtual clocks, SPI register
 *          bank, UART ring buffer, and diagnostic counters to power-on defaults.
 */
void HostSim_Reset(void)
{
    memset(&g_sim, 0, sizeof(g_sim));
    /* INTN / fault line is active-low: deasserted (logic high) at reset. */
    g_sim.pin_in[HAL_PIN_GATEDRV_FAULT] = 1U;
    g_sim.pwm_mode                      = HAL_PWM_MODE_6PWM;
    g_sim.pwm_freq_hz                   = MOTOR_CFG_PWM_FREQ_HZ;
    g_sim.pwm_period_ticks              = HOSTSIM_TICK_FREQ_HZ / MOTOR_CFG_PWM_FREQ_HZ;
    g_sim.dead_time_ns                  = 250U;
    g_sim.spi_regs[0x70U]               = 0x0402U; /* Default: TLE9563-3QX 5V */
}

/**
 * @brief   Advance the virtual 48 MHz CPU tick counter by delta_ticks, firing
 *          the one-shot commutation countdown ISR if expired and dispatching
 *          every 1 ms OS tick callback whose deadline has elapsed.
 * @param[in] delta_ticks  Elapsed ticks at HOSTSIM_TICK_FREQ_HZ (48 MHz).
 */
void HostSim_AdvanceTicks(uint32_t delta_ticks)
{
    const uint64_t ticks_per_ms = (uint64_t)HOSTSIM_TICKS_PER_US * 1000ULL;

    g_sim.time_ticks += (uint64_t)delta_ticks;

    /* One-shot commutation countdown timer: disarm before invoking callback so
     * the callback can immediately re-arm for the next sector if needed. */
    if ((g_sim.comm_armed != 0U) && (g_sim.time_ticks >= g_sim.comm_expire_tick))
    {
        g_sim.comm_armed = 0U;
        if (g_sim.comm_cb != NULL)
        {
            g_sim.comm_cb(g_sim.comm_ctx);
        }
    }

    /* Periodic 1 ms OS tick scheduler: catch up all missed 1 ms boundaries cleanly. */
    while ((g_sim.os_tick_running != 0U) &&
           (g_sim.os_tick_cb != NULL) &&
           (g_sim.time_ticks >= g_sim.os_tick_next_tick))
    {
        g_sim.os_tick_next_tick += ticks_per_ms;
        g_sim.os_tick_cb();
    }
}

/**
 * @brief   Advance virtual simulation time by delta_us microseconds (converted
 *          to exact 48 MHz CPU ticks).
 * @param[in] delta_us  Elapsed time increment in microseconds.
 */
void HostSim_AdvanceTimeUs(uint32_t delta_us)
{
    HostSim_AdvanceTicks(delta_us * HOSTSIM_TICKS_PER_US);
}

/**
 * @brief   Drive a simulated GPIO input pin level directly.
 * @param[in] pin    Logical GPIO pin identifier.
 * @param[in] level  Non-zero drives logic 1; 0 drives logic 0.
 */
void HostSim_SetPinInput(Hal_PinId_t pin, uint8_t level)
{
    if (pin < HAL_PIN_COUNT)
    {
        g_sim.pin_in[pin] = (level != 0U) ? 1U : 0U;
    }
}

/**
 * @brief   Inspect the last logic level driven by firmware onto a GPIO output pin.
 * @param[in] pin  Logical GPIO pin identifier.
 * @return  Last written output level (0 or 1), or 0 if pin is out of range.
 */
uint8_t HostSim_GetPinOutput(Hal_PinId_t pin)
{
    return (pin < HAL_PIN_COUNT) ? g_sim.pin_out[pin] : 0U;
}

/**
 * @brief   Compute the effective 1-bit BEMF XOR logic level from either the
 *          3 individual comparator pins (SW_XOR_3PIN) or the single HW XOR pin.
 * @return  Current 1-bit BEMF XOR level (0 or 1).
 */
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

/**
 * @brief   Build the state token sampled by the 16 kHz synchronous PWM ISR:
 *          a 3-bit comparator code (A<<2 | B<<1 | C) in SW_XOR_3PIN mode, or
 *          the 1-bit HW XOR level in HW_XOR mode.
 * @return  State token used to detect synchronous pin transitions.
 */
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

/**
 * @brief   Inject a rising or falling edge on the 1-pin HW BEMF XOR input and
 *          dispatch the ZC ISR callback when HW_XOR + EXT_IRQ mode is active.
 * @param[in] edge  Simulated edge direction (HAL_GPIO_EDGE_RISING or HAL_GPIO_EDGE_FALLING).
 */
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

/**
 * @brief   Update the 3 raw BEMF comparator input pins (A, B, C) and, in
 *          SW_XOR_3PIN + EXT_IRQ mode, fire the ZC callback if their software
 *          XOR parity toggled.
 * @param[in] comp_a  Phase A comparator logic level (0 or non-zero).
 * @param[in] comp_b  Phase B comparator logic level (0 or non-zero).
 * @param[in] comp_c  Phase C comparator logic level (0 or non-zero).
 */
void HostSim_SetBemfComparators(uint8_t comp_a, uint8_t comp_b, uint8_t comp_c)
{
    uint8_t a       = (comp_a != 0U) ? 1U : 0U;
    uint8_t b       = (comp_b != 0U) ? 1U : 0U;
    uint8_t c       = (comp_c != 0U) ? 1U : 0U;
    uint8_t xor_lvl = (uint8_t)((a ^ b ^ c) & 0x01U);

    g_sim.pin_in[HAL_PIN_BEMF_COMP_A] = a;
    g_sim.pin_in[HAL_PIN_BEMF_COMP_B] = b;
    g_sim.pin_in[HAL_PIN_BEMF_COMP_C] = c;

    /* In asynchronous EXT_IRQ mode, fire immediately on any software XOR toggle.
     * In PWM_16KHZ mode, pin changes are deferred until the next 16 kHz PWM ISR. */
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

/**
 * @brief   Simulate one 16 kHz master PWM period ISR tick. In synchronous
 *          HAL_BEMF_SAMPLE_PWM_16KHZ mode, samples the BEMF pin token and
 *          invokes the ZC callback on any change (saving a rollback snapshot in
 *          case firmware rejects the edge during blanking).
 */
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
            /* Preserve previous token so BldcMtrDrv_Hal_Gpio_RejectZcEdge() can roll
             * back if this transition occurred inside the post-commutation blanking window. */
            g_sim.sw_sample_rollback = g_sim.sw_sample_prev;
            g_sim.sw_sample_prev     = token;
            g_sim.sw_xor_prev        = xor_lvl;
            g_sim.zc_cb(edge, (uint32_t)g_sim.time_ticks, g_sim.zc_ctx);
        }
    }
}

/**
 * @brief   Return the total count of 16 kHz PWM ISR ticks fired since reset.
 * @return  Cumulative 16 kHz PWM ISR count.
 */
uint32_t HostSim_GetPwm16kHzIsrCount(void)
{
    return g_sim.pwm_16khz_isr_cnt;
}

/**
 * @brief   Invoke the registered ADC End-of-Conversion ISR callback with the
 *          supplied 12-bit raw current and VBUS samples.
 * @param[in] raw_current  Simulated 12-bit raw shunt current ADC count.
 * @param[in] raw_vbus     Simulated 12-bit raw DC bus voltage ADC count.
 */
void HostSim_TriggerAdcEoc(uint16_t raw_current, uint16_t raw_vbus)
{
    if (g_sim.adc_cb != NULL)
    {
        g_sim.adc_cb(raw_current, raw_vbus, g_sim.adc_ctx);
    }
}

/**
 * @brief   Invoke the registered external fault interrupt callback for a pin
 *          when its fault IRQ is enabled.
 * @param[in] pin  Logical GPIO pin identifier triggering the fault interrupt.
 */
void HostSim_TriggerFaultIrq(Hal_PinId_t pin)
{
    if ((pin < HAL_PIN_COUNT) &&
        (g_sim.fault_irq_en[pin] != 0U) &&
        (g_sim.fault_cb[pin] != NULL))
    {
        g_sim.fault_cb[pin](g_sim.fault_ctx[pin]);
    }
}

/**
 * @brief   Read the simulated PWM duty cycle (permille) for a given phase.
 * @param[in] phase  Inverter phase selector (A, B, or C).
 * @return  Duty cycle in permille (0..1000), or 0 if phase is out of range.
 */
uint16_t HostSim_GetPwmDuty(Hal_PwmPhase_t phase)
{
    return (phase < HAL_PWM_PHASE_COUNT) ? g_sim.pwm_duty[phase] : 0U;
}

/**
 * @brief   Read whether PWM output is currently enabled for a given phase.
 * @param[in] phase  Inverter phase selector (A, B, or C).
 * @return  1 if enabled, 0 if disabled or phase is out of range.
 */
uint8_t HostSim_GetPwmEnabled(Hal_PwmPhase_t phase)
{
    return (phase < HAL_PWM_PHASE_COUNT) ? g_sim.pwm_en[phase] : 0U;
}

/**
 * @brief   Read the currently programmed half-bridge mode for a given phase.
 * @param[in] phase  Inverter phase selector (A, B, or C).
 * @return  Active Hal_HalfBridgeMode_t, or HAL_HB_FLOAT if phase is invalid.
 */
Hal_HalfBridgeMode_t HostSim_GetHalfBridgeMode(Hal_PwmPhase_t phase)
{
    return (phase < HAL_PWM_PHASE_COUNT) ? g_sim.hb_mode[phase] : HAL_HB_FLOAT;
}

/**
 * @brief   Return how many times BldcMtrDrv_Hal_Pwm_AllOff() has been called.
 * @return  Cumulative PWM all-off call count since reset.
 */
uint32_t HostSim_GetPwmAllOffCount(void)
{
    return g_sim.pwm_alloff_cnt;
}

/**
 * @brief   Closed-loop SIL simulation driver: integrates the physical motor and
 *          6-MOSFET inverter plant across total_us in step_us quanta while
 *          synchronously advancing the 48 MHz CPU tick timer, commutation
 *          countdown ISR, 1 ms OS tick, BEMF comparator edges, hardware fault
 *          IRQ, and 16 kHz PWM-triggered ADC EOC callbacks.
 * @param[in,out] p_plant   Physical motor/inverter plant instance to advance.
 * @param[in]     p_cal     ADC calibration structure for raw current/VBUS synthesis.
 * @param[in]     stage_en  Non-zero if power stage is enabled; 0 forces Hi-Z float.
 * @param[in]     total_us  Total simulation duration in microseconds.
 * @param[in]     step_us   Sub-step integration quantum in microseconds (must be > 0).
 */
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

        /* 2. Advance 48 MHz timer & fire Q15 commutation countdown ISR and 1 ms OS ticks if due. */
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

        /* 5. Fire master PWM ISR (3000 ticks @ 16 kHz, 2400 @ 20 kHz, 2000 @ 24 kHz)
         *    for synchronous BEMF pin sampling (if selected) and PWM-triggered ADC EOC. */
        g_sim.plant_pwm_accum_ticks += (dt_us * HOSTSIM_TICKS_PER_US);
        while (g_sim.plant_pwm_accum_ticks >= g_sim.pwm_period_ticks)
        {
            uint16_t raw_i;
            uint16_t raw_v;
            g_sim.plant_pwm_accum_ticks -= g_sim.pwm_period_ticks;
            HostSim_TriggerPwm16kHzIsr();
            raw_i = MotorPlant_GetAdcRawCurrent(p_plant, p_cal);
            raw_v = MotorPlant_GetAdcRawVbus(p_plant, p_cal);
            HostSim_TriggerAdcEoc(raw_i, raw_v);
        }

        elapsed += dt_us;
    }
}

/**
 * @brief   Enable or disable inversion of all three simulated BEMF comparator
 *          outputs to test inverted hardware polarity detection.
 * @param[in] inverted  Non-zero to invert all 3 comparator bits; 0 for normal.
 */
void HostSim_SetPlantCompInverted(uint8_t inverted)
{
    g_sim.plant_comp_inverted = (inverted != 0U) ? 1U : 0U;
}

/**
 * @brief   Enable or disable the terminal-voltage comparator model in which
 *          actively driven phases read their applied leg state while only the
 *          floating phase reports its BEMF sign.
 * @param[in] enabled  Non-zero to enable terminal-voltage modeling; 0 for pure BEMF.
 */
void HostSim_SetPlantCompTerminalModel(uint8_t enabled)
{
    g_sim.plant_comp_terminal = (enabled != 0U) ? 1U : 0U;
}

/**
 * @brief   Return the tick duration loaded into the most recent commutation countdown.
 * @return  Last countdown value in 48 MHz CPU ticks.
 */
uint32_t HostSim_GetLastCountdownTicks(void)
{
    return g_sim.last_countdown_ticks;
}

/**
 * @brief   Query whether the one-shot commutation countdown timer is armed.
 * @return  1 if armed, 0 otherwise.
 */
uint8_t HostSim_IsCountdownArmed(void)
{
    return g_sim.comm_armed;
}

/**
 * @brief   Enable or disable CRC8 corruption on simulated TLE956x SPI responses.
 * @param[in] bad_crc  Non-zero to corrupt response CRC8 bytes; 0 for valid CRC8.
 */
void HostSim_SetSpiForceBadCrc(uint8_t bad_crc)
{
    g_sim.spi_force_bad_crc = (bad_crc != 0U) ? 1U : 0U;
}

/**
 * @brief   Enable or disable simulated SPI hardware error injection (HAL_ERR_HW).
 * @param[in] err  Non-zero to force HAL_ERR_HW on SPI transfers; 0 for normal.
 */
void HostSim_SetSpiForceError(uint8_t err)
{
    g_sim.spi_force_err = (err != 0U) ? 1U : 0U;
}

/**
 * @brief   Return the total number of SPI frames processed since reset.
 * @return  Cumulative SPI frame count.
 */
uint32_t HostSim_GetSpiTxCount(void)
{
    return g_sim.spi_tx_cnt;
}

/**
 * @brief   Copy the raw 4-byte MOSI payload of the last SPI transfer.
 * @param[out] out_4bytes  4-byte output buffer. Ignored if NULL.
 */
void HostSim_GetLastSpiTx(uint8_t out_4bytes[4])
{
    if (out_4bytes != NULL)
    {
        memcpy(out_4bytes, g_sim.spi_last_tx, 4U);
    }
}

/**
 * @brief   Copy the raw 4-byte MOSI payload of the last SPI write transfer.
 * @param[out] out_4bytes  4-byte output buffer. Ignored if NULL.
 */
void HostSim_GetLastSpiWriteTx(uint8_t out_4bytes[4])
{
    if (out_4bytes != NULL)
    {
        memcpy(out_4bytes, g_sim.spi_last_write_tx, 4U);
    }
}

/**
 * @brief   Pop up to max_len bytes from the simulated UART TX ring buffer.
 * @param[out] p_out    Optional destination buffer; NULL discards popped bytes.
 * @param[in]  max_len  Maximum number of bytes to pop.
 * @return  Number of bytes actually popped from the ring buffer.
 */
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

/**
 * @brief   Return the total number of MCU watchdog refresh calls since reset.
 * @return  Cumulative watchdog refresh count.
 */
uint32_t HostSim_GetWdogRefreshCount(void)
{
    return g_sim.wdog_refresh_cnt;
}

/* --------------------------------------------------------------------------
 * Interfaces/hal_*.h implementations
 * -------------------------------------------------------------------------- */

/**
 * @brief   Initialize the simulated 3-phase PWM peripheral to 6-PWM mode with
 *          250 ns default dead-time and all half-bridges forced off (Hi-Z).
 * @return  HAL_OK always.
 */
Hal_Status_t BldcMtrDrv_Hal_Pwm_Init(void)
{
    g_sim.pwm_mode         = HAL_PWM_MODE_6PWM;
    g_sim.pwm_freq_hz      = MOTOR_CFG_PWM_FREQ_HZ;
    g_sim.pwm_period_ticks = HOSTSIM_TICK_FREQ_HZ / MOTOR_CFG_PWM_FREQ_HZ;
    g_sim.dead_time_ns     = 250U;
    BldcMtrDrv_Hal_Pwm_AllOff();
    return HAL_OK;
}

/**
 * @brief   Select the simulated inverter PWM modulation topology (6-PWM or 3-PWM).
 * @param[in] mode  Requested Hal_PwmMode_t modulation mode.
 * @return  HAL_OK always.
 */
Hal_Status_t BldcMtrDrv_Hal_Pwm_SetMode(Hal_PwmMode_t mode)
{
    g_sim.pwm_mode = mode;
    return HAL_OK;
}

/**
 * @brief   Query the currently configured inverter PWM modulation topology.
 * @return  Active Hal_PwmMode_t value.
 */
Hal_PwmMode_t BldcMtrDrv_Hal_Pwm_GetMode(void)
{
    return g_sim.pwm_mode;
}

/**
 * @brief   Configure the simulated master PWM carrier frequency (16, 20, or 24 kHz).
 * @param[in] freq_hz  Target PWM carrier frequency in Hz.
 * @return  HAL_OK on success, or HAL_ERR_PARAM if freq_hz is not supported.
 */
Hal_Status_t BldcMtrDrv_Hal_Pwm_SetFreqHz(uint32_t freq_hz)
{
    if ((freq_hz != (uint32_t)HAL_PWM_FREQ_16KHZ) &&
        (freq_hz != (uint32_t)HAL_PWM_FREQ_20KHZ) &&
        (freq_hz != (uint32_t)HAL_PWM_FREQ_24KHZ))
    {
        return HAL_ERR_PARAM;
    }

    g_sim.pwm_freq_hz      = freq_hz;
    g_sim.pwm_period_ticks = HOSTSIM_TICK_FREQ_HZ / freq_hz;
    return HAL_OK;
}

/**
 * @brief   Query the active simulated master PWM carrier frequency in Hz.
 * @return  Active PWM frequency (16000, 20000, or 24000 Hz).
 */
uint32_t BldcMtrDrv_Hal_Pwm_GetFreqHz(void)
{
    return (g_sim.pwm_freq_hz > 0U) ? g_sim.pwm_freq_hz : MOTOR_CFG_PWM_FREQ_HZ;
}

/**
 * @brief   Program the simulated complementary half-bridge dead-time.
 * @param[in] dead_time_ns  Break-before-make dead-time in nanoseconds.
 */
void BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(uint32_t dead_time_ns)
{
    g_sim.dead_time_ns = dead_time_ns;
}

/**
 * @brief   Read back the programmed complementary half-bridge dead-time.
 * @return  Current dead-time setting in nanoseconds.
 */
uint32_t BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(void)
{
    return g_sim.dead_time_ns;
}

/**
 * @brief   Configure one inverter phase half-bridge mode (FLOAT, LOW, HIGH, or
 *          complementary PWM) and clamp its duty cycle to HAL_PWM_DUTY_MAX.
 * @param[in] phase          Target inverter phase (A, B, or C).
 * @param[in] hb_mode        Desired half-bridge drive state.
 * @param[in] duty_permille  Normalized PWM duty in permille (0..1000).
 */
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

/**
 * @brief   Update the PWM duty cycle of a single phase (clamped to HAL_PWM_DUTY_MAX).
 * @param[in] phase          Target inverter phase (A, B, or C).
 * @param[in] duty_permille  Normalized duty cycle in permille (0..1000).
 */
void BldcMtrDrv_Hal_Pwm_SetDuty(Hal_PwmPhase_t phase, uint16_t duty_permille)
{
    if (phase < HAL_PWM_PHASE_COUNT)
    {
        g_sim.pwm_duty[phase] = (duty_permille > HAL_PWM_DUTY_MAX)
                              ? HAL_PWM_DUTY_MAX : duty_permille;
    }
}

/**
 * @brief   Enable complementary PWM output on a single inverter phase.
 * @param[in] phase  Target inverter phase (A, B, or C).
 */
void BldcMtrDrv_Hal_Pwm_Enable(Hal_PwmPhase_t phase)
{
    if (phase < HAL_PWM_PHASE_COUNT)
    {
        g_sim.pwm_en[phase]  = 1U;
        g_sim.hb_mode[phase] = HAL_HB_PWM;
    }
}

/**
 * @brief   Disable PWM output on a single inverter phase and place it in Hi-Z FLOAT.
 * @param[in] phase  Target inverter phase (A, B, or C).
 */
void BldcMtrDrv_Hal_Pwm_Disable(Hal_PwmPhase_t phase)
{
    if (phase < HAL_PWM_PHASE_COUNT)
    {
        g_sim.pwm_en[phase]  = 0U;
        g_sim.hb_mode[phase] = HAL_HB_FLOAT;
    }
}

/**
 * @brief   Immediately force all 3 inverter half-bridges off (Hi-Z FLOAT, 0 duty)
 *          and increment the diagnostic all-off counter.
 */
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

/**
 * @brief   Initialize the simulated ADC peripheral.
 * @return  HAL_OK always.
 */
Hal_Status_t BldcMtrDrv_Hal_Adc_Init(void)
{
    return HAL_OK;
}

/**
 * @brief   Register the End-of-Conversion (EOC) ISR callback invoked whenever
 *          new shunt current and DC bus voltage samples are ready.
 * @param[in] cb          ADC EOC callback function pointer.
 * @param[in] p_user_ctx  Opaque user context pointer passed back to cb.
 */
void BldcMtrDrv_Hal_Adc_RegisterEocCb(Hal_Adc_EocCb_t cb, void *p_user_ctx)
{
    g_sim.adc_cb  = cb;
    g_sim.adc_ctx = p_user_ctx;
}

/**
 * @brief   Software-trigger an ADC scan (no-op in host simulation; completions
 *          are injected via HostSim_TriggerAdcEoc() or HostSim_StepPlantClosedLoop()).
 */
void BldcMtrDrv_Hal_Adc_TriggerScan(void)
{
    /* Tests drive ADC completion via HostSim_TriggerAdcEoc(). */
}

/**
 * @brief   Initialize simulated GPIO outputs to safe power-on defaults
 *          (SPI chip-select deasserted high, gate driver enable deasserted low).
 * @return  HAL_OK always.
 */
Hal_Status_t BldcMtrDrv_Hal_Gpio_Init(void)
{
    g_sim.pin_out[HAL_PIN_SPI_CS]     = 1U;
    g_sim.pin_out[HAL_PIN_GATEDRV_EN] = 0U;
    return HAL_OK;
}

/**
 * @brief   Read the current logic level of a simulated GPIO input pin.
 *          When reading HAL_PIN_BEMF_XOR in SW_XOR_3PIN mode, returns the
 *          computed software parity (COMP_A ^ COMP_B ^ COMP_C).
 * @param[in] pin  Logical GPIO pin identifier.
 * @return  Logic level (0 or 1), or 0 if pin is out of range.
 */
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

/**
 * @brief   Drive a simulated GPIO output pin to logic low (0) or logic high (1).
 * @param[in] pin    Logical GPIO pin identifier.
 * @param[in] level  Non-zero drives 1; 0 drives 0.
 */
void BldcMtrDrv_Hal_Gpio_Write(Hal_PinId_t pin, uint8_t level)
{
    if (pin < HAL_PIN_COUNT)
    {
        g_sim.pin_out[pin] = (level != 0U) ? 1U : 0U;
    }
}

/**
 * @brief   Configure the BEMF comparator input topology (1-pin HW_XOR or
 *          3-pin SW_XOR_3PIN) and resynchronize edge-detection baselines.
 * @param[in] mode  Desired Hal_BemfMode_t topology.
 */
void BldcMtrDrv_Hal_Gpio_SetBemfMode(Hal_BemfMode_t mode)
{
    g_sim.bemf_mode          = mode;
    g_sim.sw_xor_prev        = Sim_ReadBemfXorLevel();
    g_sim.sw_sample_prev     = Sim_ReadBemfSampleToken();
    g_sim.sw_sample_rollback = g_sim.sw_sample_prev;
}

/**
 * @brief   Query the active BEMF comparator input topology.
 * @return  Current Hal_BemfMode_t setting.
 */
Hal_BemfMode_t BldcMtrDrv_Hal_Gpio_GetBemfMode(void)
{
    return g_sim.bemf_mode;
}

/**
 * @brief   Select how BEMF zero-crossing transitions are captured (asynchronous
 *          external pin IRQ or synchronous 16 kHz PWM ISR sampling) and
 *          resynchronize sample baselines.
 * @param[in] sample_mode  Desired Hal_BemfSampleMode_t capture mode.
 */
void BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(Hal_BemfSampleMode_t sample_mode)
{
    g_sim.bemf_sample_mode   = sample_mode;
    g_sim.sw_xor_prev        = Sim_ReadBemfXorLevel();
    g_sim.sw_sample_prev     = Sim_ReadBemfSampleToken();
    g_sim.sw_sample_rollback = g_sim.sw_sample_prev;
}

/**
 * @brief   Query the active BEMF zero-crossing sampling mode.
 * @return  Current Hal_BemfSampleMode_t setting.
 */
Hal_BemfSampleMode_t BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(void)
{
    return g_sim.bemf_sample_mode;
}

/**
 * @brief   Register a hardware fault ISR callback for a given GPIO input pin.
 * @param[in] pin         Logical GPIO pin identifier (e.g., HAL_PIN_GATEDRV_FAULT).
 * @param[in] cb          Fault callback function pointer.
 * @param[in] p_user_ctx  Opaque user context pointer passed to cb.
 */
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

/**
 * @brief   Enable external fault interrupt delivery for a given GPIO pin.
 * @param[in] pin  Logical GPIO pin identifier.
 */
void BldcMtrDrv_Hal_Gpio_EnableFaultIrq(Hal_PinId_t pin)
{
    if (pin < HAL_PIN_COUNT)
    {
        g_sim.fault_irq_en[pin] = 1U;
    }
}

/**
 * @brief   Register the BEMF zero-crossing ISR callback for HAL_PIN_BEMF_XOR.
 * @param[in] pin         Must be HAL_PIN_BEMF_XOR; other pins are ignored.
 * @param[in] cb          Zero-crossing callback function pointer.
 * @param[in] p_user_ctx  Opaque user context pointer passed to cb.
 */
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

/**
 * @brief   Enable BEMF zero-crossing edge detection on HAL_PIN_BEMF_XOR and
 *          snapshot the current comparator state to prevent a spurious edge.
 * @param[in] pin  Must be HAL_PIN_BEMF_XOR; other pins are ignored.
 */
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

/**
 * @brief   Disable BEMF zero-crossing edge detection on HAL_PIN_BEMF_XOR.
 * @param[in] pin  Must be HAL_PIN_BEMF_XOR; other pins are ignored.
 */
void BldcMtrDrv_Hal_Gpio_DisableZcIrq(Hal_PinId_t pin)
{
    if (pin == HAL_PIN_BEMF_XOR)
    {
        g_sim.zc_irq_en = 0U;
    }
}

/**
 * @brief   Roll back the 16 kHz synchronous BEMF sample token to its pre-edge
 *          value when the commutation engine rejects an edge during blanking,
 *          allowing the held pin level to be re-evaluated on the next PWM tick.
 */
void BldcMtrDrv_Hal_Gpio_RejectZcEdge(void)
{
    if (g_sim.bemf_sample_mode == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        g_sim.sw_sample_prev = g_sim.sw_sample_rollback;
    }
}

/**
 * @brief   Emulate a 32-bit Infineon TLE956x SPI slave transaction: decodes
 *          little-endian 7-bit address + R/W bit, updates the 128-register bank
 *          (including W1C status registers 0x40..0x60), and builds the 4-byte
 *          MISO response with SIF byte and CRC8-H2F (optionally corrupted).
 * @param[in]  p_tx  MOSI frame bytes transmitted by the master.
 * @param[out] p_rx  Optional MISO buffer populated on 4-byte transfers; may be NULL.
 * @param[in]  len   Transfer length in bytes (TLE956x frames are 4 bytes).
 */
static void Sim_ProcessSpiFrame(const uint8_t *p_tx, uint8_t *p_rx, uint16_t len)
{
    uint8_t  addr;
    uint8_t  is_write;
    uint16_t tx_val;
    uint16_t resp_val;

    g_sim.spi_tx_cnt++;
    if (len >= 4U)
    {
        /* TLE956x 32-bit SPI format (LSB-first):
         *   Byte 0: [7]=Write(1)/Read(0), [6:0]=7-bit register address
         *   Byte 1: Data LSB, Byte 2: Data MSB, Byte 3: CRC8-H2F */
        memcpy(g_sim.spi_last_tx, p_tx, 4U);
        addr     = (uint8_t)(p_tx[0] & 0x7FU);
        is_write = (uint8_t)((p_tx[0] & 0x80U) != 0U ? 1U : 0U);
        tx_val   = (uint16_t)(((uint16_t)p_tx[2] << 8U) | (uint16_t)p_tx[1]);

        if (is_write != 0U)
        {
            memcpy(g_sim.spi_last_write_tx, p_tx, 4U);
            if ((addr >= 0x40U) && (addr <= 0x60U))
            {
                /* Status register clear (0x40..0x60): writing 1 clears bits (W1C),
                 * or writing 0x0000 clears the entire status register. */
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

        /* Build 4-byte MISO response: [SIF, data_lo, data_hi, CRC8-H2F]. */
        if ((p_rx != NULL) && (len == 4U))
        {
            p_rx[0] = g_sim.spi_responder_sif;
            p_rx[1] = (uint8_t)(resp_val & 0xFFU);
            p_rx[2] = (uint8_t)((resp_val >> 8U) & 0xFFU);
            p_rx[3] = Sim_CalcTleCrc8(p_rx);
            if (g_sim.spi_force_bad_crc != 0U)
            {
                /* Invert all CRC bits to trigger firmware CRC mismatch handling. */
                p_rx[3] ^= 0xFFU;
            }
        }
    }
}

/**
 * @brief   Initialize the simulated SPI controller (CS high, async engine idle).
 * @param[in] dev  Logical SPI device identifier (unused in single-slave sim).
 * @return  HAL_OK always.
 */
Hal_Status_t BldcMtrDrv_Hal_Spi_Init(Hal_SpiDev_t dev)
{
    (void)dev;
    g_sim.pin_out[HAL_PIN_SPI_CS] = 1U;
    g_sim.spi_async_busy          = 0U;
    return HAL_OK;
}

/**
 * @brief   Execute a synchronous blocking SPI transfer against the simulated
 *          TLE956x slave responder.
 * @param[in]  dev   Logical SPI device identifier.
 * @param[in]  p_tx  Pointer to MOSI transmit buffer (must be non-NULL).
 * @param[out] p_rx  Optional pointer to MISO receive buffer.
 * @param[in]  len   Transfer length in bytes (must be > 0).
 * @return  HAL_OK on success, HAL_ERR_PARAM on invalid args, or HAL_ERR_HW if error injected.
 */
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

/**
 * @brief   Start a non-blocking asynchronous SPI transfer. Completes immediately
 *          unless deferred mode was enabled via HostSim_SetSpiAsyncDefer(1), in
 *          which case it remains BUSY until HostSim_CompleteSpiAsync() is called.
 * @param[in]  dev         Logical SPI device identifier.
 * @param[in]  p_tx        Pointer to MOSI transmit buffer (1..4 bytes).
 * @param[out] p_rx        Optional pointer to MISO receive buffer.
 * @param[in]  len         Transfer length in bytes (1..4).
 * @param[in]  cb          Optional completion callback invoked when transfer finishes.
 * @param[in]  p_user_ctx  Opaque user context pointer passed to cb.
 * @return  HAL_OK if started/completed, HAL_ERR_PARAM, HAL_ERR_BUSY, or HAL_ERR_HW.
 */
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

    /* Deferred mode models DMA/ISR latency so tests can verify zero busy-wait
     * and urgent FIFO preemption while a frame is in flight. */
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

/**
 * @brief   Query whether an asynchronous SPI transfer is currently in flight.
 * @param[in] dev  Logical SPI device identifier.
 * @return  1 if busy, 0 if idle.
 */
uint8_t BldcMtrDrv_Hal_Spi_IsBusy(Hal_SpiDev_t dev)
{
    (void)dev;
    return g_sim.spi_async_busy;
}

/**
 * @brief   Enable or disable deferred completion for asynchronous SPI transfers.
 * @param[in] defer  Non-zero to hold async transfers in flight until HostSim_CompleteSpiAsync().
 */
void HostSim_SetSpiAsyncDefer(uint8_t defer)
{
    g_sim.spi_async_defer = (defer != 0U) ? 1U : 0U;
}

/**
 * @brief   Complete an in-flight deferred asynchronous SPI transfer, execute
 *          Sim_ProcessSpiFrame(), clear busy state, and fire the completion callback.
 */
void HostSim_CompleteSpiAsync(void)
{
    if (g_sim.spi_async_busy != 0U)
    {
        Hal_Spi_DoneCb_t cb  = g_sim.spi_async_cb;
        void            *ctx = g_sim.spi_async_ctx;

        Sim_ProcessSpiFrame(g_sim.spi_async_tx, g_sim.spi_async_rx_ptr, g_sim.spi_async_len);
        /* Clear async state before invoking callback so the callback may chain the next frame. */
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

/**
 * @brief   Set the 8-bit Status Information Field (SIF) byte returned in MISO[0].
 * @param[in] sif  SIF bitmask to inject into subsequent SPI responses.
 */
void HostSim_SetSpiResponderSif(uint8_t sif)
{
    g_sim.spi_responder_sif = sif;
}

/**
 * @brief   Write directly into the simulated TLE956x 128-register memory bank.
 * @param[in] addr  7-bit register address (0..127).
 * @param[in] val   16-bit register value to store.
 */
void HostSim_SetSpiRegValue(uint8_t addr, uint16_t val)
{
    if (addr < 128U)
    {
        g_sim.spi_regs[addr] = val;
    }
}

/**
 * @brief   Read directly from the simulated TLE956x 128-register memory bank.
 * @param[in] addr  7-bit register address (0..127).
 * @return  Stored 16-bit register value, or 0 if addr >= 128.
 */
uint16_t HostSim_GetSpiRegValue(uint8_t addr)
{
    return (addr < 128U) ? g_sim.spi_regs[addr] : 0U;
}

/**
 * @brief   Program the simulated TLE956x FAM_PROD_STAT register (0x70) to
 *          emulate a specific family/product variant.
 * @param[in] fam_prod  16-bit FAM_PROD_STAT value.
 */
void HostSim_SetSpiDeviceId(uint16_t fam_prod)
{
    g_sim.spi_regs[0x70U] = fam_prod;
}

/**
 * @brief   Initialize the simulated high-resolution timer and disarm any
 *          pending commutation countdown.
 * @return  HAL_OK always.
 */
Hal_Status_t BldcMtrDrv_Hal_Tmr_Init(void)
{
    g_sim.comm_armed = 0U;
    return HAL_OK;
}

/**
 * @brief   Read the current virtual monotonic timestamp in microseconds.
 * @return  Elapsed simulated time in microseconds (truncated to 32-bit).
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetUs(void)
{
    return (uint32_t)(g_sim.time_ticks / HOSTSIM_TICKS_PER_US);
}

/**
 * @brief   Read the current virtual 48 MHz CPU tick counter.
 * @return  Lower 32 bits of the simulated 48 MHz free-running tick counter.
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetTicks(void)
{
    return (uint32_t)g_sim.time_ticks;
}

/**
 * @brief   Return the simulated high-resolution timer tick frequency in Hz.
 * @return  HOSTSIM_TICK_FREQ_HZ (48,000,000 Hz).
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetTickFreqHz(void)
{
    return HOSTSIM_TICK_FREQ_HZ;
}

/**
 * @brief   Register the one-shot commutation countdown expiry ISR callback.
 * @param[in] cb          Commutation callback function pointer.
 * @param[in] p_user_ctx  Opaque user context pointer passed to cb.
 */
void BldcMtrDrv_Hal_Tmr_RegisterCommCb(Hal_Tmr_CommCb_t cb, void *p_user_ctx)
{
    g_sim.comm_cb  = cb;
    g_sim.comm_ctx = p_user_ctx;
}

/**
 * @brief   Arm the one-shot commutation countdown timer for a delay in 48 MHz
 *          CPU ticks. A zero-tick request (e.g., 30 deg phase advance) fires
 *          the commutation callback immediately without arming the timer.
 * @param[in] ticks  Countdown delay in 48 MHz CPU ticks.
 */
void BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(uint32_t ticks)
{
    g_sim.last_countdown_ticks = ticks;
    if (ticks == 0U)
    {
        /* Zero delay: immediate commutation on ZC (30 deg phase advance). */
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

/**
 * @brief   Disarm any active one-shot commutation countdown timer.
 */
void BldcMtrDrv_Hal_Tmr_StopCommCountdown(void)
{
    g_sim.comm_armed = 0U;
}

/**
 * @brief   Short nanosecond busy-wait delay (no-op on host PC simulator).
 * @param[in] ns  Requested delay in nanoseconds (unused).
 */
void BldcMtrDrv_Hal_Tmr_DelayNs(uint32_t ns)
{
    (void)ns;
}

/**
 * @brief   Start the virtual 1 ms periodic OS tick timer driven by
 *          HostSim_AdvanceTicks() at 48,000 ticks/ms.
 * @param[in] cb  1 ms OS tick callback function pointer (must be non-NULL).
 * @return  0 on success, 1 if cb is NULL.
 */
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

/**
 * @brief   Stop the virtual 1 ms periodic OS tick timer and clear its callback.
 */
void Os_Port_StopTick1ms(void)
{
    g_sim.os_tick_running = 0U;
    g_sim.os_tick_cb      = NULL;
}

/**
 * @brief   Initialize the simulated non-blocking UART TX ring buffer.
 * @param[in] port  Logical UART port identifier (unused in single-port sim).
 * @return  HAL_OK always.
 */
Hal_Status_t BldcMtrDrv_Hal_Uart_Init(Hal_UartPort_t port)
{
    (void)port;
    g_sim.uart_head = 0U;
    g_sim.uart_tail = 0U;
    return HAL_OK;
}

/**
 * @brief   Query the remaining free byte capacity in the simulated UART TX
 *          ring buffer (reserving 1 slot to distinguish full from empty).
 * @param[in] port  Logical UART port identifier.
 * @return  Number of bytes that can be enqueued without dropping data.
 */
uint16_t BldcMtrDrv_Hal_Uart_TxFreeSpace(Hal_UartPort_t port)
{
    uint16_t used;
    (void)port;
    used = (uint16_t)((g_sim.uart_head - g_sim.uart_tail) & SIM_UART_RING_MASK);
    return (uint16_t)(SIM_UART_RING_MASK - used);
}

/**
 * @brief   Enqueue up to len bytes into the simulated non-blocking UART TX
 *          ring buffer, stopping cleanly if the buffer becomes full.
 * @param[in] port    Logical UART port identifier.
 * @param[in] p_data  Pointer to source byte buffer.
 * @param[in] len     Number of bytes requested to enqueue.
 * @return  Actual number of bytes enqueued.
 */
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

/**
 * @brief   Enter a simulated interrupt critical section by incrementing the
 *          nesting depth counter.
 * @return  Previous nesting depth to be restored by BldcMtrDrv_Hal_Irq_ExitCritical().
 */
Hal_IrqState_t BldcMtrDrv_Hal_Irq_EnterCritical(void)
{
    return g_sim.irq_nest++;
}

/**
 * @brief   Exit a simulated interrupt critical section and restore prior state.
 * @param[in] state  Saved nesting depth returned by BldcMtrDrv_Hal_Irq_EnterCritical().
 */
void BldcMtrDrv_Hal_Irq_ExitCritical(Hal_IrqState_t state)
{
    g_sim.irq_nest = state;
}

/**
 * @brief   Initialize the simulated MCU watchdog timer.
 * @return  HAL_OK always.
 */
Hal_Status_t BldcMtrDrv_Hal_Wdog_Init(void)
{
    return HAL_OK;
}

/**
 * @brief   Record one MCU watchdog refresh kick in the simulation counter.
 */
void BldcMtrDrv_Hal_Wdog_Refresh(void)
{
    g_sim.wdog_refresh_cnt++;
}
