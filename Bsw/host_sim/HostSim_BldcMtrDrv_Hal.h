/**
 * @file    Bsw/host_sim/HostSim_BldcMtrDrv_Hal.h
 * @brief   Host PC simulation port test-harness control & inspection API
 *          for sensorless BEMF XOR, CPU-tick countdown timer, IPD, and SPI/UART.
 */

#ifndef PORTS_HOST_SIM_HAL_H
#define PORTS_HOST_SIM_HAL_H

#include "BldcMtrDrv_Hal_types.h"
#include "MotorPlant_Sim.h"

/** Simulated high-resolution CPU tick clock (48 MHz -> 48 ticks/us). */
#define HOSTSIM_TICK_FREQ_HZ        (48000000U)
#define HOSTSIM_TICKS_PER_US        (48U)
/** Exact 16 kHz master PWM period in CPU ticks (48 MHz / 16 kHz = 3000 = 62.5 us). */
#define HOSTSIM_PWM_PERIOD_TICKS    (3000U)

/** Reset all simulated peripheral state, timers, ring buffers, and counters. */
void HostSim_Reset(void);

/** Advance simulated time by delta_us microseconds (also advances ticks & countdown). */
void HostSim_AdvanceTimeUs(uint32_t delta_us);

/** Advance simulated CPU tick counter by exact ticks (fires countdown if expired). */
void HostSim_AdvanceTicks(uint32_t delta_ticks);

/** Set logical GPIO input pin level directly (e.g. HAL_PIN_GATEDRV_FAULT). */
void HostSim_SetPinInput(Hal_PinId_t pin, uint8_t level);

/** Read last driven level of a logical GPIO output pin. */
uint8_t HostSim_GetPinOutput(Hal_PinId_t pin);

/** Fire the registered BEMF XOR rising/falling edge ISR (HW_XOR mode). */
void HostSim_TriggerBemfZcEdge(Hal_Gpio_Edge_t edge);

/**
 * @brief  Drive the 3 raw BEMF comparator outputs (SW_XOR_3PIN mode).
 *         HAL computes (comp_a ^ comp_b ^ comp_c) in software and fires the
 *         same ZC callback whenever the virtual XOR level toggles.
 */
void HostSim_SetBemfComparators(uint8_t comp_a, uint8_t comp_b, uint8_t comp_c);

/** Fire the registered ADC End-of-Conversion ISR callback with raw counts. */
void HostSim_TriggerAdcEoc(uint16_t raw_current, uint16_t raw_vbus);

/**
 * @brief  Fire one 16 kHz master PWM period ISR tick.
 *         When HAL_BEMF_SAMPLE_PWM_16KHZ is active and ZC monitoring is enabled,
 *         samples the digital BEMF pin(s) synchronously and invokes the ZC callback
 *         on any transition.
 */
void     HostSim_TriggerPwm16kHzIsr(void);
uint32_t HostSim_GetPwm16kHzIsrCount(void);

/** Fire the registered external fault interrupt callback (e.g. INTN). */
void HostSim_TriggerFaultIrq(Hal_PinId_t pin);

/** Inspect simulated PWM state per phase. */
uint16_t             HostSim_GetPwmDuty(Hal_PwmPhase_t phase);
uint8_t              HostSim_GetPwmEnabled(Hal_PwmPhase_t phase);
Hal_HalfBridgeMode_t HostSim_GetHalfBridgeMode(Hal_PwmPhase_t phase);
uint32_t             HostSim_GetPwmAllOffCount(void);

/**
 * @brief  Closed-loop SIL physics driver: advances the 6-MOSFET inverter +
 *         Maxon EC-i 40 plant for total_us in step_us increments while
 *         automatically driving the 48 MHz tick timer, countdown ISR, 16 kHz
 *         ADC EOC callbacks, BEMF comparator edges (HW_XOR or SW_XOR_3PIN),
 *         and INTN fault IRQ on shoot-through / VDS overvoltage.
 */
void HostSim_StepPlantClosedLoop(MotorPlant_t *p_plant,
                                 const Sense_Cal_t *p_cal,
                                 uint8_t stage_en,
                                 uint32_t total_us,
                                 uint32_t step_us);

/** Inspect commutation countdown timer state. */
/** Test knob: invert all three plant comparator outputs (wrong BSP polarity). */
void HostSim_SetPlantCompInverted(uint8_t inverted);

/** Test knob: driven phases read as driven (HS PWM = 1, LS = 0), only the
 *  floating phase reports its BEMF sign, as on the real shield. */
void HostSim_SetPlantCompTerminalModel(uint8_t enabled);

uint32_t HostSim_GetLastCountdownTicks(void);
uint8_t  HostSim_IsCountdownArmed(void);

/** Configure & inspect simulated TLE956x SPI responder. */
void     HostSim_SetSpiForceBadCrc(uint8_t bad_crc);
void     HostSim_SetSpiForceError(uint8_t err);
void     HostSim_SetSpiAsyncDefer(uint8_t defer);
void     HostSim_CompleteSpiAsync(void);
void     HostSim_SetSpiResponderSif(uint8_t sif);
void     HostSim_SetSpiRegValue(uint8_t addr, uint16_t val);
uint16_t HostSim_GetSpiRegValue(uint8_t addr);
void     HostSim_SetSpiDeviceId(uint16_t fam_prod);
uint32_t HostSim_GetSpiTxCount(void);
void     HostSim_GetLastSpiTx(uint8_t out_4bytes[4]);
void     HostSim_GetLastSpiWriteTx(uint8_t out_4bytes[4]);

/** Drain enqueued non-blocking UART TX ring buffer bytes for inspection. */
uint16_t HostSim_PopUartTx(uint8_t *p_out, uint16_t max_len);

/** Read MCU watchdog refresh count. */
uint32_t HostSim_GetWdogRefreshCount(void);

#endif /* PORTS_HOST_SIM_HAL_H */
