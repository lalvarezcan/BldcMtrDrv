/**
 * @file    Bsw/host_sim/HostSim_BldcMtrDrv_Hal.h
 * @brief   Host PC simulation port test-harness control & inspection API
 *          for sensorless BEMF XOR, CPU-tick countdown timer, IPD, and SPI/UART.
 */

#ifndef PORTS_HOST_SIM_HAL_H
#define PORTS_HOST_SIM_HAL_H

#include "BldcMtrDrv_Hal_types.h"
#include "Motor_Cfg.h"
#include "MotorPlant_Sim.h"

/** Simulated high-resolution CPU tick clock (48 MHz -> 48 ticks/us). */
#define HOSTSIM_TICK_FREQ_HZ        (48000000U)
#define HOSTSIM_TICKS_PER_US        (48U)
/** Default master PWM period in CPU ticks (48 MHz / f_PWM: 3000@16kHz, 2400@20kHz, 2000@24kHz). */
#define HOSTSIM_PWM_PERIOD_TICKS    (HOSTSIM_TICK_FREQ_HZ / MOTOR_CFG_PWM_FREQ_HZ)

/**
 * @brief   Reset all simulated peripheral state, timers, SPI register bank,
 *          UART TX ring buffer, and diagnostic counters to power-on defaults.
 */
void HostSim_Reset(void);

/**
 * @brief   Advance simulated virtual time by a whole number of microseconds,
 *          updating the 48 MHz CPU tick counter and firing any due commutation
 *          countdown or 1 ms OS tick callbacks.
 * @param[in] delta_us  Elapsed time increment in microseconds.
 */
void HostSim_AdvanceTimeUs(uint32_t delta_us);

/**
 * @brief   Advance the simulated 48 MHz CPU tick counter by an exact tick count
 *          and dispatch any expired commutation countdown or 1 ms OS tick ISRs.
 * @param[in] delta_ticks  Elapsed CPU ticks at HOSTSIM_TICK_FREQ_HZ (48 MHz).
 */
void HostSim_AdvanceTicks(uint32_t delta_ticks);

/**
 * @brief   Set the simulated input logic level of a logical GPIO pin
 *          (e.g., HAL_PIN_GATEDRV_FAULT).
 * @param[in] pin    Logical GPIO pin identifier.
 * @param[in] level  Non-zero drives logic high (1); 0 drives logic low (0).
 */
void HostSim_SetPinInput(Hal_PinId_t pin, uint8_t level);

/**
 * @brief   Read back the last output logic level written by firmware to a GPIO pin.
 * @param[in] pin  Logical GPIO pin identifier.
 * @return  Last driven logic level (0 or 1), or 0 if pin is out of range.
 */
uint8_t HostSim_GetPinOutput(Hal_PinId_t pin);

/**
 * @brief   Inject a rising or falling BEMF XOR edge event (HW_XOR mode) and
 *          invoke the registered ZC ISR callback when external-IRQ mode is active.
 * @param[in] edge  Simulated edge polarity (HAL_GPIO_EDGE_RISING or HAL_GPIO_EDGE_FALLING).
 */
void HostSim_TriggerBemfZcEdge(Hal_Gpio_Edge_t edge);

/**
 * @brief   Drive the 3 raw BEMF comparator outputs (SW_XOR_3PIN mode).
 *          In external-IRQ mode, the HAL computes (comp_a ^ comp_b ^ comp_c) in
 *          software and fires the ZC callback whenever the virtual XOR toggles.
 * @param[in] comp_a  Phase A comparator output level (0 or non-zero).
 * @param[in] comp_b  Phase B comparator output level (0 or non-zero).
 * @param[in] comp_c  Phase C comparator output level (0 or non-zero).
 */
void HostSim_SetBemfComparators(uint8_t comp_a, uint8_t comp_b, uint8_t comp_c);

/**
 * @brief   Fire the registered ADC End-of-Conversion (EOC) ISR callback with
 *          simulated raw 12-bit current and DC bus voltage counts.
 * @param[in] raw_current  Simulated 12-bit raw shunt-current ADC count.
 * @param[in] raw_vbus     Simulated 12-bit raw DC-bus voltage ADC count.
 */
void HostSim_TriggerAdcEoc(uint16_t raw_current, uint16_t raw_vbus);

/**
 * @brief   Fire one 16 kHz master PWM period ISR tick.
 *          When HAL_BEMF_SAMPLE_PWM_16KHZ is active and ZC monitoring is enabled,
 *          samples the digital BEMF pin(s) synchronously and invokes the ZC callback
 *          on any state transition.
 */
void     HostSim_TriggerPwm16kHzIsr(void);

/**
 * @brief   Query the cumulative number of 16 kHz PWM ISR ticks fired since reset.
 * @return  Total 16 kHz PWM ISR invocation count.
 */
uint32_t HostSim_GetPwm16kHzIsrCount(void);

/**
 * @brief   Fire the registered external fault interrupt callback (e.g., INTN)
 *          if fault IRQ delivery is enabled for the given pin.
 * @param[in] pin  Logical GPIO pin identifier associated with the fault input.
 */
void HostSim_TriggerFaultIrq(Hal_PinId_t pin);

/**
 * @brief   Inspect the currently commanded PWM duty cycle for a given phase.
 * @param[in] phase  Inverter phase selector (A, B, or C).
 * @return  Normalized duty cycle in permille (0..1000), or 0 if phase is invalid.
 */
uint16_t             HostSim_GetPwmDuty(Hal_PwmPhase_t phase);

/**
 * @brief   Inspect whether PWM output is currently enabled for a given phase.
 * @param[in] phase  Inverter phase selector (A, B, or C).
 * @return  1 if enabled, 0 if disabled/floating or phase is invalid.
 */
uint8_t              HostSim_GetPwmEnabled(Hal_PwmPhase_t phase);

/**
 * @brief   Inspect the active half-bridge drive mode for a given phase.
 * @param[in] phase  Inverter phase selector (A, B, or C).
 * @return  Current Hal_HalfBridgeMode_t (FLOAT, PWM, LOW, or HIGH).
 */
Hal_HalfBridgeMode_t HostSim_GetHalfBridgeMode(Hal_PwmPhase_t phase);

/**
 * @brief   Query how many times BldcMtrDrv_Hal_Pwm_AllOff() has been invoked since reset.
 * @return  Cumulative PWM all-off call count.
 */
uint32_t             HostSim_GetPwmAllOffCount(void);

/**
 * @brief   Closed-loop SIL physics driver: advances the 6-MOSFET inverter and
 *          Maxon EC-i 40 plant for total_us in step_us increments while
 *          automatically driving the 48 MHz tick timer, countdown ISR, 16 kHz
 *          PWM ISR and ADC EOC callbacks, BEMF comparator edges (HW_XOR or
 *          SW_XOR_3PIN), and INTN fault IRQ on shoot-through or VDS overvoltage.
 * @param[in,out] p_plant   Physical motor/inverter plant instance to advance.
 * @param[in]     p_cal     ADC calibration structure used to synthesize raw ADC counts.
 * @param[in]     stage_en  Non-zero if the power stage is enabled; 0 forces all legs float.
 * @param[in]     total_us  Total simulation window duration in microseconds.
 * @param[in]     step_us   ODE integration sub-step duration in microseconds (must be > 0).
 */
void HostSim_StepPlantClosedLoop(MotorPlant_t *p_plant,
                                 const Sense_Cal_t *p_cal,
                                 uint8_t stage_en,
                                 uint32_t total_us,
                                 uint32_t step_us);

/**
 * @brief   Test knob: invert all three plant BEMF comparator outputs to simulate
 *          inverted hardware comparator polarity or BSP pin wiring.
 * @param[in] inverted  Non-zero to invert all 3 comparator bits; 0 for normal polarity.
 */
void HostSim_SetPlantCompInverted(uint8_t inverted);

/**
 * @brief   Test knob: enable terminal-voltage comparator modeling where actively
 *          driven phases read their applied level (HS PWM/HIGH = 1, LS = 0) and
 *          only the floating phase reports its BEMF sign, matching the real shield.
 * @param[in] enabled  Non-zero to enable terminal-voltage model; 0 for pure BEMF model.
 */
void HostSim_SetPlantCompTerminalModel(uint8_t enabled);

/**
 * @brief   Read the tick count loaded into the most recent commutation countdown.
 * @return  Last countdown duration in 48 MHz CPU ticks.
 */
uint32_t HostSim_GetLastCountdownTicks(void);

/**
 * @brief   Query whether the one-shot commutation countdown timer is currently armed.
 * @return  1 if armed and pending expiry, 0 otherwise.
 */
uint8_t  HostSim_IsCountdownArmed(void);

/**
 * @brief   Configure fault injection to corrupt the CRC8 byte of simulated TLE956x
 *          SPI responses.
 * @param[in] bad_crc  Non-zero to XOR-corrupt every SPI response CRC8 byte; 0 for valid CRC8.
 */
void     HostSim_SetSpiForceBadCrc(uint8_t bad_crc);

/**
 * @brief   Configure fault injection to make simulated SPI transfers return HAL_ERR_HW.
 * @param[in] err  Non-zero to force HAL_ERR_HW on all SPI calls; 0 for normal operation.
 */
void     HostSim_SetSpiForceError(uint8_t err);

/**
 * @brief   Control whether BldcMtrDrv_Hal_Spi_TransferAsync() completes immediately
 *          or defers completion until HostSim_CompleteSpiAsync() is called.
 * @param[in] defer  Non-zero to defer async SPI completion; 0 for immediate completion.
 */
void     HostSim_SetSpiAsyncDefer(uint8_t defer);

/**
 * @brief   Complete a pending deferred asynchronous SPI transfer, populate RX,
 *          clear the busy flag, and invoke the registered completion callback.
 */
void     HostSim_CompleteSpiAsync(void);

/**
 * @brief   Set the Status Information Field (SIF, byte 0) returned by the
 *          simulated TLE956x SPI slave on every 32-bit response frame.
 * @param[in] sif  8-bit SIF status byte to inject into SPI responses.
 */
void     HostSim_SetSpiResponderSif(uint8_t sif);

/**
 * @brief   Directly preload a 16-bit register value in the simulated TLE956x
 *          128-entry SPI register file for fault or status injection.
 * @param[in] addr  7-bit TLE956x register address (0x00..0x7F).
 * @param[in] val   16-bit register value to store.
 */
void     HostSim_SetSpiRegValue(uint8_t addr, uint16_t val);

/**
 * @brief   Read a 16-bit register value from the simulated TLE956x SPI register file.
 * @param[in] addr  7-bit TLE956x register address (0x00..0x7F).
 * @return  Stored 16-bit register value, or 0 if addr >= 128.
 */
uint16_t HostSim_GetSpiRegValue(uint8_t addr);

/**
 * @brief   Configure the simulated TLE956x FAM_PROD_STAT register (0x70) to
 *          emulate a specific SBC variant (e.g., TLE9563-3QX or TLE9564-QX).
 * @param[in] fam_prod  16-bit FAM_PROD_STAT value (e.g., 0x0402 for TLE9563 5V).
 */
void     HostSim_SetSpiDeviceId(uint16_t fam_prod);

/**
 * @brief   Query the total number of SPI frames processed by the simulator since reset.
 * @return  Cumulative SPI transaction count.
 */
uint32_t HostSim_GetSpiTxCount(void);

/**
 * @brief   Copy the raw 4-byte MOSI payload of the most recent SPI transfer.
 * @param[out] out_4bytes  4-byte destination buffer. Ignored if NULL.
 */
void     HostSim_GetLastSpiTx(uint8_t out_4bytes[4]);

/**
 * @brief   Copy the raw 4-byte MOSI payload of the most recent SPI write transfer.
 * @param[out] out_4bytes  4-byte destination buffer. Ignored if NULL.
 */
void     HostSim_GetLastSpiWriteTx(uint8_t out_4bytes[4]);

/**
 * @brief   Drain enqueued bytes from the simulated non-blocking UART TX ring buffer.
 * @param[out] p_out    Optional destination buffer for popped bytes; may be NULL to discard.
 * @param[in]  max_len  Maximum number of bytes to pop.
 * @return  Actual number of bytes drained from the ring buffer.
 */
uint16_t HostSim_PopUartTx(uint8_t *p_out, uint16_t max_len);

/**
 * @brief   Query the cumulative number of MCU watchdog refresh calls since reset.
 * @return  Total BldcMtrDrv_Hal_Wdog_Refresh() invocation count.
 */
uint32_t HostSim_GetWdogRefreshCount(void);

#endif /* PORTS_HOST_SIM_HAL_H */
