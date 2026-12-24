/**
 * @file    Core/Mtr/Mtr.h
 * @brief   Sensorless BLDC Motor State Machine (Hardware- & SBC-Agnostic).
 *
 * State numbering:
 *   0 = MTR_STATE_STANDSTILL       (Stopped, outputs off)
 *   1 = MTR_STATE_INDUCTANCE_SENSE (IPD initial rotor sector detection)
 *   2 = MTR_STATE_ALIGN            (Forced alignment: fixed or random sector)
 *   3 = MTR_STATE_OPEN_LOOP        (Open-loop ramp monitoring BEMF XOR ZCs)
 *   4 = MTR_STATE_RUNNING          (Closed-loop BEMF ZC + Q15 phase-advance)
 *   5 = MTR_STATE_STALL            (No ZC detected; returns to 0 if duty < 20)
 *   6 = MTR_STATE_FAULT            (Latched HW/electrical fault)
 */

#ifndef CORE_MTR_H
#define CORE_MTR_H

#include "BldcMtrDrv_Hal_types.h"
#include "gatedrv_if.h"
#include "Sense.h"
#include "Ctn.h"
#include "Ipd.h"
#include "Strt.h"

/** Motor operating states (0..5 sensorless lifecycle + 6 latched HW fault). */
typedef enum
{
    MTR_STATE_STANDSTILL       = 0,
    MTR_STATE_INDUCTANCE_SENSE = 1,
    MTR_STATE_ALIGN            = 2,
    MTR_STATE_OPEN_LOOP        = 3,
    MTR_STATE_RUNNING          = 4,
    MTR_STATE_STALL            = 5,
    MTR_STATE_FAULT            = 6
} Mtr_State_t;

/** Complete motor controller instance handle (supports multi-motor ECUs). */
typedef struct
{
    Sense_t           sense;
    Ctn_t             ctn;
    Ipd_t             ipd;
    Align_t           align;
    Strt_t            strt;
    GateDrv_If_t      gatedrv;

    Mtr_State_t       state;
    uint16_t          cmd_duty;           /**< 0..1000 (0.1% resolution)      */
    Ctn_Direction_t   cmd_dir;
    Ctn_Direction_t   active_dir;
    uint8_t           align_mode;         /**< ALIGN_CFG_MODE_FIXED / RANDOM  */
    uint8_t           align_fixed_sector; /**< Known sector 0..5 (fixed mode) */
    uint16_t          fault_flags;
    uint32_t          open_loop_start_us;
    uint32_t          stall_last_check_us;
    uint16_t          stall_miss_counter;
    int32_t           low_rpm_ilim_mA;    /**< Low-RPM torque/current cap [mA] */
    volatile uint16_t isr_fault_pending;
} Mtr_t;

/**
 * @brief      Initialize the motor controller, sub-modules, HAL callbacks, and gate driver.
 * @param[out] p_ctx          Pointer to the motor controller instance handle.
 * @param[in]  p_gatedrv      Pointer to the pluggable gate-driver interface handle.
 * @param[in]  p_initial_cal  Pointer to the initial analog sensor calibration parameters.
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL pointer, or sub-module/driver error.
 */
Hal_Status_t Mtr_Init(Mtr_t *p_ctx,
                      const GateDrv_If_t *p_gatedrv,
                      const Sense_Cal_t *p_initial_cal);

/**
 * @brief         Execute one iteration of the sensorless BLDC state machine.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 */
void Mtr_Step(Mtr_t *p_ctx);

/**
 * @brief         Set the commanded PWM duty cycle and rotation direction.
 * @param[in,out] p_ctx          Pointer to the motor controller instance handle.
 * @param[in]     duty_permille  Commanded duty cycle in permille (0..1000, 0.1% resolution).
 * @param[in]     dir            Commanded rotation direction (CTN_DIR_FORWARD or REVERSE).
 */
void Mtr_SetCommand(Mtr_t *p_ctx, uint16_t duty_permille, Ctn_Direction_t dir);

/**
 * @brief         Configure the forced alignment strategy used in MTR_STATE_ALIGN.
 * @param[in,out] p_ctx         Pointer to the motor controller instance handle.
 * @param[in]     align_mode    ALIGN_CFG_MODE_FIXED or ALIGN_CFG_MODE_RANDOM.
 * @param[in]     fixed_sector  Target sector (0..5) when @p align_mode is fixed.
 */
void Mtr_SetAlignConfig(Mtr_t *p_ctx, uint8_t align_mode, uint8_t fixed_sector);

/**
 * @brief         Configure comparator phase-shift compensation / electrical phase advance.
 * @param[in,out] p_ctx    Pointer to the motor controller instance handle.
 * @param[in]     deg_x10  Electrical phase advance in 0.1 deg units (0..300).
 */
void Mtr_SetPhaseAdvanceDegX10(Mtr_t *p_ctx, uint16_t deg_x10);

/**
 * @brief         Switch PWM modulation mode (HAL_PWM_MODE_6PWM trapezoidal default
 *                or HAL_PWM_MODE_3PWM for future FOC) in both MCU HAL and GateDrv.
 *                Allowed only while in MTR_STATE_STANDSTILL.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @param[in]     mode   Target PWM modulation mode.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if not stopped,
 *                or HAL/driver error code.
 */
Hal_Status_t Mtr_SetPwmMode(Mtr_t *p_ctx, Hal_PwmMode_t mode);

/**
 * @brief         Switch the virtual XOR BEMF signal source between real comparators
 *                and Core/BemfObs software observer. Permitted only in MTR_STATE_STANDSTILL.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @param[in]     src    Target BEMF source (CTN_BEMF_SRC_COMPARATOR or CTN_BEMF_SRC_OBSERVER).
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL/invalid, or HAL_ERR_BUSY if not stopped.
 */
Hal_Status_t Mtr_SetBemfSource(Mtr_t *p_ctx, Ctn_BemfSource_t src);

/**
 * @brief     Return the active virtual XOR BEMF signal source.
 * @param[in] p_ctx  Pointer to the motor controller instance handle.
 * @return    Active Ctn_BemfSource_t value (CTN_BEMF_SRC_COMPARATOR if NULL).
 */
Ctn_BemfSource_t Mtr_GetBemfSource(const Mtr_t *p_ctx);

/**
 * @brief      Atomically copy the latest Core/BemfObs observer output snapshot.
 * @param[in]  p_ctx  Pointer to the motor controller instance handle.
 * @param[out] p_out  Pointer to the destination BemfObs_OutType structure.
 */
void Mtr_GetBemfObsOut(const Mtr_t *p_ctx, BemfObs_OutType *p_out);

/**
 * @brief         Configure the low-RPM (<= 1000 RPM) cycle-by-cycle current/torque
 *                limit in milliamps (linearly ramps up to MOTOR_CFG_RUN_CURRENT_LIMIT_MA
 *                at 2500 RPM). Set <= 0 or >= RUN_CURRENT_LIMIT_MA to disable scheduling.
 * @param[in,out] p_ctx     Pointer to the motor controller instance handle.
 * @param[in]     limit_mA  Low-RPM current limit in milliamps.
 */
void Mtr_SetLowRpmCurrentLimit(Mtr_t *p_ctx, int32_t limit_mA);

/**
 * @brief     Return the current motor controller FSM state.
 * @param[in] p_ctx  Pointer to the motor controller instance handle.
 * @return    Current Mtr_State_t value, or MTR_STATE_FAULT if @p p_ctx is NULL.
 */
Mtr_State_t Mtr_GetState(const Mtr_t *p_ctx);

/**
 * @brief     Return the latched fault bitmask (MTR_FAULT_* flags).
 * @param[in] p_ctx  Pointer to the motor controller instance handle.
 * @return    Bitmask of active/latched faults, or 0 if @p p_ctx is NULL.
 */
uint16_t    Mtr_GetFaultFlags(const Mtr_t *p_ctx);

/**
 * @brief     Atomically read the last commanded duty cycle.
 * @param[in] p_ctx  Pointer to the motor controller instance handle.
 * @return    Commanded duty cycle in permille (0..1000), or 0 if @p p_ctx is NULL.
 */
uint16_t    Mtr_GetCommandDuty(const Mtr_t *p_ctx);

/**
 * @brief      Atomically copy live motor measurements from the commutation engine.
 * @param[in]  p_ctx  Pointer to the motor controller instance handle.
 * @param[out] p_out  Pointer to the destination measurement snapshot structure.
 */
void        Mtr_GetMeasurements(const Mtr_t *p_ctx, Ctn_Measurements_t *p_out);

/**
 * @brief      Copy open-loop startup diagnostics and polarity verdict of the last start.
 * @param[in]  p_ctx  Pointer to the motor controller instance handle.
 * @param[out] p_out  Pointer to the destination startup diagnostic structure.
 */
void        Mtr_GetStartupDiag(const Mtr_t *p_ctx, Ctn_StartupDiag_t *p_out);

/**
 * @brief         Force an immediate transition to MTR_STATE_FAULT with the given fault mask.
 * @param[in,out] p_ctx        Pointer to the motor controller instance handle.
 * @param[in]     fault_flags  Bitmask of MTR_FAULT_* flags to latch.
 */
void Mtr_RequestFault(Mtr_t *p_ctx, uint16_t fault_flags);

/**
 * @brief         ISR-safe handler for an external gate-driver hardware fault (INTN).
 *                Immediately disables PWM outputs and flags the fault for Mtr_Step().
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 */
void Mtr_NotifyExternalFault(Mtr_t *p_ctx);

/**
 * @brief         Explicitly clear latched faults and transition from MTR_STATE_FAULT
 *                to MTR_STATE_STANDSTILL once duty < MOTOR_CFG_STALL_RESET_DUTY and
 *                DC bus voltage is within safe bounds.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @return        HAL_OK on recovery, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if duty is high,
 *                HAL_ERR_HW if VBUS is out of range, or gate-driver clear_faults error.
 */
Hal_Status_t Mtr_ClearFault(Mtr_t *p_ctx);

/**
 * @brief         Atomically update gate-driver CSA gain/direction and Sense calibration.
 * @param[in,out] p_ctx    Pointer to the motor controller instance handle.
 * @param[in]     gain_vv  Target current-sense amplifier gain in V/V.
 * @param[in]     dir      Target CSA direction mode (unidirectional or bidirectional).
 * @return        HAL_OK on success, HAL_ERR_UNSUPPORTED if driver lacks CSA config, or error.
 */
Hal_Status_t Mtr_SetCsaConfig(Mtr_t *p_ctx, uint8_t gain_vv, GateDrv_CsaDir_t dir);

/**
 * @brief         Delegate periodic gate-driver status polling / SPI cyclic task.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @return        HAL_OK on success or no-op, HAL_ERR_PARAM if NULL, or driver error.
 */
Hal_Status_t Mtr_ServiceGateDriver(Mtr_t *p_ctx);

/**
 * @brief         Delegate external gate-driver / SBC watchdog servicing.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @return        HAL_OK on success or no-op, HAL_ERR_PARAM if NULL, or driver error.
 */
Hal_Status_t Mtr_ServiceWatchdog(Mtr_t *p_ctx);

#endif /* CORE_MTR_H */
