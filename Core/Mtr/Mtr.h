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

#include "../../Interfaces/hal_types.h"
#include "../../Interfaces/gatedrv_if.h"
#include "../Sense/Sense.h"
#include "../Ctn/Ctn.h"
#include "../Ipd/Ipd.h"
#include "../Strt/Strt.h"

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
    volatile uint16_t isr_fault_pending;
} Mtr_t;

/** Initialize motor controller, sub-modules, callbacks, and pluggable gate driver. */
Hal_Status_t Mtr_Init(Mtr_t *p_ctx,
                      const GateDrv_If_t *p_gatedrv,
                      const Sense_Cal_t *p_initial_cal);

/** Execute one state-machine iteration (call from main loop or 1 ms task). */
void Mtr_Step(Mtr_t *p_ctx);

/** Set commanded duty cycle (0..1000, 0.1% resolution) and direction. */
void Mtr_SetCommand(Mtr_t *p_ctx, uint16_t duty_permille, Ctn_Direction_t dir);

/** Configure alignment strategy (ALIGN_CFG_MODE_FIXED or ALIGN_CFG_MODE_RANDOM). */
void Mtr_SetAlignConfig(Mtr_t *p_ctx, uint8_t align_mode, uint8_t fixed_sector);

/** Configure comparator phase-shift / phase advance (0..300 = 0.0..30.0 deg). */
void Mtr_SetPhaseAdvanceDegX10(Mtr_t *p_ctx, uint16_t deg_x10);

/**
 * @brief  Switch PWM modulation mode (HAL_PWM_MODE_6PWM trapezoidal default
 *         or HAL_PWM_MODE_3PWM for future FOC) in both MCU HAL and GateDrv.
 *         Allowed only while in MTR_STATE_STANDSTILL.
 */
Hal_Status_t Mtr_SetPwmMode(Mtr_t *p_ctx, Hal_PwmMode_t mode);

/** Read current state, faults, commanded duty, and atomic measurements. */
Mtr_State_t Mtr_GetState(const Mtr_t *p_ctx);
uint16_t    Mtr_GetFaultFlags(const Mtr_t *p_ctx);
uint16_t    Mtr_GetCommandDuty(const Mtr_t *p_ctx);
void        Mtr_GetMeasurements(const Mtr_t *p_ctx, Ctn_Measurements_t *p_out);

/** Open-loop startup diagnostics of the last start (comparator polarity check). */
void        Mtr_GetStartupDiag(const Mtr_t *p_ctx, Ctn_StartupDiag_t *p_out);

/** Request immediate transition to FAULT state with given generic fault mask. */
void Mtr_RequestFault(Mtr_t *p_ctx, uint16_t fault_flags);

/** ISR-safe notification for external gate-driver hardware fault (INTN). */
void Mtr_NotifyExternalFault(Mtr_t *p_ctx);

/** Explicit recovery from MTR_STATE_FAULT -> MTR_STATE_STANDSTILL (requires duty < 20). */
Hal_Status_t Mtr_ClearFault(Mtr_t *p_ctx);

/** Atomically update gate-driver CSA gain/direction and Sense calibration. */
Hal_Status_t Mtr_SetCsaConfig(Mtr_t *p_ctx, uint8_t gain_vv, GateDrv_CsaDir_t dir);

/** Delegate periodic gate-driver cyclic task & watchdog service. */
Hal_Status_t Mtr_ServiceGateDriver(Mtr_t *p_ctx);
Hal_Status_t Mtr_ServiceWatchdog(Mtr_t *p_ctx);

#endif /* CORE_MTR_H */
