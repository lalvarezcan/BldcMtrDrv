/**
 * @file    CplxDrv/BldcMtrDrv/Hal/gatedrv_if.h
 * @brief   Pluggable SBC / 3-Phase Gate-Driver abstraction interface.
 *          Decouples Core/Mtr and Core/Sense from any specific silicon
 *          (e.g., Infineon TLE9563, TI DRV832x, STSPIN32, or discrete bridge).
 */

#ifndef INTERFACES_GATEDRV_IF_H
#define INTERFACES_GATEDRV_IF_H

#include "BldcMtrDrv_Hal_types.h"

/** Current Sense Amplifier direction mode. */
typedef enum
{
    GATEDRV_CSA_UNIDIRECTIONAL = 0,
    GATEDRV_CSA_BIDIRECTIONAL  = 1
} GateDrv_CsaDir_t;

/** Operations table implemented by each SBC / Gate-Driver adapter. */
typedef struct
{
    /** Initialize hardware driver and bring gate driver to safe ready state. */
    Hal_Status_t (*init)(void *p_ctx);

    /** Enable (non-zero) or disable (0) the 3-phase bridge power stage. */
    Hal_Status_t (*set_stage_enable)(void *p_ctx, uint8_t enable);

    /** Execute periodic status polling / SPI state machine step. */
    Hal_Status_t (*cyclic_task)(void *p_ctx);

    /** Service the external SBC watchdog (no-op for discrete drivers). */
    Hal_Status_t (*service_watchdog)(void *p_ctx);

    /** Read raw chip-specific diagnostic fault register bitmask. */
    Hal_Status_t (*read_faults)(void *p_ctx, uint32_t *p_fault_raw);

    /** Clear latched hardware faults inside the SBC / gate driver. */
    Hal_Status_t (*clear_faults)(void *p_ctx);

    /** Switch gate-driver PWM input mode (6-PWM trapezoidal vs 3-PWM FOC). */
    Hal_Status_t (*set_pwm_mode)(void *p_ctx, Hal_PwmMode_t mode);

    /**
     * Update CSA gain & direction in hardware AND populate the matching
     * Sense_Cal_t calibration parameters atomically so SW and HW never drift.
     */
    Hal_Status_t (*set_csa_config)(void *p_ctx,
                                   uint8_t gain_vv,
                                   GateDrv_CsaDir_t dir,
                                   Sense_Cal_t *p_cal_out);
} GateDrv_Ops_t;

/** Bound gate-driver interface handle injected into Core/Mtr. */
typedef struct
{
    const GateDrv_Ops_t *p_ops;
    void                *p_ctx;
} GateDrv_If_t;

#endif /* INTERFACES_GATEDRV_IF_H */
