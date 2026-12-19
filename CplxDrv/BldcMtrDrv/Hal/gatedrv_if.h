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
    /**
     * @brief         Initialize hardware driver and bring gate driver to a safe ready state.
     * @param[in,out] p_ctx  Opaque pointer to the concrete gate-driver instance context.
     * @return        HAL_OK on success, or HAL_ERR_* on initialization failure.
     */
    Hal_Status_t (*init)(void *p_ctx);

    /**
     * @brief         Enable (non-zero) or disable (0) the 3-phase bridge power stage.
     * @param[in,out] p_ctx   Opaque pointer to the concrete gate-driver instance context.
     * @param[in]     enable  Non-zero to enable bridge outputs, 0 to disable.
     * @return        HAL_OK on success, or HAL_ERR_* on communication/hardware error.
     */
    Hal_Status_t (*set_stage_enable)(void *p_ctx, uint8_t enable);

    /**
     * @brief         Execute periodic status polling / non-blocking SPI state machine step.
     * @param[in,out] p_ctx  Opaque pointer to the concrete gate-driver instance context.
     * @return        HAL_OK on success, or HAL_ERR_* on communication/fault error.
     */
    Hal_Status_t (*cyclic_task)(void *p_ctx);

    /**
     * @brief         Service the external SBC watchdog (no-op for discrete drivers).
     * @param[in,out] p_ctx  Opaque pointer to the concrete gate-driver instance context.
     * @return        HAL_OK on success, or HAL_ERR_* on SPI/watchdog error.
     */
    Hal_Status_t (*service_watchdog)(void *p_ctx);

    /**
     * @brief         Read raw chip-specific diagnostic fault register bitmask.
     * @param[in,out] p_ctx        Opaque pointer to the concrete gate-driver instance context.
     * @param[out]    p_fault_raw  Destination pointer receiving raw silicon fault flags.
     * @return        HAL_OK on success, or HAL_ERR_* on read failure.
     */
    Hal_Status_t (*read_faults)(void *p_ctx, uint32_t *p_fault_raw);

    /**
     * @brief         Clear latched hardware faults inside the SBC / gate driver.
     * @param[in,out] p_ctx  Opaque pointer to the concrete gate-driver instance context.
     * @return        HAL_OK on success, or HAL_ERR_* if faults remain latched.
     */
    Hal_Status_t (*clear_faults)(void *p_ctx);

    /**
     * @brief         Switch gate-driver PWM input mode (6-PWM trapezoidal vs 3-PWM FOC).
     * @param[in,out] p_ctx  Opaque pointer to the concrete gate-driver instance context.
     * @param[in]     mode   Target Hal_PwmMode_t modulation mode.
     * @return        HAL_OK on success, or HAL_ERR_UNSUPPORTED / HAL_ERR_* on error.
     */
    Hal_Status_t (*set_pwm_mode)(void *p_ctx, Hal_PwmMode_t mode);

    /**
     * @brief         Update CSA gain & direction in hardware AND populate the matching
     *                Sense_Cal_t calibration parameters atomically so SW and HW never drift.
     * @param[in,out] p_ctx      Opaque pointer to the concrete gate-driver instance context.
     * @param[in]     gain_vv    Target current-sense amplifier gain in V/V.
     * @param[in]     dir        Target CSA direction mode (unidirectional or bidirectional).
     * @param[in,out] p_cal_out  Calibration struct updated with the new gain/bias scaling.
     * @return        HAL_OK on success, or HAL_ERR_* on unsupported gain or SPI error.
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
