/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.c
 * @brief   Reference discrete MOSFET gate-driver adapter implementation.
 */

#include "Discrete_GateDrv.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include <stddef.h>

/**
 * @brief  Initialize the discrete gate-driver stage in a safe disabled state.
 * @param[in,out] p_raw_ctx  Opaque pointer to Discrete_GateDrv_t instance.
 * @return        HAL_OK on success, HAL_ERR_PARAM if p_raw_ctx is NULL.
 */
static Hal_Status_t Discrete_Op_Init(void *p_raw_ctx)
{
    Discrete_GateDrv_t *p_ctx = (Discrete_GateDrv_t *)p_raw_ctx;
    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    /* Drive enable GPIO low so the 3-phase bridge stays off during startup. */
    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_GATEDRV_EN, 0U);
    p_ctx->stage_enabled = 0U;
    return HAL_OK;
}

/**
 * @brief  Enable or disable the discrete power stage via the GATEDRV_EN pin.
 * @param[in,out] p_raw_ctx  Opaque pointer to Discrete_GateDrv_t instance.
 * @param[in]     enable     Non-zero to assert enable pin, 0 to de-assert.
 * @return        HAL_OK on success, HAL_ERR_PARAM if p_raw_ctx is NULL.
 */
static Hal_Status_t Discrete_Op_SetStageEnable(void *p_raw_ctx, uint8_t enable)
{
    Discrete_GateDrv_t *p_ctx = (Discrete_GateDrv_t *)p_raw_ctx;
    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_GATEDRV_EN, (enable != 0U) ? 1U : 0U);
    p_ctx->stage_enabled = (enable != 0U) ? 1U : 0U;
    return HAL_OK;
}

/**
 * @brief  No-op cyclic task hook (discrete bridge requires no SPI polling).
 * @param[in]  p_raw_ctx  Unused opaque pointer to Discrete_GateDrv_t instance.
 * @return     Always HAL_OK.
 */
static Hal_Status_t Discrete_Op_CyclicTask(void *p_raw_ctx)
{
    (void)p_raw_ctx;
    return HAL_OK; /* No SPI polling needed for discrete bridge */
}

/**
 * @brief  No-op watchdog service hook (no external SBC watchdog present).
 * @param[in]  p_raw_ctx  Unused opaque pointer to Discrete_GateDrv_t instance.
 * @return     Always HAL_OK.
 */
static Hal_Status_t Discrete_Op_ServiceWatchdog(void *p_raw_ctx)
{
    (void)p_raw_ctx;
    return HAL_OK; /* No external SBC watchdog on discrete bridge */
}

/**
 * @brief  Sample the discrete hardware fault pin and normalize polarity.
 * @param[in]  p_raw_ctx    Opaque pointer to Discrete_GateDrv_t instance.
 * @param[out] p_fault_raw  Receives 1U if a fault is active, 0U otherwise.
 * @return     HAL_OK on success, HAL_ERR_PARAM if either pointer is NULL.
 */
static Hal_Status_t Discrete_Op_ReadFaults(void *p_raw_ctx, uint32_t *p_fault_raw)
{
    const Discrete_GateDrv_t *p_ctx = (const Discrete_GateDrv_t *)p_raw_ctx;
    uint8_t pin_level;

    if ((p_ctx == NULL) || (p_fault_raw == NULL))
    {
        return HAL_ERR_PARAM;
    }

    /* Normalize active-low vs active-high fault pin into boolean 1=fault. */
    pin_level = BldcMtrDrv_Hal_Gpio_Read(HAL_PIN_GATEDRV_FAULT);
    if (p_ctx->cfg.fault_active_low != 0U)
    {
        *p_fault_raw = (pin_level == 0U) ? 1U : 0U;
    }
    else
    {
        *p_fault_raw = (pin_level != 0U) ? 1U : 0U;
    }
    return HAL_OK;
}

/**
 * @brief  Verify whether the discrete hardware fault pin has cleared.
 * @param[in]  p_raw_ctx  Opaque pointer to Discrete_GateDrv_t instance.
 * @return     HAL_OK if fault pin is inactive, HAL_ERR_HW if still asserted,
 *             or HAL_ERR_PARAM if p_raw_ctx is NULL.
 */
static Hal_Status_t Discrete_Op_ClearFaults(void *p_raw_ctx)
{
    uint32_t fault = 0U;
    Hal_Status_t st = Discrete_Op_ReadFaults(p_raw_ctx, &fault);
    if (st != HAL_OK)
    {
        return st;
    }
    return (fault == 0U) ? HAL_OK : HAL_ERR_HW;
}

/**
 * @brief  Populate Sense_Cal_t for the resistor-fixed external op-amp CSA.
 * @param[in]     p_raw_ctx  Opaque pointer to Discrete_GateDrv_t instance.
 * @param[in]     gain_vv    Requested gain in V/V (0 or matching fixed_gain_vv).
 * @param[in]     dir        Unidirectional or bidirectional bias selection.
 * @param[in,out] p_cal_out  Calibration struct whose current-sense fields are filled.
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid args/shunt,
 *                or HAL_ERR_UNSUPPORTED if gain_vv differs from fixed_gain_vv.
 */
static Hal_Status_t Discrete_Op_SetCsaConfig(void *p_raw_ctx,
                                             uint8_t gain_vv,
                                             GateDrv_CsaDir_t dir,
                                             Sense_Cal_t *p_cal_out)
{
    const Discrete_GateDrv_t *p_ctx = (const Discrete_GateDrv_t *)p_raw_ctx;

    if ((p_ctx == NULL) || (p_cal_out == NULL) || (p_ctx->cfg.shunt_mOhm <= 0))
    {
        return HAL_ERR_PARAM;
    }
    if ((gain_vv != 0U) && (gain_vv != p_ctx->cfg.fixed_gain_vv))
    {
        return HAL_ERR_UNSUPPORTED; /* Hardware op-amp gain is resistor-fixed */
    }

    /* Current formula: I_mA = (V_cso_mV - V_ref_mV - V_os_mV) * 1000 / (G * R_mOhm). */
    p_cal_out->current_vref_mV   = (dir == GATEDRV_CSA_BIDIRECTIONAL)
                                 ? p_ctx->cfg.csa_vref_bi_mV
                                 : p_ctx->cfg.csa_vref_uni_mV;
    p_cal_out->current_vos_mV    = p_ctx->cfg.vos_mV;
    p_cal_out->current_scale_num = 1000;
    p_cal_out->current_scale_den = (int32_t)p_ctx->cfg.fixed_gain_vv *
                                   p_ctx->cfg.shunt_mOhm;
    return HAL_OK;
}

/**
 * @brief  Accept MCU PWM input mode selection (no SPI configuration required).
 * @param[in]  p_raw_ctx  Unused opaque pointer to Discrete_GateDrv_t instance.
 * @param[in]  mode       Requested 3-PWM or 6-PWM mode (unused).
 * @return     Always HAL_OK.
 */
static Hal_Status_t Discrete_Op_SetPwmMode(void *p_raw_ctx, Hal_PwmMode_t mode)
{
    (void)p_raw_ctx;
    (void)mode;
    return HAL_OK; /* Discrete bridge accepts both 6-PWM and 3-PWM MCU setups */
}

static const GateDrv_Ops_t k_Discrete_Ops =
{
    Discrete_Op_Init,
    Discrete_Op_SetStageEnable,
    Discrete_Op_CyclicTask,
    Discrete_Op_ServiceWatchdog,
    Discrete_Op_ReadFaults,
    Discrete_Op_ClearFaults,
    Discrete_Op_SetPwmMode,
    Discrete_Op_SetCsaConfig
};

/**
 * @brief  Bind board configuration into a discrete gate-driver instance and
 *         return a generic GateDrv_If_t vtable handle.
 * @param[out] p_ctx  Pointer to caller-allocated Discrete_GateDrv_t instance.
 * @param[in]  p_cfg  Pointer to static board electrical & fault-pin configuration.
 * @return     Initialized GateDrv_If_t handle (NULL fields on invalid args).
 */
GateDrv_If_t Discrete_GateDrv_Create(Discrete_GateDrv_t *p_ctx,
                                     const Discrete_GateDrvCfg_t *p_cfg)
{
    GateDrv_If_t iface = { NULL, NULL };

    if ((p_ctx == NULL) || (p_cfg == NULL))
    {
        return iface;
    }

    p_ctx->cfg           = *p_cfg;
    p_ctx->stage_enabled = 0U;

    iface.p_ops = &k_Discrete_Ops;
    iface.p_ctx = p_ctx;
    return iface;
}
