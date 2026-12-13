/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.c
 * @brief   Reference discrete MOSFET gate-driver adapter implementation.
 */

#include "Discrete_GateDrv.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include <stddef.h>

static Hal_Status_t Discrete_Op_Init(void *p_raw_ctx)
{
    Discrete_GateDrv_t *p_ctx = (Discrete_GateDrv_t *)p_raw_ctx;
    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    BldcMtrDrv_Hal_Gpio_Write(HAL_PIN_GATEDRV_EN, 0U);
    p_ctx->stage_enabled = 0U;
    return HAL_OK;
}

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

static Hal_Status_t Discrete_Op_CyclicTask(void *p_raw_ctx)
{
    (void)p_raw_ctx;
    return HAL_OK; /* No SPI polling needed for discrete bridge */
}

static Hal_Status_t Discrete_Op_ServiceWatchdog(void *p_raw_ctx)
{
    (void)p_raw_ctx;
    return HAL_OK; /* No external SBC watchdog on discrete bridge */
}

static Hal_Status_t Discrete_Op_ReadFaults(void *p_raw_ctx, uint32_t *p_fault_raw)
{
    const Discrete_GateDrv_t *p_ctx = (const Discrete_GateDrv_t *)p_raw_ctx;
    uint8_t pin_level;

    if ((p_ctx == NULL) || (p_fault_raw == NULL))
    {
        return HAL_ERR_PARAM;
    }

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

    p_cal_out->current_vref_mV   = (dir == GATEDRV_CSA_BIDIRECTIONAL)
                                 ? p_ctx->cfg.csa_vref_bi_mV
                                 : p_ctx->cfg.csa_vref_uni_mV;
    p_cal_out->current_vos_mV    = p_ctx->cfg.vos_mV;
    p_cal_out->current_scale_num = 1000;
    p_cal_out->current_scale_den = (int32_t)p_ctx->cfg.fixed_gain_vv *
                                   p_ctx->cfg.shunt_mOhm;
    return HAL_OK;
}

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
