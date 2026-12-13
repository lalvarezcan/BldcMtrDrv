/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE9563_Adapter.c
 * @brief   GateDrv_If_t adapter implementation for Infineon TLE9563-3QX.
 */

#include "TLE9563_Adapter.h"
#include "TLE9563_FuncLayer.h"
#include <stddef.h>

#define TLE9563_CMD_POLL_MAX    (64U)

static Hal_Status_t TLE9563_WaitCommand(void)
{
    uint8_t err;

    /* Exact bldc-legacy waitForTleCommandToComplete() sequence */
    (void)TLE9563_deviceDriverCyclicTask();
    do
    {
        err = TLE9563_deviceDriverCyclicTask();
        if (err == TLE9563_DEVICEDRIVER_ERRORLOG_SPI_RECEIVE_ERR)
        {
            return HAL_ERR_HW;
        }
    } while (err == TLE9563_DEVICEDRIVER_ERRORLOG_BUSY);
    return HAL_OK;
}

static Hal_Status_t TLE9563_MapGain(uint8_t gain_vv, tCSA_gain *p_enum_out)
{
    if (p_enum_out == NULL)
    {
        return HAL_ERR_PARAM;
    }
    switch (gain_vv)
    {
        case 10U: *p_enum_out = CSA_gain_10vv; return HAL_OK;
        case 20U: *p_enum_out = CSA_gain_20vv; return HAL_OK;
        case 40U: *p_enum_out = CSA_gain_40vv; return HAL_OK;
        case 60U: *p_enum_out = CSA_gain_60vv; return HAL_OK;
        default:  return HAL_ERR_PARAM;
    }
}

/* --------------------------------------------------------------------------
 * GateDrv_Ops_t vtable callbacks
 * -------------------------------------------------------------------------- */

static Hal_Status_t TLE9563_Op_Init(void *p_raw_ctx)
{
    TLE9563_Adapter_t *p_ctx = (TLE9563_Adapter_t *)p_raw_ctx;
    tCSA_gain          csa_gain;
    Hal_Status_t       st;

    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    st = TLE9563_MapGain(p_ctx->cfg.init_gain_vv, &csa_gain);
    if (st != HAL_OK)
    {
        return st;
    }

    if (TLE9563_Init() == 0U)
    {
        return HAL_ERR_HW;
    }

    /* Exact bldc-legacy/main.c TLE9563 initialization sequence */
    (void)TLE9563_enCp();
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_enCsa();
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setCsaCap(CSA_cap_2nf);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setCsaDir((p_ctx->cfg.init_csa_dir == GATEDRV_CSA_BIDIRECTIONAL)
                            ? CSA_dir_bi : CSA_dir_uni);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setCsaGain(csa_gain);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setCsaOverCurThresh(CSA_overCurThresh_th4);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setBdrvNumberOfPwmInputs(
        (p_ctx->cfg.use_6pwm != 0U)
            ? BDRV_numberOfPwmInputs_6pwm
            : BDRV_numberOfPwmInputs_3pwm);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setBdrvHb1ActChargeCur(BDRV_chargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setBdrvHb1ActDischargeCur(BDRV_dischargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setBdrvHb1FwChargeAndDischargeCur(BDRV_chargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setBdrvHb2ActChargeCur(BDRV_chargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setBdrvHb2ActDischargeCur(BDRV_dischargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setBdrvHb2FwChargeAndDischargeCur(BDRV_chargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setBdrvHb3ActChargeCur(BDRV_chargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setBdrvHb3ActDischargeCur(BDRV_dischargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setBdrvHb3FwChargeAndDischargeCur(BDRV_chargeCur_150mA);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setVdsFiltTime(VDS_filtTime_6us);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setVdsHs1OverVoltThresh(VDS_hsOverVoltThresh_400mv);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setVdsHs2OverVoltThresh(VDS_hsOverVoltThresh_400mv);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setVdsHs3OverVoltThresh(VDS_hsOverVoltThresh_400mv);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setVdsLs1OverVoltThresh(VDS_lsOverVoltThresh_400mv);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setVdsLs2OverVoltThresh(VDS_lsOverVoltThresh_400mv);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setVdsLs3OverVoltThresh(VDS_lsOverVoltThresh_400mv);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_enBdrvHb1PwmMode();
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_enBdrvHb2PwmMode();
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_enBdrvHb3PwmMode();
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_setBdrvHb1Mode(BDRV_hb1Mode_hs1on);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setBdrvHb2Mode(BDRV_hb2Mode_hs2on);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_setBdrvHb3Mode(BDRV_hb3Mode_hs3on);
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    (void)TLE9563_clrDsovSts();
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
    (void)TLE9563_clrSupSts();
    if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

    p_ctx->active_gain_vv = p_ctx->cfg.init_gain_vv;
    p_ctx->active_csa_dir = p_ctx->cfg.init_csa_dir;
    p_ctx->stage_enabled  = 1U;
    p_ctx->initialized    = 1U;
    return HAL_OK;
}

static Hal_Status_t TLE9563_Op_SetStageEnable(void *p_raw_ctx, uint8_t enable)
{
    TLE9563_Adapter_t *p_ctx = (TLE9563_Adapter_t *)p_raw_ctx;
    Hal_Status_t       st;

    if ((p_ctx == NULL) || (p_ctx->initialized == 0U))
    {
        return HAL_ERR_PARAM;
    }

    if (enable != 0U)
    {
        /* Enable PWM control FIRST (while MCU PWM pins are all LOW) so setting
         * hsXon never turns any high-side MOSFET statically ON between SPI frames. */
        (void)TLE9563_enBdrvHb1PwmMode();
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_enBdrvHb2PwmMode();
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_enBdrvHb3PwmMode();
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

        (void)TLE9563_setBdrvHb1Mode(BDRV_hb1Mode_hs1on);
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_setBdrvHb2Mode(BDRV_hb2Mode_hs2on);
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_setBdrvHb3Mode(BDRV_hb3Mode_hs3on);
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

        (void)TLE9563_clrDsovSts();
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_clrSupSts();
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        p_ctx->stage_enabled = 1U;
    }
    else
    {
        /* Switch HB1..3 to passiveoff FIRST (while PWM mode is still active and
         * MCU PWM pins are all LOW) so disabling PWM mode never turns HS1..3 ON. */
        (void)TLE9563_setBdrvHb1Mode(BDRV_hb1Mode_passiveoff);
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_setBdrvHb2Mode(BDRV_hb2Mode_passiveoff);
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_setBdrvHb3Mode(BDRV_hb3Mode_passiveoff);
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }

        (void)TLE9563_disBdrvHb1PwmMode();
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_disBdrvHb2PwmMode();
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        (void)TLE9563_disBdrvHb3PwmMode();
        if ((st = TLE9563_WaitCommand()) != HAL_OK) { return st; }
        p_ctx->stage_enabled = 0U;
    }

    return HAL_OK;
}

static Hal_Status_t TLE9563_Op_CyclicTask(void *p_raw_ctx)
{
    uint8_t err;
    (void)p_raw_ctx;

    err = TLE9563_deviceDriverCyclicTask();
    if (err == TLE9563_DEVICEDRIVER_ERRORLOG_SPI_RECEIVE_ERR)
    {
        return HAL_ERR_HW;
    }
    if (err == TLE9563_DEVICEDRIVER_ERRORLOG_BUSY)
    {
        return HAL_ERR_BUSY;
    }
    return HAL_OK;
}

/**
 * @brief  Evaluate SUP_STAT maturation / dematuration debouncer (10 ms period).
 *
 * Because TLE9563 SUP_STAT bits are latched in silicon:
 *  - Maturation: increments sup_mature_cnt while SUP_STAT != 0; once it
 *    reaches TLE9563_SUP_FAULT_MATURE_TH, latches sup_fault_matured = 1 and
 *    issues a probe clear so persistent vs. transient faults can be separated.
 *  - Dematuration: while sup_fault_matured == 1, increments sup_demature_cnt
 *    whenever SUP_STAT == 0 (condition physically gone). Once it reaches
 *    TLE9563_SUP_FAULT_DEMATURE_TH, clears sup_fault_matured = 0 and clears
 *    SUP_STAT so SIF.SUPPLY_STAT returns to 0. If SUP_STAT re-latches,
 *    resets sup_demature_cnt and re-probes every TLE9563_SUP_FAULT_PROBE_PERIOD.
 */
static void TLE9563_DebounceSupStat(TLE9563_Adapter_t *p_ctx)
{
    uint16_t sup_stat = TLE9563->SUP_STAT.reg;

    if (p_ctx->sup_fault_matured == 0U)
    {
        if (sup_stat != 0U)
        {
            p_ctx->sup_demature_cnt = 0U;
            if (p_ctx->sup_mature_cnt < TLE9563_SUP_FAULT_MATURE_TH)
            {
                p_ctx->sup_mature_cnt++;
            }
            if (p_ctx->sup_mature_cnt >= TLE9563_SUP_FAULT_MATURE_TH)
            {
                p_ctx->sup_fault_matured = 1U;
                p_ctx->sup_probe_cnt     = 0U;
                /* Probe-clear latched SUP_STAT to test whether fault persists. */
                (void)TLE9563_clrSupSts();
                (void)TLE9563_WaitCommand();
            }
        }
        else if (p_ctx->sup_mature_cnt > 0U)
        {
            p_ctx->sup_mature_cnt--;
        }
    }
    else
    {
        if (sup_stat == 0U)
        {
            p_ctx->sup_probe_cnt = 0U;
            if (p_ctx->sup_demature_cnt < TLE9563_SUP_FAULT_DEMATURE_TH)
            {
                p_ctx->sup_demature_cnt++;
            }
            if (p_ctx->sup_demature_cnt >= TLE9563_SUP_FAULT_DEMATURE_TH)
            {
                /* Dematuration complete: clear fault state and SUP_STAT register. */
                p_ctx->sup_fault_matured = 0U;
                p_ctx->sup_mature_cnt    = 0U;
                p_ctx->sup_demature_cnt  = 0U;
                (void)TLE9563_clrSupSts();
                (void)TLE9563_WaitCommand();
            }
        }
        else
        {
            /* Fault re-latched in silicon: reset dematuration and re-probe periodically. */
            p_ctx->sup_demature_cnt = 0U;
            p_ctx->sup_probe_cnt++;
            if (p_ctx->sup_probe_cnt >= TLE9563_SUP_FAULT_PROBE_PERIOD)
            {
                p_ctx->sup_probe_cnt = 0U;
                (void)TLE9563_clrSupSts();
                (void)TLE9563_WaitCommand();
            }
        }
    }
}

static Hal_Status_t TLE9563_Op_ServiceWatchdog(void *p_raw_ctx)
{
    TLE9563_Adapter_t *p_ctx = (TLE9563_Adapter_t *)p_raw_ctx;
    Hal_Status_t       st;

    (void)TLE9563_serveWatchdog();
    st = TLE9563_WaitCommand();
    if ((st == HAL_OK) && (p_ctx != NULL) && (p_ctx->initialized != 0U))
    {
        TLE9563_DebounceSupStat(p_ctx);
    }
    return st;
}

static Hal_Status_t TLE9563_Op_ReadFaults(void *p_raw_ctx, uint32_t *p_fault_raw)
{
    (void)p_raw_ctx;
    if (p_fault_raw == NULL)
    {
        return HAL_ERR_PARAM;
    }

    *p_fault_raw = ((uint32_t)TLE9563->SIF.byte << 24U) |
                   ((uint32_t)(TLE9563->DSOV.reg & 0xFFFFU) << 8U) |
                    (uint32_t)(TLE9563->THERM_STAT.reg & 0xFFU);
    return HAL_OK;
}

static Hal_Status_t TLE9563_Op_ClearFaults(void *p_raw_ctx)
{
    Hal_Status_t st;
    (void)p_raw_ctx;

    (void)TLE9563_clrDsovSts();
    st = TLE9563_WaitCommand();
    if (st != HAL_OK)
    {
        return st;
    }
    (void)TLE9563_clrSupSts();
    return TLE9563_WaitCommand();
}

static Hal_Status_t TLE9563_Op_SetCsaConfig(void *p_raw_ctx,
                                            uint8_t gain_vv,
                                            GateDrv_CsaDir_t dir,
                                            Sense_Cal_t *p_cal_out)
{
    TLE9563_Adapter_t *p_ctx = (TLE9563_Adapter_t *)p_raw_ctx;
    tCSA_gain          csa_gain;
    Hal_Status_t       st;

    if ((p_ctx == NULL) || (p_cal_out == NULL))
    {
        return HAL_ERR_PARAM;
    }

    st = TLE9563_MapGain(gain_vv, &csa_gain);
    if (st != HAL_OK)
    {
        return st;
    }

    (void)TLE9563_setCsaDir((dir == GATEDRV_CSA_BIDIRECTIONAL)
                            ? CSA_dir_bi : CSA_dir_uni);
    if ((st = TLE9563_WaitCommand()) != HAL_OK)
    {
        return st;
    }

    (void)TLE9563_setCsaGain(csa_gain);
    if ((st = TLE9563_WaitCommand()) != HAL_OK)
    {
        return st;
    }

    p_ctx->active_gain_vv = gain_vv;
    p_ctx->active_csa_dir = dir;

    return TLE9563_Adapter_ComputeCal(&p_ctx->cfg, gain_vv, dir, p_cal_out);
}

static Hal_Status_t TLE9563_Op_SetPwmMode(void *p_raw_ctx, Hal_PwmMode_t mode)
{
    TLE9563_Adapter_t *p_ctx = (TLE9563_Adapter_t *)p_raw_ctx;
    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    p_ctx->cfg.use_6pwm = (mode == HAL_PWM_MODE_6PWM) ? 1U : 0U;
    (void)TLE9563_setBdrvNumberOfPwmInputs(
        (mode == HAL_PWM_MODE_6PWM)
            ? BDRV_numberOfPwmInputs_6pwm
            : BDRV_numberOfPwmInputs_3pwm);
    return TLE9563_WaitCommand();
}

static const GateDrv_Ops_t k_TLE9563_Ops =
{
    TLE9563_Op_Init,
    TLE9563_Op_SetStageEnable,
    TLE9563_Op_CyclicTask,
    TLE9563_Op_ServiceWatchdog,
    TLE9563_Op_ReadFaults,
    TLE9563_Op_ClearFaults,
    TLE9563_Op_SetPwmMode,
    TLE9563_Op_SetCsaConfig
};

/* --------------------------------------------------------------------------
 * Public factory & calibration helper
 * -------------------------------------------------------------------------- */

GateDrv_If_t TLE9563_Adapter_Create(TLE9563_Adapter_t *p_ctx,
                                    const TLE9563_AdapterCfg_t *p_cfg)
{
    GateDrv_If_t iface = { NULL, NULL };

    if ((p_ctx == NULL) || (p_cfg == NULL))
    {
        return iface;
    }

    p_ctx->cfg            = *p_cfg;
    p_ctx->initialized       = 0U;
    p_ctx->stage_enabled     = 0U;
    p_ctx->active_gain_vv    = p_cfg->init_gain_vv;
    p_ctx->active_csa_dir    = p_cfg->init_csa_dir;
    p_ctx->sup_fault_matured = 0U;
    p_ctx->sup_mature_cnt    = 0U;
    p_ctx->sup_demature_cnt  = 0U;
    p_ctx->sup_probe_cnt     = 0U;

    iface.p_ops = &k_TLE9563_Ops;
    iface.p_ctx = p_ctx;
    return iface;
}

Hal_Status_t TLE9563_Adapter_ComputeCal(const TLE9563_AdapterCfg_t *p_cfg,
                                        uint8_t gain_vv,
                                        GateDrv_CsaDir_t dir,
                                        Sense_Cal_t *p_cal_inout)
{
    if ((p_cfg == NULL) || (p_cal_inout == NULL) ||
        (gain_vv == 0U) || (p_cfg->shunt_mOhm <= 0))
    {
        return HAL_ERR_PARAM;
    }

    /* TLE9563 CSA bias model: VCC1/5 (unidirectional) or VCC1/2 (bidirectional). */
    p_cal_inout->current_vref_mV   = (dir == GATEDRV_CSA_BIDIRECTIONAL)
                                   ? (p_cfg->vcc1_mV / 2)
                                   : (p_cfg->vcc1_mV / 5);
    p_cal_inout->current_vos_mV    = p_cfg->vos_mV;
    p_cal_inout->current_scale_num = 1000;
    p_cal_inout->current_scale_den = (int32_t)gain_vv * p_cfg->shunt_mOhm;
    return HAL_OK;
}
