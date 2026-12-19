/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Adapter.c
 * @brief   GateDrv_If_t adapter implementation for the clean-room TLE956x
 *          SBC driver (TLE9563-3QX CAN/SWK and TLE9564-QX LIN 2.2).
 *
 * All runtime operations (SetStageEnable, CyclicTask, ServiceWatchdog,
 * ClearFaults, SetPwmMode, SetCsaConfig) are strictly non-blocking and
 * enqueue batched register frames into the TLE956x command FIFO.
 */

#include "TLE956x_Adapter.h"
#include <stddef.h>

#define TLE956X_INIT_FLUSH_POLL_MAX     (200000U)

/**
 * @brief  Map a numeric CSA gain (10, 20, 40, or 60 V/V) to its TLE956x register code.
 * @param[in]  gain_vv  Requested CSA gain in V/V.
 * @param[out] p_out    Receives the corresponding TLE956x_CsaGain_t enum value.
 * @return     HAL_OK on valid gain, HAL_ERR_PARAM on NULL pointer or unsupported gain.
 */
static Hal_Status_t TLE956x_MapGain(uint8_t gain_vv, TLE956x_CsaGain_t *p_out)
{
    if (p_out == NULL)
    {
        return HAL_ERR_PARAM;
    }
    switch (gain_vv)
    {
        case 10U: *p_out = TLE956X_CSA_GAIN_10VV; return HAL_OK;
        case 20U: *p_out = TLE956X_CSA_GAIN_20VV; return HAL_OK;
        case 40U: *p_out = TLE956X_CSA_GAIN_40VV; return HAL_OK;
        case 60U: *p_out = TLE956X_CSA_GAIN_60VV; return HAL_OK;
        default:  return HAL_ERR_PARAM;
    }
}

/**
 * @brief  Trigger an immediate SPI state-machine step when the bus is idle so
 *         freshly queued commands start transmitting without waiting for the next tick.
 * @param[in,out] p_drv  Pointer to underlying TLE956x_Drv_t instance.
 */
static void TLE956x_KickIfIdle(TLE956x_Drv_t *p_drv)
{
    if (p_drv->spi_state != (uint8_t)TLE956X_SPI_IN_FLIGHT)
    {
        (void)TLE956x_CyclicTask(p_drv);
    }
}

/* --------------------------------------------------------------------------
 * GateDrv_Ops_t vtable callbacks
 * -------------------------------------------------------------------------- */

/**
 * @brief  Initialize the TLE956x SBC over SPI in 3 bounded synchronous phases:
 *         (1) POR/CRC recovery and FAM_PROD_STAT variant detection,
 *         (2) Normal Mode + GENCTRL/CSA/VDS/gate-current batch configuration,
 *         (3) Safe bridge enable, fault clear, and watchdog long-open-window close.
 * @param[in,out] p_raw_ctx  Opaque pointer to TLE956x_Adapter_t instance.
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid config, or HAL_ERR_HW/TIMEOUT.
 */
static Hal_Status_t TLE956x_Op_Init(void *p_raw_ctx)
{
    TLE956x_Adapter_t *p_ctx = (TLE956x_Adapter_t *)p_raw_ctx;
    TLE956x_CsaGain_t  csa_gain;
    TLE956x_CsaDir_t   csa_dir;
    TLE956x_CsaCap_t   csa_cap;
    TLE956x_CsaOcTh_t  csa_oc_th;
    TLE956x_VdsTh_t    vds_hs;
    TLE956x_VdsTh_t    vds_ls;
    TLE956x_VdsFilt_t  vds_filt;
    TLE956x_WdMode_t   wd_mode;
    TLE956x_WdPeriod_t wd_period;
    uint8_t            chg_step;
    uint8_t            dchg_step;
    uint8_t            fw_step;
    uint8_t            ph;
    Hal_Status_t       st;

    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    st = TLE956x_MapGain(p_ctx->cfg.init_gain_vv, &csa_gain);
    if (st != HAL_OK)
    {
        return st;
    }

    st = TLE956x_InitContext(&p_ctx->drv, HAL_SPI_DEV_GATEDRV, p_ctx->cfg.variant);
    if (st != HAL_OK)
    {
        return st;
    }

    /* Resolve board profile vs safe BLDC defaults */
    if (p_ctx->cfg.use_custom_profile != 0U)
    {
        chg_step  = (p_ctx->cfg.gate_chg_step  != 0U) ? p_ctx->cfg.gate_chg_step  : 63U;
        dchg_step = (p_ctx->cfg.gate_dchg_step != 0U) ? p_ctx->cfg.gate_dchg_step : 63U;
        fw_step   = (p_ctx->cfg.gate_fw_step   != 0U) ? p_ctx->cfg.gate_fw_step   : 63U;
        vds_hs    = p_ctx->cfg.vds_hs_th;
        vds_ls    = p_ctx->cfg.vds_ls_th;
        vds_filt  = p_ctx->cfg.vds_filt;
        csa_cap   = p_ctx->cfg.csa_cap;
        csa_oc_th = p_ctx->cfg.csa_oc_th;
        wd_mode   = p_ctx->cfg.wd_mode;
        wd_period = p_ctx->cfg.wd_period;
    }
    else
    {
        chg_step  = 63U; /* 150 mA */
        dchg_step = 63U; /* 150 mA */
        fw_step   = 63U; /* 150 mA */
        vds_hs    = TLE956X_VDS_TH_400MV;
        vds_ls    = TLE956X_VDS_TH_400MV;
        vds_filt  = TLE956X_VDS_FILT_6US;
        csa_cap   = TLE956X_CSA_CAP_2NF;
        csa_oc_th = TLE956X_CSA_OC_TH4;
        wd_mode   = TLE956X_WD_TIMEOUT;
        wd_period = TLE956X_WD_500MS;
    }
    csa_dir = (p_ctx->cfg.init_csa_dir == GATEDRV_CSA_BIDIRECTIONAL)
            ? TLE956X_CSA_DIR_BI
            : TLE956X_CSA_DIR_UNI;

    /* ---- Phase 1: POR clear, CRC sync recovery, and FAM_PROD_STAT detection ---- */
    p_ctx->init_fail_step = 0U;
    if ((st = TLE956x_QueueClearStatus(&p_ctx->drv, TLE956X_REG_SUP_STAT, 0x0000U)) != HAL_OK)
    {
        p_ctx->init_fail_step = 1U;
        return st;
    }
#if (TLE956X_CRC_REC_ON_INIT != 0)
    if ((st = TLE956x_QueueCrcRecovery(&p_ctx->drv)) != HAL_OK) { p_ctx->init_fail_step = 1U; return st; }
    if ((st = TLE956x_QueueClearStatus(&p_ctx->drv, TLE956X_REG_DEV_STAT, 0x0000U)) != HAL_OK) { p_ctx->init_fail_step = 1U; return st; }
    if ((st = TLE956x_QueueClearStatus(&p_ctx->drv, TLE956X_REG_SUP_STAT, 0x0000U)) != HAL_OK) { p_ctx->init_fail_step = 1U; return st; }
#endif
    /* Do NOT abort on pre-recovery CRC mismatches before CRC_RECOVERY completes. */
    if ((st = TLE956x_FlushSyncIgnoreCrc(&p_ctx->drv, TLE956X_INIT_FLUSH_POLL_MAX)) != HAL_OK)
    {
        p_ctx->init_fail_step = 2U;
        return st;
    }
    p_ctx->drv.crc_err_cnt = 0U;

    /* Now CRC mode is synchronized: read FAM_PROD_STAT with strict CRC check. */
    if ((st = TLE956x_QueueReadReg(&p_ctx->drv, TLE956X_REG_FAM_PROD_STAT)) != HAL_OK)
    {
        p_ctx->init_fail_step = 3U;
        return st;
    }
    if ((st = TLE956x_FlushSync(&p_ctx->drv, TLE956X_INIT_FLUSH_POLL_MAX)) != HAL_OK)
    {
        p_ctx->init_fail_step = 4U;
        return st;
    }
    if ((p_ctx->drv.crc_err_cnt != 0U) || (p_ctx->drv.spi_err_cnt != 0U))
    {
        p_ctx->init_fail_step = 5U;
        return HAL_ERR_HW;
    }

    /* ---- Phase 2: Enter Normal Mode + Batched BLDC register configuration ---- */
    if ((st = TLE956x_ConfigSupply(&p_ctx->drv, 0x0000U)) != HAL_OK)
    {
        return st;
    }
    if ((st = TLE956x_ConfigGenCtrl(&p_ctx->drv, 1U, TLE956X_AGC_DISABLED, 1U, 0U)) != HAL_OK)
    {
        return st;
    }
    if ((st = TLE956x_ConfigCsa(&p_ctx->drv,
                                1U,
                                csa_gain,
                                csa_dir,
                                csa_cap,
                                csa_oc_th,
                                TLE956X_CSA_OC_FILT_6US,
                                1U,
                                p_ctx->cfg.use_6pwm)) != HAL_OK)
    {
        return st;
    }
    if ((st = TLE956x_ConfigVds(&p_ctx->drv, vds_hs, vds_ls, vds_filt, 0U)) != HAL_OK)
    {
        return st;
    }
    for (ph = 0U; ph < 3U; ph++)
    {
        if ((st = TLE956x_ConfigGateCurrents(&p_ctx->drv, ph, chg_step, dchg_step, fw_step)) != HAL_OK)
        {
            return st;
        }
    }
    if ((st = TLE956x_FlushSync(&p_ctx->drv, TLE956X_INIT_FLUSH_POLL_MAX)) != HAL_OK)
    {
        p_ctx->init_fail_step = 6U;
        return st;
    }

    /* ---- Phase 3: Enable bridge safely, clear faults, and close WD long open window ---- */
    if ((st = TLE956x_SetStageEnableSafe(&p_ctx->drv, 1U)) != HAL_OK)
    {
        p_ctx->init_fail_step = 7U;
        return st;
    }
    if ((st = TLE956x_ConfigWatchdog(&p_ctx->drv, wd_mode, wd_period, 1U)) != HAL_OK)
    {
        p_ctx->init_fail_step = 7U;
        return st;
    }
    if ((st = TLE956x_FlushSync(&p_ctx->drv, TLE956X_INIT_FLUSH_POLL_MAX)) != HAL_OK)
    {
        p_ctx->init_fail_step = 8U;
        return st;
    }
    if ((p_ctx->drv.crc_err_cnt != 0U) ||
        (p_ctx->drv.spi_err_cnt != 0U) ||
        (p_ctx->drv.shadow.sif.bit.spi_crc_fail != 0U))
    {
        p_ctx->init_fail_step = 9U;
        return HAL_ERR_HW;
    }

    p_ctx->active_gain_vv = p_ctx->cfg.init_gain_vv;
    p_ctx->active_csa_dir = p_ctx->cfg.init_csa_dir;
    p_ctx->stage_enabled  = 1U;
    p_ctx->initialized    = 1U;
    return HAL_OK;
}

/**
 * @brief  Safely enable or urgently disable the 3-phase bridge power stage.
 * @param[in,out] p_raw_ctx  Opaque pointer to TLE956x_Adapter_t instance.
 * @param[in]     enable     Non-zero to enable bridge (synchronously flushed at standstill),
 *                           0 for urgent non-blocking safe-off.
 * @return        HAL_OK on success, HAL_ERR_PARAM if uninitialized/NULL, or SPI error.
 */
static Hal_Status_t TLE956x_Op_SetStageEnable(void *p_raw_ctx, uint8_t enable)
{
    TLE956x_Adapter_t *p_ctx = (TLE956x_Adapter_t *)p_raw_ctx;
    Hal_Status_t       st;

    if ((p_ctx == NULL) || (p_ctx->initialized == 0U))
    {
        return HAL_ERR_PARAM;
    }

    st = TLE956x_SetStageEnableSafe(&p_ctx->drv, enable);
    if (st != HAL_OK)
    {
        return st;
    }

    p_ctx->stage_enabled = (enable != 0U) ? 1U : 0U;
    if (enable != 0U)
    {
        /* Motor is at standstill (PWM OFF): commit HBMODE=0x0BBB + DSOV clear to
         * silicon (~48 us) before Mtr_EnterOpenLoop() energizes the 3-phase PWM. */
        st = TLE956x_FlushSync(&p_ctx->drv, TLE956X_INIT_FLUSH_POLL_MAX);
        if (st != HAL_OK)
        {
            return st;
        }
    }
    else
    {
        TLE956x_KickIfIdle(&p_ctx->drv);
    }
    return HAL_OK;
}

/**
 * @brief  Advance the non-blocking TLE956x SPI state machine by one step.
 * @param[in,out] p_raw_ctx  Opaque pointer to TLE956x_Adapter_t instance.
 * @return        HAL_OK, HAL_ERR_BUSY if transfer in flight, HAL_ERR_PARAM, or HAL_ERR_HW.
 */
static Hal_Status_t TLE956x_Op_CyclicTask(void *p_raw_ctx)
{
    TLE956x_Adapter_t *p_ctx = (TLE956x_Adapter_t *)p_raw_ctx;
    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }
    return TLE956x_CyclicTask(&p_ctx->drv);
}

/**
 * @brief  Debounce latched SUP_STAT supply faults using asymmetric maturation
 *         (50 ms) and dematuration (100 ms) counters at the 10 ms watchdog cadence.
 * @param[in,out] p_ctx  Pointer to TLE956x_Adapter_t instance.
 */
static void TLE956x_DebounceSupStat(TLE956x_Adapter_t *p_ctx)
{
    uint16_t sup_stat = p_ctx->drv.shadow.sup_stat.reg;

    if (p_ctx->sup_fault_matured == 0U)
    {
        if (sup_stat != 0U)
        {
            /* Persistent non-zero SUP_STAT: ramp maturation counter up to 50 ms. */
            p_ctx->sup_demature_cnt = 0U;
            if (p_ctx->sup_mature_cnt < TLE956X_SUP_FAULT_MATURE_TH)
            {
                p_ctx->sup_mature_cnt++;
            }
            if (p_ctx->sup_mature_cnt >= TLE956X_SUP_FAULT_MATURE_TH)
            {
                /* Fault matured: latch matured state and clear SUP_STAT once to test persistence. */
                p_ctx->sup_fault_matured = 1U;
                p_ctx->sup_probe_cnt     = 0U;
                (void)TLE956x_QueueClearStatus(&p_ctx->drv, TLE956X_REG_SUP_STAT, 0x0000U);
            }
        }
        else if (p_ctx->sup_mature_cnt > 0U)
        {
            /* Transient glitch cleared before maturing: decay counter smoothly. */
            p_ctx->sup_mature_cnt--;
        }
    }
    else
    {
        if (sup_stat == 0U)
        {
            /* Supply rails look clean: require 100 ms consecutive clean ticks to demature. */
            p_ctx->sup_probe_cnt = 0U;
            if (p_ctx->sup_demature_cnt < TLE956X_SUP_FAULT_DEMATURE_TH)
            {
                p_ctx->sup_demature_cnt++;
            }
            if (p_ctx->sup_demature_cnt >= TLE956X_SUP_FAULT_DEMATURE_TH)
            {
                p_ctx->sup_fault_matured = 0U;
                p_ctx->sup_mature_cnt    = 0U;
                p_ctx->sup_demature_cnt  = 0U;
                (void)TLE956x_QueueClearStatus(&p_ctx->drv, TLE956X_REG_SUP_STAT, 0x0000U);
            }
        }
        else
        {
            /* SUP_STAT flags are sticky in silicon: re-clear every 100 ms to probe
             * whether the physical supply fault has subsided. */
            p_ctx->sup_demature_cnt = 0U;
            p_ctx->sup_probe_cnt++;
            if (p_ctx->sup_probe_cnt >= TLE956X_SUP_FAULT_PROBE_PERIOD)
            {
                p_ctx->sup_probe_cnt = 0U;
                (void)TLE956x_QueueClearStatus(&p_ctx->drv, TLE956X_REG_SUP_STAT, 0x0000U);
            }
        }
    }
}

/**
 * @brief  Enqueue an urgent watchdog trigger, step the SUP_STAT debouncer, and
 *         kick the SPI state machine if idle.
 * @param[in,out] p_raw_ctx  Opaque pointer to TLE956x_Adapter_t instance.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, or HAL_ERR_BUSY if FIFO full.
 */
static Hal_Status_t TLE956x_Op_ServiceWatchdog(void *p_raw_ctx)
{
    TLE956x_Adapter_t *p_ctx = (TLE956x_Adapter_t *)p_raw_ctx;
    Hal_Status_t       st;

    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    st = TLE956x_ServeWatchdog(&p_ctx->drv);
    if ((st == HAL_OK) && (p_ctx->initialized != 0U))
    {
        TLE956x_DebounceSupStat(p_ctx);
        TLE956x_KickIfIdle(&p_ctx->drv);
    }
    return st;
}

/**
 * @brief  Pack shadowed SIF, DSOV, and THERM_STAT fault registers into a single
 *         32-bit diagnostic word: [31:24]=SIF, [23:8]=DSOV, [7:0]=THERM_STAT.
 * @param[in]  p_raw_ctx    Opaque pointer to TLE956x_Adapter_t instance.
 * @param[out] p_fault_raw  Receives the packed 32-bit raw fault snapshot.
 * @return     HAL_OK on success, HAL_ERR_PARAM if either pointer is NULL.
 */
static Hal_Status_t TLE956x_Op_ReadFaults(void *p_raw_ctx, uint32_t *p_fault_raw)
{
    const TLE956x_Adapter_t *p_ctx = (const TLE956x_Adapter_t *)p_raw_ctx;
    if ((p_ctx == NULL) || (p_fault_raw == NULL))
    {
        return HAL_ERR_PARAM;
    }

    *p_fault_raw = ((uint32_t)p_ctx->drv.shadow.sif.byte << 24U) |
                   ((uint32_t)(p_ctx->drv.shadow.dsov.reg & 0xFFFFU) << 8U) |
                    (uint32_t)(p_ctx->drv.shadow.therm_stat.reg & 0xFFU);
    return HAL_OK;
}

/**
 * @brief  Enqueue status clears for DSOV, SUP_STAT, THERM_STAT, and DEV_STAT
 *         and kick the SPI state machine if idle.
 * @param[in,out] p_raw_ctx  Opaque pointer to TLE956x_Adapter_t instance.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, or HAL_ERR_BUSY if FIFO full.
 */
static Hal_Status_t TLE956x_Op_ClearFaults(void *p_raw_ctx)
{
    TLE956x_Adapter_t *p_ctx = (TLE956x_Adapter_t *)p_raw_ctx;
    Hal_Status_t       st;

    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    st = TLE956x_ClearAllFaults(&p_ctx->drv);
    if (st == HAL_OK)
    {
        TLE956x_KickIfIdle(&p_ctx->drv);
    }
    return st;
}

/**
 * @brief  Update the TLE956x CSA gain and direction in a single batched SPI
 *         frame and recompute the matching Sense_Cal_t current-sense constants.
 * @param[in,out] p_raw_ctx  Opaque pointer to TLE956x_Adapter_t instance.
 * @param[in]     gain_vv    Requested CSA gain in V/V (10, 20, 40, or 60).
 * @param[in]     dir        Unidirectional or bidirectional sensing mode.
 * @param[in,out] p_cal_out  Calibration structure updated with new Vref and scale.
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid args, or HAL_ERR_BUSY.
 */
static Hal_Status_t TLE956x_Op_SetCsaConfig(void *p_raw_ctx,
                                            uint8_t gain_vv,
                                            GateDrv_CsaDir_t dir,
                                            Sense_Cal_t *p_cal_out)
{
    TLE956x_Adapter_t *p_ctx = (TLE956x_Adapter_t *)p_raw_ctx;
    TLE956x_CsaGain_t  csa_gain;
    TLE956x_CsaDir_t   csa_dir;
    uint16_t           reg;
    Hal_Status_t       st;

    if ((p_ctx == NULL) || (p_cal_out == NULL))
    {
        return HAL_ERR_PARAM;
    }

    st = TLE956x_MapGain(gain_vv, &csa_gain);
    if (st != HAL_OK)
    {
        return st;
    }

    csa_dir = (dir == GATEDRV_CSA_BIDIRECTIONAL)
            ? TLE956X_CSA_DIR_BI
            : TLE956X_CSA_DIR_UNI;

    /* Single-frame batched update of CSA gain & direction */
    reg = (uint16_t)(p_ctx->drv.shadow.csa.reg & (uint16_t)(~(TLE956X_CSA_CSAG_MSK | TLE956X_CSA_CSD_MSK)));
    if (csa_dir == TLE956X_CSA_DIR_BI)
    {
        reg |= TLE956X_CSA_CSD_MSK;
    }
    reg |= (uint16_t)(((uint16_t)csa_gain << TLE956X_CSA_CSAG_POS) & TLE956X_CSA_CSAG_MSK);
    p_ctx->drv.shadow.csa.reg = reg;

    st = TLE956x_QueueWriteReg(&p_ctx->drv, TLE956X_REG_CSA, reg);
    if (st != HAL_OK)
    {
        return st;
    }

    TLE956x_KickIfIdle(&p_ctx->drv);
    p_ctx->active_gain_vv = gain_vv;
    p_ctx->active_csa_dir = dir;

    return TLE956x_Adapter_ComputeCal(&p_ctx->cfg, gain_vv, dir, p_cal_out);
}

/**
 * @brief  Switch the TLE956x PWM input topology (3-PWM vs 6-PWM) via CSA.PWM_NB.
 * @param[in,out] p_raw_ctx  Opaque pointer to TLE956x_Adapter_t instance.
 * @param[in]     mode       HAL_PWM_MODE_6PWM or HAL_PWM_MODE_3PWM.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, or HAL_ERR_BUSY if FIFO full.
 */
static Hal_Status_t TLE956x_Op_SetPwmMode(void *p_raw_ctx, Hal_PwmMode_t mode)
{
    TLE956x_Adapter_t *p_ctx = (TLE956x_Adapter_t *)p_raw_ctx;
    Hal_Status_t       st;

    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }

    p_ctx->cfg.use_6pwm = (mode == HAL_PWM_MODE_6PWM) ? 1U : 0U;
    st = TLE956x_SetPwmInputMode(&p_ctx->drv, p_ctx->cfg.use_6pwm);
    if (st == HAL_OK)
    {
        TLE956x_KickIfIdle(&p_ctx->drv);
    }
    return st;
}

static const GateDrv_Ops_t k_TLE956x_Ops =
{
    TLE956x_Op_Init,
    TLE956x_Op_SetStageEnable,
    TLE956x_Op_CyclicTask,
    TLE956x_Op_ServiceWatchdog,
    TLE956x_Op_ReadFaults,
    TLE956x_Op_ClearFaults,
    TLE956x_Op_SetPwmMode,
    TLE956x_Op_SetCsaConfig
};

/* --------------------------------------------------------------------------
 * Public factory, calibration, and driver-access helpers
 * -------------------------------------------------------------------------- */

/**
 * @brief  Bind configuration into a TLE956x adapter handle and return a
 *         generic GateDrv_If_t vtable handle ready for Mtr_Init().
 * @param[out] p_ctx  Pointer to caller-allocated TLE956x_Adapter_t instance.
 * @param[in]  p_cfg  Pointer to static board electrical & gate-driver configuration.
 * @return     Initialized GateDrv_If_t handle (NULL fields on invalid args).
 */
GateDrv_If_t TLE956x_Adapter_Create(TLE956x_Adapter_t *p_ctx,
                                    const TLE956x_AdapterCfg_t *p_cfg)
{
    GateDrv_If_t iface = { NULL, NULL };

    if ((p_ctx == NULL) || (p_cfg == NULL))
    {
        return iface;
    }

    p_ctx->cfg               = *p_cfg;
    p_ctx->initialized       = 0U;
    p_ctx->stage_enabled     = 0U;
    p_ctx->active_gain_vv    = p_cfg->init_gain_vv;
    p_ctx->active_csa_dir    = p_cfg->init_csa_dir;
    p_ctx->sup_fault_matured = 0U;
    p_ctx->sup_mature_cnt    = 0U;
    p_ctx->sup_demature_cnt  = 0U;
    p_ctx->sup_probe_cnt     = 0U;

    iface.p_ops = &k_TLE956x_Ops;
    iface.p_ctx = p_ctx;
    return iface;
}

/**
 * @brief  Compute integer Sense_Cal_t current-sensing constants from the TLE956x
 *         CSA bias model (VCC1/5 uni or VCC1/2 bi) and shunt resistance.
 * @param[in]     p_cfg        Board electrical configuration (VCC1, shunt, Vos).
 * @param[in]     gain_vv      Active CSA gain in V/V (10, 20, 40, or 60).
 * @param[in]     dir          Unidirectional or bidirectional sensing mode.
 * @param[in,out] p_cal_inout  Calibration struct whose current-sense fields are populated.
 * @return        HAL_OK on success, HAL_ERR_PARAM if pointers are NULL or gain/shunt invalid.
 */
Hal_Status_t TLE956x_Adapter_ComputeCal(const TLE956x_AdapterCfg_t *p_cfg,
                                        uint8_t gain_vv,
                                        GateDrv_CsaDir_t dir,
                                        Sense_Cal_t *p_cal_inout)
{
    if ((p_cfg == NULL) || (p_cal_inout == NULL) ||
        (gain_vv == 0U) || (p_cfg->shunt_mOhm <= 0))
    {
        return HAL_ERR_PARAM;
    }

    /* TLE956x CSA bias model: VCC1/5 (unidirectional) or VCC1/2 (bidirectional).
     * Current formula: I_mA = (V_cso_mV - V_ref_mV - V_os_mV) * 1000 / (gain_vv * shunt_mOhm). */
    p_cal_inout->current_vref_mV   = (dir == GATEDRV_CSA_BIDIRECTIONAL)
                                   ? (p_cfg->vcc1_mV / 2)
                                   : (p_cfg->vcc1_mV / 5);
    p_cal_inout->current_vos_mV    = p_cfg->vos_mV;
    p_cal_inout->current_scale_num = 1000;
    p_cal_inout->current_scale_den = (int32_t)gain_vv * p_cfg->shunt_mOhm;
    return HAL_OK;
}

/**
 * @brief  Obtain direct pointer to the underlying TLE956x_Drv_t instance.
 * @param[in]  p_ctx  Pointer to TLE956x_Adapter_t instance.
 * @return     Pointer to embedded TLE956x_Drv_t, or NULL if p_ctx is NULL.
 */
TLE956x_Drv_t *TLE956x_Adapter_GetDriver(TLE956x_Adapter_t *p_ctx)
{
    return (p_ctx != NULL) ? &p_ctx->drv : NULL;
}
