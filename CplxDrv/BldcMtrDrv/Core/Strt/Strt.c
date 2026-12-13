/**
 * @file    Core/Strt/Strt.c
 * @brief   State 3: Open-loop sensorless startup & ZC handoff.
 */

#include "Strt.h"
#include "Start_Cfg.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include <stddef.h>

static uint16_t Strt_RampDuty(uint16_t duty, uint32_t steps)
{
    uint32_t next = (uint32_t)duty + ((uint32_t)START_CFG_DUTY_STEP * steps);
    return (next > START_CFG_DUTY_MAX) ? (uint16_t)START_CFG_DUTY_MAX : (uint16_t)next;
}

#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U)
static uint32_t Strt_RampDwell(uint32_t dwell_us)
{
    if (dwell_us >= (START_CFG_DWELL_MIN_US + START_CFG_DWELL_STEP_US))
    {
        return dwell_us - START_CFG_DWELL_STEP_US;
    }
    return START_CFG_DWELL_MIN_US;
}
#endif

Hal_Status_t Strt_Init(Strt_t *p_ctx,
                       Ctn_t *p_ctn,
                       uint8_t initial_sector,
                       Ctn_Direction_t dir)
{
    if ((p_ctx == NULL) || (p_ctn == NULL) || (dir == CTN_DIR_UNKNOWN))
    {
        return HAL_ERR_PARAM;
    }

    p_ctx->p_ctn        = p_ctn;
    p_ctx->direction    = dir;
    p_ctx->sector       = (uint8_t)(initial_sector % 6U);
    p_ctx->ramp_sector  = p_ctx->sector;
    p_ctx->duty         = START_CFG_DUTY_START;
    p_ctx->dwell_us     = START_CFG_DWELL_INIT_US;
    p_ctx->last_step_us = BldcMtrDrv_Hal_Tmr_GetUs();
    p_ctx->zc_sync      = ((START_CFG_ZC_SYNC_OPEN_LOOP != 0U) &&
                           (BldcMtrDrv_Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN))
                        ? 1U : 0U;

    /* Reset BEMF ZC tracker (period seeded with the initial dwell). */
    Ctn_ResetZcTracker(p_ctn, START_CFG_DWELL_INIT_US);

#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
    /* Exact bldc-legacy startup: apply sector 0 immediately and start the
     * 5.33 ms hardware commutation timer + 16 kHz XOR-level ZC monitor. */
    Ctn_StartupBegin(p_ctn, p_ctx->sector, p_ctx->duty);
    p_ctx->last_comm_count = Ctn_GetCommCount(p_ctn);
#else
    if (p_ctx->zc_sync != 0U)
    {
        /* Apply the first step immediately; ZCs take over from here. */
        Ctn_StartupBegin(p_ctn, p_ctx->sector, p_ctx->duty);
        p_ctx->last_comm_count = Ctn_GetCommCount(p_ctn);
    }
    else
    {
        Ctn_SetZcMonitoring(p_ctn, 1U);
    }
#endif

    return HAL_OK;
}

#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U)
/* 3-pin SW_XOR: ZC-synchronized startup with forced-step fallback. */
static uint8_t Strt_StepZcSync(Strt_t *p_ctx)
{
    Ctn_Measurements_t meas;
    uint16_t           comm_count;
    uint32_t           timeout_us;
    uint32_t           tick_hz;

    Ctn_GetMeasurements(p_ctx->p_ctn, &meas);
    if ((meas.valid_zc_count >= START_CFG_ZC_HANDOFF_COUNT) &&
        (meas.speed_rpm >= START_CFG_HANDOFF_MIN_RPM) &&
        (meas.sector_period_ticks > 0U))
    {
        return 1U;
    }

    /* Ramp the commanded duty by one step per applied commutation. */
    comm_count = Ctn_GetCommCount(p_ctx->p_ctn);
    if (comm_count != p_ctx->last_comm_count)
    {
        uint16_t steps = (uint16_t)(comm_count - p_ctx->last_comm_count);
        p_ctx->last_comm_count = comm_count;
        if (p_ctx->duty < START_CFG_DUTY_MAX)
        {
            p_ctx->duty = Strt_RampDuty(p_ctx->duty, steps);
            Ctn_SetDuty(p_ctx->p_ctn, p_ctx->duty);
        }
    }

    /* Fallback timeout: the ramp dwell, or two measured sector periods when a
     * ZC chain is running (a missed ZC must not stall a spinning rotor). */
    tick_hz    = BldcMtrDrv_Hal_Tmr_GetTickFreqHz();
    timeout_us = p_ctx->dwell_us;
    if ((meas.valid_zc_count >= 2U) && (tick_hz >= 1000000U))
    {
        uint32_t period_us = meas.sector_period_ticks / (tick_hz / 1000000U);
        if ((2U * period_us) < timeout_us)
        {
            timeout_us = 2U * period_us;
        }
    }

    if (Ctn_StartupForceStepIfDue(p_ctx->p_ctn,
                                  timeout_us * (tick_hz / 1000000U)) != 0U)
    {
        p_ctx->dwell_us = Strt_RampDwell(p_ctx->dwell_us);
    }
    return 0U;
}

/* 1-pin HW_XOR: blind dwell ramp, ZCs only counted for the handoff decision. */
static uint8_t Strt_StepBlindRamp(Strt_t *p_ctx)
{
    uint32_t           now_us;
    Ctn_Measurements_t meas;

    Ctn_GetMeasurements(p_ctx->p_ctn, &meas);
    if ((meas.valid_zc_count >= START_CFG_ZC_HANDOFF_COUNT) &&
        (meas.speed_rpm >= START_CFG_HANDOFF_MIN_RPM) &&
        (meas.sector_period_ticks > 0U))
    {
        return 1U;
    }

    now_us = BldcMtrDrv_Hal_Tmr_GetUs();
    if ((now_us - p_ctx->last_step_us) < p_ctx->dwell_us)
    {
        return 0U;
    }
    p_ctx->last_step_us = now_us;

    if (p_ctx->direction == CTN_DIR_REVERSE)
    {
        p_ctx->ramp_sector = (uint8_t)((p_ctx->ramp_sector + 5U) % 6U);
    }
    else
    {
        p_ctx->ramp_sector = (uint8_t)((p_ctx->ramp_sector + 1U) % 6U);
    }

    Ctn_ForceSector(p_ctx->p_ctn, p_ctx->ramp_sector, p_ctx->duty);

    p_ctx->duty     = Strt_RampDuty(p_ctx->duty, 1U);
    p_ctx->dwell_us = Strt_RampDwell(p_ctx->dwell_us);
    return 0U;
}
#endif /* CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U */

uint8_t Strt_Step(Strt_t *p_ctx)
{
    if ((p_ctx == NULL) || (p_ctx->p_ctn == NULL))
    {
        return 0U;
    }
#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
    /* Exact bldc-legacy MTR_STARTUP handoff: 4 consecutive valid ZCs
     * (ctnValidZCCount_u16 > 3) with zero RPM gate; HW timer drives steps. */
    {
        Ctn_Measurements_t meas;
        uint16_t           comm_count;

        Ctn_GetMeasurements(p_ctx->p_ctn, &meas);
        if (meas.valid_zc_count >= START_CFG_ZC_HANDOFF_COUNT)
        {
            return 1U;
        }
        comm_count = Ctn_GetCommCount(p_ctx->p_ctn);
        if (comm_count != p_ctx->last_comm_count)
        {
            uint16_t steps = (uint16_t)(comm_count - p_ctx->last_comm_count);
            p_ctx->last_comm_count = comm_count;
            if (p_ctx->duty < START_CFG_DUTY_MAX)
            {
                p_ctx->duty = Strt_RampDuty(p_ctx->duty, steps);
                Ctn_SetDuty(p_ctx->p_ctn, p_ctx->duty);
            }
        }
        return 0U;
    }
#else
    return (p_ctx->zc_sync != 0U) ? Strt_StepZcSync(p_ctx) : Strt_StepBlindRamp(p_ctx);
#endif
}
