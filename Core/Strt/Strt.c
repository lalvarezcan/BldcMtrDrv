/**
 * @file    Core/Strt/Strt.c
 * @brief   State 3: Open-loop sensorless acceleration ramp & ZC handoff.
 */

#include "Strt.h"
#include "../../Cfg/Start_Cfg.h"
#include "../../Interfaces/hal_tmr.h"
#include <stddef.h>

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
    p_ctx->duty         = START_CFG_DUTY_START;
    p_ctx->dwell_us     = START_CFG_DWELL_INIT_US;
    p_ctx->last_step_us = Hal_Tmr_GetUs();

    /* Reset BEMF ZC tracker & enable edge monitoring during open-loop ramp. */
    Ctn_ResetZcTracker(p_ctn, START_CFG_DWELL_INIT_US);
    Ctn_SetZcMonitoring(p_ctn, 1U);

    return HAL_OK;
}

uint8_t Strt_Step(Strt_t *p_ctx)
{
    uint32_t           now_us;
    Ctn_Measurements_t meas;

    if ((p_ctx == NULL) || (p_ctx->p_ctn == NULL))
    {
        return 0U;
    }

    /* Check closed-loop handoff criteria: valid alternating ZCs + speed lock. */
    Ctn_GetMeasurements(p_ctx->p_ctn, &meas);
    if ((meas.valid_zc_count >= START_CFG_ZC_HANDOFF_COUNT) &&
        (meas.speed_rpm >= START_CFG_HANDOFF_MIN_RPM) &&
        (meas.sector_period_ticks > 0U))
    {
        return 1U;
    }

    now_us = Hal_Tmr_GetUs();
    if ((now_us - p_ctx->last_step_us) < p_ctx->dwell_us)
    {
        return 0U;
    }
    p_ctx->last_step_us = now_us;

    /* Advance forced sector (0..5) in the requested direction. */
    if (p_ctx->direction == CTN_DIR_REVERSE)
    {
        p_ctx->sector = (uint8_t)((p_ctx->sector + 5U) % 6U);
    }
    else
    {
        p_ctx->sector = (uint8_t)((p_ctx->sector + 1U) % 6U);
    }

    Ctn_ForceSector(p_ctx->p_ctn, p_ctx->sector, p_ctx->duty);

    /* Ramp duty up toward START_CFG_DUTY_MAX. */
    if (p_ctx->duty < START_CFG_DUTY_MAX)
    {
        uint16_t next_duty = (uint16_t)(p_ctx->duty + START_CFG_DUTY_STEP);
        p_ctx->duty = (next_duty > START_CFG_DUTY_MAX) ? START_CFG_DUTY_MAX : next_duty;
    }

    /* Decrease dwell time toward START_CFG_DWELL_MIN_US to accelerate rotor. */
    if (p_ctx->dwell_us > START_CFG_DWELL_MIN_US)
    {
        if (p_ctx->dwell_us >= (START_CFG_DWELL_MIN_US + START_CFG_DWELL_STEP_US))
        {
            p_ctx->dwell_us -= START_CFG_DWELL_STEP_US;
        }
        else
        {
            p_ctx->dwell_us = START_CFG_DWELL_MIN_US;
        }
    }

    return 0U;
}
