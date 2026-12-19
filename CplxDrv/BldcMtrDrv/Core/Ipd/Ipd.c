/**
 * @file    Core/Ipd/Ipd.c
 * @brief   Inductance Sense (IPD) and Forced Alignment (fixed/random) implementation.
 */

#include "Ipd.h"
#include "Start_Cfg.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include <stddef.h>

/**
 * @brief         Advance a 32-bit Marsaglia xorshift32 PRNG for random alignment sector choice.
 * @param[in,out] p_state  Pointer to the 32-bit PRNG state (re-seeded if zero).
 * @return        Next pseudo-random 32-bit unsigned integer.
 */
static uint32_t Align_NextRandom(uint32_t *p_state)
{
    uint32_t x = *p_state;
    /* Xorshift32 has a fixed point at 0; substitute a non-zero fallback seed. */
    if (x == 0U)
    {
        x = 0xA5A55A5AU;
    }
    /* Standard Marsaglia xorshift32 triple (13, 17, 5) with period 2^32 - 1. */
    x ^= (x << 13U);
    x ^= (x >> 17U);
    x ^= (x << 5U);
    *p_state = x;
    return x;
}

/* --------------------------------------------------------------------------
 * State 1: Inductance Sense (IPD)
 * -------------------------------------------------------------------------- */

/**
 * @brief         Initialize Inductance Sense (IPD) and start diagnostic pulse on vector 0.
 * @param[out]    p_ctx  Pointer to the IPD instance handle.
 * @param[in,out] p_ctn  Pointer to the commutation module used to energize test vectors.
 * @return        HAL_OK on success, or HAL_ERR_PARAM if @p p_ctx or @p p_ctn is NULL.
 */
Hal_Status_t Ipd_Init(Ipd_t *p_ctx, Ctn_t *p_ctn)
{
    uint8_t i;

    if ((p_ctx == NULL) || (p_ctn == NULL))
    {
        return HAL_ERR_PARAM;
    }

    p_ctx->p_ctn           = p_ctn;
    p_ctx->sub_state       = IPD_SUB_PULSE;
    p_ctx->vector_idx      = 0U;
    p_ctx->detected_sector = 0U;
    for (i = 0U; i < 6U; i++)
    {
        p_ctx->peaks_mA[i] = 0;
    }

    /* Begin first diagnostic current pulse on vector 0. */
    Ctn_IpdStartCapture(p_ctn);
    Ctn_ForceSector(p_ctn, 0U, IPD_CFG_PULSE_DUTY);
    p_ctx->phase_start_us = BldcMtrDrv_Hal_Tmr_GetUs();

    return HAL_OK;
}

/**
 * @brief         Step the 6-vector IPD pulse/settle sequence and evaluate saliency contrast.
 * @param[in,out] p_ctx         Pointer to the IPD instance handle.
 * @param[out]    p_sector_out  Optional pointer receiving detected sector (0..5) on IPD_RESULT_OK.
 * @return        IPD_RESULT_BUSY while pulsing/settling, IPD_RESULT_OK when magnetic saturation
 *                contrast uniquely identifies a rotor sector, or IPD_RESULT_FAIL otherwise.
 */
Ipd_Result_t Ipd_Step(Ipd_t *p_ctx, uint8_t *p_sector_out)
{
    uint32_t now_us;
    uint8_t  i;
    uint8_t  best_idx = 0U;
    int32_t  max_i    = -1;
    int32_t  second_i = -1;

    if ((p_ctx == NULL) || (p_ctx->p_ctn == NULL))
    {
        return IPD_RESULT_FAIL;
    }

    now_us = BldcMtrDrv_Hal_Tmr_GetUs();

    if (p_ctx->sub_state == IPD_SUB_PULSE)
    {
        if ((now_us - p_ctx->phase_start_us) < IPD_CFG_PULSE_US)
        {
            return IPD_RESULT_BUSY;
        }

        /* End pulse: turn off all gates and record peak current for this vector. */
        BldcMtrDrv_Hal_Pwm_AllOff();
        p_ctx->peaks_mA[p_ctx->vector_idx] = Ctn_IpdStopAndGetPeak_mA(p_ctx->p_ctn);
        p_ctx->sub_state                   = IPD_SUB_SETTLE;
        p_ctx->phase_start_us              = now_us;
        return IPD_RESULT_BUSY;
    }

    /* IPD_SUB_SETTLE: wait for stator current to decay back to zero. */
    if ((now_us - p_ctx->phase_start_us) < IPD_CFG_SETTLE_US)
    {
        return IPD_RESULT_BUSY;
    }

    p_ctx->vector_idx++;
    if (p_ctx->vector_idx < 6U)
    {
        /* Launch next diagnostic vector pulse. */
        Ctn_IpdStartCapture(p_ctx->p_ctn);
        Ctn_ForceSector(p_ctx->p_ctn, p_ctx->vector_idx, IPD_CFG_PULSE_DUTY);
        p_ctx->sub_state      = IPD_SUB_PULSE;
        p_ctx->phase_start_us = now_us;
        return IPD_RESULT_BUSY;
    }

    /* All 6 vectors measured: find highest and second-highest peak currents.
     * The vector aligned with the rotor d-axis saturates the stator core slightly,
     * lowering incremental inductance L and producing the highest di/dt peak. */
    for (i = 0U; i < 6U; i++)
    {
        if (p_ctx->peaks_mA[i] > max_i)
        {
            second_i = max_i;
            max_i    = p_ctx->peaks_mA[i];
            best_idx = i;
        }
        else if (p_ctx->peaks_mA[i] > second_i)
        {
            second_i = p_ctx->peaks_mA[i];
        }
    }

    /* Require both a minimum absolute peak and sufficient saliency contrast (max - 2nd)
     * so low-saliency/slotless motors cleanly fall back to Forced Alignment (State 2). */
    if ((max_i >= IPD_CFG_MIN_PEAK_MA) &&
        ((max_i - second_i) >= IPD_CFG_MIN_CONTRAST_MA))
    {
        p_ctx->detected_sector = best_idx;
        if (p_sector_out != NULL)
        {
            *p_sector_out = best_idx;
        }
        return IPD_RESULT_OK;
    }

    return IPD_RESULT_FAIL;
}

/* --------------------------------------------------------------------------
 * State 2: Forced Alignment (Fixed or Pseudo-Random Sector)
 * -------------------------------------------------------------------------- */

/**
 * @brief         Initialize Forced Alignment and energize the target alignment sector.
 * @param[in,out] p_ctx         Pointer to the Align instance handle (retains PRNG state).
 * @param[in,out] p_ctn         Pointer to the commutation module handle.
 * @param[in]     align_mode    ALIGN_CFG_MODE_FIXED or ALIGN_CFG_MODE_RANDOM.
 * @param[in]     fixed_sector  Target sector (0..5) used in fixed mode.
 * @return        HAL_OK on success, or HAL_ERR_PARAM if @p p_ctx or @p p_ctn is NULL.
 */
Hal_Status_t Align_Init(Align_t *p_ctx,
                        Ctn_t *p_ctn,
                        uint8_t align_mode,
                        uint8_t fixed_sector)
{
    uint32_t entropy;

    if ((p_ctx == NULL) || (p_ctn == NULL))
    {
        return HAL_ERR_PARAM;
    }

    p_ctx->p_ctn = p_ctn;

    if (align_mode == ALIGN_CFG_MODE_RANDOM)
    {
        /* Mix free-running timer jitter and golden-ratio constant into xorshift32 state
         * to distribute wear across sectors and avoid repeated dead-zone starts. */
        entropy = BldcMtrDrv_Hal_Tmr_GetTicks() ^ BldcMtrDrv_Hal_Tmr_GetUs() ^ 0x9E3779B9UL;
        p_ctx->prng_state   ^= entropy;
        p_ctx->target_sector = (uint8_t)(Align_NextRandom(&p_ctx->prng_state) % 6U);
    }
    else
    {
        p_ctx->target_sector = (uint8_t)(fixed_sector % 6U);
    }

    /* Energize target alignment sector to pull rotor to a known position. */
    Ctn_ForceSector(p_ctn, p_ctx->target_sector, ALIGN_CFG_DUTY);
    p_ctx->start_us = BldcMtrDrv_Hal_Tmr_GetUs();

    return HAL_OK;
}

/**
 * @brief      Step the Forced Alignment hold timer.
 * @param[in]  p_ctx         Pointer to the Align instance handle.
 * @param[out] p_sector_out  Optional pointer receiving aligned sector (0..5) when complete.
 * @return     0 while holding (or if @p p_ctx is NULL); 1 when ALIGN_CFG_DURATION_MS has elapsed.
 */
uint8_t Align_Step(Align_t *p_ctx, uint8_t *p_sector_out)
{
    uint32_t elapsed_us;

    if (p_ctx == NULL)
    {
        return 0U;
    }

    elapsed_us = BldcMtrDrv_Hal_Tmr_GetUs() - p_ctx->start_us;
    if (elapsed_us >= ((uint32_t)ALIGN_CFG_DURATION_MS * 1000UL))
    {
        if (p_sector_out != NULL)
        {
            *p_sector_out = p_ctx->target_sector;
        }
        return 1U;
    }

    return 0U;
}
