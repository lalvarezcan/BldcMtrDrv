/**
 * @file    Core/Sense/Sense.c
 * @brief   Hardware- and SBC-agnostic analog sensing conversion implementation.
 */

#include "Sense.h"
#include "BldcMtrDrv_Hal_irq.h"
#include <stddef.h>

/**
 * @brief      Initialize a Sense instance with board/driver calibration data.
 * @param[out] p_ctx  Pointer to the Sense instance handle to initialize.
 * @param[in]  p_cal  Pointer to the linear integer calibration structure.
 * @return     HAL_OK on success, or HAL_ERR_PARAM if pointers are NULL or divisors are zero.
 */
Hal_Status_t Sense_Init(Sense_t *p_ctx, const Sense_Cal_t *p_cal)
{
    if ((p_ctx == NULL) || (p_cal == NULL))
    {
        return HAL_ERR_PARAM;
    }
    /* Reject zero denominators up front so ISR conversions never divide by zero. */
    if ((p_cal->adc_counts_max == 0U) ||
        (p_cal->current_scale_den == 0) ||
        (p_cal->vbus_div_den == 0U))
    {
        return HAL_ERR_PARAM;
    }

    p_ctx->cal = *p_cal;
    return HAL_OK;
}

/**
 * @brief         Atomically update calibration parameters inside a critical section.
 * @param[in,out] p_ctx  Pointer to the Sense instance handle.
 * @param[in]     p_cal  Pointer to the new calibration parameters.
 * @return        HAL_OK on success, or HAL_ERR_PARAM if pointers are NULL or divisors are zero.
 */
Hal_Status_t Sense_UpdateCal(Sense_t *p_ctx, const Sense_Cal_t *p_cal)
{
    Hal_IrqState_t irq_state;

    if ((p_ctx == NULL) || (p_cal == NULL))
    {
        return HAL_ERR_PARAM;
    }
    if ((p_cal->adc_counts_max == 0U) ||
        (p_cal->current_scale_den == 0) ||
        (p_cal->vbus_div_den == 0U))
    {
        return HAL_ERR_PARAM;
    }

    /* Copy whole calibration struct atomically so ADC EOC ISR never reads a torn mix. */
    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->cal = *p_cal;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    return HAL_OK;
}

/**
 * @brief     Convert a raw current-sense ADC count to signed phase current in milliamps.
 *            Uses 64-bit intermediate products to prevent overflow across all gain/Vref ranges.
 * @param[in] p_ctx  Pointer to the Sense instance handle.
 * @param[in] raw    Raw unsigned ADC count.
 * @return    Signed phase current in milliamps, or 0 if @p p_ctx is invalid.
 */
int32_t Sense_RawToCurrent_mA(const Sense_t *p_ctx, uint16_t raw)
{
    int64_t v_diff_scaled;
    int64_t denom;
    int64_t current_mA;

    if ((p_ctx == NULL) ||
        (p_ctx->cal.adc_counts_max == 0U) ||
        (p_ctx->cal.current_scale_den == 0))
    {
        return 0;
    }

    /* Combine raw->mV and differential scaling before a single division so sub-mV
     * 12-bit ADC resolution is preserved (critical at low current with 60 V/V CSA). */
    v_diff_scaled = ((int64_t)raw * (int64_t)p_ctx->cal.vadc_ref_mV) -
                    (((int64_t)p_ctx->cal.current_vref_mV +
                      (int64_t)p_ctx->cal.current_vos_mV) *
                     (int64_t)p_ctx->cal.adc_counts_max);
    denom = (int64_t)p_ctx->cal.adc_counts_max *
            (int64_t)p_ctx->cal.current_scale_den;
    current_mA = (v_diff_scaled * (int64_t)p_ctx->cal.current_scale_num) / denom;

    return (int32_t)current_mA;
}

/**
 * @brief     Convert a raw VBUS ADC count to DC bus voltage in millivolts.
 * @param[in] p_ctx  Pointer to the Sense instance handle.
 * @param[in] raw    Raw unsigned ADC count.
 * @return    DC bus voltage in millivolts, or 0 if @p p_ctx is invalid.
 */
uint32_t Sense_RawToVbus_mV(const Sense_t *p_ctx, uint16_t raw)
{
    uint64_t num;
    uint64_t den;

    if ((p_ctx == NULL) ||
        (p_ctx->cal.adc_counts_max == 0U) ||
        (p_ctx->cal.vbus_div_den == 0U) ||
        (p_ctx->cal.vadc_ref_mV <= 0))
    {
        return 0U;
    }

    /* Combine divider ratio before single division to preserve integer precision. */
    num = (uint64_t)raw *
          (uint64_t)p_ctx->cal.vadc_ref_mV *
          (uint64_t)p_ctx->cal.vbus_div_num;
    den = (uint64_t)p_ctx->cal.adc_counts_max *
          (uint64_t)p_ctx->cal.vbus_div_den;

    return (uint32_t)(num / den);
}
