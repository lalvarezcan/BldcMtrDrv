/**
 * @file    Core/Sense/Sense.c
 * @brief   Hardware- and SBC-agnostic analog sensing conversion implementation.
 */

#include "Sense.h"
#include "BldcMtrDrv_Hal_irq.h"
#include <stddef.h>

Hal_Status_t Sense_Init(Sense_t *p_ctx, const Sense_Cal_t *p_cal)
{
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

    p_ctx->cal = *p_cal;
    return HAL_OK;
}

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

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->cal = *p_cal;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    return HAL_OK;
}

int32_t Sense_RawToCurrent_mA(const Sense_t *p_ctx, uint16_t raw)
{
    int64_t v_out_mV;
    int64_t v_diff_mV;
    int64_t current_mA;

    if ((p_ctx == NULL) ||
        (p_ctx->cal.adc_counts_max == 0U) ||
        (p_ctx->cal.current_scale_den == 0))
    {
        return 0;
    }

    /* Step 1: raw count -> sensor output voltage in mV */
    v_out_mV = ((int64_t)raw * (int64_t)p_ctx->cal.vadc_ref_mV) /
               (int64_t)p_ctx->cal.adc_counts_max;

    /* Step 2: subtract zero-current bias and offset */
    v_diff_mV = v_out_mV -
                (int64_t)p_ctx->cal.current_vref_mV -
                (int64_t)p_ctx->cal.current_vos_mV;

    /* Step 3: scale differential voltage to milliamps */
    current_mA = (v_diff_mV * (int64_t)p_ctx->cal.current_scale_num) /
                 (int64_t)p_ctx->cal.current_scale_den;

    return (int32_t)current_mA;
}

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

    num = (uint64_t)raw *
          (uint64_t)p_ctx->cal.vadc_ref_mV *
          (uint64_t)p_ctx->cal.vbus_div_num;
    den = (uint64_t)p_ctx->cal.adc_counts_max *
          (uint64_t)p_ctx->cal.vbus_div_den;

    return (uint32_t)(num / den);
}
