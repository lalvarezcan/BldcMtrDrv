/**
 * @file    Core/Sense/Sense.h
 * @brief   Hardware- and SBC-agnostic analog sensing conversion module.
 *          Converts raw ADC counts to signed phase current (mA) and DC bus
 *          voltage (mV) using a generic linear integer calibration model.
 *          All arithmetic is integer-only; floating-point is forbidden.
 */

#ifndef CORE_SENSE_H
#define CORE_SENSE_H

#include "BldcMtrDrv_Hal_types.h"

/** Sense module instance handle (supports multiple motors / sensors). */
typedef struct
{
    Sense_Cal_t cal;
} Sense_t;

/**
 * @brief      Initialize a Sense instance with board/driver calibration data.
 * @param[out] p_ctx  Pointer to the Sense instance handle to initialize.
 * @param[in]  p_cal  Pointer to the linear integer calibration structure.
 * @return     HAL_OK on success, or HAL_ERR_PARAM if pointers are NULL or divisors are zero.
 */
Hal_Status_t Sense_Init(Sense_t *p_ctx, const Sense_Cal_t *p_cal);

/**
 * @brief         Atomically update calibration parameters (e.g. after a runtime CSA
 *                gain or direction change via GateDrv_If_t).
 * @param[in,out] p_ctx  Pointer to the Sense instance handle.
 * @param[in]     p_cal  Pointer to the new calibration parameters.
 * @return        HAL_OK on success, or HAL_ERR_PARAM if pointers are NULL or divisors are zero.
 */
Hal_Status_t Sense_UpdateCal(Sense_t *p_ctx, const Sense_Cal_t *p_cal);

/**
 * @brief     Convert a raw current-sense ADC count to signed phase current in milliamps.
 *            ISR-safe, pure 64-bit integer arithmetic.
 * @param[in] p_ctx  Pointer to the Sense instance handle.
 * @param[in] raw    Raw unsigned ADC count.
 * @return    Signed phase current in milliamps, or 0 if @p p_ctx is invalid.
 */
int32_t Sense_RawToCurrent_mA(const Sense_t *p_ctx, uint16_t raw);

/**
 * @brief     Convert a raw VBUS ADC count to DC bus voltage in millivolts.
 *            ISR-safe, pure 64-bit integer arithmetic.
 * @param[in] p_ctx  Pointer to the Sense instance handle.
 * @param[in] raw    Raw unsigned ADC count.
 * @return    DC bus voltage in millivolts, or 0 if @p p_ctx is invalid.
 */
uint32_t Sense_RawToVbus_mV(const Sense_t *p_ctx, uint16_t raw);

#endif /* CORE_SENSE_H */
