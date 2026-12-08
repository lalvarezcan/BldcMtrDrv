/**
 * @file    Core/Sense/Sense.h
 * @brief   Hardware- and SBC-agnostic analog sensing conversion module.
 *          Converts raw ADC counts to signed phase current (mA) and DC bus
 *          voltage (mV) using a generic linear integer calibration model.
 *          All arithmetic is integer-only; floating-point is forbidden.
 */

#ifndef CORE_SENSE_H
#define CORE_SENSE_H

#include "../../Interfaces/hal_types.h"

/** Sense module instance handle (supports multiple motors / sensors). */
typedef struct
{
    Sense_Cal_t cal;
} Sense_t;

/**
 * @brief  Initialize a Sense instance with board/driver calibration data.
 */
Hal_Status_t Sense_Init(Sense_t *p_ctx, const Sense_Cal_t *p_cal);

/**
 * @brief  Atomically update calibration parameters (e.g. after a runtime CSA
 *         gain or direction change via GateDrv_If_t).
 */
Hal_Status_t Sense_UpdateCal(Sense_t *p_ctx, const Sense_Cal_t *p_cal);

/**
 * @brief  Convert raw current-sense ADC count to signed current in milliamps.
 *         ISR-safe, integer-only.
 */
int32_t Sense_RawToCurrent_mA(const Sense_t *p_ctx, uint16_t raw);

/**
 * @brief  Convert raw VBUS ADC count to bus voltage in millivolts.
 *         ISR-safe, integer-only.
 */
uint32_t Sense_RawToVbus_mV(const Sense_t *p_ctx, uint16_t raw);

#endif /* CORE_SENSE_H */
