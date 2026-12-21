/**
 * @file    Cfg/BemfObs_Cfg.h
 * @brief   Compile-time options for the hardware-agnostic Core/BemfObs module.
 *          Motor, PWM, and commutation-table parameters live in BemfObs_Cfg.c.
 */

#ifndef CFG_BEMFOBS_CFG_H
#define CFG_BEMFOBS_CFG_H

/* 1: take uint8/sint32/boolean/TRUE/FALSE from AUTOSAR Std_Types.h.
 * 0: BemfObs_Types.h maps them onto ISO C99 <stdint.h>. */
#ifndef BEMFOBS_USE_STD_TYPES
#define BEMFOBS_USE_STD_TYPES      (0)
#endif

/* 1: BemfObs_Init/Step validate pointer arguments and fixed-point config ranges. */
#ifndef BEMFOBS_DEV_ERROR_DETECT
#define BEMFOBS_DEV_ERROR_DETECT   (1)
#endif

/* Blanking look-up table dimensions (used only when validMode == BEMFOBS_VALID_LUT). */
#define BEMFOBS_LUT_ND             (4)
#define BEMFOBS_LUT_NI             (4)

/* Monotone cubic Hermite (PCHIP) spline LUT for speed-scheduled observer
 * commutation advance (used when obs_advance_deg_x10 == 0):
 * 28 knots from 600..3300 RPM in 100 RPM steps (0.1 deg units), O(1) lookup
 * with linear sub-knot interpolation. */
#define BEMFOBS_ADV_LUT_RPM_MIN    (600U)
#define BEMFOBS_ADV_LUT_RPM_STEP   (100U)
#define BEMFOBS_ADV_LUT_LEN        (28U)   /* 600 + 27*100 = 3300 RPM */

#endif /* CFG_BEMFOBS_CFG_H */
