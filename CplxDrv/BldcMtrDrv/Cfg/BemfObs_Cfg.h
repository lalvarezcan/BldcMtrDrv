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

/* Monotone cubic Hermite (PCHIP) residual advance LUT indexed by electrical speed
 * (eRPM = mech_rpm * pole_pairs) so it is pole-pair agnostic across motors.
 * Fixed pipeline latency (~81.25 us) is compensated in time via BEMFOBS_CFG_ZCCOMP_Q15;
 * this LUT provides the small residual phase offset (3.9..5.3 deg) across 70..385 Hz_e
 * when obs_advance_deg_x10 == 0 (28 knots, O(1) lookup + linear sub-knot interpolation). */
#define BEMFOBS_ADV_LUT_ERPM_MIN   (4200U)  /*  70.0 Hz_e (600 RPM @ 7pp)  */
#define BEMFOBS_ADV_LUT_ERPM_STEP  (700U)   /*  11.67 Hz_e per knot        */
#define BEMFOBS_ADV_LUT_LEN        (28U)    /* 4200 + 27*700 = 23100 eRPM  */

#endif /* CFG_BEMFOBS_CFG_H */
