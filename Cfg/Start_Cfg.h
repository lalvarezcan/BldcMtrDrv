/**
 * @file    Cfg/Start_Cfg.h
 * @brief   Sensorless startup configuration:
 *          - State 1: Inductance Sense (IPD) pulse parameters
 *          - State 2: Forced Alignment (fixed or pseudo-random sector)
 *          - State 3: Open-loop ramp & BEMF zero-crossing handoff criteria
 *          Hardware-agnostic: integer/Q15-only, zero MCU or SBC symbols.
 */

#ifndef CFG_START_CFG_H
#define CFG_START_CFG_H

#include <stdint.h>

/* --------------------------------------------------------------------------
 * State 1: Inductance Sense (Initial Position Detection — IPD)
 * -------------------------------------------------------------------------- */
#define IPD_CFG_PULSE_DUTY                  (250U)  /**< 25.0% diagnostic pulse    */
#define IPD_CFG_PULSE_US                    (150U)  /**< Pulse width in us         */
#define IPD_CFG_SETTLE_US                   (300U)  /**< Decay settle time in us   */
#define IPD_CFG_MIN_PEAK_MA                 (500)   /**< Min peak current to trust */
#define IPD_CFG_MIN_CONTRAST_MA             (200)   /**< Min delta (max - 2nd max) */

/* --------------------------------------------------------------------------
 * State 2: Forced Alignment (fallback when Inductance Sense is inconclusive)
 * -------------------------------------------------------------------------- */
#define ALIGN_CFG_MODE_FIXED                (0U)    /**< Always align to fixed sec */
#define ALIGN_CFG_MODE_RANDOM               (1U)    /**< Pseudo-random sector 0..5 */
#define ALIGN_CFG_DEFAULT_MODE              (ALIGN_CFG_MODE_FIXED)
#define ALIGN_CFG_FIXED_SECTOR              (0U)    /**< Default known sector 0..5 */
#define ALIGN_CFG_DUTY                      (180U)  /**< 18.0% alignment duty      */
#define ALIGN_CFG_DURATION_MS               (150U)  /**< Alignment hold duration   */

/* --------------------------------------------------------------------------
 * State 3: Open-Loop Ramp & Closed-Loop Zero-Crossing Handoff
 * -------------------------------------------------------------------------- */
#define START_CFG_DUTY_START                (100U)  /**< 10.0% initial ramp duty   */
#define START_CFG_DUTY_MAX                  (350U)  /**< 35.0% max open-loop duty  */
#define START_CFG_DUTY_STEP                 (5U)    /**< +0.5% per forced step     */

#define START_CFG_DWELL_INIT_US             (5000U) /**< Initial sector dwell (us) */
#define START_CFG_DWELL_MIN_US              (600U)  /**< Minimum sector dwell (us) */
#define START_CFG_DWELL_STEP_US             (100U)  /**< Dwell decrease per step   */

/** Consecutive valid alternating ZC edges required to enter RUNNING (state 4). */
#define START_CFG_ZC_HANDOFF_COUNT          (6U)

/** Minimum estimated mechanical speed (RPM) required for closed-loop handoff. */
#define START_CFG_HANDOFF_MIN_RPM           (200U)

#endif /* CFG_START_CFG_H */
