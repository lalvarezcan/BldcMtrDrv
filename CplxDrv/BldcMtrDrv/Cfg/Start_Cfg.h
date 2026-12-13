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
#ifndef START_CFG_SKIP_IPD
#define START_CFG_SKIP_IPD                  (0U)    /**< 1 = skip IPD, go straight to Align */
#endif
#ifndef START_CFG_SKIP_ALIGN
#define START_CFG_SKIP_ALIGN                (0U)    /**< 1 = skip Align, go straight to Open-Loop (bldc-legacy default) */
#endif
#ifndef CTN_CFG_LEGACY_XOR_LEVEL_MODE
#define CTN_CFG_LEGACY_XOR_LEVEL_MODE       (0U)    /**< 1 = bldc-legacy 16 kHz debounced XOR level ZC + 5.33ms/800us timer */
#endif
#define IPD_CFG_PULSE_DUTY                  (150U)  /**< 15.0% diagnostic pulse    */
#define IPD_CFG_PULSE_US                    (150U)  /**< Pulse width in us         */
#define IPD_CFG_SETTLE_US                   (300U)  /**< Decay settle time in us   */
#define IPD_CFG_MIN_PEAK_MA                 (500)   /**< Min peak current to trust */
#define IPD_CFG_MIN_CONTRAST_MA             (200)   /**< Min delta (max - 2nd max) */

/* --------------------------------------------------------------------------
 * State 2: Forced Alignment (fallback when Inductance Sense is inconclusive)
 * -------------------------------------------------------------------------- */
#define ALIGN_CFG_MODE_FIXED                (0U)    /**< Always align to fixed sec */
#define ALIGN_CFG_RANDOM_SEED               (1U)
#define ALIGN_CFG_MODE_RANDOM               (1U)    /**< Pseudo-random sector 0..5 */
#define ALIGN_CFG_DEFAULT_MODE              (ALIGN_CFG_MODE_FIXED)
#define ALIGN_CFG_FIXED_SECTOR              (0U)    /**< Default known sector 0..5 */
#ifndef ALIGN_CFG_DUTY
#define ALIGN_CFG_DUTY                      (100U)  /**< 10.0% alignment duty      */
#endif
#ifndef ALIGN_CFG_DURATION_MS
#define ALIGN_CFG_DURATION_MS               (150U)  /**< Alignment hold duration   */
#endif

/* --------------------------------------------------------------------------
 * State 3: Open-Loop Ramp & Closed-Loop Zero-Crossing Handoff
 * -------------------------------------------------------------------------- */
#ifndef START_CFG_DUTY_START
#define START_CFG_DUTY_START                (100U)  /**< 10.0% initial ramp duty   */
#endif
#ifndef START_CFG_DUTY_MAX
#define START_CFG_DUTY_MAX                  (250U)  /**< 25.0% max open-loop duty  */
#endif
#ifndef START_CFG_DUTY_STEP
#define START_CFG_DUTY_STEP                 (5U)    /**< +0.5% per forced step     */
#endif

#ifndef START_CFG_DWELL_INIT_US
#define START_CFG_DWELL_INIT_US             (5000U) /**< Initial sector dwell (us) */
#endif
#ifndef START_CFG_DWELL_MIN_US
#define START_CFG_DWELL_MIN_US              (600U)  /**< Minimum sector dwell (us) */
#endif
#ifndef START_CFG_DWELL_STEP_US
#define START_CFG_DWELL_STEP_US             (100U)  /**< Dwell decrease per step   */
#endif

/** Consecutive valid ZCs required to enter RUNNING (state 4). In 3-pin SW_XOR
 *  mode these are consecutive ZC-driven commutations (any forced step resets). */
#ifndef START_CFG_ZC_HANDOFF_COUNT
#define START_CFG_ZC_HANDOFF_COUNT          (6U)
#endif

/** Minimum estimated mechanical speed (RPM) required for closed-loop handoff. */
#ifndef START_CFG_HANDOFF_MIN_RPM
#define START_CFG_HANDOFF_MIN_RPM           (200U)
#endif

/* --------------------------------------------------------------------------
 * ZC-synchronized open loop (3-pin SW_XOR mode)
 *   1 = ZC-synchronized open-loop stepping (schedules next comm on first ZC).
 *   0 = Symmetric blind open-loop dwell ramp (validates strict 4->6->2->3->1->5
 *       sequence for handoff; immune to static c_float=0 false triggers at 0 RPM).
 * -------------------------------------------------------------------------- */
#ifndef START_CFG_ZC_SYNC_OPEN_LOOP
#define START_CFG_ZC_SYNC_OPEN_LOOP         (1U)
#endif
/** Demag/commutation blanking as a Q15 fraction of the last step (0.25 = 8192). */
#ifndef START_CFG_ZC_BLANK_FRAC_Q15
#define START_CFG_ZC_BLANK_FRAC_Q15         (8192)
#endif
/** Minimum open-loop blanking window (us). */
#ifndef START_CFG_ZC_BLANK_MIN_US
#define START_CFG_ZC_BLANK_MIN_US           (100U)
#endif
/** Delay to commutation after the FIRST ZC of a chain, as a Q15 fraction of the
 *  time elapsed since the last commutation (0.5 = 16384, i.e. commutate early).
 *  Later ZCs use the measured sector period and the configured phase advance. */
#ifndef START_CFG_FIRST_ZC_DELAY_FRAC_Q15
#define START_CFG_FIRST_ZC_DELAY_FRAC_Q15   (16384)
#endif

/* --------------------------------------------------------------------------
 * Startup current limits (cycle-by-cycle integral limiter, 0 = disabled)
 * -------------------------------------------------------------------------- */
#ifndef ALIGN_CFG_CURRENT_LIMIT_MA
#define ALIGN_CFG_CURRENT_LIMIT_MA          (6000)  /**< 6.0 A during alignment    */
#endif
#ifndef START_CFG_CURRENT_LIMIT_MA
#define START_CFG_CURRENT_LIMIT_MA          (8000)  /**< 8.0 A during open loop    */
#endif

#endif /* CFG_START_CFG_H */
