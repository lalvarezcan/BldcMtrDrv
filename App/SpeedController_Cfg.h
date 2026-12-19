/**
 * @file    App/SpeedController_Cfg.h
 * @brief   Compile-time configuration for the Q15 mechanical speed PI controller
 *          (App/SpeedController.c). Pure integer / Q15 macros, zero float.
 */

#ifndef APP_SPEEDCONTROLLER_CFG_H
#define APP_SPEEDCONTROLLER_CFG_H

#include <stdint.h>

/* --------------------------------------------------------------------------
 * Mechanical Speed & Duty Output Limits
 * -------------------------------------------------------------------------- */
#define SPEEDCTRL_MAX_RPM               (8000U)  /**< Max target speed [RPM]        */
#define SPEEDCTRL_DUTY_MIN              (0U)     /**< 0.0% duty (0..1000 scale)     */
#define SPEEDCTRL_DUTY_MAX              (1000U)  /**< 100.0% duty (0.1% resolution) */

/** Minimum active duty while closed-loop RUNNING (keeps Mtr FSM above stop threshold). */
#define SPEEDCTRL_RUN_DUTY_MIN          (20U)    /**< 2.0% minimum active run duty  */

/** Safe startup duty bounds applied during IPD / Align / Open-Loop before RUNNING. */
#define SPEEDCTRL_START_DUTY_MIN        (200U)   /**< 20.0% minimum startup duty    */
#define SPEEDCTRL_START_DUTY_MAX        (250U)   /**< 25.0% maximum startup duty    */

/* --------------------------------------------------------------------------
 * Periodic Execution Rate & Default Q15 PI Gains
 *   Normalized units:
 *     - Speed error e_q15 = ((target_rpm - meas_rpm) / SPEEDCTRL_MAX_RPM) * 32768
 *     - Output u_q15 in [0, 32768] maps linearly to duty [0, 1000] permille
 *   Sample period: Ts = 5 ms (200 Hz, scheduled in Os_Task_5ms via Rte_Task_5ms)
 * -------------------------------------------------------------------------- */
/** Nominal controller execution period in milliseconds (matches Os_Task_5ms). */
#define SPEEDCTRL_SAMPLE_PERIOD_MS      (5U)

/**
 * @brief  Default proportional gain Kp in Q15 (overrideable via compiler -D flag).
 *         2.10 * 32768 = 68813 (preserves phase margin against BEMF IIR lag).
 */
#ifndef SPEEDCTRL_KP_Q15_DEFAULT
#define SPEEDCTRL_KP_Q15_DEFAULT        (68813)
#endif

/**
 * @brief  Default discrete integral gain Ki * Ts in Q15 (overrideable via compiler -D flag).
 *         (9.6 s^-1 * 0.005 s) * 32768 = 1573 (2x faster dominant pole).
 */
#ifndef SPEEDCTRL_KI_TS_Q15_DEFAULT
#define SPEEDCTRL_KI_TS_Q15_DEFAULT     (1573)
#endif

#endif /* APP_SPEEDCONTROLLER_CFG_H */
