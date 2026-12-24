/**
 * @file    Cfg/Motor_Cfg.h
 * @brief   Pure sensorless BLDC motor, phase-advance, stall, and protection
 *          configuration parameters.
 *          Hardware-agnostic: integer/Q15-only, zero MCU or SBC symbols.
 */

#ifndef CFG_MOTOR_CFG_H
#define CFG_MOTOR_CFG_H

#include <stdint.h>

/* --------------------------------------------------------------------------
 * Motor electromechanical parameters — Maxon EC-i 40 (P/N 339243, 18 V, 70 W)
 * -------------------------------------------------------------------------- */
#define MOTOR_CFG_POLE_PAIRS                (7U)     /**< EC-i 40: 7 pole pairs */
#define MOTOR_CFG_RATED_RPM                 (8400U)  /**< Nominal speed @ 18 V  */
/* Supported PWM carrier frequency options (Hz) */
#define MOTOR_CFG_PWM_FREQ_16KHZ_HZ         (16000U)
#define MOTOR_CFG_PWM_FREQ_20KHZ_HZ         (20000U)
#define MOTOR_CFG_PWM_FREQ_24KHZ_HZ         (24000U)

#ifndef MOTOR_CFG_PWM_FREQ_HZ
#define MOTOR_CFG_PWM_FREQ_HZ               MOTOR_CFG_PWM_FREQ_16KHZ_HZ /**< PWM / ADC rate (Hz) */
#endif

#if ((MOTOR_CFG_PWM_FREQ_HZ != MOTOR_CFG_PWM_FREQ_16KHZ_HZ) && \
     (MOTOR_CFG_PWM_FREQ_HZ != MOTOR_CFG_PWM_FREQ_20KHZ_HZ) && \
     (MOTOR_CFG_PWM_FREQ_HZ != MOTOR_CFG_PWM_FREQ_24KHZ_HZ))
#error "MOTOR_CFG_PWM_FREQ_HZ must be 16000U, 20000U, or 24000U"
#endif

/* Adaptive low-RPM PWM frequency gear-shift (active when MOTOR_CFG_PWM_FREQ_HZ > 16 kHz):
 *   - Startup / Standstill / speed <= SHIFT_DN_RPM -> 16 kHz (wide HS-ON pulse for CSA)
 *   - RUNNING and speed >= SHIFT_UP_RPM            -> MOTOR_CFG_PWM_FREQ_HZ (20 or 24 kHz) */
#ifndef MOTOR_CFG_PWM_SHIFT_UP_RPM
#define MOTOR_CFG_PWM_SHIFT_UP_RPM          (800U)
#endif
#ifndef MOTOR_CFG_PWM_SHIFT_DN_RPM
#define MOTOR_CFG_PWM_SHIFT_DN_RPM          (700U)
#endif
#define MOTOR_CFG_PWM_DEAD_TIME_NS          (250U)   /**< Complementary DT (ns) */
#define MOTOR_CFG_DEFAULT_PWM_MODE          (HAL_PWM_MODE_6PWM)

/* Default virtual XOR BEMF source:
 *   0U = CTN_BEMF_SRC_COMPARATOR (real HW/3-pin comparators via HAL GPIO)
 *   1U = CTN_BEMF_SRC_OBSERVER   (Core/BemfObs software observer sCmp)    */
#ifndef MOTOR_CFG_BEMF_SRC_DEFAULT
#define MOTOR_CFG_BEMF_SRC_DEFAULT          (0U)
#endif

/* Q15 IIR smoothing factor for sector tick period (alpha = 0.875 -> 28672) */
#define MOTOR_CFG_PERIOD_IIR_ALPHA_Q15      (28672)

/* --------------------------------------------------------------------------
 * Comparator phase-shift compensation & BEMF XOR blanking (Q15 / 0.1 deg)
 *   - Comparator phase shift range: 0.0 deg .. 30.0 deg electrical (0..300).
 *   - Commutation delay = (30.0 deg - phaseAdvance) converted to CPU ticks.
 * -------------------------------------------------------------------------- */
#define MOTOR_CFG_PHASE_ADV_MAX_DEG_X10     (300U)   /**< 30.0 electrical deg */
#ifndef MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10
#define MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10 (0U)     /**< 0.0 deg default     */
#endif

/** Demagnetization blanking fraction of a 60 deg sector in Q15 (0.15 = 4915). */
#define MOTOR_CFG_ZC_BLANKING_FRAC_Q15      (4915)

/** Minimum blanking window in microseconds regardless of speed. */
#define MOTOR_CFG_ZC_BLANKING_MIN_US        (25U)

/* --------------------------------------------------------------------------
 * Duty thresholds (0..1000 scale, 0.1% resolution)
 *   - Duty < 20 (< 2.0%) is considered stop command and resets STALL -> STANDSTILL.
 * -------------------------------------------------------------------------- */
#define MOTOR_CFG_STALL_RESET_DUTY          (20U)    /**< 2.0% threshold      */
#define MOTOR_CFG_MIN_RUN_DUTY              (20U)    /**< 2.0% start trigger  */

/* --------------------------------------------------------------------------
 * Stall detection (RUNNING -> STALL)
 *   Triggered if no valid ZC occurs within STALL_TIMEOUT_MS or after
 *   STALL_MISS_COUNT consecutive missed sector periods.
 * -------------------------------------------------------------------------- */
#define MOTOR_CFG_STALL_TIMEOUT_MS          (250U)
#ifndef MOTOR_CFG_STALL_MISS_COUNT
#define MOTOR_CFG_STALL_MISS_COUNT          (6U)
#endif

/* --------------------------------------------------------------------------
 * Electrical protection thresholds (Operating DC Bus: 13.5 V .. 24.0 V)
 * -------------------------------------------------------------------------- */
#define MOTOR_CFG_VBUS_NOM_MV               (18000U) /**< Nominal bus (18.0 V)  */
#define MOTOR_CFG_VBUS_MIN_OP_MV            (13500U) /**< Min operating (13.5 V)*/
#define MOTOR_CFG_VBUS_MAX_OP_MV            (24000U) /**< Max operating (24.0 V)*/
#define MOTOR_CFG_VBUS_OV_THRESH_MV         (26000U) /**< Over-voltage (26.0 V) */
#define MOTOR_CFG_VBUS_UV_THRESH_MV         (12000U) /**< Under-voltage (12.0 V)*/
#ifndef MOTOR_CFG_OC_THRESH_MA
#define MOTOR_CFG_OC_THRESH_MA              (15000)  /**< Overcurrent (15.0 A)  */
#endif

/* --------------------------------------------------------------------------
 * Cycle-by-cycle integral current limiter (evaluated on every 16 kHz ADC EOC)
 *   Above the limit the applied duty drops by STEP_DOWN per sample; below it
 *   the applied duty climbs back toward the commanded duty by STEP_UP per
 *   sample (1 permille/sample = 1.6 %/ms at 16 kHz, also acting as a slew limit).
 * -------------------------------------------------------------------------- */
#ifndef MOTOR_CFG_RUN_CURRENT_LIMIT_MA
#define MOTOR_CFG_RUN_CURRENT_LIMIT_MA      (12000)  /**< 12.0 A in RUNNING     */
#endif
/* Speed-scheduled low-RPM torque/current envelope (active in RUNNING):
 *   - speed <= LOW_RPM_ILIM_START_RPM -> LOW_RPM_CURRENT_LIMIT_MA
 *   - linearly interpolated up to RUN_CURRENT_LIMIT_MA at LOW_RPM_ILIM_END_RPM */
#ifndef MOTOR_CFG_LOW_RPM_CURRENT_LIMIT_MA
#define MOTOR_CFG_LOW_RPM_CURRENT_LIMIT_MA  MOTOR_CFG_RUN_CURRENT_LIMIT_MA
#endif
#ifndef MOTOR_CFG_LOW_RPM_ILIM_START_RPM
#define MOTOR_CFG_LOW_RPM_ILIM_START_RPM    (1000U)
#endif
#ifndef MOTOR_CFG_LOW_RPM_ILIM_END_RPM
#define MOTOR_CFG_LOW_RPM_ILIM_END_RPM      (2500U)
#endif
#ifndef MOTOR_CFG_ILIM_STEP_UP_PERMILLE
#define MOTOR_CFG_ILIM_STEP_UP_PERMILLE     (1U)
#endif
#ifndef MOTOR_CFG_ILIM_STEP_DOWN_PERMILLE
#define MOTOR_CFG_ILIM_STEP_DOWN_PERMILLE   (8U)
#endif

/* --------------------------------------------------------------------------
 * Startup & coast-to-stop timeouts
 * -------------------------------------------------------------------------- */
#ifndef MOTOR_CFG_START_TIMEOUT_MS
#define MOTOR_CFG_START_TIMEOUT_MS          (2000U)
#endif
#define MOTOR_CFG_COAST_STOP_RPM            (50U)

/* --------------------------------------------------------------------------
 * Generic fault bitmasks (uint16_t, silicon-independent)
 * -------------------------------------------------------------------------- */
#define MTR_FAULT_NONE                      (0U)
#define MTR_FAULT_OVERCURRENT               (1U << 0U)  /**< Fast ISR / main OC trip        */
#define MTR_FAULT_STALL                     (1U << 1U)  /**< Loss of ZC sync / rotor stall  */
#define MTR_FAULT_IPD_INCONCLUSIVE          (1U << 2U)  /**< IPD fell back to forced Align  */
#define MTR_FAULT_GATEDRV_INIT              (1U << 3U)  /**< Gate-driver / SBC init failure */
#define MTR_FAULT_GATEDRV_HW                (1U << 4U)  /**< External gate-driver fault IRQ */
#define MTR_FAULT_VBUS_OV                   (1U << 5U)  /**< Bus over-voltage               */
#define MTR_FAULT_VBUS_UV                   (1U << 6U)  /**< Bus under-voltage              */
#define MTR_FAULT_OTWARN                    (1U << 7U)  /**< Over-temperature warning       */
#define MTR_FAULT_START_TIMEOUT             (1U << 8U)  /**< Open-loop ZC lock timeout      */

#endif /* CFG_MOTOR_CFG_H */
