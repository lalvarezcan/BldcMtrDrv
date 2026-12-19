/**
 * @file    Core/Math/Q15.h
 * @brief   Pure integer Q15 fixed-point arithmetic library (ISO C99).
 *          Floating-point (float/double) is strictly forbidden across the
 *          entire project; all fractional scaling, filtering, and electrical
 *          phase-advance calculations use Q15 (scale = 2^15 = 32768).
 */

#ifndef CORE_MATH_Q15_H
#define CORE_MATH_Q15_H

#include <stdint.h>

/** Signed Q15 type covering [-1.0, +0.999969] ([-32768, +32767]). */
typedef int16_t q15_t;

#define Q15_SHIFT           (15U)
#define Q15_SCALE           (32768L)   /**< Exact 1.0 in Q15 (2^15)         */
#define Q15_ONE             (32767)    /**< Max representable int16_t Q15   */
#define Q15_HALF            (16384)    /**< Exact 0.5 in Q15 (30 deg / 60 deg) */
#define Q15_ROUND           (16384LL)  /**< 0.5 LSB rounding bias (2^14)    */

/**
 * @brief     Convert an integer ratio (num / den) to signed Q15 fixed-point with rounding.
 * @param[in] num  Signed numerator.
 * @param[in] den  Signed denominator (returns 0 if 0).
 * @return    Rounded Q15 representation of (num * 32768) / den.
 */
static inline int32_t Q15_FromRatio(int32_t num, int32_t den)
{
    int64_t scaled;
    if (den == 0)
    {
        return 0;
    }
    scaled = (int64_t)num * (int64_t)Q15_SCALE;
    /* Symmetric half-away-from-zero rounding before integer truncation. */
    if (scaled >= 0)
    {
        return (int32_t)((scaled + ((int64_t)den / 2)) / (int64_t)den);
    }
    return (int32_t)((scaled - ((int64_t)den / 2)) / (int64_t)den);
}

/**
 * @brief     Multiply two Q15 signed fixed-point values with symmetric rounding.
 * @param[in] a_q15  First Q15 operand.
 * @param[in] b_q15  Second Q15 operand.
 * @return    Rounded Q15 product ((a_q15 * b_q15) >> 15).
 */
static inline int32_t Q15_Mul(int32_t a_q15, int32_t b_q15)
{
    int64_t prod = (int64_t)a_q15 * (int64_t)b_q15;
    /* Add/subtract 0.5 LSB (2^14) before shifting right by 15 bits. */
    if (prod >= 0)
    {
        return (int32_t)((prod + Q15_ROUND) >> Q15_SHIFT);
    }
    return (int32_t)((prod - Q15_ROUND) >> Q15_SHIFT);
}

/**
 * @brief     Multiply an unsigned 32-bit quantity (e.g. CPU ticks) by a non-negative Q15 fraction.
 * @param[in] val       Unsigned 32-bit input value.
 * @param[in] frac_q15  Non-negative Q15 fractional multiplier (<= 0 clamps output to 0).
 * @return    Rounded unsigned 32-bit product ((val * frac_q15 + 2^14) >> 15).
 */
static inline uint32_t Q15_MulU32(uint32_t val, int32_t frac_q15)
{
    uint64_t prod;
    if (frac_q15 <= 0)
    {
        return 0U;
    }
    /* Promote to 64-bit to prevent overflow when scaling high-frequency tick counts. */
    prod = (uint64_t)val * (uint64_t)(uint32_t)frac_q15;
    return (uint32_t)((prod + (uint64_t)Q15_ROUND) >> Q15_SHIFT);
}

/**
 * @brief     First-order Q15 IIR low-pass filter on unsigned 32-bit values:
 *            out = alpha * old_val + (1 - alpha) * new_val.
 * @param[in] old_val    Previous filtered value.
 * @param[in] new_val    Newly measured sample.
 * @param[in] alpha_q15  Smoothing weight in Q15 (0 = pass-through, 32768 = hold old_val).
 * @return    Updated filtered unsigned 32-bit value.
 */
static inline uint32_t Q15_IirFilterU32(uint32_t old_val,
                                        uint32_t new_val,
                                        int32_t alpha_q15)
{
    int32_t one_minus_alpha;
    if (alpha_q15 <= 0)
    {
        return new_val;
    }
    if (alpha_q15 >= Q15_SCALE)
    {
        return old_val;
    }
    one_minus_alpha = (int32_t)(Q15_SCALE - alpha_q15);
    return Q15_MulU32(old_val, alpha_q15) + Q15_MulU32(new_val, one_minus_alpha);
}

/**
 * @brief     Convert comparator phase advance (0..300 tenths of an electrical degree,
 *            i.e. 0.0 deg .. 30.0 deg) into the Q15 fraction of a 60 deg sector for
 *            the commutation countdown delay: (30.0 deg - phaseAdvance) / 60.0 deg.
 *
 * Examples:
 *   phase_adv_deg_x10 =   0 ( 0.0 deg) -> 16384 (0.5000 of 60 deg = 30.0 deg)
 *   phase_adv_deg_x10 = 150 (15.0 deg) ->  8192 (0.2500 of 60 deg = 15.0 deg)
 *   phase_adv_deg_x10 = 300 (30.0 deg) ->     0 (0.0000 of 60 deg =  0.0 deg)
 *
 * @param[in] phase_adv_deg_x10  Electrical phase advance in 0.1 deg units (0..300).
 * @return    Non-negative Q15 delay fraction (0..16384) of one 60-degree sector.
 */
static inline int32_t Q15_CommDelayFracFromAdvDegX10(uint16_t phase_adv_deg_x10)
{
    uint32_t delay_deg_x10;
    if (phase_adv_deg_x10 >= 300U)
    {
        return 0;
    }
    /* Compute (300 - adv) / 600 in Q15 with +300 half-divisor rounding bias. */
    delay_deg_x10 = (uint32_t)(300U - phase_adv_deg_x10);
    return (int32_t)(((uint64_t)delay_deg_x10 * (uint64_t)Q15_SCALE + 300ULL) / 600ULL);
}

#endif /* CORE_MATH_Q15_H */
