/**
 * @file    Core/Ipd/Ipd.h
 * @brief   Initial Position Detection (State 1: Inductance Sense) and
 *          Forced Alignment (State 2: Fixed or Pseudo-Random Sector Align).
 *          Pure integer/Q15 ISO C99, handle-based, zero hardware headers.
 */

#ifndef CORE_IPD_H
#define CORE_IPD_H

#include "../../Interfaces/hal_types.h"
#include "../Ctn/Ctn.h"

/** Result of an Inductance Sense (IPD) step. */
typedef enum
{
    IPD_RESULT_BUSY = 0,  /**< Diagnostic pulse sequence still in progress */
    IPD_RESULT_OK   = 1,  /**< Valid initial rotor sector (0..5) detected  */
    IPD_RESULT_FAIL = 2   /**< Inconclusive contrast -> fall back to ALIGN */
} Ipd_Result_t;

/** Internal sub-phases of the IPD diagnostic pulse engine. */
typedef enum
{
    IPD_SUB_PULSE  = 0,
    IPD_SUB_SETTLE = 1
} Ipd_SubState_t;

/** Inductance Sense (State 1) instance handle. */
typedef struct
{
    Ctn_t         *p_ctn;
    Ipd_SubState_t sub_state;
    uint8_t        vector_idx;      /**< Current test vector 0..5          */
    uint32_t       phase_start_us;
    int32_t        peaks_mA[6];     /**< Peak current recorded per vector  */
    uint8_t        detected_sector;
} Ipd_t;

/** Forced Alignment (State 2) instance handle. */
typedef struct
{
    Ctn_t   *p_ctn;
    uint8_t  target_sector;  /**< Aligned sector (0..5)                   */
    uint32_t start_us;
    uint32_t prng_state;     /**< Xorshift32 state for random sector mode */
} Align_t;

/** Initialize Inductance Sense sequence (applies pulse on vector 0). */
Hal_Status_t Ipd_Init(Ipd_t *p_ctx, Ctn_t *p_ctn);

/**
 * @brief  Step the Inductance Sense sequence.
 * @param  p_sector_out  Receives detected sector (0..5) when IPD_RESULT_OK.
 */
Ipd_Result_t Ipd_Step(Ipd_t *p_ctx, uint8_t *p_sector_out);

/**
 * @brief  Initialize Forced Alignment to either a fixed sector or a
 *         pseudo-random sector (0..5) selected via xorshift32.
 * @param  align_mode    ALIGN_CFG_MODE_FIXED or ALIGN_CFG_MODE_RANDOM.
 * @param  fixed_sector  Known sector (0..5) used in fixed mode.
 */
Hal_Status_t Align_Init(Align_t *p_ctx,
                        Ctn_t *p_ctn,
                        uint8_t align_mode,
                        uint8_t fixed_sector);

/**
 * @brief  Step Forced Alignment hold timer.
 * @param  p_sector_out  Receives aligned sector (0..5) when returning 1.
 * @return 0 while holding; 1 when alignment duration has elapsed.
 */
uint8_t Align_Step(Align_t *p_ctx, uint8_t *p_sector_out);

#endif /* CORE_IPD_H */
