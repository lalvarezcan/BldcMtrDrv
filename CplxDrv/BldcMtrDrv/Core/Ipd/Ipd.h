/**
 * @file    Core/Ipd/Ipd.h
 * @brief   Initial Position Detection (State 1: Inductance Sense) and
 *          Forced Alignment (State 2: Fixed or Pseudo-Random Sector Align).
 *          Pure integer/Q15 ISO C99, handle-based, zero hardware headers.
 */

#ifndef CORE_IPD_H
#define CORE_IPD_H

#include "BldcMtrDrv_Hal_types.h"
#include "Ctn.h"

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

/**
 * @brief         Initialize the Inductance Sense (IPD) sequence and launch pulse 0.
 * @param[out]    p_ctx  Pointer to the IPD instance handle.
 * @param[in,out] p_ctn  Pointer to the commutation module used to energize test vectors.
 * @return        HAL_OK on success, or HAL_ERR_PARAM if @p p_ctx or @p p_ctn is NULL.
 */
Hal_Status_t Ipd_Init(Ipd_t *p_ctx, Ctn_t *p_ctn);

/**
 * @brief         Advance the 6-vector Inductance Sense pulse/settle sequence.
 * @param[in,out] p_ctx         Pointer to the IPD instance handle.
 * @param[out]    p_sector_out  Optional pointer receiving detected sector (0..5) on IPD_RESULT_OK.
 * @return        IPD_RESULT_BUSY while pulsing/settling, IPD_RESULT_OK on sufficient saliency
 *                contrast, or IPD_RESULT_FAIL on inconclusive contrast or invalid handle.
 */
Ipd_Result_t Ipd_Step(Ipd_t *p_ctx, uint8_t *p_sector_out);

/**
 * @brief         Initialize Forced Alignment to either a fixed sector or a
 *                pseudo-random sector (0..5) selected via xorshift32.
 * @param[in,out] p_ctx         Pointer to the Align instance handle (preserves PRNG state).
 * @param[in,out] p_ctn         Pointer to the commutation module used to energize the sector.
 * @param[in]     align_mode    ALIGN_CFG_MODE_FIXED or ALIGN_CFG_MODE_RANDOM.
 * @param[in]     fixed_sector  Known sector (0..5) used when @p align_mode is fixed.
 * @return        HAL_OK on success, or HAL_ERR_PARAM if @p p_ctx or @p p_ctn is NULL.
 */
Hal_Status_t Align_Init(Align_t *p_ctx,
                        Ctn_t *p_ctn,
                        uint8_t align_mode,
                        uint8_t fixed_sector);

/**
 * @brief      Step the Forced Alignment hold timer.
 * @param[in]  p_ctx         Pointer to the Align instance handle.
 * @param[out] p_sector_out  Optional pointer receiving aligned sector (0..5) when returning 1.
 * @return     0 while holding (or if @p p_ctx is NULL); 1 when alignment duration has elapsed.
 */
uint8_t Align_Step(Align_t *p_ctx, uint8_t *p_sector_out);

#endif /* CORE_IPD_H */
