/**
 * @file    Core/Strt/Strt.h
 * @brief   State 3: Open-loop sensorless startup & BEMF zero-crossing handoff.
 *          Starts from the known rotor sector established by Inductance Sense
 *          (State 1) or Forced Alignment (State 2).
 *
 *          - 3-pin SW_XOR mode (ZC-synchronized): every accepted floating-phase
 *            ZC schedules the next commutation (see Ctn_StartupBegin), so the
 *            rotor drives the commutation from the very first detectable ZC.
 *            The dwell ramp is only a fallback when no ZC shows up in time.
 *            Handoff to RUNNING after START_CFG_ZC_HANDOFF_COUNT consecutive
 *            ZC-driven steps.
 *          - 1-pin HW_XOR mode (no floating-phase information): blind dwell
 *            ramp with ZC counting, as before.
 */

#ifndef CORE_STRT_H
#define CORE_STRT_H

#include "../../Interfaces/hal_types.h"
#include "../Ctn/Ctn.h"

/** Open-loop startup instance handle. */
typedef struct
{
    Ctn_t          *p_ctn;
    Ctn_Direction_t direction;
    uint8_t         sector;          /**< Initial (aligned / IPD) sector 0..5     */
    uint8_t         zc_sync;         /**< 1 = ZC-synchronized mode (3-pin SW_XOR) */
    uint8_t         ramp_sector;     /**< Forced sector (blind ramp mode only)    */
    uint16_t        duty;
    uint32_t        dwell_us;        /**< Fallback dwell, ramps down on forced steps */
    uint32_t        last_step_us;    /**< Blind ramp mode only                    */
    uint16_t        last_comm_count; /**< ZC-sync mode: duty ramp per commutation */
} Strt_t;

/**
 * @brief  Initialize open-loop startup from a known initial sector (0..5).
 */
Hal_Status_t Strt_Init(Strt_t *p_ctx,
                       Ctn_t *p_ctn,
                       uint8_t initial_sector,
                       Ctn_Direction_t dir);

/**
 * @brief  Execute one iteration of the open-loop startup.
 * @return 0 while starting; 1 when valid BEMF ZCs are locked for RUNNING handoff.
 */
uint8_t Strt_Step(Strt_t *p_ctx);

#endif /* CORE_STRT_H */
