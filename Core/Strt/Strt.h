/**
 * @file    Core/Strt/Strt.h
 * @brief   State 3: Open-loop sensorless acceleration ramp & BEMF zero-crossing
 *          handoff strategy.
 *          Starts from the known rotor sector established by Inductance Sense
 *          (State 1) or Forced Alignment (State 2) and transitions to RUNNING
 *          (State 4) once a sequence of valid alternating ZCs is locked.
 */

#ifndef CORE_STRT_H
#define CORE_STRT_H

#include "../../Interfaces/hal_types.h"
#include "../Ctn/Ctn.h"

/** Open-loop ramp instance handle. */
typedef struct
{
    Ctn_t          *p_ctn;
    Ctn_Direction_t direction;
    uint8_t         sector;
    uint16_t        duty;
    uint32_t        dwell_us;
    uint32_t        last_step_us;
} Strt_t;

/**
 * @brief  Initialize open-loop ramp from a known initial sector (0..5).
 */
Hal_Status_t Strt_Init(Strt_t *p_ctx,
                       Ctn_t *p_ctn,
                       uint8_t initial_sector,
                       Ctn_Direction_t dir);

/**
 * @brief  Execute one iteration of the open-loop ramp.
 * @return 0 while ramping; 1 when valid BEMF ZCs are locked for RUNNING handoff.
 */
uint8_t Strt_Step(Strt_t *p_ctx);

#endif /* CORE_STRT_H */
