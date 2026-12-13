/**
 * @file    Os/Os.h
 * @brief   Portable cooperative periodic OS task scheduler (1 ms, 2 ms, 5 ms,
 *          10 ms) backed by each MCU's dedicated 1 ms timer / OSTM resource via
 *          Interfaces/BldcMtrDrv_Hal_tmr.h. Zero MCU- or SBC-specific headers.
 *
 * Task allocation:
 *  - 1 ms  (OS_TASK_1MS)  : BLDC motor state machine (R_BldcMtrDrv_Cyclic_1ms)
 *  - 2 ms  (OS_TASK_2MS)  : Reserved periodic slot + optional user hook
 *  - 5 ms  (OS_TASK_5MS)  : Reserved periodic slot + optional user hook
 *  - 10 ms (OS_TASK_10MS) : TLE9563 / GateDrv cyclic task (R_BldcMtrDrv_Cyclic_10ms)
 */

#ifndef OS_OS_H
#define OS_OS_H

#include "BldcMtrDrv_Hal_types.h"

/** Periodic OS task identifiers (dispatched in priority order: 1 -> 2 -> 5 -> 10 ms). */
typedef enum
{
    OS_TASK_1MS = 0U,
    OS_TASK_2MS = 1U,
    OS_TASK_5MS = 2U,
    OS_TASK_10MS = 3U,
    OS_TASK_COUNT = 4U
} Os_TaskId_t;

/** Optional hook callback executed inside a periodic OS task or fast loop. */
typedef void (*Os_Hook_t)(void);

/** Runtime scheduler telemetry counters. */
typedef struct
{
    uint32_t tick_ms;
    uint32_t run_cnt[OS_TASK_COUNT];
    uint32_t overrun_cnt[OS_TASK_COUNT];
} Os_Stats_t;

/**
 * @brief  Reset OS tick counters, pending flags, and statistics.
 *         Preserves any hooks registered before Os_Init() if clear_hooks == 0,
 *         or clears all hooks when called fresh at boot.
 */
void Os_Init(void);

/**
 * @brief  Start the MCU's 1 ms OS timer / OSTM resource (SysTick on RA4M1,
 *         OSTM2 on RH850/F1K, virtual 1 ms tick on Host Sim).
 */
Hal_Status_t Os_Start(void);

/** Stop the 1 ms OS timer / OSTM resource safely. */
void Os_Stop(void);

/**
 * @brief  Register an optional application/board hook for a periodic task
 *         (1 ms, 2 ms, 5 ms, or 10 ms). Pass NULL to unregister.
 */
void Os_RegisterTaskHook(Os_TaskId_t task_id, Os_Hook_t hook);

/**
 * @brief  Register an optional sub-millisecond fast hook called every
 *         period_us microseconds inside Os_Run() (e.g. 50 us FastStep).
 */
void Os_RegisterFastHook(Os_Hook_t hook, uint32_t period_us);

/**
 * @brief  1 ms OS tick ISR handler. Invoked automatically by the MCU timer /
 *         OSTM interrupt registered via BldcMtrDrv_Hal_Tmr_StartOsTick1ms().
 */
void Os_TickIsr_1ms(void);

/**
 * @brief  Non-blocking cooperative scheduler step: dispatches any pending
 *         1 ms, 2 ms, 5 ms, and 10 ms tasks in deterministic priority order.
 *         Returns bitmask of tasks executed in this call (bit N == task N).
 */
uint8_t Os_RunSchedulerStep(void);

/**
 * @brief  Blocking embedded super-loop: runs optional fast sub-ms hook and
 *         continuously dispatches pending periodic OS tasks. Never returns.
 */
void Os_Run(void);

/** Read monotonic 1 ms OS tick counter. */
uint32_t Os_GetTickMs(void);

/** Snapshot scheduler run and overrun counters safely. */
void Os_GetStats(Os_Stats_t *p_out);

#endif /* OS_OS_H */
