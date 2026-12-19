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
    uint32_t tick_ms;                       /**< Monotonic 1 ms tick count since Os_Init() */
    uint32_t run_cnt[OS_TASK_COUNT];        /**< Completed dispatch count per periodic task */
    uint32_t overrun_cnt[OS_TASK_COUNT];    /**< Missed-deadline overrun count per task     */
} Os_Stats_t;

/**
 * @brief  Reset OS tick counters, pending flags, statistics, and registered task hooks,
 *         and restore the default 50 us fast-step hook.
 * @return None.
 */
void Os_Init(void);

/**
 * @brief  Start the MCU's 1 ms OS timer resource (SysTick on RA4M1 and
 *         NUCLEO-G431RB, virtual 1 ms tick on Host Sim).
 * @return HAL_OK on success, or HAL_ERR_HW if the platform tick timer failed to start.
 */
Hal_Status_t Os_Start(void);

/**
 * @brief  Stop the 1 ms OS timer / OSTM resource safely.
 * @return None.
 */
void Os_Stop(void);

/**
 * @brief  Register an optional application/board hook for a periodic task
 *         (1 ms, 2 ms, 5 ms, or 10 ms). Pass NULL to unregister.
 * @param[in] task_id  Periodic task identifier (OS_TASK_1MS .. OS_TASK_10MS).
 * @param[in] hook     Hook callback pointer, or NULL to clear.
 * @return None.
 */
void Os_RegisterTaskHook(Os_TaskId_t task_id, Os_Hook_t hook);

/**
 * @brief  Register an optional sub-millisecond fast hook called every
 *         period_us microseconds inside Os_Run() (e.g. 50 us FastStep).
 * @param[in] hook       Fast-loop callback pointer, or NULL to disable.
 * @param[in] period_us  Execution interval in microseconds (0 disables fast hook).
 * @return None.
 */
void Os_RegisterFastHook(Os_Hook_t hook, uint32_t period_us);

/**
 * @brief  1 ms OS tick ISR handler. Invoked automatically by the MCU timer /
 *         OSTM interrupt registered via Os_Port_StartTick1ms().
 * @return None.
 */
void Os_TickIsr_1ms(void);

/**
 * @brief  Non-blocking cooperative scheduler step: dispatches any pending
 *         1 ms, 2 ms, 5 ms, and 10 ms tasks in deterministic priority order.
 * @return Bitmask of tasks executed in this call (bit N == task N).
 */
uint8_t Os_RunSchedulerStep(void);

/**
 * @brief  Blocking embedded super-loop: runs optional fast sub-ms hook and
 *         continuously dispatches pending periodic OS tasks. Never returns.
 * @return Never returns.
 */
void Os_Run(void);

/**
 * @brief  Read monotonic 1 ms OS tick counter.
 * @return Elapsed ticks in milliseconds since Os_Init() / Os_Start().
 */
uint32_t Os_GetTickMs(void);

/**
 * @brief  Snapshot scheduler run and overrun counters safely inside a critical section.
 * @param[out] p_out  Destination pointer to receive scheduler telemetry (ignored if NULL).
 * @return None.
 */
void Os_GetStats(Os_Stats_t *p_out);

#endif /* OS_OS_H */
