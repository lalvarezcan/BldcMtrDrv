/**
 * @file    Os/Os.c
 * @brief   Portable cooperative periodic OS task scheduler (1 ms, 2 ms, 5 ms,
 *          10 ms) driven by BldcMtrDrv_Hal_Tmr_StartOsTick1ms() (SysTick / RH850 OSTM2 /
 *          HostSim virtual 1 ms tick).
 */

#include "Os.h"
#include "Os_Port.h"
#include "BldcMtrDrv_Hal_irq.h"
#include "BldcMtrDrv_Hal_tmr.h"
#ifdef BLDCMTRDRV_AUTOSAR_RTE
#include "Rte.h"
#endif
#include <stddef.h>

#ifndef BLDCMTRDRV_AUTOSAR_RTE
/* Direct Complex Driver runnables when built without AUTOSAR RTE */
extern void R_BldcMtrDrv_FastStep(void);
extern void R_BldcMtrDrv_Cyclic_1ms(void);
extern void R_BldcMtrDrv_Cyclic_10ms(void);
#endif

#define OS_PERIOD_1MS   (1U)
#define OS_PERIOD_2MS   (2U)
#define OS_PERIOD_5MS   (5U)
#define OS_PERIOD_10MS  (10U)

static const uint32_t k_task_period_ms[OS_TASK_COUNT] =
{
    OS_PERIOD_1MS,
    OS_PERIOD_2MS,
    OS_PERIOD_5MS,
    OS_PERIOD_10MS
};

static volatile uint32_t g_os_tick_ms                       = 0U;
static volatile uint8_t  g_os_pending[OS_TASK_COUNT]        = {0U, 0U, 0U, 0U};
static volatile uint32_t g_os_overrun_cnt[OS_TASK_COUNT]    = {0U, 0U, 0U, 0U};
static uint32_t          g_os_run_cnt[OS_TASK_COUNT]        = {0U, 0U, 0U, 0U};
static Os_Hook_t         g_os_task_hooks[OS_TASK_COUNT]     = {NULL, NULL, NULL, NULL};
#ifdef BLDCMTRDRV_AUTOSAR_RTE
static Os_Hook_t         g_os_fast_hook                     = Rte_FastStep;
#else
static Os_Hook_t         g_os_fast_hook                     = R_BldcMtrDrv_FastStep;
#endif
static uint32_t          g_os_fast_period_us                = 50U;

/* --------------------------------------------------------------------------
 * Periodic OS Task Bodies
 * -------------------------------------------------------------------------- */

static void Os_Task_1ms(void)
{
#ifdef BLDCMTRDRV_AUTOSAR_RTE
    Rte_Task_1ms();
#else
    /* BLDC motor state machine (Standstill -> IPD -> Align -> Open-Loop -> Running -> Stall/Fault) */
    R_BldcMtrDrv_Cyclic_1ms();
#endif

    if (g_os_task_hooks[OS_TASK_1MS] != NULL)
    {
        g_os_task_hooks[OS_TASK_1MS]();
    }
}

static void Os_Task_2ms(void)
{
#ifdef BLDCMTRDRV_AUTOSAR_RTE
    Rte_Task_2ms();
#endif

    if (g_os_task_hooks[OS_TASK_2MS] != NULL)
    {
        g_os_task_hooks[OS_TASK_2MS]();
    }
}

static void Os_Task_5ms(void)
{
#ifdef BLDCMTRDRV_AUTOSAR_RTE
    Rte_Task_5ms();
#endif

    if (g_os_task_hooks[OS_TASK_5MS] != NULL)
    {
        g_os_task_hooks[OS_TASK_5MS]();
    }
}

static void Os_Task_10ms(void)
{
#ifdef BLDCMTRDRV_AUTOSAR_RTE
    Rte_Task_10ms();
#else
    /* TLE9563 / GateDrv driver cyclic task & external SBC watchdog service */
    R_BldcMtrDrv_Cyclic_10ms();
#endif

    if (g_os_task_hooks[OS_TASK_10MS] != NULL)
    {
        g_os_task_hooks[OS_TASK_10MS]();
    }
}

/* --------------------------------------------------------------------------
 * Public OS API
 * -------------------------------------------------------------------------- */

void Os_Init(void)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    uint32_t       i;

    g_os_tick_ms = 0U;
    for (i = 0U; i < (uint32_t)OS_TASK_COUNT; i++)
    {
        g_os_pending[i]     = 0U;
        g_os_overrun_cnt[i] = 0U;
        g_os_run_cnt[i]     = 0U;
        g_os_task_hooks[i]  = NULL;
    }
#ifdef BLDCMTRDRV_AUTOSAR_RTE
    g_os_fast_hook      = Rte_FastStep;
#else
    g_os_fast_hook      = R_BldcMtrDrv_FastStep;
#endif
    g_os_fast_period_us = 50U;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

Hal_Status_t Os_Start(void)
{
    return (Os_Port_StartTick1ms(Os_TickIsr_1ms) == 0U) ? HAL_OK : HAL_ERR_HW;
}

void Os_Stop(void)
{
    Os_Port_StopTick1ms();
}

void Os_RegisterTaskHook(Os_TaskId_t task_id, Os_Hook_t hook)
{
    if ((uint32_t)task_id < (uint32_t)OS_TASK_COUNT)
    {
        Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
        g_os_task_hooks[task_id] = hook;
        BldcMtrDrv_Hal_Irq_ExitCritical(s);
    }
}

void Os_RegisterFastHook(Os_Hook_t hook, uint32_t period_us)
{
    Hal_IrqState_t s = BldcMtrDrv_Hal_Irq_EnterCritical();
    g_os_fast_hook      = hook;
    g_os_fast_period_us = period_us;
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}

void Os_TickIsr_1ms(void)
{
    uint32_t tick;
    uint32_t i;

    g_os_tick_ms++;
    tick = g_os_tick_ms;

    for (i = 0U; i < (uint32_t)OS_TASK_COUNT; i++)
    {
        if ((tick % k_task_period_ms[i]) == 0U)
        {
            if (g_os_pending[i] != 0U)
            {
                g_os_overrun_cnt[i]++;
            }
            g_os_pending[i] = 1U;
        }
    }
}

uint8_t Os_RunSchedulerStep(void)
{
    uint8_t        ran_mask = 0U;
    uint8_t        pending_snap[OS_TASK_COUNT];
    uint32_t       i;
    Hal_IrqState_t s;

    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    for (i = 0U; i < (uint32_t)OS_TASK_COUNT; i++)
    {
        pending_snap[i] = g_os_pending[i];
        g_os_pending[i] = 0U;
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(s);

    if (pending_snap[OS_TASK_1MS] != 0U)
    {
        Os_Task_1ms();
        g_os_run_cnt[OS_TASK_1MS]++;
        ran_mask |= (uint8_t)(1U << (uint32_t)OS_TASK_1MS);
    }
    if (pending_snap[OS_TASK_2MS] != 0U)
    {
        Os_Task_2ms();
        g_os_run_cnt[OS_TASK_2MS]++;
        ran_mask |= (uint8_t)(1U << (uint32_t)OS_TASK_2MS);
    }
    if (pending_snap[OS_TASK_5MS] != 0U)
    {
        Os_Task_5ms();
        g_os_run_cnt[OS_TASK_5MS]++;
        ran_mask |= (uint8_t)(1U << (uint32_t)OS_TASK_5MS);
    }
    if (pending_snap[OS_TASK_10MS] != 0U)
    {
        Os_Task_10ms();
        g_os_run_cnt[OS_TASK_10MS]++;
        ran_mask |= (uint8_t)(1U << (uint32_t)OS_TASK_10MS);
    }

    return ran_mask;
}

void Os_Run(void)
{
    uint32_t last_fast_us = BldcMtrDrv_Hal_Tmr_GetUs();
    uint32_t now_us;

    for (;;)
    {
        if ((g_os_fast_hook != NULL) && (g_os_fast_period_us > 0U))
        {
            now_us = BldcMtrDrv_Hal_Tmr_GetUs();
            if ((uint32_t)(now_us - last_fast_us) >= g_os_fast_period_us)
            {
                last_fast_us = now_us;
                g_os_fast_hook();
            }
        }

        (void)Os_RunSchedulerStep();
    }
}

uint32_t Os_GetTickMs(void)
{
    return g_os_tick_ms;
}

void Os_GetStats(Os_Stats_t *p_out)
{
    Hal_IrqState_t s;
    uint32_t       i;

    if (p_out == NULL)
    {
        return;
    }

    s = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_out->tick_ms = g_os_tick_ms;
    for (i = 0U; i < (uint32_t)OS_TASK_COUNT; i++)
    {
        p_out->run_cnt[i]     = g_os_run_cnt[i];
        p_out->overrun_cnt[i] = g_os_overrun_cnt[i];
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(s);
}
