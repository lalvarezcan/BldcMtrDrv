# Software Requirements Specification — Os (Portable Cooperative Periodic Scheduler)

## Document Control

| Attribute | Value |
| :--- | :--- |
| **Module** | `Os` (Portable Cooperative Periodic OS Scheduler) |
| **AUTOSAR Layer** | System Services / OS (`Os/`) |
| **Source Files** | `Os/Os_Port.h`, `Os/Os.h`, `Os/Os.c` |
| **CMake Target** | Compiled into `bldcmtrdrv_port` across `host_sim`, `ra4m1_fsp`, and `stm32g431rb` |
| **Scope** | MCU-agnostic 1 ms tick port contract, cooperative periodic task scheduling (1 ms, 2 ms, 5 ms, 10 ms), sub-millisecond fast-loop hook dispatch (50 us default), overrun accounting, and scheduler telemetry |
| **Target Standard** | ISO/IEC 9899:1999 (ISO C99), AUTOSAR Classic Platform style, MISRA-C aligned |

---

## 1. Module Overview & Task Allocation

`Os/` provides a lightweight, deterministic, cooperative periodic task scheduler driven by a 1 kHz hardware timer / OSTM interrupt (`Os_Port_StartTick1ms()`):
- **RA4M1 (`ra4m1_fsp`)**: Cortex-M4 SysTick @ 1 kHz (48 MHz ICLK / 1000)
- **NUCLEO-G431RB (`stm32g431rb`)**: Cortex-M4 SysTick @ 1 kHz (170 MHz SYSCLK / 1000)
- **Host Simulator (`host_sim`)**: Virtual 1 ms tick accumulator in `HostSim_AdvanceTimeUs()`

### 1.1 Periodic Task Table & Dispatch Priority

| Priority | Task ID (`Os_TaskId_t`) | Period | AUTOSAR RTE Body (`BLDCMTRDRV_AUTOSAR_RTE`) | Standalone Body (No RTE) |
| :---: | :--- | :---: | :--- | :--- |
| 1 (Highest) | `OS_TASK_1MS` (`0U`) | 1 ms | `Rte_Task_1ms()` -> `R_BldcMtrDrv_Cyclic_1ms()` | `R_BldcMtrDrv_Cyclic_1ms()` |
| 2 | `OS_TASK_2MS` (`1U`) | 2 ms | `Rte_Task_2ms()` (reserved) | *(hook only)* |
| 3 | `OS_TASK_5MS` (`2U`) | 5 ms | `Rte_Task_5ms()` -> `R_SpeedController_Cyclic_5ms()` | *(hook only)* |
| 4 (Lowest) | `OS_TASK_10MS` (`3U`) | 10 ms | `Rte_Task_10ms()` -> `R_BldcMtrDrv_Cyclic_10ms()` | `R_BldcMtrDrv_Cyclic_10ms()` |

Additionally, `Os_Run()` executes a configurable sub-millisecond fast-loop hook (`g_os_fast_hook`, default `50 us` period: `Rte_FastStep` in RTE mode or `R_BldcMtrDrv_FastStep` in standalone mode).

---

## 2. Functional Requirements (FR)

| ID | Title | Specification & Exact Values | Verification Method |
| :--- | :--- | :--- | :--- |
| **REQ-OS-FR-001** | MCU-Agnostic 1 ms Tick Port Contract | `Os/Os_Port.h` shall define `typedef void (*Os_TickCb_t)(void)` and declare `uint8_t Os_Port_StartTick1ms(Os_TickCb_t cb)` (returning `0U` on success, non-zero on error) and `void Os_Port_StopTick1ms(void)` to be implemented by each target's BSW layer. | Inspection / HW |
| **REQ-OS-FR-002** | Task Identifiers & Period Table | `Os/Os.h` shall define `Os_TaskId_t` with `OS_TASK_1MS = 0U`, `OS_TASK_2MS = 1U`, `OS_TASK_5MS = 2U`, `OS_TASK_10MS = 3U`, and `OS_TASK_COUNT = 4U`. `Os/Os.c` shall define the constant period table `k_task_period_ms[OS_TASK_COUNT]` = `{ 1U, 2U, 5U, 10U }` matching `OS_PERIOD_1MS`, `OS_PERIOD_2MS`, `OS_PERIOD_5MS`, and `OS_PERIOD_10MS`. | Inspection / Unit |
| **REQ-OS-FR-003** | Scheduler Initialization (`Os_Init`) | `Os_Init()` shall enter an IRQ critical section, reset `g_os_tick_ms = 0U`, clear `g_os_pending[i]`, `g_os_overrun_cnt[i]`, `g_os_run_cnt[i]`, and `g_os_task_hooks[i] = NULL` for all `i < OS_TASK_COUNT`, restore `g_os_fast_hook` to `Rte_FastStep` (if `BLDCMTRDRV_AUTOSAR_RTE` is defined) or `R_BldcMtrDrv_FastStep` (otherwise), set `g_os_fast_period_us = 50U`, and exit the critical section. | Unit / SIL |
| **REQ-OS-FR-004** | Tick Timer Start & Stop (`Os_Start`, `Os_Stop`) | `Os_Start()` shall invoke `Os_Port_StartTick1ms(Os_TickIsr_1ms)` and return `HAL_OK` when the port returns `0U`, or `HAL_ERR_HW` otherwise. `Os_Stop()` shall invoke `Os_Port_StopTick1ms()`. | Unit / SIL / HW |
| **REQ-OS-FR-005** | 1 ms Tick ISR & Overrun Accounting (`Os_TickIsr_1ms`) | `Os_TickIsr_1ms()` shall increment `g_os_tick_ms` by `1U` and iterate across all `OS_TASK_COUNT` tasks. For each task where `(tick % k_task_period_ms[i]) == 0U`, if `g_os_pending[i] != 0U`, it shall increment `g_os_overrun_cnt[i]` to record a missed cooperative deadline; it shall then set `g_os_pending[i] = 1U`. | Unit / SIL |
| **REQ-OS-FR-006** | Deterministic Priority Cooperative Dispatch (`Os_RunSchedulerStep`) | `Os_RunSchedulerStep()` shall atomically snapshot and clear `g_os_pending[0..3]` inside an IRQ critical section so new ticks arriving during task execution are preserved. It shall then dispatch pending tasks in strict priority order: `OS_TASK_1MS` -> `OS_TASK_2MS` -> `OS_TASK_5MS` -> `OS_TASK_10MS`, incrementing `g_os_run_cnt[i]` after each task body completes, and returning a `uint8_t` bitmask with bit `N` set (`1U << N`) for each executed task. | Unit / SIL |
| **REQ-OS-FR-007** | Dual-Mode Periodic Task Body Routing | When `BLDCMTRDRV_AUTOSAR_RTE` is defined, `Os_Task_1ms/2ms/5ms/10ms` shall invoke `Rte_Task_1ms/2ms/5ms/10ms()` respectively. When built without `BLDCMTRDRV_AUTOSAR_RTE`, `Os_Task_1ms` shall invoke `R_BldcMtrDrv_Cyclic_1ms()` and `Os_Task_10ms` shall invoke `R_BldcMtrDrv_Cyclic_10ms()` directly. | Unit / SIL / Build |
| **REQ-OS-FR-008** | Periodic Task User Hook Registration (`Os_RegisterTaskHook`) | `Os_RegisterTaskHook(task_id, hook)` shall validate `(uint32_t)task_id < (uint32_t)OS_TASK_COUNT` and atomically store `hook` (or `NULL` to unregister) in `g_os_task_hooks[task_id]` inside an IRQ critical section. Each periodic task body shall invoke its registered hook (if non-NULL) immediately after its primary RTE/CDD runnable. | Unit / SIL |
| **REQ-OS-FR-009** | Sub-Millisecond Fast Hook Registration (`Os_RegisterFastHook`) | `Os_RegisterFastHook(hook, period_us)` shall atomically update `g_os_fast_hook` and `g_os_fast_period_us` inside an IRQ critical section. Passing `hook == NULL` or `period_us == 0U` shall disable fast-loop hook execution in `Os_Run()`. | Unit / Inspection |
| **REQ-OS-FR-010** | Blocking Cooperative Super-Loop (`Os_Run`) | `Os_Run()` shall sample `last_fast_us = BldcMtrDrv_Hal_Tmr_GetUs()` and enter an infinite loop. On each iteration, if `g_os_fast_hook != NULL` and `g_os_fast_period_us > 0U`, it shall read `now_us = BldcMtrDrv_Hal_Tmr_GetUs()` and invoke `g_os_fast_hook()` whenever `(uint32_t)(now_us - last_fast_us) >= g_os_fast_period_us`, updating `last_fast_us = now_us`. It shall then call `(void)Os_RunSchedulerStep()`. | HW / Inspection |
| **REQ-OS-FR-011** | Monotonic Tick Counter Query (`Os_GetTickMs`) | `Os_GetTickMs()` shall return the current `uint32_t` value of `g_os_tick_ms`. | Unit / SIL |
| **REQ-OS-FR-012** | Atomic Telemetry Snapshot (`Os_GetStats`) | `Os_GetStats(Os_Stats_t *p_out)` shall return immediately if `p_out == NULL`. Otherwise, inside an IRQ critical section, it shall copy `g_os_tick_ms`, `g_os_run_cnt[0..3]`, and `g_os_overrun_cnt[0..3]` into `*p_out` so tick count and ISR-updated overrun counters remain coherent. | Unit / SIL |

---

## 3. Non-Functional Requirements (NFR)

| ID | Category | Requirement Specification | Verification Method |
| :--- | :--- | :--- | :--- |
| **REQ-OS-NFR-001** | Hardware & MCU Portability | `Os/Os.h`, `Os/Os_Port.h`, and `Os/Os.c` shall contain zero MCU-specific or SBC-specific headers or register accesses. Platform interaction shall occur exclusively through `Os_Port.h`, `BldcMtrDrv_Hal_types.h`, `BldcMtrDrv_Hal_irq.h`, `BldcMtrDrv_Hal_tmr.h`, and (optionally) `Rte.h`. | Inspection / Build |
| **REQ-OS-NFR-002** | ISR / Main-Loop Concurrency Safety | All ISR-written variables (`g_os_tick_ms`, `g_os_pending[]`, `g_os_overrun_cnt[]`) shall be qualified `volatile`. Multi-variable accesses in `Os_Init()`, `Os_RegisterTaskHook()`, `Os_RegisterFastHook()`, `Os_RunSchedulerStep()`, and `Os_GetStats()` shall be protected by `BldcMtrDrv_Hal_Irq_EnterCritical()` / `ExitCritical()`. | Inspection / SIL |
| **REQ-OS-NFR-003** | Real-Time Determinism & Bounded ISR Latency | `Os_TickIsr_1ms()` shall execute a fixed 4-iteration $O(1)$ loop with zero blocking calls or nested callbacks. `Os_RunSchedulerStep()` shall be non-blocking and dispatch each pending task at most once per call. Over 20 ms of nominal execution, task dispatch counts shall match exact period ratios (`20 / 10 / 4 / 2`) with `0` overruns. | Unit / SIL |
| **REQ-OS-NFR-004** | 32-Bit Microsecond Wrap-Around Safety | `Os_Run()` shall compute elapsed microsecond intervals using unsigned 32-bit subtraction `(uint32_t)(now_us - last_fast_us)` so 32-bit microsecond timer rollovers (~71.58 minutes) cause zero missed or spurious fast-hook stalls. | Inspection |
| **REQ-OS-NFR-005** | Zero Floating-Point & ISO C99 Compliance | `Os/` shall contain zero floating-point types or operations and shall compile cleanly under ISO C99 (`CMAKE_C_STANDARD 99`, `CMAKE_C_EXTENSIONS OFF`) with `-Wall -Wextra -Werror -Wpedantic` on the host build. | Build / Inspection |
| **REQ-OS-NFR-006** | Static Memory Footprint | `Os/` shall use zero dynamic memory allocation (`malloc`/`free` prohibited); all scheduler state shall be statically allocated and sized by `OS_TASK_COUNT = 4U`. | Inspection |

---

## 4. Verification & Design Traceability

### 4.1 Test Suite Traceability (`Tests/test_bldcmtrdrv.c`)

| Test Suite | Covered Requirements |
| :--- | :--- |
| `test_os_periodic_scheduler` (20 ms run: 20/10/4/2 counts, 0 overruns, hooks, 10 ms SPI) | `REQ-OS-FR-002` .. `REQ-OS-FR-008`, `REQ-OS-FR-012`, `REQ-OS-NFR-002`, `REQ-OS-NFR-003` |
| `test_speed_controller_q15_pi_and_rte` (Part b — Full AUTOSAR SIL driven by `Os_RunSchedulerStep`) | `REQ-OS-FR-003`, `REQ-OS-FR-004`, `REQ-OS-FR-006`, `REQ-OS-FR-007` |
| Multi-port CMake builds (`host_sim`, `ra4m1_fsp`, `stm32g431rb`) | `REQ-OS-FR-001`, `REQ-OS-NFR-001`, `REQ-OS-NFR-005`, `REQ-OS-NFR-006` |

### 4.2 Detailed Design Flowchart Traceability (`Docs/MUD/Os/`)

| Function | MUD Flowchart | Covered Requirements |
| :--- | :--- | :--- |
| `Os_Init` | `Docs/MUD/Os/Os_Init.mmd` | `REQ-OS-FR-003` |
| `Os_Start` / `Os_Stop` | `Docs/MUD/Os/Os_Start.mmd`, `Docs/MUD/Os/Os_Stop.mmd` | `REQ-OS-FR-001`, `REQ-OS-FR-004` |
| `Os_RegisterTaskHook` / `Os_RegisterFastHook` | `Docs/MUD/Os/Os_RegisterTaskHook.mmd`, `Docs/MUD/Os/Os_RegisterFastHook.mmd` | `REQ-OS-FR-008`, `REQ-OS-FR-009` |
| `Os_TickIsr_1ms` | `Docs/MUD/Os/Os_TickIsr_1ms.mmd` | `REQ-OS-FR-005`, `REQ-OS-NFR-003` |
| `Os_RunSchedulerStep` | `Docs/MUD/Os/Os_RunSchedulerStep.mmd` | `REQ-OS-FR-006`, `REQ-OS-NFR-002` |
| `Os_Task_1ms` / `2ms` / `5ms` / `10ms` | `Docs/MUD/Os/Os_Task_1ms.mmd`, `Os_Task_2ms.mmd`, `Os_Task_5ms.mmd`, `Os_Task_10ms.mmd` | `REQ-OS-FR-007`, `REQ-OS-FR-008` |
| `Os_Run` | `Docs/MUD/Os/Os_Run.mmd` | `REQ-OS-FR-010`, `REQ-OS-NFR-004` |
| `Os_GetTickMs` / `Os_GetStats` | `Docs/MUD/Os/Os_GetTickMs.mmd`, `Docs/MUD/Os/Os_GetStats.mmd` | `REQ-OS-FR-011`, `REQ-OS-FR-012`, `REQ-OS-NFR-002` |
