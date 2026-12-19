/**
 * @file    Os/Os_Port.h
 * @brief   MCU-agnostic 1 ms OS tick timer / OSTM port contract owned by Os/.
 *          Implemented by each target's BSW layer:
 *           - RA4M1:         Cortex-M4 SysTick @ 1 kHz (48 MHz ICLK / 1000)
 *           - NUCLEO-G431RB: Cortex-M4 SysTick @ 1 kHz (170 MHz SYSCLK / 1000)
 *           - Host Sim:      Virtual 1 ms tick accumulator in HostSim_AdvanceTicks()
 */

#ifndef OS_OS_PORT_H
#define OS_OS_PORT_H

#include <stdint.h>

/** Periodic 1 ms OS tick callback signature (ISR context). */
typedef void (*Os_TickCb_t)(void);

/**
 * @brief  Configure and start the MCU's dedicated 1 ms OS tick timer / OSTM.
 * @param[in] cb  ISR callback function invoked once every 1 ms (typically Os_TickIsr_1ms).
 * @return 0U on success, non-zero on hardware or configuration error.
 */
uint8_t Os_Port_StartTick1ms(Os_TickCb_t cb);

/**
 * @brief  Stop the 1 ms OS tick timer / OSTM resource safely.
 * @return None.
 */
void Os_Port_StopTick1ms(void);

#endif /* OS_OS_PORT_H */
