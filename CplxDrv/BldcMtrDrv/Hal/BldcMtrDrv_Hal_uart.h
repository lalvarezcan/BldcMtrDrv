/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_uart.h
 * @brief   Hardware-agnostic non-blocking TX ring-buffer UART interface.
 *          Prevents telemetry bursts from blocking real-time cyclic tasks.
 */

#ifndef INTERFACES_HAL_UART_H
#define INTERFACES_HAL_UART_H

#include "BldcMtrDrv_Hal_types.h"

/**
 * @brief  Initialize UART peripheral and internal TX ring buffer.
 */
Hal_Status_t BldcMtrDrv_Hal_Uart_Init(Hal_UartPort_t port);

/**
 * @brief  Enqueue bytes into the non-blocking TX ring buffer and kick TX IRQ/DMA.
 * @param  port    Logical UART port.
 * @param  p_data  Source byte buffer.
 * @param  len     Number of bytes to enqueue.
 * @return Number of bytes actually enqueued (0..len).
 */
uint16_t BldcMtrDrv_Hal_Uart_Write(Hal_UartPort_t port,
                        const uint8_t *p_data,
                        uint16_t len);

/**
 * @brief  Query free bytes currently available in the TX ring buffer.
 */
uint16_t BldcMtrDrv_Hal_Uart_TxFreeSpace(Hal_UartPort_t port);

#endif /* INTERFACES_HAL_UART_H */
