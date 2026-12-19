/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_spi.h
 * @brief   Hardware-agnostic byte-oriented full-duplex SPI interface.
 *          All multi-byte frames are passed as explicit byte arrays to
 *          guarantee endianness independence across MCU architectures.
 */

#ifndef INTERFACES_HAL_SPI_H
#define INTERFACES_HAL_SPI_H

#include "BldcMtrDrv_Hal_types.h"

/**
 * @brief  Initialize the SPI peripheral for the given logical device.
 */
Hal_Status_t BldcMtrDrv_Hal_Spi_Init(Hal_SpiDev_t dev);

/** Completion callback invoked from ISR or HAL context when an async SPI transfer ends. */
typedef void (*Hal_Spi_DoneCb_t)(Hal_Status_t status, void *p_user_ctx);

/**
 * @brief  Perform a blocking full-duplex byte-oriented SPI transaction with
 *         automatic chip-select framing (assert CS -> transfer -> deassert CS).
 * @param  dev   Logical SPI device.
 * @param  p_tx  Pointer to transmit byte buffer (len bytes).
 * @param  p_rx  Pointer to receive byte buffer (len bytes, may be NULL).
 * @param  len   Number of bytes to exchange.
 */
Hal_Status_t BldcMtrDrv_Hal_Spi_Transfer(Hal_SpiDev_t dev,
                              const uint8_t *p_tx,
                              uint8_t *p_rx,
                              uint16_t len);

/**
 * @brief  Start a non-blocking full-duplex byte-oriented SPI transaction.
 *         Returns immediately once the transfer is launched in hardware.
 *         Returns HAL_ERR_BUSY if a previous transfer is still in flight or
 *         if minimum inter-frame CSN high time has not yet elapsed.
 * @param  dev         Logical SPI device.
 * @param  p_tx        Pointer to transmit buffer (must remain valid until cb).
 * @param  p_rx        Pointer to receive buffer (must remain valid until cb, may be NULL).
 * @param  len         Number of bytes to exchange.
 * @param  cb          Optional completion callback (invoked on transfer end).
 * @param  p_user_ctx  Opaque context passed to cb.
 */
Hal_Status_t BldcMtrDrv_Hal_Spi_TransferAsync(Hal_SpiDev_t dev,
                                              const uint8_t *p_tx,
                                              uint8_t *p_rx,
                                              uint16_t len,
                                              Hal_Spi_DoneCb_t cb,
                                              void *p_user_ctx);

/**
 * @brief  Query whether the SPI peripheral currently has an async transfer in flight.
 * @return 1U if busy, 0U if idle.
 */
uint8_t BldcMtrDrv_Hal_Spi_IsBusy(Hal_SpiDev_t dev);

#endif /* INTERFACES_HAL_SPI_H */
