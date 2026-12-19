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
 * @brief     Initialize the SPI peripheral for the given logical device.
 * @param[in] dev  Logical SPI device identifier.
 * @return    HAL_OK on success, HAL_ERR_PARAM on invalid device, or HAL_ERR_HW on error.
 */
Hal_Status_t BldcMtrDrv_Hal_Spi_Init(Hal_SpiDev_t dev);

/**
 * @brief         Completion callback invoked from ISR or HAL context when an async SPI transfer ends.
 * @param[in]     status      Transfer completion status (HAL_OK or error code).
 * @param[in,out] p_user_ctx  Opaque user context pointer supplied to TransferAsync().
 */
typedef void (*Hal_Spi_DoneCb_t)(Hal_Status_t status, void *p_user_ctx);

/**
 * @brief      Perform a blocking full-duplex byte-oriented SPI transaction with
 *             automatic chip-select framing (assert CS -> transfer -> deassert CS).
 * @param[in]  dev   Logical SPI device identifier.
 * @param[in]  p_tx  Pointer to transmit byte buffer (@p len bytes).
 * @param[out] p_rx  Pointer to receive byte buffer (@p len bytes, may be NULL).
 * @param[in]  len   Number of bytes to exchange.
 * @return     HAL_OK on success, HAL_ERR_PARAM/HAL_ERR_BUSY/HAL_ERR_TIMEOUT/HAL_ERR_HW on error.
 */
Hal_Status_t BldcMtrDrv_Hal_Spi_Transfer(Hal_SpiDev_t dev,
                              const uint8_t *p_tx,
                              uint8_t *p_rx,
                              uint16_t len);

/**
 * @brief      Start a non-blocking full-duplex byte-oriented SPI transaction.
 *             Returns immediately once the transfer is launched in hardware.
 *             Returns HAL_ERR_BUSY if a previous transfer is still in flight or
 *             if minimum inter-frame CSN high time has not yet elapsed.
 * @param[in]  dev         Logical SPI device identifier.
 * @param[in]  p_tx        Pointer to transmit buffer (must remain valid until @p cb fires).
 * @param[out] p_rx        Pointer to receive buffer (must remain valid until @p cb, may be NULL).
 * @param[in]  len         Number of bytes to exchange.
 * @param[in]  cb          Optional completion callback invoked on transfer end (may be NULL).
 * @param[in]  p_user_ctx  Opaque context pointer forwarded to @p cb.
 * @return     HAL_OK if launched, HAL_ERR_BUSY if busy, or HAL_ERR_PARAM/HAL_ERR_HW on error.
 */
Hal_Status_t BldcMtrDrv_Hal_Spi_TransferAsync(Hal_SpiDev_t dev,
                                              const uint8_t *p_tx,
                                              uint8_t *p_rx,
                                              uint16_t len,
                                              Hal_Spi_DoneCb_t cb,
                                              void *p_user_ctx);

/**
 * @brief     Query whether the SPI peripheral currently has an async transfer in flight.
 * @param[in] dev  Logical SPI device identifier.
 * @return    1U if a transfer or CSN guard time is active, 0U if idle.
 */
uint8_t BldcMtrDrv_Hal_Spi_IsBusy(Hal_SpiDev_t dev);

#endif /* INTERFACES_HAL_SPI_H */
