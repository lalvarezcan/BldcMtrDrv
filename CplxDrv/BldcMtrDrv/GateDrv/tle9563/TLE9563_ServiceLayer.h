/**
 *  @file TLE9563_ServiceLayer.h
 *  @author Infineon
 *  @date 30.11.2022
 *	@brief TL9563 specific Device Driver implementation from Infineon Technologies AG.
 *	@note  This file includes the basic definitions for the TLE9563 service layer.
 *
 ***********************************************************************************************************************
 *
 * Copyright (c) 2022, Infineon Technologies AG
 * All rights reserved.
 *
 **********************************************************************************************************************
 */

/** \addtogroup TLE9563_SERVICELAYER
 *  @{
 */

#ifndef TLE9563_SERVICELAYER_H
#define TLE9563_SERVICELAYER_H

/*******************************************************************************
**                                  Includes                                  **
*******************************************************************************/
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "TLE9563_RegLayer.h"

/*******************************************************************************
**                          Global Macro Declarations                         **
*******************************************************************************/
/** \brief Indicate that the SPI message is a register-write operation.
*/
#define TLE9563_SPI_ACTION_WRITE               0x80

/** \brief Indicate that the SPI message is a register-read operation.
*/
#define TLE9563_SPI_ACTION_READ                0x00

/** \brief Start value of the CRC8 calculation.
*/
#define TLE9563_CRC_8H2F_START_VALUE           (0xFFu)

/** \brief XOR value of the CRC8 calculation.
*/
#define TLE9563_CRC_8H2F_XOR                  (0xFFu)

/** \brief Polynomial used for the CRC8 calculation.
*/
#define TLE9563_CRC_8H2F_POLYNOMIAL           (0x2Fu)

/** \brief If \ref TLE9563_CRC_EN not set, a static pattern is appended on MOSI.
*/
#define TLE9563_CRC_STATIC_PATTERN_MOSI        0xA5

/** \brief If \ref TLE9563_CRC_EN not set, a static pattern is appended on MISO.
*/
#define TLE9563_CRC_STATIC_PATTERN_MISO        0x5A

/*******************************************************************************
**                        Global Function Declarations                        **
*******************************************************************************/
void TLE9563_setReg(uint8_t u8_address, uint16_t u16_data);
void TLE9563_getReg(uint8_t u8_address);
void TLE9563_setBankReg(uint8_t u8_address, tDEVICE_regBank e_value, uint16_t u16_data);
void TLE9563_getBankReg(uint8_t u8_address, tDEVICE_regBank e_value);
void TLE9563_InitSpiInterface(void);
void TLE9563_SpiInterfaceStatus(void);
void TLE9563_clearRXStatus(void);
void TLE9563_getSpiData(void);
void TLE9563_sendStaticCrcRecovery(void);


/** @}*/ /* End of group TLE9563_SERVICELAYER */

#endif /* TLE9563_SERVICELAYER_H */