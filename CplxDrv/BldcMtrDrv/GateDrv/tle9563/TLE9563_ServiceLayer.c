/**
 *  @file TLE9563_ServiceLayer.c
 *  @author Infineon
 *  @date 30.11.2022
 *	@brief TLE9563 specific device driver implementation from Infineon Technologies AG.
 *	@note  This file includes the implementation for the TLE9563 service layer.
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

/*******************************************************************************
**                                  Includes                                  **
*******************************************************************************/
#include "TLE9563_ServiceLayer.h"
#include "TLE9563_FuncLayer.h"
#include "BldcMtrDrv_Hal_spi.h"

/*******************************************************************************
**                        Global Variable Definitions                         **
*******************************************************************************/

/** \brief Global u32 buffer for the receive function
*/
static uint32_t u32_rxBuffer;

/** \brief Global u8 buffer for the transmit function
*/
static uint8_t u8_txBuffer[4];

/** \brief Global u32 buffer for the transmit function
*/
static uint32_t u32_txBuffer;

/** \brief Global buffer preperation of the CRC data
*/
static uint8_t u8_crcInBuffer[3];

/** \brief Flag indicating a completed full-duplex SPI exchange is ready to read. */
static uint8_t s_spi_rx_ready = 0U;

/** \brief Look-up table for the CRC8 calculation
*/
#if (TLE956x_CRC8_CALC_MODE == TLE956x_CRC8_LUT)
    static const uint8_t TLE956x_CRC8_2FH_LOOKUP[256] = 
    {
        0x00, 0x2F, 0x5E, 0x71, 0xBC, 0x93, 0xE2, 0xCD, 0x57, 0x78, 0x09, 0x26, 0xEB, 0xC4, 0xB5, 0x9A,
        0xAE, 0x81, 0xF0, 0xDF, 0x12, 0x3D, 0x4C, 0x63, 0xF9, 0xD6, 0xA7, 0x88, 0x45, 0x6A, 0x1B, 0x34,
        0x73, 0x5C, 0x2D, 0x02, 0xCF, 0xE0, 0x91, 0xBE, 0x24, 0x0B, 0x7A, 0x55, 0x98, 0xB7, 0xC6, 0xE9,
        0xDD, 0xF2, 0x83, 0xAC, 0x61, 0x4E, 0x3F, 0x10, 0x8A, 0xA5, 0xD4, 0xFB, 0x36, 0x19, 0x68, 0x47,
        0xE6, 0xC9, 0xB8, 0x97, 0x5A, 0x75, 0x04, 0x2B, 0xB1, 0x9E, 0xEF, 0xC0, 0x0D, 0x22, 0x53, 0x7C,
        0x48, 0x67, 0x16, 0x39, 0xF4, 0xDB, 0xAA, 0x85, 0x1F, 0x30, 0x41, 0x6E, 0xA3, 0x8C, 0xFD, 0xD2,
        0x95, 0xBA, 0xCB, 0xE4, 0x29, 0x06, 0x77, 0x58, 0xC2, 0xED, 0x9C, 0xB3, 0x7E, 0x51, 0x20, 0x0F,
        0x3B, 0x14, 0x65, 0x4A, 0x87, 0xA8, 0xD9, 0xF6, 0x6C, 0x43, 0x32, 0x1D, 0xD0, 0xFF, 0x8E, 0xA1,
        0xE3, 0xCC, 0xBD, 0x92, 0x5F, 0x70, 0x01, 0x2E, 0xB4, 0x9B, 0xEA, 0xC5, 0x08, 0x27, 0x56, 0x79,
        0x4D, 0x62, 0x13, 0x3C, 0xF1, 0xDE, 0xAF, 0x80, 0x1A, 0x35, 0x44, 0x6B, 0xA6, 0x89, 0xF8, 0xD7,
        0x90, 0xBF, 0xCE, 0xE1, 0x2C, 0x03, 0x72, 0x5D, 0xC7, 0xE8, 0x99, 0xB6, 0x7B, 0x54, 0x25, 0x0A,
        0x3E, 0x11, 0x60, 0x4F, 0x82, 0xAD, 0xDC, 0xF3, 0x69, 0x46, 0x37, 0x18, 0xD5, 0xFA, 0x8B, 0xA4,
        0x05, 0x2A, 0x5B, 0x74, 0xB9, 0x96, 0xE7, 0xC8, 0x52, 0x7D, 0x0C, 0x23, 0xEE, 0xC1, 0xB0, 0x9F,
        0xAB, 0x84, 0xF5, 0xDA, 0x17, 0x38, 0x49, 0x66, 0xFC, 0xD3, 0xA2, 0x8D, 0x40, 0x6F, 0x1E, 0x31,
        0x76, 0x59, 0x28, 0x07, 0xCA, 0xE5, 0x94, 0xBB, 0x21, 0x0E, 0x7F, 0x50, 0x9D, 0xB2, 0xC3, 0xEC,
        0xD8, 0xF7, 0x86, 0xA9, 0x64, 0x4B, 0x3A, 0x15, 0x8F, 0xA0, 0xD1, 0xFE, 0x33, 0x1C, 0x6D, 0x42
    };
#endif

/******************************************************************************/
/**                        Local Function Definitions                        **/
/******************************************************************************/
static uint8_t TLE9563_CalculateCRC8H2F(const uint8_t* u8_crcDataStream, uint8_t u8_crcDataStreamLength);
static uint8_t TLE9563_prepCRCdata(uint8_t u8_in);
static void TLE956x_SendSpiData(void);
static void TLE956x_ReadSpiRxBuffer(void);

/** \brief Initialize the SPI interface of the microcontroller
 *  
 *  Within this function the microcontroller specific initialization for the SPI interface can either be implemented or called.
 *  
 *  \return void
 */
// Implements TLE956x_InitInterface
void TLE9563_InitSpiInterface(void) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    s_spi_rx_ready = 0U;
    s_deviceDriver.u8_deviceDriverStatus   = TLE9563_DEVICEDRIVER_STATUS_INIT;
    s_deviceDriver.u8_deviceDriverErrorLog = TLE9563_DEVICEDRIVER_ERRORLOG_INIT;
    s_deviceDriver.u8_statusSPI            = 0U;
    s_deviceDriver.fp_setReg               = NULL;
    s_deviceDriver.fp_getReg               = NULL;
    s_deviceDriver.fp_updateRamReg         = NULL;
    (void)BldcMtrDrv_Hal_Spi_Init(HAL_SPI_DEV_GATEDRV);
}

/** \brief Read out the SPI RX buffer of the microcontroller
 * 
 *  Within this function the microcontroller specific SPI buffer read out function can be either implemented or called.
 *  The buffer value has to be written into the u32_rxBuffer.
 *  
 *  \return void
 */
// Implements TLE956x_ReceiveData
static void TLE956x_ReadSpiRxBuffer(void)
{
    /* RX data is already captured into u32_rxBuffer by TLE956x_SendSpiData
     * (full-duplex exchange). Nothing to do here. */
}

/** \brief Get the Status of the SPI interface
 * 
 *  Within this function the microcontroller specific SPI status function has to be implemented or called.
 *  
 *  \return void
 */
// Implements TLE956x_StatusInterface
void TLE9563_SpiInterfaceStatus(void) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    /* Report whether the last SPI full-duplex exchange produced fresh RX data. */
    s_deviceDriver.u8_statusSPI = (s_spi_rx_ready != 0U)
                                ? (uint8_t)TLE9563_DEVICEDRIVER_SPI_NEW_DATA
                                : 0U;
}

/** \brief Clear the RX Status of the microcontroller
 * 
 *  Within this function the microcontroller specific RX buffer clear and RX status clear function has to be implemented or called. 
 * 
 *  \return void
 */
// Implements TLE956x_ClearDataBuffer
void TLE9563_clearRXStatus(void) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    s_spi_rx_ready = 0U;
    s_deviceDriver.u8_statusSPI = 0U;
}

/** \brief Sends data via the microcontroller's SPI interface
 * 
 *  Endian-independent byte-array transfer via Interfaces/BldcMtrDrv_Hal_spi.h.
 *  Transmits u8_txBuffer[0..3] directly without casting &u32_txBuffer.
 * 
 *  \return void
 */
// Implements TLE956x_SendData
static void TLE956x_SendSpiData(void)
{
    uint8_t rx_buf[4] = { 0U, 0U, 0U, 0U };

    /* Explicitly use u8_txBuffer[0..3] for strict endianness independence. */
    (void)u32_txBuffer;
    if (BldcMtrDrv_Hal_Spi_Transfer(HAL_SPI_DEV_GATEDRV, u8_txBuffer, rx_buf, 4U) == HAL_OK)
    {
        u32_rxBuffer = ((uint32_t)rx_buf[3] << 24U) |
                       ((uint32_t)rx_buf[2] << 16U) |
                       ((uint32_t)rx_buf[1] <<  8U) |
                        (uint32_t)rx_buf[0];
        s_spi_rx_ready = 1U;
    }
    else
    {
        s_spi_rx_ready = 0U;
    }
}

/** \brief Read out the SPI RX buffer of the microconroller and calculate the CRC if \ref TLE9563_CRC_EN is enabled
 *  
 *  \return void
 */
// Implements TLE956x_ReceiveData
void TLE9563_getSpiData(void) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    TLE956x_ReadSpiRxBuffer();
    s_deviceDriver.u8_SpiRx[0] = (uint8_t)(u32_rxBuffer & 0xFFu);
    s_deviceDriver.u8_SpiRx[1] = (uint8_t)((u32_rxBuffer >> 8) & 0xFFu);
    s_deviceDriver.u8_SpiRx[2] = (uint8_t)((u32_rxBuffer >> 16) & 0xFFu);
    s_deviceDriver.u8_SpiRx[3] = (uint8_t)((u32_rxBuffer >> 24) & 0xFFu);
#if  (TLE9563_CRC_EN == 1)
    u8_crcInBuffer[0] = TLE9563_prepCRCdata(s_deviceDriver.u8_SpiRx[0]);
    u8_crcInBuffer[1] = TLE9563_prepCRCdata(s_deviceDriver.u8_SpiRx[1]);
    u8_crcInBuffer[2] = TLE9563_prepCRCdata(s_deviceDriver.u8_SpiRx[2]);
    s_deviceDriver.u8_SpiRx[3] = TLE9563_prepCRCdata(s_deviceDriver.u8_SpiRx[3]);
    s_deviceDriver.u8_CrcResult = TLE9563_CalculateCRC8H2F(u8_crcInBuffer, 3);
#endif
}

/** \brief Prepare a set-Register message and calls the corresponding microcontroller SPI send function
 *  
 *  Based on TLE9563_CRC_EN a CRC checksum will be appended or a static pattern
 *  
 *  \param u8_address address of the register to be written
 *  \param u16_data data to be written
 *  
 *  \return void
 */
void TLE9563_setReg(uint8_t u8_address, uint16_t u16_data) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    u32_txBuffer = 0;
    u8_txBuffer[0] = (uint8_t)(u8_address | (uint8_t)TLE9563_SPI_ACTION_WRITE);
    u8_txBuffer[1] = (uint8_t)(u16_data);
    u8_txBuffer[2] = (uint8_t)(u16_data >> 8);
    u8_txBuffer[3] = (uint8_t)TLE9563_CRC_STATIC_PATTERN_MOSI;
#if  (TLE9563_CRC_EN == 1)
    u8_crcInBuffer[0] = TLE9563_prepCRCdata(u8_txBuffer[0]);
    u8_crcInBuffer[1] = TLE9563_prepCRCdata(u8_txBuffer[1]);
    u8_crcInBuffer[2] = TLE9563_prepCRCdata(u8_txBuffer[2]);
    u8_txBuffer[3] = TLE9563_CalculateCRC8H2F(u8_crcInBuffer, 3);
    u8_txBuffer[3] = TLE9563_prepCRCdata(u8_txBuffer[3]);
#endif
    u32_txBuffer = (uint32_t)(((uint32_t)((uint32_t)u8_txBuffer[3] << 24)) | ((uint32_t)((uint32_t)u8_txBuffer[2] << 16)) | ((uint32_t)((uint32_t)u8_txBuffer[1] << 8)) | ((uint32_t)u8_txBuffer[0]));
    TLE956x_SendSpiData();
}

/** \brief Prepare a get-Register message and calls the corresponding microcontroller SPI send function
 *  
 *  Based on TLE9563_CRC_EN a CRC checksum will be appended or a static pattern
 *
 *  \param u8_address address of the register to be read out
 * 
 *  \return void
 *
 */
void TLE9563_getReg(uint8_t u8_address) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    u32_txBuffer = 0;
    u8_txBuffer[0] = (uint8_t)(u8_address | (uint8_t)TLE9563_SPI_ACTION_READ);
    u8_txBuffer[1] = (uint8_t)0x00;
    u8_txBuffer[2] = (uint8_t)0x00;
    u8_txBuffer[3] = (uint8_t)TLE9563_CRC_STATIC_PATTERN_MOSI;
#if  (TLE9563_CRC_EN == 1)
    u8_crcInBuffer[0] = TLE9563_prepCRCdata(u8_txBuffer[0]);
    u8_crcInBuffer[1] = TLE9563_prepCRCdata(u8_txBuffer[1]);
    u8_crcInBuffer[2] = TLE9563_prepCRCdata(u8_txBuffer[2]);
    u8_txBuffer[3] = TLE9563_CalculateCRC8H2F(u8_crcInBuffer, 3);
    u8_txBuffer[3] = TLE9563_prepCRCdata(u8_txBuffer[3]);
#endif
    u32_txBuffer = (uint32_t)(((uint32_t)((uint32_t)u8_txBuffer[3] << 24)) | ((uint32_t)((uint32_t)u8_txBuffer[2] << 16)) | ((uint32_t)((uint32_t)u8_txBuffer[1] << 8)) | ((uint32_t)u8_txBuffer[0]));
    TLE956x_SendSpiData();
}

/** \brief Prepare a set-bank-Register message and calls the corresponding microcontroller SPI send function
 *  
 *  Based on TLE9563_CRC_EN a CRC checksum will be appended or a static pattern
 *
 *  \param u8_address address of the register
 *  \param e_value register bank
 *  \param u16_data data to be written
 * 
 *  \return void
 *
 */
void TLE9563_setBankReg(uint8_t u8_address, tDEVICE_regBank e_value, uint16_t u16_data) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    u32_txBuffer = 0;
    u8_txBuffer[0] = (uint8_t)(u8_address | (uint8_t)TLE9563_SPI_ACTION_WRITE);
    u8_txBuffer[1] = (uint8_t)(u16_data | (uint8_t)e_value);
    u8_txBuffer[2] = (uint8_t)(u16_data >> 8);
    u8_txBuffer[3] = (uint8_t)TLE9563_CRC_STATIC_PATTERN_MOSI;
#if  (TLE9563_CRC_EN == 1)
    u8_crcInBuffer[0] = TLE9563_prepCRCdata(u8_txBuffer[0]);
    u8_crcInBuffer[1] = TLE9563_prepCRCdata(u8_txBuffer[1]);
    u8_crcInBuffer[2] = TLE9563_prepCRCdata(u8_txBuffer[2]);
    u8_txBuffer[3] = TLE9563_CalculateCRC8H2F(u8_crcInBuffer, 3);
    u8_txBuffer[3] = TLE9563_prepCRCdata(u8_txBuffer[3]);
#endif
    u32_txBuffer = (uint32_t)(((uint32_t)((uint32_t)u8_txBuffer[3] << 24)) | ((uint32_t)((uint32_t)u8_txBuffer[2] << 16)) | ((uint32_t)((uint32_t)u8_txBuffer[1] << 8)) | ((uint32_t)u8_txBuffer[0]));
    TLE956x_SendSpiData();
}

/** \brief Prepare a get-bank-Register message and calls the corresponding microcontroller SPI send function
 *  
 *  Based on TLE9563_CRC_EN a CRC will be appended or a static pattern
 *
 *  \param u8_address address of the register
 *  \param e_value register bank
 * 
 *  \return void
 *
 */
void TLE9563_getBankReg(uint8_t u8_address, tDEVICE_regBank e_value) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    u8_txBuffer[0] = (uint8_t)(u8_address | (uint8_t)TLE9563_SPI_ACTION_READ);
    u8_txBuffer[1] = (uint8_t)(0x00u | (uint8_t)e_value);
    u8_txBuffer[2] = (uint8_t)0x00u;
    u8_txBuffer[3] = (uint8_t)TLE9563_CRC_STATIC_PATTERN_MOSI;
#if  (TLE9563_CRC_EN == 1)
    u8_crcInBuffer[0] = TLE9563_prepCRCdata(u8_txBuffer[0]);
    u8_crcInBuffer[1] = TLE9563_prepCRCdata(u8_txBuffer[1]);
    u8_crcInBuffer[2] = TLE9563_prepCRCdata(u8_txBuffer[2]);
    u8_txBuffer[3] = TLE9563_CalculateCRC8H2F(u8_crcInBuffer, 3);
    u8_txBuffer[3] = TLE9563_prepCRCdata(u8_txBuffer[3]);
#endif
    u32_txBuffer = (uint32_t)(((uint32_t)((uint32_t)u8_txBuffer[3] << 24)) | ((uint32_t)((uint32_t)u8_txBuffer[2] << 16)) | ((uint32_t)((uint32_t)u8_txBuffer[1] << 8)) | ((uint32_t)u8_txBuffer[0]));
    TLE956x_SendSpiData();
}

/** \brief Send out static pattern via SPI
 *  
 *  Static pattern is used for CRC recovery and is generated and send out within this function.
 *  
 *  \return void
 *
 */
void TLE9563_sendStaticCrcRecovery(void) /* polyspace MISRA2012:5.1 [Justified: Low] "Given due to architecture" */
{
    /************************** Build 32 bit SPI message **************************/
    /** bit[0:7]:   addr + rw_bit (MSB): 0x67 to enable CRC, 0xE7 to disable CRC **/
    /** bit[12:23]: data (MSB):          0xAAAA                                  **/
    /** bit[24:31]: crc (MSB):           0x0E to enable CRC, 0xC3 to disable CRC **/

    u8_txBuffer[1] = 0x55;
    u8_txBuffer[2] = 0x55;
  
    #if (TLE9563_CRC_EN == 1)
        u8_txBuffer[0] = 0xE6;
        u8_txBuffer[3] = 0x70;
    #else
        u8_txBuffer[0] = 0xE7;
        u8_txBuffer[3] = 0xC3;
    #endif
    
    u32_txBuffer = (uint32_t)(((uint32_t)((uint32_t)u8_txBuffer[3] << 24)) | ((uint32_t)((uint32_t)u8_txBuffer[2] << 16)) | ((uint32_t)((uint32_t)u8_txBuffer[1] << 8)) | ((uint32_t)u8_txBuffer[0]));
    TLE956x_SendSpiData();
}

/** \brief Calculate the CRC8-2FH checksum
 *  
 *  Calculation is either based on a LUT or done on-the-fly
 *  
 *  \param u8_crcDataStream pointer to the bitstream
 *  \param u8_crcDataStreamLength length of the bitstream
 *  
 *  \return uint8_t checksum
 *
 */
// Implements TLE956x_CRC8, TLE956x_CRC8_lookUp
static uint8_t TLE9563_CalculateCRC8H2F(const uint8_t* u8_crcDataStream, uint8_t u8_crcDataStreamLength)
{
    uint8_t u8_crc = 0;
    uint8_t u8_byte;
    const uint8_t* u8_data_pointer = u8_crcDataStream;
#if (TLE956x_CRC8_CALC_MODE == TLE956x_CRC8_RUNTIME)
    uint8_t u8_bit;
#endif

    u8_crc = TLE9563_CRC_8H2F_START_VALUE;

    for (u8_byte = 0; u8_byte < u8_crcDataStreamLength; u8_byte++)
    {
        u8_crc ^= *u8_data_pointer;
        u8_data_pointer++;
#if (TLE956x_CRC8_CALC_MODE == TLE956x_CRC8_LUT)
        u8_crc = TLE956x_CRC8_2FH_LOOKUP[u8_crc];
#elif (TLE956x_CRC8_CALC_MODE == TLE956x_CRC8_RUNTIME)
        for (u8_bit = 8; u8_bit > 0; u8_bit--)
        {
            if ((u8_crc & 0x80u) != 0u)
            {
                u8_crc = (uint8_t)(((uint8_t)(u8_crc << 1u)) ^ (uint8_t)TLE9563_CRC_8H2F_POLYNOMIAL); /* polyspace DEFECT:UINT_CONV_OVFL */
            }
            else
            {
                u8_crc = (uint8_t)(u8_crc << 1u);
            }
        }
#endif
    }

    u8_crc = u8_crc ^ TLE9563_CRC_8H2F_XOR;

    return u8_crc;
}

/** \brief Prepare the data for CRC calculation by swapping the bits
 *  \param u8_in data byte that shall be prepared for the CRC calculation
 *  
 *  \return uint8_t swapped byte
 */
static uint8_t TLE9563_prepCRCdata(uint8_t u8_in)
{
    uint8_t u8_out;
    uint8_t u8_i;
    uint8_t u8_tmp;
    u8_tmp = u8_in;
    u8_out = 0;

    for(u8_i = 0; u8_i < 8; u8_i++)
    {
      u8_out >>= 1u;
      u8_out |= (uint8_t)(u8_tmp & (uint8_t)0x80u);
      u8_tmp = ((u8_tmp) << (1u)); /* polyspace DEFECT:UINT_CONV_OVFL */ /* polyspace MISRA2012:D4.1 [Justified: Low] "No overflow, only shifting out bits" */
    }

    return u8_out;
}


/** @}*/ /* End of group TLE9563_SERVICELAYER */