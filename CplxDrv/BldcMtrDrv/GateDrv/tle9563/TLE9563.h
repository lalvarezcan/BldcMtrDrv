/**
 *  @file TLE9563.h
 *  @author Infineon
 *  @date 30.11.2022
 *	@brief TL9563 specific Device Driver implementation from Infineon Technologies AG.
 *	@note  This file includes the basic definitions for the TLE9563.
 * 
 */

/*
 * Copyright (c) 2009-2019 ARM Limited. All rights reserved.
 * 
 * SPDX-License-Identifier: Apache-2.0
 * 
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * 
 * http://www.apache.org/licenses/LICENSE-2.0
 * 
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */


/** @addtogroup TLE9563
  * @{
  */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifndef TLE9563_H
#define TLE9563_H

#ifdef __cplusplus
extern "C" {
#endif



/* =========================================================================================================================== */
/* ================                           Processor and Core Peripheral Section                           ================ */
/* =========================================================================================================================== */

/* =========================== Configuration of the ARM Cortex-M0 Processor and Core Peripherals =========================== */


/* IO definitions (access restrictions to peripheral registers) */
/**
    \defgroup CMSIS_glob_defs CMSIS Global Defines

    <strong>IO Type Qualifiers</strong> are used
    \li to specify the access to peripheral variables.
    \li for automatic generation of peripheral register debug information.
*/
#ifdef __cplusplus
  #define   __I     volatile             /*!< Defines 'read only' permissions */
#else
  #define   __I     volatile const       /*!< Defines 'read only' permissions */
#endif
#define     __O     volatile             /*!< Defines 'write only' permissions */
#define     __IO    volatile             /*!< Defines 'read / write' permissions */

/* following defines should be used for structure members */
#define     __IM     volatile const      /*! Defines 'read only' structure member permissions */
#define     __OM     volatile            /*! Defines 'write only' structure member permissions */
#define     __IOM    volatile            /*! Defines 'read / write' structure member permissions */


/* =========================================================================================================================== */
/* ================                            Device Specific Peripheral Section                             ================ */
/* =========================================================================================================================== */


/** @addtogroup Device_Peripheral_peripherals
  * @{
  */



/* =========================================================================================================================== */
/* ================                                          TLE9563                                          ================ */
/* =========================================================================================================================== */


/**
  * @brief TLE9563 Module (TLE9563)
  */



typedef struct {                                /*!< (@ 0x00000000) TLE9563 Structure                                          */
  
  union {
    __IOM uint8_t byte;                         /*!< (@ 0x00000000) Status Information field byte                              */
    
    struct {
      __IOM uint8_t SUPPLY_STAT : 1;            /*!< [0..0] OR of all bits on SUP_STAT register                                */
      __IOM uint8_t TEMP_STAT   : 1;            /*!< [1..1] OR of all bits on THERM_STAT register                              */
      __IOM uint8_t BUS_STAT    : 1;            /*!< [2..2] OR of all bits on BUS_STAT register                                */
      __IOM uint8_t WAKE_UP     : 1;            /*!< [3..3] OR of all bits on WK_STAT register                                 */
      __IOM uint8_t HS_STAT     : 1;            /*!< [4..4] OR of all bits on HS_OL_OC_OT_STAT register                        */
      __IOM uint8_t DEV_STAT    : 1;            /*!< [5..5] OR of all bits on DEV_STAT except CRC_STAT and SW_DEV              */
      __IOM uint8_t BD_STAT     : 1;            /*!< [6..6] OR of all bits on DSOV register                                    */
      __IOM uint8_t SPI_CRC_FAIL: 1;            /*!< [7..7] (SPI_FAIL) OR (CRC_FAIL)                                           */
    } bit;
  } SIF;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000000) Mode and Supply Control                                    */
    
    struct {
      __IOM uint16_t VCC1_RT    : 2;            /*!< [1..0] VCC1 Reset Threshold Control                                       */
            uint16_t            : 3;
      __IOM uint16_t I_PEAK_TH  : 1;            /*!< [5..5] VCC1 Active Peak Threshold Selection                               */
            uint16_t            : 1;
      __IOM uint16_t RSTN_HYS   : 1;            /*!< [7..7] VCC1 Undervoltage Reset Hysteresis Selection (see also
                                                     Chapter 12.7.1 for more information)                                      */
            uint16_t            : 1;
      __IOM uint16_t VCC1_OV_MOD : 2;           /*!< [10..9] Reaction in case of VCC1 Over Voltage                             */
            uint16_t            : 3;
      __IOM uint16_t MODE       : 2;            /*!< [15..14] Device Mode Control                                              */
    } bit;
  } M_S_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000002) Hardware Control                                           */
    
    struct {
            uint16_t            : 2;
      __IOM uint16_t WD_STM_EN_1 : 1;           /*!< [2..2] Watchdog Deactivation during Stop Mode, bit1                       */
            uint16_t            : 3;
      __IOM uint16_t SOFT_RESET_RO : 1;         /*!< [6..6] Soft Reset Configuration                                           */
            uint16_t            : 2;
      __IOM uint16_t RSTN_DEL   : 1;            /*!< [9..9] Reset delay time                                                   */
      __IOM uint16_t SH_DISABLE : 1;            /*!< [10..10] Sample and hold circuitry disable                                */
      __IOM uint16_t VS_OV_SEL  : 1;            /*!< [11..11] VS OV comparator threshold change                                */
      __IOM uint16_t TSD2_DEL   : 1;            /*!< [12..12] TSD2 minimum Waiting Time Selection                              */
            uint16_t            : 3;
    } bit;
  } HW_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000004) Watchdog Control                                           */
    
    struct {
      __IOM uint16_t WD_TIMER   : 3;            /*!< [2..0] Watchdog Timer Period                                              */
            uint16_t            : 1;
      __IOM uint16_t WD_EN_WK_BUS : 1;          /*!< [4..4] Watchdog Enable after Bus Wake in Stop Mode                        */
      __IOM uint16_t WD_CFG     : 1;            /*!< [5..5] Watchdog Configuration                                             */
      __IOM uint16_t WD_STM_EN_0 : 1;           /*!< [6..6] Watchdog Deactivation during Stop Mode, bit0                       */
            uint16_t            : 8;
      __IOM uint16_t CHECKSUM   : 1;            /*!< [15..15] Watchdog Setting Check Sum Bit                                   */
    } bit;
  } WD_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000006) CAN Control                                                */
    
    struct {
      __IOM uint16_t CAN        : 3;            /*!< [2..0] HS-CAN Module Modes                                                */
            uint16_t            : 13;
    } bit;
  } BUS_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000008) Wake-up Control                                            */
    
    struct {
      __IOM uint16_t WK_BNK     : 3;            /*!< [2..0] WKs input Banking                                                  */
            uint16_t            : 2;
      __IOM uint16_t WK_EN      : 2;            /*!< [6..5] WKx Enable                                                         */
            uint16_t            : 2;
      __IOM uint16_t WK_PUPD    : 2;            /*!< [10..9] WKx Pull-Up/Pull-Down Configuration                               */
      __IOM uint16_t WK_FILT    : 3;            /*!< [13..11] Wake-up Filter Time Configuration                                */
            uint16_t            : 2;
    } bit;
  } WK_CTRL_BNK3;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000000A) Wake-up Control                                            */
    
    struct {
      __IOM uint16_t WK_BNK     : 3;            /*!< [2..0] WKs input Banking                                                  */
            uint16_t            : 2;
      __IOM uint16_t WK_EN      : 2;            /*!< [6..5] WKx Enable                                                         */
            uint16_t            : 2;
      __IOM uint16_t WK_PUPD    : 2;            /*!< [10..9] WKx Pull-Up/Pull-Down Configuration                               */
      __IOM uint16_t WK_FILT    : 3;            /*!< [13..11] Wake-up Filter Time Configuration                                */
            uint16_t            : 2;
    } bit;
  } WK_CTRL_BNK4;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000000C) Timer 1 and Timer2 Control and Selection                   */
    
    struct {
      __IOM uint16_t TIMER1_PER : 3;            /*!< [2..0] Timer1 Period Configuration                                        */
            uint16_t            : 1;
      __IOM uint16_t TIMER1_ON  : 3;            /*!< [6..4] Timer1 On-Time Configuration                                       */
      __IOM uint16_t CYCWK      : 2;            /*!< [8..7] Cyclic Wake Configuration                                          */
      __IOM uint16_t TIMER2_PER : 3;            /*!< [11..9] Timer2 Period Configuration                                       */
            uint16_t            : 1;
      __IOM uint16_t TIMER2_ON  : 3;            /*!< [15..13] Timer2 On-Time Configuration                                     */
    } bit;
  } TIMER_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000000E) High-Side Switch Shutdown Control                          */
    
    struct {
            uint16_t            : 3;
      __IOM uint16_t HS_UV_REC  : 1;            /*!< [3..3] Switch recovery after removal of Undervoltage for HSx              */
            uint16_t            : 1;
      __IOM uint16_t HS_UV_SD_DIS : 1;          /*!< [5..5] Shutdown Disabling of HSx in case of input supply undervoltage     */
      __IOM uint16_t HS_OV_SDS_DIS : 1;         /*!< [6..6] Shutdown Disabling of HSx in case of input supply overvoltage
                                                     in Stop Mode or Sleep Mode                                                */
      __IOM uint16_t HS1_OV_SDN_DIS : 1;        /*!< [7..7] Shutdown Disabling of HS1 in case of input supply overvoltage
                                                     in Normal Mode                                                            */
      __IOM uint16_t HS2_OV_SDN_DIS : 1;        /*!< [8..8] Shutdown Disabling of HS2 in case of input supply overvoltage
                                                     in Normal Mode                                                            */
      __IOM uint16_t HS3_OV_SDN_DIS : 1;        /*!< [9..9] Shutdown Disabling of HS3 in case of input supply overvoltage
                                                     in Normal Mode                                                            */
            uint16_t            : 1;
      __IOM uint16_t HS_OT_SD_DIS : 1;          /*!< [11..11] Shutdown Disabling of all HS in case of Overtemperature
                                                     event                                                                     */
      __IOM uint16_t HS1_OV_REC : 1;            /*!< [12..12] Switch recovery after removal of VS Overvoltage for
                                                     HS1                                                                       */
      __IOM uint16_t HS2_OV_REC : 1;            /*!< [13..13] Switch recovery after removal of VS Overvoltage for
                                                     HS2                                                                       */
      __IOM uint16_t HS3_OV_REC : 1;            /*!< [14..14] Switch recovery after removal of VS Overvoltage for
                                                     HS3                                                                       */
            uint16_t            : 1;
    } bit;
  } SW_SD_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000010) High-Side Switch Control                                   */
    
    struct {
      __IOM uint16_t HS1        : 4;            /*!< [3..0] HS1 Configuration                                                  */
      __IOM uint16_t HS2        : 4;            /*!< [7..4] HS2 Configuration                                                  */
      __IOM uint16_t HS3        : 4;            /*!< [11..8] HS3 Configuration                                                 */
            uint16_t            : 4;
    } bit;
  } HS_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000012) Interrupt Mask Control                                     */
    
    struct {
      __IOM uint16_t SUPPLY_STAT : 1;           /*!< [0..0] SUPPLY Status Interrupt generation                                 */
      __IOM uint16_t TEMP_STAT  : 1;            /*!< [1..1] Temperature Interrupt generation                                   */
      __IOM uint16_t BUS_STAT   : 1;            /*!< [2..2] BUS Interrupt generation                                           */
      __IOM uint16_t HS_STAT    : 1;            /*!< [3..3] High Side Interrupt generation                                     */
      __IOM uint16_t BD_STAT    : 1;            /*!< [4..4] Bridge Driver Interrupt generation                                 */
      __IOM uint16_t SPI_CRC_FAIL : 1;          /*!< [5..5] SPI and CRC interrupt generation                                   */
      __IOM uint16_t WD_SDM     : 1;            /*!< [6..6] Watchdog failure in Software Development Mode                      */
      __IOM uint16_t WD_SDM_DISABLE : 1;        /*!< [7..7] Disable Watchdog in Software Development Mode                      */
      __IOM uint16_t INTN_CYC_EN : 1;           /*!< [8..8] Periodical INTN generation                                         */
            uint16_t            : 7;
    } bit;
  } INT_MASK;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000014) PWM Configuration Control                                  */
    
    struct {
      __IOM uint16_t PWM_BNK    : 3;            /*!< [2..0] Internal PWM generator selection                                   */
            uint16_t            : 1;
      __IOM uint16_t PWM_DC     : 10;           /*!< [13..4] PWM Duty Cycle Setting (bit4 = LSB; bit13 = MSB)                  */
      __IOM uint16_t PWM_FREQ   : 1;            /*!< [14..14] PWM generator Frequency Setting                                  */
            uint16_t            : 1;
    } bit;
  } PWM_CTRL_BNK0;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000016) PWM Configuration Control                                  */
    
    struct {
      __IOM uint16_t PWM_BNK    : 3;            /*!< [2..0] Internal PWM generator selection                                   */
            uint16_t            : 1;
      __IOM uint16_t PWM_DC     : 10;           /*!< [13..4] PWM Duty Cycle Setting (bit4 = LSB; bit13 = MSB)                  */
      __IOM uint16_t PWM_FREQ   : 1;            /*!< [14..14] PWM generator Frequency Setting                                  */
            uint16_t            : 1;
    } bit;
  } PWM_CTRL_BNK1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000018) PWM Configuration Control                                  */
    
    struct {
      __IOM uint16_t PWM_BNK    : 3;            /*!< [2..0] Internal PWM generator selection                                   */
            uint16_t            : 1;
      __IOM uint16_t PWM_DC     : 10;           /*!< [13..4] PWM Duty Cycle Setting (bit4 = LSB; bit13 = MSB)                  */
      __IOM uint16_t PWM_FREQ   : 1;            /*!< [14..14] PWM generator Frequency Setting                                  */
            uint16_t            : 1;
    } bit;
  } PWM_CTRL_BNK2;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000001A) PWM Configuration Control                                  */
    
    struct {
      __IOM uint16_t PWM_BNK    : 3;            /*!< [2..0] Internal PWM generator selection                                   */
            uint16_t            : 1;
      __IOM uint16_t PWM_DC     : 10;           /*!< [13..4] PWM Duty Cycle Setting (bit4 = LSB; bit13 = MSB)                  */
      __IOM uint16_t PWM_FREQ   : 1;            /*!< [14..14] PWM generator Frequency Setting                                  */
            uint16_t            : 1;
    } bit;
  } PWM_CTRL_BNK3;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000001C) System Status Control                                      */
    
    struct {
      __IOM uint16_t SYS_STAT   : 16;           /*!< [15..0] System Status Control (bit0=LSB; bit15=MSB) Dedicated
                                                     bytes for system configuration, access only by microcontroller.
                                                     Cleared after power up and soft reset.                                    */
    } bit;
  } SYS_STAT_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000001E) General Bridge Control                                     */
    
    struct {
      __IOM uint16_t FMODE      : 1;            /*!< [0..0] Frequency modulation of the charge pump                            */
      __IOM uint16_t IHOLD      : 1;            /*!< [1..1] Gate driver hold current IHOLD                                     */
      __IOM uint16_t EN_GEN_CHECK : 1;          /*!< [2..2] Detection of active / FW MOSFET                                    */
      __IOM uint16_t AGCFILT    : 1;            /*!< [3..3] Filter for adaptive gate control                                   */
      __IOM uint16_t POCHGDIS   : 1;            /*!< [4..4] Postcharge disable bit                                             */
      __IOM uint16_t CPEN       : 1;            /*!< [5..5] CPEN                                                               */
      __IOM uint16_t AGC        : 2;            /*!< [7..6] Adaptive gate control                                              */
      __IOM uint16_t IPCHGADT   : 1;            /*!< [8..8] Adaptation of the pre-charge and pre-discharge current             */
      __IOM uint16_t BDOV_REC   : 1;            /*!< [9..9] Bridge driver recover from VS and VSINT Overvoltage                */
      __IOM uint16_t CPSTGA     : 1;            /*!< [10..10] Automatic switchover between dual and single charge
                                                     pump stage                                                                */
      __IOM uint16_t FET_LVL    : 1;            /*!< [11..11] External MOSFET normal / logic level selection                   */
      __IOM uint16_t CPUVTH     : 1;            /*!< [12..12] Charge pump under voltage (referred to VS)                       */
            uint16_t            : 2;
      __IOM uint16_t BDFREQ     : 1;            /*!< [15..15] Bridge driver synchronization frequency                          */
    } bit;
  } GENCTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000020) Current sense amplifier                                    */
    
    struct {
      __IOM uint16_t OCEN       : 1;            /*!< [0..0] Overcurrent shutdown Enable                                        */
      __IOM uint16_t CSAG       : 2;            /*!< [2..1] Gain of the current sense amplifier                                */
      __IOM uint16_t OCTH       : 2;            /*!< [4..3] Overcurrent detection threshold of CSO                             */
      __IOM uint16_t CSA_OFF    : 1;            /*!< [5..5] CSA OFF                                                            */
      __IOM uint16_t OCFILT     : 2;            /*!< [7..6] Overcurrent filter time of CSO                                     */
      __IOM uint16_t CSD        : 1;            /*!< [8..8] Direction of the current sense amplifier                           */
      __IOM uint16_t CSO_CAP    : 1;            /*!< [9..9] Capacitance connected to the current sense amplifier
                                                     output (CCSO), see also Chapter 12.12.4                                   */
      __IOM uint16_t PWM_NB     : 1;            /*!< [10..10] Selection of 3 or 6 PWM inputs                                   */
            uint16_t            : 5;
    } bit;
  } CSA;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000022) VDS monitoring threshold LS1-3                             */
    
    struct {
      __IOM uint16_t LS1VDSTH   : 3;            /*!< [2..0] LS1 drain-source overvoltage threshold                             */
      __IOM uint16_t LS2VDSTH   : 3;            /*!< [5..3] LS2 drain-source overvoltage threshold                             */
      __IOM uint16_t LS3VDSTH   : 3;            /*!< [8..6] LS3 drain-source overvoltage threshold                             */
            uint16_t            : 3;
      __IOM uint16_t TFVDS      : 2;            /*!< [13..12] Filter time of drain-source voltage monitoring                   */
            uint16_t            : 2;
    } bit;
  } LS_VDS;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000024) VDS monitoring threshold HS1-3                             */
    
    struct {
      __IOM uint16_t HS1VDSTH   : 3;            /*!< [2..0] HS1 drain-source overvoltage threshold                             */
      __IOM uint16_t HS2VDSTH   : 3;            /*!< [5..3] HS2 drain-source overvoltage threshold                             */
      __IOM uint16_t HS3VDSTH   : 3;            /*!< [8..6] HS3 drain-source overvoltage threshold                             */
            uint16_t            : 3;
      __IOM uint16_t DEEP_ADAP  : 1;            /*!< [12..12] Deep adaptation enable                                           */
            uint16_t            : 3;
    } bit;
  } HS_VDS;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000026) CCP and times selection                                    */
    
    struct {
      __IOM uint16_t CCP_BNK    : 3;            /*!< [2..0] Cross-current and time banking                                     */
            uint16_t            : 5;
      __IOM uint16_t TCCP       : 4;            /*!< [11..8] Cross-current protection time                                     */
      __IOM uint16_t TBLANK     : 4;            /*!< [15..12] Blank time                                                       */
    } bit;
  } CCP_BLK_BNK0;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000028) CCP and times selection                                    */
    
    struct {
      __IOM uint16_t CCP_BNK    : 3;            /*!< [2..0] Cross-current and time banking                                     */
            uint16_t            : 5;
      __IOM uint16_t TCCP       : 4;            /*!< [11..8] Cross-current protection time                                     */
      __IOM uint16_t TBLANK     : 4;            /*!< [15..12] Blank time                                                       */
    } bit;
  } CCP_BLK_BNK1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000002A) CCP and times selection                                    */
    
    struct {
      __IOM uint16_t CCP_BNK    : 3;            /*!< [2..0] Cross-current and time banking                                     */
            uint16_t            : 5;
      __IOM uint16_t TCCP       : 4;            /*!< [11..8] Cross-current protection time                                     */
      __IOM uint16_t TBLANK     : 4;            /*!< [15..12] Blank time                                                       */
    } bit;
  } CCP_BLK_BNK2;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000002C) CCP and times selection                                    */
    
    struct {
      __IOM uint16_t CCP_BNK    : 3;            /*!< [2..0] Cross-current and time banking                                     */
            uint16_t            : 5;
      __IOM uint16_t TCCP       : 4;            /*!< [11..8] Cross-current protection time                                     */
      __IOM uint16_t TBLANK     : 4;            /*!< [15..12] Blank time                                                       */
    } bit;
  } CCP_BLK_BNK4;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000002E) CCP and times selection                                    */
    
    struct {
      __IOM uint16_t CCP_BNK    : 3;            /*!< [2..0] Cross-current and time banking                                     */
            uint16_t            : 5;
      __IOM uint16_t TCCP       : 4;            /*!< [11..8] Cross-current protection time                                     */
      __IOM uint16_t TBLANK     : 4;            /*!< [15..12] Blank time                                                       */
    } bit;
  } CCP_BLK_BNK5;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000030) CCP and times selection                                    */
    
    struct {
      __IOM uint16_t CCP_BNK    : 3;            /*!< [2..0] Cross-current and time banking                                     */
            uint16_t            : 5;
      __IOM uint16_t TCCP       : 4;            /*!< [11..8] Cross-current protection time                                     */
      __IOM uint16_t TBLANK     : 4;            /*!< [15..12] Blank time                                                       */
    } bit;
  } CCP_BLK_BNK6;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000032) Half-Bridge MODE                                           */
    
    struct {
      __IOM uint16_t HB1_PWM_EN : 1;            /*!< [0..0] PWM mode for half-bridge 1                                         */
      __IOM uint16_t AFW1       : 1;            /*!< [1..1] Active freewheeling for half-bridge 1 during PWM                   */
      __IOM uint16_t HB1MODE    : 2;            /*!< [3..2] Half-bridge 1 MODE selection                                       */
      __IOM uint16_t HB2_PWM_EN : 1;            /*!< [4..4] PWM mode for half-bridge 2                                         */
      __IOM uint16_t AFW2       : 1;            /*!< [5..5] Active freewheeling for half-bridge 2 during PWM                   */
      __IOM uint16_t HB2MODE    : 2;            /*!< [7..6] Half-bridge 2 MODE selection                                       */
      __IOM uint16_t HB3_PWM_EN : 1;            /*!< [8..8] PWM mode for half-bridge 3                                         */
      __IOM uint16_t AFW3       : 1;            /*!< [9..9] Active freewheeling for half-bridge 3 during PWM                   */
      __IOM uint16_t HB3MODE    : 2;            /*!< [11..10] Half-bridge 3 MODE selection                                     */
            uint16_t            : 4;
    } bit;
  } HBMODE;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000034) HB pre-charge and pre-discharge time                       */
    
    struct {
      __IOM uint16_t TPCHG_BNK  : 3;            /*!< [2..0] Precharge/predischarge time selection                              */
            uint16_t            : 1;
      __IOM uint16_t TPCHG1     : 3;            /*!< [6..4] If TPCHG_BNK=0 precharge time of HB 1, If TPCHG_BNK=1
                                                     predischarge time of HB 1                                                 */
      __IOM uint16_t TPCHG2     : 3;            /*!< [9..7] If TPCHG_BNK=0 precharge time of HB 2, If TPCHG_BNK=1
                                                     predischarge time of HB 2                                                 */
      __IOM uint16_t TPCHG3     : 3;            /*!< [12..10] If TPCHG_BNK=0 precharge time of HB 3, If TPCHG_BNK=1
                                                     predischarge time of HB 3                                                 */
            uint16_t            : 3;
    } bit;
  } TPRECHG_BNK0;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000036) HB pre-charge and pre-discharge time                       */
    
    struct {
      __IOM uint16_t TPCHG_BNK  : 3;            /*!< [2..0] Precharge/predischarge time selection                              */
            uint16_t            : 1;
      __IOM uint16_t TPCHG1     : 3;            /*!< [6..4] If TPCHG_BNK=0 precharge time of HB 1, If TPCHG_BNK=1
                                                     predischarge time of HB 1                                                 */
      __IOM uint16_t TPCHG2     : 3;            /*!< [9..7] If TPCHG_BNK=0 precharge time of HB 2, If TPCHG_BNK=1
                                                     predischarge time of HB 2                                                 */
      __IOM uint16_t TPCHG3     : 3;            /*!< [12..10] If TPCHG_BNK=0 precharge time of HB 3, If TPCHG_BNK=1
                                                     predischarge time of HB 3                                                 */
            uint16_t            : 3;
    } bit;
  } TPRECHG_BNK1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000038) Static charge/discharge current                            */
    
    struct {
      __IOM uint16_t ICHGST1    : 4;            /*!< [3..0] Static charge and discharge currents of HB1                        */
      __IOM uint16_t ICHGST2    : 4;            /*!< [7..4] Static charge and discharge currents of HB2                        */
      __IOM uint16_t ICHGST3    : 4;            /*!< [11..8] Static charge and discharge currents of HB3                       */
            uint16_t            : 4;
    } bit;
  } ST_ICHG;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000003A) HB charge/discharge currents for PWM operation             */
    
    struct {
      __IOM uint16_t ICHG_BNK   : 3;            /*!< [2..0] Banking bits for charge and discharge currents of active
                                                     MOSFETs                                                                   */
            uint16_t            : 1;
      __IOM uint16_t ICHG       : 6;            /*!< [9..4] If ICHG_BNK=0xxB Charge current of HBx active MOSFET               */
      __IOM uint16_t IDCHG      : 6;            /*!< [15..10] If ICHG_BNK =0xxB Discharge current of HBx active MOSFET         */
    } bit;
  } HB_ICHG_BNK0;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000003C) HB charge/discharge currents for PWM operation             */
    
    struct {
      __IOM uint16_t ICHG_BNK   : 3;            /*!< [2..0] Banking bits for charge and discharge currents of active
                                                     MOSFETs                                                                   */
            uint16_t            : 1;
      __IOM uint16_t ICHG       : 6;            /*!< [9..4] If ICHG_BNK=0xxB Charge current of HBx active MOSFET               */
      __IOM uint16_t IDCHG      : 6;            /*!< [15..10] If ICHG_BNK =0xxB Discharge current of HBx active MOSFET         */
    } bit;
  } HB_ICHG_BNK1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000003E) HB charge/discharge currents for PWM operation             */
    
    struct {
      __IOM uint16_t ICHG_BNK   : 3;            /*!< [2..0] Banking bits for charge and discharge currents of active
                                                     MOSFETs                                                                   */
            uint16_t            : 1;
      __IOM uint16_t ICHG       : 6;            /*!< [9..4] If ICHG_BNK=0xxB Charge current of HBx active MOSFET               */
      __IOM uint16_t IDCHG      : 6;            /*!< [15..10] If ICHG_BNK =0xxB Discharge current of HBx active MOSFET         */
    } bit;
  } HB_ICHG_BNK2;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000040) HB charge/discharge currents for PWM operation             */
    
    struct {
      __IOM uint16_t ICHG_BNK   : 3;            /*!< [2..0] Banking bits for charge and discharge currents of active
                                                     MOSFETs                                                                   */
            uint16_t            : 1;
      __IOM uint16_t ICHG       : 6;            /*!< [9..4] If ICHG_BNK=0xxB Charge current of HBx active MOSFET               */
      __IOM uint16_t IDCHG      : 6;            /*!< [15..10] If ICHG_BNK =0xxB Discharge current of HBx active MOSFET         */
    } bit;
  } HB_ICHG_BNK4;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000042) HB charge/discharge currents for PWM operation             */
    
    struct {
      __IOM uint16_t ICHG_BNK   : 3;            /*!< [2..0] Banking bits for charge and discharge currents of active
                                                     MOSFETs                                                                   */
            uint16_t            : 1;
      __IOM uint16_t ICHG       : 6;            /*!< [9..4] If ICHG_BNK=0xxB Charge current of HBx active MOSFET               */
      __IOM uint16_t IDCHG      : 6;            /*!< [15..10] If ICHG_BNK =0xxB Discharge current of HBx active MOSFET         */
    } bit;
  } HB_ICHG_BNK5;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000044) HB charge/discharge currents for PWM operation             */
    
    struct {
      __IOM uint16_t ICHG_BNK   : 3;            /*!< [2..0] Banking bits for charge and discharge currents of active
                                                     MOSFETs                                                                   */
            uint16_t            : 1;
      __IOM uint16_t ICHG       : 6;            /*!< [9..4] If ICHG_BNK=0xxB Charge current of HBx active MOSFET               */
      __IOM uint16_t IDCHG      : 6;            /*!< [15..10] If ICHG_BNK =0xxB Discharge current of HBx active MOSFET         */
    } bit;
  } HB_ICHG_BNK6;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000046) HB max. pre-charge/pre-discharge in PWM operation
                                                                    current and diagnostic pull-down                           */
    
    struct {
      __IOM uint16_t ICHGMAX1   : 2;            /*!< [1..0] Maximum drive current of HB1 during the pre-charge and
                                                     pre-discharge phases1)                                                    */
      __IOM uint16_t ICHGMAX2   : 2;            /*!< [3..2] Maximum drive current of HB2 during the pre-charge phase
                                                     and pre-discharge phases1)                                                */
      __IOM uint16_t ICHGMAX3   : 2;            /*!< [5..4] Maximum drive current of HB3 during the pre-charge and
                                                     pre-discharge phases1)                                                    */
            uint16_t            : 6;
      __IOM uint16_t HB1IDIAG   : 1;            /*!< [12..12] Control of HB1 pull-down for off-state diagnostic                */
      __IOM uint16_t HB2IDIAG   : 1;            /*!< [13..13] Control of HB2 pull-down for off-state diagnostic                */
      __IOM uint16_t HB3IDIAG   : 1;            /*!< [14..14] Control of HB3 off-state current source and current
                                                     sink                                                                      */
            uint16_t            : 1;
    } bit;
  } HB_ICHG_MAX;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000048) HBx pre-charge/pre-discharge initialization configuration
                                                                    in PWM operation                                           */
    
    struct {
      __IOM uint16_t INIT_BNK   : 3;            /*!< [2..0] Banking bits for Precharge an Predischarge Initial                 */
            uint16_t            : 1;
      __IOM uint16_t PCHGINIT   : 6;            /*!< [9..4] Initial precharge current of HBx, IPCHGINITx The INIT_BNK
                                                     bits select the addressed half-bridge Default 001101B Refer
                                                     to Table 34                                                               */
      __IOM uint16_t PDCHGINIT  : 6;            /*!< [15..10] Initial predischarge current of HBx, IPDCHGINITx The
                                                     INIT_BNK bits select the addressed half-bridge Default
                                                     001111B                                                                   */
    } bit;
  } HB_PCHG_INIT_BNK0;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000004A) HBx pre-charge/pre-discharge initialization configuration
                                                                    in PWM operation                                           */
    
    struct {
      __IOM uint16_t INIT_BNK   : 3;            /*!< [2..0] Banking bits for Precharge an Predischarge Initial                 */
            uint16_t            : 1;
      __IOM uint16_t PCHGINIT   : 6;            /*!< [9..4] Initial precharge current of HBx, IPCHGINITx The INIT_BNK
                                                     bits select the addressed half-bridge Default 001101B Refer
                                                     to Table 34                                                               */
      __IOM uint16_t PDCHGINIT  : 6;            /*!< [15..10] Initial predischarge current of HBx, IPDCHGINITx The
                                                     INIT_BNK bits select the addressed half-bridge Default
                                                     001111B                                                                   */
    } bit;
  } HB_PCHG_INIT_BNK1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000004C) HBx pre-charge/pre-discharge initialization configuration
                                                                    in PWM operation                                           */
    
    struct {
      __IOM uint16_t INIT_BNK   : 3;            /*!< [2..0] Banking bits for Precharge an Predischarge Initial                 */
            uint16_t            : 1;
      __IOM uint16_t PCHGINIT   : 6;            /*!< [9..4] Initial precharge current of HBx, IPCHGINITx The INIT_BNK
                                                     bits select the addressed half-bridge Default 001101B Refer
                                                     to Table 34                                                               */
      __IOM uint16_t PDCHGINIT  : 6;            /*!< [15..10] Initial predischarge current of HBx, IPDCHGINITx The
                                                     INIT_BNK bits select the addressed half-bridge Default
                                                     001111B                                                                   */
    } bit;
  } HB_PCHG_INIT_BNK2;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000004E) HBx inputs TDON configuration                              */
    
    struct {
      __IOM uint16_t HB_TDON_BNK : 3;           /*!< [2..0] Banking bits for turn-on delay time                                */
            uint16_t            : 5;
      __IOM uint16_t TDON       : 6;            /*!< [13..8] Turn-on delay time of active MOSFET of HBx                        */
            uint16_t            : 2;
    } bit;
  } TDON_HB_CTRL_BNK0;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000050) HBx inputs TDON configuration                              */
    
    struct {
      __IOM uint16_t HB_TDON_BNK : 3;           /*!< [2..0] Banking bits for turn-on delay time                                */
            uint16_t            : 5;
      __IOM uint16_t TDON       : 6;            /*!< [13..8] Turn-on delay time of active MOSFET of HBx                        */
            uint16_t            : 2;
    } bit;
  } TDON_HB_CTRL_BNK1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000052) HBx inputs TDON configuration                              */
    
    struct {
      __IOM uint16_t HB_TDON_BNK : 3;           /*!< [2..0] Banking bits for turn-on delay time                                */
            uint16_t            : 5;
      __IOM uint16_t TDON       : 6;            /*!< [13..8] Turn-on delay time of active MOSFET of HBx                        */
            uint16_t            : 2;
    } bit;
  } TDON_HB_CTRL_BNK2;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000054) HBx TDOFF configuration                                    */
    
    struct {
      __IOM uint16_t HB_TDOFF_BNK : 3;          /*!< [2..0] Banking bits for turn-off delay time                               */
            uint16_t            : 5;
      __IOM uint16_t TDOFF      : 6;            /*!< [13..8] Turn-off delay time of active MOSFET of HBx The HB_TDOFF_BNK
                                                     bits selects the turn-off delay time of the active MOSFET
                                                     of the half-bridge HBx Nominal tDOFF = 53.3 ns x TDOFF[50]D               */
            uint16_t            : 2;
    } bit;
  } TDOFF_HB_CTRL_BNK0;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000056) HBx TDOFF configuration                                    */
    
    struct {
      __IOM uint16_t HB_TDOFF_BNK : 3;          /*!< [2..0] Banking bits for turn-off delay time                               */
            uint16_t            : 5;
      __IOM uint16_t TDOFF      : 6;            /*!< [13..8] Turn-off delay time of active MOSFET of HBx The HB_TDOFF_BNK
                                                     bits selects the turn-off delay time of the active MOSFET
                                                     of the half-bridge HBx Nominal tDOFF = 53.3 ns x TDOFF[50]D               */
            uint16_t            : 2;
    } bit;
  } TDOFF_HB_CTRL_BNK1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000058) HBx TDOFF configuration                                    */
    
    struct {
      __IOM uint16_t HB_TDOFF_BNK : 3;          /*!< [2..0] Banking bits for turn-off delay time                               */
            uint16_t            : 5;
      __IOM uint16_t TDOFF      : 6;            /*!< [13..8] Turn-off delay time of active MOSFET of HBx The HB_TDOFF_BNK
                                                     bits selects the turn-off delay time of the active MOSFET
                                                     of the half-bridge HBx Nominal tDOFF = 53.3 ns x TDOFF[50]D               */
            uint16_t            : 2;
    } bit;
  } TDOFF_HB_CTRL_BNK2;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000005A) Brake control                                              */
    
    struct {
      __IOM uint16_t OV_BRK_TH  : 3;            /*!< [2..0] Overvoltage brake threshold                                        */
            uint16_t            : 2;
      __IOM uint16_t OV_BRK_EN  : 1;            /*!< [5..5] Overvoltage brake enable                                           */
      __IOM uint16_t PARK_BRK_EN : 1;           /*!< [6..6] Parking brake enable                                               */
      __IOM uint16_t TBLK_BRK   : 1;            /*!< [7..7] Blank time of VDS overvoltage during braking                       */
      __IOM uint16_t VDSTH_BRK  : 1;            /*!< [8..8] VDS Overvoltage for LS1-3 during braking                           */
      __IOM uint16_t SLAM       : 1;            /*!< [9..9] Slam mode                                                          */
      __IOM uint16_t SLAM_LS1_DIS : 1;          /*!< [10..10] LS1 output disable during SLAM mode                              */
      __IOM uint16_t SLAM_LS2_DIS : 1;          /*!< [11..11] LS2 output disable during SLAM mode                              */
      __IOM uint16_t SLAM_LS3_DIS : 1;          /*!< [12..12] LS3 output disable during SLAM mode                              */
            uint16_t            : 3;
    } bit;
  } BRAKE;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000005C) CAN Selective Wake Control                                 */
    
    struct {
      __IOM uint16_t CFG_VAL    : 1;            /*!< [0..0] SWK Configuration valid                                            */
            uint16_t            : 3;
      __IOM uint16_t CANTO_MASK : 1;            /*!< [4..4] CAN Time Out Masking                                               */
      __IOM uint16_t TRIM_EN    : 2;            /*!< [6..5] (Un)locking mechanism of oscillator recalibration                  */
      __IOM uint16_t OSC_CAL    : 1;            /*!< [7..7] Oscillator Calibration Mode                                        */
            uint16_t            : 8;
    } bit;
  } SWK_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000005E) SWK Bit Timing Control                                     */
    
    struct {
      __IOM uint16_t TBIT       : 8;            /*!< [7..0] Number of Time Quanta in a Bit Time                                */
            uint16_t            : 2;
      __IOM uint16_t SP         : 6;            /*!< [15..10] Sampling Point Position                                          */
    } bit;
  } SWK_BTL1_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000060) SWK WUF Identifier bits 28...13                            */
    
    struct {
      __IOM uint16_t ID13       : 1;            /*!< [0..0] WUF Identifier Bit 13                                              */
      __IOM uint16_t ID14       : 1;            /*!< [1..1] WUF Identifier Bit 14                                              */
      __IOM uint16_t ID15       : 1;            /*!< [2..2] WUF Identifier Bit 15                                              */
      __IOM uint16_t ID16       : 1;            /*!< [3..3] WUF Identifier Bit 16                                              */
      __IOM uint16_t ID17       : 1;            /*!< [4..4] WUF Identifier Bit 17                                              */
      __IOM uint16_t ID18       : 1;            /*!< [5..5] WUF Identifier Bit 18                                              */
      __IOM uint16_t ID19       : 1;            /*!< [6..6] WUF Identifier Bit 19                                              */
      __IOM uint16_t ID20       : 1;            /*!< [7..7] WUF Identifier Bit 20                                              */
      __IOM uint16_t ID21       : 1;            /*!< [8..8] WUF Identifier Bit 21                                              */
      __IOM uint16_t ID22       : 1;            /*!< [9..9] WUF Identifier Bit 22                                              */
      __IOM uint16_t ID23       : 1;            /*!< [10..10] WUF Identifier Bit 23                                            */
      __IOM uint16_t ID24       : 1;            /*!< [11..11] WUF Identifier Bit 24                                            */
      __IOM uint16_t ID25       : 1;            /*!< [12..12] WUF Identifier Bit 25                                            */
      __IOM uint16_t ID26       : 1;            /*!< [13..13] WUF Identifier Bit 26                                            */
      __IOM uint16_t ID27       : 1;            /*!< [14..14] WUF Identifier Bit 27                                            */
      __IOM uint16_t ID28       : 1;            /*!< [15..15] WUF Identifier Bit 28                                            */
    } bit;
  } SWK_ID1_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000062) SWK WUF Identifier bits 12...0                             */
    
    struct {
      __IOM uint16_t IDE        : 1;            /*!< [0..0] Identifier Extension Bit                                           */
      __IOM uint16_t RTR        : 1;            /*!< [1..1] Remote Transmission Request Field (acc. ISO11898-22016)            */
      __IOM uint16_t ID0        : 1;            /*!< [2..2] WUF Identifier Bit 0                                               */
      __IOM uint16_t ID1        : 1;            /*!< [3..3] WUF Identifier Bit 1                                               */
      __IOM uint16_t ID2        : 1;            /*!< [4..4] WUF Identifier Bit 2                                               */
      __IOM uint16_t ID3        : 1;            /*!< [5..5] WUF Identifier Bit 3                                               */
      __IOM uint16_t ID4        : 1;            /*!< [6..6] WUF Identifier Bit 4                                               */
            uint16_t            : 1;
      __IOM uint16_t ID5        : 1;            /*!< [8..8] WUF Identifier Bit 5                                               */
      __IOM uint16_t ID6        : 1;            /*!< [9..9] WUF Identifier Bit 6                                               */
      __IOM uint16_t ID7        : 1;            /*!< [10..10] WUF Identifier Bit 7                                             */
      __IOM uint16_t ID8        : 1;            /*!< [11..11] WUF Identifier Bit 8                                             */
      __IOM uint16_t ID9        : 1;            /*!< [12..12] WUF Identifier Bit 9                                             */
      __IOM uint16_t ID10       : 1;            /*!< [13..13] WUF Identifier Bit 10                                            */
      __IOM uint16_t ID11       : 1;            /*!< [14..14] WUF Identifier Bit 11                                            */
      __IOM uint16_t ID12       : 1;            /*!< [15..15] WUF Identifier Bit 12                                            */
    } bit;
  } SWK_ID0_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000064) SWK WUF Identifier Mask bits 28...13                       */
    
    struct {
      __IOM uint16_t MASK_ID13  : 1;            /*!< [0..0] WUF Identifier Mask Bit 13                                         */
      __IOM uint16_t MASK_ID14  : 1;            /*!< [1..1] WUF Identifier Mask Bit 14                                         */
      __IOM uint16_t MASK_ID15  : 1;            /*!< [2..2] WUF Identifier Mask Bit 15                                         */
      __IOM uint16_t MASK_ID16  : 1;            /*!< [3..3] WUF Identifier Mask Bit 16                                         */
      __IOM uint16_t MASK_ID17  : 1;            /*!< [4..4] WUF Identifier Mask Bit 17                                         */
      __IOM uint16_t MASK_ID18  : 1;            /*!< [5..5] WUF Identifier Mask Bit 18                                         */
      __IOM uint16_t MASK_ID19  : 1;            /*!< [6..6] WUF Identifier Mask Bit 19                                         */
      __IOM uint16_t MASK_ID20  : 1;            /*!< [7..7] WUF Identifier Mask Bit 20                                         */
      __IOM uint16_t MASK_ID21  : 1;            /*!< [8..8] WUF Identifier Mask Bit 21                                         */
      __IOM uint16_t MASK_ID22  : 1;            /*!< [9..9] WUF Identifier Mask Bit 22                                         */
      __IOM uint16_t MASK_ID23  : 1;            /*!< [10..10] WUF Identifier Mask Bit 23                                       */
      __IOM uint16_t MASK_ID24  : 1;            /*!< [11..11] WUF Identifier Mask Bit 24                                       */
      __IOM uint16_t MASK_ID25  : 1;            /*!< [12..12] WUF Identifier Mask Bit 25                                       */
      __IOM uint16_t MASK_ID26  : 1;            /*!< [13..13] WUF Identifier Mask Bit 26                                       */
      __IOM uint16_t MASK_ID27  : 1;            /*!< [14..14] WUF Identifier Mask Bit 27                                       */
      __IOM uint16_t MASK_ID28  : 1;            /*!< [15..15] WUF Identifier Mask Bit 28                                       */
    } bit;
  } SWK_MASK_ID1_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000066) SWK WUF Identifier Mask bits 12...0                        */
    
    struct {
            uint16_t            : 2;
      __IOM uint16_t MASK_ID0   : 1;            /*!< [2..2] WUF Identifier Mask Bit 0                                          */
      __IOM uint16_t MASK_ID1   : 1;            /*!< [3..3] WUF Identifier Mask Bit 1                                          */
      __IOM uint16_t MASK_ID2   : 1;            /*!< [4..4] WUF Identifier Mask Bit 2                                          */
      __IOM uint16_t MASK_ID3   : 1;            /*!< [5..5] WUF Identifier Mask Bit 3                                          */
      __IOM uint16_t MASK_ID4   : 1;            /*!< [6..6] WUF Identifier Mask Bit 4                                          */
            uint16_t            : 1;
      __IOM uint16_t MASK_ID5   : 1;            /*!< [8..8] WUF Identifier Mask Bit 5                                          */
      __IOM uint16_t MASK_ID6   : 1;            /*!< [9..9] WUF Identifier Mask Bit 6                                          */
      __IOM uint16_t MASK_ID7   : 1;            /*!< [10..10] WUF Identifier Mask Bit 7                                        */
      __IOM uint16_t MASK_ID8   : 1;            /*!< [11..11] WUF Identifier Mask Bit 8                                        */
      __IOM uint16_t MASK_ID9   : 1;            /*!< [12..12] WUF Identifier Mask Bit 9                                        */
      __IOM uint16_t MASK_ID10  : 1;            /*!< [13..13] WUF Identifier Mask Bit 10                                       */
      __IOM uint16_t MASK_ID11  : 1;            /*!< [14..14] WUF Identifier Mask Bit 11                                       */
      __IOM uint16_t MASK_ID12  : 1;            /*!< [15..15] WUF Identifier Mask Bit 12                                       */
    } bit;
  } SWK_MASK_ID0_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000068) SWK Frame Data Length Code Control                         */
    
    struct {
      __IOM uint16_t DLC        : 4;            /*!< [3..0] Payload length in number of bytes                                  */
            uint16_t            : 12;
    } bit;
  } SWK_DLC_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000006A) SWK Data7-Data6 Register                                   */
    
    struct {
      __IOM uint16_t DATA6      : 8;            /*!< [7..0] Data6 byte content(bit0=LSB; bit7=MSB)                             */
      __IOM uint16_t DATA7      : 8;            /*!< [15..8] Data7 byte content(bit0=LSB; bit7=MSB)                            */
    } bit;
  } SWK_DATA3_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000006C) SWK Data5-Data4 Register                                   */
    
    struct {
      __IOM uint16_t DATA4      : 8;            /*!< [7..0] Data4 byte content(bit0=LSB; bit7=MSB)                             */
      __IOM uint16_t DATA5      : 8;            /*!< [15..8] Data5 byte content(bit0=LSB; bit7=MSB)                            */
    } bit;
  } SWK_DATA2_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000006E) SWK Data3-Data2 Register                                   */
    
    struct {
      __IOM uint16_t DATA2      : 8;            /*!< [7..0] Data2 byte content(bit0=LSB; bit7=MSB)                             */
      __IOM uint16_t DATA3      : 8;            /*!< [15..8] Data3 byte content(bit0=LSB; bit7=MSB)                            */
    } bit;
  } SWK_DATA1_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000070) SWK Data1-Data0 Register                                   */
    
    struct {
      __IOM uint16_t DATA0      : 8;            /*!< [7..0] Data0 byte content(bit0=LSB; bit7=MSB)                             */
      __IOM uint16_t DATA1      : 8;            /*!< [15..8] Data1 byte content(bit0=LSB; bit7=MSB)                            */
    } bit;
  } SWK_DATA0_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000072) CAN FD Configuration Control Register                      */
    
    struct {
      __IOM uint16_t CAN_FD_EN  : 1;            /*!< [0..0] Enable CAN FD Tolerant Mode                                        */
      __IOM uint16_t FD_FILTER  : 3;            /*!< [3..1] CAN FD Dominant Filter Time                                        */
            uint16_t            : 1;
      __IOM uint16_t DIS_ERR_CNT : 1;           /*!< [5..5] Error Counter Disable Function                                     */
            uint16_t            : 10;
    } bit;
  } SWK_CAN_FD_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000074) SWK Oscillator Trimming and option Register                */
    
    struct {
      __IOM uint16_t TRIM_OSC   : 7;            /*!< [6..0] Trimming of oscillator (only writable if                           */
      __IOM uint16_t TEMP_COEF  : 5;            /*!< [11..7] Trimming of temp_coef (only writable if TRIM_EN = '11')           */
            uint16_t            : 2;
      __IOM uint16_t RX_WK_SEL  : 1;            /*!< [14..14] SWK Receiver selection (only accessible if TRIM_EN
                                                     = '11')                                                                   */
            uint16_t            : 1;
    } bit;
  } SWK_OSC_TRIM_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000076) SWK Oscillator Calibration Register                        */
    
    struct {
      __IM  uint16_t OSC_CAL_L  : 8;            /*!< [7..0] Oscillator Calibration Low Register                                */
      __IM  uint16_t OSC_CAL_H  : 8;            /*!< [15..8] Oscillator Calibration High Register                              */
    } bit;
  } SWK_OSC_CAL_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000078) Clock Data Recovery Control Register                       */
    
    struct {
      __IOM uint16_t CDR_EN     : 1;            /*!< [0..0] Enable CDR                                                         */
            uint16_t            : 1;
      __IOM uint16_t SELFILT    : 2;            /*!< [3..2] Select Time Constant of Filter                                     */
            uint16_t            : 1;
      __IOM uint16_t SEL_OSC_CLK : 2;           /*!< [6..5] Input Frequency for CDR module                                     */
            uint16_t            : 9;
    } bit;
  } SWK_CDR_CTRL;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000007A) SWK Clock Data Recovery Limit Control                      */
    
    struct {
      __IOM uint16_t CDR_LIM_L  : 8;            /*!< [7..0] Lower Bit Time Detection Range of Clock and Data                   */
      __IOM uint16_t CDR_LIM_H  : 8;            /*!< [15..8] Upper Bit Time Detection Range of Clock and Data                  */
    } bit;
  } SWK_CDR_LIMIT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000007C) Supply Voltage Fail Status                                 */
    
    struct {
      __IOM uint16_t VCC1_WARN  : 1;            /*!< [0..0] VCC1 Undervoltage Prewarning                                       */
      __IOM uint16_t VCC1_OV    : 1;            /*!< [1..1] VCC1 Overvoltage Detection                                         */
      __IOM uint16_t VCC1_UV    : 1;            /*!< [2..2] VCC1 UV-Detection (due to Vrtx reset)                              */
      __IOM uint16_t VCC1_SC    : 1;            /*!< [3..3] VCC1 SC                                                            */
      __IOM uint16_t CP_UV      : 1;            /*!< [4..4] CP_UV                                                              */
      __IOM uint16_t VS_OV      : 1;            /*!< [5..5] VS Overvoltage Detection (VS,OV)                                   */
      __IOM uint16_t VS_UV      : 1;            /*!< [6..6] VS Undervoltage Detection (VS,UV)                                  */
      __IOM uint16_t VSINT_OV   : 1;            /*!< [7..7] VSINT OV-Detection                                                 */
      __IOM uint16_t VSINT_UV   : 1;            /*!< [8..8] VSINT UV-Detection                                                 */
      __IOM uint16_t HS_OV      : 1;            /*!< [9..9] HS Supply OV-Detection                                             */
      __IOM uint16_t HS_UV      : 1;            /*!< [10..10] HS Supply UV-Detection                                           */
      __IOM uint16_t VCC1_UV_FS : 1;            /*!< [11..11] 4th consecutive VCC1 UV-Detection                                */
      __IOM uint16_t CP_OT      : 1;            /*!< [12..12] Charge pump overtemperature                                      */
            uint16_t            : 2;
      __IOM uint16_t POR        : 1;            /*!< [15..15] Power-On reset detection                                         */
    } bit;
  } SUP_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000007E) Thermal Protection Status                                  */
    
    struct {
      __IOM uint16_t TPW        : 1;            /*!< [0..0] Thermal Pre Warning                                                */
      __IOM uint16_t TSD1       : 1;            /*!< [1..1] TSD1 Thermal Shut-Down Detection                                   */
      __IOM uint16_t TSD2       : 1;            /*!< [2..2] TSD2 Thermal Shut-Down Detection                                   */
      __IOM uint16_t TSD2_SAFE  : 1;            /*!< [3..3] TSD2 Thermal Shut-Down Safe State Detection                        */
            uint16_t            : 12;
    } bit;
  } THERM_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000080) Device Information Status                                  */
    
    struct {
      __IOM uint16_t FAILURE    : 1;            /*!< [0..0] Failure detection                                                  */
      __IOM uint16_t SPI_FAIL   : 1;            /*!< [1..1] SPI Fail Information                                               */
      __IOM uint16_t WD_FAIL    : 2;            /*!< [3..2] Number of WD-Failure Events                                        */
      __IOM uint16_t SW_DEV     : 1;            /*!< [4..4] Status of Operating Mode                                           */
            uint16_t            : 1;
      __IOM uint16_t DEV_STAT   : 2;            /*!< [7..6] Device Status before Restart Mode                                  */
      __IOM uint16_t CRC_FAIL   : 1;            /*!< [8..8] CRC Fail Information1)                                             */
      __IM  uint16_t CRC_STAT   : 1;            /*!< [9..9] CRC STAT Information                                               */
            uint16_t            : 6;
    } bit;
  } DEV_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000082) Bus Communication Status                                   */
    
    struct {
      __IOM uint16_t VCAN_UV    : 1;            /*!< [0..0] Under Voltage CAN Bus Supply                                       */
      __IOM uint16_t CAN_FAIL   : 2;            /*!< [2..1] CAN failure status                                                 */
      __IOM uint16_t SYSERR     : 1;            /*!< [3..3] SWK System Error                                                   */
      __IOM uint16_t CANTO      : 1;            /*!< [4..4] CAN Time Out Detection                                             */
            uint16_t            : 11;
    } bit;
  } BUS_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000084) Wake-up Source and Information Status                      */
    
    struct {
            uint16_t            : 3;
      __IOM uint16_t WK4_WU     : 1;            /*!< [3..3] Wake up via WK4                                                    */
      __IOM uint16_t WK5_WU     : 1;            /*!< [4..4] Wake up via WK5                                                    */
            uint16_t            : 2;
      __IOM uint16_t TIMER1_WU  : 1;            /*!< [7..7] Wake up via Timer1                                                 */
      __IOM uint16_t TIMER2_WU  : 1;            /*!< [8..8] Wake up via Timer2                                                 */
      __IOM uint16_t CAN_WU     : 1;            /*!< [9..9] Wake up via CAN Bus                                                */
            uint16_t            : 6;
    } bit;
  } WK_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000086) WK Input Level                                             */
    
    struct {
            uint16_t            : 3;
      __IM  uint16_t WK4_LVL    : 1;            /*!< [3..3] Status of WK4                                                      */
      __IM  uint16_t WK5_LVL    : 1;            /*!< [4..4] Status of WK5                                                      */
            uint16_t            : 11;
    } bit;
  } WK_LVL_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000088) High-Side Switch Status                                    */
    
    struct {
      __IOM uint16_t HS1_OC     : 1;            /*!< [0..0] Overcurrent Detection on HS1                                       */
      __IOM uint16_t HS2_OC     : 1;            /*!< [1..1] Overcurrent Detection on HS2                                       */
      __IOM uint16_t HS3_OC     : 1;            /*!< [2..2] Overcurrent Detection on HS3                                       */
            uint16_t            : 2;
      __IOM uint16_t HS1_OL     : 1;            /*!< [5..5] Open-Load Detection on HS1                                         */
      __IOM uint16_t HS2_OL     : 1;            /*!< [6..6] Open-Load Detection on HS2                                         */
      __IOM uint16_t HS3_OL     : 1;            /*!< [7..7] Open-Load Detection on HS3                                         */
            uint16_t            : 2;
      __IOM uint16_t HS1_OT     : 1;            /*!< [10..10] Overtemperature Detection on HS1                                 */
      __IOM uint16_t HS2_OT     : 1;            /*!< [11..11] Overtemperature Detection on HS2                                 */
      __IOM uint16_t HS3_OT     : 1;            /*!< [12..12] Overtemperature Detection on HS3                                 */
            uint16_t            : 3;
    } bit;
  } HS_OL_OC_OT_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000008A) General Status register                                    */
    
    struct {
      __IM  uint16_t PWM1STAT   : 1;            /*!< [0..0] PWM1/CRC status                                                    */
      __IM  uint16_t PWM2STAT   : 1;            /*!< [1..1] PWM2 Status                                                        */
      __IM  uint16_t PWM3STAT   : 1;            /*!< [2..2] PWM3 status                                                        */
      __IM  uint16_t PWM4STAT   : 1;            /*!< [3..3] PWM4 Status                                                        */
      __IM  uint16_t PWM5STAT   : 1;            /*!< [4..4] PWM5 status                                                        */
      __IM  uint16_t PWM6STAT   : 1;            /*!< [5..5] PWM6 status                                                        */
      __IM  uint16_t HB1VOUT    : 1;            /*!< [6..6] Voltage level at VSH1 when HB1MODE[10] = 11 and CPEN=1             */
      __IM  uint16_t HB2VOUT    : 1;            /*!< [7..7] Voltage level at VSH2 when HB2MODE[10] = 11 and CPEN=1             */
      __IM  uint16_t HB3VOUT    : 1;            /*!< [8..8] Voltage level at VSH3 when HB3MODE[10] = 11 and CPEN=1             */
            uint16_t            : 7;
    } bit;
  } GEN_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000008C) Turn-on/off delay regulation register                      */
    
    struct {
      __IM  uint16_t TDREG1     : 1;            /*!< [0..0] HB1 Regulation of turn-on/off delay                                */
      __IM  uint16_t TDREG2     : 1;            /*!< [1..1] HB2 Regulation of turn-on/off delay                                */
      __IM  uint16_t TDREG3     : 1;            /*!< [2..2] HB3 Regulation of turn-on/off delay                                */
            uint16_t            : 1;
      __IM  uint16_t IPCHG1_ST  : 1;            /*!< [4..4] HB1 precharge status                                               */
      __IM  uint16_t IPCHG2_ST  : 1;            /*!< [5..5] HB2 precharge status                                               */
      __IM  uint16_t IPCHG3_ST  : 1;            /*!< [6..6] HB3 precharge status                                               */
            uint16_t            : 1;
      __IM  uint16_t IPDCHG1_ST : 1;            /*!< [8..8] HB1 predischarge status                                            */
      __IM  uint16_t IPDCHG2_ST : 1;            /*!< [9..9] HB2 predischarge status                                            */
      __IM  uint16_t IPDCHG3_ST : 1;            /*!< [10..10] HB3 predischarge status                                          */
            uint16_t            : 5;
    } bit;
  } TDREG;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000008E) Drain-source overvoltage                                   */
    
    struct {
      __IOM uint16_t HS1DSOV    : 1;            /*!< [0..0] Drain-source overvoltage on high-side 1                            */
      __IOM uint16_t LS1DSOV    : 1;            /*!< [1..1] Drain-source overvoltage on low-side 1                             */
      __IOM uint16_t HS2DSOV    : 1;            /*!< [2..2] Drain-source overvoltage on high-side 2                            */
      __IOM uint16_t LS2DSOV    : 1;            /*!< [3..3] Drain-source overvoltage on low-side 2                             */
      __IOM uint16_t HS3DSOV    : 1;            /*!< [4..4] Drain-source overvoltage on high-side 3                            */
      __IOM uint16_t LS3DSOV    : 1;            /*!< [5..5] Drain-source overvoltage on low-side 3                             */
            uint16_t            : 2;
      __IOM uint16_t LS1DSOV_BRK : 1;           /*!< [8..8] Drain-source overvoltage on low-side 1 during braking              */
      __IOM uint16_t LS2DSOV_BRK : 1;           /*!< [9..9] Drain-source overvoltage on low-side 2 during braking              */
      __IOM uint16_t LS3DSOV_BRK : 1;           /*!< [10..10] Drain-source overvoltage on low-side 3 during braking            */
            uint16_t            : 1;
      __IOM uint16_t VSOVBRAKE_ST : 1;          /*!< [12..12] VS Brake status                                                  */
      __IOM uint16_t VSINTOVBRAKE_ST : 1;       /*!< [13..13] VSINT Brake status                                               */
      __IOM uint16_t OC_CSA     : 1;            /*!< [14..14] CSA Overcurrent detection                                        */
            uint16_t            : 1;
    } bit;
  } DSOV;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000090) Effective MOSFET turn.on/off delay - HB1                   */
    
    struct {
      __IM  uint16_t TDON1EFF   : 6;            /*!< [5..0] Effective active MOSFET turn-on delay HB1 Nominal effective
                                                     tDON1 = 53.3 ns x TDON1EFF[50]D                                           */
            uint16_t            : 2;
      __IM  uint16_t TDOFF1EFF  : 6;            /*!< [13..8] Effective active MOSFET turn-off delay HB1                        */
            uint16_t            : 2;
    } bit;
  } EFF_TDON_OFF1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000092) Effective MOSFET turn.on/off delay - HB 2                  */
    
    struct {
      __IM  uint16_t TDON2EFF   : 6;            /*!< [5..0] Effective active MOSFET turn-on delay HB2 Nominal effective
                                                     tDON2 = 53.3 ns x TDON2EFF[50]D                                           */
            uint16_t            : 2;
      __IM  uint16_t TDOFF2EFF  : 6;            /*!< [13..8] Effective active MOSFET turn-off delay HB2                        */
            uint16_t            : 2;
    } bit;
  } EFF_TDON_OFF2;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000094) Effective MOSFET turn.on/off delay - HB3                   */
    
    struct {
      __IM  uint16_t TDON3EFF   : 6;            /*!< [5..0] Effective active MOSFET turn-on delay HB3 Nominal effective
                                                     tDON3 = 53.3 ns x TDON3EFF[50]D                                           */
            uint16_t            : 2;
      __IM  uint16_t TDOFF3EFF  : 6;            /*!< [13..8] Effective active MOSFET turn-off delay HB3 Nominal effective
                                                     tDOFF3 = 53.3 ns x TDO3EFF[138]D                                          */
            uint16_t            : 2;
    } bit;
  } EFF_TDON_OFF3;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000096) MOSFET rise/fall time - HB1                                */
    
    struct {
      __IM  uint16_t TRISE1     : 6;            /*!< [5..0] Active MOSFET rise time HB1                                        */
            uint16_t            : 2;
      __IM  uint16_t TFALL1     : 6;            /*!< [13..8] Active MOSFET fall time HB1                                       */
            uint16_t            : 2;
    } bit;
  } TRISE_FALL1;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x00000098) MOSFET rise/fall time - HB2                                */
    
    struct {
      __IM  uint16_t TRISE2     : 6;            /*!< [5..0] Active MOSFET rise time HB2                                        */
            uint16_t            : 2;
      __IM  uint16_t TFALL2     : 6;            /*!< [13..8] Active MOSFET fall time HB2                                       */
            uint16_t            : 2;
    } bit;
  } TRISE_FALL2;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000009A) MOSFET rise/fall time - HB3                                */
    
    struct {
      __IM  uint16_t TRISE3     : 6;            /*!< [5..0] Active MOSFET rise time HB3                                        */
            uint16_t            : 2;
      __IM  uint16_t TFALL3     : 6;            /*!< [13..8] Active MOSFET fall time HB3                                       */
            uint16_t            : 2;
    } bit;
  } TRISE_FALL3;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000009C) Selective Wake Status                                      */
    
    struct {
            uint16_t            : 2;
      __IM  uint16_t SWK_SET    : 1;            /*!< [2..2] Selective Wake Activity                                            */
      __IM  uint16_t CANSIL     : 1;            /*!< [3..3] CAN Silent Time during SWK operation                               */
      __IOM uint16_t WUF        : 1;            /*!< [4..4] SWK Wake-up Frame Detection                                        */
      __IOM uint16_t WUP        : 1;            /*!< [5..5] Wake-up Pattern Detection                                          */
      __IM  uint16_t SYNC       : 1;            /*!< [6..6] Synchronisation (at least one CAN frame without fail
                                                     must have been received)                                                  */
            uint16_t            : 9;
    } bit;
  } SWK_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x0000009E) Selective Wake ECNT Status                                 */
    
    struct {
      __IM  uint16_t ECNT       : 6;            /*!< [5..0] SWK CAN Frame Error Counter                                        */
            uint16_t            : 10;
    } bit;
  } SWK_ECNT_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x000000A0) Selective Wake CDR Status                                  */
    
    struct {
            uint16_t            : 4;
      __IM  uint16_t N_AVG      : 12;           /*!< [15..4] Output Value from Filter Block                                    */
    } bit;
  } SWK_CDR_STAT;
  
  union {
    __IOM uint16_t reg;                         /*!< (@ 0x000000A2) Family and Product Identification Register                 */
    
    struct {
      __IM  uint16_t PROD       : 7;            /*!< [6..0] Device Product Identifier                                          */
      __IM  uint16_t FAM        : 4;            /*!< [10..7] Device Family Identifier                                          */
            uint16_t            : 5;
    } bit;
  } FAM_PROD_STAT;
}
TLE9563_Type;                                 /*!< Size = 164 (0xa4)                                                         */


/** @} */ /* End of group Device_Peripheral_peripherals */


/* =========================================================================================================================== */
/* ================                          Device Specific Peripheral Address Map                           ================ */
/* =========================================================================================================================== */


/** @addtogroup Device_Peripheral_peripheralAddr
  * @{
  */

#define TLE9563_BASE                0x00000000UL

/** @} */ /* End of group Device_Peripheral_peripheralAddr */


/* =========================================================================================================================== */
/* ================                                  Peripheral declaration                                   ================ */
/* =========================================================================================================================== */


/** @addtogroup Device_Peripheral_declaration
  * @{
  */

extern TLE9563_Type* TLE9563;

/** @} */ /* End of group Device_Peripheral_declaration */


/* =========================================================================================================================== */
/* ================                                Pos/Mask Peripheral Section                                ================ */
/* =========================================================================================================================== */


/** @addtogroup PosMask_peripherals
  * @{
  */


/* =========================================================================================================================== */
/* ================                                          TLE9563                                          ================ */
/* =========================================================================================================================== */

/* =======================================================  M_S_CTRL  ======================================================== */
#define TLE9563_M_S_CTRL_MODE_Pos         (14UL)                    /*!< MODE (Bit 14)                                         */
#define TLE9563_M_S_CTRL_MODE_Msk         (0xc000UL)                /*!< MODE (Bitfield-Mask: 0x03)                            */
#define TLE9563_M_S_CTRL_VCC1_OV_MOD_Pos  (9UL)                     /*!< VCC1_OV_MOD (Bit 9)                                   */
#define TLE9563_M_S_CTRL_VCC1_OV_MOD_Msk  (0x600UL)                 /*!< VCC1_OV_MOD (Bitfield-Mask: 0x03)                     */
#define TLE9563_M_S_CTRL_RSTN_HYS_Pos     (7UL)                     /*!< RSTN_HYS (Bit 7)                                      */
#define TLE9563_M_S_CTRL_RSTN_HYS_Msk     (0x80UL)                  /*!< RSTN_HYS (Bitfield-Mask: 0x01)                        */
#define TLE9563_M_S_CTRL_I_PEAK_TH_Pos    (5UL)                     /*!< I_PEAK_TH (Bit 5)                                     */
#define TLE9563_M_S_CTRL_I_PEAK_TH_Msk    (0x20UL)                  /*!< I_PEAK_TH (Bitfield-Mask: 0x01)                       */
#define TLE9563_M_S_CTRL_VCC1_RT_Pos      (0UL)                     /*!< VCC1_RT (Bit 0)                                       */
#define TLE9563_M_S_CTRL_VCC1_RT_Msk      (0x3UL)                   /*!< VCC1_RT (Bitfield-Mask: 0x03)                         */
/* ========================================================  HW_CTRL  ======================================================== */
#define TLE9563_HW_CTRL_TSD2_DEL_Pos      (12UL)                    /*!< TSD2_DEL (Bit 12)                                     */
#define TLE9563_HW_CTRL_TSD2_DEL_Msk      (0x1000UL)                /*!< TSD2_DEL (Bitfield-Mask: 0x01)                        */
#define TLE9563_HW_CTRL_VS_OV_SEL_Pos     (11UL)                    /*!< VS_OV_SEL (Bit 11)                                    */
#define TLE9563_HW_CTRL_VS_OV_SEL_Msk     (0x800UL)                 /*!< VS_OV_SEL (Bitfield-Mask: 0x01)                       */
#define TLE9563_HW_CTRL_SH_DISABLE_Pos    (10UL)                    /*!< SH_DISABLE (Bit 10)                                   */
#define TLE9563_HW_CTRL_SH_DISABLE_Msk    (0x400UL)                 /*!< SH_DISABLE (Bitfield-Mask: 0x01)                      */
#define TLE9563_HW_CTRL_RSTN_DEL_Pos      (9UL)                     /*!< RSTN_DEL (Bit 9)                                      */
#define TLE9563_HW_CTRL_RSTN_DEL_Msk      (0x200UL)                 /*!< RSTN_DEL (Bitfield-Mask: 0x01)                        */
#define TLE9563_HW_CTRL_SOFT_RESET_RO_Pos (6UL)                     /*!< SOFT_RESET_RO (Bit 6)                                 */
#define TLE9563_HW_CTRL_SOFT_RESET_RO_Msk (0x40UL)                  /*!< SOFT_RESET_RO (Bitfield-Mask: 0x01)                   */
#define TLE9563_HW_CTRL_WD_STM_EN_1_Pos   (2UL)                     /*!< WD_STM_EN_1 (Bit 2)                                   */
#define TLE9563_HW_CTRL_WD_STM_EN_1_Msk   (0x4UL)                   /*!< WD_STM_EN_1 (Bitfield-Mask: 0x01)                     */
/* ========================================================  WD_CTRL  ======================================================== */
#define TLE9563_WD_CTRL_CHECKSUM_Pos      (15UL)                    /*!< CHECKSUM (Bit 15)                                     */
#define TLE9563_WD_CTRL_CHECKSUM_Msk      (0x8000UL)                /*!< CHECKSUM (Bitfield-Mask: 0x01)                        */
#define TLE9563_WD_CTRL_WD_STM_EN_0_Pos   (6UL)                     /*!< WD_STM_EN_0 (Bit 6)                                   */
#define TLE9563_WD_CTRL_WD_STM_EN_0_Msk   (0x40UL)                  /*!< WD_STM_EN_0 (Bitfield-Mask: 0x01)                     */
#define TLE9563_WD_CTRL_WD_CFG_Pos        (5UL)                     /*!< WD_CFG (Bit 5)                                        */
#define TLE9563_WD_CTRL_WD_CFG_Msk        (0x20UL)                  /*!< WD_CFG (Bitfield-Mask: 0x01)                          */
#define TLE9563_WD_CTRL_WD_EN_WK_BUS_Pos  (4UL)                     /*!< WD_EN_WK_BUS (Bit 4)                                  */
#define TLE9563_WD_CTRL_WD_EN_WK_BUS_Msk  (0x10UL)                  /*!< WD_EN_WK_BUS (Bitfield-Mask: 0x01)                    */
#define TLE9563_WD_CTRL_WD_TIMER_Pos      (0UL)                     /*!< WD_TIMER (Bit 0)                                      */
#define TLE9563_WD_CTRL_WD_TIMER_Msk      (0x7UL)                   /*!< WD_TIMER (Bitfield-Mask: 0x07)                        */
/* =======================================================  BUS_CTRL  ======================================================== */
#define TLE9563_BUS_CTRL_CAN_Pos          (0UL)                     /*!< CAN (Bit 0)                                           */
#define TLE9563_BUS_CTRL_CAN_Msk          (0x7UL)                   /*!< CAN (Bitfield-Mask: 0x07)                             */
/* =====================================================  WK_CTRL_BNK3  ====================================================== */
#define TLE9563_WK_CTRL_BNK3_WK_FILT_Pos  (11UL)                    /*!< WK_FILT (Bit 11)                                      */
#define TLE9563_WK_CTRL_BNK3_WK_FILT_Msk  (0x3800UL)                /*!< WK_FILT (Bitfield-Mask: 0x07)                         */
#define TLE9563_WK_CTRL_BNK3_WK_PUPD_Pos  (9UL)                     /*!< WK_PUPD (Bit 9)                                       */
#define TLE9563_WK_CTRL_BNK3_WK_PUPD_Msk  (0x600UL)                 /*!< WK_PUPD (Bitfield-Mask: 0x03)                         */
#define TLE9563_WK_CTRL_BNK3_WK_EN_Pos    (5UL)                     /*!< WK_EN (Bit 5)                                         */
#define TLE9563_WK_CTRL_BNK3_WK_EN_Msk    (0x60UL)                  /*!< WK_EN (Bitfield-Mask: 0x03)                           */
#define TLE9563_WK_CTRL_BNK3_WK_BNK_Pos   (0UL)                     /*!< WK_BNK (Bit 0)                                        */
#define TLE9563_WK_CTRL_BNK3_WK_BNK_Msk   (0x7UL)                   /*!< WK_BNK (Bitfield-Mask: 0x07)                          */
/* =====================================================  WK_CTRL_BNK4  ====================================================== */
#define TLE9563_WK_CTRL_BNK4_WK_FILT_Pos  (11UL)                    /*!< WK_FILT (Bit 11)                                      */
#define TLE9563_WK_CTRL_BNK4_WK_FILT_Msk  (0x3800UL)                /*!< WK_FILT (Bitfield-Mask: 0x07)                         */
#define TLE9563_WK_CTRL_BNK4_WK_PUPD_Pos  (9UL)                     /*!< WK_PUPD (Bit 9)                                       */
#define TLE9563_WK_CTRL_BNK4_WK_PUPD_Msk  (0x600UL)                 /*!< WK_PUPD (Bitfield-Mask: 0x03)                         */
#define TLE9563_WK_CTRL_BNK4_WK_EN_Pos    (5UL)                     /*!< WK_EN (Bit 5)                                         */
#define TLE9563_WK_CTRL_BNK4_WK_EN_Msk    (0x60UL)                  /*!< WK_EN (Bitfield-Mask: 0x03)                           */
#define TLE9563_WK_CTRL_BNK4_WK_BNK_Pos   (0UL)                     /*!< WK_BNK (Bit 0)                                        */
#define TLE9563_WK_CTRL_BNK4_WK_BNK_Msk   (0x7UL)                   /*!< WK_BNK (Bitfield-Mask: 0x07)                          */
/* ======================================================  TIMER_CTRL  ======================================================= */
#define TLE9563_TIMER_CTRL_TIMER2_ON_Pos  (13UL)                    /*!< TIMER2_ON (Bit 13)                                    */
#define TLE9563_TIMER_CTRL_TIMER2_ON_Msk  (0xe000UL)                /*!< TIMER2_ON (Bitfield-Mask: 0x07)                       */
#define TLE9563_TIMER_CTRL_TIMER2_PER_Pos (9UL)                     /*!< TIMER2_PER (Bit 9)                                    */
#define TLE9563_TIMER_CTRL_TIMER2_PER_Msk (0xe00UL)                 /*!< TIMER2_PER (Bitfield-Mask: 0x07)                      */
#define TLE9563_TIMER_CTRL_CYCWK_Pos      (7UL)                     /*!< CYCWK (Bit 7)                                         */
#define TLE9563_TIMER_CTRL_CYCWK_Msk      (0x180UL)                 /*!< CYCWK (Bitfield-Mask: 0x03)                           */
#define TLE9563_TIMER_CTRL_TIMER1_ON_Pos  (4UL)                     /*!< TIMER1_ON (Bit 4)                                     */
#define TLE9563_TIMER_CTRL_TIMER1_ON_Msk  (0x70UL)                  /*!< TIMER1_ON (Bitfield-Mask: 0x07)                       */
#define TLE9563_TIMER_CTRL_TIMER1_PER_Pos (0UL)                     /*!< TIMER1_PER (Bit 0)                                    */
#define TLE9563_TIMER_CTRL_TIMER1_PER_Msk (0x7UL)                   /*!< TIMER1_PER (Bitfield-Mask: 0x07)                      */
/* ======================================================  SW_SD_CTRL  ======================================================= */
#define TLE9563_SW_SD_CTRL_HS3_OV_REC_Pos (14UL)                    /*!< HS3_OV_REC (Bit 14)                                   */
#define TLE9563_SW_SD_CTRL_HS3_OV_REC_Msk (0x4000UL)                /*!< HS3_OV_REC (Bitfield-Mask: 0x01)                      */
#define TLE9563_SW_SD_CTRL_HS2_OV_REC_Pos (13UL)                    /*!< HS2_OV_REC (Bit 13)                                   */
#define TLE9563_SW_SD_CTRL_HS2_OV_REC_Msk (0x2000UL)                /*!< HS2_OV_REC (Bitfield-Mask: 0x01)                      */
#define TLE9563_SW_SD_CTRL_HS1_OV_REC_Pos (12UL)                    /*!< HS1_OV_REC (Bit 12)                                   */
#define TLE9563_SW_SD_CTRL_HS1_OV_REC_Msk (0x1000UL)                /*!< HS1_OV_REC (Bitfield-Mask: 0x01)                      */
#define TLE9563_SW_SD_CTRL_HS_OT_SD_DIS_Pos (11UL)                  /*!< HS_OT_SD_DIS (Bit 11)                                 */
#define TLE9563_SW_SD_CTRL_HS_OT_SD_DIS_Msk (0x800UL)               /*!< HS_OT_SD_DIS (Bitfield-Mask: 0x01)                    */
#define TLE9563_SW_SD_CTRL_HS3_OV_SDN_DIS_Pos (9UL)                 /*!< HS3_OV_SDN_DIS (Bit 9)                                */
#define TLE9563_SW_SD_CTRL_HS3_OV_SDN_DIS_Msk (0x200UL)             /*!< HS3_OV_SDN_DIS (Bitfield-Mask: 0x01)                  */
#define TLE9563_SW_SD_CTRL_HS2_OV_SDN_DIS_Pos (8UL)                 /*!< HS2_OV_SDN_DIS (Bit 8)                                */
#define TLE9563_SW_SD_CTRL_HS2_OV_SDN_DIS_Msk (0x100UL)             /*!< HS2_OV_SDN_DIS (Bitfield-Mask: 0x01)                  */
#define TLE9563_SW_SD_CTRL_HS1_OV_SDN_DIS_Pos (7UL)                 /*!< HS1_OV_SDN_DIS (Bit 7)                                */
#define TLE9563_SW_SD_CTRL_HS1_OV_SDN_DIS_Msk (0x80UL)              /*!< HS1_OV_SDN_DIS (Bitfield-Mask: 0x01)                  */
#define TLE9563_SW_SD_CTRL_HS_OV_SDS_DIS_Pos (6UL)                  /*!< HS_OV_SDS_DIS (Bit 6)                                 */
#define TLE9563_SW_SD_CTRL_HS_OV_SDS_DIS_Msk (0x40UL)               /*!< HS_OV_SDS_DIS (Bitfield-Mask: 0x01)                   */
#define TLE9563_SW_SD_CTRL_HS_UV_SD_DIS_Pos (5UL)                   /*!< HS_UV_SD_DIS (Bit 5)                                  */
#define TLE9563_SW_SD_CTRL_HS_UV_SD_DIS_Msk (0x20UL)                /*!< HS_UV_SD_DIS (Bitfield-Mask: 0x01)                    */
#define TLE9563_SW_SD_CTRL_HS_UV_REC_Pos  (3UL)                     /*!< HS_UV_REC (Bit 3)                                     */
#define TLE9563_SW_SD_CTRL_HS_UV_REC_Msk  (0x8UL)                   /*!< HS_UV_REC (Bitfield-Mask: 0x01)                       */
/* ========================================================  HS_CTRL  ======================================================== */
#define TLE9563_HS_CTRL_HS3_Pos           (8UL)                     /*!< HS3 (Bit 8)                                           */
#define TLE9563_HS_CTRL_HS3_Msk           (0xf00UL)                 /*!< HS3 (Bitfield-Mask: 0x0f)                             */
#define TLE9563_HS_CTRL_HS2_Pos           (4UL)                     /*!< HS2 (Bit 4)                                           */
#define TLE9563_HS_CTRL_HS2_Msk           (0xf0UL)                  /*!< HS2 (Bitfield-Mask: 0x0f)                             */
#define TLE9563_HS_CTRL_HS1_Pos           (0UL)                     /*!< HS1 (Bit 0)                                           */
#define TLE9563_HS_CTRL_HS1_Msk           (0xfUL)                   /*!< HS1 (Bitfield-Mask: 0x0f)                             */
/* =======================================================  INT_MASK  ======================================================== */
#define TLE9563_INT_MASK_INTN_CYC_EN_Pos  (8UL)                     /*!< INTN_CYC_EN (Bit 8)                                   */
#define TLE9563_INT_MASK_INTN_CYC_EN_Msk  (0x100UL)                 /*!< INTN_CYC_EN (Bitfield-Mask: 0x01)                     */
#define TLE9563_INT_MASK_WD_SDM_DISABLE_Pos (7UL)                   /*!< WD_SDM_DISABLE (Bit 7)                                */
#define TLE9563_INT_MASK_WD_SDM_DISABLE_Msk (0x80UL)                /*!< WD_SDM_DISABLE (Bitfield-Mask: 0x01)                  */
#define TLE9563_INT_MASK_WD_SDM_Pos       (6UL)                     /*!< WD_SDM (Bit 6)                                        */
#define TLE9563_INT_MASK_WD_SDM_Msk       (0x40UL)                  /*!< WD_SDM (Bitfield-Mask: 0x01)                          */
#define TLE9563_INT_MASK_SPI_CRC_FAIL_Pos (5UL)                     /*!< SPI_CRC_FAIL (Bit 5)                                  */
#define TLE9563_INT_MASK_SPI_CRC_FAIL_Msk (0x20UL)                  /*!< SPI_CRC_FAIL (Bitfield-Mask: 0x01)                    */
#define TLE9563_INT_MASK_BD_STAT_Pos      (4UL)                     /*!< BD_STAT (Bit 4)                                       */
#define TLE9563_INT_MASK_BD_STAT_Msk      (0x10UL)                  /*!< BD_STAT (Bitfield-Mask: 0x01)                         */
#define TLE9563_INT_MASK_HS_STAT_Pos      (3UL)                     /*!< HS_STAT (Bit 3)                                       */
#define TLE9563_INT_MASK_HS_STAT_Msk      (0x8UL)                   /*!< HS_STAT (Bitfield-Mask: 0x01)                         */
#define TLE9563_INT_MASK_BUS_STAT_Pos     (2UL)                     /*!< BUS_STAT (Bit 2)                                      */
#define TLE9563_INT_MASK_BUS_STAT_Msk     (0x4UL)                   /*!< BUS_STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_INT_MASK_TEMP_STAT_Pos    (1UL)                     /*!< TEMP_STAT (Bit 1)                                     */
#define TLE9563_INT_MASK_TEMP_STAT_Msk    (0x2UL)                   /*!< TEMP_STAT (Bitfield-Mask: 0x01)                       */
#define TLE9563_INT_MASK_SUPPLY_STAT_Pos  (0UL)                     /*!< SUPPLY_STAT (Bit 0)                                   */
#define TLE9563_INT_MASK_SUPPLY_STAT_Msk  (0x1UL)                   /*!< SUPPLY_STAT (Bitfield-Mask: 0x01)                     */
/* =====================================================  PWM_CTRL_BNK0  ===================================================== */
#define TLE9563_PWM_CTRL_BNK0_PWM_FREQ_Pos (14UL)                   /*!< PWM_FREQ (Bit 14)                                     */
#define TLE9563_PWM_CTRL_BNK0_PWM_FREQ_Msk (0x4000UL)               /*!< PWM_FREQ (Bitfield-Mask: 0x01)                        */
#define TLE9563_PWM_CTRL_BNK0_PWM_DC_Pos  (4UL)                     /*!< PWM_DC (Bit 4)                                        */
#define TLE9563_PWM_CTRL_BNK0_PWM_DC_Msk  (0x3ff0UL)                /*!< PWM_DC (Bitfield-Mask: 0x3ff)                         */
#define TLE9563_PWM_CTRL_BNK0_PWM_BNK_Pos (0UL)                     /*!< PWM_BNK (Bit 0)                                       */
#define TLE9563_PWM_CTRL_BNK0_PWM_BNK_Msk (0x7UL)                   /*!< PWM_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  PWM_CTRL_BNK1  ===================================================== */
#define TLE9563_PWM_CTRL_BNK1_PWM_FREQ_Pos (14UL)                   /*!< PWM_FREQ (Bit 14)                                     */
#define TLE9563_PWM_CTRL_BNK1_PWM_FREQ_Msk (0x4000UL)               /*!< PWM_FREQ (Bitfield-Mask: 0x01)                        */
#define TLE9563_PWM_CTRL_BNK1_PWM_DC_Pos  (4UL)                     /*!< PWM_DC (Bit 4)                                        */
#define TLE9563_PWM_CTRL_BNK1_PWM_DC_Msk  (0x3ff0UL)                /*!< PWM_DC (Bitfield-Mask: 0x3ff)                         */
#define TLE9563_PWM_CTRL_BNK1_PWM_BNK_Pos (0UL)                     /*!< PWM_BNK (Bit 0)                                       */
#define TLE9563_PWM_CTRL_BNK1_PWM_BNK_Msk (0x7UL)                   /*!< PWM_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  PWM_CTRL_BNK2  ===================================================== */
#define TLE9563_PWM_CTRL_BNK2_PWM_FREQ_Pos (14UL)                   /*!< PWM_FREQ (Bit 14)                                     */
#define TLE9563_PWM_CTRL_BNK2_PWM_FREQ_Msk (0x4000UL)               /*!< PWM_FREQ (Bitfield-Mask: 0x01)                        */
#define TLE9563_PWM_CTRL_BNK2_PWM_DC_Pos  (4UL)                     /*!< PWM_DC (Bit 4)                                        */
#define TLE9563_PWM_CTRL_BNK2_PWM_DC_Msk  (0x3ff0UL)                /*!< PWM_DC (Bitfield-Mask: 0x3ff)                         */
#define TLE9563_PWM_CTRL_BNK2_PWM_BNK_Pos (0UL)                     /*!< PWM_BNK (Bit 0)                                       */
#define TLE9563_PWM_CTRL_BNK2_PWM_BNK_Msk (0x7UL)                   /*!< PWM_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  PWM_CTRL_BNK3  ===================================================== */
#define TLE9563_PWM_CTRL_BNK3_PWM_FREQ_Pos (14UL)                   /*!< PWM_FREQ (Bit 14)                                     */
#define TLE9563_PWM_CTRL_BNK3_PWM_FREQ_Msk (0x4000UL)               /*!< PWM_FREQ (Bitfield-Mask: 0x01)                        */
#define TLE9563_PWM_CTRL_BNK3_PWM_DC_Pos  (4UL)                     /*!< PWM_DC (Bit 4)                                        */
#define TLE9563_PWM_CTRL_BNK3_PWM_DC_Msk  (0x3ff0UL)                /*!< PWM_DC (Bitfield-Mask: 0x3ff)                         */
#define TLE9563_PWM_CTRL_BNK3_PWM_BNK_Pos (0UL)                     /*!< PWM_BNK (Bit 0)                                       */
#define TLE9563_PWM_CTRL_BNK3_PWM_BNK_Msk (0x7UL)                   /*!< PWM_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  SYS_STAT_CTRL  ===================================================== */
#define TLE9563_SYS_STAT_CTRL_SYS_STAT_Pos (0UL)                    /*!< SYS_STAT (Bit 0)                                      */
#define TLE9563_SYS_STAT_CTRL_SYS_STAT_Msk (0xffffUL)               /*!< SYS_STAT (Bitfield-Mask: 0xffff)                      */
/* ========================================================  GENCTRL  ======================================================== */
#define TLE9563_GENCTRL_BDFREQ_Pos        (15UL)                    /*!< BDFREQ (Bit 15)                                       */
#define TLE9563_GENCTRL_BDFREQ_Msk        (0x8000UL)                /*!< BDFREQ (Bitfield-Mask: 0x01)                          */
#define TLE9563_GENCTRL_CPUVTH_Pos        (12UL)                    /*!< CPUVTH (Bit 12)                                       */
#define TLE9563_GENCTRL_CPUVTH_Msk        (0x1000UL)                /*!< CPUVTH (Bitfield-Mask: 0x01)                          */
#define TLE9563_GENCTRL_FET_LVL_Pos       (11UL)                    /*!< FET_LVL (Bit 11)                                      */
#define TLE9563_GENCTRL_FET_LVL_Msk       (0x800UL)                 /*!< FET_LVL (Bitfield-Mask: 0x01)                         */
#define TLE9563_GENCTRL_CPSTGA_Pos        (10UL)                    /*!< CPSTGA (Bit 10)                                       */
#define TLE9563_GENCTRL_CPSTGA_Msk        (0x400UL)                 /*!< CPSTGA (Bitfield-Mask: 0x01)                          */
#define TLE9563_GENCTRL_BDOV_REC_Pos      (9UL)                     /*!< BDOV_REC (Bit 9)                                      */
#define TLE9563_GENCTRL_BDOV_REC_Msk      (0x200UL)                 /*!< BDOV_REC (Bitfield-Mask: 0x01)                        */
#define TLE9563_GENCTRL_IPCHGADT_Pos      (8UL)                     /*!< IPCHGADT (Bit 8)                                      */
#define TLE9563_GENCTRL_IPCHGADT_Msk      (0x100UL)                 /*!< IPCHGADT (Bitfield-Mask: 0x01)                        */
#define TLE9563_GENCTRL_AGC_Pos           (6UL)                     /*!< AGC (Bit 6)                                           */
#define TLE9563_GENCTRL_AGC_Msk           (0xc0UL)                  /*!< AGC (Bitfield-Mask: 0x03)                             */
#define TLE9563_GENCTRL_CPEN_Pos          (5UL)                     /*!< CPEN (Bit 5)                                          */
#define TLE9563_GENCTRL_CPEN_Msk          (0x20UL)                  /*!< CPEN (Bitfield-Mask: 0x01)                            */
#define TLE9563_GENCTRL_POCHGDIS_Pos      (4UL)                     /*!< POCHGDIS (Bit 4)                                      */
#define TLE9563_GENCTRL_POCHGDIS_Msk      (0x10UL)                  /*!< POCHGDIS (Bitfield-Mask: 0x01)                        */
#define TLE9563_GENCTRL_AGCFILT_Pos       (3UL)                     /*!< AGCFILT (Bit 3)                                       */
#define TLE9563_GENCTRL_AGCFILT_Msk       (0x8UL)                   /*!< AGCFILT (Bitfield-Mask: 0x01)                         */
#define TLE9563_GENCTRL_EN_GEN_CHECK_Pos  (2UL)                     /*!< EN_GEN_CHECK (Bit 2)                                  */
#define TLE9563_GENCTRL_EN_GEN_CHECK_Msk  (0x4UL)                   /*!< EN_GEN_CHECK (Bitfield-Mask: 0x01)                    */
#define TLE9563_GENCTRL_IHOLD_Pos         (1UL)                     /*!< IHOLD (Bit 1)                                         */
#define TLE9563_GENCTRL_IHOLD_Msk         (0x2UL)                   /*!< IHOLD (Bitfield-Mask: 0x01)                           */
#define TLE9563_GENCTRL_FMODE_Pos         (0UL)                     /*!< FMODE (Bit 0)                                         */
#define TLE9563_GENCTRL_FMODE_Msk         (0x1UL)                   /*!< FMODE (Bitfield-Mask: 0x01)                           */
/* ==========================================================  CSA  ========================================================== */
#define TLE9563_CSA_PWM_NB_Pos            (10UL)                    /*!< PWM_NB (Bit 10)                                       */
#define TLE9563_CSA_PWM_NB_Msk            (0x400UL)                 /*!< PWM_NB (Bitfield-Mask: 0x01)                          */
#define TLE9563_CSA_CSO_CAP_Pos           (9UL)                     /*!< CSO_CAP (Bit 9)                                       */
#define TLE9563_CSA_CSO_CAP_Msk           (0x200UL)                 /*!< CSO_CAP (Bitfield-Mask: 0x01)                         */
#define TLE9563_CSA_CSD_Pos               (8UL)                     /*!< CSD (Bit 8)                                           */
#define TLE9563_CSA_CSD_Msk               (0x100UL)                 /*!< CSD (Bitfield-Mask: 0x01)                             */
#define TLE9563_CSA_OCFILT_Pos            (6UL)                     /*!< OCFILT (Bit 6)                                        */
#define TLE9563_CSA_OCFILT_Msk            (0xc0UL)                  /*!< OCFILT (Bitfield-Mask: 0x03)                          */
#define TLE9563_CSA_CSA_OFF_Pos           (5UL)                     /*!< CSA_OFF (Bit 5)                                       */
#define TLE9563_CSA_CSA_OFF_Msk           (0x20UL)                  /*!< CSA_OFF (Bitfield-Mask: 0x01)                         */
#define TLE9563_CSA_OCTH_Pos              (3UL)                     /*!< OCTH (Bit 3)                                          */
#define TLE9563_CSA_OCTH_Msk              (0x18UL)                  /*!< OCTH (Bitfield-Mask: 0x03)                            */
#define TLE9563_CSA_CSAG_Pos              (1UL)                     /*!< CSAG (Bit 1)                                          */
#define TLE9563_CSA_CSAG_Msk              (0x6UL)                   /*!< CSAG (Bitfield-Mask: 0x03)                            */
#define TLE9563_CSA_OCEN_Pos              (0UL)                     /*!< OCEN (Bit 0)                                          */
#define TLE9563_CSA_OCEN_Msk              (0x1UL)                   /*!< OCEN (Bitfield-Mask: 0x01)                            */
/* ========================================================  LS_VDS  ========================================================= */
#define TLE9563_LS_VDS_TFVDS_Pos          (12UL)                    /*!< TFVDS (Bit 12)                                        */
#define TLE9563_LS_VDS_TFVDS_Msk          (0x3000UL)                /*!< TFVDS (Bitfield-Mask: 0x03)                           */
#define TLE9563_LS_VDS_LS3VDSTH_Pos       (6UL)                     /*!< LS3VDSTH (Bit 6)                                      */
#define TLE9563_LS_VDS_LS3VDSTH_Msk       (0x1c0UL)                 /*!< LS3VDSTH (Bitfield-Mask: 0x07)                        */
#define TLE9563_LS_VDS_LS2VDSTH_Pos       (3UL)                     /*!< LS2VDSTH (Bit 3)                                      */
#define TLE9563_LS_VDS_LS2VDSTH_Msk       (0x38UL)                  /*!< LS2VDSTH (Bitfield-Mask: 0x07)                        */
#define TLE9563_LS_VDS_LS1VDSTH_Pos       (0UL)                     /*!< LS1VDSTH (Bit 0)                                      */
#define TLE9563_LS_VDS_LS1VDSTH_Msk       (0x7UL)                   /*!< LS1VDSTH (Bitfield-Mask: 0x07)                        */
/* ========================================================  HS_VDS  ========================================================= */
#define TLE9563_HS_VDS_DEEP_ADAP_Pos      (12UL)                    /*!< DEEP_ADAP (Bit 12)                                    */
#define TLE9563_HS_VDS_DEEP_ADAP_Msk      (0x1000UL)                /*!< DEEP_ADAP (Bitfield-Mask: 0x01)                       */
#define TLE9563_HS_VDS_HS3VDSTH_Pos       (6UL)                     /*!< HS3VDSTH (Bit 6)                                      */
#define TLE9563_HS_VDS_HS3VDSTH_Msk       (0x1c0UL)                 /*!< HS3VDSTH (Bitfield-Mask: 0x07)                        */
#define TLE9563_HS_VDS_HS2VDSTH_Pos       (3UL)                     /*!< HS2VDSTH (Bit 3)                                      */
#define TLE9563_HS_VDS_HS2VDSTH_Msk       (0x38UL)                  /*!< HS2VDSTH (Bitfield-Mask: 0x07)                        */
#define TLE9563_HS_VDS_HS1VDSTH_Pos       (0UL)                     /*!< HS1VDSTH (Bit 0)                                      */
#define TLE9563_HS_VDS_HS1VDSTH_Msk       (0x7UL)                   /*!< HS1VDSTH (Bitfield-Mask: 0x07)                        */
/* =====================================================  CCP_BLK_BNK0  ====================================================== */
#define TLE9563_CCP_BLK_BNK0_TBLANK_Pos   (12UL)                    /*!< TBLANK (Bit 12)                                       */
#define TLE9563_CCP_BLK_BNK0_TBLANK_Msk   (0xf000UL)                /*!< TBLANK (Bitfield-Mask: 0x0f)                          */
#define TLE9563_CCP_BLK_BNK0_TCCP_Pos     (8UL)                     /*!< TCCP (Bit 8)                                          */
#define TLE9563_CCP_BLK_BNK0_TCCP_Msk     (0xf00UL)                 /*!< TCCP (Bitfield-Mask: 0x0f)                            */
#define TLE9563_CCP_BLK_BNK0_CCP_BNK_Pos  (0UL)                     /*!< CCP_BNK (Bit 0)                                       */
#define TLE9563_CCP_BLK_BNK0_CCP_BNK_Msk  (0x7UL)                   /*!< CCP_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  CCP_BLK_BNK1  ====================================================== */
#define TLE9563_CCP_BLK_BNK1_TBLANK_Pos   (12UL)                    /*!< TBLANK (Bit 12)                                       */
#define TLE9563_CCP_BLK_BNK1_TBLANK_Msk   (0xf000UL)                /*!< TBLANK (Bitfield-Mask: 0x0f)                          */
#define TLE9563_CCP_BLK_BNK1_TCCP_Pos     (8UL)                     /*!< TCCP (Bit 8)                                          */
#define TLE9563_CCP_BLK_BNK1_TCCP_Msk     (0xf00UL)                 /*!< TCCP (Bitfield-Mask: 0x0f)                            */
#define TLE9563_CCP_BLK_BNK1_CCP_BNK_Pos  (0UL)                     /*!< CCP_BNK (Bit 0)                                       */
#define TLE9563_CCP_BLK_BNK1_CCP_BNK_Msk  (0x7UL)                   /*!< CCP_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  CCP_BLK_BNK2  ====================================================== */
#define TLE9563_CCP_BLK_BNK2_TBLANK_Pos   (12UL)                    /*!< TBLANK (Bit 12)                                       */
#define TLE9563_CCP_BLK_BNK2_TBLANK_Msk   (0xf000UL)                /*!< TBLANK (Bitfield-Mask: 0x0f)                          */
#define TLE9563_CCP_BLK_BNK2_TCCP_Pos     (8UL)                     /*!< TCCP (Bit 8)                                          */
#define TLE9563_CCP_BLK_BNK2_TCCP_Msk     (0xf00UL)                 /*!< TCCP (Bitfield-Mask: 0x0f)                            */
#define TLE9563_CCP_BLK_BNK2_CCP_BNK_Pos  (0UL)                     /*!< CCP_BNK (Bit 0)                                       */
#define TLE9563_CCP_BLK_BNK2_CCP_BNK_Msk  (0x7UL)                   /*!< CCP_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  CCP_BLK_BNK4  ====================================================== */
#define TLE9563_CCP_BLK_BNK4_TBLANK_Pos   (12UL)                    /*!< TBLANK (Bit 12)                                       */
#define TLE9563_CCP_BLK_BNK4_TBLANK_Msk   (0xf000UL)                /*!< TBLANK (Bitfield-Mask: 0x0f)                          */
#define TLE9563_CCP_BLK_BNK4_TCCP_Pos     (8UL)                     /*!< TCCP (Bit 8)                                          */
#define TLE9563_CCP_BLK_BNK4_TCCP_Msk     (0xf00UL)                 /*!< TCCP (Bitfield-Mask: 0x0f)                            */
#define TLE9563_CCP_BLK_BNK4_CCP_BNK_Pos  (0UL)                     /*!< CCP_BNK (Bit 0)                                       */
#define TLE9563_CCP_BLK_BNK4_CCP_BNK_Msk  (0x7UL)                   /*!< CCP_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  CCP_BLK_BNK5  ====================================================== */
#define TLE9563_CCP_BLK_BNK5_TBLANK_Pos   (12UL)                    /*!< TBLANK (Bit 12)                                       */
#define TLE9563_CCP_BLK_BNK5_TBLANK_Msk   (0xf000UL)                /*!< TBLANK (Bitfield-Mask: 0x0f)                          */
#define TLE9563_CCP_BLK_BNK5_TCCP_Pos     (8UL)                     /*!< TCCP (Bit 8)                                          */
#define TLE9563_CCP_BLK_BNK5_TCCP_Msk     (0xf00UL)                 /*!< TCCP (Bitfield-Mask: 0x0f)                            */
#define TLE9563_CCP_BLK_BNK5_CCP_BNK_Pos  (0UL)                     /*!< CCP_BNK (Bit 0)                                       */
#define TLE9563_CCP_BLK_BNK5_CCP_BNK_Msk  (0x7UL)                   /*!< CCP_BNK (Bitfield-Mask: 0x07)                         */
/* =====================================================  CCP_BLK_BNK6  ====================================================== */
#define TLE9563_CCP_BLK_BNK6_TBLANK_Pos   (12UL)                    /*!< TBLANK (Bit 12)                                       */
#define TLE9563_CCP_BLK_BNK6_TBLANK_Msk   (0xf000UL)                /*!< TBLANK (Bitfield-Mask: 0x0f)                          */
#define TLE9563_CCP_BLK_BNK6_TCCP_Pos     (8UL)                     /*!< TCCP (Bit 8)                                          */
#define TLE9563_CCP_BLK_BNK6_TCCP_Msk     (0xf00UL)                 /*!< TCCP (Bitfield-Mask: 0x0f)                            */
#define TLE9563_CCP_BLK_BNK6_CCP_BNK_Pos  (0UL)                     /*!< CCP_BNK (Bit 0)                                       */
#define TLE9563_CCP_BLK_BNK6_CCP_BNK_Msk  (0x7UL)                   /*!< CCP_BNK (Bitfield-Mask: 0x07)                         */
/* ========================================================  HBMODE  ========================================================= */
#define TLE9563_HBMODE_HB3MODE_Pos        (10UL)                    /*!< HB3MODE (Bit 10)                                      */
#define TLE9563_HBMODE_HB3MODE_Msk        (0xc00UL)                 /*!< HB3MODE (Bitfield-Mask: 0x03)                         */
#define TLE9563_HBMODE_AFW3_Pos           (9UL)                     /*!< AFW3 (Bit 9)                                          */
#define TLE9563_HBMODE_AFW3_Msk           (0x200UL)                 /*!< AFW3 (Bitfield-Mask: 0x01)                            */
#define TLE9563_HBMODE_HB3_PWM_EN_Pos     (8UL)                     /*!< HB3_PWM_EN (Bit 8)                                    */
#define TLE9563_HBMODE_HB3_PWM_EN_Msk     (0x100UL)                 /*!< HB3_PWM_EN (Bitfield-Mask: 0x01)                      */
#define TLE9563_HBMODE_HB2MODE_Pos        (6UL)                     /*!< HB2MODE (Bit 6)                                       */
#define TLE9563_HBMODE_HB2MODE_Msk        (0xc0UL)                  /*!< HB2MODE (Bitfield-Mask: 0x03)                         */
#define TLE9563_HBMODE_AFW2_Pos           (5UL)                     /*!< AFW2 (Bit 5)                                          */
#define TLE9563_HBMODE_AFW2_Msk           (0x20UL)                  /*!< AFW2 (Bitfield-Mask: 0x01)                            */
#define TLE9563_HBMODE_HB2_PWM_EN_Pos     (4UL)                     /*!< HB2_PWM_EN (Bit 4)                                    */
#define TLE9563_HBMODE_HB2_PWM_EN_Msk     (0x10UL)                  /*!< HB2_PWM_EN (Bitfield-Mask: 0x01)                      */
#define TLE9563_HBMODE_HB1MODE_Pos        (2UL)                     /*!< HB1MODE (Bit 2)                                       */
#define TLE9563_HBMODE_HB1MODE_Msk        (0xcUL)                   /*!< HB1MODE (Bitfield-Mask: 0x03)                         */
#define TLE9563_HBMODE_AFW1_Pos           (1UL)                     /*!< AFW1 (Bit 1)                                          */
#define TLE9563_HBMODE_AFW1_Msk           (0x2UL)                   /*!< AFW1 (Bitfield-Mask: 0x01)                            */
#define TLE9563_HBMODE_HB1_PWM_EN_Pos     (0UL)                     /*!< HB1_PWM_EN (Bit 0)                                    */
#define TLE9563_HBMODE_HB1_PWM_EN_Msk     (0x1UL)                   /*!< HB1_PWM_EN (Bitfield-Mask: 0x01)                      */
/* =====================================================  TPRECHG_BNK0  ====================================================== */
#define TLE9563_TPRECHG_BNK0_TPCHG3_Pos   (10UL)                    /*!< TPCHG3 (Bit 10)                                       */
#define TLE9563_TPRECHG_BNK0_TPCHG3_Msk   (0x1c00UL)                /*!< TPCHG3 (Bitfield-Mask: 0x07)                          */
#define TLE9563_TPRECHG_BNK0_TPCHG2_Pos   (7UL)                     /*!< TPCHG2 (Bit 7)                                        */
#define TLE9563_TPRECHG_BNK0_TPCHG2_Msk   (0x380UL)                 /*!< TPCHG2 (Bitfield-Mask: 0x07)                          */
#define TLE9563_TPRECHG_BNK0_TPCHG1_Pos   (4UL)                     /*!< TPCHG1 (Bit 4)                                        */
#define TLE9563_TPRECHG_BNK0_TPCHG1_Msk   (0x70UL)                  /*!< TPCHG1 (Bitfield-Mask: 0x07)                          */
#define TLE9563_TPRECHG_BNK0_TPCHG_BNK_Pos (0UL)                    /*!< TPCHG_BNK (Bit 0)                                     */
#define TLE9563_TPRECHG_BNK0_TPCHG_BNK_Msk (0x7UL)                  /*!< TPCHG_BNK (Bitfield-Mask: 0x07)                       */
/* =====================================================  TPRECHG_BNK1  ====================================================== */
#define TLE9563_TPRECHG_BNK1_TPCHG3_Pos   (10UL)                    /*!< TPCHG3 (Bit 10)                                       */
#define TLE9563_TPRECHG_BNK1_TPCHG3_Msk   (0x1c00UL)                /*!< TPCHG3 (Bitfield-Mask: 0x07)                          */
#define TLE9563_TPRECHG_BNK1_TPCHG2_Pos   (7UL)                     /*!< TPCHG2 (Bit 7)                                        */
#define TLE9563_TPRECHG_BNK1_TPCHG2_Msk   (0x380UL)                 /*!< TPCHG2 (Bitfield-Mask: 0x07)                          */
#define TLE9563_TPRECHG_BNK1_TPCHG1_Pos   (4UL)                     /*!< TPCHG1 (Bit 4)                                        */
#define TLE9563_TPRECHG_BNK1_TPCHG1_Msk   (0x70UL)                  /*!< TPCHG1 (Bitfield-Mask: 0x07)                          */
#define TLE9563_TPRECHG_BNK1_TPCHG_BNK_Pos (0UL)                    /*!< TPCHG_BNK (Bit 0)                                     */
#define TLE9563_TPRECHG_BNK1_TPCHG_BNK_Msk (0x7UL)                  /*!< TPCHG_BNK (Bitfield-Mask: 0x07)                       */
/* ========================================================  ST_ICHG  ======================================================== */
#define TLE9563_ST_ICHG_ICHGST3_Pos       (8UL)                     /*!< ICHGST3 (Bit 8)                                       */
#define TLE9563_ST_ICHG_ICHGST3_Msk       (0xf00UL)                 /*!< ICHGST3 (Bitfield-Mask: 0x0f)                         */
#define TLE9563_ST_ICHG_ICHGST2_Pos       (4UL)                     /*!< ICHGST2 (Bit 4)                                       */
#define TLE9563_ST_ICHG_ICHGST2_Msk       (0xf0UL)                  /*!< ICHGST2 (Bitfield-Mask: 0x0f)                         */
#define TLE9563_ST_ICHG_ICHGST1_Pos       (0UL)                     /*!< ICHGST1 (Bit 0)                                       */
#define TLE9563_ST_ICHG_ICHGST1_Msk       (0xfUL)                   /*!< ICHGST1 (Bitfield-Mask: 0x0f)                         */
/* =====================================================  HB_ICHG_BNK0  ====================================================== */
#define TLE9563_HB_ICHG_BNK0_IDCHG_Pos    (10UL)                    /*!< IDCHG (Bit 10)                                        */
#define TLE9563_HB_ICHG_BNK0_IDCHG_Msk    (0xfc00UL)                /*!< IDCHG (Bitfield-Mask: 0x3f)                           */
#define TLE9563_HB_ICHG_BNK0_ICHG_Pos     (4UL)                     /*!< ICHG (Bit 4)                                          */
#define TLE9563_HB_ICHG_BNK0_ICHG_Msk     (0x3f0UL)                 /*!< ICHG (Bitfield-Mask: 0x3f)                            */
#define TLE9563_HB_ICHG_BNK0_ICHG_BNK_Pos (0UL)                     /*!< ICHG_BNK (Bit 0)                                      */
#define TLE9563_HB_ICHG_BNK0_ICHG_BNK_Msk (0x7UL)                   /*!< ICHG_BNK (Bitfield-Mask: 0x07)                        */
/* =====================================================  HB_ICHG_BNK1  ====================================================== */
#define TLE9563_HB_ICHG_BNK1_IDCHG_Pos    (10UL)                    /*!< IDCHG (Bit 10)                                        */
#define TLE9563_HB_ICHG_BNK1_IDCHG_Msk    (0xfc00UL)                /*!< IDCHG (Bitfield-Mask: 0x3f)                           */
#define TLE9563_HB_ICHG_BNK1_ICHG_Pos     (4UL)                     /*!< ICHG (Bit 4)                                          */
#define TLE9563_HB_ICHG_BNK1_ICHG_Msk     (0x3f0UL)                 /*!< ICHG (Bitfield-Mask: 0x3f)                            */
#define TLE9563_HB_ICHG_BNK1_ICHG_BNK_Pos (0UL)                     /*!< ICHG_BNK (Bit 0)                                      */
#define TLE9563_HB_ICHG_BNK1_ICHG_BNK_Msk (0x7UL)                   /*!< ICHG_BNK (Bitfield-Mask: 0x07)                        */
/* =====================================================  HB_ICHG_BNK2  ====================================================== */
#define TLE9563_HB_ICHG_BNK2_IDCHG_Pos    (10UL)                    /*!< IDCHG (Bit 10)                                        */
#define TLE9563_HB_ICHG_BNK2_IDCHG_Msk    (0xfc00UL)                /*!< IDCHG (Bitfield-Mask: 0x3f)                           */
#define TLE9563_HB_ICHG_BNK2_ICHG_Pos     (4UL)                     /*!< ICHG (Bit 4)                                          */
#define TLE9563_HB_ICHG_BNK2_ICHG_Msk     (0x3f0UL)                 /*!< ICHG (Bitfield-Mask: 0x3f)                            */
#define TLE9563_HB_ICHG_BNK2_ICHG_BNK_Pos (0UL)                     /*!< ICHG_BNK (Bit 0)                                      */
#define TLE9563_HB_ICHG_BNK2_ICHG_BNK_Msk (0x7UL)                   /*!< ICHG_BNK (Bitfield-Mask: 0x07)                        */
/* =====================================================  HB_ICHG_BNK4  ====================================================== */
#define TLE9563_HB_ICHG_BNK4_IDCHG_Pos    (10UL)                    /*!< IDCHG (Bit 10)                                        */
#define TLE9563_HB_ICHG_BNK4_IDCHG_Msk    (0xfc00UL)                /*!< IDCHG (Bitfield-Mask: 0x3f)                           */
#define TLE9563_HB_ICHG_BNK4_ICHG_Pos     (4UL)                     /*!< ICHG (Bit 4)                                          */
#define TLE9563_HB_ICHG_BNK4_ICHG_Msk     (0x3f0UL)                 /*!< ICHG (Bitfield-Mask: 0x3f)                            */
#define TLE9563_HB_ICHG_BNK4_ICHG_BNK_Pos (0UL)                     /*!< ICHG_BNK (Bit 0)                                      */
#define TLE9563_HB_ICHG_BNK4_ICHG_BNK_Msk (0x7UL)                   /*!< ICHG_BNK (Bitfield-Mask: 0x07)                        */
/* =====================================================  HB_ICHG_BNK5  ====================================================== */
#define TLE9563_HB_ICHG_BNK5_IDCHG_Pos    (10UL)                    /*!< IDCHG (Bit 10)                                        */
#define TLE9563_HB_ICHG_BNK5_IDCHG_Msk    (0xfc00UL)                /*!< IDCHG (Bitfield-Mask: 0x3f)                           */
#define TLE9563_HB_ICHG_BNK5_ICHG_Pos     (4UL)                     /*!< ICHG (Bit 4)                                          */
#define TLE9563_HB_ICHG_BNK5_ICHG_Msk     (0x3f0UL)                 /*!< ICHG (Bitfield-Mask: 0x3f)                            */
#define TLE9563_HB_ICHG_BNK5_ICHG_BNK_Pos (0UL)                     /*!< ICHG_BNK (Bit 0)                                      */
#define TLE9563_HB_ICHG_BNK5_ICHG_BNK_Msk (0x7UL)                   /*!< ICHG_BNK (Bitfield-Mask: 0x07)                        */
/* =====================================================  HB_ICHG_BNK6  ====================================================== */
#define TLE9563_HB_ICHG_BNK6_IDCHG_Pos    (10UL)                    /*!< IDCHG (Bit 10)                                        */
#define TLE9563_HB_ICHG_BNK6_IDCHG_Msk    (0xfc00UL)                /*!< IDCHG (Bitfield-Mask: 0x3f)                           */
#define TLE9563_HB_ICHG_BNK6_ICHG_Pos     (4UL)                     /*!< ICHG (Bit 4)                                          */
#define TLE9563_HB_ICHG_BNK6_ICHG_Msk     (0x3f0UL)                 /*!< ICHG (Bitfield-Mask: 0x3f)                            */
#define TLE9563_HB_ICHG_BNK6_ICHG_BNK_Pos (0UL)                     /*!< ICHG_BNK (Bit 0)                                      */
#define TLE9563_HB_ICHG_BNK6_ICHG_BNK_Msk (0x7UL)                   /*!< ICHG_BNK (Bitfield-Mask: 0x07)                        */
/* ======================================================  HB_ICHG_MAX  ====================================================== */
#define TLE9563_HB_ICHG_MAX_HB3IDIAG_Pos  (14UL)                    /*!< HB3IDIAG (Bit 14)                                     */
#define TLE9563_HB_ICHG_MAX_HB3IDIAG_Msk  (0x4000UL)                /*!< HB3IDIAG (Bitfield-Mask: 0x01)                        */
#define TLE9563_HB_ICHG_MAX_HB2IDIAG_Pos  (13UL)                    /*!< HB2IDIAG (Bit 13)                                     */
#define TLE9563_HB_ICHG_MAX_HB2IDIAG_Msk  (0x2000UL)                /*!< HB2IDIAG (Bitfield-Mask: 0x01)                        */
#define TLE9563_HB_ICHG_MAX_HB1IDIAG_Pos  (12UL)                    /*!< HB1IDIAG (Bit 12)                                     */
#define TLE9563_HB_ICHG_MAX_HB1IDIAG_Msk  (0x1000UL)                /*!< HB1IDIAG (Bitfield-Mask: 0x01)                        */
#define TLE9563_HB_ICHG_MAX_ICHGMAX3_Pos  (4UL)                     /*!< ICHGMAX3 (Bit 4)                                      */
#define TLE9563_HB_ICHG_MAX_ICHGMAX3_Msk  (0x30UL)                  /*!< ICHGMAX3 (Bitfield-Mask: 0x03)                        */
#define TLE9563_HB_ICHG_MAX_ICHGMAX2_Pos  (2UL)                     /*!< ICHGMAX2 (Bit 2)                                      */
#define TLE9563_HB_ICHG_MAX_ICHGMAX2_Msk  (0xcUL)                   /*!< ICHGMAX2 (Bitfield-Mask: 0x03)                        */
#define TLE9563_HB_ICHG_MAX_ICHGMAX1_Pos  (0UL)                     /*!< ICHGMAX1 (Bit 0)                                      */
#define TLE9563_HB_ICHG_MAX_ICHGMAX1_Msk  (0x3UL)                   /*!< ICHGMAX1 (Bitfield-Mask: 0x03)                        */
/* ===================================================  HB_PCHG_INIT_BNK0  =================================================== */
#define TLE9563_HB_PCHG_INIT_BNK0_PDCHGINIT_Pos (10UL)              /*!< PDCHGINIT (Bit 10)                                    */
#define TLE9563_HB_PCHG_INIT_BNK0_PDCHGINIT_Msk (0xfc00UL)          /*!< PDCHGINIT (Bitfield-Mask: 0x3f)                       */
#define TLE9563_HB_PCHG_INIT_BNK0_PCHGINIT_Pos (4UL)                /*!< PCHGINIT (Bit 4)                                      */
#define TLE9563_HB_PCHG_INIT_BNK0_PCHGINIT_Msk (0x3f0UL)            /*!< PCHGINIT (Bitfield-Mask: 0x3f)                        */
#define TLE9563_HB_PCHG_INIT_BNK0_INIT_BNK_Pos (0UL)                /*!< INIT_BNK (Bit 0)                                      */
#define TLE9563_HB_PCHG_INIT_BNK0_INIT_BNK_Msk (0x7UL)              /*!< INIT_BNK (Bitfield-Mask: 0x07)                        */
/* ===================================================  HB_PCHG_INIT_BNK1  =================================================== */
#define TLE9563_HB_PCHG_INIT_BNK1_PDCHGINIT_Pos (10UL)              /*!< PDCHGINIT (Bit 10)                                    */
#define TLE9563_HB_PCHG_INIT_BNK1_PDCHGINIT_Msk (0xfc00UL)          /*!< PDCHGINIT (Bitfield-Mask: 0x3f)                       */
#define TLE9563_HB_PCHG_INIT_BNK1_PCHGINIT_Pos (4UL)                /*!< PCHGINIT (Bit 4)                                      */
#define TLE9563_HB_PCHG_INIT_BNK1_PCHGINIT_Msk (0x3f0UL)            /*!< PCHGINIT (Bitfield-Mask: 0x3f)                        */
#define TLE9563_HB_PCHG_INIT_BNK1_INIT_BNK_Pos (0UL)                /*!< INIT_BNK (Bit 0)                                      */
#define TLE9563_HB_PCHG_INIT_BNK1_INIT_BNK_Msk (0x7UL)              /*!< INIT_BNK (Bitfield-Mask: 0x07)                        */
/* ===================================================  HB_PCHG_INIT_BNK2  =================================================== */
#define TLE9563_HB_PCHG_INIT_BNK2_PDCHGINIT_Pos (10UL)              /*!< PDCHGINIT (Bit 10)                                    */
#define TLE9563_HB_PCHG_INIT_BNK2_PDCHGINIT_Msk (0xfc00UL)          /*!< PDCHGINIT (Bitfield-Mask: 0x3f)                       */
#define TLE9563_HB_PCHG_INIT_BNK2_PCHGINIT_Pos (4UL)                /*!< PCHGINIT (Bit 4)                                      */
#define TLE9563_HB_PCHG_INIT_BNK2_PCHGINIT_Msk (0x3f0UL)            /*!< PCHGINIT (Bitfield-Mask: 0x3f)                        */
#define TLE9563_HB_PCHG_INIT_BNK2_INIT_BNK_Pos (0UL)                /*!< INIT_BNK (Bit 0)                                      */
#define TLE9563_HB_PCHG_INIT_BNK2_INIT_BNK_Msk (0x7UL)              /*!< INIT_BNK (Bitfield-Mask: 0x07)                        */
/* ===================================================  TDON_HB_CTRL_BNK0  =================================================== */
#define TLE9563_TDON_HB_CTRL_BNK0_TDON_Pos (8UL)                    /*!< TDON (Bit 8)                                          */
#define TLE9563_TDON_HB_CTRL_BNK0_TDON_Msk (0x3f00UL)               /*!< TDON (Bitfield-Mask: 0x3f)                            */
#define TLE9563_TDON_HB_CTRL_BNK0_HB_TDON_BNK_Pos (0UL)             /*!< HB_TDON_BNK (Bit 0)                                   */
#define TLE9563_TDON_HB_CTRL_BNK0_HB_TDON_BNK_Msk (0x7UL)           /*!< HB_TDON_BNK (Bitfield-Mask: 0x07)                     */
/* ===================================================  TDON_HB_CTRL_BNK1  =================================================== */
#define TLE9563_TDON_HB_CTRL_BNK1_TDON_Pos (8UL)                    /*!< TDON (Bit 8)                                          */
#define TLE9563_TDON_HB_CTRL_BNK1_TDON_Msk (0x3f00UL)               /*!< TDON (Bitfield-Mask: 0x3f)                            */
#define TLE9563_TDON_HB_CTRL_BNK1_HB_TDON_BNK_Pos (0UL)             /*!< HB_TDON_BNK (Bit 0)                                   */
#define TLE9563_TDON_HB_CTRL_BNK1_HB_TDON_BNK_Msk (0x7UL)           /*!< HB_TDON_BNK (Bitfield-Mask: 0x07)                     */
/* ===================================================  TDON_HB_CTRL_BNK2  =================================================== */
#define TLE9563_TDON_HB_CTRL_BNK2_TDON_Pos (8UL)                    /*!< TDON (Bit 8)                                          */
#define TLE9563_TDON_HB_CTRL_BNK2_TDON_Msk (0x3f00UL)               /*!< TDON (Bitfield-Mask: 0x3f)                            */
#define TLE9563_TDON_HB_CTRL_BNK2_HB_TDON_BNK_Pos (0UL)             /*!< HB_TDON_BNK (Bit 0)                                   */
#define TLE9563_TDON_HB_CTRL_BNK2_HB_TDON_BNK_Msk (0x7UL)           /*!< HB_TDON_BNK (Bitfield-Mask: 0x07)                     */
/* ==================================================  TDOFF_HB_CTRL_BNK0  =================================================== */
#define TLE9563_TDOFF_HB_CTRL_BNK0_TDOFF_Pos (8UL)                  /*!< TDOFF (Bit 8)                                         */
#define TLE9563_TDOFF_HB_CTRL_BNK0_TDOFF_Msk (0x3f00UL)             /*!< TDOFF (Bitfield-Mask: 0x3f)                           */
#define TLE9563_TDOFF_HB_CTRL_BNK0_HB_TDOFF_BNK_Pos (0UL)           /*!< HB_TDOFF_BNK (Bit 0)                                  */
#define TLE9563_TDOFF_HB_CTRL_BNK0_HB_TDOFF_BNK_Msk (0x7UL)         /*!< HB_TDOFF_BNK (Bitfield-Mask: 0x07)                    */
/* ==================================================  TDOFF_HB_CTRL_BNK1  =================================================== */
#define TLE9563_TDOFF_HB_CTRL_BNK1_TDOFF_Pos (8UL)                  /*!< TDOFF (Bit 8)                                         */
#define TLE9563_TDOFF_HB_CTRL_BNK1_TDOFF_Msk (0x3f00UL)             /*!< TDOFF (Bitfield-Mask: 0x3f)                           */
#define TLE9563_TDOFF_HB_CTRL_BNK1_HB_TDOFF_BNK_Pos (0UL)           /*!< HB_TDOFF_BNK (Bit 0)                                  */
#define TLE9563_TDOFF_HB_CTRL_BNK1_HB_TDOFF_BNK_Msk (0x7UL)         /*!< HB_TDOFF_BNK (Bitfield-Mask: 0x07)                    */
/* ==================================================  TDOFF_HB_CTRL_BNK2  =================================================== */
#define TLE9563_TDOFF_HB_CTRL_BNK2_TDOFF_Pos (8UL)                  /*!< TDOFF (Bit 8)                                         */
#define TLE9563_TDOFF_HB_CTRL_BNK2_TDOFF_Msk (0x3f00UL)             /*!< TDOFF (Bitfield-Mask: 0x3f)                           */
#define TLE9563_TDOFF_HB_CTRL_BNK2_HB_TDOFF_BNK_Pos (0UL)           /*!< HB_TDOFF_BNK (Bit 0)                                  */
#define TLE9563_TDOFF_HB_CTRL_BNK2_HB_TDOFF_BNK_Msk (0x7UL)         /*!< HB_TDOFF_BNK (Bitfield-Mask: 0x07)                    */
/* =========================================================  BRAKE  ========================================================= */
#define TLE9563_BRAKE_SLAM_LS3_DIS_Pos    (12UL)                    /*!< SLAM_LS3_DIS (Bit 12)                                 */
#define TLE9563_BRAKE_SLAM_LS3_DIS_Msk    (0x1000UL)                /*!< SLAM_LS3_DIS (Bitfield-Mask: 0x01)                    */
#define TLE9563_BRAKE_SLAM_LS2_DIS_Pos    (11UL)                    /*!< SLAM_LS2_DIS (Bit 11)                                 */
#define TLE9563_BRAKE_SLAM_LS2_DIS_Msk    (0x800UL)                 /*!< SLAM_LS2_DIS (Bitfield-Mask: 0x01)                    */
#define TLE9563_BRAKE_SLAM_LS1_DIS_Pos    (10UL)                    /*!< SLAM_LS1_DIS (Bit 10)                                 */
#define TLE9563_BRAKE_SLAM_LS1_DIS_Msk    (0x400UL)                 /*!< SLAM_LS1_DIS (Bitfield-Mask: 0x01)                    */
#define TLE9563_BRAKE_SLAM_Pos            (9UL)                     /*!< SLAM (Bit 9)                                          */
#define TLE9563_BRAKE_SLAM_Msk            (0x200UL)                 /*!< SLAM (Bitfield-Mask: 0x01)                            */
#define TLE9563_BRAKE_VDSTH_BRK_Pos       (8UL)                     /*!< VDSTH_BRK (Bit 8)                                     */
#define TLE9563_BRAKE_VDSTH_BRK_Msk       (0x100UL)                 /*!< VDSTH_BRK (Bitfield-Mask: 0x01)                       */
#define TLE9563_BRAKE_TBLK_BRK_Pos        (7UL)                     /*!< TBLK_BRK (Bit 7)                                      */
#define TLE9563_BRAKE_TBLK_BRK_Msk        (0x80UL)                  /*!< TBLK_BRK (Bitfield-Mask: 0x01)                        */
#define TLE9563_BRAKE_PARK_BRK_EN_Pos     (6UL)                     /*!< PARK_BRK_EN (Bit 6)                                   */
#define TLE9563_BRAKE_PARK_BRK_EN_Msk     (0x40UL)                  /*!< PARK_BRK_EN (Bitfield-Mask: 0x01)                     */
#define TLE9563_BRAKE_OV_BRK_EN_Pos       (5UL)                     /*!< OV_BRK_EN (Bit 5)                                     */
#define TLE9563_BRAKE_OV_BRK_EN_Msk       (0x20UL)                  /*!< OV_BRK_EN (Bitfield-Mask: 0x01)                       */
#define TLE9563_BRAKE_OV_BRK_TH_Pos       (0UL)                     /*!< OV_BRK_TH (Bit 0)                                     */
#define TLE9563_BRAKE_OV_BRK_TH_Msk       (0x7UL)                   /*!< OV_BRK_TH (Bitfield-Mask: 0x07)                       */
/* =======================================================  SWK_CTRL  ======================================================== */
#define TLE9563_SWK_CTRL_OSC_CAL_Pos      (7UL)                     /*!< OSC_CAL (Bit 7)                                       */
#define TLE9563_SWK_CTRL_OSC_CAL_Msk      (0x80UL)                  /*!< OSC_CAL (Bitfield-Mask: 0x01)                         */
#define TLE9563_SWK_CTRL_TRIM_EN_Pos      (5UL)                     /*!< TRIM_EN (Bit 5)                                       */
#define TLE9563_SWK_CTRL_TRIM_EN_Msk      (0x60UL)                  /*!< TRIM_EN (Bitfield-Mask: 0x03)                         */
#define TLE9563_SWK_CTRL_CANTO_MASK_Pos   (4UL)                     /*!< CANTO_MASK (Bit 4)                                    */
#define TLE9563_SWK_CTRL_CANTO_MASK_Msk   (0x10UL)                  /*!< CANTO_MASK (Bitfield-Mask: 0x01)                      */
#define TLE9563_SWK_CTRL_CFG_VAL_Pos      (0UL)                     /*!< CFG_VAL (Bit 0)                                       */
#define TLE9563_SWK_CTRL_CFG_VAL_Msk      (0x1UL)                   /*!< CFG_VAL (Bitfield-Mask: 0x01)                         */
/* =====================================================  SWK_BTL1_CTRL  ===================================================== */
#define TLE9563_SWK_BTL1_CTRL_SP_Pos      (10UL)                    /*!< SP (Bit 10)                                           */
#define TLE9563_SWK_BTL1_CTRL_SP_Msk      (0xfc00UL)                /*!< SP (Bitfield-Mask: 0x3f)                              */
#define TLE9563_SWK_BTL1_CTRL_TBIT_Pos    (0UL)                     /*!< TBIT (Bit 0)                                          */
#define TLE9563_SWK_BTL1_CTRL_TBIT_Msk    (0xffUL)                  /*!< TBIT (Bitfield-Mask: 0xff)                            */
/* =====================================================  SWK_ID1_CTRL  ====================================================== */
#define TLE9563_SWK_ID1_CTRL_ID28_Pos     (15UL)                    /*!< ID28 (Bit 15)                                         */
#define TLE9563_SWK_ID1_CTRL_ID28_Msk     (0x8000UL)                /*!< ID28 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID27_Pos     (14UL)                    /*!< ID27 (Bit 14)                                         */
#define TLE9563_SWK_ID1_CTRL_ID27_Msk     (0x4000UL)                /*!< ID27 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID26_Pos     (13UL)                    /*!< ID26 (Bit 13)                                         */
#define TLE9563_SWK_ID1_CTRL_ID26_Msk     (0x2000UL)                /*!< ID26 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID25_Pos     (12UL)                    /*!< ID25 (Bit 12)                                         */
#define TLE9563_SWK_ID1_CTRL_ID25_Msk     (0x1000UL)                /*!< ID25 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID24_Pos     (11UL)                    /*!< ID24 (Bit 11)                                         */
#define TLE9563_SWK_ID1_CTRL_ID24_Msk     (0x800UL)                 /*!< ID24 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID23_Pos     (10UL)                    /*!< ID23 (Bit 10)                                         */
#define TLE9563_SWK_ID1_CTRL_ID23_Msk     (0x400UL)                 /*!< ID23 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID22_Pos     (9UL)                     /*!< ID22 (Bit 9)                                          */
#define TLE9563_SWK_ID1_CTRL_ID22_Msk     (0x200UL)                 /*!< ID22 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID21_Pos     (8UL)                     /*!< ID21 (Bit 8)                                          */
#define TLE9563_SWK_ID1_CTRL_ID21_Msk     (0x100UL)                 /*!< ID21 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID20_Pos     (7UL)                     /*!< ID20 (Bit 7)                                          */
#define TLE9563_SWK_ID1_CTRL_ID20_Msk     (0x80UL)                  /*!< ID20 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID19_Pos     (6UL)                     /*!< ID19 (Bit 6)                                          */
#define TLE9563_SWK_ID1_CTRL_ID19_Msk     (0x40UL)                  /*!< ID19 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID18_Pos     (5UL)                     /*!< ID18 (Bit 5)                                          */
#define TLE9563_SWK_ID1_CTRL_ID18_Msk     (0x20UL)                  /*!< ID18 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID17_Pos     (4UL)                     /*!< ID17 (Bit 4)                                          */
#define TLE9563_SWK_ID1_CTRL_ID17_Msk     (0x10UL)                  /*!< ID17 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID16_Pos     (3UL)                     /*!< ID16 (Bit 3)                                          */
#define TLE9563_SWK_ID1_CTRL_ID16_Msk     (0x8UL)                   /*!< ID16 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID15_Pos     (2UL)                     /*!< ID15 (Bit 2)                                          */
#define TLE9563_SWK_ID1_CTRL_ID15_Msk     (0x4UL)                   /*!< ID15 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID14_Pos     (1UL)                     /*!< ID14 (Bit 1)                                          */
#define TLE9563_SWK_ID1_CTRL_ID14_Msk     (0x2UL)                   /*!< ID14 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID1_CTRL_ID13_Pos     (0UL)                     /*!< ID13 (Bit 0)                                          */
#define TLE9563_SWK_ID1_CTRL_ID13_Msk     (0x1UL)                   /*!< ID13 (Bitfield-Mask: 0x01)                            */
/* =====================================================  SWK_ID0_CTRL  ====================================================== */
#define TLE9563_SWK_ID0_CTRL_ID12_Pos     (15UL)                    /*!< ID12 (Bit 15)                                         */
#define TLE9563_SWK_ID0_CTRL_ID12_Msk     (0x8000UL)                /*!< ID12 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID0_CTRL_ID11_Pos     (14UL)                    /*!< ID11 (Bit 14)                                         */
#define TLE9563_SWK_ID0_CTRL_ID11_Msk     (0x4000UL)                /*!< ID11 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID0_CTRL_ID10_Pos     (13UL)                    /*!< ID10 (Bit 13)                                         */
#define TLE9563_SWK_ID0_CTRL_ID10_Msk     (0x2000UL)                /*!< ID10 (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_ID0_CTRL_ID9_Pos      (12UL)                    /*!< ID9 (Bit 12)                                          */
#define TLE9563_SWK_ID0_CTRL_ID9_Msk      (0x1000UL)                /*!< ID9 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID8_Pos      (11UL)                    /*!< ID8 (Bit 11)                                          */
#define TLE9563_SWK_ID0_CTRL_ID8_Msk      (0x800UL)                 /*!< ID8 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID7_Pos      (10UL)                    /*!< ID7 (Bit 10)                                          */
#define TLE9563_SWK_ID0_CTRL_ID7_Msk      (0x400UL)                 /*!< ID7 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID6_Pos      (9UL)                     /*!< ID6 (Bit 9)                                           */
#define TLE9563_SWK_ID0_CTRL_ID6_Msk      (0x200UL)                 /*!< ID6 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID5_Pos      (8UL)                     /*!< ID5 (Bit 8)                                           */
#define TLE9563_SWK_ID0_CTRL_ID5_Msk      (0x100UL)                 /*!< ID5 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID4_Pos      (6UL)                     /*!< ID4 (Bit 6)                                           */
#define TLE9563_SWK_ID0_CTRL_ID4_Msk      (0x40UL)                  /*!< ID4 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID3_Pos      (5UL)                     /*!< ID3 (Bit 5)                                           */
#define TLE9563_SWK_ID0_CTRL_ID3_Msk      (0x20UL)                  /*!< ID3 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID2_Pos      (4UL)                     /*!< ID2 (Bit 4)                                           */
#define TLE9563_SWK_ID0_CTRL_ID2_Msk      (0x10UL)                  /*!< ID2 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID1_Pos      (3UL)                     /*!< ID1 (Bit 3)                                           */
#define TLE9563_SWK_ID0_CTRL_ID1_Msk      (0x8UL)                   /*!< ID1 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_ID0_Pos      (2UL)                     /*!< ID0 (Bit 2)                                           */
#define TLE9563_SWK_ID0_CTRL_ID0_Msk      (0x4UL)                   /*!< ID0 (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_RTR_Pos      (1UL)                     /*!< RTR (Bit 1)                                           */
#define TLE9563_SWK_ID0_CTRL_RTR_Msk      (0x2UL)                   /*!< RTR (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_ID0_CTRL_IDE_Pos      (0UL)                     /*!< IDE (Bit 0)                                           */
#define TLE9563_SWK_ID0_CTRL_IDE_Msk      (0x1UL)                   /*!< IDE (Bitfield-Mask: 0x01)                             */
/* ===================================================  SWK_MASK_ID1_CTRL  =================================================== */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID28_Pos (15UL)              /*!< MASK_ID28 (Bit 15)                                    */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID28_Msk (0x8000UL)          /*!< MASK_ID28 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID27_Pos (14UL)              /*!< MASK_ID27 (Bit 14)                                    */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID27_Msk (0x4000UL)          /*!< MASK_ID27 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID26_Pos (13UL)              /*!< MASK_ID26 (Bit 13)                                    */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID26_Msk (0x2000UL)          /*!< MASK_ID26 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID25_Pos (12UL)              /*!< MASK_ID25 (Bit 12)                                    */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID25_Msk (0x1000UL)          /*!< MASK_ID25 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID24_Pos (11UL)              /*!< MASK_ID24 (Bit 11)                                    */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID24_Msk (0x800UL)           /*!< MASK_ID24 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID23_Pos (10UL)              /*!< MASK_ID23 (Bit 10)                                    */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID23_Msk (0x400UL)           /*!< MASK_ID23 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID22_Pos (9UL)               /*!< MASK_ID22 (Bit 9)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID22_Msk (0x200UL)           /*!< MASK_ID22 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID21_Pos (8UL)               /*!< MASK_ID21 (Bit 8)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID21_Msk (0x100UL)           /*!< MASK_ID21 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID20_Pos (7UL)               /*!< MASK_ID20 (Bit 7)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID20_Msk (0x80UL)            /*!< MASK_ID20 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID19_Pos (6UL)               /*!< MASK_ID19 (Bit 6)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID19_Msk (0x40UL)            /*!< MASK_ID19 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID18_Pos (5UL)               /*!< MASK_ID18 (Bit 5)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID18_Msk (0x20UL)            /*!< MASK_ID18 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID17_Pos (4UL)               /*!< MASK_ID17 (Bit 4)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID17_Msk (0x10UL)            /*!< MASK_ID17 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID16_Pos (3UL)               /*!< MASK_ID16 (Bit 3)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID16_Msk (0x8UL)             /*!< MASK_ID16 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID15_Pos (2UL)               /*!< MASK_ID15 (Bit 2)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID15_Msk (0x4UL)             /*!< MASK_ID15 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID14_Pos (1UL)               /*!< MASK_ID14 (Bit 1)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID14_Msk (0x2UL)             /*!< MASK_ID14 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID13_Pos (0UL)               /*!< MASK_ID13 (Bit 0)                                     */
#define TLE9563_SWK_MASK_ID1_CTRL_MASK_ID13_Msk (0x1UL)             /*!< MASK_ID13 (Bitfield-Mask: 0x01)                       */
/* ===================================================  SWK_MASK_ID0_CTRL  =================================================== */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID12_Pos (15UL)              /*!< MASK_ID12 (Bit 15)                                    */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID12_Msk (0x8000UL)          /*!< MASK_ID12 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID11_Pos (14UL)              /*!< MASK_ID11 (Bit 14)                                    */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID11_Msk (0x4000UL)          /*!< MASK_ID11 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID10_Pos (13UL)              /*!< MASK_ID10 (Bit 13)                                    */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID10_Msk (0x2000UL)          /*!< MASK_ID10 (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID9_Pos (12UL)               /*!< MASK_ID9 (Bit 12)                                     */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID9_Msk (0x1000UL)           /*!< MASK_ID9 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID8_Pos (11UL)               /*!< MASK_ID8 (Bit 11)                                     */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID8_Msk (0x800UL)            /*!< MASK_ID8 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID7_Pos (10UL)               /*!< MASK_ID7 (Bit 10)                                     */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID7_Msk (0x400UL)            /*!< MASK_ID7 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID6_Pos (9UL)                /*!< MASK_ID6 (Bit 9)                                      */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID6_Msk (0x200UL)            /*!< MASK_ID6 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID5_Pos (8UL)                /*!< MASK_ID5 (Bit 8)                                      */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID5_Msk (0x100UL)            /*!< MASK_ID5 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID4_Pos (6UL)                /*!< MASK_ID4 (Bit 6)                                      */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID4_Msk (0x40UL)             /*!< MASK_ID4 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID3_Pos (5UL)                /*!< MASK_ID3 (Bit 5)                                      */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID3_Msk (0x20UL)             /*!< MASK_ID3 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID2_Pos (4UL)                /*!< MASK_ID2 (Bit 4)                                      */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID2_Msk (0x10UL)             /*!< MASK_ID2 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID1_Pos (3UL)                /*!< MASK_ID1 (Bit 3)                                      */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID1_Msk (0x8UL)              /*!< MASK_ID1 (Bitfield-Mask: 0x01)                        */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID0_Pos (2UL)                /*!< MASK_ID0 (Bit 2)                                      */
#define TLE9563_SWK_MASK_ID0_CTRL_MASK_ID0_Msk (0x4UL)              /*!< MASK_ID0 (Bitfield-Mask: 0x01)                        */
/* =====================================================  SWK_DLC_CTRL  ====================================================== */
#define TLE9563_SWK_DLC_CTRL_DLC_Pos      (0UL)                     /*!< DLC (Bit 0)                                           */
#define TLE9563_SWK_DLC_CTRL_DLC_Msk      (0xfUL)                   /*!< DLC (Bitfield-Mask: 0x0f)                             */
/* ====================================================  SWK_DATA3_CTRL  ===================================================== */
#define TLE9563_SWK_DATA3_CTRL_DATA7_Pos  (8UL)                     /*!< DATA7 (Bit 8)                                         */
#define TLE9563_SWK_DATA3_CTRL_DATA7_Msk  (0xff00UL)                /*!< DATA7 (Bitfield-Mask: 0xff)                           */
#define TLE9563_SWK_DATA3_CTRL_DATA6_Pos  (0UL)                     /*!< DATA6 (Bit 0)                                         */
#define TLE9563_SWK_DATA3_CTRL_DATA6_Msk  (0xffUL)                  /*!< DATA6 (Bitfield-Mask: 0xff)                           */
/* ====================================================  SWK_DATA2_CTRL  ===================================================== */
#define TLE9563_SWK_DATA2_CTRL_DATA5_Pos  (8UL)                     /*!< DATA5 (Bit 8)                                         */
#define TLE9563_SWK_DATA2_CTRL_DATA5_Msk  (0xff00UL)                /*!< DATA5 (Bitfield-Mask: 0xff)                           */
#define TLE9563_SWK_DATA2_CTRL_DATA4_Pos  (0UL)                     /*!< DATA4 (Bit 0)                                         */
#define TLE9563_SWK_DATA2_CTRL_DATA4_Msk  (0xffUL)                  /*!< DATA4 (Bitfield-Mask: 0xff)                           */
/* ====================================================  SWK_DATA1_CTRL  ===================================================== */
#define TLE9563_SWK_DATA1_CTRL_DATA3_Pos  (8UL)                     /*!< DATA3 (Bit 8)                                         */
#define TLE9563_SWK_DATA1_CTRL_DATA3_Msk  (0xff00UL)                /*!< DATA3 (Bitfield-Mask: 0xff)                           */
#define TLE9563_SWK_DATA1_CTRL_DATA2_Pos  (0UL)                     /*!< DATA2 (Bit 0)                                         */
#define TLE9563_SWK_DATA1_CTRL_DATA2_Msk  (0xffUL)                  /*!< DATA2 (Bitfield-Mask: 0xff)                           */
/* ====================================================  SWK_DATA0_CTRL  ===================================================== */
#define TLE9563_SWK_DATA0_CTRL_DATA1_Pos  (8UL)                     /*!< DATA1 (Bit 8)                                         */
#define TLE9563_SWK_DATA0_CTRL_DATA1_Msk  (0xff00UL)                /*!< DATA1 (Bitfield-Mask: 0xff)                           */
#define TLE9563_SWK_DATA0_CTRL_DATA0_Pos  (0UL)                     /*!< DATA0 (Bit 0)                                         */
#define TLE9563_SWK_DATA0_CTRL_DATA0_Msk  (0xffUL)                  /*!< DATA0 (Bitfield-Mask: 0xff)                           */
/* ====================================================  SWK_CAN_FD_CTRL  ==================================================== */
#define TLE9563_SWK_CAN_FD_CTRL_DIS_ERR_CNT_Pos (5UL)               /*!< DIS_ERR_CNT (Bit 5)                                   */
#define TLE9563_SWK_CAN_FD_CTRL_DIS_ERR_CNT_Msk (0x20UL)            /*!< DIS_ERR_CNT (Bitfield-Mask: 0x01)                     */
#define TLE9563_SWK_CAN_FD_CTRL_FD_FILTER_Pos (1UL)                 /*!< FD_FILTER (Bit 1)                                     */
#define TLE9563_SWK_CAN_FD_CTRL_FD_FILTER_Msk (0xeUL)               /*!< FD_FILTER (Bitfield-Mask: 0x07)                       */
#define TLE9563_SWK_CAN_FD_CTRL_CAN_FD_EN_Pos (0UL)                 /*!< CAN_FD_EN (Bit 0)                                     */
#define TLE9563_SWK_CAN_FD_CTRL_CAN_FD_EN_Msk (0x1UL)               /*!< CAN_FD_EN (Bitfield-Mask: 0x01)                       */
/* ===================================================  SWK_OSC_TRIM_CTRL  =================================================== */
#define TLE9563_SWK_OSC_TRIM_CTRL_RX_WK_SEL_Pos (14UL)              /*!< RX_WK_SEL (Bit 14)                                    */
#define TLE9563_SWK_OSC_TRIM_CTRL_RX_WK_SEL_Msk (0x4000UL)          /*!< RX_WK_SEL (Bitfield-Mask: 0x01)                       */
#define TLE9563_SWK_OSC_TRIM_CTRL_TEMP_COEF_Pos (7UL)               /*!< TEMP_COEF (Bit 7)                                     */
#define TLE9563_SWK_OSC_TRIM_CTRL_TEMP_COEF_Msk (0xf80UL)           /*!< TEMP_COEF (Bitfield-Mask: 0x1f)                       */
#define TLE9563_SWK_OSC_TRIM_CTRL_TRIM_OSC_Pos (0UL)                /*!< TRIM_OSC (Bit 0)                                      */
#define TLE9563_SWK_OSC_TRIM_CTRL_TRIM_OSC_Msk (0x7fUL)             /*!< TRIM_OSC (Bitfield-Mask: 0x7f)                        */
/* ===================================================  SWK_OSC_CAL_STAT  ==================================================== */
#define TLE9563_SWK_OSC_CAL_STAT_OSC_CAL_H_Pos (8UL)                /*!< OSC_CAL_H (Bit 8)                                     */
#define TLE9563_SWK_OSC_CAL_STAT_OSC_CAL_H_Msk (0xff00UL)           /*!< OSC_CAL_H (Bitfield-Mask: 0xff)                       */
#define TLE9563_SWK_OSC_CAL_STAT_OSC_CAL_L_Pos (0UL)                /*!< OSC_CAL_L (Bit 0)                                     */
#define TLE9563_SWK_OSC_CAL_STAT_OSC_CAL_L_Msk (0xffUL)             /*!< OSC_CAL_L (Bitfield-Mask: 0xff)                       */
/* =====================================================  SWK_CDR_CTRL  ====================================================== */
#define TLE9563_SWK_CDR_CTRL_SEL_OSC_CLK_Pos (5UL)                  /*!< SEL_OSC_CLK (Bit 5)                                   */
#define TLE9563_SWK_CDR_CTRL_SEL_OSC_CLK_Msk (0x60UL)               /*!< SEL_OSC_CLK (Bitfield-Mask: 0x03)                     */
#define TLE9563_SWK_CDR_CTRL_SELFILT_Pos  (2UL)                     /*!< SELFILT (Bit 2)                                       */
#define TLE9563_SWK_CDR_CTRL_SELFILT_Msk  (0xcUL)                   /*!< SELFILT (Bitfield-Mask: 0x03)                         */
#define TLE9563_SWK_CDR_CTRL_CDR_EN_Pos   (0UL)                     /*!< CDR_EN (Bit 0)                                        */
#define TLE9563_SWK_CDR_CTRL_CDR_EN_Msk   (0x1UL)                   /*!< CDR_EN (Bitfield-Mask: 0x01)                          */
/* =====================================================  SWK_CDR_LIMIT  ===================================================== */
#define TLE9563_SWK_CDR_LIMIT_CDR_LIM_H_Pos (8UL)                   /*!< CDR_LIM_H (Bit 8)                                     */
#define TLE9563_SWK_CDR_LIMIT_CDR_LIM_H_Msk (0xff00UL)              /*!< CDR_LIM_H (Bitfield-Mask: 0xff)                       */
#define TLE9563_SWK_CDR_LIMIT_CDR_LIM_L_Pos (0UL)                   /*!< CDR_LIM_L (Bit 0)                                     */
#define TLE9563_SWK_CDR_LIMIT_CDR_LIM_L_Msk (0xffUL)                /*!< CDR_LIM_L (Bitfield-Mask: 0xff)                       */
/* =======================================================  SUP_STAT  ======================================================== */
#define TLE9563_SUP_STAT_POR_Pos          (15UL)                    /*!< POR (Bit 15)                                          */
#define TLE9563_SUP_STAT_POR_Msk          (0x8000UL)                /*!< POR (Bitfield-Mask: 0x01)                             */
#define TLE9563_SUP_STAT_CP_OT_Pos        (12UL)                    /*!< CP_OT (Bit 12)                                        */
#define TLE9563_SUP_STAT_CP_OT_Msk        (0x1000UL)                /*!< CP_OT (Bitfield-Mask: 0x01)                           */
#define TLE9563_SUP_STAT_VCC1_UV_FS_Pos   (11UL)                    /*!< VCC1_UV_FS (Bit 11)                                   */
#define TLE9563_SUP_STAT_VCC1_UV_FS_Msk   (0x800UL)                 /*!< VCC1_UV_FS (Bitfield-Mask: 0x01)                      */
#define TLE9563_SUP_STAT_HS_UV_Pos        (10UL)                    /*!< HS_UV (Bit 10)                                        */
#define TLE9563_SUP_STAT_HS_UV_Msk        (0x400UL)                 /*!< HS_UV (Bitfield-Mask: 0x01)                           */
#define TLE9563_SUP_STAT_HS_OV_Pos        (9UL)                     /*!< HS_OV (Bit 9)                                         */
#define TLE9563_SUP_STAT_HS_OV_Msk        (0x200UL)                 /*!< HS_OV (Bitfield-Mask: 0x01)                           */
#define TLE9563_SUP_STAT_VSINT_UV_Pos     (8UL)                     /*!< VSINT_UV (Bit 8)                                      */
#define TLE9563_SUP_STAT_VSINT_UV_Msk     (0x100UL)                 /*!< VSINT_UV (Bitfield-Mask: 0x01)                        */
#define TLE9563_SUP_STAT_VSINT_OV_Pos     (7UL)                     /*!< VSINT_OV (Bit 7)                                      */
#define TLE9563_SUP_STAT_VSINT_OV_Msk     (0x80UL)                  /*!< VSINT_OV (Bitfield-Mask: 0x01)                        */
#define TLE9563_SUP_STAT_VS_UV_Pos        (6UL)                     /*!< VS_UV (Bit 6)                                         */
#define TLE9563_SUP_STAT_VS_UV_Msk        (0x40UL)                  /*!< VS_UV (Bitfield-Mask: 0x01)                           */
#define TLE9563_SUP_STAT_VS_OV_Pos        (5UL)                     /*!< VS_OV (Bit 5)                                         */
#define TLE9563_SUP_STAT_VS_OV_Msk        (0x20UL)                  /*!< VS_OV (Bitfield-Mask: 0x01)                           */
#define TLE9563_SUP_STAT_CP_UV_Pos        (4UL)                     /*!< CP_UV (Bit 4)                                         */
#define TLE9563_SUP_STAT_CP_UV_Msk        (0x10UL)                  /*!< CP_UV (Bitfield-Mask: 0x01)                           */
#define TLE9563_SUP_STAT_VCC1_SC_Pos      (3UL)                     /*!< VCC1_SC (Bit 3)                                       */
#define TLE9563_SUP_STAT_VCC1_SC_Msk      (0x8UL)                   /*!< VCC1_SC (Bitfield-Mask: 0x01)                         */
#define TLE9563_SUP_STAT_VCC1_UV_Pos      (2UL)                     /*!< VCC1_UV (Bit 2)                                       */
#define TLE9563_SUP_STAT_VCC1_UV_Msk      (0x4UL)                   /*!< VCC1_UV (Bitfield-Mask: 0x01)                         */
#define TLE9563_SUP_STAT_VCC1_OV_Pos      (1UL)                     /*!< VCC1_OV (Bit 1)                                       */
#define TLE9563_SUP_STAT_VCC1_OV_Msk      (0x2UL)                   /*!< VCC1_OV (Bitfield-Mask: 0x01)                         */
#define TLE9563_SUP_STAT_VCC1_WARN_Pos    (0UL)                     /*!< VCC1_WARN (Bit 0)                                     */
#define TLE9563_SUP_STAT_VCC1_WARN_Msk    (0x1UL)                   /*!< VCC1_WARN (Bitfield-Mask: 0x01)                       */
/* ======================================================  THERM_STAT  ======================================================= */
#define TLE9563_THERM_STAT_TSD2_SAFE_Pos  (3UL)                     /*!< TSD2_SAFE (Bit 3)                                     */
#define TLE9563_THERM_STAT_TSD2_SAFE_Msk  (0x8UL)                   /*!< TSD2_SAFE (Bitfield-Mask: 0x01)                       */
#define TLE9563_THERM_STAT_TSD2_Pos       (2UL)                     /*!< TSD2 (Bit 2)                                          */
#define TLE9563_THERM_STAT_TSD2_Msk       (0x4UL)                   /*!< TSD2 (Bitfield-Mask: 0x01)                            */
#define TLE9563_THERM_STAT_TSD1_Pos       (1UL)                     /*!< TSD1 (Bit 1)                                          */
#define TLE9563_THERM_STAT_TSD1_Msk       (0x2UL)                   /*!< TSD1 (Bitfield-Mask: 0x01)                            */
#define TLE9563_THERM_STAT_TPW_Pos        (0UL)                     /*!< TPW (Bit 0)                                           */
#define TLE9563_THERM_STAT_TPW_Msk        (0x1UL)                   /*!< TPW (Bitfield-Mask: 0x01)                             */
/* =======================================================  DEV_STAT  ======================================================== */
#define TLE9563_DEV_STAT_CRC_STAT_Pos     (9UL)                     /*!< CRC_STAT (Bit 9)                                      */
#define TLE9563_DEV_STAT_CRC_STAT_Msk     (0x200UL)                 /*!< CRC_STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_DEV_STAT_CRC_FAIL_Pos     (8UL)                     /*!< CRC_FAIL (Bit 8)                                      */
#define TLE9563_DEV_STAT_CRC_FAIL_Msk     (0x100UL)                 /*!< CRC_FAIL (Bitfield-Mask: 0x01)                        */
#define TLE9563_DEV_STAT_DEV_STAT_Pos     (6UL)                     /*!< DEV_STAT (Bit 6)                                      */
#define TLE9563_DEV_STAT_DEV_STAT_Msk     (0xc0UL)                  /*!< DEV_STAT (Bitfield-Mask: 0x03)                        */
#define TLE9563_DEV_STAT_SW_DEV_Pos       (4UL)                     /*!< SW_DEV (Bit 4)                                        */
#define TLE9563_DEV_STAT_SW_DEV_Msk       (0x10UL)                  /*!< SW_DEV (Bitfield-Mask: 0x01)                          */
#define TLE9563_DEV_STAT_WD_FAIL_Pos      (2UL)                     /*!< WD_FAIL (Bit 2)                                       */
#define TLE9563_DEV_STAT_WD_FAIL_Msk      (0xcUL)                   /*!< WD_FAIL (Bitfield-Mask: 0x03)                         */
#define TLE9563_DEV_STAT_SPI_FAIL_Pos     (1UL)                     /*!< SPI_FAIL (Bit 1)                                      */
#define TLE9563_DEV_STAT_SPI_FAIL_Msk     (0x2UL)                   /*!< SPI_FAIL (Bitfield-Mask: 0x01)                        */
#define TLE9563_DEV_STAT_FAILURE_Pos      (0UL)                     /*!< FAILURE (Bit 0)                                       */
#define TLE9563_DEV_STAT_FAILURE_Msk      (0x1UL)                   /*!< FAILURE (Bitfield-Mask: 0x01)                         */
/* =======================================================  BUS_STAT  ======================================================== */
#define TLE9563_BUS_STAT_CANTO_Pos        (4UL)                     /*!< CANTO (Bit 4)                                         */
#define TLE9563_BUS_STAT_CANTO_Msk        (0x10UL)                  /*!< CANTO (Bitfield-Mask: 0x01)                           */
#define TLE9563_BUS_STAT_SYSERR_Pos       (3UL)                     /*!< SYSERR (Bit 3)                                        */
#define TLE9563_BUS_STAT_SYSERR_Msk       (0x8UL)                   /*!< SYSERR (Bitfield-Mask: 0x01)                          */
#define TLE9563_BUS_STAT_CAN_FAIL_Pos     (1UL)                     /*!< CAN_FAIL (Bit 1)                                      */
#define TLE9563_BUS_STAT_CAN_FAIL_Msk     (0x6UL)                   /*!< CAN_FAIL (Bitfield-Mask: 0x03)                        */
#define TLE9563_BUS_STAT_VCAN_UV_Pos      (0UL)                     /*!< VCAN_UV (Bit 0)                                       */
#define TLE9563_BUS_STAT_VCAN_UV_Msk      (0x1UL)                   /*!< VCAN_UV (Bitfield-Mask: 0x01)                         */
/* ========================================================  WK_STAT  ======================================================== */
#define TLE9563_WK_STAT_CAN_WU_Pos        (9UL)                     /*!< CAN_WU (Bit 9)                                        */
#define TLE9563_WK_STAT_CAN_WU_Msk        (0x200UL)                 /*!< CAN_WU (Bitfield-Mask: 0x01)                          */
#define TLE9563_WK_STAT_TIMER2_WU_Pos     (8UL)                     /*!< TIMER2_WU (Bit 8)                                     */
#define TLE9563_WK_STAT_TIMER2_WU_Msk     (0x100UL)                 /*!< TIMER2_WU (Bitfield-Mask: 0x01)                       */
#define TLE9563_WK_STAT_TIMER1_WU_Pos     (7UL)                     /*!< TIMER1_WU (Bit 7)                                     */
#define TLE9563_WK_STAT_TIMER1_WU_Msk     (0x80UL)                  /*!< TIMER1_WU (Bitfield-Mask: 0x01)                       */
#define TLE9563_WK_STAT_WK5_WU_Pos        (4UL)                     /*!< WK5_WU (Bit 4)                                        */
#define TLE9563_WK_STAT_WK5_WU_Msk        (0x10UL)                  /*!< WK5_WU (Bitfield-Mask: 0x01)                          */
#define TLE9563_WK_STAT_WK4_WU_Pos        (3UL)                     /*!< WK4_WU (Bit 3)                                        */
#define TLE9563_WK_STAT_WK4_WU_Msk        (0x8UL)                   /*!< WK4_WU (Bitfield-Mask: 0x01)                          */
/* ======================================================  WK_LVL_STAT  ====================================================== */
#define TLE9563_WK_LVL_STAT_WK5_LVL_Pos   (4UL)                     /*!< WK5_LVL (Bit 4)                                       */
#define TLE9563_WK_LVL_STAT_WK5_LVL_Msk   (0x10UL)                  /*!< WK5_LVL (Bitfield-Mask: 0x01)                         */
#define TLE9563_WK_LVL_STAT_WK4_LVL_Pos   (3UL)                     /*!< WK4_LVL (Bit 3)                                       */
#define TLE9563_WK_LVL_STAT_WK4_LVL_Msk   (0x8UL)                   /*!< WK4_LVL (Bitfield-Mask: 0x01)                         */
/* ===================================================  HS_OL_OC_OT_STAT  ==================================================== */
#define TLE9563_HS_OL_OC_OT_STAT_HS3_OT_Pos (12UL)                  /*!< HS3_OT (Bit 12)                                       */
#define TLE9563_HS_OL_OC_OT_STAT_HS3_OT_Msk (0x1000UL)              /*!< HS3_OT (Bitfield-Mask: 0x01)                          */
#define TLE9563_HS_OL_OC_OT_STAT_HS2_OT_Pos (11UL)                  /*!< HS2_OT (Bit 11)                                       */
#define TLE9563_HS_OL_OC_OT_STAT_HS2_OT_Msk (0x800UL)               /*!< HS2_OT (Bitfield-Mask: 0x01)                          */
#define TLE9563_HS_OL_OC_OT_STAT_HS1_OT_Pos (10UL)                  /*!< HS1_OT (Bit 10)                                       */
#define TLE9563_HS_OL_OC_OT_STAT_HS1_OT_Msk (0x400UL)               /*!< HS1_OT (Bitfield-Mask: 0x01)                          */
#define TLE9563_HS_OL_OC_OT_STAT_HS3_OL_Pos (7UL)                   /*!< HS3_OL (Bit 7)                                        */
#define TLE9563_HS_OL_OC_OT_STAT_HS3_OL_Msk (0x80UL)                /*!< HS3_OL (Bitfield-Mask: 0x01)                          */
#define TLE9563_HS_OL_OC_OT_STAT_HS2_OL_Pos (6UL)                   /*!< HS2_OL (Bit 6)                                        */
#define TLE9563_HS_OL_OC_OT_STAT_HS2_OL_Msk (0x40UL)                /*!< HS2_OL (Bitfield-Mask: 0x01)                          */
#define TLE9563_HS_OL_OC_OT_STAT_HS1_OL_Pos (5UL)                   /*!< HS1_OL (Bit 5)                                        */
#define TLE9563_HS_OL_OC_OT_STAT_HS1_OL_Msk (0x20UL)                /*!< HS1_OL (Bitfield-Mask: 0x01)                          */
#define TLE9563_HS_OL_OC_OT_STAT_HS3_OC_Pos (2UL)                   /*!< HS3_OC (Bit 2)                                        */
#define TLE9563_HS_OL_OC_OT_STAT_HS3_OC_Msk (0x4UL)                 /*!< HS3_OC (Bitfield-Mask: 0x01)                          */
#define TLE9563_HS_OL_OC_OT_STAT_HS2_OC_Pos (1UL)                   /*!< HS2_OC (Bit 1)                                        */
#define TLE9563_HS_OL_OC_OT_STAT_HS2_OC_Msk (0x2UL)                 /*!< HS2_OC (Bitfield-Mask: 0x01)                          */
#define TLE9563_HS_OL_OC_OT_STAT_HS1_OC_Pos (0UL)                   /*!< HS1_OC (Bit 0)                                        */
#define TLE9563_HS_OL_OC_OT_STAT_HS1_OC_Msk (0x1UL)                 /*!< HS1_OC (Bitfield-Mask: 0x01)                          */
/* =======================================================  GEN_STAT  ======================================================== */
#define TLE9563_GEN_STAT_HB3VOUT_Pos      (8UL)                     /*!< HB3VOUT (Bit 8)                                       */
#define TLE9563_GEN_STAT_HB3VOUT_Msk      (0x100UL)                 /*!< HB3VOUT (Bitfield-Mask: 0x01)                         */
#define TLE9563_GEN_STAT_HB2VOUT_Pos      (7UL)                     /*!< HB2VOUT (Bit 7)                                       */
#define TLE9563_GEN_STAT_HB2VOUT_Msk      (0x80UL)                  /*!< HB2VOUT (Bitfield-Mask: 0x01)                         */
#define TLE9563_GEN_STAT_HB1VOUT_Pos      (6UL)                     /*!< HB1VOUT (Bit 6)                                       */
#define TLE9563_GEN_STAT_HB1VOUT_Msk      (0x40UL)                  /*!< HB1VOUT (Bitfield-Mask: 0x01)                         */
#define TLE9563_GEN_STAT_PWM6STAT_Pos     (5UL)                     /*!< PWM6STAT (Bit 5)                                      */
#define TLE9563_GEN_STAT_PWM6STAT_Msk     (0x20UL)                  /*!< PWM6STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_GEN_STAT_PWM5STAT_Pos     (4UL)                     /*!< PWM5STAT (Bit 4)                                      */
#define TLE9563_GEN_STAT_PWM5STAT_Msk     (0x10UL)                  /*!< PWM5STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_GEN_STAT_PWM4STAT_Pos     (3UL)                     /*!< PWM4STAT (Bit 3)                                      */
#define TLE9563_GEN_STAT_PWM4STAT_Msk     (0x8UL)                   /*!< PWM4STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_GEN_STAT_PWM3STAT_Pos     (2UL)                     /*!< PWM3STAT (Bit 2)                                      */
#define TLE9563_GEN_STAT_PWM3STAT_Msk     (0x4UL)                   /*!< PWM3STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_GEN_STAT_PWM2STAT_Pos     (1UL)                     /*!< PWM2STAT (Bit 1)                                      */
#define TLE9563_GEN_STAT_PWM2STAT_Msk     (0x2UL)                   /*!< PWM2STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_GEN_STAT_PWM1STAT_Pos     (0UL)                     /*!< PWM1STAT (Bit 0)                                      */
#define TLE9563_GEN_STAT_PWM1STAT_Msk     (0x1UL)                   /*!< PWM1STAT (Bitfield-Mask: 0x01)                        */
/* =========================================================  TDREG  ========================================================= */
#define TLE9563_TDREG_IPDCHG3_ST_Pos      (10UL)                    /*!< IPDCHG3_ST (Bit 10)                                   */
#define TLE9563_TDREG_IPDCHG3_ST_Msk      (0x400UL)                 /*!< IPDCHG3_ST (Bitfield-Mask: 0x01)                      */
#define TLE9563_TDREG_IPDCHG2_ST_Pos      (9UL)                     /*!< IPDCHG2_ST (Bit 9)                                    */
#define TLE9563_TDREG_IPDCHG2_ST_Msk      (0x200UL)                 /*!< IPDCHG2_ST (Bitfield-Mask: 0x01)                      */
#define TLE9563_TDREG_IPDCHG1_ST_Pos      (8UL)                     /*!< IPDCHG1_ST (Bit 8)                                    */
#define TLE9563_TDREG_IPDCHG1_ST_Msk      (0x100UL)                 /*!< IPDCHG1_ST (Bitfield-Mask: 0x01)                      */
#define TLE9563_TDREG_IPCHG3_ST_Pos       (6UL)                     /*!< IPCHG3_ST (Bit 6)                                     */
#define TLE9563_TDREG_IPCHG3_ST_Msk       (0x40UL)                  /*!< IPCHG3_ST (Bitfield-Mask: 0x01)                       */
#define TLE9563_TDREG_IPCHG2_ST_Pos       (5UL)                     /*!< IPCHG2_ST (Bit 5)                                     */
#define TLE9563_TDREG_IPCHG2_ST_Msk       (0x20UL)                  /*!< IPCHG2_ST (Bitfield-Mask: 0x01)                       */
#define TLE9563_TDREG_IPCHG1_ST_Pos       (4UL)                     /*!< IPCHG1_ST (Bit 4)                                     */
#define TLE9563_TDREG_IPCHG1_ST_Msk       (0x10UL)                  /*!< IPCHG1_ST (Bitfield-Mask: 0x01)                       */
#define TLE9563_TDREG_TDREG3_Pos          (2UL)                     /*!< TDREG3 (Bit 2)                                        */
#define TLE9563_TDREG_TDREG3_Msk          (0x4UL)                   /*!< TDREG3 (Bitfield-Mask: 0x01)                          */
#define TLE9563_TDREG_TDREG2_Pos          (1UL)                     /*!< TDREG2 (Bit 1)                                        */
#define TLE9563_TDREG_TDREG2_Msk          (0x2UL)                   /*!< TDREG2 (Bitfield-Mask: 0x01)                          */
#define TLE9563_TDREG_TDREG1_Pos          (0UL)                     /*!< TDREG1 (Bit 0)                                        */
#define TLE9563_TDREG_TDREG1_Msk          (0x1UL)                   /*!< TDREG1 (Bitfield-Mask: 0x01)                          */
/* =========================================================  DSOV  ========================================================== */
#define TLE9563_DSOV_OC_CSA_Pos           (14UL)                    /*!< OC_CSA (Bit 14)                                       */
#define TLE9563_DSOV_OC_CSA_Msk           (0x4000UL)                /*!< OC_CSA (Bitfield-Mask: 0x01)                          */
#define TLE9563_DSOV_VSINTOVBRAKE_ST_Pos  (13UL)                    /*!< VSINTOVBRAKE_ST (Bit 13)                              */
#define TLE9563_DSOV_VSINTOVBRAKE_ST_Msk  (0x2000UL)                /*!< VSINTOVBRAKE_ST (Bitfield-Mask: 0x01)                 */
#define TLE9563_DSOV_VSOVBRAKE_ST_Pos     (12UL)                    /*!< VSOVBRAKE_ST (Bit 12)                                 */
#define TLE9563_DSOV_VSOVBRAKE_ST_Msk     (0x1000UL)                /*!< VSOVBRAKE_ST (Bitfield-Mask: 0x01)                    */
#define TLE9563_DSOV_LS3DSOV_BRK_Pos      (10UL)                    /*!< LS3DSOV_BRK (Bit 10)                                  */
#define TLE9563_DSOV_LS3DSOV_BRK_Msk      (0x400UL)                 /*!< LS3DSOV_BRK (Bitfield-Mask: 0x01)                     */
#define TLE9563_DSOV_LS2DSOV_BRK_Pos      (9UL)                     /*!< LS2DSOV_BRK (Bit 9)                                   */
#define TLE9563_DSOV_LS2DSOV_BRK_Msk      (0x200UL)                 /*!< LS2DSOV_BRK (Bitfield-Mask: 0x01)                     */
#define TLE9563_DSOV_LS1DSOV_BRK_Pos      (8UL)                     /*!< LS1DSOV_BRK (Bit 8)                                   */
#define TLE9563_DSOV_LS1DSOV_BRK_Msk      (0x100UL)                 /*!< LS1DSOV_BRK (Bitfield-Mask: 0x01)                     */
#define TLE9563_DSOV_LS3DSOV_Pos          (5UL)                     /*!< LS3DSOV (Bit 5)                                       */
#define TLE9563_DSOV_LS3DSOV_Msk          (0x20UL)                  /*!< LS3DSOV (Bitfield-Mask: 0x01)                         */
#define TLE9563_DSOV_HS3DSOV_Pos          (4UL)                     /*!< HS3DSOV (Bit 4)                                       */
#define TLE9563_DSOV_HS3DSOV_Msk          (0x10UL)                  /*!< HS3DSOV (Bitfield-Mask: 0x01)                         */
#define TLE9563_DSOV_LS2DSOV_Pos          (3UL)                     /*!< LS2DSOV (Bit 3)                                       */
#define TLE9563_DSOV_LS2DSOV_Msk          (0x8UL)                   /*!< LS2DSOV (Bitfield-Mask: 0x01)                         */
#define TLE9563_DSOV_HS2DSOV_Pos          (2UL)                     /*!< HS2DSOV (Bit 2)                                       */
#define TLE9563_DSOV_HS2DSOV_Msk          (0x4UL)                   /*!< HS2DSOV (Bitfield-Mask: 0x01)                         */
#define TLE9563_DSOV_LS1DSOV_Pos          (1UL)                     /*!< LS1DSOV (Bit 1)                                       */
#define TLE9563_DSOV_LS1DSOV_Msk          (0x2UL)                   /*!< LS1DSOV (Bitfield-Mask: 0x01)                         */
#define TLE9563_DSOV_HS1DSOV_Pos          (0UL)                     /*!< HS1DSOV (Bit 0)                                       */
#define TLE9563_DSOV_HS1DSOV_Msk          (0x1UL)                   /*!< HS1DSOV (Bitfield-Mask: 0x01)                         */
/* =====================================================  EFF_TDON_OFF1  ===================================================== */
#define TLE9563_EFF_TDON_OFF1_TDOFF1EFF_Pos (8UL)                   /*!< TDOFF1EFF (Bit 8)                                     */
#define TLE9563_EFF_TDON_OFF1_TDOFF1EFF_Msk (0x3f00UL)              /*!< TDOFF1EFF (Bitfield-Mask: 0x3f)                       */
#define TLE9563_EFF_TDON_OFF1_TDON1EFF_Pos (0UL)                    /*!< TDON1EFF (Bit 0)                                      */
#define TLE9563_EFF_TDON_OFF1_TDON1EFF_Msk (0x3fUL)                 /*!< TDON1EFF (Bitfield-Mask: 0x3f)                        */
/* =====================================================  EFF_TDON_OFF2  ===================================================== */
#define TLE9563_EFF_TDON_OFF2_TDOFF2EFF_Pos (8UL)                   /*!< TDOFF2EFF (Bit 8)                                     */
#define TLE9563_EFF_TDON_OFF2_TDOFF2EFF_Msk (0x3f00UL)              /*!< TDOFF2EFF (Bitfield-Mask: 0x3f)                       */
#define TLE9563_EFF_TDON_OFF2_TDON2EFF_Pos (0UL)                    /*!< TDON2EFF (Bit 0)                                      */
#define TLE9563_EFF_TDON_OFF2_TDON2EFF_Msk (0x3fUL)                 /*!< TDON2EFF (Bitfield-Mask: 0x3f)                        */
/* =====================================================  EFF_TDON_OFF3  ===================================================== */
#define TLE9563_EFF_TDON_OFF3_TDOFF3EFF_Pos (8UL)                   /*!< TDOFF3EFF (Bit 8)                                     */
#define TLE9563_EFF_TDON_OFF3_TDOFF3EFF_Msk (0x3f00UL)              /*!< TDOFF3EFF (Bitfield-Mask: 0x3f)                       */
#define TLE9563_EFF_TDON_OFF3_TDON3EFF_Pos (0UL)                    /*!< TDON3EFF (Bit 0)                                      */
#define TLE9563_EFF_TDON_OFF3_TDON3EFF_Msk (0x3fUL)                 /*!< TDON3EFF (Bitfield-Mask: 0x3f)                        */
/* ======================================================  TRISE_FALL1  ====================================================== */
#define TLE9563_TRISE_FALL1_TFALL1_Pos    (8UL)                     /*!< TFALL1 (Bit 8)                                        */
#define TLE9563_TRISE_FALL1_TFALL1_Msk    (0x3f00UL)                /*!< TFALL1 (Bitfield-Mask: 0x3f)                          */
#define TLE9563_TRISE_FALL1_TRISE1_Pos    (0UL)                     /*!< TRISE1 (Bit 0)                                        */
#define TLE9563_TRISE_FALL1_TRISE1_Msk    (0x3fUL)                  /*!< TRISE1 (Bitfield-Mask: 0x3f)                          */
/* ======================================================  TRISE_FALL2  ====================================================== */
#define TLE9563_TRISE_FALL2_TFALL2_Pos    (8UL)                     /*!< TFALL2 (Bit 8)                                        */
#define TLE9563_TRISE_FALL2_TFALL2_Msk    (0x3f00UL)                /*!< TFALL2 (Bitfield-Mask: 0x3f)                          */
#define TLE9563_TRISE_FALL2_TRISE2_Pos    (0UL)                     /*!< TRISE2 (Bit 0)                                        */
#define TLE9563_TRISE_FALL2_TRISE2_Msk    (0x3fUL)                  /*!< TRISE2 (Bitfield-Mask: 0x3f)                          */
/* ======================================================  TRISE_FALL3  ====================================================== */
#define TLE9563_TRISE_FALL3_TFALL3_Pos    (8UL)                     /*!< TFALL3 (Bit 8)                                        */
#define TLE9563_TRISE_FALL3_TFALL3_Msk    (0x3f00UL)                /*!< TFALL3 (Bitfield-Mask: 0x3f)                          */
#define TLE9563_TRISE_FALL3_TRISE3_Pos    (0UL)                     /*!< TRISE3 (Bit 0)                                        */
#define TLE9563_TRISE_FALL3_TRISE3_Msk    (0x3fUL)                  /*!< TRISE3 (Bitfield-Mask: 0x3f)                          */
/* =======================================================  SWK_STAT  ======================================================== */
#define TLE9563_SWK_STAT_SYNC_Pos         (6UL)                     /*!< SYNC (Bit 6)                                          */
#define TLE9563_SWK_STAT_SYNC_Msk         (0x40UL)                  /*!< SYNC (Bitfield-Mask: 0x01)                            */
#define TLE9563_SWK_STAT_WUP_Pos          (5UL)                     /*!< WUP (Bit 5)                                           */
#define TLE9563_SWK_STAT_WUP_Msk          (0x20UL)                  /*!< WUP (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_STAT_WUF_Pos          (4UL)                     /*!< WUF (Bit 4)                                           */
#define TLE9563_SWK_STAT_WUF_Msk          (0x10UL)                  /*!< WUF (Bitfield-Mask: 0x01)                             */
#define TLE9563_SWK_STAT_CANSIL_Pos       (3UL)                     /*!< CANSIL (Bit 3)                                        */
#define TLE9563_SWK_STAT_CANSIL_Msk       (0x8UL)                   /*!< CANSIL (Bitfield-Mask: 0x01)                          */
#define TLE9563_SWK_STAT_SWK_SET_Pos      (2UL)                     /*!< SWK_SET (Bit 2)                                       */
#define TLE9563_SWK_STAT_SWK_SET_Msk      (0x4UL)                   /*!< SWK_SET (Bitfield-Mask: 0x01)                         */
/* =====================================================  SWK_ECNT_STAT  ===================================================== */
#define TLE9563_SWK_ECNT_STAT_ECNT_Pos    (0UL)                     /*!< ECNT (Bit 0)                                          */
#define TLE9563_SWK_ECNT_STAT_ECNT_Msk    (0x3fUL)                  /*!< ECNT (Bitfield-Mask: 0x3f)                            */
/* =====================================================  SWK_CDR_STAT  ====================================================== */
#define TLE9563_SWK_CDR_STAT_N_AVG_Pos    (4UL)                     /*!< N_AVG (Bit 4)                                         */
#define TLE9563_SWK_CDR_STAT_N_AVG_Msk    (0xfff0UL)                /*!< N_AVG (Bitfield-Mask: 0xfff)                          */
/* =====================================================  FAM_PROD_STAT  ===================================================== */
#define TLE9563_FAM_PROD_STAT_FAM_Pos     (7UL)                     /*!< FAM (Bit 7)                                           */
#define TLE9563_FAM_PROD_STAT_FAM_Msk     (0x780UL)                 /*!< FAM (Bitfield-Mask: 0x0f)                             */
#define TLE9563_FAM_PROD_STAT_PROD_Pos    (0UL)                     /*!< PROD (Bit 0)                                          */
#define TLE9563_FAM_PROD_STAT_PROD_Msk    (0x7fUL)                  /*!< PROD (Bitfield-Mask: 0x7f)                            */
/* ===============================================  STATUS INFORMATION FIELD  ================================================ */
#define TLE9563_SIF_SPI_CRC_FAIL_Pos      (7UL)                     /*!< SPI_CRC_FAIL (Bit 7)                                  */
#define TLE9563_SIF_SPI_CRC_FAIL_Msk      (0x80UL)                  /*!< SPI_CRC_FAIL (Bitfield-Mask: 0x01)                    */
#define TLE9563_SIF_BD_STAT_Pos           (6UL)                     /*!< BD_STAT (Bit 6)                                       */
#define TLE9563_SIF_BD_STAT_Msk           (0x40UL)                  /*!< BD_STAT (Bitfield-Mask: 0x01)                         */
#define TLE9563_SIF_DEV_STAT_Pos          (5UL)                     /*!< DEV_STAT (Bit 5)                                      */
#define TLE9563_SIF_DEV_STAT_Msk          (0x20UL)                  /*!< DEV_STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_SIF_HS_STAT_Pos           (4UL)                     /*!< HS_STAT (Bit 4)                                       */
#define TLE9563_SIF_HS_STAT_Msk           (0x10UL)                  /*!< HS_STAT (Bitfield-Mask: 0x01)                         */
#define TLE9563_SIF_WAKE_UP_Pos           (3UL)                     /*!< WAKE_UP (Bit 3)                                       */
#define TLE9563_SIF_WAKE_UP_Msk           (0x8UL)                   /*!< WAKE_UP (Bitfield-Mask: 0x01)                         */
#define TLE9563_SIF_BUS_STAT_Pos          (2UL)                     /*!< BUS_STAT (Bit 2)                                      */
#define TLE9563_SIF_BUS_STAT_Msk          (0x4UL)                   /*!< BUS_STAT (Bitfield-Mask: 0x01)                        */
#define TLE9563_SIF_TEMP_STAT_Pos         (1UL)                     /*!< TEMP_STAT (Bit 1)                                     */
#define TLE9563_SIF_TEMP_STAT_Msk         (0x2UL)                   /*!< TEMP_STAT (Bitfield-Mask: 0x01)                       */
#define TLE9563_SIF_SUPPLY_STAT_Pos       (0UL)                     /*!< SUPPLY_STAT (Bit 0)                                   */
#define TLE9563_SIF_SUPPLY_STAT_Msk       (0x1UL)                   /*!< SUPPLY_STAT (Bitfield-Mask: 0x01)                     */

/** @} */ /* End of group PosMask_peripherals */


#ifdef __cplusplus
}
#endif

#endif /* TLE9563_H */


/**@}*/ /* End of group TLE9563 */
