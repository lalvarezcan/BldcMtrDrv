/**
 *  @file TLE9563_defines.h
 *  @author Infineon
 *  @date 30.11.2022
 *	@brief TL9563 specific Device Driver implementation from Infineon Technologies AG.
 *	@note  This file includes the initialization values for the TLE9563 registers.
 *
 ***********************************************************************************************************************
 *
 * Copyright (c) 2022, Infineon Technologies AG
 * All rights reserved.
 *
 **********************************************************************************************************************
 */

/**
 * @addtogroup TLE9563_Definitions
 * @{
 */

#ifndef TLE9563_DEFINES_H
#define TLE9563_DEFINES_H

/*******************************************************************************
**                          Global Macro Declarations                         **
*******************************************************************************/

/** \brief XML Version 2.0.1.
*/
#define TLE9563_XML_VERSION (20001)

/** \brief BRAKE Register initalization value.
*/
#define TLE9563_BRAKE (0xA0)

/** \brief BUS_CTRL Register initalization value.
*/
#define TLE9563_BUS_CTRL (0x0)

/** \brief CCP_BLK_BNK0 Register initalization value.
*/
#define TLE9563_CCP_BLK_BNK0 (0x7700)

/** \brief CCP_BLK_BNK1 Register initalization value.
*/
#define TLE9563_CCP_BLK_BNK1 (0x7701)

/** \brief CCP_BLK_BNK2 Register initalization value.
*/
#define TLE9563_CCP_BLK_BNK2 (0x7702)

/** \brief CCP_BLK_BNK4 Register initalization value.
*/
#define TLE9563_CCP_BLK_BNK4 (0x7704)

/** \brief CCP_BLK_BNK5 Register initalization value.
*/
#define TLE9563_CCP_BLK_BNK5 (0x7705)

/** \brief CCP_BLK_BNK6 Register initalization value.
*/
#define TLE9563_CCP_BLK_BNK6 (0x7706)

/** \brief Enable/Disable CRC (0 = static MOSI pattern 0xA5 / MISO 0x5A).
*/
#ifndef TLE9563_CRC_EN
#define TLE9563_CRC_EN (0x1)
#endif

/** \brief Enable/Disable CRC-recovery during Initalization.
*/
#define TLE9563_CRC_REC_INIT (0x1)

/** \brief Calculate CRC Checksum at runtime.
*/
#define TLE956x_CRC8_RUNTIME (0x1)

/** \brief Calculate CRC Checksum based on a look-up-table.
*/
#define TLE956x_CRC8_LUT (0x2)

/** \brief Calculation Mode of the CRC Calculation.
*/
#define TLE956x_CRC8_CALC_MODE TLE956x_CRC8_LUT

/** \brief CSA Register initalization value.
*/
#define TLE9563_CSA (0x121)

/** \brief GENCTRL Register initalization value.
*/
#define TLE9563_GENCTRL (0x801)

/** \brief HBMODE Register initalization value.
*/
#define TLE9563_HBMODE (0x222)

/** \brief HB_ICHG_BNK0 Register initalization value.
*/
#define TLE9563_HB_ICHG_BNK0 (0x3CD0)

/** \brief HB_ICHG_BNK1 Register initalization value.
*/
#define TLE9563_HB_ICHG_BNK1 (0x3CD1)

/** \brief HB_ICHG_BNK2 Register initalization value.
*/
#define TLE9563_HB_ICHG_BNK2 (0x3CD2)

/** \brief HB_ICHG_BNK4 Register initalization value.
*/
#define TLE9563_HB_ICHG_BNK4 (0xD4)

/** \brief HB_ICHG_BNK5 Register initalization value.
*/
#define TLE9563_HB_ICHG_BNK5 (0xD5)

/** \brief HB_ICHG_BNK6 Register initalization value.
*/
#define TLE9563_HB_ICHG_BNK6 (0xD6)

/** \brief HB_ICHG_MAX Register initalization value.
*/
#define TLE9563_HB_ICHG_MAX (0x0)

/** \brief HB_PCHG_INIT_BNK0 Register initalization value.
*/
#define TLE9563_HB_PCHG_INIT_BNK0 (0x3CD0)

/** \brief HB_PCHG_INIT_BNK1 Register initalization value.
*/
#define TLE9563_HB_PCHG_INIT_BNK1 (0x3CD1)

/** \brief HB_PCHG_INIT_BNK2 Register initalization value.
*/
#define TLE9563_HB_PCHG_INIT_BNK2 (0x3CD2)

/** \brief HS_CTRL Register initalization value.
*/
#define TLE9563_HS_CTRL (0x0)

/** \brief HS_VDS Register initalization value.
*/
#define TLE9563_HS_VDS (0x49)

/** \brief HW_CTRL Register initalization value.
*/
#define TLE9563_HW_CTRL (0x0)

/** \brief INT_MASK Register initalization value.
*/
#define TLE9563_INT_MASK (0x140)

/** \brief LS_VDS Register initalization value.
*/
#define TLE9563_LS_VDS (0x49)

/** \brief M_S_CTRL Register initalization value.
*/
#define TLE9563_M_S_CTRL (0x0)

/** \brief PWM_CTRL_BNK0 Register initalization value.
*/
#define TLE9563_PWM_CTRL_BNK0 (0x0)

/** \brief PWM_CTRL_BNK1 Register initalization value.
*/
#define TLE9563_PWM_CTRL_BNK1 (0x1)

/** \brief PWM_CTRL_BNK2 Register initalization value.
*/
#define TLE9563_PWM_CTRL_BNK2 (0x2)

/** \brief PWM_CTRL_BNK3 Register initalization value.
*/
#define TLE9563_PWM_CTRL_BNK3 (0x3)

/** \brief ST_ICHG Register initalization value.
*/
#define TLE9563_ST_ICHG (0x444)

/** \brief SWK_BTL1_CTRL Register initalization value.
*/
#define TLE9563_SWK_BTL1_CTRL (0xCC60)

/** \brief SKW_CAN_FD_CTRL Register initalization value.
*/
#define TLE9563_SWK_CAN_FD_CTRL (0x0)

/** \brief SWK_CDR_CTRL Register initalization value.
*/
#define TLE9563_SWK_CDR_CTRL (0x4)

/** \brief SWK_CDR_LIMIT Register initalization value.
*/
#define TLE9563_SWK_CDR_LIMIT (0x9D8F)

/** \brief SWK_CTRL Register initalization value.
*/
#define TLE9563_SWK_CTRL (0x0)

/** \brief SWK_DATA0_CTRL Register initalization value.
*/
#define TLE9563_SWK_DATA0_CTRL (0x0)

/** \brief SWK_DATA1_CTRL Register initalization value.
*/
#define TLE9563_SWK_DATA1_CTRL (0x0)

/** \brief SWK_DATA2_CTRL Register initalization value.
*/
#define TLE9563_SWK_DATA2_CTRL (0x0)

/** \brief SWK_DATA3_CTRL Register initalization value.
*/
#define TLE9563_SWK_DATA3_CTRL (0x0)

/** \brief SWK_DLC_CTRL Register initalization value.
*/
#define TLE9563_SWK_DLC_CTRL (0x0)

/** \brief SWK_ID0_CTRL Register initalization value.
*/
#define TLE9563_SWK_ID0_CTRL (0x0)

/** \brief SWK_ID1_CTRL Register initalization value.
*/
#define TLE9563_SWK_ID1_CTRL (0x0)

/** \brief SWK_MASK_ID0_CTRL Register initalization value.
*/
#define TLE9563_SWK_MASK_ID0_CTRL (0x0)

/** \brief SWK_MASK_ID1_CTRL Register initalization value.
*/
#define TLE9563_SWK_MASK_ID1_CTRL (0x0)

/** \brief SWK_OSC_CAL_STAT Register initalization value.
*/
#define TLE9563_SWK_OSC_CAL_STAT (0x0)

/** \brief SWK_OSC_TRIM_CTRL Register initalization value.
*/
#define TLE9563_SWK_OSC_TRIM_CTRL (0x0)

/** \brief SWK_SD_CTRL Register initalization value.
*/
#define TLE9563_SW_SD_CTRL (0x0)

/** \brief SYS_STAT_CTRL Register initalization value.
*/
#define TLE9563_SYS_STAT_CTRL (0x0)

/** \brief TDOFF_HB_CTRL_BNK0 Register initalization value.
*/
#define TLE9563_TDOFF_HB_CTRL_BNK0 (0xC00)

/** \brief TDOFF_HB_CTRL_BNK1 Register initalization value.
*/
#define TLE9563_TDOFF_HB_CTRL_BNK1 (0xC01)

/** \brief TDOFF_HB_CTRL_BNK2 Register initalization value.
*/
#define TLE9563_TDOFF_HB_CTRL_BNK2 (0xC02)

/** \brief TDON_HB_CTRL_BNK0 Register initalization value.
*/
#define TLE9563_TDON_HB_CTRL_BNK0 (0xC00)

/** \brief TDON_HB_CTRL_BNK1 Register initalization value.
*/
#define TLE9563_TDON_HB_CTRL_BNK1 (0xC01)

/** \brief TDON_HB_CTRL_BNK2 Register initalization value.
*/
#define TLE9563_TDON_HB_CTRL_BNK2 (0xC02)

/** \brief TIMER_CTRL Register initalization value.
*/
#define TLE9563_TIMER_CTRL (0x46)

/** \brief TPRECHG_BNK0 Register initalization value.
*/
#define TLE9563_TPRECHG_BNK0 (0x0)

/** \brief TPRECHG_BNK1 Register initalization value.
*/
#define TLE9563_TPRECHG_BNK1 (0x1)

/** \brief WD_CTRL Register initialization value (even parity: bit 15 CHECKSUM=1,
 *         Time-Out Watchdog, 500 ms period -> 0x8015 has 4 set bits = even parity).
 */
#define TLE9563_WD_CTRL (0x8015)

/** \brief WK_CTRL_BNK3 Register initalization value.
*/
#define TLE9563_WK_CTRL_BNK3 (0x23)

/** \brief WK_CTRL_BNK4 Register initalization value.
*/
#define TLE9563_WK_CTRL_BNK4 (0x24)

#endif /* TLE9563_DEFINES_H */

/**@}*/