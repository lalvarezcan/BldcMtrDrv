/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Regs.h
 * @brief   Clean-room register map, bitfield masks, and enumerations for the
 *          Infineon TLE956x BLDC Motor System IC family:
 *            - TLE9563-3QX (CAN / CAN-FD + Selective Wake + WK4/WK5)
 *            - TLE9564-QX  (LIN 2.2 / SAE J2602 + WK4)
 *
 * Derived directly from the TLE9563-3QX and TLE9564-QX datasheets.
 */

#ifndef TLE956X_REGS_H
#define TLE956X_REGS_H

#include <stdint.h>

/* --------------------------------------------------------------------------
 * Compile-time configuration knobs
 * -------------------------------------------------------------------------- */

/* Honor legacy TLE9563_CRC_EN build macro if provided by CMakeLists.txt */
#ifndef TLE956X_CRC_EN
#ifdef TLE9563_CRC_EN
#define TLE956X_CRC_EN              (TLE9563_CRC_EN)
#else
#define TLE956X_CRC_EN              (1U)
#endif
#endif

#ifndef TLE956X_CRC_REC_ON_INIT
#define TLE956X_CRC_REC_ON_INIT     (1U)
#endif

#ifndef TLE956X_CMD_QUEUE_SIZE
#define TLE956X_CMD_QUEUE_SIZE      (16U)
#endif

/* --------------------------------------------------------------------------
 * SPI 32-bit LSB-first frame constants
 *
 * Wire byte order (4 bytes, LSB-first per byte, SPI Mode 1: CPOL=0, CPHA=1):
 *   MOSI: [0] = (RW << 7) | addr[6:0], [1] = data[7:0], [2] = data[15:8], [3] = CRC8 (or 0xA5)
 *   MISO: [0] = SIF[7:0],              [1] = data[7:0], [2] = data[15:8], [3] = CRC8 (or 0x5A)
 * -------------------------------------------------------------------------- */
#define TLE956X_SPI_OP_READ         (0x00U)
#define TLE956X_SPI_OP_WRITE        (0x80U)
#define TLE956X_SPI_ADDR_MASK       (0x7FU)

/* Static byte-3 sentinel values used when SPI CRC checking is disabled */
#define TLE956X_CRC_STATIC_MOSI     (0xA5U)
#define TLE956X_CRC_STATIC_MISO     (0x5AU)

/* Static CRC enable/disable recovery frames (LSB-first wire bytes):
 *   Enable  CRC: {0xE6, 0x55, 0x55, 0x70}
 *   Disable CRC: {0xE7, 0x55, 0x55, 0xC3}
 * Accepted by the TLE956x regardless of its current CRC mode to resynchronize. */
#define TLE956X_CRC_REC_EN_B0       (0xE6U)
#define TLE956X_CRC_REC_EN_B3       (0x70U)
#define TLE956X_CRC_REC_DIS_B0      (0xE7U)
#define TLE956X_CRC_REC_DIS_B3      (0xC3U)
#define TLE956X_CRC_REC_PAYLOAD     (0x5555U)

/* --------------------------------------------------------------------------
 * Register Addresses (7-bit)
 * -------------------------------------------------------------------------- */

/* Device Control Registers (0x01 - 0x0B) - shared by TLE9563 & TLE9564 */
#define TLE956X_REG_M_S_CTRL        (0x01U)
#define TLE956X_REG_HW_CTRL         (0x02U)
#define TLE956X_REG_WD_CTRL         (0x03U)
#define TLE956X_REG_BUS_CTRL        (0x04U)
#define TLE956X_REG_WK_CTRL         (0x05U) /* Banked: BNK 3=WK4, BNK 4=WK5 (TLE9563 only) */
#define TLE956X_REG_TIMER_CTRL      (0x06U)
#define TLE956X_REG_SW_SD_CTRL      (0x07U)
#define TLE956X_REG_HS_CTRL         (0x08U)
#define TLE956X_REG_INT_MASK        (0x09U)
#define TLE956X_REG_PWM_CTRL        (0x0AU) /* Banked: BNK 0..3 = PWM1..4 */
#define TLE956X_REG_SYS_STAT_CTRL   (0x0BU)

/* Bridge Driver Control Registers (0x10 - 0x1D) - identical on TLE9563 & TLE9564 */
#define TLE956X_REG_GENCTRL         (0x10U)
#define TLE956X_REG_CSA             (0x11U)
#define TLE956X_REG_LS_VDS          (0x12U)
#define TLE956X_REG_HS_VDS          (0x13U)
#define TLE956X_REG_CCP_BLK         (0x14U) /* Banked: 0..2=HB1..3 act, 4..6=HB1..3 fw */
#define TLE956X_REG_HBMODE          (0x15U)
#define TLE956X_REG_TPRECHG         (0x16U) /* Banked: 0=precharge, 1=predischarge */
#define TLE956X_REG_ST_ICHG         (0x17U)
#define TLE956X_REG_HB_ICHG         (0x18U) /* Banked: 0..2=HB1..3 act, 4..6=HB1..3 fw */
#define TLE956X_REG_HB_ICHG_MAX     (0x19U)
#define TLE956X_REG_HB_PCHG_INIT    (0x1AU) /* Banked: 0..2=HB1..3 */
#define TLE956X_REG_TDON_HB_CTRL    (0x1BU) /* Banked: 0..2=HB1..3 */
#define TLE956X_REG_TDOFF_HB_CTRL   (0x1CU) /* Banked: 0..2=HB1..3 */
#define TLE956X_REG_BRAKE           (0x1DU)

/* CAN Selective Wake Control Registers (0x30 - 0x3F) - TLE9563-3QX ONLY */
#define TLE956X_REG_SWK_CTRL        (0x30U)
#define TLE956X_REG_SWK_BTL1_CTRL   (0x31U)
#define TLE956X_REG_SWK_ID1_CTRL    (0x32U)
#define TLE956X_REG_SWK_ID0_CTRL    (0x33U)
#define TLE956X_REG_SWK_MASK_ID1    (0x34U)
#define TLE956X_REG_SWK_MASK_ID0    (0x35U)
#define TLE956X_REG_SWK_DLC_CTRL    (0x36U)
#define TLE956X_REG_SWK_DATA3_CTRL  (0x37U)
#define TLE956X_REG_SWK_DATA2_CTRL  (0x38U)
#define TLE956X_REG_SWK_DATA1_CTRL  (0x39U)
#define TLE956X_REG_SWK_DATA0_CTRL  (0x3AU)
#define TLE956X_REG_SWK_CAN_FD_CTRL (0x3BU)
#define TLE956X_REG_SWK_OSC_TRIM    (0x3CU)
#define TLE956X_REG_SWK_OSC_CAL     (0x3DU)
#define TLE956X_REG_SWK_CDR_CTRL    (0x3EU)
#define TLE956X_REG_SWK_CDR_LIMIT   (0x3FU)

/* Device Status Registers (0x40 - 0x46) */
#define TLE956X_REG_SUP_STAT        (0x40U)
#define TLE956X_REG_THERM_STAT      (0x41U)
#define TLE956X_REG_DEV_STAT        (0x42U)
#define TLE956X_REG_BUS_STAT        (0x43U)
#define TLE956X_REG_WK_STAT         (0x44U)
#define TLE956X_REG_WK_LVL_STAT     (0x45U)
#define TLE956X_REG_HS_OL_OC_OT     (0x46U)

/* Bridge Driver Status Registers (0x50 - 0x59) */
#define TLE956X_REG_GEN_STAT        (0x50U)
#define TLE956X_REG_TDREG           (0x51U)
#define TLE956X_REG_DSOV            (0x52U)
#define TLE956X_REG_EFF_TDON_OFF1   (0x53U)
#define TLE956X_REG_EFF_TDON_OFF2   (0x54U)
#define TLE956X_REG_EFF_TDON_OFF3   (0x55U)
#define TLE956X_REG_TRISE_FALL1     (0x57U)
#define TLE956X_REG_TRISE_FALL2     (0x58U)
#define TLE956X_REG_TRISE_FALL3     (0x59U)

/* Selective Wake Status Registers (0x60 - 0x63) - TLE9563-3QX ONLY */
#define TLE956X_REG_SWK_STAT        (0x60U)
#define TLE956X_REG_SWK_ECNT_STAT   (0x61U)
#define TLE956X_REG_SWK_CDR_STAT    (0x63U)

/* Family & Product Identification Register (0x70) */
#define TLE956X_REG_FAM_PROD_STAT   (0x70U)

/* --------------------------------------------------------------------------
 * Status Information Field (SIF - MISO byte 0 in every SPI frame)
 * -------------------------------------------------------------------------- */
#define TLE956X_SIF_SUPPLY_STAT     (1U << 0U)
#define TLE956X_SIF_TEMP_STAT       (1U << 1U)
#define TLE956X_SIF_BUS_STAT        (1U << 2U)
#define TLE956X_SIF_WAKE_UP         (1U << 3U)
#define TLE956X_SIF_HS_STAT         (1U << 4U)
#define TLE956X_SIF_DEV_STAT        (1U << 5U)
#define TLE956X_SIF_BD_STAT         (1U << 6U)
#define TLE956X_SIF_SPI_CRC_FAIL    (1U << 7U)

/* --------------------------------------------------------------------------
 * FAM_PROD_STAT (0x70)
 * Bits [10:7] encode the SBC family (0x08 = BLDC Motor System IC), and
 * bits [6:0] distinguish TLE9563 (CAN/SWK) vs TLE9564 (LIN) and 5V vs 3.3V.
 * -------------------------------------------------------------------------- */
#define TLE956X_FAM_SHIFT           (7U)
#define TLE956X_FAM_MASK            (0x0780U)
#define TLE956X_PROD_MASK           (0x007FU)

#define TLE956X_FAM_BLDC_SBC        (0x08U)
#define TLE956X_PROD_TLE9563_5V     (0x02U)
#define TLE956X_PROD_TLE9563_3V3    (0x12U)
#define TLE956X_PROD_TLE9564_5V     (0x03U)
#define TLE956X_PROD_TLE9564_3V3    (0x13U)

/* --------------------------------------------------------------------------
 * M_S_CTRL (0x01)
 * -------------------------------------------------------------------------- */
#define TLE956X_MSCTRL_MODE_POS         (14U)
#define TLE956X_MSCTRL_MODE_MSK         (0xC000U)
#define TLE956X_MSCTRL_VCC1_OV_MOD_POS  (9U)
#define TLE956X_MSCTRL_VCC1_OV_MOD_MSK  (0x0600U)
#define TLE956X_MSCTRL_VCC1_RT_HYS_POS  (7U)
#define TLE956X_MSCTRL_VCC1_RT_HYS_MSK  (0x0080U)
#define TLE956X_MSCTRL_VCC1_I_PEAK_POS  (5U)
#define TLE956X_MSCTRL_VCC1_I_PEAK_MSK  (0x0020U)
#define TLE956X_MSCTRL_VCC1_RT_POS      (0U)
#define TLE956X_MSCTRL_VCC1_RT_MSK      (0x0003U)

/* --------------------------------------------------------------------------
 * HW_CTRL (0x02)
 * -------------------------------------------------------------------------- */
#define TLE956X_HWCTRL_TSD2_WAIT_MSK    (1U << 12U)
#define TLE956X_HWCTRL_VS_OV_TH_MSK     (1U << 11U)
#define TLE956X_HWCTRL_SH_EN_MSK        (1U << 10U)
#define TLE956X_HWCTRL_RSTN_DEL_MSK     (1U << 9U)
#define TLE956X_HWCTRL_SOFT_RST_RO_MSK  (1U << 6U)
#define TLE956X_HWCTRL_WD_STM_EN_1_MSK  (1U << 2U)

/* --------------------------------------------------------------------------
 * WD_CTRL (0x03)
 * Bit 15 (CHECKSUM) must be set so the total number of '1' bits across
 * bits [15:0] is even; otherwise the TLE956x rejects the watchdog trigger.
 * -------------------------------------------------------------------------- */
#define TLE956X_WDCTRL_CHECKSUM_MSK     (1U << 15U)
#define TLE956X_WDCTRL_WD_STM_EN_0_MSK  (1U << 6U)
#define TLE956X_WDCTRL_WD_CFG_MSK       (1U << 5U)
#define TLE956X_WDCTRL_WD_EN_WK_BUS_MSK (1U << 4U)
#define TLE956X_WDCTRL_WD_TIMER_POS     (0U)
#define TLE956X_WDCTRL_WD_TIMER_MSK     (0x0007U)

/* --------------------------------------------------------------------------
 * BUS_CTRL (0x04) - Variant specific: CAN (TLE9563) vs LIN (TLE9564)
 * -------------------------------------------------------------------------- */
/* TLE9563-3QX CAN fields */
#define TLE956X_BUSCTRL_CAN_POS         (0U)
#define TLE956X_BUSCTRL_CAN_MSK         (0x0007U)
/* TLE9564-QX LIN fields */
#define TLE956X_BUSCTRL_LIN_POS         (3U)
#define TLE956X_BUSCTRL_LIN_MSK         (0x0018U)
#define TLE956X_BUSCTRL_LIN_TXD_TO_MSK  (1U << 5U)
#define TLE956X_BUSCTRL_LIN_LSM_MSK     (1U << 6U)
#define TLE956X_BUSCTRL_LIN_FLASH_MSK   (1U << 7U)

/* --------------------------------------------------------------------------
 * WK_CTRL (0x05) - Bank 3 = WK4, Bank 4 = WK5 (TLE9563 only)
 * -------------------------------------------------------------------------- */
#define TLE956X_WKCTRL_BNK_WK4          (3U)
#define TLE956X_WKCTRL_BNK_WK5          (4U)
#define TLE956X_WKCTRL_FILT_POS         (11U)
#define TLE956X_WKCTRL_FILT_MSK         (0x3800U)
#define TLE956X_WKCTRL_PUPD_POS         (9U)
#define TLE956X_WKCTRL_PUPD_MSK         (0x0600U)
#define TLE956X_WKCTRL_EN_POS           (5U)
#define TLE956X_WKCTRL_EN_MSK           (0x0060U)
#define TLE956X_WKCTRL_BNK_MSK          (0x0007U)

/* --------------------------------------------------------------------------
 * TIMER_CTRL (0x06)
 * -------------------------------------------------------------------------- */
#define TLE956X_TIMER_T2_ON_POS         (11U)
#define TLE956X_TIMER_T2_ON_MSK         (0x3800U)
#define TLE956X_TIMER_T2_PER_POS        (8U)
#define TLE956X_TIMER_T2_PER_MSK        (0x0700U)
#define TLE956X_TIMER_CYC_WK_POS        (6U)
#define TLE956X_TIMER_CYC_WK_MSK        (0x00C0U)
#define TLE956X_TIMER_T1_ON_POS         (3U)
#define TLE956X_TIMER_T1_ON_MSK         (0x0038U)
#define TLE956X_TIMER_T1_PER_POS        (0U)
#define TLE956X_TIMER_T1_PER_MSK        (0x0007U)

/* --------------------------------------------------------------------------
 * INT_MASK (0x09)
 * -------------------------------------------------------------------------- */
#define TLE956X_INTMASK_SUPPLY_STAT     (1U << 0U)
#define TLE956X_INTMASK_TEMP_STAT       (1U << 1U)
#define TLE956X_INTMASK_BUS_STAT        (1U << 2U)
#define TLE956X_INTMASK_HS_STAT         (1U << 3U)
#define TLE956X_INTMASK_BD_STAT         (1U << 4U)
#define TLE956X_INTMASK_SPI_CRC_FAIL    (1U << 5U)
#define TLE956X_INTMASK_WD_SDM          (1U << 6U)
#define TLE956X_INTMASK_WD_SDM_DISABLE  (1U << 7U)
#define TLE956X_INTMASK_INTN_CYC_EN     (1U << 8U)

/* --------------------------------------------------------------------------
 * PWM_CTRL (0x0A) - Bank 0..3 = PWM1..4
 * -------------------------------------------------------------------------- */
#define TLE956X_PWMCTRL_FREQ_MSK        (1U << 15U)
#define TLE956X_PWMCTRL_DC_POS          (4U)
#define TLE956X_PWMCTRL_DC_MSK          (0x3FF0U)
#define TLE956X_PWMCTRL_BNK_MSK         (0x0007U)

/* --------------------------------------------------------------------------
 * GENCTRL (0x10)
 * -------------------------------------------------------------------------- */
#define TLE956X_GENCTRL_FMODE_MSK       (1U << 15U) /* BDFREQ: 0=18.75MHz, 1=37.5MHz */
#define TLE956X_GENCTRL_CPUVTH_MSK      (1U << 12U)
#define TLE956X_GENCTRL_FET_LVL_MSK     (1U << 11U)
#define TLE956X_GENCTRL_CPSTGA_MSK      (1U << 10U)
#define TLE956X_GENCTRL_BDOV_REC_MSK    (1U << 9U)
#define TLE956X_GENCTRL_IPCHGADT_MSK    (1U << 8U)
#define TLE956X_GENCTRL_AGC_POS         (6U)
#define TLE956X_GENCTRL_AGC_MSK         (0x00C0U)
#define TLE956X_GENCTRL_CPEN_MSK        (1U << 5U)
#define TLE956X_GENCTRL_POCHGDIS_MSK    (1U << 4U)
#define TLE956X_GENCTRL_AGCFILT_MSK     (1U << 3U)
#define TLE956X_GENCTRL_EN_GEN_CHECK    (1U << 2U)
#define TLE956X_GENCTRL_IHOLD_MSK       (1U << 1U)
#define TLE956X_GENCTRL_REG_CPFM_MSK    (1U << 0U)

/* --------------------------------------------------------------------------
 * CSA (0x11)
 * -------------------------------------------------------------------------- */
#define TLE956X_CSA_PWM_NB_MSK          (1U << 10U) /* 0=3-PWM, 1=6-PWM */
#define TLE956X_CSA_CSO_CAP_MSK         (1U << 9U)  /* 0=<400pF, 1=<2.2nF */
#define TLE956X_CSA_CSD_MSK             (1U << 8U)  /* 0=uni, 1=bi */
#define TLE956X_CSA_OCFILT_POS          (6U)
#define TLE956X_CSA_OCFILT_MSK          (0x00C0U)
#define TLE956X_CSA_CSA_OFF_MSK         (1U << 5U)  /* 0=enabled, 1=disabled */
#define TLE956X_CSA_OCTH_POS            (3U)
#define TLE956X_CSA_OCTH_MSK            (0x0018U)
#define TLE956X_CSA_CSAG_POS            (1U)
#define TLE956X_CSA_CSAG_MSK            (0x0006U)
#define TLE956X_CSA_OCEN_MSK            (1U << 0U)

/* --------------------------------------------------------------------------
 * LS_VDS (0x12) & HS_VDS (0x13)
 * -------------------------------------------------------------------------- */
#define TLE956X_LSVDS_TFVDS_POS         (12U)
#define TLE956X_LSVDS_TFVDS_MSK         (0x3000U)
#define TLE956X_VDS_CH3_POS             (6U)
#define TLE956X_VDS_CH2_POS             (3U)
#define TLE956X_VDS_CH1_POS             (0U)
#define TLE956X_VDS_CH_MSK              (0x0007U)
#define TLE956X_HSVDS_DEEP_ADAP_MSK     (1U << 12U)

/* --------------------------------------------------------------------------
 * HBMODE (0x15)
 * Each half-bridge uses 4 bits: [3:2]=HBx_MODE, [1]=HBx_AFW, [0]=HBx_PWM_EN
 * -------------------------------------------------------------------------- */
#define TLE956X_HBMODE_HB1_SHIFT        (0U)
#define TLE956X_HBMODE_HB2_SHIFT        (4U)
#define TLE956X_HBMODE_HB3_SHIFT        (8U)
#define TLE956X_HBMODE_NIBBLE_MSK       (0x000FU)
#define TLE956X_HBMODE_PWM_EN_BIT       (1U << 0U)
#define TLE956X_HBMODE_AFW_EN_BIT       (1U << 1U)
#define TLE956X_HBMODE_MODE_POS         (2U)

/* Atomic 3-phase HBMODE presets (identical 4-bit nibble replicated across HB1..HB3):
 *   0x2 = PASSIVE_OFF + AFW,             0x3 = PASSIVE_OFF + AFW + PWM_EN
 *   0xE = ACTIVE_OFF  + AFW,             0xB = HS_ON       + AFW + PWM_EN
 *   0x7 = LS_ON       + AFW + PWM_EN */
#define TLE956X_HBMODE_ALL_PASSIVE_OFF_AFW        (0x0222U)
#define TLE956X_HBMODE_ALL_PASSIVE_OFF_AFW_PWM    (0x0333U)
#define TLE956X_HBMODE_ALL_ACTIVE_OFF_AFW         (0x0EEEU)
#define TLE956X_HBMODE_ALL_HS_ON_AFW_PWM          (0x0BBBU)
#define TLE956X_HBMODE_ALL_LS_ON_AFW_PWM          (0x0777U)

/* --------------------------------------------------------------------------
 * CCP_BLK (0x14), HB_ICHG (0x18), HB_PCHG_INIT (0x1A), TDON/TDOFF (0x1B/0x1C)
 * -------------------------------------------------------------------------- */
#define TLE956X_CCPBLK_TBLANK_POS       (12U)
#define TLE956X_CCPBLK_TCCP_POS         (8U)
#define TLE956X_HBICHG_IDCHG_POS        (10U)
#define TLE956X_HBICHG_ICHG_POS         (4U)
#define TLE956X_TDON_OFF_VAL_POS        (8U)

/* --------------------------------------------------------------------------
 * BRAKE (0x1D)
 * -------------------------------------------------------------------------- */
#define TLE956X_BRAKE_SLAM_LS3_DIS      (1U << 12U)
#define TLE956X_BRAKE_SLAM_LS2_DIS      (1U << 11U)
#define TLE956X_BRAKE_SLAM_LS1_DIS      (1U << 10U)
#define TLE956X_BRAKE_SLAM_EN           (1U << 9U)
#define TLE956X_BRAKE_VDSTH_BRK         (1U << 8U)
#define TLE956X_BRAKE_TBLK_BRK          (1U << 7U)
#define TLE956X_BRAKE_PARK_BRK_EN       (1U << 6U)
#define TLE956X_BRAKE_OV_BRK_EN         (1U << 5U)
#define TLE956X_BRAKE_OV_BRK_TH_POS     (0U)
#define TLE956X_BRAKE_OV_BRK_TH_MSK     (0x0007U)

/* --------------------------------------------------------------------------
 * Status Register Bitmasks
 * -------------------------------------------------------------------------- */
/* SUP_STAT (0x40) */
#define TLE956X_SUPSTAT_POR             (1U << 14U)
#define TLE956X_SUPSTAT_CP_OT           (1U << 12U)
#define TLE956X_SUPSTAT_VCC1_UV_FS      (1U << 11U)
#define TLE956X_SUPSTAT_HS_UV           (1U << 10U)
#define TLE956X_SUPSTAT_HS_OV           (1U << 9U)
#define TLE956X_SUPSTAT_VSINT_UV        (1U << 8U)
#define TLE956X_SUPSTAT_VSINT_OV        (1U << 7U)
#define TLE956X_SUPSTAT_VS_UV           (1U << 6U)
#define TLE956X_SUPSTAT_VS_OV           (1U << 5U)
#define TLE956X_SUPSTAT_CP_UV           (1U << 4U)
#define TLE956X_SUPSTAT_VCC1_SC         (1U << 3U)
#define TLE956X_SUPSTAT_VCC1_UV         (1U << 2U)
#define TLE956X_SUPSTAT_VCC1_OV         (1U << 1U)
#define TLE956X_SUPSTAT_VCC1_WARN       (1U << 0U)

/* THERM_STAT (0x41) */
#define TLE956X_THERM_TSD2_SAFE         (1U << 3U)
#define TLE956X_THERM_TSD2              (1U << 2U)
#define TLE956X_THERM_TSD1              (1U << 1U)
#define TLE956X_THERM_TPW               (1U << 0U)

/* DEV_STAT (0x42) */
#define TLE956X_DEVSTAT_CRC_STAT        (1U << 7U)
#define TLE956X_DEVSTAT_CRC_FAIL        (1U << 6U)
#define TLE956X_DEVSTAT_DEV_STAT_POS    (4U)
#define TLE956X_DEVSTAT_DEV_STAT_MSK    (0x0030U)
#define TLE956X_DEVSTAT_SW_DEV          (1U << 3U)
#define TLE956X_DEVSTAT_WD_FAIL         (1U << 2U)
#define TLE956X_DEVSTAT_SPI_FAIL        (1U << 1U)
#define TLE956X_DEVSTAT_FAILURE         (1U << 0U)

/* BUS_STAT (0x43) - TLE9563 CAN vs TLE9564 LIN */
#define TLE956X_BUSSTAT_LIN_FAIL_POS    (5U)
#define TLE956X_BUSSTAT_LIN_FAIL_MSK    (0x0060U) /* TLE9564 */
#define TLE956X_BUSSTAT_CANTO           (1U << 4U) /* TLE9563 */
#define TLE956X_BUSSTAT_SYSERR          (1U << 3U) /* TLE9563 */
#define TLE956X_BUSSTAT_CAN_FAIL_POS    (1U)
#define TLE956X_BUSSTAT_CAN_FAIL_MSK    (0x0006U) /* TLE9563 */
#define TLE956X_BUSSTAT_VCAN_UV         (1U << 0U) /* TLE9563 */

/* WK_STAT (0x44) */
#define TLE956X_WKSTAT_LIN_WU           (1U << 10U) /* TLE9564 */
#define TLE956X_WKSTAT_CAN_WU           (1U << 9U)  /* TLE9563 */
#define TLE956X_WKSTAT_TIMER2_WU        (1U << 8U)
#define TLE956X_WKSTAT_TIMER1_WU        (1U << 7U)
#define TLE956X_WKSTAT_WK5_WU           (1U << 4U)  /* TLE9563 */
#define TLE956X_WKSTAT_WK4_WU           (1U << 3U)

/* DSOV (0x52) */
#define TLE956X_DSOV_OC_CSA             (1U << 14U)
#define TLE956X_DSOV_VSINT_OV_BRK       (1U << 13U)
#define TLE956X_DSOV_VS_OV_BRK          (1U << 12U)
#define TLE956X_DSOV_LS3_BRK            (1U << 10U)
#define TLE956X_DSOV_LS2_BRK            (1U << 9U)
#define TLE956X_DSOV_LS1_BRK            (1U << 8U)
#define TLE956X_DSOV_LS3                (1U << 5U)
#define TLE956X_DSOV_HS3                (1U << 4U)
#define TLE956X_DSOV_LS2                (1U << 3U)
#define TLE956X_DSOV_HS2                (1U << 2U)
#define TLE956X_DSOV_LS1                (1U << 1U)
#define TLE956X_DSOV_HS1                (1U << 0U)
#define TLE956X_DSOV_VDS_ANY_MASK       (0x073FU)

/* --------------------------------------------------------------------------
 * Typed Enumerations
 * -------------------------------------------------------------------------- */

typedef enum
{
    TLE956X_VARIANT_AUTO       = 0, /**< Auto-detect via FAM_PROD_STAT (0x70) */
    TLE956X_VARIANT_TLE9563_5V = 1, /**< TLE9563-3QX 5V (CAN + SWK + WK4/5)   */
    TLE956X_VARIANT_TLE9563_3V = 2, /**< TLE9563-3QX 3.3V                     */
    TLE956X_VARIANT_TLE9564_5V = 3, /**< TLE9564-QX 5V (LIN 2.2 + WK4)        */
    TLE956X_VARIANT_TLE9564_3V = 4  /**< TLE9564-QX 3.3V                      */
} TLE956x_Variant_t;

typedef enum
{
    TLE956X_MODE_NORMAL     = 0,
    TLE956X_MODE_SLEEP      = 1,
    TLE956X_MODE_STOP       = 2,
    TLE956X_MODE_SOFT_RESET = 3
} TLE956x_DevMode_t;

typedef enum
{
    TLE956X_WD_TIMEOUT = 0,
    TLE956X_WD_WINDOW  = 1
} TLE956x_WdMode_t;

typedef enum
{
    TLE956X_WD_10MS  = 0,
    TLE956X_WD_20MS  = 1,
    TLE956X_WD_50MS  = 2,
    TLE956X_WD_100MS = 3,
    TLE956X_WD_200MS = 4,
    TLE956X_WD_500MS = 5,
    TLE956X_WD_1S    = 6,
    TLE956X_WD_10S   = 7
} TLE956x_WdPeriod_t;

/* TLE9563-3QX CAN Transceiver Modes */
typedef enum
{
    TLE956X_CAN_OFF         = 0,
    TLE956X_CAN_WAKE        = 1,
    TLE956X_CAN_RECEIVE     = 2,
    TLE956X_CAN_NORMAL      = 3,
    TLE956X_CAN_WAKE_SWK    = 5,
    TLE956X_CAN_RECEIVE_SWK = 6,
    TLE956X_CAN_NORMAL_SWK  = 7
} TLE956x_CanMode_t;

/* TLE9564-QX LIN Transceiver Modes */
typedef enum
{
    TLE956X_LIN_OFF     = 0,
    TLE956X_LIN_WAKE    = 1,
    TLE956X_LIN_RECEIVE = 2,
    TLE956X_LIN_NORMAL  = 3
} TLE956x_LinMode_t;

typedef enum
{
    TLE956X_LIN_SLOPE_NORMAL_20K = 0, /**< 20 kBaud normal slope */
    TLE956X_LIN_SLOPE_LOW_10K4   = 1  /**< 10.4 kBaud SAE J2602 low slope */
} TLE956x_LinSlope_t;

typedef enum
{
    TLE956X_LIN_FAIL_NONE       = 0,
    TLE956X_LIN_FAIL_TSD        = 1, /**< LIN thermal shutdown */
    TLE956X_LIN_FAIL_TXD_DOM_TO = 2, /**< TXDLIN dominant timeout */
    TLE956X_LIN_FAIL_BUS_DOM_TO = 3  /**< LIN bus dominant timeout */
} TLE956x_LinFail_t;

typedef enum
{
    TLE956X_HB_PASSIVE_OFF = 0,
    TLE956X_HB_LS_ON       = 1,
    TLE956X_HB_HS_ON       = 2,
    TLE956X_HB_ACTIVE_OFF  = 3
} TLE956x_HbMode_t;

typedef enum
{
    TLE956X_CSA_GAIN_10VV = 0,
    TLE956X_CSA_GAIN_20VV = 1,
    TLE956X_CSA_GAIN_40VV = 2,
    TLE956X_CSA_GAIN_60VV = 3
} TLE956x_CsaGain_t;

typedef enum
{
    TLE956X_CSA_DIR_UNI = 0,
    TLE956X_CSA_DIR_BI  = 1
} TLE956x_CsaDir_t;

typedef enum
{
    TLE956X_CSA_CAP_400PF = 0,
    TLE956X_CSA_CAP_2NF   = 1
} TLE956x_CsaCap_t;

typedef enum
{
    TLE956X_CSA_OC_TH1 = 0,
    TLE956X_CSA_OC_TH2 = 1,
    TLE956X_CSA_OC_TH3 = 2,
    TLE956X_CSA_OC_TH4 = 3
} TLE956x_CsaOcTh_t;

typedef enum
{
    TLE956X_CSA_OC_FILT_6US   = 0,
    TLE956X_CSA_OC_FILT_10US  = 1,
    TLE956X_CSA_OC_FILT_50US  = 2,
    TLE956X_CSA_OC_FILT_100US = 3
} TLE956x_CsaOcFilt_t;

typedef enum
{
    TLE956X_VDS_TH_160MV = 0,
    TLE956X_VDS_TH_200MV = 1,
    TLE956X_VDS_TH_300MV = 2,
    TLE956X_VDS_TH_400MV = 3,
    TLE956X_VDS_TH_500MV = 4,
    TLE956X_VDS_TH_600MV = 5,
    TLE956X_VDS_TH_800MV = 6,
    TLE956X_VDS_TH_2000MV = 7
} TLE956x_VdsTh_t;

typedef enum
{
    TLE956X_VDS_FILT_500NS = 0,
    TLE956X_VDS_FILT_1US   = 1,
    TLE956X_VDS_FILT_2US   = 2,
    TLE956X_VDS_FILT_6US   = 3
} TLE956x_VdsFilt_t;

typedef enum
{
    TLE956X_HS_OFF      = 0,
    TLE956X_HS_ON       = 1,
    TLE956X_HS_TIMER1   = 2,
    TLE956X_HS_TIMER2   = 3,
    TLE956X_HS_PWM1     = 4,
    TLE956X_HS_PWM2     = 5,
    TLE956X_HS_PWM3     = 6,
    TLE956X_HS_PWM4     = 7,
    TLE956X_HS_WK4_SYNC = 8
} TLE956x_HsCfg_t;

typedef enum
{
    TLE956X_AGC_DISABLED       = 0,
    TLE956X_AGC_PRECHG_ONLY    = 1,
    TLE956X_AGC_ACTIVE         = 2
} TLE956x_AdaptGate_t;

typedef enum
{
    TLE956X_WK_FILT_16US   = 0,
    TLE956X_WK_FILT_64US   = 1,
    TLE956X_WK_FILT_TIMER1 = 2,
    TLE956X_WK_FILT_TIMER2 = 3,
    TLE956X_WK_FILT_SYNC   = 4
} TLE956x_WkFilt_t;

typedef enum
{
    TLE956X_WK_PUPD_NONE = 0,
    TLE956X_WK_PUPD_PD   = 1,
    TLE956X_WK_PUPD_PU   = 2,
    TLE956X_WK_PUPD_AUTO = 3
} TLE956x_WkPupd_t;

typedef enum
{
    TLE956X_WK_DIS  = 0,
    TLE956X_WK_EN   = 1,
    TLE956X_WK_SYNC = 2
} TLE956x_WkEn_t;

#endif /* TLE956X_REGS_H */
