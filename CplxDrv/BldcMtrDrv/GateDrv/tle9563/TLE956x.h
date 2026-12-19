/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x.h
 * @brief   Clean-room, non-blocking ISO C99 driver for Infineon TLE956x SBC
 *          family (TLE9563-3QX CAN/SWK and TLE9564-QX LIN 2.2).
 *
 * Key architectural properties:
 *  - Asynchronous SPI transport (DMA/IRQ via BldcMtrDrv_Hal_Spi_TransferAsync)
 *  - Static priority-capable command FIFO (zero runtime busy-wait)
 *  - Register-level write batching (1 SPI frame per multi-field register)
 *  - SIF-driven event-prioritized status polling (<= 2 cycles for critical faults)
 *  - Zero-bit-reverse reflected LUT AUTOSAR CRC8-H2F (poly 0x2F)
 *  - Unified TLE9563 (CAN + SWK + WK4/5) & TLE9564 (LIN 2.2 + WK4) support
 */

#ifndef TLE956X_H
#define TLE956X_H

#include "BldcMtrDrv_Hal_types.h"
#include "TLE956x_Regs.h"

/* --------------------------------------------------------------------------
 * Status polling mask bits (selects which status registers are polled
 * during background round-robin when SIF == 0)
 * -------------------------------------------------------------------------- */
#define TLE956X_POLL_SUP_STAT       (1UL << 0U)
#define TLE956X_POLL_THERM_STAT     (1UL << 1U)
#define TLE956X_POLL_DEV_STAT       (1UL << 2U)
#define TLE956X_POLL_BUS_STAT       (1UL << 3U)
#define TLE956X_POLL_WK_STAT        (1UL << 4U)
#define TLE956X_POLL_WK_LVL_STAT    (1UL << 5U)
#define TLE956X_POLL_HS_STAT        (1UL << 6U)
#define TLE956X_POLL_GEN_STAT       (1UL << 7U)
#define TLE956X_POLL_TDREG          (1UL << 8U)
#define TLE956X_POLL_DSOV           (1UL << 9U)
#define TLE956X_POLL_TIMINGS        (1UL << 10U) /* EFF_TDON_OFF1..3 + TRISE_FALL1..3 */
#define TLE956X_POLL_SWK            (1UL << 11U) /* SWK_STAT/ECNT/CDR/OSC (TLE9563) */

#define TLE956X_POLL_DEFAULT_BLDC   (TLE956X_POLL_SUP_STAT   | \
                                     TLE956X_POLL_THERM_STAT | \
                                     TLE956X_POLL_DEV_STAT   | \
                                     TLE956X_POLL_BUS_STAT   | \
                                     TLE956X_POLL_GEN_STAT   | \
                                     TLE956X_POLL_DSOV)

/* --------------------------------------------------------------------------
 * Command Queue & State Machine Types
 * -------------------------------------------------------------------------- */

typedef enum
{
    TLE956X_CMD_READ         = 0,
    TLE956X_CMD_WRITE        = 1,
    TLE956X_CMD_CLEAR        = 2,
    TLE956X_CMD_CRC_RECOVERY = 3
} TLE956x_CmdOp_t;

typedef struct
{
    uint8_t  addr;
    uint8_t  op;
    uint16_t data;
} TLE956x_Cmd_t;

typedef enum
{
    TLE956X_SPI_IDLE      = 0,
    TLE956X_SPI_IN_FLIGHT = 1,
    TLE956X_SPI_RX_READY  = 2,
    TLE956X_SPI_RX_ERROR  = 3
} TLE956x_SpiState_t;

/* --------------------------------------------------------------------------
 * Register Bitfield Unions for Live Debugger Inspection (ISO C99 portable)
 * -------------------------------------------------------------------------- */

typedef union
{
    uint8_t byte;
    struct
    {
        unsigned int supply_stat  : 1; /**< Bit 0: OR of SUP_STAT */
        unsigned int temp_stat    : 1; /**< Bit 1: OR of THERM_STAT */
        unsigned int bus_stat     : 1; /**< Bit 2: OR of BUS_STAT (CAN or LIN) */
        unsigned int wake_up      : 1; /**< Bit 3: OR of WK_STAT */
        unsigned int hs_stat      : 1; /**< Bit 4: OR of HS_OL_OC_OT_STAT */
        unsigned int dev_stat     : 1; /**< Bit 5: OR of DEV_STAT */
        unsigned int bd_stat      : 1; /**< Bit 6: OR of DSOV */
        unsigned int spi_crc_fail : 1; /**< Bit 7: SPI_FAIL OR CRC_FAIL */
    } bit;
} TLE956x_SifReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int vcc1_rt     : 2; /**< Bits 1:0: VCC1 reset threshold */
        unsigned int res0        : 3; /**< Bits 4:2 */
        unsigned int vcc1_i_peak : 1; /**< Bit 5: VCC1 active peak threshold */
        unsigned int res1        : 1; /**< Bit 6 */
        unsigned int vcc1_rt_hys : 1; /**< Bit 7: VCC1 UV reset hysteresis */
        unsigned int res2        : 1; /**< Bit 8 */
        unsigned int vcc1_ov_mod : 2; /**< Bits 10:9: VCC1 OV reaction */
        unsigned int res3        : 3; /**< Bits 13:11 */
        unsigned int mode        : 2; /**< Bits 15:14: Device mode (0=Norm,1=Sleep,2=Stop,3=Reset) */
    } bit;
} TLE956x_MsCtrlReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int res0        : 2; /**< Bits 1:0 */
        unsigned int wd_stm_en_1 : 1; /**< Bit 2: WD stop-mode disable bit 1 */
        unsigned int res1        : 3; /**< Bits 5:3 */
        unsigned int soft_rst_ro : 1; /**< Bit 6: Soft reset RSTN config */
        unsigned int res2        : 2; /**< Bits 8:7 */
        unsigned int rstn_del    : 1; /**< Bit 9: Reset delay time */
        unsigned int sh_disable  : 1; /**< Bit 10: BDRV sample & hold disable */
        unsigned int vs_ov_th    : 1; /**< Bit 11: VS OV threshold (20V/30V) */
        unsigned int tsd2_wait   : 1; /**< Bit 12: TSD2 min wait time (1s/64s) */
        unsigned int res3        : 3; /**< Bits 15:13 */
    } bit;
} TLE956x_HwCtrlReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int wd_timer      : 3; /**< Bits 2:0: Watchdog period */
        unsigned int res0          : 1; /**< Bit 3 */
        unsigned int wd_en_wk_bus  : 1; /**< Bit 4: Enable WD after CAN/LIN wake */
        unsigned int wd_cfg        : 1; /**< Bit 5: 0=Time-Out, 1=Window */
        unsigned int wd_stm_en_0   : 1; /**< Bit 6: WD stop-mode disable bit 0 */
        unsigned int res1          : 8; /**< Bits 14:7 */
        unsigned int checksum      : 1; /**< Bit 15: Even-parity checksum */
    } bit;
} TLE956x_WdCtrlReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int can_mode : 3; /**< Bits 2:0: TLE9563 CAN mode */
        unsigned int res      : 13;
    } can;
    struct
    {
        unsigned int res0       : 3; /**< Bits 2:0 */
        unsigned int lin_mode   : 2; /**< Bits 4:3: TLE9564 LIN mode (0=Off,1=Wake,2=Rx,3=Norm) */
        unsigned int lin_txd_to : 1; /**< Bit 5: TLE9564 LIN TXD timeout enable */
        unsigned int lin_lsm    : 1; /**< Bit 6: TLE9564 LIN low-slope (10.4k) */
        unsigned int lin_flash  : 1; /**< Bit 7: TLE9564 LIN flash mode (115k) */
        unsigned int res1       : 8; /**< Bits 15:8 */
    } lin;
} TLE956x_BusCtrlReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int supply_stat    : 1; /**< Bit 0 */
        unsigned int temp_stat      : 1; /**< Bit 1 */
        unsigned int bus_stat       : 1; /**< Bit 2 */
        unsigned int hs_stat        : 1; /**< Bit 3 */
        unsigned int bd_stat        : 1; /**< Bit 4 */
        unsigned int spi_crc_fail   : 1; /**< Bit 5 */
        unsigned int wd_sdm         : 1; /**< Bit 6 */
        unsigned int wd_sdm_disable : 1; /**< Bit 7 */
        unsigned int intn_cyc_en    : 1; /**< Bit 8 */
        unsigned int res            : 7; /**< Bits 15:9 */
    } bit;
} TLE956x_IntMaskReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int reg_cpfm     : 1; /**< Bit 0: Charge pump freq modulation (FMODE) */
        unsigned int ihold        : 1; /**< Bit 1: Gate hold current */
        unsigned int en_gen_check : 1; /**< Bit 2: Generator mode detect */
        unsigned int agcfilt      : 1; /**< Bit 3: AGC filter enable */
        unsigned int pochgdis     : 1; /**< Bit 4: Post-charge disable */
        unsigned int cpen         : 1; /**< Bit 5: Charge pump enable */
        unsigned int agc          : 2; /**< Bits 7:6: Adaptive gate control */
        unsigned int ipchgadt     : 1; /**< Bit 8: Pre-charge adaption step */
        unsigned int bdov_rec     : 1; /**< Bit 9: VS/VSINT OV recovery */
        unsigned int cpstga       : 1; /**< Bit 10: CP auto dual/single stage */
        unsigned int fet_lvl      : 1; /**< Bit 11: 0=Logic, 1=Normal FET */
        unsigned int cpuvth       : 1; /**< Bit 12: CP UV threshold */
        unsigned int res          : 2; /**< Bits 14:13 */
        unsigned int bdfreq       : 1; /**< Bit 15: 0=18.75MHz, 1=37.5MHz */
    } bit;
} TLE956x_GenCtrlReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int ocen    : 1; /**< Bit 0: CSA OC shutdown enable */
        unsigned int csag    : 2; /**< Bits 2:1: Gain (0=10,1=20,2=40,3=60 V/V) */
        unsigned int octh    : 2; /**< Bits 4:3: OC threshold */
        unsigned int csa_off : 1; /**< Bit 5: 0=CSA ON, 1=CSA OFF */
        unsigned int ocfilt  : 2; /**< Bits 7:6: OC filter time */
        unsigned int csd     : 1; /**< Bit 8: 0=Uni, 1=Bi */
        unsigned int cso_cap : 1; /**< Bit 9: 0=<400pF, 1=<2.2nF */
        unsigned int pwm_nb  : 1; /**< Bit 10: 0=3-PWM, 1=6-PWM */
        unsigned int res1    : 5; /**< Bits 15:11 */
    } bit;
} TLE956x_CsaReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int ls1_vdsth : 3; /**< Bits 2:0 */
        unsigned int ls2_vdsth : 3; /**< Bits 5:3 */
        unsigned int ls3_vdsth : 3; /**< Bits 8:6 */
        unsigned int res0      : 3; /**< Bits 11:9 */
        unsigned int tfvds     : 2; /**< Bits 13:12: VDS filter time */
        unsigned int res1      : 2; /**< Bits 15:14 */
    } bit;
} TLE956x_LsVdsReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int hs1_vdsth : 3; /**< Bits 2:0 */
        unsigned int hs2_vdsth : 3; /**< Bits 5:3 */
        unsigned int hs3_vdsth : 3; /**< Bits 8:6 */
        unsigned int res0      : 3; /**< Bits 11:9 */
        unsigned int deep_adap : 1; /**< Bit 12: Deep adaptive gate control */
        unsigned int res1      : 3; /**< Bits 15:13 */
    } bit;
} TLE956x_HsVdsReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int hb1_pwm_en : 1; /**< Bit 0 */
        unsigned int hb1_afw    : 1; /**< Bit 1 */
        unsigned int hb1_mode   : 2; /**< Bits 3:2 */
        unsigned int hb2_pwm_en : 1; /**< Bit 4 */
        unsigned int hb2_afw    : 1; /**< Bit 5 */
        unsigned int hb2_mode   : 2; /**< Bits 7:6 */
        unsigned int hb3_pwm_en : 1; /**< Bit 8 */
        unsigned int hb3_afw    : 1; /**< Bit 9 */
        unsigned int hb3_mode   : 2; /**< Bits 11:10 */
        unsigned int res        : 4; /**< Bits 15:12 */
    } bit;
} TLE956x_HbModeReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int ov_brk_th    : 3; /**< Bits 2:0 */
        unsigned int res0         : 2; /**< Bits 4:3 */
        unsigned int ov_brk_en    : 1; /**< Bit 5 */
        unsigned int park_brk_en  : 1; /**< Bit 6 */
        unsigned int tblk_brk     : 1; /**< Bit 7 */
        unsigned int vdsth_brk    : 1; /**< Bit 8 */
        unsigned int slam         : 1; /**< Bit 9 */
        unsigned int slam_ls1_dis : 1; /**< Bit 10 */
        unsigned int slam_ls2_dis : 1; /**< Bit 11 */
        unsigned int slam_ls3_dis : 1; /**< Bit 12 */
        unsigned int res1         : 3; /**< Bits 15:13 */
    } bit;
} TLE956x_BrakeReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int vcc1_warn  : 1; /**< Bit 0 */
        unsigned int vcc1_ov    : 1; /**< Bit 1 */
        unsigned int vcc1_uv    : 1; /**< Bit 2 */
        unsigned int vcc1_sc    : 1; /**< Bit 3 */
        unsigned int cp_uv      : 1; /**< Bit 4 */
        unsigned int vs_ov      : 1; /**< Bit 5 */
        unsigned int vs_uv      : 1; /**< Bit 6 */
        unsigned int vsint_ov   : 1; /**< Bit 7 */
        unsigned int vsint_uv   : 1; /**< Bit 8 */
        unsigned int hs_ov      : 1; /**< Bit 9 */
        unsigned int hs_uv      : 1; /**< Bit 10 */
        unsigned int vcc1_uv_fs : 1; /**< Bit 11 */
        unsigned int cp_ot      : 1; /**< Bit 12 */
        unsigned int res0       : 1; /**< Bit 13 */
        unsigned int por        : 1; /**< Bit 14 */
        unsigned int res1       : 1; /**< Bit 15 */
    } bit;
} TLE956x_SupStatReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int tpw       : 1; /**< Bit 0: Thermal pre-warning */
        unsigned int tsd1      : 1; /**< Bit 1: Thermal shutdown 1 */
        unsigned int tsd2      : 1; /**< Bit 2: Thermal shutdown 2 */
        unsigned int tsd2_safe : 1; /**< Bit 3: TSD2 safe state */
        unsigned int res       : 12;
    } bit;
} TLE956x_ThermStatReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int failure  : 1; /**< Bit 0 */
        unsigned int spi_fail : 1; /**< Bit 1 */
        unsigned int wd_fail  : 1; /**< Bit 2 */
        unsigned int sw_dev   : 1; /**< Bit 3 */
        unsigned int dev_stat : 2; /**< Bits 5:4 */
        unsigned int crc_fail : 1; /**< Bit 6 */
        unsigned int crc_stat : 1; /**< Bit 7 */
        unsigned int res      : 8;
    } bit;
} TLE956x_DevStatReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int vcan_uv  : 1; /**< Bit 0: TLE9563 VCAN UV */
        unsigned int can_fail : 2; /**< Bits 2:1: TLE9563 CAN fail */
        unsigned int syserr   : 1; /**< Bit 3: TLE9563 SWK SYSERR */
        unsigned int canto    : 1; /**< Bit 4: TLE9563 CAN timeout */
        unsigned int res      : 11;
    } can;
    struct
    {
        unsigned int res0     : 5; /**< Bits 4:0 */
        unsigned int lin_fail : 2; /**< Bits 6:5: TLE9564 LIN_FAIL */
        unsigned int res1     : 9; /**< Bits 15:7 */
    } lin;
} TLE956x_BusStatReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int res0      : 3; /**< Bits 2:0 */
        unsigned int wk4_wu    : 1; /**< Bit 3: WK4 wake-up */
        unsigned int wk5_wu    : 1; /**< Bit 4: WK5 wake-up (TLE9563) */
        unsigned int res1      : 2; /**< Bits 6:5 */
        unsigned int timer1_wu : 1; /**< Bit 7: Timer1 wake-up */
        unsigned int timer2_wu : 1; /**< Bit 8: Timer2 wake-up */
        unsigned int can_wu    : 1; /**< Bit 9: CAN wake-up (TLE9563) */
        unsigned int lin_wu    : 1; /**< Bit 10: LIN wake-up (TLE9564) */
        unsigned int res2      : 5; /**< Bits 15:11 */
    } bit;
} TLE956x_WkStatReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int pwm1_stat : 1; /**< Bit 0 */
        unsigned int pwm2_stat : 1; /**< Bit 1 */
        unsigned int pwm3_stat : 1; /**< Bit 2 */
        unsigned int pwm4_stat : 1; /**< Bit 3 */
        unsigned int pwm5_stat : 1; /**< Bit 4 */
        unsigned int pwm6_stat : 1; /**< Bit 5 */
        unsigned int hb1_vout  : 1; /**< Bit 6 */
        unsigned int hb2_vout  : 1; /**< Bit 7 */
        unsigned int hb3_vout  : 1; /**< Bit 8 */
        unsigned int res       : 7; /**< Bits 15:9 */
    } bit;
} TLE956x_GenStatReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int hs1_dsov     : 1; /**< Bit 0 */
        unsigned int ls1_dsov     : 1; /**< Bit 1 */
        unsigned int hs2_dsov     : 1; /**< Bit 2 */
        unsigned int ls2_dsov     : 1; /**< Bit 3 */
        unsigned int hs3_dsov     : 1; /**< Bit 4 */
        unsigned int ls3_dsov     : 1; /**< Bit 5 */
        unsigned int res0         : 2; /**< Bits 7:6 */
        unsigned int ls1_dsov_brk : 1; /**< Bit 8 */
        unsigned int ls2_dsov_brk : 1; /**< Bit 9 */
        unsigned int ls3_dsov_brk : 1; /**< Bit 10 */
        unsigned int res1         : 1; /**< Bit 11 */
        unsigned int vs_ov_brk    : 1; /**< Bit 12 */
        unsigned int vsint_ov_brk : 1; /**< Bit 13 */
        unsigned int oc_csa       : 1; /**< Bit 14 */
        unsigned int res2         : 1; /**< Bit 15 */
    } bit;
} TLE956x_DsovReg_t;

typedef union
{
    uint16_t reg;
    struct
    {
        unsigned int prod : 7; /**< Bits 6:0: Product ID (0x02/12=9563, 0x03/13=9564) */
        unsigned int fam  : 4; /**< Bits 10:7: Family ID (0x08 = BLDC SBC) */
        unsigned int res  : 5; /**< Bits 15:11 */
    } bit;
} TLE956x_FamProdReg_t;

/* --------------------------------------------------------------------------
 * RAM Shadow Register Mirror (expandable bit-by-bit in live debuggers)
 * -------------------------------------------------------------------------- */
typedef struct
{
    /* Control registers */
    TLE956x_MsCtrlReg_t    m_s_ctrl;
    TLE956x_HwCtrlReg_t    hw_ctrl;
    TLE956x_WdCtrlReg_t    wd_ctrl;
    TLE956x_BusCtrlReg_t   bus_ctrl;
    uint16_t               wk_ctrl[2];      /* [0]=WK4 (bnk 3), [1]=WK5 (bnk 4, TLE9563) */
    uint16_t               timer_ctrl;
    uint16_t               sw_sd_ctrl;
    uint16_t               hs_ctrl;
    TLE956x_IntMaskReg_t   int_mask;
    uint16_t               pwm_ctrl[4];     /* PWM1..4 (bnk 0..3) */
    uint16_t               sys_stat_ctrl;
    TLE956x_GenCtrlReg_t   genctrl;
    TLE956x_CsaReg_t       csa;
    TLE956x_LsVdsReg_t     ls_vds;
    TLE956x_HsVdsReg_t     hs_vds;
    uint16_t               ccp_blk_act[3];  /* HB1..3 active (bnk 0..2) */
    uint16_t               ccp_blk_fw[3];   /* HB1..3 fw (bnk 4..6) */
    TLE956x_HbModeReg_t    hbmode;
    uint16_t               tprechg[2];      /* [0]=precharge (bnk 0), [1]=predischarge (bnk 1) */
    uint16_t               st_ichg;
    uint16_t               hb_ichg_act[3];  /* HB1..3 active (bnk 0..2) */
    uint16_t               hb_ichg_fw[3];   /* HB1..3 fw (bnk 4..6) */
    uint16_t               hb_ichg_max;
    uint16_t               hb_pchg_init[3]; /* HB1..3 (bnk 0..2) */
    uint16_t               tdon[3];         /* HB1..3 (bnk 0..2) */
    uint16_t               tdoff[3];        /* HB1..3 (bnk 0..2) */
    TLE956x_BrakeReg_t     brake;

    /* Status registers */
    TLE956x_SifReg_t       sif;
    TLE956x_SupStatReg_t   sup_stat;
    TLE956x_ThermStatReg_t therm_stat;
    TLE956x_DevStatReg_t   dev_stat;
    TLE956x_BusStatReg_t   bus_stat;
    TLE956x_WkStatReg_t    wk_stat;
    uint16_t               wk_lvl_stat;
    uint16_t               hs_ol_oc_ot;
    TLE956x_GenStatReg_t   gen_stat;
    uint16_t               tdreg;
    TLE956x_DsovReg_t      dsov;
    uint16_t               eff_tdon_off[3];
    uint16_t               trise_fall[3];
    uint16_t               swk_stat;
    uint16_t               swk_ecnt_stat;
    uint16_t               swk_cdr_stat;
    uint16_t               swk_osc_cal;
    TLE956x_FamProdReg_t   fam_prod_stat;
} TLE956x_Shadow_t;

/* --------------------------------------------------------------------------
 * Decoded Diagnostics Structure
 * -------------------------------------------------------------------------- */
typedef struct
{
    /* Normalized boolean fault indicators */
    uint8_t  vds_fault;
    uint8_t  csa_oc;
    uint8_t  overtemp;
    uint8_t  supply_fault;
    uint8_t  bus_fault;
    uint8_t  wd_fail;
    uint8_t  spi_crc_fail;

    /* Raw status registers */
    uint8_t  sif;
    uint16_t sup_stat;
    uint16_t therm_stat;
    uint16_t dev_stat;
    uint16_t bus_stat;
    uint16_t dsov;
    uint16_t wk_stat;

    /* Transport & queue telemetry */
    uint32_t tx_frame_cnt;
    uint16_t spi_err_cnt;
    uint16_t crc_err_cnt;
    uint16_t queue_overflow_cnt;
} TLE956x_Diag_t;

/* --------------------------------------------------------------------------
 * Driver Instance Context
 * -------------------------------------------------------------------------- */
typedef struct
{
    Hal_SpiDev_t             spi_dev;
    TLE956x_Variant_t        variant;
    TLE956x_Shadow_t         shadow;

    /* Static priority-capable command FIFO */
    TLE956x_Cmd_t            queue[TLE956X_CMD_QUEUE_SIZE];
    uint8_t                  q_head;
    uint8_t                  q_tail;
    uint8_t                  q_count;

    /* Active SPI transaction state (shared with ISR callback) */
    volatile uint8_t         spi_state;
    uint8_t                  tx_buf[4];
    uint8_t                  rx_buf[4];
    TLE956x_Cmd_t            active_cmd;

    /* SIF-driven & round-robin diagnostic scheduler */
    uint32_t                 poll_mask;
    uint32_t                 bg_poll_period_us;
    uint32_t                 last_bg_poll_us;
    uint8_t                  bg_poll_armed;
    uint8_t                  sif_pending;
    uint8_t                  rr_idx;

    /* Diagnostic counters */
    uint32_t                 tx_frame_cnt;
    uint16_t                 spi_err_cnt;
    uint16_t                 crc_err_cnt;
    uint16_t                 queue_overflow_cnt;
} TLE956x_Drv_t;

/**
 * @brief  Global live-debug pointer bound to the active TLE956x_Drv_t instance
 *         during TLE956x_InitContext(). Add g_tle956x_dbg->shadow to a JTAG/SWD
 *         Watch Window / Live Expressions to inspect all registers bit-by-bit
 *         in real time with zero runtime copy overhead.
 */
extern TLE956x_Drv_t *g_tle956x_dbg;

/* --------------------------------------------------------------------------
 * Core Lifecycle, Transport, and Utility API
 * -------------------------------------------------------------------------- */

/**
 * @brief  Compute AUTOSAR CRC8-H2F (polynomial 0x2F, init 0xFF, final XOR 0xFF)
 *         directly on 3 raw LSB-first SPI wire bytes using a reflected LUT.
 * @param[in]  data  3-byte LSB-first SPI payload (bytes 0..2 of MOSI or MISO frame).
 * @return     8-bit CRC value matching wire byte 3.
 */
uint8_t TLE956x_CalcCrc8(const uint8_t data[3]);

/**
 * @brief  Compute WD_CTRL register word with even-parity CHECKSUM in bit 15.
 * @param[in]  wd_reg  16-bit WD_CTRL register value (bit 15 ignored/recomputed).
 * @return     WD_CTRL register value with bit 15 set for even total parity.
 */
uint16_t TLE956x_ApplyWdParity(uint16_t wd_reg);

/**
 * @brief  Decode the silicon variant (TLE9563 vs TLE9564, 5 V vs 3.3 V) from
 *         the FAM_PROD_STAT (0x70) register value.
 * @param[in]  fam_prod_stat  Raw 16-bit value read from FAM_PROD_STAT (0x70).
 * @return     Decoded TLE956x_Variant_t, or TLE956X_VARIANT_AUTO if unrecognized.
 */
TLE956x_Variant_t TLE956x_DecodeVariant(uint16_t fam_prod_stat);

/**
 * @brief  Test whether a given variant is a TLE9564 (LIN 2.2) device.
 * @param[in]  variant  Device variant enumeration to query.
 * @return     1U if variant is TLE9564 (5 V or 3.3 V), 0U otherwise.
 */
uint8_t TLE956x_IsLinVariant(TLE956x_Variant_t variant);

/**
 * @brief  Initialize driver instance context, reset shadow registers to
 *         datasheet POR defaults, bind g_tle956x_dbg, and initialize SPI HAL.
 * @param[out] p_drv    Pointer to driver instance context to initialize.
 * @param[in]  spi_dev  HAL SPI device identifier for the TLE956x chip.
 * @param[in]  variant  Known variant or TLE956X_VARIANT_AUTO for auto-detection.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, or SPI HAL error.
 */
Hal_Status_t TLE956x_InitContext(TLE956x_Drv_t *p_drv,
                                 Hal_SpiDev_t spi_dev,
                                 TLE956x_Variant_t variant);

/**
 * @brief  Non-blocking cyclic SPI state machine step.
 *         Processes any completed RX frame, validates CRC, updates shadow RAM,
 *         schedules SIF-prioritized fault reads, and launches the next frame.
 * @param[in,out] p_drv  Pointer to initialized driver instance context.
 * @return     HAL_OK if idle/completed, HAL_ERR_BUSY if transfer in flight,
 *             HAL_ERR_PARAM if p_drv is NULL, or HAL_ERR_HW on SPI/CRC error.
 */
Hal_Status_t TLE956x_CyclicTask(TLE956x_Drv_t *p_drv);

/**
 * @brief  Bounded synchronous drain of the command queue (startup / init ONLY).
 * @param[in,out] p_drv      Pointer to initialized driver instance context.
 * @param[in]     max_polls  Maximum poll iterations waiting for an in-flight async
 *                           transfer before returning HAL_ERR_TIMEOUT.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL,
 *             HAL_ERR_TIMEOUT on async wait expiry, or HAL_ERR_HW on SPI/CRC error.
 */
Hal_Status_t TLE956x_FlushSync(TLE956x_Drv_t *p_drv, uint32_t max_polls);

/**
 * @brief  Bounded synchronous drain used during initial CRC-mode synchronization
 *         (does not abort on pre-recovery CRC mismatches).
 * @param[in,out] p_drv      Pointer to initialized driver instance context.
 * @param[in]     max_polls  Maximum poll iterations waiting for an in-flight async
 *                           transfer before returning HAL_ERR_TIMEOUT.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL,
 *             HAL_ERR_TIMEOUT on async wait expiry, or HAL_ERR_HW on SPI bus error.
 */
Hal_Status_t TLE956x_FlushSyncIgnoreCrc(TLE956x_Drv_t *p_drv, uint32_t max_polls);

/**
 * @brief  Direct bounded synchronous register readback (startup / debug ONLY).
 * @param[in,out] p_drv      Pointer to initialized driver instance context.
 * @param[in]     addr       7-bit TLE956x register address to read.
 * @param[out]    p_val_out  Receives the 16-bit register value read from silicon.
 * @param[in]     max_polls  Maximum poll iterations passed to TLE956x_FlushSync().
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL pointer, or transport error.
 */
Hal_Status_t TLE956x_ReadRegSync(TLE956x_Drv_t *p_drv,
                                 uint8_t addr,
                                 uint16_t *p_val_out,
                                 uint32_t max_polls);

/* Low-level FIFO queueing API (all strictly non-blocking) */

/**
 * @brief  Enqueue a normal-priority 16-bit register write at the back of the FIFO.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     addr   7-bit TLE956x register address.
 * @param[in]     val    16-bit value to write.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_QueueWriteReg(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t val);

/**
 * @brief  Enqueue an urgent-priority 16-bit register write at the front of the FIFO.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     addr   7-bit TLE956x register address.
 * @param[in]     val    16-bit value to write.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_QueueWriteRegUrgent(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t val);

/**
 * @brief  Enqueue a normal-priority 16-bit register read at the back of the FIFO.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     addr   7-bit TLE956x register address.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_QueueReadReg(TLE956x_Drv_t *p_drv, uint8_t addr);

/**
 * @brief  Enqueue a status-register clear command (write-0-to-clear semantics).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     addr        7-bit TLE956x status register address.
 * @param[in]     clear_mask  16-bit mask written to the status register (0x0000 clears all bits).
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_QueueClearStatus(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t clear_mask);

/**
 * @brief  Enqueue the static CRC enable/disable recovery frame to synchronize
 *         SPI CRC mode with the TLE956x silicon.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_QueueCrcRecovery(TLE956x_Drv_t *p_drv);

/* --------------------------------------------------------------------------
 * Subsystem Configuration & Control APIs (all batched & non-blocking)
 * -------------------------------------------------------------------------- */

/**
 * @brief  Configure the SBC watchdog (WD_CTRL 0x03) with automatic even-parity
 *         bit 15 and enqueue it at urgent priority.
 * @param[in,out] p_drv            Pointer to driver instance context.
 * @param[in]     mode             Timeout or window watchdog mode.
 * @param[in]     period           Watchdog timer period enumeration.
 * @param[in]     en_after_bus_wk  Non-zero to enable watchdog after CAN/LIN bus wake.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigWatchdog(TLE956x_Drv_t *p_drv,
                                    TLE956x_WdMode_t mode,
                                    TLE956x_WdPeriod_t period,
                                    uint8_t en_after_bus_wk);

/**
 * @brief  Re-apply even parity to the shadowed WD_CTRL register and enqueue an
 *         urgent write to trigger/service the SBC watchdog.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ServeWatchdog(TLE956x_Drv_t *p_drv);

/**
 * @brief  Command a device operating mode transition in M_S_CTRL (0x01);
 *         automatically resets control shadow RAM on TLE956X_MODE_SOFT_RESET.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     mode   Target device mode (Normal, Sleep, Stop, or Soft Reset).
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_SetDeviceMode(TLE956x_Drv_t *p_drv, TLE956x_DevMode_t mode);

/**
 * @brief  Write the full M_S_CTRL (0x01) supply supervision register.
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     ms_ctrl_val  16-bit value to store in shadow and write to M_S_CTRL.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigSupply(TLE956x_Drv_t *p_drv, uint16_t ms_ctrl_val);

/**
 * @brief  Write the full HW_CTRL (0x02) hardware control register.
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     hw_ctrl_val  16-bit value to store in shadow and write to HW_CTRL.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigHwCtrl(TLE956x_Drv_t *p_drv, uint16_t hw_ctrl_val);

/**
 * @brief  Configure Bridge Driver general control (GENCTRL 0x10): charge pump,
 *         adaptive gate control, FET threshold level, and internal clock frequency.
 * @param[in,out] p_drv             Pointer to driver instance context.
 * @param[in]     cp_en             Non-zero to enable the charge pump (CPEN).
 * @param[in]     agc_mode          Adaptive gate control operating mode.
 * @param[in]     normal_level_fet  Non-zero for normal-level MOSFETs, 0 for logic-level.
 * @param[in]     freq_37mhz        Non-zero for 37.5 MHz BDRV clock, 0 for 18.75 MHz.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigGenCtrl(TLE956x_Drv_t *p_drv,
                                   uint8_t cp_en,
                                   TLE956x_AdaptGate_t agc_mode,
                                   uint8_t normal_level_fet,
                                   uint8_t freq_37mhz);

/**
 * @brief  Configure Current Sense Amplifier (CSA 0x11) and 3-PWM/6-PWM input
 *         mode in a single batched SPI frame.
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     csa_en       Non-zero to enable the CSA, 0 to disable (sets CSA_OFF).
 * @param[in]     gain         CSA gain setting (10, 20, 40, or 60 V/V).
 * @param[in]     dir          Unidirectional or bidirectional sensing mode.
 * @param[in]     cap          CSO output load capacitance compensation range.
 * @param[in]     oc_th        Hardware overcurrent comparator threshold level.
 * @param[in]     oc_filt      Hardware overcurrent blanking/filter time.
 * @param[in]     oc_shutdown  Non-zero to enable automatic bridge shutdown on CSA OC.
 * @param[in]     use_6pwm     Non-zero for 6-PWM inputs, 0 for 3-PWM inputs.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigCsa(TLE956x_Drv_t *p_drv,
                               uint8_t csa_en,
                               TLE956x_CsaGain_t gain,
                               TLE956x_CsaDir_t dir,
                               TLE956x_CsaCap_t cap,
                               TLE956x_CsaOcTh_t oc_th,
                               TLE956x_CsaOcFilt_t oc_filt,
                               uint8_t oc_shutdown,
                               uint8_t use_6pwm);

/**
 * @brief  Update only the 3-PWM / 6-PWM selection bit (PWM_NB) in CSA (0x11).
 * @param[in,out] p_drv     Pointer to driver instance context.
 * @param[in]     use_6pwm  Non-zero for 6-PWM mode, 0 for 3-PWM mode.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_SetPwmInputMode(TLE956x_Drv_t *p_drv, uint8_t use_6pwm);

/**
 * @brief  Configure Drain-Source Overvoltage (VDS) thresholds and filter time
 *         across all 3 half-bridges (writes LS_VDS 0x12 and HS_VDS 0x13).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     hs_th       High-side VDS threshold applied to HB1..HB3.
 * @param[in]     ls_th       Low-side VDS threshold applied to HB1..HB3.
 * @param[in]     filt_time   VDS comparator filter time (TFVDS).
 * @param[in]     deep_adapt  Non-zero to enable deep adaptive gate control.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigVds(TLE956x_Drv_t *p_drv,
                               TLE956x_VdsTh_t hs_th,
                               TLE956x_VdsTh_t ls_th,
                               TLE956x_VdsFilt_t filt_time,
                               uint8_t deep_adapt);

/**
 * @brief  Configure active charge/discharge and freewheeling gate currents
 *         (6-bit step 0..63, 63 = 150 mA) for one half-bridge via banked HB_ICHG (0x18).
 * @param[in,out] p_drv          Pointer to driver instance context.
 * @param[in]     phase_idx      Half-bridge index (0 = HB1, 1 = HB2, 2 = HB3).
 * @param[in]     act_chg_step   Active MOSFET gate charge current step (0..63).
 * @param[in]     act_dchg_step  Active MOSFET gate discharge current step (0..63).
 * @param[in]     fw_step        Freewheeling MOSFET gate current step (0..63).
 * @return     HAL_OK on success, HAL_ERR_PARAM on invalid pointer/phase, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigGateCurrents(TLE956x_Drv_t *p_drv,
                                        uint8_t phase_idx,
                                        uint8_t act_chg_step,
                                        uint8_t act_dchg_step,
                                        uint8_t fw_step);

/**
 * @brief  Configure cross-current protection (tCCP) and VDS blanking time
 *         (tBLANK) for one half-bridge via banked CCP_BLK (0x14).
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     phase_idx    Half-bridge index (0..2).
 * @param[in]     is_fw        Non-zero to target freewheeling bank (4..6), 0 for active (0..2).
 * @param[in]     tblank_step  4-bit blanking time step (0..15).
 * @param[in]     tccp_step    4-bit cross-current protection time step (0..15).
 * @return     HAL_OK on success, HAL_ERR_PARAM on invalid pointer/phase, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigCcpBlank(TLE956x_Drv_t *p_drv,
                                    uint8_t phase_idx,
                                    uint8_t is_fw,
                                    uint8_t tblank_step,
                                    uint8_t tccp_step);

/**
 * @brief  Configure turn-on and turn-off delay times (6-bit step 0..63) for
 *         one half-bridge via banked TDON_HB_CTRL (0x1B) and TDOFF_HB_CTRL (0x1C).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     phase_idx   Half-bridge index (0..2).
 * @param[in]     tdon_step   6-bit turn-on delay step (0..63).
 * @param[in]     tdoff_step  6-bit turn-off delay step (0..63).
 * @return     HAL_OK on success, HAL_ERR_PARAM on invalid pointer/phase, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigSwitchingDelays(TLE956x_Drv_t *p_drv,
                                           uint8_t phase_idx,
                                           uint8_t tdon_step,
                                           uint8_t tdoff_step);

/**
 * @brief  Configure initial pre-charge/pre-discharge currents and durations
 *         for one half-bridge via HB_PCHG_INIT (0x1A) and banked TPRECHG (0x16).
 * @param[in,out] p_drv            Pointer to driver instance context.
 * @param[in]     phase_idx        Half-bridge index (0..2).
 * @param[in]     init_pchg_step   6-bit initial pre-charge current step (0..63).
 * @param[in]     init_pdchg_step  6-bit initial pre-discharge current step (0..63).
 * @param[in]     tpchg_step       3-bit pre-charge duration step (0..7).
 * @param[in]     tpdchg_step      3-bit pre-discharge duration step (0..7).
 * @return     HAL_OK on success, HAL_ERR_PARAM on invalid pointer/phase, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigPreCharge(TLE956x_Drv_t *p_drv,
                                     uint8_t phase_idx,
                                     uint8_t init_pchg_step,
                                     uint8_t init_pdchg_step,
                                     uint8_t tpchg_step,
                                     uint8_t tpdchg_step);

/**
 * @brief  Atomically write all 3 half-bridge mode nibbles in HBMODE (0x15).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     hbmode_val  16-bit HBMODE register word (e.g. TLE956X_HBMODE_ALL_*).
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_SetAllHbMode(TLE956x_Drv_t *p_drv, uint16_t hbmode_val);

/**
 * @brief  Update the 4-bit mode nibble for a single half-bridge in HBMODE (0x15).
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     phase_idx  Half-bridge index (0..2).
 * @param[in]     mode       Half-bridge operating mode (PASSIVE_OFF, LS_ON, HS_ON, ACTIVE_OFF).
 * @param[in]     afw_en     Non-zero to enable active freewheeling (AFW).
 * @param[in]     pwm_en     Non-zero to enable external PWM pin control.
 * @return     HAL_OK on success, HAL_ERR_PARAM on invalid pointer/phase, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_SetHbPhaseMode(TLE956x_Drv_t *p_drv,
                                    uint8_t phase_idx,
                                    TLE956x_HbMode_t mode,
                                    uint8_t afw_en,
                                    uint8_t pwm_en);

/**
 * @brief  Safely enable or urgently disable the 3-phase bridge power stage
 *         using a two-step HBMODE sequence that prevents static HS shoot-through.
 * @param[in,out] p_drv   Pointer to driver instance context.
 * @param[in]     enable  Non-zero to enable bridge (0x0333 -> 0x0BBB + fault clears),
 *                        0 for urgent safe-off (0x0333 -> 0x0222).
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_SetStageEnableSafe(TLE956x_Drv_t *p_drv, uint8_t enable);

/**
 * @brief  Configure braking and slam-mode options in BRAKE (0x1D).
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     slam_en      Non-zero to enable slam braking (all LS ON).
 * @param[in]     park_brk_en  Non-zero to enable parking brake mode.
 * @param[in]     ov_brk_en    Non-zero to enable overvoltage automatic braking.
 * @param[in]     ov_brk_th    3-bit overvoltage braking threshold code (0..7).
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigBrake(TLE956x_Drv_t *p_drv,
                                 uint8_t slam_en,
                                 uint8_t park_brk_en,
                                 uint8_t ov_brk_en,
                                 uint8_t ov_brk_th);

/**
 * @brief  Configure the 3 auxiliary high-side switches in HS_CTRL (0x08).
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     hs1    Operating source for high-side switch 1.
 * @param[in]     hs2    Operating source for high-side switch 2.
 * @param[in]     hs3    Operating source for high-side switch 3.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigHsSwitches(TLE956x_Drv_t *p_drv,
                                      TLE956x_HsCfg_t hs1,
                                      TLE956x_HsCfg_t hs2,
                                      TLE956x_HsCfg_t hs3);

/**
 * @brief  Configure high-side switch shutdown masks in SW_SD_CTRL (0x07).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     sw_sd_ctrl  16-bit SW_SD_CTRL register value.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigHsShutdown(TLE956x_Drv_t *p_drv, uint16_t sw_sd_ctrl);

/**
 * @brief  Configure one of the 4 internal PWM generators via banked PWM_CTRL (0x0A).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     pwm_ch_idx  Internal PWM channel index (0..3 for PWM1..PWM4).
 * @param[in]     freq_200hz  Non-zero for 200 Hz base frequency, 0 for 100 Hz.
 * @param[in]     duty_10bit  10-bit duty cycle count (0..1023).
 * @return     HAL_OK on success, HAL_ERR_PARAM on invalid pointer/channel, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigInternalPwm(TLE956x_Drv_t *p_drv,
                                       uint8_t pwm_ch_idx,
                                       uint8_t freq_200hz,
                                       uint16_t duty_10bit);

/**
 * @brief  Write the internal wake/cyclic-sense timer register TIMER_CTRL (0x06).
 * @param[in,out] p_drv           Pointer to driver instance context.
 * @param[in]     timer_ctrl_val  16-bit TIMER_CTRL register value.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigTimers(TLE956x_Drv_t *p_drv, uint16_t timer_ctrl_val);

/**
 * @brief  Configure wake-up pin WK4 (bank 3) or WK5 (bank 4, TLE9563 only) in WK_CTRL (0x05).
 * @param[in,out] p_drv   Pointer to driver instance context.
 * @param[in]     is_wk5  Non-zero for WK5 (TLE9563 only), 0 for WK4.
 * @param[in]     en      Wake pin enable / cyclic-sense mode.
 * @param[in]     filt    Wake pin debounce filter selection.
 * @param[in]     pupd    Pull-up / pull-down configuration (ignored for WK5 fixed pull-up).
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL or WK5 on TLE9564, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigWakePin(TLE956x_Drv_t *p_drv,
                                   uint8_t is_wk5,
                                   TLE956x_WkEn_t en,
                                   TLE956x_WkFilt_t filt,
                                   TLE956x_WkPupd_t pupd);

/**
 * @brief  Write the interrupt mask register INT_MASK (0x09) controlling INTN pin assertions.
 * @param[in,out] p_drv         Pointer to driver instance context.
 * @param[in]     int_mask_val  16-bit INT_MASK register value.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ConfigIntMask(TLE956x_Drv_t *p_drv, uint16_t int_mask_val);

/* --------------------------------------------------------------------------
 * TLE9563-3QX CAN / SWK API
 * -------------------------------------------------------------------------- */

/**
 * @brief  Set the CAN transceiver operating mode in BUS_CTRL (0x04) (TLE9563 only).
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     mode   Target CAN transceiver mode (Off, Wake, Receive, Normal, SWK variants).
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564 variant, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_CanSetMode(TLE956x_Drv_t *p_drv, TLE956x_CanMode_t mode);

/**
 * @brief  Configure CAN Selective Wake (SWK) identifier and acceptance mask
 *         registers (0x32..0x35) (TLE9563 only).
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     can_id     11-bit standard or 29-bit extended CAN identifier.
 * @param[in]     id_mask    Matching acceptance mask bits.
 * @param[in]     is_ext_id  Non-zero for 29-bit extended ID, 0 for 11-bit standard ID.
 * @param[in]     is_rtr     Non-zero to match Remote Transmission Request frames.
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564 variant, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_SwkConfigId(TLE956x_Drv_t *p_drv,
                                 uint32_t can_id,
                                 uint32_t id_mask,
                                 uint8_t is_ext_id,
                                 uint8_t is_rtr);

/**
 * @brief  Configure CAN Selective Wake (SWK) wake-up frame payload bytes and DLC
 *         (registers 0x36..0x3A) (TLE9563 only).
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     dlc    4-bit Data Length Code (0..8).
 * @param[in]     data   8-byte wake-up frame data pattern.
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564 variant, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_SwkConfigData(TLE956x_Drv_t *p_drv,
                                   uint8_t dlc,
                                   const uint8_t data[8]);

/**
 * @brief  Configure CAN-FD tolerance and dominant-filter parameters in
 *         SWK_CAN_FD_CTRL (0x3B) (TLE9563 only).
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     fd_tolerant  Non-zero to enable CAN-FD frame tolerance during SWK.
 * @param[in]     dom_filt     3-bit dominant glitch filter code (0..7).
 * @param[in]     err_cnt_en   Non-zero to enable SWK error counter.
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564 variant, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_SwkConfigCanFd(TLE956x_Drv_t *p_drv,
                                    uint8_t fd_tolerant,
                                    uint8_t dom_filt,
                                    uint8_t err_cnt_en);

/**
 * @brief  Mark the CAN Selective Wake configuration valid or invalid in
 *         SWK_CTRL (0x30) (TLE9563 only).
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     valid  Non-zero to set CFG_VAL = 1, 0 to clear.
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564 variant, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_SwkSetValid(TLE956x_Drv_t *p_drv, uint8_t valid);

/* --------------------------------------------------------------------------
 * TLE9564-QX LIN 2.2 / SAE J2602 API
 * -------------------------------------------------------------------------- */

/**
 * @brief  Configure the LIN 2.2 transceiver mode, slope, flash mode, and TXD
 *         timeout in BUS_CTRL (0x04) (TLE9564 only).
 * @param[in,out] p_drv           Pointer to driver instance context.
 * @param[in]     mode            Target LIN transceiver mode (Off, Wake, Receive, Normal).
 * @param[in]     slope           Normal 20 kBaud or SAE J2602 10.4 kBaud low slope.
 * @param[in]     flash_mode      Non-zero to enable 115 kBaud flash programming mode.
 * @param[in]     txd_timeout_en  Non-zero to enable TXDLIN dominant timeout protection.
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL or non-LIN variant, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_LinConfig(TLE956x_Drv_t *p_drv,
                               TLE956x_LinMode_t mode,
                               TLE956x_LinSlope_t slope,
                               uint8_t flash_mode,
                               uint8_t txd_timeout_en);

/**
 * @brief  Read the cached LIN failure code from shadowed BUS_STAT (0x43) (TLE9564 only).
 * @param[in]  p_drv  Pointer to driver instance context.
 * @return     Decoded TLE956x_LinFail_t code, or TLE956X_LIN_FAIL_NONE if invalid/non-LIN.
 */
TLE956x_LinFail_t TLE956x_LinGetFailStatus(const TLE956x_Drv_t *p_drv);

/**
 * @brief  Check whether the LIN bus triggered the last wake-up event in shadowed
 *         WK_STAT (0x44) (TLE9564 only).
 * @param[in]  p_drv  Pointer to driver instance context.
 * @return     1U if LIN wake-up flag is set, 0U otherwise.
 */
uint8_t           TLE956x_LinWasWakeSource(const TLE956x_Drv_t *p_drv);

/* --------------------------------------------------------------------------
 * Diagnostics & Status Polling API
 * -------------------------------------------------------------------------- */

/**
 * @brief  Select which status registers are included in background round-robin
 *         polling when no SIF fault bits are pending.
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     poll_mask  Bitmask of TLE956X_POLL_* flags (0 disables background polling).
 */
void         TLE956x_SetStatusPollMask(TLE956x_Drv_t *p_drv, uint32_t poll_mask);

/**
 * @brief  Decode normalized fault flags, raw status registers, and SPI transport
 *         counters from the driver's RAM shadow into a diagnostic snapshot.
 * @param[in]  p_drv  Pointer to driver instance context.
 * @param[out] p_out  Destination diagnostic structure to populate.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv or p_out is NULL.
 */
Hal_Status_t TLE956x_GetDiagnostics(const TLE956x_Drv_t *p_drv, TLE956x_Diag_t *p_out);

/**
 * @brief  Enqueue status-clear commands for DSOV, SUP_STAT, THERM_STAT, and DEV_STAT.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, HAL_ERR_BUSY if FIFO full.
 */
Hal_Status_t TLE956x_ClearAllFaults(TLE956x_Drv_t *p_drv);

#endif /* TLE956X_H */
