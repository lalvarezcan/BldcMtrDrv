/**
 * @file    CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x.c
 * @brief   Clean-room, non-blocking ISO C99 implementation of the unified
 *          Infineon TLE9563-3QX (CAN/SWK) & TLE9564-QX (LIN 2.2) SBC driver.
 */

#include "TLE956x.h"
#include "BldcMtrDrv_Hal_spi.h"
#include "BldcMtrDrv_Hal_irq.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include <stddef.h>
#include <string.h>

/* --------------------------------------------------------------------------
 * Reflected-polynomial AUTOSAR CRC8-H2F lookup table (poly 0x2F -> ref 0xF4).
 * Operates directly on raw LSB-first SPI wire bytes with zero bit-reversal loops.
 * -------------------------------------------------------------------------- */
static const uint8_t k_Crc8H2fRefLut[256] =
{
    0x00U, 0xC7U, 0x67U, 0xA0U, 0xCEU, 0x09U, 0xA9U, 0x6EU,
    0x75U, 0xB2U, 0x12U, 0xD5U, 0xBBU, 0x7CU, 0xDCU, 0x1BU,
    0xEAU, 0x2DU, 0x8DU, 0x4AU, 0x24U, 0xE3U, 0x43U, 0x84U,
    0x9FU, 0x58U, 0xF8U, 0x3FU, 0x51U, 0x96U, 0x36U, 0xF1U,
    0x3DU, 0xFAU, 0x5AU, 0x9DU, 0xF3U, 0x34U, 0x94U, 0x53U,
    0x48U, 0x8FU, 0x2FU, 0xE8U, 0x86U, 0x41U, 0xE1U, 0x26U,
    0xD7U, 0x10U, 0xB0U, 0x77U, 0x19U, 0xDEU, 0x7EU, 0xB9U,
    0xA2U, 0x65U, 0xC5U, 0x02U, 0x6CU, 0xABU, 0x0BU, 0xCCU,
    0x7AU, 0xBDU, 0x1DU, 0xDAU, 0xB4U, 0x73U, 0xD3U, 0x14U,
    0x0FU, 0xC8U, 0x68U, 0xAFU, 0xC1U, 0x06U, 0xA6U, 0x61U,
    0x90U, 0x57U, 0xF7U, 0x30U, 0x5EU, 0x99U, 0x39U, 0xFEU,
    0xE5U, 0x22U, 0x82U, 0x45U, 0x2BU, 0xECU, 0x4CU, 0x8BU,
    0x47U, 0x80U, 0x20U, 0xE7U, 0x89U, 0x4EU, 0xEEU, 0x29U,
    0x32U, 0xF5U, 0x55U, 0x92U, 0xFCU, 0x3BU, 0x9BU, 0x5CU,
    0xADU, 0x6AU, 0xCAU, 0x0DU, 0x63U, 0xA4U, 0x04U, 0xC3U,
    0xD8U, 0x1FU, 0xBFU, 0x78U, 0x16U, 0xD1U, 0x71U, 0xB6U,
    0xF4U, 0x33U, 0x93U, 0x54U, 0x3AU, 0xFDU, 0x5DU, 0x9AU,
    0x81U, 0x46U, 0xE6U, 0x21U, 0x4FU, 0x88U, 0x28U, 0xEFU,
    0x1EU, 0xD9U, 0x79U, 0xBEU, 0xD0U, 0x17U, 0xB7U, 0x70U,
    0x6BU, 0xACU, 0x0CU, 0xCBU, 0xA5U, 0x62U, 0xC2U, 0x05U,
    0xC9U, 0x0EU, 0xAEU, 0x69U, 0x07U, 0xC0U, 0x60U, 0xA7U,
    0xBCU, 0x7BU, 0xDBU, 0x1CU, 0x72U, 0xB5U, 0x15U, 0xD2U,
    0x23U, 0xE4U, 0x44U, 0x83U, 0xEDU, 0x2AU, 0x8AU, 0x4DU,
    0x56U, 0x91U, 0x31U, 0xF6U, 0x98U, 0x5FU, 0xFFU, 0x38U,
    0x8EU, 0x49U, 0xE9U, 0x2EU, 0x40U, 0x87U, 0x27U, 0xE0U,
    0xFBU, 0x3CU, 0x9CU, 0x5BU, 0x35U, 0xF2U, 0x52U, 0x95U,
    0x64U, 0xA3U, 0x03U, 0xC4U, 0xAAU, 0x6DU, 0xCDU, 0x0AU,
    0x11U, 0xD6U, 0x76U, 0xB1U, 0xDFU, 0x18U, 0xB8U, 0x7FU,
    0xB3U, 0x74U, 0xD4U, 0x13U, 0x7DU, 0xBAU, 0x1AU, 0xDDU,
    0xC6U, 0x01U, 0xA1U, 0x66U, 0x08U, 0xCFU, 0x6FU, 0xA8U,
    0x59U, 0x9EU, 0x3EU, 0xF9U, 0x97U, 0x50U, 0xF0U, 0x37U,
    0x2CU, 0xEBU, 0x4BU, 0x8CU, 0xE2U, 0x25U, 0x85U, 0x42U
};

/* Background round-robin table: (addr, poll_mask_bit, swk_only) */
typedef struct
{
    uint8_t  addr;
    uint32_t mask_bit;
    uint8_t  tle9563_only;
} TLE956x_PollEntry_t;

static const TLE956x_PollEntry_t k_PollTable[] =
{
    { TLE956X_REG_SUP_STAT,      TLE956X_POLL_SUP_STAT,   0U },
    { TLE956X_REG_THERM_STAT,    TLE956X_POLL_THERM_STAT, 0U },
    { TLE956X_REG_DEV_STAT,      TLE956X_POLL_DEV_STAT,   0U },
    { TLE956X_REG_BUS_STAT,      TLE956X_POLL_BUS_STAT,   0U },
    { TLE956X_REG_WK_STAT,       TLE956X_POLL_WK_STAT,    0U },
    { TLE956X_REG_WK_LVL_STAT,   TLE956X_POLL_WK_LVL_STAT,0U },
    { TLE956X_REG_HS_OL_OC_OT,   TLE956X_POLL_HS_STAT,    0U },
    { TLE956X_REG_GEN_STAT,      TLE956X_POLL_GEN_STAT,   0U },
    { TLE956X_REG_TDREG,         TLE956X_POLL_TDREG,      0U },
    { TLE956X_REG_DSOV,          TLE956X_POLL_DSOV,       0U },
    { TLE956X_REG_EFF_TDON_OFF1, TLE956X_POLL_TIMINGS,    0U },
    { TLE956X_REG_EFF_TDON_OFF2, TLE956X_POLL_TIMINGS,    0U },
    { TLE956X_REG_EFF_TDON_OFF3, TLE956X_POLL_TIMINGS,    0U },
    { TLE956X_REG_TRISE_FALL1,   TLE956X_POLL_TIMINGS,    0U },
    { TLE956X_REG_TRISE_FALL2,   TLE956X_POLL_TIMINGS,    0U },
    { TLE956X_REG_TRISE_FALL3,   TLE956X_POLL_TIMINGS,    0U },
    { TLE956X_REG_SWK_STAT,      TLE956X_POLL_SWK,        1U },
    { TLE956X_REG_SWK_ECNT_STAT, TLE956X_POLL_SWK,        1U },
    { TLE956X_REG_SWK_CDR_STAT,  TLE956X_POLL_SWK,        1U },
    { TLE956X_REG_SWK_OSC_CAL,   TLE956X_POLL_SWK,        1U }
};

#define TLE956X_POLL_TABLE_LEN  ((uint8_t)(sizeof(k_PollTable) / sizeof(k_PollTable[0])))

/* Global live-debug pointer to the active driver instance (0 runtime overhead). */
TLE956x_Drv_t *g_tle956x_dbg = NULL;

/* --------------------------------------------------------------------------
 * Private Helpers
 * -------------------------------------------------------------------------- */

static void TLE956x_ResetControlShadow(TLE956x_Shadow_t *p_sh)
{
    uint8_t i;

    p_sh->m_s_ctrl.reg  = 0x0000U;
    p_sh->hw_ctrl.reg   = (uint16_t)(p_sh->hw_ctrl.reg & TLE956X_HWCTRL_SH_EN_MSK);
    p_sh->wd_ctrl.reg   = 0x0014U;
    p_sh->bus_ctrl.reg  = 0x0000U;
    p_sh->wk_ctrl[0]    = 0x0023U;
    p_sh->wk_ctrl[1]    = 0x0024U;
    p_sh->timer_ctrl    = 0x0000U;
    p_sh->sw_sd_ctrl    = 0x0000U;
    p_sh->hs_ctrl       = 0x0000U;
    p_sh->int_mask.reg  = 0x0140U;
    for (i = 0U; i < 4U; i++)
    {
        p_sh->pwm_ctrl[i] = (uint16_t)i;
    }
    p_sh->sys_stat_ctrl = 0x0000U;
    p_sh->genctrl.reg   = 0x0801U;
    p_sh->csa.reg       = 0x0121U;
    p_sh->ls_vds.reg    = 0x0049U;
    p_sh->hs_vds.reg    = 0x0049U;
    p_sh->hbmode.reg    = 0x0222U;
    p_sh->tprechg[0]    = 0x0000U;
    p_sh->tprechg[1]    = 0x0001U;
    p_sh->st_ichg       = 0x0444U;
    p_sh->hb_ichg_max   = 0x0000U;
    p_sh->brake.reg     = 0x00A0U;
    for (i = 0U; i < 3U; i++)
    {
        p_sh->ccp_blk_act[i]  = (uint16_t)(0x7700U | (uint16_t)i);
        p_sh->ccp_blk_fw[i]   = (uint16_t)(0x7704U | (uint16_t)i);
        p_sh->hb_ichg_act[i]  = (uint16_t)(0x3CD0U | (uint16_t)i);
        p_sh->hb_ichg_fw[i]   = (uint16_t)(0x00D4U | (uint16_t)i);
        p_sh->hb_pchg_init[i] = (uint16_t)(0x3CD0U | (uint16_t)i);
        p_sh->tdon[i]         = (uint16_t)(0x0C00U | (uint16_t)i);
        p_sh->tdoff[i]        = (uint16_t)(0x0C00U | (uint16_t)i);
    }
}

static void TLE956x_UpdateStatusShadow(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t val)
{
    TLE956x_Shadow_t *p_sh = &p_drv->shadow;

    switch (addr)
    {
        case TLE956X_REG_SUP_STAT:      p_sh->sup_stat.reg    = val; break;
        case TLE956X_REG_THERM_STAT:    p_sh->therm_stat.reg  = val; break;
        case TLE956X_REG_DEV_STAT:      p_sh->dev_stat.reg    = val; break;
        case TLE956X_REG_BUS_STAT:      p_sh->bus_stat.reg    = val; break;
        case TLE956X_REG_WK_STAT:       p_sh->wk_stat.reg     = val; break;
        case TLE956X_REG_WK_LVL_STAT:   p_sh->wk_lvl_stat     = val; break;
        case TLE956X_REG_HS_OL_OC_OT:   p_sh->hs_ol_oc_ot     = val; break;
        case TLE956X_REG_GEN_STAT:      p_sh->gen_stat.reg    = val; break;
        case TLE956X_REG_TDREG:         p_sh->tdreg           = val; break;
        case TLE956X_REG_DSOV:          p_sh->dsov.reg        = val; break;
        case TLE956X_REG_EFF_TDON_OFF1: p_sh->eff_tdon_off[0] = val; break;
        case TLE956X_REG_EFF_TDON_OFF2: p_sh->eff_tdon_off[1] = val; break;
        case TLE956X_REG_EFF_TDON_OFF3: p_sh->eff_tdon_off[2] = val; break;
        case TLE956X_REG_TRISE_FALL1:   p_sh->trise_fall[0]   = val; break;
        case TLE956X_REG_TRISE_FALL2:   p_sh->trise_fall[1]   = val; break;
        case TLE956X_REG_TRISE_FALL3:   p_sh->trise_fall[2]   = val; break;
        case TLE956X_REG_SWK_STAT:      p_sh->swk_stat        = val; break;
        case TLE956X_REG_SWK_ECNT_STAT: p_sh->swk_ecnt_stat   = val; break;
        case TLE956X_REG_SWK_CDR_STAT:  p_sh->swk_cdr_stat    = val; break;
        case TLE956X_REG_SWK_OSC_CAL:   p_sh->swk_osc_cal     = val; break;
        case TLE956X_REG_FAM_PROD_STAT:
            p_sh->fam_prod_stat.reg = val;
            if (p_drv->variant == TLE956X_VARIANT_AUTO)
            {
                TLE956x_Variant_t detected = TLE956x_DecodeVariant(val);
                if (detected != TLE956X_VARIANT_AUTO)
                {
                    p_drv->variant = detected;
                }
            }
            break;
        default:
            break;
    }
}

static void TLE956x_SpiDoneCb(Hal_Status_t status, void *p_user_ctx)
{
    TLE956x_Drv_t *p_drv = (TLE956x_Drv_t *)p_user_ctx;
    if (p_drv == NULL)
    {
        return;
    }
    p_drv->spi_state = (status == HAL_OK)
                     ? (uint8_t)TLE956X_SPI_RX_READY
                     : (uint8_t)TLE956X_SPI_RX_ERROR;
}

static Hal_Status_t TLE956x_QueuePush(TLE956x_Drv_t *p_drv,
                                      const TLE956x_Cmd_t *p_cmd,
                                      uint8_t urgent)
{
    Hal_IrqState_t irq_st;

    if ((p_drv == NULL) || (p_cmd == NULL))
    {
        return HAL_ERR_PARAM;
    }

    irq_st = BldcMtrDrv_Hal_Irq_EnterCritical();
    if (p_drv->q_count >= TLE956X_CMD_QUEUE_SIZE)
    {
        p_drv->queue_overflow_cnt++;
        BldcMtrDrv_Hal_Irq_ExitCritical(irq_st);
        return HAL_ERR_BUSY;
    }

    if (urgent != 0U)
    {
        p_drv->q_tail = (p_drv->q_tail == 0U)
                      ? (uint8_t)(TLE956X_CMD_QUEUE_SIZE - 1U)
                      : (uint8_t)(p_drv->q_tail - 1U);
        p_drv->queue[p_drv->q_tail] = *p_cmd;
    }
    else
    {
        p_drv->queue[p_drv->q_head] = *p_cmd;
        p_drv->q_head = (uint8_t)((p_drv->q_head + 1U) % TLE956X_CMD_QUEUE_SIZE);
    }
    p_drv->q_count++;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_st);
    return HAL_OK;
}

static uint8_t TLE956x_QueuePeek(const TLE956x_Drv_t *p_drv, TLE956x_Cmd_t *p_out)
{
    Hal_IrqState_t irq_st;
    uint8_t        has_item = 0U;

    irq_st = BldcMtrDrv_Hal_Irq_EnterCritical();
    if (p_drv->q_count > 0U)
    {
        *p_out   = p_drv->queue[p_drv->q_tail];
        has_item = 1U;
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_st);
    return has_item;
}

static void TLE956x_QueueDropHead(TLE956x_Drv_t *p_drv)
{
    Hal_IrqState_t irq_st = BldcMtrDrv_Hal_Irq_EnterCritical();
    if (p_drv->q_count > 0U)
    {
        p_drv->q_tail = (uint8_t)((p_drv->q_tail + 1U) % TLE956X_CMD_QUEUE_SIZE);
        p_drv->q_count--;
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_st);
}

static uint8_t TLE956x_PickNextPollAddr(TLE956x_Drv_t *p_drv, uint8_t *p_addr_out)
{
    uint8_t i;

    /* 1. Event-driven SIF priority: fault domains get read immediately. */
    if ((p_drv->sif_pending & TLE956X_SIF_BD_STAT) != 0U)
    {
        p_drv->sif_pending = (uint8_t)(p_drv->sif_pending & (uint8_t)(~TLE956X_SIF_BD_STAT));
        *p_addr_out = TLE956X_REG_DSOV;
        return 1U;
    }
    if ((p_drv->sif_pending & TLE956X_SIF_TEMP_STAT) != 0U)
    {
        p_drv->sif_pending = (uint8_t)(p_drv->sif_pending & (uint8_t)(~TLE956X_SIF_TEMP_STAT));
        *p_addr_out = TLE956X_REG_THERM_STAT;
        return 1U;
    }
    if ((p_drv->sif_pending & TLE956X_SIF_SUPPLY_STAT) != 0U)
    {
        p_drv->sif_pending = (uint8_t)(p_drv->sif_pending & (uint8_t)(~TLE956X_SIF_SUPPLY_STAT));
        *p_addr_out = TLE956X_REG_SUP_STAT;
        return 1U;
    }
    if ((p_drv->sif_pending & TLE956X_SIF_DEV_STAT) != 0U)
    {
        p_drv->sif_pending = (uint8_t)(p_drv->sif_pending & (uint8_t)(~TLE956X_SIF_DEV_STAT));
        *p_addr_out = TLE956X_REG_DEV_STAT;
        return 1U;
    }
    if ((p_drv->sif_pending & TLE956X_SIF_BUS_STAT) != 0U)
    {
        p_drv->sif_pending = (uint8_t)(p_drv->sif_pending & (uint8_t)(~TLE956X_SIF_BUS_STAT));
        *p_addr_out = TLE956X_REG_BUS_STAT;
        return 1U;
    }
    if ((p_drv->sif_pending & TLE956X_SIF_HS_STAT) != 0U)
    {
        p_drv->sif_pending = (uint8_t)(p_drv->sif_pending & (uint8_t)(~TLE956X_SIF_HS_STAT));
        *p_addr_out = TLE956X_REG_HS_OL_OC_OT;
        return 1U;
    }
    if ((p_drv->sif_pending & TLE956X_SIF_WAKE_UP) != 0U)
    {
        p_drv->sif_pending = (uint8_t)(p_drv->sif_pending & (uint8_t)(~TLE956X_SIF_WAKE_UP));
        *p_addr_out = TLE956X_REG_WK_STAT;
        return 1U;
    }

    /* 2. Background round-robin across enabled status registers. */
    if (p_drv->poll_mask == 0UL)
    {
        return 0U;
    }
    for (i = 0U; i < TLE956X_POLL_TABLE_LEN; i++)
    {
        uint8_t idx = (uint8_t)((p_drv->rr_idx + i) % TLE956X_POLL_TABLE_LEN);
        const TLE956x_PollEntry_t *p_ent = &k_PollTable[idx];

        if ((p_ent->tle9563_only != 0U) && (TLE956x_IsLinVariant(p_drv->variant) != 0U))
        {
            continue;
        }
        if ((p_drv->poll_mask & p_ent->mask_bit) != 0UL)
        {
            p_drv->rr_idx = (uint8_t)((idx + 1U) % TLE956X_POLL_TABLE_LEN);
            *p_addr_out   = p_ent->addr;
            return 1U;
        }
    }
    return 0U;
}

static Hal_Status_t TLE956x_ProcessRxFrame(TLE956x_Drv_t *p_drv)
{
    uint8_t crc_ok;
#if (TLE956X_CRC_EN != 0)
    crc_ok = (p_drv->rx_buf[3] == TLE956x_CalcCrc8(p_drv->rx_buf)) ? 1U : 0U;
#else
    crc_ok = (p_drv->rx_buf[3] == TLE956X_CRC_STATIC_MISO) ? 1U : 0U;
#endif
    if ((crc_ok != 0U) || (p_drv->active_cmd.op == (uint8_t)TLE956X_CMD_CRC_RECOVERY))
    {
        uint16_t rx_val = (uint16_t)(((uint16_t)p_drv->rx_buf[2] << 8U) |
                                      (uint16_t)p_drv->rx_buf[1]);
        p_drv->shadow.sif.byte = p_drv->rx_buf[0];
        p_drv->sif_pending = (uint8_t)(p_drv->sif_pending |
                                       (uint8_t)(p_drv->shadow.sif.byte & 0x7FU));

        if (p_drv->active_cmd.op == (uint8_t)TLE956X_CMD_READ)
        {
            TLE956x_UpdateStatusShadow(p_drv, p_drv->active_cmd.addr, rx_val);
        }
        else if (p_drv->active_cmd.op == (uint8_t)TLE956X_CMD_CLEAR)
        {
            if (p_drv->active_cmd.data == 0x0000U)
            {
                TLE956x_UpdateStatusShadow(p_drv, p_drv->active_cmd.addr, 0x0000U);
            }
        }
        else
        {
            /* Control register write completed. */
        }
        return HAL_OK;
    }

    p_drv->crc_err_cnt++;
    return HAL_ERR_HW;
}

static void TLE956x_PackTxFrame(TLE956x_Drv_t *p_drv, const TLE956x_Cmd_t *p_cmd)
{
    if (p_cmd->op == (uint8_t)TLE956X_CMD_CRC_RECOVERY)
    {
        p_drv->tx_buf[1] = (uint8_t)(TLE956X_CRC_REC_PAYLOAD & 0xFFU);
        p_drv->tx_buf[2] = (uint8_t)((TLE956X_CRC_REC_PAYLOAD >> 8U) & 0xFFU);
#if (TLE956X_CRC_EN != 0)
        p_drv->tx_buf[0] = TLE956X_CRC_REC_EN_B0;
        p_drv->tx_buf[3] = TLE956X_CRC_REC_EN_B3;
#else
        p_drv->tx_buf[0] = TLE956X_CRC_REC_DIS_B0;
        p_drv->tx_buf[3] = TLE956X_CRC_REC_DIS_B3;
#endif
    }
    else
    {
        uint8_t rw = ((p_cmd->op == (uint8_t)TLE956X_CMD_WRITE) ||
                      (p_cmd->op == (uint8_t)TLE956X_CMD_CLEAR))
                   ? TLE956X_SPI_OP_WRITE
                   : TLE956X_SPI_OP_READ;

        p_drv->tx_buf[0] = (uint8_t)((p_cmd->addr & TLE956X_SPI_ADDR_MASK) | rw);
        p_drv->tx_buf[1] = (uint8_t)(p_cmd->data & 0xFFU);
        p_drv->tx_buf[2] = (uint8_t)((p_cmd->data >> 8U) & 0xFFU);
#if (TLE956X_CRC_EN != 0)
        p_drv->tx_buf[3] = TLE956x_CalcCrc8(p_drv->tx_buf);
#else
        p_drv->tx_buf[3] = TLE956X_CRC_STATIC_MOSI;
#endif
    }
}

static Hal_Status_t TLE956x_LaunchCmd(TLE956x_Drv_t *p_drv, const TLE956x_Cmd_t *p_cmd)
{
    Hal_Status_t st;

    TLE956x_PackTxFrame(p_drv, p_cmd);
    p_drv->active_cmd = *p_cmd;
    p_drv->spi_state  = (uint8_t)TLE956X_SPI_IN_FLIGHT;

    st = BldcMtrDrv_Hal_Spi_TransferAsync(p_drv->spi_dev,
                                          p_drv->tx_buf,
                                          p_drv->rx_buf,
                                          4U,
                                          TLE956x_SpiDoneCb,
                                          p_drv);
    if (st != HAL_OK)
    {
        p_drv->spi_state = (uint8_t)TLE956X_SPI_IDLE;
        if (st != HAL_ERR_BUSY)
        {
            p_drv->spi_err_cnt++;
        }
        return st;
    }

    p_drv->tx_frame_cnt++;
    return HAL_OK;
}

/* --------------------------------------------------------------------------
 * Public Utility & Lifecycle API
 * -------------------------------------------------------------------------- */

uint8_t TLE956x_CalcCrc8(const uint8_t data[3])
{
    uint8_t crc = 0xFFU;
    crc = k_Crc8H2fRefLut[(uint8_t)(crc ^ data[0])];
    crc = k_Crc8H2fRefLut[(uint8_t)(crc ^ data[1])];
    crc = k_Crc8H2fRefLut[(uint8_t)(crc ^ data[2])];
    return (uint8_t)(crc ^ 0xFFU);
}

uint16_t TLE956x_ApplyWdParity(uint16_t wd_reg)
{
    uint16_t v   = (uint16_t)(wd_reg & 0x7FFFU);
    uint16_t par = 0U;
    uint16_t tmp = v;

    while (tmp != 0U)
    {
        par ^= (uint16_t)(tmp & 1U);
        tmp >>= 1U;
    }
    return (par != 0U) ? (uint16_t)(v | TLE956X_WDCTRL_CHECKSUM_MSK) : v;
}

TLE956x_Variant_t TLE956x_DecodeVariant(uint16_t fam_prod_stat)
{
    uint8_t fam  = (uint8_t)((fam_prod_stat & TLE956X_FAM_MASK) >> TLE956X_FAM_SHIFT);
    uint8_t prod = (uint8_t)(fam_prod_stat & TLE956X_PROD_MASK);

    if (fam != TLE956X_FAM_BLDC_SBC)
    {
        return TLE956X_VARIANT_AUTO;
    }
    switch (prod)
    {
        case TLE956X_PROD_TLE9563_5V:  return TLE956X_VARIANT_TLE9563_5V;
        case TLE956X_PROD_TLE9563_3V3: return TLE956X_VARIANT_TLE9563_3V;
        case TLE956X_PROD_TLE9564_5V:  return TLE956X_VARIANT_TLE9564_5V;
        case TLE956X_PROD_TLE9564_3V3: return TLE956X_VARIANT_TLE9564_3V;
        default:                       return TLE956X_VARIANT_AUTO;
    }
}

uint8_t TLE956x_IsLinVariant(TLE956x_Variant_t variant)
{
    return ((variant == TLE956X_VARIANT_TLE9564_5V) ||
            (variant == TLE956X_VARIANT_TLE9564_3V)) ? 1U : 0U;
}

Hal_Status_t TLE956x_InitContext(TLE956x_Drv_t *p_drv,
                                 Hal_SpiDev_t spi_dev,
                                 TLE956x_Variant_t variant)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    memset(p_drv, 0, sizeof(*p_drv));
    p_drv->spi_dev           = spi_dev;
    p_drv->variant           = variant;
    p_drv->spi_state         = (uint8_t)TLE956X_SPI_IDLE;
    p_drv->poll_mask         = TLE956X_POLL_DEFAULT_BLDC;
    p_drv->bg_poll_period_us = 10000U; /* 10 ms background status poll interval */
    p_drv->bg_poll_armed     = 0U;
    TLE956x_ResetControlShadow(&p_drv->shadow);
    g_tle956x_dbg            = p_drv;

    return BldcMtrDrv_Hal_Spi_Init(spi_dev);
}

Hal_Status_t TLE956x_CyclicTask(TLE956x_Drv_t *p_drv)
{
    Hal_Status_t  rx_status = HAL_OK;
    TLE956x_Cmd_t next_cmd;
    uint8_t       from_queue = 0U;

    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    /* 1. If an async transfer is still in flight, return immediately (0 busy-wait). */
    if (p_drv->spi_state == (uint8_t)TLE956X_SPI_IN_FLIGHT)
    {
        return HAL_ERR_BUSY;
    }

    /* 2. Handle completed or failed RX frame. */
    if (p_drv->spi_state == (uint8_t)TLE956X_SPI_RX_ERROR)
    {
        p_drv->spi_err_cnt++;
        p_drv->spi_state = (uint8_t)TLE956X_SPI_IDLE;
        return HAL_ERR_HW;
    }

    if (p_drv->spi_state == (uint8_t)TLE956X_SPI_RX_READY)
    {
        rx_status        = TLE956x_ProcessRxFrame(p_drv);
        p_drv->spi_state = (uint8_t)TLE956X_SPI_IDLE;
    }

    /* 3. Launch next command (FIFO has priority over diagnostic polling). */
    if (TLE956x_QueuePeek(p_drv, &next_cmd) != 0U)
    {
        from_queue = 1U;
    }
    else
    {
        uint8_t  poll_addr  = 0U;
        uint8_t  allow_poll = 1U;
        uint32_t now_us     = BldcMtrDrv_Hal_Tmr_GetUs();

        /* Rate-limit background round-robin polling when called from fast loops
         * (50 us / 1 ms), while allowing immediate SIF-driven fault reads and
         * preserving zero-time host_sim unit tests where now_us == last_poll_us. */
        if ((p_drv->sif_pending == 0U) &&
            (p_drv->bg_poll_period_us > 0U) &&
            (p_drv->bg_poll_armed != 0U) &&
            (now_us != p_drv->last_bg_poll_us))
        {
            if ((uint32_t)(now_us - p_drv->last_bg_poll_us) < p_drv->bg_poll_period_us)
            {
                allow_poll = 0U;
            }
        }

        if ((allow_poll != 0U) && (TLE956x_PickNextPollAddr(p_drv, &poll_addr) != 0U))
        {
            p_drv->last_bg_poll_us = now_us;
            p_drv->bg_poll_armed   = 1U;
            next_cmd.addr = poll_addr;
            next_cmd.op   = (uint8_t)TLE956X_CMD_READ;
            next_cmd.data = 0x0000U;
        }
        else
        {
            return rx_status;
        }
    }

    {
        Hal_Status_t tx_st = TLE956x_LaunchCmd(p_drv, &next_cmd);
        if (tx_st == HAL_OK)
        {
            if (from_queue != 0U)
            {
                TLE956x_QueueDropHead(p_drv);
            }
            return rx_status;
        }
        if (tx_st == HAL_ERR_BUSY)
        {
            /* Keep command in queue for next cycle (t_CSN(high) spacing). */
            return (rx_status != HAL_OK) ? rx_status : HAL_ERR_BUSY;
        }
        return tx_st;
    }
}

static Hal_Status_t TLE956x_FlushSyncInternal(TLE956x_Drv_t *p_drv,
                                              uint32_t max_polls,
                                              uint8_t ignore_crc_err)
{
    uint32_t      polls = 0U;
    TLE956x_Cmd_t cmd;
    Hal_Status_t  st = HAL_OK;

    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    /* 1. Finish any previously launched async transfer first (bounded). */
    while (p_drv->spi_state == (uint8_t)TLE956X_SPI_IN_FLIGHT)
    {
        if (polls >= max_polls)
        {
            return HAL_ERR_TIMEOUT;
        }
        polls++;
    }
    if (p_drv->spi_state == (uint8_t)TLE956X_SPI_RX_READY)
    {
        st = TLE956x_ProcessRxFrame(p_drv);
        p_drv->spi_state = (uint8_t)TLE956X_SPI_IDLE;
        if ((st != HAL_OK) && (ignore_crc_err == 0U))
        {
            return st;
        }
    }
    else if (p_drv->spi_state == (uint8_t)TLE956X_SPI_RX_ERROR)
    {
        p_drv->spi_err_cnt++;
        p_drv->spi_state = (uint8_t)TLE956X_SPI_IDLE;
        return HAL_ERR_HW;
    }

    /* 2. Drain queued startup commands synchronously via BldcMtrDrv_Hal_Spi_Transfer(). */
    while (TLE956x_QueuePeek(p_drv, &cmd) != 0U)
    {
        TLE956x_QueueDropHead(p_drv);
        TLE956x_PackTxFrame(p_drv, &cmd);
        p_drv->active_cmd = cmd;

        st = BldcMtrDrv_Hal_Spi_Transfer(p_drv->spi_dev, p_drv->tx_buf, p_drv->rx_buf, 4U);
        if (st != HAL_OK)
        {
            p_drv->spi_err_cnt++;
            return st;
        }
        p_drv->tx_frame_cnt++;

        st = TLE956x_ProcessRxFrame(p_drv);
        if ((st != HAL_OK) && (ignore_crc_err == 0U))
        {
            return st;
        }
        /* Enforce TLE956x Table 86 t_CSN(high) >= 3 us between consecutive init frames. */
        BldcMtrDrv_Hal_Tmr_DelayNs(4000U);
    }

    return HAL_OK;
}

Hal_Status_t TLE956x_FlushSync(TLE956x_Drv_t *p_drv, uint32_t max_polls)
{
    return TLE956x_FlushSyncInternal(p_drv, max_polls, 0U);
}

Hal_Status_t TLE956x_FlushSyncIgnoreCrc(TLE956x_Drv_t *p_drv, uint32_t max_polls)
{
    return TLE956x_FlushSyncInternal(p_drv, max_polls, 1U);
}

Hal_Status_t TLE956x_ReadRegSync(TLE956x_Drv_t *p_drv,
                                 uint8_t addr,
                                 uint16_t *p_val_out,
                                 uint32_t max_polls)
{
    Hal_Status_t st;

    if ((p_drv == NULL) || (p_val_out == NULL))
    {
        return HAL_ERR_PARAM;
    }

    st = TLE956x_QueueReadReg(p_drv, addr);
    if (st != HAL_OK)
    {
        return st;
    }

    st = TLE956x_FlushSync(p_drv, max_polls);
    if (st != HAL_OK)
    {
        return st;
    }

    *p_val_out = (uint16_t)(((uint16_t)p_drv->rx_buf[2] << 8U) |
                             (uint16_t)p_drv->rx_buf[1]);
    return HAL_OK;
}

Hal_Status_t TLE956x_QueueWriteReg(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t val)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = addr;
    cmd.op   = (uint8_t)TLE956X_CMD_WRITE;
    cmd.data = val;
    return TLE956x_QueuePush(p_drv, &cmd, 0U);
}

Hal_Status_t TLE956x_QueueWriteRegUrgent(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t val)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = addr;
    cmd.op   = (uint8_t)TLE956X_CMD_WRITE;
    cmd.data = val;
    return TLE956x_QueuePush(p_drv, &cmd, 1U);
}

Hal_Status_t TLE956x_QueueReadReg(TLE956x_Drv_t *p_drv, uint8_t addr)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = addr;
    cmd.op   = (uint8_t)TLE956X_CMD_READ;
    cmd.data = 0x0000U;
    return TLE956x_QueuePush(p_drv, &cmd, 0U);
}

Hal_Status_t TLE956x_QueueClearStatus(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t clear_mask)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = addr;
    cmd.op   = (uint8_t)TLE956X_CMD_CLEAR;
    cmd.data = clear_mask;
    return TLE956x_QueuePush(p_drv, &cmd, 0U);
}

Hal_Status_t TLE956x_QueueCrcRecovery(TLE956x_Drv_t *p_drv)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = 0x00U;
    cmd.op   = (uint8_t)TLE956X_CMD_CRC_RECOVERY;
    cmd.data = TLE956X_CRC_REC_PAYLOAD;
    return TLE956x_QueuePush(p_drv, &cmd, 0U);
}

/* --------------------------------------------------------------------------
 * Subsystem Configuration & Control APIs
 * -------------------------------------------------------------------------- */

Hal_Status_t TLE956x_ConfigWatchdog(TLE956x_Drv_t *p_drv,
                                    TLE956x_WdMode_t mode,
                                    TLE956x_WdPeriod_t period,
                                    uint8_t en_after_bus_wk)
{
    uint16_t reg;
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    reg = (uint16_t)(((mode == TLE956X_WD_WINDOW) ? TLE956X_WDCTRL_WD_CFG_MSK : 0U) |
                     ((en_after_bus_wk != 0U) ? TLE956X_WDCTRL_WD_EN_WK_BUS_MSK : 0U) |
                     ((uint16_t)period & TLE956X_WDCTRL_WD_TIMER_MSK));
    reg = TLE956x_ApplyWdParity(reg);
    p_drv->shadow.wd_ctrl.reg = reg;
    return TLE956x_QueueWriteRegUrgent(p_drv, TLE956X_REG_WD_CTRL, reg);
}

Hal_Status_t TLE956x_ServeWatchdog(TLE956x_Drv_t *p_drv)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.wd_ctrl.reg = TLE956x_ApplyWdParity(p_drv->shadow.wd_ctrl.reg);
    return TLE956x_QueueWriteRegUrgent(p_drv, TLE956X_REG_WD_CTRL, p_drv->shadow.wd_ctrl.reg);
}

Hal_Status_t TLE956x_SetDeviceMode(TLE956x_Drv_t *p_drv, TLE956x_DevMode_t mode)
{
    uint16_t     reg;
    Hal_Status_t st;

    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    reg = (uint16_t)((p_drv->shadow.m_s_ctrl.reg & (uint16_t)(~TLE956X_MSCTRL_MODE_MSK)) |
                     (((uint16_t)mode << TLE956X_MSCTRL_MODE_POS) & TLE956X_MSCTRL_MODE_MSK));
    p_drv->shadow.m_s_ctrl.reg = reg;
    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_M_S_CTRL, reg);
    if ((st == HAL_OK) && (mode == TLE956X_MODE_SOFT_RESET))
    {
        TLE956x_ResetControlShadow(&p_drv->shadow);
    }
    return st;
}

Hal_Status_t TLE956x_ConfigSupply(TLE956x_Drv_t *p_drv, uint16_t ms_ctrl_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.m_s_ctrl.reg = ms_ctrl_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_M_S_CTRL, ms_ctrl_val);
}

Hal_Status_t TLE956x_ConfigHwCtrl(TLE956x_Drv_t *p_drv, uint16_t hw_ctrl_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.hw_ctrl.reg = hw_ctrl_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HW_CTRL, hw_ctrl_val);
}

Hal_Status_t TLE956x_ConfigGenCtrl(TLE956x_Drv_t *p_drv,
                                   uint8_t cp_en,
                                   TLE956x_AdaptGate_t agc_mode,
                                   uint8_t normal_level_fet,
                                   uint8_t freq_37mhz)
{
    uint16_t reg;
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    reg = p_drv->shadow.genctrl.reg;
    reg = (uint16_t)(reg & (uint16_t)(~(TLE956X_GENCTRL_CPEN_MSK |
                                        TLE956X_GENCTRL_AGC_MSK |
                                        TLE956X_GENCTRL_FET_LVL_MSK |
                                        TLE956X_GENCTRL_FMODE_MSK)));
    if (cp_en != 0U)            { reg |= TLE956X_GENCTRL_CPEN_MSK; }
    if (normal_level_fet != 0U) { reg |= TLE956X_GENCTRL_FET_LVL_MSK; }
    if (freq_37mhz != 0U)       { reg |= TLE956X_GENCTRL_FMODE_MSK; }
    reg |= (uint16_t)(((uint16_t)agc_mode << TLE956X_GENCTRL_AGC_POS) & TLE956X_GENCTRL_AGC_MSK);

    p_drv->shadow.genctrl.reg = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_GENCTRL, reg);
}

Hal_Status_t TLE956x_ConfigCsa(TLE956x_Drv_t *p_drv,
                               uint8_t csa_en,
                               TLE956x_CsaGain_t gain,
                               TLE956x_CsaDir_t dir,
                               TLE956x_CsaCap_t cap,
                               TLE956x_CsaOcTh_t oc_th,
                               TLE956x_CsaOcFilt_t oc_filt,
                               uint8_t oc_shutdown,
                               uint8_t use_6pwm)
{
    uint16_t reg = 0U;
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    if (use_6pwm != 0U)                  { reg |= TLE956X_CSA_PWM_NB_MSK; }
    if (cap == TLE956X_CSA_CAP_2NF)      { reg |= TLE956X_CSA_CSO_CAP_MSK; }
    if (dir == TLE956X_CSA_DIR_BI)       { reg |= TLE956X_CSA_CSD_MSK; }
    if (csa_en == 0U)                    { reg |= TLE956X_CSA_CSA_OFF_MSK; }
    if (oc_shutdown != 0U)               { reg |= TLE956X_CSA_OCEN_MSK; }
    reg |= (uint16_t)(((uint16_t)oc_filt << TLE956X_CSA_OCFILT_POS) & TLE956X_CSA_OCFILT_MSK);
    reg |= (uint16_t)(((uint16_t)oc_th   << TLE956X_CSA_OCTH_POS)   & TLE956X_CSA_OCTH_MSK);
    reg |= (uint16_t)(((uint16_t)gain    << TLE956X_CSA_CSAG_POS)   & TLE956X_CSA_CSAG_MSK);

    p_drv->shadow.csa.reg = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_CSA, reg);
}

Hal_Status_t TLE956x_SetPwmInputMode(TLE956x_Drv_t *p_drv, uint8_t use_6pwm)
{
    uint16_t reg;
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    reg = (uint16_t)(p_drv->shadow.csa.reg & (uint16_t)(~TLE956X_CSA_PWM_NB_MSK));
    if (use_6pwm != 0U)
    {
        reg |= TLE956X_CSA_PWM_NB_MSK;
    }
    p_drv->shadow.csa.reg = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_CSA, reg);
}

Hal_Status_t TLE956x_ConfigVds(TLE956x_Drv_t *p_drv,
                               TLE956x_VdsTh_t hs_th,
                               TLE956x_VdsTh_t ls_th,
                               TLE956x_VdsFilt_t filt_time,
                               uint8_t deep_adapt)
{
    uint16_t     ls_reg;
    uint16_t     hs_reg;
    Hal_Status_t st;

    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    ls_reg = (uint16_t)((((uint16_t)filt_time << TLE956X_LSVDS_TFVDS_POS) & TLE956X_LSVDS_TFVDS_MSK) |
                        (((uint16_t)ls_th & TLE956X_VDS_CH_MSK) << TLE956X_VDS_CH3_POS) |
                        (((uint16_t)ls_th & TLE956X_VDS_CH_MSK) << TLE956X_VDS_CH2_POS) |
                        (((uint16_t)ls_th & TLE956X_VDS_CH_MSK) << TLE956X_VDS_CH1_POS));
    hs_reg = (uint16_t)(((deep_adapt != 0U) ? TLE956X_HSVDS_DEEP_ADAP_MSK : 0U) |
                        (((uint16_t)hs_th & TLE956X_VDS_CH_MSK) << TLE956X_VDS_CH3_POS) |
                        (((uint16_t)hs_th & TLE956X_VDS_CH_MSK) << TLE956X_VDS_CH2_POS) |
                        (((uint16_t)hs_th & TLE956X_VDS_CH_MSK) << TLE956X_VDS_CH1_POS));

    p_drv->shadow.ls_vds.reg = ls_reg;
    p_drv->shadow.hs_vds.reg = hs_reg;

    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_LS_VDS, ls_reg);
    if (st != HAL_OK)
    {
        return st;
    }
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HS_VDS, hs_reg);
}

Hal_Status_t TLE956x_ConfigGateCurrents(TLE956x_Drv_t *p_drv,
                                        uint8_t phase_idx,
                                        uint8_t act_chg_step,
                                        uint8_t act_dchg_step,
                                        uint8_t fw_step)
{
    uint16_t     act_reg;
    uint16_t     fw_reg;
    Hal_Status_t st;

    if ((p_drv == NULL) || (phase_idx >= 3U))
    {
        return HAL_ERR_PARAM;
    }

    act_reg = (uint16_t)((((uint16_t)(act_dchg_step & 0x3FU)) << TLE956X_HBICHG_IDCHG_POS) |
                         (((uint16_t)(act_chg_step  & 0x3FU)) << TLE956X_HBICHG_ICHG_POS)  |
                         (uint16_t)phase_idx);
    fw_reg  = (uint16_t)((((uint16_t)(fw_step & 0x3FU)) << TLE956X_HBICHG_ICHG_POS) |
                         (uint16_t)(4U + phase_idx));

    p_drv->shadow.hb_ichg_act[phase_idx] = act_reg;
    p_drv->shadow.hb_ichg_fw[phase_idx]  = fw_reg;

    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HB_ICHG, act_reg);
    if (st != HAL_OK)
    {
        return st;
    }
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HB_ICHG, fw_reg);
}

Hal_Status_t TLE956x_ConfigCcpBlank(TLE956x_Drv_t *p_drv,
                                    uint8_t phase_idx,
                                    uint8_t is_fw,
                                    uint8_t tblank_step,
                                    uint8_t tccp_step)
{
    uint8_t  bank;
    uint16_t reg;

    if ((p_drv == NULL) || (phase_idx >= 3U))
    {
        return HAL_ERR_PARAM;
    }

    bank = (is_fw != 0U) ? (uint8_t)(4U + phase_idx) : phase_idx;
    reg  = (uint16_t)((((uint16_t)(tblank_step & 0x0FU)) << TLE956X_CCPBLK_TBLANK_POS) |
                      (((uint16_t)(tccp_step   & 0x0FU)) << TLE956X_CCPBLK_TCCP_POS)   |
                      (uint16_t)bank);

    if (is_fw != 0U)
    {
        p_drv->shadow.ccp_blk_fw[phase_idx] = reg;
    }
    else
    {
        p_drv->shadow.ccp_blk_act[phase_idx] = reg;
    }
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_CCP_BLK, reg);
}

Hal_Status_t TLE956x_ConfigSwitchingDelays(TLE956x_Drv_t *p_drv,
                                           uint8_t phase_idx,
                                           uint8_t tdon_step,
                                           uint8_t tdoff_step)
{
    uint16_t     on_reg;
    uint16_t     off_reg;
    Hal_Status_t st;

    if ((p_drv == NULL) || (phase_idx >= 3U))
    {
        return HAL_ERR_PARAM;
    }

    on_reg  = (uint16_t)((((uint16_t)(tdon_step  & 0x3FU)) << TLE956X_TDON_OFF_VAL_POS) | (uint16_t)phase_idx);
    off_reg = (uint16_t)((((uint16_t)(tdoff_step & 0x3FU)) << TLE956X_TDON_OFF_VAL_POS) | (uint16_t)phase_idx);

    p_drv->shadow.tdon[phase_idx]  = on_reg;
    p_drv->shadow.tdoff[phase_idx] = off_reg;

    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_TDON_HB_CTRL, on_reg);
    if (st != HAL_OK)
    {
        return st;
    }
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_TDOFF_HB_CTRL, off_reg);
}

Hal_Status_t TLE956x_ConfigPreCharge(TLE956x_Drv_t *p_drv,
                                     uint8_t phase_idx,
                                     uint8_t init_pchg_step,
                                     uint8_t init_pdchg_step,
                                     uint8_t tpchg_step,
                                     uint8_t tpdchg_step)
{
    uint16_t     init_reg;
    uint8_t      shift;
    Hal_Status_t st;

    if ((p_drv == NULL) || (phase_idx >= 3U))
    {
        return HAL_ERR_PARAM;
    }

    init_reg = (uint16_t)((((uint16_t)(init_pdchg_step & 0x3FU)) << TLE956X_HBICHG_IDCHG_POS) |
                          (((uint16_t)(init_pchg_step  & 0x3FU)) << TLE956X_HBICHG_ICHG_POS)  |
                          (uint16_t)phase_idx);
    p_drv->shadow.hb_pchg_init[phase_idx] = init_reg;

    shift = (uint8_t)(4U + (phase_idx * 4U));
    p_drv->shadow.tprechg[0] = (uint16_t)((p_drv->shadow.tprechg[0] & (uint16_t)(~(0x0007U << shift))) |
                                          (((uint16_t)(tpchg_step & 0x07U)) << shift));
    p_drv->shadow.tprechg[1] = (uint16_t)((p_drv->shadow.tprechg[1] & (uint16_t)(~(0x0007U << shift))) |
                                          (((uint16_t)(tpdchg_step & 0x07U)) << shift) | 0x0001U);

    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HB_PCHG_INIT, init_reg);
    if (st != HAL_OK) { return st; }
    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_TPRECHG, p_drv->shadow.tprechg[0]);
    if (st != HAL_OK) { return st; }
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_TPRECHG, p_drv->shadow.tprechg[1]);
}

Hal_Status_t TLE956x_SetAllHbMode(TLE956x_Drv_t *p_drv, uint16_t hbmode_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.hbmode.reg = hbmode_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HBMODE, hbmode_val);
}

Hal_Status_t TLE956x_SetHbPhaseMode(TLE956x_Drv_t *p_drv,
                                    uint8_t phase_idx,
                                    TLE956x_HbMode_t mode,
                                    uint8_t afw_en,
                                    uint8_t pwm_en)
{
    uint8_t  shift;
    uint16_t nibble;
    uint16_t reg;

    if ((p_drv == NULL) || (phase_idx >= 3U))
    {
        return HAL_ERR_PARAM;
    }

    shift  = (uint8_t)(phase_idx * 4U);
    nibble = (uint16_t)((((uint16_t)mode & 0x03U) << TLE956X_HBMODE_MODE_POS) |
                        ((afw_en != 0U) ? TLE956X_HBMODE_AFW_EN_BIT : 0U) |
                        ((pwm_en != 0U) ? TLE956X_HBMODE_PWM_EN_BIT : 0U));
    reg = (uint16_t)((p_drv->shadow.hbmode.reg & (uint16_t)(~(TLE956X_HBMODE_NIBBLE_MSK << shift))) |
                     (nibble << shift));
    p_drv->shadow.hbmode.reg = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HBMODE, reg);
}

Hal_Status_t TLE956x_SetStageEnableSafe(TLE956x_Drv_t *p_drv, uint8_t enable)
{
    Hal_Status_t st;
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    if (enable != 0U)
    {
        /* Enable PWM mode FIRST (0x0333), then HSx_ON + PWM + AFW (0x0BBB) so HS
         * MOSFETs are never statically turned ON between SPI frames. */
        p_drv->shadow.hbmode.reg = TLE956X_HBMODE_ALL_PASSIVE_OFF_AFW_PWM;
        st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HBMODE, TLE956X_HBMODE_ALL_PASSIVE_OFF_AFW_PWM);
        if (st != HAL_OK) { return st; }

        p_drv->shadow.hbmode.reg = TLE956X_HBMODE_ALL_HS_ON_AFW_PWM;
        st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HBMODE, TLE956X_HBMODE_ALL_HS_ON_AFW_PWM);
        if (st != HAL_OK) { return st; }

        st = TLE956x_QueueClearStatus(p_drv, TLE956X_REG_DSOV, 0x0000U);
        if (st != HAL_OK) { return st; }

        return TLE956x_QueueClearStatus(p_drv, TLE956X_REG_SUP_STAT, 0x0000U);
    }
    else
    {
        /* Urgent safe-off: switch to PASSIVE_OFF with PWM still active (0x0333),
         * then disable PWM (0x0222). Enqueued in reverse order if urgent so 0x0333 runs first. */
        p_drv->shadow.hbmode.reg = TLE956X_HBMODE_ALL_PASSIVE_OFF_AFW;
        st = TLE956x_QueueWriteRegUrgent(p_drv, TLE956X_REG_HBMODE, TLE956X_HBMODE_ALL_PASSIVE_OFF_AFW);
        if (st != HAL_OK) { return st; }
        return TLE956x_QueueWriteRegUrgent(p_drv, TLE956X_REG_HBMODE, TLE956X_HBMODE_ALL_PASSIVE_OFF_AFW_PWM);
    }
}

Hal_Status_t TLE956x_ConfigBrake(TLE956x_Drv_t *p_drv,
                                 uint8_t slam_en,
                                 uint8_t park_brk_en,
                                 uint8_t ov_brk_en,
                                 uint8_t ov_brk_th)
{
    uint16_t reg;
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }

    reg = (uint16_t)(p_drv->shadow.brake.reg & (uint16_t)(~(TLE956X_BRAKE_SLAM_EN |
                                                        TLE956X_BRAKE_PARK_BRK_EN |
                                                        TLE956X_BRAKE_OV_BRK_EN |
                                                        TLE956X_BRAKE_OV_BRK_TH_MSK)));
    if (slam_en != 0U)     { reg |= TLE956X_BRAKE_SLAM_EN; }
    if (park_brk_en != 0U) { reg |= TLE956X_BRAKE_PARK_BRK_EN; }
    if (ov_brk_en != 0U)   { reg |= TLE956X_BRAKE_OV_BRK_EN; }
    reg |= (uint16_t)(ov_brk_th & TLE956X_BRAKE_OV_BRK_TH_MSK);

    p_drv->shadow.brake.reg = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_BRAKE, reg);
}

Hal_Status_t TLE956x_ConfigHsSwitches(TLE956x_Drv_t *p_drv,
                                      TLE956x_HsCfg_t hs1,
                                      TLE956x_HsCfg_t hs2,
                                      TLE956x_HsCfg_t hs3)
{
    uint16_t reg;
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    reg = (uint16_t)((((uint16_t)hs3 & 0x0FU) << 8U) |
                     (((uint16_t)hs2 & 0x0FU) << 4U) |
                      ((uint16_t)hs1 & 0x0FU));
    p_drv->shadow.hs_ctrl = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HS_CTRL, reg);
}

Hal_Status_t TLE956x_ConfigHsShutdown(TLE956x_Drv_t *p_drv, uint16_t sw_sd_ctrl)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.sw_sd_ctrl = sw_sd_ctrl;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SW_SD_CTRL, sw_sd_ctrl);
}

Hal_Status_t TLE956x_ConfigInternalPwm(TLE956x_Drv_t *p_drv,
                                       uint8_t pwm_ch_idx,
                                       uint8_t freq_200hz,
                                       uint16_t duty_10bit)
{
    uint16_t reg;
    if ((p_drv == NULL) || (pwm_ch_idx >= 4U))
    {
        return HAL_ERR_PARAM;
    }
    reg = (uint16_t)(((freq_200hz != 0U) ? TLE956X_PWMCTRL_FREQ_MSK : 0U) |
                     (((duty_10bit & 0x03FFU) << TLE956X_PWMCTRL_DC_POS) & TLE956X_PWMCTRL_DC_MSK) |
                     (uint16_t)pwm_ch_idx);
    p_drv->shadow.pwm_ctrl[pwm_ch_idx] = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_PWM_CTRL, reg);
}

Hal_Status_t TLE956x_ConfigTimers(TLE956x_Drv_t *p_drv, uint16_t timer_ctrl_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.timer_ctrl = timer_ctrl_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_TIMER_CTRL, timer_ctrl_val);
}

Hal_Status_t TLE956x_ConfigWakePin(TLE956x_Drv_t *p_drv,
                                   uint8_t is_wk5,
                                   TLE956x_WkEn_t en,
                                   TLE956x_WkFilt_t filt,
                                   TLE956x_WkPupd_t pupd)
{
    uint16_t reg;
    uint8_t  bank;

    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    /* TLE9564-QX has only WK4; reject WK5 on LIN variant. */
    if ((is_wk5 != 0U) && (TLE956x_IsLinVariant(p_drv->variant) != 0U))
    {
        return HAL_ERR_PARAM;
    }

    bank = (is_wk5 != 0U) ? TLE956X_WKCTRL_BNK_WK5 : TLE956X_WKCTRL_BNK_WK4;
    reg  = (uint16_t)((((uint16_t)filt << TLE956X_WKCTRL_FILT_POS) & TLE956X_WKCTRL_FILT_MSK) |
                      (((uint16_t)en   << TLE956X_WKCTRL_EN_POS)   & TLE956X_WKCTRL_EN_MSK)   |
                      (uint16_t)bank);
    /* WK5 has fixed pull-up in TLE9563 silicon (WK_PUPD reserved in bank 4). */
    if (is_wk5 == 0U)
    {
        reg |= (uint16_t)(((uint16_t)pupd << TLE956X_WKCTRL_PUPD_POS) & TLE956X_WKCTRL_PUPD_MSK);
    }

    p_drv->shadow.wk_ctrl[(is_wk5 != 0U) ? 1U : 0U] = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_WK_CTRL, reg);
}

Hal_Status_t TLE956x_ConfigIntMask(TLE956x_Drv_t *p_drv, uint16_t int_mask_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.int_mask.reg = int_mask_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_INT_MASK, int_mask_val);
}

/* --------------------------------------------------------------------------
 * TLE9563-3QX CAN & Selective Wake (SWK) API
 * -------------------------------------------------------------------------- */

Hal_Status_t TLE956x_CanSetMode(TLE956x_Drv_t *p_drv, TLE956x_CanMode_t mode)
{
    uint16_t reg;
    if ((p_drv == NULL) || (TLE956x_IsLinVariant(p_drv->variant) != 0U))
    {
        return HAL_ERR_PARAM;
    }

    reg = (uint16_t)((p_drv->shadow.bus_ctrl.reg & (uint16_t)(~TLE956X_BUSCTRL_CAN_MSK)) |
                     ((uint16_t)mode & TLE956X_BUSCTRL_CAN_MSK));
    p_drv->shadow.bus_ctrl.reg = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_BUS_CTRL, reg);
}

Hal_Status_t TLE956x_SwkConfigId(TLE956x_Drv_t *p_drv,
                                 uint32_t can_id,
                                 uint32_t id_mask,
                                 uint8_t is_ext_id,
                                 uint8_t is_rtr)
{
    uint16_t     id1;
    uint16_t     id0;
    uint16_t     m1;
    uint16_t     m0;
    Hal_Status_t st;

    if ((p_drv == NULL) || (TLE956x_IsLinVariant(p_drv->variant) != 0U))
    {
        return HAL_ERR_PARAM;
    }

    if (is_ext_id == 0U)
    {
        /* 11-bit standard ID occupies bits [28:18] of the 29-bit SWK field. */
        can_id  = (can_id  & 0x7FFUL) << 18U;
        id_mask = (id_mask & 0x7FFUL) << 18U;
    }

    id1 = (uint16_t)((can_id >> 13U) & 0xFFFFU);
    id0 = (uint16_t)(((can_id & 0x1FFFUL) << 3U) |
                     ((is_rtr != 0U) ? (1U << 2U) : 0U) |
                     ((is_ext_id != 0U) ? (1U << 1U) : 0U));
    m1  = (uint16_t)((id_mask >> 13U) & 0xFFFFU);
    m0  = (uint16_t)((id_mask & 0x1FFFUL) << 3U);

    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_ID1_CTRL, id1);
    if (st != HAL_OK) { return st; }
    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_ID0_CTRL, id0);
    if (st != HAL_OK) { return st; }
    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_MASK_ID1, m1);
    if (st != HAL_OK) { return st; }
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_MASK_ID0, m0);
}

Hal_Status_t TLE956x_SwkConfigData(TLE956x_Drv_t *p_drv,
                                   uint8_t dlc,
                                   const uint8_t data[8])
{
    Hal_Status_t st;
    if ((p_drv == NULL) || (data == NULL) || (TLE956x_IsLinVariant(p_drv->variant) != 0U))
    {
        return HAL_ERR_PARAM;
    }

    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_DATA3_CTRL,
                               (uint16_t)(((uint16_t)data[7] << 8U) | data[6]));
    if (st != HAL_OK) { return st; }
    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_DATA2_CTRL,
                               (uint16_t)(((uint16_t)data[5] << 8U) | data[4]));
    if (st != HAL_OK) { return st; }
    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_DATA1_CTRL,
                               (uint16_t)(((uint16_t)data[3] << 8U) | data[2]));
    if (st != HAL_OK) { return st; }
    st = TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_DATA0_CTRL,
                               (uint16_t)(((uint16_t)data[1] << 8U) | data[0]));
    if (st != HAL_OK) { return st; }
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_DLC_CTRL, (uint16_t)(dlc & 0x0FU));
}

Hal_Status_t TLE956x_SwkConfigCanFd(TLE956x_Drv_t *p_drv,
                                    uint8_t fd_tolerant,
                                    uint8_t dom_filt,
                                    uint8_t err_cnt_en)
{
    uint16_t reg;
    if ((p_drv == NULL) || (TLE956x_IsLinVariant(p_drv->variant) != 0U))
    {
        return HAL_ERR_PARAM;
    }
    reg = (uint16_t)(((err_cnt_en != 0U) ? (1U << 5U) : 0U) |
                     (((uint16_t)(dom_filt & 0x07U)) << 1U) |
                     ((fd_tolerant != 0U) ? 1U : 0U));
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_CAN_FD_CTRL, reg);
}

Hal_Status_t TLE956x_SwkSetValid(TLE956x_Drv_t *p_drv, uint8_t valid)
{
    if ((p_drv == NULL) || (TLE956x_IsLinVariant(p_drv->variant) != 0U))
    {
        return HAL_ERR_PARAM;
    }
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SWK_CTRL, (valid != 0U) ? 0x0001U : 0x0000U);
}

/* --------------------------------------------------------------------------
 * TLE9564-QX LIN 2.2 / SAE J2602 API
 * -------------------------------------------------------------------------- */

Hal_Status_t TLE956x_LinConfig(TLE956x_Drv_t *p_drv,
                               TLE956x_LinMode_t mode,
                               TLE956x_LinSlope_t slope,
                               uint8_t flash_mode,
                               uint8_t txd_timeout_en)
{
    uint16_t reg = 0U;
    if ((p_drv == NULL) || (TLE956x_IsLinVariant(p_drv->variant) == 0U))
    {
        return HAL_ERR_PARAM;
    }

    if (flash_mode != 0U)                    { reg |= TLE956X_BUSCTRL_LIN_FLASH_MSK; }
    if (slope == TLE956X_LIN_SLOPE_LOW_10K4) { reg |= TLE956X_BUSCTRL_LIN_LSM_MSK; }
    if (txd_timeout_en != 0U)                { reg |= TLE956X_BUSCTRL_LIN_TXD_TO_MSK; }
    reg |= (uint16_t)(((uint16_t)mode << TLE956X_BUSCTRL_LIN_POS) & TLE956X_BUSCTRL_LIN_MSK);

    p_drv->shadow.bus_ctrl.reg = reg;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_BUS_CTRL, reg);
}

TLE956x_LinFail_t TLE956x_LinGetFailStatus(const TLE956x_Drv_t *p_drv)
{
    uint16_t raw;
    if ((p_drv == NULL) || (TLE956x_IsLinVariant(p_drv->variant) == 0U))
    {
        return TLE956X_LIN_FAIL_NONE;
    }
    raw = (uint16_t)((p_drv->shadow.bus_stat.reg & TLE956X_BUSSTAT_LIN_FAIL_MSK)
                     >> TLE956X_BUSSTAT_LIN_FAIL_POS);
    return (TLE956x_LinFail_t)raw;
}

uint8_t TLE956x_LinWasWakeSource(const TLE956x_Drv_t *p_drv)
{
    if ((p_drv == NULL) || (TLE956x_IsLinVariant(p_drv->variant) == 0U))
    {
        return 0U;
    }
    return ((p_drv->shadow.wk_stat.reg & TLE956X_WKSTAT_LIN_WU) != 0U) ? 1U : 0U;
}

/* --------------------------------------------------------------------------
 * Diagnostics & Status Polling API
 * -------------------------------------------------------------------------- */

void TLE956x_SetStatusPollMask(TLE956x_Drv_t *p_drv, uint32_t poll_mask)
{
    if (p_drv != NULL)
    {
        p_drv->poll_mask = poll_mask;
    }
}

Hal_Status_t TLE956x_GetDiagnostics(const TLE956x_Drv_t *p_drv, TLE956x_Diag_t *p_out)
{
    const TLE956x_Shadow_t *p_sh;
    if ((p_drv == NULL) || (p_out == NULL))
    {
        return HAL_ERR_PARAM;
    }

    p_sh = &p_drv->shadow;
    p_out->vds_fault          = ((p_sh->dsov.reg & TLE956X_DSOV_VDS_ANY_MASK) != 0U) ? 1U : 0U;
    p_out->csa_oc             = ((p_sh->dsov.reg & TLE956X_DSOV_OC_CSA) != 0U) ? 1U : 0U;
    p_out->overtemp           = (p_sh->therm_stat.reg != 0U) ? 1U : 0U;
    p_out->supply_fault       = (p_sh->sup_stat.reg != 0U) ? 1U : 0U;
    p_out->bus_fault          = (p_sh->bus_stat.reg != 0U) ? 1U : 0U;
    p_out->wd_fail            = ((p_sh->dev_stat.reg & TLE956X_DEVSTAT_WD_FAIL) != 0U) ? 1U : 0U;
    p_out->spi_crc_fail       = ((p_sh->sif.byte & TLE956X_SIF_SPI_CRC_FAIL) != 0U) ? 1U : 0U;

    p_out->sif                = p_sh->sif.byte;
    p_out->sup_stat           = p_sh->sup_stat.reg;
    p_out->therm_stat         = p_sh->therm_stat.reg;
    p_out->dev_stat           = p_sh->dev_stat.reg;
    p_out->bus_stat           = p_sh->bus_stat.reg;
    p_out->dsov               = p_sh->dsov.reg;
    p_out->wk_stat            = p_sh->wk_stat.reg;

    p_out->tx_frame_cnt       = p_drv->tx_frame_cnt;
    p_out->spi_err_cnt        = p_drv->spi_err_cnt;
    p_out->crc_err_cnt        = p_drv->crc_err_cnt;
    p_out->queue_overflow_cnt = p_drv->queue_overflow_cnt;
    return HAL_OK;
}

Hal_Status_t TLE956x_ClearAllFaults(TLE956x_Drv_t *p_drv)
{
    Hal_Status_t st;
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    st = TLE956x_QueueClearStatus(p_drv, TLE956X_REG_DSOV, 0x0000U);
    if (st != HAL_OK) { return st; }
    st = TLE956x_QueueClearStatus(p_drv, TLE956X_REG_SUP_STAT, 0x0000U);
    if (st != HAL_OK) { return st; }
    st = TLE956x_QueueClearStatus(p_drv, TLE956X_REG_THERM_STAT, 0x0000U);
    if (st != HAL_OK) { return st; }
    return TLE956x_QueueClearStatus(p_drv, TLE956X_REG_DEV_STAT, 0x0000U);
}
