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

/**
 * @brief  Reset all control-register shadows to their datasheet Power-On-Reset
 *         (POR) values, preserving the HW_CTRL.SH_EN bit which survives soft reset.
 * @param[in,out] p_sh  Pointer to driver RAM shadow register structure.
 */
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

/**
 * @brief  Store a freshly read 16-bit status register into the RAM shadow and
 *         perform FAM_PROD_STAT (0x70) silicon variant auto-detection when armed.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     addr   7-bit TLE956x status register address that was read.
 * @param[in]     val    16-bit register value decoded from MISO bytes [2:1].
 */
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
            /* Auto-detect TLE9563 (CAN) vs TLE9564 (LIN) and 5V vs 3.3V on first read. */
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

/**
 * @brief  Async SPI completion callback invoked from DMA/SPI ISR context.
 * @param[in]     status      HAL_OK if transfer completed cleanly, error otherwise.
 * @param[in,out] p_user_ctx  Opaque pointer to TLE956x_Drv_t instance.
 */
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

/**
 * @brief  Push a command into the priority-capable static ring-buffer FIFO under
 *         an IRQ critical section (urgent pushes to front, normal pushes to back).
 * @param[in,out] p_drv   Pointer to driver instance context.
 * @param[in]     p_cmd   Command descriptor (address, op, 16-bit data) to enqueue.
 * @param[in]     urgent  Non-zero to prepend at q_tail (next out), 0 to append at q_head.
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL pointer, HAL_ERR_BUSY if full.
 */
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
        /* Urgent push-front: decrement q_tail modulo queue capacity so this
         * command is popped ahead of all previously queued normal commands. */
        p_drv->q_tail = (p_drv->q_tail == 0U)
                      ? (uint8_t)(TLE956X_CMD_QUEUE_SIZE - 1U)
                      : (uint8_t)(p_drv->q_tail - 1U);
        p_drv->queue[p_drv->q_tail] = *p_cmd;
    }
    else
    {
        /* Normal push-back: append at q_head and advance modulo queue capacity. */
        p_drv->queue[p_drv->q_head] = *p_cmd;
        p_drv->q_head = (uint8_t)((p_drv->q_head + 1U) % TLE956X_CMD_QUEUE_SIZE);
    }
    p_drv->q_count++;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_st);
    return HAL_OK;
}

/**
 * @brief  Atomically copy the oldest/highest-priority command at q_tail without
 *         removing it from the FIFO (removal occurs only after SPI launch succeeds).
 * @param[in]  p_drv  Pointer to driver instance context.
 * @param[out] p_out  Receives a copy of the front command if the queue is non-empty.
 * @return     1U if an item was copied, 0U if the queue is empty.
 */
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

/**
 * @brief  Atomically pop/discard the front command at q_tail after it has been
 *         accepted by the SPI transport.
 * @param[in,out] p_drv  Pointer to driver instance context.
 */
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

/**
 * @brief  Select the next status register address to poll, prioritizing latched
 *         SIF fault bits (DSOV -> THERM -> SUP -> DEV -> BUS -> HS -> WK) before
 *         falling back to the enabled round-robin poll table.
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[out]    p_addr_out  Receives the selected 7-bit status register address.
 * @return        1U if a register was selected, 0U if nothing is due to be polled.
 */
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

/**
 * @brief  Validate CRC8 (or static 0x5A sentinel) on the completed 4-byte MISO
 *         frame, latch SIF bits into sif_pending, and update status shadow RAM.
 * @param[in,out] p_drv  Pointer to driver instance context containing rx_buf[4].
 * @return        HAL_OK if CRC/sentinel matches (or during CRC recovery), HAL_ERR_HW on CRC mismatch.
 */
static Hal_Status_t TLE956x_ProcessRxFrame(TLE956x_Drv_t *p_drv)
{
    uint8_t crc_ok;
#if (TLE956X_CRC_EN != 0)
    /* MISO byte 3 holds the CRC8-H2F computed over LSB-first bytes [0..2]. */
    crc_ok = (p_drv->rx_buf[3] == TLE956x_CalcCrc8(p_drv->rx_buf)) ? 1U : 0U;
#else
    /* With CRC disabled, silicon returns static 0x5A in MISO byte 3. */
    crc_ok = (p_drv->rx_buf[3] == TLE956X_CRC_STATIC_MISO) ? 1U : 0U;
#endif
    if ((crc_ok != 0U) || (p_drv->active_cmd.op == (uint8_t)TLE956X_CMD_CRC_RECOVERY))
    {
        /* Reconstruct 16-bit register data from LSB-first wire bytes [1] (LSB) and [2] (MSB). */
        uint16_t rx_val = (uint16_t)(((uint16_t)p_drv->rx_buf[2] << 8U) |
                                      (uint16_t)p_drv->rx_buf[1]);
        /* MISO byte 0 is always the Status Information Field (SIF); OR bits [6:0]
         * into sif_pending so event-driven fault polling reads affected registers next. */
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

/**
 * @brief  Serialize a command into a 32-bit LSB-first TLE956x MOSI wire frame
 *         in p_drv->tx_buf[4]: [0]=RW|addr, [1]=data LSB, [2]=data MSB, [3]=CRC8/0xA5.
 * @param[in,out] p_drv  Pointer to driver instance context (tx_buf written).
 * @param[in]     p_cmd  Command descriptor to pack.
 */
static void TLE956x_PackTxFrame(TLE956x_Drv_t *p_drv, const TLE956x_Cmd_t *p_cmd)
{
    if (p_cmd->op == (uint8_t)TLE956X_CMD_CRC_RECOVERY)
    {
        /* Emit fixed datasheet CRC recovery frame ({0xE6/E7, 0x55, 0x55, 0x70/C3}). */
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
        /* Bit 7 of wire byte 0 is the R/W flag (1 = write/clear, 0 = read). */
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

/**
 * @brief  Pack a command and initiate an asynchronous 4-byte full-duplex SPI transfer.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     p_cmd  Command descriptor to transmit.
 * @return        HAL_OK if transfer started, HAL_ERR_BUSY if SPI bus busy, or HAL error.
 */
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

/**
 * @brief  Compute AUTOSAR CRC8-H2F (poly 0x2F, init 0xFF, final XOR 0xFF)
 *         directly on 3 raw LSB-first SPI wire bytes via reflected LUT (0xF4).
 * @param[in]  data  3-byte LSB-first SPI payload (bytes 0..2).
 * @return     8-bit CRC value for wire byte 3.
 */
uint8_t TLE956x_CalcCrc8(const uint8_t data[3])
{
    /* Reflected algorithm avoids bit-reversing each LSB-first SPI byte on the wire. */
    uint8_t crc = 0xFFU;
    crc = k_Crc8H2fRefLut[(uint8_t)(crc ^ data[0])];
    crc = k_Crc8H2fRefLut[(uint8_t)(crc ^ data[1])];
    crc = k_Crc8H2fRefLut[(uint8_t)(crc ^ data[2])];
    return (uint8_t)(crc ^ 0xFFU);
}

/**
 * @brief  Set or clear WD_CTRL bit 15 (CHECKSUM) so total set bits across [15:0] are even.
 * @param[in]  wd_reg  16-bit WD_CTRL word (bit 15 masked off and recomputed).
 * @return     16-bit WD_CTRL word with valid even-parity CHECKSUM bit 15.
 */
uint16_t TLE956x_ApplyWdParity(uint16_t wd_reg)
{
    uint16_t v   = (uint16_t)(wd_reg & 0x7FFFU);
    uint16_t par = 0U;
    uint16_t tmp = v;

    /* XOR-reduce bits [14:0]; if popcount is odd, set bit 15 to make total parity even. */
    while (tmp != 0U)
    {
        par ^= (uint16_t)(tmp & 1U);
        tmp >>= 1U;
    }
    return (par != 0U) ? (uint16_t)(v | TLE956X_WDCTRL_CHECKSUM_MSK) : v;
}

/**
 * @brief  Decode TLE9563 (CAN) vs TLE9564 (LIN) and 5 V vs 3.3 V from FAM_PROD_STAT (0x70).
 * @param[in]  fam_prod_stat  Raw 16-bit FAM_PROD_STAT register value.
 * @return     Matched TLE956x_Variant_t, or TLE956X_VARIANT_AUTO if unrecognized.
 */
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

/**
 * @brief  Return 1U if variant is a TLE9564 (LIN 2.2) device, 0U otherwise.
 * @param[in]  variant  Device variant enumeration to test.
 * @return     1U for TLE9564 5 V/3.3 V, 0U for TLE9563 or AUTO.
 */
uint8_t TLE956x_IsLinVariant(TLE956x_Variant_t variant)
{
    return ((variant == TLE956X_VARIANT_TLE9564_5V) ||
            (variant == TLE956X_VARIANT_TLE9564_3V)) ? 1U : 0U;
}

/**
 * @brief  Initialize driver instance context, load POR control-shadow defaults,
 *         bind g_tle956x_dbg, and initialize the underlying SPI HAL channel.
 * @param[out] p_drv    Pointer to driver instance context.
 * @param[in]  spi_dev  HAL SPI device identifier.
 * @param[in]  variant  Explicit variant or TLE956X_VARIANT_AUTO.
 * @return     HAL_OK on success, HAL_ERR_PARAM if p_drv is NULL, or SPI HAL error.
 */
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

/**
 * @brief  Execute one non-blocking step of the TLE956x SPI state machine:
 *         harvest completed RX frames, dequeue the next FIFO command (or pick
 *         an SIF-prioritized / rate-limited background poll), and launch async SPI.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @return        HAL_OK, HAL_ERR_BUSY if transfer in flight, HAL_ERR_PARAM, or HAL_ERR_HW.
 */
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

/**
 * @brief  Shared bounded synchronous drain helper used during startup/init to
 *         wait for any in-flight async transfer and flush all queued commands.
 * @param[in,out] p_drv           Pointer to driver instance context.
 * @param[in]     max_polls       Max loop iterations waiting on an in-flight async transfer.
 * @param[in]     ignore_crc_err  Non-zero to continue draining despite pre-recovery CRC errors.
 * @return        HAL_OK on success, HAL_ERR_PARAM, HAL_ERR_TIMEOUT, or HAL_ERR_HW.
 */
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

/**
 * @brief  Bounded synchronous drain of the command queue with strict CRC checks.
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     max_polls  Max poll iterations waiting on an in-flight async transfer.
 * @return        HAL_OK on success, HAL_ERR_PARAM, HAL_ERR_TIMEOUT, or HAL_ERR_HW.
 */
Hal_Status_t TLE956x_FlushSync(TLE956x_Drv_t *p_drv, uint32_t max_polls)
{
    return TLE956x_FlushSyncInternal(p_drv, max_polls, 0U);
}

/**
 * @brief  Bounded synchronous drain ignoring pre-recovery CRC mismatches.
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     max_polls  Max poll iterations waiting on an in-flight async transfer.
 * @return        HAL_OK on success, HAL_ERR_PARAM, HAL_ERR_TIMEOUT, or SPI error.
 */
Hal_Status_t TLE956x_FlushSyncIgnoreCrc(TLE956x_Drv_t *p_drv, uint32_t max_polls)
{
    return TLE956x_FlushSyncInternal(p_drv, max_polls, 1U);
}

/**
 * @brief  Queue and synchronously flush a single 16-bit register readback.
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     addr       7-bit TLE956x register address.
 * @param[out]    p_val_out  Receives the 16-bit register value decoded from MISO [2:1].
 * @param[in]     max_polls  Max poll iterations passed to TLE956x_FlushSync().
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL pointer, or transport error.
 */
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

/**
 * @brief  Enqueue a normal-priority 16-bit register write at the back of the FIFO.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     addr   7-bit register address.
 * @param[in]     val    16-bit register value.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_QueueWriteReg(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t val)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = addr;
    cmd.op   = (uint8_t)TLE956X_CMD_WRITE;
    cmd.data = val;
    return TLE956x_QueuePush(p_drv, &cmd, 0U);
}

/**
 * @brief  Enqueue an urgent-priority 16-bit register write at the front of the FIFO.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     addr   7-bit register address.
 * @param[in]     val    16-bit register value.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_QueueWriteRegUrgent(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t val)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = addr;
    cmd.op   = (uint8_t)TLE956X_CMD_WRITE;
    cmd.data = val;
    return TLE956x_QueuePush(p_drv, &cmd, 1U);
}

/**
 * @brief  Enqueue a normal-priority 16-bit register read at the back of the FIFO.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     addr   7-bit register address.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_QueueReadReg(TLE956x_Drv_t *p_drv, uint8_t addr)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = addr;
    cmd.op   = (uint8_t)TLE956X_CMD_READ;
    cmd.data = 0x0000U;
    return TLE956x_QueuePush(p_drv, &cmd, 0U);
}

/**
 * @brief  Enqueue a status-register clear write (0 bits clear latched status flags).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     addr        7-bit status register address.
 * @param[in]     clear_mask  16-bit clear mask (0x0000 clears all latched flags).
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_QueueClearStatus(TLE956x_Drv_t *p_drv, uint8_t addr, uint16_t clear_mask)
{
    TLE956x_Cmd_t cmd;
    cmd.addr = addr;
    cmd.op   = (uint8_t)TLE956X_CMD_CLEAR;
    cmd.data = clear_mask;
    return TLE956x_QueuePush(p_drv, &cmd, 0U);
}

/**
 * @brief  Enqueue the static CRC enable/disable recovery frame.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure WD_CTRL (0x03) mode, period, and bus-wake enable with even
 *         parity in bit 15, and enqueue at urgent priority.
 * @param[in,out] p_drv            Pointer to driver instance context.
 * @param[in]     mode             Timeout or window watchdog mode.
 * @param[in]     period           Watchdog timer period enumeration.
 * @param[in]     en_after_bus_wk  Non-zero to enable watchdog after CAN/LIN wake.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Re-apply even parity to the shadowed WD_CTRL word and enqueue an
 *         urgent write to service the SBC watchdog.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ServeWatchdog(TLE956x_Drv_t *p_drv)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.wd_ctrl.reg = TLE956x_ApplyWdParity(p_drv->shadow.wd_ctrl.reg);
    return TLE956x_QueueWriteRegUrgent(p_drv, TLE956X_REG_WD_CTRL, p_drv->shadow.wd_ctrl.reg);
}

/**
 * @brief  Transition the SBC operating mode in M_S_CTRL (0x01) and reset
 *         control-register shadows automatically on TLE956X_MODE_SOFT_RESET.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     mode   Target operating mode.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Write the M_S_CTRL (0x01) supply supervision register.
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     ms_ctrl_val  16-bit M_S_CTRL register value.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigSupply(TLE956x_Drv_t *p_drv, uint16_t ms_ctrl_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.m_s_ctrl.reg = ms_ctrl_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_M_S_CTRL, ms_ctrl_val);
}

/**
 * @brief  Write the HW_CTRL (0x02) hardware control register.
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     hw_ctrl_val  16-bit HW_CTRL register value.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigHwCtrl(TLE956x_Drv_t *p_drv, uint16_t hw_ctrl_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.hw_ctrl.reg = hw_ctrl_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HW_CTRL, hw_ctrl_val);
}

/**
 * @brief  Configure GENCTRL (0x10) charge pump, adaptive gate control, FET
 *         gate-threshold level, and BDRV internal clock frequency.
 * @param[in,out] p_drv             Pointer to driver instance context.
 * @param[in]     cp_en             Non-zero to enable the charge pump.
 * @param[in]     agc_mode          Adaptive gate control operating mode.
 * @param[in]     normal_level_fet  Non-zero for normal-level FETs, 0 for logic-level.
 * @param[in]     freq_37mhz        Non-zero for 37.5 MHz BDRV clock, 0 for 18.75 MHz.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure CSA (0x11) gain, direction, load cap, overcurrent trip,
 *         and 3-PWM/6-PWM input mode in one batched SPI write.
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     csa_en       Non-zero to enable CSA, 0 to set CSA_OFF.
 * @param[in]     gain         CSA gain code (10, 20, 40, or 60 V/V).
 * @param[in]     dir          Unidirectional or bidirectional sensing mode.
 * @param[in]     cap          CSO output capacitance compensation setting.
 * @param[in]     oc_th        Hardware overcurrent threshold level.
 * @param[in]     oc_filt      Hardware overcurrent filter time.
 * @param[in]     oc_shutdown  Non-zero to enable bridge shutdown on CSA OC.
 * @param[in]     use_6pwm     Non-zero for 6-PWM mode, 0 for 3-PWM mode.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Update only the PWM_NB (3-PWM vs 6-PWM) bit in CSA (0x11).
 * @param[in,out] p_drv     Pointer to driver instance context.
 * @param[in]     use_6pwm  Non-zero for 6-PWM inputs, 0 for 3-PWM inputs.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure uniform HS and LS VDS overvoltage thresholds, VDS filter
 *         time, and deep adaptive gate control across all 3 half-bridges.
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     hs_th       High-side VDS threshold applied to HB1..HB3.
 * @param[in]     ls_th       Low-side VDS threshold applied to HB1..HB3.
 * @param[in]     filt_time   VDS comparator filter duration (TFVDS).
 * @param[in]     deep_adapt  Non-zero to enable deep adaptive gate control.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure active charge/discharge (bank 0..2) and freewheeling
 *         (bank 4..6) gate currents for one half-bridge via HB_ICHG (0x18).
 * @param[in,out] p_drv          Pointer to driver instance context.
 * @param[in]     phase_idx      Half-bridge index (0..2).
 * @param[in]     act_chg_step   6-bit active charge current step (0..63).
 * @param[in]     act_dchg_step  6-bit active discharge current step (0..63).
 * @param[in]     fw_step        6-bit freewheeling current step (0..63).
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid args, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure cross-current protection (tCCP) and VDS blanking (tBLANK)
 *         for one half-bridge via banked CCP_BLK (0x14).
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     phase_idx    Half-bridge index (0..2).
 * @param[in]     is_fw        Non-zero for freewheeling bank (4..6), 0 for active (0..2).
 * @param[in]     tblank_step  4-bit blanking time step (0..15).
 * @param[in]     tccp_step    4-bit cross-current protection step (0..15).
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid args, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure turn-on and turn-off switching delays for one half-bridge
 *         via banked TDON_HB_CTRL (0x1B) and TDOFF_HB_CTRL (0x1C).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     phase_idx   Half-bridge index (0..2).
 * @param[in]     tdon_step   6-bit turn-on delay step (0..63).
 * @param[in]     tdoff_step  6-bit turn-off delay step (0..63).
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid args, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure initial pre-charge/pre-discharge currents (HB_PCHG_INIT)
 *         and durations (banked TPRECHG) for one half-bridge.
 * @param[in,out] p_drv            Pointer to driver instance context.
 * @param[in]     phase_idx        Half-bridge index (0..2).
 * @param[in]     init_pchg_step   6-bit initial pre-charge current step (0..63).
 * @param[in]     init_pdchg_step  6-bit initial pre-discharge current step (0..63).
 * @param[in]     tpchg_step       3-bit pre-charge duration step (0..7).
 * @param[in]     tpdchg_step      3-bit pre-discharge duration step (0..7).
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid args, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Atomically update all 3 half-bridge mode nibbles in HBMODE (0x15).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     hbmode_val  16-bit HBMODE register value.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_SetAllHbMode(TLE956x_Drv_t *p_drv, uint16_t hbmode_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.hbmode.reg = hbmode_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_HBMODE, hbmode_val);
}

/**
 * @brief  Update the 4-bit control nibble for a single half-bridge in HBMODE (0x15).
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     phase_idx  Half-bridge index (0..2).
 * @param[in]     mode       Target half-bridge mode enumeration.
 * @param[in]     afw_en     Non-zero to enable active freewheeling.
 * @param[in]     pwm_en     Non-zero to enable external PWM control.
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid args, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Execute the glitch-free two-step HBMODE sequence to safely enable
 *         (0x0333 -> 0x0BBB + fault clear) or urgently disable (0x0333 -> 0x0222)
 *         the 3-phase bridge power stage.
 * @param[in,out] p_drv   Pointer to driver instance context.
 * @param[in]     enable  Non-zero to enable bridge, 0 for urgent safe-off.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure slam braking, parking brake, and overvoltage braking in BRAKE (0x1D).
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     slam_en      Non-zero to enable slam braking.
 * @param[in]     park_brk_en  Non-zero to enable parking brake mode.
 * @param[in]     ov_brk_en    Non-zero to enable overvoltage automatic braking.
 * @param[in]     ov_brk_th    3-bit overvoltage braking threshold code (0..7).
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure the 3 auxiliary high-side switch sources in HS_CTRL (0x08).
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     hs1    Configuration for high-side switch 1.
 * @param[in]     hs2    Configuration for high-side switch 2.
 * @param[in]     hs3    Configuration for high-side switch 3.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Write the high-side switch shutdown mask register SW_SD_CTRL (0x07).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     sw_sd_ctrl  16-bit SW_SD_CTRL register value.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigHsShutdown(TLE956x_Drv_t *p_drv, uint16_t sw_sd_ctrl)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.sw_sd_ctrl = sw_sd_ctrl;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_SW_SD_CTRL, sw_sd_ctrl);
}

/**
 * @brief  Configure one of the 4 internal PWM generators via banked PWM_CTRL (0x0A).
 * @param[in,out] p_drv       Pointer to driver instance context.
 * @param[in]     pwm_ch_idx  PWM channel index (0..3 for PWM1..PWM4).
 * @param[in]     freq_200hz  Non-zero for 200 Hz frequency, 0 for 100 Hz.
 * @param[in]     duty_10bit  10-bit duty cycle count (0..1023).
 * @return        HAL_OK on success, HAL_ERR_PARAM on invalid args, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Write the internal timer configuration register TIMER_CTRL (0x06).
 * @param[in,out] p_drv           Pointer to driver instance context.
 * @param[in]     timer_ctrl_val  16-bit TIMER_CTRL register value.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
Hal_Status_t TLE956x_ConfigTimers(TLE956x_Drv_t *p_drv, uint16_t timer_ctrl_val)
{
    if (p_drv == NULL)
    {
        return HAL_ERR_PARAM;
    }
    p_drv->shadow.timer_ctrl = timer_ctrl_val;
    return TLE956x_QueueWriteReg(p_drv, TLE956X_REG_TIMER_CTRL, timer_ctrl_val);
}

/**
 * @brief  Configure wake-up input WK4 (bank 3) or WK5 (bank 4, TLE9563 only) in WK_CTRL (0x05).
 * @param[in,out] p_drv   Pointer to driver instance context.
 * @param[in]     is_wk5  Non-zero for WK5 (TLE9563 only), 0 for WK4.
 * @param[in]     en      Wake enable / cyclic-sense mode.
 * @param[in]     filt    Wake debounce filter selection.
 * @param[in]     pupd    Pull-up / pull-down mode (applied to WK4 only).
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL or WK5 on TLE9564, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Write the interrupt mask register INT_MASK (0x09).
 * @param[in,out] p_drv         Pointer to driver instance context.
 * @param[in]     int_mask_val  16-bit INT_MASK register value.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Set the CAN transceiver operating mode in BUS_CTRL (0x04) (TLE9563 only).
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     mode   Target CAN transceiver mode.
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564 variant, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Program CAN Selective Wake (SWK) identifier and acceptance mask
 *         registers (0x32..0x35) (TLE9563 only).
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     can_id     11-bit standard or 29-bit extended CAN ID.
 * @param[in]     id_mask    Acceptance mask bits aligned with can_id.
 * @param[in]     is_ext_id  Non-zero for 29-bit extended ID, 0 for 11-bit standard.
 * @param[in]     is_rtr     Non-zero to match RTR frames.
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Program CAN Selective Wake (SWK) wake-up frame payload bytes and DLC
 *         registers (0x36..0x3A) (TLE9563 only).
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     dlc    4-bit Data Length Code (0..8).
 * @param[in]     data   8-byte wake-up frame data pattern.
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure CAN-FD tolerance and dominant glitch filter in
 *         SWK_CAN_FD_CTRL (0x3B) (TLE9563 only).
 * @param[in,out] p_drv        Pointer to driver instance context.
 * @param[in]     fd_tolerant  Non-zero to enable CAN-FD tolerance.
 * @param[in]     dom_filt     3-bit dominant glitch filter code (0..7).
 * @param[in]     err_cnt_en   Non-zero to enable SWK frame error counter.
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Set or clear the SWK configuration-valid bit (CFG_VAL) in SWK_CTRL (0x30).
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @param[in]     valid  Non-zero to mark SWK configuration valid, 0 to clear.
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL or TLE9564, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Configure the LIN 2.2 transceiver mode, slope, flash mode, and TXD
 *         dominant timeout in BUS_CTRL (0x04) (TLE9564 only).
 * @param[in,out] p_drv           Pointer to driver instance context.
 * @param[in]     mode            Target LIN operating mode.
 * @param[in]     slope           Normal 20 kBaud or SAE J2602 10.4 kBaud slope.
 * @param[in]     flash_mode      Non-zero for 115 kBaud flash programming mode.
 * @param[in]     txd_timeout_en  Non-zero to enable TXDLIN dominant timeout.
 * @return        HAL_OK on success, HAL_ERR_PARAM on NULL or non-LIN, HAL_ERR_BUSY if full.
 */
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

/**
 * @brief  Extract the 2-bit LIN_FAIL status code from shadowed BUS_STAT (0x43).
 * @param[in]  p_drv  Pointer to driver instance context.
 * @return     Decoded TLE956x_LinFail_t value, or TLE956X_LIN_FAIL_NONE if invalid/non-LIN.
 */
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

/**
 * @brief  Return whether the LIN bus triggered the last wake-up in WK_STAT (0x44).
 * @param[in]  p_drv  Pointer to driver instance context.
 * @return     1U if WK_STAT.LIN_WU is set on a TLE9564, 0U otherwise.
 */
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

/**
 * @brief  Configure the background round-robin status polling bitmask.
 * @param[in,out] p_drv      Pointer to driver instance context.
 * @param[in]     poll_mask  Bitmask of TLE956X_POLL_* bits.
 */
void TLE956x_SetStatusPollMask(TLE956x_Drv_t *p_drv, uint32_t poll_mask)
{
    if (p_drv != NULL)
    {
        p_drv->poll_mask = poll_mask;
    }
}

/**
 * @brief  Populate a decoded diagnostic snapshot from the driver's RAM shadow
 *         and SPI transport/queue telemetry counters.
 * @param[in]  p_drv  Pointer to driver instance context.
 * @param[out] p_out  Destination diagnostic snapshot structure.
 * @return     HAL_OK on success, HAL_ERR_PARAM if either pointer is NULL.
 */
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

/**
 * @brief  Enqueue clear writes (0x0000) for DSOV, SUP_STAT, THERM_STAT, and DEV_STAT.
 * @param[in,out] p_drv  Pointer to driver instance context.
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if FIFO full.
 */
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
