/**
 * @file    Core/Ctn/Ctn.c
 * @brief   Sensorless 6-step commutation, BEMF XOR zero-crossing tracker, and
 *          Q15 phase-advance CPU-tick countdown engine implementation.
 */

#include "Ctn.h"
#include "../Math/Q15.h"
#include "../../Cfg/Motor_Cfg.h"
#include "../../Interfaces/hal_gpio.h"
#include "../../Interfaces/hal_irq.h"
#include "../../Interfaces/hal_pwm.h"
#include "../../Interfaces/hal_tmr.h"
#include <stddef.h>

/* --------------------------------------------------------------------------
 * 6-step trapezoidal commutation table (sector 0..5)
 *   Sector 0: A+, B- (C floating)
 *   Sector 1: A+, C- (B floating)
 *   Sector 2: B+, C- (A floating)
 *   Sector 3: B+, A- (C floating)
 *   Sector 4: C+, A- (B floating)
 *   Sector 5: C+, B- (A floating)
 * -------------------------------------------------------------------------- */
typedef struct
{
    Hal_PwmPhase_t hs;   /* High-side PWM phase */
    Hal_PwmPhase_t ls;   /* Low-side return phase */
    Hal_PwmPhase_t off;  /* Floating phase (BEMF sensed here) */
} Ctn_SectorEntry_t;

static const Ctn_SectorEntry_t k_Ctn_SectorTable[6] =
{
    /* sector 0 */ { HAL_PWM_PHASE_A, HAL_PWM_PHASE_B, HAL_PWM_PHASE_C },
    /* sector 1 */ { HAL_PWM_PHASE_A, HAL_PWM_PHASE_C, HAL_PWM_PHASE_B },
    /* sector 2 */ { HAL_PWM_PHASE_B, HAL_PWM_PHASE_C, HAL_PWM_PHASE_A },
    /* sector 3 */ { HAL_PWM_PHASE_B, HAL_PWM_PHASE_A, HAL_PWM_PHASE_C },
    /* sector 4 */ { HAL_PWM_PHASE_C, HAL_PWM_PHASE_A, HAL_PWM_PHASE_B },
    /* sector 5 */ { HAL_PWM_PHASE_C, HAL_PWM_PHASE_B, HAL_PWM_PHASE_A }
};

/* --------------------------------------------------------------------------
 * Private helpers
 * -------------------------------------------------------------------------- */

static void Ctn_ApplySector(uint8_t sector, uint16_t duty_permille)
{
    const Ctn_SectorEntry_t *p_e;

    if (sector >= 6U)
    {
        return;
    }
    if (duty_permille > HAL_PWM_DUTY_MAX)
    {
        duty_permille = HAL_PWM_DUTY_MAX;
    }

    p_e = &k_Ctn_SectorTable[sector];

    /* 6-step trapezoidal half-bridge pattern:
     *  1. Floating phase -> HAL_HB_FLOAT (HS OFF, LS OFF — BEMF sensed here)
     *  2. Return phase   -> HAL_HB_LOW   (HS OFF, LS ON continuously to GND)
     *  3. Active phase   -> HAL_HB_PWM   (HS = duty, LS = inverted duty + dead-time) */
    Hal_Pwm_SetHalfBridge(p_e->off, HAL_HB_FLOAT, 0U);
    Hal_Pwm_SetHalfBridge(p_e->ls,  HAL_HB_LOW,   0U);
    Hal_Pwm_SetHalfBridge(p_e->hs,  HAL_HB_PWM,   duty_permille);
}

static uint16_t Ctn_ComputeRpmFromTicks(uint32_t sector_ticks)
{
    uint32_t tick_hz;
    uint64_t denom;
    uint64_t rpm64;

    if (sector_ticks == 0U)
    {
        return 0U;
    }

    tick_hz = Hal_Tmr_GetTickFreqHz();
    if (tick_hz == 0U)
    {
        return 0U;
    }

    /* RPM = (60 * tick_hz) / (sector_ticks * pole_pairs * 6)
     *     = (10 * tick_hz) / (sector_ticks * pole_pairs)       */
    denom = (uint64_t)sector_ticks * (uint64_t)MOTOR_CFG_POLE_PAIRS;
    if (denom == 0ULL)
    {
        return 0U;
    }

    rpm64 = (10ULL * (uint64_t)tick_hz) / denom;
    if (rpm64 > 0xFFFFULL)
    {
        rpm64 = 0xFFFFULL;
    }
    return (uint16_t)rpm64;
}

static void Ctn_AdvanceSectorAndApply(Ctn_t *p_ctx)
{
    uint8_t next_sector;

    if (p_ctx->direction == CTN_DIR_REVERSE)
    {
        next_sector = (uint8_t)((p_ctx->sector + 5U) % 6U);
    }
    else
    {
        next_sector = (uint8_t)((p_ctx->sector + 1U) % 6U);
    }

    p_ctx->sector          = next_sector;
    p_ctx->last_comm_ticks = Hal_Tmr_GetTicks();
    Ctn_ApplySector(next_sector, p_ctx->duty);
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */

Hal_Status_t Ctn_Init(Ctn_t *p_ctx,
                      const Sense_t *p_sense,
                      int32_t oc_thresh_mA,
                      Ctn_FaultCb_t fault_cb,
                      void *p_fault_ctx)
{
    if ((p_ctx == NULL) || (p_sense == NULL))
    {
        return HAL_ERR_PARAM;
    }

    p_ctx->p_sense              = p_sense;
    p_ctx->fault_cb             = fault_cb;
    p_ctx->p_fault_ctx          = p_fault_ctx;
    p_ctx->oc_thresh_mA         = oc_thresh_mA;

    p_ctx->sector               = 0U;
    p_ctx->duty                 = 0U;
    p_ctx->speed_rpm            = 0U;
    p_ctx->current_mA           = 0;
    p_ctx->vbus_mV              = 0U;
    p_ctx->direction            = CTN_DIR_FORWARD;

    p_ctx->closed_loop_en       = 0U;
    p_ctx->zc_monitor_en        = 0U;
    p_ctx->expected_edge        = HAL_GPIO_EDGE_RISING;
    p_ctx->edge_locked          = 0U;
    p_ctx->prev_comp_code       = 0U;

    p_ctx->phase_adv_deg_x10    = MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10;
    p_ctx->delay_frac_q15       = Q15_CommDelayFracFromAdvDegX10(MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10);

    p_ctx->last_zc_ticks        = 0U;
    p_ctx->last_zc_us           = 0U;
    p_ctx->last_comm_ticks      = 0U;
    p_ctx->sector_period_ticks  = 0U;
    p_ctx->last_countdown_ticks = 0U;
    p_ctx->valid_zc_count       = 0U;
    p_ctx->zc_seen_flag         = 0U;

    p_ctx->ipd_capture_en       = 0U;
    p_ctx->ipd_peak_mA          = 0;

    return HAL_OK;
}

void Ctn_GetMeasurements(const Ctn_t *p_ctx, Ctn_Measurements_t *p_out)
{
    Hal_IrqState_t irq_state;

    if ((p_ctx == NULL) || (p_out == NULL))
    {
        return;
    }

    irq_state = Hal_Irq_EnterCritical();
    p_out->current_mA           = p_ctx->current_mA;
    p_out->vbus_mV              = p_ctx->vbus_mV;
    p_out->speed_rpm            = p_ctx->speed_rpm;
    p_out->sector               = p_ctx->sector;
    p_out->direction            = p_ctx->direction;
    p_out->sector_period_ticks  = p_ctx->sector_period_ticks;
    p_out->last_countdown_ticks = p_ctx->last_countdown_ticks;
    p_out->valid_zc_count       = p_ctx->valid_zc_count;
    Hal_Irq_ExitCritical(irq_state);
}

void Ctn_SetDuty(Ctn_t *p_ctx, uint16_t duty_permille)
{
    Hal_IrqState_t irq_state;
    uint8_t active_sector;
    uint8_t cl_en;

    if (p_ctx == NULL)
    {
        return;
    }
    if (duty_permille > HAL_PWM_DUTY_MAX)
    {
        duty_permille = HAL_PWM_DUTY_MAX;
    }

    irq_state = Hal_Irq_EnterCritical();
    p_ctx->duty   = duty_permille;
    active_sector = p_ctx->sector;
    cl_en         = p_ctx->closed_loop_en;
    Hal_Irq_ExitCritical(irq_state);

    if ((cl_en != 0U) && (active_sector < 6U))
    {
        Hal_Pwm_SetHalfBridge(k_Ctn_SectorTable[active_sector].hs,
                              HAL_HB_PWM,
                              duty_permille);
    }
}

void Ctn_SetDirection(Ctn_t *p_ctx, Ctn_Direction_t dir)
{
    Hal_IrqState_t irq_state;

    if ((p_ctx == NULL) || (dir == CTN_DIR_UNKNOWN))
    {
        return;
    }

    irq_state = Hal_Irq_EnterCritical();
    p_ctx->direction = dir;
    Hal_Irq_ExitCritical(irq_state);
}

void Ctn_SetPhaseAdvanceDegX10(Ctn_t *p_ctx, uint16_t deg_x10)
{
    Hal_IrqState_t irq_state;
    int32_t frac_q15;

    if (p_ctx == NULL)
    {
        return;
    }
    if (deg_x10 > MOTOR_CFG_PHASE_ADV_MAX_DEG_X10)
    {
        deg_x10 = MOTOR_CFG_PHASE_ADV_MAX_DEG_X10;
    }

    frac_q15 = Q15_CommDelayFracFromAdvDegX10(deg_x10);

    irq_state = Hal_Irq_EnterCritical();
    p_ctx->phase_adv_deg_x10 = deg_x10;
    p_ctx->delay_frac_q15    = frac_q15;
    Hal_Irq_ExitCritical(irq_state);
}

uint16_t Ctn_GetPhaseAdvanceDegX10(const Ctn_t *p_ctx)
{
    if (p_ctx == NULL)
    {
        return 0U;
    }
    return p_ctx->phase_adv_deg_x10;
}

void Ctn_SetZcMonitoring(Ctn_t *p_ctx, uint8_t enabled)
{
    Hal_IrqState_t irq_state;

    if (p_ctx == NULL)
    {
        return;
    }

    irq_state = Hal_Irq_EnterCritical();
    p_ctx->zc_monitor_en = (enabled != 0U) ? 1U : 0U;
    Hal_Irq_ExitCritical(irq_state);

    if (enabled != 0U)
    {
        Hal_Gpio_EnableZcIrq(HAL_PIN_BEMF_XOR);
    }
    else
    {
        Hal_Gpio_DisableZcIrq(HAL_PIN_BEMF_XOR);
    }
}

/* 3-pin BEMF comparator code (cA<<2 | cB<<1 | cC) lookup tables:
 *   - ZcSector:   the sector whose floating phase JUST crossed zero at this ZC
 *                 (will advance +1/-1 after the (30 deg - phaseAdvance) delay).
 *   - NextSector: the upcoming sector after that ZC has passed (used once on
 *                 open-loop -> closed-loop handoff to align phase immediately). */
static const uint8_t k_Ctn_CompToZcSectorFwd[8] =
{
    0xFFU, 4U, 2U, 3U, 0U, 5U, 1U, 0xFFU
};
static const uint8_t k_Ctn_CompToNextSectorFwd[8] =
{
    0xFFU, 5U, 3U, 4U, 1U, 0U, 2U, 0xFFU
};
static const uint8_t k_Ctn_CompToZcSectorRev[8] =
{
    0xFFU, 5U, 3U, 4U, 1U, 0U, 2U, 0xFFU
};
static const uint8_t k_Ctn_CompToNextSectorRev[8] =
{
    0xFFU, 4U, 2U, 3U, 0U, 5U, 1U, 0xFFU
};
/* Expected next 3-pin comparator code along valid FWD (4->6->2->3->1->5->4)
 * and REV (6->4->5->1->3->2->6) sequences — rejects wrong-direction ZCs. */
static const uint8_t k_Ctn_NextCodeFwd[8] =
{
    0xFFU, 5U, 3U, 1U, 6U, 4U, 2U, 0xFFU
};
static const uint8_t k_Ctn_NextCodeRev[8] =
{
    0xFFU, 3U, 6U, 2U, 5U, 1U, 4U, 0xFFU
};

static uint8_t Ctn_ReadCompCode3Pin(void)
{
    uint8_t ca = Hal_Gpio_Read(HAL_PIN_BEMF_COMP_A) & 0x01U;
    uint8_t cb = Hal_Gpio_Read(HAL_PIN_BEMF_COMP_B) & 0x01U;
    uint8_t cc = Hal_Gpio_Read(HAL_PIN_BEMF_COMP_C) & 0x01U;
    return (uint8_t)((ca << 2U) | (cb << 1U) | cc);
}

void Ctn_SetClosedLoop(Ctn_t *p_ctx, uint8_t enabled)
{
    Hal_IrqState_t irq_state;
    uint8_t        synced_sector = 0xFFU;
    uint16_t       active_duty   = 0U;

    if (p_ctx == NULL)
    {
        return;
    }

    if (enabled == 0U)
    {
        Hal_Tmr_StopCommCountdown();
    }
    else if (Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN)
    {
        uint8_t code = Ctn_ReadCompCode3Pin();
        synced_sector = (p_ctx->direction == CTN_DIR_REVERSE)
                      ? k_Ctn_CompToNextSectorRev[code]
                      : k_Ctn_CompToNextSectorFwd[code];
    }

    irq_state = Hal_Irq_EnterCritical();
    p_ctx->closed_loop_en = (enabled != 0U) ? 1U : 0U;
    if (enabled != 0U)
    {
        p_ctx->last_zc_us   = Hal_Tmr_GetUs();
        p_ctx->zc_seen_flag = 0U;
        if (synced_sector < 6U)
        {
            p_ctx->sector = synced_sector;
            active_duty   = p_ctx->duty;
        }
    }
    Hal_Irq_ExitCritical(irq_state);

    if ((enabled != 0U) && (synced_sector < 6U))
    {
        Ctn_ApplySector(synced_sector, active_duty);
    }
}

void Ctn_ResetZcTracker(Ctn_t *p_ctx, uint32_t initial_dwell_us)
{
    Hal_IrqState_t irq_state;
    uint32_t tick_hz;
    uint32_t init_ticks;

    if (p_ctx == NULL)
    {
        return;
    }

    tick_hz    = Hal_Tmr_GetTickFreqHz();
    init_ticks = (uint32_t)(((uint64_t)initial_dwell_us * (uint64_t)tick_hz) / 1000000ULL);

    irq_state = Hal_Irq_EnterCritical();
    p_ctx->edge_locked          = 0U;
    p_ctx->expected_edge        = HAL_GPIO_EDGE_RISING;
    p_ctx->prev_comp_code       = 0U;
    p_ctx->last_zc_ticks        = 0U;
    p_ctx->last_zc_us           = Hal_Tmr_GetUs();
    p_ctx->last_comm_ticks      = 0U;
    p_ctx->sector_period_ticks  = init_ticks;
    p_ctx->last_countdown_ticks = 0U;
    p_ctx->valid_zc_count       = 0U;
    p_ctx->zc_seen_flag         = 0U;
    p_ctx->speed_rpm            = 0U;
    Hal_Irq_ExitCritical(irq_state);
}

uint8_t Ctn_ConsumeZcSeen(Ctn_t *p_ctx)
{
    Hal_IrqState_t irq_state;
    uint8_t seen;

    if (p_ctx == NULL)
    {
        return 0U;
    }

    irq_state = Hal_Irq_EnterCritical();
    seen                = p_ctx->zc_seen_flag;
    p_ctx->zc_seen_flag = 0U;
    Hal_Irq_ExitCritical(irq_state);
    return seen;
}

uint32_t Ctn_GetLastZcUs(const Ctn_t *p_ctx)
{
    Hal_IrqState_t irq_state;
    uint32_t ts;

    if (p_ctx == NULL)
    {
        return 0U;
    }

    irq_state = Hal_Irq_EnterCritical();
    ts = p_ctx->last_zc_us;
    Hal_Irq_ExitCritical(irq_state);
    return ts;
}

void Ctn_ForceSector(Ctn_t *p_ctx, uint8_t sector, uint16_t duty_permille)
{
    if ((p_ctx == NULL) || (sector >= 6U))
    {
        return;
    }
    if (duty_permille > HAL_PWM_DUTY_MAX)
    {
        duty_permille = HAL_PWM_DUTY_MAX;
    }

    p_ctx->sector          = sector;
    p_ctx->duty            = duty_permille;
    p_ctx->last_comm_ticks = Hal_Tmr_GetTicks();
    Ctn_ApplySector(sector, duty_permille);
}

void Ctn_IpdStartCapture(Ctn_t *p_ctx)
{
    Hal_IrqState_t irq_state;

    if (p_ctx == NULL)
    {
        return;
    }

    irq_state = Hal_Irq_EnterCritical();
    p_ctx->ipd_peak_mA    = 0;
    p_ctx->ipd_capture_en = 1U;
    Hal_Irq_ExitCritical(irq_state);
}

int32_t Ctn_IpdStopAndGetPeak_mA(Ctn_t *p_ctx)
{
    Hal_IrqState_t irq_state;
    int32_t peak;

    if (p_ctx == NULL)
    {
        return 0;
    }

    irq_state = Hal_Irq_EnterCritical();
    p_ctx->ipd_capture_en = 0U;
    peak                  = p_ctx->ipd_peak_mA;
    Hal_Irq_ExitCritical(irq_state);
    return peak;
}

/* --------------------------------------------------------------------------
 * Event-Driven ISR Callbacks
 * -------------------------------------------------------------------------- */

void Ctn_OnAdcCompleteIsr(uint16_t raw_current,
                          uint16_t raw_vbus,
                          void *p_user_ctx)
{
    Ctn_t   *p_ctx = (Ctn_t *)p_user_ctx;
    int32_t  current_mA;
    int32_t  abs_i_mA;
    uint32_t vbus_mV;

    if (p_ctx == NULL)
    {
        return;
    }

    /* 1. Convert already-completed ADC samples (zero spin-wait in ISR). */
    current_mA        = Sense_RawToCurrent_mA(p_ctx->p_sense, raw_current);
    vbus_mV           = Sense_RawToVbus_mV(p_ctx->p_sense, raw_vbus);
    p_ctx->current_mA = current_mA;
    p_ctx->vbus_mV    = vbus_mV;

    abs_i_mA = (current_mA >= 0) ? current_mA : -current_mA;

    /* 2. Capture peak absolute current during Inductance Sense (IPD). */
    if ((p_ctx->ipd_capture_en != 0U) && (abs_i_mA > p_ctx->ipd_peak_mA))
    {
        p_ctx->ipd_peak_mA = abs_i_mA;
    }

    /* 3. Fast sub-cycle overcurrent trip. */
    if ((p_ctx->oc_thresh_mA > 0) && (abs_i_mA > p_ctx->oc_thresh_mA))
    {
        Hal_Tmr_StopCommCountdown();
        Hal_Pwm_AllOff();
        p_ctx->closed_loop_en = 0U;
        if (p_ctx->fault_cb != NULL)
        {
            p_ctx->fault_cb(MTR_FAULT_OVERCURRENT, p_ctx->p_fault_ctx);
        }
    }
}

void Ctn_OnBemfZcIsr(Hal_Gpio_Edge_t edge,
                     uint32_t timestamp_ticks,
                     void *p_user_ctx)
{
    Ctn_t   *p_ctx = (Ctn_t *)p_user_ctx;
    uint32_t tick_hz;
    uint32_t min_blank_ticks;
    uint32_t frac_blank_ticks;
    uint32_t blank_ticks;
    uint32_t delta_ticks;
    uint32_t countdown_ticks;

    if ((p_ctx == NULL) || (p_ctx->zc_monitor_en == 0U))
    {
        return;
    }

    /* 1. Demagnetization blanking window after the previous commutation.
     *    In open-loop (closed_loop_en == 0), use the fixed minimum blanking
     *    window so a stale/slow initial period cannot mask fast ramp ZCs.
     *    In closed-loop, cap proportional blanking at 300 us (physical
     *    inductive demag L*I/V < 150 us) so rapid acceleration from low RPM
     *    cannot be blinded by a stale slow sector period. */
    if (p_ctx->last_comm_ticks != 0U)
    {
        uint32_t max_blank_ticks;
        tick_hz          = Hal_Tmr_GetTickFreqHz();
        min_blank_ticks  = (uint32_t)(((uint64_t)MOTOR_CFG_ZC_BLANKING_MIN_US *
                                       (uint64_t)tick_hz) / 1000000ULL);
        max_blank_ticks  = (uint32_t)((300ULL * (uint64_t)tick_hz) / 1000000ULL);
        if (p_ctx->closed_loop_en != 0U)
        {
            frac_blank_ticks = Q15_MulU32(p_ctx->sector_period_ticks,
                                          MOTOR_CFG_ZC_BLANKING_FRAC_Q15);
            blank_ticks      = (frac_blank_ticks > min_blank_ticks)
                             ? frac_blank_ticks : min_blank_ticks;
            if (blank_ticks > max_blank_ticks)
            {
                blank_ticks = max_blank_ticks;
            }
        }
        else
        {
            blank_ticks = min_blank_ticks;
        }

        if ((timestamp_ticks - p_ctx->last_comm_ticks) < blank_ticks)
        {
            Hal_Gpio_RejectZcEdge();
            return; /* Ignore flyback demagnetization glitch */
        }
    }

    /* 2. Validate alternating rising/falling XOR square-wave polarity and
     *    (in 3-pin SW_XOR mode) confirm the 3-bit code advanced in the
     *    commanded direction so residual wrong-way momentum can never hand off
     *    or corrupt closed-loop sector tracking. */
    {
        uint8_t step_exact = 1U;

        if (Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN)
        {
            uint8_t code = Ctn_ReadCompCode3Pin();
            if ((code == 0U) || (code >= 7U))
            {
                Hal_Gpio_RejectZcEdge();
                return;
            }
            if (p_ctx->prev_comp_code != 0U)
            {
                uint8_t exp_next = (p_ctx->direction == CTN_DIR_REVERSE)
                                 ? k_Ctn_NextCodeRev[p_ctx->prev_comp_code]
                                 : k_Ctn_NextCodeFwd[p_ctx->prev_comp_code];
                uint8_t bad_next = (p_ctx->direction == CTN_DIR_REVERSE)
                                 ? k_Ctn_NextCodeFwd[p_ctx->prev_comp_code]
                                 : k_Ctn_NextCodeRev[p_ctx->prev_comp_code];
                if (code == bad_next)
                {
                    /* Wrong-direction step: reject and reset open-loop count */
                    p_ctx->prev_comp_code = code;
                    if (p_ctx->closed_loop_en == 0U)
                    {
                        p_ctx->valid_zc_count = 0U;
                        p_ctx->last_zc_ticks  = 0U;
                        p_ctx->edge_locked    = 0U;
                    }
                    return;
                }
                if (code != exp_next)
                {
                    uint8_t exp_skip1 = (p_ctx->direction == CTN_DIR_REVERSE)
                                      ? k_Ctn_NextCodeRev[exp_next]
                                      : k_Ctn_NextCodeFwd[exp_next];
                    if (p_ctx->closed_loop_en == 0U)
                    {
                        /* Open-loop requires clean consecutive steps for handoff */
                        p_ctx->prev_comp_code = code;
                        p_ctx->valid_zc_count = 0U;
                        p_ctx->last_zc_ticks  = 0U;
                        p_ctx->edge_locked    = 0U;
                        return;
                    }
                    /* Closed-loop missed a ZC during rapid transient: resync
                     * sector/edge immediately and use half of a 2-sector (120 deg)
                     * interval so period IIR tracks rapid acceleration cleanly. */
                    step_exact = (code == exp_skip1) ? 2U : 0U;
                    p_ctx->edge_locked = 0U;
                }
            }
            p_ctx->prev_comp_code = code;
        }

        if ((p_ctx->edge_locked != 0U) && (edge != p_ctx->expected_edge))
        {
            return; /* Spurious duplicate polarity edge */
        }

        /* Lock or flip expected edge polarity for the next sector ZC. */
        p_ctx->edge_locked   = 1U;
        p_ctx->expected_edge = (edge == HAL_GPIO_EDGE_RISING)
                             ? HAL_GPIO_EDGE_FALLING
                             : HAL_GPIO_EDGE_RISING;

        /* 3. Measure 60 deg electrical sector period in CPU ticks & filter in Q15. */
        if ((p_ctx->last_zc_ticks != 0U) && (step_exact != 0U))
        {
            delta_ticks = timestamp_ticks - p_ctx->last_zc_ticks;
            if (step_exact == 2U)
            {
                delta_ticks >>= 1U;
            }
            if (delta_ticks > 0U)
            {
                if (p_ctx->sector_period_ticks == 0U)
                {
                    p_ctx->sector_period_ticks = delta_ticks;
                }
                else
                {
                    p_ctx->sector_period_ticks = Q15_IirFilterU32(
                        p_ctx->sector_period_ticks,
                        delta_ticks,
                        MOTOR_CFG_PERIOD_IIR_ALPHA_Q15);
                }
                p_ctx->speed_rpm = Ctn_ComputeRpmFromTicks(p_ctx->sector_period_ticks);
            }
        }
    }

    p_ctx->last_zc_ticks = timestamp_ticks;
    p_ctx->last_zc_us    = Hal_Tmr_GetUs();
    p_ctx->zc_seen_flag  = 1U;

    if (p_ctx->valid_zc_count < 0xFFFFU)
    {
        p_ctx->valid_zc_count++;
    }

    /* 4. Closed-loop commutation scheduling via Q15 phase-advance countdown:
     *    countdown_ticks = sector_period_ticks * ((30 deg - phaseAdvance) / 60 deg) */
    if (p_ctx->closed_loop_en != 0U)
    {
        /* In 3-pin SW_XOR mode, lock active sector directly to the comparator code
         * so post-handoff acceleration or load transients can never slip a sector.
         * In synchronous 16 kHz PWM sampling mode (62.5 us quantization), the
         * previous countdown timer may have just advanced p_ctx->sector to the
         * post-commutation sector (exp_after_comm) slightly before this ZC was
         * polled; detect that case so we never roll sector backwards (0->5->0). */
        if (Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN)
        {
            uint8_t code   = Ctn_ReadCompCode3Pin();
            uint8_t zc_sec = (p_ctx->direction == CTN_DIR_REVERSE)
                           ? k_Ctn_CompToZcSectorRev[code]
                           : k_Ctn_CompToZcSectorFwd[code];
            if (zc_sec < 6U)
            {
                uint8_t exp_after_comm = (p_ctx->direction == CTN_DIR_REVERSE)
                                       ? (uint8_t)((zc_sec + 5U) % 6U)
                                       : (uint8_t)((zc_sec + 1U) % 6U);
                if (p_ctx->sector == exp_after_comm)
                {
                    /* Already commutated into exp_after_comm ahead of quantized ZC poll */
                    Hal_Tmr_StopCommCountdown();
                    return;
                }
                if (p_ctx->sector != zc_sec)
                {
                    p_ctx->sector = zc_sec;
                    Ctn_ApplySector(zc_sec, p_ctx->duty);
                }
            }
        }

        countdown_ticks = Q15_MulU32(p_ctx->sector_period_ticks,
                                     p_ctx->delay_frac_q15);
        if (Hal_Gpio_GetBemfSampleMode() == HAL_BEMF_SAMPLE_PWM_16KHZ)
        {
            /* Subtract mean half-period (62.5 us / 2 = 31.25 us) ZC sampling
             * latency so closed-loop commutation phase stays zero-mean centered. */
            uint32_t half_pwm_ticks = Hal_Tmr_GetTickFreqHz() / 32000U;
            countdown_ticks = (countdown_ticks > half_pwm_ticks)
                            ? (countdown_ticks - half_pwm_ticks)
                            : 0U;
        }
        p_ctx->last_countdown_ticks = countdown_ticks;

        if (countdown_ticks == 0U)
        {
            /* 30.0 deg phase advance -> commutate immediately on ZC edge. */
            Ctn_AdvanceSectorAndApply(p_ctx);
        }
        else
        {
            Hal_Tmr_StartCommCountdownTicks(countdown_ticks);
        }
    }
}

void Ctn_OnCommTimerIsr(void *p_user_ctx)
{
    Ctn_t *p_ctx = (Ctn_t *)p_user_ctx;

    if ((p_ctx == NULL) || (p_ctx->closed_loop_en == 0U))
    {
        return;
    }

    Ctn_AdvanceSectorAndApply(p_ctx);
}
