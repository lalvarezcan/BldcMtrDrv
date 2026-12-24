/**
 * @file    Core/Ctn/Ctn.c
 * @brief   Sensorless 6-step commutation, BEMF XOR zero-crossing tracker, and
 *          Q15 phase-advance CPU-tick countdown engine implementation.
 */

#include "Ctn.h"
#include "Q15.h"
#include "Motor_Cfg.h"
#include "Start_Cfg.h"
#include "BemfObs_CfgData.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include "BldcMtrDrv_Hal_irq.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include <stddef.h>
#include <string.h>

static void Ctn_HandleVirtualXorEvent(Ctn_t *p_ctx,
                                      Hal_Gpio_Edge_t edge,
                                      uint32_t timestamp_ticks,
                                      uint8_t is_observer);

/**
 * @brief     Convert an open-loop 60-degree sector dwell duration (us) to electrical RPM.
 *            Quantized to multiples of 16 eRPM so BemfObs UpdateSpeed() is not triggered
 *            unnecessarily on minor dwell adjustments.
 * @param[in] dwell_us  Sector dwell duration in microseconds.
 * @return    Electrical speed in RPM (0 if dwell_us == 0).
 */
static int32_t Ctn_DwellUsToElecRpm(uint32_t dwell_us)
{
    uint32_t rpm_e;

    if (dwell_us == 0U)
    {
        return 0;
    }

    /* 1 electrical rev = 6 sectors -> f_e = 1e6 / (6 * dwell_us),
     * rpm_e = 60 * f_e = 10,000,000 / dwell_us. */
    rpm_e = 10000000UL / dwell_us;
    if (rpm_e > 60000UL)
    {
        rpm_e = 60000UL;
    }
    /* Quantize to 16 eRPM steps to minimize UpdateSpeed() calls during ramp. */
    return (int32_t)(rpm_e & ~15UL);
}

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

/**
 * @brief     Apply the 6-step trapezoidal half-bridge pattern for a given sector and duty.
 *            Sets floating leg first to avoid momentary shoot-through or short-braking.
 * @param[in] sector         Commutation sector index (0..5).
 * @param[in] duty_permille  PWM duty cycle in permille (0..1000, clamped to HAL_PWM_DUTY_MAX).
 */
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
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(p_e->off, HAL_HB_FLOAT, 0U);
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(p_e->ls,  HAL_HB_LOW,   0U);
    BldcMtrDrv_Hal_Pwm_SetHalfBridge(p_e->hs,  HAL_HB_PWM,   duty_permille);
}

/**
 * @brief     Convert a 60-degree electrical sector period in CPU ticks to mechanical RPM.
 * @param[in] sector_ticks  Measured or filtered duration of one 60-deg sector in CPU ticks.
 * @return    Estimated mechanical speed in RPM (clamped to UINT16_MAX), or 0 if invalid.
 */
static uint16_t Ctn_ComputeRpmFromTicks(uint32_t sector_ticks)
{
    uint32_t tick_hz;
    uint64_t denom;
    uint64_t rpm64;

    if (sector_ticks == 0U)
    {
        return 0U;
    }

    tick_hz = BldcMtrDrv_Hal_Tmr_GetTickFreqHz();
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

/**
 * @brief         Advance the active 6-step commutation sector by one step in the active
 *                direction, stamp last_comm_ticks, and energize the new bridge pattern.
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 */
static void Ctn_AdvanceSectorAndApply(Ctn_t *p_ctx)
{
    uint8_t next_sector;

    /* Modulo-6 wrap: +5 mod 6 is equivalent to -1 mod 6 without unsigned underflow. */
    if (p_ctx->direction == CTN_DIR_REVERSE)
    {
        next_sector = (uint8_t)((p_ctx->sector + 5U) % 6U);
    }
    else
    {
        next_sector = (uint8_t)((p_ctx->sector + 1U) % 6U);
    }

    p_ctx->sector          = next_sector;
    p_ctx->last_comm_ticks = BldcMtrDrv_Hal_Tmr_GetTicks();
    p_ctx->comm_count++;
    Ctn_ApplySector(next_sector, p_ctx->duty_out);
}

/**
 * @brief         Update commanded duty and synchronize applied duty_out with the current limiter.
 *                Equals commanded duty when the limiter is disabled; otherwise never exceeds it
 *                so the 16 kHz integral limiter controls upward ramping.
 * @param[in,out] p_ctx          Pointer to the commutation instance handle.
 * @param[in]     duty_permille  Commanded duty cycle in permille (0..1000).
 */
static void Ctn_UpdateDutyOut(Ctn_t *p_ctx, uint16_t duty_permille)
{
    p_ctx->duty = duty_permille;
    if ((p_ctx->ilim_mA <= 0) || (p_ctx->duty_out > duty_permille))
    {
        p_ctx->duty_out = duty_permille;
    }
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */

/**
 * @brief  Return the active PWM carrier frequency in Hz from the HAL, falling
 *         back to MOTOR_CFG_PWM_FREQ_HZ if the HAL has not yet been initialized.
 */
static uint32_t Ctn_GetPwmFreqHz(void)
{
    uint32_t freq_hz = BldcMtrDrv_Hal_Pwm_GetFreqHz();
    return (freq_hz > 0U) ? freq_hz : MOTOR_CFG_PWM_FREQ_HZ;
}

/**
 * @brief      Initialize a sensorless commutation instance and reset all runtime state.
 * @param[out] p_ctx         Pointer to the commutation instance handle.
 * @param[in]  p_sense       Pointer to the analog sensing conversion instance.
 * @param[in]  oc_thresh_mA  Sub-cycle overcurrent trip threshold in mA (<= 0 disables trip).
 * @param[in]  fault_cb      Optional ISR-context fault callback (may be NULL).
 * @param[in]  p_fault_ctx   Opaque user context pointer forwarded to @p fault_cb.
 * @return     HAL_OK on success, or HAL_ERR_PARAM if @p p_ctx or @p p_sense is NULL.
 */
Hal_Status_t Ctn_Init(Ctn_t *p_ctx,
                      const Sense_t *p_sense,
                      int32_t oc_thresh_mA,
                      Ctn_FaultCb_t fault_cb,
                      void *p_fault_ctx)
{
    uint8_t i;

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

    p_ctx->startup_sync_en      = 0U;
    p_ctx->step_zc_pending      = 0U;
    p_ctx->startup_ref_ticks    = 0U;
    p_ctx->comm_count           = 0U;
    p_ctx->ilim_mA              = 0;
    p_ctx->duty_out             = 0U;
    for (i = 0U; i < 6U; i++)
    {
        p_ctx->diag_hist[i] = 0U;
    }
    p_ctx->diag_forced_steps     = 0U;
    p_ctx->diag_zc_steps         = 0U;
    p_ctx->diag_floating_rejects = 0U;
    p_ctx->diag_last_code        = 0U;

    p_ctx->bemf_source = (MOTOR_CFG_BEMF_SRC_DEFAULT != 0U)
                       ? CTN_BEMF_SRC_OBSERVER
                       : CTN_BEMF_SRC_COMPARATOR;
    p_ctx->bemf_obs_cfg         = BemfObs_Config_Default;
    p_ctx->bemf_obs_cfg.fPwm_Hz = (sint32)Ctn_GetPwmFreqHz();
    if (BemfObs_Init(&p_ctx->bemf_obs, &p_ctx->bemf_obs_cfg) != BEMFOBS_E_OK)
    {
        return HAL_ERR_PARAM;
    }
    (void)memset(&p_ctx->bemf_obs_out, 0, sizeof(p_ctx->bemf_obs_out));
    p_ctx->obs_prev_scmp   = 0xFFU;
    p_ctx->obs_samp_sector = 0U;
    p_ctx->obs_samp_duty    = 0U;
    p_ctx->obs_ol_rpm_e     = 0;
    p_ctx->obs_zc_phase_deg = 0U;
    p_ctx->obs_advance_deg_x10 = 0U; /* 0 = Auto speed-scheduled advance */

    return HAL_OK;
}

/**
 * @brief      Atomically copy live ISR-shared measurements into an output snapshot.
 * @param[in]  p_ctx  Pointer to the commutation instance handle.
 * @param[out] p_out  Pointer to the destination measurement snapshot structure.
 */
void Ctn_GetMeasurements(const Ctn_t *p_ctx, Ctn_Measurements_t *p_out)
{
    Hal_IrqState_t irq_state;

    if ((p_ctx == NULL) || (p_out == NULL))
    {
        return;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_out->current_mA           = p_ctx->current_mA;
    p_out->vbus_mV              = p_ctx->vbus_mV;
    p_out->speed_rpm            = p_ctx->speed_rpm;
    p_out->sector               = p_ctx->sector;
    p_out->direction            = p_ctx->direction;
    p_out->sector_period_ticks  = p_ctx->sector_period_ticks;
    p_out->last_countdown_ticks = p_ctx->last_countdown_ticks;
    p_out->valid_zc_count       = p_ctx->valid_zc_count;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief         Set the commanded PWM duty cycle and update the active leg if running.
 * @param[in,out] p_ctx          Pointer to the commutation instance handle.
 * @param[in]     duty_permille  Commanded duty cycle in permille (0..1000, clamped).
 */
void Ctn_SetDuty(Ctn_t *p_ctx, uint16_t duty_permille)
{
    Hal_IrqState_t irq_state;
    uint8_t active_sector;

    if (p_ctx == NULL)
    {
        return;
    }
    if (duty_permille > HAL_PWM_DUTY_MAX)
    {
        duty_permille = HAL_PWM_DUTY_MAX;
    }

    /* Read sector and re-apply inside one critical section so a commutation
     * ISR cannot move the active high-side phase in between. */
    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    Ctn_UpdateDutyOut(p_ctx, duty_permille);
    active_sector = p_ctx->sector;
    if (((p_ctx->closed_loop_en != 0U) || (p_ctx->startup_sync_en != 0U)) &&
        (active_sector < 6U))
    {
        BldcMtrDrv_Hal_Pwm_SetHalfBridge(k_Ctn_SectorTable[active_sector].hs,
                              HAL_HB_PWM,
                              p_ctx->duty_out);
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief         Atomically set the active commutation rotation direction.
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 * @param[in]     dir    Target rotation direction (CTN_DIR_FORWARD or CTN_DIR_REVERSE).
 */
void Ctn_SetDirection(Ctn_t *p_ctx, Ctn_Direction_t dir)
{
    Hal_IrqState_t irq_state;

    if ((p_ctx == NULL) || (dir == CTN_DIR_UNKNOWN))
    {
        return;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->direction = dir;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief         Configure electrical phase advance and precompute its Q15 delay fraction.
 * @param[in,out] p_ctx    Pointer to the commutation instance handle.
 * @param[in]     deg_x10  Electrical phase advance in 0.1 deg units (0..300, clamped).
 */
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

    /* Precompute (30.0 deg - phaseAdvance) / 60.0 deg in Q15 outside the critical section. */
    frac_q15 = Q15_CommDelayFracFromAdvDegX10(deg_x10);

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->phase_adv_deg_x10 = deg_x10;
    p_ctx->delay_frac_q15    = frac_q15;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief     Return the currently configured electrical phase advance.
 * @param[in] p_ctx  Pointer to the commutation instance handle.
 * @return    Phase advance in 0.1 electrical degrees (0..300), or 0 if @p p_ctx is NULL.
 */
uint16_t Ctn_GetPhaseAdvanceDegX10(const Ctn_t *p_ctx)
{
    if (p_ctx == NULL)
    {
        return 0U;
    }
    return p_ctx->phase_adv_deg_x10;
}

/**
 * @brief         Enable or disable BEMF XOR zero-crossing edge monitoring and its HAL IRQ.
 * @param[in,out] p_ctx    Pointer to the commutation instance handle.
 * @param[in]     enabled  Non-zero to enable ZC monitoring, 0 to disable.
 */
void Ctn_SetZcMonitoring(Ctn_t *p_ctx, uint8_t enabled)
{
    Hal_IrqState_t irq_state;

    if (p_ctx == NULL)
    {
        return;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->zc_monitor_en = (enabled != 0U) ? 1U : 0U;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    if ((enabled != 0U) && (p_ctx->bemf_source == CTN_BEMF_SRC_COMPARATOR))
    {
        BldcMtrDrv_Hal_Gpio_EnableZcIrq(HAL_PIN_BEMF_XOR);
    }
    else
    {
        BldcMtrDrv_Hal_Gpio_DisableZcIrq(HAL_PIN_BEMF_XOR);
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

/**
 * @brief  Read the 3 individual BEMF comparator GPIO pins and pack them into a 3-bit code.
 * @return 3-bit comparator code (bit 2 = comp A, bit 1 = comp B, bit 0 = comp C; valid 1..6).
 */
static uint8_t Ctn_ReadCompCode3Pin(void)
{
    uint8_t ca = BldcMtrDrv_Hal_Gpio_Read(HAL_PIN_BEMF_COMP_A) & 0x01U;
    uint8_t cb = BldcMtrDrv_Hal_Gpio_Read(HAL_PIN_BEMF_COMP_B) & 0x01U;
    uint8_t cc = BldcMtrDrv_Hal_Gpio_Read(HAL_PIN_BEMF_COMP_C) & 0x01U;
    return (uint8_t)((ca << 2U) | (cb << 1U) | cc);
}

/**
 * @brief         Enable or disable closed-loop ZC-driven countdown commutation.
 *                Handles seamless handoff from ZC-synchronized startup without skipping a sector.
 * @param[in,out] p_ctx    Pointer to the commutation instance handle.
 * @param[in]     enabled  Non-zero to enter closed-loop mode, 0 to disable and stop timer.
 */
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
        BldcMtrDrv_Hal_Tmr_StopCommCountdown();
        irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
        p_ctx->startup_sync_en = 0U;
        p_ctx->step_zc_pending = 0U;
        BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
    }
    else if (p_ctx->startup_sync_en != 0U)
    {
        /* Handoff from the ZC-synchronized open loop: the active sector is
         * already locked to the rotor and a countdown may be pending, so keep
         * both untouched (no code-based resync, which would skip a sector).
         * Edge polarity relocks on the first closed-loop ZC. */
        irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
        p_ctx->startup_sync_en = 0U;
#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U)
        p_ctx->step_zc_pending = 0U;
#endif
        p_ctx->edge_locked     = 0U;
        p_ctx->closed_loop_en  = 1U;
        p_ctx->last_zc_us      = BldcMtrDrv_Hal_Tmr_GetUs();
        p_ctx->zc_seen_flag    = 0U;
        BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
        return;
    }
    else if ((p_ctx->bemf_source == CTN_BEMF_SRC_COMPARATOR) &&
             (BldcMtrDrv_Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN))
    {
        uint8_t code = Ctn_ReadCompCode3Pin();
        synced_sector = (p_ctx->direction == CTN_DIR_REVERSE)
                      ? k_Ctn_CompToNextSectorRev[code]
                      : k_Ctn_CompToNextSectorFwd[code];
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->closed_loop_en = (enabled != 0U) ? 1U : 0U;
    if (enabled != 0U)
    {
        p_ctx->last_zc_us   = BldcMtrDrv_Hal_Tmr_GetUs();
        p_ctx->zc_seen_flag = 0U;
        if (synced_sector < 6U)
        {
            p_ctx->sector = synced_sector;
            p_ctx->comm_count++;
            active_duty   = p_ctx->duty_out;
        }
#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U)
        /* Bumpless handover for Core/BemfObs: if the active sector's ZC already
         * occurred right before Mtr_EnterRunning(), arm the first closed-loop
         * commutation for the remaining (30 deg - advance) delay so the sector
         * never stalls waiting for a second ZC in the same sector. */
        if ((p_ctx->bemf_source == CTN_BEMF_SRC_OBSERVER) &&
            (p_ctx->bemf_obs.zcInSector != FALSE) &&
            (p_ctx->sector_period_ticks > 0U))
        {
            uint32_t target_delay = Q15_MulU32(p_ctx->sector_period_ticks,
                                               p_ctx->delay_frac_q15);
            uint32_t since_zc     = BldcMtrDrv_Hal_Tmr_GetTicks() - p_ctx->last_zc_ticks;
            if (since_zc >= target_delay)
            {
                Ctn_AdvanceSectorAndApply(p_ctx);
            }
            else
            {
                BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(target_delay - since_zc);
            }
        }
#endif
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    if ((enabled != 0U) && (synced_sector < 6U))
    {
        Ctn_ApplySector(synced_sector, active_duty);
    }
}

/**
 * @brief         Reset ZC lock counters and seed the sector period estimator in CPU ticks.
 * @param[in,out] p_ctx             Pointer to the commutation instance handle.
 * @param[in]     initial_dwell_us  Initial open-loop sector dwell time in microseconds.
 */
void Ctn_ResetZcTracker(Ctn_t *p_ctx, uint32_t initial_dwell_us)
{
    Hal_IrqState_t irq_state;
    uint32_t tick_hz;
    uint32_t init_ticks;

    if (p_ctx == NULL)
    {
        return;
    }

    tick_hz    = BldcMtrDrv_Hal_Tmr_GetTickFreqHz();
    init_ticks = (uint32_t)(((uint64_t)initial_dwell_us * (uint64_t)tick_hz) / 1000000ULL);

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->edge_locked          = 0U;
    p_ctx->expected_edge        = HAL_GPIO_EDGE_RISING;
    p_ctx->prev_comp_code       = 0U;
    p_ctx->last_zc_ticks        = 0U;
    p_ctx->last_zc_us           = BldcMtrDrv_Hal_Tmr_GetUs();
    p_ctx->last_comm_ticks      = 0U;
    p_ctx->sector_period_ticks  = init_ticks;
    p_ctx->last_countdown_ticks = 0U;
    p_ctx->valid_zc_count       = 0U;
    p_ctx->zc_seen_flag         = 0U;
    p_ctx->speed_rpm            = 0U;
    BemfObs_Reset(&p_ctx->bemf_obs);
    (void)memset(&p_ctx->bemf_obs_out, 0, sizeof(p_ctx->bemf_obs_out));
    p_ctx->obs_prev_scmp        = 0xFFU;
    p_ctx->obs_samp_sector      = p_ctx->sector;
    p_ctx->obs_samp_duty        = p_ctx->duty_out;
    p_ctx->obs_ol_rpm_e         = Ctn_DwellUsToElecRpm(initial_dwell_us);
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief         Atomically test and clear the ZC-seen flag for the RUN stall watchdog.
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 * @return        1 if a valid ZC was observed since the previous call, else 0.
 */
uint8_t Ctn_ConsumeZcSeen(Ctn_t *p_ctx)
{
    Hal_IrqState_t irq_state;
    uint8_t seen;

    if (p_ctx == NULL)
    {
        return 0U;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    seen                = p_ctx->zc_seen_flag;
    p_ctx->zc_seen_flag = 0U;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
    return seen;
}

/**
 * @brief     Atomically read the microsecond timestamp of the last valid ZC edge.
 * @param[in] p_ctx  Pointer to the commutation instance handle.
 * @return    Timestamp in microseconds, or 0 if @p p_ctx is NULL.
 */
uint32_t Ctn_GetLastZcUs(const Ctn_t *p_ctx)
{
    Hal_IrqState_t irq_state;
    uint32_t ts;

    if (p_ctx == NULL)
    {
        return 0U;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    ts = p_ctx->last_zc_us;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
    return ts;
}

/**
 * @brief         Force a specific commutation sector and duty cycle immediately.
 * @param[in,out] p_ctx          Pointer to the commutation instance handle.
 * @param[in]     sector         Target commutation sector (0..5).
 * @param[in]     duty_permille  PWM duty cycle in permille (0..1000, clamped).
 */
void Ctn_ForceSector(Ctn_t *p_ctx, uint8_t sector, uint16_t duty_permille)
{
    Hal_IrqState_t irq_state;

    if ((p_ctx == NULL) || (sector >= 6U))
    {
        return;
    }
    if (duty_permille > HAL_PWM_DUTY_MAX)
    {
        duty_permille = HAL_PWM_DUTY_MAX;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->sector          = sector;
    Ctn_UpdateDutyOut(p_ctx, duty_permille);
    p_ctx->last_comm_ticks = BldcMtrDrv_Hal_Tmr_GetTicks();
    p_ctx->comm_count++;
    Ctn_ApplySector(sector, p_ctx->duty_out);
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/* --------------------------------------------------------------------------
 * ZC-synchronized open-loop startup & current limiter
 * -------------------------------------------------------------------------- */

/**
 * @brief         Begin ZC-synchronized open-loop startup (3-pin SW_XOR or legacy mode).
 *                Forces the sector one step ahead of @p aligned_sector for maximum starting
 *                torque, resets diagnostics, and enables ZC monitoring.
 * @param[in,out] p_ctx           Pointer to the commutation instance handle.
 * @param[in]     aligned_sector  Known starting rotor sector (0..5) from IPD or Align.
 * @param[in]     duty_permille   Initial open-loop PWM duty cycle in permille (0..1000).
 */
void Ctn_StartupBegin(Ctn_t *p_ctx, uint8_t aligned_sector, uint16_t duty_permille)
{
    Hal_IrqState_t irq_state;
    uint8_t        first_sector;
    uint8_t        i;

    if ((p_ctx == NULL) || (aligned_sector >= 6U))
    {
        return;
    }
    if (duty_permille > HAL_PWM_DUTY_MAX)
    {
        duty_permille = HAL_PWM_DUTY_MAX;
    }

    /* The rotor rests on the aligned sector's field (zero torque): start one
     * step ahead in the commanded direction for maximum initial torque. */
    first_sector = (p_ctx->direction == CTN_DIR_REVERSE)
                 ? (uint8_t)((aligned_sector + 5U) % 6U)
                 : (uint8_t)((aligned_sector + 1U) % 6U);

    BldcMtrDrv_Hal_Tmr_StopCommCountdown();

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    for (i = 0U; i < 6U; i++)
    {
        p_ctx->diag_hist[i] = 0U;
    }
    p_ctx->diag_forced_steps     = 1U; /* The initial step is a forced one */
    p_ctx->diag_zc_steps         = 0U;
    p_ctx->diag_floating_rejects = 0U;
    p_ctx->diag_last_code        = 0U;

    p_ctx->valid_zc_count   = 0U;
    p_ctx->last_zc_ticks    = 0U;
    p_ctx->step_zc_pending  = 0U;
    p_ctx->prev_comp_code   = 0U;
    p_ctx->edge_locked      = 0U;
    p_ctx->closed_loop_en   = 0U;
    p_ctx->startup_sync_en  = 1U;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    Ctn_ForceSector(p_ctx, first_sector, duty_permille);

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->startup_ref_ticks = p_ctx->sector_period_ticks;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
    /* Start exact bldc-legacy fixed open-loop commutation timer (5.33 ms). */
    {
        uint32_t ticks_per_us = BldcMtrDrv_Hal_Tmr_GetTickFreqHz() / 1000000U;
        BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks((uint32_t)START_CFG_DWELL_INIT_US * ticks_per_us);
    }
#endif

    Ctn_SetZcMonitoring(p_ctx, 1U);
}

/**
 * @brief         Force the next commutation sector if no ZC was accepted within @p timeout_ticks.
 *                Breaks the consecutive ZC chain (resets valid_zc_count) when forcing a step.
 * @param[in,out] p_ctx          Pointer to the commutation instance handle.
 * @param[in]     timeout_ticks  Maximum dwell duration in CPU ticks before forcing a step.
 * @return        1 if a forced commutation was applied, else 0.
 */
uint8_t Ctn_StartupForceStepIfDue(Ctn_t *p_ctx, uint32_t timeout_ticks)
{
    Hal_IrqState_t irq_state;
    uint8_t        forced = 0U;
    uint32_t       elapsed;

    if (p_ctx == NULL)
    {
        return 0U;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    if ((p_ctx->startup_sync_en != 0U) &&
        (p_ctx->closed_loop_en == 0U) &&
        (p_ctx->step_zc_pending == 0U))
    {
        elapsed = BldcMtrDrv_Hal_Tmr_GetTicks() - p_ctx->last_comm_ticks;
        if (elapsed >= timeout_ticks)
        {
            /* No ZC in this sector: break the ZC chain and force a step. */
            p_ctx->valid_zc_count    = 0U;
            p_ctx->last_zc_ticks     = 0U;
            p_ctx->startup_ref_ticks = elapsed;
            if (p_ctx->diag_forced_steps < 0xFFFFU)
            {
                p_ctx->diag_forced_steps++;
            }
            Ctn_AdvanceSectorAndApply(p_ctx);
            forced = 1U;
        }
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
    return forced;
}

/**
 * @brief     Return the total number of applied sector changes (wrapping 16-bit counter).
 * @param[in] p_ctx  Pointer to the commutation instance handle.
 * @return    Commutation counter value, or 0 if @p p_ctx is NULL.
 */
uint16_t Ctn_GetCommCount(const Ctn_t *p_ctx)
{
    return (p_ctx != NULL) ? p_ctx->comm_count : 0U;
}

/**
 * @brief      Atomically snapshot open-loop startup diagnostics and classify comparator polarity.
 * @param[in]  p_ctx  Pointer to the commutation instance handle.
 * @param[out] p_out  Pointer to the destination startup diagnostic structure.
 */
void Ctn_GetStartupDiag(const Ctn_t *p_ctx, Ctn_StartupDiag_t *p_out)
{
    Hal_IrqState_t irq_state;
    uint32_t       good;
    uint32_t       inverted;
    uint8_t        i;

    if ((p_ctx == NULL) || (p_out == NULL))
    {
        return;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    for (i = 0U; i < 6U; i++)
    {
        p_out->sector_offset_hist[i] = p_ctx->diag_hist[i];
    }
    p_out->forced_steps     = p_ctx->diag_forced_steps;
    p_out->zc_steps         = p_ctx->diag_zc_steps;
    p_out->floating_rejects = p_ctx->diag_floating_rejects;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    /* Healthy: ZC decoded in the active sector (0) or one step behind (5) /
     * ahead (1). Inverted comparators shift every decode by 3 sectors. */
    good     = (uint32_t)p_out->sector_offset_hist[5] +
               (uint32_t)p_out->sector_offset_hist[0] +
               (uint32_t)p_out->sector_offset_hist[1];
    inverted = (uint32_t)p_out->sector_offset_hist[2] +
               (uint32_t)p_out->sector_offset_hist[3] +
               (uint32_t)p_out->sector_offset_hist[4];

    if ((good + inverted) < 12U)
    {
        p_out->polarity = CTN_POLARITY_UNKNOWN;
    }
    else if (good > (2U * inverted))
    {
        p_out->polarity = CTN_POLARITY_OK;
    }
    else if (inverted > (2U * good))
    {
        p_out->polarity = CTN_POLARITY_INVERTED;
    }
    else
    {
        p_out->polarity = CTN_POLARITY_UNCLEAR;
    }
}

/**
 * @brief         Configure the 16 kHz cycle-by-cycle integral current limit threshold.
 *                Soft-starts duty_out from 0 when enabling from a disabled state.
 * @param[in,out] p_ctx     Pointer to the commutation instance handle.
 * @param[in]     limit_mA  Current limit in milliamps (<= 0 disables the limiter).
 */
void Ctn_SetCurrentLimit(Ctn_t *p_ctx, int32_t limit_mA)
{
    Hal_IrqState_t irq_state;

    if (p_ctx == NULL)
    {
        return;
    }
    if (limit_mA < 0)
    {
        limit_mA = 0;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    if (limit_mA == 0)
    {
        p_ctx->duty_out = p_ctx->duty;
    }
    else if (p_ctx->ilim_mA <= 0)
    {
        p_ctx->duty_out = 0U; /* Soft start from zero applied duty */
    }
    p_ctx->ilim_mA = limit_mA;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief         Arm peak absolute current capture for Inductance Sense (IPD).
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 */
void Ctn_IpdStartCapture(Ctn_t *p_ctx)
{
    Hal_IrqState_t irq_state;

    if (p_ctx == NULL)
    {
        return;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->ipd_peak_mA    = 0;
    p_ctx->ipd_capture_en = 1U;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief         Disarm IPD peak current capture and return the recorded peak current.
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 * @return        Peak absolute current in milliamps, or 0 if @p p_ctx is NULL.
 */
int32_t Ctn_IpdStopAndGetPeak_mA(Ctn_t *p_ctx)
{
    Hal_IrqState_t irq_state;
    int32_t peak;

    if (p_ctx == NULL)
    {
        return 0;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->ipd_capture_en = 0U;
    peak                  = p_ctx->ipd_peak_mA;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
    return peak;
}

#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
/**
 * @brief     Compute the closed-loop commutation safety timeout in CPU ticks.
 *            Comparator mode preserves the exact bldc-legacy 6.4 ms timeout;
 *            Observer mode bounds it to 2x sector_period_ticks [0.5 ms .. 6.4 ms]
 *            so a single missed ZC during live 0<->1 switching or transients
 *            never stalls the rotor for 6.4 ms (9-13 sectors at 2000-3000 RPM).
 */
static uint32_t Ctn_GetClosedLoopSafetyTimeoutTicks(const Ctn_t *p_ctx,
                                                    uint32_t ticks_per_us)
{
    uint32_t max_t = 6400U * ticks_per_us;
    if ((p_ctx->bemf_source == CTN_BEMF_SRC_OBSERVER) &&
        (p_ctx->sector_period_ticks > 0U))
    {
        uint32_t min_t = 500U * ticks_per_us;
        uint32_t adapt = (p_ctx->sector_period_ticks <= (max_t >> 1U))
                       ? (p_ctx->sector_period_ticks << 1U)
                       : max_t;
        return (adapt < min_t) ? min_t : adapt;
    }
    return max_t;
}
#endif

/**
 * @brief         Select the virtual XOR BEMF signal source (real comparators vs Core/BemfObs).
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 * @param[in]     src    Target BEMF source (CTN_BEMF_SRC_COMPARATOR or CTN_BEMF_SRC_OBSERVER).
 * @return        HAL_OK on success, or HAL_ERR_PARAM on NULL pointer or invalid enum value.
 */
Hal_Status_t Ctn_SetBemfSource(Ctn_t *p_ctx, Ctn_BemfSource_t src)
{
    Hal_IrqState_t irq_state;
    uint8_t        mon_en;

    if ((p_ctx == NULL) ||
        ((src != CTN_BEMF_SRC_COMPARATOR) && (src != CTN_BEMF_SRC_OBSERVER)))
    {
        return HAL_ERR_PARAM;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->bemf_source = src;
    if (p_ctx->closed_loop_en == 0U)
    {
        /* Stopped / startup: reset observer cleanly for the next start. */
        BemfObs_Reset(&p_ctx->bemf_obs);
        (void)memset(&p_ctx->bemf_obs_out, 0, sizeof(p_ctx->bemf_obs_out));
        p_ctx->obs_prev_scmp   = 0xFFU;
        p_ctx->obs_samp_sector = p_ctx->sector;
        p_ctx->obs_samp_duty   = p_ctx->duty_out;
    }
    else
    {
        /* Bumpless live switch in closed-loop RUNNING: keep shadow observer
         * state intact and disarm any in-flight phase-delay timer so neither
         * source can double-commutate or stall on the transition sector. */
        uint32_t ticks_per_us = BldcMtrDrv_Hal_Tmr_GetTickFreqHz() / 1000000U;
        p_ctx->obs_prev_scmp   = p_ctx->bemf_obs_out.sCmp;
        p_ctx->step_zc_pending = 0U;
        p_ctx->edge_locked     = 0U;
        if (src == CTN_BEMF_SRC_COMPARATOR)
        {
#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
            BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(
                Ctn_GetClosedLoopSafetyTimeoutTicks(p_ctx, ticks_per_us));
#else
            BldcMtrDrv_Hal_Tmr_StopCommCountdown();
#endif
        }
        else if ((p_ctx->bemf_obs.zcInSector != FALSE) &&
                 (p_ctx->sector_period_ticks > 0U))
        {
            uint32_t since_comm = BldcMtrDrv_Hal_Tmr_GetTicks() - p_ctx->last_comm_ticks;
            if ((since_comm + (20U * ticks_per_us)) >= p_ctx->sector_period_ticks)
            {
                Ctn_AdvanceSectorAndApply(p_ctx);
#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
                BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(
                    Ctn_GetClosedLoopSafetyTimeoutTicks(p_ctx, ticks_per_us));
#endif
            }
            else
            {
                p_ctx->step_zc_pending = 1U;
                BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(p_ctx->sector_period_ticks - since_comm);
            }
        }
        else
        {
#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
            BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(
                Ctn_GetClosedLoopSafetyTimeoutTicks(p_ctx, ticks_per_us));
#endif
        }
        (void)ticks_per_us;
    }
    mon_en = p_ctx->zc_monitor_en;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    if ((mon_en != 0U) && (src == CTN_BEMF_SRC_COMPARATOR))
    {
        BldcMtrDrv_Hal_Gpio_EnableZcIrq(HAL_PIN_BEMF_XOR);
    }
    else
    {
        BldcMtrDrv_Hal_Gpio_DisableZcIrq(HAL_PIN_BEMF_XOR);
    }

    return HAL_OK;
}

/**
 * @brief     Return the currently selected virtual XOR BEMF signal source.
 * @param[in] p_ctx  Pointer to the commutation instance handle.
 * @return    Active Ctn_BemfSource_t value (defaults to CTN_BEMF_SRC_COMPARATOR if NULL).
 */
Ctn_BemfSource_t Ctn_GetBemfSource(const Ctn_t *p_ctx)
{
    if (p_ctx == NULL)
    {
        return CTN_BEMF_SRC_COMPARATOR;
    }
    return p_ctx->bemf_source;
}

/**
 * @brief         Bumplessly switch the master PWM carrier frequency (16 / 20 / 24 kHz)
 *                at runtime, atomically rescaling active PWM compare registers and
 *                updating Core/BemfObs coefficients without losing rotor lock.
 * @param[in,out] p_ctx    Pointer to the commutation instance handle.
 * @param[in]     freq_hz  Target PWM frequency (HAL_PWM_FREQ_16KHZ/20KHZ/24KHZ).
 * @return        HAL_OK on success, or HAL_ERR_PARAM on invalid pointer/frequency.
 */
Hal_Status_t Ctn_SetPwmFreqHz(Ctn_t *p_ctx, uint32_t freq_hz)
{
    Hal_IrqState_t irq_state;
    Hal_Status_t   st;

    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }
    if ((BldcMtrDrv_Hal_Pwm_GetFreqHz() == freq_hz) &&
        (p_ctx->bemf_obs_cfg.fPwm_Hz == (sint32)freq_hz))
    {
        return HAL_OK;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    st = BldcMtrDrv_Hal_Pwm_SetFreqHz(freq_hz);
    if (st == HAL_OK)
    {
        /* Immediately rescale active phase compare registers to the new timer period. */
        if ((p_ctx->closed_loop_en != 0U) ||
            (p_ctx->startup_sync_en != 0U) ||
            (p_ctx->duty_out > 0U))
        {
            Ctn_ApplySector(p_ctx->sector, p_ctx->duty_out);
        }
        p_ctx->bemf_obs_cfg.fPwm_Hz = (sint32)freq_hz;
        (void)BemfObs_UpdatePwmFreq(&p_ctx->bemf_obs, &p_ctx->bemf_obs_cfg);
    }
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    return st;
}

/**
 * @brief         Update open-loop sector dwell duration so Core/BemfObs tracks commanded eRPM.
 * @param[in,out] p_ctx     Pointer to the commutation instance handle.
 * @param[in]     dwell_us  Active open-loop sector dwell duration in microseconds.
 */
void Ctn_SetOpenLoopDwellUs(Ctn_t *p_ctx, uint32_t dwell_us)
{
    Hal_IrqState_t irq_state;
    int32_t        rpm_e;

    if (p_ctx == NULL)
    {
        return;
    }

    rpm_e = Ctn_DwellUsToElecRpm(dwell_us);
    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->obs_ol_rpm_e = rpm_e;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief      Atomically copy the latest Core/BemfObs output snapshot.
 * @param[in]  p_ctx  Pointer to the commutation instance handle.
 * @param[out] p_out  Pointer to the destination BemfObs_OutType structure.
 */
void Ctn_GetBemfObsOut(const Ctn_t *p_ctx, BemfObs_OutType *p_out)
{
    Hal_IrqState_t irq_state;

    if ((p_ctx == NULL) || (p_out == NULL))
    {
        return;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    *p_out = p_ctx->bemf_obs_out;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief         ZC-synchronized open-loop event handler (3-pin SW_XOR, ISR context).
 *
 * In open loop the forced commutation itself changes the 3-bit code (the
 * driven phases flip), which looks exactly like a valid ZC to a code-sequence
 * check. A ZC is therefore accepted only when, after a blanking window
 * proportional to the last step, the FULL 3-pin code decodes (code table) to
 * the forced sector (offset 0) or to the next one along the commanded
 * direction (offset +1, rotor leading the forced step). This implies that the
 * floating-phase comparator sits at its post-crossing level:
 *   forward: even sectors fall (expect 0), odd sectors rise (expect 1)
 *   reverse: the opposite,
 * and that the driven-phase comparators agree with the applied pattern.
 * Inverted comparators decode 3 sectors off and are never accepted.
 * Rejected events are rolled back in the HAL so that, in 16 kHz sampling mode,
 * the level keeps being re-evaluated every PWM period until it is valid.
 * Each accepted ZC schedules the next commutation on the countdown timer.
 *
 * @param[in,out] p_ctx            Pointer to the commutation instance handle.
 * @param[in]     edge             Detected BEMF XOR edge polarity (rising or falling).
 * @param[in]     timestamp_ticks  Free-running CPU/timer tick timestamp of the edge.
 */
static void Ctn_OnStartupZcEvent(Ctn_t *p_ctx,
                                 Hal_Gpio_Edge_t edge,
                                 uint32_t timestamp_ticks)
{
    uint8_t  code        = Ctn_ReadCompCode3Pin();
    uint8_t  sector      = p_ctx->sector;
    uint8_t  is_rev      = (p_ctx->direction == CTN_DIR_REVERSE) ? 1U : 0U;
    uint32_t tick_hz     = BldcMtrDrv_Hal_Tmr_GetTickFreqHz();
    uint32_t elapsed     = timestamp_ticks - p_ctx->last_comm_ticks;
    uint32_t blank_ticks;
    uint32_t min_blank;
    uint32_t countdown_ticks;
    uint8_t  is_new_code;
    uint8_t  zc_sec;
    uint8_t  offset;

    if ((code == 0U) || (code >= 7U) || (sector >= 6U))
    {
        BldcMtrDrv_Hal_Gpio_RejectZcEdge();
        return;
    }

    zc_sec = (is_rev != 0U) ? k_Ctn_CompToZcSectorRev[code]
                            : k_Ctn_CompToZcSectorFwd[code];
    if (zc_sec >= 6U)
    {
        BldcMtrDrv_Hal_Gpio_RejectZcEdge();
        return;
    }
    /* Position of the decoded ZC relative to the forced sector, counted along
     * the commanded direction (0 = this sector, 1 = rotor one step ahead). */
    offset = (is_rev != 0U) ? (uint8_t)((sector + 6U - zc_sec) % 6U)
                            : (uint8_t)((zc_sec + 6U - sector) % 6U);

    /* 1. Blanking: commutation artifacts and demagnetization after each step. */
    blank_ticks = Q15_MulU32(p_ctx->startup_ref_ticks, START_CFG_ZC_BLANK_FRAC_Q15);
    min_blank   = (uint32_t)START_CFG_ZC_BLANK_MIN_US * (tick_hz / 1000000U);
    if (blank_ticks < min_blank)
    {
        blank_ticks = min_blank;
    }
    if (elapsed < blank_ticks)
    {
        BldcMtrDrv_Hal_Gpio_RejectZcEdge();
        return;
    }

    /* 2. Polarity diagnostic: where does the code-table decode place this ZC
     *    relative to the forced sector? (each distinct code counted once). */
    is_new_code = (code != p_ctx->diag_last_code) ? 1U : 0U;
    if (is_new_code != 0U)
    {
        if (p_ctx->diag_hist[offset] < 0xFFFFU)
        {
            p_ctx->diag_hist[offset]++;
        }
        p_ctx->diag_last_code = code;
    }

    if (p_ctx->step_zc_pending != 0U)
    {
        return; /* ZC already accepted in this sector; commutation is armed */
    }

    /* 3. Position check: only offset 0 (ZC of the forced sector) or +1 (rotor
     *    leading) is consistent with the rotor following the forced field.
     *    Offset 5 is the pre-crossing state (rotor lagging, wait); offsets 2..4
     *    are what inverted comparators produce. */
    if (offset > 1U)
    {
        if ((is_new_code != 0U) && (p_ctx->diag_floating_rejects < 0xFFFFU))
        {
            p_ctx->diag_floating_rejects++;
        }
        BldcMtrDrv_Hal_Gpio_RejectZcEdge();
        return;
    }

    /* 4. Valid ZC: measure the sector period if the previous step was also
     *    ZC-driven, then schedule the commutation. */
    if (p_ctx->last_zc_ticks != 0U)
    {
        uint32_t delta_ticks = timestamp_ticks - p_ctx->last_zc_ticks;
        if (delta_ticks > 0U)
        {
            p_ctx->sector_period_ticks = delta_ticks;
            p_ctx->startup_ref_ticks   = delta_ticks;
            p_ctx->speed_rpm           = Ctn_ComputeRpmFromTicks(delta_ticks);
        }
        countdown_ticks = Q15_MulU32(p_ctx->sector_period_ticks, p_ctx->delay_frac_q15);
    }
    else
    {
        /* First ZC of a chain: no period yet, commutate early. */
        countdown_ticks = Q15_MulU32(elapsed, START_CFG_FIRST_ZC_DELAY_FRAC_Q15);
    }

    /* Compensate for mean half-period latency in synchronous PWM-ISR sampling. */
    if (BldcMtrDrv_Hal_Gpio_GetBemfSampleMode() == HAL_BEMF_SAMPLE_PWM_16KHZ)
    {
        uint32_t half_pwm_ticks = tick_hz / (2U * Ctn_GetPwmFreqHz());
        countdown_ticks = (countdown_ticks > half_pwm_ticks)
                        ? (countdown_ticks - half_pwm_ticks)
                        : 0U;
    }
    if (offset != 0U)
    {
        countdown_ticks = 0U; /* rotor already leads the forced step: catch up now */
    }

    p_ctx->last_zc_ticks        = (timestamp_ticks != 0U) ? timestamp_ticks : 1U;
    p_ctx->last_zc_us           = BldcMtrDrv_Hal_Tmr_GetUs();
    p_ctx->zc_seen_flag         = 1U;
    p_ctx->prev_comp_code       = code;
    p_ctx->edge_locked          = 1U;
    p_ctx->expected_edge        = (edge == HAL_GPIO_EDGE_RISING)
                                ? HAL_GPIO_EDGE_FALLING
                                : HAL_GPIO_EDGE_RISING;
    p_ctx->last_countdown_ticks = countdown_ticks;
    if (p_ctx->valid_zc_count < 0xFFFFU)
    {
        p_ctx->valid_zc_count++;
    }

    if (countdown_ticks == 0U)
    {
        if (p_ctx->diag_zc_steps < 0xFFFFU)
        {
            p_ctx->diag_zc_steps++;
        }
        Ctn_AdvanceSectorAndApply(p_ctx);
    }
    else
    {
        p_ctx->step_zc_pending = 1U;
        BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(countdown_ticks);
    }
}

/* --------------------------------------------------------------------------
 * Event-Driven ISR Callbacks
 * -------------------------------------------------------------------------- */

/**
 * @brief         Event-driven 16 kHz ADC End-of-Conversion ISR callback (zero busy-wait).
 *                Converts raw current/VBUS samples, updates IPD peak capture, enforces fast
 *                sub-cycle overcurrent trip, and steps the integral current limiter.
 * @param[in]     raw_current  Raw ADC count for the shunt/phase current channel.
 * @param[in]     raw_vbus     Raw ADC count for the DC bus voltage channel.
 * @param[in,out] p_user_ctx   Opaque pointer to the Ctn_t instance handle.
 */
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
        BldcMtrDrv_Hal_Tmr_StopCommCountdown();
        BldcMtrDrv_Hal_Pwm_AllOff();
        p_ctx->closed_loop_en  = 0U;
        p_ctx->startup_sync_en = 0U;
        p_ctx->ilim_mA         = 0; /* Limiter must never re-enable PWM after a trip */
        if (p_ctx->fault_cb != NULL)
        {
            p_ctx->fault_cb(MTR_FAULT_OVERCURRENT, p_ctx->p_fault_ctx);
        }
        return;
    }

    /* 3b. Step Core/BemfObs observer whenever the motor is spinning (runs in shadow
     *     monitor mode when CTN_BEMF_SRC_COMPARATOR is active so bench telemetry
     *     can compare sCmp/speedEstRpm/eHat against real comparators before switching).
     *     Runs BEFORE the integral current limiter modifies duty_out for the next period,
     *     using obs_samp_sector and obs_samp_duty active during THIS sampled period. */
    if ((p_ctx->zc_monitor_en != 0U) || (p_ctx->closed_loop_en != 0U))
    {
        BemfObs_InType obs_in;
        int32_t        spd_erpm;
        uint32_t       now_ticks;

        if (p_ctx->closed_loop_en != 0U)
        {
            if (p_ctx->bemf_source == CTN_BEMF_SRC_OBSERVER)
            {
                spd_erpm = (p_ctx->bemf_obs_out.speedEstRpm > 0)
                         ? p_ctx->bemf_obs_out.speedEstRpm
                         : ((int32_t)p_ctx->speed_rpm * (int32_t)MOTOR_CFG_POLE_PAIRS);
            }
            else
            {
                /* Shadow mode: feed comparator-measured electrical speed into Phi. */
                spd_erpm = (int32_t)p_ctx->speed_rpm * (int32_t)MOTOR_CFG_POLE_PAIRS;
            }
        }
        else
        {
            spd_erpm = p_ctx->obs_ol_rpm_e;
        }

        obs_in.iDc_mA   = current_mA;
        obs_in.vDc_mV   = (sint32)vbus_mV;
        obs_in.vFl_mV   = 0;
        obs_in.duty     = p_ctx->obs_samp_duty;
        obs_in.sector   = p_ctx->obs_samp_sector;
        obs_in.speedRpm = spd_erpm;

        BemfObs_Step(&p_ctx->bemf_obs, &obs_in, &p_ctx->bemf_obs_out);

        now_ticks = BldcMtrDrv_Hal_Tmr_GetTicks();
        if (p_ctx->bemf_obs_out.zcEvent != 0U)
        {
            uint32_t tick_hz    = BldcMtrDrv_Hal_Tmr_GetTickFreqHz();
            uint32_t pwm_ticks  = tick_hz / Ctn_GetPwmFreqHz();
            int32_t  age_ticks  = (int32_t)(((int64_t)p_ctx->bemf_obs_out.zcAge_q15 *
                                             (int64_t)pwm_ticks) / 32768LL);
            uint32_t since_comm = now_ticks - p_ctx->last_comm_ticks;
            /* Clamp zc_t >= last_comm_ticks so elapsed = zc_t - last_comm_ticks
             * can NEVER underflow to 0xFFFFFFFF if age_ticks > since_comm. */
            uint32_t zc_t       = ((age_ticks > 0) && ((uint32_t)age_ticks >= since_comm))
                                ? p_ctx->last_comm_ticks
                                : (uint32_t)((int32_t)now_ticks - age_ticks);
            if (p_ctx->sector_period_ticks > 0U)
            {
                uint32_t elap = zc_t - p_ctx->last_comm_ticks;
                uint32_t deg  = (uint32_t)(((uint64_t)elap * 60ULL) /
                                           (uint64_t)p_ctx->sector_period_ticks);
                p_ctx->obs_zc_phase_deg = (deg > 180U) ? 180U : (uint16_t)deg;
            }

            if (p_ctx->bemf_source == CTN_BEMF_SRC_OBSERVER)
            {
                uint8_t new_scmp = p_ctx->bemf_obs_out.sCmp;
                if (p_ctx->obs_prev_scmp == 0xFFU)
                {
                    /* Seed initial virtual comparator polarity without firing a spurious edge. */
                    p_ctx->obs_prev_scmp = new_scmp;
                }
                else
                {
                    /* Dispatch genuine in-sector ZC only (never poll raw sCmp level or
                     * react to commutation jumps when q == 0; prevents self-oscillation). */
                    Hal_Gpio_Edge_t edge = (new_scmp != 0U)
                                         ? HAL_GPIO_EDGE_RISING
                                         : HAL_GPIO_EDGE_FALLING;
                    p_ctx->obs_prev_scmp = new_scmp;
                    Ctn_HandleVirtualXorEvent(p_ctx, edge, zc_t, 1U);
                }
            }
        }
        else if (p_ctx->bemf_source == CTN_BEMF_SRC_OBSERVER)
        {
            p_ctx->obs_prev_scmp = p_ctx->bemf_obs_out.sCmp;
        }
    }

    /* 4. Cycle-by-cycle integral current limiter (Align / Open-Loop / Running).
     *    The sample is taken at the centre of the high-side ON pulse, where the
     *    single low-side shunt carries the full phase current. */
    if (p_ctx->ilim_mA > 0)
    {
        Hal_IrqState_t irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
        uint16_t       prev_out  = p_ctx->duty_out;
        uint16_t       new_out   = prev_out;
        uint8_t        sec       = p_ctx->sector;

        if (abs_i_mA > p_ctx->ilim_mA)
        {
            new_out = (prev_out > MOTOR_CFG_ILIM_STEP_DOWN_PERMILLE)
                    ? (uint16_t)(prev_out - MOTOR_CFG_ILIM_STEP_DOWN_PERMILLE)
                    : 0U;
        }
        else if (prev_out < p_ctx->duty)
        {
            new_out = (uint16_t)(prev_out + MOTOR_CFG_ILIM_STEP_UP_PERMILLE);
            if (new_out > p_ctx->duty)
            {
                new_out = p_ctx->duty;
            }
        }
        else if (prev_out > p_ctx->duty)
        {
            new_out = p_ctx->duty;
        }

        if ((new_out != prev_out) && (p_ctx->ilim_mA > 0) && (sec < 6U))
        {
            p_ctx->duty_out = new_out;
            BldcMtrDrv_Hal_Pwm_SetHalfBridge(k_Ctn_SectorTable[sec].hs, HAL_HB_PWM, new_out);
        }
        BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
    }

    /* 5. Latch sector & duty applied from now on for the NEXT PWM period's ADC sample. */
    p_ctx->obs_samp_sector = p_ctx->sector;
    p_ctx->obs_samp_duty   = p_ctx->duty_out;
}

/**
 * @brief         BEMF XOR rising/falling edge capture ISR callback.
 *                Applies demagnetization blanking, validates 3-pin sequence/edge polarity,
 *                filters the 60-degree sector period in Q15, and arms the (30 deg - advance)
 *                one-shot commutation countdown timer (with -1/2 PWM latency compensation
 *                and quantized-poll rollback guard in 16 kHz sampling mode).
 * @param[in]     edge             Detected BEMF XOR edge polarity (rising or falling).
 * @param[in]     timestamp_ticks  Free-running CPU/timer tick timestamp of the edge.
 * @param[in,out] p_user_ctx       Opaque pointer to the Ctn_t instance handle.
 */
/**
 * @brief         Core virtual-XOR zero-crossing event processor shared by both
 *                real hardware/SW comparators (is_observer == 0) and Core/BemfObs
 *                virtual comparator sCmp (is_observer == 1).
 * @param[in,out] p_ctx            Pointer to the commutation instance handle.
 * @param[in]     edge             Detected edge polarity (or level in legacy mode).
 * @param[in]     timestamp_ticks  Free-running CPU/timer tick timestamp of the ZC.
 * @param[in]     is_observer      1 when invoked from Core/BemfObs sCmp, 0 from HAL GPIO.
 */
static void Ctn_HandleVirtualXorEvent(Ctn_t *p_ctx,
                                      Hal_Gpio_Edge_t edge,
                                      uint32_t timestamp_ticks,
                                      uint8_t is_observer)
{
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

#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
    (void)tick_hz;
    (void)min_blank_ticks;
    (void)frac_blank_ticks;
    (void)blank_ticks;
    (void)delta_ticks;
    /* Exact bldc-legacy CtnCheckZeroCrossingTimeout() + CtnZeroCrossing():
     * 16 kHz debounced XOR level check against expected = (sector & 1) FWD.
     * Note: Core/BemfObs (is_observer != 0) has zero analog RC-filter phase lag,
     * so it uses a full 30-degree commutation delay (Q15_HALF) instead of the
     * 30-degree comparator RC-lag compensation (delay_frac_q15 = 0). */
    {
        uint8_t  xor_lvl      = (edge == HAL_GPIO_EDGE_RISING) ? 1U : 0U;
        uint8_t  expected     = (p_ctx->direction == CTN_DIR_REVERSE)
                              ? (uint8_t)(((p_ctx->sector & 1U) == 0U) ? 1U : 0U)
                              : (uint8_t)(((p_ctx->sector & 1U) != 0U) ? 1U : 0U);
        uint32_t ticks_per_us = BldcMtrDrv_Hal_Tmr_GetTickFreqHz() / 1000000U;
        uint32_t elapsed      = timestamp_ticks - p_ctx->last_comm_ticks;

        if (p_ctx->step_zc_pending != 0U)
        {
            return;
        }

        if (p_ctx->closed_loop_en == 0U)
        {
            /* MTR_STARTUP: 20% blanking of 5.33 ms (~1.066 ms).
             * Hardware RC-lagged comparators use 800 us delay; unlagged BemfObs
             * uses its own commDelay_q15 (or 30 deg = DWELL/2 fallback) and requires
             * real BEMF (eHat_mV >= 300 mV) so a stationary rotor never hands off. */
            uint32_t blank_ticks = ((uint32_t)START_CFG_DWELL_INIT_US / 5U) * ticks_per_us;
            uint32_t delay_ticks = 800U * ticks_per_us;

            if (is_observer != 0U)
            {
                uint32_t pwm_ticks = BldcMtrDrv_Hal_Tmr_GetTickFreqHz() / Ctn_GetPwmFreqHz();
                int32_t  d_q15     = p_ctx->bemf_obs_out.commDelay_q15;
                if (p_ctx->bemf_obs_out.eHat_mV < 300)
                {
                    return;
                }
                delay_ticks = (d_q15 > 0)
                            ? (uint32_t)(((uint64_t)(uint32_t)d_q15 * (uint64_t)pwm_ticks) >> 15U)
                            : (((uint32_t)START_CFG_DWELL_INIT_US / 2U) * ticks_per_us);
            }

            if (((is_observer != 0U) || (elapsed > blank_ticks)) && (xor_lvl == expected))
            {
                p_ctx->step_zc_pending     = 1U;
                p_ctx->zc_seen_flag        = 1U;
                p_ctx->last_zc_ticks       = timestamp_ticks;
                p_ctx->last_zc_us          = BldcMtrDrv_Hal_Tmr_GetUs();
                p_ctx->sector_period_ticks = elapsed + delay_ticks;
                p_ctx->speed_rpm           = Ctn_ComputeRpmFromTicks(p_ctx->sector_period_ticks);
                if (p_ctx->valid_zc_count < 0xFFFFU)
                {
                    p_ctx->valid_zc_count++;
                }
                BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(delay_ticks);
            }
            return;
        }
        else
        {
            /* Exact bldc-legacy MTR_MOTOR_RUNNING (CtnMgr.c:621-728):
             * - Hardware comparators use p_ctx->delay_frac_q15 (30.0 deg advance = 0 delay
             *   when the board's BEMF RC filters already introduce 30 deg lag).
             * - Core/BemfObs (is_observer != 0) has 0 deg RC lag -> full 30 deg (Q15_HALF).
             * - Commutation-to-commutation phase time (elapsed + countdown).
             * - 30% filter re-init threshold so rapid acceleration never lags. */
            uint32_t min_blank = 60U * ticks_per_us;
            uint32_t max_blank = 300U * ticks_per_us;
            uint32_t blank_t   = p_ctx->sector_period_ticks >> 2U;
            if (blank_t < min_blank) { blank_t = min_blank; }
            if (blank_t > max_blank) { blank_t = max_blank; }

            /* Reject self-sustaining observer oscillation when the rotor is physically
             * locked/vibrating (eHat < 300 mV) or when bench PSU current-limiting
             * collapses real Vbus (since BSP_HAS_VBUS_ADC=0 holds vbus_mV=18500,
             * eHat inflates to >10 V at ~300 RPM -> eHat/RPM >> physical Ke). */
            if (is_observer != 0U)
            {
                int32_t e_mV  = p_ctx->bemf_obs_out.eHat_mV;
                int32_t rpm_m = (p_ctx->bemf_obs_out.speedEstRpm > 0)
                              ? (p_ctx->bemf_obs_out.speedEstRpm / (int32_t)MOTOR_CFG_POLE_PAIRS)
                              : (int32_t)p_ctx->speed_rpm;
                if ((e_mV < 300) || ((rpm_m > 0) && (e_mV > (rpm_m * 12))))
                {
                    return;
                }
            }

            /* Core/BemfObs already enforces blankPeriods and in-sector ZC detection;
             * skip comparator blank_t for is_observer != 0 so early ZCs are never dropped. */
            if (((is_observer != 0U) || (elapsed > blank_t)) && (xor_lvl == expected))
            {
                uint32_t phase_t;
                uint32_t diff_t;

                p_ctx->zc_seen_flag  = 1U;
                p_ctx->last_zc_us    = BldcMtrDrv_Hal_Tmr_GetUs();
                p_ctx->last_zc_ticks = timestamp_ticks;
                if (p_ctx->valid_zc_count < 0xFFFFU)
                {
                    p_ctx->valid_zc_count++;
                }

                if (is_observer != 0U)
                {
                    uint32_t tick_hz   = BldcMtrDrv_Hal_Tmr_GetTickFreqHz();
                    uint32_t pwm_ticks = tick_hz / Ctn_GetPwmFreqHz();
                    uint16_t adv_x10   = p_ctx->obs_advance_deg_x10;
                    if (adv_x10 == 0U)
                    {
                        /* Auto speed-scheduled residual advance: O(1) PCHIP LUT indexed by
                         * electrical speed (eRPM, pole-pair agnostic) with linear sub-knot
                         * interpolation; fixed pipeline latency is compensated in zcComp_q15. */
                        uint32_t elec_rpm = (p_ctx->bemf_obs_out.speedEstRpm > 0)
                                          ? (uint32_t)p_ctx->bemf_obs_out.speedEstRpm
                                          : ((uint32_t)p_ctx->speed_rpm * (uint32_t)MOTOR_CFG_POLE_PAIRS);
                        if (elec_rpm <= BEMFOBS_ADV_LUT_ERPM_MIN)
                        {
                            adv_x10 = BemfObs_AdvLut_x10[0U];
                        }
                        else
                        {
                            uint32_t rel = elec_rpm - BEMFOBS_ADV_LUT_ERPM_MIN;
                            uint32_t idx = rel / BEMFOBS_ADV_LUT_ERPM_STEP;
                            if (idx >= (BEMFOBS_ADV_LUT_LEN - 1U))
                            {
                                adv_x10 = BemfObs_AdvLut_x10[BEMFOBS_ADV_LUT_LEN - 1U];
                            }
                            else
                            {
                                int32_t rem = (int32_t)(rel - (idx * BEMFOBS_ADV_LUT_ERPM_STEP));
                                int32_t y0  = (int32_t)BemfObs_AdvLut_x10[idx];
                                int32_t y1  = (int32_t)BemfObs_AdvLut_x10[idx + 1U];
                                adv_x10 = (uint16_t)(y0 + (((y1 - y0) * rem) / (int32_t)BEMFOBS_ADV_LUT_ERPM_STEP));
                            }
                        }
                    }
                    else if (adv_x10 > 300U)
                    {
                        adv_x10 = 300U;
                    }
                    if (adv_x10 >= 300U)
                    {
                        countdown_ticks = 0U;
                    }
                    else if (p_ctx->bemf_obs_out.speedEstRpm > 0)
                    {
                        /* Use IIR-filtered speedEstRpm (smoothed by speedShift) instead of
                         * raw single-sector zcPeriod_q15 to eliminate high-RPM timing jitter. */
                        int64_t per_ticks = (int64_t)((10ULL * (uint64_t)tick_hz) /
                                                      (uint64_t)(uint32_t)p_ctx->bemf_obs_out.speedEstRpm);
                        int64_t age_ticks = ((int64_t)p_ctx->bemf_obs_out.zcAge_q15 * (int64_t)pwm_ticks) / 32768LL;
                        int64_t rem_ticks = ((per_ticks * (int64_t)(300U - adv_x10)) / 600LL) - age_ticks;
                        countdown_ticks   = (rem_ticks > 0LL) ? (uint32_t)rem_ticks : 0U;
                    }
                    else if (p_ctx->bemf_obs_out.zcPeriod_q15 > 0)
                    {
                        int64_t per_ticks = ((int64_t)p_ctx->bemf_obs_out.zcPeriod_q15 * (int64_t)pwm_ticks) >> 15;
                        int64_t age_ticks = ((int64_t)p_ctx->bemf_obs_out.zcAge_q15 * (int64_t)pwm_ticks) / 32768LL;
                        int64_t rem_ticks = ((per_ticks * (int64_t)(300U - adv_x10)) / 600LL) - age_ticks;
                        countdown_ticks   = (rem_ticks > 0LL) ? (uint32_t)rem_ticks : 0U;
                    }
                    else
                    {
                        int32_t d_q15   = p_ctx->bemf_obs_out.commDelay_q15;
                        countdown_ticks = (d_q15 > 0)
                                        ? (uint32_t)(((uint64_t)(uint32_t)d_q15 * (uint64_t)pwm_ticks) >> 15U)
                                        : 0U;
                    }
                }
                else
                {
                    countdown_ticks = Q15_MulU32(p_ctx->sector_period_ticks,
                                                 p_ctx->delay_frac_q15);
                }
                p_ctx->last_countdown_ticks = countdown_ticks;

                /* Commutation-to-commutation period (bounded to 20 ms max to prevent
                 * any overflow/underflow from ever zeroing speed_rpm). */
                if ((is_observer != 0U) && (p_ctx->bemf_obs_out.zcPeriod_q15 > 0))
                {
                    uint32_t pwm_ticks = BldcMtrDrv_Hal_Tmr_GetTickFreqHz() / Ctn_GetPwmFreqHz();
                    phase_t = (uint32_t)(((uint64_t)(uint32_t)p_ctx->bemf_obs_out.zcPeriod_q15 *
                                          (uint64_t)pwm_ticks) >> 15U);
                }
                else
                {
                    phase_t = elapsed + countdown_ticks;
                }
                if ((phase_t > 0U) && (phase_t <= (20000U * ticks_per_us)))
                {
                    diff_t = (phase_t > p_ctx->sector_period_ticks)
                           ? (phase_t - p_ctx->sector_period_ticks)
                           : (p_ctx->sector_period_ticks - phase_t);
                    if ((p_ctx->sector_period_ticks == 0U) ||
                        ((diff_t * 100U) > (p_ctx->sector_period_ticks * 30U)))
                    {
                        /* bldc-legacy ctnRpmFilterReInitThreshold_u8 = 30% */
                        p_ctx->sector_period_ticks = phase_t;
                    }
                    else
                    {
                        p_ctx->sector_period_ticks =
                            ((p_ctx->sector_period_ticks * 3U) + phase_t) >> 2U;
                    }
                    p_ctx->speed_rpm = Ctn_ComputeRpmFromTicks(p_ctx->sector_period_ticks);
                }
                if ((is_observer != 0U) && (p_ctx->bemf_obs_out.speedEstRpm > 0))
                {
                    /* Authoritative observer speed estimate prevents PI speed runaway. */
                    p_ctx->speed_rpm = (uint16_t)(p_ctx->bemf_obs_out.speedEstRpm /
                                                  (int32_t)MOTOR_CFG_POLE_PAIRS);
                }

                if (countdown_ticks == 0U)
                {
                    /* 30.0 deg phase advance: commutate immediately on ZC. */
                    p_ctx->step_zc_pending = 0U;
                    if (p_ctx->diag_zc_steps < 0xFFFFU) { p_ctx->diag_zc_steps++; }
                    Ctn_AdvanceSectorAndApply(p_ctx);
                    BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(
                        Ctn_GetClosedLoopSafetyTimeoutTicks(p_ctx, ticks_per_us));
                }
                else
                {
                    p_ctx->step_zc_pending = 1U;
                    BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(countdown_ticks);
                }
            }
            return;
        }
    }
#endif

    /* 0. ZC-synchronized open-loop startup (3-pin SW_XOR) has its own path
     *    (hardware comparators only; observer uses 1-bit virtual XOR). */
    if ((is_observer == 0U) &&
        (p_ctx->startup_sync_en != 0U) && (p_ctx->closed_loop_en == 0U) &&
        (BldcMtrDrv_Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN))
    {
        Ctn_OnStartupZcEvent(p_ctx, edge, timestamp_ticks);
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
        uint32_t ticks_per_us;
        tick_hz          = BldcMtrDrv_Hal_Tmr_GetTickFreqHz();
        ticks_per_us     = tick_hz / 1000000U;
        min_blank_ticks  = (uint32_t)MOTOR_CFG_ZC_BLANKING_MIN_US * ticks_per_us;
        max_blank_ticks  = 300U * ticks_per_us;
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
            if (is_observer == 0U)
            {
                BldcMtrDrv_Hal_Gpio_RejectZcEdge();
            }
            return; /* Ignore flyback demagnetization glitch */
        }
    }

    /* 2. Validate alternating rising/falling XOR square-wave polarity and
     *    (in 3-pin SW_XOR mode) confirm the 3-bit code advanced in the
     *    commanded direction so residual wrong-way momentum can never hand off
     *    or corrupt closed-loop sector tracking. */
    {
        uint8_t step_exact = 1U;

        if ((is_observer == 0U) &&
            (BldcMtrDrv_Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN))
        {
            uint8_t code = Ctn_ReadCompCode3Pin();
            if ((code == 0U) || (code >= 7U))
            {
                BldcMtrDrv_Hal_Gpio_RejectZcEdge();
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
    p_ctx->last_zc_us    = BldcMtrDrv_Hal_Tmr_GetUs();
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
        if ((is_observer == 0U) &&
            (BldcMtrDrv_Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN))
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
                    BldcMtrDrv_Hal_Tmr_StopCommCountdown();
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
        if ((is_observer == 0U) &&
            (BldcMtrDrv_Hal_Gpio_GetBemfSampleMode() == HAL_BEMF_SAMPLE_PWM_16KHZ))
        {
            /* Subtract mean half-period ZC sampling latency so closed-loop
             * commutation phase stays zero-mean centered across 16/20/24 kHz.
             * (Observer timestamps already include sub-period zcAge_q15 compensation.) */
            uint32_t half_pwm_ticks = BldcMtrDrv_Hal_Tmr_GetTickFreqHz() / (2U * Ctn_GetPwmFreqHz());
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
            BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(countdown_ticks);
        }
    }
}

/**
 * @brief         BEMF XOR rising/falling edge capture ISR callback from HAL GPIO.
 *                Ignored when CTN_BEMF_SRC_OBSERVER is selected; otherwise delegates
 *                to Ctn_HandleVirtualXorEvent().
 * @param[in]     edge             Detected BEMF XOR edge polarity (rising or falling).
 * @param[in]     timestamp_ticks  Free-running CPU/timer tick timestamp of the edge.
 * @param[in,out] p_user_ctx       Opaque pointer to the Ctn_t instance handle.
 */
void Ctn_OnBemfZcIsr(Hal_Gpio_Edge_t edge,
                     uint32_t timestamp_ticks,
                     void *p_user_ctx)
{
    Ctn_t *p_ctx = (Ctn_t *)p_user_ctx;

    if ((p_ctx == NULL) || (p_ctx->bemf_source != CTN_BEMF_SRC_COMPARATOR))
    {
        return;
    }

    Ctn_HandleVirtualXorEvent(p_ctx, edge, timestamp_ticks, 0U);
}

/**
 * @brief         One-shot commutation countdown timer expiry ISR callback.
 *                Advances and applies the next 6-step sector in closed-loop or
 *                ZC-synchronized open-loop startup, ignoring stale expiries after mode changes.
 * @param[in,out] p_user_ctx  Opaque pointer to the Ctn_t instance handle.
 */
void Ctn_OnCommTimerIsr(void *p_user_ctx)
{
    Ctn_t *p_ctx = (Ctn_t *)p_user_ctx;

    if (p_ctx == NULL)
    {
        return;
    }

#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
    {
        uint32_t ticks_per_us = BldcMtrDrv_Hal_Tmr_GetTickFreqHz() / 1000000U;
        if (p_ctx->closed_loop_en != 0U)
        {
            if (p_ctx->step_zc_pending == 0U)
            {
                if (p_ctx->diag_forced_steps < 0xFFFFU) { p_ctx->diag_forced_steps++; }
            }
            else
            {
                if (p_ctx->diag_zc_steps < 0xFFFFU) { p_ctx->diag_zc_steps++; }
            }
            p_ctx->step_zc_pending = 0U;
            Ctn_AdvanceSectorAndApply(p_ctx);
            /* Reload closed-loop safety timeout (6.4 ms comparator / 2x sector observer). */
            BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(
                Ctn_GetClosedLoopSafetyTimeoutTicks(p_ctx, ticks_per_us));
        }
        else if (p_ctx->startup_sync_en != 0U)
        {
            if (p_ctx->step_zc_pending == 0U)
            {
                /* Missed ZC during open-loop step: reset consecutive counter. */
                p_ctx->valid_zc_count = 0U;
                if (p_ctx->diag_forced_steps < 0xFFFFU) { p_ctx->diag_forced_steps++; }
            }
            else
            {
                if (p_ctx->diag_zc_steps < 0xFFFFU) { p_ctx->diag_zc_steps++; }
            }
            p_ctx->step_zc_pending = 0U;
            Ctn_AdvanceSectorAndApply(p_ctx);
            /* Reload bldc-legacy fixed startup commutation period (5.33 ms). */
            BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks((uint32_t)START_CFG_DWELL_INIT_US * ticks_per_us);
        }
        return;
    }
#endif

    if (p_ctx->closed_loop_en != 0U)
    {
        Ctn_AdvanceSectorAndApply(p_ctx);
    }
    else if ((p_ctx->startup_sync_en != 0U) && (p_ctx->step_zc_pending != 0U))
    {
        /* ZC-scheduled open-loop commutation. */
        p_ctx->step_zc_pending = 0U;
        if (p_ctx->diag_zc_steps < 0xFFFFU)
        {
            p_ctx->diag_zc_steps++;
        }
        Ctn_AdvanceSectorAndApply(p_ctx);
    }
    else
    {
        /* Stale expiry after mode change: ignore. */
    }
}
