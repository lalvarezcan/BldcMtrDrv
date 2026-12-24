/**
 * @file    Core/Mtr/Mtr.c
 * @brief   Sensorless BLDC Motor State Machine (States 0..5 + 6 FAULT).
 */

#include "Mtr.h"
#include "Motor_Cfg.h"
#include "Start_Cfg.h"
#include "BldcMtrDrv_Hal_adc.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include "BldcMtrDrv_Hal_irq.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include <stddef.h>

/* --------------------------------------------------------------------------
 * Private ISR callbacks registered into HAL / Ctn
 * -------------------------------------------------------------------------- */

/**
 * @brief         ISR callback invoked by Ctn on fast sub-cycle electrical faults (e.g. OC).
 * @param[in]     fault_flags  Bitmask of MTR_FAULT_* flags reported by Ctn.
 * @param[in,out] p_user_ctx   Opaque pointer to the owning Mtr_t instance handle.
 */
static void Mtr_OnCtnFaultIsr(uint16_t fault_flags, void *p_user_ctx)
{
    Mtr_t *p_ctx = (Mtr_t *)p_user_ctx;
    if (p_ctx != NULL)
    {
        /* Accumulate fault bits for deferred FSM transition in Mtr_Step(). */
        p_ctx->isr_fault_pending = (uint16_t)(p_ctx->isr_fault_pending | fault_flags);
    }
}

/**
 * @brief         ISR callback invoked by HAL GPIO on external gate-driver fault (INTN).
 * @param[in,out] p_user_ctx  Opaque pointer to the owning Mtr_t instance handle.
 */
static void Mtr_OnGpioFaultIsr(void *p_user_ctx)
{
    Mtr_NotifyExternalFault((Mtr_t *)p_user_ctx);
}

/* --------------------------------------------------------------------------
 * Private state transition helpers
 * -------------------------------------------------------------------------- */

/**
 * @brief         Immediately de-energize the 3-phase bridge and halt commutation timers.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 */
static void Mtr_DisablePowerStage(Mtr_t *p_ctx)
{
    /* Disarm current limiter, closed-loop scheduling, and ZC IRQs before gating off. */
    Ctn_SetCurrentLimit(&p_ctx->ctn, 0);
    Ctn_SetClosedLoop(&p_ctx->ctn, 0U);
    Ctn_SetZcMonitoring(&p_ctx->ctn, 0U);
    BldcMtrDrv_Hal_Tmr_StopCommCountdown();
    BldcMtrDrv_Hal_Pwm_AllOff();

    if ((p_ctx->gatedrv.p_ops != NULL) &&
        (p_ctx->gatedrv.p_ops->set_stage_enable != NULL))
    {
        (void)p_ctx->gatedrv.p_ops->set_stage_enable(p_ctx->gatedrv.p_ctx, 0U);
    }
}

/**
 * @brief         Transition FSM to MTR_STATE_STANDSTILL (State 0) with outputs off.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 */
static void Mtr_EnterStandstill(Mtr_t *p_ctx)
{
    Mtr_DisablePowerStage(p_ctx);
    Ctn_ResetZcTracker(&p_ctx->ctn, 0U);
#if (MOTOR_CFG_PWM_FREQ_HZ > MOTOR_CFG_PWM_FREQ_16KHZ_HZ)
    /* Return to 16 kHz at standstill so next startup & low-RPM operation have wide HS-ON pulses. */
    (void)Ctn_SetPwmFreqHz(&p_ctx->ctn, HAL_PWM_FREQ_16KHZ);
#endif
    p_ctx->stall_miss_counter = 0U;
    p_ctx->state              = MTR_STATE_STANDSTILL;
}

#if (START_CFG_SKIP_IPD == 0U)
/**
 * @brief         Transition FSM to MTR_STATE_INDUCTANCE_SENSE (State 1) for IPD probing.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @param[in]     dir    Commanded rotation direction latched for this start cycle.
 */
static void Mtr_EnterInductanceSense(Mtr_t *p_ctx, Ctn_Direction_t dir)
{
    if ((p_ctx->gatedrv.p_ops != NULL) &&
        (p_ctx->gatedrv.p_ops->set_stage_enable != NULL))
    {
        (void)p_ctx->gatedrv.p_ops->set_stage_enable(p_ctx->gatedrv.p_ctx, 1U);
    }

    p_ctx->active_dir = dir;
    Ctn_SetDirection(&p_ctx->ctn, dir);
    Ctn_SetClosedLoop(&p_ctx->ctn, 0U);
    Ctn_SetZcMonitoring(&p_ctx->ctn, 0U);
    Ctn_SetCurrentLimit(&p_ctx->ctn, 0); /* IPD needs exact pulse duty */
    (void)Ipd_Init(&p_ctx->ipd, &p_ctx->ctn);
    p_ctx->state = MTR_STATE_INDUCTANCE_SENSE;
}
#endif

/**
 * @brief         Transition FSM to MTR_STATE_ALIGN (State 2) to pull rotor to a known sector.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 */
static void Mtr_EnterAlign(Mtr_t *p_ctx)
{
    if ((p_ctx->gatedrv.p_ops != NULL) &&
        (p_ctx->gatedrv.p_ops->set_stage_enable != NULL))
    {
        (void)p_ctx->gatedrv.p_ops->set_stage_enable(p_ctx->gatedrv.p_ctx, 1U);
    }

    Ctn_SetClosedLoop(&p_ctx->ctn, 0U);
    Ctn_SetZcMonitoring(&p_ctx->ctn, 0U);
    Ctn_SetCurrentLimit(&p_ctx->ctn, ALIGN_CFG_CURRENT_LIMIT_MA);
    (void)Align_Init(&p_ctx->align,
                     &p_ctx->ctn,
                     p_ctx->align_mode,
                     p_ctx->align_fixed_sector);
    p_ctx->state = MTR_STATE_ALIGN;
}

/**
 * @brief         Transition FSM to MTR_STATE_OPEN_LOOP (State 3) from a known rotor sector.
 * @param[in,out] p_ctx           Pointer to the motor controller instance handle.
 * @param[in]     initial_sector  Starting rotor sector (0..5) from IPD or Align.
 */
static void Mtr_EnterOpenLoop(Mtr_t *p_ctx, uint8_t initial_sector)
{
    Ctn_SetDirection(&p_ctx->ctn, p_ctx->active_dir);
    Ctn_SetClosedLoop(&p_ctx->ctn, 0U);
    Ctn_SetCurrentLimit(&p_ctx->ctn, START_CFG_CURRENT_LIMIT_MA);
    (void)Strt_Init(&p_ctx->strt, &p_ctx->ctn, initial_sector, p_ctx->active_dir);
    p_ctx->open_loop_start_us = BldcMtrDrv_Hal_Tmr_GetUs();
    p_ctx->state              = MTR_STATE_OPEN_LOOP;
}

/**
 * @brief  Compute the speed-scheduled cycle-by-cycle current/torque limit [mA].
 *         Caps low-RPM torque (<= 1000 RPM) to prevent bench PSU Vbus collapse
 *         and linearly ramps up to MOTOR_CFG_RUN_CURRENT_LIMIT_MA by 2500 RPM.
 */
static int32_t Mtr_ComputeScheduledCurrentLimit(const Mtr_t *p_ctx, uint16_t speed_rpm)
{
    int32_t lo = p_ctx->low_rpm_ilim_mA;
    int32_t hi = MOTOR_CFG_RUN_CURRENT_LIMIT_MA;

    if ((lo <= 0) || (lo >= hi))
    {
        return hi;
    }
    if (speed_rpm <= MOTOR_CFG_LOW_RPM_ILIM_START_RPM)
    {
        return lo;
    }
    if (speed_rpm >= MOTOR_CFG_LOW_RPM_ILIM_END_RPM)
    {
        return hi;
    }
    return lo + (int32_t)(((int64_t)(hi - lo) *
                           (int64_t)(speed_rpm - MOTOR_CFG_LOW_RPM_ILIM_START_RPM)) /
                          (int64_t)(MOTOR_CFG_LOW_RPM_ILIM_END_RPM - MOTOR_CFG_LOW_RPM_ILIM_START_RPM));
}

/**
 * @brief         Transition FSM to MTR_STATE_RUNNING (State 4) in closed-loop BEMF ZC mode.
 * @param[in,out] p_ctx         Pointer to the motor controller instance handle.
 * @param[in]     initial_duty  Commanded PWM duty cycle in permille (0..1000) at handoff.
 */
static void Mtr_EnterRunning(Mtr_t *p_ctx, uint16_t initial_duty)
{
    Ctn_Measurements_t meas;
    Ctn_GetMeasurements(&p_ctx->ctn, &meas);
    Ctn_SetDirection(&p_ctx->ctn, p_ctx->active_dir);
    Ctn_SetCurrentLimit(&p_ctx->ctn, Mtr_ComputeScheduledCurrentLimit(p_ctx, meas.speed_rpm));
    Ctn_SetDuty(&p_ctx->ctn, initial_duty);
    Ctn_SetZcMonitoring(&p_ctx->ctn, 1U);
    Ctn_SetClosedLoop(&p_ctx->ctn, 1U);
    p_ctx->stall_miss_counter  = 0U;
    p_ctx->stall_last_check_us = BldcMtrDrv_Hal_Tmr_GetUs();
    p_ctx->state               = MTR_STATE_RUNNING;
}

/**
 * @brief         Transition FSM to MTR_STATE_STALL (State 5) and disable the power stage.
 * @param[in,out] p_ctx         Pointer to the motor controller instance handle.
 * @param[in]     stall_reason  Fault bitmask identifying the stall cause (e.g. MTR_FAULT_STALL).
 */
static void Mtr_EnterStall(Mtr_t *p_ctx, uint16_t stall_reason)
{
    Mtr_DisablePowerStage(p_ctx);
    p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags | stall_reason);
    p_ctx->state       = MTR_STATE_STALL;
}

/**
 * @brief         Transition FSM to latched MTR_STATE_FAULT (State 6) with outputs off.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 */
static void Mtr_EnterFault(Mtr_t *p_ctx)
{
    Mtr_DisablePowerStage(p_ctx);
    p_ctx->state = MTR_STATE_FAULT;
}

/**
 * @brief         Evaluate DC bus over/under-voltage and overcurrent protection thresholds.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @param[in]     p_m    Pointer to the latest atomic measurement snapshot.
 */
static void Mtr_CheckProtections(Mtr_t *p_ctx, const Ctn_Measurements_t *p_m)
{
    /* Bus over-voltage protection (regenerative surge or supply fault). */
    if (p_m->vbus_mV > MOTOR_CFG_VBUS_OV_THRESH_MV)
    {
        p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags | MTR_FAULT_VBUS_OV);
        Mtr_EnterFault(p_ctx);
        return;
    }
    /* Bus under-voltage protection (brownout / gate-drive UVLO margin). */
    if (p_m->vbus_mV < MOTOR_CFG_VBUS_UV_THRESH_MV)
    {
        p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags | MTR_FAULT_VBUS_UV);
        Mtr_EnterFault(p_ctx);
        return;
    }
    /* Main-loop backup check for bidirectional phase overcurrent. */
    if ((p_m->current_mA > MOTOR_CFG_OC_THRESH_MA) ||
        (p_m->current_mA < -MOTOR_CFG_OC_THRESH_MA))
    {
        p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags | MTR_FAULT_OVERCURRENT);
        Mtr_EnterFault(p_ctx);
    }
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */

/**
 * @brief      Initialize the motor controller, sub-modules, HAL callbacks, and gate driver.
 * @param[out] p_ctx          Pointer to the motor controller instance handle.
 * @param[in]  p_gatedrv      Pointer to the pluggable gate-driver interface handle.
 * @param[in]  p_initial_cal  Pointer to the initial analog sensor calibration parameters.
 * @return     HAL_OK on success, HAL_ERR_PARAM on NULL pointer, or sub-module/driver error.
 */
Hal_Status_t Mtr_Init(Mtr_t *p_ctx,
                      const GateDrv_If_t *p_gatedrv,
                      const Sense_Cal_t *p_initial_cal)
{
    Hal_Status_t st;

    if ((p_ctx == NULL) || (p_gatedrv == NULL) ||
        (p_gatedrv->p_ops == NULL) || (p_initial_cal == NULL))
    {
        return HAL_ERR_PARAM;
    }

    p_ctx->gatedrv             = *p_gatedrv;
    p_ctx->state               = MTR_STATE_STANDSTILL;
    p_ctx->cmd_duty            = 0U;
    p_ctx->cmd_dir             = CTN_DIR_FORWARD;
    p_ctx->active_dir          = CTN_DIR_FORWARD;
    p_ctx->align_mode          = ALIGN_CFG_DEFAULT_MODE;
    p_ctx->align_fixed_sector  = ALIGN_CFG_FIXED_SECTOR;
    p_ctx->align.prng_state    = 0x13579BDFUL;
    p_ctx->fault_flags         = MTR_FAULT_NONE;
    p_ctx->open_loop_start_us  = 0U;
    p_ctx->stall_last_check_us = 0U;
    p_ctx->stall_miss_counter  = 0U;
    p_ctx->low_rpm_ilim_mA     = MOTOR_CFG_LOW_RPM_CURRENT_LIMIT_MA;
    p_ctx->isr_fault_pending   = MTR_FAULT_NONE;

    BldcMtrDrv_Hal_Tmr_StopCommCountdown();
    BldcMtrDrv_Hal_Pwm_AllOff();
#if (MOTOR_CFG_PWM_FREQ_HZ > MOTOR_CFG_PWM_FREQ_16KHZ_HZ)
    /* Start at 16 kHz for wide low-RPM CSA pulses; shifts up to MOTOR_CFG_PWM_FREQ_HZ >= 800 RPM. */
    (void)BldcMtrDrv_Hal_Pwm_SetFreqHz(HAL_PWM_FREQ_16KHZ);
#else
    (void)BldcMtrDrv_Hal_Pwm_SetFreqHz(MOTOR_CFG_PWM_FREQ_HZ);
#endif
    BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(MOTOR_CFG_PWM_DEAD_TIME_NS);
    (void)BldcMtrDrv_Hal_Pwm_SetMode(MOTOR_CFG_DEFAULT_PWM_MODE);

    st = Sense_Init(&p_ctx->sense, p_initial_cal);
    if (st != HAL_OK)
    {
        Mtr_EnterFault(p_ctx);
        return st;
    }

    st = Ctn_Init(&p_ctx->ctn,
                  &p_ctx->sense,
                  MOTOR_CFG_OC_THRESH_MA,
                  Mtr_OnCtnFaultIsr,
                  p_ctx);
    if (st != HAL_OK)
    {
        Mtr_EnterFault(p_ctx);
        return st;
    }

    /* Initialize gate driver / SBC FIRST (configures CSA direction & bias)
     * before arming the 16 kHz ADC overcurrent callback so POR CSA bias
     * (e.g. VCC1/2 = 2.5 V before switching to VCC1/5 = 1.0 V) cannot false-trip. */
    if (p_ctx->gatedrv.p_ops->init != NULL)
    {
        st = p_ctx->gatedrv.p_ops->init(p_ctx->gatedrv.p_ctx);
        if (st != HAL_OK)
        {
            p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags | MTR_FAULT_GATEDRV_INIT);
            Mtr_EnterFault(p_ctx);
            return st;
        }
    }

    /* Allow CSA output filter capacitor to settle to configured bias (~200 us). */
    BldcMtrDrv_Hal_Tmr_DelayNs(200000U);
    p_ctx->isr_fault_pending = MTR_FAULT_NONE;

    /* Register all event-driven callbacks into HAL (dependency inversion). */
    BldcMtrDrv_Hal_Adc_RegisterEocCb(Ctn_OnAdcCompleteIsr, &p_ctx->ctn);
    BldcMtrDrv_Hal_Gpio_RegisterZcCb(HAL_PIN_BEMF_XOR, Ctn_OnBemfZcIsr, &p_ctx->ctn);
    BldcMtrDrv_Hal_Tmr_RegisterCommCb(Ctn_OnCommTimerIsr, &p_ctx->ctn);
    BldcMtrDrv_Hal_Gpio_RegisterFaultCb(HAL_PIN_GATEDRV_FAULT, Mtr_OnGpioFaultIsr, p_ctx);

    BldcMtrDrv_Hal_Gpio_EnableFaultIrq(HAL_PIN_GATEDRV_FAULT);
    Mtr_EnterStandstill(p_ctx);
    return HAL_OK;
}

/**
 * @brief         Execute one iteration of the 7-state sensorless BLDC FSM (States 0..6).
 *                Drains ISR-pending faults first, then evaluates protections and state
 *                transitions (STANDSTILL -> IPD/ALIGN -> OPEN_LOOP -> RUNNING <-> STALL/FAULT).
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 */
void Mtr_Step(Mtr_t *p_ctx)
{
    Hal_IrqState_t     irq_state;
    uint16_t           pending_faults;
    uint16_t           cmd_duty;
    Ctn_Direction_t    cmd_dir;
    Ctn_Measurements_t meas;
    uint8_t            sector = 0U;
    Ipd_Result_t       ipd_res;
    uint32_t           now_us;

    if (p_ctx == NULL)
    {
        return;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    pending_faults           = p_ctx->isr_fault_pending;
    p_ctx->isr_fault_pending = MTR_FAULT_NONE;
    cmd_duty                 = p_ctx->cmd_duty;
    cmd_dir                  = p_ctx->cmd_dir;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    if (pending_faults != MTR_FAULT_NONE)
    {
        p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags | pending_faults);
        Mtr_EnterFault(p_ctx);
        return;
    }

    switch (p_ctx->state)
    {
        case MTR_STATE_STANDSTILL: /* State 0 */
            if (cmd_duty >= MOTOR_CFG_MIN_RUN_DUTY)
            {
                /* BemfObs v2.0 supports forward sector progression (+1 mod 6) only. */
                if ((cmd_dir == CTN_DIR_REVERSE) &&
                    (Ctn_GetBemfSource(&p_ctx->ctn) == CTN_BEMF_SRC_OBSERVER))
                {
                    break;
                }
#if (START_CFG_SKIP_IPD != 0U)
                p_ctx->active_dir = cmd_dir;
                Ctn_SetDirection(&p_ctx->ctn, cmd_dir);
#if (START_CFG_SKIP_ALIGN != 0U)
                if ((p_ctx->gatedrv.p_ops != NULL) &&
                    (p_ctx->gatedrv.p_ops->set_stage_enable != NULL))
                {
                    (void)p_ctx->gatedrv.p_ops->set_stage_enable(p_ctx->gatedrv.p_ctx, 1U);
                }
                Mtr_EnterOpenLoop(p_ctx, ALIGN_CFG_FIXED_SECTOR);
#else
                Mtr_EnterAlign(p_ctx);
#endif
#else
                Mtr_EnterInductanceSense(p_ctx, cmd_dir);
#endif
            }
            break;

        case MTR_STATE_INDUCTANCE_SENSE: /* State 1 */
            Ctn_GetMeasurements(&p_ctx->ctn, &meas);
            Mtr_CheckProtections(p_ctx, &meas);
            if (p_ctx->state != MTR_STATE_INDUCTANCE_SENSE)
            {
                break;
            }
            if (cmd_duty < MOTOR_CFG_STALL_RESET_DUTY)
            {
                Mtr_EnterStandstill(p_ctx);
                break;
            }

            ipd_res = Ipd_Step(&p_ctx->ipd, &sector);
            if (ipd_res == IPD_RESULT_OK)
            {
                /* Known rotor sector detected -> jump straight to Open-Loop (3). */
                Mtr_EnterOpenLoop(p_ctx, sector);
            }
            else if (ipd_res == IPD_RESULT_FAIL)
            {
                /* Inconclusive inductance contrast -> fall back to Forced Align (2). */
                p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags | MTR_FAULT_IPD_INCONCLUSIVE);
                Mtr_EnterAlign(p_ctx);
            }
            break;

        case MTR_STATE_ALIGN: /* State 2 */
            Ctn_GetMeasurements(&p_ctx->ctn, &meas);
            Mtr_CheckProtections(p_ctx, &meas);
            if (p_ctx->state != MTR_STATE_ALIGN)
            {
                break;
            }
            if (cmd_duty < MOTOR_CFG_STALL_RESET_DUTY)
            {
                Mtr_EnterStandstill(p_ctx);
                break;
            }

            if (Align_Step(&p_ctx->align, &sector) != 0U)
            {
                Mtr_EnterOpenLoop(p_ctx, sector);
            }
            break;

        case MTR_STATE_OPEN_LOOP: /* State 3 */
            Ctn_GetMeasurements(&p_ctx->ctn, &meas);
            Mtr_CheckProtections(p_ctx, &meas);
            if (p_ctx->state != MTR_STATE_OPEN_LOOP)
            {
                break;
            }
            if (cmd_duty < MOTOR_CFG_STALL_RESET_DUTY)
            {
                Mtr_EnterStandstill(p_ctx);
                break;
            }

            if ((BldcMtrDrv_Hal_Tmr_GetUs() - p_ctx->open_loop_start_us) >
                ((uint32_t)MOTOR_CFG_START_TIMEOUT_MS * 1000UL))
            {
                Mtr_EnterStall(p_ctx, MTR_FAULT_START_TIMEOUT);
                break;
            }

            if (Strt_Step(&p_ctx->strt) != 0U)
            {
                Mtr_EnterRunning(p_ctx, cmd_duty);
            }
            break;

        case MTR_STATE_RUNNING: /* State 4 */
            Ctn_GetMeasurements(&p_ctx->ctn, &meas);
            Mtr_CheckProtections(p_ctx, &meas);
            if (p_ctx->state != MTR_STATE_RUNNING)
            {
                break;
            }

            /* Coast-to-stop on low duty (< 2.0%) or direction reversal request.
             * Also detect rotor stop via ZC inactivity (>40 ms -> <35 RPM on 7pp)
             * because meas.speed_rpm only refreshes on ZC edges. */
            if ((cmd_duty < MOTOR_CFG_STALL_RESET_DUTY) || (cmd_dir != p_ctx->active_dir))
            {
#if (CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U)
                Mtr_EnterStandstill(p_ctx);
#else
                uint32_t last_zc_us = Ctn_GetLastZcUs(&p_ctx->ctn);
                uint32_t coast_since_zc_us = BldcMtrDrv_Hal_Tmr_GetUs() - last_zc_us;
                if ((meas.speed_rpm <= MOTOR_CFG_COAST_STOP_RPM) ||
                    (coast_since_zc_us >= 40000UL))
                {
                    Mtr_EnterStandstill(p_ctx);
                }
                else
                {
                    Ctn_SetDuty(&p_ctx->ctn, 0U);
                }
#endif
                break;
            }

            /* Propagate live duty cycle (0..1000, 0.1% resolution) and
             * speed-scheduled cycle-by-cycle current/torque limit. */
            Ctn_SetDuty(&p_ctx->ctn, cmd_duty);
            Ctn_SetCurrentLimit(&p_ctx->ctn, Mtr_ComputeScheduledCurrentLimit(p_ctx, meas.speed_rpm));

#if (MOTOR_CFG_PWM_FREQ_HZ > MOTOR_CFG_PWM_FREQ_16KHZ_HZ)
            /* Adaptive PWM frequency gear-shift with 100 RPM hysteresis & 150 ms debounce:
             *   - >= MOTOR_CFG_PWM_SHIFT_UP_RPM (800 RPM) -> 20 kHz / 24 kHz
             *   - <= MOTOR_CFG_PWM_SHIFT_DN_RPM (700 RPM) -> 16 kHz
             * Never shift while braking/coasting (cmd_duty < 80 permille drops below
             * BemfObs dutyMin=50 and saturates the unidirectional CSA). Wait until
             * motoring duty and observer lock (valid != 0, zcOkCount >= 8) are steady. */
            {
                static uint32_t s_shift_arm_us = 0U;
                static uint8_t  s_shift_dir    = 0U; /* 0 = none, 1 = up, 2 = down */
                uint32_t        cur_hz         = BldcMtrDrv_Hal_Pwm_GetFreqHz();
                uint8_t         want_dir       = 0U;
                uint8_t         motoring_ok    = (cmd_duty >= 80U) ? 1U : 0U;

                if ((motoring_ok != 0U) &&
                    (Ctn_GetBemfSource(&p_ctx->ctn) == CTN_BEMF_SRC_OBSERVER))
                {
                    BemfObs_OutType obs_out;
                    Ctn_GetBemfObsOut(&p_ctx->ctn, &obs_out);
                    if ((obs_out.valid == 0U) || (obs_out.zcOkCount < 8U))
                    {
                        motoring_ok = 0U;
                    }
                }

                if (motoring_ok != 0U)
                {
                    if ((cur_hz == (uint32_t)HAL_PWM_FREQ_16KHZ) &&
                        (meas.speed_rpm >= MOTOR_CFG_PWM_SHIFT_UP_RPM))
                    {
                        want_dir = 1U;
                    }
                    else if ((cur_hz > (uint32_t)HAL_PWM_FREQ_16KHZ) &&
                             (meas.speed_rpm <= MOTOR_CFG_PWM_SHIFT_DN_RPM))
                    {
                        want_dir = 2U;
                    }
                }

                if (want_dir == 0U)
                {
                    s_shift_dir = 0U;
                }
                else if (want_dir != s_shift_dir)
                {
                    s_shift_dir    = want_dir;
                    s_shift_arm_us = BldcMtrDrv_Hal_Tmr_GetUs();
                }
                else if ((BldcMtrDrv_Hal_Tmr_GetUs() - s_shift_arm_us) >= 150000UL)
                {
                    uint32_t target_hz = (want_dir == 1U)
                                       ? (uint32_t)MOTOR_CFG_PWM_FREQ_HZ
                                       : (uint32_t)HAL_PWM_FREQ_16KHZ;
                    (void)Ctn_SetPwmFreqHz(&p_ctx->ctn, target_hz);
                    s_shift_dir = 0U;
                }
            }
#endif

            /* Zero-crossing stall watchdog counter:
             * If no valid ZC is observed before stall counter/timeout expires -> STALL (5).
             * Read last_zc_us BEFORE now_us so a ZC ISR firing in between cannot
             * make last_zc_us > now_us and cause unsigned underflow. */
            if (Ctn_ConsumeZcSeen(&p_ctx->ctn) != 0U)
            {
                p_ctx->stall_miss_counter  = 0U;
                p_ctx->stall_last_check_us = BldcMtrDrv_Hal_Tmr_GetUs();
            }
            else
            {
                uint32_t last_zc_us  = Ctn_GetLastZcUs(&p_ctx->ctn);
                uint32_t since_zc_us;
                uint32_t tick_hz     = BldcMtrDrv_Hal_Tmr_GetTickFreqHz();
                uint32_t exp_sec_us  = (tick_hz > 0U && meas.sector_period_ticks > 0U)
                                     ? (uint32_t)(((uint64_t)meas.sector_period_ticks * 1000000ULL) /
                                                  (uint64_t)tick_hz)
                                     : 5000U;
                now_us      = BldcMtrDrv_Hal_Tmr_GetUs();
                since_zc_us = now_us - last_zc_us;
                if (exp_sec_us < 1000U)
                {
                    exp_sec_us = 1000U;
                }

                if ((now_us - p_ctx->stall_last_check_us) >= exp_sec_us)
                {
                    p_ctx->stall_last_check_us = now_us;
                    if (p_ctx->stall_miss_counter < 0xFFFFU)
                    {
                        p_ctx->stall_miss_counter++;
                    }
                }

                if ((p_ctx->stall_miss_counter >= MOTOR_CFG_STALL_MISS_COUNT) ||
                    (since_zc_us >= ((uint32_t)MOTOR_CFG_STALL_TIMEOUT_MS * 1000UL)))
                {
                    Mtr_EnterStall(p_ctx, MTR_FAULT_STALL);
                }
            }
            break;

        case MTR_STATE_STALL: /* State 5 */
            /* Automatic recovery to STANDSTILL (0) once commanded duty < 20 (2.0%). */
            if (cmd_duty < MOTOR_CFG_STALL_RESET_DUTY)
            {
                p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags &
                                                (uint16_t)(~(MTR_FAULT_STALL |
                                                             MTR_FAULT_START_TIMEOUT |
                                                             MTR_FAULT_IPD_INCONCLUSIVE)));
                Mtr_EnterStandstill(p_ctx);
            }
            break;

        case MTR_STATE_FAULT: /* State 6 */
            /* Latched severe HW/electrical fault until explicit Mtr_ClearFault(). */
            break;

        default:
            Mtr_EnterFault(p_ctx);
            break;
    }
}

/**
 * @brief         Atomically update the commanded PWM duty cycle and rotation direction.
 * @param[in,out] p_ctx          Pointer to the motor controller instance handle.
 * @param[in]     duty_permille  Commanded duty cycle in permille (0..1000, clamped).
 * @param[in]     dir            Commanded rotation direction (CTN_DIR_FORWARD or REVERSE).
 */
void Mtr_SetCommand(Mtr_t *p_ctx, uint16_t duty_permille, Ctn_Direction_t dir)
{
    Hal_IrqState_t irq_state;

    if ((p_ctx == NULL) || (dir == CTN_DIR_UNKNOWN))
    {
        return;
    }
    if (duty_permille > HAL_PWM_DUTY_MAX)
    {
        duty_permille = HAL_PWM_DUTY_MAX;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->cmd_duty = duty_permille;
    p_ctx->cmd_dir  = dir;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
}

/**
 * @brief         Configure the forced alignment strategy used in MTR_STATE_ALIGN.
 * @param[in,out] p_ctx         Pointer to the motor controller instance handle.
 * @param[in]     align_mode    ALIGN_CFG_MODE_FIXED or ALIGN_CFG_MODE_RANDOM.
 * @param[in]     fixed_sector  Target sector (0..5) when @p align_mode is fixed.
 */
void Mtr_SetAlignConfig(Mtr_t *p_ctx, uint8_t align_mode, uint8_t fixed_sector)
{
    if (p_ctx == NULL)
    {
        return;
    }
    p_ctx->align_mode         = (align_mode == ALIGN_CFG_MODE_RANDOM)
                              ? ALIGN_CFG_MODE_RANDOM : ALIGN_CFG_MODE_FIXED;
    p_ctx->align_fixed_sector = (uint8_t)(fixed_sector % 6U);
}

/**
 * @brief         Configure comparator phase-shift compensation / electrical phase advance.
 * @param[in,out] p_ctx    Pointer to the motor controller instance handle.
 * @param[in]     deg_x10  Electrical phase advance in 0.1 deg units (0..300).
 */
void Mtr_SetPhaseAdvanceDegX10(Mtr_t *p_ctx, uint16_t deg_x10)
{
    if (p_ctx == NULL)
    {
        return;
    }
    Ctn_SetPhaseAdvanceDegX10(&p_ctx->ctn, deg_x10);
}

/**
 * @brief         Switch PWM modulation mode in both MCU HAL and external gate driver.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @param[in]     mode   Target PWM modulation mode (HAL_PWM_MODE_6PWM or 3PWM).
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if not stopped,
 *                or HAL/driver error code.
 */
Hal_Status_t Mtr_SetPwmMode(Mtr_t *p_ctx, Hal_PwmMode_t mode)
{
    Hal_Status_t st;

    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }
    if (p_ctx->state != MTR_STATE_STANDSTILL)
    {
        return HAL_ERR_BUSY; /* Mode switch permitted only at standstill */
    }

    st = BldcMtrDrv_Hal_Pwm_SetMode(mode);
    if (st != HAL_OK)
    {
        return st;
    }

    if ((p_ctx->gatedrv.p_ops != NULL) &&
        (p_ctx->gatedrv.p_ops->set_pwm_mode != NULL))
    {
        return p_ctx->gatedrv.p_ops->set_pwm_mode(p_ctx->gatedrv.p_ctx, mode);
    }
    return HAL_OK;
}

/**
 * @brief         Switch the virtual XOR BEMF signal source between real comparators
 *                and Core/BemfObs software observer (allowed only at standstill).
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @param[in]     src    Target BEMF source (CTN_BEMF_SRC_COMPARATOR or CTN_BEMF_SRC_OBSERVER).
 * @return        HAL_OK on success, HAL_ERR_PARAM if NULL/invalid, or HAL_ERR_BUSY if spinning.
 */
void Mtr_SetLowRpmCurrentLimit(Mtr_t *p_ctx, int32_t limit_mA)
{
    if (p_ctx != NULL)
    {
        p_ctx->low_rpm_ilim_mA = limit_mA;
    }
}

Hal_Status_t Mtr_SetBemfSource(Mtr_t *p_ctx, Ctn_BemfSource_t src)
{
    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }
    if (p_ctx->state == MTR_STATE_STANDSTILL)
    {
        return Ctn_SetBemfSource(&p_ctx->ctn, src);
    }
    if ((p_ctx->state == MTR_STATE_RUNNING) && (p_ctx->active_dir == CTN_DIR_FORWARD))
    {
        /* Bumpless live switch while running: require locked shadow observer
         * before handing commutation over from comparators to Core/BemfObs. */
        if (src == CTN_BEMF_SRC_OBSERVER)
        {
            BemfObs_OutType obs_out;
            int32_t         rpm_m;
            Ctn_GetBemfObsOut(&p_ctx->ctn, &obs_out);
            rpm_m = obs_out.speedEstRpm / (int32_t)MOTOR_CFG_POLE_PAIRS;
            if ((obs_out.zcOkCount < 4U) ||
                (obs_out.eHat_mV < 300) ||
                ((rpm_m > 0) && (obs_out.eHat_mV > (rpm_m * 12))))
            {
                return HAL_ERR_BUSY;
            }
        }
        return Ctn_SetBemfSource(&p_ctx->ctn, src);
    }
    return HAL_ERR_BUSY;
}

/**
 * @brief     Return the active virtual XOR BEMF signal source.
 * @param[in] p_ctx  Pointer to the motor controller instance handle.
 * @return    Active Ctn_BemfSource_t value (CTN_BEMF_SRC_COMPARATOR if NULL).
 */
Ctn_BemfSource_t Mtr_GetBemfSource(const Mtr_t *p_ctx)
{
    if (p_ctx == NULL)
    {
        return CTN_BEMF_SRC_COMPARATOR;
    }
    return Ctn_GetBemfSource(&p_ctx->ctn);
}

/**
 * @brief      Atomically copy the latest Core/BemfObs observer output snapshot.
 * @param[in]  p_ctx  Pointer to the motor controller instance handle.
 * @param[out] p_out  Pointer to the destination BemfObs_OutType structure.
 */
void Mtr_GetBemfObsOut(const Mtr_t *p_ctx, BemfObs_OutType *p_out)
{
    if ((p_ctx == NULL) || (p_out == NULL))
    {
        return;
    }
    Ctn_GetBemfObsOut(&p_ctx->ctn, p_out);
}

/**
 * @brief     Return the current motor controller FSM state.
 * @param[in] p_ctx  Pointer to the motor controller instance handle.
 * @return    Current Mtr_State_t value, or MTR_STATE_FAULT if @p p_ctx is NULL.
 */
Mtr_State_t Mtr_GetState(const Mtr_t *p_ctx)
{
    if (p_ctx == NULL)
    {
        return MTR_STATE_FAULT;
    }
    return p_ctx->state;
}

/**
 * @brief     Return the latched fault bitmask (MTR_FAULT_* flags).
 * @param[in] p_ctx  Pointer to the motor controller instance handle.
 * @return    Bitmask of active/latched faults, or 0 if @p p_ctx is NULL.
 */
uint16_t Mtr_GetFaultFlags(const Mtr_t *p_ctx)
{
    if (p_ctx == NULL)
    {
        return 0U;
    }
    return p_ctx->fault_flags;
}

/**
 * @brief     Atomically read the last commanded duty cycle.
 * @param[in] p_ctx  Pointer to the motor controller instance handle.
 * @return    Commanded duty cycle in permille (0..1000), or 0 if @p p_ctx is NULL.
 */
uint16_t Mtr_GetCommandDuty(const Mtr_t *p_ctx)
{
    Hal_IrqState_t irq_state;
    uint16_t duty;

    if (p_ctx == NULL)
    {
        return 0U;
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    duty = p_ctx->cmd_duty;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);
    return duty;
}

/**
 * @brief      Atomically copy live motor measurements from the commutation engine.
 * @param[in]  p_ctx  Pointer to the motor controller instance handle.
 * @param[out] p_out  Pointer to the destination measurement snapshot structure.
 */
void Mtr_GetMeasurements(const Mtr_t *p_ctx, Ctn_Measurements_t *p_out)
{
    if ((p_ctx == NULL) || (p_out == NULL))
    {
        return;
    }
    Ctn_GetMeasurements(&p_ctx->ctn, p_out);
}

/**
 * @brief      Copy open-loop startup diagnostics and polarity verdict of the last start.
 * @param[in]  p_ctx  Pointer to the motor controller instance handle.
 * @param[out] p_out  Pointer to the destination startup diagnostic structure.
 */
void Mtr_GetStartupDiag(const Mtr_t *p_ctx, Ctn_StartupDiag_t *p_out)
{
    if ((p_ctx == NULL) || (p_out == NULL))
    {
        return;
    }
    Ctn_GetStartupDiag(&p_ctx->ctn, p_out);
}

/**
 * @brief         Force an immediate transition to MTR_STATE_FAULT with the given fault mask.
 * @param[in,out] p_ctx        Pointer to the motor controller instance handle.
 * @param[in]     fault_flags  Bitmask of MTR_FAULT_* flags to latch.
 */
void Mtr_RequestFault(Mtr_t *p_ctx, uint16_t fault_flags)
{
    if (p_ctx == NULL)
    {
        return;
    }
    p_ctx->fault_flags = (uint16_t)(p_ctx->fault_flags | fault_flags);
    Mtr_EnterFault(p_ctx);
}

/**
 * @brief         ISR-safe handler for an external gate-driver hardware fault (INTN).
 *                Immediately shuts off PWM outputs and latches MTR_FAULT_GATEDRV_HW.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 */
void Mtr_NotifyExternalFault(Mtr_t *p_ctx)
{
    BldcMtrDrv_Hal_Tmr_StopCommCountdown();
    BldcMtrDrv_Hal_Pwm_AllOff();

    if (p_ctx != NULL)
    {
        p_ctx->ctn.closed_loop_en  = 0U;
        p_ctx->ctn.startup_sync_en = 0U;
        p_ctx->ctn.ilim_mA         = 0;
        p_ctx->isr_fault_pending  = (uint16_t)(p_ctx->isr_fault_pending | MTR_FAULT_GATEDRV_HW);
    }
}

/**
 * @brief         Explicitly clear latched faults and transition from MTR_STATE_FAULT
 *                to MTR_STATE_STANDSTILL when duty is below reset threshold and VBUS is valid.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @return        HAL_OK on recovery, HAL_ERR_PARAM if NULL, HAL_ERR_BUSY if duty is high,
 *                HAL_ERR_HW if VBUS is out of range, or gate-driver clear_faults error.
 */
Hal_Status_t Mtr_ClearFault(Mtr_t *p_ctx)
{
    Hal_IrqState_t     irq_state;
    Ctn_Measurements_t meas;
    uint16_t           cmd_duty;
    Hal_Status_t       st = HAL_OK;

    if (p_ctx == NULL)
    {
        return HAL_ERR_PARAM;
    }
    if (p_ctx->state != MTR_STATE_FAULT)
    {
        return HAL_OK;
    }

    cmd_duty = Mtr_GetCommandDuty(p_ctx);
    if (cmd_duty >= MOTOR_CFG_STALL_RESET_DUTY)
    {
        return HAL_ERR_BUSY; /* Duty must be < 20 (2.0%) before clearing fault */
    }

    Ctn_GetMeasurements(&p_ctx->ctn, &meas);
    if ((meas.vbus_mV > MOTOR_CFG_VBUS_OV_THRESH_MV) ||
        (meas.vbus_mV < MOTOR_CFG_VBUS_UV_THRESH_MV))
    {
        return HAL_ERR_HW;
    }

    if ((p_ctx->gatedrv.p_ops != NULL) &&
        (p_ctx->gatedrv.p_ops->clear_faults != NULL))
    {
        st = p_ctx->gatedrv.p_ops->clear_faults(p_ctx->gatedrv.p_ctx);
        if (st != HAL_OK)
        {
            return st;
        }
    }

    irq_state = BldcMtrDrv_Hal_Irq_EnterCritical();
    p_ctx->isr_fault_pending = MTR_FAULT_NONE;
    p_ctx->fault_flags       = MTR_FAULT_NONE;
    BldcMtrDrv_Hal_Irq_ExitCritical(irq_state);

    Mtr_EnterStandstill(p_ctx);
    return HAL_OK;
}

/**
 * @brief         Atomically update gate-driver CSA gain/direction and Sense calibration.
 * @param[in,out] p_ctx    Pointer to the motor controller instance handle.
 * @param[in]     gain_vv  Target current-sense amplifier gain in V/V.
 * @param[in]     dir      Target CSA direction mode (unidirectional or bidirectional).
 * @return        HAL_OK on success, HAL_ERR_UNSUPPORTED if unsupported, or driver/sense error.
 */
Hal_Status_t Mtr_SetCsaConfig(Mtr_t *p_ctx,
                              uint8_t gain_vv,
                              GateDrv_CsaDir_t dir)
{
    Sense_Cal_t  updated_cal;
    Hal_Status_t st;

    if ((p_ctx == NULL) ||
        (p_ctx->gatedrv.p_ops == NULL) ||
        (p_ctx->gatedrv.p_ops->set_csa_config == NULL))
    {
        return HAL_ERR_UNSUPPORTED;
    }

    updated_cal = p_ctx->sense.cal;
    st = p_ctx->gatedrv.p_ops->set_csa_config(p_ctx->gatedrv.p_ctx,
                                              gain_vv,
                                              dir,
                                              &updated_cal);
    if (st != HAL_OK)
    {
        return st;
    }

    return Sense_UpdateCal(&p_ctx->sense, &updated_cal);
}

/**
 * @brief         Delegate periodic gate-driver status polling / SPI cyclic task.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @return        HAL_OK on success or no-op, HAL_ERR_PARAM if NULL, or driver error.
 */
Hal_Status_t Mtr_ServiceGateDriver(Mtr_t *p_ctx)
{
    if ((p_ctx == NULL) || (p_ctx->gatedrv.p_ops == NULL))
    {
        return HAL_ERR_PARAM;
    }
    if (p_ctx->gatedrv.p_ops->cyclic_task == NULL)
    {
        return HAL_OK;
    }
    return p_ctx->gatedrv.p_ops->cyclic_task(p_ctx->gatedrv.p_ctx);
}

/**
 * @brief         Delegate external gate-driver / SBC watchdog servicing.
 * @param[in,out] p_ctx  Pointer to the motor controller instance handle.
 * @return        HAL_OK on success or no-op, HAL_ERR_PARAM if NULL, or driver error.
 */
Hal_Status_t Mtr_ServiceWatchdog(Mtr_t *p_ctx)
{
    if ((p_ctx == NULL) || (p_ctx->gatedrv.p_ops == NULL))
    {
        return HAL_ERR_PARAM;
    }
    if (p_ctx->gatedrv.p_ops->service_watchdog == NULL)
    {
        return HAL_OK;
    }
    return p_ctx->gatedrv.p_ops->service_watchdog(p_ctx->gatedrv.p_ctx);
}
