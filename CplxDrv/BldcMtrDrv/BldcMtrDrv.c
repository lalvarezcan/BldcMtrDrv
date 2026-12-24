/**
 * @file    CplxDrv/BldcMtrDrv/BldcMtrDrv.c
 * @brief   Driver Interaction Layer (DIL) adapter below AUTOSAR RTE, wired
 *          exclusively to Bsp/ and the portable CplxDrv/BldcMtrDrv/ complex
 *          driver (Core/ and Interfaces/). Zero direct MCU registers or SBC headers.
 */

#include "Bsp_Board.h"
#include "Motor_Cfg.h"
#include "Mtr.h"
#include "Telemetry.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "BldcMtrDrv_Hal_wdog.h"

#ifdef BLDCMTRDRV_AUTOSAR_RTE
#include "Rte_BldcMtrDrv.h"
#else
#define FUNC(rettype, memclass) rettype
#endif

/* Single motor & telemetry instances owned by the SW-C adapter. */
static Mtr_t       g_motor;
static Telemetry_t g_telemetry;

/* Live-watch / debugger control & monitor globals (usable in e2 studio Expressions). */
volatile uint16_t g_cmd_duty_permille = 0U; /**< Commanded duty: 0..1000 (0.0..100.0%, >=20 starts) */
volatile uint8_t  g_cmd_direction     = 0U; /**< 0 = Forward (CTN_DIR_FORWARD), 1 = Reverse         */
volatile uint8_t  g_cmd_clear_fault   = 0U; /**< Write 1 to clear latched FAULT (requires duty <20) */
volatile uint8_t  g_cmd_bemf_source   = MOTOR_CFG_BEMF_SRC_DEFAULT; /**< 0 = Comparators, 1 = BemfObs (applied at standstill) */
volatile uint16_t g_cmd_obs_advance_deg = 0U; /**< 0 = Auto eRPM residual LUT (3.9..5.3 deg + zcComp), 1..300 = Manual override (0.1 deg) */
volatile int32_t  g_cmd_low_rpm_ilim_mA = MOTOR_CFG_LOW_RPM_CURRENT_LIMIT_MA; /**< Tunable low-RPM (<=1000 RPM) current/torque limit [mA] */
volatile int32_t  g_mon_active_ilim_mA  = MOTOR_CFG_LOW_RPM_CURRENT_LIMIT_MA; /**< Active cycle-by-cycle current limit [mA]               */
volatile uint8_t  g_mon_bemf_source   = MOTOR_CFG_BEMF_SRC_DEFAULT; /**< Active Ctn_BemfSource_t (0 = Comparators, 1 = BemfObs) */
volatile uint8_t  g_mon_obs_scmp      = 0U; /**< Latest Core/BemfObs virtual comparator output sCmp */
volatile uint16_t g_mon_obs_speed_rpm = 0U; /**< Latest Core/BemfObs mechanical speed [RPM]         */
volatile int32_t  g_mon_obs_speed_erpm = 0; /**< Latest Core/BemfObs electrical speed estimate [RPM]*/
volatile uint8_t  g_mon_obs_zc_ok     = 0U; /**< Latest Core/BemfObs consecutive ZC ok count        */
volatile int32_t  g_mon_obs_ehat_mV   = 0;  /**< Latest Core/BemfObs estimated line BEMF [mV]       */
volatile int32_t  g_mon_obs_fhat_mV   = 0;  /**< Latest Core/BemfObs quadrature BEMF component [mV] */
volatile int32_t  g_mon_obs_ihat_mA   = 0;  /**< Latest Core/BemfObs filtered pair current [mA]     */
volatile uint16_t g_mon_obs_zc_deg    = 0U; /**< Shadow ZC angle inside 60 deg sector (ideal ~30)   */
volatile uint16_t g_mon_speed_rpm     = 0U; /**< Measured electrical/mechanical speed [RPM]         */
volatile int32_t  g_mon_current_mA    = 0;  /**< Measured shunt current [mA]                        */
volatile uint32_t g_mon_vbus_mV       = 0U; /**< Measured DC bus voltage [mV]                       */
volatile uint8_t  g_mon_state         = 0U; /**< Active Mtr_State_t (0..6)                          */
volatile uint16_t g_mon_fault_flags   = 0U; /**< Active fault bitmask                               */
volatile uint16_t g_mon_fault_flags_latch = 0U; /**< Sticky OR-latched fault bitmask (clear manually)   */
volatile uint16_t g_mon_last_fault_flags  = 0U; /**< Most recent non-zero fault bitmask                 */
volatile uint32_t g_mon_stall_cnt         = 0U; /**< Count of transitions into MTR_STATE_STALL (5)      */
volatile uint32_t g_mon_fault_cnt         = 0U; /**< Count of transitions into MTR_STATE_FAULT (6)      */
volatile uint32_t g_mon_pwm_freq_hz       = MOTOR_CFG_PWM_FREQ_HZ; /**< Active PWM carrier frequency [Hz] */
volatile uint32_t g_mon_heartbeat_1ms = 0U; /**< Increments every 1 ms when main loop is running    */
volatile uint8_t  g_mon_init_status   = 0U; /**< 1 = Init OK, 0xE1 = BSP fail, 0xE2 = Mtr/SPI fail  */
volatile int32_t  g_mon_peak_curr_mA  = 0;  /**< Latched peak |current_mA| for startup diagnostics  */
volatile uint8_t  g_mon_prev_state    = 0U; /**< Last non-FAULT state reached before FAULT          */
volatile uint8_t  g_mon_sector        = 0U; /**< Active commutation sector (0..5)                   */
volatile uint16_t g_mon_zc_count      = 0U; /**< Consecutive valid BEMF zero-crossings detected     */
/* Open-loop startup diagnostic (refreshed every 1 ms; kept after the attempt).
 * g_mon_diag_polarity: 0 = unknown, 1 = OK, 2 = INVERTED (flip
 * BSP_BEMF_COMP_INVERTED), 3 = unclear (noise or rotor not following). */
volatile uint16_t g_mon_diag_offset_hist[6]   = {0U}; /**< ZC decode offset vs forced sector    */
volatile uint16_t g_mon_diag_forced_steps     = 0U;   /**< Blind (timeout) commutations          */
volatile uint16_t g_mon_diag_zc_steps         = 0U;   /**< ZC-synchronized commutations          */
volatile uint16_t g_mon_diag_floating_rejects = 0U;   /**< Post-blank codes at a wrong position  */
volatile uint8_t  g_mon_diag_polarity         = 0U;   /**< Ctn_PolarityVerdict_t                 */

/**
 * @brief  Record pre-fault state and latch any transient STALL/FAULT transitions
 *         and fault bitmasks before SpeedController auto-recovery clears them.
 */
static void BldcMtrDrv_LatchStateAndFaults(void)
{
    static uint8_t s_prev_state = (uint8_t)MTR_STATE_STANDSTILL;
    uint8_t        st           = (uint8_t)Mtr_GetState(&g_motor);
    uint16_t       ff           = Mtr_GetFaultFlags(&g_motor);

    if ((st != (uint8_t)MTR_STATE_FAULT) && (st != (uint8_t)MTR_STATE_STANDSTILL))
    {
        g_mon_prev_state = st;
    }
    if (ff != 0U)
    {
        g_mon_fault_flags_latch = (uint16_t)(g_mon_fault_flags_latch | ff);
        g_mon_last_fault_flags  = ff;
    }
    if ((st == (uint8_t)MTR_STATE_STALL) && (s_prev_state != (uint8_t)MTR_STATE_STALL))
    {
        g_mon_stall_cnt++;
    }
    if ((st == (uint8_t)MTR_STATE_FAULT) && (s_prev_state != (uint8_t)MTR_STATE_FAULT))
    {
        g_mon_fault_cnt++;
    }
    s_prev_state = st;
}

/**
 * @brief  AUTOSAR Init Runnable: initializes BSP, GateDrv, Motor FSM, and Telemetry.
 *         Updates g_mon_init_status with progress breadcrumbs (0x10 -> 0x20 -> 0x30 -> 1)
 *         or error codes (0xE1 = BSP failure, 0xE2 = Mtr/SPI init failure) for SWD triage.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Init(void)
{
    GateDrv_If_t gatedrv;
    Sense_Cal_t  initial_cal;

    g_mon_init_status = 0x10U; /* Entered R_BldcMtrDrv_Init */
    if (Bsp_Init(&gatedrv, &initial_cal) != HAL_OK)
    {
        g_mon_init_status = 0xE1U;
        return;
    }

    g_mon_init_status = 0x20U; /* Bsp_Init OK */
    (void)Telemetry_Init(&g_telemetry, HAL_UART_PORT_TELEMETRY);

    g_mon_init_status = 0x30U; /* Calling Mtr_Init (TLE9563 SPI init) */
    if (Mtr_Init(&g_motor, &gatedrv, &initial_cal) != HAL_OK)
    {
        /* Snapshot fault state immediately so live-watch shows the root cause */
        g_mon_init_status = 0xE2U;
        g_mon_state       = (uint8_t)Mtr_GetState(&g_motor);
        g_mon_fault_flags = Mtr_GetFaultFlags(&g_motor);
        return;
    }
    g_mon_init_status = 1U;    /* Full initialization succeeded */
}

/**
 * @brief  Fast sub-millisecond runnable (e.g. 50 us): drains queued gate-driver SPI
 *         commands, steps IPD (150 us pulse) and Open-Loop commutation ramp with
 *         microsecond timing accuracy, and tracks peak current and pre-fault state.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_FastStep(void)
{
    Ctn_Measurements_t meas;
    int32_t            abs_i;

    /* Non-blocking drain of pending gate-driver SPI commands (0 busy-wait). */
    (void)Mtr_ServiceGateDriver(&g_motor);

    Mtr_Step(&g_motor);
    BldcMtrDrv_LatchStateAndFaults();

    /* Latch peak absolute shunt current observed during fast IPD / startup transients */
    Mtr_GetMeasurements(&g_motor, &meas);
    abs_i = (meas.current_mA >= 0) ? meas.current_mA : -meas.current_mA;
    if (abs_i > g_mon_peak_curr_mA)
    {
        g_mon_peak_curr_mA = abs_i;
    }
}

/**
 * @brief  AUTOSAR 1 ms Cyclic Runnable: consumes motor commands (RTE or live-watch),
 *         handles fault clearing and auto-recovery, steps the BLDC motor FSM, mirrors
 *         measurements and startup diagnostics to live-watch and RTE, enqueues UART
 *         telemetry, and refreshes the MCU hardware watchdog.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic_1ms(void)
{
    Ctn_Measurements_t meas;
    int32_t            abs_i;
    uint16_t           cmd_duty = g_cmd_duty_permille;
    uint8_t            cmd_dir_raw = g_cmd_direction;
    uint8_t            cmd_clear_fault = g_cmd_clear_fault;
    Ctn_Direction_t    cmd_dir;

    g_mon_heartbeat_1ms++;

#ifdef BLDCMTRDRV_AUTOSAR_RTE
    /* Pull commanded duty, direction, and one-shot fault-clear from RTE Required Ports */
    (void)Rte_Read_RP_MotorCmd_DutyPermille(&cmd_duty);
    (void)Rte_Read_RP_MotorCmd_Direction(&cmd_dir_raw);
    (void)Rte_Read_RP_MotorCmd_ClearFault(&cmd_clear_fault);
    /* Mirror RTE commands into live-watch globals for debugger visibility */
    g_cmd_duty_permille = cmd_duty;
    g_cmd_direction     = cmd_dir_raw;
    /* Allow direct SWD live-watch fault clear to OR with RTE fault-clear request */
    if (g_cmd_clear_fault != 0U)
    {
        cmd_clear_fault   = 1U;
        g_cmd_clear_fault = 0U;
    }
#else
    /* Standalone (non-RTE) mode: consume one-shot debugger fault-clear write */
    if (g_cmd_clear_fault != 0U)
    {
        g_cmd_clear_fault = 0U;
    }
#endif

    cmd_dir = (cmd_dir_raw != 0U) ? CTN_DIR_REVERSE : CTN_DIR_FORWARD;

    /* Apply runtime BEMF source switch (Comparator vs Core/BemfObs) safely at standstill. */
    {
        Ctn_BemfSource_t req_src = (g_cmd_bemf_source != 0U)
                                 ? CTN_BEMF_SRC_OBSERVER
                                 : CTN_BEMF_SRC_COMPARATOR;
        if (req_src != Mtr_GetBemfSource(&g_motor))
        {
            (void)Mtr_SetBemfSource(&g_motor, req_src);
        }
        g_motor.ctn.obs_advance_deg_x10 = (g_cmd_obs_advance_deg > 300U) ? 300U : g_cmd_obs_advance_deg;
        Mtr_SetLowRpmCurrentLimit(&g_motor, g_cmd_low_rpm_ilim_mA);
    }

    /* Clamp duty command to valid PWM permille range before passing to Mtr FSM */
    if (cmd_duty > HAL_PWM_DUTY_MAX)
    {
        cmd_duty            = HAL_PWM_DUTY_MAX;
        g_cmd_duty_permille = cmd_duty;
    }
    Mtr_SetCommand(&g_motor, cmd_duty, cmd_dir);

    if (cmd_clear_fault != 0U)
    {
        g_mon_peak_curr_mA = 0;
        (void)Mtr_ClearFault(&g_motor);
    }

    /* Snapshot any ISR/fast-step fault before auto-recovery clears it */
    BldcMtrDrv_LatchStateAndFaults();

    /* Auto-recover from FAULT/STALL when user returns duty command to 0 (<20) */
    if ((cmd_duty < 20U) && (Mtr_GetState(&g_motor) == MTR_STATE_FAULT))
    {
        g_mon_peak_curr_mA = 0;
        (void)Mtr_ClearFault(&g_motor);
    }

    Mtr_Step(&g_motor);
    BldcMtrDrv_LatchStateAndFaults();

    /* Update live-watch telemetry globals from latest motor measurements */
    Mtr_GetMeasurements(&g_motor, &meas);
    abs_i = (meas.current_mA >= 0) ? meas.current_mA : -meas.current_mA;
    if (abs_i > g_mon_peak_curr_mA)
    {
        g_mon_peak_curr_mA = abs_i;
    }
    g_mon_speed_rpm   = meas.speed_rpm;
    g_mon_current_mA  = meas.current_mA;
    g_mon_vbus_mV     = meas.vbus_mV;
    g_mon_state       = (uint8_t)Mtr_GetState(&g_motor);
    g_mon_fault_flags = Mtr_GetFaultFlags(&g_motor);
    g_mon_sector      = meas.sector;
    g_mon_zc_count    = meas.valid_zc_count;
    g_mon_bemf_source = (uint8_t)Mtr_GetBemfSource(&g_motor);
    g_mon_pwm_freq_hz = BldcMtrDrv_Hal_Pwm_GetFreqHz();
    g_mon_active_ilim_mA = g_motor.ctn.ilim_mA;
    {
        BemfObs_OutType obs_out;
        Mtr_GetBemfObsOut(&g_motor, &obs_out);
        g_mon_obs_scmp       = obs_out.sCmp;
        g_mon_obs_speed_erpm = obs_out.speedEstRpm;
        g_mon_obs_speed_rpm  = (obs_out.speedEstRpm > 0)
                             ? (uint16_t)(obs_out.speedEstRpm / (int32_t)MOTOR_CFG_POLE_PAIRS)
                             : 0U;
        g_mon_obs_zc_ok      = obs_out.zcOkCount;
        g_mon_obs_ehat_mV    = obs_out.eHat_mV;
        g_mon_obs_fhat_mV    = obs_out.fHat_mV;
        g_mon_obs_ihat_mA    = obs_out.iHat_mA;
        g_mon_obs_zc_deg     = g_motor.ctn.obs_zc_phase_deg;
    }
    {
        /* Copy open-loop startup ZC / polarity diagnostics into live-watch globals */
        Ctn_StartupDiag_t diag;
        uint8_t           k;
        Mtr_GetStartupDiag(&g_motor, &diag);
        for (k = 0U; k < 6U; k++)
        {
            g_mon_diag_offset_hist[k] = diag.sector_offset_hist[k];
        }
        g_mon_diag_forced_steps     = diag.forced_steps;
        g_mon_diag_zc_steps         = diag.zc_steps;
        g_mon_diag_floating_rejects = diag.floating_rejects;
        g_mon_diag_polarity         = (uint8_t)diag.polarity;
    }

#ifdef BLDCMTRDRV_AUTOSAR_RTE
    /* Publish feedback signals to App/SpeedController via RTE Provided Ports */
    (void)Rte_Write_PP_MotorFeedback_SpeedRpm(meas.speed_rpm);
    (void)Rte_Write_PP_MotorFeedback_CurrentMa(meas.current_mA);
    (void)Rte_Write_PP_MotorFeedback_VbusMv(meas.vbus_mV);
    (void)Rte_Write_PP_MotorFeedback_State(g_mon_state);
    (void)Rte_Write_PP_MotorFeedback_FaultFlags(g_mon_fault_flags);
#endif

    Telemetry_SendAll(&g_telemetry,
                      meas.speed_rpm,
                      meas.current_mA,
                      meas.vbus_mV,
                      g_mon_state,
                      Mtr_GetCommandDuty(&g_motor),
                      g_mon_fault_flags,
                      meas.sector);

    /* Refresh MCU hardware watchdog (external SBC watchdog is serviced at 10 ms) */
#ifdef BLDCMTRDRV_AUTOSAR_RTE
    (void)Rte_Call_CS_BswWdog_Refresh();
#else
    BldcMtrDrv_Hal_Wdog_Refresh();
#endif
}

/**
 * @brief  AUTOSAR 10 ms Cyclic Runnable: executes the Gate Driver / TLE9563
 *         driver cyclic task (SPI register service + diagnostics) and refreshes
 *         the external SBC watchdog. Scheduled by Os/ in the 10 ms task.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic_10ms(void)
{
    (void)Mtr_ServiceGateDriver(&g_motor);
    (void)Mtr_ServiceWatchdog(&g_motor);
}

/**
 * @brief  Legacy alias for the 10 ms Gate Driver / SBC cyclic runnable.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic(void)
{
    R_BldcMtrDrv_Cyclic_10ms();
}
