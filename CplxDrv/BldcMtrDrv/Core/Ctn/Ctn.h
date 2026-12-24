/**
 * @file    Core/Ctn/Ctn.h
 * @brief   Sensorless 6-step trapezoidal commutation & BEMF XOR zero-crossing
 *          engine with Q15 phase-advance compensation in CPU ticks.
 *          - No Hall sensors: advances sectors 0..5 on alternating rising/falling
 *            edges of the BEMF comparator XOR output.
 *          - On each valid ZC in closed-loop, computes (30 deg - phaseAdvance)
 *            in Q15 -> CPU ticks and starts a hardware one-shot down-counter.
 *          - Event-driven ADC EOC callback (zero busy-wait inside ISR) with fast
 *            sub-cycle overcurrent protection and IPD peak current capture.
 *          All arithmetic is integer/Q15-only; float/double are forbidden.
 */

#ifndef CORE_CTN_H
#define CORE_CTN_H

#include "BldcMtrDrv_Hal_types.h"
#include "Sense.h"
#include "BemfObs.h"

/** Virtual XOR BEMF signal source selection (runtime switchable at standstill). */
typedef enum
{
    CTN_BEMF_SRC_COMPARATOR = 0, /**< Virtual XOR from real HW / 3-pin SW comparators */
    CTN_BEMF_SRC_OBSERVER   = 1  /**< Virtual XOR (sCmp) from Core/BemfObs observer   */
} Ctn_BemfSource_t;

/** Motor rotation direction. */
typedef enum
{
    CTN_DIR_FORWARD = 0,
    CTN_DIR_REVERSE = 1,
    CTN_DIR_UNKNOWN = 2
} Ctn_Direction_t;

/** Atomic snapshot of live sensorless measurements read from ISR-shared state. */
typedef struct
{
    int32_t         current_mA;          /**< Signed phase current in mA              */
    uint32_t        vbus_mV;             /**< DC bus voltage in mV                    */
    uint16_t        speed_rpm;           /**< Estimated mechanical speed in RPM       */
    uint8_t         sector;              /**< Active commutation sector (0..5)        */
    Ctn_Direction_t direction;           /**< Active rotation direction               */
    uint32_t        sector_period_ticks; /**< Filtered 60 deg sector period (ticks)   */
    uint32_t        last_countdown_ticks;/**< Last (30-adv) countdown reload (ticks)  */
    uint16_t        valid_zc_count;      /**< Consecutive valid alternating ZCs       */
} Ctn_Measurements_t;

/** Verdict of the open-loop comparator polarity self-check. */
typedef enum
{
    CTN_POLARITY_UNKNOWN  = 0, /**< Not enough comparator events observed yet     */
    CTN_POLARITY_OK       = 1, /**< Code->sector mapping agrees with forced sector */
    CTN_POLARITY_INVERTED = 2, /**< Mapping is 180 deg off: BEMF pins inverted     */
    CTN_POLARITY_UNCLEAR  = 3  /**< Events spread evenly (noise / rotor not moving)*/
} Ctn_PolarityVerdict_t;

/**
 * Open-loop startup diagnostics (3-pin SW_XOR mode only), reset at every start.
 * sector_offset_hist[k] counts comparator code changes whose decoded ZC sector
 * is k sectors ahead (along the commanded direction) of the forced sector.
 * Healthy wiring peaks at k = 0 (ZC in the active sector) and k = 5 (rotor
 * lagging one step); inverted comparator polarity peaks at k = 3 and k = 2.
 */
typedef struct
{
    uint16_t              sector_offset_hist[6];
    uint16_t              forced_steps;     /**< Commutations forced by dwell timeout */
    uint16_t              zc_steps;         /**< Commutations scheduled from a ZC      */
    uint16_t              floating_rejects; /**< Post-blank codes decoding outside offset 0/+1 */
    Ctn_PolarityVerdict_t polarity;
} Ctn_StartupDiag_t;

/** Fault notification callback invoked by Ctn from ISR context. */
typedef void (*Ctn_FaultCb_t)(uint16_t fault_flags, void *p_user_ctx);

/** Sensorless commutation module instance handle. */
typedef struct
{
    const Sense_t           *p_sense;
    Ctn_FaultCb_t            fault_cb;
    void                    *p_fault_ctx;
    int32_t                  oc_thresh_mA;

    volatile uint8_t         sector;
    volatile uint16_t        duty;
    volatile uint16_t        speed_rpm;
    volatile int32_t         current_mA;
    volatile uint32_t        vbus_mV;
    volatile Ctn_Direction_t direction;

    volatile uint8_t         closed_loop_en;
    volatile uint8_t         zc_monitor_en;
    volatile Hal_Gpio_Edge_t expected_edge;
    volatile uint8_t         edge_locked;
    volatile uint8_t         prev_comp_code;       /**< Last 3-pin BEMF code    */

    volatile uint16_t        phase_adv_deg_x10;    /**< 0..300 (0.0..30.0 deg)  */
    volatile int32_t         delay_frac_q15;       /**< (30-adv)/60 in Q15      */

    volatile uint32_t        last_zc_ticks;
    volatile uint32_t        last_zc_us;
    volatile uint32_t        last_comm_ticks;
    volatile uint32_t        sector_period_ticks;
    volatile uint32_t        last_countdown_ticks;
    volatile uint16_t        valid_zc_count;
    volatile uint8_t         zc_seen_flag;

    /* Peak current capture helper used during State 1 (Inductance Sense / IPD). */
    volatile uint8_t         ipd_capture_en;
    volatile int32_t         ipd_peak_mA;

    /* ZC-synchronized open-loop startup (3-pin SW_XOR mode). */
    volatile uint8_t         startup_sync_en;      /**< ZC-driven open-loop active       */
    volatile uint8_t         step_zc_pending;      /**< ZC accepted in active sector     */
    volatile uint32_t        startup_ref_ticks;    /**< Last step length (blanking ref)  */
    volatile uint16_t        comm_count;           /**< Total sector changes (wraps)     */

    /* Cycle-by-cycle integral current limiter (0 = disabled). */
    volatile int32_t         ilim_mA;
    volatile uint16_t        duty_out;             /**< Duty actually applied (<= duty)  */

    /* Startup diagnostics (see Ctn_StartupDiag_t). */
    volatile uint16_t        diag_hist[6];
    volatile uint16_t        diag_forced_steps;
    volatile uint16_t        diag_zc_steps;
    volatile uint16_t        diag_floating_rejects;
    volatile uint8_t         diag_last_code;

    /* BEMF virtual XOR source switch & Core/BemfObs observer instance. */
    volatile Ctn_BemfSource_t bemf_source;
    BemfObs_ConfigType        bemf_obs_cfg;
    BemfObs_InstType          bemf_obs;
    BemfObs_OutType           bemf_obs_out;
    volatile uint8_t          obs_prev_scmp;      /**< Previous sCmp (0xFF = unseeded)  */
    volatile uint8_t          obs_samp_sector;    /**< Sector active during ADC sample  */
    volatile uint16_t         obs_samp_duty;      /**< Duty active during ADC sample    */
    volatile int32_t          obs_ol_rpm_e;       /**< Open-loop commanded elec. RPM    */
    volatile uint16_t         obs_zc_phase_deg;   /**< Shadow diagnostic: ZC angle [0..60 deg] in sector */
    volatile uint16_t         obs_advance_deg_x10;/**< Live-tunable observer comm advance (0..300 = 0.0..30.0 deg) */
} Ctn_t;

/**
 * @brief      Initialize a sensorless commutation instance and reset all runtime state.
 * @param[out] p_ctx         Pointer to the commutation instance handle to initialize.
 * @param[in]  p_sense       Pointer to the analog sensing conversion instance.
 * @param[in]  oc_thresh_mA  Sub-cycle overcurrent trip threshold in mA (<= 0 disables trip).
 * @param[in]  fault_cb      Optional ISR-context fault notification callback (may be NULL).
 * @param[in]  p_fault_ctx   Opaque user context pointer forwarded to @p fault_cb.
 * @return     HAL_OK on success, or HAL_ERR_PARAM if @p p_ctx or @p p_sense is NULL.
 */
Hal_Status_t Ctn_Init(Ctn_t *p_ctx,
                      const Sense_t *p_sense,
                      int32_t oc_thresh_mA,
                      Ctn_FaultCb_t fault_cb,
                      void *p_fault_ctx);

/**
 * @brief      Atomically copy live ISR-shared measurements into an output snapshot.
 * @param[in]  p_ctx  Pointer to the commutation instance handle.
 * @param[out] p_out  Pointer to the destination measurement snapshot structure.
 */
void Ctn_GetMeasurements(const Ctn_t *p_ctx, Ctn_Measurements_t *p_out);

/**
 * @brief         Set the commanded PWM duty cycle and update the active leg if running.
 * @param[in,out] p_ctx          Pointer to the commutation instance handle.
 * @param[in]     duty_permille  Commanded duty cycle in permille (0..1000, 0.1% resolution).
 */
void Ctn_SetDuty(Ctn_t *p_ctx, uint16_t duty_permille);

/**
 * @brief         Set the active commutation rotation direction.
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 * @param[in]     dir    Target rotation direction (CTN_DIR_FORWARD or CTN_DIR_REVERSE).
 */
void Ctn_SetDirection(Ctn_t *p_ctx, Ctn_Direction_t dir);

/**
 * @brief         Configure comparator phase-shift compensation / electrical phase advance.
 * @param[in,out] p_ctx    Pointer to the commutation instance handle.
 * @param[in]     deg_x10  Electrical phase advance in 0.1 deg units (0..300 for 0.0..30.0 deg).
 */
void Ctn_SetPhaseAdvanceDegX10(Ctn_t *p_ctx, uint16_t deg_x10);

/**
 * @brief     Return the currently configured electrical phase advance.
 * @param[in] p_ctx  Pointer to the commutation instance handle.
 * @return    Phase advance in 0.1 electrical degrees (0..300), or 0 if @p p_ctx is NULL.
 */
uint16_t Ctn_GetPhaseAdvanceDegX10(const Ctn_t *p_ctx);

/**
 * @brief         Enable or disable BEMF XOR zero-crossing edge monitoring and its HAL IRQ.
 * @param[in,out] p_ctx    Pointer to the commutation instance handle.
 * @param[in]     enabled  Non-zero to enable ZC monitoring, 0 to disable.
 */
void Ctn_SetZcMonitoring(Ctn_t *p_ctx, uint8_t enabled);

/**
 * @brief         Enable or disable closed-loop ZC-driven countdown commutation.
 * @param[in,out] p_ctx    Pointer to the commutation instance handle.
 * @param[in]     enabled  Non-zero to enter closed-loop mode, 0 to disable and stop timer.
 */
void Ctn_SetClosedLoop(Ctn_t *p_ctx, uint8_t enabled);

/**
 * @brief         Reset ZC lock counters and seed the sector period estimator.
 * @param[in,out] p_ctx             Pointer to the commutation instance handle.
 * @param[in]     initial_dwell_us  Initial open-loop sector dwell time in microseconds.
 */
void Ctn_ResetZcTracker(Ctn_t *p_ctx, uint32_t initial_dwell_us);

/**
 * @brief         Atomically test and clear the ZC-seen flag for the RUN stall watchdog.
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 * @return        1 if a valid ZC was observed since the previous call, else 0.
 */
uint8_t Ctn_ConsumeZcSeen(Ctn_t *p_ctx);

/**
 * @brief     Return the microsecond timestamp of the last valid ZC edge.
 * @param[in] p_ctx  Pointer to the commutation instance handle.
 * @return    Timestamp in microseconds, or 0 if @p p_ctx is NULL.
 */
uint32_t Ctn_GetLastZcUs(const Ctn_t *p_ctx);

/**
 * @brief         Force a specific commutation sector and duty cycle immediately.
 * @param[in,out] p_ctx          Pointer to the commutation instance handle.
 * @param[in]     sector         Target commutation sector (0..5).
 * @param[in]     duty_permille  PWM duty cycle in permille (0..1000, 0.1% resolution).
 */
void Ctn_ForceSector(Ctn_t *p_ctx, uint8_t sector, uint16_t duty_permille);

/**
 * @brief         Begin ZC-synchronized open-loop startup (3-pin SW_XOR or legacy mode).
 *                Immediately forces the sector following @p aligned_sector, then every
 *                accepted floating-phase ZC schedules the next commutation through the
 *                hardware countdown timer. Ctn_StartupForceStepIfDue() is the fallback
 *                when no ZC shows up within the dwell timeout.
 * @param[in,out] p_ctx           Pointer to the commutation instance handle.
 * @param[in]     aligned_sector  Known starting rotor sector (0..5) from IPD or Align.
 * @param[in]     duty_permille   Initial open-loop PWM duty cycle in permille (0..1000).
 */
void Ctn_StartupBegin(Ctn_t *p_ctx, uint8_t aligned_sector, uint16_t duty_permille);

/**
 * @brief         Force the next sector if no ZC was accepted in the active sector and
 *                at least @p timeout_ticks elapsed since the last commutation.
 *                Resets the consecutive ZC count (valid_zc_count).
 * @param[in,out] p_ctx          Pointer to the commutation instance handle.
 * @param[in]     timeout_ticks  Maximum dwell duration in CPU ticks before forcing a step.
 * @return        1 if a forced commutation was applied, else 0.
 */
uint8_t Ctn_StartupForceStepIfDue(Ctn_t *p_ctx, uint32_t timeout_ticks);

/**
 * @brief     Return the total number of applied sector changes (wrapping counter).
 * @param[in] p_ctx  Pointer to the commutation instance handle.
 * @return    Wrapping commutation counter value, or 0 if @p p_ctx is NULL.
 */
uint16_t Ctn_GetCommCount(const Ctn_t *p_ctx);

/**
 * @brief      Copy the open-loop startup diagnostics and compute the polarity verdict.
 * @param[in]  p_ctx  Pointer to the commutation instance handle.
 * @param[out] p_out  Pointer to the destination startup diagnostic structure.
 */
void Ctn_GetStartupDiag(const Ctn_t *p_ctx, Ctn_StartupDiag_t *p_out);

/**
 * @brief         Set the cycle-by-cycle integral current limit threshold.
 *                Enabling from disabled soft-starts the applied duty from 0; changing
 *                between non-zero limits keeps the applied duty continuous.
 * @param[in,out] p_ctx     Pointer to the commutation instance handle.
 * @param[in]     limit_mA  Current limit in milliamps (<= 0 disables the limiter).
 */
void Ctn_SetCurrentLimit(Ctn_t *p_ctx, int32_t limit_mA);

/**
 * @brief         Arm peak absolute current capture for Inductance Sense (IPD).
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 */
void    Ctn_IpdStartCapture(Ctn_t *p_ctx);

/**
 * @brief         Disarm IPD peak capture and return the recorded peak current.
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 * @return        Peak absolute current in mA recorded during the pulse, or 0 if NULL.
 */
int32_t Ctn_IpdStopAndGetPeak_mA(Ctn_t *p_ctx);

/**
 * @brief         Select the virtual XOR BEMF signal source (real comparators vs Core/BemfObs).
 *                Masks/unmasks HAL GPIO ZC interrupts accordingly and resets observer state.
 * @param[in,out] p_ctx  Pointer to the commutation instance handle.
 * @param[in]     src    Target BEMF source (CTN_BEMF_SRC_COMPARATOR or CTN_BEMF_SRC_OBSERVER).
 * @return        HAL_OK on success, or HAL_ERR_PARAM on NULL pointer or invalid source.
 */
Hal_Status_t Ctn_SetBemfSource(Ctn_t *p_ctx, Ctn_BemfSource_t src);

/**
 * @brief         Bumplessly switch the master PWM carrier frequency (16 / 20 / 24 kHz)
 *                at runtime, atomically rescaling active PWM compare registers and
 *                updating Core/BemfObs coefficients without losing rotor lock.
 * @param[in,out] p_ctx    Pointer to the commutation instance handle.
 * @param[in]     freq_hz  Target PWM frequency (HAL_PWM_FREQ_16KHZ/20KHZ/24KHZ).
 * @return        HAL_OK on success, or HAL_ERR_PARAM on invalid pointer/frequency.
 */
Hal_Status_t Ctn_SetPwmFreqHz(Ctn_t *p_ctx, uint32_t freq_hz);

/**
 * @brief     Return the currently selected virtual XOR BEMF signal source.
 * @param[in] p_ctx  Pointer to the commutation instance handle.
 * @return    Active Ctn_BemfSource_t value (defaults to CTN_BEMF_SRC_COMPARATOR if NULL).
 */
Ctn_BemfSource_t Ctn_GetBemfSource(const Ctn_t *p_ctx);

/**
 * @brief         Update the open-loop forced sector dwell time so Core/BemfObs tracks
 *                the commanded electrical speed during open-loop startup.
 * @param[in,out] p_ctx     Pointer to the commutation instance handle.
 * @param[in]     dwell_us  Active open-loop sector dwell duration in microseconds.
 */
void Ctn_SetOpenLoopDwellUs(Ctn_t *p_ctx, uint32_t dwell_us);

/**
 * @brief      Atomically copy the latest Core/BemfObs output snapshot.
 * @param[in]  p_ctx  Pointer to the commutation instance handle.
 * @param[out] p_out  Pointer to the destination BemfObs_OutType structure.
 */
void Ctn_GetBemfObsOut(const Ctn_t *p_ctx, BemfObs_OutType *p_out);

/**
 * @brief         Event-driven ADC End-of-Conversion ISR callback (zero busy-wait).
 * @param[in]     raw_current  Raw ADC count for the shunt/phase current channel.
 * @param[in]     raw_vbus     Raw ADC count for the DC bus voltage channel.
 * @param[in,out] p_user_ctx   Opaque pointer to the Ctn_t instance handle.
 */
void Ctn_OnAdcCompleteIsr(uint16_t raw_current,
                          uint16_t raw_vbus,
                          void *p_user_ctx);

/**
 * @brief         BEMF XOR rising/falling edge capture ISR callback.
 * @param[in]     edge             Detected edge polarity (rising or falling).
 * @param[in]     timestamp_ticks  Free-running CPU/timer tick timestamp of the edge.
 * @param[in,out] p_user_ctx       Opaque pointer to the Ctn_t instance handle.
 */
void Ctn_OnBemfZcIsr(Hal_Gpio_Edge_t edge,
                     uint32_t timestamp_ticks,
                     void *p_user_ctx);

/**
 * @brief         One-shot commutation countdown timer expiry ISR callback.
 * @param[in,out] p_user_ctx  Opaque pointer to the Ctn_t instance handle.
 */
void Ctn_OnCommTimerIsr(void *p_user_ctx);

#endif /* CORE_CTN_H */
