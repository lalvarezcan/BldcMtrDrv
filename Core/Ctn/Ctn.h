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

#include "../../Interfaces/hal_types.h"
#include "../Sense/Sense.h"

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
} Ctn_t;

/** Initialize a sensorless commutation instance. */
Hal_Status_t Ctn_Init(Ctn_t *p_ctx,
                      const Sense_t *p_sense,
                      int32_t oc_thresh_mA,
                      Ctn_FaultCb_t fault_cb,
                      void *p_fault_ctx);

/** Atomically copy live measurements snapshot into *p_out. */
void Ctn_GetMeasurements(const Ctn_t *p_ctx, Ctn_Measurements_t *p_out);

/** Set active PWM duty cycle (0..1000, 0.1% resolution). */
void Ctn_SetDuty(Ctn_t *p_ctx, uint16_t duty_permille);

/** Set commutation rotation direction (forward or reverse). */
void Ctn_SetDirection(Ctn_t *p_ctx, Ctn_Direction_t dir);

/**
 * @brief  Configure comparator phase-shift compensation / phase advance.
 * @param  deg_x10  Electrical degrees in 0.1 deg units (0..300 for 0.0..30.0 deg).
 */
void Ctn_SetPhaseAdvanceDegX10(Ctn_t *p_ctx, uint16_t deg_x10);

/** Return current phase advance in 0.1 electrical degrees. */
uint16_t Ctn_GetPhaseAdvanceDegX10(const Ctn_t *p_ctx);

/** Enable or disable BEMF XOR zero-crossing edge monitoring. */
void Ctn_SetZcMonitoring(Ctn_t *p_ctx, uint8_t enabled);

/** Enable or disable closed-loop ZC-driven countdown commutation. */
void Ctn_SetClosedLoop(Ctn_t *p_ctx, uint8_t enabled);

/** Reset ZC lock counters and period estimator (called on entering OPEN_LOOP). */
void Ctn_ResetZcTracker(Ctn_t *p_ctx, uint32_t initial_dwell_us);

/** Atomically test-and-clear the ZC-seen flag (used by stall watchdog in RUN). */
uint8_t Ctn_ConsumeZcSeen(Ctn_t *p_ctx);

/** Return microsecond timestamp of the last valid ZC edge. */
uint32_t Ctn_GetLastZcUs(const Ctn_t *p_ctx);

/** Force a specific commutation sector (0..5) and duty (IPD, Align, Open-Loop). */
void Ctn_ForceSector(Ctn_t *p_ctx, uint8_t sector, uint16_t duty_permille);

/** Start/stop peak absolute current capture for Inductance Sense (IPD). */
void    Ctn_IpdStartCapture(Ctn_t *p_ctx);
int32_t Ctn_IpdStopAndGetPeak_mA(Ctn_t *p_ctx);

/** Event-driven ADC End-of-Conversion ISR callback (zero busy-wait). */
void Ctn_OnAdcCompleteIsr(uint16_t raw_current,
                          uint16_t raw_vbus,
                          void *p_user_ctx);

/** BEMF XOR rising/falling edge capture ISR callback. */
void Ctn_OnBemfZcIsr(Hal_Gpio_Edge_t edge,
                     uint32_t timestamp_ticks,
                     void *p_user_ctx);

/** One-shot commutation countdown timer expiry ISR callback. */
void Ctn_OnCommTimerIsr(void *p_user_ctx);

#endif /* CORE_CTN_H */
