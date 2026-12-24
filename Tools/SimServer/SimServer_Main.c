/**
 * @file    Tools/SimServer/SimServer_Main.c
 * @brief   Native C99 HTTP/1.1 Keep-Alive SIL simulation server bridging the
 *          real BldcMtrDrv firmware (Core/Mtr, Ctn, Ipd, Strt, Sense, TLE9563)
 *          and 6-MOSFET Maxon EC-i 40 physical plant to the 60 FPS web frontend.
 *
 *          Captures 32768 full-resolution 5 us electromechanical plant knots
 *          (~163.84 ms rolling history) and exports exact continuous zoom windows
 *          [tViewStart, tViewEnd] so the oscilloscope renders exact nanosecond-accurate
 *          NVMFWS2D9N04XM complementary PWM edges, 250 ns dead-time body-diode plateaus,
 *          and damped 97 MHz LC overshoots/undershoots at any zoom (1x..5000x).
 */

#ifdef _WIN32
#  ifndef _WIN32_WINNT
#    define _WIN32_WINNT 0x0601
#  endif
#  define WIN32_LEAN_AND_MEAN
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  include <windows.h>
   typedef SOCKET sock_t;
#  define SOCK_INVALID INVALID_SOCKET
#  define SOCK_CLOSE(s) closesocket(s)
#else
#  include <arpa/inet.h>
#  include <errno.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <pthread.h>
#  include <sys/select.h>
#  include <sys/socket.h>
#  include <time.h>
#  include <unistd.h>
   typedef int sock_t;
#  define SOCK_INVALID (-1)
#  define SOCK_CLOSE(s) close(s)
#endif

#include "Bsp_Board.h"
#include "Motor_Cfg.h"
#include "Start_Cfg.h"
#include "Mtr.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "HostSim_BldcMtrDrv_Hal.h"
#include "MotorPlant_Sim.h"

#include <ctype.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* --------------------------------------------------------------------------
 * Configuration constants
 * -------------------------------------------------------------------------- */
#define SIM_DEFAULT_PORT        (8080)
#define SIM_MAX_CLIENTS         (16)
#define SIM_REQ_BUF_SIZE        (8192)
#define SIM_RESP_BUF_SIZE       (524288)
#define SIM_RING_CAP            (32768)
#define SIM_MAX_OUT_SAMPLES     (380)
#define SIM_BIN_MAX_OUT_SAMPLES (1600)
#define SIM_PHYSICS_STEP_US     (5U)
#define SIM_MTR_TICK_US         (250U)

static const int k_sector_hs[6]  = { 0, 0, 1, 1, 2, 2 };
static const int k_sector_ls[6]  = { 1, 2, 2, 0, 0, 1 };
static const int k_sector_flt[6] = { 2, 1, 0, 2, 1, 0 };

/* --------------------------------------------------------------------------
 * Electromechanical knot sample & SIL engine state
 * -------------------------------------------------------------------------- */
typedef struct
{
    double   t_ms;
    double   theta_e;
    double   vbus;
    double   duty;        /* active leg PWM duty [0.0 .. 1.0] */
    double   bemf[3];     /* instantaneous phase Back-EMF (V) */
    double   i_ph[3];     /* average RL phase currents (A) */
    double   i_dc;        /* average conducting bus current (A) */
    uint8_t  stage_en;    /* 1 if inverter power stage active */
    uint8_t  sector;      /* active sector 0..5 */
    uint8_t  demag_mask;  /* bits 0..2: phase in body-diode demag; bit 3: rising (1) vs falling (0) */
    uint8_t  comp[3];     /* comparator digital output 0/1 */
    uint8_t  comp_xor;    /* virtual XOR 0/1 */
} SimSample_t;

typedef struct
{
    Mtr_t               mtr;
    GateDrv_If_t        gatedrv;
    Sense_Cal_t         cal;
    MotorPlant_t        plant;
    MotorPlant_Params_t params;

    uint64_t            sim_time_us;
    uint32_t            mtr_accum_us;
    uint32_t            sample_accum_us;

    /* User controls */
    double               target_duty_pct;    /* 0.0 .. 100.0 */
    double               applied_duty_pct;   /* slew-limited duty */
    uint8_t              soft_ramp;
    Ctn_Direction_t      cmd_dir;
    Hal_BemfSampleMode_t bemf_sample_mode;
    double               vbus_cmd_V;
    double              load_torque_Nm;
    double              comp_lag_deg;
    double              phase_adv_deg;

    /* Transient trackers */
    uint8_t             prev_sector;
    uint64_t            last_comm_us;
    double              demag_duration_us;
    uint8_t             demag_phase;
    uint8_t             demag_rising;
    uint8_t             last_pwm_state;
    uint32_t            prev_spi_count;
    uint8_t             spi_active;
    uint8_t             zc_event_pulse;
    uint8_t             prev_xor;

    /* Circular-smoothed rotor trigger reference angle (locks 360 deg_e scope
     * trigger cleanly to physical rotor phase even with 16 kHz ZC quantization) */
    double              trig_sin;
    double              trig_cos;
    int8_t              trig_dir;
    uint8_t             trig_valid;

    /* Circular electromechanical history */
    SimSample_t         ring[SIM_RING_CAP];
    uint32_t            ring_head;
    uint32_t            ring_count;
} SimEngine_t;

static SimEngine_t g_eng;
static volatile int g_running = 1;
static char g_web_dir[512] = "Tools/SimServer/web";

/* Concurrent real-time physics thread synchronization & pacing state */
static int      g_auto_run       = 0;
static int      g_paused         = 0;
static double   g_time_scale     = 1.0;
static uint64_t g_last_client_us = 0ULL;

#ifdef _WIN32
static CRITICAL_SECTION g_eng_lock;
static LARGE_INTEGER    g_qpc_freq;

/**
 * @brief Initialize the Win32 critical section and high-resolution QPC frequency.
 */
static void SimLockInit(void)   { InitializeCriticalSection(&g_eng_lock); QueryPerformanceFrequency(&g_qpc_freq); }

/**
 * @brief Destroy the Win32 critical section protecting the simulation engine.
 */
static void SimLockDestroy(void){ DeleteCriticalSection(&g_eng_lock); }

/**
 * @brief Acquire exclusive access to the shared simulation engine state.
 */
static void SimLock(void)       { EnterCriticalSection(&g_eng_lock); }

/**
 * @brief Release exclusive access to the shared simulation engine state.
 */
static void SimUnlock(void)     { LeaveCriticalSection(&g_eng_lock); }

/**
 * @brief Sleep the calling thread for the requested number of milliseconds (Win32).
 *
 * @param[in] ms Duration to sleep in milliseconds.
 */
static void SimSleepMs(uint32_t ms) { Sleep(ms); }

/**
 * @brief Read a monotonic timestamp in microseconds using QueryPerformanceCounter.
 *
 * @return Current monotonic time in microseconds.
 */
static uint64_t NowMonotonicUs(void)
{
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    return (uint64_t)((c.QuadPart * 1000000ULL) / (uint64_t)g_qpc_freq.QuadPart);
}
#else
static pthread_mutex_t g_eng_lock = PTHREAD_MUTEX_INITIALIZER;

/**
 * @brief Initialize the POSIX simulation mutex (no-op; statically initialized).
 */
static void SimLockInit(void)   {}

/**
 * @brief Destroy the POSIX mutex protecting the simulation engine.
 */
static void SimLockDestroy(void){ pthread_mutex_destroy(&g_eng_lock); }

/**
 * @brief Acquire exclusive access to the shared simulation engine state.
 */
static void SimLock(void)       { pthread_mutex_lock(&g_eng_lock); }

/**
 * @brief Release exclusive access to the shared simulation engine state.
 */
static void SimUnlock(void)     { pthread_mutex_unlock(&g_eng_lock); }

/**
 * @brief Sleep the calling thread for the requested number of milliseconds (POSIX).
 *
 * @param[in] ms Duration to sleep in milliseconds.
 */
static void SimSleepMs(uint32_t ms) { usleep((useconds_t)ms * 1000U); }

/**
 * @brief Read a monotonic timestamp in microseconds using CLOCK_MONOTONIC.
 *
 * @return Current monotonic time in microseconds.
 */
static uint64_t NowMonotonicUs(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)(ts.tv_nsec / 1000L);
}
#endif

/**
 * @brief Signal handler for SIGINT/SIGTERM that requests graceful server shutdown.
 *
 * @param[in] sig POSIX/Win32 signal number received (unused).
 */
static void OnSignal(int sig)
{
    (void)sig;
    g_running = 0;
}

/**
 * @brief Convert a motor controller state enum value into a human-readable ASCII name.
 *
 * @param[in] st Motor finite-state-machine state.
 * @return Constant null-terminated string name for @p st.
 */
static const char *StateToName(Mtr_State_t st)
{
    switch (st)
    {
        case MTR_STATE_STANDSTILL:       return "STANDSTILL";
        case MTR_STATE_INDUCTANCE_SENSE: return "IPD_SENSE";
        case MTR_STATE_ALIGN:            return "ALIGN";
        case MTR_STATE_OPEN_LOOP:        return "OPEN_LOOP";
        case MTR_STATE_RUNNING:          return "RUNNING";
        case MTR_STATE_STALL:            return "STALL";
        case MTR_STATE_FAULT:            return "FAULT";
        default:                         return "UNKNOWN";
    }
}

/**
 * @brief Determine whether the 3-phase inverter power stage is actively energized.
 *
 * @param[in] st Current motor finite-state-machine state.
 * @return 1U if the inverter power stage is enabled; 0U when stopped, stalled, or faulted.
 */
static uint8_t IsStageActive(Mtr_State_t st)
{
    return (st != MTR_STATE_STANDSTILL &&
            st != MTR_STATE_STALL &&
            st != MTR_STATE_FAULT) ? 1U : 0U;
}

/**
 * @brief Capture one 5 us electromechanical knot into the 32768-sample ring buffer.
 *
 * Updates sector-transition body-diode demagnetization tracking, maintains the
 * circular-IIR rotor trigger reference angle on Sector 0 entry, classifies the
 * instantaneous PWM schematic state, latches ZC edge pulses, and appends the
 * snapshot into the circular history buffer (`SIM_RING_CAP` = 32768 samples,
 * covering ~163.84 ms at 5 us resolution).
 *
 * @param[in,out] e Pointer to the simulation engine state.
 */
static void RecordSample(SimEngine_t *e)
{
    SimSample_t s;
    Mtr_State_t st = Mtr_GetState(&e->mtr);
    uint8_t stage_en = IsStageActive(st);
    uint8_t sec = e->mtr.ctn.sector;
    if (sec >= 6U) { sec = 0U; }

    /* Track outgoing phase body-diode demagnetization interval on commutation */
    if (stage_en && sec != e->prev_sector)
    {
        int old_hs  = k_sector_hs[e->prev_sector];
        int old_ls  = k_sector_ls[e->prev_sector];
        int new_flt = k_sector_flt[sec];
        double i_mag = fabs(e->plant.i_shunt_A);
        double vbus = (e->plant.params.vbus_V > 1.0) ? e->plant.params.vbus_V : 18.0;

        e->last_comm_us = e->sim_time_us;
        e->demag_phase  = (uint8_t)new_flt;
        e->demag_rising = (new_flt == old_ls) ? 1U : 0U;
        if (new_flt != old_ls && new_flt != old_hs)
        {
            e->demag_duration_us = 0.0;
        }
        else if (i_mag > 0.06)
        {
            /* Physical inductive flyback time t_demag = L_pp * |I| / V_bus */
            double t_us = (e->plant.params.l_pp_H * i_mag / vbus) * 1.0e6;
            if (t_us < 24.0)  { t_us = 24.0; }
            if (t_us > 240.0) { t_us = 240.0; }
            e->demag_duration_us = t_us;
        }
        else
        {
            e->demag_duration_us = 0.0;
        }

        /* Smoothly track the nominal rotor electrical angle of Sector 0 entry
         * via circular IIR filter so 16 kHz ZC polling jitter (62.5 us) never
         * shakes the oscilloscope trigger window. */
        if (st == MTR_STATE_RUNNING && sec == 0U && fabs(e->plant.speed_rpm) > 100.0)
        {
            int8_t cur_dir = (e->plant.speed_rpm >= 0.0) ? 1 : -1;
            double rad = e->plant.theta_elec_deg * (3.14159265358979323846 / 180.0);
            double sv  = sin(rad);
            double cv  = cos(rad);
            if (!e->trig_valid || e->trig_dir != cur_dir ||
                (sv * e->trig_sin + cv * e->trig_cos) < 0.25)
            {
                e->trig_sin   = sv;
                e->trig_cos   = cv;
                e->trig_dir   = cur_dir;
                e->trig_valid = 1U;
            }
            else
            {
                e->trig_sin = 0.92 * e->trig_sin + 0.08 * sv;
                e->trig_cos = 0.92 * e->trig_cos + 0.08 * cv;
                double mag = hypot(e->trig_sin, e->trig_cos);
                if (mag > 1e-9)
                {
                    e->trig_sin /= mag;
                    e->trig_cos /= mag;
                }
            }
        }
        e->prev_sector = sec;
    }

    /* Inspect active PWM duty & instantaneous schematic PWM state */
    double active_duty = 0.0;
    int pwm_ph = -1;
    for (int p = 0; p < 3; p++)
    {
        Hal_HalfBridgeMode_t hb = stage_en ? HostSim_GetHalfBridgeMode((Hal_PwmPhase_t)p) : HAL_HB_FLOAT;
        if (hb == HAL_HB_PWM)
        {
            pwm_ph = p;
            active_duty = (double)HostSim_GetPwmDuty((Hal_PwmPhase_t)p) / 1000.0;
        }
    }

    double pwm_period_us = 1.0e6 / e->plant.params.pwm_freq_Hz; /* 62.5 us */
    double phase_frac = fmod((double)e->sim_time_us, pwm_period_us) / pwm_period_us;
    uint8_t pwm_st = 0U;
    if (!stage_en || pwm_ph < 0) { pwm_st = 0U; }
    else if (active_duty <= 0.005) { pwm_st = 3U; }
    else if (active_duty >= 0.995) { pwm_st = 1U; }
    else
    {
        double dt_vis = 0.035 * 0.5;
        if (phase_frac < dt_vis) { pwm_st = 2U; }
        else if (phase_frac < active_duty) { pwm_st = 1U; }
        else if (phase_frac < active_duty + dt_vis) { pwm_st = 2U; }
        else { pwm_st = 3U; }
    }
    e->last_pwm_state = pwm_st;

    double since_comm_us = (double)(e->sim_time_us - e->last_comm_us);
    uint8_t dm_mask = 0U;
    if (stage_en && e->demag_duration_us > 1.0 && since_comm_us < e->demag_duration_us)
    {
        dm_mask = (uint8_t)((1U << e->demag_phase) | (e->demag_rising ? 8U : 0U));
    }

    s.t_ms       = (double)e->sim_time_us * 0.001;
    s.theta_e    = e->plant.theta_elec_deg;
    s.vbus       = e->plant.params.vbus_V;
    s.duty       = active_duty;
    s.stage_en   = stage_en;
    s.sector     = sec;
    s.demag_mask = dm_mask;
    s.i_dc       = e->plant.i_shunt_A;
    s.comp_xor   = e->plant.comp_xor;
    for (int p = 0; p < 3; p++)
    {
        s.bemf[p] = e->plant.bemf_V[p];
        s.i_ph[p] = e->plant.i_phase_A[p];
        s.comp[p] = e->plant.comp_out[p];
    }

    if (s.comp_xor != e->prev_xor && e->plant.bemf_valid)
    {
        e->zc_event_pulse = 1U;
        e->prev_xor = s.comp_xor;
    }

    /* Append knot to the 32768-sample circular ring buffer, overwriting the oldest
     * entry once full (32768 * 5 us = 163.84 ms of continuous high-rate history). */
    e->ring[e->ring_head] = s;
    e->ring_head = (e->ring_head + 1U) % SIM_RING_CAP;
    if (e->ring_count < SIM_RING_CAP)
    {
        e->ring_count++;
    }
}

/**
 * @brief Reset the SIL engine, host HAL, firmware controller, and physical motor plant.
 *
 * Clears the 32768-sample ring buffer and transient trackers, initializes BSP/Mtr
 * and the Maxon EC-i 40 plant with default parameters (15 deg comparator lag and
 * phase advance), aligns the initial PWM ISR boundary at t = 0, and records the
 * initial sample.
 *
 * @param[in,out] e Pointer to the simulation engine instance to reset.
 */
static void SimEngine_Reset(SimEngine_t *e)
{
    memset(e, 0, sizeof(*e));

    HostSim_Reset();
    (void)Bsp_Init(&e->gatedrv, &e->cal);
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
    (void)Mtr_Init(&e->mtr, &e->gatedrv, &e->cal);

    MotorPlant_GetDefaultParams(&e->params);
    e->params.comp_phase_shift_deg = 15.0;
    e->vbus_cmd_V       = e->params.vbus_V;
    e->load_torque_Nm   = 0.0;
    e->comp_lag_deg     = 15.0;
    e->phase_adv_deg    = 15.0;
    e->target_duty_pct  = 0.0;
    e->applied_duty_pct = 0.0;
    e->soft_ramp        = 1U;
    e->cmd_dir          = CTN_DIR_FORWARD;
    e->bemf_sample_mode = BldcMtrDrv_Hal_Gpio_GetBemfSampleMode();

    MotorPlant_Init(&e->plant, &e->params, 150.0);
    Mtr_SetPhaseAdvanceDegX10(&e->mtr, 150U);

    /* Step an exact integer multiple of 62.5 us (4 * 62.5 = 250 us) at t = 0 so
     * the 16 kHz master PWM ISR aligns with sim_time_us % 62.5 == 0. */
    HostSim_StepPlantClosedLoop(&e->plant, &e->cal, 0U, 250U, 5U);
    e->prev_spi_count = HostSim_GetSpiTxCount();
    RecordSample(e);
}

/**
 * @brief Apply user control inputs and optional soft-ramp duty slewing to the plant and firmware.
 *
 * Propagates bus voltage, mechanical load torque, comparator phase lag, and
 * commutation phase advance. When `soft_ramp` is enabled, caps startup duty at
 * 25% until closed-loop `MTR_STATE_RUNNING` is reached, then slews upward at
 * 120 %/s and downward at 220 %/s.
 *
 * @param[in,out] e    Pointer to the simulation engine state.
 * @param[in]     dt_s Elapsed control interval in seconds (typically 250 us = 2.5e-4 s).
 */
static void SimEngine_ApplyControls(SimEngine_t *e, double dt_s)
{
    Mtr_State_t st = Mtr_GetState(&e->mtr);

    MotorPlant_SetVbusV(&e->plant, e->vbus_cmd_V);
    MotorPlant_SetLoadTorqueNm(&e->plant, e->load_torque_Nm);
    MotorPlant_SetCompPhaseShiftDeg(&e->plant, e->comp_lag_deg);
    Mtr_SetPhaseAdvanceDegX10(&e->mtr, (uint16_t)(e->phase_adv_deg * 10.0 + 0.5));

    if (!e->soft_ramp)
    {
        e->applied_duty_pct = e->target_duty_pct;
    }
    else
    {
        if (e->target_duty_pct < 2.0)
        {
            e->applied_duty_pct = e->target_duty_pct;
        }
        else if (st != MTR_STATE_RUNNING)
        {
            double start_cap = (e->target_duty_pct > 25.0) ? 25.0 : e->target_duty_pct;
            e->applied_duty_pct = start_cap;
        }
        else
        {
            double max_up = 120.0 * dt_s;
            double max_dn = 220.0 * dt_s;
            double diff = e->target_duty_pct - e->applied_duty_pct;
            if (diff > max_up)       { e->applied_duty_pct += max_up; }
            else if (diff < -max_dn) { e->applied_duty_pct -= max_dn; }
            else                     { e->applied_duty_pct = e->target_duty_pct; }
        }
    }

    uint16_t duty_pm = (uint16_t)(e->applied_duty_pct * 10.0 + 0.5);
    if (duty_pm > 1000U) { duty_pm = 1000U; }
    Mtr_SetCommand(&e->mtr, duty_pm, e->cmd_dir);
}

/**
 * @brief Advance the coupled firmware and physical motor plant by @p total_us microseconds.
 *
 * Steps the plant in 5 us increments (`SIM_PHYSICS_STEP_US`), invoking the
 * firmware `Mtr_Step()` loop every 250 us (`SIM_MTR_TICK_US`) and recording one
 * ring-buffer knot every 5 us. A zero-duration call (`total_us == 0`) performs a
 * control-only tick so UI parameter changes take effect even at standstill.
 *
 * @param[in,out] e        Pointer to the simulation engine state.
 * @param[in]     total_us Simulation duration to advance in microseconds.
 */
static void SimEngine_StepUs(SimEngine_t *e, uint32_t total_us)
{
    uint32_t elapsed = 0U;

    while (elapsed < total_us)
    {
        uint32_t chunk = SIM_PHYSICS_STEP_US;
        if (total_us - elapsed < chunk) { chunk = total_us - elapsed; }

        uint8_t stage_en = IsStageActive(Mtr_GetState(&e->mtr));
        e->mtr_accum_us += chunk;
        if (e->mtr_accum_us >= SIM_MTR_TICK_US)
        {
            e->mtr_accum_us -= SIM_MTR_TICK_US;
            SimEngine_ApplyControls(e, (double)SIM_MTR_TICK_US * 1.0e-6);
            Mtr_Step(&e->mtr);
        }

        HostSim_StepPlantClosedLoop(&e->plant, &e->cal, stage_en, chunk, chunk);
        e->sim_time_us += chunk;

        e->sample_accum_us += chunk;
        if (e->sample_accum_us >= 5U)
        {
            e->sample_accum_us = 0U;
            RecordSample(e);
        }

        elapsed += chunk;
    }

    if (total_us == 0U)
    {
        SimEngine_ApplyControls(e, 0.0);
        Mtr_Step(&e->mtr);
    }

    uint32_t spi_now = HostSim_GetSpiTxCount();
    if (spi_now != e->prev_spi_count)
    {
        e->spi_active = 1U;
    }
    e->prev_spi_count = spi_now;
}

/**
 * @brief Background real-time physics worker thread entry point.
 *
 * Runs decoupled from HTTP request I/O so Web Worker polling never stalls
 * physics integration. Measures monotonic wall-clock delta-t, scales it by
 * `g_time_scale`, quantizes accumulated time into exact 5 us steps, and steps
 * the SIL engine under `SimLock()`. Automatically idles with a 16 ms sleep when
 * paused, when no client has polled within 1.2 s, or when the motor is completely
 * at rest; otherwise sleeps 2 ms for smooth real-time pacing.
 *
 * @param[in] arg Unused thread start argument.
 * @return 0 (Win32 `DWORD`) or NULL (POSIX `void *`) upon graceful shutdown.
 */
#ifdef _WIN32
static DWORD WINAPI PhysicsThreadProc(LPVOID arg)
#else
static void *PhysicsThreadProc(void *arg)
#endif
{
    (void)arg;
    uint64_t prev_us = NowMonotonicUs();
    double   rem_us  = 0.0;

    while (g_running)
    {
        uint64_t now_us = NowMonotonicUs();
        uint64_t dt_us  = (now_us > prev_us) ? (now_us - prev_us) : 0ULL;
        prev_us = now_us;
        /* Clamp wall-clock delta to 35 ms to prevent huge catch-up bursts after OS stalls. */
        if (dt_us > 35000ULL) { dt_us = 35000ULL; }

        int should_sleep_long = 0;
        SimLock();
        {
            /* Client watchdog: pause physics if no /api/frame or /api/step arrived in 1.2 s. */
            int client_active = (g_last_client_us != 0ULL) &&
                                ((now_us - g_last_client_us) < 1200000ULL);
            Mtr_State_t st = Mtr_GetState(&g_eng.mtr);
            int plant_idle = (st == MTR_STATE_STANDSTILL &&
                              g_eng.target_duty_pct < 0.5 &&
                              g_eng.applied_duty_pct < 0.5 &&
                              fabs(g_eng.plant.speed_rpm) < 0.5 &&
                              fabs(g_eng.plant.i_shunt_A) < 0.01);

            if (!g_auto_run || g_paused || !client_active || plant_idle)
            {
                rem_us = 0.0;
                if (g_auto_run && client_active && !g_paused && plant_idle)
                {
                    /* Keep control state synchronized even at standstill */
                    SimEngine_StepUs(&g_eng, 0U);
                }
                should_sleep_long = 1;
            }
            else
            {
                /* Accumulate fractional scaled time and dispatch exact 5 us multiples,
                 * capped at 25 ms per iteration so the lock is released frequently for HTTP. */
                rem_us += (double)dt_us * g_time_scale;
                uint32_t step_us = (uint32_t)(rem_us / 5.0) * 5U;
                if (step_us > 25000U) { step_us = 25000U; rem_us = 0.0; }
                if (step_us >= 5U)
                {
                    rem_us -= (double)step_us;
                    SimEngine_StepUs(&g_eng, step_us);
                }
            }
        }
        SimUnlock();

        /* Sleep 16 ms when idle/paused to save CPU, or 2 ms during active simulation. */
        SimSleepMs(should_sleep_long ? 16U : 2U);
    }

#ifdef _WIN32
    return 0;
#else
    return NULL;
#endif
}

/* --------------------------------------------------------------------------
 * Minimal JSON extraction helpers
 * -------------------------------------------------------------------------- */

/**
 * @brief Extract a numeric floating-point value for a given key from a flat JSON body.
 *
 * @param[in]  json Null-terminated JSON text to scan.
 * @param[in]  key  Unquoted JSON property name to look up.
 * @param[out] out  Destination receiving the parsed `double` value on success.
 * @return 1 if the key was found and parsed as a number; 0 otherwise.
 */
static int JsonGetDouble(const char *json, const char *key, double *out)
{
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) { return 0; }
    p = strchr(p + strlen(pat), ':');
    if (!p) { return 0; }
    p++;
    while (*p && isspace((unsigned char)*p)) { p++; }
    char *end = NULL;
    double v = strtod(p, &end);
    if (end == p) { return 0; }
    *out = v;
    return 1;
}

/**
 * @brief Extract a rounded integer value for a given key from a flat JSON body.
 *
 * @param[in]  json Null-terminated JSON text to scan.
 * @param[in]  key  Unquoted JSON property name to look up.
 * @param[out] out  Destination receiving the rounded `int` value on success.
 * @return 1 if the key was found and parsed; 0 otherwise.
 */
static int JsonGetInt(const char *json, const char *key, int *out)
{
    double v = 0.0;
    if (!JsonGetDouble(json, key, &v)) { return 0; }
    *out = (int)llround(v);
    return 1;
}

/* --------------------------------------------------------------------------
 * Serialize simulation state + exact electromechanical knots for oscilloscope
 * -------------------------------------------------------------------------- */

/**
 * @brief Retrieve a sample from the 32768-entry ring buffer by oldest-relative index.
 *
 * Index 0 returns the oldest retained knot and `e->ring_count - 1` returns the
 * most recently recorded knot, wrapping cleanly around `SIM_RING_CAP`.
 *
 * @param[in] e               Pointer to the simulation engine state.
 * @param[in] age_from_oldest Zero-based offset from the oldest valid sample.
 * @return Const pointer to the requested `SimSample_t` entry in `e->ring`.
 */
static const SimSample_t *RingGet(const SimEngine_t *e, uint32_t age_from_oldest)
{
    uint32_t oldest = (e->ring_head + SIM_RING_CAP - e->ring_count) % SIM_RING_CAP;
    return &e->ring[(oldest + age_from_oldest) % SIM_RING_CAP];
}

/**
 * @brief Compute the signed shortest angular difference `(a - ref)` wrapped to [-180, +180) deg.
 *
 * @param[in] a   Measured electrical angle in degrees.
 * @param[in] ref Reference trigger angle in degrees.
 * @return Signed wrapped angle difference in degrees within [-180.0, +180.0).
 */
static double SignedAngleDiffDeg(double a, double ref)
{
    double d = fmod(a - ref + 540.0, 360.0);
    if (d < 0.0) { d += 360.0; }
    return d - 180.0;
}

/**
 * @brief Locate the oscilloscope capture window [t_base_0, t_base_1] in the ring buffer.
 *
 * When triggered mode is active and the motor is running above 120 RPM, scans
 * backward from the newest knot to detect exact crossings of the circular-IIR
 * rotor trigger angle (anchored to Sector 0 entry), enforcing a 62% electrical
 * cycle hold-off (`min_sep_knots`) to prevent false intra-cycle double-triggers,
 * and linearly interpolates the exact sub-knot crossing timestamps (`edge_t_ms`).
 * Falls back to a trailing free-run time window of @p window_ms milliseconds
 * when untrigged, stopped, or insufficient cycles are buffered.
 *
 * @param[in]  e                 Pointer to the simulation engine state.
 * @param[in]  st                Current motor controller state.
 * @param[in]  scope_triggered   Non-zero to enable rotor-angle-locked triggering.
 * @param[in]  trig_cycles       Requested number of electrical cycles (1..4).
 * @param[in]  window_ms         Free-run fallback window duration in milliseconds.
 * @param[out] out_base_start    Oldest-relative ring index of window start.
 * @param[out] out_base_end      Oldest-relative ring index of window end (exclusive or edge).
 * @param[out] out_t_base_0      Interpolated start timestamp of the base window (ms).
 * @param[out] out_t_base_1      Interpolated end timestamp of the base window (ms).
 * @param[out] out_is_triggered  Set to 1 if rotor-locked trigger succeeded; 0 for free-run.
 * @param[out] out_actual_cycles Actual number of complete electrical cycles captured.
 */
static void FindScopeTriggerWindow(const SimEngine_t *e,
                                   Mtr_State_t st,
                                   int scope_triggered,
                                   int trig_cycles,
                                   double window_ms,
                                   uint32_t *out_base_start,
                                   uint32_t *out_base_end,
                                   double *out_t_base_0,
                                   double *out_t_base_1,
                                   int *out_is_triggered,
                                   int *out_actual_cycles)
{
    uint32_t base_start = 0U;
    uint32_t base_end   = e->ring_count;
    double   t_base_0   = 0.0;
    double   t_base_1   = 0.0;
    int      is_trig    = 0;
    int      act_cycles = 1;
    double   abs_rpm    = fabs(e->plant.speed_rpm);

    if (e->ring_count > 32U && scope_triggered && st == MTR_STATE_RUNNING && abs_rpm > 120.0)
    {
        int    fwd = (e->plant.speed_rpm >= 0.0) ? 1 : 0;
        double ref_deg = fwd ? 0.0 : 240.0;
        if (e->trig_valid && e->trig_dir == (fwd ? 1 : -1))
        {
            /* Reconstruct circular-filtered Sector 0 rotor angle in [0, 360) deg. */
            ref_deg = atan2(e->trig_sin, e->trig_cos) * (180.0 / 3.14159265358979323846);
            if (ref_deg < 0.0) { ref_deg += 360.0; }
        }

        /* Compute minimum knot hold-off (62% of one electrical revolution) to reject noise. */
        double pole_pairs = (e->plant.params.pole_pairs > 0U) ? (double)e->plant.params.pole_pairs : 7.0;
        double expected_cyc_us = 60.0e6 / (abs_rpm * pole_pairs);
        int    min_sep_knots = (int)(expected_cyc_us / (double)SIM_PHYSICS_STEP_US * 0.62);
        if (min_sep_knots < 20) { min_sep_knots = 20; }

        int    edge_idx[6];
        double edge_t_ms[6];
        int    edge_cnt = 0;

        /* Scan backward from newest sample to collect (trig_cycles + 1) phase crossings. */
        for (int idx = (int)e->ring_count - 1; idx > 0 && edge_cnt < trig_cycles + 1; idx--)
        {
            if (edge_cnt > 0 && (edge_idx[edge_cnt - 1] - idx) < min_sep_knots)
            {
                continue;
            }
            const SimSample_t *sc = RingGet(e, (uint32_t)idx);
            const SimSample_t *sp = RingGet(e, (uint32_t)(idx - 1));
            double dc = SignedAngleDiffDeg(sc->theta_e, ref_deg);
            double dp = SignedAngleDiffDeg(sp->theta_e, ref_deg);

            if (fwd)
            {
                /* Forward crossing: wrapped angle moves from negative to >= 0 across ref_deg. */
                if (dp < 0.0 && dp > -90.0 && dc >= 0.0 && dc < 90.0)
                {
                    /* Sub-knot linear interpolation yields sub-microsecond trigger stability. */
                    double denom = dc - dp;
                    double frac  = (denom > 1e-9) ? (-dp / denom) : 0.0;
                    edge_idx[edge_cnt]  = idx;
                    edge_t_ms[edge_cnt] = sp->t_ms + frac * (sc->t_ms - sp->t_ms);
                    edge_cnt++;
                }
            }
            else
            {
                /* Reverse crossing: wrapped angle moves from positive to <= 0 across ref_deg. */
                if (dp > 0.0 && dp < 90.0 && dc <= 0.0 && dc > -90.0)
                {
                    double denom = dp - dc;
                    double frac  = (denom > 1e-9) ? (dp / denom) : 0.0;
                    edge_idx[edge_cnt]  = idx;
                    edge_t_ms[edge_cnt] = sp->t_ms + frac * (sc->t_ms - sp->t_ms);
                    edge_cnt++;
                }
            }
        }

        if (edge_cnt >= 2)
        {
            /* Oldest collected crossing is window start; newest crossing is window end. */
            act_cycles = edge_cnt - 1;
            base_start = (uint32_t)edge_idx[edge_cnt - 1];
            base_end   = (uint32_t)edge_idx[0];
            t_base_0   = edge_t_ms[edge_cnt - 1];
            t_base_1   = edge_t_ms[0];
            is_trig    = 1;
        }
    }

    if (!is_trig && e->ring_count > 1U)
    {
        /* Free-run fallback: capture the trailing window_ms milliseconds of ring history. */
        double t_end = RingGet(e, e->ring_count - 1U)->t_ms;
        double t_min = t_end - window_ms;
        base_start = 0U;
        for (uint32_t i = e->ring_count; i > 0U; i--)
        {
            if (RingGet(e, i - 1U)->t_ms <= t_min)
            {
                base_start = i - 1U;
                break;
            }
        }
        base_end = e->ring_count;
        t_base_0 = (base_end > base_start) ? RingGet(e, base_start)->t_ms : 0.0;
        t_base_1 = (base_end > base_start) ? RingGet(e, base_end - 1U)->t_ms : 0.0;
    }

    if (t_base_1 <= t_base_0) { t_base_1 = t_base_0 + 0.01; }

    *out_base_start    = base_start;
    *out_base_end      = base_end;
    *out_t_base_0      = t_base_0;
    *out_t_base_1      = t_base_1;
    *out_is_triggered  = is_trig;
    *out_actual_cycles = act_cycles;
}

/**
 * @brief Serialize the full simulation state and zoomed scope knots into a JSON payload.
 *
 * Used by `/api/step`, `/api/reset`, `/api/clear-fault`, and `/api/state`.
 * Computes the continuous zoom interval `[tView0, tView1]` inside the triggered
 * or free-run base window and exports up to `SIM_MAX_OUT_SAMPLES` (380) compact
 * 16-field knot tuples with -48/+16 knot padding for frontend RL pre-settling.
 *
 * @param[in]  e               Pointer to the simulation engine state.
 * @param[out] buf             Destination character buffer for JSON output.
 * @param[in]  cap             Capacity of @p buf in bytes.
 * @param[in]  scope_triggered Non-zero to enable rotor-angle-locked scope triggering.
 * @param[in]  trig_cycles     Requested electrical cycles to display (clamped to 1..4).
 * @param[in]  window_ms       Free-run time window in milliseconds.
 * @param[in]  zoom_start      Normalized zoom start fraction in [0.0, 1.0].
 * @param[in]  zoom_end        Normalized zoom end fraction in [0.0, 1.0].
 * @return Number of bytes written into @p buf (excluding null terminator).
 */
static size_t BuildStateJson(const SimEngine_t *e,
                             char *buf,
                             size_t cap,
                             int scope_triggered,
                             int trig_cycles,
                             double window_ms,
                             double zoom_start,
                             double zoom_end)
{
    Ctn_Measurements_t meas;
    Mtr_GetMeasurements(&e->mtr, &meas);
    Mtr_State_t st = Mtr_GetState(&e->mtr);
    uint8_t stage_en = IsStageActive(st);
    uint16_t faults = Mtr_GetFaultFlags(&e->mtr);

    if (trig_cycles < 1) { trig_cycles = 1; }
    if (trig_cycles > 4) { trig_cycles = 4; }
    if (zoom_start < 0.0) { zoom_start = 0.0; }
    if (zoom_end > 1.0)   { zoom_end = 1.0; }
    if (zoom_end <= zoom_start + 1e-6)
    {
        zoom_start = 0.0;
        zoom_end   = 1.0;
    }

    int hb0 = stage_en ? (int)HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_A) : 0;
    int hb1 = stage_en ? (int)HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_B) : 0;
    int hb2 = stage_en ? (int)HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_C) : 0;

    double theta_m_deg = fmod(e->plant.theta_mech_rad * (180.0 / 3.14159265358979323846), 360.0);
    if (theta_m_deg < 0.0) { theta_m_deg += 360.0; }

    size_t n = 0;
    n += (size_t)snprintf(buf + n, cap - n,
        "{"
        "\"simMs\":%.4f,"
        "\"state\":%d,"
        "\"stateName\":\"%s\","
        "\"faults\":%u,"
        "\"stageEn\":%u,"
        "\"sector\":%u,"
        "\"dir\":%d,"
        "\"targetDuty\":%.1f,"
        "\"appliedDuty\":%.1f,"
        "\"activeDuty\":%.1f,"
        "\"softRamp\":%u,"
        "\"bemfSample\":%u,"
        "\"vbus\":%.2f,"
        "\"loadNm\":%.3f,"
        "\"torqueNm\":%.4f,"
        "\"rpm\":%.1f,"
        "\"fwRpm\":%u,"
        "\"thetaE\":%.2f,"
        "\"thetaM\":%.2f,"
        "\"polePairs\":%u,"
        "\"compLag\":%.1f,"
        "\"phaseAdv\":%.1f,"
        "\"bemfValid\":%u,"
        "\"pwmState\":%u,"
        "\"zcPulse\":%u,"
        "\"spiActive\":%u,"
        "\"hb\":[%d,%d,%d],"
        "\"comp\":[%u,%u,%u],"
        "\"xor\":%u,"
        "\"iPh\":[%.3f,%.3f,%.3f],"
        "\"iDc\":%.3f,"
        "\"bemf\":[%.2f,%.2f,%.2f],"
        "\"ocThresh\":%.1f,"
        "\"pwmFreq\":%.1f,"
        "\"deadTimeNs\":%u,"
        "\"lPp\":%.6f,"
        "\"rPp\":%.4f,"
        "\"rdsOn\":%.5f,"
        "\"rShunt\":%.4f,",
        (double)e->sim_time_us * 0.001,
        (int)st,
        StateToName(st),
        (unsigned)faults,
        (unsigned)stage_en,
        (unsigned)(e->mtr.ctn.sector % 6U),
        (int)e->cmd_dir,
        e->target_duty_pct,
        e->applied_duty_pct,
        (double)e->mtr.ctn.duty * 0.1,
        (unsigned)e->soft_ramp,
        (unsigned)BldcMtrDrv_Hal_Gpio_GetBemfSampleMode(),
        e->plant.params.vbus_V,
        e->plant.torque_load_Nm,
        e->plant.torque_em_Nm,
        e->plant.speed_rpm,
        (unsigned)meas.speed_rpm,
        e->plant.theta_elec_deg,
        theta_m_deg,
        (unsigned)e->plant.params.pole_pairs,
        e->comp_lag_deg,
        e->phase_adv_deg,
        (unsigned)e->plant.bemf_valid,
        (unsigned)e->last_pwm_state,
        (unsigned)e->zc_event_pulse,
        (unsigned)e->spi_active,
        hb0, hb1, hb2,
        (unsigned)e->plant.comp_out[0],
        (unsigned)e->plant.comp_out[1],
        (unsigned)e->plant.comp_out[2],
        (unsigned)e->plant.comp_xor,
        e->plant.i_phase_A[0], e->plant.i_phase_A[1], e->plant.i_phase_A[2],
        e->plant.i_shunt_A,
        e->plant.bemf_V[0], e->plant.bemf_V[1], e->plant.bemf_V[2],
        (double)MOTOR_CFG_OC_THRESH_MA * 0.001,
        e->plant.params.pwm_freq_Hz,
        (unsigned)BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(),
        e->plant.params.l_pp_H,
        e->plant.params.r_pp_Ohm,
        e->plant.params.mosfet_rds_on_Ohm,
        e->plant.params.r_shunt_Ohm);

    uint32_t base_start    = 0U;
    uint32_t base_end      = e->ring_count;
    double   t_base_0      = 0.0;
    double   t_base_1      = 0.01;
    int      is_triggered  = 0;
    int      actual_cycles = 1;

    FindScopeTriggerWindow(e, st, scope_triggered, trig_cycles, window_ms,
                           &base_start, &base_end, &t_base_0, &t_base_1,
                           &is_triggered, &actual_cycles);

    /* Continuous exact view window [t_view_0, t_view_1] in ms — works all the way
     * down to 200 ns (5000x zoom) for real nanosecond MOSFET transient inspection! */
    double t_view_0 = t_base_0 + zoom_start * (t_base_1 - t_base_0);
    double t_view_1 = t_base_0 + zoom_end   * (t_base_1 - t_base_0);

    /* Pad ring index range by -48 / +16 knots (-240 us / +80 us) so both the
     * 200 us RL current pre-settle and zoomed PWM/Edge trigger phase locking
     * always have real backend plant knots available. */
    uint32_t base_len = (base_end > base_start) ? (base_end - base_start) : 0U;
    int32_t k0 = (int32_t)base_start + (int32_t)floor(zoom_start * (double)base_len) - 48;
    int32_t k1 = (int32_t)base_start + (int32_t)ceil(zoom_end * (double)base_len) + 16;
    if (k0 < 0) { k0 = 0; }
    if (k1 > (int32_t)e->ring_count) { k1 = (int32_t)e->ring_count; }
    if (k1 < k0) { k1 = k0; }

    uint32_t avail = (uint32_t)(k1 - k0);
    uint32_t out_n = avail;
    if (out_n > SIM_MAX_OUT_SAMPLES) { out_n = SIM_MAX_OUT_SAMPLES; }

    double deg_start = zoom_start * (double)actual_cycles * 360.0;
    double deg_end   = zoom_end   * (double)actual_cycles * 360.0;

    n += (size_t)snprintf(buf + n, cap - n,
        "\"triggered\":%d,\"trigCycles\":%d,\"degStart\":%.3f,\"degEnd\":%.3f,"
        "\"tBase0\":%.6f,\"tBase1\":%.6f,\"tView0\":%.6f,\"tView1\":%.6f,\"knots\":[",
        is_triggered, actual_cycles, deg_start, deg_end,
        t_base_0, t_base_1, t_view_0, t_view_1);

    /* Compact electromechanical knot tuple (16 fields):
     * [t_ms, theta_e, vbus, duty, eA, eB, eC, iA, iB, iC, iDc, stageEn, sec, dmMask, compBits, xor] */
    for (uint32_t i = 0U; i < out_n && n + 180U < cap; i++)
    {
        uint32_t src = (uint32_t)k0;
        if (out_n > 1U)
        {
            src = (uint32_t)k0 + (uint32_t)(((uint64_t)i * (uint64_t)(avail - 1U)) / (uint64_t)(out_n - 1U));
        }
        const SimSample_t *p = RingGet(e, src);
        uint8_t comp_bits = (uint8_t)((p->comp[0] ? 1U : 0U) |
                                      (p->comp[1] ? 2U : 0U) |
                                      (p->comp[2] ? 4U : 0U));
        n += (size_t)snprintf(buf + n, cap - n,
            "%s[%.4f,%.1f,%.2f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%u,%u,%u,%u]",
            (i == 0U) ? "" : ",",
            p->t_ms, p->theta_e, p->vbus, p->duty,
            p->bemf[0], p->bemf[1], p->bemf[2],
            p->i_ph[0], p->i_ph[1], p->i_ph[2], p->i_dc,
            (unsigned)p->stage_en, (unsigned)p->sector,
            (unsigned)p->demag_mask, (unsigned)comp_bits, (unsigned)p->comp_xor);
    }

    n += (size_t)snprintf(buf + n, cap - n, "]}");
    return n;
}

/* --------------------------------------------------------------------------
 * HTTP/1.1 Keep-Alive server helpers
 * -------------------------------------------------------------------------- */

/**
 * @brief Transmit an entire byte buffer over a connected TCP socket.
 *
 * Loops over partial `send()` completions until all @p len bytes are written
 * or an error/disconnect occurs.
 *
 * @param[in] fd   Connected client socket descriptor.
 * @param[in] data Pointer to the source byte buffer.
 * @param[in] len  Number of bytes to transmit.
 * @return 0 if all bytes were sent; -1 on socket error or peer disconnect.
 */
static int SendAll(sock_t fd, const char *data, size_t len)
{
    size_t sent = 0;
    while (sent < len)
    {
        int r = send(fd, data + sent, (int)(len - sent), 0);
        if (r <= 0) { return -1; }
        sent += (size_t)r;
    }
    return 0;
}

/**
 * @brief Format and transmit an HTTP/1.1 response header and optional body.
 *
 * @param[in] fd           Connected client socket descriptor.
 * @param[in] status       Numeric HTTP status code (e.g. 200, 404).
 * @param[in] status_text  Reason phrase matching @p status (e.g. "OK").
 * @param[in] content_type MIME type string for the `Content-Type` header.
 * @param[in] body         Pointer to the response body bytes (may be NULL if @p body_len == 0).
 * @param[in] body_len     Length of @p body in bytes.
 * @param[in] keep_alive   Non-zero to send `Connection: keep-alive`; 0 for `close`.
 */
static void SendHttpResponse(sock_t fd,
                             int status,
                             const char *status_text,
                             const char *content_type,
                             const char *body,
                             size_t body_len,
                             int keep_alive)
{
    char hdr[512];
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 %d %s\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %lu\r\n"
        "Cache-Control: no-cache\r\n"
        "Connection: %s\r\n"
        "\r\n",
        status, status_text, content_type, (unsigned long)body_len,
        keep_alive ? "keep-alive" : "close");
    if (SendAll(fd, hdr, (size_t)hlen) == 0 && body_len > 0)
    {
        (void)SendAll(fd, body, body_len);
    }
}

/**
 * @brief Map a static asset file extension to its HTTP MIME `Content-Type`.
 *
 * @param[in] path File path or filename to inspect.
 * @return Constant MIME type string (defaults to `application/octet-stream`).
 */
static const char *MimeTypeOf(const char *path)
{
    const char *ext = strrchr(path, '.');
    if (!ext) { return "application/octet-stream"; }
    if (strcmp(ext, ".html") == 0) { return "text/html; charset=utf-8"; }
    if (strcmp(ext, ".css")  == 0) { return "text/css; charset=utf-8"; }
    if (strcmp(ext, ".js")   == 0) { return "application/javascript; charset=utf-8"; }
    if (strcmp(ext, ".svg")  == 0) { return "image/svg+xml"; }
    if (strcmp(ext, ".json") == 0) { return "application/json"; }
    if (strcmp(ext, ".png")  == 0) { return "image/png"; }
    return "application/octet-stream";
}

/**
 * @brief Serve a static frontend file from `g_web_dir` with directory-traversal protection.
 *
 * Maps `/` to `index.html`, rejects paths containing `..` or `\` with HTTP 403,
 * enforces a 4 MiB file size cap, and streams the file with its detected MIME type.
 *
 * @param[in] fd         Connected client socket descriptor.
 * @param[in] url_path   Sanitized URL path (query string already stripped).
 * @param[in] keep_alive Non-zero to keep the HTTP/1.1 connection alive.
 */
static void ServeStaticFile(sock_t fd, const char *url_path, int keep_alive)
{
    const char *rel = (strcmp(url_path, "/") == 0) ? "index.html" : (url_path + 1);

    if (strstr(rel, "..") != NULL || strchr(rel, '\\') != NULL)
    {
        const char *msg = "403 Forbidden";
        SendHttpResponse(fd, 403, "Forbidden", "text/plain", msg, strlen(msg), keep_alive);
        return;
    }

    char full[1024];
    snprintf(full, sizeof(full), "%s/%s", g_web_dir, rel);

    FILE *fp = fopen(full, "rb");
    if (!fp)
    {
        const char *msg = "404 Not Found";
        SendHttpResponse(fd, 404, "Not Found", "text/plain", msg, strlen(msg), keep_alive);
        return;
    }

    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsize < 0 || fsize > 4 * 1024 * 1024)
    {
        fclose(fp);
        const char *msg = "500 File Too Large";
        SendHttpResponse(fd, 500, "Internal Server Error", "text/plain", msg, strlen(msg), keep_alive);
        return;
    }

    char *data = (char *)malloc((size_t)fsize + 1U);
    if (!data)
    {
        fclose(fp);
        return;
    }
    size_t got = fread(data, 1, (size_t)fsize, fp);
    fclose(fp);

    SendHttpResponse(fd, 200, "OK", MimeTypeOf(full), data, got, keep_alive);
    free(data);
}

static char g_resp_buf[SIM_RESP_BUF_SIZE];

/* Zero-snprintf binary Float64Array frame builder (56 header doubles + out_n*16 knot doubles) */
#define SIM_BIN_HDR_DOUBLES (56U)

/**
 * @brief Pack the simulation telemetry and zoomed scope knots into a binary Float64Array frame.
 *
 * Used by `POST /api/frame` for zero-`snprintf` 60 FPS streaming to the Web Worker.
 * Binary layout (IEEE-754 little-endian `double`, native host byte order):
 * - `out[0..55]`  (`SIM_BIN_HDR_DOUBLES`): magic version `20261205.0`, live motor/plant
 *   telemetry, half-bridge modes, comparator/XOR states, MOSFET/shunt parameters,
 *   trigger/zoom bounds (`tBase0..tView1`), exported knot count `out_n`, and `bemfSample`.
 * - `out[56 .. 56 + out_n*16 - 1]`: `out_n` downsampled 16-double electromechanical knots
 *   (up to `SIM_BIN_MAX_OUT_SAMPLES` = 1600) with demagnetization-mask aggregation across
 *   decimated spans so brief inductive flyback pulses are preserved.
 * Clears one-shot event pulses (`zc_event_pulse`, `spi_active`) after latching them.
 *
 * @param[in,out] e               Pointer to the simulation engine state.
 * @param[out]    out             Destination `double` array buffer.
 * @param[in]     max_doubles     Capacity of @p out in `double` elements.
 * @param[in]     scope_triggered Non-zero to enable rotor-angle-locked scope triggering.
 * @param[in]     trig_cycles     Requested electrical cycles to display (clamped to 1..4).
 * @param[in]     window_ms       Free-run fallback window duration in milliseconds.
 * @param[in]     zoom_start      Normalized zoom start fraction in [0.0, 1.0].
 * @param[in]     zoom_end        Normalized zoom end fraction in [0.0, 1.0].
 * @return Total payload size in bytes (`(56 + out_n * 16) * sizeof(double)`), or 0 if buffer is too small.
 */
static size_t BuildStateBinary(SimEngine_t *e,
                               double *out,
                               size_t max_doubles,
                               int scope_triggered,
                               int trig_cycles,
                               double window_ms,
                               double zoom_start,
                               double zoom_end)
{
    if (max_doubles < SIM_BIN_HDR_DOUBLES) { return 0U; }

    Ctn_Measurements_t meas;
    Mtr_GetMeasurements(&e->mtr, &meas);
    Mtr_State_t st = Mtr_GetState(&e->mtr);
    uint8_t stage_en = IsStageActive(st);
    uint16_t faults = Mtr_GetFaultFlags(&e->mtr);

    if (trig_cycles < 1) { trig_cycles = 1; }
    if (trig_cycles > 4) { trig_cycles = 4; }
    if (zoom_start < 0.0) { zoom_start = 0.0; }
    if (zoom_end > 1.0)   { zoom_end = 1.0; }
    if (zoom_end <= zoom_start + 1e-6) { zoom_start = 0.0; zoom_end = 1.0; }

    int hb0 = stage_en ? (int)HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_A) : 0;
    int hb1 = stage_en ? (int)HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_B) : 0;
    int hb2 = stage_en ? (int)HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_C) : 0;

    double theta_m_deg = fmod(e->plant.theta_mech_rad * (180.0 / 3.14159265358979323846), 360.0);
    if (theta_m_deg < 0.0) { theta_m_deg += 360.0; }

    uint32_t base_start    = 0U;
    uint32_t base_end      = e->ring_count;
    double   t_base_0      = 0.0;
    double   t_base_1      = 0.01;
    int      is_triggered  = 0;
    int      actual_cycles = 1;

    FindScopeTriggerWindow(e, st, scope_triggered, trig_cycles, window_ms,
                           &base_start, &base_end, &t_base_0, &t_base_1,
                           &is_triggered, &actual_cycles);

    double t_view_0 = t_base_0 + zoom_start * (t_base_1 - t_base_0);
    double t_view_1 = t_base_0 + zoom_end   * (t_base_1 - t_base_0);

    uint32_t base_len = (base_end > base_start) ? (base_end - base_start) : 0U;
    int32_t k0 = (int32_t)base_start + (int32_t)floor(zoom_start * (double)base_len) - 48;
    int32_t k1 = (int32_t)base_start + (int32_t)ceil(zoom_end * (double)base_len) + 16;
    if (k0 < 0) { k0 = 0; }
    if (k1 > (int32_t)e->ring_count) { k1 = (int32_t)e->ring_count; }
    if (k1 < k0) { k1 = k0; }

    uint32_t avail = (uint32_t)(k1 - k0);
    uint32_t out_n = avail;
    if (out_n > SIM_BIN_MAX_OUT_SAMPLES) { out_n = SIM_BIN_MAX_OUT_SAMPLES; }
    while (SIM_BIN_HDR_DOUBLES + (size_t)out_n * 16U > max_doubles && out_n > 0U)
    {
        out_n--;
    }

    double deg_start = zoom_start * (double)actual_cycles * 360.0;
    double deg_end   = zoom_end   * (double)actual_cycles * 360.0;

    /* Latch and clear one-shot activity flags so each edge is reported once to the UI. */
    uint8_t zc_pulse   = e->zc_event_pulse;
    uint8_t spi_active = e->spi_active;
    e->zc_event_pulse  = 0U;
    e->spi_active      = 0U;

    /* Pack 56-double fixed binary header (magic schema tag 20261205.0 at index 0). */
    out[0]  = 20261205.0;
    out[1]  = (double)e->sim_time_us * 0.001;
    out[2]  = (double)st;
    out[3]  = (double)faults;
    out[4]  = (double)stage_en;
    out[5]  = (double)(e->mtr.ctn.sector % 6U);
    out[6]  = (double)e->cmd_dir;
    out[7]  = e->target_duty_pct;
    out[8]  = e->applied_duty_pct;
    out[9]  = (double)e->mtr.ctn.duty * 0.1;
    out[10] = (double)e->soft_ramp;
    out[11] = e->plant.params.vbus_V;
    out[12] = e->plant.torque_load_Nm;
    out[13] = e->plant.torque_em_Nm;
    out[14] = e->plant.speed_rpm;
    out[15] = (double)meas.speed_rpm;
    out[16] = e->plant.theta_elec_deg;
    out[17] = theta_m_deg;
    out[18] = (double)e->plant.params.pole_pairs;
    out[19] = e->comp_lag_deg;
    out[20] = e->phase_adv_deg;
    out[21] = (double)e->plant.bemf_valid;
    out[22] = (double)e->last_pwm_state;
    out[23] = (double)zc_pulse;
    out[24] = (double)spi_active;
    out[25] = (double)hb0;
    out[26] = (double)hb1;
    out[27] = (double)hb2;
    out[28] = (double)e->plant.comp_out[0];
    out[29] = (double)e->plant.comp_out[1];
    out[30] = (double)e->plant.comp_out[2];
    out[31] = (double)e->plant.comp_xor;
    out[32] = e->plant.i_phase_A[0];
    out[33] = e->plant.i_phase_A[1];
    out[34] = e->plant.i_phase_A[2];
    out[35] = e->plant.i_shunt_A;
    out[36] = e->plant.bemf_V[0];
    out[37] = e->plant.bemf_V[1];
    out[38] = e->plant.bemf_V[2];
    out[39] = (double)MOTOR_CFG_OC_THRESH_MA * 0.001;
    out[40] = e->plant.params.pwm_freq_Hz;
    out[41] = (double)BldcMtrDrv_Hal_Pwm_GetDeadTimeNs();
    out[42] = e->plant.params.l_pp_H;
    out[43] = e->plant.params.r_pp_Ohm;
    out[44] = e->plant.params.mosfet_rds_on_Ohm;
    out[45] = e->plant.params.r_shunt_Ohm;
    out[46] = (double)is_triggered;
    out[47] = (double)actual_cycles;
    out[48] = deg_start;
    out[49] = deg_end;
    out[50] = t_base_0;
    out[51] = t_base_1;
    out[52] = t_view_0;
    out[53] = t_view_1;
    out[54] = (double)out_n;
    out[55] = (double)BldcMtrDrv_Hal_Gpio_GetBemfSampleMode();

    /* Pack downsampled 16-double electromechanical knots; scan skipped knots in each
     * decimation bucket so brief body-diode demagnetization pulses are never dropped. */
    for (uint32_t i = 0U; i < out_n; i++)
    {
        uint32_t src = (uint32_t)k0;
        uint32_t src_end = src;
        if (out_n > 1U)
        {
            src = (uint32_t)k0 + (uint32_t)(((uint64_t)i * (uint64_t)(avail - 1U)) / (uint64_t)(out_n - 1U));
            if (i + 1U < out_n)
            {
                uint32_t nxt = (uint32_t)k0 + (uint32_t)(((uint64_t)(i + 1U) * (uint64_t)(avail - 1U)) / (uint64_t)(out_n - 1U));
                src_end = (nxt > src) ? (nxt - 1U) : src;
            }
            else
            {
                src_end = src;
            }
        }
        const SimSample_t *p = RingGet(e, src);
        uint8_t dm_agg = p->demag_mask;
        for (uint32_t j = src + 1U; j <= src_end; j++)
        {
            uint8_t d = RingGet(e, j)->demag_mask;
            if (d != 0U) { dm_agg = d; break; }
        }
        uint8_t comp_bits = (uint8_t)((p->comp[0] ? 1U : 0U) |
                                      (p->comp[1] ? 2U : 0U) |
                                      (p->comp[2] ? 4U : 0U));
        double *dst = &out[SIM_BIN_HDR_DOUBLES + (size_t)i * 16U];
        dst[0]  = p->t_ms;
        dst[1]  = p->theta_e;
        dst[2]  = p->vbus;
        dst[3]  = p->duty;
        dst[4]  = p->bemf[0];
        dst[5]  = p->bemf[1];
        dst[6]  = p->bemf[2];
        dst[7]  = p->i_ph[0];
        dst[8]  = p->i_ph[1];
        dst[9]  = p->i_ph[2];
        dst[10] = p->i_dc;
        dst[11] = (double)p->stage_en;
        dst[12] = (double)p->sector;
        dst[13] = (double)dm_agg;
        dst[14] = (double)comp_bits;
        dst[15] = (double)p->comp_xor;
    }

    return (SIM_BIN_HDR_DOUBLES + (size_t)out_n * 16U) * sizeof(double);
}

/**
 * @brief Parse control and scope-window parameters from a JSON POST request body.
 *
 * Updates the global simulation engine (`g_eng`), pacing flags (`g_paused`,
 * `g_time_scale`), and BEMF sampling mode in place, clamping every numeric
 * input to safe physical bounds. Scope viewport parameters are returned via
 * caller-provided output pointers.
 *
 * @param[in]     body        Null-terminated JSON request body string.
 * @param[in,out] triggered   Scope trigger enable flag (0 = free-run, 1 = triggered).
 * @param[in,out] trig_cycles Number of electrical cycles to capture (clamped 1..4).
 * @param[in,out] window_ms   Free-run window duration in ms (clamped 0.5..75.0).
 * @param[in,out] zoom_start  Normalized zoom start fraction.
 * @param[in,out] zoom_end    Normalized zoom end fraction.
 */
static void ParseControlBody(const char *body,
                             int *triggered,
                             int *trig_cycles,
                             double *window_ms,
                             double *zoom_start,
                             double *zoom_end)
{
    double val = 0.0;
    int ival = 0;

    if (JsonGetDouble(body, "duty", &val))
    {
        if (val < 0.0) { val = 0.0; }
        if (val > 100.0) { val = 100.0; }
        g_eng.target_duty_pct = val;
    }
    if (JsonGetDouble(body, "vbus", &val))
    {
        if (val < 8.0) { val = 8.0; }
        if (val > 30.0) { val = 30.0; }
        g_eng.vbus_cmd_V = val;
    }
    if (JsonGetDouble(body, "load", &val))
    {
        if (val < 0.0) { val = 0.0; }
        if (val > 0.60) { val = 0.60; }
        g_eng.load_torque_Nm = val;
    }
    if (JsonGetDouble(body, "compLag", &val))
    {
        if (val < 0.0) { val = 0.0; }
        if (val > 30.0) { val = 30.0; }
        g_eng.comp_lag_deg = val;
    }
    if (JsonGetDouble(body, "phaseAdv", &val))
    {
        if (val < 0.0) { val = 0.0; }
        if (val > 30.0) { val = 30.0; }
        g_eng.phase_adv_deg = val;
    }
    if (JsonGetInt(body, "dir", &ival))
    {
        g_eng.cmd_dir = (ival != 0) ? CTN_DIR_REVERSE : CTN_DIR_FORWARD;
    }
    if (JsonGetInt(body, "softRamp", &ival))
    {
        g_eng.soft_ramp = (ival != 0) ? 1U : 0U;
    }
    if (JsonGetInt(body, "bemfSample", &ival))
    {
        Hal_BemfSampleMode_t want = (ival != 0)
                                  ? HAL_BEMF_SAMPLE_PWM_16KHZ
                                  : HAL_BEMF_SAMPLE_EXT_IRQ;
        if (BldcMtrDrv_Hal_Gpio_GetBemfSampleMode() != want)
        {
            BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(want);
        }
        g_eng.bemf_sample_mode = want;
    }
    if (JsonGetInt(body, "pwmFreq", &ival))
    {
        uint32_t want_hz = (uint32_t)ival;
        if ((want_hz == (uint32_t)HAL_PWM_FREQ_16KHZ) ||
            (want_hz == (uint32_t)HAL_PWM_FREQ_20KHZ) ||
            (want_hz == (uint32_t)HAL_PWM_FREQ_24KHZ))
        {
            if (BldcMtrDrv_Hal_Pwm_GetFreqHz() != want_hz)
            {
                (void)BldcMtrDrv_Hal_Pwm_SetFreqHz(want_hz);
            }
            g_eng.params.pwm_freq_Hz       = (double)want_hz;
            g_eng.plant.params.pwm_freq_Hz = (double)want_hz;
        }
    }
    if (JsonGetInt(body, "paused", &ival))
    {
        g_paused = (ival != 0) ? 1 : 0;
    }
    if (JsonGetDouble(body, "timeScale", &val))
    {
        if (val < 0.0001) { val = 0.0001; }
        if (val > 4.0)    { val = 4.0; }
        g_time_scale = val;
    }
    if (JsonGetInt(body, "triggered", &ival))
    {
        *triggered = (ival != 0) ? 1 : 0;
    }
    if (JsonGetInt(body, "cycles", &ival))
    {
        if (ival < 1) { ival = 1; }
        if (ival > 4) { ival = 4; }
        *trig_cycles = ival;
    }
    if (JsonGetDouble(body, "windowMs", &val))
    {
        if (val < 0.5) { val = 0.5; }
        if (val > 75.0) { val = 75.0; }
        *window_ms = val;
    }
    if (JsonGetDouble(body, "zoomStart", &val))
    {
        *zoom_start = val;
    }
    if (JsonGetDouble(body, "zoomEnd", &val))
    {
        *zoom_end = val;
    }
}

/**
 * @brief Dispatch a parsed HTTP/1.1 request to the SIL API endpoints or static file server.
 *
 * Supported routes:
 * - `POST /api/frame`: enables concurrent background physics (`g_auto_run = 1`),
 *   updates controls, and returns the binary `Float64Array` snapshot (`application/octet-stream`).
 * - `POST /api/step`: switches to deterministic single-step mode (`g_auto_run = 0`),
 *   advances by `stepUs`, and returns JSON.
 * - `POST /api/reset`: resets firmware, HAL, and plant to initial standstill.
 * - `POST /api/clear-fault`: clears inverter/firmware fault latches and returns JSON.
 * - `GET  /api/state`: returns current state snapshot as JSON without stepping.
 * - `GET  /<asset>`: serves static web frontend assets from `g_web_dir`.
 *
 * @param[in] fd         Connected client socket descriptor.
 * @param[in] method     HTTP method token (e.g. "GET", "POST").
 * @param[in] path       HTTP request target path (may include query string for GET).
 * @param[in] body       Null-terminated request body string.
 * @param[in] keep_alive Non-zero if the client requested HTTP/1.1 Keep-Alive.
 */
static void HandleHttpRequest(sock_t fd,
                              const char *method,
                              const char *path,
                              const char *body,
                              int keep_alive)
{
    /* Fast concurrent binary endpoint (used by Web Worker, zero snprintf overhead) */
    if (strcmp(method, "POST") == 0 && strcmp(path, "/api/frame") == 0)
    {
        int triggered = 1;
        int trig_cycles = 1;
        double window_ms = 6.0;
        double zoom_start = 0.0;
        double zoom_end = 1.0;
        size_t len = 0U;

        SimLock();
        g_auto_run = 1;
        g_last_client_us = NowMonotonicUs();
        ParseControlBody(body, &triggered, &trig_cycles, &window_ms, &zoom_start, &zoom_end);
        len = BuildStateBinary(&g_eng,
                               (double *)(void *)g_resp_buf,
                               sizeof(g_resp_buf) / sizeof(double),
                               triggered, trig_cycles, window_ms,
                               zoom_start, zoom_end);
        SimUnlock();

        SendHttpResponse(fd, 200, "OK", "application/octet-stream", g_resp_buf, len, keep_alive);
        return;
    }

    if (strcmp(method, "POST") == 0 && strcmp(path, "/api/step") == 0)
    {
        int step_us = 1000;
        int ival = 0;
        int triggered = 1;
        int trig_cycles = 1;
        double window_ms = 6.0;
        double zoom_start = 0.0;
        double zoom_end = 1.0;
        size_t len = 0U;

        SimLock();
        g_auto_run = 0;
        g_last_client_us = NowMonotonicUs();
        ParseControlBody(body, &triggered, &trig_cycles, &window_ms, &zoom_start, &zoom_end);
        if (JsonGetInt(body, "stepUs", &ival))
        {
            if (ival < 0) { ival = 0; }
            if (ival > 25000) { ival = 25000; }
            step_us = ival;
        }
        SimEngine_StepUs(&g_eng, (uint32_t)step_us);
        len = BuildStateJson(&g_eng, g_resp_buf, sizeof(g_resp_buf),
                             triggered, trig_cycles, window_ms,
                             zoom_start, zoom_end);
        g_eng.zc_event_pulse = 0U;
        g_eng.spi_active = 0U;
        SimUnlock();

        SendHttpResponse(fd, 200, "OK", "application/json", g_resp_buf, len, keep_alive);
        return;
    }

    if (strcmp(method, "POST") == 0 && strcmp(path, "/api/reset") == 0)
    {
        size_t len = 0U;
        SimLock();
        SimEngine_Reset(&g_eng);
        len = BuildStateJson(&g_eng, g_resp_buf, sizeof(g_resp_buf), 1, 1, 6.0, 0.0, 1.0);
        SimUnlock();
        SendHttpResponse(fd, 200, "OK", "application/json", g_resp_buf, len, keep_alive);
        return;
    }

    if (strcmp(method, "POST") == 0 && strcmp(path, "/api/clear-fault") == 0)
    {
        size_t len = 0U;
        SimLock();
        g_eng.target_duty_pct = 0.0;
        g_eng.applied_duty_pct = 0.0;
        g_eng.plant.inv.shoot_through_fault = 0U;
        g_eng.plant.inv.vds_ov_fault = 0U;
        HostSim_SetPinInput(HAL_PIN_GATEDRV_FAULT, 1U);
        Mtr_SetCommand(&g_eng.mtr, 0U, g_eng.cmd_dir);
        Mtr_Step(&g_eng.mtr);
        (void)Mtr_ClearFault(&g_eng.mtr);
        Mtr_Step(&g_eng.mtr);
        len = BuildStateJson(&g_eng, g_resp_buf, sizeof(g_resp_buf), 1, 1, 6.0, 0.0, 1.0);
        SimUnlock();
        SendHttpResponse(fd, 200, "OK", "application/json", g_resp_buf, len, keep_alive);
        return;
    }

    if (strcmp(method, "GET") == 0 && strcmp(path, "/api/state") == 0)
    {
        size_t len = 0U;
        SimLock();
        len = BuildStateJson(&g_eng, g_resp_buf, sizeof(g_resp_buf), 1, 1, 6.0, 0.0, 1.0);
        SimUnlock();
        SendHttpResponse(fd, 200, "OK", "application/json", g_resp_buf, len, keep_alive);
        return;
    }

    if (strcmp(method, "GET") == 0)
    {
        char clean_path[256];
        strncpy(clean_path, path, sizeof(clean_path) - 1U);
        clean_path[sizeof(clean_path) - 1U] = '\0';
        char *q = strchr(clean_path, '?');
        if (q) { *q = '\0'; }
        ServeStaticFile(fd, clean_path, keep_alive);
        return;
    }

    const char *msg = "405 Method Not Allowed";
    SendHttpResponse(fd, 405, "Method Not Allowed", "text/plain", msg, strlen(msg), keep_alive);
}

typedef struct
{
    sock_t fd;
    char   buf[SIM_REQ_BUF_SIZE];
    size_t len;
} ClientConn_t;

/**
 * @brief Parse and dispatch all complete HTTP/1.1 requests buffered for a client connection.
 *
 * Handles pipelined and keep-alive requests by locating `\r\n\r\n`, reading
 * `Content-Length`, waiting for partial bodies, invoking `HandleHttpRequest()`,
 * and shifting any remaining bytes to the front of `c->buf`.
 *
 * @param[in,out] c Pointer to the client connection state and receive buffer.
 * @return 0 to keep the connection open (awaiting more data); -1 to close the socket.
 */
static int ProcessClientBuffer(ClientConn_t *c)
{
    for (;;)
    {
        c->buf[c->len] = '\0';
        char *hdr_end = strstr(c->buf, "\r\n\r\n");
        if (!hdr_end) { return 0; }

        size_t hdr_len = (size_t)(hdr_end - c->buf) + 4U;
        size_t content_len = 0U;
        const char *cl = strstr(c->buf, "Content-Length:");
        if (!cl) { cl = strstr(c->buf, "content-length:"); }
        if (cl && cl < hdr_end)
        {
            content_len = (size_t)strtoul(cl + 15, NULL, 10);
        }

        if (hdr_len + content_len > sizeof(c->buf) - 1U) { return -1; }
        if (c->len < hdr_len + content_len) { return 0; }

        char method[16] = { 0 };
        char path[256]  = { 0 };
        if (sscanf(c->buf, "%15s %255s", method, path) != 2) { return -1; }

        int keep_alive = 1;
        const char *conn = strstr(c->buf, "Connection: close");
        if (!conn) { conn = strstr(c->buf, "connection: close"); }
        if (conn && conn < hdr_end) { keep_alive = 0; }

        char saved = c->buf[hdr_len + content_len];
        c->buf[hdr_len + content_len] = '\0';
        const char *body = c->buf + hdr_len;

        HandleHttpRequest(c->fd, method, path, body, keep_alive);

        c->buf[hdr_len + content_len] = saved;

        size_t consumed = hdr_len + content_len;
        if (c->len > consumed)
        {
            memmove(c->buf, c->buf + consumed, c->len - consumed);
            c->len -= consumed;
        }
        else
        {
            c->len = 0U;
        }

        if (!keep_alive) { return -1; }
    }
}

/**
 * @brief Auto-detect the web frontend directory relative to the current working directory.
 *
 * Probes standard relative paths for `index.html` and updates `g_web_dir` on
 * the first match (can be overridden via `--web-dir`).
 */
static void AutoDetectWebDir(void)
{
    static const char *k_candidates[] = {
        "Tools/SimServer/web",
        "../Tools/SimServer/web",
        "../../Tools/SimServer/web",
        "web"
    };
    for (size_t i = 0; i < sizeof(k_candidates) / sizeof(k_candidates[0]); i++)
    {
        char test[600];
        snprintf(test, sizeof(test), "%s/index.html", k_candidates[i]);
        FILE *fp = fopen(test, "rb");
        if (fp)
        {
            fclose(fp);
            strncpy(g_web_dir, k_candidates[i], sizeof(g_web_dir) - 1U);
            g_web_dir[sizeof(g_web_dir) - 1U] = '\0';
            return;
        }
    }
}

/**
 * @brief Entry point for the BldcMtrDrv SIL Studio native HTTP/1.1 simulation server.
 *
 * Parses `--port` and `--web-dir`, initializes Winsock (on Windows) and the SIL
 * engine, spawns the concurrent `PhysicsThreadProc` worker, binds a loopback
 * TCP listener on `127.0.0.1:<port>`, and runs a single-threaded `select()`
 * multiplexing loop with `TCP_NODELAY` for up to `SIM_MAX_CLIENTS` keep-alive
 * clients until SIGINT/SIGTERM triggers graceful shutdown.
 *
 * @param[in] argc Command-line argument count.
 * @param[in] argv Command-line argument vector.
 * @return 0 on clean shutdown; 1 on socket or Winsock initialization failure.
 */
int main(int argc, char **argv)
{
    int port = SIM_DEFAULT_PORT;

    AutoDetectWebDir();
    for (int i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc)
        {
            port = atoi(argv[++i]);
        }
        else if (strcmp(argv[i], "--web-dir") == 0 && i + 1 < argc)
        {
            strncpy(g_web_dir, argv[++i], sizeof(g_web_dir) - 1U);
            g_web_dir[sizeof(g_web_dir) - 1U] = '\0';
        }
    }

    signal(SIGINT, OnSignal);
    signal(SIGTERM, OnSignal);

#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
    {
        fprintf(stderr, "WSAStartup failed\n");
        return 1;
    }
#endif

    SimLockInit();
    SimEngine_Reset(&g_eng);

#ifdef _WIN32
    HANDLE hPhysThread = CreateThread(NULL, 0, PhysicsThreadProc, NULL, 0, NULL);
#else
    pthread_t phys_thread;
    int has_phys_thread = (pthread_create(&phys_thread, NULL, PhysicsThreadProc, NULL) == 0);
#endif

    sock_t srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv == SOCK_INVALID)
    {
        fprintf(stderr, "socket() failed\n");
        return 1;
    }

    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, (const char *)&opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons((uint16_t)port);

    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) != 0)
    {
        fprintf(stderr, "bind() failed on 127.0.0.1:%d\n", port);
        SOCK_CLOSE(srv);
        return 1;
    }

    if (listen(srv, 16) != 0)
    {
        fprintf(stderr, "listen() failed\n");
        SOCK_CLOSE(srv);
        return 1;
    }

    printf("BldcMtrDrv SIL Studio running at http://127.0.0.1:%d\n", port);
    printf("Serving frontend from: %s\n", g_web_dir);
    fflush(stdout);

    ClientConn_t clients[SIM_MAX_CLIENTS];
    for (int i = 0; i < SIM_MAX_CLIENTS; i++)
    {
        clients[i].fd  = SOCK_INVALID;
        clients[i].len = 0U;
    }

    while (g_running)
    {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(srv, &rfds);
        sock_t max_fd = srv;

        for (int i = 0; i < SIM_MAX_CLIENTS; i++)
        {
            if (clients[i].fd != SOCK_INVALID)
            {
                FD_SET(clients[i].fd, &rfds);
                if (clients[i].fd > max_fd) { max_fd = clients[i].fd; }
            }
        }

        struct timeval tv;
        tv.tv_sec  = 0;
        tv.tv_usec = 100000;

        int ready = select((int)max_fd + 1, &rfds, NULL, NULL, &tv);
        if (ready <= 0) { continue; }

        if (FD_ISSET(srv, &rfds))
        {
            sock_t cfd = accept(srv, NULL, NULL);
            if (cfd != SOCK_INVALID)
            {
                int nd = 1;
                setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, (const char *)&nd, sizeof(nd));
                int placed = 0;
                for (int i = 0; i < SIM_MAX_CLIENTS; i++)
                {
                    if (clients[i].fd == SOCK_INVALID)
                    {
                        clients[i].fd  = cfd;
                        clients[i].len = 0U;
                        placed = 1;
                        break;
                    }
                }
                if (!placed) { SOCK_CLOSE(cfd); }
            }
        }

        for (int i = 0; i < SIM_MAX_CLIENTS; i++)
        {
            if (clients[i].fd != SOCK_INVALID && FD_ISSET(clients[i].fd, &rfds))
            {
                size_t avail = sizeof(clients[i].buf) - 1U - clients[i].len;
                int n = recv(clients[i].fd, clients[i].buf + clients[i].len, (int)avail, 0);
                if (n <= 0)
                {
                    SOCK_CLOSE(clients[i].fd);
                    clients[i].fd  = SOCK_INVALID;
                    clients[i].len = 0U;
                }
                else
                {
                    clients[i].len += (size_t)n;
                    if (ProcessClientBuffer(&clients[i]) != 0)
                    {
                        SOCK_CLOSE(clients[i].fd);
                        clients[i].fd  = SOCK_INVALID;
                        clients[i].len = 0U;
                    }
                }
            }
        }
    }

    g_running = 0;
#ifdef _WIN32
    if (hPhysThread)
    {
        WaitForSingleObject(hPhysThread, 2000);
        CloseHandle(hPhysThread);
    }
#else
    if (has_phys_thread)
    {
        pthread_join(phys_thread, NULL);
    }
#endif
    SimLockDestroy();

    for (int i = 0; i < SIM_MAX_CLIENTS; i++)
    {
        if (clients[i].fd != SOCK_INVALID) { SOCK_CLOSE(clients[i].fd); }
    }
    SOCK_CLOSE(srv);

#ifdef _WIN32
    WSACleanup();
#endif
    return 0;
}
