/**
 * @file    Tests/test_bldcmtrdrv.c
 * @brief   Comprehensive C99 unit & integration test suite for the sensorless
 *          BEMF XOR BLDC motor controller (States 0..5 + 6 FAULT, Q15 math,
 *          IPD / Fixed & Random Align, CPU-tick phase-advance countdown, Stall
 *          recovery at duty < 20, and drop-in TLE9563 / Discrete GateDrv swap).
 */

#include "Bsp_Board.h"
#include "Motor_Cfg.h"
#include "Start_Cfg.h"
#include "Telemetry_Cfg.h"
#include "BemfObs_CfgData.h"
#include "Q15.h"
#include "Mtr.h"
#include "Telemetry.h"
#include "Discrete_GateDrv.h"
#include "TLE956x_Adapter.h"
#include "BldcMtrDrv_Hal_gpio.h"
#include "BldcMtrDrv_Hal_pwm.h"
#include "BldcMtrDrv_Hal_tmr.h"
#include "HostSim_BldcMtrDrv_Hal.h"
#include "Os.h"
#include "Rte.h"
#include "SpeedController.h"
#include "SpeedController_Cfg.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

extern void R_BldcMtrDrv_Init(void);
extern void R_BldcMtrDrv_Cyclic_1ms(void);
extern void R_BldcMtrDrv_Cyclic(void);

static int g_tests_run = 0;

#define ASSERT_TRUE(cond)                                                     \
    do                                                                        \
    {                                                                         \
        if (!(cond))                                                          \
        {                                                                     \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
            exit(1);                                                          \
        }                                                                     \
    } while (0)

#define RUN_TEST(fn)                         \
    do                                       \
    {                                        \
        fn();                                \
        g_tests_run++;                       \
        printf("  [PASS] %s\n", #fn);        \
    } while (0)

/* Safe raw ADC counts (3.3V ref / 4095 max, G=20, 10 mOhm, Uni Vref=1000 mV):
 *   VBUS = 18 V -> 18000 / 11 = 1636 mV -> raw = 2031 (nominal 13.5..24 V bus)
 *   I = 0 A     -> 1241
 *   I = 1.0 A   -> 1000 + 200 mV = 1200 mV -> 1489
 *   I = 3.0 A   -> 1000 + 600 mV = 1600 mV -> 1985
 *   I = 5.0 A   -> 1000 + 1000 mV = 2000 mV -> 2482
 */
#define RAW_VBUS_12V     (2031U)  /* 18.0 V nominal operating bus */
#define RAW_VBUS_28V     (3159U)
#define RAW_I_0A_UNI     (1241U)
#define RAW_I_1A_UNI     (1489U)
#define RAW_I_3A_UNI     (1985U)
#define RAW_I_5A_UNI     (2482U)
#define RAW_I_MAX_ADC    (4095U)

/**
 * @brief   Construct a default Sense_Cal_t calibration profile matching the
 *          reference 3.3 V 12-bit ADC, 10 mOhm shunt, G=20 unidirectional CSA
 *          (Vref=1.0 V), and 11:1 DC-bus voltage divider.
 * @return  Initialized Sense_Cal_t calibration structure.
 */
static Sense_Cal_t MakeDefaultCal(void)
{
    Sense_Cal_t cal;
    cal.vadc_ref_mV       = 3300;
    cal.adc_counts_max    = 4095U;
    cal.current_vref_mV   = 1000;
    cal.current_vos_mV    = 0;
    cal.current_scale_num = 1000;
    cal.current_scale_den = 200;
    cal.vbus_div_num      = 11U;
    cal.vbus_div_den      = 1U;
    return cal;
}

/**
 * @brief   Drive all 6 Inductive Position Detection (IPD) test vectors through
 *          their pulse and settle phases using a caller-supplied peak ADC table.
 * @param[in,out] p_mtr        Motor controller instance currently in MTR_STATE_INDUCTANCE_SENSE.
 * @param[in]     vector_raws  Array of 6 simulated peak shunt-current raw ADC counts (vectors 0..5).
 */
static void DriveIpdSequence(Mtr_t *p_mtr, const uint16_t vector_raws[6])
{
    uint8_t v;
    for (v = 0U; v < 6U; v++)
    {
        /* Sample current during IPD pulse */
        HostSim_AdvanceTimeUs(IPD_CFG_PULSE_US / 2U);
        HostSim_TriggerAdcEoc(vector_raws[v], RAW_VBUS_12V);
        HostSim_AdvanceTimeUs(IPD_CFG_PULSE_US);
        Mtr_Step(p_mtr); /* Ends pulse -> settle */

        /* Decay during settle */
        HostSim_TriggerAdcEoc(RAW_I_0A_UNI, RAW_VBUS_12V);
        HostSim_AdvanceTimeUs(IPD_CFG_SETTLE_US + 10U);
        Mtr_Step(p_mtr); /* Next vector or finish IPD */
    }
}

/**
 * @brief   Unit test 1: verify Q15 fixed-point phase-advance delay fractions,
 *          Q15*uint32_t tick scaling across 0/10/15/30 deg advance, and the
 *          Q15 exponential IIR filter steady-state and step response.
 */
static void test_q15_math_and_phase_advance(void)
{
    uint32_t period_ticks = 96000U; /* 2000 us @ 48 MHz */
    int32_t  frac;
    uint32_t ticks;

    /* 0.0 deg phase advance -> 30.0 deg delay -> 0.5 * 96000 = 48000 ticks */
    frac  = Q15_CommDelayFracFromAdvDegX10(0U);
    ASSERT_TRUE(frac == Q15_HALF);
    ticks = Q15_MulU32(period_ticks, frac);
    ASSERT_TRUE(ticks == 48000U);

    /* 15.0 deg phase advance -> 15.0 deg delay -> 0.25 * 96000 = 24000 ticks */
    frac  = Q15_CommDelayFracFromAdvDegX10(150U);
    ASSERT_TRUE(frac == 8192);
    ticks = Q15_MulU32(period_ticks, frac);
    ASSERT_TRUE(ticks == 24000U);

    /* 10.0 deg phase advance -> 20.0 deg delay -> 1/3 * 96000 = 32000 ticks (+/-2 LSB rounding) */
    frac  = Q15_CommDelayFracFromAdvDegX10(100U);
    ticks = Q15_MulU32(period_ticks, frac);
    ASSERT_TRUE((ticks >= 31998U) && (ticks <= 32002U));

    /* 30.0 deg phase advance -> 0.0 deg delay -> 0 ticks (immediate commutation) */
    frac  = Q15_CommDelayFracFromAdvDegX10(300U);
    ASSERT_TRUE(frac == 0);
    ASSERT_TRUE(Q15_MulU32(period_ticks, frac) == 0U);

    /* Q15 IIR filter: alpha = 28672/32768 = 7/8 keeps steady state and moves 1/8 on step */
    ASSERT_TRUE(Q15_IirFilterU32(100000U, 100000U, 28672) == 100000U);
    ASSERT_TRUE(Q15_IirFilterU32(100000U, 108000U, 28672) == 101000U);
}

/**
 * @brief   Unit test 2: verify BSP + TLE9563 clean-room batched SPI init frame
 *          budget (<= 30 frames), synchronized CSA gain/reference update via
 *          GateDrv_If_t, and fault latching on SPI CRC8-H2F corruption.
 */
static void test_sense_and_tle9563_spi(void)
{
    Mtr_t        mtr;
    GateDrv_If_t gatedrv;
    Sense_Cal_t  cal;
    uint8_t      last_wr[4] = { 0U, 0U, 0U, 0U };

    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STANDSTILL);
    /* REQ-NF-004: Batched clean-room init uses <= 30 SPI frames (down from ~110). */
    ASSERT_TRUE((HostSim_GetSpiTxCount() >= 15U) && (HostSim_GetSpiTxCount() <= 30U));

    /* Drain the 2nd async standstill safe-off frame enqueued by Mtr_Init(). */
    ASSERT_TRUE(Mtr_ServiceGateDriver(&mtr) == HAL_OK);

    /* Synchronized CSA config update via GateDrv_If_t (1 batched SPI write to reg 0x11) */
    {
        uint32_t tx_before = HostSim_GetSpiTxCount();
        ASSERT_TRUE(Mtr_SetCsaConfig(&mtr, 40U, GATEDRV_CSA_BIDIRECTIONAL) == HAL_OK);
        ASSERT_TRUE((HostSim_GetSpiTxCount() - tx_before) == 1U);
    }
    /* Verify Sense_Cal_t updated atomically to bidirectional Vref=2.5 V and G=40 (400 mV/A). */
    ASSERT_TRUE(mtr.sense.cal.current_vref_mV == 2500);
    ASSERT_TRUE(mtr.sense.cal.current_scale_den == 400);
    HostSim_GetLastSpiWriteTx(last_wr);
    ASSERT_TRUE(last_wr[0] == (uint8_t)(0x80U | 0x11U));

    /* Bad CRC during init must fail with HAL_ERR_HW and latch MTR_STATE_FAULT cleanly. */
    HostSim_Reset();
    HostSim_SetSpiForceBadCrc(1U);
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_ERR_HW);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_FAULT);
}

/**
 * @brief   Unit test 3: verify that a clear IPD magnetic saturation peak on
 *          vector 3 transitions directly from State 1 (IPD) to State 3
 *          (OPEN_LOOP) at sector 3, bypassing State 2 (ALIGN).
 */
static void test_ipd_success_skips_align(void)
{
    Mtr_t        mtr;
    GateDrv_If_t gatedrv;
    Sense_Cal_t  cal;
    /* Strong saturation peak on vector 3 (5 A vs 1 A on others) */
    uint16_t     ipd_raws[6] = {
        RAW_I_1A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI,
        RAW_I_5A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI
    };

    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);

    HostSim_TriggerAdcEoc(RAW_I_0A_UNI, RAW_VBUS_12V);
    Mtr_SetCommand(&mtr, 300U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_INDUCTANCE_SENSE); /* State 1 */

    DriveIpdSequence(&mtr, ipd_raws);

    /* IPD succeeded -> skipped State 2 (ALIGN) and entered State 3 (OPEN_LOOP) at sector 3 */
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_OPEN_LOOP); /* State 3 */
    ASSERT_TRUE(mtr.strt.sector == 3U);
}

/**
 * @brief   Unit test 4: verify that an inconclusive (flat-current) IPD result
 *          falls back to State 2 (ALIGN) in both Fixed-sector and Random-sector
 *          PRNG modes before advancing to State 3 (OPEN_LOOP).
 */
static void test_ipd_fail_fallback_to_align_fixed_and_random(void)
{
    Mtr_t        mtr;
    GateDrv_If_t gatedrv;
    Sense_Cal_t  cal;
    /* Flat currents (zero contrast) -> IPD inconclusive */
    uint16_t     flat_raws[6] = {
        RAW_I_1A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI,
        RAW_I_1A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI
    };
    uint8_t      seen_mask = 0U;
    uint8_t      trial;

    /* 4a. Fixed Align mode to sector 2 */
    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
    Mtr_SetAlignConfig(&mtr, ALIGN_CFG_MODE_FIXED, 2U);

    HostSim_TriggerAdcEoc(RAW_I_0A_UNI, RAW_VBUS_12V);
    Mtr_SetCommand(&mtr, 300U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_INDUCTANCE_SENSE);

    DriveIpdSequence(&mtr, flat_raws);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_ALIGN); /* State 2 */
    ASSERT_TRUE(mtr.align.target_sector == 2U);

    /* Wait for ALIGN_CFG_DURATION_MS -> transitions to State 3 at sector 2 */
    HostSim_AdvanceTimeUs((uint32_t)ALIGN_CFG_DURATION_MS * 1000UL);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_OPEN_LOOP); /* State 3 */
    ASSERT_TRUE(mtr.strt.sector == 2U);

    /* 4b. Random Align mode across multiple starts picks valid sectors 0..5 */
    Mtr_SetAlignConfig(&mtr, ALIGN_CFG_MODE_RANDOM, 0U);
    for (trial = 0U; trial < 12U; trial++)
    {
        Mtr_SetCommand(&mtr, 0U, CTN_DIR_FORWARD);
        Mtr_Step(&mtr);
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STANDSTILL);

        HostSim_AdvanceTicks(137U + (uint32_t)trial * 7919U);
        Mtr_SetCommand(&mtr, 300U, CTN_DIR_FORWARD);
        Mtr_Step(&mtr);
        DriveIpdSequence(&mtr, flat_raws);
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_ALIGN);
        ASSERT_TRUE(mtr.align.target_sector < 6U);
        seen_mask |= (uint8_t)(1U << mtr.align.target_sector);
    }
    /* Verify PRNG bitmask has at least 2 bits set (not stuck on one fixed sector). */
    ASSERT_TRUE((seen_mask & (uint8_t)(seen_mask - 1U)) != 0U);
}

/**
 * @brief   Unit test 5: verify Open-Loop (State 3) to Closed-Loop Running
 *          (State 4) handoff with duplicate-polarity glitch rejection, exact
 *          Q15 (30 deg - phaseAdvance) CPU-tick countdown scheduling for 0, 15,
 *          and 30 deg advance, and live 0.1% duty propagation.
 */
static void test_open_loop_to_running_and_q15_countdown(void)
{
    Mtr_t              mtr;
    GateDrv_If_t       gatedrv;
    Sense_Cal_t        cal;
    Ctn_Measurements_t meas;
    uint16_t           ipd_raws[6] = {
        RAW_I_5A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI,
        RAW_I_1A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI
    };
    Hal_Gpio_Edge_t    edge = HAL_GPIO_EDGE_RISING;
    uint8_t            i;
    uint8_t            sector_before;
    uint32_t           expected_ticks;

    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);

    HostSim_TriggerAdcEoc(RAW_I_0A_UNI, RAW_VBUS_12V);
    Mtr_SetCommand(&mtr, 600U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    DriveIpdSequence(&mtr, ipd_raws);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_OPEN_LOOP);

    /* Feed alternating RISING/FALLING BEMF XOR edges every 2500 us (~1000 RPM)
     * plus a duplicate-polarity glitch and a blanking glitch that must be ignored. */
    for (i = 0U; i < (START_CFG_ZC_HANDOFF_COUNT + 2U); i++)
    {
        HostSim_AdvanceTimeUs(2500U);
        HostSim_TriggerBemfZcEdge(edge);
        /* Duplicate same-polarity edge immediately after -> must be ignored */
        HostSim_AdvanceTimeUs(50U);
        HostSim_TriggerBemfZcEdge(edge);
        edge = (edge == HAL_GPIO_EDGE_RISING) ? HAL_GPIO_EDGE_FALLING : HAL_GPIO_EDGE_RISING;
        Mtr_Step(&mtr);
        if (Mtr_GetState(&mtr) == MTR_STATE_RUNNING)
        {
            break;
        }
    }

    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING); /* State 4 */

    /* Stabilize sector period at exactly 2000 us = 96000 CPU ticks @ 48 MHz */
    for (i = 0U; i < 40U; i++)
    {
        HostSim_AdvanceTimeUs(2000U);
        HostSim_TriggerBemfZcEdge(edge);
        edge = (edge == HAL_GPIO_EDGE_RISING) ? HAL_GPIO_EDGE_FALLING : HAL_GPIO_EDGE_RISING;
        /* Let countdown expire partway through sector */
        HostSim_AdvanceTicks(HostSim_GetLastCountdownTicks());
    }

    /* 5a. Phase Advance = 0.0 deg -> countdown = 30.0 deg = ~0.5 * period_ticks */
    Mtr_SetPhaseAdvanceDegX10(&mtr, 0U);
    Mtr_GetMeasurements(&mtr, &meas);
    sector_before = meas.sector;

    HostSim_AdvanceTimeUs(2000U);
    HostSim_TriggerBemfZcEdge(edge);
    edge = (edge == HAL_GPIO_EDGE_RISING) ? HAL_GPIO_EDGE_FALLING : HAL_GPIO_EDGE_RISING;

    Mtr_GetMeasurements(&mtr, &meas);
    expected_ticks = Q15_MulU32(meas.sector_period_ticks, Q15_HALF);
    ASSERT_TRUE(HostSim_IsCountdownArmed() == 1U);
    ASSERT_TRUE(HostSim_GetLastCountdownTicks() == expected_ticks);
    /* Sector must NOT have changed before countdown expires */
    ASSERT_TRUE(meas.sector == sector_before);

    /* Advance exact countdown ticks -> sector advances by +1 (wrap 0..5) */
    HostSim_AdvanceTicks(expected_ticks);
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.sector == (uint8_t)((sector_before + 1U) % 6U));
    ASSERT_TRUE(HostSim_IsCountdownArmed() == 0U);

    /* 5b. Phase Advance = 15.0 deg (150) -> countdown = (30 - 15) = 15 deg = 0.25 * period */
    Mtr_SetPhaseAdvanceDegX10(&mtr, 150U);
    HostSim_AdvanceTimeUs(2000U);
    HostSim_TriggerBemfZcEdge(edge);
    edge = (edge == HAL_GPIO_EDGE_RISING) ? HAL_GPIO_EDGE_FALLING : HAL_GPIO_EDGE_RISING;

    Mtr_GetMeasurements(&mtr, &meas);
    expected_ticks = Q15_MulU32(meas.sector_period_ticks, 8192);
    ASSERT_TRUE(HostSim_GetLastCountdownTicks() == expected_ticks);
    HostSim_AdvanceTicks(expected_ticks);

    /* 5c. Phase Advance = 30.0 deg (300) -> 0 ticks -> immediate commutation on ZC! */
    Mtr_SetPhaseAdvanceDegX10(&mtr, 300U);
    Mtr_GetMeasurements(&mtr, &meas);
    sector_before = meas.sector;

    HostSim_AdvanceTimeUs(2000U);
    HostSim_TriggerBemfZcEdge(edge);
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.last_countdown_ticks == 0U);
    ASSERT_TRUE(HostSim_IsCountdownArmed() == 0U);
    ASSERT_TRUE(meas.sector == (uint8_t)((sector_before + 1U) % 6U));

    /* 5d. Live duty propagation (0.1% resolution): set 745 (74.5%) */
    Mtr_SetCommand(&mtr, 745U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    ASSERT_TRUE(mtr.ctn.duty == 745U);
}

/**
 * @brief   Unit test 6: verify that missing BEMF zero-crossings in State 4
 *          (RUNNING) trip State 5 (STALL) with MTR_FAULT_STALL, and that
 *          recovery to State 0 (STANDSTILL) occurs strictly when duty < 20 (< 2.0%).
 */
static void test_stall_and_duty_lt_20_recovery(void)
{
    Mtr_t           mtr;
    GateDrv_If_t    gatedrv;
    Sense_Cal_t     cal;
    uint16_t        ipd_raws[6] = {
        RAW_I_5A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI,
        RAW_I_1A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI
    };
    Hal_Gpio_Edge_t edge = HAL_GPIO_EDGE_RISING;
    uint8_t         i;

    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);

    /* Bring motor to State 4 (RUNNING) */
    HostSim_TriggerAdcEoc(RAW_I_0A_UNI, RAW_VBUS_12V);
    Mtr_SetCommand(&mtr, 500U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    DriveIpdSequence(&mtr, ipd_raws);
    for (i = 0U; i < 10U && Mtr_GetState(&mtr) != MTR_STATE_RUNNING; i++)
    {
        HostSim_AdvanceTimeUs(2000U);
        HostSim_TriggerBemfZcEdge(edge);
        edge = (edge == HAL_GPIO_EDGE_RISING) ? HAL_GPIO_EDGE_FALLING : HAL_GPIO_EDGE_RISING;
        Mtr_Step(&mtr);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);

    /* Stop generating ZC edges -> stall counter expires -> State 5 (STALL) */
    for (i = 0U; i < (MOTOR_CFG_STALL_MISS_COUNT + 2U); i++)
    {
        HostSim_AdvanceTimeUs(5000U);
        Mtr_Step(&mtr);
        if (Mtr_GetState(&mtr) == MTR_STATE_STALL)
        {
            break;
        }
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STALL); /* State 5 */
    ASSERT_TRUE((Mtr_GetFaultFlags(&mtr) & MTR_FAULT_STALL) != 0U);

    /* Duty == 20 (2.0%) must NOT leave STALL (strict < 20 hysteresis threshold) */
    Mtr_SetCommand(&mtr, 20U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STALL);

    /* Duty == 19 (1.9%, < 20) MUST transition STALL (5) -> STANDSTILL (0) and clear flag */
    Mtr_SetCommand(&mtr, 19U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STANDSTILL); /* State 0 */
    ASSERT_TRUE((Mtr_GetFaultFlags(&mtr) & MTR_FAULT_STALL) == 0U);
}

/**
 * @brief   Unit test 7: verify drop-in Discrete_GateDrv substitution (zero SPI),
 *          fast ISR overcurrent trip and guarded fault clearing, 51-byte
 *          non-blocking UART telemetry framing, and AUTOSAR SW-C runnables.
 */
static void test_protections_discrete_telemetry_autosar(void)
{
    Mtr_t                 mtr;
    Discrete_GateDrv_t    disc;
    Discrete_GateDrvCfg_t dcfg = { 1000, 2500, 10, 0, 20U, 1U };
    GateDrv_If_t          iface;
    Sense_Cal_t           cal = MakeDefaultCal();
    Telemetry_t           telem;
    uint8_t               buf[128];
    uint16_t              n;

    /* 7a. Drop-in Discrete_GateDrv swap (zero SPI!) + fast OC + INTN + ClearFault */
    HostSim_Reset();
    iface = Discrete_GateDrv_Create(&disc, &dcfg);
    ASSERT_TRUE(Mtr_Init(&mtr, &iface, &cal) == HAL_OK);
    ASSERT_TRUE(HostSim_GetSpiTxCount() == 0U);

    /* Fast ISR overcurrent (set G=10 equivalent den=100 so 3300 mV -> 23 A > 15 A) */
    cal.current_scale_den = 100;
    ASSERT_TRUE(Sense_UpdateCal(&mtr.sense, &cal) == HAL_OK);
    HostSim_TriggerAdcEoc(RAW_I_MAX_ADC, RAW_VBUS_12V);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_FAULT);
    ASSERT_TRUE((Mtr_GetFaultFlags(&mtr) & MTR_FAULT_OVERCURRENT) != 0U);

    /* ClearFault requires duty < 20 and safe VBUS; duty == 20 must return HAL_ERR_BUSY */
    HostSim_TriggerAdcEoc(RAW_I_0A_UNI, RAW_VBUS_12V);
    Mtr_SetCommand(&mtr, 20U, CTN_DIR_FORWARD);
    ASSERT_TRUE(Mtr_ClearFault(&mtr) == HAL_ERR_BUSY);
    Mtr_SetCommand(&mtr, 19U, CTN_DIR_FORWARD);
    ASSERT_TRUE(Mtr_ClearFault(&mtr) == HAL_OK);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STANDSTILL);

    /* 7b. Non-blocking Telemetry framing (7 frames totaling 51 bytes on UART TX ring) */
    ASSERT_TRUE(Telemetry_Init(&telem, HAL_UART_PORT_TELEMETRY) == HAL_OK);
    Telemetry_SendAll(&telem, 1500U, -2500, 12000U, 4U, 600U, 0U, 3U);
    n = HostSim_PopUartTx(buf, (uint16_t)sizeof(buf));
    ASSERT_TRUE(n == 51U);

    /* 7c. AUTOSAR SW-C runnables end-to-end: 1 ms refreshes watchdog, cyclic sends 51 B */
    HostSim_Reset();
    R_BldcMtrDrv_Init();
    R_BldcMtrDrv_Cyclic_1ms();
    R_BldcMtrDrv_Cyclic();
    ASSERT_TRUE(HostSim_GetWdogRefreshCount() == 1U);
    ASSERT_TRUE(HostSim_PopUartTx(buf, (uint16_t)sizeof(buf)) == 51U);
}

/**
 * @brief   Unit test 8: verify 3-pin software XOR mode (HAL_BEMF_MODE_SW_XOR_3PIN)
 *          without an external hardware XOR IC produces identical open-loop
 *          handoff, Q15 countdown scheduling, and +1 sector commutation.
 */
static void test_sw_xor_3pin_mode_identical_behavior(void)
{
    Mtr_t              mtr;
    GateDrv_If_t       gatedrv;
    Sense_Cal_t        cal;
    Ctn_Measurements_t meas;
    uint16_t           ipd_raws[6] = {
        RAW_I_5A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI,
        RAW_I_1A_UNI, RAW_I_1A_UNI, RAW_I_1A_UNI
    };
    /* Standard 6-sector 3-phase BEMF comparator table (120 deg shifted):
     * Each step flips exactly one comparator -> A^B^C alternates 1,0,1,0,1,0 */
    static const uint8_t k_comp[6][3] =
    {
        { 1U, 0U, 0U }, /* XOR = 1 (RISING)  */
        { 1U, 1U, 0U }, /* XOR = 0 (FALLING) */
        { 0U, 1U, 0U }, /* XOR = 1 (RISING)  */
        { 0U, 1U, 1U }, /* XOR = 0 (FALLING) */
        { 0U, 0U, 1U }, /* XOR = 1 (RISING)  */
        { 1U, 0U, 1U }  /* XOR = 0 (FALLING) */
    };
    uint8_t  i;
    uint8_t  sector_before;
    uint32_t expected_ticks;

    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);

    /* Enable 3-pin Software XOR mode inside HAL (no physical XOR IC) */
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
    ASSERT_TRUE(BldcMtrDrv_Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN);
    HostSim_SetBemfComparators(1U, 0U, 1U); /* Initial XOR = 0 */
    ASSERT_TRUE(BldcMtrDrv_Hal_Gpio_Read(HAL_PIN_BEMF_XOR) == 0U);

    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
    HostSim_TriggerAdcEoc(RAW_I_0A_UNI, RAW_VBUS_12V);

    /* Start -> IPD OK -> OPEN_LOOP */
    Mtr_SetCommand(&mtr, 550U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    DriveIpdSequence(&mtr, ipd_raws);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_OPEN_LOOP);

    /* Drive only raw 3-phase comparator pins like a rotor in sync with the
     * ZC-synchronized open loop: k_comp[s] is the post-ZC code of sector s.
     * Each ZC schedules the commutation, which then advances the sector. */
    for (i = 0U; i < 24U && Mtr_GetState(&mtr) != MTR_STATE_RUNNING; i++)
    {
        uint8_t idx = mtr.ctn.sector;
        uint8_t pre = (uint8_t)((idx + 5U) % 6U);
        /* Right after commutation a synced rotor still shows the previous
         * sector's post-ZC code (inside the blanking window -> ignored). */
        HostSim_SetBemfComparators(k_comp[pre][0], k_comp[pre][1], k_comp[pre][2]);
        HostSim_TriggerPwm16kHzIsr();
        HostSim_AdvanceTimeUs(2000U); /* past the open-loop blanking window */
        HostSim_SetBemfComparators(k_comp[idx][0], k_comp[idx][1], k_comp[idx][2]);
        HostSim_TriggerPwm16kHzIsr();  /* sample pins when in 16 kHz mode */
        ASSERT_TRUE(BldcMtrDrv_Hal_Gpio_Read(HAL_PIN_BEMF_XOR) ==
                    (uint8_t)(k_comp[idx][0] ^ k_comp[idx][1] ^ k_comp[idx][2]));
        HostSim_AdvanceTimeUs(2000U); /* ZC-scheduled countdown expires */
        ASSERT_TRUE(mtr.ctn.sector == (uint8_t)((idx + 1U) % 6U));
        Mtr_Step(&mtr);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);

    /* Verify Q15 (30 deg - 10 deg = 20 deg) CPU-tick countdown & sector step */
    Mtr_SetPhaseAdvanceDegX10(&mtr, 100U);
    Mtr_GetMeasurements(&mtr, &meas);
    sector_before = meas.sector;

    /* Feed next 3-pin comparator transition -> triggers SW XOR edge -> arms countdown */
    HostSim_AdvanceTimeUs(2000U);
    {
        uint8_t next_idx = mtr.ctn.sector;
        HostSim_SetBemfComparators(k_comp[next_idx][0],
                                   k_comp[next_idx][1],
                                   k_comp[next_idx][2]);
        HostSim_TriggerPwm16kHzIsr();
    }
    Mtr_GetMeasurements(&mtr, &meas);
    expected_ticks = Q15_MulU32(meas.sector_period_ticks,
                                Q15_CommDelayFracFromAdvDegX10(100U));
    ASSERT_TRUE(HostSim_IsCountdownArmed() == 1U);
    ASSERT_TRUE(HostSim_GetLastCountdownTicks() == expected_ticks);

    /* Advance countdown ticks -> exact +1 sector commutation */
    HostSim_AdvanceTicks(expected_ticks);
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.sector == (uint8_t)((sector_before + 1U) % 6U));
}

/**
 * @brief   Unit & SIL test 9: verify 6-PWM / 3-PWM mode switching at standstill,
 *          break-before-make complementary dead-time duty reduction on all 6
 *          MOSFETs, and shoot-through INTN fault tripping when dead-time falls
 *          below NVMFWS2D9N04XM turn-off + fall time (23.6 ns).
 */
static void test_6pwm_3pwm_and_halfbridge_deadtime(void)
{
    Mtr_t               mtr;
    GateDrv_If_t        gatedrv;
    Sense_Cal_t         cal;
    MotorPlant_t        plant;
    MotorPlant_Params_t params;

    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);

    /* Default mode is 6-PWM (trapezoidal), dead-time = 250 ns */
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetMode() == HAL_PWM_MODE_6PWM);
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetDeadTimeNs() == MOTOR_CFG_PWM_DEAD_TIME_NS);

    /* Switch to 3-PWM (future FOC) and back to 6-PWM at standstill */
    ASSERT_TRUE(Mtr_SetPwmMode(&mtr, HAL_PWM_MODE_3PWM) == HAL_OK);
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetMode() == HAL_PWM_MODE_3PWM);
    ASSERT_TRUE(Mtr_SetPwmMode(&mtr, HAL_PWM_MODE_6PWM) == HAL_OK);
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetMode() == HAL_PWM_MODE_6PWM);

    /* Force sector 0 (A = PWM 60%, B = GND, C = FLOAT) and inspect 6 MOSFETs */
    Ctn_ForceSector(&mtr.ctn, 0U, 600U);
    ASSERT_TRUE(HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_A) == HAL_HB_PWM);
    ASSERT_TRUE(HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_B) == HAL_HB_LOW);
    ASSERT_TRUE(HostSim_GetHalfBridgeMode(HAL_PWM_PHASE_C) == HAL_HB_FLOAT);

    MotorPlant_GetDefaultParams(&params);
    MotorPlant_Init(&plant, &params, 30.0);
    HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 100U, 5U);

    /* Phase A: HS ~ 0.60 - dt_loss, LS complementary ~ 0.40 - dt_loss (break-before-make!) */
    ASSERT_TRUE(plant.inv.hs_on[0] == 1U && plant.inv.ls_on[0] == 1U);
    ASSERT_TRUE(plant.inv.hs_eff_duty[0] > 0.59 && plant.inv.hs_eff_duty[0] < 0.60);
    ASSERT_TRUE(plant.inv.ls_eff_duty[0] > 0.39 && plant.inv.ls_eff_duty[0] < 0.40);
    ASSERT_TRUE((plant.inv.hs_eff_duty[0] + plant.inv.ls_eff_duty[0]) < 1.0);
    /* Phase B: GND (HS OFF, LS ON 100%) */
    ASSERT_TRUE(plant.inv.hs_on[1] == 0U && plant.inv.ls_on[1] == 1U);
    /* Phase C: FLOAT (HS OFF, LS OFF) */
    ASSERT_TRUE(plant.inv.hs_on[2] == 0U && plant.inv.ls_on[2] == 0U);
    ASSERT_TRUE(plant.inv.shoot_through_fault == 0U);

    /* Violate NVMFWS2D9N04XM turn-off + fall time (dead_time = 10 ns < 23.6 ns)
     * -> inverter detects shoot-through & fires INTN -> MTR_STATE_FAULT! */
    BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(10U);
    HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 20U, 5U);
    ASSERT_TRUE(plant.inv.shoot_through_fault == 1U);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_FAULT);
    ASSERT_TRUE((Mtr_GetFaultFlags(&mtr) & MTR_FAULT_GATEDRV_HW) != 0U);
}

/**
 * @brief   Closed-loop SIL test 10: drive the physical Maxon EC-i 40 + 6x
 *          NVMFWS2D9N04XM plant through autonomous startup (0->1->3->4) with
 *          15 deg comparator lag, verify VBUS regulation across 13.5 V / 18 V /
 *          24 V, induce physical overload stall (4->5), and verify duty < 20
 *          recovery (5->0).
 */
static void test_closed_loop_sil_maxon_eci40(void)
{
    Mtr_t               mtr;
    GateDrv_If_t        gatedrv;
    Sense_Cal_t         cal;
    MotorPlant_t        plant;
    MotorPlant_Params_t params;
    Ctn_Measurements_t  meas;
    uint32_t            ms;
    uint8_t             saw_ipd       = 0U;
    uint8_t             saw_open_loop = 0U;
    uint8_t             saw_running   = 0U;
    double              rpm_18v       = 0.0;
    double              rpm_24v       = 0.0;
    double              rpm_13v5      = 0.0;

    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);

    /* Configure real Maxon EC-i 40 (18 V nominal, 7 pole pairs) with 15 deg comparator lag */
    MotorPlant_GetDefaultParams(&params);
    params.vbus_V               = 18.0;
    params.comp_phase_shift_deg = 15.0;
    MotorPlant_Init(&plant, &params, 240.0); /* Rotor initially aligned with Sector 2 (240 deg) */

    /* Compensate 15.0 deg comparator phase shift via Q15 countdown (30 - 15 = 15 deg) */
    Mtr_SetPhaseAdvanceDegX10(&mtr, 150U);

    /* Seed initial healthy VBUS sample before starting */
    HostSim_StepPlantClosedLoop(&plant, &cal, 0U, 200U, 10U);

    /* Command 25.0% duty forward -> autonomous closed-loop SIL startup
     * (EC-i 40 Rpp=0.367 Ohm: 25% of 18V = 4.5V -> peak < 12.2 A < 15 A OC!) */
    Mtr_SetCommand(&mtr, 250U, CTN_DIR_FORWARD);
    for (ms = 0U; ms < 500U; ms++)
    {
        uint8_t stage_en = (Mtr_GetState(&mtr) != MTR_STATE_STANDSTILL &&
                            Mtr_GetState(&mtr) != MTR_STATE_STALL &&
                            Mtr_GetState(&mtr) != MTR_STATE_FAULT) ? 1U : 0U;
        Mtr_Step(&mtr);
        if (Mtr_GetState(&mtr) == MTR_STATE_INDUCTANCE_SENSE) { saw_ipd = 1U; }
        if (Mtr_GetState(&mtr) == MTR_STATE_OPEN_LOOP)        { saw_open_loop = 1U; }
        if (Mtr_GetState(&mtr) == MTR_STATE_RUNNING)          { saw_running = 1U; }
        HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
    }

    ASSERT_TRUE(saw_ipd == 1U);
    ASSERT_TRUE(saw_open_loop == 1U);
    ASSERT_TRUE(saw_running == 1U);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    rpm_18v = plant.speed_rpm;
    ASSERT_TRUE(rpm_18v > 1000.0);

    /* Test 24.0 V max operating bus -> motor accelerates smoothly without OV fault */
    MotorPlant_SetVbusV(&plant, 24.0);
    for (ms = 0U; ms < 120U; ms++)
    {
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    rpm_24v = plant.speed_rpm;
    ASSERT_TRUE(rpm_24v > rpm_18v);

    /* Test 13.5 V min operating bus -> motor stays running smoothly without UV fault */
    MotorPlant_SetVbusV(&plant, 13.5);
    for (ms = 0U; ms < 120U; ms++)
    {
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    rpm_13v5 = plant.speed_rpm;
    ASSERT_TRUE(rpm_13v5 < rpm_24v && rpm_13v5 > 500.0);

    Mtr_GetMeasurements(&mtr, &meas);
    printf("    [SIL Maxon EC-i 40] 13.5V=%.0f rpm | 18V=%.0f rpm | 24V=%.0f rpm | FW est=%u rpm\n",
           rpm_13v5, rpm_18v, rpm_24v, (unsigned)meas.speed_rpm);

    /* Apply heavy mechanical overload (0.35 N*m) -> physical rotor stall -> State 5 (STALL) */
    MotorPlant_SetVbusV(&plant, 18.0);
    MotorPlant_SetLoadTorqueNm(&plant, 0.35);
    for (ms = 0U; ms < 400U && Mtr_GetState(&mtr) == MTR_STATE_RUNNING; ms++)
    {
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 1000U, 10U);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STALL);

    /* Remove overload & command duty < 20 (1.5%) -> automatic 5 (STALL) -> 0 (STANDSTILL) */
    MotorPlant_SetLoadTorqueNm(&plant, 0.0);
    Mtr_SetCommand(&mtr, 15U, CTN_DIR_FORWARD);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STANDSTILL);
}

/**
 * @brief   Closed-loop SIL test 11: sweep 6 initial rotor angles (0..300 deg)
 *          for reverse startup, verify live REV<->FWD reversals under no-load
 *          and 0.04 N*m load at 24 V / 15% duty, and assert strictly monotonic
 *          -1 mod 6 sector transitions with zero sawtooth glitches.
 */
static void test_closed_loop_sil_reverse_and_reversal(void)
{
    static const double k_angles[6] = { 0.0, 60.0, 120.0, 150.0, 210.0, 300.0 };
    Mtr_t               mtr;
    GateDrv_If_t        gatedrv;
    Sense_Cal_t         cal;
    MotorPlant_t        plant;
    MotorPlant_Params_t params;
    uint32_t            i;
    uint32_t            ms;

    for (i = 0U; i < 6U; i++)
    {
        HostSim_Reset();
        ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
        BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
        ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);

        MotorPlant_GetDefaultParams(&params);
        params.vbus_V               = 18.0;
        params.comp_phase_shift_deg = 15.0;
        MotorPlant_Init(&plant, &params, k_angles[i]);
        Mtr_SetPhaseAdvanceDegX10(&mtr, 150U);

        HostSim_StepPlantClosedLoop(&plant, &cal, 0U, 200U, 10U);
        Mtr_SetCommand(&mtr, 250U, CTN_DIR_REVERSE);

        for (ms = 0U; ms < 1600U; ms++)
        {
            Mtr_State_t st = Mtr_GetState(&mtr);
            uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                                st != MTR_STATE_STALL &&
                                st != MTR_STATE_FAULT) ? 1U : 0U;
            Mtr_Step(&mtr);
            HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
        }

        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
        ASSERT_TRUE(plant.speed_rpm < -1000.0);
    }

    /* Live REV -> FWD reversal on the running motor */
    Mtr_SetCommand(&mtr, 250U, CTN_DIR_FORWARD);
    for (ms = 0U; ms < 2400U; ms++)
    {
        Mtr_State_t st = Mtr_GetState(&mtr);
        uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                            st != MTR_STATE_STALL &&
                            st != MTR_STATE_FAULT) ? 1U : 0U;
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    ASSERT_TRUE(plant.speed_rpm > 1000.0);

    /* Live FWD -> REV reversal back to reverse */
    Mtr_SetCommand(&mtr, 250U, CTN_DIR_REVERSE);
    for (ms = 0U; ms < 2400U; ms++)
    {
        Mtr_State_t st = Mtr_GetState(&mtr);
        uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                            st != MTR_STATE_STALL &&
                            st != MTR_STATE_FAULT) ? 1U : 0U;
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    ASSERT_TRUE(plant.speed_rpm < -1000.0);

    /* Ramp to 40% duty in reverse with 0.04 N*m load */
    Mtr_SetCommand(&mtr, 400U, CTN_DIR_REVERSE);
    MotorPlant_SetLoadTorqueNm(&plant, 0.04);
    for (ms = 0U; ms < 400U; ms++)
    {
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    ASSERT_TRUE(plant.speed_rpm < -2500.0);

    /* User scenario: 24.0 V, 15.0% duty, 0.04 N*m load in REV — verify strictly
     * monotonic -1 sector steps (zero +2/-1 sawtooth glitches) and negative RPM! */
    MotorPlant_SetVbusV(&plant, 24.0);
    Mtr_SetCommand(&mtr, 150U, CTN_DIR_REVERSE);
    {
        uint8_t prev_sec = mtr.ctn.sector;
        uint32_t transitions = 0U;
        for (ms = 0U; ms < 1200U; ms++)
        {
            Mtr_Step(&mtr);
            HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
            if (ms > 200U)
            {
                uint8_t cur_sec = mtr.ctn.sector;
                if (cur_sec != prev_sec)
                {
                    ASSERT_TRUE(cur_sec == (uint8_t)((prev_sec + 5U) % 6U));
                    prev_sec = cur_sec;
                    transitions++;
                }
            }
            else
            {
                prev_sec = mtr.ctn.sector;
            }
        }
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
        ASSERT_TRUE(plant.speed_rpm < -400.0);
        ASSERT_TRUE(transitions >= 12U);
        printf("    [SIL Reverse] 24V 15%% + 0.04 Nm -> %.0f rpm (%u clean -1 steps)\n",
               plant.speed_rpm, (unsigned)transitions);
    }

    /* Live FWD -> REV under load directly at 24.0 V, 15.0%, 0.04 N*m */
    Mtr_SetCommand(&mtr, 150U, CTN_DIR_FORWARD);
    for (ms = 0U; ms < 2400U; ms++)
    {
        Mtr_State_t st = Mtr_GetState(&mtr);
        uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                            st != MTR_STATE_STALL &&
                            st != MTR_STATE_FAULT) ? 1U : 0U;
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    ASSERT_TRUE(plant.speed_rpm > 800.0);

    Mtr_SetCommand(&mtr, 150U, CTN_DIR_REVERSE);
    for (ms = 0U; ms < 3200U; ms++)
    {
        Mtr_State_t st = Mtr_GetState(&mtr);
        uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                            st != MTR_STATE_STALL &&
                            st != MTR_STATE_FAULT) ? 1U : 0U;
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
    }
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    ASSERT_TRUE(plant.speed_rpm < -900.0);
    {
        uint8_t prev_sec = mtr.ctn.sector;
        uint32_t transitions = 0U;
        for (ms = 0U; ms < 800U; ms++)
        {
            Mtr_Step(&mtr);
            HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
            if (mtr.ctn.sector != prev_sec)
            {
                ASSERT_TRUE(mtr.ctn.sector == (uint8_t)((prev_sec + 5U) % 6U));
                prev_sec = mtr.ctn.sector;
                transitions++;
            }
        }
        ASSERT_TRUE(transitions >= 10U);
        printf("    [SIL Live FWD->REV Loaded] 24V 15%% + 0.04 Nm -> %.0f rpm (%u clean -1 steps)\n",
               plant.speed_rpm, (unsigned)transitions);
    }
}

/**
 * @brief   Unit & SIL test 12: verify synchronous 16 kHz PWM ISR BEMF pin
 *          sampling rejects mid-period switching glitches in both SW_XOR_3PIN
 *          and HW_XOR modes, tracks high-RPM (85% duty) with monotonic +1 mod 6
 *          steps and accurate speed estimation, and sustains 15% low-duty runs
 *          and cold starts without false STALL.
 */
static void test_pwm_16khz_bemf_sampling_mode(void)
{
    GateDrv_If_t        gatedrv;
    Sense_Cal_t         cal;
    Mtr_t               mtr;
    MotorPlant_t        plant;
    MotorPlant_Params_t params;
    Ctn_Measurements_t  meas;
    uint32_t            ms;
    uint32_t            prev_zc;

    /* --- Part A: Mid-period switching glitch immunity & synchronous capture --- */
    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(BldcMtrDrv_Hal_Gpio_GetBemfSampleMode() == HAL_BEMF_SAMPLE_EXT_IRQ);

    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
    BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);
    ASSERT_TRUE(BldcMtrDrv_Hal_Gpio_GetBemfSampleMode() == HAL_BEMF_SAMPLE_PWM_16KHZ);

    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
    HostSim_SetBemfComparators(1U, 0U, 0U); /* Code 4 -> XOR = 1 */
    Ctn_ResetZcTracker(&mtr.ctn, 2000U);
    Ctn_SetZcMonitoring(&mtr.ctn, 1U);

    /* Inject transient PWM switching glitch (1,0,0 -> 1,1,0 -> 1,0,0) between 16 kHz ISRs */
    HostSim_AdvanceTimeUs(20U);
    HostSim_SetBemfComparators(1U, 1U, 0U); /* Glitch flips XOR 1 -> 0 */
    HostSim_AdvanceTimeUs(10U);
    HostSim_SetBemfComparators(1U, 0U, 0U); /* Recovers before 16 kHz sample point */
    HostSim_AdvanceTimeUs(32U);
    HostSim_TriggerPwm16kHzIsr();
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.valid_zc_count == 0U); /* Glitch completely rejected! */

    /* Real ZC persists at 16 kHz sample point: 1,0,0 (code 4) -> 1,1,0 (code 6) */
    HostSim_SetBemfComparators(1U, 1U, 0U);
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.valid_zc_count == 0U); /* Not yet sampled until PWM ISR fires */

    HostSim_AdvanceTicks(HOSTSIM_PWM_PERIOD_TICKS);
    HostSim_TriggerPwm16kHzIsr();
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.valid_zc_count == 1U); /* Captured synchronously in 16 kHz PWM ISR */

    /* Also verify 1-pin HW_XOR mode in synchronous 16 kHz PWM ISR */
    prev_zc = meas.valid_zc_count;
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_HW_XOR);
    HostSim_TriggerBemfZcEdge(HAL_GPIO_EDGE_FALLING); /* Pin=0, must NOT fire async */
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.valid_zc_count == prev_zc);

    HostSim_AdvanceTicks(HOSTSIM_PWM_PERIOD_TICKS * 20U);
    HostSim_TriggerBemfZcEdge(HAL_GPIO_EDGE_RISING); /* Pin=1, held for PWM ISR */
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.valid_zc_count == prev_zc);
    HostSim_TriggerPwm16kHzIsr();
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.valid_zc_count == (prev_zc + 1U));

    /* --- Part B: Full closed-loop Maxon EC-i 40 SIL run using 16 kHz PWM sampling --- */
    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
    BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);

    MotorPlant_GetDefaultParams(&params);
    params.vbus_V               = 18.0;
    params.comp_phase_shift_deg = 15.0;
    MotorPlant_Init(&plant, &params, 240.0);
    Mtr_SetPhaseAdvanceDegX10(&mtr, 150U);

    HostSim_StepPlantClosedLoop(&plant, &cal, 0U, 200U, 10U);
    Mtr_SetCommand(&mtr, 250U, CTN_DIR_FORWARD);
    for (ms = 0U; ms < 600U; ms++)
    {
        Mtr_State_t st = Mtr_GetState(&mtr);
        uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                            st != MTR_STATE_STALL &&
                            st != MTR_STATE_FAULT) ? 1U : 0U;
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
    }

    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    ASSERT_TRUE(plant.speed_rpm > 1200.0);
    ASSERT_TRUE(HostSim_GetPwm16kHzIsrCount() > 2000U);

    /* Ramp to 85% high RPM in 16 kHz sampling mode and verify strictly monotonic
     * +1 mod 6 sector transitions on every 5 us physics quantum (zero 0->5->0 bounce). */
    Mtr_SetCommand(&mtr, 850U, CTN_DIR_FORWARD);
    {
        uint8_t  prev_sec = mtr.ctn.sector;
        uint32_t steps_ok = 0U;
        uint32_t q;
        for (q = 0U; q < 20000U; q++) /* 100 ms at 5 us resolution */
        {
            if ((q % 50U) == 0U)
            {
                Mtr_Step(&mtr);
            }
            HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 5U, 5U);
            if (mtr.ctn.sector != prev_sec)
            {
                ASSERT_TRUE(mtr.ctn.sector == (uint8_t)((prev_sec + 1U) % 6U));
                prev_sec = mtr.ctn.sector;
                steps_ok++;
            }
        }
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
        ASSERT_TRUE(plant.speed_rpm > 4500.0);
        ASSERT_TRUE(steps_ok >= 100U);
    }

    Mtr_GetMeasurements(&mtr, &meas);
    printf("    [SIL 16 kHz PWM BEMF Sampling] 18V 85%% -> %.0f rpm | FW est=%u rpm | PWM ISRs=%u\n",
           plant.speed_rpm, (unsigned)meas.speed_rpm, (unsigned)HostSim_GetPwm16kHzIsrCount());
    /* Firmware speed estimator must track actual plant speed closely (no blanked-ZC freeze) */
    ASSERT_TRUE((double)meas.speed_rpm > (plant.speed_rpm * 0.85));
    ASSERT_TRUE((double)meas.speed_rpm < (plant.speed_rpm * 1.15));

    /* --- Part C: Sustained low-duty (15%) 16 kHz sampling run must never false-STALL --- */
    Mtr_SetCommand(&mtr, 150U, CTN_DIR_FORWARD);
    for (ms = 0U; ms < 8000U; ms++)
    {
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 1000U, 5U);
        if (Mtr_GetState(&mtr) != MTR_STATE_RUNNING)
        {
            printf("    [SIL 16 kHz 15%%] left RUNNING at t=%u ms (state=%d, rpm=%.0f)\n",
                   (unsigned)ms, (int)Mtr_GetState(&mtr), plant.speed_rpm);
            break;
        }
    }
    Mtr_GetMeasurements(&mtr, &meas);
    printf("    [SIL 16 kHz PWM BEMF Sampling] 18V 15%% (8 s) -> %.0f rpm | FW est=%u rpm\n",
           plant.speed_rpm, (unsigned)meas.speed_rpm);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);

    /* --- Part D: Cold start from STANDSTILL directly at 15% in 16 kHz mode
     *     (250 us control tick, identical to the SIL Studio server loop) --- */
    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
    BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
    MotorPlant_GetDefaultParams(&params);
    params.vbus_V               = 18.0;
    params.comp_phase_shift_deg = 15.0;
    MotorPlant_Init(&plant, &params, 150.0);
    Mtr_SetPhaseAdvanceDegX10(&mtr, 150U);
    HostSim_StepPlantClosedLoop(&plant, &cal, 0U, 250U, 5U);
    Mtr_SetCommand(&mtr, 150U, CTN_DIR_FORWARD);
    {
        uint32_t q;
        uint8_t  was_running = 0U;
        for (q = 0U; q < 40000U; q++) /* 10 s at 250 us control tick */
        {
            Mtr_State_t st = Mtr_GetState(&mtr);
            uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                                st != MTR_STATE_STALL &&
                                st != MTR_STATE_FAULT) ? 1U : 0U;
            Mtr_Step(&mtr);
            HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
            if (Mtr_GetState(&mtr) == MTR_STATE_RUNNING) { was_running = 1U; }
            if ((was_running != 0U) && (Mtr_GetState(&mtr) != MTR_STATE_RUNNING))
            {
                printf("    [SIL 16 kHz 15%% cold] left RUNNING at t=%u ms (state=%d, rpm=%.0f, faults=0x%X)\n",
                       (unsigned)(q / 4U), (int)Mtr_GetState(&mtr), plant.speed_rpm,
                       (unsigned)Mtr_GetFaultFlags(&mtr));
                break;
            }
        }
        Mtr_GetMeasurements(&mtr, &meas);
        printf("    [SIL 16 kHz PWM BEMF Sampling] cold start 18V 15%% (10 s) -> %.0f rpm | FW est=%u rpm\n",
               plant.speed_rpm, (unsigned)meas.speed_rpm);
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
    }
}

/**
 * @brief   Helper for test 13: run a closed-loop RA4M1-configured startup
 *          (SW_XOR_3PIN + 16 kHz PWM sampling + terminal-voltage comparator
 *          model) with normal or inverted comparator polarity and collect
 *          peak current, timeout flag, speed, and startup diagnostics.
 * @param[in]  comp_inverted  Non-zero to invert all 3 BEMF comparators; 0 for normal.
 * @param[in]  run_ms         Total simulation duration in milliseconds.
 * @param[out] p_diag         Captured startup diagnostic snapshot (sector histogram & polarity).
 * @param[out] p_peak_A       Peak absolute DC-link shunt current observed during startup (A).
 * @param[out] p_saw_timeout  Set to 1 if MTR_FAULT_START_TIMEOUT latched, else 0.
 * @param[out] p_rpm          Final mechanical rotor speed in RPM.
 * @return  1 if the motor reached and remained in MTR_STATE_RUNNING, 0 otherwise,
 *          or 0xFF on initialization error.
 */
static uint8_t Test_RunRa4m1Startup(uint8_t comp_inverted,
                                    uint32_t run_ms,
                                    Ctn_StartupDiag_t *p_diag,
                                    double *p_peak_A,
                                    uint8_t *p_saw_timeout,
                                    double *p_rpm)
{
    Mtr_t               mtr;
    GateDrv_If_t        gatedrv;
    Sense_Cal_t         cal;
    MotorPlant_t        plant;
    MotorPlant_Params_t params;
    uint32_t            q;
    uint8_t             saw_running = 0U;

    HostSim_Reset();
    HostSim_SetPlantCompTerminalModel(1U);
    HostSim_SetPlantCompInverted(comp_inverted);
    if (Bsp_Init(&gatedrv, &cal) != HAL_OK) { return 0xFFU; }
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
    BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);
    if (Mtr_Init(&mtr, &gatedrv, &cal) != HAL_OK) { return 0xFFU; }
    MotorPlant_GetDefaultParams(&params);
    params.vbus_V               = 18.0;
    params.comp_phase_shift_deg = 15.0;
    MotorPlant_Init(&plant, &params, 100.0);
    Mtr_SetPhaseAdvanceDegX10(&mtr, 150U);
    HostSim_StepPlantClosedLoop(&plant, &cal, 0U, 250U, 5U);

    *p_peak_A      = 0.0;
    *p_saw_timeout = 0U;
    Mtr_SetCommand(&mtr, 250U, CTN_DIR_FORWARD);
    for (q = 0U; q < (run_ms * 4U); q++) /* 250 us control tick */
    {
        Mtr_State_t st = Mtr_GetState(&mtr);
        uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                            st != MTR_STATE_STALL &&
                            st != MTR_STATE_FAULT) ? 1U : 0U;
        Mtr_Step(&mtr);
        HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
        st = Mtr_GetState(&mtr);
        if (st == MTR_STATE_RUNNING) { saw_running = 1U; }
        if ((st == MTR_STATE_ALIGN) || (st == MTR_STATE_OPEN_LOOP))
        {
            double i_abs = (plant.i_shunt_A < 0.0) ? -plant.i_shunt_A : plant.i_shunt_A;
            if (i_abs > *p_peak_A) { *p_peak_A = i_abs; }
            /* Snapshot the diagnostic while the startup attempt is live. */
            Mtr_GetStartupDiag(&mtr, p_diag);
        }
        if ((Mtr_GetFaultFlags(&mtr) & MTR_FAULT_START_TIMEOUT) != 0U)
        {
            *p_saw_timeout = 1U;
        }
    }
    *p_rpm = plant.speed_rpm;
    return (uint8_t)((saw_running != 0U) &&
                     (Mtr_GetState(&mtr) == MTR_STATE_RUNNING));
}

/**
 * @brief   Closed-loop SIL test 13: validate the RA4M1 terminal-voltage
 *          comparator startup path under both (a) normal polarity (reaches
 *          RUNNING below OC threshold with ZC steps) and (b) inverted polarity
 *          (times out cleanly and diagnoses CTN_POLARITY_INVERTED).
 */
static void test_ra4m1_zc_sync_startup_and_polarity_diag(void)
{
    Ctn_StartupDiag_t diag;
    double            peak_A;
    double            rpm;
    uint8_t           timeout;
    uint8_t           running;

    /* (a) Normal comparator polarity: ZC-driven startup reaches RUNNING. */
    memset(&diag, 0, sizeof(diag));
    running = Test_RunRa4m1Startup(0U, 1500U, &diag, &peak_A, &timeout, &rpm);
    printf("    [RA4M1 SIL] normal polarity: running=%u rpm=%.0f peak=%.2f A "
           "forced=%u zc=%u rej=%u hist=[%u %u %u %u %u %u] verdict=%d\n",
           (unsigned)running, rpm, peak_A,
           (unsigned)diag.forced_steps, (unsigned)diag.zc_steps,
           (unsigned)diag.floating_rejects,
           (unsigned)diag.sector_offset_hist[0], (unsigned)diag.sector_offset_hist[1],
           (unsigned)diag.sector_offset_hist[2], (unsigned)diag.sector_offset_hist[3],
           (unsigned)diag.sector_offset_hist[4], (unsigned)diag.sector_offset_hist[5],
           (int)diag.polarity);
    ASSERT_TRUE(running == 1U);
    ASSERT_TRUE(timeout == 0U);
    ASSERT_TRUE(diag.zc_steps > 0U);
    ASSERT_TRUE(diag.polarity != CTN_POLARITY_INVERTED);
    ASSERT_TRUE(peak_A < ((double)MOTOR_CFG_OC_THRESH_MA / 1000.0));

    /* (b) Inverted comparators: decoded ZCs land 3 sectors off, are never
     *     accepted, the start times out and the diagnostic flags INVERTED. */
    memset(&diag, 0, sizeof(diag));
    running = Test_RunRa4m1Startup(1U, 3000U, &diag, &peak_A, &timeout, &rpm);
    printf("    [RA4M1 SIL] inverted comparators: running=%u timeout=%u peak=%.2f A "
           "forced=%u zc=%u rej=%u hist=[%u %u %u %u %u %u] verdict=%d\n",
           (unsigned)running, (unsigned)timeout, peak_A,
           (unsigned)diag.forced_steps, (unsigned)diag.zc_steps,
           (unsigned)diag.floating_rejects,
           (unsigned)diag.sector_offset_hist[0], (unsigned)diag.sector_offset_hist[1],
           (unsigned)diag.sector_offset_hist[2], (unsigned)diag.sector_offset_hist[3],
           (unsigned)diag.sector_offset_hist[4], (unsigned)diag.sector_offset_hist[5],
           (int)diag.polarity);
    ASSERT_TRUE(running == 0U);
    ASSERT_TRUE(timeout == 1U);
    ASSERT_TRUE(diag.polarity == CTN_POLARITY_INVERTED);
}

static uint32_t g_test_os_hook_cnt[OS_TASK_COUNT];

/** @brief OS scheduler test hook counting 1 ms periodic task invocations. */
static void Test_OsHook_1ms(void)  { g_test_os_hook_cnt[OS_TASK_1MS]++; }
/** @brief OS scheduler test hook counting 2 ms periodic task invocations. */
static void Test_OsHook_2ms(void)  { g_test_os_hook_cnt[OS_TASK_2MS]++; }
/** @brief OS scheduler test hook counting 5 ms periodic task invocations. */
static void Test_OsHook_5ms(void)  { g_test_os_hook_cnt[OS_TASK_5MS]++; }
/** @brief OS scheduler test hook counting 10 ms periodic task invocations. */
static void Test_OsHook_10ms(void) { g_test_os_hook_cnt[OS_TASK_10MS]++; }

/**
 * @brief   Integration test 14: verify the portable Os/ cooperative scheduler
 *          dispatches 1 ms, 2 ms, 5 ms, and 10 ms periodic tasks with exact
 *          execution counts (20/10/4/2 over 20 ms), zero overruns, and live
 *          TLE9563 SPI servicing from the 10 ms task.
 */
static void test_os_periodic_scheduler(void)
{
    Os_Stats_t stats;
    uint32_t   ms;
    uint32_t   spi_before;
    uint32_t   spi_after;

    HostSim_Reset();
    R_BldcMtrDrv_Init();

    memset(g_test_os_hook_cnt, 0, sizeof(g_test_os_hook_cnt));
    Os_Init();
    Os_RegisterTaskHook(OS_TASK_1MS,  Test_OsHook_1ms);
    Os_RegisterTaskHook(OS_TASK_2MS,  Test_OsHook_2ms);
    Os_RegisterTaskHook(OS_TASK_5MS,  Test_OsHook_5ms);
    Os_RegisterTaskHook(OS_TASK_10MS, Test_OsHook_10ms);

    ASSERT_TRUE(Os_Start() == HAL_OK);
    spi_before = HostSim_GetSpiTxCount();

    /* Advance 20 ms in 1 ms steps, dispatching cooperative OS tasks each tick. */
    for (ms = 0U; ms < 20U; ms++)
    {
        HostSim_AdvanceTimeUs(1000U);
        (void)Os_RunSchedulerStep();
    }

    spi_after = HostSim_GetSpiTxCount();
    Os_Stop();
    Os_GetStats(&stats);

    ASSERT_TRUE(stats.tick_ms == 20U);
    ASSERT_TRUE(stats.run_cnt[OS_TASK_1MS]  == 20U);
    ASSERT_TRUE(stats.run_cnt[OS_TASK_2MS]  == 10U);
    ASSERT_TRUE(stats.run_cnt[OS_TASK_5MS]  == 4U);
    ASSERT_TRUE(stats.run_cnt[OS_TASK_10MS] == 2U);
    ASSERT_TRUE(g_test_os_hook_cnt[OS_TASK_1MS]  == 20U);
    ASSERT_TRUE(g_test_os_hook_cnt[OS_TASK_2MS]  == 10U);
    ASSERT_TRUE(g_test_os_hook_cnt[OS_TASK_5MS]  == 4U);
    ASSERT_TRUE(g_test_os_hook_cnt[OS_TASK_10MS] == 2U);
    ASSERT_TRUE(stats.overrun_cnt[OS_TASK_1MS]  == 0U);
    ASSERT_TRUE(stats.overrun_cnt[OS_TASK_10MS] == 0U);
    /* TLE9563 cyclic task + watchdog ran in 10 ms task (generated SPI frames). */
    ASSERT_TRUE(spi_after > spi_before);
}

/**
 * @brief   Unit & full-stack SIL test 15: verify (a) pure Q15 PI speed
 *          controller clamping at 8000 RPM, zero sub-LSB deadzone, and
 *          conditional-integration anti-windup, and (b) closed-loop 3000 ->
 *          5000 -> 2000 -> 0 RPM regulation across App/SpeedController <->
 *          Rte/ <-> CplxDrv/BldcMtrDrv <-> Os/ <-> Maxon EC-i 40 plant.
 */
static void test_speed_controller_q15_pi_and_rte(void)
{
    SpeedController_State_t sc;
    uint16_t                duty;
    uint16_t                duty_after_rev;
    uint32_t                step;
    int64_t                 i_acc_before;
    int64_t                 i_acc_after;

    /* ---- (a) Pure Q15 PI Unit & Anti-Windup Verification ---- */
    memset(&sc, 0, sizeof(sc));
    sc.kp_q15      = SPEEDCTRL_KP_Q15_DEFAULT;
    sc.ki_ts_q15   = SPEEDCTRL_KI_TS_Q15_DEFAULT;
    sc.initialized = 1U;

    /* Zero error at 0 -> 0 duty, not saturated */
    duty = SpeedController_ComputePiStep(&sc, 0U, 0U, 0U, 1000U);
    ASSERT_TRUE(duty == 0U);
    ASSERT_TRUE(sc.saturated == 0U);

    /* Target above 8000 RPM is clamped to SPEEDCTRL_MAX_RPM (8000) */
    duty = SpeedController_ComputePiStep(&sc, 12000U, 8000U, 0U, 1000U);
    ASSERT_TRUE(sc.last_error_rpm == 0);
    ASSERT_TRUE(duty == 0U);

    /* Sub-LSB 1 RPM error integrates smoothly without quantization deadzone */
    i_acc_before = sc.i_acc_q30;
    for (step = 0U; step < 50U; step++)
    {
        (void)SpeedController_ComputePiStep(&sc, 3001U, 3000U, 0U, 1000U);
    }
    ASSERT_TRUE(sc.i_acc_q30 > i_acc_before);

    /* Anti-windup: saturate output at 1000 permille under sustained large positive error */
    memset(&sc, 0, sizeof(sc));
    sc.kp_q15      = SPEEDCTRL_KP_Q15_DEFAULT;
    sc.ki_ts_q15   = SPEEDCTRL_KI_TS_Q15_DEFAULT;
    sc.initialized = 1U;
    for (step = 0U; step < 300U; step++)
    {
        duty = SpeedController_ComputePiStep(&sc, 8000U, 0U, 0U, 1000U);
    }
    ASSERT_TRUE(duty == 1000U);
    ASSERT_TRUE(sc.saturated == 1U);
    i_acc_before = sc.i_acc_q30;
    /* Additional 100 saturated steps must NOT wind up integrator further */
    for (step = 0U; step < 100U; step++)
    {
        duty = SpeedController_ComputePiStep(&sc, 8000U, 0U, 0U, 1000U);
    }
    i_acc_after = sc.i_acc_q30;
    ASSERT_TRUE(duty == 1000U);
    ASSERT_TRUE(i_acc_after == i_acc_before);
    ASSERT_TRUE(i_acc_after <= (((int64_t)32768) << 15U));

    /* Reversing error must reduce duty IMMEDIATELY on the very next step (no windup lag) */
    duty_after_rev = SpeedController_ComputePiStep(&sc, 2000U, 5000U, 0U, 1000U);
    ASSERT_TRUE(duty_after_rev < 1000U);

    /* ---- (b) Full AUTOSAR Closed-Loop SIL (App <-> Rte <-> CplxDrv <-> Os <-> Plant) ---- */
    {
        MotorPlant_t        plant;
        MotorPlant_Params_t params;
        Sense_Cal_t         cal = MakeDefaultCal();
        Rte_MotorFeedback_t fb;
        Rte_MotorCmd_t      cmd;
        Rte_SpeedCtrlDiag_t diag;
        uint32_t            ms;
        uint32_t            sub;

        HostSim_Reset();
        ASSERT_TRUE(Rte_Start() == RTE_E_OK);
        ASSERT_TRUE(Rte_IsStarted() == 1U);
        BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
        Os_Init();
        ASSERT_TRUE(Os_Start() == HAL_OK);

        MotorPlant_GetDefaultParams(&params);
        params.vbus_V               = 18.0;
        params.comp_phase_shift_deg = 0.0;
        MotorPlant_Init(&plant, &params, 0.35);
        MotorPlant_SetLoadTorqueNm(&plant, 0.01);

        /* Settle ADC readings before enabling speed target */
        HostSim_StepPlantClosedLoop(&plant, &cal, 0U, 200U, 10U);

        /* Step 1: Command 3000 RPM via AUTOSAR RTE */
        Rte_SetSpeedTarget(3000U, RTE_MOTOR_DIR_FORWARD);
        for (ms = 0U; ms < 1500U; ms++)
        {
            for (sub = 0U; sub < 4U; sub++)
            {
                Rte_GetMotorFeedback(&fb);
                {
                    uint8_t stage_en = (fb.state != RTE_MTR_STATE_STANDSTILL &&
                                        fb.state != RTE_MTR_STATE_STALL &&
                                        fb.state != RTE_MTR_STATE_FAULT) ? 1U : 0U;
                    HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
                }
                Rte_FastStep();
            }
            (void)Os_RunSchedulerStep();
        }

        Rte_GetMotorFeedback(&fb);
        Rte_GetMotorCmd(&cmd);
        Rte_GetSpeedCtrlDiag(&diag);
        printf("    [AUTOSAR PI SIL] 3000 RPM target -> meas=%u RPM (plant=%.0f RPM) duty=%u err=%d\n",
               (unsigned)fb.speed_rpm, plant.speed_rpm, (unsigned)cmd.duty_permille, (int)diag.error_rpm);
        ASSERT_TRUE(fb.state == RTE_MTR_STATE_RUNNING);
        ASSERT_TRUE(fb.speed_rpm >= 2850U && fb.speed_rpm <= 3150U);

        /* Step 2: Step up to 5000 RPM */
        Rte_SetSpeedTarget(5000U, RTE_MOTOR_DIR_FORWARD);
        for (ms = 0U; ms < 1200U; ms++)
        {
            for (sub = 0U; sub < 4U; sub++)
            {
                HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
                Rte_FastStep();
            }
            (void)Os_RunSchedulerStep();
        }
        Rte_GetMotorFeedback(&fb);
        Rte_GetMotorCmd(&cmd);
        printf("    [AUTOSAR PI SIL] 5000 RPM target -> meas=%u RPM (plant=%.0f RPM) duty=%u\n",
               (unsigned)fb.speed_rpm, plant.speed_rpm, (unsigned)cmd.duty_permille);
        ASSERT_TRUE(fb.state == RTE_MTR_STATE_RUNNING);
        ASSERT_TRUE(fb.speed_rpm >= 4850U && fb.speed_rpm <= 5150U);

        /* Step 3: Step down to 2000 RPM (must stay RUNNING, never drop to STANDSTILL) */
        Rte_SetSpeedTarget(2000U, RTE_MOTOR_DIR_FORWARD);
        for (ms = 0U; ms < 1200U; ms++)
        {
            for (sub = 0U; sub < 4U; sub++)
            {
                HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
                Rte_FastStep();
            }
            (void)Os_RunSchedulerStep();
        }
        Rte_GetMotorFeedback(&fb);
        Rte_GetMotorCmd(&cmd);
        printf("    [AUTOSAR PI SIL] 2000 RPM target -> meas=%u RPM (plant=%.0f RPM) duty=%u\n",
               (unsigned)fb.speed_rpm, plant.speed_rpm, (unsigned)cmd.duty_permille);
        ASSERT_TRUE(fb.state == RTE_MTR_STATE_RUNNING);
        ASSERT_TRUE(fb.speed_rpm >= 1850U && fb.speed_rpm <= 2150U);

        /* Step 4: Command 0 RPM -> clean coast-stop to STANDSTILL */
        Rte_SetSpeedTarget(0U, RTE_MOTOR_DIR_FORWARD);
        for (ms = 0U; ms < 600U; ms++)
        {
            Rte_GetMotorFeedback(&fb);
            uint8_t stage_en = (fb.state != RTE_MTR_STATE_STANDSTILL) ? 1U : 0U;
            for (sub = 0U; sub < 4U; sub++)
            {
                HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
                Rte_FastStep();
            }
            (void)Os_RunSchedulerStep();
        }
        Rte_GetMotorFeedback(&fb);
        Rte_GetMotorCmd(&cmd);
        ASSERT_TRUE(cmd.duty_permille == 0U);
        ASSERT_TRUE(fb.state == RTE_MTR_STATE_STANDSTILL);

        Os_Stop();
        (void)Rte_Stop();
    }
}

/**
 * @brief   Unit test 16: verify clean-room TLE956x driver features including
 *          FAM_PROD_STAT variant decoding, watchdog even-parity calculation,
 *          deferred non-blocking async SPI with urgent FIFO preemption and
 *          overflow protection, TLE9564-QX LIN 2.2 config/guards, TLE9563-3QX
 *          CAN/SWK config/guards, SIF-driven fault polling (<= 2 cycles), and
 *          Soft-Reset shadow register restoration.
 */
static void test_tle956x_cleanroom_features_and_lin(void)
{
    TLE956x_Drv_t  drv;
    TLE956x_Diag_t diag;
    uint8_t        i;
    uint8_t        last_tx[4];
    uint8_t        swk_data[8] = { 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x88U };

    /* 1. FAM_PROD_STAT variant decoding */
    ASSERT_TRUE(TLE956x_DecodeVariant(0x0402U) == TLE956X_VARIANT_TLE9563_5V);
    ASSERT_TRUE(TLE956x_DecodeVariant(0x0412U) == TLE956X_VARIANT_TLE9563_3V);
    ASSERT_TRUE(TLE956x_DecodeVariant(0x0403U) == TLE956X_VARIANT_TLE9564_5V);
    ASSERT_TRUE(TLE956x_DecodeVariant(0x0413U) == TLE956X_VARIANT_TLE9564_3V);
    ASSERT_TRUE(TLE956x_DecodeVariant(0x0000U) == TLE956X_VARIANT_AUTO);

    /* 2. Watchdog even-parity checksum across all 8 periods x 2 modes */
    for (i = 0U; i < 8U; i++)
    {
        uint16_t w = TLE956x_ApplyWdParity((uint16_t)(0x0010U | i));
        uint16_t bits = 0U;
        uint16_t t = w;
        while (t != 0U) { bits ^= (uint16_t)(t & 1U); t >>= 1U; }
        ASSERT_TRUE(bits == 0U);
    }

    /* 3. Non-blocking async SPI + priority FIFO + overflow protection */
    HostSim_Reset();
    HostSim_SetSpiAsyncDefer(1U);
    ASSERT_TRUE(TLE956x_InitContext(&drv, HAL_SPI_DEV_GATEDRV, TLE956X_VARIANT_TLE9563_5V) == HAL_OK);
    ASSERT_TRUE(TLE956x_QueueWriteReg(&drv, TLE956X_REG_SYS_STAT_CTRL, 0x00AAU) == HAL_OK);
    ASSERT_TRUE(TLE956x_QueueWriteReg(&drv, TLE956X_REG_HS_CTRL, 0x0111U) == HAL_OK);
    /* Launch first frame asynchronously -> returns HAL_OK, SPI now IN_FLIGHT */
    ASSERT_TRUE(TLE956x_CyclicTask(&drv) == HAL_OK);
    ASSERT_TRUE(drv.spi_state == (uint8_t)TLE956X_SPI_IN_FLIGHT);
    /* Calling CyclicTask while transfer in flight returns HAL_ERR_BUSY (0 busy-wait) */
    ASSERT_TRUE(TLE956x_CyclicTask(&drv) == HAL_ERR_BUSY);
    /* Enqueue urgent Watchdog command -> must jump ahead of HS_CTRL */
    ASSERT_TRUE(TLE956x_ServeWatchdog(&drv) == HAL_OK);
    HostSim_CompleteSpiAsync();
    /* Next CyclicTask consumes RX of SYS_STAT_CTRL and launches urgent WD_CTRL */
    ASSERT_TRUE(TLE956x_CyclicTask(&drv) == HAL_OK);
    HostSim_CompleteSpiAsync();
    HostSim_GetLastSpiTx(last_tx);
    ASSERT_TRUE((last_tx[0] & 0x7FU) == TLE956X_REG_WD_CTRL);
    /* Drain HS_CTRL */
    ASSERT_TRUE(TLE956x_CyclicTask(&drv) == HAL_OK);
    HostSim_CompleteSpiAsync();
    HostSim_GetLastSpiTx(last_tx);
    ASSERT_TRUE((last_tx[0] & 0x7FU) == TLE956X_REG_HS_CTRL);

    /* Fill FIFO to capacity and verify overflow returns HAL_ERR_BUSY */
    HostSim_SetSpiAsyncDefer(0U);
    ASSERT_TRUE(TLE956x_FlushSync(&drv, 64U) == HAL_OK);
    for (i = 0U; i < TLE956X_CMD_QUEUE_SIZE; i++)
    {
        ASSERT_TRUE(TLE956x_QueueWriteReg(&drv, TLE956X_REG_SYS_STAT_CTRL, (uint16_t)i) == HAL_OK);
    }
    ASSERT_TRUE(TLE956x_QueueWriteReg(&drv, TLE956X_REG_SYS_STAT_CTRL, 0xFFFFU) == HAL_ERR_BUSY);
    ASSERT_TRUE(drv.queue_overflow_cnt == 1U);
    ASSERT_TRUE(TLE956x_FlushSync(&drv, 128U) == HAL_OK);

    /* 4. TLE9564-QX Auto-Detection + LIN 2.2 transceiver & variant guards */
    HostSim_Reset();
    HostSim_SetSpiDeviceId(0x0403U); /* TLE9564-QX 5V */
    ASSERT_TRUE(TLE956x_InitContext(&drv, HAL_SPI_DEV_GATEDRV, TLE956X_VARIANT_AUTO) == HAL_OK);
    ASSERT_TRUE(TLE956x_QueueReadReg(&drv, TLE956X_REG_FAM_PROD_STAT) == HAL_OK);
    ASSERT_TRUE(TLE956x_FlushSync(&drv, 32U) == HAL_OK);
    ASSERT_TRUE(drv.variant == TLE956X_VARIANT_TLE9564_5V);
    ASSERT_TRUE(TLE956x_IsLinVariant(drv.variant) == 1U);

    /* Configure LIN Normal mode + Low-Slope 10.4k + Flash off + TXD timeout on */
    ASSERT_TRUE(TLE956x_LinConfig(&drv,
                                  TLE956X_LIN_NORMAL,
                                  TLE956X_LIN_SLOPE_LOW_10K4,
                                  0U,
                                  1U) == HAL_OK);
    ASSERT_TRUE(TLE956x_FlushSync(&drv, 32U) == HAL_OK);
    ASSERT_TRUE(HostSim_GetSpiRegValue(TLE956X_REG_BUS_CTRL) ==
                (uint16_t)(TLE956X_BUSCTRL_LIN_LSM_MSK |
                           TLE956X_BUSCTRL_LIN_TXD_TO_MSK |
                           (3U << TLE956X_BUSCTRL_LIN_POS)));

    /* CAN / SWK / WK5 must be rejected on TLE9564 */
    ASSERT_TRUE(TLE956x_CanSetMode(&drv, TLE956X_CAN_NORMAL) == HAL_ERR_PARAM);
    ASSERT_TRUE(TLE956x_SwkSetValid(&drv, 1U) == HAL_ERR_PARAM);
    ASSERT_TRUE(TLE956x_ConfigWakePin(&drv, 1U, TLE956X_WK_EN,
                                      TLE956X_WK_FILT_16US, TLE956X_WK_PUPD_NONE) == HAL_ERR_PARAM);
    /* WK4 is valid on TLE9564 */
    ASSERT_TRUE(TLE956x_ConfigWakePin(&drv, 0U, TLE956X_WK_EN,
                                      TLE956X_WK_FILT_64US, TLE956X_WK_PUPD_PU) == HAL_OK);

    /* Simulate LIN_FAIL (TXD dominant timeout = 2) and LIN_WU (bit 10) */
    HostSim_SetSpiRegValue(TLE956X_REG_BUS_STAT, (uint16_t)(2U << TLE956X_BUSSTAT_LIN_FAIL_POS));
    HostSim_SetSpiRegValue(TLE956X_REG_WK_STAT, TLE956X_WKSTAT_LIN_WU);
    ASSERT_TRUE(TLE956x_QueueReadReg(&drv, TLE956X_REG_BUS_STAT) == HAL_OK);
    ASSERT_TRUE(TLE956x_QueueReadReg(&drv, TLE956X_REG_WK_STAT) == HAL_OK);
    ASSERT_TRUE(TLE956x_FlushSync(&drv, 32U) == HAL_OK);
    ASSERT_TRUE(TLE956x_LinGetFailStatus(&drv) == TLE956X_LIN_FAIL_TXD_DOM_TO);
    ASSERT_TRUE(TLE956x_LinWasWakeSource(&drv) == 1U);

    /* 5. TLE9563-3QX CAN / SWK & SIF-driven prioritized fault polling */
    HostSim_Reset();
    HostSim_SetSpiDeviceId(0x0402U); /* TLE9563-3QX 5V */
    ASSERT_TRUE(TLE956x_InitContext(&drv, HAL_SPI_DEV_GATEDRV, TLE956X_VARIANT_AUTO) == HAL_OK);
    ASSERT_TRUE(TLE956x_QueueReadReg(&drv, TLE956X_REG_FAM_PROD_STAT) == HAL_OK);
    ASSERT_TRUE(TLE956x_FlushSync(&drv, 32U) == HAL_OK);
    ASSERT_TRUE(drv.variant == TLE956X_VARIANT_TLE9563_5V);
    ASSERT_TRUE(TLE956x_LinConfig(&drv, TLE956X_LIN_NORMAL, TLE956X_LIN_SLOPE_NORMAL_20K, 0U, 0U) == HAL_ERR_PARAM);
    ASSERT_TRUE(TLE956x_CanSetMode(&drv, TLE956X_CAN_NORMAL_SWK) == HAL_OK);
    ASSERT_TRUE(TLE956x_SwkConfigId(&drv, 0x123U, 0x7FFU, 0U, 0U) == HAL_OK);
    ASSERT_TRUE(TLE956x_SwkConfigData(&drv, 8U, swk_data) == HAL_OK);
    ASSERT_TRUE(TLE956x_SwkConfigCanFd(&drv, 1U, 2U, 1U) == HAL_OK);
    ASSERT_TRUE(TLE956x_FlushSync(&drv, 64U) == HAL_OK);
    ASSERT_TRUE(HostSim_GetSpiRegValue(TLE956X_REG_BUS_CTRL) == (uint16_t)TLE956X_CAN_NORMAL_SWK);

    /* Inject SIF.BD_STAT + DSOV(HS1 + OC_CSA) and verify <= 2 cycles latency */
    HostSim_SetSpiResponderSif(TLE956X_SIF_BD_STAT);
    HostSim_SetSpiRegValue(TLE956X_REG_DSOV, (uint16_t)(TLE956X_DSOV_HS1 | TLE956X_DSOV_OC_CSA));
    ASSERT_TRUE(TLE956x_CyclicTask(&drv) == HAL_OK); /* Reads some reg, receives SIF.BD_STAT */
    ASSERT_TRUE(TLE956x_CyclicTask(&drv) == HAL_OK); /* Processes SIF -> launches DSOV read */
    ASSERT_TRUE(TLE956x_CyclicTask(&drv) == HAL_OK); /* Processes DSOV RX -> shadow updated */
    ASSERT_TRUE(TLE956x_GetDiagnostics(&drv, &diag) == HAL_OK);
    ASSERT_TRUE(diag.vds_fault == 1U);
    ASSERT_TRUE(diag.csa_oc == 1U);
    ASSERT_TRUE(diag.dsov == (uint16_t)(TLE956X_DSOV_HS1 | TLE956X_DSOV_OC_CSA));

    /* 6. Soft Reset resets shadow RAM back to POR defaults + live g_tle956x_dbg bitfield unions */
    ASSERT_TRUE(g_tle956x_dbg == &drv);
    ASSERT_TRUE(g_tle956x_dbg->shadow.sif.bit.bd_stat == 1U);
    ASSERT_TRUE(g_tle956x_dbg->shadow.dsov.bit.hs1_dsov == 1U);
    ASSERT_TRUE(g_tle956x_dbg->shadow.dsov.bit.oc_csa == 1U);
    ASSERT_TRUE(g_tle956x_dbg->shadow.fam_prod_stat.bit.fam == TLE956X_FAM_BLDC_SBC);
    ASSERT_TRUE(g_tle956x_dbg->shadow.fam_prod_stat.bit.prod == TLE956X_PROD_TLE9563_5V);
    ASSERT_TRUE(g_tle956x_dbg->shadow.bus_ctrl.can.can_mode == (unsigned int)TLE956X_CAN_NORMAL_SWK);

    ASSERT_TRUE(TLE956x_SetAllHbMode(&drv, TLE956X_HBMODE_ALL_HS_ON_AFW_PWM) == HAL_OK);
    ASSERT_TRUE(drv.shadow.hbmode.reg == TLE956X_HBMODE_ALL_HS_ON_AFW_PWM);
    ASSERT_TRUE(g_tle956x_dbg->shadow.hbmode.bit.hb1_mode == (unsigned int)TLE956X_HB_HS_ON);
    ASSERT_TRUE(g_tle956x_dbg->shadow.hbmode.bit.hb1_afw == 1U);
    ASSERT_TRUE(g_tle956x_dbg->shadow.hbmode.bit.hb1_pwm_en == 1U);
    ASSERT_TRUE(TLE956x_SetDeviceMode(&drv, TLE956X_MODE_SOFT_RESET) == HAL_OK);
    ASSERT_TRUE(drv.shadow.hbmode.reg == 0x0222U);
    ASSERT_TRUE(g_tle956x_dbg->shadow.hbmode.bit.hb1_mode == (unsigned int)TLE956X_HB_PASSIVE_OFF);
    ASSERT_TRUE(g_tle956x_dbg->shadow.hbmode.bit.hb1_pwm_en == 0U);
}

/**
 * @brief   Unit & SIL test 17: verify Core/BemfObs API/config validation,
 *          sCmp polarity alignment with k_Ctn_SectorTable, Sense 60 V/V low-current
 *          precision, runtime BEMF source switch (Comparator <-> Observer) with
 *          HW comparator isolation, and closed-loop SIL startup using Core/BemfObs.
 */
static void test_bemf_observer_module_and_source_switch(void)
{
    BemfObs_InstType    obs;
    BemfObs_ConfigType  bad_cfg;
    BemfObs_OutType     obs_out;
    GateDrv_If_t        gatedrv;
    Sense_Cal_t         cal;
    Sense_t             sense_60vv;
    Mtr_t               mtr;
    MotorPlant_t        plant;
    MotorPlant_Params_t params;
    Ctn_Measurements_t  meas;
    uint32_t            ms;

    /* --- Part A: BemfObs API, config range checks & sector parity --- */
    ASSERT_TRUE(BemfObs_Init(NULL, &BemfObs_Config_Default) == BEMFOBS_E_PARAM_PTR);
    ASSERT_TRUE(BemfObs_Init(&obs, NULL) == BEMFOBS_E_PARAM_PTR);
    bad_cfg = BemfObs_Config_Default;
    bad_cfg.fObs_Hz = 4000; /* > fPwm / 8 */
    ASSERT_TRUE(BemfObs_Init(&obs, &bad_cfg) == BEMFOBS_E_PARAM_CFG);
    bad_cfg = BemfObs_Config_Default;
    bad_cfg.loPhase[2] = bad_cfg.hiPhase[2];
    ASSERT_TRUE(BemfObs_Init(&obs, &bad_cfg) == BEMFOBS_E_PARAM_CFG);

    ASSERT_TRUE(BemfObs_Init(&obs, &BemfObs_Config_Default) == BEMFOBS_E_OK);
    /* Verify derived flRising matches Ctn forward XOR convention:
     * even sectors fall (FALSE), odd sectors rise (TRUE). */
    ASSERT_TRUE(obs.flRising[0] == FALSE);
    ASSERT_TRUE(obs.flRising[1] == TRUE);
    ASSERT_TRUE(obs.flRising[2] == FALSE);
    ASSERT_TRUE(obs.flRising[3] == TRUE);
    ASSERT_TRUE(obs.flRising[4] == FALSE);
    ASSERT_TRUE(obs.flRising[5] == TRUE);

    /* --- Part B: Sense sub-mV precision at 60 V/V CSA gain (5 mOhm, 5 V ADC) --- */
    cal.vadc_ref_mV       = 5000;
    cal.adc_counts_max    = 4095U;
    cal.current_vref_mV   = 1000;
    cal.current_vos_mV    = 0;
    cal.current_scale_num = 1000;
    cal.current_scale_den = 300; /* 60 V/V * 5 mOhm = 300 mV/A */
    cal.vbus_div_num      = 833U;
    cal.vbus_div_den      = 100U;
    ASSERT_TRUE(Sense_Init(&sense_60vv, &cal) == HAL_OK);
    /* 180 mA -> 54 mV above 1000 mV -> 1054 mV -> raw = 863 -> ~179 mA */
    {
        int32_t i_180 = Sense_RawToCurrent_mA(&sense_60vv, 863U);
        ASSERT_TRUE((i_180 >= 175) && (i_180 <= 185));
    }

    /* --- Part C: Runtime BEMF source switch & HW comparator isolation --- */
    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_GetBemfSource(&mtr) == CTN_BEMF_SRC_COMPARATOR);

    /* Switch to Observer at standstill */
    ASSERT_TRUE(Mtr_SetBemfSource(&mtr, CTN_BEMF_SRC_OBSERVER) == HAL_OK);
    ASSERT_TRUE(Mtr_GetBemfSource(&mtr) == CTN_BEMF_SRC_OBSERVER);

    /* Reverse start must be blocked while BemfObs (forward-only) is selected */
    Mtr_SetCommand(&mtr, 300U, CTN_DIR_REVERSE);
    Mtr_Step(&mtr);
    ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_STANDSTILL);
    Mtr_SetCommand(&mtr, 0U, CTN_DIR_FORWARD);

    /* HW comparator edges must be completely ignored in Observer mode */
    Ctn_ResetZcTracker(&mtr.ctn, 2000U);
    Ctn_SetZcMonitoring(&mtr.ctn, 1U);
    HostSim_AdvanceTimeUs(500U);
    HostSim_TriggerBemfZcEdge(HAL_GPIO_EDGE_RISING);
    HostSim_AdvanceTimeUs(500U);
    HostSim_TriggerBemfZcEdge(HAL_GPIO_EDGE_FALLING);
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.valid_zc_count == 0U);

    /* Switch back to Comparator -> HW edges are accepted again */
    ASSERT_TRUE(Mtr_SetBemfSource(&mtr, CTN_BEMF_SRC_COMPARATOR) == HAL_OK);
    HostSim_AdvanceTimeUs(500U);
    HostSim_TriggerBemfZcEdge(HAL_GPIO_EDGE_RISING);
    HostSim_AdvanceTimeUs(500U);
    HostSim_TriggerBemfZcEdge(HAL_GPIO_EDGE_FALLING);
    Mtr_GetMeasurements(&mtr, &meas);
    ASSERT_TRUE(meas.valid_zc_count == 2U);

    /* --- Part D: Closed-loop SIL run driven by Core/BemfObs virtual XOR ---
     * Drives Ctn_OnAdcCompleteIsr at 16 kHz with a non-salient sinusoidal-BEMF
     * 6-step motor (matching BemfObs_Config_Default: R=0.192 Ohm, L=90 uH, 18.5 V,
     * 7 pole pairs) while physical comparator pins remain completely silent. */
    HostSim_Reset();
    ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
    BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
    ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
    ASSERT_TRUE(Mtr_SetBemfSource(&mtr, CTN_BEMF_SRC_OBSERVER) == HAL_OK);

    /* Bypass IPD/Align in this observer-focused SIL loop by aligning first,
     * then driving open-loop -> closed-loop handoff purely via BemfObs sCmp. */
    {
        const double vdc_V   = 18.5;
        const double r_pp    = 2.0 * 0.192;
        const double l_pp    = 2.0 * 90.0e-6;
        const double ke_line = 0.025;       /* Line BEMF peak per mech rad/s */
        const double dt_pwm  = 1.0 / 16000.0;
        const double pi      = 3.14159265358979323846;
        double       th_e    = 0.0;         /* Electrical angle [rad] */
        double       w_m     = 45.0;        /* Mech speed [rad/s] (~430 RPM -> ~3000 eRPM) */
        double       i_bus   = 0.0;
        uint32_t     k;
        uint8_t      saw_running = 0U;
        uint8_t      busy_checked = 0U;

        (void)plant;
        (void)params;
        (void)ms;

        Mtr_SetCommand(&mtr, 150U, CTN_DIR_FORWARD);
        /* Run 8000 PWM periods (0.50 s at 16 kHz) */
        for (k = 0U; k < 8000U; k++)
        {
            uint8_t  sec    = mtr.ctn.sector;
            uint16_t duty   = mtr.ctn.duty_out;
            double   u_app  = ((double)duty / 1000.0) * vdc_V;
            double   d_ang;
            double   e_line;
            uint16_t raw_i;
            uint16_t raw_v;
            int32_t  i_mA;
            int32_t  v_diff_mV;
            int32_t  v_out_mV;

            /* Advance rotor synchronously during open-loop ramp, then continuously in closed loop */
            if (Mtr_GetState(&mtr) == MTR_STATE_OPEN_LOOP)
            {
                double dwell_s = (mtr.strt.dwell_us > 0U) ? ((double)mtr.strt.dwell_us * 1.0e-6) : 0.005;
                if (busy_checked == 0U)
                {
                    ASSERT_TRUE(Mtr_SetBemfSource(&mtr, CTN_BEMF_SRC_COMPARATOR) == HAL_ERR_BUSY);
                    busy_checked = 1U;
                }
                w_m = (pi / 3.0) / dwell_s / (double)MOTOR_CFG_POLE_PAIRS;
                th_e = ((double)sec * (pi / 3.0)) +
                       ((double)(BldcMtrDrv_Hal_Tmr_GetTicks() - mtr.ctn.last_comm_ticks) /
                        (dwell_s * (double)BldcMtrDrv_Hal_Tmr_GetTickFreqHz())) * (pi / 3.0) - (pi / 6.0);
            }
            else if (Mtr_GetState(&mtr) == MTR_STATE_RUNNING)
            {
                saw_running = 1U;
                th_e += (w_m * (double)MOTOR_CFG_POLE_PAIRS) * dt_pwm;
            }
            else
            {
                th_e = 0.0;
            }

            /* Active pair sinusoidal line BEMF: e = A * cos(delta), delta = th_e - sec*pi/3 */
            d_ang = th_e - ((double)sec * (pi / 3.0));
            while (d_ang >  pi) { d_ang -= 2.0 * pi; }
            while (d_ang < -pi) { d_ang += 2.0 * pi; }
            e_line = (Mtr_GetState(&mtr) >= MTR_STATE_OPEN_LOOP) ? (ke_line * w_m * cos(d_ang)) : 0.0;

            /* Sub-step RL dynamics (4 sub-steps per PWM period for Euler stability) */
            {
                int sub;
                for (sub = 0; sub < 4; sub++)
                {
                    double di = ((u_app - r_pp * i_bus - e_line) / l_pp) * (dt_pwm / 4.0);
                    i_bus += di;
                }
            }

            /* Convert to raw ADC counts consistent with cal */
            i_mA      = (int32_t)(i_bus * 1000.0);
            v_diff_mV = (i_mA * cal.current_scale_den) / cal.current_scale_num;
            v_out_mV  = v_diff_mV + cal.current_vref_mV + cal.current_vos_mV;
            if (v_out_mV < 0) { v_out_mV = 0; }
            if (v_out_mV > cal.vadc_ref_mV) { v_out_mV = cal.vadc_ref_mV; }
            raw_i = (uint16_t)(((int64_t)v_out_mV * (int64_t)cal.adc_counts_max) / (int64_t)cal.vadc_ref_mV);
            raw_v = (uint16_t)((((uint64_t)18500U * (uint64_t)cal.vbus_div_den) * (uint64_t)cal.adc_counts_max) /
                               ((uint64_t)cal.vbus_div_num * (uint64_t)cal.vadc_ref_mV));

            HostSim_AdvanceTicks(HOSTSIM_PWM_PERIOD_TICKS);
            HostSim_TriggerAdcEoc(raw_i, raw_v);
            if ((k & 3U) == 0U)
            {
                Mtr_Step(&mtr);
            }
        }

        Mtr_GetMeasurements(&mtr, &meas);
        Mtr_GetBemfObsOut(&mtr, &obs_out);
        ASSERT_TRUE(saw_running == 1U);
        ASSERT_TRUE(busy_checked == 1U);
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
        ASSERT_TRUE(meas.valid_zc_count >= START_CFG_ZC_HANDOFF_COUNT);
        ASSERT_TRUE(obs_out.speedEstRpm > 0);
        printf("    [SIL BemfObs Virtual XOR] 18.5V 15%% -> ctn=%u rpm, obs=%ld eRPM, zc=%u (0 HW comp edges)\n",
               (unsigned)meas.speed_rpm, (long)obs_out.speedEstRpm, (unsigned)meas.valid_zc_count);
    }
}

/**
 * @brief   Verify 16 kHz, 20 kHz, and 24 kHz master PWM frequency selection,
 *          parameter validation, exact HostSim PWM ISR cadence, and closed-loop
 *          sensorless operation at each supported frequency.
 */
static void test_pwm_frequency_options_16_20_24khz(void)
{
    static const uint32_t k_freqs[3] = {
        HAL_PWM_FREQ_16KHZ,
        HAL_PWM_FREQ_20KHZ,
        HAL_PWM_FREQ_24KHZ
    };
    uint32_t idx;

    HostSim_Reset();
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_Init() == HAL_OK);
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetFreqHz() == MOTOR_CFG_PWM_FREQ_HZ);

    /* Unsupported frequencies must be rejected without mutating active setting */
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_SetFreqHz(0U) == HAL_ERR_PARAM);
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_SetFreqHz(8000U) == HAL_ERR_PARAM);
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_SetFreqHz(18000U) == HAL_ERR_PARAM);
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_SetFreqHz(32000U) == HAL_ERR_PARAM);
    ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetFreqHz() == MOTOR_CFG_PWM_FREQ_HZ);

    for (idx = 0U; idx < 3U; idx++)
    {
        uint32_t             freq_hz = k_freqs[idx];
        Mtr_t                mtr;
        GateDrv_If_t         gatedrv;
        Sense_Cal_t          cal;
        MotorPlant_Params_t  params;
        MotorPlant_t         plant;
        Ctn_Measurements_t   meas;
        uint32_t             isr_before;
        uint32_t             isr_delta;
        uint32_t             expected_10ms_isrs = freq_hz / 100U;
        uint32_t             step;

        HostSim_Reset();
        ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
        BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
        BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);

        MotorPlant_GetDefaultParams(&params);
        params.vbus_V               = 18.0;
        params.comp_phase_shift_deg = 15.0;
        params.pwm_freq_Hz          = (double)freq_hz;
        MotorPlant_Init(&plant, &params, 240.0);

        ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
        ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_SetFreqHz(freq_hz) == HAL_OK);
        ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetFreqHz() == freq_hz);

        /* 1. Verify exact PWM ISR cadence over 10 ms (160 / 200 / 240 ISRs) */
        isr_before = HostSim_GetPwm16kHzIsrCount();
        HostSim_StepPlantClosedLoop(&plant, &cal, 0U, 10000U, 10U);
        isr_delta = HostSim_GetPwm16kHzIsrCount() - isr_before;
        ASSERT_TRUE(isr_delta == expected_10ms_isrs);

        /* 2. Verify closed-loop sensorless startup & run at this PWM frequency */
        Mtr_SetPhaseAdvanceDegX10(&mtr, 150U);
        Mtr_SetCommand(&mtr, 250U, CTN_DIR_FORWARD);
        for (step = 0U; step < 800U; step++)
        {
            Mtr_State_t st = Mtr_GetState(&mtr);
            uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                                st != MTR_STATE_STALL &&
                                st != MTR_STATE_FAULT) ? 1U : 0U;
            Mtr_Step(&mtr);
            HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
        }

        Mtr_GetMeasurements(&mtr, &meas);
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
        ASSERT_TRUE(Mtr_GetFaultFlags(&mtr) == MTR_FAULT_NONE);
        ASSERT_TRUE(meas.speed_rpm > 1200U);
        printf("    [SIL PWM %u kHz] 10ms ISRs=%u (exp=%u), state=RUNNING, speed=%u RPM\n",
               (unsigned)(freq_hz / 1000U), (unsigned)isr_delta,
               (unsigned)expected_10ms_isrs, (unsigned)meas.speed_rpm);
    }

    /* 3. Verify bumpless runtime Ctn_SetPwmFreqHz (16 -> 24 -> 16 kHz) while RUNNING */
    {
        Mtr_t               mtr;
        GateDrv_If_t        gatedrv;
        Sense_Cal_t         cal;
        MotorPlant_Params_t params;
        MotorPlant_t        plant;
        Ctn_Measurements_t  meas;
        uint32_t            step;

        HostSim_Reset();
        ASSERT_TRUE(Bsp_Init(&gatedrv, &cal) == HAL_OK);
        BldcMtrDrv_Hal_Gpio_SetBemfMode(HAL_BEMF_MODE_SW_XOR_3PIN);
        BldcMtrDrv_Hal_Gpio_SetBemfSampleMode(HAL_BEMF_SAMPLE_PWM_16KHZ);

        MotorPlant_GetDefaultParams(&params);
        params.vbus_V               = 18.0;
        params.comp_phase_shift_deg = 15.0;
        params.pwm_freq_Hz          = 16000.0;
        MotorPlant_Init(&plant, &params, 240.0);

        ASSERT_TRUE(Mtr_Init(&mtr, &gatedrv, &cal) == HAL_OK);
        Mtr_SetPhaseAdvanceDegX10(&mtr, 150U);
        Mtr_SetCommand(&mtr, 250U, CTN_DIR_FORWARD);
        for (step = 0U; step < 600U; step++)
        {
            Mtr_State_t st = Mtr_GetState(&mtr);
            uint8_t stage_en = (st != MTR_STATE_STANDSTILL &&
                                st != MTR_STATE_STALL &&
                                st != MTR_STATE_FAULT) ? 1U : 0U;
            Mtr_Step(&mtr);
            HostSim_StepPlantClosedLoop(&plant, &cal, stage_en, 250U, 5U);
        }
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);

        /* Bumpless shift up 16 -> 24 kHz while running */
        ASSERT_TRUE(Ctn_SetPwmFreqHz(&mtr.ctn, HAL_PWM_FREQ_24KHZ) == HAL_OK);
        plant.params.pwm_freq_Hz = 24000.0;
        ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetFreqHz() == HAL_PWM_FREQ_24KHZ);
        for (step = 0U; step < 300U; step++)
        {
            Mtr_Step(&mtr);
            HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
        }
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
        ASSERT_TRUE(Mtr_GetFaultFlags(&mtr) == MTR_FAULT_NONE);

        /* Bumpless shift down 24 -> 16 kHz while running */
        ASSERT_TRUE(Ctn_SetPwmFreqHz(&mtr.ctn, HAL_PWM_FREQ_16KHZ) == HAL_OK);
        plant.params.pwm_freq_Hz = 16000.0;
        ASSERT_TRUE(BldcMtrDrv_Hal_Pwm_GetFreqHz() == HAL_PWM_FREQ_16KHZ);
        for (step = 0U; step < 300U; step++)
        {
            Mtr_Step(&mtr);
            HostSim_StepPlantClosedLoop(&plant, &cal, 1U, 250U, 5U);
        }
        Mtr_GetMeasurements(&mtr, &meas);
        ASSERT_TRUE(Mtr_GetState(&mtr) == MTR_STATE_RUNNING);
        ASSERT_TRUE(Mtr_GetFaultFlags(&mtr) == MTR_FAULT_NONE);
        ASSERT_TRUE(meas.speed_rpm > 1200U);
    }
}

/**
 * @brief   Host test runner entry point: executes all 18 unit, integration,
 *          and closed-loop SIL test suites sequentially.
 * @return  0 if all test suites pass (any failed assertion exits with status 1).
 */
int main(void)
{
    printf("Running BldcMtrDrv sensorless Q15 + 6-MOSFET SIL test suite...\n");
    RUN_TEST(test_q15_math_and_phase_advance);
    RUN_TEST(test_sense_and_tle9563_spi);
    RUN_TEST(test_ipd_success_skips_align);
    RUN_TEST(test_ipd_fail_fallback_to_align_fixed_and_random);
    RUN_TEST(test_open_loop_to_running_and_q15_countdown);
    RUN_TEST(test_stall_and_duty_lt_20_recovery);
    RUN_TEST(test_protections_discrete_telemetry_autosar);
    RUN_TEST(test_sw_xor_3pin_mode_identical_behavior);
    RUN_TEST(test_6pwm_3pwm_and_halfbridge_deadtime);
    RUN_TEST(test_closed_loop_sil_maxon_eci40);
    RUN_TEST(test_closed_loop_sil_reverse_and_reversal);
    RUN_TEST(test_pwm_16khz_bemf_sampling_mode);
    RUN_TEST(test_ra4m1_zc_sync_startup_and_polarity_diag);
    RUN_TEST(test_os_periodic_scheduler);
    RUN_TEST(test_speed_controller_q15_pi_and_rte);
    RUN_TEST(test_tle956x_cleanroom_features_and_lin);
    RUN_TEST(test_bemf_observer_module_and_source_switch);
    RUN_TEST(test_pwm_frequency_options_16_20_24khz);
    printf("ALL %d SENSORLESS & SIL TEST SUITES PASSED!\n", g_tests_run);
    return 0;
}
