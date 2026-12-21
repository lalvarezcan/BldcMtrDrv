/**
 * @file    Cfg/BemfObs_Cfg.c
 * @brief   Runtime configuration of Core/BemfObs for BldcMtrDrv.
 *          Hardware-agnostic: parameters reflect the Maxon EC-i 40 (P/N 339243)
 *          at 16 kHz PWM and match Core/Ctn/Ctn.c k_Ctn_SectorTable[6].
 *
 *          Fixed-point range check (CfgOk):
 *            z = lPh_uH * fPwm_Hz / 1000 = 90 * 16000 / 1000 = 1440 mOhm (50..20000)
 *            R*Ts/L = 192 / 1440 = 0.133 <= 0.25
 *            rpmEMax = 60000 <= 16000 * 15 / 4 = 60000
 *            fObs_Hz = 750 <= 16000 / 8 = 2000 (K1 = 0.75 damped; K3=0 @ 3711 RPM)
 */

#include "BemfObs_CfgData.h"

#ifndef BEMFOBS_CFG_R_PH_MOHM
#define BEMFOBS_CFG_R_PH_MOHM       (192)
#endif
#ifndef BEMFOBS_CFG_L_PH_UH
#define BEMFOBS_CFG_L_PH_UH         (90)
#endif
#ifndef BEMFOBS_CFG_FOBS_HZ
#define BEMFOBS_CFG_FOBS_HZ         (750)
#endif
#ifndef BEMFOBS_CFG_SPEED_SHIFT
#define BEMFOBS_CFG_SPEED_SHIFT     (2U)
#endif
#ifndef BEMFOBS_CFG_ADVANCE_DEG
#define BEMFOBS_CFG_ADVANCE_DEG     (14U)
#endif
#ifndef BEMFOBS_CFG_BLANK_PERIODS
#define BEMFOBS_CFG_BLANK_PERIODS   (2U)
#endif

const BemfObs_ConfigType BemfObs_Config_Default =
{
    /* rPh_mOhm, lPh_uH          */ BEMFOBS_CFG_R_PH_MOHM, BEMFOBS_CFG_L_PH_UH,
    /* fPwm, fObs, fMinE [Hz]    */ 16000, BEMFOBS_CFG_FOBS_HZ, 30,
    /* dutyMin                   */ 50U,
    /* validMode, blankPeriods   */ BEMFOBS_VALID_FIXED, BEMFOBS_CFG_BLANK_PERIODS,
    /* vflLo, vflHi [permille]   */ 50U, 950U,
    /* blankLut                  */ NULL,
    /* hiPhase[6] (0=A 1=B 2=C)  */ { 0U, 0U, 1U, 1U, 2U, 2U },
    /* loPhase[6]                */ { 1U, 2U, 2U, 0U, 0U, 1U },
    /* sCmpInvert                */ 0U,
    /* zcComp_q15                */ -16384,
    /* speedShift, advance [deg] */ BEMFOBS_CFG_SPEED_SHIFT, BEMFOBS_CFG_ADVANCE_DEG,
    /* ljI_q15, ljE, ljF [mOhm]  */ 0, 0, 0,
    /* iSat, vdcMax, rpmEMax     */ 20000, 30000, 60000
};

/* Precomputed Fritsch-Carlson PCHIP (C1-smooth monotone cubic Hermite spline)
 * through bench control points:
 *   (600, 6.0), (800, 8.0), (1000, 8.5), (1500, 9.0),
 *   (2000, 12.0), (2700, 14.0), (3000, 15.0), (3300, 15.7) deg.
 * Sampled every 100 RPM from 600..3300 RPM in 0.1 deg units. */
const uint16_t BemfObs_AdvLut_x10[BEMFOBS_ADV_LUT_LEN] =
{
    /*  600..1000 RPM */  60U,  72U,  80U,  83U,  85U,
    /* 1100..1500 RPM */  86U,  87U,  88U,  89U,  90U,
    /* 1600..2000 RPM */  94U, 100U, 107U, 115U, 120U,
    /* 2100..2500 RPM */ 124U, 127U, 129U, 132U, 134U,
    /* 2600..3000 RPM */ 137U, 140U, 143U, 147U, 150U,
    /* 3100..3300 RPM */ 153U, 155U, 157U
};
