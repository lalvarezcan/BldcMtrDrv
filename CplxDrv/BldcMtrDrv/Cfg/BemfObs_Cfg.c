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
#include "Motor_Cfg.h"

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
#define BEMFOBS_CFG_ADVANCE_DEG     (5U)
#endif
#ifndef BEMFOBS_CFG_BLANK_PERIODS
#define BEMFOBS_CFG_BLANK_PERIODS   (2U)
#endif
#ifndef BEMFOBS_CFG_ZCCOMP_Q15
#define BEMFOBS_CFG_ZCCOMP_Q15      (-16384)
#endif

const BemfObs_ConfigType BemfObs_Config_Default =
{
    /* rPh_mOhm, lPh_uH          */ BEMFOBS_CFG_R_PH_MOHM, BEMFOBS_CFG_L_PH_UH,
    /* fPwm, fObs, fMinE [Hz]    */ (sint32)MOTOR_CFG_PWM_FREQ_HZ, BEMFOBS_CFG_FOBS_HZ, 30,
    /* dutyMin                   */ 50U,
    /* validMode, blankPeriods   */ BEMFOBS_VALID_FIXED, BEMFOBS_CFG_BLANK_PERIODS,
    /* vflLo, vflHi [permille]   */ 50U, 950U,
    /* blankLut                  */ NULL,
    /* hiPhase[6] (0=A 1=B 2=C)  */ { 0U, 0U, 1U, 1U, 2U, 2U },
    /* loPhase[6]                */ { 1U, 2U, 2U, 0U, 0U, 1U },
    /* sCmpInvert                */ 0U,
    /* zcComp_q15                */ BEMFOBS_CFG_ZCCOMP_Q15,
    /* speedShift, advance [deg] */ BEMFOBS_CFG_SPEED_SHIFT, BEMFOBS_CFG_ADVANCE_DEG,
    /* ljI_q15, ljE, ljF [mOhm]  */ 0, 0, 0,
    /* iSat, vdcMax, rpmEMax     */ 20000, 30000, 60000
};

/* Precomputed Fritsch-Carlson PCHIP residual advance LUT indexed by electrical
 * speed (4200..23100 eRPM = 70..385 Hz_e, step 700 eRPM, 0.1 deg units).
 * With fixed pipeline latency (+81.25 us = +1.30 Ts) moved into BEMFOBS_CFG_ZCCOMP_Q15
 * (+26214 vs -16384), the residual collapses to a nearly flat 3.9..5.3 deg band
 * while reproducing the exact 6.0..15.7 deg total advance on the 7pp bench motor. */
const uint16_t BemfObs_AdvLut_x10[BEMFOBS_ADV_LUT_LEN] =
{
    /*  4200.. 7000 eRPM ( 70..117 Hz_e) */ 40U, 49U, 53U, 52U, 51U,
    /*  7700..10500 eRPM (128..175 Hz_e) */ 49U, 46U, 42U, 40U, 39U,
    /* 11200..14000 eRPM (187..233 Hz_e) */ 40U, 43U, 47U, 50U, 52U,
    /* 14700..17500 eRPM (245..292 Hz_e) */ 52U, 51U, 50U, 50U, 49U,
    /* 18200..21000 eRPM (303..350 Hz_e) */ 48U, 48U, 48U, 48U, 48U,
    /* 21700..23100 eRPM (362..385 Hz_e) */ 47U, 46U, 44U
};
