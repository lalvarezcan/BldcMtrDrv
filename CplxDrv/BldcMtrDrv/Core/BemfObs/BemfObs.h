/**
 * @file    Core/BemfObs/BemfObs.h
 * @brief   Line-BEMF observer v2.0 with 3 states (i, e, f) for six-step
 *          (trapezoidal) BLDC drives with a single DC-link shunt.
 *          Pure 32-bit integer arithmetic, hardware-agnostic, reentrant
 *          (all runtime state lives in BemfObs_InstType).
 *
 * Model of the active pair (high phase minus low phase), R and L PER PHASE:
 *     u = 2R i + 2L di/dt + e,      e = A cos(d),  f = A sin(d)
 * where d is the rotor angle inside the sector frame (d = 0 at the floating-phase
 * zero crossing). Per PWM period:
 *     flow: x+ = Phi(w) x + Gamma u + b K(w) (i_dc - i_hat)
 *     jump: (e, f) rotated by -60 deg when the sector advances (+1 mod 6)
 *
 * Units: current in mA, voltage in mV, duty 0..1000, speed in ELECTRICAL rpm
 * (mechanical rpm * pole pairs), time in PWM periods (Q15 = 1/32768 period).
 */

#ifndef CORE_BEMFOBS_H
#define CORE_BEMFOBS_H

#include "BemfObs_Types.h"

#define BEMFOBS_SW_MAJOR_VERSION   (2U)
#define BEMFOBS_SW_MINOR_VERSION   (0U)

/* ---------------- validity modes (BemfObs_ConfigType.validMode) ---------------- */
#define BEMFOBS_VALID_FIXED   (0U)   /* fixed blanking after each commutation            */
#define BEMFOBS_VALID_VFL     (1U)   /* fixed blanking + floating terminal off the rails  */
#define BEMFOBS_VALID_LUT     (2U)   /* blanking from a calibrated table (no vFl needed)  */

/* ---------------- return codes of BemfObs_Init ---------------- */
#define BEMFOBS_E_OK          (0U)
#define BEMFOBS_E_PARAM_PTR   (1U)   /* NULL pointer                                    */
#define BEMFOBS_E_PARAM_CFG   (2U)   /* configuration out of the supported range        */

/** Blanking table (BEMFOBS_VALID_LUT). Axes are upper bounds of the intervals;
 *  above the last bound the last interval is used. Cells: samples to ignore (>= 1). */
typedef struct
{
    sint32 dEdges[BEMFOBS_LUT_ND];                          /* duty at the commutation, 0..1000 */
    sint32 ivEdges_mAV[BEMFOBS_LUT_NI];                     /* |i| / Vdc [mA/V]                 */
    uint8  highChange[BEMFOBS_LUT_ND][BEMFOBS_LUT_NI];      /* the high phase changed            */
    uint8  lowChange[BEMFOBS_LUT_ND][BEMFOBS_LUT_NI];       /* the low phase changed             */
} BemfObs_BlankLutType;

/** Run-time configuration (one const object per motor, see Cfg/BemfObs_Cfg.c). */
typedef struct
{
    /* motor, PER PHASE (divide line-to-line datasheet values by 2) */
    sint32 rPh_mOhm;          /* 1 .. 50000                                         */
    sint32 lPh_uH;            /* inductance, Ld = Lq; 50 <= L[uH]*fPwm/1000 <= 20000  */
    /* PWM and observer */
    sint32 fPwm_Hz;           /* calls to BemfObs_Step per second, 1000 .. 100000    */
    sint32 fObs_Hz;           /* triple pole of the error dynamics, <= fPwm/8       */
    sint32 fMinE_Hz;          /* lowest electrical frequency used for the gains      */
    uint16 dutyMin;           /* minimum duty (0..1000) for a valid sample           */
    /* sample validity */
    uint8  validMode;         /* BEMFOBS_VALID_FIXED / _VFL / _LUT                   */
    uint8  blankPeriods;      /* FIXED and VFL: samples ignored after commutating    */
    uint16 vflLo_permille;    /* VFL: floating terminal open if inside these limits  */
    uint16 vflHi_permille;
    const BemfObs_BlankLutType *blankLut;   /* LUT mode only, else NULL               */
    /* commutation table: the SAME one the driver uses (0 = A, 1 = B, 2 = C) */
    uint8  hiPhase[6];        /* phase connected to +Vdc in sector 0..5              */
    uint8  loPhase[6];        /* phase connected to GND  in sector 0..5              */
    uint8  sCmpInvert;        /* 0: sCmp = 1 while the floating-phase BEMF > 0       */
    /* zero crossing and speed */
    sint32 zcComp_q15;        /* ZC time correction [periods Q15], -16384 = -0.5     */
    uint8  speedShift;        /* speed IIR: w += (w_raw - w) >> speedShift (0..8)    */
    uint8  commAdvance_deg;   /* commDelay = (30 - advance) deg after the ZC (0..29) */
    /* jump gain (LMI design, bemfobs_portable/design/osc_lmi_design.py); 0 = off */
    sint32 ljI_q15;
    sint32 ljE_mOhm;
    sint32 ljF_mOhm;
    /* internal limits */
    sint32 iSat_mA;           /* measured current saturation, <= 60000               */
    sint32 vdcMax_mV;         /* bus voltage clamp, <= 120000                         */
    sint32 rpmEMax;           /* electrical rpm clamp, <= fPwm*15/4                   */
} BemfObs_ConfigType;

/** Instance: allocate one per motor; its fields are private to BemfObs.c. */
typedef struct
{
    const BemfObs_ConfigType *cfg;
    /* derived constants (Init) */
    sint32  A, A2, A3, xMin, z, k1, kRpm, kSpd;
    uint8   fl[6];
    boolean flRising[6];
    /* speed dependent (UpdateSpeed) */
    sint32  rpmLast, rotS, rotC, k2, k3, nSec;
    /* observer state, Q4 (1/16 mA, 1/16 mV) */
    sint32  iHat, eHat, fHat;
    uint8   obsSector, secPrev, blank, blankN;
    boolean resync;
    sint32  fPrev, errLast;
    /* demagnetization measurement (LUT calibration) */
    sint32  iSum, iCnt, iAvg, iPerV;
    uint8   demagCnt, commType;
    boolean demagDone;
    uint16  commDuty;
    /* zero crossings and speed estimate */
    sint32  tSinceZc_q15, zcPeriod_q15, speedEst;
    boolean zcInSector, zcChain;
    uint8   zcOkCount;
} BemfObs_InstType;

/** Per-step observer inputs (sampled once per PWM period at middle of ON time). */
typedef struct
{
    sint32 iDc_mA;     /* shunt current sampled at the middle of the ON time            */
    sint32 vDc_mV;     /* bus voltage                                                    */
    sint32 vFl_mV;     /* floating terminal voltage, same trigger (VFL mode / demag out) */
    sint32 speedRpm;   /* ELECTRICAL rpm used in Phi (commanded or estimated)            */
    uint16 duty;       /* 0..1000 APPLIED during the sampled period                      */
    uint8  sector;     /* 0..5    APPLIED during the sampled period                      */
} BemfObs_InType;

/** Per-step observer outputs (a priori estimates, virtual comparator, ZC & speed). */
typedef struct
{
    /* estimates (a priori: they describe the instant of this sample) */
    sint32 iHat_mA;      /* current of the active pair                                    */
    sint32 eHat_mV;      /* line BEMF of the active pair, A cos(d)                         */
    sint32 fHat_mV;      /* quadrature component, A sin(d)                                 */
    sint32 eFl_mV;       /* floating-phase BEMF = +/- f/sqrt(3)                            */
    sint32 ePh_mV[3];    /* phase BEMFs e_a, e_b, e_c (sinusoidal BEMF)                    */
    uint8  q;            /* 1 while fHat > 0 (rises at every zero crossing)                */
    uint8  sCmp;         /* virtual comparator: toggles at every ZC, never at commutation  */
    uint8  valid;        /* 1 if this sample corrected the observer (b_k)                  */
    /* zero crossing, speed and commutation */
    uint8  zcEvent;      /* 1 in the period in which fHat crossed from <= 0 to > 0         */
    sint32 zcAge_q15;    /* time from the crossing to this sample [periods Q15]            */
    sint32 zcPeriod_q15; /* last ZC-to-ZC interval (60 deg) [periods Q15], 0 = none yet    */
    sint32 speedEstRpm;  /* (pi/3)/dt_ZC through the IIR, electrical rpm, 0 = not valid    */
    uint8  zcOkCount;    /* consecutive sectors with a genuine ZC (saturates at 255)       */
    sint32 commDelay_q15;/* at zcEvent: time from this sample to ZC + (30 - adv) deg        */
    /* demagnetization measurement for the blanking LUT (needs a valid vFl_mV) */
    uint8  demagEvent;   /* 1 in the sample in which the floating terminal left the rail   */
    uint8  demagN;       /* samples with the floating terminal on a rail after commutating */
    uint8  commType;     /* 1 = the high phase changed, 0 = the low phase changed          */
    uint8  blankN;       /* blanking samples applied in this sector                        */
    sint32 iAvg_mA;      /* mean |i| (valid samples) of the previous sector                 */
    sint32 iPerV_mAV;    /* iAvg / Vdc [mA/V] (LUT axis)                                   */
    uint16 commDuty;     /* duty at the commutation (LUT axis)                             */
} BemfObs_OutType;

/**
 * @brief      Initialize a BemfObs instance with a runtime configuration.
 * @param[out] inst  Pointer to the observer instance handle.
 * @param[in]  cfg   Pointer to the constant motor/observer configuration.
 * @return     BEMFOBS_E_OK on success, BEMFOBS_E_PARAM_PTR on NULL pointer,
 *             or BEMFOBS_E_PARAM_CFG if any fixed-point range limit is violated.
 */
uint8 BemfObs_Init(BemfObs_InstType *inst, const BemfObs_ConfigType *cfg);

/**
 * @brief         Bumplessly update observer timing/gain coefficients when the
 *                master PWM carrier frequency changes at runtime (e.g., 16 <-> 20/24 kHz).
 *                Preserves (iHat, eHat, fHat), sector, and speed lock while rescaling
 *                PWM-period timers (tSinceZc_q15, zcPeriod_q15) proportionally.
 * @param[in,out] inst  Pointer to the initialized observer instance handle.
 * @param[in]     cfg   Pointer to the updated configuration (with new fPwm_Hz).
 * @return        BEMFOBS_E_OK on success, or error code if parameters are out of range.
 */
uint8 BemfObs_UpdatePwmFreq(BemfObs_InstType *inst, const BemfObs_ConfigType *cfg);

/**
 * @brief         Reset observer internal states and ZC/speed trackers to zero.
 * @param[in,out] inst  Pointer to the initialized observer instance handle.
 */
void  BemfObs_Reset(BemfObs_InstType *inst);

/**
 * @brief         Execute one PWM-period step of the 3-state BEMF observer.
 *                ISR-safe, deterministic, 32-bit integer arithmetic only.
 * @param[in,out] inst  Pointer to the initialized observer instance handle.
 * @param[in]     in    Pointer to the current sample inputs.
 * @param[out]    out   Pointer to the output estimates and virtual comparator state.
 */
void  BemfObs_Step(BemfObs_InstType *inst, const BemfObs_InType *in, BemfObs_OutType *out);

#endif /* CORE_BEMFOBS_H */
