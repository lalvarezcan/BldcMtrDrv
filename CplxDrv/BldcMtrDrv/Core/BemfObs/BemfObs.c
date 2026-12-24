/**
 * @file    Core/BemfObs/BemfObs.c
 * @brief   Line-BEMF observer v2.0 with 3 states (i, e, f), non-salient motor
 *          (Ld = Lq), six-step, single DC-link shunt. Pure 32-bit integers,
 *          hardware-agnostic, reentrant.
 *
 * Discretization per PWM period Ts, with Z = L/Ts [mOhm], x = w Ts, A = alpha Ts:
 *   i+ = i + (u - 2R i - e)/(2Z)              + K1 err
 *   e+ = e - e(1-cos x) - f sin x             + K2 err
 *   f+ = f - f(1-cos x) + e sin x             + K3 err
 *   K1 = 3A - R/Z                 (constant)
 *   K2 = 2Z (x^2 - 3A^2)          (speed dependent)
 *   K3 = 2Z (A^3 - 3A x^2)/x      (speed dependent)
 *   err = i_measured - i_hat  (0 if the sample is not valid)
 * Error poles at (s + alpha)^3, alpha = 2 pi fObs. K3 = 0 when x = A*sqrt(3):
 * keep fObs away from sqrt(3) times the operating electrical frequency.
 * Jump at every commutation: (e, f) rotated by -60 deg (+ optional L_J gain).
 *
 * Internal formats: current and BEMF in Q4 (1/16 mA, 1/16 mV); A and x in Q15;
 * sin(x) and 1-cos(x) in Q20; times in Q15 PWM periods. Signed shifts and
 * divisions go through Shr()/DivS()/MulDivS(), which round toward zero portably
 * (no implementation-defined right shift of negative numbers).
 */

#include "BemfObs.h"

/* ---------------- constants ---------------- */
#define BO_TWO_PI_Q15     (205887)     /* 2*pi*2^15                                   */
#define BO_PI3_Q15        (34315)      /* pi/3*2^15                                   */
#define BO_SIN60_Q15      (28378)      /* sin(60 deg) in Q15                          */
#define BO_INV_SQRT3_Q15  (18919)      /* 1/sqrt(3) in Q15                            */
#define BO_ERR_SAT_Q4     (65536)      /* innovation clamp: 4 A                       */
#define BO_STATE_SAT_Q4   (2000000)    /* 125 V: |e|,|f| < 2^21 for MulQ20            */
#define BO_T_SAT_Q15      (1073741824) /* 2^30: clamp of the time since the last ZC   */
#define BO_ONE_Q15        (32768)

/* ---------------- arithmetic helpers ---------------- */
static sint32 Shr(sint32 x, uint8 n)
{
    sint32 r;
    if (x < 0)
    {
        r = -(sint32)(((uint32)(-x)) >> n);
    }
    else
    {
        r = (sint32)(((uint32)x) >> n);
    }
    return r;
}

static sint32 DivS(sint32 a, sint32 b)            /* b > 0, rounds toward zero */
{
    sint32 r;
    if (a < 0)
    {
        r = -((-a) / b);
    }
    else
    {
        r = a / b;
    }
    return r;
}

/* trunc(a*m/d) without the intermediate a*m: a = q d + r -> q m + trunc(r m / d).
 * Bit-identical to DivS(a*m, d) whenever a*m fits. Needs m >= 0, d > 0,
 * d*m < 2^31 and |q*m| < 2^31.                                                */
static sint32 MulDivS(sint32 a, sint32 m, sint32 d)
{
    sint32 q = DivS(a, d);
    sint32 r = a - q * d;
    return q * m + DivS(r * m, d);
}

static sint32 Sat(sint32 x, sint32 lo, sint32 hi)
{
    sint32 r = x;
    if (r < lo) { r = lo; }
    if (r > hi) { r = hi; }
    return r;
}

static sint32 AbsS(sint32 x)
{
    return (x < 0) ? -x : x;
}

/* a*b/2^15 without overflow for |a| < 2^29, |b| <= 2^16 */
static sint32 MulQ15(sint32 a, sint32 b)
{
    uint32 ua;
    uint32 ub;
    uint32 r;
    boolean neg = FALSE;
    if (a < 0) { ua = (uint32)(-a); neg = (boolean)!neg; } else { ua = (uint32)a; }
    if (b < 0) { ub = (uint32)(-b); neg = (boolean)!neg; } else { ub = (uint32)b; }
    r = ((ua >> 15) * ub) + (((ua & 0x7FFFU) * ub) >> 15);
    return (neg != FALSE) ? -(sint32)r : (sint32)r;
}

/* a*b/2^20 without overflow for |a| < 2^21, |b| < 2^20 */
static sint32 MulQ20(sint32 a, sint32 b)
{
    uint32 ua;
    uint32 ub;
    uint32 r;
    boolean neg = FALSE;
    if (a < 0) { ua = (uint32)(-a); neg = (boolean)!neg; } else { ua = (uint32)a; }
    if (b < 0) { ub = (uint32)(-b); neg = (boolean)!neg; } else { ub = (uint32)b; }
    r = (((ua >> 10) * ub) >> 10) + (((ua & 0x3FFU) * ub) >> 20);
    return (neg != FALSE) ? -(sint32)r : (sint32)r;
}

/* (e, f) rotated by -60 degrees (one sector forward) */
static void RotM60(BemfObs_InstType *o)
{
    sint32 e = o->eHat;
    sint32 f = o->fHat;
    o->eHat =  Shr(e, 1) + MulQ15(f, BO_SIN60_Q15);
    o->fHat = -MulQ15(e, BO_SIN60_Q15) + Shr(f, 1);
}

/* everything that depends on the speed: x = w*Ts, sin(x), 1-cos(x), K1, K2, K3.
 * Speed-adaptive bandwidth a = clamp(2.5 * x, a_min, o->A) keeps alpha > sqrt(3)*w
 * (K3 > 0, no K3 = 0 singularity across wide speed ranges) while preventing the
 * cubic K3 ~ A^3/x noise explosion at low RPM. */
static void UpdateSpeed(BemfObs_InstType *o, sint32 rpm)
{
    sint32 rp;
    sint32 xq20;
    sint32 x;
    sint32 x2;
    sint32 xx;
    sint32 x4;
    sint32 rOverZ;
    sint32 aMin;
    sint32 a;
    sint32 a2;
    sint32 a3;

    rp   = Sat(rpm, 0, o->cfg->rpmEMax);
    if (rp > (2147483647 / o->kRpm))
    {
        rp = 2147483647 / o->kRpm;
    }
    xq20 = Shr(rp * o->kRpm, 12);                          /* x = w*Ts in Q20 */
    if (xq20 < o->xMin * 32)
    {
        xq20 = o->xMin * 32;
    }
    x  = Shr(xq20, 5);                                     /* Q15 */
    x2 = Shr(x * x, 15);                                   /* x^2 in Q15 */

    /* sin(x) = x - x^3/6 + x^5/120 ; 1-cos(x) = x^2/2 - x^4/24 + x^6/720 (Q20) */
    xx      = MulQ20(xq20, xq20);
    x4      = MulQ20(xx, xx);
    o->rotS = xq20 - DivS(MulQ20(xx, xq20), 6) + DivS(MulQ20(x4, xq20), 120);
    o->rotC = Shr(xx, 1) - DivS(x4, 24) + DivS(MulQ20(x4, xx), 720);

    rOverZ  = DivS(o->cfg->rPh_mOhm * 32768, o->z);
    aMin    = DivS(o->A, 3);
    if ((3 * aMin) < (rOverZ + 3276))
    {
        aMin = DivS(rOverZ + 3276, 3);                     /* keep K1 >= 0.10 */
    }
    if (aMin > o->A)
    {
        aMin = o->A;
    }
    a  = Sat(Shr(5 * x, 1), aMin, o->A);                   /* 2.5 * x clamped to [aMin, A] */
    a2 = Shr(a * a, 15);
    a3 = Shr(a2 * a, 15);

    o->nSec = BO_PI3_Q15 / x;                              /* samples per sector */
    o->k1   = 3 * a - rOverZ;
    o->k2   = MulQ15(2 * o->z, x2 - 3 * a2);
    o->k3   = DivS(2 * o->z * (a3 - 3 * MulQ15(a, x2)), x);
    o->rpmLast = rpm;
}

#if (BEMFOBS_DEV_ERROR_DETECT == 1)
/* Range check of a configuration. The limits keep every intermediate product
 * inside 32 bits (see bemfobs_portable/PORTING.md, "Fixed-point ranges").     */
static boolean CfgOk(const BemfObs_ConfigType *c)
{
    boolean ok = TRUE;
    uint8 k;
    sint32 z;
    if ((c->fPwm_Hz < 1000) || (c->fPwm_Hz > 100000)) { ok = FALSE; }
    if ((c->rPh_mOhm < 1) || (c->rPh_mOhm > 50000)) { ok = FALSE; }
    if ((c->lPh_uH < 1) || (c->lPh_uH > 20000)) { ok = FALSE; }
    if (ok != FALSE)
    {
        z = (c->lPh_uH * c->fPwm_Hz) / 1000;              /* L/Ts [mOhm]               */
        if ((z < 50) || (z > 20000)) { ok = FALSE; }
        if ((c->rPh_mOhm * 4) > z) { ok = FALSE; }         /* R Ts / L <= 0.25 (Euler)  */
        /* x = w Ts <= pi/8 at rpmEMax (>= 2.7 samples per sector, keeps rpm*kRpm < 2^31) */
        if ((c->rpmEMax < 1) || ((c->rpmEMax * 4) > (c->fPwm_Hz * 15))) { ok = FALSE; }
        /* A = 2 pi fObs Ts <= pi/4 */
        if ((c->fObs_Hz < 1) || ((c->fObs_Hz * 8) > c->fPwm_Hz)) { ok = FALSE; }
    }
    if ((c->fMinE_Hz < 1) || (c->fMinE_Hz > c->fObs_Hz)) { ok = FALSE; }
    if ((c->iSat_mA < 100) || (c->iSat_mA > 60000)) { ok = FALSE; }
    if ((c->vdcMax_mV < 1000) || (c->vdcMax_mV > 120000)) { ok = FALSE; }
    if ((ok != FALSE) && (c->rPh_mOhm > (60000000 / c->iSat_mA))) { ok = FALSE; }   /* 2 R i fits */
    if (c->dutyMin > 1000U) { ok = FALSE; }
    if (c->validMode > BEMFOBS_VALID_LUT) { ok = FALSE; }
    if ((c->validMode == BEMFOBS_VALID_LUT) && (c->blankLut == NULL)) { ok = FALSE; }
    if ((c->vflLo_permille >= c->vflHi_permille) || (c->vflHi_permille > 1000U)) { ok = FALSE; }
    if ((c->zcComp_q15 < -32768) || (c->zcComp_q15 > 32768)) { ok = FALSE; }
    if (c->speedShift > 8U) { ok = FALSE; }
    if (c->commAdvance_deg > 29U) { ok = FALSE; }
    for (k = 0U; k < 6U; k++)
    {
        if ((c->hiPhase[k] > 2U) || (c->loPhase[k] > 2U) || (c->hiPhase[k] == c->loPhase[k])) { ok = FALSE; }
    }
    return ok;
}
#endif

/* ---------------- API ---------------- */
uint8 BemfObs_Init(BemfObs_InstType *inst, const BemfObs_ConfigType *cfg)
{
    uint8 k;
#if (BEMFOBS_DEV_ERROR_DETECT == 1)
    if ((inst == NULL) || (cfg == NULL))
    {
        return BEMFOBS_E_PARAM_PTR;
    }
    if (CfgOk(cfg) == FALSE)
    {
        inst->cfg = NULL;
        return BEMFOBS_E_PARAM_CFG;
    }
#endif
    inst->cfg  = cfg;
    inst->A    = (BO_TWO_PI_Q15 * cfg->fObs_Hz) / cfg->fPwm_Hz;
    inst->A2   = Shr(inst->A * inst->A, 15);
    inst->A3   = Shr(inst->A2 * inst->A, 15);
    inst->xMin = (BO_TWO_PI_Q15 * cfg->fMinE_Hz) / cfg->fPwm_Hz;
    inst->z    = (cfg->lPh_uH * cfg->fPwm_Hz) / 1000;                 /* uH*Hz/1000 = mOhm */
    inst->k1   = 3 * inst->A - DivS(cfg->rPh_mOhm * 32768, inst->z);
    inst->kRpm = (BO_TWO_PI_Q15 * 2048) / ((60 * cfg->fPwm_Hz) / 64);  /* rpm*kRpm/2^12 = x Q20 */
    inst->kSpd = 10 * cfg->fPwm_Hz * 256;                             /* rpm = kSpd/(dt_q15>>7) */
    for (k = 0U; k < 6U; k++)
    {
        inst->fl[k] = (uint8)(3U - cfg->hiPhase[k] - cfg->loPhase[k]);
    }
    /* the floating-phase BEMF rises if that phase becomes the high phase next */
    for (k = 0U; k < 6U; k++)
    {
        inst->flRising[k] = (boolean)(cfg->hiPhase[(k + 1U) % 6U] == inst->fl[k]);
    }
    BemfObs_Reset(inst);
    return BEMFOBS_E_OK;
}

uint8 BemfObs_UpdatePwmFreq(BemfObs_InstType *inst, const BemfObs_ConfigType *cfg)
{
    sint32 old_f;
    sint32 new_f;
    sint32 prev_rpm;

#if (BEMFOBS_DEV_ERROR_DETECT == 1)
    if ((inst == NULL) || (cfg == NULL))
    {
        return BEMFOBS_E_PARAM_PTR;
    }
    if (CfgOk(cfg) == FALSE)
    {
        return BEMFOBS_E_PARAM_CFG;
    }
#endif
    new_f    = cfg->fPwm_Hz;
    old_f    = (inst->kSpd > 0) ? (inst->kSpd / 2560) : new_f;
    prev_rpm = inst->rpmLast;

    inst->cfg  = cfg;
    inst->A    = (BO_TWO_PI_Q15 * cfg->fObs_Hz) / new_f;
    inst->A2   = Shr(inst->A * inst->A, 15);
    inst->A3   = Shr(inst->A2 * inst->A, 15);
    inst->xMin = (BO_TWO_PI_Q15 * cfg->fMinE_Hz) / new_f;
    inst->z    = (cfg->lPh_uH * new_f) / 1000;
    inst->k1   = 3 * inst->A - DivS(cfg->rPh_mOhm * 32768, inst->z);
    inst->kRpm = (BO_TWO_PI_Q15 * 2048) / ((60 * new_f) / 64);
    inst->kSpd = 10 * new_f * 256;

    if ((old_f > 0) && (old_f != new_f))
    {
        inst->tSinceZc_q15 = Sat(MulDivS(inst->tSinceZc_q15, new_f, old_f), 0, BO_T_SAT_Q15);
        inst->zcPeriod_q15 = Sat(MulDivS(inst->zcPeriod_q15, new_f, old_f), 0, BO_T_SAT_Q15);
        /* Blank the single fractional transition PWM period and resync iHat on
         * the first full period at new_f so (eHat, fHat) never see a current spike. */
        if (inst->blank < 1U)
        {
            inst->blank = 1U;
        }
        inst->resync = TRUE;
    }

    UpdateSpeed(inst, (prev_rpm > 0) ? prev_rpm : 0);
    return BEMFOBS_E_OK;
}

void BemfObs_Reset(BemfObs_InstType *inst)
{
#if (BEMFOBS_DEV_ERROR_DETECT == 1)
    if ((inst == NULL) || (inst->cfg == NULL))
    {
        return;
    }
#endif
    inst->iHat = 0; inst->eHat = 0; inst->fHat = 0;
    inst->obsSector = 0U; inst->secPrev = 0U;
    inst->blank = inst->cfg->blankPeriods; inst->blankN = inst->cfg->blankPeriods;
    inst->resync = TRUE; inst->fPrev = 0; inst->errLast = 0;
    inst->iSum = 0; inst->iCnt = 0; inst->iAvg = 0; inst->iPerV = 0;
    inst->demagCnt = 0U; inst->commType = 0U; inst->demagDone = TRUE; inst->commDuty = 0U;
    inst->tSinceZc_q15 = 0; inst->zcPeriod_q15 = 0; inst->speedEst = 0;
    inst->zcInSector = FALSE; inst->zcChain = FALSE; inst->zcOkCount = 0U;
    UpdateSpeed(inst, 0);
}

void BemfObs_Step(BemfObs_InstType *inst, const BemfObs_InType *in, BemfObs_OutType *out)
{
    const BemfObs_ConfigType *c;
    sint32  iMeas;
    sint32  errQ4;
    sint32  vnetQ4;
    sint32  iPri;
    sint32  ePri;
    sint32  fPri;
    sint32  eN;
    sint32  fN;
    sint32  vdc;
    uint8   k;
    uint8   sec;
    boolean valid;
    boolean flOpen;

#if (BEMFOBS_DEV_ERROR_DETECT == 1)
    if ((inst == NULL) || (in == NULL) || (out == NULL) || (inst->cfg == NULL))
    {
        return;
    }
#endif
    c   = inst->cfg;
    sec = (uint8)(in->sector % 6U);
    vdc = Sat(in->vDc_mV, 0, c->vdcMax_mV);

    /* 1) jump: the sector changed -> rotate (e, f) by -60 deg per sector advanced */
    if (sec != inst->obsSector)
    {
        k = (uint8)(((uint8)(sec + 6U) - inst->obsSector) % 6U);
        while (k > 0U)
        {
            RotM60(inst);
            k--;
        }
        /* jump gain: L_J times the last innovation of the old sector (0 = off) */
        inst->iHat += MulQ15(inst->errLast, c->ljI_q15);
        inst->eHat += DivS(c->ljE_mOhm * inst->errLast, 1000);
        inst->fHat += DivS(c->ljF_mOhm * inst->errLast, 1000);
        /* a sector without a genuine ZC breaks the chain of the speed estimate */
        if (inst->zcInSector == FALSE)
        {
            inst->zcChain   = FALSE;
            inst->zcOkCount = 0U;
        }
        inst->zcInSector = FALSE;
        /* data of this commutation (LUT axes and demagnetization measurement) */
        inst->commType = (uint8)((c->hiPhase[sec] != c->hiPhase[inst->obsSector]) ? 1U : 0U);
        inst->commDuty = in->duty;
        if (inst->iCnt > 0)
        {
            inst->iAvg = inst->iSum / inst->iCnt;
        }
        else
        {
            inst->iAvg = AbsS(Shr(inst->iHat, 4));
        }
        inst->iPerV = (inst->iAvg * 1000) / ((vdc > 1000) ? vdc : 1000);          /* mA/V */
        inst->iSum = 0; inst->iCnt = 0; inst->demagCnt = 0U; inst->demagDone = FALSE;
        if (c->validMode == BEMFOBS_VALID_LUT)
        {
            const BemfObs_BlankLutType *t = c->blankLut;
            uint8 jv = 0U;
            uint8 ji = 0U;
            uint8 nb;
            while ((jv < (uint8)(BEMFOBS_LUT_ND - 1)) && ((sint32)inst->commDuty > t->dEdges[jv])) { jv++; }
            while ((ji < (uint8)(BEMFOBS_LUT_NI - 1)) && (inst->iPerV > t->ivEdges_mAV[ji])) { ji++; }
            nb = (inst->commType != 0U) ? t->highChange[jv][ji] : t->lowChange[jv][ji];
            if ((sint32)nb > (inst->nSec / 2))                                     /* cap: half a sector */
            {
                nb = (uint8)(((inst->nSec / 2) < 255) ? (inst->nSec / 2) : 255);
            }
            inst->blankN = (uint8)((nb < 1U) ? 1U : nb);
        }
        else
        {
            inst->blankN = c->blankPeriods;
        }
        inst->obsSector = sec;
        inst->blank     = inst->blankN;
        inst->resync    = TRUE;
    }

    /* 2) valid sample: out of blanking, enough duty, floating terminal off the rails */
    flOpen = (boolean)(((in->vFl_mV * 1000) > ((sint32)c->vflLo_permille * vdc)) &&
                       ((in->vFl_mV * 1000) < ((sint32)c->vflHi_permille * vdc)));
    out->demagEvent = 0U;
    if (inst->demagDone == FALSE)
    {
        if (flOpen != FALSE)
        {
            inst->demagDone = TRUE;
            out->demagEvent = 1U;
        }
        else if (inst->demagCnt < 255U)
        {
            inst->demagCnt++;
        }
        else
        {
            inst->demagDone = TRUE;
        }
    }
    if (c->validMode != BEMFOBS_VALID_VFL)
    {
        flOpen = TRUE;                           /* validity does not use vFl */
    }
    valid = (boolean)((inst->blank == 0U) && (in->duty >= c->dutyMin) && (flOpen != FALSE));
    if (inst->blank > 0U)
    {
        inst->blank--;
    }
    iMeas = Sat(in->iDc_mA, -c->iSat_mA, c->iSat_mA);
    if ((valid != FALSE) && (inst->resync != FALSE))     /* first valid sample: resync */
    {
        inst->iHat   = iMeas * 16;
        inst->resync = FALSE;
    }
    if (valid != FALSE)
    {
        inst->iSum += AbsS(iMeas);
        inst->iCnt++;
    }

    /* 3) speed used in Phi: rotation and gains only when it changes */
    if (in->speedRpm != inst->rpmLast)
    {
        UpdateSpeed(inst, in->speedRpm);
    }

    /* 4) a priori estimate (outputs and zero crossing) */
    iPri = inst->iHat;
    ePri = inst->eHat;
    fPri = inst->fHat;

    /* 5) flow + correction */
    errQ4 = (valid != FALSE) ? Sat(iMeas * 16 - inst->iHat, -BO_ERR_SAT_Q4, BO_ERR_SAT_Q4) : 0;
    inst->errLast = Sat(errQ4, -32768, 32768);
    vnetQ4 = DivS((sint32)in->duty * vdc * 16, 1000)                         /*  D*Vdc */
           - DivS(2 * c->rPh_mOhm * inst->iHat, 1000)                        /* -2R i  */
           - inst->eHat;                                                     /* -e     */
    inst->iHat = inst->iHat + MulDivS(vnetQ4, 500, inst->z) + MulQ15(errQ4, inst->k1);
    eN = inst->eHat - MulQ20(inst->eHat, inst->rotC) - MulQ20(inst->fHat, inst->rotS)
       + MulDivS(errQ4, AbsS(inst->k2), 1000) * ((inst->k2 < 0) ? -1 : 1);
    fN = inst->fHat - MulQ20(inst->fHat, inst->rotC) + MulQ20(inst->eHat, inst->rotS)
       + MulDivS(errQ4, AbsS(inst->k3), 1000) * ((inst->k3 < 0) ? -1 : 1);
    inst->eHat = Sat(eN, -BO_STATE_SAT_Q4, BO_STATE_SAT_Q4);
    inst->fHat = Sat(fN, -BO_STATE_SAT_Q4, BO_STATE_SAT_Q4);
    inst->iHat = Sat(inst->iHat, -c->iSat_mA * 16, c->iSat_mA * 16);

    /* 6) zero crossing: a priori f from <= 0 to > 0 inside the same sector */
    out->zcEvent       = 0U;
    out->zcAge_q15     = 0;
    out->commDelay_q15 = 0;
    if (inst->tSinceZc_q15 < (BO_T_SAT_Q15 - BO_ONE_Q15))
    {
        inst->tSinceZc_q15 += BO_ONE_Q15;
    }
    /* Require at least one valid current-corrected sample in this sector (iCnt > 0)
     * so open-loop prediction at duty < dutyMin (valid == FALSE) can never emit
     * self-sustaining fake ZCs while the physical rotor is stopped. */
    if ((inst->fPrev <= 0) && (fPri > 0) && (sec == inst->secPrev) && (inst->iCnt > 0))
    {
        sint32 num = -inst->fPrev;
        sint32 den = fPri - inst->fPrev;
        sint32 age;
        sint32 dt;
        sint32 interval;
        while (den > 65535)
        {
            num = Shr(num, 1);
            den = Shr(den, 1);
        }
        age = BO_ONE_Q15 - DivS(num * 32768, (den > 0) ? den : 1) + c->zcComp_q15;
        out->zcEvent   = 1U;
        out->zcAge_q15 = age;
        /* speed: interval between two consecutive genuine crossings = 60 deg */
        dt = inst->tSinceZc_q15 - age;
        inst->tSinceZc_q15 = age;
        if ((inst->zcChain != FALSE) && (dt > 128))
        {
            sint32 raw = inst->kSpd / Shr(dt, 7);                     /* electrical rpm */
            inst->zcPeriod_q15 = dt;
            if (inst->speedEst > 0)
            {
                raw = Sat(raw, Shr(inst->speedEst, 1), inst->speedEst * 2);   /* plausibility */
                inst->speedEst += Shr(raw - inst->speedEst, c->speedShift);
            }
            else
            {
                inst->speedEst = raw;
            }
            if (inst->zcOkCount < 255U)
            {
                inst->zcOkCount++;
            }
        }
        inst->zcChain    = TRUE;
        inst->zcInSector = TRUE;
        /* commutation instant: ZC + (30 - advance) deg, with the filtered speed if
         * available, else with the speed used in Phi */
        {
            sint32 rpmC = (inst->speedEst > 0) ? inst->speedEst : Sat(in->speedRpm, 1, c->rpmEMax);
            interval = inst->kSpd / ((rpmC > 0) ? rpmC : 1);
            interval = (interval < (BO_T_SAT_Q15 >> 7)) ? (interval << 7) : BO_T_SAT_Q15;
            out->commDelay_q15 = MulDivS(interval, 30 - (sint32)c->commAdvance_deg, 60) - age;
        }
    }
    inst->fPrev   = fPri;
    inst->secPrev = sec;

    /* 7) outputs */
    out->iHat_mA      = Shr(iPri, 4);
    out->eHat_mV      = Shr(ePri, 4);
    out->fHat_mV      = Shr(fPri, 4);
    out->q            = (uint8)((fPri > 0) ? 1U : 0U);
    out->valid        = (uint8)valid;
    out->zcPeriod_q15 = inst->zcPeriod_q15;
    out->speedEstRpm  = (inst->zcOkCount > 0U) ? inst->speedEst : 0;
    out->zcOkCount    = inst->zcOkCount;
    out->demagN       = inst->demagCnt;
    out->commType     = inst->commType;
    out->blankN       = inst->blankN;
    out->iAvg_mA      = inst->iAvg;
    out->iPerV_mAV    = inst->iPerV;
    out->commDuty     = inst->commDuty;

    /* phases (sinusoidal BEMF, star without neutral):
     *   e_fl = +/- f/sqrt(3)  (+ if the floating BEMF rises in this sector)
     *   e_high = (e - e_fl)/2,  e_low = -(e + e_fl)/2   (they add up to zero)
     *   sCmp = 1 while e_fl > 0, like a comparator "terminal above V_n"
     *   (q rises at every ZC; the parity of the rising/falling sectors makes sCmp
     *    toggle at every ZC and never at a commutation)                          */
    {
        boolean flRising = inst->flRising[sec];
        sint32  eFl      = MulQ15(Shr(fPri, 4), BO_INV_SQRT3_Q15);
        sint32  eL       = Shr(ePri, 4);
        uint8   s;
        if (flRising == FALSE)
        {
            eFl = -eFl;
        }
        s = (flRising != FALSE) ? out->q : (uint8)(out->q ^ 1U);
        out->eFl_mV = eFl;
        out->sCmp   = (c->sCmpInvert != 0U) ? (uint8)(s ^ 1U) : s;
        out->ePh_mV[inst->fl[sec]]        = eFl;
        out->ePh_mV[c->hiPhase[sec]]      = Shr(eL - eFl, 1);
        out->ePh_mV[c->loPhase[sec]]      = -Shr(eL + eFl, 1);
    }
}
