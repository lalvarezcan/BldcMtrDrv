/**
 * @file    Ports/host_sim/MotorPlant_Sim.c
 * @brief   Physical 6-MOSFET (NVMFWS2D9N04XM) inverter + Maxon EC-i 40 (339243)
 *          brushless DC motor model for closed-loop SIL host simulation.
 */

#include "MotorPlant_Sim.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define PLANT_PI        (3.14159265358979323846)
#define PLANT_TWO_PI    (6.28318530717958647692)
#define PLANT_DEG2RAD   (PLANT_PI / 180.0)
#define PLANT_RAD2DEG   (180.0 / PLANT_PI)

/* Normalize angle in degrees into [0, 360). */
static double WrapDeg360(double deg)
{
    double r = fmod(deg, 360.0);
    if (r < 0.0)
    {
        r += 360.0;
    }
    return r;
}

/**
 * Normalized trapezoidal Back-EMF waveform g(phi) in [-1.0, +1.0]:
 *   [  0, 120): +1.0
 *   [120, 180): linear ramp +1.0 -> -1.0 (zero-crossing at 150 deg)
 *   [180, 300): -1.0
 *   [300, 360): linear ramp -1.0 -> +1.0 (zero-crossing at 330 deg)
 */
static double TrapWave(double phi_deg)
{
    double p = WrapDeg360(phi_deg);
    if (p < 120.0)
    {
        return 1.0;
    }
    if (p < 180.0)
    {
        return 1.0 - ((p - 120.0) / 30.0);
    }
    if (p < 300.0)
    {
        return -1.0;
    }
    return -1.0 + ((p - 300.0) / 30.0);
}

/**
 * True physical stator magnetic field axis (electrical deg) for each 2-phase
 * conduction pair {hs_phase, ls_phase}.
 * Energizing sector k pulls the rotor to this equilibrium angle (f_pair = 0,
 * df_pair/dtheta < 0), and stepping +1 (forward) or -1 (reverse) immediately
 * applies 100% quadrature torque (f_pair = +1.0 or -1.0).
 */
static double StatorVectorDeg(int hs_phase, int ls_phase)
{
    if (hs_phase == 0 && ls_phase == 1) { return 120.0; } /* Sector 0: A+, B- */
    if (hs_phase == 0 && ls_phase == 2) { return 180.0; } /* Sector 1: A+, C- */
    if (hs_phase == 1 && ls_phase == 2) { return 240.0; } /* Sector 2: B+, C- */
    if (hs_phase == 1 && ls_phase == 0) { return 300.0; } /* Sector 3: B+, A- */
    if (hs_phase == 2 && ls_phase == 0) { return   0.0; } /* Sector 4: C+, A- */
    if (hs_phase == 2 && ls_phase == 1) { return  60.0; } /* Sector 5: C+, B- */
    return 0.0;
}

void MotorPlant_GetDefaultParams(MotorPlant_Params_t *p_out)
{
    if (p_out == NULL) { return; }

    /* Bus & shunt */
    p_out->vbus_V               = 18.0;     /* Nominal 18 V (range 13.5..24 V) */
    p_out->r_shunt_Ohm          = 0.010;    /* 10 mOhm shunt                   */
    p_out->pwm_freq_Hz          = 16000.0;  /* 16 kHz PWM carrier              */

    /* onsemi NVMFWS2D9N04XM MOSFET (40 V, 94 A, SO8FL) */
    p_out->mosfet_rds_on_Ohm    = 0.0027;   /* 2.7 mOhm typ @ Vgs = 10 V       */
    p_out->mosfet_vsd_V         = 0.84;     /* 0.84 V body diode drop          */
    p_out->mosfet_td_on_ns      = 13.1;     /* 13.1 ns turn-on delay           */
    p_out->mosfet_td_off_ns     = 19.8;     /* 19.8 ns turn-off delay          */
    p_out->mosfet_tf_ns         = 3.8;      /* 3.8 ns fall time                */
    p_out->vds_ov_thresh_V      = 0.80;     /* 800 mV TLE9563 VDS threshold    */

    /* Maxon EC-i 40 (P/N 339243, 18 V, 70 W, 7 pole pairs) */
    p_out->pole_pairs           = 7U;
    p_out->r_pp_Ohm             = 0.367;    /* 0.367 Ohm phase-to-phase        */
    p_out->l_pp_H               = 0.00018;  /* 0.18 mH phase-to-phase          */
    p_out->kt_Nm_per_A          = 0.0167;   /* 16.7 mNm/A                      */
    p_out->ke_V_per_rads        = 0.0167;   /* 572 rpm/V -> 0.0167 V/(rad/s)   */
    p_out->inertia_kgm2         = 2.42e-6;  /* 24.2 g*cm^2                     */
    p_out->damping_Nms          = 7.6e-6;   /* ~476 mA no-load @ 10000 rpm     */
    p_out->ipd_saliency         = 0.25;     /* 25% saturation inductance dip   */

    /* Comparator front-end */
    p_out->comp_phase_shift_deg = 0.0;      /* Configurable 0..30 deg lag      */
    p_out->comp_min_bemf_V      = 0.12;     /* Valid comparator threshold      */
}

void MotorPlant_Init(MotorPlant_t *p_plant,
                     const MotorPlant_Params_t *p_params,
                     double init_elec_deg)
{
    if (p_plant == NULL) { return; }
    memset(p_plant, 0, sizeof(*p_plant));

    if (p_params != NULL)
    {
        p_plant->params = *p_params;
    }
    else
    {
        MotorPlant_GetDefaultParams(&p_plant->params);
    }

    p_plant->theta_elec_deg = WrapDeg360(init_elec_deg);
    p_plant->theta_mech_rad = (p_plant->theta_elec_deg * PLANT_DEG2RAD) /
                              (double)p_plant->params.pole_pairs;
}

void MotorPlant_SetVbusV(MotorPlant_t *p_plant, double vbus_V)
{
    if (p_plant != NULL) { p_plant->params.vbus_V = vbus_V; }
}

void MotorPlant_SetLoadTorqueNm(MotorPlant_t *p_plant, double load_Nm)
{
    if (p_plant != NULL) { p_plant->torque_load_Nm = load_Nm; }
}

void MotorPlant_SetCompPhaseShiftDeg(MotorPlant_t *p_plant, double lag_deg)
{
    if (p_plant != NULL)
    {
        if (lag_deg < 0.0)  { lag_deg = 0.0; }
        if (lag_deg > 30.0) { lag_deg = 30.0; }
        p_plant->params.comp_phase_shift_deg = lag_deg;
    }
}

void MotorPlant_Step(MotorPlant_t *p_plant,
                     const Hal_HalfBridgeMode_t hb_mode[HAL_PWM_PHASE_COUNT],
                     const uint16_t duty_permille[HAL_PWM_PHASE_COUNT],
                     Hal_PwmMode_t pwm_mode,
                     uint32_t dead_time_ns,
                     uint8_t stage_en,
                     double dt_s)
{
    const MotorPlant_Params_t *p = &p_plant->params;
    double pwm_period_ns;
    double min_safe_dt_ns;
    double dt_loss_frac;
    double f_bemf[3];
    int    ph;
    int    pwm_ph  = -1;
    int    low_ph  = -1;
    int    flt_ph  = -1;
    int    active_count = 0;

    if ((p_plant == NULL) || (dt_s <= 0.0)) { return; }

    /* 1. Compute 6-MOSFET gate states, complementary inverted LS duty, and dead-time. */
    pwm_period_ns  = 1.0e9 / p->pwm_freq_Hz;
    min_safe_dt_ns = p->mosfet_td_off_ns + p->mosfet_tf_ns;
    dt_loss_frac   = ((double)dead_time_ns - (p->mosfet_td_off_ns - p->mosfet_td_on_ns)) /
                     pwm_period_ns;
    if (dt_loss_frac < 0.0) { dt_loss_frac = 0.0; }

    /* Latched hardware fault flags (cleared only on reset/explicit clear, matching TLE9563 DSOV). */
    for (ph = 0; ph < 3; ph++)
    {
        Hal_HalfBridgeMode_t m = (stage_en != 0U) ? hb_mode[ph] : HAL_HB_FLOAT;
        double d = (double)duty_permille[ph] / 1000.0;
        if (d > 1.0) { d = 1.0; }

        if ((m == HAL_HB_PWM) && (pwm_mode == HAL_PWM_MODE_6PWM) &&
            ((double)dead_time_ns < min_safe_dt_ns))
        {
            p_plant->inv.shoot_through_fault = 1U;
            p_plant->inv.vds_ov_fault        = 1U;
        }

        switch (m)
        {
            case HAL_HB_PWM:
                p_plant->inv.hs_on[ph]       = 1U;
                p_plant->inv.ls_on[ph]       = 1U;
                p_plant->inv.hs_eff_duty[ph] = (d > dt_loss_frac) ? (d - dt_loss_frac) : 0.0;
                p_plant->inv.ls_eff_duty[ph] = ((1.0 - d) > dt_loss_frac)
                                             ? ((1.0 - d) - dt_loss_frac) : 0.0;
                pwm_ph = ph;
                active_count++;
                break;

            case HAL_HB_LOW:
                p_plant->inv.hs_on[ph]       = 0U;
                p_plant->inv.ls_on[ph]       = 1U;
                p_plant->inv.hs_eff_duty[ph] = 0.0;
                p_plant->inv.ls_eff_duty[ph] = 1.0;
                low_ph = ph;
                active_count++;
                break;

            case HAL_HB_HIGH:
                p_plant->inv.hs_on[ph]       = 1U;
                p_plant->inv.ls_on[ph]       = 0U;
                p_plant->inv.hs_eff_duty[ph] = 1.0;
                p_plant->inv.ls_eff_duty[ph] = 0.0;
                pwm_ph = ph;
                active_count++;
                break;

            case HAL_HB_FLOAT:
            default:
                p_plant->inv.hs_on[ph]       = 0U;
                p_plant->inv.ls_on[ph]       = 0U;
                p_plant->inv.hs_eff_duty[ph] = 0.0;
                p_plant->inv.ls_eff_duty[ph] = 0.0;
                flt_ph = ph;
                break;
        }
    }

    /* 2. Trapezoidal Back-EMF waveforms at current rotor electrical angle. */
    f_bemf[0] = TrapWave(p_plant->theta_elec_deg);
    f_bemf[1] = TrapWave(p_plant->theta_elec_deg - 120.0);
    f_bemf[2] = TrapWave(p_plant->theta_elec_deg - 240.0);
    for (ph = 0; ph < 3; ph++)
    {
        p_plant->bemf_V[ph] = p->ke_V_per_rads * p_plant->omega_mech_rads * f_bemf[ph];
    }

    /* 3. Solve inverter + stator electrical dynamics. */
    if ((stage_en != 0U) && (active_count == 2) && (pwm_ph >= 0) && (low_ph >= 0))
    {
        /* Standard 6-step trapezoidal conduction: 1 PWM leg, 1 GND leg, 1 FLOAT leg. */
        double i_bus = p_plant->i_phase_A[pwm_ph];
        double sign_i = (i_bus > 0.01) ? 1.0 : ((i_bus < -0.01) ? -1.0 : 0.0);
        double v_hs_leg = (p_plant->inv.hs_eff_duty[pwm_ph] * p->vbus_V) -
                          (sign_i * dt_loss_frac * (p->vbus_V + 2.0 * p->mosfet_vsd_V)) -
                          (i_bus * p->mosfet_rds_on_Ohm);
        double v_ls_leg = i_bus * (p->mosfet_rds_on_Ohm + p->r_shunt_Ohm);
        double v_app    = v_hs_leg - v_ls_leg;

        /* Effective Back-EMF across conducting pair */
        double f_pair = 0.5 * (f_bemf[pwm_ph] - f_bemf[low_ph]);
        double e_pp   = p->ke_V_per_rads * p_plant->omega_mech_rads * f_pair;

        /* Saturation-dependent inductance for realistic IPD (State 1) */
        double vec_deg   = StatorVectorDeg(pwm_ph, low_ph);
        double angle_rad = (p_plant->theta_elec_deg - vec_deg) * PLANT_DEG2RAD;
        double l_eff     = p->l_pp_H * (1.0 - p->ipd_saliency * cos(angle_rad));
        double r_total   = p->r_pp_Ohm + (2.0 * p->mosfet_rds_on_Ohm) + p->r_shunt_Ohm;

        /* Sub-step RL integration for numerical stability (tau = L/R ~ 0.48 ms) */
        double di = ((v_app - e_pp - r_total * i_bus) / l_eff) * dt_s;
        i_bus += di;

        p_plant->i_phase_A[pwm_ph] =  i_bus;
        p_plant->i_phase_A[low_ph] = -i_bus;
        if (flt_ph >= 0)
        {
            p_plant->i_phase_A[flt_ph] = 0.0;
        }
        p_plant->i_shunt_A = i_bus;

        p_plant->inv.v_leg_V[pwm_ph] = v_hs_leg;
        p_plant->inv.v_leg_V[low_ph] = v_ls_leg;
        if (flt_ph >= 0)
        {
            p_plant->inv.v_leg_V[flt_ph] = 0.5 * (v_hs_leg + v_ls_leg) + p_plant->bemf_V[flt_ph];
        }

        /* Pure Lorentz electromagnetic torque: naturally produces stable
         * alignment equilibrium at StatorVectorDeg (f_pair = 0, negative slope)
         * AND full quadrature torque (+Kt * I_bus) during 6-step rotation. */
        p_plant->torque_em_Nm = p->kt_Nm_per_A * i_bus * f_pair;
    }
    else if ((stage_en != 0U) && (active_count == 3))
    {
        /* 3-phase full bridge active (3-PWM FOC or active 3-phase braking). */
        double r_ph = 0.5 * p->r_pp_Ohm + p->mosfet_rds_on_Ohm;
        double l_ph = 0.5 * p->l_pp_H;
        double v_n  = 0.0;
        double i_sum_pos = 0.0;
        double t_em = 0.0;

        for (ph = 0; ph < 3; ph++)
        {
            p_plant->inv.v_leg_V[ph] = p_plant->inv.hs_eff_duty[ph] * p->vbus_V;
            v_n += (p_plant->inv.v_leg_V[ph] - p_plant->bemf_V[ph]);
        }
        v_n /= 3.0;

        for (ph = 0; ph < 3; ph++)
        {
            double di = ((p_plant->inv.v_leg_V[ph] - v_n - p_plant->bemf_V[ph] -
                          r_ph * p_plant->i_phase_A[ph]) / l_ph) * dt_s;
            p_plant->i_phase_A[ph] += di;
            if (p_plant->i_phase_A[ph] > 0.0) { i_sum_pos += p_plant->i_phase_A[ph]; }
            t_em += 0.5 * p->kt_Nm_per_A * f_bemf[ph] * p_plant->i_phase_A[ph];
        }
        p_plant->i_shunt_A    = i_sum_pos;
        p_plant->torque_em_Nm = t_em;
    }
    else
    {
        /* All phases floating / stage disabled: inductive current decays via body diodes. */
        double decay = exp(-(p->r_pp_Ohm / p->l_pp_H) * dt_s);
        for (ph = 0; ph < 3; ph++)
        {
            p_plant->i_phase_A[ph] *= decay;
            p_plant->inv.v_leg_V[ph] = 0.5 * p->vbus_V + p_plant->bemf_V[ph];
        }
        p_plant->i_shunt_A    = 0.0;
        p_plant->torque_em_Nm = 0.0;
    }

    /* Check MOSFET VDS overvoltage monitoring (Vds = |I| * Rds(on) > 800 mV). */
    for (ph = 0; ph < 3; ph++)
    {
        if ((fabs(p_plant->i_phase_A[ph]) * p->mosfet_rds_on_Ohm) > p->vds_ov_thresh_V)
        {
            p_plant->inv.vds_ov_fault = 1U;
        }
    }

    /* 4. Mechanical rotor dynamics (Maxon EC-i 40 inertia + viscous damping + resistive load). */
    {
        double t_load_mag = fabs(p_plant->torque_load_Nm);
        double omega_prev = p_plant->omega_mech_rads;
        double t_em       = p_plant->torque_em_Nm;
        double t_visc     = p->damping_Nms * omega_prev;

        if (fabs(omega_prev) < 1e-6)
        {
            /* At standstill: electromagnetic torque must exceed static load torque to move. */
            if (fabs(t_em) <= t_load_mag)
            {
                p_plant->omega_mech_rads = 0.0;
            }
            else
            {
                double t_net = t_em - ((t_em > 0.0) ? t_load_mag : -t_load_mag);
                p_plant->omega_mech_rads = (t_net / p->inertia_kgm2) * dt_s;
            }
        }
        else
        {
            /* Moving: resistive mechanical load/brake always opposes current rotation. */
            double t_resist   = (omega_prev > 0.0) ? t_load_mag : -t_load_mag;
            double t_net      = t_em - t_visc - t_resist;
            double omega_next = omega_prev + (t_net / p->inertia_kgm2) * dt_s;

            /* Prevent step overshoot across zero when static load holds the rotor stalled. */
            if ((((omega_prev > 0.0) && (omega_next <= 0.0)) ||
                 ((omega_prev < 0.0) && (omega_next >= 0.0))) &&
                (fabs(t_em) <= t_load_mag))
            {
                p_plant->omega_mech_rads = 0.0;
            }
            else
            {
                p_plant->omega_mech_rads = omega_next;
            }
        }

        p_plant->theta_mech_rad += p_plant->omega_mech_rads * dt_s;
        p_plant->theta_elec_deg  = WrapDeg360((p_plant->theta_mech_rad * (double)p->pole_pairs) *
                                              PLANT_RAD2DEG);
        p_plant->speed_rpm       = (p_plant->omega_mech_rads * 60.0) / PLANT_TWO_PI;
    }

    /* 5. 3-phase BEMF comparators (with configurable 0..30 deg lag) + XOR gate. */
    {
        double peak_bemf = fabs(p->ke_V_per_rads * p_plant->omega_mech_rads);
        p_plant->bemf_valid = (peak_bemf >= p->comp_min_bemf_V) ? 1U : 0U;

        if (p_plant->bemf_valid != 0U)
        {
            /* Physical BEMF e_ph = ke * omega * TrapWave(theta) reverses polarity
             * when omega < 0 (reverse rotation), so real comparators invert too. */
            double bemf_sign = (p_plant->omega_mech_rads >= 0.0) ? 1.0 : -1.0;
            double lag_deg   = bemf_sign * p->comp_phase_shift_deg;
            double th_c      = p_plant->theta_elec_deg - lag_deg;
            p_plant->comp_out[0] = ((bemf_sign * TrapWave(th_c)) >= 0.0) ? 1U : 0U;
            p_plant->comp_out[1] = ((bemf_sign * TrapWave(th_c - 120.0)) >= 0.0) ? 1U : 0U;
            p_plant->comp_out[2] = ((bemf_sign * TrapWave(th_c - 240.0)) >= 0.0) ? 1U : 0U;
            p_plant->comp_xor    = (uint8_t)((p_plant->comp_out[0] ^
                                              p_plant->comp_out[1] ^
                                              p_plant->comp_out[2]) & 0x01U);
        }
    }
}

uint16_t MotorPlant_GetAdcRawCurrent(const MotorPlant_t *p_plant,
                                     const Sense_Cal_t *p_cal)
{
    double v_out_mV;
    double raw;

    if ((p_plant == NULL) || (p_cal == NULL) || (p_cal->vadc_ref_mV <= 0))
    {
        return 0U;
    }

    /* Inverse of Sense_RawToCurrent_mA:
     *   v_diff_mV = (i_mA * scale_den) / scale_num
     *   v_out_mV  = v_diff_mV + vref_mV + vos_mV */
    v_out_mV = (((p_plant->i_shunt_A * 1000.0) * (double)p_cal->current_scale_den) /
                (double)p_cal->current_scale_num) +
               (double)p_cal->current_vref_mV +
               (double)p_cal->current_vos_mV;

    raw = (v_out_mV * (double)p_cal->adc_counts_max) / (double)p_cal->vadc_ref_mV;
    if (raw < 0.0) { raw = 0.0; }
    if (raw > (double)p_cal->adc_counts_max) { raw = (double)p_cal->adc_counts_max; }
    return (uint16_t)(raw + 0.5);
}

uint16_t MotorPlant_GetAdcRawVbus(const MotorPlant_t *p_plant,
                                  const Sense_Cal_t *p_cal)
{
    double v_adc_mV;
    double raw;

    if ((p_plant == NULL) || (p_cal == NULL) ||
        (p_cal->vadc_ref_mV <= 0) || (p_cal->vbus_div_num == 0U))
    {
        return 0U;
    }

    v_adc_mV = ((p_plant->params.vbus_V * 1000.0) * (double)p_cal->vbus_div_den) /
               (double)p_cal->vbus_div_num;
    raw = (v_adc_mV * (double)p_cal->adc_counts_max) / (double)p_cal->vadc_ref_mV;
    if (raw < 0.0) { raw = 0.0; }
    if (raw > (double)p_cal->adc_counts_max) { raw = (double)p_cal->adc_counts_max; }
    return (uint16_t)(raw + 0.5);
}
