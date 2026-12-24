/**
 * @file    Bsw/host_sim/MotorPlant_Sim.c
 * @brief   Physical 6-MOSFET (NVMFWS2D9N04XM) inverter + Maxon EC-i 40 (339243)
 *          brushless DC motor model for closed-loop SIL host simulation.
 */

#include "MotorPlant_Sim.h"
#include "Motor_Cfg.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define PLANT_PI        (3.14159265358979323846)
#define PLANT_TWO_PI    (6.28318530717958647692)
#define PLANT_DEG2RAD   (PLANT_PI / 180.0)
#define PLANT_RAD2DEG   (180.0 / PLANT_PI)

/**
 * @brief   Wrap an arbitrary angle in degrees into the canonical half-open
 *          interval [0.0, 360.0).
 * @param[in] deg  Input angle in degrees (positive, negative, or multi-turn).
 * @return  Equivalent angle normalized to [0.0, 360.0) degrees.
 */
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
 * @brief   Evaluate the normalized 120-degree flat-top trapezoidal Back-EMF
 *          shape function g(phi) in [-1.0, +1.0]:
 *            - [  0, 120): +1.0 flat top
 *            - [120, 180): linear ramp +1.0 -> -1.0 (zero-crossing at 150 deg)
 *            - [180, 300): -1.0 flat bottom
 *            - [300, 360): linear ramp -1.0 -> +1.0 (zero-crossing at 330 deg)
 * @param[in] phi_deg  Electrical phase angle in degrees.
 * @return  Dimensionless trapezoidal BEMF factor in [-1.0, +1.0].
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
        /* Falling linear transition: slope -2.0 / 60 deg = -1/30 per deg. */
        return 1.0 - ((p - 120.0) / 30.0);
    }
    if (p < 300.0)
    {
        return -1.0;
    }
    /* Rising linear transition: slope +2.0 / 60 deg = +1/30 per deg. */
    return -1.0 + ((p - 300.0) / 30.0);
}

/**
 * @brief   Map an active 2-phase conduction pair {hs_phase, ls_phase} to its
 *          stator magnetic field axis in electrical degrees.
 *          Energizing sector k pulls the rotor toward this equilibrium angle
 *          (where f_pair = 0 and df_pair/dtheta < 0), while stepping +1 (forward)
 *          or -1 (reverse) applies full quadrature torque (f_pair = +/-1.0).
 * @param[in] hs_phase  Index of the high-side energized phase (0=A, 1=B, 2=C).
 * @param[in] ls_phase  Index of the low-side return phase (0=A, 1=B, 2=C).
 * @return  Stator field axis in electrical degrees [0, 360), or 0.0 if invalid.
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

/**
 * @brief   Populate a MotorPlant_Params_t structure with datasheet defaults for
 *          the Maxon EC-i 40 (P/N 339243, 18 V, 70 W) and onsemi NVMFWS2D9N04XM
 *          6-MOSFET inverter stage.
 * @param[out] p_out  Destination parameter struct to fill. Ignored if NULL.
 */
void MotorPlant_GetDefaultParams(MotorPlant_Params_t *p_out)
{
    if (p_out == NULL) { return; }

    /* Bus & shunt */
    p_out->vbus_V               = 18.0;     /* Nominal 18 V (range 13.5..24 V) */
    p_out->r_shunt_Ohm          = 0.010;    /* 10 mOhm shunt                   */
    p_out->pwm_freq_Hz          = (double)MOTOR_CFG_PWM_FREQ_HZ; /* 16 / 20 / 24 kHz PWM carrier */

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

/**
 * @brief   Initialize the motor and 6-MOSFET inverter plant at standstill with
 *          optional custom parameters and starting rotor electrical angle.
 * @param[out] p_plant        Plant runtime state to zero-initialize. Ignored if NULL.
 * @param[in]  p_params       Optional custom parameter set; NULL applies datasheet defaults.
 * @param[in]  init_elec_deg  Initial electrical rotor angle in degrees.
 */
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

    /* Convert initial electrical angle into consistent mechanical shaft angle:
     * theta_mech = theta_elec / pole_pairs. */
    p_plant->theta_elec_deg = WrapDeg360(init_elec_deg);
    p_plant->theta_mech_rad = (p_plant->theta_elec_deg * PLANT_DEG2RAD) /
                              (double)p_plant->params.pole_pairs;
}

/**
 * @brief   Update the simulated DC-link bus voltage in volts.
 * @param[in,out] p_plant  Plant instance to update. Ignored if NULL.
 * @param[in]     vbus_V   New DC bus voltage in volts.
 */
void MotorPlant_SetVbusV(MotorPlant_t *p_plant, double vbus_V)
{
    if (p_plant != NULL) { p_plant->params.vbus_V = vbus_V; }
}

/**
 * @brief   Update the external resistive mechanical shaft load torque.
 * @param[in,out] p_plant  Plant instance to update. Ignored if NULL.
 * @param[in]     load_Nm  External resistive load torque magnitude in N*m.
 */
void MotorPlant_SetLoadTorqueNm(MotorPlant_t *p_plant, double load_Nm)
{
    if (p_plant != NULL) { p_plant->torque_load_Nm = load_Nm; }
}

/**
 * @brief   Set simulated BEMF comparator hardware phase lag in electrical degrees,
 *          clamped to the valid [0.0, 30.0] degree range.
 * @param[in,out] p_plant  Plant instance to update. Ignored if NULL.
 * @param[in]     lag_deg  Requested comparator lag in electrical degrees.
 */
void MotorPlant_SetCompPhaseShiftDeg(MotorPlant_t *p_plant, double lag_deg)
{
    if (p_plant != NULL)
    {
        if (lag_deg < 0.0)  { lag_deg = 0.0; }
        if (lag_deg > 30.0) { lag_deg = 30.0; }
        p_plant->params.comp_phase_shift_deg = lag_deg;
    }
}

/**
 * @brief   Advance the coupled 6-MOSFET inverter, 3-phase BLDC electrical R-L-Ke
 *          circuit, rigid-body rotor mechanics, and BEMF comparator front-end by dt_s.
 * @param[in,out] p_plant        Plant runtime state to integrate forward.
 * @param[in]     hb_mode        Half-bridge mode commanded per phase (A, B, C).
 * @param[in]     duty_permille  Commanded PWM duty in permille (0..1000) per phase.
 * @param[in]     pwm_mode       Inverter modulation mode (6-PWM complementary or 3-PWM).
 * @param[in]     dead_time_ns   Programmed break-before-make dead-time in nanoseconds.
 * @param[in]     stage_en       Non-zero when gate-driver power stage is enabled; 0 forces float.
 * @param[in]     dt_s           Forward-Euler integration time step in seconds.
 */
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

    /* 1. Compute 6-MOSFET gate states, complementary inverted LS duty, and dead-time.
     *    Minimum safe dead-time equals MOSFET turn-off delay plus fall time (td_off + tf).
     *    Effective duty loss per switching transition accounts for net switching asymmetry. */
    pwm_period_ns  = 1.0e9 / p->pwm_freq_Hz;
    min_safe_dt_ns = p->mosfet_td_off_ns + p->mosfet_tf_ns;
    dt_loss_frac   = ((double)dead_time_ns - (p->mosfet_td_off_ns - p->mosfet_td_on_ns)) /
                     pwm_period_ns;
    if (dt_loss_frac < 0.0) { dt_loss_frac = 0.0; }

    /* Latched hardware fault flags (cleared only on reset/explicit clear, matching TLE9563 DSOV). */
    for (ph = 0; ph < 3; ph++)
    {
        /* When the gate-driver stage is disabled, all half-bridges are forced Hi-Z (FLOAT). */
        Hal_HalfBridgeMode_t m = (stage_en != 0U) ? hb_mode[ph] : HAL_HB_FLOAT;
        double d = (double)duty_permille[ph] / 1000.0;
        if (d > 1.0) { d = 1.0; }

        /* Shoot-through check in 6-PWM complementary mode: if programmed dead-time is
         * shorter than MOSFET turn-off + fall time, HS and LS overlap and trip DSOV. */
        if ((m == HAL_HB_PWM) && (pwm_mode == HAL_PWM_MODE_6PWM) &&
            ((double)dead_time_ns < min_safe_dt_ns))
        {
            p_plant->inv.shoot_through_fault = 1U;
            p_plant->inv.vds_ov_fault        = 1U;
        }

        switch (m)
        {
            case HAL_HB_PWM:
                /* Complementary active-freewheeling leg: both HS and LS switch with
                 * break-before-make dead-time subtracted from each conduction window. */
                p_plant->inv.hs_on[ph]       = 1U;
                p_plant->inv.ls_on[ph]       = 1U;
                p_plant->inv.hs_eff_duty[ph] = (d > dt_loss_frac) ? (d - dt_loss_frac) : 0.0;
                p_plant->inv.ls_eff_duty[ph] = ((1.0 - d) > dt_loss_frac)
                                             ? ((1.0 - d) - dt_loss_frac) : 0.0;
                pwm_ph = ph;
                active_count++;
                break;

            case HAL_HB_LOW:
                /* Continuous low-side clamp to DC-link return (ground). */
                p_plant->inv.hs_on[ph]       = 0U;
                p_plant->inv.ls_on[ph]       = 1U;
                p_plant->inv.hs_eff_duty[ph] = 0.0;
                p_plant->inv.ls_eff_duty[ph] = 1.0;
                low_ph = ph;
                active_count++;
                break;

            case HAL_HB_HIGH:
                /* Continuous high-side clamp to VBUS (100% duty). */
                p_plant->inv.hs_on[ph]       = 1U;
                p_plant->inv.ls_on[ph]       = 0U;
                p_plant->inv.hs_eff_duty[ph] = 1.0;
                p_plant->inv.ls_eff_duty[ph] = 0.0;
                pwm_ph = ph;
                active_count++;
                break;

            case HAL_HB_FLOAT:
            default:
                /* Hi-Z unenergized phase used for sensorless BEMF zero-crossing sensing. */
                p_plant->inv.hs_on[ph]       = 0U;
                p_plant->inv.ls_on[ph]       = 0U;
                p_plant->inv.hs_eff_duty[ph] = 0.0;
                p_plant->inv.ls_eff_duty[ph] = 0.0;
                flt_ph = ph;
                break;
        }
    }

    /* 2. Trapezoidal Back-EMF waveforms at current rotor electrical angle (120 deg apart):
     *    e_k(theta, omega) = Ke * omega_mech * g(theta_elec - k * 120 deg). */
    f_bemf[0] = TrapWave(p_plant->theta_elec_deg);
    f_bemf[1] = TrapWave(p_plant->theta_elec_deg - 120.0);
    f_bemf[2] = TrapWave(p_plant->theta_elec_deg - 240.0);
    for (ph = 0; ph < 3; ph++)
    {
        p_plant->bemf_V[ph] = p->ke_V_per_rads * p_plant->omega_mech_rads * f_bemf[ph];
    }

    /* 3. Solve inverter + stator electrical dynamics (R-L-Ke phase ODE). */
    if ((stage_en != 0U) && (active_count == 2) && (pwm_ph >= 0) && (low_ph >= 0))
    {
        /* Standard 6-step trapezoidal conduction: 1 PWM leg, 1 GND leg, 1 FLOAT leg.
         * During dead-time, inductive current freewheels through the opposing body diode
         * (Vsd drop), creating a current-sign-dependent voltage distortion on the PWM leg. */
        double i_bus = p_plant->i_phase_A[pwm_ph];
        double sign_i = (i_bus > 0.01) ? 1.0 : ((i_bus < -0.01) ? -1.0 : 0.0);
        double v_hs_leg = (p_plant->inv.hs_eff_duty[pwm_ph] * p->vbus_V) -
                          (sign_i * dt_loss_frac * (p->vbus_V + 2.0 * p->mosfet_vsd_V)) -
                          (i_bus * p->mosfet_rds_on_Ohm);
        double v_ls_leg = i_bus * (p->mosfet_rds_on_Ohm + p->r_shunt_Ohm);
        double v_app    = v_hs_leg - v_ls_leg;

        /* Effective line-to-line Back-EMF across the conducting phase pair. */
        double f_pair = 0.5 * (f_bemf[pwm_ph] - f_bemf[low_ph]);
        double e_pp   = p->ke_V_per_rads * p_plant->omega_mech_rads * f_pair;

        /* Rotor-position-dependent magnetic saturation saliency for realistic IPD (State 1):
         * aligning the pulse with the rotor N-pole saturates stator iron and reduces L_eff. */
        double vec_deg   = StatorVectorDeg(pwm_ph, low_ph);
        double angle_rad = (p_plant->theta_elec_deg - vec_deg) * PLANT_DEG2RAD;
        double l_eff     = p->l_pp_H * (1.0 - p->ipd_saliency * cos(angle_rad));
        double r_total   = p->r_pp_Ohm + (2.0 * p->mosfet_rds_on_Ohm) + p->r_shunt_Ohm;

        /* Forward-Euler RL integration: L_eff * di/dt = v_app - e_pp - R_total * i_bus.
         * Small sub-steps (e.g. 5 us << tau = L/R ~ 0.48 ms) ensure numerical stability. */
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
            /* Floating phase terminal equals virtual star-point neutral plus phase BEMF. */
            p_plant->inv.v_leg_V[flt_ph] = 0.5 * (v_hs_leg + v_ls_leg) + p_plant->bemf_V[flt_ph];
        }

        /* Pure Lorentz electromagnetic torque: naturally produces stable
         * alignment equilibrium at StatorVectorDeg (f_pair = 0, negative slope)
         * AND full quadrature torque (+Kt * I_bus) during 6-step rotation. */
        p_plant->torque_em_Nm = p->kt_Nm_per_A * i_bus * f_pair;
    }
    else if ((stage_en != 0U) && (active_count == 3))
    {
        /* 3-phase full bridge active (3-PWM FOC or active 3-phase braking):
         * per-phase resistance/inductance are half the line-to-line values (Y-wound). */
        double r_ph = 0.5 * p->r_pp_Ohm + p->mosfet_rds_on_Ohm;
        double l_ph = 0.5 * p->l_pp_H;
        double v_n  = 0.0;
        double i_sum_pos = 0.0;
        double t_em = 0.0;

        /* Compute floating star-point neutral voltage v_n enforcing i_a + i_b + i_c = 0. */
        for (ph = 0; ph < 3; ph++)
        {
            p_plant->inv.v_leg_V[ph] = p_plant->inv.hs_eff_duty[ph] * p->vbus_V;
            v_n += (p_plant->inv.v_leg_V[ph] - p_plant->bemf_V[ph]);
        }
        v_n /= 3.0;

        /* Integrate each phase R-L-Ke equation and sum electromagnetic torque contributions. */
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
        /* All phases floating / stage disabled: inductive current decays exponentially
         * via MOSFET body-diode freewheeling paths with time constant tau = L_pp / R_pp. */
        double decay = exp(-(p->r_pp_Ohm / p->l_pp_H) * dt_s);
        for (ph = 0; ph < 3; ph++)
        {
            p_plant->i_phase_A[ph] *= decay;
            p_plant->inv.v_leg_V[ph] = 0.5 * p->vbus_V + p_plant->bemf_V[ph];
        }
        p_plant->i_shunt_A    = 0.0;
        p_plant->torque_em_Nm = 0.0;
    }

    /* Check MOSFET VDS overvoltage monitoring (Vds = |I| * Rds(on) > 800 mV, TLE9563 DSOV). */
    for (ph = 0; ph < 3; ph++)
    {
        if ((fabs(p_plant->i_phase_A[ph]) * p->mosfet_rds_on_Ohm) > p->vds_ov_thresh_V)
        {
            p_plant->inv.vds_ov_fault = 1U;
        }
    }

    /* 4. Mechanical rotor dynamics: J * d(omega)/dt = T_em - B * omega - T_load(sign(omega)). */
    {
        double t_load_mag = fabs(p_plant->torque_load_Nm);
        double omega_prev = p_plant->omega_mech_rads;
        double t_em       = p_plant->torque_em_Nm;
        double t_visc     = p->damping_Nms * omega_prev;

        if (fabs(omega_prev) < 1e-6)
        {
            /* At standstill: electromagnetic torque must exceed static load torque to break free. */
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
            /* Moving: resistive mechanical load/brake always opposes current rotation direction. */
            double t_resist   = (omega_prev > 0.0) ? t_load_mag : -t_load_mag;
            double t_net      = t_em - t_visc - t_resist;
            double omega_next = omega_prev + (t_net / p->inertia_kgm2) * dt_s;

            /* Prevent discrete-step overshoot across zero when static load holds the rotor stalled. */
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

        /* Integrate mechanical position and derive electrical angle and RPM. */
        p_plant->theta_mech_rad += p_plant->omega_mech_rads * dt_s;
        p_plant->theta_elec_deg  = WrapDeg360((p_plant->theta_mech_rad * (double)p->pole_pairs) *
                                              PLANT_RAD2DEG);
        p_plant->speed_rpm       = (p_plant->omega_mech_rads * 60.0) / PLANT_TWO_PI;
    }

    /* 5. 3-phase BEMF comparators (with configurable 0..30 deg RC/filter lag) + XOR gate. */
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

/**
 * @brief   Synthesize a 12-bit raw ADC count for the DC-link shunt current by
 *          inverting the firmware's Sense_RawToCurrent_mA() linear CSA model.
 * @param[in] p_plant  Plant instance providing instantaneous shunt current (A).
 * @param[in] p_cal    Firmware ADC and current-sense amplifier calibration data.
 * @return  Rounded, clamped raw ADC count in [0, adc_counts_max], or 0 on invalid input.
 */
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

/**
 * @brief   Synthesize a 12-bit raw ADC count for the DC-link bus voltage by
 *          inverting the firmware's Sense_Cal_t resistor divider ratio.
 * @param[in] p_plant  Plant instance providing current DC bus voltage (V).
 * @param[in] p_cal    Firmware ADC and VBUS voltage-divider calibration data.
 * @return  Rounded, clamped raw ADC count in [0, adc_counts_max], or 0 on invalid input.
 */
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

    /* Scale VBUS (mV) down through the hardware resistor divider (den / num). */
    v_adc_mV = ((p_plant->params.vbus_V * 1000.0) * (double)p_cal->vbus_div_den) /
               (double)p_cal->vbus_div_num;
    raw = (v_adc_mV * (double)p_cal->adc_counts_max) / (double)p_cal->vadc_ref_mV;
    if (raw < 0.0) { raw = 0.0; }
    if (raw > (double)p_cal->adc_counts_max) { raw = (double)p_cal->adc_counts_max; }
    return (uint16_t)(raw + 0.5);
}
