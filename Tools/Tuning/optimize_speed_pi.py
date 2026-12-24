#!/usr/bin/env python3
"""
Offline Q15 Speed PI Gain Optimizer for BldcMtrDrv (RA4M1 Bench Motor).

Simulates the bit-exact integer Q15 PI controller (App/SpeedController.c)
coupled with the identified RA4M1 7-pole-pair bench motor plant:
  - R_pp = 2.20 Ohm (2 * 1.10 Ohm), L_pp = 1.10 mH (2 * 550 uH)
  - Ke = Kt = 0.0465 V/(rad/s) (~4.87 mV/RPM from bench Live Watch data)
  - Vbus = 18.5 V, Ts = 5 ms (200 Hz PI), BemfObs 4-sector speed-IIR lag
  - Low-RPM cycle-by-cycle current limit (1.5 A <= 1000 RPM -> 8 A @ 2500 RPM)
  - Speed reference ramp limiter (+5000 RPM/s up, -1000/-600 RPM/s down)

Searches (Kp_q15, Ki_ts_q15) across multiple rotor inertias and step scenarios
(0->500, 0->700, 600->3000, 3000->600, 1000->500 RPM) to achieve ~2x faster
settling than baseline (Kp=32768, Ki_ts=573) with <1.5% overshoot and zero
duty dips below BemfObs dutyMin=50.
"""

import math
from dataclasses import dataclass
from typing import List, Tuple

# Exact constants from App/SpeedController_Cfg.h & CMakeLists.txt (RA4M1)
SPEEDCTRL_MAX_RPM = 8000
SPEEDCTRL_DUTY_MIN = 0
SPEEDCTRL_DUTY_MAX = 1000
SPEEDCTRL_RUN_DUTY_MIN = 20
SPEEDCTRL_START_DUTY_MIN = 160
SPEEDCTRL_START_DUTY_MAX = 250
TS_S = 0.005  # 5 ms

RAMP_UP_STEP = 25   # +5000 RPM/s
RAMP_DN_HI = 5      # -1000 RPM/s (> 1500 RPM)
RAMP_DN_LO = 3      # -600 RPM/s  (<= 1500 RPM)
RAMP_LO_THRESH = 1500

# Identified RA4M1 bench motor parameters
R_PP = 2.20          # Ohm
KE = 0.0465          # V / (rad/s)
KT = 0.0465          # N*m / A
VBUS = 18.5          # V
POLE_PAIRS = 7
B_DAMP = 8.0e-6      # N*m*s/rad (~50 mA no-load)
T_FRIC = 0.0012      # N*m Coulomb friction (~25 mA no-load)


def trunc_div(a: int, b: int) -> int:
    """C99 integer division (truncation toward zero)."""
    return int(a / b)


def sc_q15_mul(a: int, b: int) -> int:
    return trunc_div(a * b, 32768)


def sc_rpm_err_to_q15(err_rpm: int) -> int:
    return trunc_div(err_rpm * 32768, SPEEDCTRL_MAX_RPM)


def sc_duty_to_q15(duty_pm: int) -> int:
    return trunc_div(duty_pm * 32768, SPEEDCTRL_DUTY_MAX)


def sc_q15_to_duty(u_q15: int) -> int:
    if u_q15 <= 0:
        return 0
    if u_q15 >= 32768:
        return SPEEDCTRL_DUTY_MAX
    return trunc_div(u_q15 * SPEEDCTRL_DUTY_MAX + 16384, 32768)


@dataclass
class SimMetrics:
    settle_ms: float
    overshoot_pct: float
    min_duty: int
    peak_i_low_rpm: float
    itae: float


def simulate_step(
    kp_q15: int,
    ki_ts_q15: int,
    start_rpm: float,
    target_rpm: int,
    inertia_kgm2: float,
    from_startup: bool = False,
    duration_s: float = 4.0,
    b_q15: int = 32768,
    smart_preload: bool = False,
) -> SimMetrics:
    """Simulate bit-exact Q15 PI (1-DOF or 2-DOF) + RA4M1 bench motor plant."""
    w_m = start_rpm * (2.0 * math.pi / 60.0)
    meas_rpm_f = start_rpm

    if from_startup:
        w_m = 350.0 * (2.0 * math.pi / 60.0)
        meas_rpm_f = 350.0
        if smart_preload:
            # Match bench motor Ke (~0.25 permille/RPM) capped to [90..250]
            ff_duty = max(90, min(SPEEDCTRL_START_DUTY_MAX, trunc_div(target_rpm, 4)))
        else:
            ff_duty = max(SPEEDCTRL_START_DUTY_MIN,
                          min(SPEEDCTRL_START_DUTY_MAX,
                              trunc_div(target_rpm * SPEEDCTRL_DUTY_MAX, SPEEDCTRL_MAX_RPM)))
        # Bumpless 2-DOF integrator preload: I = u_pre + Kp*(1-b)*y
        y0_q15 = sc_rpm_err_to_q15(int(round(meas_rpm_f)))
        p_off = sc_q15_mul(kp_q15, sc_q15_mul(32768 - b_q15, y0_q15))
        i_acc_q30 = (sc_duty_to_q15(ff_duty) + p_off) << 15
        ramped_ref = int(round(meas_rpm_f))
    else:
        e_ss = KE * w_m
        i_ss = (B_DAMP * w_m + T_FRIC) / KT
        u_ss = e_ss + R_PP * i_ss
        duty_ss = max(SPEEDCTRL_RUN_DUTY_MIN, min(1000, int(round(1000.0 * u_ss / VBUS))))
        y0_q15 = sc_rpm_err_to_q15(int(round(start_rpm)))
        p_off = sc_q15_mul(kp_q15, sc_q15_mul(32768 - b_q15, y0_q15))
        i_acc_q30 = (sc_duty_to_q15(duty_ss) + p_off) << 15
        ramped_ref = int(round(start_rpm))

    n_steps = int(duration_s / TS_S)
    u_min_q15 = sc_duty_to_q15(SPEEDCTRL_RUN_DUTY_MIN)
    u_max_q15 = sc_duty_to_q15(SPEEDCTRL_DUTY_MAX)

    max_rpm = start_rpm if not from_startup else 350.0
    min_rpm = max_rpm
    min_duty = 1000
    peak_i_low = 0.0
    itae = 0.0
    settle_ms = duration_s * 1000.0
    in_band_since = None

    step_up = target_rpm > (350.0 if from_startup else start_rpm)
    band = max(12.0, 0.02 * target_rpm)
    meas_prev = meas_rpm_f
    prng = 0x12345678

    for k in range(n_steps):
        t_s = k * TS_S
        # 1-sample (5 ms) pipeline delay + +/-12 RPM deterministic BemfObs jitter
        prng = (1103515245 * prng + 12345) & 0x7FFFFFFF
        jitter = ((prng >> 16) % 25) - 12
        meas_rpm = max(0, min(SPEEDCTRL_MAX_RPM, int(round(meas_prev)) + jitter))
        meas_prev = meas_rpm_f

        # Reference ramp (matches App/SpeedController.c)
        if target_rpm > ramped_ref:
            diff = target_rpm - ramped_ref
            ramped_ref += min(diff, RAMP_UP_STEP)
        elif target_rpm < ramped_ref:
            dn = RAMP_DN_LO if ramped_ref <= RAMP_LO_THRESH else RAMP_DN_HI
            diff = ramped_ref - target_rpm
            ramped_ref -= min(diff, dn)

        # Bit-exact Q15 PI step (2-DOF: P acts on b*r - y, I acts on r - y)
        err_rpm = ramped_ref - meas_rpm
        err_q15 = sc_rpm_err_to_q15(err_rpm)
        if b_q15 == 32768:
            p_err_q15 = err_q15
        else:
            ref_q15 = sc_rpm_err_to_q15(ramped_ref)
            meas_q15 = sc_rpm_err_to_q15(meas_rpm)
            p_err_q15 = sc_q15_mul(b_q15, ref_q15) - meas_q15
        p_term = sc_q15_mul(kp_q15, p_err_q15)
        delta_i = ki_ts_q15 * err_q15
        i_cand_q30 = i_acc_q30 + delta_i
        i_cand_q15 = i_cand_q30 >> 15
        u_unsat = p_term + i_cand_q15

        if u_unsat > u_max_q15:
            u_sat = u_max_q15
            if err_q15 < 0:
                i_acc_q30 = i_cand_q30
        elif u_unsat < u_min_q15:
            u_sat = u_min_q15
            if err_q15 > 0:
                i_acc_q30 = i_cand_q30
        else:
            u_sat = u_unsat
            i_acc_q30 = i_cand_q30

        duty_cmd = sc_q15_to_duty(u_sat)
        if duty_cmd < min_duty:
            min_duty = duty_cmd

        # Sub-step plant physics (0.5 ms substeps) + low-RPM current limit + BemfObs speed IIR
        sub_dt = 0.0005
        for _ in range(10):
            rpm_true = w_m * (60.0 / (2.0 * math.pi))
            # Scheduled current limit (1.5 A <= 1000 RPM -> 8 A @ 2500 RPM)
            if rpm_true <= 1000.0:
                ilim = 1.5
            elif rpm_true >= 2500.0:
                ilim = 8.0
            else:
                ilim = 1.5 + (8.0 - 1.5) * (rpm_true - 1000.0) / 1500.0

            v_app = (duty_cmd / 1000.0) * VBUS
            i_ph = (v_app - KE * w_m) / R_PP
            if i_ph > ilim:
                i_ph = ilim
            elif i_ph < -ilim:
                i_ph = -ilim

            if rpm_true <= 1000.0 and abs(i_ph) > peak_i_low:
                peak_i_low = abs(i_ph)

            t_em = KT * i_ph
            t_load = B_DAMP * w_m + (T_FRIC if w_m > 0.1 else 0.0)
            w_m = max(0.0, w_m + ((t_em - t_load) / inertia_kgm2) * sub_dt)

            # BemfObs speed IIR lag (speedShift=2 -> tau ~= 4 sectors)
            rpm_now = w_m * (60.0 / (2.0 * math.pi))
            sec_s = 60.0 / (6.0 * POLE_PAIRS * max(120.0, rpm_now))
            tau_obs = 4.0 * sec_s
            alpha_obs = min(1.0, sub_dt / (tau_obs + sub_dt))
            meas_rpm_f += alpha_obs * (rpm_now - meas_rpm_f)

        rpm_true = w_m * (60.0 / (2.0 * math.pi))
        if rpm_true > max_rpm:
            max_rpm = rpm_true
        if rpm_true < min_rpm:
            min_rpm = rpm_true

        abs_err = abs(target_rpm - rpm_true)
        itae += t_s * abs_err * TS_S

        if abs_err <= band:
            if in_band_since is None:
                in_band_since = t_s * 1000.0
        else:
            in_band_since = None

    if in_band_since is not None:
        settle_ms = in_band_since

    if step_up:
        overshoot_pct = max(0.0, (max_rpm - target_rpm) / max(1.0, target_rpm) * 100.0)
    else:
        overshoot_pct = max(0.0, (target_rpm - min_rpm) / max(1.0, target_rpm) * 100.0)

    return SimMetrics(settle_ms, overshoot_pct, min_duty, peak_i_low, itae)


def evaluate_gains(
    kp_q15: int,
    ki_ts_q15: int,
    b_q15: int = 32768,
    smart_preload: bool = False,
) -> Tuple[float, dict]:
    """Evaluate candidate gains across 5 scenarios x 3 inertia values."""
    scenarios = [
        ("0->500 (start)", 0.0, 500, True, 2.5),
        ("0->700 (start)", 0.0, 700, True, 2.5),
        ("600->3000", 600.0, 3000, False, 3.5),
        ("3000->600", 3000.0, 600, False, 5.0),
        ("1000->500", 1000.0, 500, False, 3.0),
    ]
    inertias = [1.5e-5, 3.0e-5, 6.0e-5]

    total_cost = 0.0
    max_os = 0.0
    min_duty_all = 1000
    avg_settle_start = []
    avg_settle_step = []
    per_scen = {}

    for name, s_rpm, t_rpm, is_start, dur in scenarios:
        s_list = []
        os_list = []
        md_list = []
        for J in inertias:
            m = simulate_step(kp_q15, ki_ts_q15, s_rpm, t_rpm, J, is_start, dur, b_q15, smart_preload)
            s_list.append(m.settle_ms)
            os_list.append(m.overshoot_pct)
            md_list.append(m.min_duty)

            cost = m.settle_ms + 0.3 * m.itae
            if m.overshoot_pct > 1.0:
                cost += 1200.0 * (m.overshoot_pct - 1.0) ** 2
            if m.overshoot_pct > 0.2:
                cost += 120.0 * (m.overshoot_pct - 0.2)
            if m.min_duty < 60:
                cost += 600.0 * (60 - m.min_duty)
            total_cost += cost

            max_os = max(max_os, m.overshoot_pct)
            min_duty_all = min(min_duty_all, m.min_duty)

        per_scen[name] = (sum(s_list) / len(s_list), max(os_list), min(md_list))
        if is_start:
            avg_settle_start.append(sum(s_list) / len(s_list))
        else:
            avg_settle_step.append(sum(s_list) / len(s_list))

    summary = {
        "cost": total_cost,
        "max_os_pct": max_os,
        "min_duty": min_duty_all,
        "avg_start_ms": sum(avg_settle_start) / len(avg_settle_start),
        "avg_step_ms": sum(avg_settle_step) / len(avg_settle_step),
        "per_scen": per_scen,
    }
    return total_cost, summary


def main() -> None:
    print("=== Baseline (Kp=32768 [1.00], Ki_ts=573 [3.50/s], 1-DOF) ===")
    _, base = evaluate_gains(32768, 573, 32768, False)
    print(f"  Avg start settle : {base['avg_start_ms']:.1f} ms")
    print(f"  Avg step settle  : {base['avg_step_ms']:.1f} ms")
    print(f"  Worst overshoot  : {base['max_os_pct']:.2f}% | Min duty: {base['min_duty']} pm")
    for k, v in base["per_scen"].items():
        print(f"    {k:16s}: settle={v[0]:6.1f} ms, max_OS={v[1]:5.2f}%, min_duty={v[2]:3d}")

    # Optimize 1-DOF PI with smart startup preload (zero API change, pure Kp/Ki)
    best_cost = 1e18
    best_pair = (32768, 573)
    best_sum = base

    for kp_f in [0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0]:
        for ki_s in [3.5, 4.5, 5.5, 6.5, 7.5, 8.5, 9.5, 11.0]:
            kp_q15 = int(round(kp_f * 32768))
            ki_q15 = int(round(ki_s * TS_S * 32768))
            c, s = evaluate_gains(kp_q15, ki_q15, 32768, True)
            if c < best_cost:
                best_cost = c
                best_pair = (kp_q15, ki_q15)
                best_sum = s

    kp_c, ki_c = best_pair
    for step_kp, step_ki in [(4096, 256), (1024, 64), (256, 16)]:
        improved = True
        while improved:
            improved = False
            for dkp in (-step_kp, 0, step_kp):
                for dki in (-step_ki, 0, step_ki):
                    if dkp == 0 and dki == 0:
                        continue
                    nk = max(8192, min(65536, kp_c + dkp))
                    ni = max(164, min(1966, ki_c + dki))
                    c, s = evaluate_gains(nk, ni, 32768, True)
                    if c < best_cost:
                        best_cost = c
                        kp_c, ki_c = nk, ni
                        best_sum = s
                        improved = True

    print("\n=== Optimized 1-DOF Zero-Overshoot Q15 PI + Smart Preload ===")
    print(f"  SPEEDCTRL_KP_Q15_DEFAULT    = {kp_c} (Kp = {kp_c / 32768.0:.3f})")
    print(f"  SPEEDCTRL_KI_TS_Q15_DEFAULT = {ki_c} (Ki = {ki_c / (32768.0 * TS_S):.2f} s^-1)")
    print(f"  Avg start settle : {best_sum['avg_start_ms']:.1f} ms "
          f"({base['avg_start_ms']/max(1.0, best_sum['avg_start_ms']):.2f}x faster)")
    print(f"  Avg step settle  : {best_sum['avg_step_ms']:.1f} ms "
          f"({base['avg_step_ms']/max(1.0, best_sum['avg_step_ms']):.2f}x faster)")
    print(f"  Worst overshoot  : {best_sum['max_os_pct']:.2f}% | Min duty: {best_sum['min_duty']} pm")
    for k, v in best_sum["per_scen"].items():
        print(f"    {k:16s}: settle={v[0]:6.1f} ms, max_OS={v[1]:5.2f}%, min_duty={v[2]:3d}")

    # Optimize 2-DOF PI (Kp, Ki, setpoint weight b in [0.0 .. 1.0])
    best2_cost = 1e18
    best2_triple = (kp_c, ki_c, 32768)
    best2_sum = best_sum

    for kp_f in [1.0, 1.3, 1.6, 1.9, 2.2]:
        for ki_s in [8.0, 10.0, 12.0, 14.0, 16.0]:
            for b_f in [0.0, 0.25, 0.45, 0.65, 0.85]:
                kp_q = int(round(kp_f * 32768))
                ki_q = int(round(ki_s * TS_S * 32768))
                b_q = int(round(b_f * 32768))
                c, s = evaluate_gains(kp_q, ki_q, b_q, True)
                if c < best2_cost:
                    best2_cost = c
                    best2_triple = (kp_q, ki_q, b_q)
                    best2_sum = s

    kp2, ki2, b2 = best2_triple
    for step_kp, step_ki, step_b in [(2048, 128, 2048), (512, 32, 512)]:
        improved = True
        while improved:
            improved = False
            for dkp in (-step_kp, 0, step_kp):
                for dki in (-step_ki, 0, step_ki):
                    for db in (-step_b, 0, step_b):
                        if dkp == 0 and dki == 0 and db == 0:
                            continue
                        nk = max(16384, min(81920, kp2 + dkp))
                        ni = max(328, min(2621, ki2 + dki))
                        nb = max(0, min(32768, b2 + db))
                        c, s = evaluate_gains(nk, ni, nb, True)
                        if c < best2_cost:
                            best2_cost = c
                            kp2, ki2, b2 = nk, ni, nb
                            best2_sum = s
                            improved = True

    print("\n=== Optimized 2-DOF Zero-Overshoot Q15 PI (Setpoint Weighting b) ===")
    print(f"  SPEEDCTRL_KP_Q15_DEFAULT    = {kp2} (Kp = {kp2 / 32768.0:.3f})")
    print(f"  SPEEDCTRL_KI_TS_Q15_DEFAULT = {ki2} (Ki = {ki2 / (32768.0 * TS_S):.2f} s^-1)")
    print(f"  SPEEDCTRL_B_Q15_DEFAULT     = {b2} (b  = {b2 / 32768.0:.3f})")
    print(f"  Avg start settle : {best2_sum['avg_start_ms']:.1f} ms "
          f"({base['avg_start_ms']/max(1.0, best2_sum['avg_start_ms']):.2f}x faster)")
    print(f"  Avg step settle  : {best2_sum['avg_step_ms']:.1f} ms "
          f"({base['avg_step_ms']/max(1.0, best2_sum['avg_step_ms']):.2f}x faster)")
    print(f"  Worst overshoot  : {best2_sum['max_os_pct']:.2f}% | Min duty: {best2_sum['min_duty']} pm")
    for k, v in best2_sum["per_scen"].items():
        print(f"    {k:16s}: settle={v[0]:6.1f} ms, max_OS={v[1]:5.2f}%, min_duty={v[2]:3d}")


if __name__ == "__main__":
    main()
