"""Unit tests for src/fea/fault_transient.py (DEC-019)."""

from __future__ import annotations

import math

from src.fea.fault_transient import (
    evaluate_asc_braking_speed_curve,
    solve_2phase_ll_sc_transient,
    solve_3phase_asc_transient,
    solve_6phase_single_channel_sc_transient,
)


def test_3phase_asc_steady_limit_nonlinear_lut_and_cold_vs_hot() -> None:
    p = 4
    n_rpm = 20000.0
    omega_e = p * n_rpm * 2.0 * math.pi / 60.0
    r_hot = 0.025
    r_cold = 0.012
    ld, lq = 1.2e-4, 2.2e-4
    psi_f_hot = 0.068
    psi_f_cold = 0.074

    hot = solve_3phase_asc_transient(p, n_rpm, r_hot, ld, lq, psi_f_hot, i_d0_pk_a=-150.0, i_q0_pk_a=400.0, duration_s=0.12)
    cold = solve_3phase_asc_transient(p, n_rpm, r_cold, ld, lq, psi_f_cold, i_d0_pk_a=-150.0, i_q0_pk_a=400.0, duration_s=0.12)

    # Exact analytical steady-state ASC magnitude
    id_inf = -(omega_e**2 * lq * psi_f_hot) / (r_hot**2 + omega_e**2 * ld * lq)
    iq_inf = -(r_hot * omega_e * psi_f_hot) / (r_hot**2 + omega_e**2 * ld * lq)
    assert math.isclose(hot.i_ch_steady_pk_a, math.hypot(id_inf, iq_inf), rel_tol=1e-3)

    # Cold soak (lower Rs, higher Br) produces higher peak fault current and braking torque T_sc_pk
    assert cold.i_phase_pk_a > hot.i_phase_pk_a
    assert abs(cold.t_sc_pk_nm) > abs(hot.t_sc_pk_nm)
    assert cold.i2t_a2_s > hot.i2t_a2_s

    # Nonlinear saturating flux map shrinks effective Ld -> raises peak fault current
    def _sat_flux_map(id_a: float, iq_a: float) -> tuple[float, float]:
        sat = 1.0 / (1.0 + 1e-4 * abs(iq_a))
        return psi_f_hot + (0.85 * ld) * id_a, (lq * sat) * iq_a

    nl = solve_3phase_asc_transient(
        p, n_rpm, r_hot, ld, lq, psi_f_hot, i_d0_pk_a=-150.0, i_q0_pk_a=400.0, duration_s=0.04, flux_map_fn=_sat_flux_map
    )
    assert nl.i_phase_pk_a > hot.i_phase_pk_a


def test_2phase_ll_sc_and_6phase_single_channel_sc() -> None:
    ll_hot = solve_2phase_ll_sc_transient(4, 20000.0, 0.025, 1.2e-4, 2.2e-4, 0.068, duration_s=0.025, n_inception_angles=12)
    ll_cold = solve_2phase_ll_sc_transient(4, 20000.0, 0.012, 1.2e-4, 2.2e-4, 0.074, duration_s=0.025, n_inception_angles=12)
    assert ll_cold.i_sc_pk_a > ll_hot.i_sc_pk_a
    assert abs(ll_cold.t_sc_pk_nm) > abs(ll_hot.t_sc_pk_nm)
    assert ll_hot.i_d_min_pk_a < 0.0

    sc6_open = solve_6phase_single_channel_sc_transient(
        4, 20000.0, 0.02, 1.4e-4, 2.4e-4, 2.5e-5, 4.0e-5, 0.068, channel2_mode="open", duration_s=0.03
    )
    sc6_act = solve_6phase_single_channel_sc_transient(
        4,
        20000.0,
        0.02,
        1.4e-4,
        2.4e-4,
        2.5e-5,
        4.0e-5,
        0.068,
        channel2_mode="active_controlled",
        i_d2_pk_a=-120.0,
        i_q2_pk_a=350.0,
        duration_s=0.03,
    )
    assert sc6_open.i_phase_pk_a > 0.0 and sc6_open.v_ll_healthy_pk_v > 0.0
    assert abs(sc6_act.t_sc_pk_nm) > 0.0 and sc6_act.v_ll_healthy_pk_v == 0.0
    assert sc6_act.v_ll_healthy_induced_pk_v > 0.0


def test_p0_p1_nonlinear_ll_sc_i2t_and_low_speed_asc_brake_peak() -> None:
    # Verify nonlinear saturating flux map & pre-fault load raise 2-phase L-L SC peak current
    ld, lq, psi_f = 1.2e-4, 2.2e-4, 0.068
    lin = solve_2phase_ll_sc_transient(4, 20000.0, 0.025, ld, lq, psi_f, duration_s=0.015, n_inception_angles=6)

    def _sat_lut(id_a: float, iq_a: float) -> tuple[float, float]:
        sat = 1.0 / (1.0 + 1.5e-4 * math.hypot(id_a, iq_a))
        return psi_f + (ld * sat) * id_a, (lq * sat) * iq_a

    nl = solve_2phase_ll_sc_transient(
        4,
        20000.0,
        0.025,
        ld,
        lq,
        psi_f,
        duration_s=0.015,
        n_inception_angles=6,
        i_d0_pk_a=-150.0,
        i_q0_pk_a=400.0,
        flux_map_fn=_sat_lut,
    )
    assert nl.i_sc_pk_a > lin.i_sc_pk_a
    # Instantaneous I^2*t check (without the erroneous 0.5x factor): steady L-L I_pk ~ sqrt(3)*psi_f/(2*L)
    # Check 2-phase steady AC limit: at high speed i_sc_steady_pk = 2*psi_f / (sqrt(Ld*Lq)...) -> I^2*t > 0.075 * I_pk^2 * T
    assert nl.i2t_a2_s > 0.075 * (nl.i_sc_pk_a**2) * 0.015
    assert lin.i2t_a2_s > 0.075 * (lin.i_sc_pk_a**2) * 0.015

    # Low-speed ASC braking torque peak occurs well below N_max near omega_e ~ Rs/sqrt(Ld*Lq)
    asc_curve = evaluate_asc_braking_speed_curve(4, 0.025, ld, lq, psi_f, n_max_rpm=20000.0, num_phases=3)
    assert asc_curve.t_brake_peak_nm < 0.0
    assert 50.0 < asc_curve.speed_at_peak_brake_rpm < 3000.0

    # DEC-025: Delta L-L SC exceeds star L-L SC; 6-phase open healthy channel flags DC-bus diode rectification
    ll_delta = solve_2phase_ll_sc_transient(
        4, 20000.0, 0.025, ld, lq, psi_f, duration_s=0.015, n_inception_angles=6, winding_connection="delta"
    )
    assert ll_delta.i_sc_pk_a > 1.5 * lin.i_sc_pk_a

    sc6_rect = solve_6phase_single_channel_sc_transient(
        4, 20000.0, 0.02, 1.4e-4, 2.4e-4, 2.5e-5, 4.0e-5, 0.068,
        channel2_mode="open", duration_s=0.02, v_dc_clamp_v=800.0,
    )
    assert sc6_rect.channel2_diode_rectifying is True


def test_dec026_tier1_fault_transient_p0_fixes() -> None:
    # 1. Decaying subtransient damper state increases initial peak but converges to exact steady I_ch = psi_f / L_d
    p, n_rpm, r_s, ld, lq, psi_f = 4, 15000.0, 0.025, 1.2e-4, 2.2e-4, 0.070
    omega_e = p * n_rpm * 2.0 * math.pi / 60.0
    id_inf = -(omega_e**2 * lq * psi_f) / (r_s**2 + omega_e**2 * ld * lq)
    iq_inf = -(r_s * omega_e * psi_f) / (r_s**2 + omega_e**2 * ld * lq)
    ich_exact = math.hypot(id_inf, iq_inf)

    asc_nom = solve_3phase_asc_transient(p, n_rpm, r_s, ld, lq, psi_f, i_d0_pk_a=-150.0, i_q0_pk_a=250.0, duration_s=0.12)
    asc_damp = solve_3phase_asc_transient(
        p, n_rpm, r_s, ld, lq, psi_f, i_d0_pk_a=-150.0, i_q0_pk_a=250.0, duration_s=0.12,
        subtransient_ld_scale=0.5, tau_d_subtransient_s=0.004,
    )
    assert asc_damp.i_phase_pk_a > asc_nom.i_phase_pk_a
    assert math.isclose(asc_damp.i_ch_steady_pk_a, ich_exact, rel_tol=1e-2)

    # 2. High-frequency (2400 Hz) anti-aliased grid preserves negative braking T_sc_pk
    asc_hf = solve_3phase_asc_transient(
        6, 24000.0, 0.015, 1.2e-4, 2.2e-4, 0.070, i_d0_pk_a=-150.0, i_q0_pk_a=250.0, duration_s=0.05
    )
    assert asc_hf.t_sc_pk_nm < 0.0
    assert len(asc_hf.t_eval_s) >= 4000

    # 3. 6-phase single-set L-L SC torque equals 3-phase single-set torque (not 2x), and Delta KVL damping is 2/3 Rs
    ll_3ph = solve_2phase_ll_sc_transient(4, 10000.0, 0.015, 1.2e-4, 2.2e-4, 0.070, duration_s=0.03, winding_connection="delta", num_phases=3)
    ll_6ph = solve_2phase_ll_sc_transient(4, 10000.0, 0.015, 1.2e-4, 2.2e-4, 0.070, duration_s=0.03, winding_connection="delta", num_phases=6)
    assert math.isclose(ll_6ph.t_sc_pk_nm, ll_3ph.t_sc_pk_nm, rel_tol=1e-12)
    assert ll_3ph.i2t_a2_s > 0.0


def test_dec028_closure_asc_low_speed_peak() -> None:
    # EM3: Low-R_s high-speed motor has braking peak near ~51 RPM; geomspace + n_crit grid must capture it
    asc_lo = evaluate_asc_braking_speed_curve(
        6, 0.005, 1.5e-4, 2.5e-4, 0.070, n_max_rpm=25000.0, num_phases=3, n_points=100
    )
    assert asc_lo.t_brake_peak_nm < -150.0
    assert asc_lo.speed_at_peak_brake_rpm < 80.0
