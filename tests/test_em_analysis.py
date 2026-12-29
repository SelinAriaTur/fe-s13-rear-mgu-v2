"""Unit tests for Stage 6/7 EM analysis rigor helpers (DEC-014)."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from src.fea.em_analysis import (
    MU_0,
    analytical_eccentricity_ump_n,
    arkkio_torque_nm,
    axial_magnet_eddy_3d_audit,
    axial_magnet_eddy_3d_factor,
    check_bh_material_law,
    check_bh_saturation_extrapolation,
    check_core_loss_freq_extrapolation,
    check_d_axis_alignment,
    check_flux_map_reciprocity,
    check_torque_consistency,
    classical_eddy_coeff_kc,
    compute_stepping_plan,
    delta_circulating_current_arms,
    estimate_pwm_carrier_core_loss_w_kg,
    estimate_skew_axial_thrust_n,
    evaluate_cross_field_demag_margin,
    evaluate_demag_margin,
    evaluate_irreversible_recoil_drop,
    evaluate_skewed_slice_demag,
    fit_bertotti_coefficients,
    load_demag_curve_csv,
    maxwell_stress_ump_force_n,
    orthogonal_bertotti_loss_w_kg,
    plan_multi_temp_flux_maps,
    project_magnet_local_field,
    pwm_eddy_audit_plan,
    sector_boundary_condition,
    solve_lut_mtpa_fw_trajectory,
)
from src.materials.helpers import coercivity_at_temp, remanence_at_temp


def test_sector_boundary_and_d_axis_alignment() -> None:
    sym_ap, bc_ap = sector_boundary_condition(pole_pairs=4, num_slots=24)
    assert (sym_ap, bc_ap) == (8, "anti_periodic")

    sym_p, bc_p = sector_boundary_condition(pole_pairs=4, num_slots=12)
    assert (sym_p, bc_p) == (4, "periodic")

    assert check_d_axis_alignment(0.085, 0.0002) == []
    assert check_d_axis_alignment(-0.085, 0.0) != []
    assert check_d_axis_alignment(0.085, 0.005) != []


def test_stepping_plan_and_multi_slice_skew() -> None:
    plan = compute_stepping_plan(
        pole_pairs=4,
        num_slots=24,
        num_phases=3,
        sliding_band_nodes_full_circle=1440,
        axial_skew_steps=3,
        total_skew_angle_mech_deg=5.0,
    )
    assert plan.delta_theta_mech_deg == pytest.approx(0.5)
    assert plan.delta_theta_elec_deg == pytest.approx(2.0)
    assert plan.steps_per_slot_pitch >= 12.0
    assert plan.torque_lut_steps == 30
    assert plan.full_fft_steps == 180
    assert len(plan.skew_slice_offsets_mech_deg) == 3
    assert sum(plan.skew_slice_offsets_mech_deg) == pytest.approx(0.0)

    plan_6ph = compute_stepping_plan(4, 48, 6, 1440)
    assert plan_6ph.torque_lut_span_elec_deg == 30.0


def test_arkkio_torque_and_consistency() -> None:
    # Synthetic uniform air-gap shell r in [0.050, 0.051], Br=0.9 T, Bt=0.05 T, L=0.1 m
    r_in, r_out, r_mid, l_stk = 0.050, 0.051, 0.0505, 0.10
    area_ring = math.pi * (r_out**2 - r_in**2)
    t_ark = arkkio_torque_nm(
        stack_length_m=l_stk,
        r_in_m=r_in,
        r_out_m=r_out,
        elem_r_m=[r_mid],
        elem_br_t=[0.9],
        elem_bt_t=[0.05],
        elem_area_m2=[area_ring],
        sector_symmetry=1,
    )
    expected = (l_stk / (MU_0 * (r_out - r_in))) * r_mid * 0.9 * 0.05 * area_ring
    assert math.isclose(t_ark, expected, rel_tol=1e-12)
    assert check_torque_consistency(t_ark, t_ark * 1.003, rated_torque_nm=100.0) == []
    assert check_torque_consistency(t_ark, t_ark * 1.03, rated_torque_nm=100.0) != []


def test_demag_knee_margin_core_loss_and_pwm_eddy() -> None:
    margin_ok, need_recoil_ok = evaluate_demag_margin(700000.0, 820000.0)
    assert margin_ok > 14.0 and need_recoil_ok is False

    margin_low, need_recoil_low = evaluate_demag_margin(800000.0, 820000.0)
    assert margin_low < 5.0 and need_recoil_low is True

    # VACODUR 49: d=0.15 mm, rho=4.2e-7 Ohm*m, density=8120 kg/m^3 -> kc ~ 1.085e-5
    kc = classical_eddy_coeff_kc(0.00015, 4.2e-7, 8120.0)
    assert 1.0e-5 < kc < 1.2e-5
    assert check_core_loss_freq_extrapolation(900.0, 1000.0) == []
    assert check_core_loss_freq_extrapolation(2000.0, 1000.0) != []

    p_loss = orthogonal_bertotti_loss_w_kg(
        frequencies_hz=[1000.0],
        bx_peak_t=[1.0],
        by_peak_t=[0.5],
        k_h=0.01,
        k_c=kc,
        k_e=0.0005,
        build_factor=1.25,
    )
    assert p_loss > 0.0

    # Inconel 718 sleeve t=0.5 mm, rho=1.25e-6 Ohm*m at f_sw=24 kHz -> delta ~ 3.63 mm (< 0.5*delta false; 2 mm true)
    plan_thin = pwm_eddy_audit_plan(24000.0, 0.0005, 1.25e-6)
    assert plan_thin["audit_frequencies_hz"] == [24000.0, 48000.0]
    assert plan_thin["requires_reaction_field_eddy_solve"] is False
    plan_thick = pwm_eddy_audit_plan(24000.0, 0.0025, 1.25e-6)
    assert plan_thick["requires_reaction_field_eddy_solve"] is True


def test_delta_circulating_current() -> None:
    i0, p_circ = delta_circulating_current_arms(e3_rms_v=12.0, r_phase_ohm=0.01, l0_h=5e-5, f_e_hz=1000.0)
    z0_exp = math.hypot(0.01, 3.0 * 2.0 * math.pi * 1000.0 * 5e-5)
    assert math.isclose(i0, 12.0 / z0_exp, rel_tol=1e-12)
    assert math.isclose(p_circ, 3.0 * i0**2 * 0.01, rel_tol=1e-12)


def test_p1_em_deepening_helpers() -> None:
    # Single-layer winding must not split coils across sector boundary; eccentricity forces symmetry=1
    sym_sl, _ = sector_boundary_condition(pole_pairs=2, num_slots=12, double_layer=False)
    assert (12 // sym_sl) % 2 == 0
    assert sector_boundary_condition(4, 24, has_eccentricity=True) == (1, "periodic")

    # 3D axial segmentation eddy factor
    k3d = axial_magnet_eddy_3d_factor(0.004, 0.012)
    assert math.isclose(k3d, 0.1, rel_tol=1e-9)

    # B-H high-H saturation extrapolation guard
    warns, (_, b_ext) = check_bh_saturation_extrapolation([0.0, 1000.0, 8000.0], [0.0, 1.4, 1.65], 15000.0)
    assert len(warns) == 1 and math.isclose(b_ext, 1.65 + MU_0 * 7000.0, rel_tol=1e-12)

    # Bertotti NNLS fit anchored to physical kc
    kc = classical_eddy_coeff_kc(0.00015, 4.2e-7, 8120.0)
    freqs = [200.0, 400.0, 1000.0, 1000.0]
    bs = [1.0, 1.5, 1.0, 1.5]
    losses = [0.015 * f * (b**2) + kc * (f**2) * (b**2) + 0.0004 * (f**1.5) * (b**1.5) for f, b in zip(freqs, bs)]
    fit = fit_bertotti_coefficients(freqs, bs, losses, 0.00015, 4.2e-7, 8120.0)
    assert fit.rmse_w_kg < 1e-6 and math.isclose(fit.k_h, 0.015, rel_tol=1e-4)

    # Skin-effect attenuation reduces PWM core loss vs unattenuated f^2 extrapolation
    p_no_skin = orthogonal_bertotti_loss_w_kg([24000.0], [0.08], [0.0], fit.k_h, fit.k_c, fit.k_e)
    p_skin = orthogonal_bertotti_loss_w_kg(
        [24000.0], [0.08], [0.0], fit.k_h, fit.k_c, fit.k_e, lamination_thickness_m=0.00020, resistivity_ohm_m=4.5e-7
    )
    assert p_skin < p_no_skin

    # Ellipticity-weighted rotational & DC-bias core loss (Zhu-Ramsden: ~1.2-2.0x mid-flux, decays at B_sat)
    p_alt = orthogonal_bertotti_loss_w_kg([1000.0], [1.2], [0.0], fit.k_h, fit.k_c, fit.k_e, use_ellipticity_weighting=True)
    p_rot = orthogonal_bertotti_loss_w_kg([1000.0], [1.2], [1.2], fit.k_h, fit.k_c, fit.k_e, use_ellipticity_weighting=True)
    p_dc = orthogonal_bertotti_loss_w_kg([1000.0], [0.5], [0.0], fit.k_h, fit.k_c, fit.k_e, dc_bias_b_t=1.2)
    p_nodc = orthogonal_bertotti_loss_w_kg([1000.0], [0.5], [0.0], fit.k_h, fit.k_c, fit.k_e)
    assert 1.1 * p_alt < p_rot < 2.0 * p_alt and p_dc > p_nodc

    # Rotational hysteresis component collapses toward zero as B -> B_sat
    p_h_mid = orthogonal_bertotti_loss_w_kg([1000.0], [1.0], [1.0], fit.k_h, 0.0, 0.0, use_ellipticity_weighting=True, b_sat_t=2.0)
    p_h_sat = orthogonal_bertotti_loss_w_kg([1000.0], [2.0], [2.0], fit.k_h, 0.0, 0.0, use_ellipticity_weighting=True, b_sat_t=2.0)
    assert p_h_mid > 0.0 and p_h_sat < 1e-12

    # Cross-field demag (polycrystalline NdFeB > SmCo without unphysical 2.8x collapse) & multi-temp LUT trigger
    h_eff, margin, need_recoil = evaluate_cross_field_demag_margin(650000.0, 600000.0, 820000.0)
    assert math.isclose(h_eff, 800000.0) and margin < 5.0 and need_recoil is True
    h_nd_45, _, _ = evaluate_cross_field_demag_margin(500e3, 500e3, 1000e3, magnet_family="ndfeb")
    assert 1.15 * 500e3 < h_nd_45 < 1.50 * 500e3
    ndfeb_plan = plan_multi_temp_flux_maps(1.35, -0.11, -20.0, 100.0, 200.0)
    assert ndfeb_plan.requires_multi_temp_fea_resolve is True


def test_p0_p1_em_audit_fixes_and_helpers() -> None:
    # 1. MovingBand2D periodic 2-pole sector rule vs static anti-periodic
    assert sector_boundary_condition(4, 24, for_moving_band=True) == (4, "periodic")
    assert sector_boundary_condition(4, 24, for_moving_band=False) == (8, "anti_periodic")

    # 2. Rotationally invariant complex-phasor Bertotti loss: 45-deg alternating == 0-deg alternating
    kc = classical_eddy_coeff_kc(0.00015, 4.2e-7, 8120.0)
    p_0deg = orthogonal_bertotti_loss_w_kg(
        [1000.0], [1.2 + 0j], [0.0 + 0j], 0.015, kc, 0.0004, use_ellipticity_weighting=True
    )
    b45 = 1.2 / math.sqrt(2.0)
    p_45deg = orthogonal_bertotti_loss_w_kg(
        [1000.0], [b45 + 0j], [b45 + 0j], 0.015, kc, 0.0004, use_ellipticity_weighting=True
    )
    assert math.isclose(p_0deg, p_45deg, rel_tol=1e-9)

    # Compressive shrink-fit stress elevates hysteresis loss
    p_stress = orthogonal_bertotti_loss_w_kg(
        [1000.0],
        [1.2 + 0j],
        [0.0 + 0j],
        0.015,
        kc,
        0.0004,
        stator_compressive_stress_pa=80e6,
        stress_sensitivity_per_mpa=0.005,
    )
    assert p_stress > p_0deg

    # 3. Skin-attenuated + relative-weighted Bertotti fit over 50 Hz - 50 kHz
    kc_10 = classical_eddy_coeff_kc(0.00010, 8.2e-7, 7490.0)
    freqs_md = [50.0, 400.0, 5000.0, 20000.0, 50000.0]
    bs_md = [1.0, 1.0, 0.5, 0.2, 0.1]
    losses_md = [
        orthogonal_bertotti_loss_w_kg(
            [f],
            [b + 0j],
            [0.0 + 0j],
            0.012,
            kc_10,
            0.0005,
            lamination_thickness_m=0.00010,
            resistivity_ohm_m=8.2e-7,
            mu_r_effective=1000.0,
        )
        for f, b in zip(freqs_md, bs_md)
    ]
    fit_wt = fit_bertotti_coefficients(
        freqs_md,
        bs_md,
        losses_md,
        0.00010,
        8.2e-7,
        7490.0,
        use_relative_weighting=True,
        apply_skin_attenuation=True,
        mu_r_effective=1000.0,
    )
    assert fit_wt.max_rel_err_pct < 1e-4
    assert math.isclose(fit_wt.k_h, 0.012, rel_tol=1e-4)

    # 4. Material-aware cross-field demag & reaction-limited 3D eddy warning
    h_ndfeb, _, _ = evaluate_cross_field_demag_margin(600000.0, 600000.0, 900000.0, magnet_family="ndfeb")
    h_smco, _, _ = evaluate_cross_field_demag_margin(600000.0, 600000.0, 900000.0, magnet_family="smco")
    assert h_ndfeb > h_smco

    fac, react_lim, warn = axial_magnet_eddy_3d_audit(0.004, 0.012, 0.006, 9.0e-7, 24000.0)
    assert math.isclose(fac, 0.1, rel_tol=1e-9)
    assert react_lim is True and warn is not None

    # 5. Maxwell stress UMP, analytical UMP, skew axial thrust, recoil drop, skewed slice, PWM core loss
    thetas = [2.0 * math.pi * i / 36 for i in range(36)]
    brs = [0.9 * math.cos(4 * th) + 0.08 * math.cos(th) for th in thetas]  # slight eccentricity asymmetry
    bts = [0.1 * math.sin(4 * th) for th in thetas]
    areas = [1e-5] * 36
    _, _, f_ump = maxwell_stress_ump_force_n(0.14, 0.050, 0.051, thetas, brs, bts, areas)
    assert f_ump > 0.0
    assert analytical_eccentricity_ump_n(0.10, 0.14, 0.95, 0.002, 0.0002) > 0.0
    assert estimate_skew_axial_thrust_n(200.0, 0.10, 0.14, 5.0) > 0.0

    recoil_ok = evaluate_irreversible_recoil_drop([700e3, 830e3], [99e-6, 1e-6], 1.11, 820e3, 990e3)
    assert recoil_ok.passed is True and recoil_ok.open_circuit_flux_drop_pct < 1.0
    recoil_bad = evaluate_irreversible_recoil_drop([950e3, 950e3], [50e-6, 50e-6], 1.11, 820e3, 990e3)
    assert recoil_bad.passed is False

    worst_idx, worst_m, need_rec = evaluate_skewed_slice_demag([700e3, 750e3, 810e3], 820e3)
    assert worst_idx == 2 and worst_m < 2.0 and need_rec is True

    p_pwm_fe = estimate_pwm_carrier_core_loss_w_kg(
        800.0, 24000.0, 0.9, 1.5e-4, 8, 5e-4, kc, 0.00015, 4.2e-7, build_factor=1.25
    )
    assert p_pwm_fe > 0.0

    # 6. DEC-025 fixes: exact-divisor stepping plan, (1-eps^2)^(-3/2) UMP + recoil depth, H_D5/reversal recoil, reciprocity
    sp_6 = compute_stepping_plan(pole_pairs=4, num_slots=48, num_phases=6, sliding_band_nodes_full_circle=2400)
    assert math.isclose(sp_6.torque_lut_steps * sp_6.delta_theta_elec_deg, 30.0, rel_tol=1e-9)
    assert math.isclose(sp_6.full_fft_steps * sp_6.delta_theta_elec_deg, 360.0, rel_tol=1e-9)

    ump_spm_no_rec = analytical_eccentricity_ump_n(0.10, 0.14, 0.95, 0.002, 0.0005)
    ump_spm_with_rec = analytical_eccentricity_ump_n(0.10, 0.14, 0.95, 0.002, 0.0005, magnet_thickness_m=0.006)
    assert ump_spm_with_rec < 0.35 * ump_spm_no_rec

    rec_rev = evaluate_irreversible_recoil_drop([1100e3], [1e-4], 1.11, 820e3, 990e3, allow_polarity_reversal=True)
    assert rec_rev.worst_element_br_loss_pct > 100.0

    id_g = [-200.0, -100.0, 0.0]
    iq_g = [0.0, 100.0, 200.0]
    psi_d_sym = [[0.07 + 1.2e-4 * d - 1e-5 * q for q in iq_g] for d in id_g]
    psi_q_sym = [[-1e-5 * d + 2.0e-4 * q for q in iq_g] for d in id_g]
    assert check_flux_map_reciprocity(id_g, iq_g, psi_d_sym, psi_q_sym).passed is True
    psi_q_bad = [[5e-5 * d + 2.0e-4 * q for q in iq_g] for d in id_g]
    assert check_flux_map_reciprocity(id_g, iq_g, psi_d_sym, psi_q_bad).passed is False


def test_dec027_tier2_em_p1_upgrades() -> None:
    # 1. Non-negative Br(T) and HcJ(T) clamp at extreme NdFeB temperature
    assert remanence_at_temp(1.30, -0.5, 250.0) == 0.0
    assert coercivity_at_temp(1.6e6, -0.55, 250.0) == 0.0

    # 2. Exact nonlinear conservative coenergy map passes edge_order=2 reciprocity (< 1e-9%)
    id_nl = [-300.0 + 60.0 * i for i in range(6)]
    iq_nl = [0.0 + 60.0 * j for j in range(6)]
    psi_d_nl = [[0.07 + 1.2e-4 * d + 0.5 * (-5e-10) * d * (q**2) for q in iq_nl] for d in id_nl]
    psi_q_nl = [[2.0e-4 * q + 0.5 * (-5e-10) * (d**2) * q for q in iq_nl] for d in id_nl]
    rec_nl = check_flux_map_reciprocity(id_nl, iq_nl, psi_d_nl, psi_q_nl)
    assert rec_nl.passed is True and rec_nl.max_reciprocity_rel_err_pct < 1e-9

    # 3. Circular rotational core loss remains smooth near 2.0 T (Co-Fe b_sat_t=2.15)
    kc = classical_eddy_coeff_kc(0.00015, 4.2e-7, 8120.0)
    p_rot_2t = orthogonal_bertotti_loss_w_kg(
        [1000.0], [2.0 + 0j], [2.0j], 0.015, kc, 0.0, use_ellipticity_weighting=True
    )
    assert p_rot_2t > 0.0

    # 4. mechanical airgap guard on analytical_eccentricity_ump_n & B-H concavity guard
    with pytest.raises(ValueError, match="mechanical interference"):
        analytical_eccentricity_ump_n(0.10, 0.14, 0.95, 0.003, 0.0012, magnet_thickness_m=0.006, g_mech_m=0.001)
    warn_nc, _ = check_bh_saturation_extrapolation([0.0, 5000.0, 10000.0, 20000.0], [0.0, 1.80, 1.85, 1.98], 20000.0)
    assert any("Non-concave" in w for w in warn_nc)

    # 5. Local magnet field projection + LUT trajectory solver
    b_par, b_perp, h_opp, h_perp = project_magnet_local_field(0.5, 0.4, math.radians(30.0), 1.11, recoil_mu_r=1.05)
    assert math.isclose(math.hypot(b_par, b_perp), math.hypot(0.5, 0.4), rel_tol=1e-12)
    assert h_opp > 0.0 and abs(h_perp) > 0.0

    traj = solve_lut_mtpa_fw_trajectory(
        id_nl, iq_nl, psi_d_nl, psi_q_nl,
        speed_rpm=10000.0, target_torque_nm=120.0, v_ph_avail_pk_v=360.0, i_max_pk_a=300.0,
        r_phase_ohm=0.015, pole_pairs=4, num_phases=3,
    )
    assert traj.feasible is True and traj.torque_achieved_nm >= 118.0


def test_recoma35e_demag_csv_recoil_drop() -> None:
    """Real RECOMA 35E demag CSV resolves project-first and evaluates rounded knee recoil drop."""
    from src.materials.helpers import resolve_material_csv

    project_root = Path(__file__).resolve().parents[1]
    demag_csv = resolve_material_csv(project_root, "arnold_recoma35e_demag.csv")
    if demag_csv is None:
        pytest.skip(
            "arnold_recoma35e_demag.csv not locked in project data/materials/ "
            "(lock with python3 scripts/lock_materials.py add arnold_recoma_35e)"
        )
    h_g, j_g = load_demag_curve_csv(demag_csv, 200.0)
    assert len(h_g) > 10 and j_g[0] > 1.0
    rec_csv = evaluate_irreversible_recoil_drop(
        [700000.0], [1e-4], 1.11, 508500.0, 1005800.0, demag_csv_path=demag_csv, temp_c=200.0
    )
    assert 0.0 < rec_csv.worst_element_br_loss_pct < 12.0  # measured rounded knee (~3-8%, NOT 42%)


def test_n42eh_demag_csv_monotonic_recoil_and_truncation_guard() -> None:
    """Real N42EH demag CSV resolves project-first and enforces monotonic recoil + truncation guard."""
    from src.materials.helpers import resolve_material_csv

    project_root = Path(__file__).resolve().parents[1]
    n42_csv = resolve_material_csv(project_root, "arnold_n42eh_demag.csv")
    if n42_csv is None:
        pytest.skip(
            "arnold_n42eh_demag.csv not locked in project data/materials/ "
            "(lock with python3 scripts/lock_materials.py add arnold_n42eh)"
        )
    h_165, j_165 = load_demag_curve_csv(n42_csv, 165.0)
    import numpy as np

    assert float(np.interp(761000.0, h_165, j_165)) > 1.00
    assert float(np.interp(896000.0, h_165, j_165)) < 0.25

    r_1000 = evaluate_irreversible_recoil_drop(
        [1000e3], [1e-4], 1.057, 680e3, 761e3, demag_csv_path=n42_csv, temp_c=180.0
    )
    r_2000 = evaluate_irreversible_recoil_drop(
        [2000e3], [1e-4], 1.057, 680e3, 761e3, demag_csv_path=n42_csv, temp_c=180.0
    )
    r_5000 = evaluate_irreversible_recoil_drop(
        [5000e3], [1e-4], 1.057, 680e3, 761e3, demag_csv_path=n42_csv, temp_c=180.0
    )
    assert r_5000.worst_element_br_loss_pct >= r_2000.worst_element_br_loss_pct >= r_1000.worst_element_br_loss_pct > 75.0
    with pytest.raises(ValueError, match="exceeds truncated demag CSV"):
        evaluate_irreversible_recoil_drop(
            [2600e3], [1e-4], 1.306, 2000e3, 2500e3, demag_csv_path=n42_csv, temp_c=20.0
        )


def test_resolve_material_csv_prefers_project_and_fails_if_locked_missing(tmp_path: Path) -> None:
    """resolve_material_csv prefers project-local CSV and raises FileNotFoundError when locked CSV is missing."""
    import json
    from src.materials.helpers import resolve_material_csv

    mat_dir = tmp_path / "data" / "materials"
    mat_dir.mkdir(parents=True)
    local_csv = mat_dir / "sample_demag.csv"
    local_csv.write_text("temp_c,h_a_m,b_t,j_t\n", encoding="utf-8")
    assert resolve_material_csv(tmp_path, "sample_demag.csv") == local_csv

    (tmp_path / "library_lock.json").write_text(
        json.dumps({"files": [{"target_path": "data/materials/locked_missing.csv", "sha256": "0" * 64}]}),
        encoding="utf-8",
    )
    with pytest.raises(FileNotFoundError, match="locked_missing.csv"):
        resolve_material_csv(tmp_path, "locked_missing.csv")
    assert resolve_material_csv(tmp_path, "unselected_other.csv") is None

    # Outside templates/project_scaffold/, implicit root.parents[1] fallback MUST NOT trigger (N5)
    fake_upstream = tmp_path / "upstream_root"
    (fake_upstream / "data" / "materials").mkdir(parents=True)
    up_csv = fake_upstream / "data" / "materials" / "up_only.csv"
    up_csv.write_text("h_a_m,b_t\n", encoding="utf-8")
    unrelated = fake_upstream / "other_dir" / "some_proj"
    unrelated.mkdir(parents=True)
    assert resolve_material_csv(unrelated, "up_only.csv") is None
    assert resolve_material_csv(unrelated, "up_only.csv", upstream_root=fake_upstream) == up_csv

    # Inside templates/project_scaffold/, implicit fallback remains active
    scaffold_like = fake_upstream / "templates" / "project_scaffold"
    scaffold_like.mkdir(parents=True)
    assert resolve_material_csv(scaffold_like, "up_only.csv") == up_csv


def test_bertotti_real_csv_range_restricted_and_piecewise_fit_quality() -> None:
    """Real shipped core-loss CSVs expose wide-band fit error (>15%) and pass under piecewise bands (<=15%)."""
    import csv
    from src.fea.em_analysis import evaluate_bertotti_fit_quality, fit_bertotti_piecewise_by_frequency
    from src.materials.helpers import resolve_material_csv

    project_root = Path(__file__).resolve().parents[1]
    no20_csv = resolve_material_csv(project_root, "tatasteel_no20_1350n_core_loss.csv")
    if no20_csv is None:
        pytest.skip(
            "tatasteel_no20_1350n_core_loss.csv not locked in project data/materials/ "
            "(lock with python3 scripts/lock_materials.py add tatasteel_no20_1350n)"
        )

    rows = list(csv.DictReader(no20_csv.open(encoding="utf-8")))
    freqs = [float(r["frequency_hz"]) for r in rows]
    bs = [float(r["b_peak_t"]) for r in rows]
    ps = [float(r["loss_w_kg"]) for r in rows]

    # Full-range fit (0.1..1.9 T, 50..10000 Hz) exceeds the 15% Gate 6 threshold
    fit_global = fit_bertotti_coefficients(
        freqs, bs, ps, 0.0002, 5.1e-7, 7650.0,
        use_relative_weighting=True, apply_skin_attenuation=True, fit_alpha=True,
    )
    q_global = evaluate_bertotti_fit_quality(fit_global, max_rel_err_threshold_pct=15.0)
    assert q_global.passed is False
    assert q_global.max_rel_err_pct > 20.0
    assert q_global.n_points == len(rows)

    # Piecewise frequency-band fits over linear-to-knee B=[0.5, 1.5] T pass <= 15%
    bands = [(50.0, 200.0), (200.0, 1000.0), (1000.0, 2500.0)]
    pw = fit_bertotti_piecewise_by_frequency(
        freqs, bs, ps, 0.0002, 5.1e-7, 7650.0, bands, b_range_t=(0.5, 1.5),
    )
    for band, fit_b in pw.items():
        qb = evaluate_bertotti_fit_quality(fit_b, max_rel_err_threshold_pct=15.0)
        assert qb.passed is True, f"Band {band} failed: {qb.note}"
        assert qb.f_range_hz[0] >= band[0] and qb.f_range_hz[1] <= band[1]


def test_bertotti_underdetermined_fit_raises_or_returns_insufficient_data() -> None:
    """N6: < n_params points raises ValueError; residual_dof < 2 yields INSUFFICIENT_DATA, never PASS."""
    from src.fea.em_analysis import evaluate_bertotti_fit_quality

    freqs_5 = [50.0, 200.0, 400.0, 800.0, 1000.0]
    bs_5 = [0.6, 1.0, 1.2, 1.4, 1.5]
    # Exact synthetic Bertotti loss with kc for 0.15 mm VACODUR 49
    t, rho, dens = 0.00015, 4.2e-7, 8120.0
    kc = classical_eddy_coeff_kc(t, rho, dens)
    losses_5 = [0.025 * f * (b**2) + kc * (f**2) * (b**2) + 0.0005 * (f**1.5) * (b**1.5) for f, b in zip(freqs_5, bs_5)]

    # 2 points with fit_alpha=True (n_params=3) -> ValueError
    with pytest.raises(ValueError, match="points"):
        fit_bertotti_coefficients(freqs_5[:2], bs_5[:2], losses_5[:2], t, rho, dens, fit_alpha=True)

    # 3 points or 4 points with fit_alpha=True (residual_dof = 0 or 1 < 2) -> INSUFFICIENT_DATA, never PASS
    for n_pts in (3, 4):
        fit_low = fit_bertotti_coefficients(freqs_5[:n_pts], bs_5[:n_pts], losses_5[:n_pts], t, rho, dens, fit_alpha=True)
        assert fit_low.n_params == 3
        q_low = evaluate_bertotti_fit_quality(fit_low)
        assert q_low.status == "INSUFFICIENT_DATA"
        assert q_low.passed is False
        assert q_low.residual_dof == n_pts - 3

    # 5 points with fit_alpha=True (residual_dof = 2) -> PASS
    fit_ok = fit_bertotti_coefficients(freqs_5, bs_5, losses_5, t, rho, dens, fit_alpha=True)
    q_ok = evaluate_bertotti_fit_quality(fit_ok)
    assert q_ok.status == "PASS"
    assert q_ok.passed is True
    assert q_ok.residual_dof == 2


def test_dec028_closure_em_fixes() -> None:
    # EM4: Strict torque target achievement (no -tol_t under-delivery) + 1-quadrant regen support
    id_nl = [-300.0 + 60.0 * i for i in range(6)]
    iq_nl = [0.0 + 60.0 * j for j in range(6)]
    psi_d_nl = [[0.07 + 1.2e-4 * d + 0.5 * (-5e-10) * d * (q**2) for q in iq_nl] for d in id_nl]
    psi_q_nl = [[2.0e-4 * q + 0.5 * (-5e-10) * (d**2) * q for q in iq_nl] for d in id_nl]

    traj_drv = solve_lut_mtpa_fw_trajectory(
        id_nl, iq_nl, psi_d_nl, psi_q_nl,
        speed_rpm=10000.0, target_torque_nm=120.0, v_ph_avail_pk_v=360.0, i_max_pk_a=300.0,
        r_phase_ohm=0.015, pole_pairs=4, num_phases=3,
    )
    assert traj_drv.feasible is True and traj_drv.torque_achieved_nm >= 120.0 - 1e-6

    traj_reg = solve_lut_mtpa_fw_trajectory(
        id_nl, iq_nl, psi_d_nl, psi_q_nl,
        speed_rpm=10000.0, target_torque_nm=-80.0, v_ph_avail_pk_v=360.0, i_max_pk_a=300.0,
        r_phase_ohm=0.015, pole_pairs=4, num_phases=3,
    )
    assert traj_reg.feasible is True and traj_reg.i_q_pk_a < 0.0 and traj_reg.torque_achieved_nm <= -80.0 + 1e-6

    traj_over = solve_lut_mtpa_fw_trajectory(
        id_nl, iq_nl, psi_d_nl, psi_q_nl,
        speed_rpm=10000.0, target_torque_nm=140.0, v_ph_avail_pk_v=360.0, i_max_pk_a=300.0,
        r_phase_ohm=0.015, pole_pairs=4, num_phases=3,
    )
    if traj_over.feasible is False:
        # Must not falsely pass target slightly above max achievable torque
        traj_just_over = solve_lut_mtpa_fw_trajectory(
            id_nl, iq_nl, psi_d_nl, psi_q_nl,
            speed_rpm=10000.0, target_torque_nm=traj_over.torque_achieved_nm + 0.3,
            v_ph_avail_pk_v=360.0, i_max_pk_a=300.0, r_phase_ohm=0.015, pole_pairs=4, num_phases=3,
        )
        assert traj_just_over.feasible is False


def test_check_bh_material_law() -> None:
    b2_table = [0.0, 1.0, 2.25, 4.0, 6.25, 9.0]
    nu_table = [100.0, 100.0, 300.0, 2500.0, 80000.0, 300000.0]

    # Exact linear interpolation in B^2 should pass tightly
    b_vals = [0.0, 0.5, 1.25, 1.75, 2.25, 2.75]
    h_exact = []
    for b in b_vals:
        b2 = b * b
        # Piecewise linear interpolation in b2
        nu_exp = nu_table[0]
        for (x0, y0), (x1, y1) in zip(zip(b2_table, nu_table), zip(b2_table[1:], nu_table[1:])):
            if x0 <= b2 <= x1:
                t = (b2 - x0) / (x1 - x0)
                nu_exp = y0 + t * (y1 - y0)
                break
        h_exact.append(nu_exp * b)

    ok_audit = check_bh_material_law(
        b_vals, h_exact, b2_table, nu_table, max_rel_err_pct=1.0, min_saturated_b_t=2.5
    )
    assert ok_audit.passed is True
    assert ok_audit.n_checked == 5  # b=0.0 filtered by default b_min_t=1e-3
    assert ok_audit.max_rel_err_pct < 1e-9
    assert ok_audit.max_b_gross_t == pytest.approx(2.75)

    # Wrong-layout reluctivity mismatch (~100x too small H above knee) must fail
    h_wrong = [h if b < 1.5 else h * 0.01 for b, h in zip(b_vals, h_exact)]
    bad_audit = check_bh_material_law(
        b_vals, h_wrong, b2_table, nu_table, max_rel_err_pct=1.0, min_saturated_b_t=2.5
    )
    assert bad_audit.passed is False
    assert bad_audit.max_rel_err_pct > 50.0
    assert len(bad_audit.errors) == 1

    # Saturation floor gate must fail if max |B_gross| < min_saturated_b_t
    unsat_audit = check_bh_material_law(
        b_vals[:3], h_exact[:3], b2_table, nu_table, max_rel_err_pct=1.0, min_saturated_b_t=2.0
    )
    assert unsat_audit.passed is False
    assert any("saturation probe threshold" in err for err in unsat_audit.errors)

    # Linear extrapolation above table ceiling matches GetDP InterpolationLinear
    slope_hi = (nu_table[-1] - nu_table[-2]) / (b2_table[-1] - b2_table[-2])
    b_over = 3.2
    h_over_getdp = (nu_table[-1] + slope_hi * (b_over**2 - b2_table[-1])) * b_over
    extrap_audit = check_bh_material_law(
        [b_over], [h_over_getdp], b2_table, nu_table, max_rel_err_pct=1.0
    )
    assert extrap_audit.passed is True
    assert extrap_audit.max_rel_err_pct < 1e-9

    # Validation errors on mismatched lengths / non-increasing B^2
    with pytest.raises(ValueError, match="matching lengths"):
        check_bh_material_law([1.0], [100.0, 200.0], b2_table, nu_table)
    with pytest.raises(ValueError, match="strictly increasing"):
        check_bh_material_law([1.0], [100.0], [0.0, 1.0, 1.0], [10.0, 20.0, 30.0])


def _build_synthetic_ring_mesh(
    r_in_m: float,
    r_out_m: float,
    n_theta: int,
    n_radial: int,
    inner_shift_x_m: float = 0.0,
    inner_shift_y_m: float = 0.0,
) -> tuple[list[list[tuple[float, float]]], list[list[float]], list[tuple[float, float]], list[float]]:
    """Build structured triangular annulus mesh with optional shift applied linearly to inner boundary."""
    dr = (r_out_m - r_in_m) / n_radial
    dth = 2.0 * math.pi / n_theta

    undef_r: list[list[float]] = []
    def_xy: list[list[tuple[float, float]]] = []
    for ir in range(n_radial + 1):
        r = r_in_m + ir * dr
        s = (r - r_in_m) / (r_out_m - r_in_m)
        dx = (1.0 - s) * inner_shift_x_m
        dy = (1.0 - s) * inner_shift_y_m
        row_r: list[float] = []
        row_xy: list[tuple[float, float]] = []
        for it in range(n_theta):
            th = it * dth
            row_r.append(r)
            row_xy.append((r * math.cos(th) + dx, r * math.sin(th) + dy))
        undef_r.append(row_r)
        def_xy.append(row_xy)

    tri_verts: list[list[tuple[float, float]]] = []
    tri_undef_r: list[list[float]] = []
    tri_centroids: list[tuple[float, float]] = []
    tri_areas: list[float] = []
    for ir in range(n_radial):
        for it in range(n_theta):
            it_n = (it + 1) % n_theta
            quad_xy = [
                def_xy[ir][it],
                def_xy[ir + 1][it],
                def_xy[ir + 1][it_n],
                def_xy[ir][it_n],
            ]
            quad_r = [
                undef_r[ir][it],
                undef_r[ir + 1][it],
                undef_r[ir + 1][it_n],
                undef_r[ir][it_n],
            ]
            for idx_a, idx_b, idx_c in ((0, 1, 2), (0, 2, 3)):
                p0, p1, p2 = quad_xy[idx_a], quad_xy[idx_b], quad_xy[idx_c]
                area = 0.5 * abs(
                    (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p2[0] - p0[0]) * (p1[1] - p0[1])
                )
                cx = (p0[0] + p1[0] + p2[0]) / 3.0
                cy = (p0[1] + p1[1] + p2[1]) / 3.0
                tri_verts.append([p0, p1, p2])
                tri_undef_r.append([quad_r[idx_a], quad_r[idx_b], quad_r[idx_c]])
                tri_centroids.append((cx, cy))
                tri_areas.append(area)

    return tri_verts, tri_undef_r, tri_centroids, tri_areas


def test_maxwell_stress_eggshell_force_synthetic_ring() -> None:
    from src.fea.em_analysis import (
        eggshell_nodal_weights_from_radius,
        maxwell_stress_eggshell_force_n,
    )

    r_in = 0.0600
    r_out = 0.0606
    length_m = 0.15
    shift_m = 0.000125
    n_theta = 360

    # Case 1: Uniform 1 T field (Bx = 1.0, By = 0.0) -> force must be 0 on concentric & shifted rings.
    for n_rad in (1, 2):
        for dx in (0.0, shift_m):
            verts, ur, cents, areas = _build_synthetic_ring_mesh(
                r_in, r_out, n_theta, n_rad, inner_shift_x_m=dx
            )
            weights = eggshell_nodal_weights_from_radius(ur, r_rotor_side_m=r_in, r_stator_side_m=r_out)
            bx = [1.0] * len(verts)
            by = [0.0] * len(verts)
            fx, fy, fmag = maxwell_stress_eggshell_force_n(length_m, verts, weights, bx, by)
            assert abs(fx) < 1e-9
            assert abs(fy) < 1e-9
            assert fmag < 1e-9

    # Demonstrate old uniform-ring helper fails badly (~ -2,367 N) on shifted 1-layer ring with uniform 1 T Bx.
    verts_s, _, cents_s, areas_s = _build_synthetic_ring_mesh(
        r_in, r_out, n_theta, 1, inner_shift_x_m=shift_m
    )
    thetas_s = [math.atan2(cy, cx) for cx, cy in cents_s]
    brs_s = [math.cos(th) for th in thetas_s]
    bts_s = [-math.sin(th) for th in thetas_s]
    fx_old, _, _ = maxwell_stress_ump_force_n(length_m, r_in, r_out, thetas_s, brs_s, bts_s, areas_s)
    assert fx_old < -2000.0

    # Case 2: 1,000 A wire (+z) at rotor center (dx, 0) in uniform By = 0.5 T field -> Fx = -I * B * L = -75 N.
    current_a = 1000.0
    b_ext_y = 0.5
    for n_rad in (1, 2):
        for dx in (0.0, shift_m):
            verts, ur, cents, _ = _build_synthetic_ring_mesh(
                r_in, r_out, n_theta, n_rad, inner_shift_x_m=dx
            )
            weights = eggshell_nodal_weights_from_radius(ur, r_rotor_side_m=r_in, r_stator_side_m=r_out)
            bx_w: list[float] = []
            by_w: list[float] = []
            for cx, cy in cents:
                rx, ry = cx - dx, cy
                r2 = rx * rx + ry * ry
                coeff = MU_0 * current_a / (2.0 * math.pi * r2)
                bx_w.append(-coeff * ry)
                by_w.append(b_ext_y + coeff * rx)
            fx, fy, _ = maxwell_stress_eggshell_force_n(length_m, verts, weights, bx_w, by_w)
            assert fx == pytest.approx(-75.0, rel=1e-2)
            assert abs(fy) < 1e-2

            # Outer-rotor weight convention flips sign to +75 N.
            if n_rad == 1 and dx == shift_m:
                w_outer = eggshell_nodal_weights_from_radius(
                    ur, r_rotor_side_m=r_out, r_stator_side_m=r_in
                )
                fx_out, fy_out, _ = maxwell_stress_eggshell_force_n(length_m, verts, w_outer, bx_w, by_w)
                assert fx_out == pytest.approx(75.0, rel=1e-2)
                assert abs(fy_out) < 1e-2

    # Case 3: Sign flip on reversed shift and pull towards the narrowed gap (+x shift -> +x pull).
    g_nom = r_out - r_in
    b0 = 0.8 * g_nom
    forces_x: dict[float, float] = {}
    for dx in (shift_m, -shift_m):
        verts, ur, cents, _ = _build_synthetic_ring_mesh(
            r_in, r_out, n_theta, 2, inner_shift_x_m=dx
        )
        weights = eggshell_nodal_weights_from_radius(ur, r_rotor_side_m=r_in, r_stator_side_m=r_out)
        bx_d: list[float] = []
        by_d: list[float] = []
        for cx, cy in cents:
            th = math.atan2(cy, cx)
            g_loc = g_nom - dx * math.cos(th)
            br = b0 / g_loc
            bx_d.append(br * math.cos(th))
            by_d.append(br * math.sin(th))
        fx, fy, _ = maxwell_stress_eggshell_force_n(length_m, verts, weights, bx_d, by_d)
        # Single-orientation quad diagonal split leaves a tiny (~0.015 N) y-residual on large Fx
        assert abs(fy) < 1e-3 * abs(fx)
        forces_x[dx] = fx
    assert forces_x[shift_m] > 0.0
    assert forces_x[-shift_m] == pytest.approx(-forces_x[shift_m], rel=1e-3)


def test_check_magnetic_saturation_limits() -> None:
    """Bulk tooth/yoke B_steel checks flag knee and table-ceiling exceedances for human confirmation."""
    from src.fea.em_analysis import check_magnetic_saturation_limits

    ok = check_magnetic_saturation_limits(
        b_tooth_t=2.05,
        b_yoke_t=1.75,
        b_saturation_knee_t=2.15,
        b_rotor_yoke_t=1.60,
        b_table_max_t=2.35,
    )
    assert ok.exceeds_knee is False
    assert ok.exceeds_table_max is False
    assert ok.requires_human_confirmation is False
    assert ok.flags == ()
    assert ok.tooth_ratio_to_knee == pytest.approx(2.05 / 2.15)
    assert ok.yoke_ratio_to_knee == pytest.approx(1.75 / 2.15)

    tooth_over = check_magnetic_saturation_limits(
        b_tooth_t=2.24,
        b_yoke_t=1.80,
        b_saturation_knee_t=2.15,
    )
    assert tooth_over.exceeds_knee is True
    assert tooth_over.exceeds_table_max is False
    assert tooth_over.requires_human_confirmation is True
    assert any("Stator tooth" in f and "2.150 T" in f for f in tooth_over.flags)

    yoke_over = check_magnetic_saturation_limits(
        b_tooth_t=2.00,
        b_yoke_t=2.20,
        b_saturation_knee_t=2.15,
    )
    assert yoke_over.exceeds_knee is True
    assert yoke_over.requires_human_confirmation is True
    assert any("Stator yoke" in f for f in yoke_over.flags)

    rotor_and_table_over = check_magnetic_saturation_limits(
        b_tooth_t=2.40,
        b_yoke_t=1.90,
        b_rotor_yoke_t=2.22,
        b_saturation_knee_t=2.15,
        b_table_max_t=2.35,
    )
    assert rotor_and_table_over.exceeds_knee is True
    assert rotor_and_table_over.exceeds_table_max is True
    assert rotor_and_table_over.requires_human_confirmation is True
    assert any("Rotor yoke" in f for f in rotor_and_table_over.flags)
    assert any("table ceiling" in f for f in rotor_and_table_over.flags)

    with pytest.raises(ValueError, match="b_tooth_t"):
        check_magnetic_saturation_limits(0.0, 1.5, 2.15)
    with pytest.raises(ValueError, match="b_saturation_knee_t"):
        check_magnetic_saturation_limits(1.8, 1.5, -2.0)
    with pytest.raises(ValueError, match="b_rotor_yoke_t"):
        check_magnetic_saturation_limits(1.8, 1.5, 2.15, b_rotor_yoke_t=0.0)
    with pytest.raises(ValueError, match="b_table_max_t"):
        check_magnetic_saturation_limits(1.8, 1.5, 2.15, b_table_max_t=-1.0)


def test_compute_bulk_tooth_yoke_b_steel_ignores_corner_spike() -> None:
    """Gap 1: Section-average helper recovers exact bulk B_steel and ignores a tiny extreme corner spike."""
    from src.fea.em_analysis import MU_0, compute_bulk_tooth_yoke_b_steel

    k_st = 0.92
    num_slots = 12
    b_tooth_steel_true = 2.00
    b_yoke_steel_true = 1.65
    h_tooth_true = 5000.0
    h_yoke_true = 2000.0
    b_tooth_gross_true = k_st * b_tooth_steel_true + (1.0 - k_st) * MU_0 * h_tooth_true
    b_yoke_gross_true = k_st * b_yoke_steel_true + (1.0 - k_st) * MU_0 * h_yoke_true

    centroids: list[tuple[float, float]] = []
    areas: list[float] = []
    b_xy: list[tuple[float, float]] = []
    h_xy: list[tuple[float, float]] = []
    labels: list[str] = []

    # Build 12 teeth (each centered at theta_k = k * 30 deg) with uniform radial field.
    for k in range(num_slots):
        th = k * (2.0 * math.pi / num_slots)
        for r in (0.066, 0.072):
            centroids.append((r * math.cos(th), r * math.sin(th)))
            areas.append(2.0e-5)
            b_xy.append((b_tooth_gross_true * math.cos(th), b_tooth_gross_true * math.sin(th)))
            h_xy.append((h_tooth_true * math.cos(th), h_tooth_true * math.sin(th)))
            labels.append("tooth")

    # Add one extreme tiny corner element inside tooth 0 (10 T gross) and one at the tip (excluded radially).
    centroids.append((0.066, 0.0))
    areas.append(1.0e-11)
    b_xy.append((10.0, 0.0))
    h_xy.append((1.0e6, 0.0))
    labels.append("tooth")

    centroids.append((0.061, 0.0))  # inside tooth tip, outside tooth body [0.064, 0.075]
    areas.append(2.0e-5)
    b_xy.append((8.0, 0.0))
    h_xy.append((5.0e5, 0.0))
    labels.append("tooth")

    # Build yoke elements across angular bins with pure tangential field.
    for deg in range(1, 360, 2):
        th = math.radians(deg)
        for r in (0.082, 0.087):
            centroids.append((r * math.cos(th), r * math.sin(th)))
            areas.append(1.5e-5)
            b_xy.append((-b_yoke_gross_true * math.sin(th), b_yoke_gross_true * math.cos(th)))
            h_xy.append((-h_yoke_true * math.sin(th), h_yoke_true * math.cos(th)))
            labels.append("yoke")

    res = compute_bulk_tooth_yoke_b_steel(
        centroids,
        areas,
        b_xy,
        num_slots=num_slots,
        r_tooth_body_inner_m=0.064,
        r_tooth_body_outer_m=0.075,
        r_yoke_inner_m=0.080,
        r_yoke_outer_m=0.090,
        k_st=k_st,
        h_xy_a_m=h_xy,
        region_labels=labels,
    )
    assert res.b_tooth_bulk_t == pytest.approx(b_tooth_steel_true, rel=1e-4)
    assert res.b_yoke_bulk_t == pytest.approx(b_yoke_steel_true, rel=1e-4)
    assert res.b_tooth_single_elem_max_t > 9.0  # diagnostic catches the corner spike!

    # Also test inversion from a monotonic scalar B-H curve (no solver H_xy supplied).
    h_tab = [0.0, 1000.0, 2000.0, 5000.0, 10000.0]
    b_tab = [0.0, 1.40, b_yoke_steel_true, b_tooth_steel_true, 2.20]
    res_bh = compute_bulk_tooth_yoke_b_steel(
        centroids,
        areas,
        b_xy,
        num_slots=num_slots,
        r_tooth_body_inner_m=0.064,
        r_tooth_body_outer_m=0.075,
        r_yoke_inner_m=0.080,
        r_yoke_outer_m=0.090,
        k_st=k_st,
        bh_h_a_m=h_tab,
        bh_b_steel_t=b_tab,
        region_labels=labels,
    )
    assert res_bh.b_tooth_bulk_t == pytest.approx(b_tooth_steel_true, rel=1e-3)
    assert res_bh.b_yoke_bulk_t == pytest.approx(b_yoke_steel_true, rel=1e-3)


def test_compute_duty_cycle_lut_currents_field_weakening_and_infeasible() -> None:
    """Gap 2: High-speed FW point returns higher current than id=0 formula; infeasible point raises."""
    import numpy as np
    from src.fea.em_analysis import compute_duty_cycle_lut_currents

    p = 4
    m = 3
    psi_f = 0.085
    l_d = 1.6e-4
    l_q = 1.6e-4
    r_ph = 0.012
    v_dc = 500.0
    m_i = 1.0
    i_max_arms = 350.0

    id_grid = np.linspace(-450.0, 0.0, 19)
    iq_grid = np.linspace(0.0, 450.0, 19)
    dd, qq = np.meshgrid(id_grid, iq_grid, indexing="ij")
    psi_d = psi_f + l_d * dd
    psi_q = l_q * qq

    ops = [
        {"point_id": "base_drive", "speed_rpm": 4000.0, "torque_nm": 120.0, "weight": 0.4, "mode": "drive"},
        {"point_id": "high_speed_fw", "speed_rpm": 16000.0, "torque_nm": 80.0, "weight": 0.6, "mode": "drive"},
    ]
    currents = compute_duty_cycle_lut_currents(
        ops,
        id_grid,
        iq_grid,
        psi_d,
        psi_q,
        v_dc_bus_v=v_dc,
        inverter_modulation_index_max=m_i,
        i_phase_max_arms=i_max_arms,
        r_phase_ohm=r_ph,
        pole_pairs=p,
        num_phases=m,
    )
    base_pt, hs_pt = currents
    assert base_pt.regime == "MTPA"
    assert abs(base_pt.i_d_pk_a) < 10.0

    i_id0_arms = (80.0 / (0.5 * m * p * psi_f)) / math.sqrt(2.0)
    assert hs_pt.regime == "FW"
    assert hs_pt.i_d_pk_a < -50.0
    assert hs_pt.i_phase_rms_a > 1.3 * i_id0_arms

    # Infeasible torque/speed point must raise ValueError, never skip silently.
    bad_ops = [{"point_id": "impossible", "speed_rpm": 25000.0, "torque_nm": 300.0, "weight": 1.0, "mode": "drive"}]
    with pytest.raises(ValueError, match="Infeasible duty-cycle operating point 'impossible'"):
        compute_duty_cycle_lut_currents(
            bad_ops,
            id_grid,
            iq_grid,
            psi_d,
            psi_q,
            v_dc_bus_v=v_dc,
            inverter_modulation_index_max=m_i,
            i_phase_max_arms=i_max_arms,
            r_phase_ohm=r_ph,
            pole_pairs=p,
            num_phases=m,
        )


def test_axial_magnet_eddy_3d_helmholtz_reaction_limited() -> None:
    """Group B: Skin-depth-aware Helmholtz factor matches reaction-limited regime instead of l^2/(l^2+w^2)."""
    from src.fea.em_analysis import (
        axial_magnet_eddy_3d_audit_detailed,
        axial_magnet_eddy_3d_helmholtz_factor,
    )

    # Low-frequency benchmark (delta >> L, w): stays close to resistance-limited scaling (~0.0123 vs 0.0102)
    f_low = axial_magnet_eddy_3d_helmholtz_factor(0.002, 0.01973, 9.0e-7, 1466.67, mu_r=1.05)
    assert 0.010 <= f_low <= 0.015

    # Reaction-limited PWM frequencies (20 kHz, 40 kHz): much higher than l^2/(l^2+w^2) = 0.01017
    d20 = axial_magnet_eddy_3d_audit_detailed(0.002, 0.01973, 0.013, 9.0e-7, 20000.0, mu_r=1.05)
    d40 = axial_magnet_eddy_3d_audit_detailed(0.002, 0.01973, 0.013, 9.0e-7, 40000.0, mu_r=1.05)
    assert d20.is_reaction_limited is True
    assert d20.resistance_limited_factor < 0.012
    assert 0.30 <= d20.recommended_factor <= 0.39
    assert 0.90 <= d40.recommended_factor <= 1.00
    assert d20.warning is not None and "axial_magnet_eddy_3d_helmholtz_factor" in d20.warning
