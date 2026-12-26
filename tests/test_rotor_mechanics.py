"""Unit tests for src/mechanics/rotor_mechanics.py (DEC-016)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from src.mechanics.rotor_mechanics import (
    _OrthotropicLayer,
    compute_rotor_inertias_kg_m2,
    evaluate_bearing_axial_thermal_and_fit,
    evaluate_cfrp_sleeve_4corner,
    evaluate_dynamic_airgap_budget,
    evaluate_ipm_bridge_and_outer_ring,
    evaluate_magnet_adhesive_joint,
    evaluate_shaft_and_rotordynamics,
    evaluate_shrink_fits,
    evaluate_stator_nvh_modes,
    evaluate_windage_loss,
)


def test_isotropic_lame_limit_matches_exact_analytical() -> None:
    # Verify k -> 1.0 limit agrees with classical isotropic Lame thick-cylinder equation
    r_i, r_o = 0.050, 0.055
    p_i = 45.0e6
    e_iso = 2.0e11
    nu = 0.30
    layer = _OrthotropicLayer(r_i, r_o, 7800.0, e_iso, e_iso, nu, 1e-5, 1e-5)
    radii, _, sr, st = layer.solve_free_boundary_stresses(p_i, 0.0, 0.0, 0.0, n_pts=11)

    q = (r_i**2) / (r_o**2 - r_i**2)
    lame_sr = p_i * q * (1.0 - (r_o / radii) ** 2)
    lame_st = p_i * q * (1.0 + (r_o / radii) ** 2)
    assert np.allclose(sr, lame_sr, rtol=1e-6, atol=1.0)
    assert np.allclose(st, lame_st, rtol=1e-6, atol=1.0)


def test_lekhnitskii_k3_limit_remains_smooth_and_finite() -> None:
    # k = sqrt(E_theta / E_r) = 3.0 must hit logarithmic limit cleanly without singularity
    layer = _OrthotropicLayer(0.050, 0.055, 1580.0, 9.0e10, 1.0e10, 0.28, -2e-7, 3.0e-5)
    _, _, sr, st = layer.solve_free_boundary_stresses(20e6, 0.0, 2500.0, -100.0, n_pts=15)
    assert np.all(np.isfinite(sr)) and np.all(np.isfinite(st))
    assert math.isclose(sr[0], -20e6, rel_tol=1e-6)
    assert abs(sr[-1]) < 1.0


def test_cfrp_sleeve_4corner_cold_liftoff_and_radial_delamination() -> None:
    common = dict(
        r_hub_in_m=0.025,
        r_hub_out_m=0.042,
        r_mag_out_m=0.050,
        r_sleeve_out_m=0.053,
        stack_length_m=0.140,
        t_cold_c=-30.0,
        t_hot_c=200.0,
        n_overspeed_rpm=24000.0,
        t_sc_pk_nm=700.0,
        hub_density_kg_m3=4430.0,
        hub_youngs_modulus_pa=1.14e11,
        hub_poisson=0.34,
        hub_cte_per_k=8.6e-6,
        mag_density_kg_m3=8300.0,
        mag_youngs_modulus_pa=1.40e11,
        mag_poisson=0.24,
        mag_cte_per_k=1.3e-5,
        mag_compressive_strength_pa=800.0e6,
        sleeve_density_kg_m3=1580.0,
        sleeve_e_hoop_pa=160.0e9,
        sleeve_e_radial_pa=9.5e9,
        sleeve_nu_theta_r=0.28,
        sleeve_cte_hoop_per_k=-2.0e-7,
        sleeve_cte_radial_per_k=3.2e-5,
        sleeve_allowable_hoop_stress_pa=2.1e9,
        sleeve_safety_factor_min=1.5,
        sleeve_allowable_radial_tensile_stress_pa=45.0e6,
        cure_temp_c=175.0,
    )
    ok = evaluate_cfrp_sleeve_4corner(radial_interference_m=0.00027, **common)
    assert ok.passed is True
    assert ok.p_contact_min_pa > 0.0
    assert ok.hoop_safety_factor_achieved >= 1.5
    assert ok.radial_safety_factor_achieved is not None and ok.radial_safety_factor_achieved >= 1.5
    # Cold overspeed must be lower contact pressure than hot static
    by_name = {c.corner_name: c for c in ok.corners}
    assert by_name["cold_overspeed"].p_contact_pa < by_name["hot_static"].p_contact_pa

    # Too little preload triggers cold lift-off
    liftoff = evaluate_cfrp_sleeve_4corner(radial_interference_m=0.00001, **common)
    assert liftoff.passed is False
    assert liftoff.p_contact_min_pa <= 0.0

    # Low interlaminar radial tensile limit triggers delamination failure on thick cure-cooldown sleeve
    delam = evaluate_cfrp_sleeve_4corner(
        radial_interference_m=0.00002,
        **(
            common
            | {
                "r_sleeve_out_m": 0.062,
                "n_overspeed_rpm": 36000.0,
                "sleeve_allowable_radial_tensile_stress_pa": 3.0e6,
                "cure_temp_c": 220.0,
                "mag_allowable_hoop_tension_pa": 200.0e6,
            }
        ),
    )
    assert delam.passed is False
    assert delam.sigma_radial_tensile_max_pa > 2.0e6
    assert any("radial interlaminar" in v for v in delam.violations)


def test_ipm_bridge_and_outer_ring_audits() -> None:
    ipm_ok = evaluate_ipm_bridge_and_outer_ring(
        mode="ipm_bridge",
        n_max_rpm=18000.0,
        n_overspeed_rpm=21600.0,
        stack_length_m=0.14,
        yield_strength_pa=450e6,
        ultimate_strength_pa=550e6,
        safety_factor_min=1.3,
        magnet_mass_per_pole_kg=0.08,
        pole_cap_iron_mass_per_pole_kg=0.04,
        r_pole_cg_m=0.055,
        n_bridges_per_pole=3,
        bridge_thickness_m=0.0018,
    )
    assert ipm_ok.passed is True
    assert ipm_ok.fatigue_goodman_factor is not None

    outer_ok = evaluate_ipm_bridge_and_outer_ring(
        mode="outer_rotor_ring",
        n_max_rpm=14000.0,
        n_overspeed_rpm=16800.0,
        stack_length_m=0.12,
        yield_strength_pa=880e6,
        ultimate_strength_pa=950e6,
        r_ring_in_m=0.085,
        r_ring_out_m=0.095,
        ring_density_kg_m3=4430.0,
        magnet_centrifugal_pressure_pa=8.0e6,
    )
    assert outer_ok.passed is True


def test_shaft_rotordynamics_shrink_fit_nvh_airgap_and_windage() -> None:
    shaft = evaluate_shaft_and_rotordynamics(
        shaft_outer_diameter_m=0.038,
        shaft_inner_diameter_m=0.014,
        shaft_youngs_modulus_pa=205e9,
        shaft_yield_strength_pa=1500e6,
        bearing_span_m=0.22,
        bearing_radial_stiffness_n_m=2.0e8,
        rotor_effective_mass_kg=4.5,
        n_max_rpm=20000.0,
        n_overspeed_rpm=24000.0,
        t_sc_pk_nm=650.0,
        bearing_pitch_diameter_m=0.052,
        bearing_dynamic_capacity_c_n=28000.0,
        bearing_max_dm_n_mm_rpm=1.8e6,
    )
    assert shaft.passed is True
    assert shaft.n_cr1_margin_ratio >= 1.30
    assert shaft.bearing_loss_total_w > 0.0

    # Stator-in-aluminum-housing shrink fit (7075-T6 housing, sufficient hot preload)
    fit = evaluate_shrink_fits(
        r_inner_id_m=0.060,
        r_interface_m=0.095,
        r_outer_od_m=0.105,
        fit_length_m=0.140,
        radial_interference_m=0.00022,
        t_cold_c=-20.0,
        t_hot_c=160.0,
        inner_density_kg_m3=8120.0,
        inner_e_pa=200e9,
        inner_poisson=0.30,
        inner_cte_per_k=9.5e-6,
        inner_yield_pa=390e6,
        outer_density_kg_m3=2810.0,
        outer_e_pa=71e9,
        outer_poisson=0.33,
        outer_cte_per_k=23.0e-6,
        outer_yield_pa=480e6,
        t_sc_pk_nm=650.0,
    )
    assert fit.p_contact_hot_pa < fit.p_contact_cold_pa
    assert fit.passed is True

    nvh = evaluate_stator_nvh_modes(
        yoke_mean_radius_m=0.088,
        yoke_radial_thickness_m=0.014,
        yoke_youngs_modulus_pa=200e9,
        yoke_density_kg_m3=8120.0,
        teeth_and_winding_mass_kg=3.0,
        yoke_mass_kg=3.5,
        pole_pairs=4,
        num_slots=24,
        n_max_rpm=16000.0,
        f_switching_pwm_hz=24000.0,
        housing_radial_thickness_m=0.010,
    )
    assert (
        nvh.mode_frequencies_hz[8]
        > nvh.mode_frequencies_hz[6]
        > nvh.mode_frequencies_hz[4]
        > nvh.mode_frequencies_hz[2]
    )
    assert nvh.mode_frequencies_hz[0] > nvh.mode_frequencies_hz[2]
    assert nvh.passed is True

    gap = evaluate_dynamic_airgap_budget(
        g_mech_nominal_m=0.0010,
        stator_bore_sleeve_thickness_m=0.0004,
        rotor_sleeve_thickness_m=0.0020,
        rotor_radial_growth_m=0.00015,
        bearing_radial_clearance_m=0.00003,
        shaft_bending_deflection_m=0.00002,
        manufacturing_runout_m=0.00005,
        stator_bore_thermal_growth_m=0.00005,
    )
    assert gap.passed is True
    assert math.isclose(gap.g_magnetic_effective_m, 0.0030, rel_tol=1e-12)

    wind = evaluate_windage_loss(0.053, 0.0008, 0.140, 20000.0)
    assert wind.p_total_w == pytest.approx(wind.p_airgap_w + wind.p_end_discs_w)
    assert wind.p_total_w > 0.0


def test_p0_p1_mechanical_audit_fixes_and_helpers() -> None:
    # 1. Segmented-magnet CFRP sleeve gives higher hoop stress than non-conservative solid-ring magnet
    sleeve_kw = dict(
        r_hub_in_m=0.025,
        r_hub_out_m=0.042,
        r_mag_out_m=0.050,
        r_sleeve_out_m=0.053,
        stack_length_m=0.140,
        radial_interference_m=0.00027,
        t_cold_c=-30.0,
        t_hot_c=200.0,
        n_overspeed_rpm=24000.0,
        t_sc_pk_nm=700.0,
        hub_density_kg_m3=4430.0,
        hub_youngs_modulus_pa=1.14e11,
        hub_poisson=0.34,
        hub_cte_per_k=8.6e-6,
        mag_density_kg_m3=8300.0,
        mag_youngs_modulus_pa=1.40e11,
        mag_poisson=0.24,
        mag_cte_per_k=1.3e-5,
        mag_compressive_strength_pa=800.0e6,
        sleeve_density_kg_m3=1580.0,
        sleeve_e_hoop_pa=160.0e9,
        sleeve_e_radial_pa=9.5e9,
        sleeve_nu_theta_r=0.28,
        sleeve_cte_hoop_per_k=-2.0e-7,
        sleeve_cte_radial_per_k=3.2e-5,
        sleeve_allowable_hoop_stress_pa=2.1e9,
        sleeve_safety_factor_min=1.5,
        sleeve_allowable_radial_tensile_stress_pa=45.0e6,
        cure_temp_c=175.0,
    )
    seg = evaluate_cfrp_sleeve_4corner(**sleeve_kw, magnet_is_segmented=True)
    solid = evaluate_cfrp_sleeve_4corner(**sleeve_kw, magnet_is_segmented=False)
    seg_by = {c.corner_name: c for c in seg.corners}
    solid_by = {c.corner_name: c for c in solid.corners}
    seg_centrifugal_delta = seg_by["hot_overspeed"].sigma_hoop_max_pa - seg_by["hot_static"].sigma_hoop_max_pa
    solid_centrifugal_delta = solid_by["hot_overspeed"].sigma_hoop_max_pa - solid_by["hot_static"].sigma_hoop_max_pa
    assert seg_centrifugal_delta > solid_centrifugal_delta
    assert all(c.sigma_magnet_hoop_max_pa == 0.0 for c in seg.corners)

    nvh_sb = evaluate_stator_nvh_modes(
        0.088, 0.014, 200e9, 8120.0, 3.0, 3.5, 4, 24, 20000.0,
        f_switching_pwm_hz=24000.0, housing_radial_thickness_m=0.010,
        check_eccentricity_sidebands=True, check_pwm_sidebands=True,
    )
    assert nvh_sb.passed is False
    nvh_comp = evaluate_stator_nvh_modes(
        0.088, 0.014, 200e9, 8120.0, 3.0, 3.5, 4, 24, 20000.0,
        f_switching_pwm_hz=24000.0, housing_radial_thickness_m=0.010,
        check_eccentricity_sidebands=True, check_pwm_sidebands=True, yoke_outer_radius_m=0.095,
    )
    assert nvh_comp.mode_frequencies_hz[8] > nvh_sb.mode_frequencies_hz[8]

    # 2. IPM bridge bending amplification & outer-rotor radial growth
    ipm_nobend = evaluate_ipm_bridge_and_outer_ring(
        "ipm_bridge",
        18000.0,
        21600.0,
        0.14,
        450e6,
        550e6,
        magnet_mass_per_pole_kg=0.08,
        pole_cap_iron_mass_per_pole_kg=0.04,
        r_pole_cg_m=0.055,
        n_bridges_per_pole=3,
        bridge_thickness_m=0.0018,
    )
    ipm_bend = evaluate_ipm_bridge_and_outer_ring(
        "ipm_bridge",
        18000.0,
        21600.0,
        0.14,
        450e6,
        550e6,
        magnet_mass_per_pole_kg=0.08,
        pole_cap_iron_mass_per_pole_kg=0.04,
        r_pole_cg_m=0.055,
        n_bridges_per_pole=2,
        bridge_thickness_m=0.0018,
        bridge_span_m=0.008,
        edge_finish_factor_ka=0.75,
    )
    assert ipm_bend.sigma_overspeed_pa > 3.0 * ipm_nobend.sigma_overspeed_pa
    assert ipm_bend.passed is False

    outer_ring = evaluate_ipm_bridge_and_outer_ring(
        "outer_rotor_ring",
        14000.0,
        16800.0,
        0.12,
        880e6,
        950e6,
        r_ring_in_m=0.085,
        r_ring_out_m=0.095,
        ring_density_kg_m3=4430.0,
        magnet_centrifugal_pressure_pa=8.0e6,
        ring_youngs_modulus_pa=1.14e11,
    )
    assert outer_ring.radial_growth_overspeed_m > 0.0

    # 3. Shaft Timoshenko compliance, torsional critical speed, and bearing viscous drag
    shaft_eb = evaluate_shaft_and_rotordynamics(
        0.038, 0.014, 205e9, 1500e6, 0.22, 2.0e8, 4.5, 20000.0, 24000.0, 650.0, 0.052, 28000.0, 1.8e6,
        include_timoshenko_shear=False,
    )
    shaft_timo = evaluate_shaft_and_rotordynamics(
        0.038, 0.014, 205e9, 1500e6, 0.22, 2.0e8, 4.5, 20000.0, 24000.0, 650.0, 0.052, 28000.0, 1.8e6,
        include_timoshenko_shear=True,
        rotor_polar_inertia_kg_m2=0.008,
        pole_pairs=4,
    )
    assert shaft_timo.n_cr1_rpm < shaft_eb.n_cr1_rpm
    assert shaft_timo.bearing_loss_total_w > shaft_eb.bearing_loss_total_w * 0.99
    assert shaft_timo.f_torsional_hz is not None and shaft_timo.f_torsional_hz > 0.0

    # 4. Differential-temp shrink fit + assembly temp ceiling + outer-rotor airgap sign
    fit_diff = evaluate_shrink_fits(
        0.060, 0.095, 0.105, 0.140, 0.00022, -20.0, 160.0,
        8120.0, 200e9, 0.30, 9.5e-6, 390e6,
        2810.0, 71e9, 0.33, 23.0e-6, 480e6,
        650.0,
        t_inner_hot_c=160.0,
        t_outer_hot_c=180.0,
        max_assembly_temp_c=160.0,
    )
    assert fit_diff.passed is False  # assembly heating exceeds 160 C Al temper limit

    gap_out = evaluate_dynamic_airgap_budget(
        0.0010, 0.0, 0.0, 0.00010, 0.00003, 0.00002, 0.00005,
        stator_bore_thermal_growth_m=0.00008,
        flux_direction="radial_outer_rotor",
    )
    assert gap_out.passed is True
    assert math.isclose(gap_out.total_closure_m, 0.00008, rel_tol=1e-9)

    # 5. Laminar windage & daily-nece end-disc continuity check
    wind_lam = evaluate_windage_loss(0.050, 0.0008, 0.140, 500.0)
    assert wind_lam.regime == "laminar_couette"

    # 6. Magnet adhesive joint shear & Tg audit (controlled 0.3 mm bondline vs thin/low-Tg fail)
    adh_ok = evaluate_magnet_adhesive_joint(
        0.042, 0.140, 700.0, 0.00030, 0.6e9, 25e6, 250.0, 200.0, 1.3e-5, 8.6e-6, 0.004
    )
    assert adh_ok.passed is True
    adh_bad = evaluate_magnet_adhesive_joint(
        0.042, 0.140, 700.0, 0.00015, 1.2e9, 25e6, 150.0, 200.0, 1.3e-5, 8.6e-6, 0.004
    )
    assert adh_bad.passed is False

    # 7. DEC-025: hub-magnet inner lift-off catch, high-pole NVH auto-inclusion, outer-rotor laminar windage, cold adhesive
    inner_lo = evaluate_cfrp_sleeve_4corner(
        **{**sleeve_kw, "r_hub_out_m": 0.044, "r_mag_out_m": 0.052, "r_sleeve_out_m": 0.055,
           "t_cold_c": -20.0, "t_hot_c": 220.0, "radial_interference_m": 0.00010, "cure_temp_c": None}
    )
    assert inner_lo.passed is False
    assert inner_lo.p_contact_min_pa > 0.0  # sleeve-magnet contact remained positive!
    assert inner_lo.p_hub_magnet_min_pa < 0.0  # hub-magnet inner lift-off caught!
    assert inner_lo.torque_friction_capacity_min_nm == 0.0

    nvh_36s12p = evaluate_stator_nvh_modes(
        0.085, 0.012, 200e9, 8120.0, 4.0, 3.0, pole_pairs=6, num_slots=36, n_max_rpm=20000.0
    )
    assert 12 in nvh_36s12p.mode_frequencies_hz

    wind_outer = evaluate_windage_loss(0.050, 0.0008, 0.140, 15000.0, flux_direction="radial_outer_rotor")
    assert wind_outer.regime == "laminar_outer_rotor"

    adh_cold_fail = evaluate_magnet_adhesive_joint(
        0.042, 0.140, 700.0, 0.00010, 1.5e9, 25e6, 250.0, 200.0, 1.3e-5, 8.6e-6, 0.020,
        t_cold_c=-40.0, cure_temp_c=175.0, cold_modulus_factor=2.5,
    )
    assert adh_cold_fail.passed is False

    # 8. DEC-026: gcd(Qs, 2p)=1 NVH UMP handling (no KeyError: 1), thick-ring shear, & cantilever L10h/Ncr1
    nvh_9s8p = evaluate_stator_nvh_modes(
        0.088, 0.014, 200e9, 8120.0, 3.0, 3.5, pole_pairs=4, num_slots=9, n_max_rpm=20000.0,
        f_switching_pwm_hz=24000.0, check_pwm_sidebands=True, check_eccentricity_sidebands=True,
    )
    assert nvh_9s8p.passed is False
    assert any("r=1" in msg for msg in nvh_9s8p.flagged_crossings)

    # Thick-ring shear lowers r=8 frequency substantially below thin-ring Euler-Bernoulli
    nvh_thick = evaluate_stator_nvh_modes(
        0.095, 0.024, 200e9, 8120.0, 3.0, 4.5, pole_pairs=4, num_slots=24, n_max_rpm=20000.0,
    )
    ei_th = 200e9 * (0.024**3) / 12.0
    m_th = (4.5 * (1.0 + 3.0 / 4.5)) / (2.0 * math.pi * 0.095 * 0.1)
    f8_eb = (1.0 / (2.0 * math.pi * 0.095**2)) * math.sqrt(ei_th / m_th) * (8.0 * 63.0 / math.sqrt(65.0))
    assert nvh_thick.mode_frequencies_hz[8] < 0.70 * f8_eb

    cant_short = evaluate_shaft_and_rotordynamics(
        0.038, 0.014, 205e9, 1500e6, 0.20, 2.0e8, 4.5, 16000.0, 19200.0, 650.0, 0.052, 28000.0, 1.8e6,
        rotor_mounting="cantilever", overhang_length_m=0.05, external_radial_load_n=2500.0,
    )
    cant_long = evaluate_shaft_and_rotordynamics(
        0.038, 0.014, 205e9, 1500e6, 0.20, 2.0e8, 4.5, 16000.0, 19200.0, 650.0, 0.052, 28000.0, 1.8e6,
        rotor_mounting="cantilever", overhang_length_m=0.10, external_radial_load_n=2500.0,
    )
    assert cant_long.bearing_l10h_hours < 0.75 * cant_short.bearing_l10h_hours
    assert cant_long.n_cr1_rpm < cant_short.n_cr1_rpm


def test_dec027_tier2_mechanical_p1_upgrades() -> None:
    # 1. Sleeve hub yield check & u_sleeve_out_max_m export
    slv_hi_hub_yield = evaluate_cfrp_sleeve_4corner(
        0.025, 0.042, 0.050, 0.053, 0.140, 0.00027, -30.0, 200.0, 24000.0, 700.0,
        4430.0, 1.14e11, 0.34, 8.6e-6, 8300.0, 1.40e11, 0.24, 1.1e-5, 800.0e6,
        1580.0, 160.0e9, 9.5e9, 0.28, -2.0e-7, 3.2e-5, 2.1e9, 1.5, 45.0e6,
        hub_yield_strength_pa=880.0e6,
    )
    slv_low_hub_yield = evaluate_cfrp_sleeve_4corner(
        0.025, 0.042, 0.050, 0.053, 0.140, 0.00027, -30.0, 200.0, 24000.0, 700.0,
        4430.0, 1.14e11, 0.34, 8.6e-6, 8300.0, 1.40e11, 0.24, 1.1e-5, 800.0e6,
        1580.0, 160.0e9, 9.5e9, 0.28, -2.0e-7, 3.2e-5, 2.1e9, 1.5, 45.0e6,
        hub_yield_strength_pa=50.0e6,
    )
    assert slv_hi_hub_yield.passed is True and slv_hi_hub_yield.u_sleeve_out_max_m > 0.0
    assert slv_low_hub_yield.passed is False

    # 2. Outer-rotor ring von Mises exceeds max hoop stress due to compressive inner pressure
    or_ring = evaluate_ipm_bridge_and_outer_ring(
        "outer_rotor_ring", 14000.0, 16800.0, 0.12, 880e6, 950e6,
        r_ring_in_m=0.085, r_ring_out_m=0.095, ring_density_kg_m3=4430.0,
        magnet_centrifugal_pressure_pa=20.0e6, ring_youngs_modulus_pa=1.14e11,
    )
    assert or_ring.sigma_overspeed_pa > 20.0e6

    # 3. Outer-rotor drum radius affects end-disc windage loss
    w_nodrum = evaluate_windage_loss(0.066, 0.0008, 0.10, 15000.0, flux_direction="radial_outer_rotor")
    w_drum = evaluate_windage_loss(
        0.066, 0.0008, 0.10, 15000.0, flux_direction="radial_outer_rotor", rotor_drum_outer_radius_m=0.090
    )
    assert w_drum.p_end_discs_w > 2.5 * w_nodrum.p_end_discs_w

    # 4. Bearing axial thermal mismatch & centrifugal inner-ring fit audit + rotor inertias
    bf_ok = evaluate_bearing_axial_thermal_and_fit(0.22, 2.3e-5, 1.1e-5, 80.0, 80.0, 0.0004, 0.020, 1.2e-5, 20000.0, 18000.0, 3000.0)
    bf_bad = evaluate_bearing_axial_thermal_and_fit(0.22, 2.3e-5, 1.1e-5, 100.0, 40.0, 0.0002, 0.020, 1.2e-5, 20000.0, 18000.0, 3000.0)
    assert bf_ok.passed is True and bf_bad.passed is False

    iner = compute_rotor_inertias_kg_m2(
        0.14, 0.018, 0.007, 0.24, 7850.0, 0.018, 0.042, 4430.0, 0.042, 0.050, 8300.0, 0.92, 0.050, 0.053, 1580.0
    )
    assert iner.j_polar_kg_m2 > 0.0 and iner.i_transverse_kg_m2 > iner.j_polar_kg_m2 * 0.5


def test_torsional_campbell_g25_balance_and_required_t_rated() -> None:
    """A1 & A2: Campbell torsional check, ISO 21940 G2.5 default, and required t_rated_nm for HCF."""
    base_kw = dict(
        shaft_outer_diameter_m=0.038,
        shaft_inner_diameter_m=0.014,
        shaft_youngs_modulus_pa=205e9,
        shaft_yield_strength_pa=1500e6,
        bearing_span_m=0.22,
        bearing_radial_stiffness_n_m=2.0e8,
        rotor_effective_mass_kg=4.5,
        n_max_rpm=20000.0,
        n_overspeed_rpm=24000.0,
        t_sc_pk_nm=650.0,
        bearing_pitch_diameter_m=0.052,
        bearing_dynamic_capacity_c_n=28000.0,
        bearing_max_dm_n_mm_rpm=1.8e6,
        rotor_polar_inertia_kg_m2=0.008,
        pole_pairs=4,
    )

    # 1. A1/B2: Realistic rotor with dwell points clear of crossings passes & logs Stage 6 informational notes
    pass_res = evaluate_shaft_and_rotordynamics(
        **base_kw,
        dwell_speeds_rpm=(7000.0, 14000.0, 16000.0),
    )
    assert pass_res.passed is True
    assert set(pass_res.torsional_crossings_rpm) == {1, 2, 6, 12}
    assert pass_res.f_torsional_hz is not None
    expected_n1 = 60.0 * pass_res.f_torsional_hz / (1 * 4)
    expected_n2 = 60.0 * pass_res.f_torsional_hz / (2 * 4)
    expected_n6 = 60.0 * pass_res.f_torsional_hz / (6 * 4)
    expected_n12 = 60.0 * pass_res.f_torsional_hz / (12 * 4)
    assert math.isclose(pass_res.torsional_crossings_rpm[1], expected_n1, rel_tol=1e-9)
    assert math.isclose(pass_res.torsional_crossings_rpm[2], expected_n2, rel_tol=1e-9)
    assert math.isclose(pass_res.torsional_crossings_rpm[6], expected_n6, rel_tol=1e-9)
    assert math.isclose(pass_res.torsional_crossings_rpm[12], expected_n12, rel_tol=1e-9)
    assert len(pass_res.torsional_info_notes) == 4
    assert all("Stage 6" in note for note in pass_res.torsional_info_notes)

    # 2. A1: Dwell speed on crossing fails with message listing order and crossing speed
    fail_res = evaluate_shaft_and_rotordynamics(
        **base_kw,
        dwell_speeds_rpm=(expected_n6, expected_n2),
    )
    assert fail_res.passed is False
    assert any("2*fe" in v and f"{expected_n2:.0f} rpm" in v for v in fail_res.violations)
    assert any("6*fe" in v and f"{expected_n6:.0f} rpm" in v for v in fail_res.violations)

    # 3. B2: 6-phase rotor checks the same {1, 2, 6, 12} orders; slot_ripple_order is informational only
    six_ph = evaluate_shaft_and_rotordynamics(**base_kw, num_phases=6, dwell_speeds_rpm=(7000.0,))
    assert set(six_ph.torsional_crossings_rpm) == {1, 2, 6, 12}
    assert six_ph.passed is True

    expected_n_slot = 60.0 * pass_res.f_torsional_hz / (24 * 4)
    slot_res = evaluate_shaft_and_rotordynamics(
        **base_kw,
        dwell_speeds_rpm=(expected_n_slot, 7000.0),
        slot_ripple_order=24,
    )
    assert slot_res.passed is True
    assert slot_res.slot_ripple_crossing_rpm is not None
    assert math.isclose(slot_res.slot_ripple_crossing_rpm, expected_n_slot, rel_tol=1e-9)
    assert any("24*fe" in note for note in slot_res.torsional_info_notes)

    # 4. A2: Default balance grade is G2.5 (6.25x G0.4 unbalance force)
    omega_max = 20000.0 * 2.0 * math.pi / 60.0
    expected_g25_force = 4.5 * (2.5e-3 / omega_max) * (omega_max**2)
    assert math.isclose(pass_res.unbalance_force_n, expected_g25_force, rel_tol=1e-9)
    g04_res = evaluate_shaft_and_rotordynamics(**base_kw, balance_grade_g_mm_s=0.4)
    assert math.isclose(pass_res.unbalance_force_n / g04_res.unbalance_force_n, 6.25, rel_tol=1e-9)

    # 5. A2: shaft_ultimate_strength_pa requires explicit t_rated_nm
    with pytest.raises(ValueError, match="t_rated_nm"):
        evaluate_shaft_and_rotordynamics(**base_kw, shaft_ultimate_strength_pa=1800e6)
    hcf_zero = evaluate_shaft_and_rotordynamics(**base_kw, shaft_ultimate_strength_pa=1800e6, t_rated_nm=0.0)
    hcf_rated = evaluate_shaft_and_rotordynamics(**base_kw, shaft_ultimate_strength_pa=1800e6, t_rated_nm=250.0)
    assert hcf_zero.fatigue_goodman_sf is not None and hcf_rated.fatigue_goodman_sf is not None
    assert hcf_rated.fatigue_goodman_sf < hcf_zero.fatigue_goodman_sf


def test_cfrp_sleeve_near_zero_radial_stress_treated_as_compressive() -> None:
    """S9: Free-boundary floating-point noise below 1 Pa must not yield a huge finite radial SF."""
    res = evaluate_cfrp_sleeve_4corner(
        r_hub_in_m=0.025,
        r_hub_out_m=0.042,
        r_mag_out_m=0.050,
        r_sleeve_out_m=0.0525,
        stack_length_m=0.140,
        radial_interference_m=0.00025,
        t_cold_c=-20.0,
        t_hot_c=180.0,
        n_overspeed_rpm=18000.0,
        t_sc_pk_nm=500.0,
        hub_density_kg_m3=4430.0,
        hub_youngs_modulus_pa=1.14e11,
        hub_poisson=0.34,
        hub_cte_per_k=8.6e-6,
        mag_density_kg_m3=8300.0,
        mag_youngs_modulus_pa=1.40e11,
        mag_poisson=0.24,
        mag_cte_per_k=1.2e-5,
        mag_compressive_strength_pa=800.0e6,
        sleeve_density_kg_m3=1580.0,
        sleeve_e_hoop_pa=160.0e9,
        sleeve_e_radial_pa=9.5e9,
        sleeve_nu_theta_r=0.28,
        sleeve_cte_hoop_per_k=-2.0e-7,
        sleeve_cte_radial_per_k=3.2e-5,
        sleeve_allowable_hoop_stress_pa=2.1e9,
        sleeve_safety_factor_min=1.5,
        sleeve_allowable_radial_tensile_stress_pa=45.0e6,
        cure_temp_c=None,
    )
    assert res.sigma_radial_tensile_max_pa == 0.0
    assert res.radial_safety_factor_achieved is not None
    assert math.isinf(res.radial_safety_factor_achieved)
    assert res.radial_sf_display == "N/A (compressive)"


def test_dynamic_airgap_net_clearance_closure_and_shrink_fit_adapter() -> None:
    """Group A/B: Net-gap dynamic closure divides by net clearance (not gross gap) and shrink-fit uses shaft OD."""
    from src.cad.geometry_model import build_cad_geometry_from_config
    from src.config_adapters import build_shaft_hub_shrink_fit_kwargs
    from src.config_loader import load_design_requirements

    gap = evaluate_dynamic_airgap_budget(
        g_mech_nominal_m=0.00125,
        stator_bore_sleeve_thickness_m=0.00040,
        rotor_sleeve_thickness_m=0.003,
        rotor_radial_growth_m=0.00020,
        bearing_radial_clearance_m=0.00004,
        shaft_bending_deflection_m=0.000034,
        manufacturing_runout_m=0.00010,
        stator_bore_thermal_growth_m=0.0,
        min_running_clearance_m=0.00025,
    )
    assert gap.net_static_clearance_m == pytest.approx(0.00085, abs=1e-9)
    assert gap.dynamic_closure_only_m == pytest.approx(0.000374, abs=1e-9)
    assert gap.dynamic_closure_pct_of_net_gap == pytest.approx(44.0, rel=1e-3)

    cfg = load_design_requirements(Path(__file__).resolve().parents[1] / "config" / "design_requirements.example.json")
    geom_web = build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.1088,
        rotor_outer_diameter_m=0.106,
        rotor_inner_diameter_m=0.0755,
        active_stack_length_m=0.15,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_body_height_m=0.0218,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        sleeve_thickness_m=0.002,
        shaft_outer_diameter_m=0.048,
        rotor_shaft_interface_type="hub_web",
        hub_web_axial_thickness_m=0.015,
    )
    sf_kw = build_shaft_hub_shrink_fit_kwargs(
        cfg, geom_web, radial_interference_m=2.0e-5, t_sc_pk_nm=500.0
    )
    # Interface MUST be actual shaft OD radius (24.0 mm), never floating hub bore (37.75 mm)
    assert sf_kw["r_interface_m"] == pytest.approx(0.024, abs=1e-9)
    assert sf_kw["fit_length_m"] == pytest.approx(0.015, abs=1e-9)


def test_hub_web_stiffness_matches_thin_ring_limits_and_twin_web_couple() -> None:
    """DEC-075: Verify exact Kolosov-Muskhelishvili/plate stiffness, Mindlin shear & twin-web boost."""
    from src.mechanics.rotor_mechanics import evaluate_hub_web_stiffness

    # Generic synthetic geometry
    a = 0.020
    b = 0.036
    t = 0.018
    e_mod = 1.10e11
    nu = 0.33
    g_mod = e_mod / (2.0 * (1.0 + nu))
    eps = 0.05
    b_thin = a * (1.0 + eps)
    # Thin-ring limit check for torsional stiffness: 4*pi*G*t*a^2*b^2/(b^2-a^2) -> 2*pi*G*t*a^2/eps
    k_thin = evaluate_hub_web_stiffness(a, b_thin, 0.005, e_mod, nu, include_shear_deformation=True)
    k_tor_lim = 2.0 * math.pi * g_mod * 0.005 * (a**2) / eps
    assert k_thin.k_torsional_nm_rad == pytest.approx(k_tor_lim, rel=0.08)
    # Thin-ring limit check for radial stiffness: 2*pi*G*t*kappa/((kappa-1)*eps)
    kap = (3.0 - nu) / (1.0 + nu)
    k_r_lim = 2.0 * math.pi * g_mod * 0.005 * kap / ((kap - 1.0) * eps)
    assert k_thin.k_radial_n_m == pytest.approx(k_r_lim, rel=0.08)

    # Thick web: Mindlin shear must soften tilting stiffness substantially relative to pure Kirchhoff
    k_single = evaluate_hub_web_stiffness(a, b, t, e_mod, nu, web_count=1, include_shear_deformation=True)
    k_no_shear = evaluate_hub_web_stiffness(a, b, t, e_mod, nu, web_count=1, include_shear_deformation=False)
    assert k_single.k_tilting_nm_rad < k_no_shear.k_tilting_nm_rad
    assert k_single.k_tilting_nm_rad == pytest.approx(
        1.0 / (1.0 / k_single.k_tilting_bending_only_nm_rad + 1.0 / k_single.k_tilting_shear_only_nm_rad),
        rel=1e-12,
    )

    # Twin spaced webs dramatically boost tilting stiffness via 0.5 * K_r1 * s^2 couple
    spacing = 0.070
    k_twin = evaluate_hub_web_stiffness(
        a, b, t, e_mod, nu, web_count=2, web_axial_spacing_m=spacing, include_shear_deformation=True
    )
    assert k_twin.k_radial_n_m == pytest.approx(2.0 * k_single.k_radial_n_m, rel=1e-12)
    assert k_twin.k_axial_n_m == pytest.approx(2.0 * k_single.k_axial_n_m, rel=1e-12)
    assert k_twin.k_torsional_nm_rad == pytest.approx(2.0 * k_single.k_torsional_nm_rad, rel=1e-12)
    assert k_twin.k_tilting_nm_rad == pytest.approx(
        2.0 * k_single.k_tilting_nm_rad + 0.5 * k_single.k_radial_n_m * spacing**2,
        rel=1e-12,
    )
    assert k_twin.k_tilting_nm_rad > 10.0 * k_single.k_tilting_nm_rad

    # Lightening knockdown reduces stiffness strictly
    k_light = evaluate_hub_web_stiffness(a, b, t, e_mod, nu, lighten_fraction=0.20)
    assert k_light.k_radial_n_m < k_single.k_radial_n_m
    assert k_light.k_tilting_nm_rad < k_single.k_tilting_nm_rad

    # 4 equally spaced thin webs (total thickness == single web): parallel-axis sum & higher tilting
    t_thin = t / 4.0
    span_4 = 0.120
    k_one_thin = evaluate_hub_web_stiffness(a, b, t_thin, e_mod, nu, web_count=1)
    k_four = evaluate_hub_web_stiffness(a, b, t_thin, e_mod, nu, web_count=4, web_axial_spacing_m=span_4)
    z4 = (-0.060, -0.020, 0.020, 0.060)
    assert k_four.k_radial_n_m == pytest.approx(4.0 * k_one_thin.k_radial_n_m, rel=1e-12)
    assert k_four.k_tilting_nm_rad == pytest.approx(
        4.0 * k_one_thin.k_tilting_nm_rad + k_one_thin.k_radial_n_m * sum(z**2 for z in z4),
        rel=1e-12,
    )
    assert k_four.k_tilting_nm_rad > 5.0 * k_single.k_tilting_nm_rad


def test_coupled_rotordynamics_rigid_uniform_recovers_timoshenko_and_flexible_web_exposes_tilting_mode() -> None:
    """DEC-075: Rigid uniform FE recovers Timoshenko N_cr1; flexible web exposes lower tilting mode."""
    from src.mechanics.rotor_mechanics import (
        evaluate_coupled_rotor_rotordynamics,
        evaluate_hub_web_stiffness,
    )

    # Synthetic uniform shaft benchmark (low shaft density to match lumped Timoshenko formula)
    shaft_ref = evaluate_shaft_and_rotordynamics(
        shaft_outer_diameter_m=0.044,
        shaft_inner_diameter_m=0.016,
        shaft_youngs_modulus_pa=2.05e11,
        shaft_yield_strength_pa=1.2e9,
        bearing_span_m=0.24,
        bearing_radial_stiffness_n_m=2.0e8,
        rotor_effective_mass_kg=5.0,
        n_max_rpm=20000.0,
        n_overspeed_rpm=24000.0,
        t_sc_pk_nm=400.0,
        bearing_pitch_diameter_m=0.055,
        bearing_dynamic_capacity_c_n=30000.0,
        bearing_max_dm_n_mm_rpm=2.0e6,
        shaft_poisson=0.30,
    )
    rigid_fe = evaluate_coupled_rotor_rotordynamics(
        bearing_span_m=0.24,
        bearing_radial_stiffness_n_m=2.0e8,
        shaft_outer_diameter_m=0.044,
        shaft_inner_diameter_m=0.016,
        shaft_youngs_modulus_pa=2.05e11,
        shaft_density_kg_m3=1.0,  # near-massless shaft to compare against single-DOF formula
        rotor_body_mass_kg=5.0,
        rotor_polar_inertia_kg_m2=0.010,
        rotor_transverse_inertia_kg_m2=0.012,
        n_overspeed_rpm=24000.0,
        shaft_poisson=0.30,
        rigid_attachment=True,
    )
    assert rigid_fe.n_cr_trans_bw_rpm is not None
    assert rigid_fe.n_cr_trans_bw_rpm == pytest.approx(shaft_ref.n_cr1_rpm, rel=0.03)

    # Flexible single web on a stepped shaft lowers tilting (conical) critical speed dramatically
    k_soft_web = evaluate_hub_web_stiffness(
        r_shaft_out_m=0.022,
        r_hub_in_m=0.040,
        web_thickness_m=0.012,
        web_youngs_modulus_pa=1.10e11,
        web_poisson=0.33,
        web_count=1,
    )
    flex_single = evaluate_coupled_rotor_rotordynamics(
        bearing_span_m=0.24,
        bearing_radial_stiffness_n_m=2.0e8,
        shaft_outer_diameter_m=0.044,
        shaft_inner_diameter_m=0.016,
        shaft_youngs_modulus_pa=2.05e11,
        shaft_density_kg_m3=7800.0,
        rotor_body_mass_kg=5.0,
        rotor_polar_inertia_kg_m2=0.012,
        rotor_transverse_inertia_kg_m2=0.015,
        n_overspeed_rpm=24000.0,
        web_stiffness=k_soft_web,
        bearing_journal_diameter_m=0.032,
        hub_length_m=0.14,
        bearing_stiffness_sweep_n_m=(1.0e8, 2.0e8, 4.0e8),
    )
    assert flex_single.n_cr_tilting_min_rpm is not None
    assert rigid_fe.n_cr_tilting_min_rpm is not None
    assert flex_single.n_cr_tilting_min_rpm < 0.80 * rigid_fe.n_cr_tilting_min_rpm
    assert len(flex_single.bearing_sweep_results) == 3
    # Bearing stiffness monotonicity on minimum critical speed
    mins = [p.n_cr_min_rpm for p in flex_single.bearing_sweep_results]
    assert all(v is not None for v in mins)
    assert mins[0] <= mins[1] <= mins[2]  # type: ignore[operator]
    assert len(flex_single.campbell_modes_hz["mode_1"]) == len(flex_single.campbell_speeds_rpm)

    # Twin spaced webs raise tilting critical speed well above single web
    k_twin_web = evaluate_hub_web_stiffness(
        r_shaft_out_m=0.022,
        r_hub_in_m=0.040,
        web_thickness_m=0.012,
        web_youngs_modulus_pa=1.10e11,
        web_poisson=0.33,
        web_count=2,
        web_axial_spacing_m=0.080,
    )
    flex_twin = evaluate_coupled_rotor_rotordynamics(
        bearing_span_m=0.24,
        bearing_radial_stiffness_n_m=2.0e8,
        shaft_outer_diameter_m=0.044,
        shaft_inner_diameter_m=0.016,
        shaft_youngs_modulus_pa=2.05e11,
        shaft_density_kg_m3=7800.0,
        rotor_body_mass_kg=5.0,
        rotor_polar_inertia_kg_m2=0.012,
        rotor_transverse_inertia_kg_m2=0.015,
        n_overspeed_rpm=24000.0,
        web_stiffness=k_twin_web,
        bearing_journal_diameter_m=0.032,
        hub_length_m=0.14,
    )
    assert flex_twin.n_cr_tilting_min_rpm is not None
    assert flex_twin.n_cr_tilting_min_rpm > flex_single.n_cr_tilting_min_rpm


def test_unbalance_response_static_couple_combined_and_initial_budget() -> None:
    """DEC-075: G1.0 scales 0.4x G2.5, couple excites tilting, initial budget tracks assumptions."""
    from src.mechanics.rotor_mechanics import (
        estimate_initial_unbalance_budget,
        evaluate_hub_web_stiffness,
        evaluate_unbalance_and_balancing,
    )

    k_web = evaluate_hub_web_stiffness(0.022, 0.038, 0.020, 1.10e11, 0.33, web_count=1)
    unb = evaluate_unbalance_and_balancing(
        bearing_span_m=0.24,
        bearing_radial_stiffness_n_m=2.0e8,
        shaft_outer_diameter_m=0.044,
        shaft_inner_diameter_m=0.016,
        shaft_youngs_modulus_pa=2.05e11,
        shaft_density_kg_m3=7800.0,
        rotor_body_mass_kg=5.0,
        rotor_polar_inertia_kg_m2=0.012,
        rotor_transverse_inertia_kg_m2=0.014,
        hub_length_m=0.14,
        correction_plane_span_m=0.11,
        r_hub_in_m=0.038,
        web_stiffness=k_web,
        web_yield_strength_pa=880e6,
        n_max_rpm=20000.0,
        n_overspeed_rpm=24000.0,
        balance_grades_g_mm_s=(2.5, 1.0),
    )
    assert len(unb.cases) == 12
    # Default modal damping ratio must be tracked as an AssumedProperty
    assert any(a.name == "rotor_modal_damping_ratio" for a in unb.assumptions)

    g25_comb = next(c for c in unb.cases if c.balance_grade_g_mm_s == 2.5 and c.load_case == "combined" and c.speed_rpm == 20000.0)
    g10_comb = next(c for c in unb.cases if c.balance_grade_g_mm_s == 1.0 and c.load_case == "combined" and c.speed_rpm == 20000.0)
    assert g10_comb.bearing_load_max_n == pytest.approx(0.4 * g25_comb.bearing_load_max_n, rel=1e-9)
    assert g10_comb.hub_end_runout_m == pytest.approx(0.4 * g25_comb.hub_end_runout_m, rel=1e-9)
    assert g10_comb.web_von_mises_stress_pa == pytest.approx(0.4 * g25_comb.web_von_mises_stress_pa, rel=1e-9)

    g25_stat = next(c for c in unb.cases if c.balance_grade_g_mm_s == 2.5 and c.load_case == "static" and c.speed_rpm == 20000.0)
    g25_coup = next(c for c in unb.cases if c.balance_grade_g_mm_s == 2.5 and c.load_case == "couple" and c.speed_rpm == 20000.0)
    assert g25_coup.rotor_tilt_rad > g25_stat.rotor_tilt_rad

    bud = estimate_initial_unbalance_budget(
        rotor_body_mass_kg=5.0,
        magnet_total_mass_kg=2.4,
        magnet_segment_count=24,
        r_magnet_cg_m=0.048,
        hub_length_m=0.14,
        r_correction_m=0.036,
        correction_plane_span_m=0.11,
        rotor_polar_inertia_kg_m2=0.012,
        rotor_transverse_inertia_kg_m2=0.014,
        n_max_rpm=20000.0,
    )
    assert 0.0 < bud.static_rss_kg_m <= bud.static_worst_case_kg_m
    assert 0.0 < bud.couple_rss_kg_m2 <= bud.couple_worst_case_kg_m2
    assert bud.correction_mass_per_plane_rss_kg > 0.0
    assert {a.name for a in bud.assumptions} == {
        "unbalance_magnet_mass_scatter_frac",
        "unbalance_magnet_radial_tol_m",
        "unbalance_hub_tir_m",
        "unbalance_shrink_fit_ecc_m",
        "unbalance_shrink_fit_tilt_rad",
    }


def test_hub_axial_growth_profile_belling_and_twin_web_reduction() -> None:
    """DEC-075: Free shell matches 2D plane-stress; single web bells more than twin webs."""
    from src.mechanics.rotor_mechanics import evaluate_hub_axial_growth_profile

    common = dict(
        r_shaft_in_m=0.010,
        r_shaft_out_m=0.022,
        r_hub_in_m=0.036,
        r_hub_out_m=0.042,
        r_mag_out_m=0.052,
        r_sleeve_out_m=0.055,
        stack_length_m=0.140,
        radial_interference_m=0.00024,
        t_cold_c=-30.0,
        t_hot_c=180.0,
        n_max_rpm=20000.0,
        n_overspeed_rpm=24000.0,
        hub_density_kg_m3=4430.0,
        hub_youngs_modulus_pa=1.14e11,
        hub_poisson=0.34,
        hub_cte_per_k=8.6e-6,
        mag_density_kg_m3=8300.0,
        mag_youngs_modulus_pa=1.40e11,
        mag_poisson=0.24,
        mag_cte_per_k=1.3e-5,
        sleeve_density_kg_m3=1580.0,
        sleeve_e_hoop_pa=160.0e9,
        sleeve_e_radial_pa=9.5e9,
        sleeve_nu_theta_r=0.28,
        sleeve_cte_hoop_per_k=-2.0e-7,
        sleeve_cte_radial_per_k=3.2e-5,
        shaft_density_kg_m3=7800.0,
        shaft_youngs_modulus_pa=2.05e11,
        shaft_poisson=0.30,
        shaft_cte_per_k=1.15e-5,
        g_mech_nominal_m=0.0012,
        stator_bore_sleeve_thickness_m=0.0003,
    )
    # 1. Zero-web free shell matches exact 2D plane-stress sleeve outer displacement
    slv_2d = evaluate_cfrp_sleeve_4corner(
        r_hub_in_m=common["r_hub_in_m"],
        r_hub_out_m=common["r_hub_out_m"],
        r_mag_out_m=common["r_mag_out_m"],
        r_sleeve_out_m=common["r_sleeve_out_m"],
        stack_length_m=common["stack_length_m"],
        radial_interference_m=common["radial_interference_m"],
        t_cold_c=common["t_cold_c"],
        t_hot_c=common["t_hot_c"],
        n_overspeed_rpm=common["n_overspeed_rpm"],
        t_sc_pk_nm=400.0,
        hub_density_kg_m3=common["hub_density_kg_m3"],
        hub_youngs_modulus_pa=common["hub_youngs_modulus_pa"],
        hub_poisson=common["hub_poisson"],
        hub_cte_per_k=common["hub_cte_per_k"],
        mag_density_kg_m3=common["mag_density_kg_m3"],
        mag_youngs_modulus_pa=common["mag_youngs_modulus_pa"],
        mag_poisson=common["mag_poisson"],
        mag_cte_per_k=common["mag_cte_per_k"],
        mag_compressive_strength_pa=800e6,
        sleeve_density_kg_m3=common["sleeve_density_kg_m3"],
        sleeve_e_hoop_pa=common["sleeve_e_hoop_pa"],
        sleeve_e_radial_pa=common["sleeve_e_radial_pa"],
        sleeve_nu_theta_r=common["sleeve_nu_theta_r"],
        sleeve_cte_hoop_per_k=common["sleeve_cte_hoop_per_k"],
        sleeve_cte_radial_per_k=common["sleeve_cte_radial_per_k"],
        sleeve_allowable_hoop_stress_pa=2.1e9,
        sleeve_safety_factor_min=1.5,
    )
    free_ax = evaluate_hub_axial_growth_profile(web_thickness_m=0.0, **common)
    c_2d_hot_ov = next(c for c in slv_2d.corners if c.corner_name == "hot_overspeed")
    c_ax_hot_ov = next(c for c in free_ax.corners if c.corner_name == "hot_overspeed")
    assert c_ax_hot_ov.u_sleeve_out_end_m == pytest.approx(c_2d_hot_ov.u_sleeve_out_m, rel=0.01)
    assert abs(c_ax_hot_ov.belling_delta_m) < 1e-8

    # 2. Single central web creates significant differential radial deformation & axial bending stress
    single_ax = evaluate_hub_axial_growth_profile(web_thickness_m=0.020, web_count=1, **common)
    c_single_hot_ov = next(c for c in single_ax.corners if c.corner_name == "hot_overspeed")
    assert abs(c_single_hot_ov.belling_delta_m) > 1.0e-5
    assert c_single_hot_ov.p_hub_magnet_web_pa > c_single_hot_ov.p_hub_magnet_end_pa
    assert c_single_hot_ov.hub_axial_bend_stress_max_pa > 1.0e7
    assert single_ax.min_g_running_end_m is not None
    assert single_ax.max_dynamic_closure_pct is not None

    # 3. Pure centrifugal overspeed belling (u_end > u_web):
    #    end-located twin webs drastically reduce end belling; full-length support eliminates it.
    cent_kw = common | {
        "radial_interference_m": 0.0,
        "t_cold_c": 19.0,
        "t_hot_c": 21.0,
        "n_max_rpm": 30000.0,
        "n_overspeed_rpm": 40000.0,
    }
    single_cent = evaluate_hub_axial_growth_profile(web_thickness_m=0.020, web_count=1, **cent_kw)
    twin_end_cent = evaluate_hub_axial_growth_profile(
        web_thickness_m=0.020, web_count=2, web_axial_spacing_m=0.115, **cent_kw
    )
    full_cent = evaluate_hub_axial_growth_profile(
        web_thickness_m=common["stack_length_m"], web_count=1, **cent_kw
    )
    four_end_cent = evaluate_hub_axial_growth_profile(
        web_thickness_m=0.005, web_count=4, web_axial_spacing_m=0.135, **cent_kw
    )
    assert single_cent.max_belling_delta_m > 1.0e-5
    assert twin_end_cent.max_belling_delta_m < 0.25 * single_cent.max_belling_delta_m
    assert four_end_cent.max_belling_delta_m < 0.25 * single_cent.max_belling_delta_m
    assert abs(full_cent.max_belling_delta_m) < 1.0e-8


def test_shrink_fit_combined_load_bending_edge_gapping_and_fretting() -> None:
    """DEC-075: Zero bending matches axisymmetric slip torque; large couple triggers gapping & fretting."""
    from src.mechanics.rotor_mechanics import evaluate_shrink_fit_combined_load

    base_kw = dict(
        r_inner_id_m=0.010,
        r_interface_m=0.022,
        r_outer_od_m=0.036,
        fit_length_m=0.022,
        radial_interference_m=0.000040,
        t_cold_c=-20.0,
        t_hot_c=160.0,
        inner_density_kg_m3=7800.0,
        inner_e_pa=2.05e11,
        inner_poisson=0.30,
        inner_cte_per_k=1.15e-5,
        inner_yield_pa=1.20e9,
        outer_density_kg_m3=4430.0,
        outer_e_pa=1.14e11,
        outer_poisson=0.34,
        outer_cte_per_k=8.6e-6,
        outer_yield_pa=880e6,
        t_sc_pk_nm=400.0,
        n_overspeed_rpm=22000.0,
        mu_friction=0.15,
        dissimilar_materials=True,
    )
    axi_ref = evaluate_shrink_fits(
        r_inner_id_m=base_kw["r_inner_id_m"],
        r_interface_m=base_kw["r_interface_m"],
        r_outer_od_m=base_kw["r_outer_od_m"],
        fit_length_m=base_kw["fit_length_m"],
        radial_interference_m=base_kw["radial_interference_m"],
        t_cold_c=base_kw["t_cold_c"],
        t_hot_c=base_kw["t_hot_c"],
        inner_density_kg_m3=base_kw["inner_density_kg_m3"],
        inner_e_pa=base_kw["inner_e_pa"],
        inner_poisson=base_kw["inner_poisson"],
        inner_cte_per_k=base_kw["inner_cte_per_k"],
        inner_yield_pa=base_kw["inner_yield_pa"],
        outer_density_kg_m3=base_kw["outer_density_kg_m3"],
        outer_e_pa=base_kw["outer_e_pa"],
        outer_poisson=base_kw["outer_poisson"],
        outer_cte_per_k=base_kw["outer_cte_per_k"],
        outer_yield_pa=base_kw["outer_yield_pa"],
        t_sc_pk_nm=base_kw["t_sc_pk_nm"],
        n_overspeed_rpm=base_kw["n_overspeed_rpm"],
        mu_friction=base_kw["mu_friction"],
    )
    no_bend = evaluate_shrink_fit_combined_load(**base_kw, m_bend_nm=0.0, f_radial_n=0.0)
    assert no_bend.slip_torque_min_nm == pytest.approx(axi_ref.slip_torque_min_nm, rel=1e-12)
    assert no_bend.edge_gapping is False
    assert any(a.name == "shrink_fit_edge_concentration_factor" for a in no_bend.assumptions)

    high_bend = evaluate_shrink_fit_combined_load(**base_kw, m_bend_nm=500.0, f_radial_n=2500.0)
    assert high_bend.p_edge_min_pa < no_bend.p_edge_min_pa
    assert high_bend.p_edge_max_pa > no_bend.p_edge_max_pa
    assert high_bend.edge_gapping is True
    assert high_bend.fretting_risk_flagged is True
    assert high_bend.passed is False
    assert any("Dissimilar material" in n for n in high_bend.fretting_notes)
