"""Unit tests for src/thermal/lptn_model.py (DEC-017)."""

from __future__ import annotations

import math

from pathlib import Path

import pytest

from src.thermal.lptn_model import (
    NODE_NAMES,
    LptnLossInputs,
    LptnParameters,
    airgap_htc_taylor_couette_w_m2k,
    convective_htc_channel_w_m2k,
    coolant_energy_balance,
    estimate_lptn_capacitances_j_k,
    evaluate_cold_soak_hydraulics,
    evaluate_coolant_onb_and_chf_margin,
    homogenized_slot_conductivity_w_mk,
    load_fluid_props_csv,
    slot_hotspot_offset_k,
    solve_lptn_duty_cycle,
    solve_lptn_steady_state,
    solve_lptn_transient,
)


def _baseline_params(k_sleeve: float = 0.65) -> LptnParameters:
    return LptnParameters(
        r_airgap_m=0.055,
        airgap_clearance_m=0.0008,
        stack_length_m=0.140,
        stator_outer_radius_m=0.095,
        housing_outer_radius_m=0.105,
        yoke_thickness_m=0.014,
        tooth_height_m=0.024,
        slot_width_m=0.006,
        slot_height_m=0.022,
        num_slots=24,
        end_winding_overhang_m=0.030,
        rotor_sleeve_thickness_m=0.0025,
        magnet_thickness_m=0.007,
        k_stator_iron_radial_w_mk=32.0,
        k_housing_w_mk=160.0,
        k_slot_axial_w_mk=210.0,
        k_slot_transverse_w_mk=2.2,
        k_slot_liner_w_mk=0.18,
        slot_liner_thickness_m=0.00025,
        k_sleeve_radial_w_mk=k_sleeve,
        k_magnet_radial_w_mk=10.0,
        k_rotor_hub_w_mk=7.0,
        h_contact_stator_housing_w_m2k=4500.0,
        h_coolant_housing_w_m2k=3500.0,
        h_coolant_ew_de_w_m2k=1800.0,
        h_coolant_ew_nde_w_m2k=1800.0,
        h_coolant_in_slot_w_m2k=1200.0,
        in_slot_cooled_area_m2=0.045,
        coolant_inlet_temp_c=65.0,
        coolant_flow_rate_m3_s=3.0e-4,
        max_winding_hotspot_c=200.0,
        t_magnet_max_c=220.0,
        max_sleeve_temp_c=220.0,
        max_bearing_temp_c=150.0,
        rotor_hub_thickness_m=0.015,
    )


def test_homogenized_slot_and_taylor_couette_correlations() -> None:
    kz_hp, kt_hp = homogenized_slot_conductivity_w_mk(0.65, "hairpin")
    kz_lz, kt_lz = homogenized_slot_conductivity_w_mk(0.60, "compacted_litz")
    assert kz_hp > 200.0 and kt_hp > kt_lz
    assert 0.5 < kt_lz < 10.0

    h0, h_conv0, h_rad0 = airgap_htc_taylor_couette_w_m2k(0.054, 0.0008, 0.0)
    h20, h_conv20, _ = airgap_htc_taylor_couette_w_m2k(0.054, 0.0008, 20000.0)
    assert math.isclose(h_conv0, 2.0 * 0.032 / (2.0 * 0.0008), rel_tol=1e-9)
    assert h_rad0 > 0.0 and h20 > h0 and h_conv20 > h_conv0


def test_coolant_energy_balance_and_pressure_drop() -> None:
    res = coolant_energy_balance(
        p_rejected_w=6000.0,
        coolant_inlet_temp_c=65.0,
        flow_rate_m3_s=3.0e-4,
        density_kg_m3=850.0,
        specific_heat_j_kgk=2000.0,
        dynamic_viscosity_pa_s=0.008,
        hydraulic_diameter_m=0.006,
        channel_length_m=1.2,
        n_parallel_channels=2,
    )
    expected_dt = 6000.0 / (0.255 * 2000.0)
    assert math.isclose(res.delta_t_coolant_k, expected_dt, rel_tol=1e-9)
    assert res.t_coolant_out_c > res.t_coolant_mean_c > res.t_coolant_in_c
    assert res.pressure_drop_pa > 0.0 and res.pumping_power_w > 0.0


def test_steady_state_energy_balance_top_bar_cfrp_blanket_and_runaway() -> None:
    params = _baseline_params(k_sleeve=0.65)
    # Top-layer hairpin sees higher AC copper loss than bottom layer
    losses = LptnLossInputs(
        p_cu_slot_bottom_ref_w=900.0,
        p_cu_slot_top_ref_w=2400.0,
        p_cu_ew_de_ref_w=600.0,
        p_cu_ew_nde_ref_w=600.0,
        p_fe_yoke_w=900.0,
        p_fe_teeth_w=1100.0,
        p_rotor_sleeve_w=80.0,
        p_rotor_magnet_w=180.0,
        p_windage_w=350.0,
        p_bearing_total_w=300.0,
        speed_rpm=16000.0,
    )
    ss = solve_lptn_steady_state(params, losses)
    assert ss.passed is True
    assert ss.energy_balance_rel_error < 1e-6
    assert ss.t_slot_top_vs_bottom_delta_k > 5.0  # Top-bar AC loss creates radial gradient
    assert ss.temperatures_c["end_winding_nde"] > ss.temperatures_c["end_winding_de"]

    # Low thermal conductivity CFRP sleeve traps internal rotor magnet losses vs metallic sleeve
    mag_heavy_losses = LptnLossInputs(
        p_cu_slot_bottom_ref_w=900.0,
        p_cu_slot_top_ref_w=2400.0,
        p_cu_ew_de_ref_w=600.0,
        p_cu_ew_nde_ref_w=600.0,
        p_fe_yoke_w=900.0,
        p_fe_teeth_w=1100.0,
        p_rotor_sleeve_w=20.0,
        p_rotor_magnet_w=420.0,
        p_windage_w=80.0,
        p_bearing_total_w=150.0,
        speed_rpm=16000.0,
    )
    ss_cfrp_mag = solve_lptn_steady_state(params, mag_heavy_losses)
    params_metal = _baseline_params(k_sleeve=15.0)
    ss_metal = solve_lptn_steady_state(params_metal, mag_heavy_losses)
    assert ss_cfrp_mag.temperatures_c["rotor_magnet"] > ss_metal.temperatures_c["rotor_magnet"]

    # Extreme poor cooling + high Cu loss triggers thermal runaway or limit violation
    bad_params = LptnParameters(**(params.__dict__ | {"h_coolant_housing_w_m2k": 15.0, "h_coolant_in_slot_w_m2k": 0.0, "h_coolant_ew_de_w_m2k": 15.0, "h_coolant_ew_nde_w_m2k": 15.0}))
    bad_ss = solve_lptn_steady_state(bad_params, losses)
    assert bad_ss.passed is False


def test_transient_peak_pulse_stall_and_heat_soak_back() -> None:
    params = _baseline_params(k_sleeve=0.65)
    cont_losses = LptnLossInputs(
        p_cu_slot_bottom_ref_w=700.0,
        p_cu_slot_top_ref_w=1600.0,
        p_cu_ew_de_ref_w=450.0,
        p_cu_ew_nde_ref_w=450.0,
        p_fe_yoke_w=800.0,
        p_fe_teeth_w=950.0,
        p_rotor_sleeve_w=60.0,
        p_rotor_magnet_w=140.0,
        p_windage_w=300.0,
        p_bearing_total_w=250.0,
        speed_rpm=16000.0,
    )
    ss = solve_lptn_steady_state(params, cont_losses)
    assert ss.passed is True

    peak_losses = LptnLossInputs(
        p_cu_slot_bottom_ref_w=2500.0,
        p_cu_slot_top_ref_w=4800.0,
        p_cu_ew_de_ref_w=1400.0,
        p_cu_ew_nde_ref_w=1400.0,
        p_fe_yoke_w=950.0,
        p_fe_teeth_w=1200.0,
        p_rotor_sleeve_w=90.0,
        p_rotor_magnet_w=220.0,
        p_windage_w=300.0,
        p_bearing_total_w=250.0,
        speed_rpm=16000.0,
    )
    pulse = solve_lptn_transient(
        params, peak_losses, ss.temperatures_c, duration_s=10.0, scenario="peak_pulse"
    )
    assert len(pulse.times_s) == 50
    assert pulse.t_winding_peak_c > ss.t_winding_hotspot_c

    stall = solve_lptn_transient(
        params, cont_losses, ss.temperatures_c, duration_s=5.0, scenario="locked_rotor_stall"
    )
    assert stall.t_winding_peak_c > ss.t_winding_hotspot_c

    # Post-peak heat soak-back from hot stator into cooler rotor when coolant flow drops
    hot_stator_init = dict(ss.temperatures_c)
    hot_stator_init["slot_cu_top"] = 195.0
    hot_stator_init["stator_teeth"] = 185.0
    hot_stator_init["rotor_magnet"] = 120.0
    hot_stator_init["rotor_sleeve"] = 125.0
    soak = solve_lptn_transient(
        params,
        cont_losses,
        hot_stator_init,
        duration_s=120.0,
        scenario="heat_soak_back",
        soak_coolant_flow_factor=0.02,
    )
    assert soak.t_magnet_peak_c > hot_stator_init["rotor_magnet"]
    assert set(soak.final_temperatures_c.keys()) == set(NODE_NAMES)


def test_p0_p1_thermal_fixes_fluid_props_and_duty_cycle() -> None:
    params = _baseline_params(k_sleeve=0.65)
    # 1. Stator bore sleeve thermal barrier increases rotor magnet steady-state temperature
    params_bore = LptnParameters(**(params.__dict__ | {"stator_bore_sleeve_thickness_m": 0.0004}))
    losses_mag = LptnLossInputs(
        p_cu_slot_bottom_ref_w=800.0,
        p_cu_slot_top_ref_w=1600.0,
        p_cu_ew_de_ref_w=450.0,
        p_cu_ew_nde_ref_w=450.0,
        p_fe_yoke_w=800.0,
        p_fe_teeth_w=950.0,
        p_rotor_magnet_w=350.0,
        speed_rpm=16000.0,
    )
    ss_nobore = solve_lptn_steady_state(params, losses_mag)
    ss_bore = solve_lptn_steady_state(params_bore, losses_mag)
    assert ss_bore.temperatures_c["rotor_magnet"] > ss_nobore.temperatures_c["rotor_magnet"]

    # 2. AC copper loss inverse-temperature scaling + Br(T) EM-thermal feedback
    losses_ac = LptnLossInputs(
        p_cu_slot_bottom_ref_w=500.0,
        p_cu_slot_top_ref_w=700.0,
        p_cu_ew_de_ref_w=400.0,
        p_cu_ew_nde_ref_w=400.0,
        p_cu_ac_slot_top_ref_w=1200.0,
        p_fe_yoke_w=800.0,
        p_fe_teeth_w=950.0,
        p_rotor_magnet_w=200.0,
        speed_rpm=16000.0,
    )
    ss_fb = solve_lptn_steady_state(params, losses_ac, br_temp_coef_pct_per_k=-0.11, t_mag_ref_c=100.0)
    assert ss_fb.energy_balance_rel_error < 1e-5

    # 3. Single-phase DC stall heats faster than uniform stall & zeros iron/windage losses
    stall_3ph = solve_lptn_transient(
        params, losses_mag, ss_nobore.temperatures_c, duration_s=5.0, scenario="locked_rotor_stall"
    )
    stall_1ph = solve_lptn_transient(
        params,
        losses_mag,
        ss_nobore.temperatures_c,
        duration_s=5.0,
        scenario="locked_rotor_stall",
        single_phase_stall_concentration=True,
    )
    assert stall_1ph.t_winding_peak_c > stall_3ph.t_winding_peak_c

    # 4. Boiling / coking limit violations
    boil_params = LptnParameters(**(params.__dict__ | {"coolant_max_bulk_temp_c": 66.0}))
    assert solve_lptn_steady_state(boil_params, losses_mag).passed is False

    # 5. Capacitances, slot offset, duty cycle (fluid CSV test lives in dedicated test_dowtherm_fluid_props_csv_cold_soak_and_htc)
    caps = estimate_lptn_capacitances_j_k({name: 1.5 for name in NODE_NAMES})
    assert len(caps) == len(NODE_NAMES) and all(c > 0.0 for c in caps)
    assert slot_hotspot_offset_k(1500.0, 24, 0.006, 0.022, 0.14, 1.5) > 0.0

    dc_res = solve_lptn_duty_cycle(
        params,
        [(5.0, losses_mag), (10.0, losses_ac)],
        ss_nobore.temperatures_c,
        n_cycles=2,
    )
    assert len(dc_res.times_s) == 80
    assert dc_res.t_winding_peak_c > 0.0

    # 6. Outer-rotor topology conductance runs cleanly & uses laminar outer-rotor HTC below Re_g=40,000
    outer_params = LptnParameters(
        **(params.__dict__ | {"flux_direction": "radial_outer_rotor", "stator_outer_radius_m": 0.035, "housing_outer_radius_m": 0.025})
    )
    ss_outer = solve_lptn_steady_state(outer_params, losses_mag)
    assert ss_outer.energy_balance_rel_error < 1e-5
    _, h_in, _ = airgap_htc_taylor_couette_w_m2k(0.055, 0.0008, 20000.0, flux_direction="radial_inner_rotor")
    _, h_out, _ = airgap_htc_taylor_couette_w_m2k(0.055, 0.0008, 20000.0, flux_direction="radial_outer_rotor")
    assert h_out < 0.5 * h_in  # Rayleigh-stabilized laminar outer-rotor vs Taylor-vortex inner-rotor

    # 7. DEC-025: 1-ph stall adiabatic rate ~2x (not 6x), transient boiling check, wetted-node wall film, phase separator
    t_init_cool = {name: params.coolant_inlet_temp_c for name in NODE_NAMES}
    s3_ad = solve_lptn_transient(params, losses_mag, t_init_cool, duration_s=1.0, scenario="locked_rotor_stall")
    s1_ad = solve_lptn_transient(
        params, losses_mag, t_init_cool, duration_s=1.0, scenario="locked_rotor_stall", single_phase_stall_concentration=True
    )
    dt_3ph = s3_ad.final_temperatures_c["slot_cu_top"] - params.coolant_inlet_temp_c
    dt_1ph = s1_ad.final_temperatures_c["slot_cu_top"] - params.coolant_inlet_temp_c
    assert 1.7 * dt_3ph < dt_1ph < 2.3 * dt_3ph

    trans_boil_params = LptnParameters(**(params.__dict__ | {"coolant_max_bulk_temp_c": 66.0}))
    assert solve_lptn_transient(trans_boil_params, losses_mag, ss_nobore.temperatures_c, 5.0).passed is False
    assert solve_lptn_duty_cycle(trans_boil_params, [(5.0, losses_mag)], ss_nobore.temperatures_c).passed is False

    # Housing-jacket-only motor must not falsely fail coolant wall-film limit on unwetted hot copper
    jacket_only = LptnParameters(
        **(params.__dict__ | {
            "h_coolant_ew_de_w_m2k": 0.0, "h_coolant_ew_nde_w_m2k": 0.0,
            "h_coolant_in_slot_w_m2k": 0.0, "coolant_max_wall_film_temp_c": 120.0,
        })
    )
    jacket_losses = LptnLossInputs(
        400.0, 700.0, 200.0, 200.0, p_fe_yoke_w=600.0, p_fe_teeth_w=700.0, speed_rpm=16000.0
    )
    ss_jacket = solve_lptn_steady_state(jacket_only, jacket_losses)
    assert ss_jacket.t_winding_hotspot_c > 120.0
    assert ss_jacket.temperatures_c["housing"] < 120.0
    assert ss_jacket.passed is True

    # Phase separator thermal barrier raises top-vs-bottom slot copper temperature difference
    sep_params = LptnParameters(**(params.__dict__ | {"phase_separator_thickness_m": 0.0005}))
    ss_sep = solve_lptn_steady_state(sep_params, losses_ac)
    assert ss_sep.t_slot_top_vs_bottom_delta_k > ss_nobore.t_slot_top_vs_bottom_delta_k


def test_dec026_tier1_thermal_p0_fixes() -> None:
    params = _baseline_params(k_sleeve=0.65)

    # 1. alpha_20 copper resistivity scaling relative to t_cu_ref_c=180 C (at 100 C, ratio ~ 0.807 not 0.686)
    p_cold_cu = LptnParameters(**(params.__dict__ | {"coolant_inlet_temp_c": 95.0, "h_coolant_housing_w_m2k": 25000.0, "h_coolant_ew_de_w_m2k": 25000.0, "h_coolant_ew_nde_w_m2k": 25000.0, "h_coolant_in_slot_w_m2k": 25000.0}))
    l_cu = LptnLossInputs(1000.0, 1000.0, 500.0, 500.0, t_cu_ref_c=180.0)
    ss_cu = solve_lptn_steady_state(p_cold_cu, l_cu)
    # Near 100 C mean Cu temp, true alpha_20 scaled loss is > 0.78 * 3000 = 2340 W (buggy gave ~ 2060 W)
    assert ss_cu.p_generated_total_w > 2340.0

    # 2. Locked-rotor zero-speed stall zeroes AC copper losses
    l_stall_no_ac = LptnLossInputs(500.0, 500.0, 300.0, 300.0, p_cu_ac_slot_top_ref_w=0.0, speed_rpm=16000.0)
    l_stall_hi_ac = LptnLossInputs(500.0, 500.0, 300.0, 300.0, p_cu_ac_slot_top_ref_w=2500.0, speed_rpm=16000.0)
    st_0 = solve_lptn_transient(params, l_stall_no_ac, {n: 100.0 for n in NODE_NAMES}, 5.0, scenario="locked_rotor_stall")
    st_ac = solve_lptn_transient(params, l_stall_hi_ac, {n: 100.0 for n in NODE_NAMES}, 5.0, scenario="locked_rotor_stall")
    assert math.isclose(st_ac.t_winding_peak_c, st_0.t_winding_peak_c, rel_tol=1e-12)

    # 3. Rectangular channel_cross_section_area_m2 halves velocity vs pi*d_h^2/4 when A_rect = 2*A_circ
    d_h = 0.0048
    a_circ = 0.25 * math.pi * d_h**2
    c_circ = coolant_energy_balance(5000.0, 65.0, 3e-4, 850.0, 2000.0, 0.008, d_h, 1.2, n_parallel_channels=2)
    c_rect = coolant_energy_balance(
        5000.0, 65.0, 3e-4, 850.0, 2000.0, 0.008, d_h, 1.2, n_parallel_channels=2, channel_cross_section_area_m2=2.0 * a_circ
    )
    assert math.isclose(c_rect.velocity_m_s, 0.5 * c_circ.velocity_m_s, rel_tol=1e-12)
    assert c_rect.pressure_drop_pa < c_circ.pressure_drop_pa

    # 4. housing_coolant_wetted_area_m2 reduces sink conductance when < outer cylinder, & slot_hotspot_offset_k is enforced
    p_wetted = LptnParameters(**(params.__dict__ | {"housing_coolant_wetted_area_m2": 0.020}))
    l_base = LptnLossInputs(900.0, 2400.0, 600.0, 600.0, p_fe_yoke_w=900.0, p_fe_teeth_w=1100.0, speed_rpm=16000.0)
    ss_full = solve_lptn_steady_state(params, l_base)
    ss_wet = solve_lptn_steady_state(p_wetted, l_base)
    assert ss_wet.temperatures_c["housing"] > ss_full.temperatures_c["housing"]
    assert ss_full.t_winding_hotspot_c > ss_full.temperatures_c["slot_cu_top"]

    t_mid = 0.5 * (ss_full.temperatures_c["slot_cu_top"] + ss_full.t_winding_hotspot_c)
    p_tight = LptnParameters(**(params.__dict__ | {"max_winding_hotspot_c": t_mid}))
    assert solve_lptn_steady_state(p_tight, l_base).passed is False


def test_dec027_tier2_thermal_p1_upgrades() -> None:
    # 1. Smooth outer-rotor air-gap Nu transition across Re_g = 30k..50k + realistic hairpin k_t < 3.5
    _, kt_hp = homogenized_slot_conductivity_w_mk(0.65, "hairpin")
    assert 2.0 < kt_hp < 3.5

    r_rot, g_gap, nu_air = 0.060, 0.001, 2.6e-5
    rpm_30k = (30000.0 * nu_air / (r_rot * g_gap)) * 60.0 / (2.0 * math.pi)
    rpm_40k = (40000.0 * nu_air / (r_rot * g_gap)) * 60.0 / (2.0 * math.pi)
    rpm_50k = (50000.0 * nu_air / (r_rot * g_gap)) * 60.0 / (2.0 * math.pi)
    _, h30, _ = airgap_htc_taylor_couette_w_m2k(r_rot, g_gap, rpm_30k, flux_direction="radial_outer_rotor")
    _, h40, _ = airgap_htc_taylor_couette_w_m2k(r_rot, g_gap, rpm_40k, flux_direction="radial_outer_rotor")
    _, h50, _ = airgap_htc_taylor_couette_w_m2k(r_rot, g_gap, rpm_50k, flux_direction="radial_outer_rotor")
    assert h30 < h40 < h50 and (h40 / h30) < 0.7 * (h50 / h30)

    # 2. Periodic duty-cycle convergence
    params = _baseline_params(k_sleeve=0.65)
    l_seg = LptnLossInputs(
        500.0, 900.0, 300.0, 300.0,
        p_fe_yoke_w=500.0, p_fe_teeth_w=600.0,
        p_rotor_sleeve_w=60.0, p_rotor_magnet_w=120.0,
        speed_rpm=12000.0,
    )
    dc_short = solve_lptn_duty_cycle(
        params, [(30.0, l_seg)], {n: 65.0 for n in NODE_NAMES},
        n_cycles=2, points_per_segment=10, converge_periodic=False,
    )
    dc_conv = solve_lptn_duty_cycle(
        params, [(30.0, l_seg)], {n: 65.0 for n in NODE_NAMES},
        n_cycles=2, points_per_segment=10, converge_periodic=True, periodic_tol_k=0.5, max_periodic_cycles=25,
    )
    assert len(dc_conv.times_s) > len(dc_short.times_s)
    assert dc_conv.final_temperatures_c["rotor_magnet"] > dc_short.final_temperatures_c["rotor_magnet"]
    assert dc_conv.final_temperatures_c["rotor_magnet"] > 75.0

    # 3. Bergles-Rohsenow ONB & CHF boiling margin
    onb_ok = evaluate_coolant_onb_and_chf_margin(3000.0, 0.05, 95.0, system_pressure_pa=1.5e5, fluid_family="water_glycol")
    onb_bad = evaluate_coolant_onb_and_chf_margin(25000.0, 0.05, 130.0, system_pressure_pa=1.2e5, fluid_family="water_glycol")
    assert onb_ok.passed is True and onb_bad.passed is False


def test_dec028_closure_thermal_fixes() -> None:
    # TH3: Outer-rotor airgap HTC must never exceed centrifugally unstable inner-rotor Taylor-vortex HTC
    r_big, g_big, nu_air = 0.150, 0.002, 2.6e-5
    for re_tgt in (30000.0, 40000.0, 50000.0):
        rpm_tgt = (re_tgt * nu_air / (r_big * g_big)) * 60.0 / (2.0 * math.pi)
        _, h_in, _ = airgap_htc_taylor_couette_w_m2k(r_big, g_big, rpm_tgt, flux_direction="radial_inner_rotor")
        _, h_out, _ = airgap_htc_taylor_couette_w_m2k(r_big, g_big, rpm_tgt, flux_direction="radial_outer_rotor")
        assert h_out <= h_in + 1e-9

    # TH2: Unconverged periodic duty cycle must fail rather than silently pass
    params = _baseline_params(k_sleeve=0.65)
    l_hot = LptnLossInputs(
        600.0, 1100.0, 350.0, 350.0, p_fe_yoke_w=600.0, p_fe_teeth_w=700.0, p_rotor_magnet_w=180.0, speed_rpm=12000.0
    )
    dc_unconv = solve_lptn_duty_cycle(
        params, [(10.0, l_hot)], {n: 65.0 for n in NODE_NAMES},
        n_cycles=1, points_per_segment=5, converge_periodic=True, periodic_tol_k=0.01, max_periodic_cycles=2,
    )
    assert dc_unconv.passed is False
    assert any("did not converge" in v for v in dc_unconv.violations)

    # TH4: Non-circular rectangular channel area forwarded through LptnParameters and evaluate_cold_soak_hydraulics
    area_rect = 0.020 * 0.003
    dh_rect = 4.0 * area_rect / (2.0 * (0.020 + 0.003))
    p_circ = LptnParameters(**(params.__dict__ | {"coolant_channel_dh_m": dh_rect}))
    p_rect = LptnParameters(**(params.__dict__ | {
        "coolant_channel_dh_m": dh_rect,
        "coolant_channel_cross_section_area_m2": area_rect,
        "coolant_laminar_poiseuille_f_re": 82.0,
    }))
    ss_circ = solve_lptn_steady_state(p_circ, l_hot)
    ss_rect = solve_lptn_steady_state(p_rect, l_hot)
    assert ss_rect.coolant.pressure_drop_pa < 0.35 * ss_circ.coolant.pressure_drop_pa

    from src.thermal.lptn_model import FluidProperties
    fp_cold = FluidProperties(
        temp_c=-20.0,
        density_kg_m3=920.0,
        specific_heat_j_kgk=1900.0,
        dynamic_viscosity_pa_s=0.08,
        kinematic_viscosity_m2_s=0.08 / 920.0,
        thermal_conductivity_w_mk=0.14,
        prandtl_number=0.08 * 1900.0 / 0.14,
    )
    cs_circ = evaluate_cold_soak_hydraulics(3.0e-4, fp_cold, dh_rect, 1.2, n_parallel_channels=2)
    cs_rect = evaluate_cold_soak_hydraulics(
        3.0e-4, fp_cold, dh_rect, 1.2, n_parallel_channels=2, channel_cross_section_area_m2=area_rect, laminar_poiseuille_f_re=82.0
    )
    assert cs_rect.pressure_drop_pa < 0.55 * cs_circ.pressure_drop_pa


def test_lptn_ambient_housing_sink_excluded_from_coolant_and_persists_pump_off() -> None:
    """A4: Exterior ambient air sink is excluded from coolant delta-T and stays active when pump is off."""
    base = _baseline_params(k_sleeve=0.65)
    p_non_jacket = LptnParameters(
        **(
            base.__dict__
            | {
                "h_coolant_housing_w_m2k": 0.0,
                "h_ambient_housing_w_m2k": 20.0,
                "t_ambient_c": 25.0,
            }
        )
    )
    losses = LptnLossInputs(
        900.0, 2400.0, 600.0, 600.0, p_fe_yoke_w=900.0, p_fe_teeth_w=1100.0, speed_rpm=16000.0
    )
    ss = solve_lptn_steady_state(p_non_jacket, losses)
    assert ss.energy_balance_rel_error < 1e-6
    assert ss.p_rejected_ambient_w > 0.0

    m_dot_cp = ss.coolant.mass_flow_kg_s * p_non_jacket.coolant_specific_heat_j_kgk  # type: ignore[operator]
    expected_dt = (ss.p_generated_total_w - ss.p_rejected_ambient_w) / m_dot_cp
    all_to_coolant_dt = ss.p_generated_total_w / m_dot_cp
    assert math.isclose(ss.coolant.delta_t_coolant_k, expected_dt, rel_tol=1e-6)
    assert ss.coolant.delta_t_coolant_k < all_to_coolant_dt

    # Pump-off heat soak-back: ambient housing convection remains active even at flow=0
    p_no_amb = LptnParameters(
        **(base.__dict__ | {"h_coolant_housing_w_m2k": 0.0, "h_ambient_housing_w_m2k": 0.0})
    )
    soak_init = dict(ss.temperatures_c)
    soak_init["housing"] = 120.0
    soak_amb = solve_lptn_transient(
        p_non_jacket, losses, soak_init, duration_s=300.0, scenario="heat_soak_back", soak_coolant_flow_factor=0.0
    )
    soak_no_amb = solve_lptn_transient(
        p_no_amb, losses, soak_init, duration_s=300.0, scenario="heat_soak_back", soak_coolant_flow_factor=0.0
    )
    assert soak_amb.final_temperatures_c["housing"] < soak_no_amb.final_temperatures_c["housing"] - 1.0


def test_dowtherm_fluid_props_csv_cold_soak_and_htc() -> None:
    """Real DOWTHERM SR-1 fluid CSV resolves project-first and verifies cold-soak viscosity and HTC."""
    from src.materials.helpers import resolve_material_csv

    project_root = Path(__file__).resolve().parents[1]
    fluid_csv = resolve_material_csv(project_root, "dow_dowtherm_sr1_50pct_fluid_props.csv")
    if fluid_csv is None:
        pytest.skip(
            "dow_dowtherm_sr1_50pct_fluid_props.csv not locked in project data/materials/ "
            "(lock with python3 scripts/lock_materials.py add dow_dowtherm_sr1_50pct)"
        )
    fp_cold = load_fluid_props_csv(fluid_csv, -20.0)
    fp_hot = load_fluid_props_csv(fluid_csv, 80.0)
    assert fp_cold.dynamic_viscosity_pa_s > 5.0 * fp_hot.dynamic_viscosity_pa_s
    cold_audit = evaluate_cold_soak_hydraulics(
        3.0e-4, fp_cold, 0.004, 1.5, n_parallel_channels=2, max_pressure_drop_pa=5000.0
    )
    assert cold_audit.passed is False
    h_ch = convective_htc_channel_w_m2k(5000.0, fp_hot.prandtl_number, fp_hot.thermal_conductivity_w_mk, 0.006, 1.2)
    assert h_ch > 500.0


def test_fe_s13_lptn_shortlist_filters_rank1_and_promotes_rank3() -> None:
    """Verify Rank #1 trips transient wall-film/stall while promoted Rank #3 passes all LPTN gates."""
    import json
    from src.config_loader import load_design_requirements
    from src.thermal.lptn_prescreening import (
        DEFAULT_CONFIG_PATH,
        DEFAULT_SELECTED_JSON_PATH,
        DEFAULT_TOP_JSON_PATH,
        run_lptn_prescreening,
    )

    cfg = load_design_requirements(DEFAULT_CONFIG_PATH)
    top_r1 = json.loads(DEFAULT_TOP_JSON_PATH.read_text(encoding="utf-8"))
    win_r3 = json.loads(DEFAULT_SELECTED_JSON_PATH.read_text(encoding="utf-8"))

    res_r1 = run_lptn_prescreening(cfg, top_r1)
    assert res_r1.ss_180kw_base.passed
    assert not res_r1.all_passed
    assert not res_r1.tr_stall_3s.passed

    res_r3 = run_lptn_prescreening(
        cfg,
        win_r3,
        p_contact_stator_housing_pa=win_r3["p_contact_stator_housing_hot_pa"],
    )
    assert res_r3.all_passed
    assert res_r3.params.k_rotor_hub_w_mk == pytest.approx(7.0)
    assert res_r3.ss_180kw_base.energy_balance_rel_error < 1e-4
    assert res_r3.tr_peak_from_180kw.t_winding_peak_c <= cfg.winding_and_cooling.max_winding_hotspot_c
    assert res_r3.tr_stall_3s.t_winding_peak_c <= cfg.winding_and_cooling.max_winding_hotspot_c
    assert res_r3.tr_duty_cycle.passed
    assert res_r3.cold_soak_0c.passed
    assert res_r3.cold_soak_neg20c.passed
    assert res_r3.onb_chf_ss.passed


def test_load_fluid_props_csv_smoke_on_locked_dowtherm() -> None:
    """Confirm shipped load_fluid_props_csv() reads locked DOWTHERM SR-1 50% SI CSV."""
    from src.thermal.lptn_prescreening import PROJECT_ROOT

    csv_path = PROJECT_ROOT / "data" / "materials" / "dow_dowtherm_sr1_50pct_fluid_props.csv"
    if not csv_path.is_file():
        pytest.skip("dow_dowtherm_sr1_50pct_fluid_props.csv not locked (project uses castrol_on_dc15)")
    fp = load_fluid_props_csv(csv_path, 60.0)
    assert fp.density_kg_m3 > 0.0
    assert fp.specific_heat_j_kgk > 0.0
    assert fp.thermal_conductivity_w_mk > 0.0
    assert fp.dynamic_viscosity_pa_s > 0.0
    assert fp.kinematic_viscosity_m2_s > 0.0
    assert fp.prandtl_number > 0.0
