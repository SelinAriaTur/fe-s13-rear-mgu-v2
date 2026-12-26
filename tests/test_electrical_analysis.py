"""Unit tests for src/sizing/electrical_analysis.py (DEC-015)."""

from __future__ import annotations

import math

import pytest

from src.sizing.electrical_analysis import (
    adiabatic_copper_temp_rise_k,
    copper_resistivity_ohm_m,
    estimate_end_winding_rl,
    estimate_motor_parasitic_capacitances,
    estimate_pwm_and_dclink_ripple,
    evaluate_ac_copper_loss,
    evaluate_dq_voltage_speed_reachability,
    evaluate_hv_creepage_clearance,
    evaluate_insulation_pdiv,
    evaluate_inter_turn_short_circuit,
    evaluate_inverter_electrical_fit,
    evaluate_inverter_loss_and_soa,
    evaluate_parallel_path_eccentricity_unbalance,
    evaluate_sensor_angle_and_bvr,
    evaluate_six_phase_xy_subspace,
    evaluate_ucg_and_mtpv_envelope,
    evaluate_winding_harmonics_and_transposition,
    evaluate_winding_layout,
    evaluate_winding_loading,
)


def test_copper_resistivity_hot_and_cold() -> None:
    rho_20 = copper_resistivity_ohm_m(20.0)
    rho_180 = copper_resistivity_ohm_m(180.0)
    rho_m40 = copper_resistivity_ohm_m(-40.0)
    assert math.isclose(rho_20, 1.7241e-8, rel_tol=1e-9)
    assert math.isclose(rho_180, 1.7241e-8 * (1.0 + 0.00393 * 160.0), rel_tol=1e-9)
    assert math.isclose(rho_m40, 1.7241e-8 * (1.0 - 0.00393 * 60.0), rel_tol=1e-9)
    assert rho_m40 < rho_20 < rho_180


def test_winding_loading_star_delta_jcu_and_kcu() -> None:
    star = evaluate_winding_loading(
        i_line_cont_arms=350.0,
        i_line_peak_arms=600.0,
        winding_connection="star_isolated",
        num_phases=3,
        num_slots=24,
        turns_per_coil=2,
        coils_per_slot_layers=2,
        parallel_paths=2,
        slot_area_gross_m2=65e-6,
        slot_perimeter_m=0.038,
        slot_liner_thickness_m=0.00025,
        phase_separator_thickness_m=0.00025,
        wedge_height_m=0.001,
        slot_width_opening_m=0.004,
        in_slot_cooling_area_fraction=0.08,
        insulation_fill_ratio=0.80,
        airgap_diameter_m=0.140,
        packing_efficiency_max=0.72,
        max_cont_current_density_a_m2=28.0e6,
        max_peak_current_density_a_m2=45.0e6,
        max_aj_product_a2_m3=5.0e12,
    )
    assert star.passed is True
    assert 0.50 < star.k_cu_net < 0.72
    assert star.j_cu_cont_a_m2 < 28.0e6
    assert star.j_cu_peak_a_m2 < 45.0e6

    delta = evaluate_winding_loading(
        i_line_cont_arms=350.0,
        i_line_peak_arms=600.0,
        winding_connection="delta",
        num_phases=3,
        num_slots=24,
        turns_per_coil=2,
        coils_per_slot_layers=2,
        parallel_paths=2,
        slot_area_gross_m2=65e-6,
        slot_perimeter_m=0.038,
        slot_liner_thickness_m=0.00025,
        phase_separator_thickness_m=0.00025,
        wedge_height_m=0.001,
        slot_width_opening_m=0.004,
        in_slot_cooling_area_fraction=0.08,
        insulation_fill_ratio=0.80,
        airgap_diameter_m=0.140,
        packing_efficiency_max=0.72,
        max_cont_current_density_a_m2=28.0e6,
    )
    assert math.isclose(delta.i_winding_cont_arms, star.i_winding_cont_arms / math.sqrt(3.0), rel_tol=1e-9)
    assert math.isclose(delta.j_cu_cont_a_m2, star.j_cu_cont_a_m2 / math.sqrt(3.0), rel_tol=1e-9)

    over_j = evaluate_winding_loading(
        i_line_cont_arms=500.0,
        i_line_peak_arms=900.0,
        winding_connection="star_isolated",
        num_phases=3,
        num_slots=24,
        turns_per_coil=2,
        coils_per_slot_layers=2,
        parallel_paths=1,
        slot_area_gross_m2=65e-6,
        slot_perimeter_m=0.038,
        slot_liner_thickness_m=0.00025,
        phase_separator_thickness_m=0.00025,
        wedge_height_m=0.001,
        slot_width_opening_m=0.004,
        in_slot_cooling_area_fraction=0.08,
        insulation_fill_ratio=0.80,
        airgap_diameter_m=0.140,
        packing_efficiency_max=0.72,
        max_cont_current_density_a_m2=20.0e6,
        max_peak_current_density_a_m2=25.0e6,
        max_aj_product_a2_m3=1.0e11,
    )
    assert over_j.passed is False
    assert len(over_j.violations) == 3


@pytest.mark.parametrize(
    ("slots", "poles", "phases", "span", "expected_kw"),
    [
        (12, 5, 3, 1, 0.9330),
        (12, 4, 3, 1, 0.8660),
        (48, 4, 3, 6, 0.9659),
        (48, 4, 6, 6, 1.0000),
        (9, 4, 3, 1, 0.9452),
    ],
)
def test_winding_layout_textbook_factors(
    slots: int, poles: int, phases: int, span: int, expected_kw: float
) -> None:
    res = evaluate_winding_layout(
        num_slots=slots,
        pole_pairs=poles,
        num_phases=phases,
        coil_span_slots=span,
        parallel_paths=1,
        winding_connection="star_isolated",
    )
    assert res.passed is True
    assert math.isclose(res.k_w1, expected_kw, abs_tol=1e-4)


def test_winding_layout_rejects_invalid_symmetry_and_paths() -> None:
    bad_6ph = evaluate_winding_layout(
        num_slots=48,
        pole_pairs=4,
        num_phases=6,
        coil_span_slots=6,
        parallel_paths=3,
        winding_connection="delta",
        parallel_paths_max=2,
    )
    assert bad_6ph.passed is False
    assert len(bad_6ph.violations) == 3  # non-star_isolated, path=3 !| 8, path=3 > max=2


def test_ac_copper_loss_dowell_hairpin_and_litz() -> None:
    hp = evaluate_ac_copper_loss(
        conductor_type="hairpin",
        strand_or_bar_height_m=0.0025,
        slot_width_m=0.006,
        frequency_hz=1200.0,
        temp_c=180.0,
        n_layers_radial=4,
        f_sw_hz=24000.0,
        i_ripple_to_fund_ratio=0.05,
    )
    assert hp.requires_2d_fea_eddy_check is True
    assert len(hp.k_ac_per_layer) == 4
    assert hp.k_ac_per_layer[0] < hp.k_ac_per_layer[1] < hp.k_ac_per_layer[2] < hp.k_ac_per_layer[3]
    assert hp.k_ac_top_layer > 1.7 * hp.k_ac_slot_avg
    assert hp.k_ac_top_layer > 3.5 * hp.k_ac_per_layer[0]
    assert hp.k_ac_total_fund < hp.k_ac_slot_avg
    assert hp.k_ac_pwm_slot_avg is not None and hp.k_ac_pwm_slot_avg > hp.k_ac_slot_avg

    litz = evaluate_ac_copper_loss(
        conductor_type="compacted_litz",
        strand_or_bar_height_m=0.00015,
        slot_width_m=0.006,
        frequency_hz=1500.0,
        temp_c=180.0,
        n_strands_total_in_slot=120,
        f_sw_hz=20000.0,
        i_ripple_to_fund_ratio=0.08,
    )
    assert litz.requires_2d_fea_eddy_check is False
    assert 1.0 < litz.k_ac_slot_avg < 1.05
    assert litz.k_ac_pwm_slot_avg is not None and litz.k_ac_pwm_slot_avg > litz.k_ac_slot_avg
    assert litz.pwm_loss_fraction_of_dc > 0.0


def test_insulation_pdiv_audit() -> None:
    ok = evaluate_insulation_pdiv(v_dc_bus_max_v=800.0, pdiv_min_v_pk=1700.0)
    assert ok.passed is True
    assert math.isclose(ok.v_terminal_surge_v_pk, 1280.0)
    assert math.isclose(ok.v_pdiv_required_v_pk, 1600.0)

    bad = evaluate_insulation_pdiv(
        v_dc_bus_max_v=1000.0,
        pdiv_min_v_pk=1500.0,
        max_voltage_overshoot_factor=1.6,
        insulation_pdiv_rated_v_pk=1400.0,
    )
    assert bad.passed is False
    assert len(bad.violations) == 2


def test_adiabatic_copper_temp_rise() -> None:
    dt_short, t_short, ok_short = adiabatic_copper_temp_rise_k(
        j_cu_rms_a_m2=10e6,
        duration_s=0.1,
        initial_temp_c=20.0,
        max_allowable_temp_c=200.0,
    )
    lin_est = (1.7241e-8 * (10e6**2) * 0.1) / (8960.0 * 385.0)
    assert math.isclose(dt_short, lin_est, rel_tol=1e-3)
    assert t_short < 25.0 and ok_short is True

    dt_fault, t_fault, ok_fault = adiabatic_copper_temp_rise_k(
        j_cu_rms_a_m2=120e6,
        duration_s=1.0,
        initial_temp_c=150.0,
        max_allowable_temp_c=220.0,
    )
    lin_fault = (1.7241e-8 * (1.0 + 0.00393 * 130.0) * (120e6**2) * 1.0) / (8960.0 * 385.0)
    assert dt_fault > lin_fault  # positive alpha_Cu amplifies adiabatic rise
    assert t_fault > 220.0 and ok_fault is False


def test_inverter_electrical_fit_3ph_vs_6ph() -> None:
    fit_3 = evaluate_inverter_electrical_fit(
        p_mech_w=200000.0,
        efficiency_est=0.96,
        v_dc_bus_min_v=650.0,
        inverter_modulation_index_max=0.95,
        i_phase_limit_arms=350.0,
        num_phases=3,
        power_factor=0.88,
        f_switching_pwm_hz=24000.0,
        f_elec_max_hz=1500.0,
        min_pwm_to_fund_ratio=12.0,
        min_power_factor_rated=0.85,
    )
    fit_6 = evaluate_inverter_electrical_fit(
        p_mech_w=200000.0,
        efficiency_est=0.96,
        v_dc_bus_min_v=650.0,
        inverter_modulation_index_max=0.95,
        i_phase_limit_arms=350.0,
        num_phases=6,
        power_factor=0.88,
        f_switching_pwm_hz=24000.0,
        f_elec_max_hz=1500.0,
        min_pwm_to_fund_ratio=12.0,
        min_power_factor_rated=0.85,
    )
    assert fit_3.passed is True
    assert fit_6.passed is True
    assert math.isclose(fit_6.i_line_req_arms, fit_3.i_line_req_arms / 2.0, rel_tol=1e-9)
    assert fit_3.bearing_edm_mitigation_required is True

    bad_pf = evaluate_inverter_electrical_fit(
        p_mech_w=200000.0,
        efficiency_est=0.96,
        v_dc_bus_min_v=650.0,
        inverter_modulation_index_max=0.95,
        i_phase_limit_arms=300.0,
        num_phases=3,
        power_factor=0.70,
        f_switching_pwm_hz=15000.0,
        f_elec_max_hz=1500.0,
        min_pwm_to_fund_ratio=12.0,
        min_power_factor_rated=0.85,
    )
    assert bad_pf.passed is False
    assert len(bad_pf.violations) == 3


def test_sullivan_proximity_exact_constant_and_high_u_asymptote() -> None:
    rho = copper_resistivity_ohm_m(180.0)
    freq = 1500.0
    delta = math.sqrt(rho / (math.pi * freq * 4.0e-7 * math.pi))
    d = 0.00015
    w_slot = 0.006
    n_strands = 120
    litz = evaluate_ac_copper_loss(
        conductor_type="compacted_litz",
        strand_or_bar_height_m=d,
        slot_width_m=w_slot,
        frequency_hz=freq,
        temp_c=180.0,
        n_strands_total_in_slot=n_strands,
    )
    u = d / delta
    geom_fill = (n_strands * d) / w_slot
    expected_skin = (u**4 / 768.0) / (1.0 + u**3 / 192.0)
    expected_prox = (math.pi**2) * ((u**4 / 192.0) / (1.0 + u**3 / 32.0)) * (geom_fill**2)
    assert math.isclose(litz.k_ac_slot_avg, 1.0 + expected_skin + expected_prox, rel_tol=1e-12)
    # Confirm pi^2/192 (NOT pi^2/384) dominates at low u
    old_half_err = 1.0 + (u**4 / 768.0) + ((math.pi**2) / 384.0) * (u**4) * (geom_fill**2)
    assert (litz.k_ac_slot_avg - 1.0) > 1.8 * (old_half_err - 1.0)

    # Thick strand at high frequency (u > 2) must stay bounded rather than exploding as u^4
    thick = evaluate_ac_copper_loss(
        conductor_type="stranded",
        strand_or_bar_height_m=0.002,
        slot_width_m=0.006,
        frequency_hz=24000.0,
        temp_c=180.0,
        n_strands_total_in_slot=6,
    )
    u_thick = 0.002 / thick.skin_depth_fund_m
    assert u_thick > 2.0
    assert thick.k_ac_slot_avg < 100.0  # u^4 polynomial would blow up past 1,500


def test_inverter_fit_regen_mode_and_vdc_max_edm_trigger() -> None:
    drive = evaluate_inverter_electrical_fit(
        p_mech_w=200000.0,
        efficiency_est=0.95,
        v_dc_bus_min_v=360.0,
        v_dc_bus_max_v=800.0,
        inverter_modulation_index_max=0.95,
        i_phase_limit_arms=700.0,
        num_phases=3,
        power_factor=0.90,
        f_switching_pwm_hz=20000.0,
        f_elec_max_hz=1200.0,
        min_pwm_to_fund_ratio=12.0,
        mode="drive",
    )
    regen = evaluate_inverter_electrical_fit(
        p_mech_w=200000.0,
        efficiency_est=0.95,
        v_dc_bus_min_v=360.0,
        v_dc_bus_max_v=800.0,
        inverter_modulation_index_max=0.95,
        i_phase_limit_arms=700.0,
        num_phases=3,
        power_factor=0.90,
        f_switching_pwm_hz=20000.0,
        f_elec_max_hz=1200.0,
        min_pwm_to_fund_ratio=12.0,
        mode="regen",
    )
    assert math.isclose(drive.p_elec_w, 200000.0 / 0.95, rel_tol=1e-12)
    assert math.isclose(regen.p_elec_w, 200000.0 * 0.95, rel_tol=1e-12)
    assert regen.i_line_req_arms < drive.i_line_req_arms
    assert drive.bearing_edm_mitigation_required is True
    assert regen.bearing_edm_mitigation_required is True


def test_end_winding_rl_and_pwm_dclink_ripple() -> None:
    ew = estimate_end_winding_rl(
        num_slots=24,
        pole_pairs=4,
        num_phases=3,
        coil_span_slots=3,
        turns_per_coil=2,
        coils_per_slot_layers=2,
        parallel_paths=2,
        airgap_diameter_m=0.14,
        slot_height_m=0.022,
        stack_length_m=0.14,
        end_winding_overhang_m=0.03,
        a_cu_turn_m2=10e-6,
        temp_c=180.0,
    )
    assert ew.r_ew_phase_ohm > 0.0 and ew.l_ew_phase_h > 0.0
    assert ew.ew_to_slot_length_ratio > 0.3

    rip_3 = estimate_pwm_and_dclink_ripple(800.0, 0.90, 24000.0, 1.5e-4, 300.0, 0.90, num_phases=3)
    rip_6_int = estimate_pwm_and_dclink_ripple(
        800.0, 0.90, 24000.0, 1.5e-4, 150.0, 0.90, num_phases=6, interleaved_pwm=True
    )
    rip_6_no = estimate_pwm_and_dclink_ripple(
        800.0, 0.90, 24000.0, 1.5e-4, 150.0, 0.90, num_phases=6, interleaved_pwm=False
    )
    assert rip_3.delta_i_pp_max_a > 0.0 and 0.0 < rip_3.i_ripple_to_fund_ratio < 0.25
    assert rip_6_int.i_dclink_cap_rms_a < rip_6_no.i_dclink_cap_rms_a


def test_winding_harmonics_transposition_paschen_creepage_inverter_soa_and_bvr() -> None:
    # Star-of-slots fundamental must match textbook k_w1 across integer & fractional slots
    for qs, p, ph, span, kw_exp in [
        (12, 5, 3, 1, 0.9330),
        (48, 4, 3, 6, 0.9659),
        (48, 4, 6, 6, 1.0000),
        (9, 4, 3, 1, 0.9452),
    ]:
        h_res = evaluate_winding_harmonics_and_transposition(
            num_slots=qs,
            pole_pairs=p,
            num_phases=ph,
            coil_span_slots=span,
            parallel_paths=1,
            conductor_type="compacted_litz",
        )
        assert math.isclose(h_res.k_w_fundamental, kw_exp, abs_tol=1e-4)

    # 12s10p FSCW has nu=1 subharmonic (1 < p=5)
    fscw = evaluate_winding_harmonics_and_transposition(12, 5, 3, 1, 1, "compacted_litz")
    assert 1 in fscw.subharmonic_orders and fscw.passed is False

    # Hairpin bad transposition rejected
    bad_hp = evaluate_winding_harmonics_and_transposition(48, 4, 3, 6, 3, "hairpin", n_layers_radial=4)
    assert bad_hp.hairpin_transposition_valid is False and bad_hp.passed is False

    # Paschen altitude + temperature derating raises required PDIV
    sea = evaluate_insulation_pdiv(800.0, 1700.0, operating_altitude_m=0.0, operating_temp_c=20.0)
    alt = evaluate_insulation_pdiv(
        800.0, 1700.0, operating_altitude_m=3000.0, operating_temp_c=180.0, turn_to_turn_pdiv_rated_v_pk=900.0
    )
    assert sea.passed is True and alt.passed is False
    assert alt.v_pdiv_required_v_pk > sea.v_pdiv_required_v_pk

    hv_ok = evaluate_hv_creepage_clearance(1000.0, 700.0, 0.006, 0.009, operating_altitude_m=2500.0)
    hv_bad = evaluate_hv_creepage_clearance(1000.0, 700.0, 0.002, 0.003, operating_altitude_m=2500.0)
    assert hv_ok.passed is True and hv_bad.passed is False

    inv_ok = evaluate_inverter_loss_and_soa(
        350.0, 800.0, 24000.0, 3, 0.0015, 0.010, 800.0, 400.0, t_junction_c=150.0, v_dc_bus_min_v=650.0
    )
    assert inv_ok.r_ds_on_tj_ohm > 0.0015 and inv_ok.p_inverter_total_w > 0.0 and inv_ok.passed is True
    inv_bad = evaluate_inverter_loss_and_soa(
        350.0, 800.0, 24000.0, 3, 0.0015, 0.010, 800.0, 400.0, i_sc_pk_a=1800.0, i_switch_soa_pk_a=1200.0
    )
    assert inv_bad.passed is False

    sens = evaluate_sensor_angle_and_bvr(4, 24000.0, 0.25, 10e-6, max_elec_angle_err_deg=3.0)
    assert sens.delta_theta_elec_deg > 3.0 and sens.passed is False and sens.edm_risk_flagged is True


def test_p0_p1_electrical_audit_fixes_and_helpers() -> None:
    # 1. Single-layer odd-slot rejection (9s8p single-layer impossible)
    sl_bad = evaluate_winding_layout(9, 4, 3, 1, 1, "star_isolated", double_layer=False)
    assert sl_bad.passed is False

    # 2. 36s12p (q=1) star_isolated cancels triplen nu=18=3p and passes sigma_diff < 0.08
    w_36s12p = evaluate_winding_harmonics_and_transposition(36, 6, 3, 3, 1, "compacted_litz")
    assert w_36s12p.k_w_by_order[18] < 1e-6
    assert 42 in w_36s12p.k_w_by_order  # includes slot harmonics > 25
    assert w_36s12p.passed is True

    # Asymmetric 6-phase cancels 5p and 7p MMF harmonics
    w_48s8p_6 = evaluate_winding_harmonics_and_transposition(48, 4, 6, 6, 1, "compacted_litz")
    assert w_48s8p_6.k_w_by_order[20] < 1e-6  # 5*p
    assert w_48s8p_6.k_w_by_order[28] < 1e-6  # 7*p

    # 3. Distributed q=2 end-winding inductance scales with q bundle & supports outer rotor
    ew_in = estimate_end_winding_rl(48, 4, 3, 6, 2, 2, 1, 0.14, 0.02, 0.14, 0.03, 8e-6, 180.0)
    ew_out = estimate_end_winding_rl(
        48, 4, 3, 6, 2, 2, 1, 0.14, 0.02, 0.14, 0.03, 8e-6, 180.0, flux_direction="radial_outer_rotor"
    )
    assert ew_in.l_ew_phase_h > ew_out.l_ew_phase_h

    # 4. Oil-immersed PDIV bypasses air Paschen; cable reflection enforces surge
    oil_alt = evaluate_insulation_pdiv(800.0, 1700.0, operating_altitude_m=4000.0, is_oil_immersed=True)
    assert oil_alt.passed is True
    long_cable = evaluate_insulation_pdiv(
        800.0, 1700.0, cable_length_m=3.0, dv_dt_rise_time_s=20e-9, max_voltage_overshoot_factor=1.4
    )
    assert long_cable.v_terminal_surge_v_pk > 1500.0 and long_cable.passed is False

    # 5. Magnet-fringing copper loss & 2*f_sw PWM sideband check
    ac_fringe = evaluate_ac_copper_loss(
        "hairpin", 0.002, 0.006, 1200.0, 180.0, n_layers_radial=4, b_fringing_slot_opening_pk_t=0.25
    )
    assert ac_fringe.p_fringing_ratio_of_dc > 0.0 and ac_fringe.requires_2d_fea_eddy_check is True

    # 6. Sustained ASC switch Tj & parasitic capacitance estimation
    inv_asc = evaluate_inverter_loss_and_soa(
        350.0,
        800.0,
        24000.0,
        3,
        0.0025,
        0.010,
        800.0,
        400.0,
        t_junction_c=150.0,
        i_ch_arms=340.0,
        i_phase_cont_arms=350.0,
        r_th_jc_per_switch_k_w=0.45,
        t_coolant_inv_c=65.0,
        t_j_max_c=175.0,
    )
    assert inv_asc.sustained_asc_overcurrent is True and inv_asc.passed is False

    c_ws, c_wr, c_rs = estimate_motor_parasitic_capacitances(24, 0.04, 0.14, 0.00025, 0.14, 0.001)
    assert c_ws > c_rs > c_wr > 0.0

    # 7. 6-phase (x,y) subspace, single-turn SC fault, and UCG/MTPV envelope
    xy_bad = evaluate_six_phase_xy_subspace(800.0, 24000.0, 1.5e-5, 0.015, 1333.0, 5e-7, 200.0)
    assert xy_bad.i_xy_total_rms_a > 0.0
    turn_sc = evaluate_inter_turn_short_circuit(8, 0.02, 4e-5, 0.07, 4, 20000.0, 8e-6, 600.0)
    assert turn_sc.i_turn_pk_a > 1000.0 and turn_sc.passed is False
    ucg = evaluate_ucg_and_mtpv_envelope(
        0.075, 1.2e-4, 4, 24000.0, 650.0, 1000.0, 650.0, "active_open_circuit", br_cold_to_nom_ratio=1.05
    )
    assert ucg.e_ll_pk_cold_v > 1000.0 and ucg.passed is False


def test_dec025_electrical_audit_fixes() -> None:
    # 1. Exact Kolar-Round DC-link cap RMS (I_cap / I_rms ~ 0.650 at M=0.61, pf=1.0)
    kolar = estimate_pwm_and_dclink_ripple(800.0, 0.5283, 24000.0, 1e-4, 100.0, 1.0, num_phases=3)
    assert math.isclose(kolar.i_dclink_cap_rms_a / 100.0, 0.650, abs_tol=0.005)

    # 2. 6-phase (x, y) dead-time circulating current evaluates low-speed worst case (50 Hz >> 1333 Hz)
    xy_default = evaluate_six_phase_xy_subspace(800.0, 24000.0, 3e-5, 0.015, 1333.0, 4e-7, 200.0)
    xy_hispd = evaluate_six_phase_xy_subspace(
        800.0, 24000.0, 3e-5, 0.015, 1333.0, 4e-7, 200.0, f_e_min_hz=1333.0
    )
    assert xy_default.f_eval_hz == 50.0
    assert xy_default.i_xy_total_rms_a > 20.0 * xy_hispd.i_xy_total_rms_a
    assert xy_default.passed is False

    # 3. Coil/path-scaled inter-turn SC impedance and single-slot MMF ratio
    turn_single = evaluate_inter_turn_short_circuit(
        16, 0.02, 4e-5, 0.07, 4, 20000.0, 8e-6, 600.0, n_coils_per_path=1, parallel_paths=1
    )
    turn_multi = evaluate_inter_turn_short_circuit(
        16, 0.02, 4e-5, 0.07, 4, 20000.0, 8e-6, 600.0, n_coils_per_path=4, parallel_paths=2
    )
    assert turn_multi.i_turn_pk_a < turn_single.i_turn_pk_a
    assert turn_multi.turn_to_rated_mmf_ratio > 0.0

    # 4. 2x dead-time body-diode loss & sustained-ASC R_th_cf + R_ds(Tj) coupling
    inv_no_cf = evaluate_inverter_loss_and_soa(
        350.0, 800.0, 24000.0, 3, 0.002, 0.010, 800.0, 400.0,
        dead_time_s=5e-7, v_sd_body_diode_v=3.0, i_ch_arms=200.0, i_phase_cont_arms=350.0,
        r_th_jc_per_switch_k_w=0.20, r_th_cf_per_switch_k_w=0.0, t_coolant_inv_c=65.0, t_j_max_c=175.0,
    )
    inv_with_cf = evaluate_inverter_loss_and_soa(
        350.0, 800.0, 24000.0, 3, 0.002, 0.010, 800.0, 400.0,
        dead_time_s=5e-7, v_sd_body_diode_v=3.0, i_ch_arms=200.0, i_phase_cont_arms=350.0,
        r_th_jc_per_switch_k_w=0.20, r_th_cf_per_switch_k_w=0.80, t_coolant_inv_c=65.0, t_j_max_c=175.0,
    )
    assert inv_no_cf.passed is True and inv_with_cf.passed is False
    # Exact full-wave dead-time diode loss = 2 * 3 * 24000 * 5e-7 * 3.0 * (2*sqrt(2)/pi * 350) ~ 68.1 W
    assert inv_no_cf.p_switching_w > 60.0 + 3.0 * 24000.0 * 0.010 * (2.0 * math.sqrt(2.0) / math.pi * 350.0 / 400.0)

    # 5. Hairpin radial-fringing uses tangential width w_b^2 and actual J_cu
    fr_narrow = evaluate_ac_copper_loss(
        "hairpin", 0.002, 0.006, 1200.0, 180.0, n_layers_radial=4,
        b_fringing_slot_opening_pk_t=0.25, conductor_width_m=0.002, j_cu_rms_a_m2=2.0e7,
    )
    fr_wide = evaluate_ac_copper_loss(
        "hairpin", 0.002, 0.006, 1200.0, 180.0, n_layers_radial=4,
        b_fringing_slot_opening_pk_t=0.25, conductor_width_m=0.005, j_cu_rms_a_m2=2.0e7,
    )
    assert math.isclose(fr_wide.p_fringing_w_m3 / fr_narrow.p_fringing_w_m3, (0.005 / 0.002) ** 2, rel_tol=1e-9)

    # 6. Single-layer 12s10p k_w1 = 0.9659, oil-spray PDIV Paschen, circulating bearing & eccentricity unbalance
    sl_12s10p = evaluate_winding_layout(12, 5, 3, 1, 1, "star_isolated", double_layer=False)
    assert sl_12s10p.passed is True and math.isclose(sl_12s10p.k_w1, 0.9659, abs_tol=1e-4)

    spray_pdiv = evaluate_insulation_pdiv(
        800.0, 1700.0, operating_altitude_m=3000.0, is_oil_immersed=True, oil_has_entrained_gas=True
    )
    assert spray_pdiv.passed is False

    ecc = evaluate_parallel_path_eccentricity_unbalance(300.0, 0.10, 0.02, 0.30, 2, 350.0)
    assert ecc.i_circ_rms_a > 10.0 and ecc.passed is False

    sens_hf = evaluate_sensor_angle_and_bvr(4, 20000.0, 0.05, 5e-6, v_dc_bus_max_v=800.0, c_ws_f=2.0e-9)
    assert sens_hf.circulating_bearing_current_risk is True


def test_dec026_tier1_electrical_p0_fixes() -> None:
    # 1. Exact double-layer Dowell hairpin & Sullivan Litz phase_prox_scale
    hp_0 = evaluate_ac_copper_loss("hairpin", 0.0025, 0.006, 1200.0, 180.0, n_layers_radial=4, double_layer_phase_shift_deg=0.0)
    hp_180 = evaluate_ac_copper_loss("hairpin", 0.0025, 0.006, 1200.0, 180.0, n_layers_radial=4, double_layer_phase_shift_deg=180.0)
    # Bottom two layers (m=1,2) are invariant to top-layer phase shift; layer 3 at 180 deg matches layer 2!
    assert math.isclose(hp_180.k_ac_per_layer[0], hp_0.k_ac_per_layer[0], rel_tol=1e-12)
    assert math.isclose(hp_180.k_ac_per_layer[1], hp_0.k_ac_per_layer[1], rel_tol=1e-12)
    assert math.isclose(hp_180.k_ac_per_layer[2], hp_0.k_ac_per_layer[1], rel_tol=1e-12)

    lz_0 = evaluate_ac_copper_loss("compacted_litz", 0.0004, 0.006, 2000.0, 180.0, n_strands_total_in_slot=120, double_layer_phase_shift_deg=0.0)
    lz_120 = evaluate_ac_copper_loss("compacted_litz", 0.0004, 0.006, 2000.0, 180.0, n_strands_total_in_slot=120, double_layer_phase_shift_deg=120.0)
    lz_180 = evaluate_ac_copper_loss("compacted_litz", 0.0004, 0.006, 2000.0, 180.0, n_strands_total_in_slot=120, double_layer_phase_shift_deg=180.0)
    assert math.isclose(
        (lz_120.k_ac_slot_avg - lz_180.k_ac_slot_avg) / (lz_0.k_ac_slot_avg - lz_180.k_ac_slot_avg),
        (0.4375 - 0.25) / (1.0 - 0.25),
        rel_tol=1e-12,
    )

    # 2. Delta UCG/MTPV scales line characteristic current by sqrt(3)
    ucg_y = evaluate_ucg_and_mtpv_envelope(0.07, 1.4e-4, 4, 20000.0, 650.0, 1000.0, 400.0, "active_short_circuit", winding_connection="star_isolated")
    ucg_d = evaluate_ucg_and_mtpv_envelope(0.07, 1.4e-4, 4, 20000.0, 650.0, 1000.0, 400.0, "active_short_circuit", winding_connection="delta")
    assert math.isclose(ucg_d.i_characteristic_pk_a, math.sqrt(3.0) * ucg_y.i_characteristic_pk_a, rel_tol=1e-12)
    assert ucg_y.mtpv_reachable is True and ucg_d.mtpv_reachable is False

    # 3. Unbalanced 6-phase 36s4p slot-pole combination is rejected
    unbal = evaluate_winding_harmonics_and_transposition(36, 2, 6, 3, 1, "compacted_litz")
    assert unbal.passed is False
    assert any("Unbalanced" in v for v in unbal.violations)

    # 4. Single-turn SC inductance preserves parallel-path rewiring invariance (a=1 -> a=2)
    sc_a1 = evaluate_inter_turn_short_circuit(
        32, 0.04, 8e-5, 0.14, 4, 20000.0, 8e-6, 300.0,
        n_coils_per_path=8, parallel_paths=1, l_magnetizing_h=4e-4,
    )
    sc_a2 = evaluate_inter_turn_short_circuit(
        16, 0.01, 2e-5, 0.07, 4, 20000.0, 8e-6, 600.0,
        n_coils_per_path=4, parallel_paths=2, l_magnetizing_h=1e-4,
    )
    assert math.isclose(sc_a1.i_turn_pk_a, sc_a2.i_turn_pk_a, rel_tol=1e-12)


def test_dec027_tier2_electrical_p1_upgrades() -> None:
    # 1. Continuous HV clearance across V_imp = 4000 V boundary (V_dc_max = 1600 -> 4000 V, 1601 -> 4002.5 V)
    hv_lo = evaluate_hv_creepage_clearance(1600.0, 800.0, 0.005, 0.010)
    hv_hi = evaluate_hv_creepage_clearance(1601.0, 800.0, 0.005, 0.010)
    assert hv_hi.min_clearance_m > hv_lo.min_clearance_m

    # 2. 6-phase and delta parallel-path eccentricity unbalance scaling
    ecc_3y = evaluate_parallel_path_eccentricity_unbalance(300.0, 0.05, 0.02, 0.30, 2, 350.0, num_phases=3, winding_connection="star_isolated")
    ecc_6y = evaluate_parallel_path_eccentricity_unbalance(300.0, 0.05, 0.02, 0.30, 2, 350.0, num_phases=6, winding_connection="star_isolated")
    ecc_3d = evaluate_parallel_path_eccentricity_unbalance(300.0, 0.05, 0.02, 0.30, 2, 350.0, num_phases=3, winding_connection="delta")
    assert math.isclose(ecc_6y.p_circ_loss_w, 2.0 * ecc_3y.p_circ_loss_w, rel_tol=1e-12)
    assert math.isclose(ecc_3d.circ_to_cont_ratio, math.sqrt(3.0) * ecc_3y.circ_to_cont_ratio, rel_tol=1e-12)

    # 3. 6-phase (x,y) high-speed rotor PM 5th/7th harmonic excitation
    xy_hi = evaluate_six_phase_xy_subspace(
        800.0, 24000.0, 1.5e-5, 0.015, 1333.0, 2e-7, 200.0,
        f_e_min_hz=1333.0, e_5th_rms_at_fmax_v=15.0, e_7th_rms_at_fmax_v=10.0,
    )
    assert xy_hi.i_xy_total_rms_a > 20.0

    # 4. Analytical d-q voltage-speed reachability (passes at reasonable params, fails on too-low V_dc)
    dq_ok = evaluate_dq_voltage_speed_reachability(
        psi_f_wb=0.068, l_d_total_h=1.2e-4, l_q_total_h=2.0e-4, r_phase_ohm=0.015,
        pole_pairs=4, num_phases=3, v_dc_bus_min_v=650.0, inverter_modulation_index_max=0.95,
        i_phase_max_arms=650.0, base_speed_rpm=7000.0, max_operating_speed_rpm=20000.0,
        target_peak_torque_nm=260.0, target_cont_power_w=160000.0,
    )
    assert dq_ok.passed is True and dq_ok.base_speed_torque_reachable and dq_ok.cpsr_achievable

    dq_low_v = evaluate_dq_voltage_speed_reachability(
        psi_f_wb=0.14, l_d_total_h=1.2e-4, l_q_total_h=2.0e-4, r_phase_ohm=0.015,
        pole_pairs=4, num_phases=3, v_dc_bus_min_v=350.0, inverter_modulation_index_max=0.95,
        i_phase_max_arms=650.0, base_speed_rpm=7000.0, max_operating_speed_rpm=20000.0,
        target_peak_torque_nm=260.0, target_cont_power_w=160000.0,
    )
    assert dq_low_v.passed is False


def test_dec028_closure_electrical_fixes() -> None:
    # E1: Inverse saliency (L_d > L_q) uses exact positive i_d MTPA root to surpass pure-i_q torque
    dq_inv = evaluate_dq_voltage_speed_reachability(
        psi_f_wb=0.070, l_d_total_h=2.2e-4, l_q_total_h=1.0e-4, r_phase_ohm=0.010,
        pole_pairs=4, num_phases=3, v_dc_bus_min_v=1100.0, inverter_modulation_index_max=0.95,
        i_phase_max_arms=500.0, i_phase_cont_arms=300.0, base_speed_rpm=5000.0, max_operating_speed_rpm=10000.0,
        target_peak_torque_nm=360.0, target_cont_power_w=80000.0,
    )
    assert dq_inv.base_speed_torque_reachable is True and dq_inv.passed is True

    # E2: CPSR continuous power at N_max cannot borrow I_phase_max peak current when I_cont cannot weaken field
    dq_cpsr_fail = evaluate_dq_voltage_speed_reachability(
        psi_f_wb=0.105, l_d_total_h=1.1e-4, l_q_total_h=1.8e-4, r_phase_ohm=0.010,
        pole_pairs=4, num_phases=3, v_dc_bus_min_v=650.0, inverter_modulation_index_max=0.95,
        i_phase_max_arms=650.0, i_phase_cont_arms=350.0, base_speed_rpm=7000.0, max_operating_speed_rpm=20000.0,
        target_peak_torque_nm=400.0, target_cont_power_w=180000.0,
    )
    assert dq_cpsr_fail.cpsr_achievable is False and dq_cpsr_fail.passed is False
    assert dq_cpsr_fail.max_speed_power_avail_w == 0.0

    # E3: Single-layer q=0.5 12s8p has only 2 coils/phase -> a=4 is physically impossible and rejected
    lay_ok = evaluate_winding_layout(
        num_slots=12, pole_pairs=4, num_phases=3, coil_span_slots=1,
        parallel_paths=2, winding_connection="star_isolated", double_layer=False,
    )
    lay_bad = evaluate_winding_layout(
        num_slots=12, pole_pairs=4, num_phases=3, coil_span_slots=1,
        parallel_paths=4, winding_connection="star_isolated", double_layer=False,
    )
    assert lay_ok.passed is True and lay_bad.passed is False


def test_dq_voltage_speed_reachability_regen_mode() -> None:
    common = dict(
        psi_f_wb=0.068,
        l_d_total_h=1.2e-4,
        l_q_total_h=2.0e-4,
        r_phase_ohm=0.020,
        pole_pairs=4,
        num_phases=3,
        inverter_modulation_index_max=0.95,
        i_phase_max_arms=650.0,
        i_phase_cont_arms=350.0,
        base_speed_rpm=7000.0,
        max_operating_speed_rpm=20000.0,
        target_cont_power_w=160000.0,
        dead_time_drop_ll_pk_v=12.0,
        r_ds_on_ohm=0.004,
    )
    dq_drive = evaluate_dq_voltage_speed_reachability(
        v_dc_bus_min_v=650.0, target_peak_torque_nm=260.0, mode="drive", **common
    )
    dq_regen_same_v = evaluate_dq_voltage_speed_reachability(
        v_dc_bus_min_v=650.0, target_peak_torque_nm=260.0, mode="regen", **common
    )
    assert dq_regen_same_v.v_ph_avail_pk_v > dq_drive.v_ph_avail_pk_v
    assert dq_regen_same_v.base_speed_v_req_pk_v < dq_drive.base_speed_v_req_pk_v
    assert dq_regen_same_v.max_speed_power_avail_w > dq_drive.max_speed_power_avail_w

    # Split drive (lower torque @ V_dc_min) and regen (higher torque @ V_dc_nom) both pass
    dq_drive_split = evaluate_dq_voltage_speed_reachability(
        v_dc_bus_min_v=650.0, target_peak_torque_nm=250.0, mode="drive", **common
    )
    dq_regen_split = evaluate_dq_voltage_speed_reachability(
        v_dc_bus_min_v=800.0, target_peak_torque_nm=285.0, mode="regen", **common
    )
    assert dq_drive_split.passed is True
    assert dq_regen_split.passed is True

    with pytest.raises(ValueError, match="Unsupported mode"):
        evaluate_dq_voltage_speed_reachability(
            v_dc_bus_min_v=650.0, target_peak_torque_nm=260.0, mode="invalid", **common  # type: ignore[arg-type]
        )


def test_q1_q2_q7_electrical_helpers() -> None:
    from src.sizing.electrical_analysis import derive_inverter_continuous_current_arms

    # Q2c: cold characteristic current scaled by br_cold_to_nom_ratio
    ucg = evaluate_ucg_and_mtpv_envelope(
        psi_f_wb=0.068,
        l_d_total_h=2.0e-4,
        pole_pairs=4,
        n_overspeed_rpm=22000.0,
        v_dc_bus_min_v=650.0,
        v_dc_bus_max_v=1000.0,
        i_phase_max_arms=500.0,
        ucg_safe_state="active_short_circuit",
        br_cold_to_nom_ratio=1.08,
    )
    assert math.isclose(ucg.i_characteristic_cold_pk_a, ucg.i_characteristic_pk_a * 1.08, rel_tol=1e-9)

    # Q1: allow_early_fw_at_base_speed rescues a point unreachable under strict MTPA at base speed
    common = dict(
        psi_f_wb=0.085,
        l_d_total_h=2.5e-4,
        l_q_total_h=2.5e-4,
        r_phase_ohm=0.015,
        pole_pairs=4,
        num_phases=3,
        v_dc_bus_min_v=520.0,
        inverter_modulation_index_max=0.95,
        i_phase_max_arms=500.0,
        i_phase_cont_arms=300.0,
        base_speed_rpm=7000.0,
        max_operating_speed_rpm=18000.0,
        target_peak_torque_nm=220.0,
        target_cont_power_w=90_000.0,
    )
    res_mtpa = evaluate_dq_voltage_speed_reachability(allow_early_fw_at_base_speed=False, **common)
    res_fw = evaluate_dq_voltage_speed_reachability(allow_early_fw_at_base_speed=True, **common)
    assert res_mtpa.base_speed_torque_reachable is False
    assert res_fw.base_speed_v_req_pk_v < res_mtpa.base_speed_v_req_pk_v

    # Q7: module-derived continuous current capability decreases with higher R_th,jf
    i_low_rth = derive_inverter_continuous_current_arms(
        v_dc_v=800.0,
        f_switching_pwm_hz=20000.0,
        num_phases=3,
        r_ds_on_ref_ohm=0.0025,
        e_sw_total_j_at_ref=0.02,
        v_ref_v=600.0,
        i_ref_a=400.0,
        r_th_jf_per_switch_k_w=0.10,
        t_coolant_inv_c=65.0,
        t_j_max_c=150.0,
    )
    i_high_rth = derive_inverter_continuous_current_arms(
        v_dc_v=800.0,
        f_switching_pwm_hz=20000.0,
        num_phases=3,
        r_ds_on_ref_ohm=0.0025,
        e_sw_total_j_at_ref=0.02,
        v_ref_v=600.0,
        i_ref_a=400.0,
        r_th_jf_per_switch_k_w=0.25,
        t_coolant_inv_c=65.0,
        t_j_max_c=150.0,
    )
    assert 0.0 < i_high_rth < i_low_rth


def test_winding_loading_wedge_included_flag() -> None:
    """Group B: wedge_included_in_gross_area=False avoids double-subtracting wedge area."""
    common = dict(
        i_line_cont_arms=200.0,
        i_line_peak_arms=350.0,
        winding_connection="star_isolated",
        num_phases=3,
        num_slots=36,
        turns_per_coil=4,
        coils_per_slot_layers=2,
        parallel_paths=2,
        slot_area_gross_m2=1.2e-4,
        slot_perimeter_m=0.052,
        slot_liner_thickness_m=0.00025,
        phase_separator_thickness_m=0.00025,
        wedge_height_m=0.0015,
        slot_width_opening_m=0.0024,
        slot_body_width_m=0.006,
        in_slot_cooling_area_fraction=0.08,
        insulation_fill_ratio=0.70,
        airgap_diameter_m=0.120,
        packing_efficiency_max=0.75,
        max_cont_current_density_a_m2=30e6,
    )
    with_wedge = evaluate_winding_loading(**common, wedge_included_in_gross_area=True)
    no_wedge = evaluate_winding_loading(**common, wedge_included_in_gross_area=False)
    assert no_wedge.a_cu_slot_m2 > with_wedge.a_cu_slot_m2
    assert no_wedge.j_cu_cont_a_m2 < with_wedge.j_cu_cont_a_m2
