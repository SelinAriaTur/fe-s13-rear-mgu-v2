"""Unit tests for v2.3 Pydantic config_loader, SI helpers, and library_lock verification."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import pytest
from pydantic import ValidationError

from src.config_adapters import (
    build_cfrp_sleeve_kwargs,
    build_lptn_parameters,
    build_mesh_geometry_inputs,
    build_windage_kwargs,
    run_electrical_spec_precheck,
)
from src.config_loader import DesignRequirements, load_design_requirements
from src.fea.mesh_sizing import compute_mesh_sizing
from src.sizing.electrical_analysis import evaluate_insulation_pdiv
from src.thermal.lptn_model import LptnLossInputs, solve_lptn_steady_state
from src.materials.helpers import (
    MU_0,
    bh_gross_to_steel,
    bh_steel_to_gross,
    coercivity_at_temp,
    park_rms_to_peak,
    park_torque_nm,
    remanence_at_temp,
    svpwm_voltage_limits,
    verify_library_lock,
)

PROJECT_ROOT = Path(__file__).resolve().parent.parent
EXAMPLE_CFG = PROJECT_ROOT / "config" / "design_requirements.example.json"
PROJECT_CFG = PROJECT_ROOT / "config" / "design_requirements.json"
SCHEMA_CFG = PROJECT_ROOT / "config" / "design_requirements.schema.json"


def _load_raw_example() -> dict:
    with EXAMPLE_CFG.open("r", encoding="utf-8") as f:
        return json.load(f)


def test_example_config_loads_cleanly() -> None:
    cfg = load_design_requirements(EXAMPLE_CFG)
    assert cfg.project_metadata.schema_version == "2.3"
    assert cfg.project_metadata.status == "EXAMPLE"
    assert cfg.machine_topology.flux_direction == "radial_inner_rotor"
    pdiv_audit = evaluate_insulation_pdiv(
        v_dc_bus_max_v=cfg.electrical_operating_limits.v_dc_bus_max_v,
        pdiv_min_v_pk=cfg.electrical_operating_limits.pdiv_min_v_pk,
        max_voltage_overshoot_factor=cfg.electrical_operating_limits.max_voltage_overshoot_factor,
    )
    assert pdiv_audit.passed is True
    assert cfg.rotor_sleeve is not None
    assert cfg.rotor_sleeve.max_operating_temp_c >= cfg.permanent_magnet.t_magnet_max_c
    case_ids = {fc.case_id for fc in cfg.demagnetization_fault_cases}
    assert {"CASE-04_COLD", "CASE-05_COLD"}.issubset(case_ids)


def test_outer_rotor_and_ipm_allow_null_sleeve() -> None:
    raw_ipm = _load_raw_example()
    raw_ipm["machine_topology"]["rotor_type"] = "ipm_v"
    raw_ipm["rotor_sleeve"] = None
    raw_ipm["open_parameters_for_sweep"] = []
    cfg_ipm = DesignRequirements.model_validate(raw_ipm)
    assert cfg_ipm.rotor_sleeve is None

    raw_outer = _load_raw_example()
    raw_outer["machine_topology"]["flux_direction"] = "radial_outer_rotor"
    raw_outer["rotor_sleeve"] = None
    raw_outer["open_parameters_for_sweep"] = []
    cfg_outer = DesignRequirements.model_validate(raw_outer)
    assert cfg_outer.rotor_sleeve is None


@pytest.mark.parametrize(
    "mutator",
    [
        lambda d: d.update({"unknown_field": 1}),
        lambda d: d["electrical_operating_limits"].update({"inverter_modulation_index_max": 1.15}),
        lambda d: d["electrical_operating_limits"].update({"v_dc_bus_min_v": 900.0}),
        lambda d: d["regulatory_envelope"].update({"t_ambient_min_c": 230.0}),
        lambda d: d["regulatory_envelope"].update({"t_ambient_max_c": -30.0}),
        lambda d: d["rotor_core_and_shaft"].update({"shaft_inner_diameter_m": 0.04}),
        lambda d: d["machine_topology"].update({"axial_skew_steps": 3, "total_skew_angle_mech_deg": 0.0}),
        lambda d: d["permanent_magnet"].update({"knee_field_hk_tmax_a_m": 1200000.0}),
        lambda d: d["permanent_magnet"].update({"recoil_permeability_mu_r": 1.4}),
        lambda d: d["electrical_operating_limits"].update({"max_voltage_overshoot_factor": 3.0}),
        lambda d: d["electrical_operating_limits"].update({"min_power_factor_rated": 1.2}),
        lambda d: d["winding_and_cooling"].update({"in_slot_cooling_area_fraction": 0.7}),
        lambda d: d["winding_and_cooling"].update({"stator_bore_sleeve_thickness_m": 0.01}),
        lambda d: d["regulatory_envelope"].update({"non_active_axial_allowance_m": 0.35}),
        lambda d: d["winding_and_cooling"].update({"max_peak_current_density_a_m2": 20000000.0}),
        lambda d: d.update({"rotor_sleeve": None, "open_parameters_for_sweep": []}),
        lambda d: d["open_parameters_for_sweep"].append("stator_steel.grade_name"),
        lambda d: d["demagnetization_fault_cases"][0].update({"i_q_pk_a": 1200.0}),
        lambda d: d["winding_and_cooling"].update({"stator_bore_sleeve_thickness_m": 0.0012}),
        lambda d: d["rotor_sleeve"].update({"max_operating_temp_c": 180.0}),
        lambda d: d["stator_steel"].update({"lamination_thickness_m": 0.00002}),
        lambda d: d["duty_cycle_and_objectives"].update({"continuous_active_power_w": 400000.0}),
        lambda d: d["duty_cycle_and_objectives"]["operating_points"][0].update({"torque_nm": -100.0}),
        lambda d: d["permanent_magnet"].update({"remanence_br_tmax_t": 0.50}),
        lambda d: (
            d["electrical_operating_limits"].update({"num_phases": 6, "winding_set_shift_deg": 30.0}),
            d["winding_and_cooling"].update({"winding_connection": "delta"}),
        ),
    ],
)
def test_invalid_configs_raise_validation_error(mutator) -> None:
    raw = copy.deepcopy(_load_raw_example())
    mutator(raw)
    with pytest.raises(ValidationError):
        DesignRequirements.model_validate(raw)


def test_magnet_temp_coeffs_divide_by_100() -> None:
    # RECOMA 35E: Br(20C)=1.19 T, alpha_Br=-0.035 %/K -> at 220C (+200 K), shift is -7.0%
    br_220 = remanence_at_temp(1.19, -0.035, 220.0)
    assert math.isclose(br_220, 1.19 * 0.93, rel_tol=1e-9)
    hcj_220 = coercivity_at_temp(1800000.0, -0.25, 220.0)
    assert math.isclose(hcj_220, 1800000.0 * 0.50, rel_tol=1e-9)


def test_stacking_factor_bh_direction_and_roundtrip() -> None:
    h = 1600.0
    b_steel = 2.20
    k_st = 0.92
    b_gross = bh_steel_to_gross(h, b_steel, k_st)
    assert b_gross < b_steel
    assert math.isclose(b_gross, k_st * b_steel + (1.0 - k_st) * MU_0 * h, rel_tol=1e-12)
    assert math.isclose(bh_gross_to_steel(h, b_gross, k_st), b_steel, rel_tol=1e-12)


def test_svpwm_and_park_torque_conventions() -> None:
    v_ll_star, v_ph_star = svpwm_voltage_limits(650.0, 0.95, "star_isolated")
    v_ll_delta, v_ph_delta = svpwm_voltage_limits(650.0, 0.95, "delta")
    assert math.isclose(v_ll_star, 617.5, rel_tol=1e-9)
    assert math.isclose(v_ph_star, 617.5 / math.sqrt(3.0), rel_tol=1e-9)
    assert math.isclose(v_ll_delta, v_ph_delta, rel_tol=1e-9)

    i_pk = park_rms_to_peak(500.0)
    t_3ph = park_torque_nm(3, 4, 0.10, -0.02, -0.3 * i_pk, 0.95 * i_pk)
    t_6ph = park_torque_nm(6, 4, 0.10, -0.02, -0.3 * i_pk, 0.95 * i_pk)
    assert t_3ph > 0.0
    assert math.isclose(t_6ph, 2.0 * t_3ph, rel_tol=1e-12)


def test_library_lock_if_present() -> None:
    if (PROJECT_ROOT / "library_lock.json").is_file():
        assert verify_library_lock(PROJECT_ROOT) == []


def test_project_config_loads_cleanly() -> None:
    if not PROJECT_CFG.is_file():
        pytest.skip("config/design_requirements.json not written yet (required at Gate 3)")
    from src.config_loader import check_example_similarity

    cfg = load_design_requirements(PROJECT_CFG)
    assert cfg.project_metadata.schema_version == "2.3"
    assert cfg.project_metadata.status in ("FROZEN_BASE", "DESIGN_FREEZE"), (
        f"Gate 3 requires project_metadata.status to be 'FROZEN_BASE' or 'DESIGN_FREEZE', "
        f"got {cfg.project_metadata.status!r}. Copying design_requirements.example.json unchanged "
        "or leaving 'DRAFT' does not pass Gate 3."
    )
    raw = json.loads(PROJECT_CFG.read_text(encoding="utf-8"))
    _, _, sim_msg, sim_blocker = check_example_similarity(raw, EXAMPLE_CFG)
    assert not sim_blocker, sim_msg


def test_project_config_matches_json_schema() -> None:
    if not PROJECT_CFG.is_file():
        pytest.skip("config/design_requirements.json not written yet (required at Gate 3)")
    if not SCHEMA_CFG.is_file():
        pytest.skip("config/design_requirements.schema.json not present")
    jsonschema = pytest.importorskip("jsonschema")
    raw = json.loads(PROJECT_CFG.read_text(encoding="utf-8"))
    schema = json.loads(SCHEMA_CFG.read_text(encoding="utf-8"))
    jsonschema.Draft202012Validator(schema).validate(raw)


def test_config_adapters_bridge_inner_and_outer_rotor() -> None:
    cfg = load_design_requirements(EXAMPLE_CFG)
    mesh_in = build_mesh_geometry_inputs(
        cfg,
        airgap_diameter_m=0.110,
        slot_opening_m=0.0024,
        tooth_width_m=0.0045,
        stator_yoke_thickness_m=0.012,
        rotor_yoke_thickness_m=0.010,
        magnet_thickness_m=0.006,
        pole_pairs=4,
        num_slots=24,
        rotor_sleeve_thickness_m=0.002,
    )
    assert mesh_in.sector_symmetry == 4
    targets = compute_mesh_sizing(mesh_in)
    assert math.isclose(targets.effective_fluid_airgap_m, 0.0006, rel_tol=1e-9)

    lptn_in = build_lptn_parameters(
        cfg,
        airgap_diameter_m=0.110,
        stack_length_m=0.140,
        stator_outer_radius_m=0.095,
        yoke_thickness_m=0.012,
        tooth_height_m=0.024,
        tooth_width_m=0.0045,
        slot_width_m=0.006,
        slot_height_m=0.022,
        num_slots=24,
        magnet_thickness_m=0.006,
        k_cu_net=0.60,
        rotor_sleeve_thickness_m=0.002,
    )
    ss = solve_lptn_steady_state(
        lptn_in,
        LptnLossInputs(500.0, 900.0, 300.0, 300.0, p_fe_yoke_w=600.0, p_fe_teeth_w=700.0, speed_rpm=16000.0),
    )
    assert ss.energy_balance_rel_error < 1e-5

    pre = run_electrical_spec_precheck(cfg, pole_pairs=4, psi_f_nom_wb=0.068, l_d_total_h=1.2e-4)
    assert pre["pdiv"].passed is True

    # Outer rotor adapter test
    raw_outer = _load_raw_example()
    raw_outer["machine_topology"]["flux_direction"] = "radial_outer_rotor"
    raw_outer["rotor_sleeve"] = None
    raw_outer["open_parameters_for_sweep"] = []
    cfg_outer = DesignRequirements.model_validate(raw_outer)
    lptn_out = build_lptn_parameters(
        cfg_outer,
        0.140,
        0.120,
        0.040,
        0.012,
        0.018,
        0.0045,
        0.006,
        0.018,
        24,
        0.005,
        0.58,
        rotor_hub_thickness_m=0.010,
    )
    assert lptn_out.flux_direction == "radial_outer_rotor"
    assert lptn_out.housing_outer_radius_m < lptn_out.stator_outer_radius_m

    # DEC-026 adapter P0 fixes:
    # 1. Double-layer FSCW keeps full sector symmetry (18s12p -> sym=6, single-layer -> sym=3)
    raw_fscw = _load_raw_example()
    raw_fscw["machine_topology"]["winding_type"] = "fractional_slot_concentrated"
    cfg_fscw = DesignRequirements.model_validate(raw_fscw)
    m_fscw_dl = build_mesh_geometry_inputs(
        cfg_fscw, 0.11, 0.0024, 0.0045, 0.012, 0.010, 0.006, 6, 18, rotor_sleeve_thickness_m=0.002
    )
    m_fscw_sl = build_mesh_geometry_inputs(
        cfg_fscw, 0.11, 0.0024, 0.0045, 0.012, 0.010, 0.006, 6, 18, double_layer=False, rotor_sleeve_thickness_m=0.002
    )
    assert m_fscw_dl.sector_symmetry == 6 and m_fscw_sl.sector_symmetry == 3

    # 2. Cooling-method-aware LPTN HTCs & geometry-scaled capacitances (jacket -> ew=0, direct oil -> no phantom jacket)
    assert lptn_in.h_coolant_in_slot_w_m2k > 0.0  # example config is direct_in_slot_oil
    assert (
        lptn_in.housing_coolant_wetted_area_m2 is None
        and lptn_in.h_coolant_housing_w_m2k == 0.0
        and lptn_in.h_ambient_housing_w_m2k == 20.0
        and lptn_in.t_ambient_c == cfg.winding_and_cooling.coolant_inlet_temp_c
    )
    assert "t_ambient_c" in {a.name for a in lptn_in.assumptions}

    raw_amb = _load_raw_example()
    raw_amb["regulatory_envelope"]["t_ambient_max_c"] = 105.0
    cfg_amb = DesignRequirements.model_validate(raw_amb)
    lptn_amb = build_lptn_parameters(
        cfg_amb, 0.110, 0.140, 0.095, 0.012, 0.024, 0.0045, 0.006, 0.022, 24, 0.006, 0.60, rotor_sleeve_thickness_m=0.002
    )
    assert lptn_amb.t_ambient_c == 105.0
    assert "t_ambient_c" not in {a.name for a in lptn_amb.assumptions}
    lptn_2x = build_lptn_parameters(
        cfg, 0.110, 0.280, 0.095, 0.012, 0.024, 0.0045, 0.006, 0.022, 24, 0.006, 0.60, rotor_sleeve_thickness_m=0.002
    )
    assert lptn_2x.capacitances_j_k[1] > 1.8 * lptn_in.capacitances_j_k[1]

    raw_jkt = _load_raw_example()
    raw_jkt["winding_and_cooling"]["cooling_method"] = "water_glycol_jacket"
    raw_jkt["winding_and_cooling"]["coolant_type"] = "water_glycol_50_50"
    raw_jkt["winding_and_cooling"]["in_slot_cooling_area_fraction"] = 0.0
    cfg_jkt = DesignRequirements.model_validate(raw_jkt)
    lptn_jkt = build_lptn_parameters(
        cfg_jkt, 0.110, 0.140, 0.095, 0.012, 0.024, 0.0045, 0.006, 0.022, 24, 0.006, 0.60,
        coolant_channel_cross_section_area_m2=6.0e-5,
        rotor_sleeve_thickness_m=0.002,
    )
    assert lptn_jkt.housing_coolant_wetted_area_m2 is not None and lptn_jkt.housing_coolant_wetted_area_m2 > 0.0
    assert math.isclose(float(lptn_jkt.coolant_channel_cross_section_area_m2 or 0.0), 6.0e-5, rel_tol=1e-12)
    assert lptn_jkt.h_coolant_ew_de_w_m2k == 0.0 and lptn_jkt.h_coolant_ew_nde_w_m2k == 0.0
    assert lptn_jkt.h_coolant_in_slot_w_m2k == 0.0

    # 3. run_electrical_spec_precheck checks peak drive, regen, and sustained ASC steady current
    assert "inverter_fit_peak" in pre and "inverter_fit_regen" in pre
    assert pre["asc_steady_current_ok"] is False  # I_ch=401 A_rms > I_cont=350 A_rms
    pre_ok = run_electrical_spec_precheck(cfg, pole_pairs=4, psi_f_nom_wb=0.068, l_d_total_h=2.2e-4)
    assert pre_ok["asc_steady_current_ok"] is True and pre_ok["all_passed"] is True

    # DEC-027 adapter P1 fixes: metallic sleeve isotropic fallback, radial SPM cte_parallel, & unsealed spray windage
    raw_rad = _load_raw_example()
    raw_rad["machine_topology"]["rotor_type"] = "spm_radial"
    raw_rad["rotor_sleeve"].update({
        "material_type": "Inconel 718 Sleeve",
        "allowable_hoop_stress_pa": 1.0e9,
        "youngs_modulus_hoop_pa": 2.0e11,
        "youngs_modulus_radial_pa": None,
        "cte_hoop_per_k": 1.3e-5,
        "cte_radial_per_k": None,
        "radial_thickness_m": 0.002,
    })
    raw_rad["open_parameters_for_sweep"] = []
    cfg_rad = DesignRequirements.model_validate(raw_rad)
    slv_kw = build_cfrp_sleeve_kwargs(cfg_rad, 0.030, 0.044, 0.050, 0.140, 0.00018, 700.0)
    assert math.isclose(float(slv_kw["sleeve_e_radial_pa"]), 2.0e11, rel_tol=1e-12)
    assert math.isclose(float(slv_kw["sleeve_cte_radial_per_k"]), 1.3e-5, rel_tol=1e-12)
    assert math.isclose(float(slv_kw["mag_cte_per_k"]), cfg_rad.permanent_magnet.cte_parallel_per_k, rel_tol=1e-12)

    raw_spray = _load_raw_example()
    raw_spray["winding_and_cooling"]["stator_bore_sleeve_thickness_m"] = 0.0
    raw_spray["winding_and_cooling"]["cooling_method"] = "oil_spray_end_windings"
    cfg_spray = DesignRequirements.model_validate(raw_spray)
    w_kw, w_assump = build_windage_kwargs(cfg_spray, 0.052, 0.140)
    assert float(w_kw["fluid_density_kg_m3"]) >= 5.0
    assert any(a.name == "windage_spray_mist_density_kg_m3" for a in w_assump)

    # TH1: Non-jacket oil-spray motor has ambient exterior housing (not phantom liquid jacket)
    lptn_spray = build_lptn_parameters(
        cfg_spray, 0.110, 0.140, 0.095, 0.012, 0.024, 0.0045, 0.006, 0.022, 24, 0.006, 0.60,
        rotor_sleeve_thickness_m=0.002,
    )
    assert (
        lptn_spray.h_coolant_housing_w_m2k == 0.0
        and lptn_spray.h_ambient_housing_w_m2k == 20.0
        and lptn_spray.t_ambient_c == cfg_spray.winding_and_cooling.coolant_inlet_temp_c
        and lptn_spray.housing_coolant_wetted_area_m2 is None
    )
    assert "t_ambient_c" in {a.name for a in lptn_spray.assumptions}
    assert lptn_spray.h_coolant_ew_de_w_m2k > 0.0 and lptn_spray.h_coolant_in_slot_w_m2k == 0.0


def test_unsized_configured_sleeve_raises_and_explicit_thickness_propagates() -> None:
    """P1: Configured rotor_sleeve with radial_thickness_m=null must raise (never silently 0.0) across LPTN/CAD/mesh."""
    from src.cad.geometry_model import build_cad_geometry_from_config
    from src.thermal.lptn_model import NODE_NAMES

    cfg = load_design_requirements(EXAMPLE_CFG)
    assert cfg.rotor_sleeve is not None and cfg.rotor_sleeve.radial_thickness_m is None

    # 1. All three consumers reject missing thickness when cfg.rotor_sleeve is configured & radial_thickness_m is null
    with pytest.raises(ValueError, match=r"rotor_sleeve\.radial_thickness_m"):
        build_lptn_parameters(
            cfg, 0.110, 0.140, 0.095, 0.012, 0.024, 0.0045, 0.006, 0.022, 24, 0.006, 0.60
        )
    with pytest.raises(ValueError, match=r"rotor_sleeve\.radial_thickness_m"):
        build_mesh_geometry_inputs(
            cfg, 0.110, 0.0024, 0.0045, 0.012, 0.010, 0.006, 4, 24
        )
    with pytest.raises(ValueError, match=r"rotor_sleeve\.radial_thickness_m"):
        build_cad_geometry_from_config(
            cfg,
            pole_pairs=3,
            num_slots=36,
            stator_outer_diameter_m=0.186,
            stator_inner_diameter_m=0.108,
            rotor_outer_diameter_m=0.106,
            rotor_inner_diameter_m=0.048,
            active_stack_length_m=0.26,
            slot_opening_m=0.0024,
            tooth_tip_height_m=0.0012,
            slot_depth_m=0.024,
            tooth_width_m=0.0052,
            magnet_thickness_m=0.009,
        )

    # 2. Explicit 0.004 m sleeve propagates cleanly through LPTN, CAD, and mesh sizing
    lptn = build_lptn_parameters(
        cfg,
        0.110,
        0.140,
        0.095,
        0.012,
        0.024,
        0.0045,
        0.006,
        0.022,
        24,
        0.006,
        0.60,
        rotor_sleeve_thickness_m=0.004,
    )
    assert math.isclose(lptn.rotor_sleeve_thickness_m, 0.004, rel_tol=1e-9)
    zero_sleeve_hub = (
        0.5 * 0.110
        - cfg.regulatory_envelope.mechanical_airgap_min_m
        - 0.006
        - 0.5 * cfg.rotor_core_and_shaft.shaft_outer_diameter_min_m
    )
    assert math.isclose(lptn.rotor_hub_thickness_m, zero_sleeve_hub - 0.004, rel_tol=1e-9)
    assert lptn.capacitances_j_k is not None
    c_slv = lptn.capacitances_j_k[NODE_NAMES.index("rotor_sleeve")]
    assert c_slv > 1.0  # strictly larger than 0-volume floor 1e-4 * 1050 = 0.105 J/K

    cad_geom = build_cad_geometry_from_config(
        cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.108,
        rotor_outer_diameter_m=0.106,
        rotor_inner_diameter_m=0.048,
        active_stack_length_m=0.26,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_depth_m=0.024,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        sleeve_thickness_m=0.004,
    )
    assert math.isclose(cad_geom.sleeve_thickness_m, 0.004, rel_tol=1e-9)

    mesh_in = build_mesh_geometry_inputs(
        cfg, 0.110, 0.0024, 0.0045, 0.012, 0.010, 0.006, 4, 24, rotor_sleeve_thickness_m=0.004
    )
    assert math.isclose(float(mesh_in.cfrp_sleeve_thickness_m or 0.0), 0.004, rel_tol=1e-9)
    targets = compute_mesh_sizing(mesh_in)
    assert targets.lc_cfrp_sleeve_m is not None
    assert targets.lc_cfrp_sleeve_m <= 0.004 / 3.0 + 1e-12

    mesh_in_rho = build_mesh_geometry_inputs(
        cfg,
        0.110,
        0.0024,
        0.0045,
        0.012,
        0.010,
        0.006,
        4,
        24,
        rotor_sleeve_thickness_m=0.004,
        cfrp_sleeve_resistivity_hoop_ohm_m=2.0e-5,
    )
    targets_rho = compute_mesh_sizing(mesh_in_rho)
    assert targets_rho.lc_cfrp_sleeve_m is not None and targets_rho.lc_cfrp_sleeve_m <= targets.lc_cfrp_sleeve_m

    # 3. Unsleeved IPM config succeeds cleanly with 0.0 sleeve thickness and no sleeve mesh target
    raw_ipm = _load_raw_example()
    raw_ipm["machine_topology"]["rotor_type"] = "ipm_v"
    raw_ipm["rotor_sleeve"] = None
    raw_ipm["open_parameters_for_sweep"] = []
    cfg_ipm = DesignRequirements.model_validate(raw_ipm)

    lptn_ipm = build_lptn_parameters(
        cfg_ipm, 0.110, 0.140, 0.095, 0.012, 0.024, 0.0045, 0.006, 0.022, 24, 0.006, 0.60
    )
    assert lptn_ipm.rotor_sleeve_thickness_m == 0.0
    mesh_ipm = build_mesh_geometry_inputs(cfg_ipm, 0.110, 0.0024, 0.0045, 0.012, 0.010, 0.006, 4, 24)
    assert mesh_ipm.cfrp_sleeve_thickness_m is None and mesh_ipm.metallic_sleeve_thickness_m is None
    assert compute_mesh_sizing(mesh_ipm).lc_cfrp_sleeve_m is None
    cad_ipm = build_cad_geometry_from_config(
        cfg_ipm,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.108,
        rotor_outer_diameter_m=0.106,
        rotor_inner_diameter_m=0.048,
        active_stack_length_m=0.26,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_depth_m=0.024,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        ipm_magnet_width_m=0.016,
        ipm_bridge_thickness_m=0.0015,
    )
    assert cfg_ipm.rotor_sleeve is None
    assert cad_ipm.sleeve_thickness_m == 0.0


def test_plausibility_warnings_flag_unit_slips_without_raising(tmp_path: Path) -> None:
    """G5: Key SI fields emit UserWarning unit hints without hard-failing Pydantic validation."""
    from src.config_loader import check_config_plausibility

    # Example config emits zero warnings
    cfg_ex = load_design_requirements(EXAMPLE_CFG, warn_plausibility=False)
    assert check_config_plausibility(cfg_ex) == []

    raw = copy.deepcopy(_load_raw_example())
    raw["regulatory_envelope"]["max_outer_diameter_m"] = 220.0
    raw["regulatory_envelope"]["mechanical_airgap_min_m"] = 1.0
    raw["permanent_magnet"]["remanence_br_20c_t"] = 11.9
    raw["permanent_magnet"]["remanence_br_tmax_t"] = 11.1
    raw["permanent_magnet"]["coercivity_hcj_20c_a_m"] = 1800.0
    raw["permanent_magnet"]["coercivity_hcj_tmax_a_m"] = 990.0
    raw["permanent_magnet"]["knee_field_hk_tmax_a_m"] = 820.0
    raw["electrical_operating_limits"]["v_dc_bus_nominal_v"] = 0.8
    raw["electrical_operating_limits"]["v_dc_bus_min_v"] = 0.65
    raw["electrical_operating_limits"]["v_dc_bus_max_v"] = 1.0
    raw["regulatory_envelope"]["base_speed_rpm"] = 7.0
    raw["regulatory_envelope"]["max_operating_speed_rpm"] = 20.0
    for op in raw["duty_cycle_and_objectives"]["operating_points"]:
        op["speed_rpm"] = op["speed_rpm"] / 1000.0

    cfg_path = tmp_path / "slipped.json"
    cfg_path.write_text(json.dumps(raw), encoding="utf-8")
    with pytest.warns(UserWarning) as record:
        load_design_requirements(cfg_path)
    joined = "\n".join(str(w.message) for w in record)
    assert "220 m looks like mm, did you mean 0.22 m?" in joined
    assert "mechanical_airgap_min_m" in joined
    assert "remanence_br_20c_t" in joined
    assert "coercivity_hcj_20c_a_m" in joined
    assert "looks like kV" in joined
    assert "looks like krpm" in joined

    # Separate Kelvin-slip case (keeps linear Br/HcJ(T_max) positive)
    raw_k = copy.deepcopy(_load_raw_example())
    raw_k["regulatory_envelope"]["t_ambient_min_c"] = 253.15
    raw_k["regulatory_envelope"]["t_ambient_max_c"] = None
    raw_k["permanent_magnet"]["t_magnet_max_c"] = 493.15
    raw_k["permanent_magnet"]["max_continuous_temp_c"] = 573.15
    raw_k["permanent_magnet"]["temp_coef_hcj_pct_per_k"] = -0.10
    raw_k["permanent_magnet"]["coercivity_hcj_tmax_a_m"] = 948330.0
    raw_k["permanent_magnet"]["knee_field_hk_tmax_a_m"] = 820000.0
    raw_k["permanent_magnet"]["remanence_br_tmax_t"] = 0.9929
    raw_k["rotor_sleeve"]["max_operating_temp_c"] = 513.15
    raw_k["winding_and_cooling"]["max_winding_hotspot_c"] = 473.15
    raw_k["winding_and_cooling"]["insulation_temp_class_c"] = 493.15
    raw_k["winding_and_cooling"]["coolant_inlet_temp_c"] = 338.15
    cfg_k = tmp_path / "slipped_kelvin.json"
    cfg_k.write_text(json.dumps(raw_k), encoding="utf-8")
    with pytest.warns(UserWarning) as record_k:
        load_design_requirements(cfg_k)
    joined_k = "\n".join(str(w.message) for w in record_k)
    assert "looks like Kelvin" in joined_k
