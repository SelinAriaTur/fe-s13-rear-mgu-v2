"""Regression tests for F4: canonical material lookups, no 'ti' substring bugs, and assumption reporting."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from src.cad.geometry_model import build_cad_geometry_from_config
from src.config_adapters import build_lptn_parameters
from src.config_loader import load_design_requirements
from src.materials.material_defaults import (
    resolve_rotor_hub_conductivity_w_mk,
    resolve_shaft_density_kg_m3,
    resolve_stator_steel_conductivity_w_mk,
)
from src.postproc.bom_and_mass import build_bom_and_mass_rollup
from src.postproc.design_report import render_design_report_markdown

SCAFFOLD_ROOT = Path(__file__).resolve().parent.parent


def test_rotor_laminations_and_martensitic_never_map_to_titanium() -> None:
    """'lamination', 'martensitic', and 'austenitic' contain 'ti' but must never get Ti conductivity (7 W/mK)."""
    k_m270, _ = resolve_rotor_hub_conductivity_w_mk(None, "M270-35A laminations")
    assert math.isclose(k_m270, 26.0)

    k_hiperco, _ = resolve_rotor_hub_conductivity_w_mk(None, "Hiperco 50 rotor laminations")
    assert math.isclose(k_hiperco, 32.0)

    k_mart, _ = resolve_rotor_hub_conductivity_w_mk(None, "17-4PH martensitic")
    assert math.isclose(k_mart, 18.3)

    k_ti, _ = resolve_rotor_hub_conductivity_w_mk(None, "Ti-6Al-4V Hub")
    assert math.isclose(k_ti, 7.0)


def test_17_4ph_martensitic_shaft_gets_stainless_density_not_titanium() -> None:
    """'17-4PH martensitic' shaft must resolve to ~7750 kg/m^3, never titanium 4430 kg/m^3."""
    rho, assumption = resolve_shaft_density_kg_m3("17-4PH martensitic")
    assert math.isclose(rho, 7750.0)
    assert assumption is not None
    assert assumption.name == "shaft_mass_density_kg_m3"

    # Explicit config density overrides lookup and records no assumption
    rho_exp, assump_exp = resolve_shaft_density_kg_m3("17-4PH martensitic", explicit_density_kg_m3=7800.0)
    assert math.isclose(rho_exp, 7800.0)
    assert assump_exp is None


def test_austenitic_and_unspecified_stainless_raise_value_error() -> None:
    """N4: Austenitic (e.g., 316) or unspecified stainless steel must raise ValueError for shaft and rotor hub."""
    for bad in ("austenitic 316", "316L stainless steel", "stainless steel"):
        with pytest.raises(ValueError, match="Austenitic or unspecified stainless"):
            resolve_shaft_density_kg_m3(bad)
        with pytest.raises(ValueError, match="Austenitic or unspecified stainless"):
            resolve_rotor_hub_conductivity_w_mk(None, bad)


def test_unrecognized_materials_raise_value_error() -> None:
    """Unknown free-text material names must raise ValueError rather than silently falling back."""
    with pytest.raises(ValueError, match="Unrecognized stator steel"):
        resolve_stator_steel_conductivity_w_mk(None, "Unobtanium-X9")
    with pytest.raises(ValueError, match="Unrecognized rotor core/hub"):
        resolve_rotor_hub_conductivity_w_mk(None, "Mystery-Alloy-42")
    with pytest.raises(ValueError, match="Unrecognized shaft material"):
        resolve_shaft_density_kg_m3("Mystery-Shaft-99")


def test_assumed_defaults_recorded_in_lptn_bom_and_rendered_in_report() -> None:
    """Every assumed default from LPTN, windage, and BOM is merged via collect_report_assumptions and rendered."""
    import sys

    sys.path.insert(0, str(SCAFFOLD_ROOT / "tests"))
    from test_deliverables_report import _synthetic_package
    from src.config_adapters import build_windage_kwargs
    from src.mechanics.rotor_mechanics import evaluate_windage_loss
    from src.postproc.design_report import collect_report_assumptions

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    rotor_no_rho = cfg.rotor_core_and_shaft.model_copy(
        update={"shaft_material_name": "17-4PH martensitic", "shaft_mass_density_kg_m3": None}
    )
    wind_no_rho = cfg.winding_and_cooling.model_copy(update={"coolant_density_kg_m3": None})
    cfg_lookup = cfg.model_copy(
        update={"rotor_core_and_shaft": rotor_no_rho, "winding_and_cooling": wind_no_rho}
    )

    lptn = build_lptn_parameters(
        cfg=cfg_lookup,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        rotor_sleeve_thickness_m=0.002,
    )
    lptn_names = {a.name for a in lptn.assumptions}
    assert "h_contact_stator_housing_w_m2k" in lptn_names
    assert "k_housing_w_mk" in lptn_names
    assert "k_slot_liner_w_mk" in lptn_names
    assert "r_adhesive_k_w" in lptn_names
    assert "r_bearing_to_shaft_k_w" in lptn_names

    w_kw, w_assump = build_windage_kwargs(cfg_lookup, 0.052, 0.26)
    w_res = evaluate_windage_loss(**w_kw)
    assert w_res.p_total_w >= 0.0
    w_names = {a.name for a in w_assump}
    assert "windage_roughness_bore_sleeve" in w_names
    assert "windage_air_density_kg_m3" in w_names

    # Also verify flooded & spray-mist windage regimes record their defaults
    cfg_flooded = cfg_lookup.model_copy(
        update={
            "winding_and_cooling": cfg_lookup.winding_and_cooling.model_copy(
                update={"stator_bore_sleeve_thickness_m": 0.0, "cooling_method": "flooded_oil"}
            )
        }
    )
    _, w_flood_assump = build_windage_kwargs(cfg_flooded, 0.052, 0.26)
    assert {"coolant_liquid_density_kg_m3", "windage_flooded_nu_m2_s", "windage_roughness_slotted_stator"} <= {
        a.name for a in w_flood_assump
    }
    cfg_spray = cfg_lookup.model_copy(
        update={
            "winding_and_cooling": cfg_lookup.winding_and_cooling.model_copy(
                update={"stator_bore_sleeve_thickness_m": 0.0, "cooling_method": "oil_spray_end_windings"}
            )
        }
    )
    _, w_spray_assump = build_windage_kwargs(cfg_spray, 0.052, 0.26)
    assert {"windage_spray_mist_density_kg_m3", "windage_spray_mist_nu_m2_s"} <= {
        a.name for a in w_spray_assump
    }

    geom = build_cad_geometry_from_config(
        cfg=cfg_lookup,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.108,
        rotor_outer_diameter_m=0.1052,
        rotor_inner_diameter_m=0.048,
        active_stack_length_m=0.26,
        slot_opening_m=0.0024,
        tooth_tip_height_m=0.0012,
        slot_depth_m=0.024,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        sleeve_thickness_m=0.002,
    )
    bom = build_bom_and_mass_rollup(
        cfg=cfg_lookup,
        geom=geom,
        k_cu_net=0.58,
        peak_torque_nm=480.0,
        weighted_loss_kw=6.5,
    )
    bom_names = {a.name for a in bom.assumptions}
    assert "shaft_mass_density_kg_m3" in bom_names
    assert "coolant_liquid_density_kg_m3" in bom_names

    merged = collect_report_assumptions(lptn.assumptions, w_assump)
    pkg = _synthetic_package().model_copy(update={"bom_and_mass": bom, "assumptions": merged})
    md = render_design_report_markdown(pkg)
    assert "### Assumed Engineering Defaults" in md
    assert "`h_contact_stator_housing_w_m2k`" in md
    assert "`windage_air_density_kg_m3`" in md
    assert "`coolant_liquid_density_kg_m3`" in md
    assert "`shaft_mass_density_kg_m3`" in md


def test_lptn_seven_properties_tracked_flooded_matches_windage_and_hub_derived(tmp_path: Path) -> None:
    """M2: All 7 LPTN defaults are config/geometry-derived or tracked, and flooded airgap matches windage."""
    from src.config_adapters import build_windage_kwargs

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    lptn = build_lptn_parameters(
        cfg=cfg,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        rotor_sleeve_thickness_m=0.002,
    )
    # 1. rotor_hub_thickness_m derived from geometry: r_gap - (gap + bore_sleeve) - sleeve_t - h_mag - r_shaft_out
    expected_hub_t = (
        0.5 * 0.107
        - cfg.regulatory_envelope.mechanical_airgap_min_m
        - (cfg.winding_and_cooling.stator_bore_sleeve_thickness_m or 0.0)
        - 0.002  # explicit rotor_sleeve_thickness_m
        - 0.009
        - 0.5 * cfg.rotor_core_and_shaft.shaft_outer_diameter_min_m
    )
    assert math.isclose(lptn.rotor_hub_thickness_m, expected_hub_t, rel_tol=1e-9)
    assert not math.isclose(lptn.rotor_hub_thickness_m, 0.015, rel_tol=1e-6)

    # 2. The remaining 6 formerly silent LPTN properties (+ in_slot_channel_dh_m) appear in lptn.assumptions
    lptn_names = {a.name for a in lptn.assumptions}
    for expected_key in (
        "airgap_air_k_w_mk",
        "windage_air_nu_m2_s",
        "airgap_air_pr",
        "airgap_emissivity_eff",
        "k_stator_iron_axial_w_mk",
        "k_stator_bore_sleeve_w_mk",
        "in_slot_channel_dh_m",
    ):
        assert expected_key in lptn_names, f"Missing assumption record for {expected_key}"

    # 3. Flooded gap switches both windage & LPTN airgap properties identically and tracks them
    wind_flood = cfg.winding_and_cooling.model_copy(
        update={
            "stator_bore_sleeve_thickness_m": 0.0,
            "cooling_method": "flooded_oil",
            "coolant_density_kg_m3": None,
            "coolant_specific_heat_j_kgk": None,
        }
    )
    cfg_flood = cfg.model_copy(update={"winding_and_cooling": wind_flood})
    lptn_flood = build_lptn_parameters(
        cfg=cfg_flood,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        rotor_sleeve_thickness_m=0.002,
    )
    w_kw, _ = build_windage_kwargs(cfg_flood, rotor_outer_radius_m=0.052, stack_length_m=0.26)
    assert math.isclose(lptn_flood.airgap_fluid_nu_m2_s, float(w_kw["fluid_kinematic_viscosity_m2_s"]), rel_tol=1e-9)
    assert math.isclose(lptn_flood.airgap_fluid_nu_m2_s, 4.0e-6, rel_tol=1e-9)
    assert math.isclose(lptn_flood.airgap_fluid_k_w_mk, 0.14, rel_tol=1e-9)
    assert lptn_flood.airgap_fluid_pr > 10.0
    flood_names = {a.name for a in lptn_flood.assumptions}
    assert {"windage_flooded_nu_m2_s", "coolant_oil_k_w_mk", "airgap_fluid_pr"} <= flood_names

    # 4. Flooded gap with fluid_props_csv routes exact CSV properties into both LPTN and windage
    csv_path = tmp_path / "test_oil_fluid_props.csv"
    csv_path.write_text(
        "temp_c,density_kg_m3,specific_heat_j_kgk,thermal_conductivity_w_mk,dynamic_viscosity_pa_s\n"
        "50.0,880.0,2100.0,0.135,0.012\n"
        "80.0,860.0,2200.0,0.130,0.006\n",
        encoding="utf-8",
    )
    lptn_csv = build_lptn_parameters(
        cfg=cfg_flood,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        fluid_props_csv=csv_path,
        rotor_sleeve_thickness_m=0.002,
    )
    w_csv_kw, _ = build_windage_kwargs(cfg_flood, 0.052, 0.26, fluid_props_csv=csv_path)
    assert math.isclose(lptn_csv.airgap_fluid_nu_m2_s, float(w_csv_kw["fluid_kinematic_viscosity_m2_s"]), rel_tol=1e-9)
    assert math.isclose(lptn_csv.airgap_fluid_k_w_mk, 0.1325, rel_tol=1e-9)

    # 5. Outer-rotor config without rotor_hub_thickness_m must raise ValueError (no silent 0.015 default)
    cfg_outer = cfg.model_copy(
        update={
            "machine_topology": cfg.machine_topology.model_copy(update={"flux_direction": "radial_outer_rotor"}),
            "rotor_sleeve": None,
            "open_parameters_for_sweep": [],
        }
    )
    with pytest.raises(ValueError, match="rotor_hub_thickness_m"):
        build_lptn_parameters(cfg_outer, 0.140, 0.120, 0.040, 0.012, 0.018, 0.0045, 0.006, 0.018, 24, 0.005, 0.58)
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
        rotor_hub_thickness_m=0.011,
    )
    assert math.isclose(lptn_out.rotor_hub_thickness_m, 0.011, rel_tol=1e-9)


def test_lptn_hub_and_windage_shaft_od_explicit_vs_min_bound_assumption() -> None:
    """P2: Omitted shaft_outer_diameter_m falls back to min bound with AssumedProperty; explicit value suppresses it."""
    import sys

    sys.path.insert(0, str(SCAFFOLD_ROOT / "tests"))
    from test_deliverables_report import _synthetic_package
    from src.config_adapters import build_windage_kwargs
    from src.postproc.design_report import collect_report_assumptions, render_design_report_markdown

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")

    # 1. No shaft_outer_diameter_m given -> both adapters record min-bound assumptions & report renders them
    lptn_min = build_lptn_parameters(
        cfg=cfg,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        rotor_sleeve_thickness_m=0.002,
    )
    hub_assump = next((a for a in lptn_min.assumptions if a.name == "rotor_hub_thickness_m"), None)
    assert hub_assump is not None
    assert math.isclose(hub_assump.value, lptn_min.rotor_hub_thickness_m, rel_tol=1e-9)
    assert "shaft_outer_diameter_min_m" in hub_assump.reason
    assert "mechanical_airgap_min_m" in hub_assump.reason
    assert "0.0020" in hub_assump.reason and "explicit rotor_sleeve_thickness_m" in hub_assump.reason
    assert "0.0090" in hub_assump.reason

    w_min, w_assump_min = build_windage_kwargs(cfg, 0.052, 0.26)
    r_shaft_assump = next((a for a in w_assump_min if a.name == "windage_r_shaft_m"), None)
    assert r_shaft_assump is not None
    assert math.isclose(
        r_shaft_assump.value, 0.5 * cfg.rotor_core_and_shaft.shaft_outer_diameter_min_m, rel_tol=1e-9
    )
    assert math.isclose(float(w_min["r_shaft_m"]), r_shaft_assump.value, rel_tol=1e-9)
    assert "shaft_outer_diameter_min_m" in r_shaft_assump.reason
    assert "mechanical_airgap_min_m" in r_shaft_assump.reason

    merged = collect_report_assumptions(lptn_min.assumptions, w_assump_min)
    md = render_design_report_markdown(_synthetic_package().model_copy(update={"assumptions": merged}))
    assert "`rotor_hub_thickness_m`" in md
    assert "`windage_r_shaft_m`" in md

    # 2. Explicit shaft_outer_diameter_m = 0.042 -> hub = r_mag_in - 0.021 and no min-bound assumptions recorded
    lptn_exp = build_lptn_parameters(
        cfg=cfg,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        rotor_sleeve_thickness_m=0.002,
        shaft_outer_diameter_m=0.042,
    )
    r_mag_in_expected = (
        0.5 * 0.107
        - cfg.regulatory_envelope.mechanical_airgap_min_m
        - (cfg.winding_and_cooling.stator_bore_sleeve_thickness_m or 0.0)
        - 0.002
        - 0.009
    )
    assert math.isclose(lptn_exp.rotor_hub_thickness_m, r_mag_in_expected - 0.021, rel_tol=1e-9)
    assert "rotor_hub_thickness_m" not in {a.name for a in lptn_exp.assumptions}

    w_exp, w_assump_exp = build_windage_kwargs(cfg, 0.052, 0.26, shaft_outer_diameter_m=0.042)
    assert math.isclose(float(w_exp["r_shaft_m"]), 0.021, rel_tol=1e-9)
    assert "windage_r_shaft_m" not in {a.name for a in w_assump_exp}

    # 3. Explicit rotor_hub_thickness_m needs no hub assumption
    lptn_hub_exp = build_lptn_parameters(
        cfg=cfg,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        rotor_sleeve_thickness_m=0.002,
        rotor_hub_thickness_m=0.022,
    )
    assert math.isclose(lptn_hub_exp.rotor_hub_thickness_m, 0.022, rel_tol=1e-9)
    assert "rotor_hub_thickness_m" not in {a.name for a in lptn_hub_exp.assumptions}

    # 4. Candidate shaft OD below minimum bound raises ValueError
    with pytest.raises(ValueError, match="shaft_outer_diameter_m"):
        build_lptn_parameters(
            cfg=cfg,
            airgap_diameter_m=0.107,
            stack_length_m=0.26,
            stator_outer_radius_m=0.093,
            yoke_thickness_m=0.015,
            tooth_height_m=0.024,
            tooth_width_m=0.0052,
            slot_width_m=0.0055,
            slot_height_m=0.024,
            num_slots=36,
            magnet_thickness_m=0.009,
            k_cu_net=0.58,
            rotor_sleeve_thickness_m=0.002,
            shaft_outer_diameter_m=0.020,
        )
    with pytest.raises(ValueError, match="shaft_outer_diameter_m"):
        build_windage_kwargs(cfg, 0.052, 0.26, shaft_outer_diameter_m=0.020)


def test_candidate_mechanical_airgap_propagation_across_adapters() -> None:
    """M4: Widened candidate_mechanical_airgap_m propagates consistently across LPTN, windage, mesh, and CAD."""
    from src.cad.geometry_model import build_cad_geometry_from_config
    from src.config_adapters import build_mesh_geometry_inputs, build_windage_kwargs

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    widened_gap = 0.0020  # > cfg.regulatory_envelope.mechanical_airgap_min_m (0.0010 m)

    lptn_w = build_lptn_parameters(
        cfg=cfg,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        rotor_sleeve_thickness_m=0.002,
        candidate_mechanical_airgap_m=widened_gap,
    )
    assert math.isclose(lptn_w.airgap_clearance_m, widened_gap, rel_tol=1e-9)
    r_mag_in_expected = 0.5 * 0.107 - widened_gap - 0.002 - 0.009
    assert math.isclose(
        lptn_w.rotor_hub_thickness_m,
        r_mag_in_expected - 0.5 * cfg.rotor_core_and_shaft.shaft_outer_diameter_min_m,
        rel_tol=1e-9,
    )
    hub_assump = next((a for a in lptn_w.assumptions if a.name == "rotor_hub_thickness_m"), None)
    assert hub_assump is not None
    assert "candidate_mechanical_airgap_m=0.0020 m" in hub_assump.reason

    w_kw, w_assump = build_windage_kwargs(
        cfg, 0.052, 0.26, candidate_mechanical_airgap_m=widened_gap
    )
    expected_eff_gap = widened_gap - cfg.winding_and_cooling.stator_bore_sleeve_thickness_m
    assert math.isclose(float(w_kw["airgap_clearance_m"]), expected_eff_gap, rel_tol=1e-9)
    r_shaft_assump = next((a for a in w_assump if a.name == "windage_r_shaft_m"), None)
    assert r_shaft_assump is not None
    assert "candidate_mechanical_airgap_m=0.0020 m" in r_shaft_assump.reason

    mesh_in = build_mesh_geometry_inputs(
        cfg=cfg,
        airgap_diameter_m=0.107,
        slot_opening_m=0.0022,
        tooth_width_m=0.0052,
        stator_yoke_thickness_m=0.015,
        rotor_yoke_thickness_m=0.020,
        magnet_thickness_m=0.009,
        pole_pairs=4,
        num_slots=36,
        rotor_sleeve_thickness_m=0.002,
        candidate_mechanical_airgap_m=widened_gap,
    )
    assert math.isclose(mesh_in.mechanical_airgap_m, widened_gap, rel_tol=1e-9)

    # Compare against CAD geometry using consistent stator ID / rotor OD for the widened gap
    cad_geom = build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=4,
        num_slots=36,
        stator_outer_diameter_m=0.186,
        stator_inner_diameter_m=0.108,
        rotor_outer_diameter_m=0.104,
        rotor_inner_diameter_m=0.032,
        active_stack_length_m=0.26,
        slot_opening_m=0.0022,
        tooth_tip_height_m=0.0012,
        slot_depth_m=0.024,
        tooth_width_m=0.0052,
        magnet_thickness_m=0.009,
        sleeve_thickness_m=0.002,
    )
    assert math.isclose(cad_geom.airgap_mechanical_m, lptn_w.airgap_clearance_m, rel_tol=1e-9)
    assert math.isclose(cad_geom.airgap_mechanical_m, mesh_in.mechanical_airgap_m, rel_tol=1e-9)

    # Candidate gap below regulatory floor raises ValueError in all three adapters
    sub_floor = cfg.regulatory_envelope.mechanical_airgap_min_m - 0.0002
    with pytest.raises(ValueError, match="candidate_mechanical_airgap_m"):
        build_lptn_parameters(
            cfg=cfg,
            airgap_diameter_m=0.107,
            stack_length_m=0.26,
            stator_outer_radius_m=0.093,
            yoke_thickness_m=0.015,
            tooth_height_m=0.024,
            tooth_width_m=0.0052,
            slot_width_m=0.0055,
            slot_height_m=0.024,
            num_slots=36,
            magnet_thickness_m=0.009,
            k_cu_net=0.58,
            rotor_sleeve_thickness_m=0.002,
            candidate_mechanical_airgap_m=sub_floor,
        )
    with pytest.raises(ValueError, match="candidate_mechanical_airgap_m"):
        build_windage_kwargs(cfg, 0.052, 0.26, candidate_mechanical_airgap_m=sub_floor)
    with pytest.raises(ValueError, match="candidate_mechanical_airgap_m"):
        build_mesh_geometry_inputs(
            cfg=cfg,
            airgap_diameter_m=0.107,
            slot_opening_m=0.0022,
            tooth_width_m=0.0052,
            stator_yoke_thickness_m=0.015,
            rotor_yoke_thickness_m=0.020,
            magnet_thickness_m=0.009,
            pole_pairs=4,
            num_slots=36,
            rotor_sleeve_thickness_m=0.002,
            candidate_mechanical_airgap_m=sub_floor,
        )


def test_shaft_rotordynamics_adapter_tracks_defaults_and_g25_force() -> None:
    """A2: build_shaft_rotordynamics_kwargs tracks defaults, enforces t_rated_nm, and merges into Design Report."""
    import sys

    sys.path.insert(0, str(SCAFFOLD_ROOT / "tests"))
    from test_deliverables_report import _synthetic_package
    from src.config_adapters import build_shaft_rotordynamics_kwargs, build_windage_kwargs
    from src.mechanics.rotor_mechanics import evaluate_shaft_and_rotordynamics
    from src.postproc.design_report import collect_report_assumptions, render_design_report_markdown

    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    sh_kw, sh_assump = build_shaft_rotordynamics_kwargs(
        cfg=cfg,
        rotor_effective_mass_kg=4.5,
        t_sc_pk_nm=650.0,
        bearing_pitch_diameter_m=0.052,
        bearing_dynamic_capacity_c_n=28000.0,
        bearing_max_dm_n_mm_rpm=1.8e6,
        pole_pairs=4,
        rotor_polar_inertia_kg_m2=0.008,
    )
    sh_names = {a.name for a in sh_assump}
    for expected in (
        "shaft_outer_diameter_m",
        "shaft_balance_grade_g_mm_s",
        "shaft_torsion_kt",
        "shaft_bending_kt",
        "bearing_axial_preload_n",
        "bearing_iso281_x_factor",
        "bearing_iso281_y_factor",
        "bearing_iso281_e_threshold",
        "bearing_palmgren_f0",
        "bearing_friction_coeff",
        "bearing_lubricant_kinematic_viscosity_m2_s",
        "shaft_torsional_separation_margin",
    ):
        assert expected in sh_names, f"Missing assumption record for {expected}"

    assert math.isclose(float(sh_kw["balance_grade_g_mm_s"]), 2.5, rel_tol=1e-9)
    assert tuple(sh_kw["dwell_speeds_rpm"]) == tuple(  # type: ignore[arg-type]
        op.speed_rpm for op in cfg.duty_cycle_and_objectives.operating_points
    )
    sh_res = evaluate_shaft_and_rotordynamics(**sh_kw)  # type: ignore[arg-type]
    omega_max = cfg.regulatory_envelope.max_operating_speed_rpm * 2.0 * math.pi / 60.0
    assert math.isclose(sh_res.unbalance_force_n, 4.5 * (2.5e-3 / omega_max) * (omega_max**2), rel_tol=1e-9)

    # Explicit overrides suppress assumption records
    _, sh_exp_assump = build_shaft_rotordynamics_kwargs(
        cfg=cfg,
        rotor_effective_mass_kg=4.5,
        t_sc_pk_nm=650.0,
        bearing_pitch_diameter_m=0.052,
        bearing_dynamic_capacity_c_n=28000.0,
        bearing_max_dm_n_mm_rpm=1.8e6,
        shaft_outer_diameter_m=0.038,
        balance_grade_g_mm_s=1.0,
    )
    sh_exp_names = {a.name for a in sh_exp_assump}
    assert "shaft_outer_diameter_m" not in sh_exp_names
    assert "shaft_balance_grade_g_mm_s" not in sh_exp_names

    # shaft_ultimate_strength_pa without t_rated_nm raises ValueError
    with pytest.raises(ValueError, match="t_rated_nm"):
        build_shaft_rotordynamics_kwargs(
            cfg=cfg,
            rotor_effective_mass_kg=4.5,
            t_sc_pk_nm=650.0,
            bearing_pitch_diameter_m=0.052,
            bearing_dynamic_capacity_c_n=28000.0,
            bearing_max_dm_n_mm_rpm=1.8e6,
            shaft_ultimate_strength_pa=1800e6,
        )

    lptn = build_lptn_parameters(
        cfg=cfg,
        airgap_diameter_m=0.107,
        stack_length_m=0.26,
        stator_outer_radius_m=0.093,
        yoke_thickness_m=0.015,
        tooth_height_m=0.024,
        tooth_width_m=0.0052,
        slot_width_m=0.0055,
        slot_height_m=0.024,
        num_slots=36,
        magnet_thickness_m=0.009,
        k_cu_net=0.58,
        rotor_sleeve_thickness_m=0.002,
    )
    _, w_assump = build_windage_kwargs(cfg, 0.052, 0.26)
    merged = collect_report_assumptions(lptn.assumptions, w_assump, sh_assump)
    md = render_design_report_markdown(_synthetic_package().model_copy(update={"assumptions": merged}))
    assert "`shaft_balance_grade_g_mm_s`" in md
    assert "`bearing_iso281_x_factor`" in md
