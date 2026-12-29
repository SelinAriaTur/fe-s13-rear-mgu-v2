"""Tests for BOM weight-range rollup, recommendations engine, and consolidated Stage 7 report."""

from __future__ import annotations

import csv
import json
import re
from pathlib import Path

import pytest

from src.cad.geometry_model import build_cad_geometry_from_config
from src.config_loader import load_design_requirements
from src.postproc.bom_and_mass import build_bom_and_mass_rollup, export_bom_csv
from src.postproc.design_report import (
    ComplianceCheckItem,
    DesignDeliverablePackage,
    DfmToleranceSummary,
    DocumentControl,
    ElectromagneticSummary,
    FaultCaseResult,
    InverterInsulationSummary,
    MechanicalNvhSummary,
    ThermalSummary,
    evaluate_gate_7_readiness,
    export_design_deliverables_package,
)
from src.postproc.recommendations import RecommendationContext, generate_engineering_recommendations

SCAFFOLD_ROOT = Path(__file__).resolve().parent.parent


def _synthetic_package(*, fault_fail: bool = False) -> DesignDeliverablePackage:
    cfg = load_design_requirements(SCAFFOLD_ROOT / "config" / "design_requirements.example.json")
    geom = build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=3,
        num_slots=36,
        stator_outer_diameter_m=0.166,
        stator_inner_diameter_m=0.1008,
        rotor_outer_diameter_m=0.098,
        rotor_inner_diameter_m=0.054,
        active_stack_length_m=0.11,
        slot_opening_m=0.0022,
        tooth_tip_height_m=0.0012,
        slot_depth_m=0.020,
        tooth_width_m=0.0046,
        magnet_thickness_m=0.008,
        magnet_pole_arc_ratio=0.90,
        halbach_segments_per_pole=3,
        sleeve_thickness_m=0.002,
    )
    faults = [
        FaultCaseResult(
            case_id="CASE-01",
            current_source="fixed_vector",
            rotor_temp_c=220.0,
            peak_phase_current_a_pk=919.2,
            peak_fault_torque_nm=480.0,
            min_b_parallel_t=0.52,
            max_h_opposing_a_m=480000.0,
            hk_margin_pct=41.5,
            sc_mech_sf=2.4,
            passed=True,
        ),
        FaultCaseResult(
            case_id="CASE-04",
            current_source="solve_transient_ode",
            rotor_temp_c=220.0,
            peak_phase_current_a_pk=1080.0,
            peak_fault_torque_nm=-620.0,
            i2t_worst_phase_a2s=18500.0,
            min_b_parallel_t=0.21 if not fault_fail else -0.15,
            max_h_opposing_a_m=720000.0 if not fault_fail else 910000.0,
            hk_margin_pct=12.2 if not fault_fail else -11.0,
            irreversible_flux_drop_pct=0.0 if not fault_fail else 2.4,
            sc_mech_sf=1.85,
            passed=not fault_fail,
        ),
        FaultCaseResult(
            case_id="CASE-05_COLD",
            current_source="solve_transient_ode",
            rotor_temp_c=-20.0,
            peak_phase_current_a_pk=1240.0,
            peak_fault_torque_nm=980.0,
            i2t_worst_phase_a2s=24000.0,
            min_b_parallel_t=0.45,
            max_h_opposing_a_m=640000.0,
            hk_margin_pct=36.0,
            sc_mech_sf=1.55,
            passed=True,
        ),
    ]
    extra_cases = [
        FaultCaseResult(
            case_id=cid,
            current_source="fixed_vector" if cid in ("CASE-02", "CASE-03", "CASE-06") else "solve_transient_ode",
            rotor_temp_c=-20.0 if cid == "CASE-04_COLD" else 220.0,
            peak_phase_current_a_pk=1050.0,
            peak_fault_torque_nm=620.0,
            i2t_worst_phase_a2s=16000.0 if "CASE-04" in cid or "CASE-05" in cid else None,
            min_b_parallel_t=0.35,
            max_h_opposing_a_m=680000.0,
            hk_margin_pct=20.0,
            sc_mech_sf=1.65,
            passed=True,
        )
        for cid in ("CASE-02", "CASE-03", "CASE-04_COLD", "CASE-05", "CASE-06")
    ]
    faults.extend(extra_cases)
    return DesignDeliverablePackage(
        doc_control=DocumentControl(
            report_id="RPT-SYNTH-001",
            revision="v1.0",
            library_lock_sha="deadbeef1234",
            design_status="DESIGN_FREEZE" if not fault_fail else "HOLD",
        ),
        requirements=cfg,
        geometry=geom,
        compliance_matrix=[
            ComplianceCheckItem(
                constraint_id="REG-01",
                parameter="Max Package OD",
                required_limit="<= 210.0 mm",
                achieved_value="206.0 mm",
                status="PASS",
                citation="Synthetic Contract Sec 3",
            ),
            ComplianceCheckItem(
                constraint_id="REG-02",
                parameter="Min Lamination Thickness",
                required_limit=">= 0.050 mm",
                achieved_value="0.150 mm",
                status="PASS",
                citation="Synthetic Contract Sec 4",
            ),
        ],
        em_summary=ElectromagneticSummary(
            winding_factor_kw1=0.966,
            turns_per_phase_series=16,
            parallel_paths=2,
            net_copper_fill_kcu=0.58,
            current_density_cont_a_mm2=15.5,
            current_density_peak_a_mm2=27.2,
            linear_loading_a_m=92000.0,
            a_j_product_a2_m3=1.426e12,
            rated_torque_nm=245.5,
            peak_torque_nm=480.0,
            torque_ripple_pk_pk_pct=1.65,
            airgap_flux_density_fundamental_t=0.96,
            stator_tooth_flux_density_t=2.12,
            stator_yoke_flux_density_t=1.78,
            flux_density_source="fea",
            flux_density_operating_point="peak_torque",
            flux_density_torque_nm=480.0,
            flux_density_current_arms=360.0,
            flux_density_speed_rpm=7500.0,
            flux_density_magnet_temp_c=180.0,
            psi_d_no_load_wb=0.112,
            ld_saturated_h=1.18e-4,
            lq_saturated_h=1.21e-4,
            r_dc_20c_ohm=0.0085,
            r_ew_20c_ohm=0.0021,
            l_ew_h=1.4e-5,
            top_layer_k_ac_max=1.24,
            copper_loss_rated_w=2850.0,
            iron_loss_rated_w=1920.0,
            magnet_eddy_loss_rated_w=160.0,
            sleeve_eddy_loss_rated_w=45.0,
            windage_and_bearing_loss_rated_w=380.0,
            mission_weighted_efficiency_pct=96.85,
            peak_efficiency_pct=97.62,
            arkkio_vs_park_error_pct=0.38,
            mesh_convergence_passed=True,
            core_loss_fit_max_rel_err_pct=8.5,
            core_loss_fit_status="PASS",
            cad_vs_fea_parity_passed=True,
            cad_vs_fea_magnet_angles_verified=True,
        ),
        inverter_summary=InverterInsulationSummary(
            svpwm_v_ll_pk_req_at_base_v=582.0,
            svpwm_v_ll_pk_avail_at_vmin_v=617.5,
            svpwm_headroom_pct=5.75,
            power_factor_rated=0.91,
            pwm_to_fund_ratio_at_nmax=20.0,
            asc_characteristic_current_a_pk=420.0,
            cold_ucg_e_ll_pk_v=1410.0,
            hot_ucg_e_ll_pk_v=1295.0,
            pdiv_required_surge_v_pk=1600.0,
            pdiv_margin_pct=25.0,
            adiabatic_pulse_delta_t_k=14.5,
            inverter_efficiency_weighted_pct=98.4,
            requires_edm_mitigation=True,
        ),
        fault_cases=faults,
        thermal_summary=ThermalSummary(
            steady_winding_hotspot_c=164.0,
            steady_magnet_temp_c=178.0,
            steady_sleeve_or_core_temp_c=169.0,
            steady_bearing_temp_c=112.0,
            peak_pulse_winding_hotspot_c=186.0,
            peak_pulse_magnet_temp_c=194.0,
            stall_winding_hotspot_c=179.0,
            soak_back_magnet_temp_c=198.0,
            coolant_outlet_temp_c=81.5,
            coolant_delta_p_nom_pa=42000.0,
            coolant_delta_p_cold_soak_pa=118000.0,
            winding_cont_margin_k=36.0,
            winding_pulse_margin_k=14.0,
            magnet_margin_k=26.0,
            sleeve_or_bearing_margin_k=42.0,
            fea_to_lptn_closed=True,
        ),
        mechanical_summary=MechanicalNvhSummary(
            sleeve_min_contact_pressure_mpa=22.4,
            sleeve_governing_corner="cold_overspeed",
            sleeve_min_hoop_sf=2.15,
            sleeve_min_radial_delam_sf=1.95,
            p_hub_magnet_min_mpa=14.2,
            shaft_torsion_sf_sc_peak=1.82,
            adhesive_shear_sf_sc_peak=1.90,
            ncr1_rpm=37400.0,
            ncr1_to_overspeed_ratio=1.56,
            bearing_l10h_hours=1850.0,
            dynamic_airgap_closure_pct=18.5,
            dominant_nvh_radial_mode_r=6,
            dominant_nvh_freq_hz=2000.0,
            nvh_min_modal_margin_pct=24.0,
        ),
        dfm_summary=DfmToleranceSummary(
            br_min_torque_drop_pct=1.7,
            magnet_angle_2deg_torque_var_pct=0.45,
            eccentricity_10pct_ump_n=285.0,
            parallel_path_emf_unbalance_pct=0.85,
            upper_build_factor_efficiency_drop_pct=0.32,
            pareto_candidate_count=40,
            pareto_notes="NSGA-II knee selected for thermal/demag buffer",
        ),
    )


def test_bom_and_weight_range_invariants(tmp_path: Path) -> None:
    pkg = _synthetic_package()
    rollup = build_bom_and_mass_rollup(
        cfg=pkg.requirements,
        geom=pkg.geometry,
        k_cu_net=0.58,
        peak_torque_nm=480.0,
        weighted_loss_kw=5.355,
    )
    s = rollup.summary
    assert len(rollup.items) >= 10
    for item in rollup.items:
        assert item.mass_min_kg <= item.mass_nom_kg <= item.mass_max_kg

    # Strict mass tier ordering: active_em <= active+insul <= dry <= wet
    assert s.active_em_rss_kg.nom_kg <= s.active_plus_insulation_rss_kg.nom_kg
    assert s.active_plus_insulation_rss_kg.nom_kg <= s.dry_assembly_rss_kg.nom_kg
    assert s.dry_assembly_rss_kg.nom_kg <= s.wet_assembly_rss_kg.nom_kg

    # Statistical invariant: RSS interval always lies inside worst-case arithmetic interval
    assert s.dry_assembly_worst_case_kg.min_kg <= s.dry_assembly_rss_kg.min_kg
    assert s.dry_assembly_rss_kg.max_kg <= s.dry_assembly_worst_case_kg.max_kg

    # Check M_eff equation
    expected_m_eff = s.dry_assembly_rss_kg.nom_kg + 5.355 * pkg.requirements.duty_cycle_and_objectives.mass_equivalence_kg_per_kw_loss
    assert abs(s.vehicle_effective_mass_kg.nom_kg - expected_m_eff) < 1e-3

    csv_path = export_bom_csv(rollup, tmp_path / "bom.csv")
    assert csv_path.is_file()
    with csv_path.open("r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert any(r["item_id"] == "SUBTOTAL-DRY-RSS" for r in rows)


def test_recommendations_rule_triggers() -> None:
    ctx = RecommendationContext(
        rotor_type="spm_halbach",
        flux_direction="radial_inner_rotor",
        v_dc_bus_max_v=1000.0,
        core_loss_build_factor=1.30,
        worst_hk_margin_pct=3.5,
        any_fault_failed=True,
        max_irreversible_flux_drop_pct=1.2,
        worst_sc_mech_sf=1.05,
        winding_cont_margin_k=8.0,
        winding_pulse_margin_k=4.0,
        magnet_margin_k=10.0,
        sleeve_or_bearing_margin_k=9.0,
        fea_to_lptn_closed=False,
        cold_soak_delta_p_pa=210000.0,
        sleeve_min_contact_pressure_mpa=8.0,
        sleeve_min_sf=1.45,
        sleeve_sf_req=1.50,
        ipm_bridge_goodman_sf=None,
        ncr1_to_overspeed_ratio=1.25,
        airgap_closure_pct=45.0,
        nvh_min_modal_margin_pct=10.0,
        svpwm_headroom_pct=-1.5,
        pwm_to_fund_ratio_at_nmax=12.0,
        pdiv_margin_pct=10.0,
        top_layer_k_ac=1.75,
        cold_ucg_e_ll_pk_v=1450.0,
        passes_active_mass_nom=True,
        passes_active_mass_worst_case=False,
        active_mass_margin_nom_kg=0.2,
        active_mass_margin_worst_max_kg=-0.4,
        mass_declaration_band_pct=4.5,
        overhead_estimate_fraction_of_dry=0.25,
    )
    recs = generate_engineering_recommendations(ctx)
    p0_titles = [r.title for r in recs if r.priority == "P0_CRITICAL"]
    assert len(p0_titles) >= 5
    assert recs[0].rec_id == "REC-01"
    assert any(r.category == "PROTOTYPING" for r in recs)
    assert any(r.category == "VALIDATION_TEST" for r in recs)


def test_deliverables_package_markdown_and_bom_without_cad(tmp_path: Path) -> None:
    """Core deliverables export (Markdown, BOM CSV, summary JSON) works with zero optional CAD/PDF deps."""
    pkg_fail = _synthetic_package(fault_fail=True)
    out_fail = tmp_path / "deliverables_fail"
    res_fail = export_design_deliverables_package(pkg_fail, out_fail, generate_cad=False, generate_pdf=False)
    assert res_fail.gate7_status == "HOLD_OPEN_ISSUES"
    assert res_fail.report_md_path.is_file()
    assert res_fail.bom_csv_path.is_file()
    assert res_fail.summary_json_path.is_file()


def test_end_to_end_deliverables_package_export_pass_and_hold(tmp_path: Path) -> None:
    pytest.importorskip("gmsh", reason="gmsh optional extra ('cad'/'fea') required for 3D STEP CAD export")
    pkg_pass = _synthetic_package(fault_fail=False)
    out_pass = tmp_path / "deliverables_pass"
    res = export_design_deliverables_package(pkg_pass, out_pass, generate_cad=True, generate_pdf=True)

    assert res.gate7_status == "READY_FOR_FREEZE"
    assert res.step_verified and res.dxf_verified
    assert res.report_md_path.is_file()
    assert res.bom_csv_path.is_file()
    assert res.summary_json_path.is_file()
    assert res.cad_manifest_path is not None and res.cad_manifest_path.is_file()

    md_text = res.report_md_path.read_text(encoding="utf-8")
    for heading in (
        "## 1. Document Control",
        "## 2. Key Design Requirements",
        "## 3. Final Frozen Geometry & CAD Deliverables Manifest",
        "## 6. Worst-Case Fault & Demagnetization Audit",
        "## 10. Bill of Materials (BOM) & Weight-Range Rollup",
        "## 11. Prototyping Plan & Next Design Iteration Recommendations",
        "## 12. Baseline v3 Freeze Block & Gate 7 Sign-Off",
        "### 12.1 Engineering Sign-Off & 3D / Test Handoff Checklist",
    ):
        assert heading in md_text
    assert re.search(r"\bnan\b", md_text.lower()) is None
    assert re.search(r"\bNone\b", md_text) is None
    assert "cad_solid_volume" in md_text

    summary_json = json.loads(res.summary_json_path.read_text(encoding="utf-8"))
    assert summary_json["bom_and_mass"]["summary"]["passes_active_mass_nom"] is True

    if res.report_pdf_path is not None:
        assert res.report_pdf_path.is_file()
        assert res.report_pdf_path.read_bytes()[:5] == b"%PDF-"

    # Negative check: fault failure must block Gate 7 freeze
    pkg_fail = _synthetic_package(fault_fail=True)
    out_fail = tmp_path / "deliverables_fail"
    res_fail = export_design_deliverables_package(pkg_fail, out_fail, generate_cad=False, generate_pdf=False)
    assert res_fail.gate7_status == "HOLD_OPEN_ISSUES"


def test_dec026_gate7_enforces_all_mechanical_and_nvh_metrics() -> None:
    from src.postproc.design_report import evaluate_gate_7_readiness

    base = _synthetic_package(fault_fail=False)
    for bad_mech_updates in (
        {"sleeve_min_radial_delam_sf": 0.9},
        {"adhesive_shear_sf_sc_peak": 0.8},
        {"bearing_l10h_hours": 200.0},
        {"dynamic_airgap_closure_pct": 60.0},
        {"nvh_min_modal_margin_pct": 5.0},
        {"p_hub_magnet_min_mpa": -1.0},
        {"sleeve_min_contact_pressure_mpa": None},
    ):
        bad_mech = base.mechanical_summary.model_copy(update=bad_mech_updates)
        pkg_bad = base.model_copy(update={"mechanical_summary": bad_mech})
        items = evaluate_gate_7_readiness(pkg_bad)
        mech_item = [it for it in items if "Mechanical" in it.gate_item][0]
        assert mech_item.status == "FAIL", f"Failed to block on {bad_mech_updates}"


def test_dec028_gate7_closure_and_handoff_checklist() -> None:
    from src.postproc.design_report import PHASE_7_HANDOFF_CHECKLIST, evaluate_gate_7_readiness

    assert len(PHASE_7_HANDOFF_CHECKLIST) == 4
    base = _synthetic_package(fault_fail=False)
    assert not any(it.status == "FAIL" for it in evaluate_gate_7_readiness(base))

    def _status_for(pkg_mod: DesignDeliverablePackage, key: str) -> str:
        items = evaluate_gate_7_readiness(pkg_mod)
        return [it.status for it in items if key in it.gate_item][0]

    # Package envelope OD/axial overflow -> Regulatory FAIL
    assert _status_for(
        base.model_copy(update={"geometry": base.geometry.model_copy(update={"housing_outer_diameter_m": 0.250})}),
        "Regulatory",
    ) == "FAIL"

    # Torque deficit & copper current density overflow -> EM FAIL
    assert _status_for(
        base.model_copy(update={"em_summary": base.em_summary.model_copy(update={"peak_torque_nm": 150.0})}),
        "2D FEA Accuracy",
    ) == "FAIL"
    assert _status_for(
        base.model_copy(update={"em_summary": base.em_summary.model_copy(update={"current_density_cont_a_mm2": 32.0})}),
        "2D FEA Accuracy",
    ) == "FAIL"

    # Inverter AOC overvoltage & ASC continuous overcurrent & low PWM ratio -> Inverter FAIL
    req_aoc = base.requirements.model_copy(
        update={
            "electrical_operating_limits": base.requirements.electrical_operating_limits.model_copy(
                update={"ucg_safe_state": "active_open_circuit"}
            )
        }
    )
    assert _status_for(base.model_copy(update={"requirements": req_aoc}), "Inverter") == "FAIL"
    assert _status_for(
        base.model_copy(update={"inverter_summary": base.inverter_summary.model_copy(update={"asc_characteristic_current_a_pk": 900.0})}),
        "Inverter",
    ) == "FAIL"
    assert _status_for(
        base.model_copy(update={"inverter_summary": base.inverter_summary.model_copy(update={"pwm_to_fund_ratio_at_nmax": 8.0})}),
        "Inverter",
    ) == "FAIL"

    # Missing required case_id & >1% irreversible drop -> Fault FAIL
    assert _status_for(base.model_copy(update={"fault_cases": base.fault_cases[:-1]}), "Fault Demag") == "FAIL"
    f_drop = base.fault_cases[0].model_copy(update={"hk_margin_pct": -2.0, "irreversible_flux_drop_pct": 1.2})
    assert _status_for(
        base.model_copy(update={"fault_cases": [f_drop, *base.fault_cases[1:]]}), "Fault Demag"
    ) == "FAIL"

    # Thermal stall / soak / bearing over-temp -> Thermal FAIL (even when stale margin floats >= 0)
    assert _status_for(
        base.model_copy(update={"thermal_summary": base.thermal_summary.model_copy(update={"stall_winding_hotspot_c": 240.0})}),
        "Thermal",
    ) == "FAIL"
    assert _status_for(
        base.model_copy(update={"thermal_summary": base.thermal_summary.model_copy(update={"steady_bearing_temp_c": 175.0})}),
        "Thermal",
    ) == "FAIL"

    # Missing IPM Goodman SF on unsleeved rotor & missing hub-magnet pressure on sleeved rotor -> Mechanical FAIL
    req_ipm = base.requirements.model_copy(update={"rotor_sleeve": None})
    assert _status_for(base.model_copy(update={"requirements": req_ipm}), "Mechanical") == "FAIL"
    assert _status_for(
        base.model_copy(update={"mechanical_summary": base.mechanical_summary.model_copy(update={"p_hub_magnet_min_mpa": None})}),
        "Mechanical",
    ) == "FAIL"


def test_gate7_negative_hk_without_recoil_drop_fails() -> None:
    """Negative H_k margin with omitted recoil drop must FAIL even if passed=True."""
    pkg = _synthetic_package()
    cases = []
    for f in pkg.fault_cases:
        d = f.model_dump()
        d.pop("irreversible_flux_drop_pct")
        d.pop("sc_mech_sf")
        d.update(hk_margin_pct=-15.0, passed=True)
        cases.append(FaultCaseResult(**d))
    pkg = pkg.model_copy(update={"fault_cases": cases})
    row = next(i for i in evaluate_gate_7_readiness(pkg) if "Fault" in i.gate_item)
    assert row.status == "FAIL"


def test_gate7_missing_sc_mech_sf_is_pending_not_pass() -> None:
    """Omitting sc_mech_sf on any fault case must yield PENDING, never PASS."""
    pkg = _synthetic_package()
    d = pkg.fault_cases[0].model_dump()
    d.pop("sc_mech_sf")
    updated = [FaultCaseResult(**d), *pkg.fault_cases[1:]]
    pkg = pkg.model_copy(update={"fault_cases": updated})
    row = next(i for i in evaluate_gate_7_readiness(pkg) if "Fault" in i.gate_item)
    assert row.status == "PENDING"


def test_gate7_empty_fault_cases_fails_without_raising() -> None:
    """An empty fault_cases list must FAIL Gate 7 cleanly instead of raising ValueError."""
    pkg = _synthetic_package().model_copy(update={"fault_cases": []})
    row = next(i for i in evaluate_gate_7_readiness(pkg) if "Fault" in i.gate_item)
    assert row.status == "FAIL"


def test_gate7_uncomputed_mesh_convergence_is_pending() -> None:
    """Omitting mesh_convergence_passed must yield PENDING rather than defaulting to PASS."""
    pkg = _synthetic_package()
    d = pkg.em_summary.model_dump()
    d.pop("mesh_convergence_passed")
    pkg = pkg.model_copy(update={"em_summary": ElectromagneticSummary(**d)})
    row = next(i for i in evaluate_gate_7_readiness(pkg) if "2D FEA Accuracy" in i.gate_item)
    assert row.status == "PENDING"


def test_gate7_uncomputed_fea_to_lptn_closure_is_pending() -> None:
    """Omitting fea_to_lptn_closed must yield PENDING rather than defaulting to PASS."""
    pkg = _synthetic_package()
    d = pkg.thermal_summary.model_dump()
    d.pop("fea_to_lptn_closed")
    pkg = pkg.model_copy(update={"thermal_summary": ThermalSummary(**d)})
    row = next(i for i in evaluate_gate_7_readiness(pkg) if "Thermal" in i.gate_item)
    assert row.status == "PENDING"


def test_gate7_missing_config_mech_thresholds_are_pending() -> None:
    """Missing sc_mech_safety_factor_min or bearing_min_l10h_hours in config yields PENDING."""
    pkg = _synthetic_package()
    rotor_no_reqs = pkg.requirements.rotor_core_and_shaft.model_copy(
        update={"bearing_min_l10h_hours": None, "sc_mech_safety_factor_min": None}
    )
    req_no_reqs = pkg.requirements.model_copy(update={"rotor_core_and_shaft": rotor_no_reqs})
    pkg_no_reqs = pkg.model_copy(update={"requirements": req_no_reqs})
    items = evaluate_gate_7_readiness(pkg_no_reqs)
    fault_row = next(i for i in items if "Fault" in i.gate_item)
    mech_row = next(i for i in items if "Mechanical" in i.gate_item)
    assert fault_row.status == "PENDING"
    assert mech_row.status == "PENDING"


def test_gate7_core_loss_fit_error_none_pending_over_limit_fails_within_limit_passes() -> None:
    """N5: core-loss fit error None or INSUFFICIENT_DATA -> PENDING, >15% -> FAIL, <=15% -> PASS."""
    pkg = _synthetic_package()

    pkg_none = pkg.model_copy(
        update={
            "em_summary": pkg.em_summary.model_copy(
                update={"core_loss_fit_max_rel_err_pct": None, "core_loss_fit_status": None}
            )
        }
    )
    row_none = next(i for i in evaluate_gate_7_readiness(pkg_none) if "2D FEA Accuracy" in i.gate_item)
    assert row_none.status == "PENDING"

    pkg_insuff = pkg.model_copy(
        update={
            "em_summary": pkg.em_summary.model_copy(
                update={"core_loss_fit_max_rel_err_pct": 0.0, "core_loss_fit_status": "INSUFFICIENT_DATA"}
            )
        }
    )
    row_insuff = next(i for i in evaluate_gate_7_readiness(pkg_insuff) if "2D FEA Accuracy" in i.gate_item)
    assert row_insuff.status == "PENDING"

    pkg_fail = pkg.model_copy(
        update={
            "em_summary": pkg.em_summary.model_copy(
                update={"core_loss_fit_max_rel_err_pct": 16.0, "core_loss_fit_status": "FAIL"}
            )
        }
    )
    row_fail = next(i for i in evaluate_gate_7_readiness(pkg_fail) if "2D FEA Accuracy" in i.gate_item)
    assert row_fail.status == "FAIL"

    pkg_pass = pkg.model_copy(
        update={
            "em_summary": pkg.em_summary.model_copy(
                update={"core_loss_fit_max_rel_err_pct": 12.0, "core_loss_fit_status": "WARN"}
            )
        }
    )
    row_pass = next(i for i in evaluate_gate_7_readiness(pkg_pass) if "2D FEA Accuracy" in i.gate_item)
    assert row_pass.status == "PASS"
    assert "fit_err=12.0%" in row_pass.measured


def test_gate7_missing_sleeve_or_bearing_temp_when_required_is_pending() -> None:
    """N5: Configured rotor_sleeve with sleeve temp None, or max_bearing_temp_c with bearing temp None -> PENDING."""
    pkg = _synthetic_package()

    pkg_no_slv_t = pkg.model_copy(
        update={
            "thermal_summary": pkg.thermal_summary.model_copy(update={"steady_sleeve_or_core_temp_c": None})
        }
    )
    row_slv = next(i for i in evaluate_gate_7_readiness(pkg_no_slv_t) if "Thermal" in i.gate_item)
    assert row_slv.status == "PENDING"

    pkg_no_brg_t = pkg.model_copy(
        update={
            "thermal_summary": pkg.thermal_summary.model_copy(update={"steady_bearing_temp_c": None})
        }
    )
    row_brg = next(i for i in evaluate_gate_7_readiness(pkg_no_brg_t) if "Thermal" in i.gate_item)
    assert row_brg.status == "PENDING"


def test_gate7_missing_stall_soak_or_adhesive_sf_is_pending_and_hard_fail_wins() -> None:
    """M1: Stall hotspot, soak-back magnet temp, and adhesive shear SF are required -> PENDING when None, FAIL wins."""
    base = _synthetic_package()
    base_items = evaluate_gate_7_readiness(base)
    assert next(i for i in base_items if "Thermal" in i.gate_item).status == "PASS"
    assert next(i for i in base_items if "Mechanical" in i.gate_item).status == "PASS"

    # Missing stall_winding_hotspot_c -> Thermal PENDING
    pkg_no_stall = base.model_copy(
        update={"thermal_summary": base.thermal_summary.model_copy(update={"stall_winding_hotspot_c": None})}
    )
    row_stall = next(i for i in evaluate_gate_7_readiness(pkg_no_stall) if "Thermal" in i.gate_item)
    assert row_stall.status == "PENDING"
    assert "Stall=PENDING" in row_stall.measured

    # Missing soak_back_magnet_temp_c -> Thermal PENDING
    pkg_no_soak = base.model_copy(
        update={"thermal_summary": base.thermal_summary.model_copy(update={"soak_back_magnet_temp_c": None})}
    )
    row_soak = next(i for i in evaluate_gate_7_readiness(pkg_no_soak) if "Thermal" in i.gate_item)
    assert row_soak.status == "PENDING"
    assert "Soak=PENDING" in row_soak.measured

    # Missing adhesive_shear_sf_sc_peak -> Mechanical PENDING (also for IPM topology, no exemption)
    pkg_no_adh = base.model_copy(
        update={"mechanical_summary": base.mechanical_summary.model_copy(update={"adhesive_shear_sf_sc_peak": None})}
    )
    row_adh = next(i for i in evaluate_gate_7_readiness(pkg_no_adh) if "Mechanical" in i.gate_item)
    assert row_adh.status == "PENDING"
    assert "adh_SF=PENDING" in row_adh.measured

    # Hard-fail precedence over PENDING
    pkg_th_fail_and_pending = base.model_copy(
        update={
            "thermal_summary": base.thermal_summary.model_copy(
                update={"stall_winding_hotspot_c": None, "soak_back_magnet_temp_c": 250.0}
            )
        }
    )
    assert next(i for i in evaluate_gate_7_readiness(pkg_th_fail_and_pending) if "Thermal" in i.gate_item).status == "FAIL"

    pkg_mech_fail_and_pending = base.model_copy(
        update={
            "mechanical_summary": base.mechanical_summary.model_copy(
                update={"adhesive_shear_sf_sc_peak": None, "ncr1_to_overspeed_ratio": 1.1}
            )
        }
    )
    assert next(i for i in evaluate_gate_7_readiness(pkg_mech_fail_and_pending) if "Mechanical" in i.gate_item).status == "FAIL"

    # Present out-of-limit values still FAIL and >=1.5 adhesive SF passes
    assert next(
        i
        for i in evaluate_gate_7_readiness(
            base.model_copy(
                update={"thermal_summary": base.thermal_summary.model_copy(update={"stall_winding_hotspot_c": 240.0})}
            )
        )
        if "Thermal" in i.gate_item
    ).status == "FAIL"
    assert next(
        i
        for i in evaluate_gate_7_readiness(
            base.model_copy(
                update={"thermal_summary": base.thermal_summary.model_copy(update={"soak_back_magnet_temp_c": 250.0})}
            )
        )
        if "Thermal" in i.gate_item
    ).status == "FAIL"
    assert next(
        i
        for i in evaluate_gate_7_readiness(
            base.model_copy(
                update={"mechanical_summary": base.mechanical_summary.model_copy(update={"adhesive_shear_sf_sc_peak": 1.4})}
            )
        )
        if "Mechanical" in i.gate_item
    ).status == "FAIL"
    assert next(
        i
        for i in evaluate_gate_7_readiness(
            base.model_copy(
                update={"mechanical_summary": base.mechanical_summary.model_copy(update={"adhesive_shear_sf_sc_peak": 1.5})}
            )
        )
        if "Mechanical" in i.gate_item
    ).status == "PASS"


def test_gate7_core_loss_fit_status_none_pending_and_validator_requires_pair() -> None:
    """M4b: Error without status -> PENDING in Gate 7 & rejected by validator; INSUFFICIENT_DATA -> PENDING."""
    from pydantic import ValidationError
    from src.fea.em_analysis import BertottiFitQualityCheck
    from src.postproc.design_report import core_loss_fit_fields_from_check

    pkg = _synthetic_package()

    # Defense-in-depth: even if an unvalidated copy has err=0.2 and status=None, Gate 7 returns PENDING
    pkg_unvalidated = pkg.model_copy(
        update={
            "em_summary": pkg.em_summary.model_copy(
                update={"core_loss_fit_max_rel_err_pct": 0.2, "core_loss_fit_status": None}
            )
        }
    )
    row_unval = next(i for i in evaluate_gate_7_readiness(pkg_unvalidated) if "2D FEA Accuracy" in i.gate_item)
    assert row_unval.status == "PENDING"

    # Error 0.2 % with INSUFFICIENT_DATA -> PENDING
    pkg_insuff = pkg.model_copy(
        update={
            "em_summary": pkg.em_summary.model_copy(
                update={"core_loss_fit_max_rel_err_pct": 0.2, "core_loss_fit_status": "INSUFFICIENT_DATA"}
            )
        }
    )
    row_insuff = next(i for i in evaluate_gate_7_readiness(pkg_insuff) if "2D FEA Accuracy" in i.gate_item)
    assert row_insuff.status == "PENDING"

    # Error 8.0 % with PASS -> PASS
    pkg_pass = pkg.model_copy(
        update={
            "em_summary": pkg.em_summary.model_copy(
                update={"core_loss_fit_max_rel_err_pct": 8.0, "core_loss_fit_status": "PASS"}
            )
        }
    )
    row_pass = next(i for i in evaluate_gate_7_readiness(pkg_pass) if "2D FEA Accuracy" in i.gate_item)
    assert row_pass.status == "PASS"

    # Validator rejects error given without status, and status given without error
    bad_err_only = pkg.em_summary.model_dump()
    bad_err_only["core_loss_fit_max_rel_err_pct"] = 0.2
    bad_err_only["core_loss_fit_status"] = None
    with pytest.raises(ValidationError, match="core_loss_fit_status"):
        ElectromagneticSummary.model_validate(bad_err_only)

    bad_status_only = pkg.em_summary.model_dump()
    bad_status_only["core_loss_fit_max_rel_err_pct"] = None
    bad_status_only["core_loss_fit_status"] = "PASS"
    with pytest.raises(ValidationError, match="core_loss_fit_max_rel_err_pct"):
        ElectromagneticSummary.model_validate(bad_status_only)

    # Helper populates all three ElectromagneticSummary fit fields from BertottiFitQualityCheck
    chk = BertottiFitQualityCheck(
        status="WARN",
        passed=True,
        warning=True,
        max_rel_err_pct=11.4,
        threshold_pct=15.0,
        warn_threshold_pct=10.0,
        f_range_hz=(100.0, 1000.0),
        b_range_t=(0.5, 1.5),
        n_points=12,
        n_params=3,
        residual_dof=9,
        min_residual_dof=2,
        note="WARN: max_rel_err=11.4% over 100..1000 Hz, 0.50..1.50 T",
    )
    fields = core_loss_fit_fields_from_check(chk)
    assert fields == {
        "core_loss_fit_max_rel_err_pct": 11.4,
        "core_loss_fit_status": "WARN",
        "core_loss_fit_range_note": chk.note,
    }


def test_gate7_flags_unverified_or_failed_transient_torsional_crossings(tmp_path: Path) -> None:
    """C1 & C2: Sub-overspeed torsional crossings require quantitative transient_torsional_sf; shared PDF/MD helper."""
    import zlib

    from src.postproc.design_report import (
        _torsional_transient_status,
        render_design_report_markdown,
        render_design_report_pdf,
    )

    base_pkg = _synthetic_package()
    sub_ov_crossings = {1: 10128.0, 2: 5064.0, 6: 1688.0, 12: 844.0}
    env = base_pkg.requirements.regulatory_envelope
    sc_sf_min = base_pkg.requirements.rotor_core_and_shaft.sc_mech_safety_factor_min

    # 1. Sub-overspeed crossings with transient_torsional_sf=None -> PENDING & rendered in Section 8
    pkg_pending = base_pkg.model_copy(
        update={
            "mechanical_summary": base_pkg.mechanical_summary.model_copy(
                update={"torsional_crossings_rpm": sub_ov_crossings, "transient_torsional_sf": None}
            )
        }
    )
    assert _torsional_transient_status(pkg_pending.mechanical_summary, env, sc_sf_min) == "PENDING"
    mech_pending = next(i for i in evaluate_gate_7_readiness(pkg_pending) if "Mechanical Containment" in i.gate_item)
    assert mech_pending.status == "PENDING"
    assert "tor_trans=PENDING" in mech_pending.measured
    md_pending = render_design_report_markdown(pkg_pending)
    assert "`1*fe` @ `10128 RPM`" in md_pending
    assert "PENDING (Stage 6 transient torsional SF >=" in md_pending

    # 2. C1: Legacy transient_torsional_verified=True alone WITHOUT quantitative SF must NOT pass Gate 7
    pkg_flag_only = base_pkg.model_copy(
        update={
            "mechanical_summary": base_pkg.mechanical_summary.model_copy(
                update={
                    "torsional_crossings_rpm": sub_ov_crossings,
                    "transient_torsional_sf": None,
                    "transient_torsional_verified": True,
                }
            )
        }
    )
    assert _torsional_transient_status(pkg_flag_only.mechanical_summary, env, sc_sf_min) == "PENDING"
    mech_flag_only = next(i for i in evaluate_gate_7_readiness(pkg_flag_only) if "Mechanical Containment" in i.gate_item)
    assert mech_flag_only.status == "PENDING"
    assert "tor_trans=PENDING" in mech_flag_only.measured

    # 3. Quantitative transient_torsional_sf below threshold -> FAIL even if legacy boolean is True
    pkg_low_sf = base_pkg.model_copy(
        update={
            "mechanical_summary": base_pkg.mechanical_summary.model_copy(
                update={
                    "torsional_crossings_rpm": sub_ov_crossings,
                    "transient_torsional_peak_shear_pa": 260.0e6,
                    "transient_torsional_sf": 1.05,
                    "transient_torsional_verified": True,
                }
            )
        }
    )
    assert _torsional_transient_status(pkg_low_sf.mechanical_summary, env, sc_sf_min) == "FAIL"
    mech_low_sf = next(i for i in evaluate_gate_7_readiness(pkg_low_sf) if "Mechanical Containment" in i.gate_item)
    assert mech_low_sf.status == "FAIL"
    assert "tor_trans=FAIL (1.05)" in mech_low_sf.measured
    md_low_sf = render_design_report_markdown(pkg_low_sf)
    assert "Peak shear `260.0 MPa`, SF `1.05`" in md_low_sf
    assert "FAIL (SF 1.05" in md_low_sf

    # 4. Quantitative transient_torsional_sf >= threshold + peak shear -> PASS
    pkg_pass = base_pkg.model_copy(
        update={
            "mechanical_summary": base_pkg.mechanical_summary.model_copy(
                update={
                    "torsional_crossings_rpm": sub_ov_crossings,
                    "transient_torsional_peak_shear_pa": 185.0e6,
                    "transient_torsional_sf": 1.65,
                }
            )
        }
    )
    assert _torsional_transient_status(pkg_pass.mechanical_summary, env, sc_sf_min) == "PASS"
    mech_pass = next(i for i in evaluate_gate_7_readiness(pkg_pass) if "Mechanical Containment" in i.gate_item)
    assert mech_pass.status == "PASS"
    assert "tor_trans=PASS (1.65)" in mech_pass.measured
    md_pass = render_design_report_markdown(pkg_pass)
    assert "Peak shear `185.0 MPa`, SF `1.65`" in md_pass
    assert "PASS (SF 1.65 >=" in md_pass

    # 5. Default threshold fallback (1.25) when sc_sf_min is None
    assert (
        _torsional_transient_status(
            pkg_pass.mechanical_summary.model_copy(update={"transient_torsional_sf": 1.24}),
            env,
            None,
        )
        == "FAIL"
    )
    assert (
        _torsional_transient_status(
            pkg_pass.mechanical_summary.model_copy(update={"transient_torsional_sf": 1.25}),
            env,
            None,
        )
        == "PASS"
    )

    # 6. C2: Crossings strictly above N_overspeed (24000 rpm) -> N/A across Gate 7, Markdown, and PDF
    pkg_above = base_pkg.model_copy(
        update={
            "mechanical_summary": base_pkg.mechanical_summary.model_copy(
                update={"torsional_crossings_rpm": {1: 30000.0}, "transient_torsional_sf": None}
            )
        }
    )
    assert _torsional_transient_status(pkg_above.mechanical_summary, env, sc_sf_min) == "N/A"
    mech_above = next(i for i in evaluate_gate_7_readiness(pkg_above) if "Mechanical Containment" in i.gate_item)
    assert mech_above.status == "PASS"
    assert "tor_trans=" not in mech_above.measured
    md_above = render_design_report_markdown(pkg_above)
    assert "N/A (no crossings <= N_overspeed)" in md_above

    pdf_out = render_design_report_pdf(pkg_above, tmp_path / "above_ov.pdf")
    if pdf_out is not None:
        import base64

        raw_pdf = pdf_out.read_bytes()
        extracted_chunks = [raw_pdf]
        for m in re.finditer(rb"stream\r?\n(.*?)endstream", raw_pdf, flags=re.DOTALL):
            data = m.group(1).strip()
            if data.endswith(b"~>"):
                data = base64.a85decode(data[:-2])
            try:
                extracted_chunks.append(zlib.decompress(data))
            except zlib.error:
                extracted_chunks.append(data)
        joined_pdf = b"\n".join(extracted_chunks)
        assert b"Torsional transient=N/A." in joined_pdf
        assert b"Torsional transient=PENDING" not in joined_pdf


def test_compliance_not_verified_status_and_gate7_counts(tmp_path: Path) -> None:
    import base64
    import zlib

    from src.postproc.design_report import (
        render_design_report_markdown,
        render_design_report_pdf,
        summarize_compliance_statuses,
    )

    base = _synthetic_package(fault_fail=False)
    row_pass = ComplianceCheckItem(
        constraint_id="REG-01",
        parameter="Active mass",
        required_limit="<= 25 kg",
        achieved_value="16.4 kg",
        status="PASS",
        citation="test_spec.pdf §1.1",
    )
    row_nv = ComplianceCheckItem(
        constraint_id="REG-02",
        parameter="Cost cap",
        required_limit="<= 10,000 EUR",
        achieved_value="No BOM pricing evidence",
        status="NOT_VERIFIED",
        citation="test_spec.pdf §1.2",
    )
    row_fail = ComplianceCheckItem(
        constraint_id="REG-03",
        parameter="Peak power",
        required_limit="<= 350 kW DC",
        achieved_value="360 kW DC",
        status="FAIL",
        citation="test_spec.pdf §1.3",
    )
    row_waiver = ComplianceCheckItem(
        constraint_id="REG-04",
        parameter="Lamination floor",
        required_limit=">= 0.20 mm",
        achieved_value="0.15 mm",
        status="WAIVER_REQ",
        citation="test_spec.pdf §1.4",
    )

    def _reg_item(pkg_mod: DesignDeliverablePackage):
        return next(it for it in evaluate_gate_7_readiness(pkg_mod) if "Regulatory" in it.gate_item)

    # 1. Only NOT_VERIFIED non-PASS rows -> PENDING (never PASS), all 5 counts reported.
    pkg_nv = base.model_copy(update={"compliance_matrix": [row_pass, row_nv]})
    counts_nv = summarize_compliance_statuses(pkg_nv.compliance_matrix)
    assert counts_nv == {
        "PASS": 1,
        "FAIL": 0,
        "WAIVER_REQ": 0,
        "WAIVER_ACCEPTED": 0,
        "NOT_VERIFIED": 1,
        "total": 2,
    }
    reg_nv = _reg_item(pkg_nv)
    assert reg_nv.status == "PENDING"
    assert "1 PASS" in reg_nv.measured
    assert "0 FAIL" in reg_nv.measured
    assert "0 WAIVER_REQ" in reg_nv.measured
    assert "0 WAIVER_ACCEPTED" in reg_nv.measured
    assert "1 NOT_VERIFIED" in reg_nv.measured

    # Exported Gate 7 status must be HOLD_OPEN_ISSUES when any row is NOT_VERIFIED.
    res_nv = export_design_deliverables_package(pkg_nv, tmp_path / "nv", generate_cad=False, generate_pdf=False)
    assert res_nv.gate7_status == "HOLD_OPEN_ISSUES"

    # 2. FAIL or WAIVER_REQ alongside NOT_VERIFIED -> FAIL.
    reg_fail = _reg_item(base.model_copy(update={"compliance_matrix": [row_pass, row_nv, row_fail]}))
    assert reg_fail.status == "FAIL"
    assert "1 FAIL" in reg_fail.measured and "1 NOT_VERIFIED" in reg_fail.measured

    reg_waiver = _reg_item(base.model_copy(update={"compliance_matrix": [row_pass, row_nv, row_waiver]}))
    assert reg_waiver.status == "FAIL"
    assert "1 WAIVER_REQ" in reg_waiver.measured and "1 NOT_VERIFIED" in reg_waiver.measured

    # 3. OD envelope overflow alongside NOT_VERIFIED -> FAIL.
    pkg_od_bad = pkg_nv.model_copy(
        update={"geometry": pkg_nv.geometry.model_copy(update={"housing_outer_diameter_m": 0.250})}
    )
    assert _reg_item(pkg_od_bad).status == "FAIL"

    # 4. Markdown and PDF reports show NOT_VERIFIED and full per-status counts.
    md_text = render_design_report_markdown(pkg_nv)
    assert "NOT_VERIFIED" in md_text
    assert "1 PASS, 0 FAIL, 0 WAIVER_REQ, 0 WAIVER_ACCEPTED, 1 NOT_VERIFIED (of 2)" in md_text

    pdf_out = render_design_report_pdf(pkg_nv, tmp_path / "compliance_nv.pdf")
    if pdf_out is not None:
        raw_pdf = pdf_out.read_bytes()
        chunks = [raw_pdf]
        for m in re.finditer(rb"stream\r?\n(.*?)endstream", raw_pdf, flags=re.DOTALL):
            data = m.group(1).strip()
            if data.endswith(b"~>"):
                data = base64.a85decode(data[:-2])
            try:
                chunks.append(zlib.decompress(data))
            except zlib.error:
                chunks.append(data)
        joined = b"\n".join(chunks)
        assert b"NOT_VERIFIED" in joined
        assert b"1 PASS, 0 FAIL, 0 WAIVER_REQ, 0 WAIVER_ACCEPTED, 1 NOT_VERIFIED" in joined


def test_core_magnetic_saturation_gate7_and_recommendation(tmp_path: Path) -> None:
    """Saturation above stator_steel.b_saturation_knee_t holds Gate 7 PENDING until confirmed by user."""
    base = _synthetic_package()
    sat_ok = next(i for i in evaluate_gate_7_readiness(base) if i.gate_item == "Core Magnetic Saturation")
    assert sat_ok.status == "PASS"
    assert "2.120 T" in sat_ok.measured

    em_over = base.em_summary.model_copy(
        update={"stator_tooth_flux_density_t": 2.24, "saturation_exceedance_confirmed": False}
    )
    pkg_over = base.model_copy(update={"em_summary": em_over})
    sat_pending = next(i for i in evaluate_gate_7_readiness(pkg_over) if i.gate_item == "Core Magnetic Saturation")
    assert sat_pending.status == "PENDING"
    assert "confirm to proceed" in sat_pending.measured

    res_hold = export_design_deliverables_package(
        pkg_over, tmp_path / "sat_hold", generate_cad=False, generate_pdf=False
    )
    assert res_hold.gate7_status == "HOLD_OPEN_ISSUES"
    summary_data = json.loads(res_hold.summary_json_path.read_text(encoding="utf-8"))
    assert any(
        r["domain"] == "Electromagnetics / Magnetic Saturation"
        for r in summary_data["recommendations"]
    )

    em_conf = base.em_summary.model_copy(
        update={"stator_tooth_flux_density_t": 2.24, "saturation_exceedance_confirmed": True}
    )
    pkg_conf = base.model_copy(update={"em_summary": em_conf})
    sat_conf = next(i for i in evaluate_gate_7_readiness(pkg_conf) if i.gate_item == "Core Magnetic Saturation")
    assert sat_conf.status == "PASS"
    assert "confirmed by user" in sat_conf.measured

    res_conf = export_design_deliverables_package(
        pkg_conf, tmp_path / "sat_conf", generate_cad=False, generate_pdf=False
    )
    summary_conf = json.loads(res_conf.summary_json_path.read_text(encoding="utf-8"))
    assert any(
        r["domain"] == "Electromagnetics / Magnetic Saturation"
        for r in summary_conf["recommendations"]
    )


def test_core_magnetic_saturation_requires_peak_fea_provenance() -> None:
    """Gap 1: Analytical, rated-only, or unsourced flux values below the knee yield PENDING (never PASS)."""
    base = _synthetic_package()

    # Older summary without provenance fields -> PENDING
    em_unsourced = base.em_summary.model_copy(
        update={
            "stator_tooth_flux_density_t": 1.85,
            "stator_yoke_flux_density_t": 1.55,
            "flux_density_source": None,
            "flux_density_operating_point": None,
            "flux_density_torque_nm": None,
            "flux_density_current_arms": None,
            "flux_density_speed_rpm": None,
            "flux_density_magnet_temp_c": None,
            "saturation_exceedance_confirmed": True,  # must NOT bypass missing provenance
        }
    )
    sat_uns = next(
        i
        for i in evaluate_gate_7_readiness(base.model_copy(update={"em_summary": em_unsourced}))
        if i.gate_item == "Core Magnetic Saturation"
    )
    assert sat_uns.status == "PENDING"
    assert "source=unsourced" in sat_uns.measured

    # Analytical values below the knee -> PENDING
    em_ana = base.em_summary.model_copy(
        update={
            "stator_tooth_flux_density_t": 1.85,
            "stator_yoke_flux_density_t": 1.55,
            "flux_density_source": "analytical",
            "flux_density_operating_point": "peak_torque",
        }
    )
    sat_ana = next(
        i
        for i in evaluate_gate_7_readiness(base.model_copy(update={"em_summary": em_ana}))
        if i.gate_item == "Core Magnetic Saturation"
    )
    assert sat_ana.status == "PENDING"
    assert "source=analytical" in sat_ana.measured

    # Rated-only FEA values below the knee -> PENDING
    em_rated = base.em_summary.model_copy(
        update={
            "stator_tooth_flux_density_t": 1.90,
            "stator_yoke_flux_density_t": 1.60,
            "flux_density_source": "fea",
            "flux_density_operating_point": "rated_load",
        }
    )
    sat_rated = next(
        i
        for i in evaluate_gate_7_readiness(base.model_copy(update={"em_summary": em_rated}))
        if i.gate_item == "Core Magnetic Saturation"
    )
    assert sat_rated.status == "PENDING"
    assert "op=rated_load" in sat_rated.measured

    # Peak torque value < 95% of em_summary.peak_torque_nm -> PENDING
    em_low_tq = base.em_summary.model_copy(
        update={
            "flux_density_source": "fea",
            "flux_density_operating_point": "peak_torque",
            "flux_density_torque_nm": 0.5 * base.em_summary.peak_torque_nm,
        }
    )
    sat_low_tq = next(
        i
        for i in evaluate_gate_7_readiness(base.model_copy(update={"em_summary": em_low_tq}))
        if i.gate_item == "Core Magnetic Saturation"
    )
    assert sat_low_tq.status == "PENDING"
    assert "peak_torque_nm" in sat_low_tq.measured


def test_cad_gate7_pending_when_magnet_angles_unverified() -> None:
    """Missing per-magnet FEA angle verification leaves CAD Gate 7 PENDING (never PASS)."""
    from src.postproc.design_report import CadManifestSummary

    base = _synthetic_package().model_copy(
        update={
            "cad_manifest": CadManifestSummary(
                topology="radial_inner_rotor/spm_halbach",
                units="mm",
                step_files=[],
                dxf_files=[],
                true_magnet_axial_segments=1,
                exported_magnet_axial_segments=1,
                step_roundtrip_passed=True,
                dxf_check_passed=True,
                assembly_interference_passed=True,
            )
        }
    )
    em_no_ang = base.em_summary.model_copy(
        update={"cad_vs_fea_parity_passed": True, "cad_vs_fea_magnet_angles_verified": None}
    )
    cad_item = next(
        i
        for i in evaluate_gate_7_readiness(base.model_copy(update={"em_summary": em_no_ang}))
        if i.gate_item.startswith("CAD Deliverables")
    )
    assert cad_item.status == "PENDING"
    assert "MagAngles=PENDING" in cad_item.measured

    em_bad_ang = base.em_summary.model_copy(
        update={"cad_vs_fea_parity_passed": True, "cad_vs_fea_magnet_angles_verified": False}
    )
    cad_fail = next(
        i
        for i in evaluate_gate_7_readiness(base.model_copy(update={"em_summary": em_bad_ang}))
        if i.gate_item.startswith("CAD Deliverables")
    )
    assert cad_fail.status == "FAIL"
    assert "MagAngles=FAIL" in cad_fail.measured


def test_bom02_reports_rotor_core_diameters_all_topologies() -> None:
    """BOM-02 reports rotor_core_outer/inner_diameter_m while BOM-04 sleeve keeps rotor_outer_diameter_m."""
    from src.cad.geometry_model import RadialMotorCadGeometry

    # 1. Inner-rotor SPM: envelope OD=98, sleeve=2, magnet=8 -> core OD=78, core ID=54
    pkg = _synthetic_package()
    rollup_in = build_bom_and_mass_rollup(
        cfg=pkg.requirements,
        geom=pkg.geometry,
        k_cu_net=0.58,
        peak_torque_nm=480.0,
        weighted_loss_kw=5.0,
    )
    bom02_in = next(i for i in rollup_in.items if i.item_id == "BOM-02")
    bom04_in = next(i for i in rollup_in.items if i.item_id == "BOM-04")
    assert "OD 78.00 / ID 54.00" in bom02_in.key_dimensions_mm
    assert "OD 98.00" not in bom02_in.key_dimensions_mm
    assert "OD 98.00" in bom04_in.key_dimensions_mm

    # 2. Outer-rotor SPM: envelope ID=132, magnet=5 -> core OD=160, core ID=142
    g_out = RadialMotorCadGeometry(
        flux_direction="radial_outer_rotor",
        rotor_type="spm_radial",
        pole_pairs=5,
        num_slots=30,
        shaft_inner_diameter_m=0.010,
        shaft_outer_diameter_m=0.030,
        stator_inner_diameter_m=0.050,
        stator_outer_diameter_m=0.130,
        airgap_mechanical_m=0.001,
        rotor_inner_diameter_m=0.132,
        rotor_outer_diameter_m=0.160,
        housing_outer_diameter_m=0.172,
        active_stack_length_m=0.100,
        slot_opening_m=0.0025,
        tooth_tip_height_m=0.0012,
        slot_wedge_height_m=0.0008,
        slot_depth_m=0.022,
        tooth_width_m=0.0055,
        magnet_thickness_m=0.005,
        magnet_pole_arc_ratio=0.85,
        halbach_segments_per_pole=1,
        sleeve_thickness_m=0.0,
    )
    cfg_no_slv = pkg.requirements.model_copy(update={"rotor_sleeve": None})
    rollup_out = build_bom_and_mass_rollup(
        cfg=cfg_no_slv,
        geom=g_out,
        k_cu_net=0.55,
        peak_torque_nm=200.0,
        weighted_loss_kw=2.0,
    )
    bom02_out = next(i for i in rollup_out.items if i.item_id == "BOM-02")
    assert "OD 160.00 / ID 142.00" in bom02_out.key_dimensions_mm

    # 3. IPM: core OD/ID retain rotor_outer_diameter_m / rotor_inner_diameter_m
    g_ipm = RadialMotorCadGeometry(
        flux_direction="radial_inner_rotor",
        rotor_type="ipm_v",
        pole_pairs=4,
        num_slots=48,
        shaft_inner_diameter_m=0.016,
        shaft_outer_diameter_m=0.040,
        rotor_inner_diameter_m=0.040,
        rotor_outer_diameter_m=0.118,
        airgap_mechanical_m=0.001,
        stator_inner_diameter_m=0.120,
        stator_outer_diameter_m=0.190,
        housing_outer_diameter_m=0.210,
        active_stack_length_m=0.180,
        slot_opening_m=0.0022,
        tooth_tip_height_m=0.001,
        slot_wedge_height_m=0.001,
        slot_depth_m=0.022,
        tooth_width_m=0.0045,
        magnet_thickness_m=0.004,
        magnet_pole_arc_ratio=0.80,
        sleeve_thickness_m=0.0,
        ipm_magnet_width_m=0.014,
        ipm_v_angle_deg=115.0,
        ipm_bridge_thickness_m=0.0015,
        ipm_center_post_thickness_m=0.002,
    )
    rollup_ipm = build_bom_and_mass_rollup(
        cfg=cfg_no_slv,
        geom=g_ipm,
        k_cu_net=0.55,
        peak_torque_nm=300.0,
        weighted_loss_kw=3.0,
    )
    bom02_ipm = next(i for i in rollup_ipm.items if i.item_id == "BOM-02")
    assert "OD 118.00 / ID 40.00" in bom02_ipm.key_dimensions_mm


def test_pdf_table_headers_render_white_text_on_navy_background(tmp_path: Path) -> None:
    """Table header Paragraphs must emit white text (1 1 1 rg) and body cells black text (0 0 0 rg)."""
    import base64
    import zlib
    from src.postproc.design_report import render_design_report_pdf

    pytest.importorskip("reportlab", reason="reportlab optional extra ('report') required for PDF export")
    pdf_path = tmp_path / "header_contrast.pdf"
    res = render_design_report_pdf(_synthetic_package(), pdf_path)
    assert res == pdf_path and pdf_path.is_file()

    raw = pdf_path.read_bytes()
    decoded_streams: list[str] = []
    for match in re.finditer(rb"stream\r?\n(.*?)endstream", raw, re.DOTALL):
        payload = match.group(1).strip()
        try:
            dec = zlib.decompress(base64.a85decode(payload, adobe=True))
        except Exception:
            try:
                dec = zlib.decompress(payload)
            except zlib.error:
                dec = payload
        decoded_streams.append(dec.decode("latin-1", errors="replace"))
    joined = "\n".join(decoded_streams)

    for hdr_label in ("Metric", "Target / Limit", "Gate Item"):
        pat = re.compile(
            r"([0-9.]+ [0-9.]+ [0-9.]+ rg)\s+BT\b[^\n]*?\(" + re.escape(hdr_label) + r"\)\s+Tj"
        )
        m = pat.search(joined)
        assert m is not None, f"Header cell {hdr_label!r} not found in decoded PDF stream"
        assert m.group(1) == "1 1 1 rg", (
            f"Header cell {hdr_label!r} rendered with {m.group(1)!r} instead of white '1 1 1 rg'"
        )

    body_pat = re.compile(
        r"([0-9.]+ [0-9.]+ [0-9.]+ rg)\s+BT\b[^\n]*?\(Peak / Cont\. Power\)\s+Tj"
    )
    m_body = body_pat.search(joined)
    assert m_body is not None, "Body cell 'Peak / Cont. Power' not found in decoded PDF stream"
    assert m_body.group(1) == "0 0 0 rg", (
        f"Body cell rendered with {m_body.group(1)!r} instead of black '0 0 0 rg'"
    )


def test_s2_gate7_checks_net_mechanical_airgap_clearance() -> None:
    """S2: 1.25 mm iron gap, 0.40 mm bore sleeve, 1.00 mm floor -> 0.85 mm net fails Gate 7."""
    from src.postproc.design_report import render_design_report_markdown

    base = _synthetic_package()
    bad_geom = base.geometry.model_copy(
        update={
            "stator_inner_diameter_m": 0.1005,  # (0.1005 - 0.0980)/2 = 1.25 mm iron gap
            "airgap_mechanical_m": 0.00125,
            "stator_bore_sleeve_thickness_m": 0.0004,
        }
    )
    pkg_bad = base.model_copy(update={"geometry": bad_geom})
    reg_item = next(i for i in evaluate_gate_7_readiness(pkg_bad) if "Regulatory" in i.gate_item)
    assert reg_item.status == "FAIL"
    assert "g_net 0.85/1.00 mm" in reg_item.measured

    md_ok = render_design_report_markdown(base)
    assert "1.400 / 0.400 / 1.000" in md_ok
    assert "net clearance `1.000 mm`" in md_ok


def test_s5_waiver_accepted_validation_and_inverter_waivers(tmp_path: Path) -> None:
    """S5: WAIVER_ACCEPTED requires approver/date/rationale, forbids statutory, and never counts as PASS."""
    from pydantic import ValidationError
    from src.postproc.design_report import WaiverRecord, render_design_report_markdown, summarize_compliance_statuses

    valid_w = WaiverRecord(
        approver="Chief Engineer",
        date="2026-12-25",
        rationale="Engineering assumption relaxed pending dyno thermal correlation.",
    )
    # Invalid WaiverRecord fields rejected
    for bad_kw in (
        {"approver": "   ", "date": "2026-12-25", "rationale": "ok"},
        {"approver": "A", "date": "2026/12/25", "rationale": "ok"},
        {"approver": "A", "date": "2026-12-25", "rationale": "   "},
    ):
        with pytest.raises(ValidationError):
            WaiverRecord(**bad_kw)

    # Statutory row cannot use WAIVER_ACCEPTED
    with pytest.raises(ValidationError, match="engineering_assumption"):
        ComplianceCheckItem(
            constraint_id="REG-STAT",
            parameter="Max OD",
            required_limit="<= 210 mm",
            achieved_value="212 mm",
            status="WAIVER_ACCEPTED",
            source_category="statutory",
            waiver=valid_w,
            citation="Spec §1",
        )

    # Engineering assumption without WaiverRecord rejected
    with pytest.raises(ValidationError, match="WaiverRecord"):
        ComplianceCheckItem(
            constraint_id="ENG-01",
            parameter="Assumed envelope",
            required_limit="<= 18 kg",
            achieved_value="18.2 kg",
            status="WAIVER_ACCEPTED",
            source_category="engineering_assumption",
            waiver=None,
            citation="Assumption A1",
        )

    base = _synthetic_package()
    waived_row = ComplianceCheckItem(
        constraint_id="ENG-01",
        parameter="Assumed PF target",
        required_limit=">= 0.90",
        achieved_value="0.88",
        status="WAIVER_ACCEPTED",
        source_category="engineering_assumption",
        waiver=valid_w,
        citation="Assumption A1",
    )
    pkg_waived = base.model_copy(update={"compliance_matrix": [*base.compliance_matrix, waived_row]})
    counts = summarize_compliance_statuses(pkg_waived.compliance_matrix)
    assert counts["PASS"] == 2
    assert counts["WAIVER_ACCEPTED"] == 1
    reg_item = next(i for i in evaluate_gate_7_readiness(pkg_waived) if "Regulatory" in i.gate_item)
    assert reg_item.status == "WAIVER_ACCEPTED"
    assert len(reg_item.waivers) == 1

    # Inverter PF and ASC waivers
    def _inv_item(pkg_mod: DesignDeliverablePackage):
        return next(i for i in evaluate_gate_7_readiness(pkg_mod) if "Inverter" in i.gate_item)

    # Low PF alone -> FAIL; with PF waiver -> WAIVER_ACCEPTED (not PASS)
    inv_low_pf = base.inverter_summary.model_copy(update={"power_factor_rated": 0.78})
    assert _inv_item(base.model_copy(update={"inverter_summary": inv_low_pf})).status == "FAIL"
    inv_low_pf_w = inv_low_pf.model_copy(update={"power_factor_waiver": valid_w})
    it_pf = _inv_item(base.model_copy(update={"inverter_summary": inv_low_pf_w}))
    assert it_pf.status == "WAIVER_ACCEPTED"
    assert "PF waived" in it_pf.measured

    # High ASC current alone -> FAIL; with ASC waiver -> WAIVER_ACCEPTED
    inv_hi_asc = base.inverter_summary.model_copy(update={"asc_characteristic_current_a_pk": 900.0})
    assert _inv_item(base.model_copy(update={"inverter_summary": inv_hi_asc})).status == "FAIL"
    inv_hi_asc_w = inv_hi_asc.model_copy(update={"asc_current_waiver": valid_w})
    it_asc = _inv_item(base.model_copy(update={"inverter_summary": inv_hi_asc_w}))
    assert it_asc.status == "WAIVER_ACCEPTED"
    assert "ASC waived" in it_asc.measured

    # Both failing with only one waiver -> still FAIL
    inv_both_one_w = inv_low_pf.model_copy(
        update={"asc_characteristic_current_a_pk": 900.0, "power_factor_waiver": valid_w}
    )
    assert _inv_item(base.model_copy(update={"inverter_summary": inv_both_one_w})).status == "FAIL"

    # Unwaivable PDIV failure still FAIL even with waivers attached
    inv_bad_pdiv = inv_low_pf_w.model_copy(update={"pdiv_margin_pct": -5.0})
    assert _inv_item(base.model_copy(update={"inverter_summary": inv_bad_pdiv})).status == "FAIL"

    # Report renders WAIVER_ACCEPTED separately from PASS
    md = render_design_report_markdown(pkg_waived.model_copy(update={"inverter_summary": inv_low_pf_w}))
    assert "WAIVER_ACCEPTED" in md
    assert "### Accepted Engineering-Assumption Waivers" in md
    assert "Chief Engineer" in md


def test_s9_compressive_radial_sf_report_and_json_roundtrip(tmp_path: Path) -> None:
    """S9: +inf radial SF persists compressive flag through JSON and prints N/A (compressive)."""
    from src.postproc.design_report import render_design_report_markdown, render_design_report_pdf

    base = _synthetic_package()
    mc_comp = MechanicalNvhSummary.model_validate(
        {**base.mechanical_summary.model_dump(), "sleeve_min_radial_delam_sf": float("inf")}
    )
    pkg_comp = base.model_copy(update={"mechanical_summary": mc_comp})
    assert pkg_comp.mechanical_summary.sleeve_radial_stress_compressive is True

    mech_item = next(i for i in evaluate_gate_7_readiness(pkg_comp) if "Mechanical" in i.gate_item)
    assert mech_item.status == "PASS"

    md = render_design_report_markdown(pkg_comp)
    assert "N/A (compressive)" in md
    assert re.search(r"\binf\b", md.lower()) is None

    # Round-trip through JSON (where Pydantic encodes +inf as null)
    raw_json = pkg_comp.model_dump_json()
    reloaded = DesignDeliverablePackage.model_validate_json(raw_json)
    assert reloaded.mechanical_summary.sleeve_radial_stress_compressive is True
    mech_item_rt = next(i for i in evaluate_gate_7_readiness(reloaded) if "Mechanical" in i.gate_item)
    assert mech_item_rt.status == "PASS"
    assert "N/A (compressive)" in render_design_report_markdown(reloaded)

    pdf_out = render_design_report_pdf(reloaded, tmp_path / "compressive_sf.pdf")
    if pdf_out is not None:
        assert pdf_out.is_file()


def test_group_c_copper_parity_negative_hk_confirmation_and_cad_clash_gates(tmp_path: Path) -> None:
    """Group C: Cu BOM-vs-EM >3% fails, negative H_k holds PENDING until confirmed, clashes/parity fail CAD."""
    from src.postproc.bom_and_mass import compute_expected_copper_mass_from_winding
    from src.postproc.design_report import (
        CadManifestSummary,
        compute_input_artifact_hashes,
        render_design_report_markdown,
    )

    pkg = _synthetic_package()
    # 1. Explicit 3D l_ew_per_turn_m & a_cu_slot_m2 match compute_expected_copper_mass_from_winding()
    a_cu_slot = 5.0e-5
    l_ew_turn = 0.18
    bom_cu = build_bom_and_mass_rollup(
        cfg=pkg.requirements,
        geom=pkg.geometry,
        k_cu_net=0.58,
        peak_torque_nm=480.0,
        weighted_loss_kw=5.0,
        l_ew_per_turn_m=l_ew_turn,
        a_cu_slot_m2=a_cu_slot,
    )
    m_cu_bom = sum(it.mass_nom_kg for it in bom_cu.items if it.item_id in ("BOM-05", "BOM-06"))
    m_cu_exp = compute_expected_copper_mass_from_winding(
        num_slots=pkg.geometry.num_slots,
        turns_per_coil=2,
        coils_per_slot_layers=2,
        a_cu_turn_m2=a_cu_slot / 4.0,
        stack_length_m=pkg.geometry.active_stack_length_m,
        l_ew_per_turn_m=l_ew_turn,
    )
    assert m_cu_bom == pytest.approx(m_cu_exp, rel=1e-4)

    # >3% Cu mismatch fails Active Mass Budget
    pkg_cu_bad = pkg.model_copy(
        update={
            "bom_and_mass": bom_cu,
            "em_summary": pkg.em_summary.model_copy(update={"expected_copper_mass_kg": m_cu_exp * 1.15}),
        }
    )
    mass_item = next(i for i in evaluate_gate_7_readiness(pkg_cu_bad) if "Active Mass" in i.gate_item)
    assert mass_item.status == "FAIL"
    assert "mismatch" in mass_item.measured

    # 2. Negative H_k with <1% recoil drop holds PENDING until negative_hk_margin_confirmed=True
    fc_neg = pkg.fault_cases[0].model_copy(update={"hk_margin_pct": -12.3, "irreversible_flux_drop_pct": 0.039, "passed": True})
    pkg_neg = pkg.model_copy(update={"fault_cases": [fc_neg, *pkg.fault_cases[1:]]})
    fault_pending = next(i for i in evaluate_gate_7_readiness(pkg_neg) if "Fault" in i.gate_item)
    assert fault_pending.status == "PENDING"
    assert "confirm negative H_k margin" in fault_pending.measured
    md_neg = render_design_report_markdown(pkg_neg)
    assert "Irrev. Drop" in md_neg
    assert "PASS (recoil)" in md_neg
    pkg_neg_ok = pkg_neg.model_copy(update={"negative_hk_margin_confirmed": True})
    fault_ok = next(i for i in evaluate_gate_7_readiness(pkg_neg_ok) if "Fault" in i.gate_item)
    assert fault_ok.status == "PASS"

    # 3. Assembly clash or CAD-vs-FEA parity failure fails CAD Deliverables
    pkg_clash = pkg.model_copy(
        update={
            "cad_manifest": CadManifestSummary(
                topology="radial_inner_rotor/spm_halbach",
                step_roundtrip_passed=True,
                dxf_check_passed=True,
                assembly_interference_passed=False,
                interference_pairs=[{"part_a": "shaft", "part_b": "bearing", "overlap_volume_cm3": 23.7}],
            )
        }
    )
    cad_item = next(i for i in evaluate_gate_7_readiness(pkg_clash) if "CAD Deliverables" in i.gate_item)
    assert cad_item.status == "FAIL"
    assert "Clashes=1" in cad_item.measured

    pkg_parity = pkg.model_copy(
        update={
            "cad_manifest": CadManifestSummary(
                topology="radial_inner_rotor/spm_halbach",
                step_roundtrip_passed=True,
                dxf_check_passed=True,
                assembly_interference_passed=True,
            ),
            "em_summary": pkg.em_summary.model_copy(update={"cad_vs_fea_parity_passed": False}),
        }
    )
    cad_parity_item = next(i for i in evaluate_gate_7_readiness(pkg_parity) if "CAD Deliverables" in i.gate_item)
    assert cad_parity_item.status == "FAIL"
    assert "CAD-vs-FEA mismatch" in cad_parity_item.measured

    # 4. Input artifact hash helper
    f1 = tmp_path / "config.json"
    f1.write_text("{}", encoding="utf-8")
    hashes = compute_input_artifact_hashes(tmp_path, ["config.json", "missing.json"])
    assert list(hashes.keys()) == ["config.json"]
    assert len(hashes["config.json"]) == 64


def test_t4_gate7_none_clash_or_parity_is_pending_not_pass() -> None:
    """T4: evaluate_gate_7_readiness marks None clash or CAD-vs-FEA parity as PENDING, with FAIL precedence."""
    from src.postproc.design_report import CadManifestSummary

    pkg = _synthetic_package()

    # None clash -> PENDING
    pkg_clash_none = pkg.model_copy(
        update={
            "cad_manifest": CadManifestSummary(
                topology="radial_inner_rotor/spm_halbach",
                step_roundtrip_passed=True,
                dxf_check_passed=True,
                assembly_interference_passed=None,
            )
        }
    )
    row_clash_none = next(i for i in evaluate_gate_7_readiness(pkg_clash_none) if "CAD Deliverables" in i.gate_item)
    assert row_clash_none.status == "PENDING"
    assert "Clashes=PENDING" in row_clash_none.measured

    # None parity -> PENDING
    pkg_parity_none = pkg.model_copy(
        update={
            "cad_manifest": CadManifestSummary(
                topology="radial_inner_rotor/spm_halbach",
                step_roundtrip_passed=True,
                dxf_check_passed=True,
                assembly_interference_passed=True,
            ),
            "em_summary": pkg.em_summary.model_copy(update={"cad_vs_fea_parity_passed": None}),
        }
    )
    row_parity_none = next(i for i in evaluate_gate_7_readiness(pkg_parity_none) if "CAD Deliverables" in i.gate_item)
    assert row_parity_none.status == "PENDING"
    assert "CAD-vs-FEA=PENDING" in row_parity_none.measured

    # Hard-fail precedence: None clash + False parity -> FAIL
    pkg_fail_prec = pkg_clash_none.model_copy(
        update={"em_summary": pkg.em_summary.model_copy(update={"cad_vs_fea_parity_passed": False})}
    )
    row_fail = next(i for i in evaluate_gate_7_readiness(pkg_fail_prec) if "CAD Deliverables" in i.gate_item)
    assert row_fail.status == "FAIL"

    # All True -> PASS
    pkg_ok = pkg.model_copy(
        update={
            "cad_manifest": CadManifestSummary(
                topology="radial_inner_rotor/spm_halbach",
                step_roundtrip_passed=True,
                dxf_check_passed=True,
                assembly_interference_passed=True,
            ),
            "em_summary": pkg.em_summary.model_copy(update={"cad_vs_fea_parity_passed": True}),
        }
    )
    row_ok = next(i for i in evaluate_gate_7_readiness(pkg_ok) if "CAD Deliverables" in i.gate_item)
    assert row_ok.status == "PASS"


def test_gate7_hub_web_fail_closed_rendering_and_recommendations(tmp_path: Path) -> None:
    """DEC-075: hub_web geometries enforce tilting/fit/belling at Gate 7, render MD/PDF & fire recs."""
    from src.postproc.design_report import (
        evaluate_gate_7_readiness,
        render_design_report_markdown,
        render_design_report_pdf,
    )
    from src.postproc.recommendations import RecommendationContext, generate_engineering_recommendations

    base = _synthetic_package()
    g_web = base.geometry.model_copy(
        update={
            "rotor_inner_diameter_m": 0.068,
            "shaft_outer_diameter_m": 0.044,
            "rotor_shaft_interface_type": "hub_web",
            "hub_web_axial_thickness_m": 0.016,
        }
    )
    assert g_web.has_hub_web is True

    # Missing hub-web fields -> PENDING
    pkg_pending = base.model_copy(update={"geometry": g_web})
    row_pend = next(i for i in evaluate_gate_7_readiness(pkg_pending) if "Mechanical Containment" in i.gate_item)
    assert row_pend.status == "PENDING"
    assert "N_cr_tilt=PENDING" in row_pend.measured
    assert "fit_SF=PENDING" in row_pend.measured
    assert "belling=PENDING" in row_pend.measured

    # Low tilting ratio -> FAIL
    pkg_tilt_fail = base.model_copy(
        update={
            "geometry": g_web,
            "mechanical_summary": base.mechanical_summary.model_copy(
                update={
                    "ncr_tilting_rpm": 25000.0,
                    "ncr_tilting_to_overspeed_ratio": 1.05,
                    "hub_end_belling_growth_m": 0.00008,
                    "shrink_fit_combined_sf": 1.60,
                    "low_speed_two_plane_balance_valid": False,
                }
            ),
        }
    )
    row_fail = next(i for i in evaluate_gate_7_readiness(pkg_tilt_fail) if "Mechanical Containment" in i.gate_item)
    assert row_fail.status == "FAIL"

    # Low combined shrink-fit SF -> FAIL
    pkg_fit_fail = base.model_copy(
        update={
            "geometry": g_web,
            "mechanical_summary": base.mechanical_summary.model_copy(
                update={
                    "ncr_tilting_rpm": 36000.0,
                    "ncr_tilting_to_overspeed_ratio": 1.50,
                    "hub_end_belling_growth_m": 0.00008,
                    "shrink_fit_combined_sf": 1.05,
                    "low_speed_two_plane_balance_valid": True,
                }
            ),
        }
    )
    row_fit_fail = next(i for i in evaluate_gate_7_readiness(pkg_fit_fail) if "Mechanical Containment" in i.gate_item)
    assert row_fit_fail.status == "FAIL"

    # All valid -> PASS + rendered in MD (and PDF if reportlab available)
    pkg_pass = base.model_copy(
        update={
            "geometry": g_web,
            "mechanical_summary": base.mechanical_summary.model_copy(
                update={
                    "ncr_tilting_rpm": 38000.0,
                    "ncr_tilting_to_overspeed_ratio": 1.58,
                    "hub_end_belling_growth_m": 0.000075,
                    "shrink_fit_combined_sf": 1.75,
                    "low_speed_two_plane_balance_valid": False,
                }
            ),
        }
    )
    row_pass = next(i for i in evaluate_gate_7_readiness(pkg_pass) if "Mechanical Containment" in i.gate_item)
    assert row_pass.status == "PASS"
    md = render_design_report_markdown(pkg_pass)
    assert "Hub-Web Tilting Mode, Belling & Combined Shrink-Fit" in md
    assert "1.58x" in md
    assert "0.075 mm" in md
    assert "1.75" in md
    assert "high-speed trim req" in md

    pdf_out = render_design_report_pdf(pkg_pass, tmp_path / "hub_web_report.pdf")
    if pdf_out is not None:
        assert pdf_out.is_file()

    # Recommendation triggers for tilting, 2-plane balancing, and combined shrink-fit SF
    recs = generate_engineering_recommendations(
        RecommendationContext(
            rotor_type="spm_halbach",
            flux_direction="radial_inner_rotor",
            v_dc_bus_max_v=850.0,
            core_loss_build_factor=1.35,
            worst_hk_margin_pct=20.0,
            any_fault_failed=False,
            max_irreversible_flux_drop_pct=0.0,
            worst_sc_mech_sf=2.0,
            winding_cont_margin_k=25.0,
            winding_pulse_margin_k=25.0,
            magnet_margin_k=25.0,
            sleeve_or_bearing_margin_k=25.0,
            fea_to_lptn_closed=True,
            cold_soak_delta_p_pa=50000.0,
            sleeve_min_contact_pressure_mpa=25.0,
            sleeve_min_sf=2.0,
            sleeve_sf_req=1.5,
            ipm_bridge_goodman_sf=None,
            ncr1_to_overspeed_ratio=1.8,
            airgap_closure_pct=15.0,
            nvh_min_modal_margin_pct=25.0,
            svpwm_headroom_pct=10.0,
            pwm_to_fund_ratio_at_nmax=20.0,
            pdiv_margin_pct=15.0,
            top_layer_k_ac=1.5,
            cold_ucg_e_ll_pk_v=700.0,
            passes_active_mass_nom=True,
            passes_active_mass_worst_case=True,
            active_mass_margin_nom_kg=1.0,
            active_mass_margin_worst_max_kg=0.5,
            mass_declaration_band_pct=1.0,
            overhead_estimate_fraction_of_dry=0.2,
            has_hub_web=True,
            ncr_tilting_to_overspeed_ratio=1.15,
            shrink_fit_combined_sf=1.18,
            low_speed_two_plane_balance_valid=False,
        )
    )
    titles = [r.title for r in recs]
    assert any("tilting" in t.lower() for t in titles)
    assert any("high-speed trim balancing" in t.lower() for t in titles)
    assert any("torque-plus-bending shrink-fit" in t.lower() for t in titles)
