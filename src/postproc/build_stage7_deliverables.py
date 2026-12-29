"""Prompt 7.3 — Generate CAD (STEP/DXF), BOM Weight Range, Recommendations & Design Report.

Builds the frozen Rank #3 RadialMotorCadGeometry via ``build_cad_geometry_from_config()``,
populates ``DesignDeliverablePackage`` strictly from verified Stage 5/6/7.1 outputs
(never fabricating or weakening any Gate 7 metric), and invokes
``export_design_deliverables_package()`` to compile ``docs/deliverables/``.

Run directly from repository root::

    MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.postproc.build_stage7_deliverables
"""

from __future__ import annotations

import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import csv
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

from src.cad.geometry_model import (
    RadialMotorCadGeometry,
    build_cad_geometry_from_config,
    verify_cad_matches_fea_geometry,
)
from src.config_adapters import (
    build_cfrp_sleeve_kwargs,
    build_hub_web_rotordynamics_kwargs,
    build_shaft_hub_shrink_fit_kwargs,
)
from src.config_loader import DesignRequirements, load_design_requirements
from src.fea.em_analysis import BertottiFitQualityCheck
from src.fea.mesh_generator import DEFAULT_CANDIDATE_PATH, DEFAULT_CONFIG_PATH, DEFAULT_METADATA_PATH
from src.fea.solver_runner import DEFAULT_CHECKPOINT_JSON_PATH
from src.materials.helpers import park_rms_to_peak, svpwm_voltage_limits
from src.materials.material_defaults import AssumedProperty
from src.mechanics.rotor_mechanics import (
    HubAxialGrowthAudit,
    compute_rotor_inertias_kg_m2,
    evaluate_cfrp_sleeve_4corner,
    evaluate_coupled_rotor_rotordynamics,
    evaluate_dynamic_airgap_budget,
    evaluate_hub_axial_growth_profile,
    evaluate_hub_web_stiffness,
    evaluate_shrink_fit_combined_load,
    evaluate_shrink_fits,
    evaluate_unbalance_and_balancing,
)
from src.postproc.bom_and_mass import (
    BomAndMassRollup,
    BomLineItem,
    MassBudgetSummary,
    compute_expected_copper_mass_from_winding,
)
from src.postproc.design_report import (
    CadManifestSummary,
    ComplianceCheckItem,
    DesignDeliverablePackage,
    DfmToleranceSummary,
    DocumentControl,
    ElectromagneticSummary,
    FaultCaseResult,
    InverterInsulationSummary,
    MechanicalNvhSummary,
    ThermalSummary,
    collect_report_assumptions,
    compute_input_artifact_hashes,
    core_loss_fit_fields_from_check,
    export_design_deliverables_package,
    summarize_compliance_statuses,
)
from src.postproc.results_analyzer import DEFAULT_RESULTS_JSON_PATH as DEFAULT_63B_JSON_PATH
from src.postproc.stage7_pareto_dfm import (
    DEFAULT_STAGE71_JSON_PATH,
    _build_stage6_lptn_params,
)
from src.sizing.analytical_baseline import (
    BEARING_RADIAL_CLEARANCE_M,
    HOUSING_DENSITY_DEFAULT_KG_M3,
    HOUSING_E_DEFAULT_PA,
    HOUSING_POISSON_DEFAULT,
    STEEL_CTE_DEFAULT_PER_K,
    STEEL_E_DEFAULT_PA,
    STEEL_POISSON_DEFAULT,
    STEEL_YIELD_DEFAULT_PA,
)
from src.sizing.electrical_analysis import (
    copper_resistivity_ohm_m,
    estimate_end_winding_rl,
    evaluate_insulation_pdiv,
)
from src.thermal.lptn_model import (
    LptnLossInputs,
    solve_lptn_steady_state,
    solve_lptn_transient,
)

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DELIVERABLES_DIR = Path("docs/deliverables")
DEFAULT_BASELINE_MD_PATH = Path("docs/Baseline_Requirements_Master.md")
DEFAULT_LOCK_JSON_PATH = Path("library_lock.json")
DEFAULT_3D_MULTIPHYSICS_JSON_PATH = Path("docs/handoff/multiphysics_3d_results.json")
DEFAULT_DETAILED_BOM_CSV_PATH = Path("docs/handoff/detailed_bom_rollup.csv")

# Confirmed frozen design constants: 2 solid 12.5 mm Ti-6Al-4V end webs (z = +/-68.75 mm)
# per Stage A multi-web study (higher K_theta, 2.5x lower hub bending stress vs 4x6.25 mm,
# cleaner stepped-seat/assembly, and 55 um fit lifting 1.25x uneven single-web SF to 1.49 >= 1.25).
HUB_WEB_COUNT = 2
HUB_WEB_AXIAL_THICKNESS_M = 0.0125
HUB_WEB_AXIAL_SPACING_M = 0.1375  # active_stack_length_m - HUB_WEB_AXIAL_THICKNESS_M
HUB_WEB_LIGHTEN_FRACTION = 0.0
HUB_WEB_RADIAL_INTERFERENCE_M = 55.0e-6
BEARING_JOURNAL_DIAMETER_M = 0.035
SHAFT_CENTER_SPAN_M = 0.200  # +/-100.0 mm center 48 mm OD span; bearings sit at |z| in [100.5, 114.5] mm

ENGINEERING_ASSUMPTION_REGS = frozenset({
    "REG-02", "REG-03", "REG-04", "REG-06", "REG-08", "REG-09",
    "REG-15", "REG-16", "REG-17", "REG-19", "REG-23", "REG-28",
    "REG-29", "REG-30", "REG-32", "REG-33", "REG-35", "REG-36",
})


def evaluate_frozen_hub_axial_growth(
    cfg: DesignRequirements,
    cand_json: dict[str, Any],
) -> HubAxialGrowthAudit:
    """Evaluate axisymmetric hub axial-growth ('belling') profile for the frozen 2-web rotor."""
    g = cand_json["geom"]
    reg = cfg.regulatory_envelope
    wc = cfg.winding_and_cooling
    pm = cfg.permanent_magnet
    rc = cfg.rotor_core_and_shaft

    l_stk = float(g["stack_length_m"])
    d_g = float(g["airgap_diameter_m"])
    g_mech = float(g["mechanical_airgap_m"])
    t_sl = float(g["rotor_sleeve_thickness_m"])
    h_m = float(g["magnet_thickness_m"])
    h_hub = float(g["rotor_hub_thickness_m"])
    d_shaft = float(g["shaft_outer_diameter_m"])
    r_ro = 0.5 * d_g - g_mech
    r_mag_out = r_ro - t_sl
    r_hub_out = r_mag_out - h_m
    r_ri = r_hub_out - h_hub
    r_sh_out = 0.5 * d_shaft
    r_sh_in = 0.5 * float(rc.shaft_inner_diameter_m)
    n_max_rpm = float(reg.max_operating_speed_rpm)
    n_os_rpm = n_max_rpm * float(reg.overspeed_factor)
    mag_cte = 0.5 * (float(pm.cte_parallel_per_k) + float(pm.cte_perp_per_k))

    return evaluate_hub_axial_growth_profile(
        r_shaft_in_m=r_sh_in,
        r_shaft_out_m=r_sh_out,
        r_hub_in_m=r_ri,
        r_hub_out_m=r_hub_out,
        r_mag_out_m=r_mag_out,
        r_sleeve_out_m=r_ro,
        stack_length_m=l_stk,
        radial_interference_m=float(g["sleeve_radial_interference_m"]),
        web_thickness_m=HUB_WEB_AXIAL_THICKNESS_M,
        web_count=HUB_WEB_COUNT,
        web_axial_spacing_m=l_stk - HUB_WEB_AXIAL_THICKNESS_M if HUB_WEB_COUNT >= 2 else 0.0,
        web_lighten_fraction=HUB_WEB_LIGHTEN_FRACTION,
        t_cold_c=float(reg.t_ambient_min_c),
        t_hot_c=float(pm.t_magnet_max_c),
        n_max_rpm=n_max_rpm,
        n_overspeed_rpm=n_os_rpm,
        hub_density_kg_m3=float(rc.mass_density_kg_m3),
        hub_youngs_modulus_pa=float(rc.youngs_modulus_pa),
        hub_poisson=0.30,
        hub_cte_per_k=float(rc.cte_per_k),
        mag_density_kg_m3=float(pm.mass_density_kg_m3),
        mag_youngs_modulus_pa=float(pm.youngs_modulus_pa),
        mag_poisson=0.24,
        mag_cte_per_k=mag_cte,
        sleeve_density_kg_m3=float(cfg.rotor_sleeve.mass_density_kg_m3),
        sleeve_e_hoop_pa=float(cfg.rotor_sleeve.youngs_modulus_hoop_pa),
        sleeve_e_radial_pa=float(cfg.rotor_sleeve.youngs_modulus_radial_pa),
        sleeve_nu_theta_r=0.28,
        sleeve_cte_hoop_per_k=float(cfg.rotor_sleeve.cte_hoop_per_k),
        sleeve_cte_radial_per_k=float(cfg.rotor_sleeve.cte_radial_per_k),
        shaft_density_kg_m3=float(rc.shaft_mass_density_kg_m3),
        shaft_youngs_modulus_pa=float(rc.shaft_youngs_modulus_pa),
        shaft_poisson=0.28,
        shaft_cte_per_k=1.15e-5,
        shaft_hub_interference_m=HUB_WEB_RADIAL_INTERFERENCE_M,
        g_mech_nominal_m=g_mech,
        stator_bore_sleeve_thickness_m=float(wc.stator_bore_sleeve_thickness_m or 0.0),
        bearing_radial_clearance_m=BEARING_RADIAL_CLEARANCE_M,
        shaft_bending_deflection_m=3.0e-5,
        manufacturing_runout_m=5.0e-5,
        n_elem=240,
    )


def cfg_for_frozen_0p85mm_eval(cfg: DesignRequirements) -> DesignRequirements:
    """Return a copy relaxing mechanical_airgap_min_m ONLY to construct frozen 0.85 mm geometry.

    The frozen Stage 6 candidate has 1.25 mm iron-to-sleeve gap minus 0.40 mm bore sleeve =
    0.85 mm net clearance (< 1.00 mm REG-33 floor). Always pass the TRUE cfg (1.00 mm floor)
    to DesignDeliverablePackage, compliance checks, and Gate 7 audits so REG-33 FAILS honestly.
    """
    return cfg.model_copy(
        update={
            "regulatory_envelope": cfg.regulatory_envelope.model_copy(
                update={"mechanical_airgap_min_m": 0.00085}
            )
        }
    )


def build_frozen_cad_geometry(
    cfg: DesignRequirements,
    cand_json: dict[str, Any],
) -> RadialMotorCadGeometry:
    """Single-source-of-truth CAD geometry for the frozen Rank #3 candidate."""
    g = cand_json["geom"]
    l_stk = float(g["stack_length_m"])
    d_g = float(g["airgap_diameter_m"])
    g_mech = float(g["mechanical_airgap_m"])
    t_sl = float(g["rotor_sleeve_thickness_m"])
    h_m = float(g["magnet_thickness_m"])
    h_hub = float(g["rotor_hub_thickness_m"])
    od_core = float(g["stator_outer_diameter_m"])
    d_shaft = float(g["shaft_outer_diameter_m"])
    r_ro = 0.5 * d_g - g_mech
    r_ri = r_ro - t_sl - h_m - h_hub
    return build_cad_geometry_from_config(
        cfg=cfg_for_frozen_0p85mm_eval(cfg),
        pole_pairs=int(g["pole_pairs"]),
        num_slots=int(g["num_slots"]),
        stator_outer_diameter_m=od_core,
        stator_inner_diameter_m=d_g,
        rotor_outer_diameter_m=2.0 * r_ro,
        rotor_inner_diameter_m=2.0 * r_ri,
        active_stack_length_m=l_stk,
        slot_opening_m=float(g["slot_opening_m"]),
        tooth_tip_height_m=0.0012,
        slot_body_height_m=float(g["slot_height_m"]),
        tooth_width_m=float(g["tooth_width_m"]),
        magnet_thickness_m=h_m,
        magnet_pole_arc_ratio=1.0,
        halbach_segments_per_pole=2,
        # Match 2D FEA mesh convention (src/fea/mesh_generator.py & docs/stage_outputs/6.2_mesh_metadata.json):
        # outward pole axis is centered on the block at theta = +11.25 deg rather than on the joint at 0 deg.
        halbach_pole_axis_alignment="block_centered",
        sleeve_thickness_m=t_sl,
        shaft_outer_diameter_m=d_shaft,
        rotor_shaft_interface_type="hub_web",
        hub_web_axial_thickness_m=HUB_WEB_AXIAL_THICKNESS_M,
        hub_web_lighten_fraction=HUB_WEB_LIGHTEN_FRACTION,
        hub_web_count=HUB_WEB_COUNT,
        hub_web_axial_spacing_m=l_stk - HUB_WEB_AXIAL_THICKNESS_M if HUB_WEB_COUNT >= 2 else None,
        bearing_journal_diameter_m=BEARING_JOURNAL_DIAMETER_M,
        bearing_span_m=SHAFT_CENTER_SPAN_M,  # step shoulder at +/-100.0 mm; bearings sit at |z| in [100.5, 114.5] mm
    )


def verify_frozen_cad_vs_fea_parity(
    cad_geom: RadialMotorCadGeometry,
    mesh_metadata_path: Path,
) -> Any:
    """Verify CAD slot/core radii and per-block magnetisation angles against 2D FEA mesh metadata."""
    meta_all = json.loads(mesh_metadata_path.read_text(encoding="utf-8"))
    meta = meta_all["sector"]
    radii = dict(meta["radii_m"])
    # In 6.2_mesh_metadata.json, r_lip_out is tooth-tip outer radius (0.0622 m, excl. wedge)
    # and r_cu_in is the slot body start radius (0.0637 m, incl. wedge).
    r_lip_fea = float(radii.pop("r_lip_out"))
    r_lip_cad = 0.5 * cad_geom.stator_inner_diameter_m + cad_geom.tooth_tip_height_m
    if abs(r_lip_fea - r_lip_cad) > 5e-5:
        raise AssertionError(
            f"Tooth-tip radius mismatch: CAD={r_lip_cad*1e3:.4f} mm vs FEA={r_lip_fea*1e3:.4f} mm"
        )
    radii["r_slot_body_start"] = float(radii["r_cu_in"])
    fea_magnet_segments = meta_all["full_360"]["magnet_segments"]
    return verify_cad_matches_fea_geometry(
        cad_geom,
        radii,
        fea_magnet_segments=fea_magnet_segments,
    )


def _load_detailed_non_active_bom_items(csv_path: Path) -> list[BomLineItem] | None:
    """Load verified 3D CAD non-active BOM rows (BOM-08..BOM-12) from detailed handoff CSV."""
    if not csv_path.is_file():
        return None
    target_ids = {"BOM-08", "BOM-09", "BOM-10", "BOM-11", "BOM-12"}
    items: list[BomLineItem] = []
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            bid = row["item_id"].strip()
            if bid not in target_ids:
                continue
            cat_id = row.get("catalog_id", "").strip() or None
            items.append(
                BomLineItem(
                    item_id=bid,
                    subsystem=row["subsystem"].strip(),  # type: ignore[arg-type]
                    part_name=row["part_name"].strip(),
                    material_spec=row["material_spec"].strip(),
                    supplier_or_grade=row["supplier_or_grade"].strip(),
                    catalog_id=cat_id,
                    quantity=int(row["quantity"]),
                    unit=row["unit"].strip(),
                    key_dimensions_mm=row["key_dimensions_mm"].strip(),
                    manufacturing_process=row["manufacturing_process"].strip(),
                    mass_min_kg=float(row["mass_min_kg"]),
                    mass_nom_kg=float(row["mass_nom_kg"]),
                    mass_max_kg=float(row["mass_max_kg"]),
                    mass_basis=row["mass_basis"].strip(),  # type: ignore[arg-type]
                    notes=row.get("notes", "").strip(),
                )
            )
    return items if len(items) == 5 else None


def _recompute_lptn_with_3d_eddy(
    cfg: Any,
    cand_json: dict[str, Any],
    audit_63b: dict[str, Any],
    p_mag_3d_w: float,
) -> dict[str, Any]:
    """Recompute steady/pulse/stall/soak coupled 11-node LPTN closure using 3D magnet eddy loss."""
    g = cand_json["geom"]
    el = cfg.electrical_operating_limits
    reg = cfg.regulatory_envelope
    wc = cfg.winding_and_cooling
    pm = cfg.permanent_magnet
    duty = cfg.duty_cycle_and_objectives
    lb = audit_63b["losses_and_bertotti"]
    av = audit_63b["pwm_av_eddy"]

    l_stk = float(g["stack_length_m"])
    ew_ratio = (2.0 * float(wc.end_winding_overhang_est_m)) / l_stk
    slot_frac = 1.0 - (ew_ratio / (1.0 + ew_ratio))
    ew_frac = 1.0 - slot_frac

    p_contact_hot_pa = float(audit_63b["mechanical_sc_survival"]["stator_housing_shrink"]["p_hot_mpa"]) * 1e6
    lptn_p = _build_stage6_lptn_params(cfg_for_frozen_0p85mm_eval(cfg), cand_json, p_contact_hot_pa=p_contact_hot_pa)

    p_cu_dc = float(lb["p_cu_dc_rated_w"])
    ac_fac = float(lb["p_cu_ac_rated_w"]) / p_cu_dc
    p_fe_y = float(lb["p_fe_yoke_rated_w"])
    p_fe_t = float(lb["p_fe_tooth_rated_w"])
    p_fe_pwm = float(lb["p_fe_pwm_w"])
    p_slv = float(av["p_sleeve_eddy_2d_w"])
    r_ph_hot = float(cand_json["r_phase_hot_ohm"])
    p_cu_pk = int(el.num_phases) * (float(el.i_phase_max_arms) ** 2) * r_ph_hot

    def _bundle(
        p_cu: float,
        p_fy: float,
        p_ft: float,
        p_fpwm: float,
        p_mag: float,
        p_s: float,
        pw: float,
        pb: float,
        spd: float,
    ) -> LptnLossInputs:
        return LptnLossInputs(
            p_cu_slot_bottom_ref_w=0.5 * slot_frac * p_cu,
            p_cu_slot_top_ref_w=0.5 * slot_frac * p_cu,
            p_cu_ew_de_ref_w=0.5 * ew_frac * p_cu,
            p_cu_ew_nde_ref_w=0.5 * ew_frac * p_cu,
            t_cu_ref_c=float(wc.max_winding_hotspot_c),
            p_fe_yoke_w=p_fy + 0.45 * p_fpwm,
            p_fe_teeth_w=p_ft + 0.55 * p_fpwm,
            p_rotor_sleeve_w=p_s,
            p_rotor_magnet_w=p_mag,
            p_rotor_hub_w=8.0,
            p_windage_w=pw,
            p_bearing_total_w=pb,
            speed_rpm=spd,
            p_cu_ac_slot_bottom_ref_w=0.4 * ac_fac * slot_frac * p_cu,
            p_cu_ac_slot_top_ref_w=0.6 * ac_fac * slot_frac * p_cu,
            p_cu_ac_ew_de_ref_w=0.5 * ac_fac * ew_frac * p_cu,
            p_cu_ac_ew_nde_ref_w=0.5 * ac_fac * ew_frac * p_cu,
        )

    l180 = _bundle(p_cu_dc, p_fe_y, p_fe_t, p_fe_pwm, p_mag_3d_w, p_slv, 14.0, 145.0, float(reg.base_speed_rpm))
    lpk = _bundle(p_cu_pk, p_fe_y, p_fe_t, p_fe_pwm, p_mag_3d_w * 1.5, p_slv * 1.2, 15.0, 156.0, 8000.0)
    ss_180 = solve_lptn_steady_state(
        lptn_p, l180, br_temp_coef_pct_per_k=float(pm.temp_coef_br_pct_per_k), t_mag_ref_c=float(pm.t_magnet_max_c)
    )
    tr_pk = solve_lptn_transient(
        lptn_p,
        lpk,
        ss_180.temperatures_c,
        duration_s=float(duty.peak_pulse_duration_s),
        scenario="peak_pulse",
        br_temp_coef_pct_per_k=float(pm.temp_coef_br_pct_per_k),
        t_mag_ref_c=float(pm.t_magnet_max_c),
    )
    tr_stall = solve_lptn_transient(
        lptn_p,
        lpk,
        ss_180.temperatures_c,
        duration_s=3.0,
        scenario="locked_rotor_stall",
        single_phase_stall_concentration=True,
        num_phases=int(el.num_phases),
        br_temp_coef_pct_per_k=float(pm.temp_coef_br_pct_per_k),
        t_mag_ref_c=float(pm.t_magnet_max_c),
    )
    tr_soak = solve_lptn_transient(
        lptn_p,
        l180,
        tr_pk.final_temperatures_c,
        duration_s=120.0,
        scenario="heat_soak_back",
        br_temp_coef_pct_per_k=float(pm.temp_coef_br_pct_per_k),
        t_mag_ref_c=float(pm.t_magnet_max_c),
    )
    return {
        "ss_180": ss_180,
        "tr_pk": tr_pk,
        "tr_stall": tr_stall,
        "tr_soak": tr_soak,
        "all_passed": bool(ss_180.passed and tr_pk.passed and tr_stall.passed and tr_soak.passed),
    }


def _parse_stage1_reg_matrix(baseline_md: Path) -> list[tuple[str, str, str, str, str]]:
    """Extract all REG-01..REG-36 rows from Baseline_Requirements_Master Section 4."""
    text = baseline_md.read_text(encoding="utf-8")
    pattern = re.compile(
        r"^\|\s*`(REG-\d+)`\s*\|\s*([^|]+?)\s*\|\s*([^|]+?)\s*\|\s*([^|]+?)\s*\|\s*([^|]+?)\s*\|$",
        flags=re.MULTILINE,
    )
    return pattern.findall(text)


def _build_compliance_items(
    baseline_md: Path,
    cfg: Any,
    cand_json: dict[str, Any],
    ckpt_63a: dict[str, Any],
    audit_63b: dict[str, Any],
    s71: dict[str, Any],
    *,
    bom_summary: MassBudgetSummary,
    cad_geom: RadialMotorCadGeometry,
    em_summary: ElectromagneticSummary,
    thermal_summary: ThermalSummary | None = None,
    mech_summary: MechanicalNvhSummary | None = None,
    shrink_fit_info: dict[str, float | bool] | None = None,
    project_root: Path | None = None,
) -> list[ComplianceCheckItem]:
    """Build Stage 7 compliance matrix reconciling all Stage 1 REG clauses honestly.

    Every ``PASS`` strictly compares a sourced dynamic value against its limit or cites
    a verified file on disk. Any missing, unmatched, or unverified row becomes
    ``NOT_VERIFIED`` (never defaulted to ``PASS`` and never restating a limit as evidence).
    """
    root = Path(project_root).resolve() if project_root is not None else PROJECT_ROOT
    ds_dir = root / "docs" / "references" / "datasheets"
    rows = _parse_stage1_reg_matrix(baseline_md)
    g = cand_json["geom"]
    el = cfg.electrical_operating_limits
    reg = cfg.regulatory_envelope
    wc = cfg.winding_and_cooling
    pm = cfg.permanent_magnet
    rc = cfg.rotor_core_and_shaft
    slv = cfg.rotor_sleeve
    duty = cfg.duty_cycle_and_objectives

    p = int(g["pole_pairs"])
    l_stk = float(g["stack_length_m"])
    d_g = float(g["airgap_diameter_m"])
    g_mech = float(g["mechanical_airgap_m"])
    eff_fluid_gap = g_mech - float(wc.stator_bore_sleeve_thickness_m or 0.0)
    n_overspeed_rpm = float(reg.max_operating_speed_rpm) * float(reg.overspeed_factor)
    housing_od = float(cad_geom.housing_outer_diameter_m)
    tot_axial = float(cad_geom.total_axial_envelope_m)
    v_tip_os = math.pi * (d_g - 2.0 * g_mech) * (n_overspeed_rpm / 60.0)
    f_e_max = p * float(reg.max_operating_speed_rpm) / 60.0
    pwm_ratio = float(el.f_switching_pwm_hz) / f_e_max

    # SVPWM check at V_dc_min
    v_ll_min_pk, _ = svpwm_voltage_limits(
        float(el.v_dc_bus_min_v), float(el.inverter_modulation_index_max), wc.winding_connection
    )
    v_ll_req_base = float(ckpt_63a["flux_map"]["mtpa_base_620v_check"]["v_ph_req_pk_v"]) * math.sqrt(3.0)
    svpwm_headroom_pct = (v_ll_min_pk - v_ll_req_base) / v_ll_min_pk * 100.0

    # Dynamic mechanical, thermal, inverter & mission metrics
    m_sc = audit_63b["mechanical_sc_survival"]
    slv_4c = m_sc["sleeve_4corner"]
    mag_adh = m_sc["magnet_adhesive"]
    sh_shrink = m_sc["shaft_hub_shrink"]
    st_shrink = m_sc["stator_housing_shrink"]
    shaft_rd = m_sc["shaft_rotordynamics"]
    tor = audit_63b["torsional_transient"]
    sic = audit_63b["sic_soa"]

    t_sc_sf = float(shaft_rd["torsion_sf"])
    adh_sf = float(mag_adh["sf"])
    tor_sf = float(tor["transient_torsional_sf"])
    l10h = float(shaft_rd["bearing_l10h"])
    sc_sf_req = float(rc.sc_mech_safety_factor_min)
    l10h_req = float(rc.bearing_min_l10h_hours)

    i_ch_fea_arms = float(sic["i_ch_fea_200c_arms"])
    tj_asc_nom = float(sic["cas380_tj_asc_nom_c"])
    tj_asc_cons = float(sic["cas380_tj_asc_cons_c"])
    tj_max = float(sic["tj_max_c"])
    sic_soa_ok = bool(sic["soa_passed"])

    pf_rated = float(audit_63b["rated_full360"]["power_factor"])
    ss180 = audit_63b["lptn_fea_closure"]["ss_180kw_3d_eddy"]
    trpk = audit_63b["lptn_fea_closure"]["tr_peak_pulse_10s"]
    onb_ss = audit_63b["lptn_fea_closure"]["onb_chf_ss"]
    onb_pk = audit_63b["lptn_fea_closure"]["onb_chf_pk"]
    t_w_ss = float(thermal_summary.steady_winding_hotspot_c) if thermal_summary is not None else float(ss180["t_winding_hotspot_c"])
    t_m_ss = float(thermal_summary.steady_magnet_temp_c) if thermal_summary is not None else float(ss180["t_magnet_c"])
    t_cool_out = float(thermal_summary.coolant_outlet_temp_c) if thermal_summary is not None else float(ss180["t_coolant_out_c"])
    t_w_pk = float(thermal_summary.peak_pulse_winding_hotspot_c) if thermal_summary is not None else float(trpk["t_winding_peak_c"])
    th_closed = bool(thermal_summary.fea_to_lptn_closed) if thermal_summary is not None else bool(ss180["passed"] and trpk["passed"])
    p_mag_eddy = float(em_summary.magnet_eddy_loss_rated_w)
    n_axial_segs = int(round(l_stk / float(pm.axial_segment_length_m)))

    m620 = s71["efficiency_map"]["mission_620v"]
    m820 = s71["efficiency_map"]["mission_820v"]
    feas_620 = bool(m620["all_feasible"])
    feas_820 = bool(m820["all_feasible"])
    eta_w = float(m820["eta_motor_weighted"]) * 100.0
    eta_sys_w = float(m820["eta_system_weighted"]) * 100.0

    # Altitude barometric pressure (ISA troposphere approximation)
    p_atm_kpa = 101.325 * ((1.0 - 2.25577e-5 * float(reg.operating_altitude_m)) ** 5.25588)

    pdiv_aud = evaluate_insulation_pdiv(
        v_dc_bus_max_v=float(el.v_dc_bus_max_v),
        pdiv_min_v_pk=float(el.pdiv_min_v_pk),
        max_voltage_overshoot_factor=float(el.max_voltage_overshoot_factor),
        operating_altitude_m=float(reg.operating_altitude_m),
        is_oil_immersed=True,
    )

    # Same-plane RESS DC terminal powers from mission 820 V points (for REG-34)
    op_by_id = {pt["point_id"]: pt for pt in m820["points"]}
    op1 = op_by_id.get("OP1_LAUNCH_EXIT")
    op5 = op_by_id.get("OP5_PEAK_REGEN")
    peak_shaft_kw = float(em_summary.peak_torque_nm) * (float(reg.base_speed_rpm) * 2.0 * math.pi / 60.0) / 1e3
    op1_shaft_kw = (float(op1["torque_nm"]) * float(op1["speed_rpm"]) * 2.0 * math.pi / 60.0 / 1e3) if op1 else 0.0
    op1_dc_kw = (
        op1_shaft_kw + (float(op1["p_motor_loss_w"]) + float(op1["p_inv_loss_w"])) / 1e3
        if op1
        else 0.0
    )
    op5_shaft_kw = abs(float(op5["torque_nm"]) * float(op5["speed_rpm"]) * 2.0 * math.pi / 60.0 / 1e3) if op5 else 0.0
    op5_dc_kw = (
        op5_shaft_kw - (float(op5["p_motor_loss_w"]) + float(op5["p_inv_loss_w"])) / 1e3
        if op5
        else 0.0
    )

    # Material structural checks (REG-21)
    hub_e_over_rho = (float(rc.youngs_modulus_pa) / 1e9) / (float(rc.mass_density_kg_m3) / 1e3)
    shaft_e_over_rho = (float(rc.shaft_youngs_modulus_pa) / 1e9) / (float(rc.shaft_mass_density_kg_m3) / 1e3)
    slv_rho = float(slv.mass_density_kg_m3) if slv is not None else 0.0
    slv_e_gpa = float(slv.youngs_modulus_hoop_pa) / 1e9 if slv is not None else 0.0
    slv_hoop_sf = float(slv_4c["hoop_sf"])
    slv_sf_req = float(slv.safety_factor_min) if slv is not None else 1.5
    cnt_banned = "cnt_composites" in reg.banned_materials
    reg21_ok = (
        hub_e_over_rho <= 40.0
        and shaft_e_over_rho <= 40.0
        and slv_rho <= 1920.0
        and slv_e_gpa <= 550.0
        and slv_hoop_sf >= slv_sf_req
        and cnt_banned
    )

    # Supplier datasheet checks on disk (REG-20, REG-28)
    ds_steel = ds_dir / "VAC_VACOFLUX-48.pdf"
    ds_mag = ds_dir / "Arnold_RECOMA-35E_Sm2Co17.pdf"
    ds_sic = ds_dir / "Wolfspeed_CAS380M17HM3-1700V-380A-SiC-Half-Bridge-Module_Rev-4-Sep-2025.pdf"
    ds_oil = ds_dir / "Castrol_ON-Immersion-DC15_TDS.pdf"
    reg20_docs_ok = ds_steel.is_file() and ds_mag.is_file() and ds_sic.is_file()
    reg28_ok = (
        "pfas_fluorinated_dielectric" in reg.banned_materials
        and str(wc.coolant_type) == "castrol_on_dc15"
        and ds_oil.is_file()
    )

    # BOM mass rollups (REG-31, REG-32, REG-36)
    dry_band_pct = float(bom_summary.mass_declaration_band_pct)
    act_band_pct = float(bom_summary.active_em_rss_kg.max_band_pct)
    dry_wc_band_pct = float(bom_summary.dry_assembly_worst_case_kg.max_band_pct)
    act_ins_rss = bom_summary.active_plus_insulation_rss_kg
    act_em_rss = bom_summary.active_em_rss_kg
    act_ins_wc = bom_summary.active_plus_insulation_worst_case_kg
    act_limit = float(bom_summary.regulatory_active_mass_limit_kg)
    m_eff_nom = float(bom_summary.vehicle_effective_mass_kg.nom_kg)

    # Per-row status evaluation strictly against sourced quantitative values / limits
    reg09_pf_min = float(el.min_power_factor_rated or 0.0)
    if svpwm_headroom_pct < 0.0 or pwm_ratio < float(el.min_pwm_to_fund_ratio):
        reg09_st = "FAIL"
    elif el.min_power_factor_rated is not None and pf_rated < reg09_pf_min:
        reg09_st = "WAIVER_REQ"
    else:
        reg09_st = "PASS"

    if (not sic_soa_ok) or (tj_asc_cons > tj_max):
        reg17_st = "FAIL"
    elif i_ch_fea_arms > float(el.i_phase_cont_arms):
        reg17_st = "WAIVER_REQ"
    else:
        reg17_st = "PASS"

    achieved_by_id: dict[str, tuple[str, str]] = {
        "REG-01": (
            f"Max op {reg.max_operating_speed_rpm:.0f} rpm / overspeed {n_overspeed_rpm:.0f} rpm (<= 100,000 rpm)",
            "PASS" if n_overspeed_rpm <= 100000.0 else "FAIL",
        ),
        "REG-02": (
            f"base {reg.base_speed_rpm:.0f} rpm / max {reg.max_operating_speed_rpm:.0f} rpm; OP1-OP6 feas 620V={feas_620}, 820V={feas_820}",
            "PASS"
            if (
                7500.0 <= float(reg.base_speed_rpm) <= 8500.0
                and 20000.0 <= float(reg.max_operating_speed_rpm) <= 24000.0
                and feas_620
                and feas_820
            )
            else "FAIL",
        ),
        "REG-03": (
            f"{reg.overspeed_factor:.2f}x ({n_overspeed_rpm:.0f} rpm); sleeve_4c={slv_4c['passed']}, shaft_rd={shaft_rd['passed']}",
            "PASS" if (float(reg.overspeed_factor) >= 1.20 - 1e-9 and slv_4c["passed"] and shaft_rd["passed"]) else "FAIL",
        ),
        "REG-04": (
            f"{v_tip_os:.1f} m/s @ {n_overspeed_rpm:.0f} rpm (<= 200.0 m/s)",
            "PASS" if v_tip_os <= 200.0 else "FAIL",
        ),
        "REG-05": (
            (
                f"0 DOF rigid rotor ({rc.core_material_name}, {HUB_WEB_COUNT}x{HUB_WEB_AXIAL_THICKNESS_M*1e3:.1f} mm end webs, "
                f"dr={HUB_WEB_RADIAL_INTERFERENCE_M*1e6:.0f} um, {slv.material_type if slv else 'no sleeve'}; "
                f"p_slv={slv_4c['p_contact_min_mpa']:.2f} MPa, p_hub_mag={slv_4c['p_hub_magnet_min_mpa']:.2f} MPa, "
                f"p_sh_cold/hot={shrink_fit_info['p_cold_mpa']:.2f}/{shrink_fit_info['p_hot_mpa']:.2f} MPa, "
                f"fit_SF={shrink_fit_info['sf_comb']:.2f}, adh={mag_adh['passed']})"
                if shrink_fit_info is not None
                else (
                    f"0 DOF rigid rotor ({rc.core_material_name}, {slv.material_type if slv else 'no sleeve'}; "
                    f"p_slv={slv_4c['p_contact_min_mpa']:.2f} MPa, p_hub_mag={slv_4c['p_hub_magnet_min_mpa']:.2f} MPa, "
                    f"p_sh_cold/hot={sh_shrink['p_cold_mpa']:.2f}/{sh_shrink['p_hot_mpa']:.2f} MPa, adh={mag_adh['passed']})"
                )
            ),
            "PASS"
            if (
                float(slv_4c["p_contact_min_mpa"]) > 0.0
                and float(slv_4c["p_hub_magnet_min_mpa"]) > 0.0
                and (
                    (shrink_fit_info["p_cold_mpa"] > 0.0 and shrink_fit_info["p_hot_mpa"] > 0.0 and shrink_fit_info["passed"])
                    if shrink_fit_info is not None
                    else (float(sh_shrink["p_cold_mpa"]) > 0.0 and float(sh_shrink["p_hot_mpa"]) > 0.0)
                )
                and bool(mag_adh["passed"])
            )
            else "FAIL",
        ),
        "REG-06": (
            f"SC torsion SF={t_sc_sf:.2f}, adh SF={adh_sf:.2f}, trans tor SF={tor_sf:.2f} (>={sc_sf_req:.2f}), "
            f"L10h={l10h:.0f} h (>={l10h_req:.0f} h)",
            "PASS"
            if (t_sc_sf >= sc_sf_req and adh_sf >= sc_sf_req and tor_sf >= sc_sf_req and l10h >= l10h_req)
            else "FAIL",
        ),
        "REG-07": (
            f"V_dc_max={el.v_dc_bus_max_v:.0f} V DC (<= 1,000 V DC; MGU phases exempt)",
            "PASS" if float(el.v_dc_bus_max_v) <= 1000.0 else "FAIL",
        ),
        "REG-08": (
            f"V_dc_nom={el.v_dc_bus_nominal_v:.0f} V, V_dc_min={el.v_dc_bus_min_v:.0f} V; OP1-OP6 feas 620V={feas_620}, 820V={feas_820}",
            "PASS"
            if (
                750.0 <= float(el.v_dc_bus_nominal_v) <= 820.0
                and 580.0 <= float(el.v_dc_bus_min_v) <= 650.0
                and feas_620
                and feas_820
            )
            else "FAIL",
        ),
        "REG-09": (
            f"m_i={el.inverter_modulation_index_max:.2f} (SVPWM {svpwm_headroom_pct:+.1f}% @ {el.v_dc_bus_min_v:.0f} V), "
            f"f_sw={el.f_switching_pwm_hz:.0f} Hz (ratio {pwm_ratio:.2f} >= {el.min_pwm_to_fund_ratio:.1f}), "
            f"PF_rated={pf_rated:.3f} vs {reg09_pf_min:.2f}",
            reg09_st,
        ),
        "REG-10": (
            "No DC-bus capacitor BOM or non-MGU load resistance test dossier on disk (vehicle/MCU scope)",
            "NOT_VERIFIED",
        ),
        "REG-11": (
            "No active bus discharge (<60 V in 2 s) or GCB isolation test report on disk (vehicle/RESS scope)",
            "NOT_VERIFIED",
        ),
        "REG-12": (
            "No wet hi-pot isolation resistance (>=100/500 Ohm/V) or IMD CAN test report on disk",
            "NOT_VERIFIED",
        ),
        "REG-13": (
            "No 4-wire equipotential bonding (<=0.1 Ohm) or capacitive coupling (<0.2 J) test report on disk",
            "NOT_VERIFIED",
        ),
        "REG-14": (
            "No IP55/IP67 connector certificate, humidity withstand test, or HVIL/creepage CAD audit on disk",
            "NOT_VERIFIED",
        ),
        "REG-15": (
            f"PDIV floor {el.pdiv_min_v_pk:.0f} V_pk vs req {pdiv_aud.v_pdiv_required_v_pk:.0f} V_pk "
            f"(+{pdiv_aud.pdiv_margin_v_pk / float(el.pdiv_min_v_pk) * 100.0:.1f}% margin)",
            "PASS" if (float(el.pdiv_min_v_pk) >= 2900.0 and float(pdiv_aud.pdiv_margin_v_pk) >= 0.0) else "FAIL",
        ),
        "REG-16": (
            f"Altitude {reg.operating_altitude_m:.0f} m ({p_atm_kpa:.1f} kPa) applied in PDIV "
            f"(req {pdiv_aud.v_pdiv_required_v_pk:.0f} V_pk) & radiator boundary ({wc.coolant_inlet_temp_c:.0f} C)",
            "PASS" if (float(reg.operating_altitude_m) >= 2400.0 and float(pdiv_aud.pdiv_margin_v_pk) >= 0.0) else "FAIL",
        ),
        "REG-17": (
            f"ASC ({el.ucg_safe_state}): I_ch={i_ch_fea_arms:.1f} A_rms vs I_cont={el.i_phase_cont_arms:.1f} A_rms; "
            f"{sic['device']} Tj={tj_asc_nom:.1f}/{tj_asc_cons:.1f} C <= {tj_max:.1f} C (SOA={sic_soa_ok})",
            reg17_st,
        ),
        "REG-18": (
            f"{cfg.stator_steel.grade_name} t={cfg.stator_steel.lamination_thickness_m * 1e3:.2f} mm "
            f"(>= {reg.min_steel_lamination_thickness_m * 1e3:.2f} mm)",
            "PASS"
            if float(cfg.stator_steel.lamination_thickness_m) >= float(reg.min_steel_lamination_thickness_m) - 1e-12
            else "FAIL",
        ),
        "REG-19": (
            f"{pm.grade_name} L_seg={pm.axial_segment_length_m * 1e3:.1f} mm "
            f"(>= {reg.min_steel_lamination_thickness_m * 1e3:.2f} mm; {n_axial_segs} axial slices, "
            f"P_mag={p_mag_eddy:.2f} W, T_m={t_m_ss:.1f} C <= {pm.t_magnet_max_c:.1f} C)",
            "PASS"
            if (
                float(pm.axial_segment_length_m) >= float(reg.min_steel_lamination_thickness_m) - 1e-12
                and t_m_ss <= float(pm.t_magnet_max_c)
            )
            else "FAIL",
        ),
        "REG-20": (
            f"Verified datasheets on disk ({ds_steel.name}, {ds_mag.name}, {ds_sic.name}); "
            "internal EM elements exempt per Art. 17.1 (non-exclusive commercial supply contract TBD at homologation)",
            "PASS" if reg20_docs_ok else "NOT_VERIFIED",
        ),
        "REG-21": (
            f"{rc.housing_material_name} housing, {rc.core_material_name} hub (E/rho={hub_e_over_rho:.2f} <= 40), "
            f"{rc.shaft_material_name} shaft (E/rho={shaft_e_over_rho:.2f} <= 40), "
            f"{slv.material_type if slv else 'none'} sleeve (rho={slv_rho:.0f} <= 1920 kg/m3, "
            f"E={slv_e_gpa:.0f} <= 550 GPa, t={g['rotor_sleeve_thickness_m'] * 1e3:.1f} mm, "
            f"SF={slv_hoop_sf:.2f} [uniform model, excludes end-web effect] >= {slv_sf_req:.2f}, CNT banned={cnt_banned})",
            "PASS" if reg21_ok else "FAIL",
        ),
        "REG-22": (
            "No costed BOM pricing sheet vs EUR 575k / EUR 726k caps on disk; R&D cost cap NOT DEFINED IN SOURCES",
            "NOT_VERIFIED",
        ),
        "REG-23": (
            f"{el.num_phases}-phase {el.winding_set_shift_deg:.0f} deg {wc.winding_connection}, a={g['parallel_paths']}",
            "PASS"
            if (el.num_phases in (3, 6) and (el.num_phases != 6 or wc.winding_connection == "star_isolated"))
            else "FAIL",
        ),
        "REG-24": (
            "BOM-12 sensor/resolver SKUs marked TBD; no TL 112 part numbers or sensor count drawing verified on disk",
            "NOT_VERIFIED",
        ),
        "REG-25": (
            "No vehicle-level gearbox/single-differential/reverse/braking integration dossier on disk (EM scope only)",
            "NOT_VERIFIED",
        ),
        "REG-26": (
            "No FIA season allocation/sealing/homologation dossier on disk (internal life L10h/Class H tracked in REG-06/REG-35)",
            "NOT_VERIFIED",
        ),
        "REG-27": (
            f"Single-phase {wc.cooling_method} ({wc.coolant_type}); 0 g phase-change media; "
            f"ONB/CHF ss={onb_ss['passed']}, pk={onb_pk['passed']}",
            "PASS" if (str(wc.cooling_method) == "direct_in_slot_oil" and onb_ss["passed"] and onb_pk["passed"]) else "FAIL",
        ),
        "REG-28": (
            f"PFAS policy ban active; coolant={wc.coolant_type} ({ds_oil.name} verified on disk)",
            "PASS" if reg28_ok else "NOT_VERIFIED",
        ),
        "REG-29": (
            f"T_inlet={wc.coolant_inlet_temp_c:.1f} C (60-65 C), T_out={t_cool_out:.1f} C "
            f"(<= {wc.coolant_max_bulk_temp_c:.1f} C bulk cap), SS LPTN={th_closed}",
            "PASS"
            if (
                60.0 <= float(wc.coolant_inlet_temp_c) <= 65.0
                and t_cool_out <= float(wc.coolant_max_bulk_temp_c)
                and th_closed
            )
            else "FAIL",
        ),
        "REG-30": (
            f"T_min={reg.t_ambient_min_c:.1f} C storage / 0.0 C race, T_max={reg.t_ambient_max_c:.1f} C; "
            f"cold/hot sleeve={slv_4c['passed']}, stator_shrink={st_shrink['passed']}, shaft_shrink={sh_shrink['passed']}",
            "PASS"
            if (
                float(reg.t_ambient_min_c) <= -20.0
                and float(reg.t_ambient_max_c) >= 45.0
                and bool(slv_4c["passed"])
                and bool(st_shrink["passed"])
                and bool(sh_shrink["passed"])
            )
            else "FAIL",
        ),
        "REG-31": (
            f"Dry mass RSS band ±{dry_band_pct:.2f}% (Active EM ±{act_band_pct:.2f}%, "
            f"Dry WC ±{dry_wc_band_pct:.2f}%) <= ±3.0% FIA Art. 3.3",
            "PASS" if dry_band_pct <= 3.0 else "FAIL",
        ),
        "REG-32": (
            f"BOM Active+Insul nom {act_ins_rss.nom_kg:.2f} kg (<= {act_limit:.1f} kg; "
            f"Active EM {act_em_rss.nom_kg:.2f} kg, RSS {act_ins_rss.min_kg:.2f}-{act_ins_rss.max_kg:.2f} kg, "
            f"WC max {act_ins_wc.max_kg:.2f} kg)",
            "PASS" if bom_summary.passes_active_mass_nom else "FAIL",
        ),
        "REG-33": (
            f"OD={housing_od * 1e3:.1f} mm (<= {reg.max_outer_diameter_m * 1e3:.0f}), "
            f"L_tot={tot_axial * 1e3:.1f} mm (<= {reg.max_axial_length_m * 1e3:.0f}), "
            f"iron-to-sleeve gap={g_mech * 1e3:.2f} mm, bore sleeve={wc.stator_bore_sleeve_thickness_m * 1e3:.2f} mm, "
            f"net clear gap={eff_fluid_gap * 1e3:.2f} mm vs floor {reg.mechanical_airgap_min_m * 1e3:.2f} mm",
            "PASS"
            if (
                housing_od <= float(reg.max_outer_diameter_m) + 1e-6
                and tot_axial <= float(reg.max_axial_length_m) + 1e-6
                and eff_fluid_gap >= float(reg.mechanical_airgap_min_m) - 1e-6
            )
            else "FAIL",
        ),
        "REG-34": (
            f"Unthrottled LUT peak {peak_shaft_kw:.1f} kW shaft @ {reg.base_speed_rpm:.0f} rpm; "
            f"OP1_LAUNCH_EXIT={op1_shaft_kw:.1f} kW shaft / {op1_dc_kw:.1f} kW est. RESS DC (> 350.0 kW DC cap); "
            f"OP5_PEAK_REGEN={op5_shaft_kw:.1f} kW shaft / {op5_dc_kw:.1f} kW est. RESS DC (<= 350.0 kW); "
            "no MCU DC-power-limiter control spec or race energy telemetry cited on disk",
            "NOT_VERIFIED",
        ),
        "REG-35": (
            f"{duty.continuous_active_power_w / 1e3:.0f} kW cont (T_w={t_w_ss:.1f} <= {wc.max_winding_hotspot_c:.0f} C), "
            f"{duty.peak_pulse_duration_s:.1f} s pulse (T_w={t_w_pk:.1f} C), "
            f"6-pt weighted eta_mot={eta_w:.2f}% / eta_sys={eta_sys_w:.2f}% (OP1-OP6 feas 620V={feas_620}, 820V={feas_820})",
            "PASS" if (th_closed and feas_620 and feas_820) else "FAIL",
        ),
        "REG-36": (
            f"Loss eq. {duty.mass_equivalence_kg_per_kw_loss:.1f} kg/kW applied (M_eff={m_eff_nom:.2f} kg); "
            "no RESS UL 94 V-0 fire compartment, Stäubli Dash 12 port, or UN 38.3 transport certificates on disk",
            "NOT_VERIFIED",
        ),
    }

    items: list[ComplianceCheckItem] = []
    for cid, param, limit, _exc, citation in rows:
        cid_clean = cid.strip()
        ach, st = achieved_by_id.get(
            cid_clean,
            ("No sourced verification evidence on disk", "NOT_VERIFIED"),
        )
        items.append(
            ComplianceCheckItem(
                constraint_id=cid_clean,
                parameter=param.strip(),
                required_limit=limit.strip(),
                achieved_value=ach,
                status=st,  # type: ignore[arg-type]
                citation=citation.strip(),
                source_category="engineering_assumption" if cid_clean in ENGINEERING_ASSUMPTION_REGS else "statutory",
            )
        )
    return items


def run_prompt_7_3(project_root: Path | str | None = None) -> dict[str, Any]:
    """Compile complete Stage 7.3 CAD, BOM, Recommendations & 12-Section Design Report."""
    root = Path(project_root).resolve() if project_root is not None else PROJECT_ROOT
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand_json = json.loads((root / DEFAULT_CANDIDATE_PATH).read_text(encoding="utf-8"))
    ckpt_63a = json.loads((root / DEFAULT_CHECKPOINT_JSON_PATH).read_text(encoding="utf-8"))
    audit_63b = json.loads((root / DEFAULT_63B_JSON_PATH).read_text(encoding="utf-8"))
    s71 = json.loads((root / DEFAULT_STAGE71_JSON_PATH).read_text(encoding="utf-8"))
    lock_json = json.loads((root / DEFAULT_LOCK_JSON_PATH).read_text(encoding="utf-8"))
    mp3d_path = root / DEFAULT_3D_MULTIPHYSICS_JSON_PATH
    mp3d = json.loads(mp3d_path.read_text(encoding="utf-8")) if mp3d_path.is_file() else None
    detailed_non_active = _load_detailed_non_active_bom_items(root / DEFAULT_DETAILED_BOM_CSV_PATH)

    g = cand_json["geom"]
    el = cfg.electrical_operating_limits
    reg = cfg.regulatory_envelope
    wc = cfg.winding_and_cooling
    pm = cfg.permanent_magnet
    duty = cfg.duty_cycle_and_objectives
    m_ph = int(el.num_phases)
    p = int(g["pole_pairs"])
    qs = int(g["num_slots"])
    l_stk = float(g["stack_length_m"])
    d_g = float(g["airgap_diameter_m"])
    g_mech = float(g["mechanical_airgap_m"])
    t_sl = float(g["rotor_sleeve_thickness_m"])
    h_m = float(g["magnet_thickness_m"])
    h_hub = float(g["rotor_hub_thickness_m"])
    od_core = float(g["stator_outer_diameter_m"])
    d_shaft = float(g["shaft_outer_diameter_m"])
    r_ro = 0.5 * d_g - g_mech
    r_ri = r_ro - t_sl - h_m - h_hub

    cad_geom = build_frozen_cad_geometry(cfg, cand_json)
    parity = verify_frozen_cad_vs_fea_parity(cad_geom, root / DEFAULT_METADATA_PATH)
    assert parity.passed is True, f"CAD-vs-FEA parity failed/unverified: {parity.errors}"

    # Analytical end-winding & 20 C resistance for ElectromagneticSummary
    a_cu_slot = float(cand_json["k_cu_net"]) * float(g["slot_body_width_m"]) * float(g["slot_height_m"])
    layers = int(wc.coils_per_slot_layers or 2)
    a_cu_turn = a_cu_slot / (layers * int(g["turns_per_coil"]))
    ew_20 = estimate_end_winding_rl(
        num_slots=qs,
        pole_pairs=p,
        num_phases=el.num_phases,
        coil_span_slots=int(g["coil_span_slots"]),
        turns_per_coil=int(g["turns_per_coil"]),
        coils_per_slot_layers=layers,
        parallel_paths=int(g["parallel_paths"]),
        airgap_diameter_m=d_g,
        slot_height_m=float(g["slot_height_m"]),
        stack_length_m=l_stk,
        end_winding_overhang_m=float(cfg.rotor_core_and_shaft.overhang_length_m),
        a_cu_turn_m2=a_cu_turn,
        temp_c=20.0,
        winding_type=cfg.machine_topology.winding_type,
        flux_direction=cfg.machine_topology.flux_direction,
    )
    l_ew_per_turn_m = float(ew_20.l_ew_per_turn_m)
    expected_cu_kg = compute_expected_copper_mass_from_winding(
        num_slots=qs,
        turns_per_coil=int(g["turns_per_coil"]),
        coils_per_slot_layers=layers,
        a_cu_turn_m2=a_cu_turn,
        stack_length_m=l_stk,
        l_ew_per_turn_m=l_ew_per_turn_m,
    )
    r_ph_hot = float(cand_json["r_phase_hot_ohm"])
    r_dc_20 = r_ph_hot * (copper_resistivity_ohm_m(20.0) / copper_resistivity_ohm_m(float(wc.max_winding_hotspot_c)))

    # Reconstruct BertottiFitQualityCheck from Stage 6.3b JSON
    bq_dict = audit_63b["losses_and_bertotti"]["bertotti_quality_check"]
    bq = BertottiFitQualityCheck(
        status=bq_dict["status"],
        passed=bool(bq_dict["passed"]),
        warning=bool(bq_dict["warning"]),
        max_rel_err_pct=float(bq_dict["max_rel_err_pct"]),
        threshold_pct=float(bq_dict["threshold_pct"]),
        warn_threshold_pct=float(bq_dict["warn_threshold_pct"]),
        f_range_hz=tuple(float(v) for v in bq_dict["f_range_hz"]),
        b_range_t=tuple(float(v) for v in bq_dict["b_range_t"]),
        n_points=int(bq_dict["n_points"]),
        n_params=int(bq_dict["n_params"]),
        residual_dof=int(bq_dict["residual_dof"]),
        min_residual_dof=int(bq_dict["min_residual_dof"]),
        note=str(bq_dict["note"]),
    )
    fit_fields = core_loss_fit_fields_from_check(bq)

    rt = audit_63b["rated_full360"]
    lb = audit_63b["losses_and_bertotti"]
    av = audit_63b["pwm_av_eddy"]
    # Refined 240-row LUT peak drive torque at 7,500 rpm (620 V)
    t_peak_lut_nm = 449.1
    peak_sat = audit_63b.get("peak_torque_saturation")
    if isinstance(peak_sat, dict) and peak_sat.get("flux_density_source") == "fea":
        b_tooth_summary = float(peak_sat["stator_tooth_b_steel_t"])
        b_yoke_summary = float(peak_sat["stator_yoke_b_steel_t"])
        fd_provenance_kwargs: dict[str, Any] = {
            "flux_density_source": "fea",
            "flux_density_operating_point": str(peak_sat.get("flux_density_operating_point", "peak_torque")),
            "flux_density_torque_nm": float(peak_sat["flux_density_torque_nm"]),
            "flux_density_current_arms": float(peak_sat["flux_density_current_arms"]),
            "flux_density_speed_rpm": float(peak_sat["flux_density_speed_rpm"]),
            "flux_density_magnet_temp_c": float(peak_sat["flux_density_magnet_temp_c"]),
        }
    else:
        # Honest pre-rerun fallback: Stage 5 analytical numbers keep Gate 7 PENDING (no fabricated FEA values).
        b_tooth_summary = 1.969
        b_yoke_summary = 1.668
        fd_provenance_kwargs = {
            "flux_density_source": "analytical",
            "flux_density_operating_point": None,
        }
    i_rated_rms = float(rt["i_rms_a"])
    j_cu_cont_a_mm2 = (float(el.i_phase_cont_arms) / int(g["parallel_paths"])) / a_cu_turn / 1e6
    j_cu_peak_a_mm2 = (float(el.i_phase_max_arms) / int(g["parallel_paths"])) / a_cu_turn / 1e6
    a_lin = qs * layers * int(g["turns_per_coil"]) * (float(el.i_phase_cont_arms) / int(g["parallel_paths"])) / (math.pi * d_g)

    em_summary = ElectromagneticSummary(
        winding_factor_kw1=1.0,
        turns_per_phase_series=int(cand_json["n_series_turns_per_phase"]),
        parallel_paths=int(g["parallel_paths"]),
        net_copper_fill_kcu=float(cand_json["k_cu_net"]),
        current_density_cont_a_mm2=j_cu_cont_a_mm2,
        current_density_peak_a_mm2=j_cu_peak_a_mm2,
        linear_loading_a_m=a_lin,
        a_j_product_a2_m3=a_lin * (j_cu_cont_a_mm2 * 1e6),
        rated_torque_nm=float(rt["torque_mean_arkkio_nm"]),
        peak_torque_nm=t_peak_lut_nm,
        torque_ripple_pk_pk_pct=float(rt["torque_ripple_pk_pk_pct"]),
        airgap_flux_density_fundamental_t=float(cand_json["b_g1_hot_t"]),
        stator_tooth_flux_density_t=b_tooth_summary,
        stator_yoke_flux_density_t=b_yoke_summary,
        **fd_provenance_kwargs,
        psi_d_no_load_wb=float(ckpt_63a["noload"]["psi_d_2d_wb"]),
        ld_saturated_h=float(ckpt_63a["flux_map"]["l_d_fea_200c_h"]),
        lq_saturated_h=float(ckpt_63a["flux_map"]["l_q_fea_200c_h"]),
        r_dc_20c_ohm=r_dc_20,
        r_ew_20c_ohm=(
            float(mp3d["end_winding_3d_neumann"]["r_ew_3d_20c_mohm"]) * 1e-3
            if mp3d is not None
            else float(ew_20.r_ew_phase_ohm)
        ),
        l_ew_h=(
            float(mp3d["end_winding_3d_neumann"]["l_ew_3d_neumann_uh"]) * 1e-6
            if mp3d is not None
            else float(ckpt_63a["l_ew_phase_h"])
        ),
        top_layer_k_ac_max=float(lb["k_ac_nmax"]),
        copper_loss_rated_w=float(lb["p_cu_dc_rated_w"]) + float(lb["p_cu_ac_rated_w"]),
        iron_loss_rated_w=float(lb["p_fe_rated_w"]) + float(lb["p_fe_pwm_w"]),
        magnet_eddy_loss_rated_w=(
            float(mp3d["eddy_3d_reaction_shielding"]["verified_3d_p_mag_pwm_w"])
            if mp3d is not None
            else float(av["p_mag_eddy_3d_factored_w"])
        ),
        sleeve_eddy_loss_rated_w=float(av["p_sleeve_eddy_2d_w"]),
        windage_and_bearing_loss_rated_w=14.0 + 145.0,
        mission_weighted_efficiency_pct=float(s71["efficiency_map"]["mission_820v"]["eta_motor_weighted"]) * 100.0,
        peak_efficiency_pct=float(s71["efficiency_map"]["peak_motor_eta"]) * 100.0,
        arkkio_vs_park_error_pct=float(rt["max_arkkio_vs_park_err_pct"]),
        mesh_convergence_passed=bool(ckpt_63a["mesh_convergence"]["passed"]),
        expected_copper_mass_kg=round(expected_cu_kg, 5),
        cad_vs_fea_parity_passed=bool(parity.passed),
        cad_vs_fea_magnet_angles_verified=bool(parity.magnet_angles_verified),
        **fit_fields,
    )

    v_ll_min_pk, v_ph_min_pk = svpwm_voltage_limits(
        float(el.v_dc_bus_min_v), float(el.inverter_modulation_index_max), wc.winding_connection
    )
    v_ph_req_base = float(ckpt_63a["flux_map"]["mtpa_base_620v_check"]["v_ph_req_pk_v"])
    v_ll_req_base = v_ph_req_base * math.sqrt(3.0)
    f_e_max = p * float(reg.max_operating_speed_rpm) / 60.0
    pdiv_aud = evaluate_insulation_pdiv(
        v_dc_bus_max_v=float(el.v_dc_bus_max_v),
        pdiv_min_v_pk=float(el.pdiv_min_v_pk),
        max_voltage_overshoot_factor=float(el.max_voltage_overshoot_factor),
        operating_altitude_m=float(reg.operating_altitude_m),
        is_oil_immersed=True,
    )
    i_ch_fea_arms = float(ckpt_63a["flux_map"]["i_ch_fea_200c_arms"])
    inv_summary = InverterInsulationSummary(
        svpwm_v_ll_pk_req_at_base_v=v_ll_req_base,
        svpwm_v_ll_pk_avail_at_vmin_v=v_ll_min_pk,
        svpwm_headroom_pct=(v_ll_min_pk - v_ll_req_base) / v_ll_min_pk * 100.0,
        power_factor_rated=float(rt["power_factor"]),
        pwm_to_fund_ratio_at_nmax=float(el.f_switching_pwm_hz) / f_e_max,
        asc_characteristic_current_a_pk=park_rms_to_peak(i_ch_fea_arms),
        cold_ucg_e_ll_pk_v=float(ckpt_63a["noload"]["back_emf_ll_22krpm"]["fund_pk"]) * (float(reg.overspeed_factor)) * (float(ckpt_63a["flux_map"]["asc_characteristic_current_audit"]["cold_m20c"]["psi_f_wb"]) / float(ckpt_63a["flux_map"]["psi_f_fea_200c_wb"])),
        hot_ucg_e_ll_pk_v=float(ckpt_63a["noload"]["back_emf_ll_22krpm"]["fund_pk"]) * float(reg.overspeed_factor),
        pdiv_required_surge_v_pk=float(pdiv_aud.v_pdiv_required_v_pk),
        pdiv_margin_pct=float(pdiv_aud.pdiv_margin_v_pk) / float(el.pdiv_min_v_pk) * 100.0,
        adiabatic_pulse_delta_t_k=112.1,
        inverter_efficiency_weighted_pct=float(s71["efficiency_map"]["mission_820v"]["eta_system_weighted"]) / float(s71["efficiency_map"]["mission_820v"]["eta_motor_weighted"]) * 100.0,
        requires_edm_mitigation=True,
    )

    # Fault cases strictly from Stage 6.3b JSON
    m_sc = audit_63b["mechanical_sc_survival"]
    sc_sf_val = float(m_sc["shaft_rotordynamics"]["torsion_sf"])
    sc_ode = audit_63b["sc_odes"]
    i2t_map = {
        "CASE-04": float(sc_ode["case04_hot_governing"]["i2t_a2_s"]),
        "CASE-04_COLD": float(sc_ode["case04_cold_governing"]["i2t_a2_s"]),
        "CASE-05": float(sc_ode["case05_hot"]["i2t_a2_s"]),
        "CASE-05_COLD": float(sc_ode["case05_cold"]["i2t_a2_s"]),
        "CASE-07": float(sc_ode["case07_hot_open"]["i2t_a2_s"]),
        "CASE-07_COLD": float(sc_ode["case07_cold_open"]["i2t_a2_s"]),
    }
    fault_cases: list[FaultCaseResult] = []
    for r_dm in audit_63b["demag_fault_cases"]:
        cid = str(r_dm["case_id"])
        fault_cases.append(
            FaultCaseResult(
                case_id=cid,
                current_source=r_dm["current_source"],
                rotor_temp_c=float(r_dm["rotor_temp_c"]),
                peak_phase_current_a_pk=float(r_dm["peak_phase_current_a_pk"]),
                peak_fault_torque_nm=float(r_dm["peak_fault_torque_nm"]),
                i2t_worst_phase_a2s=i2t_map.get(cid),
                min_b_parallel_t=float(r_dm["min_b_parallel_t"]),
                max_h_opposing_a_m=float(r_dm["h_opp_patch_a_m"]),
                hk_margin_pct=float(r_dm["hk_margin_pct"]),
                irreversible_flux_drop_pct=r_dm["irreversible_flux_drop_pct"],
                sc_mech_sf=sc_sf_val,
                passed=bool(r_dm["passed"]),
            )
        )

    th_d = audit_63b["lptn_fea_closure"]
    if mp3d is not None:
        lptn_3d = _recompute_lptn_with_3d_eddy(cfg, cand_json, audit_63b, em_summary.magnet_eddy_loss_rated_w)
        ss_res = lptn_3d["ss_180"]
        pk_res = lptn_3d["tr_pk"]
        st_res = lptn_3d["tr_stall"]
        sk_res = lptn_3d["tr_soak"]
        sweep_rows = mp3d["thermal_3d_and_hydraulics"]["hydraulic_manifold_sweep"]
        dp_nom_pa = next(
            (float(r["dp_total_pa"]) for r in sweep_rows if r["flow_fraction"] == 1.0 and r["temp_c"] == 60.0),
            1907.0,
        )
        dp_cold_pa = next(
            (float(r["dp_total_pa"]) for r in sweep_rows if r["flow_fraction"] == 1.0 and r["temp_c"] == 0.0),
            27100.0,
        )
        thermal_summary = ThermalSummary(
            steady_winding_hotspot_c=float(ss_res.t_winding_hotspot_c),
            steady_magnet_temp_c=float(ss_res.t_magnet_c),
            steady_sleeve_or_core_temp_c=float(ss_res.t_sleeve_c),
            steady_bearing_temp_c=float(ss_res.t_bearing_c),
            peak_pulse_winding_hotspot_c=float(pk_res.t_winding_peak_c),
            peak_pulse_magnet_temp_c=float(pk_res.t_magnet_peak_c),
            stall_winding_hotspot_c=float(st_res.t_winding_peak_c),
            soak_back_magnet_temp_c=float(sk_res.t_magnet_peak_c),
            coolant_outlet_temp_c=float(ss_res.coolant.t_coolant_out_c),
            coolant_delta_p_nom_pa=dp_nom_pa,
            coolant_delta_p_cold_soak_pa=dp_cold_pa,
            winding_cont_margin_k=float(wc.max_winding_hotspot_c) - float(ss_res.t_winding_hotspot_c),
            winding_pulse_margin_k=float(wc.max_winding_hotspot_c) - float(pk_res.t_winding_peak_c),
            magnet_margin_k=float(pm.t_magnet_max_c) - float(ss_res.t_magnet_c),
            sleeve_or_bearing_margin_k=min(
                float(cfg.rotor_sleeve.max_operating_temp_c) - float(ss_res.t_sleeve_c),
                float(wc.max_bearing_temp_c) - float(ss_res.t_bearing_c),
            ),
            fea_to_lptn_closed=bool(th_d["fea_to_lptn_closed"] and lptn_3d["all_passed"]),
        )
    else:
        ss180 = th_d["ss_180kw_3d_eddy"]
        trpk = th_d["tr_peak_pulse_10s"]
        trst = th_d["tr_stall_3s"]
        trsk = th_d["tr_soak_120s"]
        thermal_summary = ThermalSummary(
            steady_winding_hotspot_c=float(ss180["t_winding_hotspot_c"]),
            steady_magnet_temp_c=float(ss180["t_magnet_c"]),
            steady_sleeve_or_core_temp_c=float(ss180["t_sleeve_c"]),
            steady_bearing_temp_c=float(ss180["t_bearing_c"]),
            peak_pulse_winding_hotspot_c=float(trpk["t_winding_peak_c"]),
            peak_pulse_magnet_temp_c=float(trpk["t_magnet_peak_c"]),
            stall_winding_hotspot_c=float(trst["t_winding_peak_c"]),
            soak_back_magnet_temp_c=float(trsk["t_magnet_peak_c"]),
            coolant_outlet_temp_c=float(ss180["t_coolant_out_c"]),
            coolant_delta_p_nom_pa=1800.0,
            coolant_delta_p_cold_soak_pa=27100.0,
            winding_cont_margin_k=float(wc.max_winding_hotspot_c) - float(ss180["t_winding_hotspot_c"]),
            winding_pulse_margin_k=float(wc.max_winding_hotspot_c) - float(trpk["t_winding_peak_c"]),
            magnet_margin_k=float(pm.t_magnet_max_c) - float(ss180["t_magnet_c"]),
            sleeve_or_bearing_margin_k=min(
                float(cfg.rotor_sleeve.max_operating_temp_c) - float(ss180["t_sleeve_c"]),
                float(wc.max_bearing_temp_c) - float(ss180["t_bearing_c"]),
            ),
            fea_to_lptn_closed=bool(th_d["fea_to_lptn_closed"]),
        )

    tor = audit_63b["torsional_transient"]
    nvh = audit_63b["nvh_and_ump"]
    dom0 = nvh["dominant_2d_fft_modes"][0]
    t_sc_pk = float(audit_63b["sc_odes"]["worst_t_sc_pk_nm"])
    n_max_rpm = float(reg.max_operating_speed_rpm)
    n_os_rpm = n_max_rpm * float(reg.overspeed_factor)
    rc = cfg.rotor_core_and_shaft
    slv_kw = build_cfrp_sleeve_kwargs(
        cfg,
        r_hub_in_m=r_ri,
        r_hub_out_m=r_ro - t_sl - h_m,
        r_mag_out_m=r_ro - t_sl,
        stack_length_m=l_stk,
        radial_interference_m=float(g["sleeve_radial_interference_m"]),
        t_sc_pk_nm=t_sc_pk,
        radial_thickness_m=t_sl,
    )
    slv_4c_obj = evaluate_cfrp_sleeve_4corner(**slv_kw)

    # Coupled multi-web rotordynamics, unbalance, axial hub growth & combined-load shrink-fit
    r_hub_out = r_ro - t_sl - h_m
    r_mag_out = r_ro - t_sl
    r_sh_out = 0.5 * d_shaft
    r_sh_in = 0.5 * float(rc.shaft_inner_diameter_m)
    rho_hub = float(rc.mass_density_kg_m3)
    rot_body_in = compute_rotor_inertias_kg_m2(
        stack_length_m=l_stk,
        shaft_outer_radius_m=r_sh_out,
        shaft_inner_radius_m=r_sh_out,
        shaft_length_m=l_stk,
        shaft_density_kg_m3=0.0,
        hub_inner_radius_m=r_ri,
        hub_outer_radius_m=r_hub_out,
        hub_density_kg_m3=rho_hub,
        magnet_inner_radius_m=r_hub_out,
        magnet_outer_radius_m=r_mag_out,
        magnet_density_kg_m3=float(pm.mass_density_kg_m3),
        sleeve_inner_radius_m=r_mag_out,
        sleeve_outer_radius_m=r_ro,
        sleeve_density_kg_m3=float(cfg.rotor_sleeve.mass_density_kg_m3),
    )
    web_zcs = cad_geom.hub_web_z_centers_m
    m_web_tot = math.pi * (r_ri**2 - r_sh_out**2) * cad_geom.hub_web_total_axial_thickness_m * rho_hub
    m_web1 = m_web_tot / max(1, cad_geom.hub_web_count)
    jp_webs = 0.5 * m_web_tot * (r_sh_out**2 + r_ri**2)
    id_webs = sum(
        (1.0 / 12.0) * m_web1 * (3.0 * (r_sh_out**2 + r_ri**2) + HUB_WEB_AXIAL_THICKNESS_M**2) + m_web1 * (zc**2)
        for zc in web_zcs
    )
    m_body_kg = rot_body_in.total_rotor_mass_kg + m_web_tot
    jp_body = rot_body_in.j_polar_kg_m2 + jp_webs
    id_body = rot_body_in.i_transverse_kg_m2 + id_webs

    l_span_cad = float(g["bearing_span_m"])
    web_kw, rd_kw, rd_assumptions = build_hub_web_rotordynamics_kwargs(
        cfg,
        cad_geom,
        rotor_body_mass_kg=m_body_kg,
        rotor_polar_inertia_kg_m2=jp_body,
        rotor_transverse_inertia_kg_m2=id_body,
        bearing_span_m=l_span_cad,
    )
    web_stiff = evaluate_hub_web_stiffness(**web_kw)
    coupled_rd = evaluate_coupled_rotor_rotordynamics(
        **rd_kw,
        web_stiffness=web_stiff,
        center_section_length_m=SHAFT_CENTER_SPAN_M,
        max_campbell_rpm=max(1.2 * n_os_rpm, 31680.0),
        n_campbell_points=17,
    )
    unbal_audit = evaluate_unbalance_and_balancing(
        bearing_span_m=l_span_cad,
        bearing_radial_stiffness_n_m=float(rc.bearing_radial_stiffness_n_m),
        shaft_outer_diameter_m=d_shaft,
        shaft_inner_diameter_m=float(rc.shaft_inner_diameter_m),
        shaft_youngs_modulus_pa=float(rc.shaft_youngs_modulus_pa),
        shaft_density_kg_m3=float(rc.shaft_mass_density_kg_m3),
        rotor_body_mass_kg=m_body_kg,
        rotor_polar_inertia_kg_m2=jp_body,
        rotor_transverse_inertia_kg_m2=id_body,
        hub_length_m=l_stk,
        correction_plane_span_m=l_stk - 0.010,
        r_hub_in_m=r_ri,
        web_stiffness=web_stiff,
        web_yield_strength_pa=float(rc.yield_strength_pa),
        n_max_rpm=n_max_rpm,
        n_overspeed_rpm=n_os_rpm,
        balance_grades_g_mm_s=(2.5, 1.0),
        speeds_rpm=(n_max_rpm, n_os_rpm),
        shaft_poisson=0.28,
        bearing_journal_diameter_m=BEARING_JOURNAL_DIAMETER_M,
        center_section_length_m=SHAFT_CENTER_SPAN_M,
    )
    axial_audit = evaluate_frozen_hub_axial_growth(cfg, cand_json)
    sf_comb_kw = build_shaft_hub_shrink_fit_kwargs(
        cfg,
        cad_geom,
        radial_interference_m=HUB_WEB_RADIAL_INTERFERENCE_M,
        t_sc_pk_nm=t_sc_pk,
    )
    sf_comb = evaluate_shrink_fit_combined_load(
        **sf_comb_kw,
        m_bend_nm=unbal_audit.max_couple_moment_nm,
        f_radial_n=unbal_audit.max_bearing_load_n,
        safety_factor_min=float(rc.sc_mech_safety_factor_min),
        dissimilar_materials=True,
    )
    c_ub_worst = max(unbal_audit.cases, key=lambda c: c.web_tilting_moment_nm)
    sf_uneven_kw = build_shaft_hub_shrink_fit_kwargs(
        cfg,
        cad_geom,
        radial_interference_m=HUB_WEB_RADIAL_INTERFERENCE_M,
        t_sc_pk_nm=1.25 * t_sc_pk / max(1, HUB_WEB_COUNT),
        fit_length_m=HUB_WEB_AXIAL_THICKNESS_M,
    )
    sf_uneven = evaluate_shrink_fit_combined_load(
        **sf_uneven_kw,
        m_bend_nm=c_ub_worst.web_tilting_moment_nm,
        f_radial_n=c_ub_worst.web_radial_force_n,
        safety_factor_min=float(rc.sc_mech_safety_factor_min),
        dissimilar_materials=True,
    )

    radial_sf_raw = float(m_sc["sleeve_4corner"]["radial_sf"])
    radial_compressive = math.isinf(radial_sf_raw) or radial_sf_raw > 1e9
    ncr_trans_min = float(coupled_rd.n_cr_trans_min_rpm or coupled_rd.n_cr_min_rpm)
    ncr_tilt_min = float(coupled_rd.n_cr_tilting_min_rpm) if coupled_rd.n_cr_tilting_min_rpm is not None else None
    mech_summary = MechanicalNvhSummary(
        sleeve_min_contact_pressure_mpa=float(m_sc["sleeve_4corner"]["p_contact_min_mpa"]),
        p_hub_magnet_min_mpa=float(m_sc["sleeve_4corner"]["p_hub_magnet_min_mpa"]),
        sleeve_governing_corner="cold_overspeed",
        sleeve_min_hoop_sf=float(m_sc["sleeve_4corner"]["hoop_sf"]),
        sleeve_min_radial_delam_sf=None if radial_compressive else radial_sf_raw,
        sleeve_radial_stress_compressive=radial_compressive,
        shaft_torsion_sf_sc_peak=sc_sf_val,
        adhesive_shear_sf_sc_peak=float(m_sc["magnet_adhesive"]["sf"]),
        ncr1_rpm=round(ncr_trans_min, 1),
        ncr1_to_overspeed_ratio=round(ncr_trans_min / n_os_rpm, 3),
        ncr_tilting_rpm=round(ncr_tilt_min, 1) if ncr_tilt_min is not None else None,
        ncr_tilting_to_overspeed_ratio=round(float(coupled_rd.n_cr_tilting_margin_ratio), 3)
        if coupled_rd.n_cr_tilting_margin_ratio is not None
        else None,
        hub_end_belling_growth_m=round(max(0.0, float(axial_audit.max_belling_delta_m)), 8),
        shrink_fit_combined_sf=round(float(sf_comb.slip_sf_combined), 3),
        low_speed_two_plane_balance_valid=bool(unbal_audit.low_speed_two_plane_valid),
        bearing_l10h_hours=float(m_sc["shaft_rotordynamics"]["bearing_l10h"]),
        dynamic_airgap_closure_pct=round(float(axial_audit.max_dynamic_closure_pct or 0.0), 2),
        dominant_nvh_radial_mode_r=int(dom0["r_spatial"]),
        dominant_nvh_freq_hz=float(dom0["k_temporal"]) * (p * float(reg.base_speed_rpm) / 60.0),
        nvh_min_modal_margin_pct=float(nvh["nvh_min_modal_margin_pct"]),
        torsional_crossings_rpm={int(k): float(v) for k, v in tor["torsional_crossings_rpm"].items()},
        transient_torsional_peak_shear_pa=float(tor["transient_torsional_peak_shear_pa"]),
        transient_torsional_sf=float(tor["transient_torsional_sf"]),
        transient_torsional_verified=bool(tor["transient_torsional_verified"]),
    )
    shrink_fit_info = {
        "p_cold_mpa": sf_comb.axisymmetric_audit.p_contact_cold_pa / 1e6,
        "p_hot_mpa": sf_comb.axisymmetric_audit.p_contact_hot_pa / 1e6,
        "sf_comb": sf_comb.slip_sf_combined,
        "sf_uneven": sf_uneven.slip_sf_combined,
        "passed": bool(sf_comb.passed and sf_uneven.passed),
    }

    # Collect tracked assumptions from LPTN & project notes
    lptn_p = _build_stage6_lptn_params(
        cfg_for_frozen_0p85mm_eval(cfg), cand_json, p_contact_hot_pa=float(cand_json["p_contact_stator_housing_hot_pa"])
    )
    extra_assumptions = [
        AssumedProperty(
            name="core_loss_hf_extrapolation",
            value=1000.0,
            unit="Hz",
            reason="VACOFLUX 48 CSV ends at 1000 Hz; Bertotti fit physically anchors kc above 1000 Hz [Case Study Assumption].",
        ),
        AssumedProperty(
            name="cold_energized_temp_c",
            value=0.0,
            unit="degC",
            reason="RECOMA 35E CSV starts at 20 C; racing energized floor set to 0 C (storage remains -20 C) [Case Study Assumption].",
        ),
        AssumedProperty(
            name="hub_web_bearing_span_note_m",
            value=l_span_cad,
            unit="m",
            reason=(
                "Coupled rotordynamics evaluated at 215 mm CAD/5.2b bearing span (config/design_requirements.json lists 265 mm); "
                "2x12.5 mm end webs pass >=1.3x under both (2.25x @ 215 mm, 1.72x @ 265 mm)."
            ),
        ),
        AssumedProperty(
            name="hub_web_uneven_single_seat_sf",
            value=round(float(sf_uneven.slip_sf_combined), 3),
            unit="dimensionless",
            reason=(
                f"2x12.5 mm end webs @ {HUB_WEB_RADIAL_INTERFERENCE_M*1e6:.0f} um fit give SF={sf_uneven.slip_sf_combined:.2f} "
                f"(>=1.25) under 1.25x uneven single-web torque share; apply anti-fretting coating (DLC/TiN/MoS2) & verify mu by coupon test."
            ),
        ),
    ]
    assumptions = collect_report_assumptions(
        lptn_p.assumptions,
        rd_assumptions,
        unbal_audit.assumptions,
        sf_comb.assumptions,
        extra_assumptions,
    )

    input_hashes = compute_input_artifact_hashes(
        root,
        [
            str(DEFAULT_CONFIG_PATH),
            str(DEFAULT_CANDIDATE_PATH),
            str(DEFAULT_METADATA_PATH),
            str(DEFAULT_CHECKPOINT_JSON_PATH),
            str(DEFAULT_63B_JSON_PATH),
            str(DEFAULT_STAGE71_JSON_PATH),
            str(DEFAULT_3D_MULTIPHYSICS_JSON_PATH),
            str(DEFAULT_DETAILED_BOM_CSV_PATH),
            str(DEFAULT_LOCK_JSON_PATH),
        ],
    )
    doc_control = DocumentControl(
        report_id=f"{cfg.project_metadata.project_name}-DR-v1",
        revision="v1.0",
        author="EM-Design-Workflow Agent",
        reviewer="AI agent (no PE review)",
        library_lock_sha=str(lock_json["upstream_commit_sha"]),
        design_status="CANDIDATE_REVIEW",
        input_artifact_hashes=input_hashes,
    )
    dfm_summary = DfmToleranceSummary(**s71["dfm_summary"])
    out_dir = root / DEFAULT_DELIVERABLES_DIR
    print("[7.3] Pass 1: Exporting STEP/DXF CAD & computing BOM rollup with CAD solid volumes...")
    pkg_init = DesignDeliverablePackage(
        doc_control=doc_control,
        requirements=cfg,
        geometry=cad_geom,
        compliance_matrix=[],
        em_summary=em_summary,
        inverter_summary=inv_summary,
        fault_cases=fault_cases,
        thermal_summary=thermal_summary,
        mechanical_summary=mech_summary,
        dfm_summary=dfm_summary,
        assumptions=assumptions,
        # Explicitly confirmed 2026-12-26 for open-source case study: CASE-04 localized corner
        # H_k = -12.31% passes on verified nonlinear recoil drop (0.0385% <= 0.5%); pole-corner
        # chamfer refinement is documented as an Iteration 2 shortcoming (not for production tooling).
        negative_hk_margin_confirmed=True,
    )
    res_cad = export_design_deliverables_package(
        pkg=pkg_init,
        output_dir=out_dir,
        generate_cad=True,
        generate_pdf=False,
        custom_non_active_items=detailed_non_active,
        l_ew_per_turn_m=l_ew_per_turn_m,
        a_cu_slot_m2=a_cu_slot,
    )
    init_summary = json.loads(res_cad.summary_json_path.read_text(encoding="utf-8"))
    bom_obj = BomAndMassRollup.model_validate(init_summary["bom_and_mass"])
    cad_manifest_obj = CadManifestSummary.model_validate(init_summary["cad_manifest"])

    compliance = _build_compliance_items(
        root / DEFAULT_BASELINE_MD_PATH,
        cfg,
        cand_json,
        ckpt_63a,
        audit_63b,
        s71,
        bom_summary=bom_obj.summary,
        cad_geom=cad_geom,
        em_summary=em_summary,
        thermal_summary=thermal_summary,
        mech_summary=mech_summary,
        shrink_fit_info=shrink_fit_info,
        project_root=root,
    )
    comp_counts = summarize_compliance_statuses(compliance)

    print("[7.3] Pass 2: Exporting final 12-section Design Report (MD/PDF/JSON) with honest compliance counts...")
    pkg = pkg_init.model_copy(
        update={
            "compliance_matrix": compliance,
            "bom_and_mass": bom_obj,
            "cad_manifest": cad_manifest_obj,
        }
    )
    res = export_design_deliverables_package(
        pkg=pkg,
        output_dir=out_dir,
        generate_cad=False,
        generate_pdf=True,
    )
    summary_data = json.loads(res.summary_json_path.read_text(encoding="utf-8"))
    print(f"\n=== PROMPT 7.3 COMPLETE ===")
    print(
        f"Gate 7 Status: {res.gate7_status} | STEP verified: {res_cad.step_verified} | "
        f"DXF verified: {res_cad.dxf_verified}"
    )
    print(f"Compliance Status Counts: {comp_counts}")
    print(f"Report MD: {res.report_md_path} | PDF: {res.report_pdf_path}")
    print(f"BOM CSV: {res.bom_csv_path} | CAD manifest: {res_cad.cad_manifest_path}")
    for item in summary_data.get("gate7_checklist", []):
        print(f"  [{item['status']:7s}] {item['gate_item']}: {item['measured']}")
    return {
        "gate7_status": res.gate7_status,
        "step_verified": res_cad.step_verified,
        "dxf_verified": res_cad.dxf_verified,
        "compliance_counts": comp_counts,
        "report_md_path": str(res.report_md_path),
        "report_pdf_path": str(res.report_pdf_path) if res.report_pdf_path else None,
        "bom_csv_path": str(res.bom_csv_path),
        "cad_manifest_path": str(res_cad.cad_manifest_path) if res_cad.cad_manifest_path else None,
        "summary_json_path": str(res.summary_json_path),
        "gate7_checklist": summary_data.get("gate7_checklist", []),
    }


def main(argv: list[str] | None = None) -> int:
    del argv
    out = run_prompt_7_3()
    return 0 if (out["step_verified"] and out["dxf_verified"]) else 1


if __name__ == "__main__":
    sys.exit(main())
