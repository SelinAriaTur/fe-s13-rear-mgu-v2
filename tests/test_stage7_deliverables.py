"""Verification tests for Prompt 7.3 CAD, BOM, recommendations & Design Report deliverables."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from src.config_loader import load_design_requirements
from src.fea.mesh_generator import DEFAULT_CANDIDATE_PATH, DEFAULT_CONFIG_PATH
from src.fea.solver_runner import DEFAULT_CHECKPOINT_JSON_PATH
from src.postproc.bom_and_mass import MassBudgetSummary
from src.postproc.build_stage7_deliverables import (
    DEFAULT_BASELINE_MD_PATH,
    DEFAULT_DELIVERABLES_DIR,
    _build_compliance_items,
)
from src.postproc.design_report import (
    ElectromagneticSummary,
    summarize_compliance_statuses,
)
from src.postproc.results_analyzer import DEFAULT_RESULTS_JSON_PATH as DEFAULT_63B_JSON_PATH
from src.postproc.stage7_pareto_dfm import DEFAULT_STAGE71_JSON_PATH
from src.cad.geometry_model import build_cad_geometry_from_config

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DELIV_DIR = PROJECT_ROOT / DEFAULT_DELIVERABLES_DIR


def _load_compliance_inputs() -> dict:
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    cand_json = json.loads((PROJECT_ROOT / DEFAULT_CANDIDATE_PATH).read_text(encoding="utf-8"))
    ckpt_63a = json.loads((PROJECT_ROOT / DEFAULT_CHECKPOINT_JSON_PATH).read_text(encoding="utf-8"))
    audit_63b = json.loads((PROJECT_ROOT / DEFAULT_63B_JSON_PATH).read_text(encoding="utf-8"))
    s71 = json.loads((PROJECT_ROOT / DEFAULT_STAGE71_JSON_PATH).read_text(encoding="utf-8"))
    summary = json.loads((DELIV_DIR / "design_package_summary.json").read_text(encoding="utf-8"))
    g = cand_json["geom"]
    r_ro = 0.5 * float(g["airgap_diameter_m"]) - float(g["mechanical_airgap_m"])
    r_ri = r_ro - float(g["rotor_sleeve_thickness_m"]) - float(g["magnet_thickness_m"]) - float(g["rotor_hub_thickness_m"])
    cad_geom = build_cad_geometry_from_config(
        cfg=cfg,
        pole_pairs=int(g["pole_pairs"]),
        num_slots=int(g["num_slots"]),
        stator_outer_diameter_m=float(g["stator_outer_diameter_m"]),
        stator_inner_diameter_m=float(g["airgap_diameter_m"]),
        rotor_outer_diameter_m=2.0 * r_ro,
        rotor_inner_diameter_m=2.0 * r_ri,
        active_stack_length_m=float(g["stack_length_m"]),
        slot_opening_m=float(g["slot_opening_m"]),
        tooth_tip_height_m=0.0012,
        slot_depth_m=float(g["slot_height_m"]),
        tooth_width_m=float(g["tooth_width_m"]),
        magnet_thickness_m=float(g["magnet_thickness_m"]),
        magnet_pole_arc_ratio=1.0,
        halbach_segments_per_pole=2,
        sleeve_thickness_m=float(g["rotor_sleeve_thickness_m"]),
        shaft_outer_diameter_m=float(g["shaft_outer_diameter_m"]),
    )
    bom_summary = MassBudgetSummary.model_validate(summary["bom_and_mass"]["summary"])
    em_summary = ElectromagneticSummary.model_validate(summary["em_summary"])
    return {
        "cfg": cfg,
        "cand_json": cand_json,
        "ckpt_63a": ckpt_63a,
        "audit_63b": audit_63b,
        "s71": s71,
        "bom_summary": bom_summary,
        "cad_geom": cad_geom,
        "em_summary": em_summary,
    }


def test_stage73_deliverables_exist_and_verified() -> None:
    summary_p = DELIV_DIR / "design_package_summary.json"
    if not summary_p.is_file():
        pytest.skip("Prompt 7.3 deliverables not yet generated.")

    for rel in (
        "design_report_v1.md",
        "design_package_summary.json",
        "bom_and_mass_rollup.csv",
        "cad/cad_manifest.json",
        "cad/step/motor_assembly.step",
        "cad/dxf/motor_cross_section_2d.dxf",
    ):
        p = DELIV_DIR / rel
        assert p.is_file() and p.stat().st_size > 500, f"Missing or empty: {p}"

    summary = json.loads(summary_p.read_text(encoding="utf-8"))
    cm = summary["cad_manifest"]
    assert cm["step_roundtrip_passed"] is True
    assert cm["dxf_check_passed"] is True
    assert summary["em_summary"]["core_loss_fit_status"] == "PASS"
    assert summary["mechanical_summary"]["transient_torsional_sf"] >= 1.25
    assert summary["thermal_summary"]["fea_to_lptn_closed"] is True
    active_em_nom = summary["bom_and_mass"]["summary"]["active_em_rss_kg"]["nom_kg"]
    active_plus_insul_nom = summary["bom_and_mass"]["summary"]["active_plus_insulation_rss_kg"]["nom_kg"]
    assert 0.0 < active_em_nom <= 24.0
    assert 0.0 < active_plus_insul_nom <= 24.0

    cm_rows = {row["constraint_id"]: row for row in summary["compliance_matrix"]}
    assert len(cm_rows) == 36
    assert "VACOFLUX 48" in cm_rows["REG-18"]["achieved_value"]
    assert "RECOMA 35E" in cm_rows["REG-19"]["achieved_value"]
    assert "Ti-6Al-4V" in cm_rows["REG-21"]["achieved_value"]
    expected_band = f"±{summary['bom_and_mass']['summary']['mass_declaration_band_pct']:.2f}%"
    assert expected_band in cm_rows["REG-31"]["achieved_value"]

    for nv_id in ("REG-10", "REG-11", "REG-12", "REG-13", "REG-14", "REG-22", "REG-24", "REG-25", "REG-26", "REG-34", "REG-36"):
        assert cm_rows[nv_id]["status"] == "NOT_VERIFIED", f"{nv_id} must be NOT_VERIFIED"
    for wv_id in ("REG-09", "REG-17"):
        assert cm_rows[wv_id]["status"] == "WAIVER_REQ", f"{wv_id} must be WAIVER_REQ"

    reg_gate = next(it for it in summary["gate7_checklist"] if "Regulatory" in it["gate_item"])
    assert reg_gate["status"] == "FAIL"
    for label in ("PASS", "FAIL", "WAIVER_REQ", "NOT_VERIFIED"):
        assert label in reg_gate["measured"]


def test_compliance_missing_entry_is_not_verified(tmp_path: Path) -> None:
    if not (DELIV_DIR / "design_package_summary.json").is_file():
        pytest.skip("Prompt 7.3 deliverables not yet generated.")
    inp = _load_compliance_inputs()
    syn_md = tmp_path / "baseline_syn.md"
    syn_md.write_text(
        "\n".join([
            "| `REG-01` | Max speed | <= 100,000 rpm | none | test_spec.pdf p. 1 |",
            "| `REG-99` | Unverified future clause | <= 42 units | none | test_spec.pdf p. 99 |",
        ]),
        encoding="utf-8",
    )
    items = _build_compliance_items(
        syn_md,
        inp["cfg"],
        inp["cand_json"],
        inp["ckpt_63a"],
        inp["audit_63b"],
        inp["s71"],
        bom_summary=inp["bom_summary"],
        cad_geom=inp["cad_geom"],
        em_summary=inp["em_summary"],
        project_root=PROJECT_ROOT,
    )
    by_id = {it.constraint_id: it for it in items}
    assert by_id["REG-01"].status == "PASS"
    assert by_id["REG-99"].status == "NOT_VERIFIED"
    counts = summarize_compliance_statuses(items)
    assert counts == {"PASS": 1, "FAIL": 0, "WAIVER_REQ": 0, "NOT_VERIFIED": 1, "total": 2}


def test_compliance_exceeding_limit_never_passes() -> None:
    if not (DELIV_DIR / "design_package_summary.json").is_file():
        pytest.skip("Prompt 7.3 deliverables not yet generated.")
    inp = _load_compliance_inputs()
    bad_cfg = inp["cfg"].model_copy(
        update={
            "regulatory_envelope": inp["cfg"].regulatory_envelope.model_copy(
                update={"max_operating_speed_rpm": 120000.0}
            ),
            "stator_steel": inp["cfg"].stator_steel.model_copy(
                update={"lamination_thickness_m": 2.0e-5}
            ),
        }
    )
    bad_audit = copy.deepcopy(inp["audit_63b"])
    bad_audit["rated_full360"]["power_factor"] = 0.80
    bad_audit["sic_soa"]["soa_passed"] = False
    bad_bom = inp["bom_summary"].model_copy(
        update={"mass_declaration_band_pct": 4.5, "passes_active_mass_nom": False}
    )
    items = _build_compliance_items(
        PROJECT_ROOT / DEFAULT_BASELINE_MD_PATH,
        bad_cfg,
        inp["cand_json"],
        inp["ckpt_63a"],
        bad_audit,
        inp["s71"],
        bom_summary=bad_bom,
        cad_geom=inp["cad_geom"],
        em_summary=inp["em_summary"],
        project_root=PROJECT_ROOT,
    )
    by_id = {it.constraint_id: it for it in items}
    for cid in ("REG-01", "REG-09", "REG-17", "REG-18", "REG-31", "REG-32"):
        assert by_id[cid].status != "PASS", f"{cid} exceeded its limit yet got PASS"
    assert by_id["REG-01"].status == "FAIL"
    assert by_id["REG-17"].status == "FAIL"
    assert by_id["REG-18"].status == "FAIL"
    assert by_id["REG-31"].status == "FAIL"
    assert by_id["REG-32"].status == "FAIL"
    # At max_operating_speed_rpm=120,000, f_sw/f_e_max drops below 12.0 so hard FAIL precedes WAIVER_REQ
    assert by_id["REG-09"].status == "FAIL"
