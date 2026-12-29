"""Tests for scripts/status.py (H1 22-prompt ordering, H2 optional brief, H6a/b, H8 smoke hint)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

SCAFFOLD_ROOT = Path(__file__).resolve().parent.parent
if str(SCAFFOLD_ROOT) not in sys.path:
    sys.path.insert(0, str(SCAFFOLD_ROOT))

from scripts import status as st  # noqa: E402
from src.reference_utils import DEFAULT_REFERENCES_MANIFEST_HEADER, ensure_reference_subdirs  # noqa: E402


def _seed_project(tmp_path: Path, name: str = "proj") -> Path:
    proj = tmp_path / name
    ensure_reference_subdirs(proj)
    (proj / "docs" / "references" / "references_links.yaml").write_text(
        DEFAULT_REFERENCES_MANIFEST_HEADER + "[]\n", encoding="utf-8"
    )
    (proj / "docs" / "mission_brief.md").write_text(
        "# Mission Brief\n"
        "- **Application & Duty Class:** <e.g., EV axle>\n"
        "- **Optional Notes / Special Constraints:** none *(optional — e.g., NVH)*\n",
        encoding="utf-8",
    )
    (proj / "docs" / "Baseline_Requirements_Master.md").write_text(
        "# Baseline\n\n**Document Status:** `Baseline v1 (Draft — Stage 1)`\n\n"
        "## 4. Regulatory Compliance Matrix (Stage 1)\n"
        "| Constraint ID | Domain | Limit | Exc | Citation |\n| :--- | :--- | :--- | :--- | :--- |\n"
        "| `REG-01` | | | | |\n\n"
        "## 5. Locked Materials\n[Reserved]\n\n"
        "## 6. Worst-Case Fault\n[Reserved for Stage 3]\n\n"
        "## 7. Design Freeze Summary\n[Reserved]\n",
        encoding="utf-8",
    )
    (proj / "docs" / "DECISION_GATES.md").write_text(
        "## Gate 1 — Freeze\n"
        "- [ ] `[auto]` Repo bootstrapped.\n"
        "- [ ] `[human]` Review regulatory compliance matrix.\n\n"
        "## Gate 2 — Materials\n"
        "- [ ] `[human]` Confirm digitized curve coverage.\n\n"
        "## Gate 3 — Contract\n"
        "- [ ] `[human]` Confirm sweep variables.\n",
        encoding="utf-8",
    )
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "selected_materials": [],
                "selected_standards": [],
                "files": [],
                "link_only_pdfs": [],
            }
        ),
        encoding="utf-8",
    )
    cfg_dir = proj / "config"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    (cfg_dir / "design_requirements.example.json").write_text(
        (SCAFFOLD_ROOT / "config" / "design_requirements.example.json").read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    return proj


def _write_customized_frozen_config(
    proj: Path,
    *,
    status_val: str = "FROZEN_BASE",
    stator_cid: str | None = "vac_vacodur_49",
    max_od_m: float = 0.240,
) -> None:
    cfg = json.loads((SCAFFOLD_ROOT / "config" / "design_requirements.example.json").read_text(encoding="utf-8"))
    cfg["project_metadata"]["project_name"] = "Custom_EV_PMSM"
    cfg["project_metadata"]["version"] = "2.0.0"
    cfg["project_metadata"]["status"] = status_val
    cfg["project_metadata"]["timestamp_utc"] = "2026-12-23T12:00:00Z"
    cfg["machine_topology"]["rotor_type"] = "ipm_v"
    cfg["machine_topology"]["winding_type"] = "fractional_slot_concentrated"
    cfg["regulatory_envelope"]["max_outer_diameter_m"] = max_od_m
    cfg["regulatory_envelope"]["stator_housing_radial_thickness_m"] = 0.012
    cfg["regulatory_envelope"]["max_axial_length_m"] = 0.310
    cfg["regulatory_envelope"]["max_active_mass_kg"] = 24.0
    cfg["regulatory_envelope"]["base_speed_rpm"] = 5500.0
    cfg["regulatory_envelope"]["max_operating_speed_rpm"] = 18000.0
    cfg["regulatory_envelope"]["overspeed_factor"] = 1.25
    cfg["regulatory_envelope"]["t_ambient_min_c"] = -40.0
    cfg["regulatory_envelope"]["mechanical_airgap_min_m"] = 0.0008
    cfg["regulatory_envelope"]["non_active_axial_allowance_m"] = 0.055
    cfg["regulatory_envelope"]["operating_altitude_m"] = 2000.0
    cfg["regulatory_envelope"]["banned_materials"] = ["beryllium", "cadmium"]
    cfg["duty_cycle_and_objectives"]["continuous_active_power_w"] = 150000.0
    cfg["duty_cycle_and_objectives"]["peak_regen_power_w"] = 280000.0
    cfg["duty_cycle_and_objectives"]["peak_pulse_duration_s"] = 15.0
    cfg["duty_cycle_and_objectives"]["mass_equivalence_kg_per_kw_loss"] = 0.8
    cfg["duty_cycle_and_objectives"]["housing_mass_overhead_ratio"] = 0.5
    cfg["duty_cycle_and_objectives"]["operating_points"] = [
        {"point_id": "OP1_CITY", "speed_rpm": 5000.0, "torque_nm": 250.0, "weight": 0.5, "mode": "drive"},
        {"point_id": "OP2_HWY", "speed_rpm": 12000.0, "torque_nm": 90.0, "weight": 0.35, "mode": "drive"},
        {"point_id": "OP3_BRK", "speed_rpm": 10000.0, "torque_nm": -150.0, "weight": 0.15, "mode": "regen"},
    ]
    cfg["electrical_operating_limits"]["v_dc_bus_nominal_v"] = 700.0
    cfg["electrical_operating_limits"]["v_dc_bus_min_v"] = 560.0
    cfg["electrical_operating_limits"]["v_dc_bus_max_v"] = 850.0
    cfg["electrical_operating_limits"]["i_phase_max_arms"] = 580.0
    cfg["electrical_operating_limits"]["i_phase_cont_arms"] = 300.0
    cfg["electrical_operating_limits"]["f_switching_pwm_hz"] = 20000.0
    cfg["electrical_operating_limits"]["pdiv_min_v_pk"] = 2200.0
    cfg["electrical_operating_limits"]["peak_active_power_w"] = 300000.0
    cfg["stator_steel"]["catalog_id"] = stator_cid
    cfg["permanent_magnet"]["catalog_id"] = None
    cfg["rotor_sleeve"] = None
    cfg["open_parameters_for_sweep"] = []
    cfg["winding_and_cooling"]["stator_bore_sleeve_thickness_m"] = 0.0
    cfg["winding_and_cooling"]["coolant_inlet_temp_c"] = 55.0
    cfg["winding_and_cooling"]["max_winding_hotspot_c"] = 180.0
    cfg["winding_and_cooling"]["max_current_density_a_m2"] = 18000000.0
    cfg["demagnetization_fault_cases"][0].update({"i_d_pk_a": -250.0, "i_q_pk_a": 700.0})
    cfg["demagnetization_fault_cases"][1].update({"i_d_pk_a": -300.0, "i_q_pk_a": -680.0})
    cfg["demagnetization_fault_cases"][2].update({"i_d_pk_a": -800.0, "i_q_pk_a": 0.0})
    cfg["demagnetization_fault_cases"][7].update({"i_d_pk_a": -550.0, "i_q_pk_a": 500.0})

    cfg_dir = proj / "config"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    (cfg_dir / "design_requirements.json").write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")


def test_fresh_project_reports_stage_1_prompt_1_1(tmp_path: Path) -> None:
    proj = _seed_project(tmp_path, "fresh")
    report = st.collect_status(proj)
    text = st.format_status(report)
    assert text.startswith("Stage 1 – next: Prompt 1.1 (docs/workflow/prompts/1.1_mission_discovery.md)")
    assert report["blockers"] == []


def test_optional_line_placeholder_does_not_block_mission_brief(tmp_path: Path) -> None:
    """H2: Unfilled Optional line placeholder keeps mission_filled True once required lines are filled."""
    proj = _seed_project(tmp_path, "opt_brief")
    (proj / "docs" / "mission_brief.md").write_text(
        "# Mission Brief\n"
        "- **Application & Duty Class:** EV axle traction\n"
        "- **Power / Torque / Speed Class:** 150 kW cont / 300 kW peak\n"
        "- **Optional Notes / Special Constraints:** `<e.g., banned materials>`\n",
        encoding="utf-8",
    )
    report = st.collect_status(proj)
    assert report["checks"]["mission_brief_filled"] is True


def test_blockers_inbox_example_config_similarity_and_lock_mismatch(tmp_path: Path) -> None:
    """H6a: Example copy with ONLY status flipped to FROZEN_BASE triggers a Gate 3 blocker."""
    proj = _seed_project(tmp_path, "blocked")
    inbox_pdf = proj / "docs" / "references" / "inbox" / "drop.pdf"
    inbox_pdf.write_bytes(b"%PDF-1.4\n%x\n")

    ex = json.loads((SCAFFOLD_ROOT / "config" / "design_requirements.example.json").read_text(encoding="utf-8"))
    ex["project_metadata"]["status"] = "FROZEN_BASE"
    (proj / "config" / "design_requirements.json").write_text(json.dumps(ex, indent=2), encoding="utf-8")

    report = st.collect_status(proj)
    joined = "\n".join(report["blockers"])
    assert "docs/references/inbox/" in joined
    assert "identical to design_requirements.example.json" in joined
    assert "vac_vacodur_49" in joined
    assert report["suggested_commit"] is None


def test_plausibility_warning_shows_warn_and_holds_gate3_commit(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """H6b: Open plausibility warnings show [WARN] on design_requirements.json and hold Gate 3 commit."""
    proj = _seed_project(tmp_path, "warn_hold")
    (proj / "docs" / "mission_brief.md").write_text(
        "# Mission Brief\n- **Application & Duty Class:** EV axle\n", encoding="utf-8"
    )
    baseline = proj / "docs" / "Baseline_Requirements_Master.md"
    baseline.write_text(
        baseline.read_text(encoding="utf-8").replace(
            "Baseline v1 (Draft — Stage 1)", "Baseline v2 (Stage 2 Locked)"
        ),
        encoding="utf-8",
    )
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "selected_materials": ["vac_vacodur_49"],
                "selected_standards": [],
                "files": [],
                "link_only_pdfs": [],
            }
        ),
        encoding="utf-8",
    )
    for pid in ("1.1", "1.2", "1.3", "2.1", "2.2", "2.3", "3.1", "3.2"):
        st.record_prompt_completion(proj, pid)

    _write_customized_frozen_config(proj, max_od_m=220.0)
    report = st.collect_status(proj)
    text = st.format_status(report)
    assert "[WARN] design_requirements.json" in text
    assert report["gate_auto_passed"][3] is False
    assert report["suggested_gate"] == 2
    # J2: held Gate 3 MUST stop next-prompt walk at Stage 3 (never jump to Stage 4!)
    assert report["stage"] == 3
    assert report["held_gate"] == 3
    assert report["next_prompt_id"] is None
    assert "Stage 3 – Gate 3 held" in text
    assert "Gate 3 held:" in text
    assert report["suggested_commit"] is not None


def test_unrecorded_earlier_prompt_and_pending_upstream_updates(tmp_path: Path) -> None:
    """J1 repro: later Stage 1 done without recording 1.1 prints hint; J4: reports _upstream/ count."""
    proj = _seed_project(tmp_path, "j1_j4")
    (proj / "docs" / "mission_brief.md").write_text(
        "# Mission Brief\n- **Application & Duty Class:** EV axle\n", encoding="utf-8"
    )
    baseline = proj / "docs" / "Baseline_Requirements_Master.md"
    baseline.write_text(
        baseline.read_text(encoding="utf-8")
        .replace("Baseline v1 (Draft — Stage 1)", "Baseline v1 (Stage 1 Complete)")
        .replace("| `REG-01` | | | | |", "| `REG-01` | Mass | <= 18 kg | none | Reg p.1 |"),
        encoding="utf-8",
    )
    up_dir = proj / "docs" / "workflow" / "_upstream" / "prompts"
    up_dir.mkdir(parents=True, exist_ok=True)
    (up_dir / "1.2_compliance_matrix.md").write_text("# v2\n", encoding="utf-8")

    rep1 = st.collect_status(proj)
    txt1 = st.format_status(rep1)
    assert rep1["stage"] == 1 and rep1["next_prompt_id"] == "1.1"
    assert "Prompt 1.1 not recorded – if you ran it: python3 scripts/status.py --complete 1.1" in txt1
    assert "1 upstream prompt update pending review" in txt1
    assert (
        "take upstream: mv docs/workflow/_upstream/prompts/1.2_compliance_matrix.md "
        "docs/workflow/prompts/1.2_compliance_matrix.md"
    ) in txt1
    assert "keep your version: merge what you want, then delete the _upstream copy" in txt1

    (up_dir / "2.2_material_topology_brief.md").write_text("# v2\n", encoding="utf-8")
    txt2 = st.format_status(st.collect_status(proj))
    assert "2 upstream prompt updates pending review" in txt2
    assert (
        "take upstream: mv docs/workflow/_upstream/prompts/2.2_material_topology_brief.md "
        "docs/workflow/prompts/2.2_material_topology_brief.md"
    ) in txt2


def test_walk_all_22_prompts_exactly_once_in_order(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """H1/H8: Walking through project milestones suggests all 22 prompts exactly once in exact order."""
    proj = _seed_project(tmp_path, "walk22")
    monkeypatch.setattr(
        st,
        "_check_smoke_status",
        lambda root, run_smoke=False: {
            "has_gmsh": True,
            "has_meshio": True,
            "has_getdp": True,
            "fea_tools_available": True,
            "smoke_test_present": True,
            "status": "passed" if (root / "docs" / "workflow" / "smoke_status.json").is_file() else "not_run",
        },
    )

    expected_order = [pid for pid, _ in st.PROMPT_ORDER]
    assert len(expected_order) == 22
    seen: list[str] = []

    def _step() -> dict:
        rep = st.collect_status(proj)
        assert rep["next_prompt_id"] is not None
        seen.append(rep["next_prompt_id"])
        return rep

    baseline = proj / "docs" / "Baseline_Requirements_Master.md"

    # 1.1
    _step()
    (proj / "docs" / "mission_brief.md").write_text(
        "# Mission Brief\n- **Application & Duty Class:** EV axle\n", encoding="utf-8"
    )
    st.record_prompt_completion(proj, "1.1")

    # 1.2
    _step()
    st.record_prompt_completion(proj, "1.2")

    # 1.3
    _step()
    baseline.write_text(
        baseline.read_text(encoding="utf-8").replace(
            "Baseline v1 (Draft — Stage 1)", "Baseline v1 (Stage 1 Complete)"
        ),
        encoding="utf-8",
    )
    r_g1 = st.collect_status(proj)
    assert r_g1["suggested_gate"] == 1
    assert any("regulatory compliance matrix" in item.lower() for item in r_g1["open_human_items"])
    assert "[human] Review regulatory compliance matrix." in st.format_status(r_g1)

    # 2.1
    _step()
    st.record_prompt_completion(proj, "2.1")

    # 2.2
    _step()
    brief = proj / "docs" / "stage_outputs" / "2.2_material_topology_brief.md"
    brief.parent.mkdir(parents=True, exist_ok=True)
    brief.write_text("# Brief\n", encoding="utf-8")

    # 2.3
    _step()
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "selected_materials": ["vac_vacodur_49"],
                "selected_standards": [],
                "files": [],
                "link_only_pdfs": [],
            }
        ),
        encoding="utf-8",
    )
    baseline.write_text(
        baseline.read_text(encoding="utf-8").replace(
            "Baseline v1 (Stage 1 Complete)", "Baseline v2 (Stage 2 Locked)"
        ),
        encoding="utf-8",
    )

    # 3.1
    _step()
    st.record_prompt_completion(proj, "3.1")

    # 3.2
    _step()
    _write_customized_frozen_config(proj)

    # 4.1
    _step()
    st.record_prompt_completion(proj, "4.1")

    # 4.2 — Stage 4 MUST hold while smoke is not_run even with tools present, and mention --run-smoke
    r42 = _step()
    assert r42["stage"] == 4 and r42["next_prompt_id"] == "4.2"
    assert "--run-smoke" in st.format_status(r42)
    marker = proj / "docs" / "workflow" / "smoke_status.json"
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.write_text(json.dumps({"passed": True}), encoding="utf-8")

    # 5.1
    _step()
    st.record_prompt_completion(proj, "5.1")

    # 5.2
    _step()
    (proj / "docs" / "analytical_screening_results.md").write_text("# Sizing\n", encoding="utf-8")

    # 5.2b
    _step()
    st.record_prompt_completion(proj, "5.2b")

    # 5.3 — confirm Gate 6 is NOT suggested while 5.3 is still pending even if Stage 6 files exist!
    (proj / "docs" / "flux_map_lut.csv").write_text("id,iq\n", encoding="utf-8")
    (proj / "docs" / "fea_demag_audit_summary.md").write_text("# Demag\n", encoding="utf-8")
    r53 = _step()
    assert r53["next_prompt_id"] == "5.3"
    assert r53["gate_auto_passed"][6] is False
    assert r53["suggested_gate"] == 4
    (proj / "docs" / "flux_map_lut.csv").unlink()
    (proj / "docs" / "fea_demag_audit_summary.md").unlink()
    (proj / "docs" / "gate5_audit.md").write_text("# Gate 5 Audit\n", encoding="utf-8")

    # 6.1
    _step()
    cv = proj / "src" / "materials" / "curve_validator.py"
    cv.parent.mkdir(parents=True, exist_ok=True)
    cv.write_text("# validator\n", encoding="utf-8")

    # 6.2
    _step()
    mg = proj / "src" / "fea" / "mesh_generator.py"
    mg.parent.mkdir(parents=True, exist_ok=True)
    mg.write_text("# mesh\n", encoding="utf-8")

    # 6.3a
    _step()
    (proj / "docs" / "flux_map_lut.csv").write_text("id,iq\n", encoding="utf-8")

    # 6.3b
    _step()
    (proj / "docs" / "fea_demag_audit_summary.md").write_text("# Demag\n", encoding="utf-8")
    assert st.collect_status(proj)["suggested_gate"] == 6

    # 7.1
    _step()
    (proj / "docs" / "efficiency_map_data.csv").write_text("rpm,nm,eff\n", encoding="utf-8")

    # 7.2
    _step()
    sk = proj / ".agents" / "skills" / "cad-and-deliverables-package" / "SKILL.md"
    sk.parent.mkdir(parents=True, exist_ok=True)
    sk.write_text("# skill\n", encoding="utf-8")

    # 7.3
    _step()
    deliv = proj / "docs" / "deliverables"
    deliv.mkdir(parents=True, exist_ok=True)
    (deliv / "design_report_v1.md").write_text("# Report\n", encoding="utf-8")
    summary_payload = {
        "gate7_checklist": [
            {
                "gate_item": "Regulatory & Homologation Audit",
                "criterion": "All pass",
                "measured": "36 PASS",
                "status": "PASS",
            }
        ],
        "cad_manifest": {
            "step_roundtrip_passed": True,
            "dxf_check_passed": True,
            "assembly_interference_passed": True,
            "interference_pairs": [],
        },
    }
    summary_bytes = json.dumps(summary_payload).encode("utf-8")
    (deliv / "design_package_summary.json").write_bytes(summary_bytes)
    import hashlib
    summary_sha = hashlib.sha256(summary_bytes).hexdigest()
    baseline.write_text(
        baseline.read_text(encoding="utf-8").replace(
            "Baseline v2 (Stage 2 Locked)", "Baseline v3 (Design Freeze)"
        ),
        encoding="utf-8",
    )

    # 7.4
    _step()
    (proj / "docs" / "gate7_audit.md").write_text(
        f"# Final Audit\n| **Summary SHA-256** | `{summary_sha}` |\n", encoding="utf-8"
    )

    final_rep = st.collect_status(proj)
    assert final_rep["next_prompt_id"] is None
    assert final_rep["suggested_gate"] == 7
    assert "all 22 prompts completed" in st.format_status(final_rep)
    assert seen == expected_order


def test_assume_fea_tools_env_var_stubs_tool_detection(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """K1: EMDW_ASSUME_FEA_TOOLS=1 stubs tool availability without fabricating a passing smoke test."""
    proj = _seed_project(tmp_path, "k1_smoke_stub")
    monkeypatch.setattr(st.importlib.util, "find_spec", lambda _name: None)
    monkeypatch.setattr(st.shutil, "which", lambda _name: None)
    monkeypatch.delenv("EMDW_ASSUME_FEA_TOOLS", raising=False)

    res_absent = st._check_smoke_status(proj, run_smoke=False)
    assert res_absent["fea_tools_available"] is False
    assert res_absent["tools_assumed"] is False
    assert res_absent["status"] == "not_run"

    monkeypatch.setenv("EMDW_ASSUME_FEA_TOOLS", "1")
    res_stubbed = st._check_smoke_status(proj, run_smoke=False)
    assert res_stubbed["fea_tools_available"] is True
    assert res_stubbed["tools_assumed"] is True
    assert res_stubbed["status"] == "not_run"

    formatted = st.format_status(st.collect_status(proj))
    assert "tools=assumed (EMDW_ASSUME_FEA_TOOLS=1)" in formatted
    assert "tools=ready" not in formatted

    marker = proj / "docs" / "workflow" / "smoke_status.json"
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.write_text(json.dumps({"passed": True, "status": "passed"}), encoding="utf-8")
    res_passed = st._check_smoke_status(proj, run_smoke=False)
    assert res_passed["fea_tools_available"] is True
    assert res_passed["status"] == "passed"


def _prepare_stage3_project(tmp_path: Path, name: str) -> Path:
    proj = _seed_project(tmp_path, name)
    (proj / "docs" / "mission_brief.md").write_text(
        "# Mission Brief\n- **Application & Duty Class:** EV axle\n", encoding="utf-8"
    )
    baseline = proj / "docs" / "Baseline_Requirements_Master.md"
    baseline.write_text(
        baseline.read_text(encoding="utf-8").replace(
            "Baseline v1 (Draft — Stage 1)", "Baseline v2 (Stage 2 Locked)"
        ),
        encoding="utf-8",
    )
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "selected_materials": ["vac_vacodur_49"],
                "selected_standards": [],
                "files": [],
                "link_only_pdfs": [],
            }
        ),
        encoding="utf-8",
    )
    for pid in ("1.1", "1.2", "1.3", "2.1", "2.2", "2.3", "3.1", "3.2"):
        st.record_prompt_completion(proj, pid)
    return proj


def test_status_blocks_gate3_on_feasibility_error(tmp_path: Path) -> None:
    proj = _prepare_stage3_project(tmp_path, "feas_err")
    _write_customized_frozen_config(proj)
    cfg_path = proj / "config" / "design_requirements.json"
    cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
    # Force P_pk > S_max at v_dc_bus_min_v (560 V, 200 A_rms)
    cfg["electrical_operating_limits"]["i_phase_max_arms"] = 200.0
    cfg["electrical_operating_limits"]["i_phase_cont_arms"] = 150.0
    cfg["demagnetization_fault_cases"][0].update({"i_d_pk_a": 0.0, "i_q_pk_a": 200.0})
    cfg["demagnetization_fault_cases"][1].update({"i_d_pk_a": 0.0, "i_q_pk_a": -200.0})
    cfg["demagnetization_fault_cases"][2].update({"i_d_pk_a": -200.0, "i_q_pk_a": 0.0})
    cfg["demagnetization_fault_cases"][7].update({"i_d_pk_a": 0.0, "i_q_pk_a": 200.0})
    cfg_path.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")

    report = st.collect_status(proj)
    text = st.format_status(report)
    assert report["checks"]["config_feasibility_errors"]
    assert report["gate_auto_passed"][3] is False
    assert report["held_gate"] == 3
    assert "FROZEN_BASE (blocked)" in text
    assert "Gate 3 physics feasibility error" in text


def test_status_surfaces_feasibility_warning_without_holding_gate3(tmp_path: Path) -> None:
    proj = _prepare_stage3_project(tmp_path, "feas_warn")
    _write_customized_frozen_config(proj)
    cfg_path = proj / "config" / "design_requirements.json"
    cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
    # Trigger cooling/J_cu warning without feasibility errors
    cfg["winding_and_cooling"]["cooling_method"] = "water_glycol_jacket"
    cfg["winding_and_cooling"]["max_current_density_a_m2"] = 25_000_000.0
    cfg["winding_and_cooling"]["max_peak_current_density_a_m2"] = 38_000_000.0
    cfg_path.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")

    report = st.collect_status(proj)
    text = st.format_status(report)
    assert report["checks"]["config_feasibility_errors"] == []
    assert any("feasibility.cooling_jcu:" in w for w in report["checks"]["config_feasibility_warnings"])
    assert any("feasibility.cooling_jcu:" in w for w in report["warnings"])
    assert report["gate_auto_passed"][3] is True
    assert "[WARN] design_requirements.json" in text


def test_host_env_check_and_missing_core_package_holds_gate4(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Host environment is populated in status checks; missing core package holds Gate 4."""
    proj = _seed_project(tmp_path, "host_env")
    rep_ok = st.collect_status(proj)
    assert "host_env" in rep_ok["checks"]
    assert rep_ok["checks"]["host_env"]["core_packages_ok"] is True

    monkeypatch.setattr(
        st,
        "_check_host_environment",
        lambda: {
            "platform": "Darwin",
            "machine": "arm64",
            "python_version": "3.12.0",
            "is_macos_arm64": True,
            "core_packages_ok": False,
            "missing_core_packages": ["pydantic"],
            "missing_optional_packages": [],
        },
    )
    for pid in ("1.1", "1.2", "1.3", "2.1", "2.2", "2.3", "3.1", "3.2", "4.1", "4.2"):
        st.record_prompt_completion(proj, pid)
    (proj / "docs" / "mission_brief.md").write_text(
        "# Mission Brief\n- **Application & Duty Class:** EV axle\n", encoding="utf-8"
    )
    baseline = proj / "docs" / "Baseline_Requirements_Master.md"
    baseline.write_text(
        baseline.read_text(encoding="utf-8").replace(
            "Baseline v1 (Draft — Stage 1)", "Baseline v2 (Stage 2 Locked)"
        ),
        encoding="utf-8",
    )
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "selected_materials": ["vac_vacodur_49"],
                "selected_standards": [],
                "files": [],
                "link_only_pdfs": [],
            }
        ),
        encoding="utf-8",
    )
    _write_customized_frozen_config(proj)
    monkeypatch.setattr(
        st,
        "_check_smoke_status",
        lambda root, run_smoke=False: {
            "has_gmsh": True,
            "has_meshio": True,
            "has_getdp": True,
            "fea_tools_available": True,
            "tools_assumed": False,
            "smoke_test_present": True,
            "status": "passed",
        },
    )
    rep_miss = st.collect_status(proj)
    assert rep_miss["gate_auto_passed"][4] is False
    assert rep_miss["held_gate"] == 4
    assert any("core Python package(s) missing" in b for b in rep_miss["blockers"])


def test_locked_curve_coverage_flags_frequency_and_temperature_gaps(tmp_path: Path) -> None:
    """Locked core-loss CSV below f_e,max and demag CSV missing temp extremes emit [FLAG]."""
    import hashlib

    proj = _seed_project(tmp_path, "curve_cov")
    mat_dir = proj / "data" / "materials"
    mat_dir.mkdir(parents=True, exist_ok=True)
    loss_csv = mat_dir / "test_steel_core_loss.csv"
    loss_csv.write_text(
        "thickness_m,b_peak_t,frequency_hz,loss_w_kg\n0.0002,1.5,50,1.5\n0.0002,1.5,400,19.0\n",
        encoding="utf-8",
    )
    bh_csv = mat_dir / "test_steel_bh.csv"
    bh_csv.write_text("h_a_m,b_t\n0,0\n300,1.9\n", encoding="utf-8")
    demag_csv = mat_dir / "test_mag_demag.csv"
    demag_csv.write_text("temp_c,h_a_m,b_t,j_t\n20,0,1.1,1.1\n150,0,0.9,0.9\n", encoding="utf-8")

    stage_out = proj / "docs" / "stage_outputs"
    stage_out.mkdir(parents=True, exist_ok=True)
    (stage_out / "feasibility_screen_gate2.md").write_text(
        "# Gate 2\n\n## Pole-Pair & Core-Loss Frequency Coverage (`f_e,max`)\n"
        "| Pole Pairs `p` | Poles `2p` | `f_e,max` (Hz) |\n"
        "| :---: | :---: | :---: |\n"
        "| 4 | 8 | 1200.0 |\n",
        encoding="utf-8",
    )

    files_meta = [
        {
            "target_path": p.relative_to(proj).as_posix(),
            "sha256": hashlib.sha256(p.read_bytes()).hexdigest(),
            "origin": "csv:test",
        }
        for p in (loss_csv, bh_csv, demag_csv)
    ]
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "selected_materials": ["vac_vacodur_49"],
                "selected_standards": [],
                "files": files_meta,
                "link_only_pdfs": [],
            }
        ),
        encoding="utf-8",
    )
    _write_customized_frozen_config(proj)

    rep = st.collect_status(proj)
    txt = st.format_status(rep)
    assert "Flags requiring human confirmation:" in txt
    assert any("test_steel_core_loss.csv" in f for f in rep["engineering_flags"])
    assert any("test_mag_demag.csv" in f for f in rep["engineering_flags"])


def test_deliverables_summary_cad_manifest_and_envelope_plot_checks(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Gate 7 JSON PENDING saturation holds Gate 7 & emits [FLAG]; failed CAD holds Gate 7; missing PNG warns."""
    proj = _seed_project(tmp_path, "deliv_checks")
    monkeypatch.setattr(
        st,
        "_check_smoke_status",
        lambda root, run_smoke=False: {
            "has_gmsh": True,
            "has_meshio": True,
            "has_getdp": True,
            "fea_tools_available": True,
            "tools_assumed": False,
            "smoke_test_present": True,
            "status": "passed",
        },
    )
    (proj / "docs" / "mission_brief.md").write_text(
        "# Mission Brief\n- **Application & Duty Class:** EV axle\n", encoding="utf-8"
    )
    baseline = proj / "docs" / "Baseline_Requirements_Master.md"
    baseline.write_text(
        baseline.read_text(encoding="utf-8").replace(
            "Baseline v1 (Draft — Stage 1)", "Baseline v3 (Design Freeze)"
        ),
        encoding="utf-8",
    )
    (proj / "library_lock.json").write_text(
        json.dumps(
            {
                "upstream_repo": "EM-Design-Workflow",
                "selected_materials": ["vac_vacodur_49"],
                "selected_standards": [],
                "files": [],
                "link_only_pdfs": [],
            }
        ),
        encoding="utf-8",
    )
    _write_customized_frozen_config(proj)
    (proj / "docs" / "analytical_screening_results.md").write_text("# Sizing\n", encoding="utf-8")
    (proj / "docs" / "flux_map_lut.csv").write_text("id,iq\n", encoding="utf-8")
    (proj / "docs" / "fea_demag_audit_summary.md").write_text("# Demag\n", encoding="utf-8")
    for pid, _ in st.PROMPT_ORDER:
        st.record_prompt_completion(proj, pid)

    deliv = proj / "docs" / "deliverables"
    deliv.mkdir(parents=True, exist_ok=True)
    summary_path = deliv / "design_package_summary.json"
    summary_payload = {
        "gate7_checklist": [
            {
                "gate_item": "Core Magnetic Saturation",
                "criterion": "B <= knee",
                "measured": "B_tooth=2.250 T > 2.150 T (confirm to proceed)",
                "status": "PENDING",
            }
        ],
        "em_summary": {
            "stator_tooth_flux_density_t": 2.25,
            "stator_yoke_flux_density_t": 1.80,
            "peak_torque_nm": 400.0,
            "flux_density_source": "fea",
            "flux_density_operating_point": "peak_torque",
            "flux_density_torque_nm": 400.0,
            "flux_density_current_arms": 320.0,
            "flux_density_speed_rpm": 7000.0,
            "flux_density_magnet_temp_c": 180.0,
            "saturation_exceedance_confirmed": False,
            "cad_vs_fea_parity_passed": True,
            "cad_vs_fea_magnet_angles_verified": True,
        },
        "requirements": {"stator_steel": {"b_saturation_knee_t": 2.15}},
    }
    summary_path.write_text(json.dumps(summary_payload), encoding="utf-8")

    rep_pending = st.collect_status(proj)
    assert rep_pending["held_gate"] == 7
    assert rep_pending["gate_auto_passed"][7] is False
    assert any("magnetic saturation:" in f for f in rep_pending["engineering_flags"])
    assert any("torque_power_speed_analytical.png missing" in w for w in rep_pending["warnings"])
    assert any("torque_power_speed_fea.png missing" in w for w in rep_pending["warnings"])

    summary_payload["gate7_checklist"][0]["status"] = "PASS"
    summary_payload["em_summary"]["saturation_exceedance_confirmed"] = True
    summary_payload["cad_manifest"] = {
        "step_roundtrip_passed": True,
        "dxf_check_passed": True,
        "assembly_interference_passed": True,
        "interference_pairs": [],
    }
    summary_path.write_text(json.dumps(summary_payload), encoding="utf-8")
    rep_pass = st.collect_status(proj)
    assert rep_pass["gate_auto_passed"][7] is True
    assert not any("magnetic saturation:" in f for f in rep_pass["engineering_flags"])

    # Gap 1: analytical or unsourced flux density values below the knee hold Gate 7 in status.py.
    for bad_em in (
        {
            "stator_tooth_flux_density_t": 1.85,
            "stator_yoke_flux_density_t": 1.50,
            "flux_density_source": "analytical",
            "flux_density_operating_point": "peak_torque",
            "flux_density_torque_nm": 400.0,
            "flux_density_current_arms": 320.0,
            "flux_density_speed_rpm": 7000.0,
            "flux_density_magnet_temp_c": 180.0,
            "cad_vs_fea_parity_passed": True,
            "cad_vs_fea_magnet_angles_verified": True,
        },
        {
            "stator_tooth_flux_density_t": 1.85,
            "stator_yoke_flux_density_t": 1.50,
            "cad_vs_fea_parity_passed": True,
            "cad_vs_fea_magnet_angles_verified": True,
        },
    ):
        bad_payload = dict(summary_payload, em_summary=bad_em)
        summary_path.write_text(json.dumps(bad_payload), encoding="utf-8")
        rep_bad = st.collect_status(proj)
        assert rep_bad["gate_auto_passed"][7] is False
        assert any("magnetic saturation provenance" in f for f in rep_bad["engineering_flags"])

    # Restore valid summary before continuing.
    summary_path.write_text(json.dumps(summary_payload), encoding="utf-8")

    # Stale gate7_audit.md SHA holds Gate 7
    audit_path = proj / "docs" / "gate7_audit.md"
    audit_path.write_text(
        "# Gate 7 Audit\n| **Summary SHA-256** | `000000000000deadbeef` |\n", encoding="utf-8"
    )
    rep_stale = st.collect_status(proj)
    assert rep_stale["held_gate"] == 7
    assert any("stale design_package_summary.json" in b for b in rep_stale["blockers"])
    audit_path.unlink()

    # CAD assembly clash holds Gate 7
    summary_payload["cad_manifest"]["assembly_interference_passed"] = False
    summary_payload["cad_manifest"]["interference_pairs"] = [
        {"part_a": "shaft", "part_b": "bearing", "overlap_volume_m3": 1e-6}
    ]
    summary_path.write_text(json.dumps(summary_payload), encoding="utf-8")
    rep_clash = st.collect_status(proj)
    assert rep_clash["held_gate"] == 7
    assert any("interference" in b for b in rep_clash["blockers"])

    # Invalid WAIVER_ACCEPTED on statutory compliance row holds Gate 7
    summary_payload["cad_manifest"]["assembly_interference_passed"] = True
    summary_payload["cad_manifest"]["interference_pairs"] = []
    summary_payload["compliance_matrix"] = [
        {
            "constraint_id": "REG-01",
            "status": "WAIVER_ACCEPTED",
            "source_category": "statutory",
            "waiver": {"approver": "Lead", "date": "2026-12-25", "rationale": "Test"},
        }
    ]
    summary_path.write_text(json.dumps(summary_payload), encoding="utf-8")
    rep_wv = st.collect_status(proj)
    assert rep_wv["held_gate"] == 7
    assert any("INVALID WAIVER_ACCEPTED" in b for b in rep_wv["blockers"])
    summary_payload.pop("compliance_matrix")
    summary_payload.pop("cad_manifest")
    summary_path.write_text(json.dumps(summary_payload), encoding="utf-8")

    cad_dir = deliv / "cad"
    cad_dir.mkdir(parents=True, exist_ok=True)
    (cad_dir / "cad_manifest.json").write_text(
        json.dumps({"step_roundtrip_passed": False, "dxf_check_passed": True}),
        encoding="utf-8",
    )
    rep_cad_fail = st.collect_status(proj)
    assert rep_cad_fail["held_gate"] == 7
    assert rep_cad_fail["gate_auto_passed"][7] is False
    assert any("CAD verification failed" in b for b in rep_cad_fail["blockers"])
