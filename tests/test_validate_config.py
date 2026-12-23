"""Tests for scripts/validate_config.py (G5 JSON-path reporting & status/plausibility guards)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

SCAFFOLD_ROOT = Path(__file__).resolve().parent.parent
if str(SCAFFOLD_ROOT) not in sys.path:
    sys.path.insert(0, str(SCAFFOLD_ROOT))

from scripts import validate_config as vc  # noqa: E402

EXAMPLE_CFG = SCAFFOLD_ROOT / "config" / "design_requirements.example.json"
SCHEMA_CFG = (
    SCAFFOLD_ROOT / "config" / "design_requirements.schema.json"
    if (SCAFFOLD_ROOT / "config" / "design_requirements.schema.json").is_file()
    else SCAFFOLD_ROOT.parent / "design_requirements.schema.json"
)


def test_validate_config_rejects_example_status_and_allows_draft(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    cfg_path = tmp_path / "design_requirements.json"
    cfg_path.write_text(EXAMPLE_CFG.read_text(encoding="utf-8"), encoding="utf-8")

    rc_strict = vc.main([str(cfg_path), "--schema", str(SCHEMA_CFG)])
    err = capsys.readouterr().err
    assert rc_strict == 1
    assert "project_metadata.status" in err
    assert "EXAMPLE" in err

    rc_draft = vc.main([str(cfg_path), "--schema", str(SCHEMA_CFG), "--allow-draft"])
    out = capsys.readouterr().out
    assert rc_draft == 0
    assert "PASSED" in out


def test_validate_config_reports_paths_and_plausibility_warnings(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    raw = json.loads(EXAMPLE_CFG.read_text(encoding="utf-8"))
    raw["project_metadata"]["status"] = "FROZEN_BASE"
    raw["regulatory_envelope"]["max_outer_diameter_m"] = 220.0
    raw["regulatory_envelope"]["mechanical_airgap_min_m"] = 1.0
    raw["permanent_magnet"]["coercivity_hcj_20c_a_m"] = 1800.0
    raw["permanent_magnet"]["coercivity_hcj_tmax_a_m"] = 990.0
    raw["permanent_magnet"]["knee_field_hk_tmax_a_m"] = 820.0
    raw["regulatory_envelope"]["base_speed_rpm"] = 7.0
    cfg_path = tmp_path / "design_requirements.json"
    cfg_path.write_text(json.dumps(raw, indent=2), encoding="utf-8")

    # H6a: flipped-status example copy MUST fail example-similarity guard when --example is passed
    rc_sim = vc.main([str(cfg_path), "--schema", str(SCHEMA_CFG), "--example", str(EXAMPLE_CFG)])
    err_sim = capsys.readouterr().err
    assert rc_sim == 1
    assert "identical to design_requirements.example.json" in err_sim

    # Passing a nonexistent --example path isolates plausibility-warning verification
    rc = vc.main([str(cfg_path), "--schema", str(SCHEMA_CFG), "--example", str(tmp_path / "no_ex.json")])
    out = capsys.readouterr().out
    assert rc == 0
    assert "[WARN] regulatory_envelope.max_outer_diameter_m:" in out
    assert "0.22 m" in out
    assert "[WARN] regulatory_envelope.mechanical_airgap_min_m:" in out
    assert "[WARN] permanent_magnet.coercivity_hcj_20c_a_m:" in out
    assert "[WARN] regulatory_envelope.base_speed_rpm:" in out

    # H6c: Unknown typo key & schema violation are deduplicated with difflib suggestion
    raw["winding_and_cooling"]["coolant_typ"] = "water"
    raw["electrical_operating_limits"]["inverter_modulation_index_max"] = 1.5
    cfg_path.write_text(json.dumps(raw, indent=2), encoding="utf-8")
    rc_bad = vc.main([str(cfg_path), "--schema", str(SCHEMA_CFG), "--example", str(tmp_path / "no_ex.json")])
    err = capsys.readouterr().err
    assert rc_bad == 1
    assert "Traceback" not in err
    assert "did you mean: coolant_type" in err
    assert err.count("winding_and_cooling.coolant_typ:") == 1
    assert err.count("electrical_operating_limits.inverter_modulation_index_max:") == 1

    # J3: Missing required field is reported once (no duplicate jsonschema 'is a required property')
    del raw["winding_and_cooling"]["coolant_typ"]
    del raw["winding_and_cooling"]["coolant_type"]
    cfg_path.write_text(json.dumps(raw, indent=2), encoding="utf-8")
    rc_miss = vc.main([str(cfg_path), "--schema", str(SCHEMA_CFG), "--example", str(tmp_path / "no_ex.json")])
    err_miss = capsys.readouterr().err
    assert rc_miss == 1
    assert err_miss.count("coolant_type") == 1
    assert "is a required property" not in err_miss


def test_validate_config_gate3_feasibility_errors_and_strict_warnings(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    raw = json.loads(EXAMPLE_CFG.read_text(encoding="utf-8"))
    raw["project_metadata"]["status"] = "FROZEN_BASE"
    raw["machine_topology"]["rotor_type"] = "spm_halbach"
    raw["regulatory_envelope"]["base_speed_rpm"] = 7500.0
    raw["regulatory_envelope"]["max_operating_speed_rpm"] = 22000.0
    raw["electrical_operating_limits"]["num_phases"] = 6
    raw["electrical_operating_limits"]["winding_set_shift_deg"] = 30.0
    raw["electrical_operating_limits"]["v_dc_bus_min_v"] = 620.0
    raw["electrical_operating_limits"]["i_phase_max_arms"] = 340.0
    raw["electrical_operating_limits"]["i_phase_cont_arms"] = 195.0
    raw["electrical_operating_limits"]["peak_active_power_w"] = 366500.0
    raw["duty_cycle_and_objectives"]["operating_points"] = [
        {"point_id": "OP1", "speed_rpm": 7500.0, "torque_nm": 420.0, "weight": 1.0, "mode": "drive"}
    ]
    raw["demagnetization_fault_cases"] = [
        {"case_id": "CASE-01", "current_source": "fixed_vector", "i_d_pk_a": 0.0, "i_q_pk_a": 340.0, "rotor_temp_c": 220.0, "stator_temp_c": 180.0},
        {"case_id": "CASE-02", "current_source": "fixed_vector", "i_d_pk_a": 0.0, "i_q_pk_a": -340.0, "rotor_temp_c": 220.0, "stator_temp_c": 180.0},
        {"case_id": "CASE-03", "current_source": "fixed_vector", "i_d_pk_a": -340.0, "i_q_pk_a": 0.0, "rotor_temp_c": 220.0, "stator_temp_c": 180.0},
        {"case_id": "CASE-04", "current_source": "solve_transient_ode", "i_d_pk_a": None, "i_q_pk_a": None, "rotor_temp_c": 220.0, "stator_temp_c": 180.0},
        {"case_id": "CASE-04_COLD", "current_source": "solve_transient_ode", "i_d_pk_a": None, "i_q_pk_a": None, "rotor_temp_c": -20.0, "stator_temp_c": -20.0},
        {"case_id": "CASE-05", "current_source": "solve_transient_ode", "i_d_pk_a": None, "i_q_pk_a": None, "rotor_temp_c": 220.0, "stator_temp_c": 180.0},
        {"case_id": "CASE-07", "current_source": "solve_transient_ode", "i_d_pk_a": None, "i_q_pk_a": None, "rotor_temp_c": 220.0, "stator_temp_c": 180.0},
    ]
    cfg_path = tmp_path / "pinch.json"
    cfg_path.write_text(json.dumps(raw, indent=2), encoding="utf-8")

    # Default: feasibility warning passes with [WARN]
    rc_warn = vc.main([str(cfg_path), "--schema", str(SCHEMA_CFG), "--example", str(tmp_path / "no_ex.json")])
    out_warn = capsys.readouterr().out
    assert rc_warn == 0
    assert "[WARN] feasibility.dq_envelope:" in out_warn

    # --strict-feasibility promotes warnings to errors
    rc_strict = vc.main(
        [str(cfg_path), "--schema", str(SCHEMA_CFG), "--example", str(tmp_path / "no_ex.json"), "--strict-feasibility"]
    )
    err_strict = capsys.readouterr().err
    assert rc_strict == 1
    assert "feasibility.dq_envelope:" in err_strict

    # Hard feasibility error (P_pk > S_max) fails even without --strict-feasibility
    raw["electrical_operating_limits"]["i_phase_max_arms"] = 200.0
    raw["electrical_operating_limits"]["i_phase_cont_arms"] = 150.0
    raw["demagnetization_fault_cases"][0]["i_q_pk_a"] = 200.0
    raw["demagnetization_fault_cases"][1]["i_q_pk_a"] = -200.0
    raw["demagnetization_fault_cases"][2]["i_d_pk_a"] = -200.0
    raw["duty_cycle_and_objectives"]["operating_points"] = [
        {"point_id": "OP1", "speed_rpm": 7500.0, "torque_nm": 200.0, "weight": 1.0, "mode": "drive"}
    ]
    cfg_path.write_text(json.dumps(raw, indent=2), encoding="utf-8")
    rc_err = vc.main([str(cfg_path), "--schema", str(SCHEMA_CFG), "--example", str(tmp_path / "no_ex.json")])
    err_out = capsys.readouterr().err
    assert rc_err == 1
    assert "feasibility.apparent_power:" in err_out
