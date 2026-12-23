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
