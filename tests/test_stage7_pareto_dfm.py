"""Verification tests for Prompt 7.1 Pareto sweep, efficiency map & DFM tolerance audit."""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import pytest

from src.postproc.design_report import DfmToleranceSummary
from src.postproc.stage7_pareto_dfm import (
    DEFAULT_EFF_MAP_CSV_PATH,
    DEFAULT_EFF_MAP_PNG_PATH,
    DEFAULT_PARETO_PNG_PATH,
    DEFAULT_STAGE71_JSON_PATH,
    DEFAULT_TOLERANCE_MD_PATH,
)

PROJECT_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def s71_data() -> dict:
    p = PROJECT_ROOT / DEFAULT_STAGE71_JSON_PATH
    if not p.is_file():
        pytest.skip("Prompt 7.1 artifacts not yet generated.")
    return json.loads(p.read_text(encoding="utf-8"))


def test_stage71_artifacts_exist() -> None:
    if not (PROJECT_ROOT / DEFAULT_STAGE71_JSON_PATH).is_file():
        pytest.skip("Prompt 7.1 artifacts not yet generated.")
    for rel in (
        DEFAULT_EFF_MAP_CSV_PATH,
        DEFAULT_EFF_MAP_PNG_PATH,
        DEFAULT_PARETO_PNG_PATH,
        DEFAULT_TOLERANCE_MD_PATH,
        DEFAULT_STAGE71_JSON_PATH,
    ):
        p = PROJECT_ROOT / rel
        assert p.is_file() and p.stat().st_size > 1000, f"Missing or empty: {p}"


def test_efficiency_map_physical_invariants(s71_data: dict) -> None:
    csv_path = PROJECT_ROOT / DEFAULT_EFF_MAP_CSV_PATH
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) > 500
    for r in rows:
        eta_m = float(r["eta_motor"])
        eta_s = float(r["eta_system"])
        assert 0.0 < eta_m < 1.0
        assert 0.0 < eta_s < 1.0
        assert eta_s <= eta_m + 1e-12
    assert s71_data["efficiency_map"]["mission_620v"]["all_feasible"] is True
    assert s71_data["efficiency_map"]["mission_820v"]["all_feasible"] is True


def test_pareto_and_dfm_summary_valid(s71_data: dict) -> None:
    w1 = s71_data["pareto"]
    assert w1["evaluations"] >= 1000
    assert w1["feasible_pareto_count"] >= 1
    kf = w1["knee_direct_fea_confirm"]
    assert kf["peak_material_law_audit"]["passed"] is True
    assert kf["lptn_passed"] is True

    w3 = s71_data["dfm_tolerance"]
    assert w3["eccentricity_10pct"]["fea_full360_10pct"]["inverted_triangles"] == 0
    assert w3["eccentricity_10pct"]["fea_full360_10pct"]["material_law_audit"]["passed"] is True
    assert w3["eccentricity_10pct"]["fea_full360_10pct"]["ump_mag_n"] > 0.0
    assert w3["upper_build_factor"]["lptn_passed"] is True

    dfm = DfmToleranceSummary(**s71_data["dfm_summary"])
    assert math.isfinite(dfm.eccentricity_10pct_ump_n) and dfm.eccentricity_10pct_ump_n > 0.0
    assert dfm.pareto_candidate_count == w1["evaluations"]


def test_eccentricity_eggshell_ump_invariants(s71_data: dict) -> None:
    ecc = s71_data["dfm_tolerance"]["eccentricity_10pct"]
    assert "governing_10pct_ump_n" not in ecc

    r0 = ecc["fea_full360_0pct"]
    rp5 = ecc["fea_full360_p5pct"]
    rp10 = ecc["fea_full360_10pct"]
    rm10 = ecc["fea_full360_m10pct"]
    layers = ("rotor_airgap", "moving_band", "stator_airgap")

    # (a) Zero force at zero shift across all air layers
    for ln in layers:
        assert abs(r0["by_air_layer"][ln]["fx_n"]) < 1.0
        assert r0["by_air_layer"][ln]["ump_mag_n"] < 1.0

    # (b) Pull towards narrowed gap (+x shift produces positive Fx, negligible Fy)
    assert rp5["fx_n"] > 0.0
    assert rp10["fx_n"] > 0.0
    assert abs(rp10["fy_n"]) < 0.05 * abs(rp10["fx_n"])

    # (c) Sign flip when shift is reversed (-125 um vs +125 um)
    assert rm10["fx_n"] < 0.0
    assert abs(rp10["fx_n"] + rm10["fx_n"]) / abs(rp10["fx_n"]) < 0.02

    # (d) Near-linear scaling at small shifts (+125 um vs +62.5 um)
    lin_ratio = rp10["fx_n"] / rp5["fx_n"]
    assert 1.90 <= lin_ratio <= 2.10

    # (e) Agreement across at least two (all three) air layers
    for run in (rp5, rp10, rm10):
        fxs = [abs(run["by_air_layer"][ln]["fx_n"]) for ln in layers]
        spread_pct = (max(fxs) - min(fxs)) / (sum(fxs) / len(fxs)) * 100.0
        assert spread_pct < 2.0

    # FEA and analytical reported separately (no max(FEA, analytical) substitution)
    assert ecc["fea_ump_10pct_mag_n"] > 0.0
    assert ecc["analytical_ump_10pct_n"] > 0.0
    expected_ratio = ecc["fea_ump_10pct_mag_n"] / ecc["analytical_ump_10pct_n"]
    assert math.isclose(ecc["fea_to_analytical_ratio_10pct"], expected_ratio, rel_tol=1e-6)
    assert ecc["fea_vs_analytical_discrepancy_flagged"] is False
    assert math.isclose(s71_data["dfm_summary"]["eccentricity_10pct_ump_n"], ecc["fea_ump_10pct_mag_n"], abs_tol=0.05)
    assert ecc["verification_checks"]["all_passed"] is True
    # Regression guard against legacy concentric-ring MST bug (~488 N)
    assert 60.0 < rp10["fx_n"] < 100.0
