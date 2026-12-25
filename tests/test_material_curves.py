"""Tests for Prompt 6.1 material curve validation and stacking-factor B-H helpers."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from src.config_loader import load_design_requirements
from src.materials.curve_validator import (
    generate_validation_plots,
    load_homogenized_bh_table,
    recover_steel_flux_density,
    resolve_catalog_csvs,
    validate_all_material_curves,
    validate_bh_csv,
    validate_core_loss_csv,
    validate_demag_csv,
    validate_fluid_props_csv,
)
from src.materials.helpers import MU_0, bh_gross_to_steel, bh_steel_to_gross

PROJECT_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = PROJECT_ROOT / "config" / "design_requirements.json"
MAT_DIR = PROJECT_ROOT / "data" / "materials"


def test_validate_all_material_curves_passes_with_lock() -> None:
    summary = validate_all_material_curves(PROJECT_ROOT, config_path=CONFIG_PATH, verify_lock=True)
    assert summary.library_lock_errors == ()
    expected_csvs = sorted(MAT_DIR.glob("*.csv"))
    assert len(summary.results) == len(expected_csvs) and len(summary.results) >= 3
    assert summary.passed, [r for r in summary.results if not r.passed]
    assert summary.active_bh_path is not None and summary.active_bh_path.name == "vac_vacoflux48_bh.csv"
    assert (
        summary.active_core_loss_path is not None
        and summary.active_core_loss_path.name == "vac_vacoflux48_core_loss.csv"
    )
    assert summary.active_demag_path is not None and summary.active_demag_path.name == "arnold_recoma35e_demag.csv"


def test_stacking_factor_bh_homogenization_and_roundtrip() -> None:
    cfg = load_design_requirements(CONFIG_PATH)
    bh_path = resolve_catalog_csvs(PROJECT_ROOT, cfg.stator_steel.catalog_id)["bh"]

    for k_st in (0.85, cfg.stator_steel.stacking_factor_kst, 0.97):
        h_arr, b_steel, b_gross = load_homogenized_bh_table(bh_path, k_st)
        pos = h_arr > 0.0
        # B_gross <= B_steel for all ferromagnetic H > 0 when k_st < 1.0
        assert np.all(b_gross[pos] <= b_steel[pos] + 1e-12)
        assert np.all(b_gross[pos] < b_steel[pos])
        # Never divide B_steel by k_st before feeding into 2D FEA
        assert np.all(b_gross[pos] < (b_steel[pos] / k_st))
        # Strict positive differential permeability for both curves
        assert np.all(np.diff(b_steel) / np.diff(h_arr) > 0.0)
        assert np.all(np.diff(b_gross) / np.diff(h_arr) > 0.0)
        # Exact round-trip recovery
        recovered = recover_steel_flux_density(h_arr, b_gross, k_st)
        assert np.allclose(recovered, b_steel, atol=1e-12, rtol=0.0)
        for h, bs, bg in zip(h_arr, b_steel, b_gross):
            assert bg == pytest.approx(bh_steel_to_gross(float(h), float(bs), k_st), abs=1e-15)
            assert bs == pytest.approx(bh_gross_to_steel(float(h), float(bg), k_st), abs=1e-12)

    # k_st = 1.0 identity
    h_arr, b_steel, b_gross_unit = load_homogenized_bh_table(bh_path, 1.0)
    assert np.allclose(b_gross_unit, b_steel, atol=1e-15)
    assert np.allclose(recover_steel_flux_density(h_arr, b_gross_unit, 1.0), b_steel, atol=1e-15)


def test_all_bh_curves_positive_differential_permeability() -> None:
    bh_files = sorted(MAT_DIR.glob("*_bh.csv"))
    assert len(bh_files) >= 1
    for bh_file in bh_files:
        res, series_list = validate_bh_csv(bh_file, k_st=0.93)
        assert res.passed, f"{bh_file.name}: {res.errors}"
        assert len(series_list) >= 1
        for s in series_list:
            assert s.b_gross_t is not None
            dh = np.diff(s.h_a_m)
            assert np.all(dh > 0.0)
            assert np.all(np.diff(s.b_steel_t) / dh > 0.0)
            assert np.all(np.diff(s.b_gross_t) / dh > 0.0)


def test_demag_curves_and_j_b_consistency() -> None:
    demag_files = sorted(MAT_DIR.glob("*_demag.csv"))
    assert len(demag_files) >= 1
    for demag_file in demag_files:
        res = validate_demag_csv(demag_file)
        assert res.passed, f"{demag_file.name}: {res.errors}"
        assert len(res.groups) >= 5


def test_fluid_props_csv_valid() -> None:
    fluid_csv = MAT_DIR / "dow_dowtherm_sr1_50pct_fluid_props.csv"
    if not fluid_csv.is_file():
        pytest.skip("dow_dowtherm_sr1_50pct_fluid_props.csv not locked (project uses castrol_on_dc15)")
    res = validate_fluid_props_csv(fluid_csv)
    assert res.passed, res.errors
    assert res.row_count == 31


def test_negative_validators_reject_invalid_data(tmp_path: Path) -> None:
    # 1. Non-monotonic B-H (dB/dH <= 0)
    bad_bh = tmp_path / "bad_bh.csv"
    bad_bh.write_text("h_a_m,b_t\n0.0,0.0\n100.0,1.2\n200.0,1.1\n", encoding="utf-8")
    res_bh, _ = validate_bh_csv(bad_bh, k_st=0.93)
    assert not res_bh.passed

    # 2. Negative H or out-of-SI B > 3.5 T
    bad_bh_si = tmp_path / "bad_bh_si.csv"
    bad_bh_si.write_text("h_a_m,b_t\n-10.0,0.0\n100.0,4.0\n", encoding="utf-8")
    res_bh_si, _ = validate_bh_csv(bad_bh_si)
    assert not res_bh_si.passed

    # 3. Core loss thickness in mm instead of m
    bad_cl = tmp_path / "bad_core_loss.csv"
    bad_cl.write_text("thickness_m,b_peak_t,frequency_hz,loss_w_kg\n0.10,1.5,50,1.0\n", encoding="utf-8")
    assert not validate_core_loss_csv(bad_cl).passed

    # 4. Inconsistent B != J + mu_0 * H in demag CSV
    bad_dm = tmp_path / "bad_demag.csv"
    bad_dm.write_text(
        f"temp_c,h_a_m,b_t,j_t\n20,-100000.0,0.9,1.0\n20,0.0,{1.0 + MU_0 * 0.0},1.05\n",
        encoding="utf-8",
    )
    assert not validate_demag_csv(bad_dm).passed

    # 5. Non-positive and nu-inconsistent fluid_props CSV
    bad_fl = tmp_path / "bad_fluid_props.csv"
    bad_fl.write_text(
        "temp_c,density_kg_m3,specific_heat_j_kgk,thermal_conductivity_w_mk,dynamic_viscosity_pa_s,kinematic_viscosity_m2_s\n"
        "20.0,1000.0,3000.0,0.3,-0.01,1.0e-5\n",
        encoding="utf-8",
    )
    assert not validate_fluid_props_csv(bad_fl).passed


def test_generate_validation_plots_creates_png(tmp_path: Path) -> None:
    out = tmp_path / "materials_validation_check.png"
    saved = generate_validation_plots(PROJECT_ROOT, output_path=out, config_path=CONFIG_PATH)
    assert saved == out
    assert out.is_file()
    assert out.stat().st_size > 20_000
    assert out.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
