"""Gate 4 synthetic FEA (Gmsh + GetDP) and pymoo NSGA-II toolchain smoke tests."""

from __future__ import annotations

import importlib.util
import shutil
from pathlib import Path

import pytest

from src.fea.toolchain_smoke import (
    _build_homogenized_nu_table,
    _load_or_synthetic_bh,
    _run_getdp_nu_table_probe,
    run_gmsh_getdp_smoke_test,
    run_pymoo_nsga2_smoke_test,
)

_HAS_FEA = (
    importlib.util.find_spec("gmsh") is not None
    and importlib.util.find_spec("meshio") is not None
    and shutil.which("getdp") is not None
)
_HAS_PYMOO = importlib.util.find_spec("pymoo") is not None


@pytest.mark.skipif(not _HAS_FEA, reason="gmsh, meshio, or getdp binary not installed")
def test_gmsh_getdp_nonlinear_moving_band_smoke(tmp_path: Path) -> None:
    res = run_gmsh_getdp_smoke_test(work_dir=tmp_path, k_st=0.92, n_steps=3)
    assert res.passed is True
    assert res.min_sicn >= 0.45
    assert res.newton_iterations <= 35
    assert res.final_residual < 1e-6
    assert res.moving_band_steps == 3
    assert res.material_law_passed is True
    assert res.table_probe_max_rel_err_pct < 0.1
    assert res.material_law_max_rel_err_pct < 1.0
    assert res.max_b_iron_t >= 1.5


@pytest.mark.skipif(not _HAS_FEA, reason="gmsh, meshio, or getdp binary not installed")
def test_getdp_wrong_table_layout_detected(tmp_path: Path) -> None:
    h_vals, b_steel_vals = _load_or_synthetic_bh(None)
    b2_nu = _build_homogenized_nu_table(h_vals, b_steel_vals, k_st=0.92)
    err_interleaved = _run_getdp_nu_table_probe(tmp_path, b2_nu, use_list_alt=True)
    err_concatenated = _run_getdp_nu_table_probe(tmp_path, b2_nu, use_list_alt=False)
    assert err_interleaved < 0.1
    assert err_concatenated > 50.0


@pytest.mark.skipif(not _HAS_PYMOO, reason="pymoo not installed")
def test_pymoo_nsga2_smoke() -> None:
    res = run_pymoo_nsga2_smoke_test(pop_size=24, n_gen=15, seed=42)
    assert res.passed is True
    assert res.pareto_count >= 5
