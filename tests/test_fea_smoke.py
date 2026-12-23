"""Gate 4 synthetic FEA (Gmsh + GetDP) and pymoo NSGA-II toolchain smoke tests."""

from __future__ import annotations

import importlib.util
import shutil
from pathlib import Path

import pytest

from src.fea.toolchain_smoke import run_gmsh_getdp_smoke_test, run_pymoo_nsga2_smoke_test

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
    assert res.newton_iterations <= 25
    assert res.final_residual < 1e-6
    assert res.moving_band_steps == 3


@pytest.mark.skipif(not _HAS_PYMOO, reason="pymoo not installed")
def test_pymoo_nsga2_smoke() -> None:
    res = run_pymoo_nsga2_smoke_test(pop_size=24, n_gen=15, seed=42)
    assert res.passed is True
    assert res.pareto_count >= 5
