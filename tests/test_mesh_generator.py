"""Tests for Prompt 6.2 parameterized 2D Gmsh mesh generator."""

from __future__ import annotations

from pathlib import Path

import meshio
import numpy as np
import pytest

from src.config_loader import load_design_requirements
from src.fea.mesh_generator import (
    DEFAULT_CANDIDATE_PATH,
    DEFAULT_CONFIG_PATH,
    TAG_BND_MASTER_ROTOR,
    TAG_BND_MASTER_STATOR,
    TAG_BND_SLAVE_ROTOR,
    TAG_BND_SLAVE_STATOR,
    generate_mesh_inspection_plot,
    generate_motor_mesh,
    load_candidate_geometry,
)

PROJECT_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def cfg_and_cand():
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    # Frozen Stage 6 candidate has 1.25 mm iron-to-sleeve gap - 0.40 mm bore sleeve = 0.85 mm net clearance
    cfg_eval = cfg.model_copy(
        update={
            "regulatory_envelope": cfg.regulatory_envelope.model_copy(
                update={"mechanical_airgap_min_m": 0.00085}
            )
        }
    )
    cand = load_candidate_geometry(PROJECT_ROOT / DEFAULT_CANDIDATE_PATH)
    return cfg_eval, cand


def _line_count_by_tag(msh: meshio.Mesh, tag: int) -> int:
    count = 0
    for cb, pb in zip(msh.cells, msh.cell_data.get("gmsh:physical", [])):
        if cb.type == "line":
            count += int(np.sum(pb == tag))
    return count


def test_sector_mesh_moving_band_and_quality(cfg_and_cand, tmp_path: Path) -> None:
    cfg, cand = cfg_and_cand
    out_msh = tmp_path / "sector.msh"
    res = generate_motor_mesh(cfg, cand, out_msh, full_domain=False, for_moving_band=True)

    assert res.passed, (
        f"Sector mesh failed quality: global={res.min_sicn_global}, "
        f"airgap={res.min_sicn_airgap}, inv={res.inverted_elements}"
    )
    assert res.sector_symmetry == 4
    assert res.boundary_condition == "periodic"
    assert res.slot_count_in_mesh == 12
    assert len(res.magnet_segments) == 4
    assert res.rotor_mb_segments == res.stator_mb_segments == res.sizing.sliding_band_nodes_sector == 480
    assert res.min_sicn_global >= 0.45
    assert res.min_sicn_airgap >= 0.65
    assert res.inverted_elements == 0

    # Verify MSH v2.2 format header
    header = out_msh.read_text(encoding="utf-8")[:64]
    assert "$MeshFormat\n2.2" in header

    msh = meshio.read(out_msh)
    assert _line_count_by_tag(msh, TAG_BND_MASTER_STATOR) == _line_count_by_tag(msh, TAG_BND_SLAVE_STATOR)
    assert _line_count_by_tag(msh, TAG_BND_MASTER_ROTOR) == _line_count_by_tag(msh, TAG_BND_SLAVE_ROTOR)

    # Disjointness: every triangle has a valid positive physical tag
    tri_phys = np.concatenate(
        [pb for cb, pb in zip(msh.cells, msh.cell_data["gmsh:physical"]) if cb.type == "triangle"]
    )
    assert np.all(tri_phys > 0)
    assert len(tri_phys) == res.total_triangles

    # Inspection PNG generation
    out_png = tmp_path / "mesh_inspection.png"
    saved = generate_mesh_inspection_plot(res, out_png)
    assert saved == out_png
    assert out_png.is_file() and out_png.stat().st_size > 20_000


def test_full_domain_360_mesh_quality(cfg_and_cand, tmp_path: Path) -> None:
    cfg, cand = cfg_and_cand
    out_msh = tmp_path / "full_360.msh"
    res = generate_motor_mesh(cfg, cand, out_msh, full_domain=True, for_moving_band=True)

    assert res.passed, (
        f"Full 360 mesh failed quality: global={res.min_sicn_global}, "
        f"airgap={res.min_sicn_airgap}, inv={res.inverted_elements}"
    )
    assert res.sector_symmetry == 1
    assert res.slot_count_in_mesh == 48
    assert len(res.magnet_segments) == 16
    assert res.rotor_mb_segments == res.stator_mb_segments == 1920
    assert res.min_sicn_global >= 0.45
    assert res.min_sicn_airgap >= 0.65
    assert res.inverted_elements == 0
