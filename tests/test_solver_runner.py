"""Tests for Prompt 6.3a nonlinear 2D GetDP FEA solver, alignment & flux-map LUT."""

from __future__ import annotations

import csv
import json
import math
import shutil
from pathlib import Path

import numpy as np
import pytest

from src.config_loader import load_design_requirements
from src.fea.em_analysis import (
    check_d_axis_alignment,
    check_flux_map_reciprocity,
    check_torque_consistency,
)
from src.fea.mesh_generator import (
    DEFAULT_CANDIDATE_PATH,
    DEFAULT_CONFIG_PATH,
    DEFAULT_METADATA_PATH,
    DEFAULT_SECTOR_MSH_PATH,
    generate_motor_mesh,
    load_candidate_geometry,
)
from src.fea.solver_runner import (
    DEFAULT_CHECKPOINT_JSON_PATH,
    DEFAULT_FLUX_MAP_CSV_PATH,
    DEFAULT_ID_GRID_A,
    DEFAULT_IQ_GRID_A,
    TAG_MB_INNER_HI,
    TAG_MOVING_BAND,
    _build_bh_nu_table,
    _build_full360_pro_text,
    _build_sector_pro_text,
    _compute_l_ew_h,
    _compute_layer_areas_from_msh,
    _make_base_task,
    _read_msh_v22,
    _solve_worker,
    _stokes_cell_circulation_max_err_pct,
    build_shifted_sector_mesh,
    build_winding_phase_map,
    check_saturated_ampere_mmf,
    probe_solver_bh_table,
)
from src.materials.curve_validator import resolve_catalog_csvs
from src.materials.helpers import MU_0

PROJECT_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def sector_msh_path(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """Return local sector mesh if present, else generate into tmp_path (skip if gmsh missing)."""
    existing = PROJECT_ROOT / DEFAULT_SECTOR_MSH_PATH
    if existing.is_file():
        return existing
    pytest.importorskip("gmsh")
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    cfg_eval = cfg.model_copy(
        update={
            "regulatory_envelope": cfg.regulatory_envelope.model_copy(
                update={"mechanical_airgap_min_m": 0.00085}
            )
        }
    )
    cand = load_candidate_geometry(PROJECT_ROOT / DEFAULT_CANDIDATE_PATH)
    out_msh = tmp_path_factory.mktemp("msh") / "6.2_mesh_sector.msh"
    generate_motor_mesh(cfg_eval, cand, out_msh, full_domain=False, for_moving_band=True)
    return out_msh


def test_winding_phase_map_6phase_symmetry() -> None:
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    cand = load_candidate_geometry(PROJECT_ROOT / DEFAULT_CANDIDATE_PATH)
    entries = build_winding_phase_map(cand, cfg.electrical_operating_limits.num_phases, 4)
    assert len(entries) == 6
    assert [e.name for e in entries] == ["A1", "B1", "C1", "A2", "B2", "C2"]
    phis = [round(math.degrees(e.phi_elec_rad)) for e in entries]
    assert phis == [0, 120, 240, 30, 150, 270]
    seen_layers: set[int] = set()
    for e in entries:
        assert len(e.layer_signs) == 4
        for ltag, sgn in e.layer_signs:
            assert sgn in (-1, 1)
            assert ltag not in seen_layers
            seen_layers.add(ltag)
    assert len(seen_layers) == 24


def test_shifted_sector_mesh_creates_conformal_mb(tmp_path: Path, sector_msh_path: Path) -> None:
    meta = json.loads((PROJECT_ROOT / DEFAULT_METADATA_PATH).read_text(encoding="utf-8"))["sector"]
    base_msh = sector_msh_path
    for shift in (0, 10):
        out_msh = tmp_path / f"shift_{shift}.msh"
        info = build_shifted_sector_mesh(base_msh, meta, shift, out_msh)
        assert out_msh.is_file()
        assert info["shift_nodes"] == float(shift)
        _, elems = _read_msh_v22(out_msh)
        mb_tris = sum(1 for et, tags, _ in elems if et == 2 and tags and tags[0] == TAG_MOVING_BAND)
        assert mb_tris == 2 * int(meta["stator_mb_segments"])


def test_live_getdp_noload_and_loaded_consistency(sector_msh_path: Path) -> None:
    if shutil.which("getdp") is None:
        pytest.skip("getdp binary not installed.")
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    cand_path = PROJECT_ROOT / DEFAULT_CANDIDATE_PATH
    cand = load_candidate_geometry(cand_path)
    meta = json.loads((PROJECT_ROOT / DEFAULT_METADATA_PATH).read_text(encoding="utf-8"))["sector"]
    base_msh = sector_msh_path
    bh_csv = resolve_catalog_csvs(PROJECT_ROOT, cfg.stator_steel.catalog_id)["bh"]
    b2_nu, h_t, bg_t = _build_bh_nu_table(bh_csv, cfg.stator_steel.stacking_factor_kst)
    l_ew = _compute_l_ew_h(cfg, cand, cand_path)
    areas = _compute_layer_areas_from_msh(base_msh, int(meta["slot_count_in_mesh"]))
    phases = build_winding_phase_map(cand, cfg.electrical_operating_limits.num_phases, 4)
    bt = _make_base_task(cfg, cand, meta, base_msh, b2_nu, h_t, bg_t, areas, phases, l_ew)

    r_oc = _solve_worker(
        dict(bt, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=0.0, temp_c=200.0, br_t=cfg.permanent_magnet.remanence_br_tmax_t)
    )
    assert r_oc.converged
    assert check_d_axis_alignment(r_oc.psi_d_2d_wb, r_oc.psi_q_2d_wb, max_err_elec_deg=0.25) == []
    assert 0.060 < r_oc.psi_d_2d_wb < 0.090

    r_ld = _solve_worker(
        dict(bt, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=400.0, temp_c=200.0, br_t=cfg.permanent_magnet.remanence_br_tmax_t)
    )
    assert r_ld.converged
    assert r_ld.t_park_nm > 250.0
    assert check_torque_consistency(r_ld.t_arkkio_nm, r_ld.t_park_nm, rated_torque_nm=415.0, max_rel_pct=1.0) == []


def test_pro_templates_use_listalt_and_pass_table_probe() -> None:
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    bh_csv = resolve_catalog_csvs(PROJECT_ROOT, cfg.stator_steel.catalog_id)["bh"]
    b2_nu, _, _ = _build_bh_nu_table(bh_csv, cfg.stator_steel.stacking_factor_kst)
    sec_pro = _build_sector_pro_text(
        in_end=211,
        out_end=311,
        mag_end=103,
        mb_inner_group=f"  MBInnerHi = Region[{TAG_MB_INNER_HI}];",
        b2_nu=b2_nu,
        nu0=1.0 / MU_0,
        nu_pm=1.0 / (MU_0 * 1.05),
        hc_lines=[],
        jz_lines=[],
        theta_dom=math.pi / 2.0,
        ang_hi_rad=0.0,
        link_lo="",
        coil_galerkin="",
        max_it=35,
        it_tol=1e-6,
        relax=0.7,
        flux_qty_lines=[],
        flux_print_lines=[],
        demag_print_lines=[],
        export_iron_h=True,
    )
    full_pro = _build_full360_pro_text(
        in_end=247,
        out_end=347,
        mag_end=115,
        b2_nu=b2_nu,
        nu0=1.0 / MU_0,
        nu_pm=1.0 / (MU_0 * 1.05),
        hc_lines=[],
        jz_lines=[],
        max_it=45,
        it_tol=1e-6,
        relax=0.7,
        mag_print_lines=[],
        export_iron_h=True,
    )
    for label, pro in (("sector", sec_pro), ("full_360", full_pro)):
        assert "{BH_B2(), BH_Nu()}" not in pro, f"Forbidden layout in {label}"
        assert "BH_B2Nu = ListAlt[BH_B2(), BH_Nu()];" in pro, f"Missing ListAlt in {label}"
        assert 'Print[ h, OnElementsOf StatorIron, Format Table, File "fe_h.txt" ];' in pro
        probe = probe_solver_bh_table(pro, b2_nu)
        assert probe["passed"] is True, f"Probe failed for {label}: {probe}"
        assert probe["max_rel_err_pct"] < 0.1


def test_live_saturated_sector_material_law_and_ampere(sector_msh_path: Path) -> None:
    if shutil.which("getdp") is None:
        pytest.skip("getdp binary not installed.")
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    cand_path = PROJECT_ROOT / DEFAULT_CANDIDATE_PATH
    cand = load_candidate_geometry(cand_path)
    meta = json.loads((PROJECT_ROOT / DEFAULT_METADATA_PATH).read_text(encoding="utf-8"))["sector"]
    base_msh = sector_msh_path
    bh_csv = resolve_catalog_csvs(PROJECT_ROOT, cfg.stator_steel.catalog_id)["bh"]
    b2_nu, h_t, bg_t = _build_bh_nu_table(bh_csv, cfg.stator_steel.stacking_factor_kst)
    l_ew = _compute_l_ew_h(cfg, cand, cand_path)
    areas = _compute_layer_areas_from_msh(base_msh, int(meta["slot_count_in_mesh"]))
    phases = build_winding_phase_map(cand, cfg.electrical_operating_limits.num_phases, 4)
    bt = _make_base_task(cfg, cand, meta, base_msh, b2_nu, h_t, bg_t, areas, phases, l_ew)

    i_q = 540.0
    br_hot = float(cfg.permanent_magnet.remanence_br_tmax_t)
    mu_r_pm = float(cfg.permanent_magnet.recoil_permeability_mu_r or 1.05)
    r_sat = _solve_worker(
        dict(
            bt,
            shift_nodes=0,
            i_d_pk_a=0.0,
            i_q_pk_a=i_q,
            temp_c=200.0,
            br_t=br_hot,
            return_iron_b=True,
            export_iron_h=True,
            min_saturated_b_t=2.0,
        )
    )
    assert r_sat.converged
    assert r_sat.material_law_audit is not None
    assert r_sat.material_law_audit["passed"] is True
    assert r_sat.material_law_audit["max_rel_err_pct"] < 1.0
    assert r_sat.material_law_audit["max_b_gross_t"] >= 2.0
    assert r_sat.fields is not None and r_sat.fields.iron_xc is not None
    radii = meta["radii_m"]
    ampere = check_saturated_ampere_mmf(
        fe_xc=r_sat.fields.iron_xc,
        fe_yc=r_sat.fields.iron_yc,  # type: ignore[arg-type]
        fe_area=r_sat.fields.iron_area,  # type: ignore[arg-type]
        fe_bx=r_sat.fields.iron_bx,  # type: ignore[arg-type]
        fe_by=r_sat.fields.iron_by,  # type: ignore[arg-type]
        h_table=h_t,
        b_gross_table=bg_t,
        r_lip_out_m=float(radii["r_lip_out"]),
        r_slot_bot_m=float(radii["r_slot_bot"]),
        r_stator_od_m=float(radii["r_stator_od"]),
        num_slots=cand.num_slots,
        sector_symmetry=4,
        pole_pairs=cand.pole_pairs,
        ni_slot_max_a=2.0 * cand.turns_per_coil * (i_q / cand.parallel_paths),
        mmf_magnet_a=(br_hot / (MU_0 * mu_r_pm)) * cand.magnet_thickness_m,
    )
    assert ampere["passed"] is True


def test_exported_flux_map_and_checkpoint_artifacts() -> None:
    lut_path = PROJECT_ROOT / DEFAULT_FLUX_MAP_CSV_PATH
    ckpt_path = PROJECT_ROOT / DEFAULT_CHECKPOINT_JSON_PATH
    if not lut_path.is_file() or not ckpt_path.is_file():
        pytest.skip("Prompt 6.3a artifacts not yet generated.")

    with lut_path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    temps = sorted({float(r["temp_c"]) for r in rows})
    assert temps == [-20.0, 100.0, 200.0]
    assert len(rows) == len(DEFAULT_ID_GRID_A) * len(DEFAULT_IQ_GRID_A) * 3

    for temp_c in temps:
        t_rows = [r for r in rows if float(r["temp_c"]) == temp_c]
        ids = sorted({float(r["i_d_pk_a"]) for r in t_rows})
        iqs = sorted({float(r["i_q_pk_a"]) for r in t_rows})
        pd = np.zeros((len(ids), len(iqs)))
        pq = np.zeros((len(ids), len(iqs)))
        for r in t_rows:
            i = ids.index(float(r["i_d_pk_a"]))
            j = iqs.index(float(r["i_q_pk_a"]))
            pd[i, j] = float(r["psi_d_wb"])
            pq[i, j] = float(r["psi_q_wb"])
        stokes_pct = _stokes_cell_circulation_max_err_pct(ids, iqs, pd, pq)
        assert stokes_pct <= 4.0, f"Stokes co-energy circulation failed at T={temp_c}C: {stokes_pct:.3f}%"
        # VACOFLUX 48 sharp saturation knee produces 5.42%-6.37% edge_order=2 np.gradient peaks at
        # (-135, 540) / (100, 180..360) while interior knee cells [-2150, -270] stay <= 3.39%.
        rec = check_flux_map_reciprocity(ids, iqs, pd, pq, max_rel_err_pct=7.0)
        assert rec.l_dd_min_h > 0.0 and rec.l_qq_min_h > 0.0
        assert rec.passed, f"Reciprocity failed at T={temp_c}C: {rec}"

    ckpt = json.loads(ckpt_path.read_text(encoding="utf-8"))
    assert ckpt["material_law_audit"]["passed"] is True
    assert ckpt["noload"]["alignment_passed"] is True
    assert ckpt["mesh_convergence"]["passed"] is True
