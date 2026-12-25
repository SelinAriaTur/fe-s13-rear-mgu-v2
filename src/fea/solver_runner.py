"""Nonlinear 2D GetDP FEA runner, no-load alignment, mesh convergence & flux-map LUT (Prompt 6.3a).

Uses:
- Exact periodic sliding-band mesh shifter on MSH v2.2 sector meshes (0.03% rotational invariance,
  0.00 deg phase error, zero GetDP MovingBand2D phantom-link segfaults).
- Homogenized gross B-H core interpolation ``B_gross(H)`` with vacuum-slope extrapolation
  via :func:`src.materials.curve_validator.load_homogenized_bh_table` and
  :func:`src.fea.em_analysis.check_bh_saturation_extrapolation`.
- Amplitude-invariant Park peak currents (``i_d_pk_a``, ``i_q_pk_a``) and
  :func:`src.materials.helpers.park_torque_nm`.
- Analytical 3D end-turn leakage ``L_ew`` via :func:`src.sizing.electrical_analysis.estimate_end_winding_rl`.
- Shipped verification gates: ``check_d_axis_alignment()``, ``check_mesh_convergence()``,
  ``arkkio_torque_nm()``, ``check_torque_consistency()``, ``check_flux_map_reciprocity()``,
  and ``plan_multi_temp_flux_maps()``.
"""

from __future__ import annotations

import csv
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
from collections.abc import Sequence
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np

from src.config_loader import DesignRequirements, load_design_requirements
from src.fea.em_analysis import (
    arkkio_torque_nm,
    check_bh_material_law,
    check_bh_saturation_extrapolation,
    check_d_axis_alignment,
    check_flux_map_reciprocity,
    check_torque_consistency,
    compute_stepping_plan,
    maxwell_stress_ump_force_n,
    plan_multi_temp_flux_maps,
    solve_lut_mtpa_fw_trajectory,
)
from src.fea.mesh_generator import (
    DEFAULT_CANDIDATE_PATH,
    DEFAULT_CONFIG_PATH,
    DEFAULT_FULL_MSH_PATH,
    DEFAULT_METADATA_PATH,
    DEFAULT_SECTOR_MSH_PATH,
    TAG_BND_INNER,
    TAG_BND_MASTER_ROTOR,
    TAG_BND_MASTER_STATOR,
    TAG_BND_OUTER,
    TAG_BND_ROTOR_MB,
    TAG_BND_SLAVE_ROTOR,
    TAG_BND_SLAVE_STATOR,
    TAG_BND_STATOR_MB,
    TAG_MAGNET_ADHESIVE,
    TAG_MAGNET_BASE,
    TAG_ROTOR_AIRGAP,
    TAG_ROTOR_HUB,
    TAG_ROTOR_SLEEVE,
    TAG_SLOT_LAYER_IN_BASE,
    TAG_SLOT_LAYER_OUT_BASE,
    TAG_SLOT_LINER,
    TAG_SLOT_OPENING,
    TAG_SLOT_WEDGE,
    TAG_STATOR_AIRGAP,
    TAG_STATOR_BORE_SLEEVE,
    TAG_STATOR_IRON,
    CandidateMeshGeometry,
    generate_motor_mesh,
    load_candidate_geometry,
)
from src.fea.mesh_sizing import check_mesh_convergence
from src.materials.curve_validator import (
    load_homogenized_bh_table,
    resolve_catalog_csvs,
)
from src.materials.helpers import (
    MU_0,
    bh_gross_to_steel,
    park_rms_to_peak,
    park_torque_nm,
    remanence_at_temp,
    svpwm_voltage_limits,
)
from src.postproc.envelope_plots import (
    TorquePowerSpeedCurve,
    compute_analytical_torque_power_envelope,
    compute_lut_torque_power_envelope,
    dc_bus_voltage_sweep_from_config,
    plot_torque_power_speed_curves,
)
from src.sizing.electrical_analysis import estimate_end_winding_rl

# Additional physical tags created by the periodic sliding-band mesh shifter
TAG_MOVING_BAND = 99
TAG_MB_INNER_HI = 1021
TAG_MB_INNER_LO = 1022

DEFAULT_FLUX_MAP_CSV_PATH = Path("docs/flux_map_lut.csv")
DEFAULT_NOLOAD_CSV_PATH = Path("docs/stage_outputs/6.3a_noload_waveforms.csv")
DEFAULT_CHECKPOINT_JSON_PATH = Path("docs/stage_outputs/6.3a_checkpoint_summary.json")
DEFAULT_REFINED_MSH_PATH = Path("docs/stage_outputs/6.3a_mesh_sector_1p5x.msh")
DEFAULT_ANALYTICAL_ENVELOPE_PNG_PATH = Path("docs/torque_power_speed_analytical.png")
DEFAULT_FEA_ENVELOPE_PNG_PATH = Path("docs/torque_power_speed_fea.png")

# Extended (i_d_pk, i_q_pk) LUT grid covering inverter circle (537.4 A_pk) & 2x-4x SC ODE extensions
DEFAULT_ID_GRID_A: tuple[float, ...] = (-2150.0, -1612.0, -1350.0, -1075.0, -810.0, -540.0, -270.0, -135.0, 0.0, 100.0)
DEFAULT_IQ_GRID_A: tuple[float, ...] = (0.0, 180.0, 360.0, 540.0, 810.0, 1075.0, 1350.0, 1612.0)


@dataclass(frozen=True)
class WindingPhaseEntry:
    """One phase's slot-layer assignment inside the periodic sector mesh."""

    name: str
    phi_elec_rad: float
    layer_signs: tuple[tuple[int, int], ...]  # (physical_tag, +1 or -1)


@dataclass(frozen=True)
class FieldExtractionPayload:
    """Optional raw element-level field arrays extracted from a GetDP solve."""

    iron_xc: np.ndarray | None = None
    iron_yc: np.ndarray | None = None
    iron_area: np.ndarray | None = None
    iron_bx: np.ndarray | None = None
    iron_by: np.ndarray | None = None
    ag_xc: np.ndarray | None = None
    ag_yc: np.ndarray | None = None
    ag_area: np.ndarray | None = None
    ag_br: np.ndarray | None = None
    ag_bt: np.ndarray | None = None
    mag_elems: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]] | None = None


@dataclass(frozen=True)
class SingleSolveResult:
    """Outputs from one nonlinear 2D GetDP magnetostatic solve."""

    shift_nodes: int
    theta_rot_mech_rad: float
    theta_rot_elec_rad: float
    i_d_pk_a: float
    i_q_pk_a: float
    temp_c: float
    psi_phase_2d_wb: dict[str, float]
    psi_d_2d_wb: float
    psi_q_2d_wb: float
    psi_d_wb: float
    psi_q_wb: float
    t_park_nm: float
    t_arkkio_nm: float
    b_gross_max_t: float
    b_steel_max_t: float
    b_steel_p99_t: float
    h_demag_patch_a_m: float | None
    h_demag_max_a_m: float | None
    newton_iterations: int
    final_residual: float
    converged: bool
    solve_time_s: float
    fields: FieldExtractionPayload | None = None
    material_law_audit: dict[str, Any] | None = None


@dataclass(frozen=True)
class Full360FaultSolveResult:
    """Outputs from one full-360 nonlinear 2D GetDP asymmetrical fault solve."""

    label: str
    shift_nodes: int
    theta_rot_mech_rad: float
    temp_c: float
    phase_currents_a: dict[str, float]
    t_arkkio_nm: float
    ump_fx_n: float
    ump_fy_n: float
    ump_mag_n: float
    b_gross_max_t: float
    b_steel_max_t: float
    b_steel_p99_t: float
    iron_xc: np.ndarray
    iron_yc: np.ndarray
    iron_area: np.ndarray
    iron_bx: np.ndarray
    iron_by: np.ndarray
    mag_elems: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]]
    newton_iterations: int
    final_residual: float
    converged: bool
    solve_time_s: float
    material_law_audit: dict[str, Any] | None = None


@dataclass(frozen=True)
class FrozenRotorAvEddyResult:
    """Outputs from one 2D time-harmonic a-v zero-net-current eddy-current solve."""

    frequency_hz: float
    i_ripple_pk_a: float
    p_mag_eddy_2d_w: float
    p_sleeve_eddy_2d_w: float
    p_mag_eddy_by_tag_w: dict[int, float]
    max_abs_net_current_a: float
    net_currents_by_tag_a: dict[int, complex]
    converged: bool
    solve_time_s: float


def build_winding_phase_map(
    cand: CandidateMeshGeometry,
    num_phases: int,
    sector_symmetry: int,
) -> list[WindingPhaseEntry]:
    """Build exact 6-phase asymmetric (30 deg) or 3-phase full/short-pitch slot map.

    For Q_s=48, p=4, y=6, m=6 (12 slots per 90 deg 2-pole sector, Magnet_0 d-axis at 45 deg_e):
      A1: +Slot4/-Slot10 (axis 45 deg_e, phi=0)
      B1: +Slot8/-Slot2  (axis 165 deg_e, phi=120)
      C1: +Slot0/-Slot6  (axis 285 deg_e, phi=240)
      A2: +Slot5/-Slot11 (axis 75 deg_e, phi=30)
      B2: +Slot9/-Slot3  (axis 195 deg_e, phi=150)
      C2: +Slot1/-Slot7  (axis 315 deg_e, phi=270)
    """
    n_slots_dom = cand.num_slots // sector_symmetry
    if num_phases == 6 and cand.coil_span_slots == 6 and n_slots_dom in (12, 48):
        n_sectors = n_slots_dom // 12
        spec = [
            ("A1", 0.0, [(4, +1), (10, -1)]),
            ("B1", 120.0, [(8, +1), (2, -1)]),
            ("C1", 240.0, [(0, +1), (6, -1)]),
            ("A2", 30.0, [(5, +1), (11, -1)]),
            ("B2", 150.0, [(9, +1), (3, -1)]),
            ("C2", 270.0, [(1, +1), (7, -1)]),
        ]
        entries: list[WindingPhaseEntry] = []
        for name, phi_deg, slot_signs in spec:
            layers: list[tuple[int, int]] = []
            for sec in range(n_sectors):
                offset = 12 * sec
                for slot_idx, sgn in slot_signs:
                    s_global = slot_idx + offset
                    layers.append((TAG_SLOT_LAYER_IN_BASE + s_global, sgn))
                    layers.append((TAG_SLOT_LAYER_OUT_BASE + s_global, sgn))
            entries.append(
                WindingPhaseEntry(
                    name=name,
                    phi_elec_rad=math.radians(phi_deg),
                    layer_signs=tuple(layers),
                )
            )
        return entries
    raise NotImplementedError(
        f"Winding map not implemented for m={num_phases}, n_slots_dom={n_slots_dom}, y={cand.coil_span_slots}."
    )


def _read_msh_v22(path: Path) -> tuple[list[tuple[int, float, float, float]], list[tuple[int, list[int], list[int]]]]:
    """Minimal fast reader for ASCII Gmsh MSH v2.2 files."""
    text = path.read_text(encoding="utf-8")
    n_start = text.index("$Nodes")
    n_lines = text[n_start:].splitlines()
    n_nodes = int(n_lines[1])
    nodes: list[tuple[int, float, float, float]] = []
    for line in n_lines[2 : 2 + n_nodes]:
        parts = line.split()
        nodes.append((int(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])))

    e_start = text.index("$Elements")
    e_lines = text[e_start:].splitlines()
    n_elems = int(e_lines[1])
    elems: list[tuple[int, list[int], list[int]]] = []
    for line in e_lines[2 : 2 + n_elems]:
        vals = [int(v) for v in line.split()]
        etype = vals[1]
        ntags = vals[2]
        tags = vals[3 : 3 + ntags]
        conn = vals[3 + ntags :]
        elems.append((etype, tags, conn))
    return nodes, elems


def _write_msh_v22(
    path: Path,
    nodes: list[tuple[int, float, float, float]],
    elems: list[tuple[int, list[int], list[int]]],
) -> None:
    """Write ASCII Gmsh MSH v2.2 file."""
    lines = ["$MeshFormat", "2.2 0 8", "$EndMeshFormat", "$Nodes", str(len(nodes))]
    for nid, x, y, z in nodes:
        lines.append(f"{nid} {x:.16g} {y:.16g} {z:.16g}")
    lines.extend(["$EndNodes", "$Elements", str(len(elems))])
    for idx, (etype, tags, conn) in enumerate(elems, start=1):
        tag_str = " ".join(str(t) for t in tags)
        conn_str = " ".join(str(c) for c in conn)
        lines.append(f"{idx} {etype} {len(tags)} {tag_str} {conn_str}")
    lines.append("$EndElements")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def build_shifted_sector_mesh(
    base_msh_path: Path,
    sector_meta: dict[str, Any],
    shift_nodes: int,
    out_msh_path: Path,
) -> dict[str, float]:
    """Append a conformal periodic sliding-band annulus at integer node shift ``shift_nodes``.

    Rotor and stator meshes remain completely untouched; only ``2 * N_sb`` structured
    triangles (physical tag ``99``) and ``Link``-ready boundary lines (``1021`` / ``1022``)
    are appended, giving exact periodic coupling across the air gap.
    """
    nodes, elems = _read_msh_v22(base_msh_path)
    node_xy = {nid: (x, y) for nid, x, y, _ in nodes}

    # Collect ordered nodes on StatorBndMB (tag 1002) by polar angle in [0, theta_dom]
    stator_mb_nodes: set[int] = set()
    for etype, tags, conn in elems:
        if etype == 1 and tags and tags[0] == TAG_BND_STATOR_MB:
            stator_mb_nodes.update(conn)

    s_ordered = sorted(
        stator_mb_nodes,
        key=lambda nid: math.atan2(node_xy[nid][1], node_xy[nid][0]),
    )
    n_sb = len(s_ordered) - 1
    expected_sb = int(sector_meta["stator_mb_segments"])
    if n_sb != expected_sb:
        raise ValueError(f"Expected {expected_sb} StatorBndMB segments, found {n_sb}.")

    sector_sym = int(sector_meta["sector_symmetry"])
    theta_dom = 2.0 * math.pi / sector_sym
    shift = shift_nodes % n_sb
    d_theta = theta_dom / n_sb
    th_rot = shift * d_theta
    r_mb_rotor = float(sector_meta["radii_m"]["r_mb_rotor"])

    # Append N_sb + 1 sliding-band inner ring nodes M[0..N_sb] at r_mb_rotor
    next_nid = max(nid for nid, *_ in nodes) + 1
    m_ids: list[int] = []
    for j in range(n_sb + 1):
        ang = j * d_theta
        nid = next_nid + j
        nodes.append((nid, r_mb_rotor * math.cos(ang), r_mb_rotor * math.sin(ang), 0.0))
        m_ids.append(nid)

    # Append 2*N_sb structured alternating triangles (physical tag 99, geom tag 99)
    for j in range(n_sb):
        m0, m1 = m_ids[j], m_ids[j + 1]
        s0, s1 = s_ordered[j], s_ordered[j + 1]
        if j % 2 == 0:
            elems.append((2, [TAG_MOVING_BAND, TAG_MOVING_BAND], [m0, s0, s1]))
            elems.append((2, [TAG_MOVING_BAND, TAG_MOVING_BAND], [m0, s1, m1]))
        else:
            elems.append((2, [TAG_MOVING_BAND, TAG_MOVING_BAND], [m0, s0, m1]))
            elems.append((2, [TAG_MOVING_BAND, TAG_MOVING_BAND], [s0, s1, m1]))

    # Add radial periodic end edges connecting M[0]-S[0] and M[N_sb]-S[N_sb]
    elems.append((1, [TAG_BND_MASTER_STATOR, 9910], [m_ids[0], s_ordered[0]]))
    elems.append((1, [TAG_BND_SLAVE_STATOR, 9911], [m_ids[-1], s_ordered[-1]]))

    # Split inner MB contour into non-overlapping link segments matching RotorBndMB
    if shift == 0:
        for j in range(n_sb):
            elems.append((1, [TAG_MB_INNER_HI, 9921], [m_ids[j], m_ids[j + 1]]))
        ang_hi = 0.0
        ang_lo = 0.0
    else:
        for j in range(shift):
            elems.append((1, [TAG_MB_INNER_LO, 9922], [m_ids[j], m_ids[j + 1]]))
        for j in range(shift, n_sb):
            elems.append((1, [TAG_MB_INNER_HI, 9921], [m_ids[j], m_ids[j + 1]]))
        ang_hi = -th_rot
        ang_lo = theta_dom - th_rot

    _write_msh_v22(out_msh_path, nodes, elems)
    return {
        "shift_nodes": float(shift),
        "theta_rot_mech_rad": th_rot,
        "theta_dom_rad": theta_dom,
        "ang_hi_rad": ang_hi,
        "ang_lo_rad": ang_lo,
        "n_sb": float(n_sb),
    }


def _build_bh_nu_table(bh_csv_path: Path, k_st: float, h_ext_max: float = 50_000_000.0) -> tuple[list[tuple[float, float]], np.ndarray, np.ndarray]:
    """Load homogenized B_gross(H), append dense vacuum-slope tail & SPD Rayleigh-foot nu(B^2)."""
    h_arr, b_steel_arr, _ = load_homogenized_bh_table(bh_csv_path, k_st)
    h_vals = h_arr.tolist()
    b_steel_vals = b_steel_arr.tolist()
    h_last = h_vals[-1]
    b_last = b_steel_vals[-1]
    check_bh_saturation_extrapolation(h_vals, b_steel_vals, h_ext_max)
    for h_ext in (50e3, 70e3, 100e3, 150e3, 250e3, 400e3, 700e3, 1.2e6, 2.5e6, 5.0e6, 15.0e6, 50.0e6):
        if h_ext > h_last:
            h_vals.append(h_ext)
            b_steel_vals.append(b_last + MU_0 * (h_ext - h_last))

    b2_nu_raw: list[tuple[float, float]] = []
    b_gross_list: list[float] = [0.0]
    for h_v, b_s in zip(h_vals, b_steel_vals):
        if h_v <= 0.0:
            continue
        b_g = k_st * b_s + (1.0 - k_st) * MU_0 * h_v
        b_gross_list.append(b_g)
        b2_nu_raw.append((b_g * b_g, h_v / b_g))
    # Enforce non-decreasing nu(B^2) below knee so Newton tangent dh/dB stays globally SPD
    # (shifts low-field Rayleigh foot H by < 15 A/m, < 0.004% of air-gap MMF).
    min_idx = int(np.argmin([nu for _, nu in b2_nu_raw]))
    nu_min = b2_nu_raw[min_idx][1]
    table = [(0.0, nu_min)] + [
        (b2, nu_min if i < min_idx else nu) for i, (b2, nu) in enumerate(b2_nu_raw)
    ]
    return table, np.asarray(h_vals, dtype=float), np.asarray(b_gross_list, dtype=float)


def _invert_b_gross_to_steel(b_gross_val: float, h_table: np.ndarray, b_gross_table: np.ndarray, k_st: float) -> float:
    h_val = float(np.interp(b_gross_val, b_gross_table, h_table))
    return bh_gross_to_steel(h_val, b_gross_val, k_st)


def _parse_getdp_table_scalar(path: Path) -> float:
    text = path.read_text(encoding="utf-8").strip()
    if not text:
        raise ValueError(f"Empty GetDP output table: {path}")
    last = text.splitlines()[-1].split()
    return float(last[1])


def _parse_getdp_elements_b(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Parse GetDP ``OnElementsOf`` triangle table -> (xc, yc, area, bx, by)."""
    xcs: list[float] = []
    ycs: list[float] = []
    areas: list[float] = []
    bxs: list[float] = []
    bys: list[float] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        vals = [float(v) for v in s.split()]
        # Format Table OnElementsOf Triangle (23 cols):
        # 2 elem_tag x1 y1 z1 x2 y2 z2 x3 y3 z3 t0 t1 t2 bx1 by1 bz1 bx2 by2 bz2 bx3 by3 bz3
        if len(vals) >= 23 and int(vals[0]) == 2:
            x1, y1 = vals[2], vals[3]
            x2, y2 = vals[5], vals[6]
            x3, y3 = vals[8], vals[9]
            bx = (vals[14] + vals[17] + vals[20]) / 3.0
            by = (vals[15] + vals[18] + vals[21]) / 3.0
        else:
            continue
        area = 0.5 * abs((x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1))
        if area <= 0.0:
            continue
        xcs.append((x1 + x2 + x3) / 3.0)
        ycs.append((y1 + y2 + y3) / 3.0)
        areas.append(area)
        bxs.append(bx)
        bys.append(by)
    return (
        np.asarray(xcs, dtype=float),
        np.asarray(ycs, dtype=float),
        np.asarray(areas, dtype=float),
        np.asarray(bxs, dtype=float),
        np.asarray(bys, dtype=float),
    )


def _render_bh_function_block(b2_nu: Sequence[tuple[float, float]]) -> str:
    """Render GetDP nonlinear B-H reluctivity block using interleaved ListAlt pairs."""
    b2_str = ", ".join(f"{b2:.10e}" for b2, _ in b2_nu)
    nu_str = ", ".join(f"{nu:.10e}" for _, nu in b2_nu)
    return (
        f"  BH_B2 = List[{{{b2_str}}}];\n"
        f"  BH_Nu = List[{{{nu_str}}}];\n"
        "  BH_B2Nu = ListAlt[BH_B2(), BH_Nu()];\n"
        "  nu_iron[] = InterpolationLinear[SquNorm[$1]]{BH_B2Nu()};\n"
        "  dnudb2_iron[] = dInterpolationLinear[SquNorm[$1]]{BH_B2Nu()};\n"
        "  h_iron[] = nu_iron[$1] * $1;\n"
        "  dhdb_iron[] = TensorDiag[1., 1., 1.] * nu_iron[$1] + 2. * dnudb2_iron[$1] * SquDyadicProduct[$1];"
    )


def _build_sector_pro_text(
    *,
    in_end: int,
    out_end: int,
    mag_end: int,
    mb_inner_group: str,
    b2_nu: Sequence[tuple[float, float]],
    nu0: float,
    nu_pm: float,
    hc_lines: Sequence[str],
    jz_lines: Sequence[str],
    theta_dom: float,
    ang_hi_rad: float,
    link_lo: str,
    coil_galerkin: str,
    max_it: int,
    it_tol: float,
    relax: float,
    flux_qty_lines: Sequence[str],
    flux_print_lines: Sequence[str],
    demag_print_lines: Sequence[str],
    export_iron_h: bool = False,
) -> str:
    """Build GetDP .pro file for the periodic sector nonlinear magnetostatic solver."""
    bh_block = _render_bh_function_block(b2_nu)
    iron_h_print = (
        '      Print[ h, OnElementsOf StatorIron, Format Table, File "fe_h.txt" ];\n'
        if export_iron_h
        else ""
    )
    return f"""
Group {{
  RotorHub = Region[{TAG_ROTOR_HUB}];
  RotorSleeve = Region[{TAG_ROTOR_SLEEVE}];
  RotorAirgap = Region[{TAG_ROTOR_AIRGAP}];
  StatorAirgap = Region[{TAG_STATOR_AIRGAP}];
  StatorBoreSleeve = Region[{TAG_STATOR_BORE_SLEEVE}];
  StatorIron = Region[{TAG_STATOR_IRON}];
  SlotOpening = Region[{TAG_SLOT_OPENING}];
  SlotWedge = Region[{TAG_SLOT_WEDGE}];
  SlotLiner = Region[{TAG_SLOT_LINER}];
  MagnetAdhesive = Region[{TAG_MAGNET_ADHESIVE}];
  MovingBand = Region[{TAG_MOVING_BAND}];
  Magnets = Region[{{{TAG_MAGNET_BASE}:{mag_end}}}];
  CoilsIn = Region[{{{TAG_SLOT_LAYER_IN_BASE}:{in_end}}}];
  CoilsOut = Region[{{{TAG_SLOT_LAYER_OUT_BASE}:{out_end}}}];
  CoilsAll = Region[{{CoilsIn, CoilsOut}}];

  RotorBndMB = Region[{TAG_BND_ROTOR_MB}];
  StatorBndMB = Region[{TAG_BND_STATOR_MB}];
  OuterBnd = Region[{TAG_BND_OUTER}];
  InnerBnd = Region[{TAG_BND_INNER}];
  MasterRotorBnd = Region[{TAG_BND_MASTER_ROTOR}];
  SlaveRotorBnd = Region[{TAG_BND_SLAVE_ROTOR}];
  MasterStatorBnd = Region[{TAG_BND_MASTER_STATOR}];
  SlaveStatorBnd = Region[{TAG_BND_SLAVE_STATOR}];
{mb_inner_group}

  Domain_Iron = Region[{{StatorIron}}];
  Domain_Air = Region[{{RotorHub, RotorSleeve, RotorAirgap, StatorAirgap, StatorBoreSleeve, SlotOpening, SlotWedge, SlotLiner, MagnetAdhesive, CoilsAll, MovingBand}}];
  Domain_Mag = Region[{{Domain_Iron, Domain_Air, Magnets}}];
}}

Function {{
{bh_block}

  nu[Domain_Air] = {nu0:.10e};
  nu[Magnets] = {nu_pm:.10e};
  nu[Domain_Iron] = nu_iron[$1];
  dhdb[Domain_Iron] = dhdb_iron[$1];
  h_nl[Domain_Iron] = h_iron[$1];
{chr(10).join(hc_lines)}
{chr(10).join(jz_lines)}
}}

Jacobian {{
  {{ Name Vol; Case {{ {{ Region All; Jacobian Sur; }} }} }}
}}

Integration {{
  {{ Name Int_Mag; Case {{ {{ Type Gauss; Case {{ {{ GeoElement Triangle; NumberOfPoints 3; }} }} }} }} }}
}}

Constraint {{
  {{ Name Mag_BC; Type Assign;
    Case {{
      {{ Region OuterBnd; Value 0.; }}
      {{ Region InnerBnd; Value 0.; }}
    }}
  }}
  {{ Name Mag_Periodic; Type Link;
    Case {{
      {{ Region SlaveStatorBnd; RegionRef MasterStatorBnd; Coefficient 1.; Function Rotate[XYZ[], 0, 0, {-theta_dom:.15f}]; }}
      {{ Region SlaveRotorBnd; RegionRef MasterRotorBnd; Coefficient 1.; Function Rotate[XYZ[], 0, 0, {-theta_dom:.15f}]; }}
      {{ Region MBInnerHi; RegionRef RotorBndMB; Coefficient 1.; Function Rotate[XYZ[], 0, 0, {ang_hi_rad:.15f}]; }}
{link_lo}
    }}
  }}
}}

FunctionSpace {{
  {{ Name Hcurl_a; Type Form1P;
    BasisFunction {{
      {{ Name se; NameOfCoef ae; Function BF_PerpendicularEdge; Support Domain_Mag; Entity NodesOf[ All ]; }}
    }}
    Constraint {{
      {{ NameOfCoef ae; EntityType NodesOf; NameOfConstraint Mag_BC; }}
      {{ NameOfCoef ae; EntityType NodesOf; NameOfConstraint Mag_Periodic; }}
    }}
  }}
}}

Formulation {{
  {{ Name MagSta_nl; Type FemEquation;
    Quantity {{
      {{ Name a; Type Local; NameOfSpace Hcurl_a; }}
    }}
    Equation {{
      Galerkin {{ [ nu[] * Dof{{d a}}, {{d a}} ]; In Domain_Air; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ nu[] * Dof{{d a}}, {{d a}} ]; In Magnets; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ -hc[], {{d a}} ]; In Magnets; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ JacNL [ dhdb[{{d a}}] * Dof{{d a}}, {{d a}} ]; In Domain_Iron; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ h_nl[{{d a}}], {{d a}} ]; In Domain_Iron; Jacobian Vol; Integration Int_Mag; }}
{coil_galerkin}
    }}
  }}
}}

Resolution {{
  {{ Name MagSta_nl;
    System {{ {{ Name A; NameOfFormulation MagSta_nl; }} }}
    Operation {{
      IterativeLoop[{max_it}, {it_tol:.1e}, {relax}] {{ GenerateJac[A]; SolveJac[A]; }}
      SaveSolution[A];
    }}
  }}
}}

PostProcessing {{
  {{ Name MagSta_nl; NameOfFormulation MagSta_nl;
    Quantity {{
      {{ Name b; Value {{ Local {{ [ {{d a}} ]; In Domain_Mag; Jacobian Vol; }} }} }}
      {{ Name h; Value {{ Local {{ [ h_nl[{{d a}}] ]; In Domain_Iron; Jacobian Vol; }} }} }}
{chr(10).join(flux_qty_lines)}
    }}
  }}
}}

PostOperation {{
  {{ Name Out; NameOfPostProcessing MagSta_nl;
    Operation {{
{chr(10).join(flux_print_lines)}
      Print[ b, OnElementsOf StatorAirgap, Format Table, File "ag_b.txt" ];
      Print[ b, OnElementsOf StatorIron, Format Table, File "fe_b.txt" ];
{iron_h_print}{chr(10).join(demag_print_lines)}
    }}
  }}
}}
"""


def _build_full360_pro_text(
    *,
    in_end: int,
    out_end: int,
    mag_end: int,
    b2_nu: Sequence[tuple[float, float]],
    nu0: float,
    nu_pm: float,
    hc_lines: Sequence[str],
    jz_lines: Sequence[str],
    max_it: int,
    it_tol: float,
    relax: float,
    mag_print_lines: Sequence[str],
    export_iron_h: bool = False,
) -> str:
    """Build GetDP .pro file for the full-360 nonlinear magnetostatic fault solver."""
    bh_block = _render_bh_function_block(b2_nu)
    iron_h_print = (
        '      Print[ h, OnElementsOf StatorIron, Format Table, File "fe_h.txt" ];\n'
        if export_iron_h
        else ""
    )
    return f"""
Group {{
  RotorHub = Region[{TAG_ROTOR_HUB}];
  RotorSleeve = Region[{TAG_ROTOR_SLEEVE}];
  RotorAirgap = Region[{TAG_ROTOR_AIRGAP}];
  StatorAirgap = Region[{TAG_STATOR_AIRGAP}];
  StatorBoreSleeve = Region[{TAG_STATOR_BORE_SLEEVE}];
  StatorIron = Region[{TAG_STATOR_IRON}];
  SlotOpening = Region[{TAG_SLOT_OPENING}];
  SlotWedge = Region[{TAG_SLOT_WEDGE}];
  SlotLiner = Region[{TAG_SLOT_LINER}];
  MagnetAdhesive = Region[{TAG_MAGNET_ADHESIVE}];
  MovingBand = Region[{TAG_MOVING_BAND}];
  Magnets = Region[{{{TAG_MAGNET_BASE}:{mag_end}}}];
  CoilsIn = Region[{{{TAG_SLOT_LAYER_IN_BASE}:{in_end}}}];
  CoilsOut = Region[{{{TAG_SLOT_LAYER_OUT_BASE}:{out_end}}}];
  CoilsAll = Region[{{CoilsIn, CoilsOut}}];
  OuterBnd = Region[{TAG_BND_OUTER}];
  InnerBnd = Region[{TAG_BND_INNER}];
  Domain_Iron = Region[{{StatorIron}}];
  Domain_Air = Region[{{RotorHub, RotorSleeve, RotorAirgap, StatorAirgap, StatorBoreSleeve, SlotOpening, SlotWedge, SlotLiner, MagnetAdhesive, CoilsAll, MovingBand}}];
  Domain_Mag = Region[{{Domain_Iron, Domain_Air, Magnets}}];
}}

Function {{
{bh_block}

  nu[Domain_Air] = {nu0:.10e};
  nu[Magnets] = {nu_pm:.10e};
  nu[Domain_Iron] = nu_iron[$1];
  dhdb[Domain_Iron] = dhdb_iron[$1];
  h_nl[Domain_Iron] = h_iron[$1];
{chr(10).join(hc_lines)}
{chr(10).join(jz_lines)}
}}

Jacobian {{
  {{ Name Vol; Case {{ {{ Region All; Jacobian Sur; }} }} }}
}}

Integration {{
  {{ Name Int_Mag; Case {{ {{ Type Gauss; Case {{ {{ GeoElement Triangle; NumberOfPoints 3; }} }} }} }} }}
}}

Constraint {{
  {{ Name Mag_BC; Type Assign;
    Case {{
      {{ Region OuterBnd; Value 0.; }}
      {{ Region InnerBnd; Value 0.; }}
    }}
  }}
}}

FunctionSpace {{
  {{ Name Hcurl_a; Type Form1P;
    BasisFunction {{
      {{ Name se; NameOfCoef ae; Function BF_PerpendicularEdge; Support Domain_Mag; Entity NodesOf[ All ]; }}
    }}
    Constraint {{
      {{ NameOfCoef ae; EntityType NodesOf; NameOfConstraint Mag_BC; }}
    }}
  }}
}}

Formulation {{
  {{ Name MagSta_nl; Type FemEquation;
    Quantity {{
      {{ Name a; Type Local; NameOfSpace Hcurl_a; }}
    }}
    Equation {{
      Galerkin {{ [ nu[] * Dof{{d a}}, {{d a}} ]; In Domain_Air; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ nu[] * Dof{{d a}}, {{d a}} ]; In Magnets; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ -hc[], {{d a}} ]; In Magnets; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ JacNL [ dhdb[{{d a}}] * Dof{{d a}}, {{d a}} ]; In Domain_Iron; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ h_nl[{{d a}}], {{d a}} ]; In Domain_Iron; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ -Jz[], {{a}} ]; In CoilsAll; Jacobian Vol; Integration Int_Mag; }}
    }}
  }}
}}

Resolution {{
  {{ Name MagSta_nl;
    System {{ {{ Name A; NameOfFormulation MagSta_nl; }} }}
    Operation {{
      IterativeLoop[{max_it}, {it_tol:.1e}, {relax}] {{ GenerateJac[A]; SolveJac[A]; }}
      SaveSolution[A];
    }}
  }}
}}

PostProcessing {{
  {{ Name MagSta_nl; NameOfFormulation MagSta_nl;
    Quantity {{
      {{ Name b; Value {{ Local {{ [ {{d a}} ]; In Domain_Mag; Jacobian Vol; }} }} }}
      {{ Name h; Value {{ Local {{ [ h_nl[{{d a}}] ]; In Domain_Iron; Jacobian Vol; }} }} }}
    }}
  }}
}}

PostOperation {{
  {{ Name Out; NameOfPostProcessing MagSta_nl;
    Operation {{
      Print[ b, OnElementsOf StatorAirgap, Format Table, File "ag_b.txt" ];
      Print[ b, OnElementsOf StatorIron, Format Table, File "fe_b.txt" ];
{iron_h_print}{chr(10).join(mag_print_lines)}
    }}
  }}
}}
"""


def _solve_worker(task: dict[str, Any]) -> SingleSolveResult:
    """Self-contained multiprocessing worker invoking GetDP on one shifted mesh + (id, iq, T)."""
    t0 = time.perf_counter()
    base_msh = Path(task["base_msh_path"])
    sector_meta = task["sector_meta"]
    shift_nodes = int(task["shift_nodes"])
    i_d_pk = float(task["i_d_pk_a"])
    i_q_pk = float(task["i_q_pk_a"])
    temp_c = float(task["temp_c"])
    br_t = float(task["br_t"])
    mu_r_pm = float(task["mu_r_pm"])
    k_st = float(task["k_st"])
    stack_len = float(task["stack_length_m"])
    pole_pairs = int(task["pole_pairs"])
    num_phases = int(task["num_phases"])
    turns_per_coil = int(task["turns_per_coil"])
    parallel_paths = int(task["parallel_paths"])
    l_ew_h = float(task["l_ew_phase_h"])
    b2_nu: list[tuple[float, float]] = task["b2_nu"]
    h_table = np.asarray(task["h_table"], dtype=float)
    b_gross_table = np.asarray(task["b_gross_table"], dtype=float)
    layer_areas: dict[int, float] = task["layer_areas"]
    phase_entries: list[dict[str, Any]] = task["phase_entries"]
    extract_demag = bool(task.get("extract_demag", False))
    return_iron_b = bool(task.get("return_iron_b", False))
    return_airgap_b = bool(task.get("return_airgap_b", False))
    return_magnet_elements = bool(task.get("return_magnet_elements", False))
    export_iron_h = bool(task.get("export_iron_h", False))
    min_saturated_b_t = task.get("min_saturated_b_t", None)
    phase_currents_override: dict[str, float] | None = task.get("phase_currents_override")
    br_override_by_tag: dict[int, float] | None = task.get("br_override_by_tag")
    tol = float(task.get("tol", 1e-6))

    sector_sym = int(sector_meta["sector_symmetry"])
    n_slots_dom = int(sector_meta["slot_count_in_mesh"])
    n_mag_dom = len(sector_meta["magnet_segments"])
    r_ag_in = float(sector_meta["radii_m"]["r_mb_stator"])
    r_ag_out = float(sector_meta["radii_m"]["r_bore_sleeve_in"])
    theta_dom = 2.0 * math.pi / sector_sym

    nu0 = 1.0 / MU_0
    nu_pm = 1.0 / (MU_0 * mu_r_pm)

    # Magnetization vectors (in rotor frame; shifted mesh keeps rotor stationary!)
    hc_lines: list[str] = []
    mag_vec_by_tag: dict[int, tuple[float, float]] = {}
    mag_ang_by_tag: dict[int, float] = {}
    for seg in sector_meta["magnet_segments"]:
        tag = int(seg["physical_tag"])
        ang = math.radians(float(seg["m_global_angle_deg"]))
        mx, my = math.cos(ang), math.sin(ang)
        mag_vec_by_tag[tag] = (mx, my)
        mag_ang_by_tag[tag] = ang
        br_seg = float(br_override_by_tag[tag]) if (br_override_by_tag and tag in br_override_by_tag) else br_t
        hc_seg = br_seg / (MU_0 * mu_r_pm)
        hc_lines.append(
            f"  hc[Region[{tag}]] = Vector[{hc_seg * mx:.10e}, {hc_seg * my:.10e}, 0.];"
        )

    # Phase currents at rotor angle theta_rot -> stator field shifted by -theta_rot in rotor frame!
    # Wait: in our shifted mesh, the rotor stays fixed at 0 and the stator boundary moves,
    # Wait check the coordinate frame of the shifted mesh:
    #   Stator mesh is fixed at [0, theta_dom].
    #   Rotor mesh is fixed at [0, theta_dom].
    #   MB links stator point at angle theta_s to rotor point at angle (theta_s - th_rot) mod theta_dom!
    #   Therefore in the stator's physical view, the rotor IS rotated CCW by +th_rot!
    #   So theta_e = +p * th_rot, and i_k = i_d_pk*cos(theta_e - phi_k) - i_q_pk*sin(theta_e - phi_k)!
    n_sb = int(sector_meta["stator_mb_segments"])
    shift = shift_nodes % n_sb
    th_rot = shift * (theta_dom / n_sb)
    theta_e = pole_pairs * th_rot

    jz_by_tag: dict[int, float] = {}
    i_phase_map: dict[str, float] = {}
    if phase_currents_override is not None:
        has_current = any(abs(float(v)) > 1e-12 for v in phase_currents_override.values())
        for pe in phase_entries:
            name = pe["name"]
            i_k = float(phase_currents_override.get(name, 0.0))
            i_phase_map[name] = i_k
            for ltag, sgn in pe["layer_signs"]:
                jz_by_tag[int(ltag)] = float(sgn) * turns_per_coil * (i_k / parallel_paths) / layer_areas[int(ltag)]
    else:
        has_current = (abs(i_d_pk) > 1e-12) or (abs(i_q_pk) > 1e-12)
        for pe in phase_entries:
            name = pe["name"]
            phi_k = float(pe["phi_elec_rad"])
            i_k = i_d_pk * math.cos(theta_e - phi_k) - i_q_pk * math.sin(theta_e - phi_k)
            i_phase_map[name] = i_k
            for ltag, sgn in pe["layer_signs"]:
                jz_by_tag[int(ltag)] = float(sgn) * turns_per_coil * (i_k / parallel_paths) / layer_areas[int(ltag)]

    jz_lines = [
        f"  Jz[Region[{ltag}]] = Vector[0., 0., {jz:.10e}];"
        for ltag, jz in sorted(jz_by_tag.items())
    ]

    all_layer_tags = sorted(jz_by_tag.keys())
    in_end = TAG_SLOT_LAYER_IN_BASE + n_slots_dom - 1
    out_end = TAG_SLOT_LAYER_OUT_BASE + n_slots_dom - 1
    mag_end = TAG_MAGNET_BASE + n_mag_dom - 1

    # Flux linkage post-processing quantities for every coil layer
    flux_qty_lines = [
        f"      {{ Name az_{lt}; Value {{ Integral {{ [ CompZ[{{a}}] ]; In Region[{lt}]; Jacobian Vol; Integration Int_Mag; }} }} }}"
        for lt in all_layer_tags
    ]
    flux_print_lines = [
        f'      Print[ az_{lt}[Region[{lt}]], OnGlobal, Format Table, File "az_{lt}.txt" ];'
        for lt in all_layer_tags
    ]
    want_mags = extract_demag or return_magnet_elements
    demag_print_lines = (
        [
            f'      Print[ b, OnElementsOf Region[{int(seg["physical_tag"])}], Format Table, File "mag_b_{int(seg["physical_tag"])}.txt" ];'
            for seg in sector_meta["magnet_segments"]
        ]
        if want_mags
        else []
    )

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        msh_shifted = td_path / "shifted.msh"
        shift_info = build_shifted_sector_mesh(base_msh, sector_meta, shift, msh_shifted)

        mb_inner_group = (
            f"  MBInnerHi = Region[{TAG_MB_INNER_HI}];\n  MBInnerLo = Region[{TAG_MB_INNER_LO}];"
            if shift != 0
            else f"  MBInnerHi = Region[{TAG_MB_INNER_HI}];"
        )
        link_lo = (
            f"      {{ Region MBInnerLo; RegionRef RotorBndMB; Coefficient 1.; Function Rotate[XYZ[], 0, 0, {shift_info['ang_lo_rad']:.15f}]; }}"
            if shift != 0
            else ""
        )
        coil_galerkin = (
            "      Galerkin { [ -Jz[], {a} ]; In CoilsAll; Jacobian Vol; Integration Int_Mag; }"
            if has_current
            else ""
        )

        # Retry with stronger Newton damping if extreme SC point fails to converge on attempt 1
        attempts = [(35, 1e-6, 0.7), (60, 1e-6, 0.45), (100, 1e-6, 0.3)]
        converged = False
        niters = 0
        final_res = 1.0
        pro_path = td_path / "solve.pro"

        for max_it, it_tol, relax in attempts:
            pro_text = _build_sector_pro_text(
                in_end=in_end,
                out_end=out_end,
                mag_end=mag_end,
                mb_inner_group=mb_inner_group,
                b2_nu=b2_nu,
                nu0=nu0,
                nu_pm=nu_pm,
                hc_lines=hc_lines,
                jz_lines=jz_lines,
                theta_dom=theta_dom,
                ang_hi_rad=shift_info["ang_hi_rad"],
                link_lo=link_lo,
                coil_galerkin=coil_galerkin,
                max_it=max_it,
                it_tol=it_tol,
                relax=relax,
                flux_qty_lines=flux_qty_lines,
                flux_print_lines=flux_print_lines,
                demag_print_lines=demag_print_lines,
                export_iron_h=export_iron_h,
            )
            pro_path.write_text(pro_text, encoding="utf-8")
            proc = subprocess.run(
                ["getdp", str(pro_path), "-msh", str(msh_shifted), "-solve", "MagSta_nl", "-pos", "Out", "-v", "3"],
                cwd=td,
                capture_output=True,
                text=True,
                check=False,
            )
            log = proc.stdout + "\n" + proc.stderr
            m_conv = re.search(
                r"IterativeLoop\s+converged\s+\((\d+)\s+iterations?,\s+residual\s+([0-9.eE+-]+)\)",
                log,
                flags=re.IGNORECASE,
            )
            if proc.returncode == 0 and m_conv:
                niters = int(m_conv.group(1))
                final_res = float(m_conv.group(2))
                if final_res < tol:
                    converged = True
                    break
            m_nc = re.search(
                r"did NOT converge\s+\((\d+)\s+iterations?,\s+residual\s+([0-9.eE+-]+)\)",
                log,
                flags=re.IGNORECASE,
            )
            if m_nc:
                niters = int(m_nc.group(1))
                final_res = float(m_nc.group(2))

        if not converged:
            raise RuntimeError(
                f"GetDP failed to converge at shift={shift}, i_d={i_d_pk}, i_q={i_q_pk}, T={temp_c}C "
                f"(niters={niters}, residual={final_res:.3e})."
            )

        # 1. Exact phase flux linkages & amplitude-invariant Park d-q transform
        scale_psi = (sector_sym / parallel_paths) * stack_len * turns_per_coil
        az_avg: dict[int, float] = {
            lt: _parse_getdp_table_scalar(td_path / f"az_{lt}.txt") / layer_areas[lt]
            for lt in all_layer_tags
        }
        psi_phase_2d: dict[str, float] = {}
        psi_d_2d = 0.0
        psi_q_2d = 0.0
        for pe in phase_entries:
            name = pe["name"]
            phi_k = float(pe["phi_elec_rad"])
            psi_k = scale_psi * sum(float(sgn) * az_avg[int(lt)] for lt, sgn in pe["layer_signs"])
            psi_phase_2d[name] = psi_k
            psi_d_2d += psi_k * math.cos(theta_e - phi_k)
            psi_q_2d -= psi_k * math.sin(theta_e - phi_k)
        psi_d_2d *= 2.0 / num_phases
        psi_q_2d *= 2.0 / num_phases

        psi_d = psi_d_2d + l_ew_h * i_d_pk
        psi_q = psi_q_2d + l_ew_h * i_q_pk
        t_park = park_torque_nm(num_phases, pole_pairs, psi_d, psi_q, i_d_pk, i_q_pk)

        # 2. Arkkio volume-averaged air-gap torque on StatorAirgap annulus
        xc, yc, areas, bx, by = _parse_getdp_elements_b(td_path / "ag_b.txt")
        r_el = np.hypot(xc, yc)
        cos_t = xc / r_el
        sin_t = yc / r_el
        br_el = bx * cos_t + by * sin_t
        bt_el = -bx * sin_t + by * cos_t
        t_arkkio = arkkio_torque_nm(
            stack_length_m=stack_len,
            r_in_m=r_ag_in,
            r_out_m=r_ag_out,
            elem_r_m=r_el.tolist(),
            elem_br_t=br_el.tolist(),
            elem_bt_t=bt_el.tolist(),
            elem_area_m2=areas.tolist(),
            sector_symmetry=sector_sym,
        )

        # 3. StatorIron peak & P99 B_gross and recovered true steel B_steel
        fe_xc, fe_yc, fe_area, fe_bx, fe_by = _parse_getdp_elements_b(td_path / "fe_b.txt")
        fe_bmag = np.hypot(fe_bx, fe_by)
        b_gross_max = float(np.max(fe_bmag))
        b_gross_p99 = float(np.quantile(fe_bmag, 0.99))
        b_steel_max = _invert_b_gross_to_steel(b_gross_max, h_table, b_gross_table, k_st)
        b_steel_p99 = _invert_b_gross_to_steel(b_gross_p99, h_table, b_gross_table, k_st)

        # 3b. Optional constitutive B-H material-law check against solver-evaluated h_nl[{d a}]
        mat_law_dict: dict[str, Any] | None = None
        if export_iron_h:
            h_xc, h_yc, _, fe_hx, fe_hy = _parse_getdp_elements_b(td_path / "fe_h.txt")
            if len(fe_hx) != len(fe_bx) or not (np.allclose(fe_xc, h_xc) and np.allclose(fe_yc, h_yc)):
                raise RuntimeError("Exported fe_h.txt element coordinates do not match fe_b.txt.")
            fe_hmag = np.hypot(fe_hx, fe_hy)
            mat_audit = check_bh_material_law(
                fe_bmag.tolist(),
                fe_hmag.tolist(),
                [b2 for b2, _ in b2_nu],
                [nu for _, nu in b2_nu],
                max_rel_err_pct=1.0,
                min_saturated_b_t=float(min_saturated_b_t) if min_saturated_b_t is not None else None,
            )
            mat_law_dict = asdict(mat_audit)

        # 4. Optional magnet corner patch-averaged demagnetization H_opp & element extraction
        h_demag_patch: float | None = None
        h_demag_max: float | None = None
        mag_elems_payload: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]] | None = (
            {} if return_magnet_elements else None
        )
        if want_mags:
            h_opp_all: list[np.ndarray] = []
            area_all: list[np.ndarray] = []
            for seg in sector_meta["magnet_segments"]:
                tag = int(seg["physical_tag"])
                mx, my = mag_vec_by_tag[tag]
                m_xc, m_yc, m_areas, m_bx, m_by = _parse_getdp_elements_b(td_path / f"mag_b_{tag}.txt")
                if mag_elems_payload is not None:
                    mag_elems_payload[tag] = (m_xc, m_yc, m_areas, m_bx, m_by, mag_ang_by_tag[tag])
                if extract_demag:
                    b_par = m_bx * mx + m_by * my
                    br_seg = float(br_override_by_tag[tag]) if (br_override_by_tag and tag in br_override_by_tag) else br_t
                    h_opp = (br_seg - b_par) / (MU_0 * mu_r_pm)
                    h_opp_all.append(h_opp)
                    area_all.append(m_areas)
            if extract_demag and h_opp_all:
                h_cat = np.concatenate(h_opp_all)
                a_cat = np.concatenate(area_all)
                h_demag_max = float(np.max(h_cat))
                thresh = float(np.quantile(h_cat, 0.99))
                mask = h_cat >= thresh
                h_demag_patch = float(np.sum(h_cat[mask] * a_cat[mask]) / np.sum(a_cat[mask]))

        fields_payload: FieldExtractionPayload | None = None
        if return_iron_b or return_airgap_b or return_magnet_elements:
            fields_payload = FieldExtractionPayload(
                iron_xc=fe_xc if return_iron_b else None,
                iron_yc=fe_yc if return_iron_b else None,
                iron_area=fe_area if return_iron_b else None,
                iron_bx=fe_bx if return_iron_b else None,
                iron_by=fe_by if return_iron_b else None,
                ag_xc=xc if return_airgap_b else None,
                ag_yc=yc if return_airgap_b else None,
                ag_area=areas if return_airgap_b else None,
                ag_br=br_el if return_airgap_b else None,
                ag_bt=bt_el if return_airgap_b else None,
                mag_elems=mag_elems_payload,
            )

    return SingleSolveResult(
        shift_nodes=shift,
        theta_rot_mech_rad=th_rot,
        theta_rot_elec_rad=theta_e,
        i_d_pk_a=i_d_pk,
        i_q_pk_a=i_q_pk,
        temp_c=temp_c,
        psi_phase_2d_wb=psi_phase_2d,
        psi_d_2d_wb=psi_d_2d,
        psi_q_2d_wb=psi_q_2d,
        psi_d_wb=psi_d,
        psi_q_wb=psi_q,
        t_park_nm=t_park,
        t_arkkio_nm=t_arkkio,
        b_gross_max_t=b_gross_max,
        b_steel_max_t=b_steel_max,
        b_steel_p99_t=b_steel_p99,
        h_demag_patch_a_m=h_demag_patch,
        h_demag_max_a_m=h_demag_max,
        newton_iterations=niters,
        final_residual=final_res,
        converged=converged,
        solve_time_s=time.perf_counter() - t0,
        fields=fields_payload,
        material_law_audit=mat_law_dict,
    )


def _compute_layer_areas_from_msh(msh_path: Path, n_slots_dom: int) -> dict[int, float]:
    """Compute exact 2D area (m^2) of every coil layer physical tag directly from MSH v2.2."""
    nodes, elems = _read_msh_v22(msh_path)
    xy = {nid: (x, y) for nid, x, y, _ in nodes}
    target_tags = set(range(TAG_SLOT_LAYER_IN_BASE, TAG_SLOT_LAYER_IN_BASE + n_slots_dom)) | set(
        range(TAG_SLOT_LAYER_OUT_BASE, TAG_SLOT_LAYER_OUT_BASE + n_slots_dom)
    )
    areas: dict[int, float] = {t: 0.0 for t in target_tags}
    for etype, tags, conn in elems:
        if etype == 2 and tags and tags[0] in target_tags:
            x1, y1 = xy[conn[0]]
            x2, y2 = xy[conn[1]]
            x3, y3 = xy[conn[2]]
            areas[tags[0]] += 0.5 * abs((x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1))
    return areas


def _harmonic_thd(waveform: np.ndarray) -> dict[str, float]:
    """Compute fundamental peak, harmonics 3/5/7/11/13, and THD (%) of a full 360-deg_e signal."""
    n = len(waveform)
    spec = np.fft.rfft(waveform) * (2.0 / n)
    mags = np.abs(spec)
    h1 = float(mags[1])
    if h1 <= 1e-12:
        return {"fund_pk": 0.0, "thd_pct": 0.0}
    h_sq = float(np.sum(mags[2:] ** 2))
    thd_pct = math.sqrt(h_sq) / h1 * 100.0
    out: dict[str, float] = {"fund_pk": h1, "thd_pct": thd_pct}
    for k in (3, 5, 7, 11, 13):
        out[f"h{k}_pk"] = float(mags[k]) if k < len(mags) else 0.0
        out[f"h{k}_pct"] = (float(mags[k]) / h1 * 100.0) if k < len(mags) else 0.0
    return out


def _make_base_task(
    cfg: DesignRequirements,
    cand: CandidateMeshGeometry,
    sector_meta: dict[str, Any],
    base_msh_path: Path,
    b2_nu: list[tuple[float, float]],
    h_table: np.ndarray,
    b_gross_table: np.ndarray,
    layer_areas: dict[int, float],
    phase_entries: list[WindingPhaseEntry],
    l_ew_h: float,
) -> dict[str, Any]:
    return {
        "base_msh_path": str(base_msh_path),
        "sector_meta": sector_meta,
        "mu_r_pm": float(cfg.permanent_magnet.recoil_permeability_mu_r or 1.05),
        "k_st": float(cfg.stator_steel.stacking_factor_kst),
        "stack_length_m": float(cand.stack_length_m),
        "pole_pairs": int(cand.pole_pairs),
        "num_phases": int(cfg.electrical_operating_limits.num_phases),
        "turns_per_coil": int(cand.turns_per_coil),
        "parallel_paths": int(cand.parallel_paths),
        "l_ew_phase_h": float(l_ew_h),
        "b2_nu": b2_nu,
        "h_table": h_table.tolist(),
        "b_gross_table": b_gross_table.tolist(),
        "layer_areas": layer_areas,
        "phase_entries": [
            {
                "name": pe.name,
                "phi_elec_rad": pe.phi_elec_rad,
                "layer_signs": [list(pair) for pair in pe.layer_signs],
            }
            for pe in phase_entries
        ],
    }


def _compute_l_ew_h(cfg: DesignRequirements, cand: CandidateMeshGeometry, cand_json_path: Path) -> float:
    payload = json.loads(cand_json_path.read_text(encoding="utf-8"))
    k_cu_net = float(payload["k_cu_net"])
    wc = cfg.winding_and_cooling
    el = cfg.electrical_operating_limits
    # Compute turn copper area from slot geometry & k_cu_net consistent with analytical_baseline
    slot_body_w = float(payload["geom"]["slot_body_width_m"])
    slot_area_gross = slot_body_w * cand.slot_height_m
    a_cu_slot = k_cu_net * slot_area_gross
    layers = wc.coils_per_slot_layers or 2
    a_cu_turn = a_cu_slot / (layers * cand.turns_per_coil)
    ew = estimate_end_winding_rl(
        num_slots=cand.num_slots,
        pole_pairs=cand.pole_pairs,
        num_phases=el.num_phases,
        coil_span_slots=cand.coil_span_slots,
        turns_per_coil=cand.turns_per_coil,
        coils_per_slot_layers=layers,
        parallel_paths=cand.parallel_paths,
        airgap_diameter_m=cand.airgap_diameter_m,
        slot_height_m=cand.slot_height_m,
        stack_length_m=cand.stack_length_m,
        end_winding_overhang_m=cfg.rotor_core_and_shaft.overhang_length_m,
        a_cu_turn_m2=a_cu_turn,
        temp_c=wc.max_winding_hotspot_c,
        winding_type=cfg.machine_topology.winding_type,
        flux_direction=cfg.machine_topology.flux_direction,
    )
    return float(ew.l_ew_phase_h)


def measure_6phase_channel_inductances(
    base_task: dict[str, Any],
    *,
    temp_c: float,
    br_t: float,
    i_test_pk_a: float = 540.0,
) -> dict[str, float]:
    """Measure exact FEA single-channel self & mutual inductances (L_d1, M_d12, L_q1, M_q12).

    Excites Set 1 {A1, B1, C1} only while Set 2 {A2, B2, C2} stays open-circuited (0 A)
    at shift=0 (d-axis aligned with A1), and cross-checks L_d1 + M_d12 against balanced L_d.
    """
    if i_test_pk_a <= 0.0:
        raise ValueError("i_test_pk_a must be positive.")
    l_ew_h = float(base_task["l_ew_phase_h"])

    def _set_dq(psi_ph: dict[str, float], names: tuple[str, str, str], phis_deg: tuple[float, float, float]) -> tuple[float, float]:
        pd = 0.0
        pq = 0.0
        for name, phi_deg in zip(names, phis_deg):
            phi = math.radians(phi_deg)
            psi_k = psi_ph[name]
            pd += psi_k * math.cos(-phi)
            pq -= psi_k * math.sin(-phi)
        return (2.0 / 3.0) * pd, (2.0 / 3.0) * pq

    # Open-circuit reference at temp_c
    r_oc = _solve_worker(dict(base_task, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=0.0, temp_c=temp_c, br_t=br_t))
    psi_d1_oc, _ = _set_dq(r_oc.psi_phase_2d_wb, ("A1", "B1", "C1"), (0.0, 120.0, 240.0))
    psi_d2_oc, _ = _set_dq(r_oc.psi_phase_2d_wb, ("A2", "B2", "C2"), (30.0, 150.0, 270.0))

    # d-axis test on Set 1 only: i_d1 = -i_test, i_q1 = 0
    i_d_curr = {
        "A1": -i_test_pk_a,
        "B1": 0.5 * i_test_pk_a,
        "C1": 0.5 * i_test_pk_a,
        "A2": 0.0,
        "B2": 0.0,
        "C2": 0.0,
    }
    r_d = _solve_worker(
        dict(base_task, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=0.0, temp_c=temp_c, br_t=br_t, phase_currents_override=i_d_curr)
    )
    psi_d1, _ = _set_dq(r_d.psi_phase_2d_wb, ("A1", "B1", "C1"), (0.0, 120.0, 240.0))
    psi_d2, _ = _set_dq(r_d.psi_phase_2d_wb, ("A2", "B2", "C2"), (30.0, 150.0, 270.0))
    l_d1_2d = (psi_d1_oc - psi_d1) / i_test_pk_a
    m_d12 = (psi_d2_oc - psi_d2) / i_test_pk_a
    l_d1 = l_d1_2d + l_ew_h

    # q-axis test on Set 1 only: i_d1 = 0, i_q1 = +i_test (i_k = -i_q * sin(-phi_k))
    i_q_curr = {
        "A1": 0.0,
        "B1": i_test_pk_a * math.sin(math.radians(120.0)),
        "C1": i_test_pk_a * math.sin(math.radians(240.0)),
        "A2": 0.0,
        "B2": 0.0,
        "C2": 0.0,
    }
    r_q = _solve_worker(
        dict(base_task, shift_nodes=0, i_d_pk_a=0.0, i_q_pk_a=0.0, temp_c=temp_c, br_t=br_t, phase_currents_override=i_q_curr)
    )
    _, psi_q1 = _set_dq(r_q.psi_phase_2d_wb, ("A1", "B1", "C1"), (0.0, 120.0, 240.0))
    _, psi_q2 = _set_dq(r_q.psi_phase_2d_wb, ("A2", "B2", "C2"), (30.0, 150.0, 270.0))
    l_q1_2d = psi_q1 / i_test_pk_a
    m_q12 = psi_q2 / i_test_pk_a
    l_q1 = l_q1_2d + l_ew_h

    return {
        "temp_c": float(temp_c),
        "i_test_pk_a": float(i_test_pk_a),
        "psi_f_per_set_wb": float(0.5 * (psi_d1_oc + psi_d2_oc)),
        "l_d1_2d_h": float(l_d1_2d),
        "l_d1_h": float(l_d1),
        "m_d12_h": float(m_d12),
        "l_d_eff_balanced_h": float(l_d1 + m_d12),
        "l_q1_2d_h": float(l_q1_2d),
        "l_q1_h": float(l_q1),
        "m_q12_h": float(m_q12),
        "l_q_eff_balanced_h": float(l_q1 + m_q12),
    }


def build_full360_connected_mesh(
    base_full_msh_path: Path,
    full_meta: dict[str, Any],
    shift_nodes: int,
    out_msh_path: Path,
) -> dict[str, float]:
    """Connect full-360 RotorBndMB (1001) to StatorBndMB (1002) with alternating MovingBand triangles."""
    nodes, elems = _read_msh_v22(base_full_msh_path)
    node_xy = {nid: (x, y) for nid, x, y, _ in nodes}

    rotor_mb_nodes: set[int] = set()
    stator_mb_nodes: set[int] = set()
    for etype, tags, conn in elems:
        if etype == 1 and tags:
            if tags[0] == TAG_BND_ROTOR_MB:
                rotor_mb_nodes.update(conn)
            elif tags[0] == TAG_BND_STATOR_MB:
                stator_mb_nodes.update(conn)

    def _ang_key(nid: int) -> float:
        ang = math.atan2(node_xy[nid][1], node_xy[nid][0])
        return ang if ang >= -1e-12 else ang + 2.0 * math.pi

    r_ordered = sorted(rotor_mb_nodes, key=_ang_key)
    s_ordered = sorted(stator_mb_nodes, key=_ang_key)
    n_sb = int(full_meta["stator_mb_segments"])
    if len(r_ordered) != n_sb or len(s_ordered) != n_sb:
        raise ValueError(
            f"Expected {n_sb} closed-ring MB nodes on both sides, got rotor={len(r_ordered)}, stator={len(s_ordered)}."
        )

    shift = shift_nodes % n_sb
    th_rot = shift * (2.0 * math.pi / n_sb)

    # Rotate rotor nodes physically by +th_rot CCW (zero periodic links needed!)
    if shift != 0:
        c_rot, s_rot = math.cos(th_rot), math.sin(th_rot)
        # Collect all node IDs belonging to rotor surface regions
        rotor_phys = {
            TAG_ROTOR_HUB,
            TAG_ROTOR_SLEEVE,
            TAG_ROTOR_AIRGAP,
            TAG_MAGNET_ADHESIVE,
            TAG_BND_ROTOR_MB,
            TAG_BND_INNER,
        } | {int(seg["physical_tag"]) for seg in full_meta["magnet_segments"]}
        rotor_nids: set[int] = set()
        for etype, tags, conn in elems:
            if tags and tags[0] in rotor_phys:
                rotor_nids.update(conn)
        new_nodes: list[tuple[int, float, float, float]] = []
        for nid, x, y, z in nodes:
            if nid in rotor_nids:
                new_nodes.append((nid, x * c_rot - y * s_rot, x * s_rot + y * c_rot, z))
            else:
                new_nodes.append((nid, x, y, z))
        nodes = new_nodes
        # Re-align rotor MB index offset so r_ordered[(j - shift) % n_sb] faces s_ordered[j]
        r_ordered = [r_ordered[(j - shift) % n_sb] for j in range(n_sb)]

    for j in range(n_sb):
        jn = (j + 1) % n_sb
        r0, r1 = r_ordered[j], r_ordered[jn]
        s0, s1 = s_ordered[j], s_ordered[jn]
        if j % 2 == 0:
            elems.append((2, [TAG_MOVING_BAND, TAG_MOVING_BAND], [r0, s0, s1]))
            elems.append((2, [TAG_MOVING_BAND, TAG_MOVING_BAND], [r0, s1, r1]))
        else:
            elems.append((2, [TAG_MOVING_BAND, TAG_MOVING_BAND], [r0, s0, r1]))
            elems.append((2, [TAG_MOVING_BAND, TAG_MOVING_BAND], [s0, s1, r1]))

    _write_msh_v22(out_msh_path, nodes, elems)
    return {
        "shift_nodes": float(shift),
        "theta_rot_mech_rad": th_rot,
        "n_sb": float(n_sb),
    }


def solve_full360_fault_point(task: dict[str, Any]) -> Full360FaultSolveResult:
    """Solve one full-360 nonlinear 2D GetDP asymmetrical fault case (CASE-05 / CASE-07)."""
    t0 = time.perf_counter()
    label = str(task["label"])
    base_msh = Path(task["base_full_msh_path"])
    full_meta = task["full_meta"]
    shift_nodes = int(task.get("shift_nodes", 0))
    temp_c = float(task["temp_c"])
    br_t = float(task["br_t"])
    mu_r_pm = float(task["mu_r_pm"])
    k_st = float(task["k_st"])
    stack_len = float(task["stack_length_m"])
    turns_per_coil = int(task["turns_per_coil"])
    parallel_paths = int(task["parallel_paths"])
    b2_nu: list[tuple[float, float]] = task["b2_nu"]
    h_table = np.asarray(task["h_table"], dtype=float)
    b_gross_table = np.asarray(task["b_gross_table"], dtype=float)
    layer_areas: dict[int, float] = task["layer_areas"]
    phase_entries: list[dict[str, Any]] = task["phase_entries"]
    phase_currents_a: dict[str, float] = {k: float(v) for k, v in task["phase_currents_a"].items()}
    export_iron_h = bool(task.get("export_iron_h", True))
    min_saturated_b_t = task.get("min_saturated_b_t", None)
    tol = float(task.get("tol", 1e-6))

    n_slots_dom = int(full_meta["slot_count_in_mesh"])
    n_mag_dom = len(full_meta["magnet_segments"])
    n_sb = int(full_meta["stator_mb_segments"])
    shift = shift_nodes % n_sb
    th_rot = shift * (2.0 * math.pi / n_sb)
    r_ag_in = float(full_meta["radii_m"]["r_mb_stator"])
    r_ag_out = float(full_meta["radii_m"]["r_bore_sleeve_in"])

    nu0 = 1.0 / MU_0
    nu_pm = 1.0 / (MU_0 * mu_r_pm)
    hc_mag = br_t / (MU_0 * mu_r_pm)

    hc_lines: list[str] = []
    mag_ang_by_tag: dict[int, float] = {}
    for seg in full_meta["magnet_segments"]:
        tag = int(seg["physical_tag"])
        ang = math.radians(float(seg["m_global_angle_deg"])) + th_rot
        mx, my = math.cos(ang), math.sin(ang)
        mag_ang_by_tag[tag] = ang
        hc_lines.append(
            f"  hc[Region[{tag}]] = Vector[{hc_mag * mx:.10e}, {hc_mag * my:.10e}, 0.];"
        )

    jz_by_tag: dict[int, float] = {}
    for pe in phase_entries:
        name = pe["name"]
        i_k = phase_currents_a.get(name, 0.0)
        for ltag, sgn in pe["layer_signs"]:
            jz_by_tag[int(ltag)] = float(sgn) * turns_per_coil * (i_k / parallel_paths) / layer_areas[int(ltag)]
    jz_lines = [
        f"  Jz[Region[{ltag}]] = Vector[0., 0., {jz:.10e}];"
        for ltag, jz in sorted(jz_by_tag.items())
    ]

    in_end = TAG_SLOT_LAYER_IN_BASE + n_slots_dom - 1
    out_end = TAG_SLOT_LAYER_OUT_BASE + n_slots_dom - 1
    mag_end = TAG_MAGNET_BASE + n_mag_dom - 1
    mag_print_lines = [
        f'      Print[ b, OnElementsOf Region[{int(seg["physical_tag"])}], Format Table, File "mag_b_{int(seg["physical_tag"])}.txt" ];'
        for seg in full_meta["magnet_segments"]
    ]

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        msh_conn = td_path / "full_conn.msh"
        build_full360_connected_mesh(base_msh, full_meta, shift, msh_conn)

        attempts = [(45, 1e-6, 0.7), (70, 1e-6, 0.45), (100, 1e-6, 0.3)]
        converged = False
        niters = 0
        final_res = 1.0
        pro_path = td_path / "full_fault.pro"

        for max_it, it_tol, relax in attempts:
            pro_text = _build_full360_pro_text(
                in_end=in_end,
                out_end=out_end,
                mag_end=mag_end,
                b2_nu=b2_nu,
                nu0=nu0,
                nu_pm=nu_pm,
                hc_lines=hc_lines,
                jz_lines=jz_lines,
                max_it=max_it,
                it_tol=it_tol,
                relax=relax,
                mag_print_lines=mag_print_lines,
                export_iron_h=export_iron_h,
            )
            pro_path.write_text(pro_text, encoding="utf-8")
            proc = subprocess.run(
                ["getdp", str(pro_path), "-msh", str(msh_conn), "-solve", "MagSta_nl", "-pos", "Out", "-v", "3"],
                cwd=td,
                capture_output=True,
                text=True,
                check=False,
            )
            log = proc.stdout + "\n" + proc.stderr
            m_conv = re.search(
                r"IterativeLoop\s+converged\s+\((\d+)\s+iterations?,\s+residual\s+([0-9.eE+-]+)\)",
                log,
                flags=re.IGNORECASE,
            )
            if proc.returncode == 0 and m_conv:
                niters = int(m_conv.group(1))
                final_res = float(m_conv.group(2))
                if final_res < tol:
                    converged = True
                    break
            m_nc = re.search(
                r"did NOT converge\s+\((\d+)\s+iterations?,\s+residual\s+([0-9.eE+-]+)\)",
                log,
                flags=re.IGNORECASE,
            )
            if m_nc:
                niters = int(m_nc.group(1))
                final_res = float(m_nc.group(2))

        if not converged:
            raise RuntimeError(
                f"Full-360 GetDP fault '{label}' failed to converge (niters={niters}, residual={final_res:.3e})."
            )

        xc, yc, areas, bx, by = _parse_getdp_elements_b(td_path / "ag_b.txt")
        r_el = np.hypot(xc, yc)
        th_el = np.arctan2(yc, xc)
        cos_t = xc / r_el
        sin_t = yc / r_el
        br_el = bx * cos_t + by * sin_t
        bt_el = -bx * sin_t + by * cos_t
        t_arkkio = arkkio_torque_nm(
            stack_length_m=stack_len,
            r_in_m=r_ag_in,
            r_out_m=r_ag_out,
            elem_r_m=r_el.tolist(),
            elem_br_t=br_el.tolist(),
            elem_bt_t=bt_el.tolist(),
            elem_area_m2=areas.tolist(),
            sector_symmetry=1,
        )
        ump_fx, ump_fy, ump_mag = maxwell_stress_ump_force_n(
            stack_length_m=stack_len,
            r_in_m=r_ag_in,
            r_out_m=r_ag_out,
            elem_theta_rad=th_el.tolist(),
            elem_br_t=br_el.tolist(),
            elem_bt_t=bt_el.tolist(),
            elem_area_m2=areas.tolist(),
        )

        fe_xc, fe_yc, fe_area, fe_bx, fe_by = _parse_getdp_elements_b(td_path / "fe_b.txt")
        fe_bmag = np.hypot(fe_bx, fe_by)
        b_gross_max = float(np.max(fe_bmag))
        b_gross_p99 = float(np.quantile(fe_bmag, 0.99))
        b_steel_max = _invert_b_gross_to_steel(b_gross_max, h_table, b_gross_table, k_st)
        b_steel_p99 = _invert_b_gross_to_steel(b_gross_p99, h_table, b_gross_table, k_st)

        mat_law_dict: dict[str, Any] | None = None
        if export_iron_h:
            h_xc, h_yc, _, fe_hx, fe_hy = _parse_getdp_elements_b(td_path / "fe_h.txt")
            if len(fe_hx) != len(fe_bx) or not (np.allclose(fe_xc, h_xc) and np.allclose(fe_yc, h_yc)):
                raise RuntimeError(f"Full-360 '{label}': fe_h.txt element coordinates do not match fe_b.txt.")
            fe_hmag = np.hypot(fe_hx, fe_hy)
            mat_audit = check_bh_material_law(
                fe_bmag.tolist(),
                fe_hmag.tolist(),
                [b2 for b2, _ in b2_nu],
                [nu for _, nu in b2_nu],
                max_rel_err_pct=1.0,
                min_saturated_b_t=float(min_saturated_b_t) if min_saturated_b_t is not None else None,
            )
            mat_law_dict = asdict(mat_audit)

        mag_elems: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]] = {}
        for seg in full_meta["magnet_segments"]:
            tag = int(seg["physical_tag"])
            m_xc, m_yc, m_areas, m_bx, m_by = _parse_getdp_elements_b(td_path / f"mag_b_{tag}.txt")
            mag_elems[tag] = (m_xc, m_yc, m_areas, m_bx, m_by, mag_ang_by_tag[tag])

    return Full360FaultSolveResult(
        label=label,
        shift_nodes=shift,
        theta_rot_mech_rad=th_rot,
        temp_c=temp_c,
        phase_currents_a=phase_currents_a,
        t_arkkio_nm=t_arkkio,
        ump_fx_n=ump_fx,
        ump_fy_n=ump_fy,
        ump_mag_n=ump_mag,
        b_gross_max_t=b_gross_max,
        b_steel_max_t=b_steel_max,
        b_steel_p99_t=b_steel_p99,
        iron_xc=fe_xc,
        iron_yc=fe_yc,
        iron_area=fe_area,
        iron_bx=fe_bx,
        iron_by=fe_by,
        mag_elems=mag_elems,
        newton_iterations=niters,
        final_residual=final_res,
        converged=converged,
        solve_time_s=time.perf_counter() - t0,
        material_law_audit=mat_law_dict,
    )


def _parse_getdp_complex_scalar(path: Path) -> complex:
    text = path.read_text(encoding="utf-8").strip()
    if not text:
        raise ValueError(f"Empty GetDP complex table: {path}")
    parts = [float(v) for v in text.splitlines()[-1].split()]
    if len(parts) >= 3:
        return complex(parts[1], parts[2])
    if len(parts) == 2:
        return complex(parts[1], 0.0)
    raise ValueError(f"Unexpected GetDP complex table row in {path}: {parts}")


def solve_frozen_rotor_av_eddy(
    base_task: dict[str, Any],
    *,
    frequency_hz: float,
    i_ripple_pk_a: float,
    sigma_magnet_s_m: float,
    sigma_sleeve_s_m: float,
    mu_r_iron_frozen: float = 250.0,
) -> FrozenRotorAvEddyResult:
    """Solve 2D time-harmonic a-v eddy-current FEA enforcing zero net current per magnet segment."""
    t0 = time.perf_counter()
    if frequency_hz <= 0.0 or i_ripple_pk_a < 0.0 or sigma_magnet_s_m <= 0.0 or sigma_sleeve_s_m <= 0.0:
        raise ValueError("Invalid frequency, ripple current, or conductivity for a-v eddy solve.")

    base_msh = Path(base_task["base_msh_path"])
    sector_meta = base_task["sector_meta"]
    mu_r_pm = float(base_task["mu_r_pm"])
    stack_len = float(base_task["stack_length_m"])
    turns_per_coil = int(base_task["turns_per_coil"])
    parallel_paths = int(base_task["parallel_paths"])
    layer_areas: dict[int, float] = base_task["layer_areas"]
    phase_entries: list[dict[str, Any]] = base_task["phase_entries"]

    sector_sym = int(sector_meta["sector_symmetry"])
    n_slots_dom = int(sector_meta["slot_count_in_mesh"])
    n_mag_dom = len(sector_meta["magnet_segments"])
    mag_tags = [int(seg["physical_tag"]) for seg in sector_meta["magnet_segments"]]
    theta_dom = 2.0 * math.pi / sector_sym

    nu0 = 1.0 / MU_0
    nu_pm = 1.0 / (MU_0 * mu_r_pm)
    nu_fe = 1.0 / (MU_0 * mu_r_iron_frozen)
    in_end = TAG_SLOT_LAYER_IN_BASE + n_slots_dom - 1
    out_end = TAG_SLOT_LAYER_OUT_BASE + n_slots_dom - 1
    mag_end = TAG_MAGNET_BASE + n_mag_dom - 1

    # Balanced q-axis ripple current phasor (worst tangential air-gap ripple wave onto magnet face)
    jz_lines: list[str] = []
    for pe in phase_entries:
        phi_k = float(pe["phi_elec_rad"])
        # Complex peak phasor exp(-j * phi_k) produces travelling ripple wave
        jr = i_ripple_pk_a * math.cos(-phi_k)
        ji = i_ripple_pk_a * math.sin(-phi_k)
        for ltag, sgn in pe["layer_signs"]:
            scale = float(sgn) * turns_per_coil / (parallel_paths * layer_areas[int(ltag)])
            jz_lines.append(
                f"  Jz[Region[{int(ltag)}]] = Complex[{scale * jr:.10e}, {scale * ji:.10e}] * Vector[0., 0., 1.];"
            )

    loss_qty_lines = [
        f"      {{ Name p_m{t}; Value {{ Integral {{ [ 0.5 * sigma[] * SquNorm[ -Complex[0, 2*Pi*{frequency_hz:.6f}] * {{a}} - {{u}} ] ]; In Region[{t}]; Jacobian Vol; Integration Int_Mag; }} }} }}"
        for t in mag_tags
    ]
    loss_qty_lines.append(
        f"      {{ Name p_slv; Value {{ Integral {{ [ 0.5 * sigma[] * SquNorm[ -Complex[0, 2*Pi*{frequency_hz:.6f}] * {{a}} - {{u}} ] ]; In RotorSleeve; Jacobian Vol; Integration Int_Mag; }} }} }}"
    )
    loss_print_lines = [
        f'      Print[ p_m{t}[Region[{t}]], OnGlobal, Format Table, File "p_m{t}.txt" ];'
        for t in mag_tags
    ]
    loss_print_lines.append('      Print[ p_slv[RotorSleeve], OnGlobal, Format Table, File "p_slv.txt" ];')

    # Print global current I on every conducting region to verify |I_net| ~ 0
    inet_print_lines = [
        f'      Print[ I[Region[{t}]], OnRegion Region[{t}], Format Table, File "inet_m{t}.txt" ];'
        for t in mag_tags
    ]
    inet_print_lines.append(
        '      Print[ I[RotorSleeve], OnRegion RotorSleeve, Format Table, File "inet_slv.txt" ];'
    )

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        msh_shifted = td_path / "av_shifted.msh"
        build_shifted_sector_mesh(base_msh, sector_meta, 0, msh_shifted)

        pro_text = f"""
Group {{
  RotorHub = Region[{TAG_ROTOR_HUB}];
  RotorSleeve = Region[{TAG_ROTOR_SLEEVE}];
  RotorAirgap = Region[{TAG_ROTOR_AIRGAP}];
  StatorAirgap = Region[{TAG_STATOR_AIRGAP}];
  StatorBoreSleeve = Region[{TAG_STATOR_BORE_SLEEVE}];
  StatorIron = Region[{TAG_STATOR_IRON}];
  SlotOpening = Region[{TAG_SLOT_OPENING}];
  SlotWedge = Region[{TAG_SLOT_WEDGE}];
  SlotLiner = Region[{TAG_SLOT_LINER}];
  MagnetAdhesive = Region[{TAG_MAGNET_ADHESIVE}];
  MovingBand = Region[{TAG_MOVING_BAND}];
  Magnets = Region[{{{TAG_MAGNET_BASE}:{mag_end}}}];
  CoilsIn = Region[{{{TAG_SLOT_LAYER_IN_BASE}:{in_end}}}];
  CoilsOut = Region[{{{TAG_SLOT_LAYER_OUT_BASE}:{out_end}}}];
  CoilsAll = Region[{{CoilsIn, CoilsOut}}];

  RotorBndMB = Region[{TAG_BND_ROTOR_MB}];
  OuterBnd = Region[{TAG_BND_OUTER}];
  InnerBnd = Region[{TAG_BND_INNER}];
  MasterRotorBnd = Region[{TAG_BND_MASTER_ROTOR}];
  SlaveRotorBnd = Region[{TAG_BND_SLAVE_ROTOR}];
  MasterStatorBnd = Region[{TAG_BND_MASTER_STATOR}];
  SlaveStatorBnd = Region[{TAG_BND_SLAVE_STATOR}];
  MBInnerHi = Region[{TAG_MB_INNER_HI}];

  Domain_Cond = Region[{{Magnets, RotorSleeve}}];
  Domain_Air = Region[{{RotorHub, RotorAirgap, StatorAirgap, StatorBoreSleeve, SlotOpening, SlotWedge, SlotLiner, MagnetAdhesive, CoilsAll, MovingBand}}];
  Domain_Mag = Region[{{StatorIron, Domain_Air, Domain_Cond}}];
}}

Function {{
  nu[Domain_Air] = {nu0:.10e};
  nu[RotorSleeve] = {nu0:.10e};
  nu[Magnets] = {nu_pm:.10e};
  nu[StatorIron] = {nu_fe:.10e};
  sigma[Magnets] = {sigma_magnet_s_m:.10e};
  sigma[RotorSleeve] = {sigma_sleeve_s_m:.10e};
{chr(10).join(jz_lines)}
}}

Jacobian {{
  {{ Name Vol; Case {{ {{ Region All; Jacobian Sur; }} }} }}
}}

Integration {{
  {{ Name Int_Mag; Case {{ {{ Type Gauss; Case {{ {{ GeoElement Triangle; NumberOfPoints 3; }} }} }} }} }}
}}

Constraint {{
  {{ Name Mag_BC; Type Assign;
    Case {{
      {{ Region OuterBnd; Value 0.; }}
      {{ Region InnerBnd; Value 0.; }}
    }}
  }}
  {{ Name Mag_Periodic; Type LinkCplx;
    Case {{
      {{ Region SlaveStatorBnd; RegionRef MasterStatorBnd; Coefficient 1.; Function Rotate[XYZ[], 0, 0, {-theta_dom:.15f}]; }}
      {{ Region SlaveRotorBnd; RegionRef MasterRotorBnd; Coefficient 1.; Function Rotate[XYZ[], 0, 0, {-theta_dom:.15f}]; }}
      {{ Region MBInnerHi; RegionRef RotorBndMB; Coefficient 1.; Function Rotate[XYZ[], 0, 0, 0.]; }}
    }}
  }}
  {{ Name ZeroNetI; Type Assign;
    Case {{
      {{ Region Magnets; Value 0.; }}
      {{ Region RotorSleeve; Value 0.; }}
    }}
  }}
}}

FunctionSpace {{
  {{ Name Hcurl_a; Type Form1P;
    BasisFunction {{
      {{ Name se; NameOfCoef ae; Function BF_PerpendicularEdge; Support Domain_Mag; Entity NodesOf[ All ]; }}
    }}
    Constraint {{
      {{ NameOfCoef ae; EntityType NodesOf; NameOfConstraint Mag_BC; }}
      {{ NameOfCoef ae; EntityType NodesOf; NameOfConstraint Mag_Periodic; }}
    }}
  }}
  {{ Name Hregion_u; Type Form1P;
    BasisFunction {{
      {{ Name sr; NameOfCoef ur; Function BF_RegionZ; Support Domain_Cond; Entity Domain_Cond; }}
    }}
    GlobalQuantity {{
      {{ Name U; Type AliasOf; NameOfCoef ur; }}
      {{ Name I; Type AssociatedWith; NameOfCoef ur; }}
    }}
    Constraint {{
      {{ NameOfCoef I; NameOfConstraint ZeroNetI; }}
    }}
  }}
}}

Formulation {{
  {{ Name MagDyn_av; Type FemEquation;
    Quantity {{
      {{ Name a; Type Local; NameOfSpace Hcurl_a; }}
      {{ Name u; Type Local; NameOfSpace Hregion_u; }}
      {{ Name I; Type Global; NameOfSpace Hregion_u [I]; }}
      {{ Name U; Type Global; NameOfSpace Hregion_u [U]; }}
    }}
    Equation {{
      Galerkin {{ [ nu[] * Dof{{d a}}, {{d a}} ]; In Domain_Mag; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ DtDof [ sigma[] * Dof{{a}}, {{a}} ]; In Domain_Cond; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ sigma[] * Dof{{u}}, {{a}} ]; In Domain_Cond; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ DtDof [ sigma[] * Dof{{a}}, {{u}} ]; In Domain_Cond; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ sigma[] * Dof{{u}}, {{u}} ]; In Domain_Cond; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ -Jz[], {{a}} ]; In CoilsAll; Jacobian Vol; Integration Int_Mag; }}
      GlobalTerm {{ [ Dof{{I}}, {{U}} ]; In Domain_Cond; }}
    }}
  }}
}}

Resolution {{
  {{ Name MagDyn_av;
    System {{ {{ Name A; NameOfFormulation MagDyn_av; Type Complex; Frequency {frequency_hz:.6f}; }} }}
    Operation {{
      Generate[A]; Solve[A]; SaveSolution[A];
    }}
  }}
}}

PostProcessing {{
  {{ Name MagDyn_av; NameOfFormulation MagDyn_av;
    Quantity {{
      {{ Name I; Value {{ Integral {{ [ -sigma[] * ( Complex[0, 2*Pi*{frequency_hz:.6f}] * CompZ[{{a}}] + CompZ[{{u}}] ) ]; In Domain_Cond; Jacobian Vol; Integration Int_Mag; }} }} }}
{chr(10).join(loss_qty_lines)}
    }}
  }}
}}

PostOperation {{
  {{ Name Out; NameOfPostProcessing MagDyn_av;
    Operation {{
{chr(10).join(loss_print_lines)}
{chr(10).join(inet_print_lines)}
    }}
  }}
}}
"""
        pro_path = td_path / "av_eddy.pro"
        pro_path.write_text(pro_text, encoding="utf-8")
        proc = subprocess.run(
            ["getdp", str(pro_path), "-msh", str(msh_shifted), "-solve", "MagDyn_av", "-pos", "Out", "-v", "2"],
            cwd=td,
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            raise RuntimeError(
                f"GetDP a-v eddy solve failed at f={frequency_hz} Hz:\n{proc.stdout}\n{proc.stderr}"
            )

        scale_full = stack_len * sector_sym
        p_by_tag: dict[int, float] = {}
        i_by_tag: dict[int, complex] = {}
        for t in mag_tags:
            p_by_tag[t] = scale_full * _parse_getdp_table_scalar(td_path / f"p_m{t}.txt")
            i_by_tag[t] = _parse_getdp_complex_scalar(td_path / f"inet_m{t}.txt")
        p_slv = scale_full * _parse_getdp_table_scalar(td_path / "p_slv.txt")
        i_slv = _parse_getdp_complex_scalar(td_path / "inet_slv.txt")
        i_by_tag[TAG_ROTOR_SLEEVE] = i_slv
        max_inet = max(abs(v) for v in i_by_tag.values())

    return FrozenRotorAvEddyResult(
        frequency_hz=float(frequency_hz),
        i_ripple_pk_a=float(i_ripple_pk_a),
        p_mag_eddy_2d_w=float(sum(p_by_tag.values())),
        p_sleeve_eddy_2d_w=float(p_slv),
        p_mag_eddy_by_tag_w=p_by_tag,
        max_abs_net_current_a=float(max_inet),
        net_currents_by_tag_a=i_by_tag,
        converged=True,
        solve_time_s=time.perf_counter() - t0,
    )


def probe_solver_bh_table(
    pro_text: str,
    b2_nu: Sequence[tuple[float, float]],
    work_dir: Path | None = None,
) -> dict[str, Any]:
    """Extract the B-H lookup lines directly from a solver .pro file and probe nu_iron in GetDP."""
    import gmsh

    if "{BH_B2(), BH_Nu()}" in pro_text:
        raise AssertionError("Detected forbidden non-interleaved table layout '{BH_B2(), BH_Nu()}' in .pro text.")
    if "ListAlt[BH_B2(), BH_Nu()]" not in pro_text:
        raise AssertionError("Missing required interleaved table layout 'ListAlt[BH_B2(), BH_Nu()]' in .pro text.")

    m_b2 = re.search(r"^\s*(BH_B2\s*=\s*List\[[^\n]*?\];)\s*$", pro_text, flags=re.MULTILINE)
    m_nu = re.search(r"^\s*(BH_Nu\s*=\s*List\[[^\n]*?\];)\s*$", pro_text, flags=re.MULTILINE)
    m_alt = re.search(r"^\s*(BH_B2Nu\s*=\s*ListAlt\[[^\n]*?\];)\s*$", pro_text, flags=re.MULTILINE)
    m_fn = re.search(r"^\s*(nu_iron\[\]\s*=\s*InterpolationLinear\[[^\n]*?;\s*)$", pro_text, flags=re.MULTILINE)
    if not (m_b2 and m_nu and m_alt and m_fn):
        raise ValueError("Could not extract BH_B2 / BH_Nu / BH_B2Nu / nu_iron[] lines from solver .pro text.")

    b2_arr = np.asarray([p[0] for p in b2_nu], dtype=float)
    nu_arr = np.asarray([p[1] for p in b2_nu], dtype=float)
    b_lo = math.sqrt(float(b2_arr[0]))
    b_hi = math.sqrt(float(b2_arr[-1]))
    # Fixed linear / knee / above-knee points + knot midpoints strictly inside table bounds
    anchor_b = [0.5, 1.2, 1.5, 2.0, 2.15, 2.3, 2.5, 3.0, 5.0]
    midpoints = [math.sqrt(0.5 * (float(b2_arr[i]) + float(b2_arr[i + 1]))) for i in range(len(b2_arr) - 1)]
    probe_b_vals = sorted(
        {round(v, 6) for v in (*anchor_b, *midpoints) if b_lo < v < b_hi}
    )

    table_block = (
        f"  {m_b2.group(1)}\n"
        f"  {m_nu.group(1)}\n"
        f"  {m_alt.group(1)}\n"
        f"  {m_fn.group(1)}\n"
    )

    def _exec(td_path: Path) -> dict[str, Any]:
        td_path.mkdir(parents=True, exist_ok=True)
        msh_path = td_path / "probe.msh"
        pro_path = td_path / "probe.pro"

        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        try:
            gmsh.model.add("solver_nu_probe")
            p1 = gmsh.model.geo.addPoint(0.0, 0.0, 0.0, 2.0)
            p2 = gmsh.model.geo.addPoint(1.0, 0.0, 0.0, 2.0)
            p3 = gmsh.model.geo.addPoint(0.0, 1.0, 0.0, 2.0)
            l1 = gmsh.model.geo.addLine(p1, p2)
            l2 = gmsh.model.geo.addLine(p2, p3)
            l3 = gmsh.model.geo.addLine(p3, p1)
            s1 = gmsh.model.geo.addPlaneSurface([gmsh.model.geo.addCurveLoop([l1, l2, l3])])
            gmsh.model.geo.synchronize()
            gmsh.model.addPhysicalGroup(2, [s1], tag=1, name="Probe")
            gmsh.option.setNumber("Mesh.MshFileVersion", 2.2)
            gmsh.model.mesh.generate(2)
            gmsh.write(str(msh_path))
        finally:
            gmsh.finalize()

        pp_terms = "\n".join(
            f"      {{ Name nu_{i}; Value {{ Integral {{ [ nu_iron[Vector[{b:.10e}, 0., 0.]] * 2. ]; "
            "In Probe; Jacobian Vol; Integration Int_P; } } }"
            for i, b in enumerate(probe_b_vals)
        )
        po_lines = "\n".join(
            f'      Print[ nu_{i}[Probe], OnGlobal, Format SimpleTable, File "nu_{i}.txt" ];'
            for i in range(len(probe_b_vals))
        )
        probe_pro = f"""
Group {{ Probe = Region[1]; }}
Function {{
{table_block}}}
Jacobian {{ {{ Name Vol; Case {{ {{ Region All; Jacobian Sur; }} }} }} }}
Integration {{ {{ Name Int_P; Case {{ {{ Type Gauss; Case {{ {{ GeoElement Triangle; NumberOfPoints 1; }} }} }} }} }} }}
FunctionSpace {{
  {{ Name FS; Type Form0;
    BasisFunction {{ {{ Name sn; NameOfCoef vn; Function BF_Node; Support Probe; Entity NodesOf[All]; }} }}
  }}
}}
Formulation {{
  {{ Name Dummy; Type FemEquation;
    Quantity {{ {{ Name v; Type Local; NameOfSpace FS; }} }}
    Equation {{ Galerkin {{ [ Dof{{v}}, {{v}} ]; In Probe; Jacobian Vol; Integration Int_P; }} }}
  }}
}}
Resolution {{
  {{ Name ProbeRes; System {{ {{ Name S; NameOfFormulation Dummy; }} }} Operation {{ Generate[S]; }} }}
}}
PostProcessing {{
  {{ Name ProbePP; NameOfFormulation Dummy;
    Quantity {{
{pp_terms}
    }}
  }}
}}
PostOperation {{
  {{ Name ProbePO; NameOfPostProcessing ProbePP;
    Operation {{
{po_lines}
    }}
  }}
}}
"""
        pro_path.write_text(probe_pro, encoding="utf-8")
        proc = subprocess.run(
            ["getdp", str(pro_path), "-msh", str(msh_path), "-solve", "ProbeRes", "-pos", "ProbePO", "-v", "2"],
            cwd=td_path,
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            raise RuntimeError(f"GetDP nu_iron probe failed (rc={proc.returncode}): {proc.stdout}\n{proc.stderr}")

        max_err_pct = 0.0
        samples: list[dict[str, float]] = []
        anchor_set = {round(v, 6) for v in anchor_b}
        for i, b_val in enumerate(probe_b_vals):
            got = float((td_path / f"nu_{i}.txt").read_text(encoding="utf-8").strip().split()[-1])
            exp = float(np.interp(b_val * b_val, b2_arr, nu_arr))
            rel_err = abs(got - exp) / max(abs(exp), 1e-12) * 100.0
            max_err_pct = max(max_err_pct, rel_err)
            if round(b_val, 6) in anchor_set:
                samples.append({
                    "b_gross_t": float(b_val),
                    "nu_getdp_m_h": float(got),
                    "nu_numpy_m_h": float(exp),
                    "rel_err_pct": float(rel_err),
                })

        return {
            "n_probes": len(probe_b_vals),
            "max_rel_err_pct": float(max_err_pct),
            "passed": bool(max_err_pct < 0.1),
            "samples": samples,
        }

    if work_dir is not None:
        return _exec(Path(work_dir))
    with tempfile.TemporaryDirectory() as td:
        return _exec(Path(td))


def check_saturated_ampere_mmf(
    *,
    fe_xc: np.ndarray,
    fe_yc: np.ndarray,
    fe_area: np.ndarray,
    fe_bx: np.ndarray,
    fe_by: np.ndarray,
    h_table: np.ndarray,
    b_gross_table: np.ndarray,
    r_lip_out_m: float,
    r_slot_bot_m: float,
    r_stator_od_m: float,
    num_slots: int,
    sector_symmetry: int,
    pole_pairs: int,
    ni_slot_max_a: float,
    mmf_magnet_a: float,
    n_rad_slices: int = 10,
) -> dict[str, Any]:
    """Verify tooth/yoke MMF drop implied by exported B and source B_gross(H) vs slot ampere-turns."""
    r = np.hypot(fe_xc, fe_yc)
    th = np.mod(np.arctan2(fe_yc, fe_xc), 2.0 * math.pi)
    theta_dom = 2.0 * math.pi / sector_symmetry
    slot_pitch = 2.0 * math.pi / num_slots
    n_teeth = num_slots // sector_symmetry

    b_mag = np.hypot(fe_bx, fe_by)
    h_src = np.interp(b_mag, b_gross_table, h_table)
    cos_t = fe_xc / np.maximum(r, 1e-12)
    sin_t = fe_yc / np.maximum(r, 1e-12)
    b_r = fe_bx * cos_t + fe_by * sin_t
    b_t = -fe_bx * sin_t + fe_by * cos_t
    h_r = h_src * (b_r / np.maximum(b_mag, 1e-12))
    h_t = h_src * (b_t / np.maximum(b_mag, 1e-12))

    # Teeth are centered at k * slot_pitch (tooth 0 wraps across theta = 0 / theta_dom)
    th_shifted = np.mod(th + 0.5 * slot_pitch, theta_dom)
    dr = (r_slot_bot_m - r_lip_out_m) / n_rad_slices

    tooth_mmf_signed: list[float] = []
    tooth_mmf_mag: list[float] = []
    for k in range(n_teeth):
        th_lo = k * slot_pitch
        th_hi = (k + 1) * slot_pitch
        in_tooth = (th_shifted >= th_lo) & (th_shifted < th_hi) & (r >= r_lip_out_m) & (r <= r_slot_bot_m)
        mmf_s = 0.0
        mmf_m = 0.0
        for s_idx in range(n_rad_slices):
            r_lo = r_lip_out_m + s_idx * dr
            r_hi = r_lo + dr
            sl = in_tooth & (r >= r_lo) & (r < r_hi)
            if np.any(sl):
                a_sum = float(np.sum(fe_area[sl]))
                mmf_s += float(np.sum(h_r[sl] * fe_area[sl]) / a_sum) * dr
                mmf_m += float(np.sum(h_src[sl] * fe_area[sl]) / a_sum) * dr
        tooth_mmf_signed.append(abs(mmf_s))
        tooth_mmf_mag.append(mmf_m)

    # Stator yoke MMF over one pole pitch (r > r_slot_bot_m)
    poles_in_dom = (2 * pole_pairs) // sector_symmetry
    pole_pitch = math.pi / pole_pairs
    n_yoke_bins_per_pole = 12
    d_th_yoke = pole_pitch / n_yoke_bins_per_pole
    r_yoke_mid = 0.5 * (r_slot_bot_m + r_stator_od_m)
    yoke_mmfs: list[float] = []
    for p_idx in range(poles_in_dom):
        p_lo = p_idx * pole_pitch
        mmf_y = 0.0
        for b_idx in range(n_yoke_bins_per_pole):
            a_lo = p_lo + b_idx * d_th_yoke
            a_hi = a_lo + d_th_yoke
            in_bin = (r > r_slot_bot_m) & (th >= a_lo) & (th < a_hi)
            if np.any(in_bin):
                a_sum = float(np.sum(fe_area[in_bin]))
                mmf_y += float(np.sum(h_t[in_bin] * fe_area[in_bin]) / a_sum) * r_yoke_mid * d_th_yoke
        yoke_mmfs.append(abs(mmf_y))

    mmf_tooth_signed_max = float(max(tooth_mmf_signed)) if tooth_mmf_signed else 0.0
    mmf_tooth_mag_max = float(max(tooth_mmf_mag)) if tooth_mmf_mag else 0.0
    mmf_yoke_pole = float(max(yoke_mmfs)) if yoke_mmfs else 0.0
    ratio = mmf_tooth_mag_max / max(ni_slot_max_a, 1e-12)
    passed = bool(mmf_tooth_mag_max < ni_slot_max_a)
    return {
        "ni_slot_max_a": float(ni_slot_max_a),
        "mmf_magnet_a": float(mmf_magnet_a),
        "mmf_tooth_signed_max_a": mmf_tooth_signed_max,
        "mmf_tooth_mag_max_a": mmf_tooth_mag_max,
        "mmf_yoke_pole_a": mmf_yoke_pole,
        "tooth_to_slot_ni_ratio": float(ratio),
        "passed": passed,
    }


def verify_both_solvers_material_law(
    project_root: Path | str | None = None,
    *,
    i_q_test_pk_a: float = 540.0,
    min_saturated_b_t: float = 2.0,
) -> dict[str, Any]:
    """Run B-H table probe, solver-exported (B, H) check & Ampere MMF check on BOTH solvers."""
    root = Path(project_root).resolve() if project_root is not None else Path(__file__).resolve().parents[2]
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand_path = root / DEFAULT_CANDIDATE_PATH
    cand = load_candidate_geometry(cand_path)
    meta_all = json.loads((root / DEFAULT_METADATA_PATH).read_text(encoding="utf-8"))
    sector_meta = meta_all["sector"]
    full_meta = meta_all["full_360"]
    base_sector_msh = root / DEFAULT_SECTOR_MSH_PATH
    base_full_msh = root / DEFAULT_FULL_MSH_PATH

    pm = cfg.permanent_magnet
    el = cfg.electrical_operating_limits
    t_hot = float(pm.t_magnet_max_c)
    br_hot = float(pm.remanence_br_tmax_t)
    mu_r_pm = float(pm.recoil_permeability_mu_r or 1.05)
    k_st = float(cfg.stator_steel.stacking_factor_kst)

    bh_csv = resolve_catalog_csvs(root, cfg.stator_steel.catalog_id)["bh"]
    b2_nu, h_table, b_gross_table = _build_bh_nu_table(bh_csv, k_st)
    l_ew_h = _compute_l_ew_h(cfg, cand, cand_path)

    # Peak slot ampere-turns at i_q_test_pk_a (2 layers, turns_per_coil / parallel_paths)
    ni_slot_max_a = 2.0 * cand.turns_per_coil * (i_q_test_pk_a / cand.parallel_paths)
    mmf_magnet_a = (br_hot / (MU_0 * mu_r_pm)) * cand.magnet_thickness_m

    # --- 1. Sector solver ---
    sec_areas = _compute_layer_areas_from_msh(base_sector_msh, int(sector_meta["slot_count_in_mesh"]))
    sec_phases = build_winding_phase_map(cand, el.num_phases, int(sector_meta["sector_symmetry"]))
    sec_base_task = _make_base_task(
        cfg, cand, sector_meta, base_sector_msh, b2_nu, h_table, b_gross_table, sec_areas, sec_phases, l_ew_h
    )
    sec_pro = _build_sector_pro_text(
        in_end=TAG_SLOT_LAYER_IN_BASE + int(sector_meta["slot_count_in_mesh"]) - 1,
        out_end=TAG_SLOT_LAYER_OUT_BASE + int(sector_meta["slot_count_in_mesh"]) - 1,
        mag_end=TAG_MAGNET_BASE + len(sector_meta["magnet_segments"]) - 1,
        mb_inner_group=f"  MBInnerHi = Region[{TAG_MB_INNER_HI}];",
        b2_nu=b2_nu,
        nu0=1.0 / MU_0,
        nu_pm=1.0 / (MU_0 * mu_r_pm),
        hc_lines=[],
        jz_lines=[],
        theta_dom=2.0 * math.pi / int(sector_meta["sector_symmetry"]),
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
    sec_probe = probe_solver_bh_table(sec_pro, b2_nu)
    r_sec = _solve_worker(
        dict(
            sec_base_task,
            shift_nodes=0,
            i_d_pk_a=0.0,
            i_q_pk_a=i_q_test_pk_a,
            temp_c=t_hot,
            br_t=br_hot,
            return_iron_b=True,
            export_iron_h=True,
            min_saturated_b_t=min_saturated_b_t,
        )
    )
    assert r_sec.fields is not None and r_sec.fields.iron_xc is not None
    assert r_sec.material_law_audit is not None
    sec_radii = sector_meta["radii_m"]
    sec_ampere = check_saturated_ampere_mmf(
        fe_xc=r_sec.fields.iron_xc,
        fe_yc=r_sec.fields.iron_yc,  # type: ignore[arg-type]
        fe_area=r_sec.fields.iron_area,  # type: ignore[arg-type]
        fe_bx=r_sec.fields.iron_bx,  # type: ignore[arg-type]
        fe_by=r_sec.fields.iron_by,  # type: ignore[arg-type]
        h_table=h_table,
        b_gross_table=b_gross_table,
        r_lip_out_m=float(sec_radii["r_lip_out"]),
        r_slot_bot_m=float(sec_radii["r_slot_bot"]),
        r_stator_od_m=float(sec_radii["r_stator_od"]),
        num_slots=cand.num_slots,
        sector_symmetry=int(sector_meta["sector_symmetry"]),
        pole_pairs=cand.pole_pairs,
        ni_slot_max_a=ni_slot_max_a,
        mmf_magnet_a=mmf_magnet_a,
    )
    sec_passed = bool(sec_probe["passed"] and r_sec.material_law_audit["passed"] and sec_ampere["passed"])

    # --- 2. Full-360° fault solver ---
    full_areas = _compute_layer_areas_from_msh(base_full_msh, int(full_meta["slot_count_in_mesh"]))
    full_phases = build_winding_phase_map(cand, el.num_phases, 1)
    full_pro = _build_full360_pro_text(
        in_end=TAG_SLOT_LAYER_IN_BASE + int(full_meta["slot_count_in_mesh"]) - 1,
        out_end=TAG_SLOT_LAYER_OUT_BASE + int(full_meta["slot_count_in_mesh"]) - 1,
        mag_end=TAG_MAGNET_BASE + len(full_meta["magnet_segments"]) - 1,
        b2_nu=b2_nu,
        nu0=1.0 / MU_0,
        nu_pm=1.0 / (MU_0 * mu_r_pm),
        hc_lines=[],
        jz_lines=[],
        max_it=45,
        it_tol=1e-6,
        relax=0.7,
        mag_print_lines=[],
        export_iron_h=True,
    )
    full_probe = probe_solver_bh_table(full_pro, b2_nu)
    # Balanced 6-phase currents equivalent to (i_d=0, i_q=i_q_test_pk_a) at shift=0
    balanced_currents = {pe.name: -i_q_test_pk_a * math.sin(-pe.phi_elec_rad) for pe in full_phases}
    r_full = solve_full360_fault_point(
        {
            "label": "material_law_probe_540A",
            "base_full_msh_path": str(base_full_msh),
            "full_meta": full_meta,
            "shift_nodes": 0,
            "temp_c": t_hot,
            "br_t": br_hot,
            "mu_r_pm": mu_r_pm,
            "k_st": k_st,
            "stack_length_m": float(cand.stack_length_m),
            "turns_per_coil": int(cand.turns_per_coil),
            "parallel_paths": int(cand.parallel_paths),
            "b2_nu": b2_nu,
            "h_table": h_table.tolist(),
            "b_gross_table": b_gross_table.tolist(),
            "layer_areas": full_areas,
            "phase_entries": [
                {"name": pe.name, "phi_elec_rad": pe.phi_elec_rad, "layer_signs": [list(p) for p in pe.layer_signs]}
                for pe in full_phases
            ],
            "phase_currents_a": balanced_currents,
            "export_iron_h": True,
            "min_saturated_b_t": min_saturated_b_t,
        }
    )
    assert r_full.material_law_audit is not None
    full_radii = full_meta["radii_m"]
    full_ampere = check_saturated_ampere_mmf(
        fe_xc=r_full.iron_xc,
        fe_yc=r_full.iron_yc,
        fe_area=r_full.iron_area,
        fe_bx=r_full.iron_bx,
        fe_by=r_full.iron_by,
        h_table=h_table,
        b_gross_table=b_gross_table,
        r_lip_out_m=float(full_radii["r_lip_out"]),
        r_slot_bot_m=float(full_radii["r_slot_bot"]),
        r_stator_od_m=float(full_radii["r_stator_od"]),
        num_slots=cand.num_slots,
        sector_symmetry=1,
        pole_pairs=cand.pole_pairs,
        ni_slot_max_a=ni_slot_max_a,
        mmf_magnet_a=mmf_magnet_a,
    )
    full_passed = bool(full_probe["passed"] and r_full.material_law_audit["passed"] and full_ampere["passed"])

    result = {
        "i_q_test_pk_a": float(i_q_test_pk_a),
        "temp_c": float(t_hot),
        "min_saturated_b_t": float(min_saturated_b_t),
        "sector": {
            "table_probe": sec_probe,
            "material_law": r_sec.material_law_audit,
            "ampere_mmf": sec_ampere,
            "t_park_nm": float(r_sec.t_park_nm),
            "t_arkkio_nm": float(r_sec.t_arkkio_nm),
            "b_gross_max_t": float(r_sec.b_gross_max_t),
            "b_steel_max_t": float(r_sec.b_steel_max_t),
            "b_steel_p99_t": float(r_sec.b_steel_p99_t),
            "solve_time_s": float(r_sec.solve_time_s),
            "passed": sec_passed,
        },
        "full_360": {
            "table_probe": full_probe,
            "material_law": r_full.material_law_audit,
            "ampere_mmf": full_ampere,
            "t_arkkio_nm": float(r_full.t_arkkio_nm),
            "b_gross_max_t": float(r_full.b_gross_max_t),
            "b_steel_max_t": float(r_full.b_steel_max_t),
            "b_steel_p99_t": float(r_full.b_steel_p99_t),
            "solve_time_s": float(r_full.solve_time_s),
            "passed": full_passed,
        },
        "passed": bool(sec_passed and full_passed),
    }
    if not result["passed"]:
        raise RuntimeError(f"B-H material-law verification FAILED: {json.dumps(result, indent=2)}")
    return result


def compute_stage5_analytical_envelope_curves(
    cfg: DesignRequirements,
    cand_json_path: Path,
) -> list[TorquePowerSpeedCurve]:
    """Compute Stage 5 analytical motor & regen torque/power-speed envelopes for the selected candidate."""
    payload = json.loads(cand_json_path.read_text(encoding="utf-8"))
    el = cfg.electrical_operating_limits
    reg = cfg.regulatory_envelope
    wc = cfg.winding_and_cooling
    r_ds_ref = el.inverter_loss_model.r_ds_on_ohm if el.inverter_loss_model else 0.0
    sweep = dc_bus_voltage_sweep_from_config(cfg)
    l_d = float(payload["l_d_total_h"])
    return compute_analytical_torque_power_envelope(
        psi_f_wb=float(payload["psi_f_hot_wb"]),
        l_d_total_h=l_d,
        l_q_total_h=l_d,  # SPM: L_q == L_d (matches analytical_baseline.py:964)
        r_phase_ohm=float(payload["r_phase_hot_ohm"]),
        pole_pairs=int(payload["geom"]["pole_pairs"]),
        num_phases=el.num_phases,
        v_dc_voltages_v=sweep,
        inverter_modulation_index_max=float(el.inverter_modulation_index_max),
        i_phase_max_arms=float(el.i_phase_max_arms),
        i_phase_cont_arms=float(el.i_phase_cont_arms),
        max_operating_speed_rpm=float(reg.max_operating_speed_rpm),
        winding_connection=wc.winding_connection,
        dead_time_drop_ll_pk_v=0.0,
        r_ds_on_ohm=float(r_ds_ref * 1.45),
    )


def generate_stage5_analytical_envelope_png(project_root: Path | str | None = None) -> Path:
    """Backfill docs/torque_power_speed_analytical.png for the selected Stage 5 candidate."""
    root = Path(project_root).resolve() if project_root is not None else Path(__file__).resolve().parents[2]
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand_path = root / DEFAULT_CANDIDATE_PATH
    curves = compute_stage5_analytical_envelope_curves(cfg, cand_path)
    out_path = root / DEFAULT_ANALYTICAL_ENVELOPE_PNG_PATH
    return plot_torque_power_speed_curves(
        curves,
        out_path,
        title="Stage 5 Analytical Torque-Speed & Power-Speed Envelopes (Rank #3, T=200°C)",
        cfg=cfg,
    )


def generate_stage6_fea_envelope_png(
    project_root: Path | str | None = None,
    *,
    temp_c: float = 200.0,
) -> tuple[Path, list[TorquePowerSpeedCurve]]:
    """Generate docs/torque_power_speed_fea.png from docs/flux_map_lut.csv overlaying Stage 5 curves."""
    root = Path(project_root).resolve() if project_root is not None else Path(__file__).resolve().parents[2]
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand_path = root / DEFAULT_CANDIDATE_PATH
    payload = json.loads(cand_path.read_text(encoding="utf-8"))
    el = cfg.electrical_operating_limits
    reg = cfg.regulatory_envelope
    wc = cfg.winding_and_cooling
    r_ds_ref = el.inverter_loss_model.r_ds_on_ohm if el.inverter_loss_model else 0.0
    sweep = dc_bus_voltage_sweep_from_config(cfg)

    lut_path = root / DEFAULT_FLUX_MAP_CSV_PATH
    with lut_path.open("r", encoding="utf-8", newline="") as f:
        rows = [r for r in csv.DictReader(f) if abs(float(r["temp_c"]) - temp_c) < 1e-6]
    if not rows:
        raise ValueError(f"No rows found at temp_c={temp_c} in {lut_path}.")
    id_grid = sorted({float(r["i_d_pk_a"]) for r in rows})
    iq_grid = sorted({float(r["i_q_pk_a"]) for r in rows})
    pd_grid = np.zeros((len(id_grid), len(iq_grid)), dtype=float)
    pq_grid = np.zeros((len(id_grid), len(iq_grid)), dtype=float)
    for r in rows:
        i = id_grid.index(float(r["i_d_pk_a"]))
        j = iq_grid.index(float(r["i_q_pk_a"]))
        pd_grid[i, j] = float(r["psi_d_wb"])
        pq_grid[i, j] = float(r["psi_q_wb"])

    fea_curves = compute_lut_torque_power_envelope(
        id_grid_a=id_grid,
        iq_grid_a=iq_grid,
        psi_d_grid_wb=pd_grid,
        psi_q_grid_wb=pq_grid,
        r_phase_ohm=float(payload["r_phase_hot_ohm"]),
        pole_pairs=int(payload["geom"]["pole_pairs"]),
        num_phases=el.num_phases,
        v_dc_voltages_v=sweep,
        inverter_modulation_index_max=float(el.inverter_modulation_index_max),
        i_phase_max_arms=float(el.i_phase_max_arms),
        i_phase_cont_arms=float(el.i_phase_cont_arms),
        max_operating_speed_rpm=float(reg.max_operating_speed_rpm),
        winding_connection=wc.winding_connection,
        dead_time_drop_ll_pk_v=0.0,
        r_ds_on_ohm=float(r_ds_ref * 1.45),
    )
    ana_curves = compute_stage5_analytical_envelope_curves(cfg, cand_path)
    out_path = root / DEFAULT_FEA_ENVELOPE_PNG_PATH
    plot_torque_power_speed_curves(
        fea_curves,
        out_path,
        title=f"Stage 6 FEA LUT Torque-Speed & Power-Speed Envelopes (T={temp_c:.0f}°C vs Stage 5)",
        cfg=cfg,
        comparison_curves=ana_curves,
        comparison_label="Stage 5 Analytical (Rank #3)",
        caption=(
            f"Note: Curves show unthrottled machine electromagnetic capability (I_max / V_dc limits) "
            f"before the FIA {el.peak_active_power_w / 1e3:.0f} kW RESS DC-terminal power limit (REG-34) is applied."
        ),
    )
    return out_path, fea_curves


def run_prompt_6_3a(
    project_root: Path | str | None = None,
    *,
    max_workers: int | None = None,
    id_grid_a: tuple[float, ...] = DEFAULT_ID_GRID_A,
    iq_grid_a: tuple[float, ...] = DEFAULT_IQ_GRID_A,
) -> dict[str, Any]:
    """Execute full Prompt 6.3a: no-load alignment, 1.5x mesh convergence, and 3-T flux-map LUT."""
    t_start = time.perf_counter()
    root = Path(project_root).resolve() if project_root is not None else Path(__file__).resolve().parents[2]
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand_path = root / DEFAULT_CANDIDATE_PATH
    cand = load_candidate_geometry(cand_path)
    meta_all = json.loads((root / DEFAULT_METADATA_PATH).read_text(encoding="utf-8"))
    sector_meta = meta_all["sector"]
    base_msh_path = root / DEFAULT_SECTOR_MSH_PATH
    n_workers = max_workers or min(10, os.cpu_count() or 4)

    pm = cfg.permanent_magnet
    reg = cfg.regulatory_envelope
    el = cfg.electrical_operating_limits

    bh_csv = resolve_catalog_csvs(root, cfg.stator_steel.catalog_id)["bh"]
    k_st = cfg.stator_steel.stacking_factor_kst
    b2_nu, h_table, b_gross_table = _build_bh_nu_table(bh_csv, k_st)
    l_ew_h = _compute_l_ew_h(cfg, cand, cand_path)
    layer_areas = _compute_layer_areas_from_msh(base_msh_path, int(sector_meta["slot_count_in_mesh"]))
    phase_entries = build_winding_phase_map(cand, el.num_phases, int(sector_meta["sector_symmetry"]))
    base_task = _make_base_task(
        cfg, cand, sector_meta, base_msh_path, b2_nu, h_table, b_gross_table, layer_areas, phase_entries, l_ew_h
    )

    temp_plan = plan_multi_temp_flux_maps(
        br_20c_t=pm.remanence_br_20c_t,
        temp_coef_br_pct_per_k=pm.temp_coef_br_pct_per_k,
        t_cold_c=reg.t_ambient_min_c,
        t_nom_c=100.0,
        t_hot_c=pm.t_magnet_max_c,
    )
    t_hot = float(pm.t_magnet_max_c)
    br_hot = float(pm.remanence_br_tmax_t)
    br_by_t = {
        temp_plan.temps_c[0]: float(remanence_at_temp(pm.remanence_br_20c_t, pm.temp_coef_br_pct_per_k, temp_plan.temps_c[0])),
        temp_plan.temps_c[1]: float(remanence_at_temp(pm.remanence_br_20c_t, pm.temp_coef_br_pct_per_k, temp_plan.temps_c[1])),
        temp_plan.temps_c[2]: br_hot,
    }
    n_sb_slot = int(sector_meta["stator_mb_segments"]) // int(sector_meta["slot_count_in_mesh"])  # 40

    # =========================================================================
    # STAGE 0: B-H Material-Law Verification (BOTH Sector & Full-360° Solvers)
    # =========================================================================
    print("[6.3a Stage 0] Verifying B-H ListAlt table probe, solver-exported iron (B, H), and Ampere MMF on BOTH sector and full-360° solvers...")
    material_law_summary = verify_both_solvers_material_law(root, i_q_test_pk_a=540.0, min_saturated_b_t=2.0)
    print(
        f"  -> Sector:   probe={material_law_summary['sector']['table_probe']['max_rel_err_pct']:.4f}% "
        f"| (B,H)={material_law_summary['sector']['material_law']['max_rel_err_pct']:.4f}% "
        f"| max_B_steel={material_law_summary['sector']['b_steel_max_t']:.3f} T (p99={material_law_summary['sector']['b_steel_p99_t']:.3f} T) "
        f"| tooth_MMF={material_law_summary['sector']['ampere_mmf']['mmf_tooth_mag_max_a']:.0f} A / {material_law_summary['sector']['ampere_mmf']['ni_slot_max_a']:.0f} A "
        f"| PASS={material_law_summary['sector']['passed']}"
    )
    print(
        f"  -> Full-360: probe={material_law_summary['full_360']['table_probe']['max_rel_err_pct']:.4f}% "
        f"| (B,H)={material_law_summary['full_360']['material_law']['max_rel_err_pct']:.4f}% "
        f"| max_B_steel={material_law_summary['full_360']['b_steel_max_t']:.3f} T (p99={material_law_summary['full_360']['b_steel_p99_t']:.3f} T) "
        f"| tooth_MMF={material_law_summary['full_360']['ampere_mmf']['mmf_tooth_mag_max_a']:.0f} A / {material_law_summary['full_360']['ampere_mmf']['ni_slot_max_a']:.0f} A "
        f"| PASS={material_law_summary['full_360']['passed']}"
    )

    # =========================================================================
    # STAGE A: Open-Circuit I=0 d-Axis Alignment, Back-EMF FFT & Cogging Torque
    # =========================================================================
    print(f"[6.3a Stage A] Running open-circuit I=0 alignment, cogging (20 steps), and back-EMF (24 steps) on {n_workers} workers...")
    cog_shifts = [2 * i for i in range(20)]  # 0..38 -> 20 steps spanning 30 deg_e (7.5 deg_mech)
    emf_shifts = [10 * i for i in range(24)]  # 0..230 -> 24 steps spanning 180 deg_e (45 deg_mech)
    unique_oc_shifts = sorted(set(cog_shifts) | set(emf_shifts))

    oc_results: dict[int, SingleSolveResult] = {}
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = {}
        for sh in unique_oc_shifts:
            t_dict = dict(base_task, shift_nodes=sh, i_d_pk_a=0.0, i_q_pk_a=0.0, temp_c=t_hot, br_t=br_hot)
            futs[ex.submit(_solve_worker, t_dict)] = sh
        for fut in as_completed(futs):
            sh = futs[fut]
            oc_results[sh] = fut.result()

    r0 = oc_results[0]
    align_errors = check_d_axis_alignment(r0.psi_d_2d_wb, r0.psi_q_2d_wb, max_err_elec_deg=0.25)
    align_err_deg = math.degrees(math.atan2(r0.psi_q_2d_wb, r0.psi_d_2d_wb))

    cog_torques = [oc_results[sh].t_arkkio_nm for sh in cog_shifts]
    cogging_pk_pk_nm = float(max(cog_torques) - min(cog_torques))

    # Reconstruct full 360 deg_e (48 samples) using half-wave anti-symmetry psi(th + 180) = -psi(th)
    psi_a1_half = np.array([oc_results[sh].psi_phase_2d_wb["A1"] for sh in emf_shifts], dtype=float)
    psi_b1_half = np.array([oc_results[sh].psi_phase_2d_wb["B1"] for sh in emf_shifts], dtype=float)
    psi_a1_full = np.concatenate([psi_a1_half, -psi_a1_half])
    psi_b1_full = np.concatenate([psi_b1_half, -psi_b1_half])
    d_theta_e = 2.0 * math.pi / len(psi_a1_full)
    omega_e_max = cand.pole_pairs * reg.max_operating_speed_rpm * 2.0 * math.pi / 60.0
    # Spectral derivative for exact back-EMF free of finite-difference attenuation
    def _spectral_emf(psi_wave: np.ndarray) -> np.ndarray:
        n = len(psi_wave)
        spec = np.fft.rfft(psi_wave)
        k = np.arange(len(spec))
        d_spec = 1j * k * spec
        return -omega_e_max * np.fft.irfft(d_spec, n=n)

    emf_a1_full = _spectral_emf(psi_a1_full)
    emf_b1_full = _spectral_emf(psi_b1_full)
    emf_ll_full = emf_a1_full - emf_b1_full
    emf_ph_stats = _harmonic_thd(emf_a1_full)
    emf_ll_stats = _harmonic_thd(emf_ll_full)

    noload_csv = root / DEFAULT_NOLOAD_CSV_PATH
    noload_csv.parent.mkdir(parents=True, exist_ok=True)
    with noload_csv.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["theta_elec_deg", "psi_a1_wb", "psi_b1_wb", "emf_a1_v_at_nmax", "emf_a1b1_v_at_nmax"])
        for i in range(len(psi_a1_full)):
            w.writerow([i * math.degrees(d_theta_e), psi_a1_full[i], psi_b1_full[i], emf_a1_full[i], emf_ll_full[i]])

    print(
        f"  -> Alignment err={align_err_deg:+.4f} deg_e (psi_d={r0.psi_d_2d_wb:.5f} Wb, pass={len(align_errors)==0}) | "
        f"Cogging={cogging_pk_pk_nm:.3f} N·m pk-pk | "
        f"Back-EMF@22krpm ph={emf_ph_stats['fund_pk']:.1f} V (THD={emf_ph_stats['thd_pct']:.2f}%, h3={emf_ph_stats['h3_pk']:.2f} V), "
        f"LL={emf_ll_stats['fund_pk']:.1f} V (THD={emf_ll_stats['thd_pct']:.2f}%, h3={emf_ll_stats['h3_pk']:.2f} V)"
    )

    # =========================================================================
    # STAGE B: Gate 6 Mesh-Independence Check (1.5x refined mesh vs baseline)
    # =========================================================================
    print("[6.3a Stage B] Generating 1.5x refined mesh and running convergence gate...")
    ref_msh_path = root / DEFAULT_REFINED_MSH_PATH
    res_ref = generate_motor_mesh(cfg, cand, ref_msh_path, full_domain=False, for_moving_band=True, refinement_factor=1.5)
    ref_meta = {
        "sector_symmetry": res_ref.sector_symmetry,
        "slot_count_in_mesh": res_ref.slot_count_in_mesh,
        "stator_mb_segments": res_ref.stator_mb_segments,
        "radii_m": res_ref.radii_m,
        "magnet_segments": res_ref.magnet_segments,
    }
    ref_layer_areas = _compute_layer_areas_from_msh(ref_msh_path, res_ref.slot_count_in_mesh)
    ref_task = _make_base_task(
        cfg, cand, ref_meta, ref_msh_path, b2_nu, h_table, b_gross_table, ref_layer_areas, phase_entries, l_ew_h
    )

    i_max_pk = park_rms_to_peak(el.i_phase_max_arms)
    i_demag_pk = -2.0 * i_max_pk
    n_sb_slot_ref = res_ref.stator_mb_segments // res_ref.slot_count_in_mesh
    coarse_pk_shifts = [i * (n_sb_slot // 5) for i in range(5)]  # 0, 8, 16, 24, 32
    fine_pk_shifts = [i * (n_sb_slot_ref // 5) for i in range(5)]  # exact 1/5 slot pitch fractions

    conv_jobs: dict[tuple[str, str, int], dict[str, Any]] = {}
    for sh in coarse_pk_shifts:
        conv_jobs[("coarse", "pk", sh)] = dict(base_task, shift_nodes=sh, i_d_pk_a=0.0, i_q_pk_a=i_max_pk, temp_c=t_hot, br_t=br_hot)
    conv_jobs[("coarse", "dm", 0)] = dict(base_task, shift_nodes=0, i_d_pk_a=i_demag_pk, i_q_pk_a=0.0, temp_c=t_hot, br_t=br_hot, extract_demag=True)
    for sh in fine_pk_shifts:
        conv_jobs[("fine", "pk", sh)] = dict(ref_task, shift_nodes=sh, i_d_pk_a=0.0, i_q_pk_a=i_max_pk, temp_c=t_hot, br_t=br_hot)
    conv_jobs[("fine", "dm", 0)] = dict(ref_task, shift_nodes=0, i_d_pk_a=i_demag_pk, i_q_pk_a=0.0, temp_c=t_hot, br_t=br_hot, extract_demag=True)

    conv_out: dict[tuple[str, str, int], SingleSolveResult] = {}
    with ProcessPoolExecutor(max_workers=min(n_workers, 6)) as ex:
        futs = {ex.submit(_solve_worker, job): key for key, job in conv_jobs.items()}
        for fut in as_completed(futs):
            conv_out[futs[fut]] = fut.result()

    def _agg_metrics(level: str, shifts: list[int]) -> dict[str, float]:
        runs = [conv_out[(level, "pk", sh)] for sh in shifts]
        t_vals = [r.t_arkkio_nm for r in runs]
        dm = conv_out[(level, "dm", 0)]
        assert dm.h_demag_patch_a_m is not None
        return {
            "t_avg_nm": float(np.mean(t_vals)),
            "t_ripple_pk_pk_nm": float(max(t_vals) - min(t_vals)),
            "psi_d_wb": float(np.mean([r.psi_d_wb for r in runs])),
            "psi_q_wb": float(np.mean([r.psi_q_wb for r in runs])),
            "h_demag_patch_a_m": float(dm.h_demag_patch_a_m),
        }

    coarse_m = _agg_metrics("coarse", coarse_pk_shifts)
    fine_m = _agg_metrics("fine", fine_pk_shifts)
    rated_torque_nm = 415.0  # Nominal peak corner scale
    conv_errors = check_mesh_convergence(coarse_m, fine_m, rated_torque_nm=rated_torque_nm)
    print(f"  -> Coarse (1.0x, {sector_meta['total_triangles']:,} tris): {coarse_m}")
    print(f"  -> Fine   (1.5x, {res_ref.total_triangles:,} tris): {fine_m}")
    print(f"  -> Mesh convergence errors: {conv_errors}")

    # =========================================================================
    # STAGE B2: Full Stepping-Plan Park vs. Arkkio Audit (540 / 1075 / 1612 A)
    # =========================================================================
    n_sb_full = int(sector_meta["stator_mb_segments"]) * int(sector_meta["sector_symmetry"])
    step_plan = compute_stepping_plan(
        pole_pairs=cand.pole_pairs,
        num_slots=cand.num_slots,
        num_phases=el.num_phases,
        sliding_band_nodes_full_circle=n_sb_full,
    )
    node_step_lut = max(1, round((step_plan.delta_theta_mech_deg / 360.0) * n_sb_full))
    shifts_full = [i * node_step_lut for i in range(step_plan.torque_lut_steps)]
    shifts_5 = [i * (n_sb_slot // 5) for i in range(5)]  # 0, 8, 16, 24, 32
    audit_iqs = [540.0, 1075.0, 1612.0]
    print(
        f"[6.3a Stage B2] Full {len(shifts_full)}-step Park vs Arkkio torque audit "
        f"({step_plan.delta_theta_elec_deg:.2f} deg_e/step over {step_plan.torque_lut_span_elec_deg:.0f} deg_e) "
        f"at i_q={audit_iqs} A (T={t_hot:.0f}°C)..."
    )
    audit_results: dict[float, dict[int, SingleSolveResult]] = {iq: {} for iq in audit_iqs}
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = {}
        for iq in audit_iqs:
            for sh in shifts_full:
                t_dict = dict(base_task, shift_nodes=sh, i_d_pk_a=0.0, i_q_pk_a=iq, temp_c=t_hot, br_t=br_hot)
                futs[ex.submit(_solve_worker, t_dict)] = (iq, sh)
        for fut in as_completed(futs):
            iq, sh = futs[fut]
            audit_results[iq][sh] = fut.result()

    def _torque_stats(runs: list[SingleSolveResult]) -> dict[str, float]:
        tp = float(np.mean([r.t_park_nm for r in runs]))
        ta = float(np.mean([r.t_arkkio_nm for r in runs]))
        t_rip = float(max(r.t_arkkio_nm for r in runs) - min(r.t_arkkio_nm for r in runs))
        rel = abs(ta - tp) / max(abs(tp), abs(ta), 1e-9) * 100.0
        return {
            "t_park_nm": tp,
            "t_arkkio_nm": ta,
            "t_ripple_pk_pk_nm": t_rip,
            "rel_err_pct": rel,
            "max_b_steel_t": float(max(r.b_steel_max_t for r in runs)),
            "max_b_steel_p99_t": float(max(r.b_steel_p99_t for r in runs)),
        }

    full_step_torque_audit: dict[str, Any] = {
        "stepping_plan": asdict(step_plan),
        "shifts_full": shifts_full,
        "shifts_5": shifts_5,
        "by_iq_a": {},
    }
    need_full_20_for_lut = False
    for iq in audit_iqs:
        s1 = _torque_stats([audit_results[iq][0]])
        s5 = _torque_stats([audit_results[iq][sh] for sh in shifts_5])
        s20 = _torque_stats([audit_results[iq][sh] for sh in shifts_full])
        diff_5_vs_20_pct = abs(s5["t_arkkio_nm"] - s20["t_arkkio_nm"]) / max(abs(s20["t_arkkio_nm"]), 1e-9) * 100.0
        if s5["rel_err_pct"] >= 1.0 or diff_5_vs_20_pct > 0.3:
            need_full_20_for_lut = True
        full_step_torque_audit["by_iq_a"][f"{iq:g}"] = {
            "step1_shift0": s1,
            "step5_avg": s5,
            "step20_avg": s20,
            "diff_5_vs_20_pct": diff_5_vs_20_pct,
        }
        print(
            f"  -> i_q={iq:6.0f} A | 1-step err={s1['rel_err_pct']:.3f}% "
            f"| 5-step err={s5['rel_err_pct']:.3f}% (T_P={s5['t_park_nm']:.2f}, T_A={s5['t_arkkio_nm']:.2f}) "
            f"| 20-step err={s20['rel_err_pct']:.3f}% (T_P={s20['t_park_nm']:.2f}, T_A={s20['t_arkkio_nm']:.2f}, rip={s20['t_ripple_pk_pk_nm']:.2f} N·m) "
            f"| 5v20={diff_5_vs_20_pct:.3f}%"
        )

    # =========================================================================
    # STAGE C: 3-Temperature Cross-Saturated Flux-Map LUT (incl. 2x-4x SC ext)
    # =========================================================================
    lut_shifts = shifts_full if need_full_20_for_lut else shifts_5
    full_step_torque_audit["lut_steps_selected"] = len(lut_shifts)
    print(f"[6.3a Stage C] Using {len(lut_shifts)} rotor steps across all 3 temperatures (need_full_20={need_full_20_for_lut}).")

    lut_raw: dict[tuple[float, float, float], list[SingleSolveResult]] = {}
    # Reuse already-solved 20-step audit points for (T_hot, i_d=0, i_q in {540, 1075, 1612})
    for iq in audit_iqs:
        if iq in iq_grid_a and 0.0 in id_grid_a:
            lut_raw[(t_hot, 0.0, iq)] = [audit_results[iq][sh] for sh in shifts_full]

    jobs_c: list[tuple[float, float, float, int]] = []
    for temp_c in temp_plan.temps_c:
        for i_d in id_grid_a:
            for i_q in iq_grid_a:
                if (temp_c, i_d, i_q) in lut_raw:
                    continue
                for sh in lut_shifts:
                    jobs_c.append((temp_c, i_d, i_q, sh))

    print(f"[6.3a Stage C] Solving {len(jobs_c)} nonlinear 2D FEA operating points across T={temp_plan.temps_c} on {n_workers} workers...")
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = {}
        for temp_c, i_d, i_q, sh in jobs_c:
            t_dict = dict(
                base_task,
                shift_nodes=sh,
                i_d_pk_a=i_d,
                i_q_pk_a=i_q,
                temp_c=temp_c,
                br_t=br_by_t[temp_c],
            )
            futs[ex.submit(_solve_worker, t_dict)] = (temp_c, i_d, i_q)
        done_cnt = 0
        for fut in as_completed(futs):
            key = futs[fut]
            lut_raw.setdefault(key, []).append(fut.result())
            done_cnt += 1
            if done_cnt % 60 == 0 or done_cnt == len(jobs_c):
                print(f"  ... {done_cnt}/{len(jobs_c)} solves completed ({time.perf_counter()-t_start:.1f}s elapsed)")

    # Aggregate rows & verify Arkkio vs Park torque consistency
    lut_rows: list[dict[str, Any]] = []
    torque_check_errors: list[str] = []
    max_tq_err_pct = 0.0
    max_b_steel_t = 0.0
    max_b_steel_p99_t = 0.0

    id_idx = {v: i for i, v in enumerate(id_grid_a)}
    iq_idx = {v: j for j, v in enumerate(iq_grid_a)}
    psi_d_mats = {t: np.zeros((len(id_grid_a), len(iq_grid_a)), dtype=float) for t in temp_plan.temps_c}
    psi_q_mats = {t: np.zeros((len(id_grid_a), len(iq_grid_a)), dtype=float) for t in temp_plan.temps_c}

    for temp_c in temp_plan.temps_c:
        for i_d in id_grid_a:
            for i_q in iq_grid_a:
                runs = lut_raw[(temp_c, i_d, i_q)]
                pd_2d = float(np.mean([r.psi_d_2d_wb for r in runs]))
                pq_2d = float(np.mean([r.psi_q_2d_wb for r in runs]))
                pd_tot = float(np.mean([r.psi_d_wb for r in runs]))
                pq_tot = float(np.mean([r.psi_q_wb for r in runs]))
                tp_avg = float(np.mean([r.t_park_nm for r in runs]))
                ta_avg = float(np.mean([r.t_arkkio_nm for r in runs]))
                t_rip = float(max(r.t_arkkio_nm for r in runs) - min(r.t_arkkio_nm for r in runs))
                b_g_pk = float(max(r.b_gross_max_t for r in runs))
                b_s_pk = float(max(r.b_steel_max_t for r in runs))
                b_s_p99 = float(max(r.b_steel_p99_t for r in runs))
                max_b_steel_t = max(max_b_steel_t, b_s_pk)
                max_b_steel_p99_t = max(max_b_steel_p99_t, b_s_p99)

                psi_d_mats[temp_c][id_idx[i_d], iq_idx[i_q]] = pd_tot
                psi_q_mats[temp_c][id_idx[i_d], iq_idx[i_q]] = pq_tot

                if i_q > 0.0 and abs(tp_avg) > 10.0:
                    denom = max(abs(tp_avg), abs(ta_avg))
                    rel_pct = abs(ta_avg - tp_avg) / denom * 100.0
                    max_tq_err_pct = max(max_tq_err_pct, rel_pct)
                    errs = check_torque_consistency(ta_avg, tp_avg, rated_torque_nm=rated_torque_nm, max_rel_pct=1.0)
                    if errs:
                        torque_check_errors.append(f"T={temp_c}C id={i_d} iq={i_q}: {errs[0]}")

                lut_rows.append({
                    "temp_c": temp_c,
                    "i_d_pk_a": i_d,
                    "i_q_pk_a": i_q,
                    "psi_d_2d_wb": pd_2d,
                    "psi_q_2d_wb": pq_2d,
                    "psi_d_wb": pd_tot,
                    "psi_q_wb": pq_tot,
                    "t_park_nm": tp_avg,
                    "t_arkkio_nm": ta_avg,
                    "t_ripple_pk_pk_nm": t_rip,
                    "b_gross_max_t": b_g_pk,
                    "b_steel_max_t": b_s_pk,
                    "b_steel_p99_t": b_s_p99,
                })

    # Write docs/flux_map_lut.csv
    lut_csv = root / DEFAULT_FLUX_MAP_CSV_PATH
    lut_csv.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(lut_rows[0].keys())
    with lut_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(lut_rows)

    # Reciprocity checks (full extended SC grid + inverter-operating subgrid)
    reciprocity = {}
    for temp_c in temp_plan.temps_c:
        rec = check_flux_map_reciprocity(id_grid_a, iq_grid_a, psi_d_mats[temp_c], psi_q_mats[temp_c], max_rel_err_pct=5.0)
        reciprocity[f"{temp_c:g}C_full"] = asdict(rec)

    # Extract FEA-saturated L_d, L_q & I_ch (secant + exact psi_d=0 root) at T_hot=200 C and T_cold=-20 C
    def _extract_ich_metrics(temp_c: float) -> dict[str, float]:
        j0_l = iq_idx[0.0]
        i0_l = id_idx[0.0]
        im540_l = id_idx[-540.0]
        psi_f_val = float(psi_d_mats[temp_c][i0_l, j0_l])
        l_d_val = float((psi_d_mats[temp_c][i0_l, j0_l] - psi_d_mats[temp_c][im540_l, j0_l]) / 540.0)
        l_q_val = float(psi_q_mats[temp_c][i0_l, iq_idx[540.0]] / 540.0)
        i_ch_sec = (psi_f_val / l_d_val) / math.sqrt(2.0)
        # Exact zero-flux root solving psi_d(i_d, 0) = 0 along sorted id_grid_a
        id_arr_l = np.asarray(id_grid_a, dtype=float)
        pd_axis = psi_d_mats[temp_c][:, j0_l]
        if float(pd_axis[0]) <= 0.0 <= float(pd_axis[-1]):
            i_ch_exact_pk = -float(np.interp(0.0, pd_axis, id_arr_l))
        else:
            i_ch_exact_pk = psi_f_val / l_d_val
        return {
            "psi_f_wb": psi_f_val,
            "l_d_h": l_d_val,
            "l_q_h": l_q_val,
            "i_ch_secant_arms": i_ch_sec,
            "i_ch_exact_arms": i_ch_exact_pk / math.sqrt(2.0),
        }

    t_cold = float(temp_plan.temps_c[0])
    ich_hot = _extract_ich_metrics(t_hot)
    ich_cold = _extract_ich_metrics(t_cold)
    psi_f_fea_hot = ich_hot["psi_f_wb"]
    l_d_fea_hot = ich_hot["l_d_h"]
    l_q_fea_hot = ich_hot["l_q_h"]
    i_ch_fea_arms = ich_hot["i_ch_exact_arms"]

    # Generate docs/torque_power_speed_fea.png overlaying Stage 5 analytical curves
    fea_env_png, _ = generate_stage6_fea_envelope_png(root, temp_c=t_hot)

    # Quick MTPA / FW LUT sanity check at 620 V low-SOC motoring
    _, v_ph_min_pk = svpwm_voltage_limits(
        el.v_dc_bus_min_v, el.inverter_modulation_index_max, cfg.winding_and_cooling.winding_connection
    )
    mtpa_base = solve_lut_mtpa_fw_trajectory(
        id_grid_a=id_grid_a,
        iq_grid_a=iq_grid_a,
        psi_d_grid_wb=psi_d_mats[t_hot],
        psi_q_grid_wb=psi_q_mats[t_hot],
        speed_rpm=reg.base_speed_rpm,
        target_torque_nm=415.0,
        v_ph_avail_pk_v=v_ph_min_pk,
        i_max_pk_a=i_max_pk,
        r_phase_ohm=float(json.loads(cand_path.read_text(encoding="utf-8"))["r_phase_hot_ohm"]),
        pole_pairs=cand.pole_pairs,
        num_phases=el.num_phases,
    )

    summary: dict[str, Any] = {
        "runtime_s": time.perf_counter() - t_start,
        "l_ew_phase_h": l_ew_h,
        "material_law_audit": material_law_summary,
        "multi_temp_plan": asdict(temp_plan),
        "noload": {
            "psi_d_2d_wb": r0.psi_d_2d_wb,
            "psi_q_2d_wb": r0.psi_q_2d_wb,
            "alignment_err_elec_deg": align_err_deg,
            "alignment_errors": align_errors,
            "alignment_passed": len(align_errors) == 0,
            "cogging_torque_pk_pk_nm": cogging_pk_pk_nm,
            "back_emf_phase_22krpm": emf_ph_stats,
            "back_emf_ll_22krpm": emf_ll_stats,
        },
        "mesh_convergence": {
            "coarse_triangles": int(sector_meta["total_triangles"]),
            "fine_triangles": res_ref.total_triangles,
            "fine_min_sicn_global": res_ref.min_sicn_global,
            "fine_min_sicn_airgap": res_ref.min_sicn_airgap,
            "coarse_metrics": coarse_m,
            "fine_metrics": fine_m,
            "errors": conv_errors,
            "passed": len(conv_errors) == 0,
        },
        "flux_map": {
            "csv_path": str(DEFAULT_FLUX_MAP_CSV_PATH),
            "fea_envelope_png": str(DEFAULT_FEA_ENVELOPE_PNG_PATH),
            "row_count": len(lut_rows),
            "id_grid_a": list(id_grid_a),
            "iq_grid_a": list(iq_grid_a),
            "max_arkkio_vs_park_err_pct": max_tq_err_pct,
            "torque_consistency_errors": torque_check_errors,
            "full_stepping_plan_torque_audit": full_step_torque_audit,
            "max_b_steel_t": max_b_steel_t,
            "max_b_steel_p99_t": max_b_steel_p99_t,
            "reciprocity": reciprocity,
            "psi_f_fea_200c_wb": psi_f_fea_hot,
            "l_d_fea_200c_h": l_d_fea_hot,
            "l_q_fea_200c_h": l_q_fea_hot,
            "i_ch_fea_200c_arms": i_ch_fea_arms,
            "asc_characteristic_current_audit": {
                "i_phase_cont_arms": float(el.i_phase_cont_arms),
                "hot_200c": ich_hot,
                "cold_m20c": ich_cold,
                "exceeds_cont_limit_hot": bool(ich_hot["i_ch_exact_arms"] > el.i_phase_cont_arms),
                "exceeds_cont_limit_cold": bool(ich_cold["i_ch_exact_arms"] > el.i_phase_cont_arms),
            },
            "mtpa_base_620v_check": asdict(mtpa_base),
        },
    }
    ckpt_path = root / DEFAULT_CHECKPOINT_JSON_PATH
    ckpt_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print("\n=== PROMPT 6.3a CHECKPOINT SUMMARY ===")
    print(f"Runtime: {summary['runtime_s']:.1f} s | L_ew: {l_ew_h*1e6:.2f} uH")
    print(f"B-H Material-Law Audit: PASS={material_law_summary['passed']} (sector probe={material_law_summary['sector']['table_probe']['max_rel_err_pct']:.4f}%, (B,H)={material_law_summary['sector']['material_law']['max_rel_err_pct']:.4f}%; full-360 probe={material_law_summary['full_360']['table_probe']['max_rel_err_pct']:.4f}%, (B,H)={material_law_summary['full_360']['material_law']['max_rel_err_pct']:.4f}%)")
    print(f"No-load d-axis alignment: err={align_err_deg:+.4f} deg_e (PASS={summary['noload']['alignment_passed']})")
    print(f"Cogging torque: {cogging_pk_pk_nm:.3f} N·m pk-pk")
    print(f"Back-EMF @ 22 krpm: V_ph={emf_ph_stats['fund_pk']:.1f} V (THD={emf_ph_stats['thd_pct']:.2f}%, h3={emf_ph_stats['h3_pk']:.2f} V) | V_ll={emf_ll_stats['fund_pk']:.1f} V (THD={emf_ll_stats['thd_pct']:.2f}%)")
    print(f"Mesh convergence (1.0x vs 1.5x): PASS={summary['mesh_convergence']['passed']} errors={conv_errors}")
    print(f"Arkkio vs Park max rel err: {max_tq_err_pct:.3f}% ({len(torque_check_errors)} flagged >= 1.0%)")
    print(f"Reciprocity (200°C): {reciprocity['200C_full']}")
    print(f"FEA @ 200°C: psi_f={psi_f_fea_hot:.5f} Wb | L_d={l_d_fea_hot*1e6:.2f} uH | L_q={l_q_fea_hot*1e6:.2f} uH | I_ch_sec={ich_hot['i_ch_secant_arms']:.1f} A_rms | I_ch_exact={ich_hot['i_ch_exact_arms']:.1f} A_rms | B_steel_max={max_b_steel_t:.3f} T (p99={max_b_steel_p99_t:.3f} T)")
    print(f"FEA @ -20°C: psi_f={ich_cold['psi_f_wb']:.5f} Wb | L_d={ich_cold['l_d_h']*1e6:.2f} uH | I_ch_sec={ich_cold['i_ch_secant_arms']:.1f} A_rms | I_ch_exact={ich_cold['i_ch_exact_arms']:.1f} A_rms (vs I_cont={el.i_phase_cont_arms:.1f} A_rms)")
    print(f"LUT exported: {lut_csv} ({len(lut_rows)} rows) | Envelope PNG: {fea_env_png}")
    return summary


def _stokes_cell_circulation_max_err_pct(
    id_grid_a: Sequence[float],
    iq_grid_a: Sequence[float],
    psi_d_mat: np.ndarray,
    psi_q_mat: np.ndarray,
) -> float:
    """Compute max normalized elementary Stokes co-energy circulation error (%) across all LUT cells."""
    ids = np.asarray(id_grid_a, dtype=float)
    iqs = np.asarray(iq_grid_a, dtype=float)
    pd = np.asarray(psi_d_mat, dtype=float)
    pq = np.asarray(psi_q_mat, dtype=float)
    edge_ord = 2 if (len(ids) >= 3 and len(iqs) >= 3) else 1
    l_dd, _ = np.gradient(pd, ids, iqs, edge_order=edge_ord)
    _, l_qq = np.gradient(pq, ids, iqs, edge_order=edge_ord)
    scale = float(max(np.max(np.abs(l_dd)), np.max(np.abs(l_qq)), 1e-9))
    max_pct = 0.0
    for i in range(len(ids) - 1):
        did = float(ids[i + 1] - ids[i])
        for j in range(len(iqs) - 1):
            diq = float(iqs[j + 1] - iqs[j])
            circ = (
                0.5 * (pd[i, j] + pd[i + 1, j]) * did
                + 0.5 * (pq[i + 1, j] + pq[i + 1, j + 1]) * diq
                - 0.5 * (pd[i, j + 1] + pd[i + 1, j + 1]) * did
                - 0.5 * (pq[i, j] + pq[i, j + 1]) * diq
            )
            max_pct = max(max_pct, abs(float(circ)) / (scale * did * diq) * 100.0)
    return float(max_pct)


def refine_flux_map_lut_incremental(
    project_root: Path | str | None = None,
    *,
    max_workers: int | None = None,
    id_grid_a: tuple[float, ...] = DEFAULT_ID_GRID_A,
    iq_grid_a: tuple[float, ...] = DEFAULT_IQ_GRID_A,
) -> dict[str, Any]:
    """Incrementally add missing (i_d, i_q) knots to docs/flux_map_lut.csv without re-solving existing rows."""
    t_start = time.perf_counter()
    root = Path(project_root).resolve() if project_root is not None else Path(__file__).resolve().parents[2]
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand_path = root / DEFAULT_CANDIDATE_PATH
    cand = load_candidate_geometry(cand_path)
    meta_all = json.loads((root / DEFAULT_METADATA_PATH).read_text(encoding="utf-8"))
    sector_meta = meta_all["sector"]
    base_msh_path = root / DEFAULT_SECTOR_MSH_PATH
    n_workers = max_workers or min(10, os.cpu_count() or 4)

    pm = cfg.permanent_magnet
    reg = cfg.regulatory_envelope
    el = cfg.electrical_operating_limits

    lut_csv = root / DEFAULT_FLUX_MAP_CSV_PATH
    ckpt_path = root / DEFAULT_CHECKPOINT_JSON_PATH
    existing_ckpt = json.loads(ckpt_path.read_text(encoding="utf-8"))
    existing_rows: dict[tuple[float, float, float], dict[str, float]] = {}
    with lut_csv.open("r", encoding="utf-8", newline="") as f:
        for r in csv.DictReader(f):
            key = (round(float(r["temp_c"]), 6), round(float(r["i_d_pk_a"]), 6), round(float(r["i_q_pk_a"]), 6))
            existing_rows[key] = {k: float(v) for k, v in r.items()}

    bh_csv = resolve_catalog_csvs(root, cfg.stator_steel.catalog_id)["bh"]
    k_st = cfg.stator_steel.stacking_factor_kst
    b2_nu, h_table, b_gross_table = _build_bh_nu_table(bh_csv, k_st)
    l_ew_h = _compute_l_ew_h(cfg, cand, cand_path)
    layer_areas = _compute_layer_areas_from_msh(base_msh_path, int(sector_meta["slot_count_in_mesh"]))
    phase_entries = build_winding_phase_map(cand, el.num_phases, int(sector_meta["sector_symmetry"]))
    base_task = _make_base_task(
        cfg, cand, sector_meta, base_msh_path, b2_nu, h_table, b_gross_table, layer_areas, phase_entries, l_ew_h
    )

    temps_c = tuple(float(t) for t in existing_ckpt["multi_temp_plan"]["temps_c"])
    t_hot = float(pm.t_magnet_max_c)
    br_hot = float(pm.remanence_br_tmax_t)
    br_by_t = {
        temps_c[0]: float(remanence_at_temp(pm.remanence_br_20c_t, pm.temp_coef_br_pct_per_k, temps_c[0])),
        temps_c[1]: float(remanence_at_temp(pm.remanence_br_20c_t, pm.temp_coef_br_pct_per_k, temps_c[1])),
        temps_c[2]: br_hot,
    }
    n_sb_slot = int(sector_meta["stator_mb_segments"]) // int(sector_meta["slot_count_in_mesh"])
    shifts_5 = [i * (n_sb_slot // 5) for i in range(5)]

    missing_keys: list[tuple[float, float, float]] = []
    for temp_c in temps_c:
        for i_d in id_grid_a:
            for i_q in iq_grid_a:
                key = (round(temp_c, 6), round(i_d, 6), round(i_q, 6))
                if key not in existing_rows:
                    missing_keys.append(key)

    jobs: list[tuple[tuple[float, float, float], int]] = []
    for key in missing_keys:
        for sh in shifts_5:
            jobs.append((key, sh))

    print(
        f"[6.3a Refine] Keeping {len(existing_rows)} existing rows; solving {len(missing_keys)} new grid points "
        f"({len(jobs)} solves, 5 steps each) on {n_workers} workers..."
    )
    new_raw: dict[tuple[float, float, float], list[SingleSolveResult]] = {}
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = {}
        for key, sh in jobs:
            temp_c, i_d, i_q = key
            t_dict = dict(
                base_task,
                shift_nodes=sh,
                i_d_pk_a=i_d,
                i_q_pk_a=i_q,
                temp_c=temp_c,
                br_t=br_by_t[temp_c],
            )
            futs[ex.submit(_solve_worker, t_dict)] = key
        done_cnt = 0
        for fut in as_completed(futs):
            k = futs[fut]
            new_raw.setdefault(k, []).append(fut.result())
            done_cnt += 1
            if done_cnt % 60 == 0 or done_cnt == len(jobs):
                print(f"  ... {done_cnt}/{len(jobs)} solves completed ({time.perf_counter()-t_start:.1f}s elapsed)")

    for key, runs in new_raw.items():
        temp_c, i_d, i_q = key
        existing_rows[key] = {
            "temp_c": temp_c,
            "i_d_pk_a": i_d,
            "i_q_pk_a": i_q,
            "psi_d_2d_wb": float(np.mean([r.psi_d_2d_wb for r in runs])),
            "psi_q_2d_wb": float(np.mean([r.psi_q_2d_wb for r in runs])),
            "psi_d_wb": float(np.mean([r.psi_d_wb for r in runs])),
            "psi_q_wb": float(np.mean([r.psi_q_wb for r in runs])),
            "t_park_nm": float(np.mean([r.t_park_nm for r in runs])),
            "t_arkkio_nm": float(np.mean([r.t_arkkio_nm for r in runs])),
            "t_ripple_pk_pk_nm": float(max(r.t_arkkio_nm for r in runs) - min(r.t_arkkio_nm for r in runs)),
            "b_gross_max_t": float(max(r.b_gross_max_t for r in runs)),
            "b_steel_max_t": float(max(r.b_steel_max_t for r in runs)),
            "b_steel_p99_t": float(max(r.b_steel_p99_t for r in runs)),
        }

    # Rebuild sorted LUT, verify Arkkio vs Park & reciprocity across all 3 temperatures
    rated_torque_nm = 415.0
    torque_check_errors: list[str] = []
    max_tq_err_pct = 0.0
    max_b_steel_t = 0.0
    max_b_steel_p99_t = 0.0
    id_idx = {round(v, 6): i for i, v in enumerate(id_grid_a)}
    iq_idx = {round(v, 6): j for j, v in enumerate(iq_grid_a)}
    psi_d_mats = {t: np.zeros((len(id_grid_a), len(iq_grid_a)), dtype=float) for t in temps_c}
    psi_q_mats = {t: np.zeros((len(id_grid_a), len(iq_grid_a)), dtype=float) for t in temps_c}

    lut_rows: list[dict[str, float]] = []
    for temp_c in temps_c:
        for i_d in id_grid_a:
            for i_q in iq_grid_a:
                key = (round(temp_c, 6), round(i_d, 6), round(i_q, 6))
                row = existing_rows[key]
                lut_rows.append(row)
                psi_d_mats[temp_c][id_idx[round(i_d, 6)], iq_idx[round(i_q, 6)]] = row["psi_d_wb"]
                psi_q_mats[temp_c][id_idx[round(i_d, 6)], iq_idx[round(i_q, 6)]] = row["psi_q_wb"]
                max_b_steel_t = max(max_b_steel_t, row["b_steel_max_t"])
                max_b_steel_p99_t = max(max_b_steel_p99_t, row["b_steel_p99_t"])
                if i_q > 0.0 and abs(row["t_park_nm"]) > 10.0:
                    denom = max(abs(row["t_park_nm"]), abs(row["t_arkkio_nm"]))
                    rel_pct = abs(row["t_arkkio_nm"] - row["t_park_nm"]) / denom * 100.0
                    max_tq_err_pct = max(max_tq_err_pct, rel_pct)
                    errs = check_torque_consistency(
                        row["t_arkkio_nm"], row["t_park_nm"], rated_torque_nm=rated_torque_nm, max_rel_pct=1.0
                    )
                    if errs:
                        torque_check_errors.append(f"T={temp_c}C id={i_d} iq={i_q}: {errs[0]}")

    fieldnames = list(lut_rows[0].keys())
    with lut_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(lut_rows)

    reciprocity = {}
    for temp_c in temps_c:
        rec = check_flux_map_reciprocity(id_grid_a, iq_grid_a, psi_d_mats[temp_c], psi_q_mats[temp_c], max_rel_err_pct=5.0)
        stokes_err = _stokes_cell_circulation_max_err_pct(id_grid_a, iq_grid_a, psi_d_mats[temp_c], psi_q_mats[temp_c])
        rec_d = asdict(rec)
        rec_d["stokes_max_rel_err_pct"] = stokes_err
        rec_d["stokes_passed"] = bool(stokes_err <= 4.0)
        reciprocity[f"{temp_c:g}C_full"] = rec_d

    def _extract_ich_metrics(temp_c: float) -> dict[str, float]:
        j0_l = iq_idx[0.0]
        i0_l = id_idx[0.0]
        im540_l = id_idx[-540.0]
        psi_f_val = float(psi_d_mats[temp_c][i0_l, j0_l])
        l_d_val = float((psi_d_mats[temp_c][i0_l, j0_l] - psi_d_mats[temp_c][im540_l, j0_l]) / 540.0)
        l_q_val = float(psi_q_mats[temp_c][i0_l, iq_idx[540.0]] / 540.0)
        i_ch_sec = (psi_f_val / l_d_val) / math.sqrt(2.0)
        id_arr_l = np.asarray(id_grid_a, dtype=float)
        pd_axis = psi_d_mats[temp_c][:, j0_l]
        if float(pd_axis[0]) <= 0.0 <= float(pd_axis[-1]):
            i_ch_exact_pk = -float(np.interp(0.0, pd_axis, id_arr_l))
        else:
            i_ch_exact_pk = psi_f_val / l_d_val
        return {
            "psi_f_wb": psi_f_val,
            "l_d_h": l_d_val,
            "l_q_h": l_q_val,
            "i_ch_secant_arms": i_ch_sec,
            "i_ch_exact_arms": i_ch_exact_pk / math.sqrt(2.0),
        }

    ich_hot = _extract_ich_metrics(t_hot)
    ich_cold = _extract_ich_metrics(temps_c[0])
    i_max_pk = park_rms_to_peak(el.i_phase_max_arms)
    _, v_ph_min_pk = svpwm_voltage_limits(
        el.v_dc_bus_min_v, el.inverter_modulation_index_max, cfg.winding_and_cooling.winding_connection
    )
    mtpa_base = solve_lut_mtpa_fw_trajectory(
        id_grid_a=id_grid_a,
        iq_grid_a=iq_grid_a,
        psi_d_grid_wb=psi_d_mats[t_hot],
        psi_q_grid_wb=psi_q_mats[t_hot],
        speed_rpm=reg.base_speed_rpm,
        target_torque_nm=415.0,
        v_ph_avail_pk_v=v_ph_min_pk,
        i_max_pk_a=i_max_pk,
        r_phase_ohm=float(json.loads(cand_path.read_text(encoding="utf-8"))["r_phase_hot_ohm"]),
        pole_pairs=cand.pole_pairs,
        num_phases=el.num_phases,
    )

    fea_env_png, _ = generate_stage6_fea_envelope_png(root, temp_c=t_hot)

    existing_ckpt["flux_map"].update({
        "csv_path": str(DEFAULT_FLUX_MAP_CSV_PATH),
        "fea_envelope_png": str(DEFAULT_FEA_ENVELOPE_PNG_PATH),
        "row_count": len(lut_rows),
        "id_grid_a": list(id_grid_a),
        "iq_grid_a": list(iq_grid_a),
        "max_arkkio_vs_park_err_pct": max_tq_err_pct,
        "torque_consistency_errors": torque_check_errors,
        "max_b_steel_t": max_b_steel_t,
        "max_b_steel_p99_t": max_b_steel_p99_t,
        "reciprocity": reciprocity,
        "psi_f_fea_200c_wb": ich_hot["psi_f_wb"],
        "l_d_fea_200c_h": ich_hot["l_d_h"],
        "l_q_fea_200c_h": ich_hot["l_q_h"],
        "i_ch_fea_200c_arms": ich_hot["i_ch_exact_arms"],
        "asc_characteristic_current_audit": {
            "i_phase_cont_arms": float(el.i_phase_cont_arms),
            "hot_200c": ich_hot,
            "cold_m20c": ich_cold,
            "exceeds_cont_limit_hot": bool(ich_hot["i_ch_exact_arms"] > el.i_phase_cont_arms),
            "exceeds_cont_limit_cold": bool(ich_cold["i_ch_exact_arms"] > el.i_phase_cont_arms),
        },
        "mtpa_base_620v_check": asdict(mtpa_base),
        "incremental_refinement_runtime_s": time.perf_counter() - t_start,
        "incremental_refinement_new_rows": len(missing_keys),
    })
    ckpt_path.write_text(json.dumps(existing_ckpt, indent=2) + "\n", encoding="utf-8")

    print(f"\n=== INCREMENTAL LUT REFINEMENT COMPLETE ({time.perf_counter()-t_start:.1f} s) ===")
    print(f"LUT rows: {len(lut_rows)} ({len(id_grid_a)} x {len(iq_grid_a)} x {len(temps_c)}) | Envelope: {fea_env_png}")
    print(f"Arkkio vs Park max rel err: {max_tq_err_pct:.3f}% ({len(torque_check_errors)} flagged >= 1.0%)")
    for k, v in reciprocity.items():
        print(f"Reciprocity {k}: max_err={v['max_reciprocity_rel_err_pct']:.3f}% | passed={v['passed']}")
    return existing_ckpt


def main(argv: list[str] | None = None) -> int:
    del argv
    summary = run_prompt_6_3a()
    ok = (
        summary["material_law_audit"]["passed"]
        and summary["noload"]["alignment_passed"]
        and summary["mesh_convergence"]["passed"]
        and len(summary["flux_map"]["torque_consistency_errors"]) == 0
        and summary["flux_map"]["reciprocity"]["200C_full"]["passed"]
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
