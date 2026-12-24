"""Parameterized 2D Gmsh geometry & MovingBand2D mesh generator for radial-flux PM FEA.

Uses:
- :func:`src.config_loader.load_design_requirements` for frozen SI configuration.
- :func:`src.config_adapters.build_mesh_geometry_inputs` for dynamic mesh sizing inputs.
- :func:`src.fea.mesh_sizing.compute_mesh_sizing` and :func:`skin_depth_m`.
- :func:`src.fea.em_analysis.sector_boundary_condition` and :func:`compute_stepping_plan`.

MSH v2.2 convention:
Every 2D surface belongs to **exactly one** physical group tag so GetDP 4.0 can
combine groups cleanly via ``Region[{...}]`` without overwriting element tags.
"""

from __future__ import annotations

import json
import math
import os
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np

from src.config_adapters import build_mesh_geometry_inputs
from src.config_loader import DesignRequirements, load_design_requirements
from src.fea.em_analysis import (
    SteppingPlan,
    compute_stepping_plan,
    sector_boundary_condition,
)
from src.fea.mesh_sizing import (
    MeshSizingTargets,
    compute_mesh_sizing,
    skin_depth_m,
)

DEFAULT_CONFIG_PATH = Path("config/design_requirements.json")
DEFAULT_CANDIDATE_PATH = Path("docs/stage_outputs/5.2b_selected_candidate.json")
DEFAULT_SECTOR_MSH_PATH = Path("docs/stage_outputs/6.2_mesh_sector.msh")
DEFAULT_FULL_MSH_PATH = Path("docs/stage_outputs/6.2_mesh_full.msh")
DEFAULT_METADATA_PATH = Path("docs/stage_outputs/6.2_mesh_metadata.json")
DEFAULT_INSPECTION_PNG_PATH = Path("docs/mesh_inspection.png")

# Deterministic Physical Group tags (disjoint for MSH v2.2 single-tag-per-element rule)
TAG_ROTOR_HUB = 1
TAG_ROTOR_SLEEVE = 2
TAG_ROTOR_AIRGAP = 3
TAG_STATOR_AIRGAP = 4
TAG_STATOR_BORE_SLEEVE = 5
TAG_STATOR_IRON = 6
TAG_SLOT_OPENING = 7
TAG_SLOT_WEDGE = 8
TAG_SLOT_LINER = 9
TAG_MAGNET_ADHESIVE = 10

TAG_MAGNET_BASE = 100  # Magnet_0, Magnet_1, ...
TAG_SLOT_LAYER_IN_BASE = 200  # SlotLayerIn_0, ...
TAG_SLOT_LAYER_OUT_BASE = 300  # SlotLayerOut_0, ...

TAG_BND_ROTOR_MB = 1001
TAG_BND_STATOR_MB = 1002
TAG_BND_MST_CONTOUR = 1003
TAG_BND_OUTER = 1004
TAG_BND_INNER = 1005
TAG_BND_MASTER_ROTOR = 1010
TAG_BND_SLAVE_ROTOR = 1011
TAG_BND_MASTER_STATOR = 1012
TAG_BND_SLAVE_STATOR = 1013

# Reference Ti-6Al-4V / Inconel hub electrical resistivity for 2*f_sw eddy skin-depth cap (SI)
_DEFAULT_HUB_RESISTIVITY_OHM_M = 1.71e-6  # Ti-6Al-4V ~1.71 uOhm*m


@dataclass(frozen=True)
class CandidateMeshGeometry:
    """Raw SI candidate dimensions consumed by the 2D Gmsh mesh generator."""

    pole_pairs: int
    num_slots: int
    coil_span_slots: int
    turns_per_coil: int
    parallel_paths: int
    airgap_diameter_m: float
    stack_length_m: float
    stator_outer_diameter_m: float
    slot_height_m: float
    tooth_width_m: float
    slot_opening_m: float
    stator_yoke_thickness_m: float
    magnet_thickness_m: float
    rotor_sleeve_thickness_m: float
    mechanical_airgap_m: float
    rotor_hub_thickness_m: float
    tooth_tip_height_m: float = 0.0012
    magnet_corner_chamfer_m: float = 0.0003
    halbach_segments_per_pole: int = 2


@dataclass(frozen=True)
class MeshBuildResult:
    """Outputs and quality metrics from a single 2D Gmsh mesh build."""

    msh_path: Path
    full_domain: bool
    sector_symmetry: int
    boundary_condition: Literal["periodic", "anti_periodic"]
    refinement_factor: float
    sizing: MeshSizingTargets
    stepping_plan: SteppingPlan
    radii_m: dict[str, float]
    physical_groups: dict[str, int]
    magnet_segments: list[dict[str, Any]]
    slot_count_in_mesh: int
    total_triangles: int
    airgap_triangles: int
    rotor_mb_segments: int
    stator_mb_segments: int
    min_sicn_global: float
    min_sicn_airgap: float
    inverted_elements: int
    passed: bool


def load_candidate_geometry(
    candidate_json_path: Path | str = DEFAULT_CANDIDATE_PATH,
    *,
    tooth_tip_height_m: float = 0.0012,
    magnet_corner_chamfer_m: float = 0.0003,
    halbach_segments_per_pole: int = 2,
) -> CandidateMeshGeometry:
    """Load promoted candidate geometry from a Stage 5.2b hand-off JSON."""
    payload = json.loads(Path(candidate_json_path).read_text(encoding="utf-8"))
    g = payload["geom"]
    return CandidateMeshGeometry(
        pole_pairs=int(g["pole_pairs"]),
        num_slots=int(g["num_slots"]),
        coil_span_slots=int(g["coil_span_slots"]),
        turns_per_coil=int(g["turns_per_coil"]),
        parallel_paths=int(g["parallel_paths"]),
        airgap_diameter_m=float(g["airgap_diameter_m"]),
        stack_length_m=float(g["stack_length_m"]),
        stator_outer_diameter_m=float(g["stator_outer_diameter_m"]),
        slot_height_m=float(g["slot_height_m"]),
        tooth_width_m=float(g["tooth_width_m"]),
        slot_opening_m=float(g["slot_opening_m"]),
        stator_yoke_thickness_m=float(g["stator_yoke_thickness_m"]),
        magnet_thickness_m=float(g["magnet_thickness_m"]),
        rotor_sleeve_thickness_m=float(g["rotor_sleeve_thickness_m"]),
        mechanical_airgap_m=float(g["mechanical_airgap_m"]),
        rotor_hub_thickness_m=float(g["rotor_hub_thickness_m"]),
        tooth_tip_height_m=tooth_tip_height_m,
        magnet_corner_chamfer_m=magnet_corner_chamfer_m,
        halbach_segments_per_pole=halbach_segments_per_pole,
    )


def _pt_xy(r: float, theta_rad: float) -> tuple[float, float]:
    return r * math.cos(theta_rad), r * math.sin(theta_rad)


def _rot_affine_4x4(angle_rad: float) -> list[float]:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return [
        c, -s, 0.0, 0.0,
        s,  c, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]


def _compute_radii(cfg: DesignRequirements, cand: CandidateMeshGeometry) -> dict[str, float]:
    wc = cfg.winding_and_cooling
    r_s = 0.5 * cand.airgap_diameter_m
    t_bore_sl = wc.stator_bore_sleeve_thickness_m
    r_bore_sl_in = r_s - t_bore_sl
    r_sl_out = r_s - cand.mechanical_airgap_m
    eff_gap = r_bore_sl_in - r_sl_out
    if eff_gap <= 0.0:
        raise ValueError(
            f"Effective fluid airgap <= 0 ({eff_gap:.6e} m); check stator_bore_sleeve_thickness_m."
        )
    h_r = eff_gap / 5.0
    r_ag_r1 = r_sl_out + h_r
    r_mb_rotor = r_sl_out + 2.0 * h_r
    r_mb_stator = r_sl_out + 3.0 * h_r
    r_mst_contour = r_sl_out + 4.0 * h_r

    r_mag_out = r_sl_out - cand.rotor_sleeve_thickness_m
    r_mag_in = r_mag_out - cand.magnet_thickness_m
    r_hub_in = r_mag_in - cand.rotor_hub_thickness_m

    r_lip_out = r_s + cand.tooth_tip_height_m
    r_cu_in = r_lip_out + wc.wedge_height_m
    r_slot_bot = r_cu_in + cand.slot_height_m
    r_stator_od = 0.5 * cand.stator_outer_diameter_m
    r_layer_mid = 0.5 * (r_cu_in + r_slot_bot)

    return {
        "r_hub_in": r_hub_in,
        "r_mag_in": r_mag_in,
        "r_mag_out": r_mag_out,
        "r_sl_out": r_sl_out,
        "r_ag_r1": r_ag_r1,
        "r_mb_rotor": r_mb_rotor,
        "r_mb_stator": r_mb_stator,
        "r_mst_contour": r_mst_contour,
        "r_bore_sleeve_in": r_bore_sl_in,
        "r_stator_bore": r_s,
        "r_lip_out": r_lip_out,
        "r_cu_in": r_cu_in,
        "r_layer_mid": r_layer_mid,
        "r_slot_bot": r_slot_bot,
        "r_stator_od": r_stator_od,
    }


def _add_arc_chain(
    geo: Any,
    origin_tag: int,
    p_start: int,
    p_end: int,
    r: float,
    theta_start: float,
    theta_end: float,
    lc: float,
    *,
    max_span_rad: float = 0.65 * math.pi,
) -> list[int]:
    """Add one or more circle arcs (< pi each) from ``p_start`` to ``p_end``."""
    span = theta_end - theta_start
    if span <= 0.0:
        raise ValueError(f"Arc span must be positive, got {span}")
    n_sub = max(1, math.ceil(span / max_span_rad))
    arcs: list[int] = []
    prev_p = p_start
    for i in range(1, n_sub + 1):
        if i == n_sub:
            next_p = p_end
        else:
            ang = theta_start + span * (i / n_sub)
            x, y = _pt_xy(r, ang)
            next_p = geo.addPoint(x, y, 0.0, lc)
        arcs.append(geo.addCircleArc(prev_p, origin_tag, next_p))
        prev_p = next_p
    return arcs


def generate_motor_mesh(
    cfg: DesignRequirements,
    cand: CandidateMeshGeometry,
    output_msh_path: Path | str,
    *,
    full_domain: bool = False,
    for_moving_band: bool = True,
    refinement_factor: float = 1.0,
    resolve_conductor_eddy: bool | None = None,
) -> MeshBuildResult:
    """Build and export a conformal 2D Gmsh MSH v2.2 mesh with 3-band MovingBand2D air gap."""
    import gmsh

    if cfg.machine_topology.flux_direction != "radial_inner_rotor":
        raise NotImplementedError(
            f"2D mesh generator currently supports 'radial_inner_rotor' SPM; got "
            f"{cfg.machine_topology.flux_direction!r}."
        )
    if refinement_factor < 1.0:
        raise ValueError(f"refinement_factor must be >= 1.0, got {refinement_factor}")
    if not (0.0002 <= cand.magnet_corner_chamfer_m <= 0.0005):
        raise ValueError(
            f"magnet_corner_chamfer_m={cand.magnet_corner_chamfer_m*1e3:.3f} mm must lie in [0.2, 0.5] mm."
        )

    wc = cfg.winding_and_cooling
    el = cfg.electrical_operating_limits
    layers = wc.coils_per_slot_layers or 2
    if layers != 2:
        raise NotImplementedError(f"Only double-layer slots (layers=2) implemented, got {layers}.")

    if full_domain:
        sector_sym = 1
        bc_type: Literal["periodic", "anti_periodic"] = "periodic"
    else:
        sector_sym, bc_type = sector_boundary_condition(
            pole_pairs=cand.pole_pairs,
            num_slots=cand.num_slots,
            double_layer=True,
            has_eccentricity=False,
            for_moving_band=for_moving_band,
        )

    mesh_inputs = build_mesh_geometry_inputs(
        cfg,
        airgap_diameter_m=cand.airgap_diameter_m,
        slot_opening_m=cand.slot_opening_m,
        tooth_width_m=cand.tooth_width_m,
        stator_yoke_thickness_m=cand.stator_yoke_thickness_m,
        rotor_yoke_thickness_m=cand.rotor_hub_thickness_m,
        magnet_thickness_m=cand.magnet_thickness_m,
        pole_pairs=cand.pole_pairs,
        num_slots=cand.num_slots,
        tooth_tip_thickness_m=cand.tooth_tip_height_m,
        has_eccentricity=full_domain,
        rotor_sleeve_thickness_m=cand.rotor_sleeve_thickness_m,
        candidate_mechanical_airgap_m=cand.mechanical_airgap_m,
    )
    # Override sector symmetry & magnet_corner_fillet_m with candidate chamfer
    from dataclasses import replace

    mesh_inputs = replace(
        mesh_inputs,
        sector_symmetry=sector_sym,
        magnet_corner_fillet_m=cand.magnet_corner_chamfer_m,
    )
    base_sizing = compute_mesh_sizing(mesh_inputs)

    n_mag_total = 2 * cand.pole_pairs * cand.halbach_segments_per_pole
    align_quantum = math.lcm(cand.num_slots, n_mag_total)
    target_sb_full = math.ceil(base_sizing.sliding_band_nodes_full_circle * refinement_factor)
    n_sb_full = math.ceil(target_sb_full / align_quantum) * align_quantum
    n_sb_sector = n_sb_full // sector_sym
    n_slots_dom = cand.num_slots // sector_sym
    n_sb_per_slot = n_sb_full // cand.num_slots
    if n_mag_total % sector_sym != 0:
        raise ValueError(
            f"Total Halbach magnet segments ({n_mag_total}) not divisible by sector_symmetry ({sector_sym})."
        )
    n_mag_dom = n_mag_total // sector_sym
    if n_sb_sector % n_mag_dom != 0:
        raise ValueError(
            f"Sliding-band sector nodes ({n_sb_sector}) not divisible by magnet segments ({n_mag_dom})."
        )
    n_sb_per_mag = n_sb_sector // n_mag_dom

    stepping_plan = compute_stepping_plan(
        pole_pairs=cand.pole_pairs,
        num_slots=cand.num_slots,
        num_phases=el.num_phases,
        sliding_band_nodes_full_circle=n_sb_full,
        axial_skew_steps=cfg.machine_topology.axial_skew_steps,
        total_skew_angle_mech_deg=cfg.machine_topology.total_skew_angle_mech_deg,
    )

    radii = _compute_radii(cfg, cand)
    r_hub_in = radii["r_hub_in"]
    r_mag_in = radii["r_mag_in"]
    r_mag_out = radii["r_mag_out"]
    r_sl_out = radii["r_sl_out"]
    r_ag_r1 = radii["r_ag_r1"]
    r_mb_rotor = radii["r_mb_rotor"]
    r_mb_stator = radii["r_mb_stator"]
    r_mst = radii["r_mst_contour"]
    r_bore_sl_in = radii["r_bore_sleeve_in"]
    r_s = radii["r_stator_bore"]
    r_lip_out = radii["r_lip_out"]
    r_cu_in = radii["r_cu_in"]
    r_layer_mid = radii["r_layer_mid"]
    r_slot_bot = radii["r_slot_bot"]
    r_stator_od = radii["r_stator_od"]

    if resolve_conductor_eddy is None:
        resolve_conductor_eddy = wc.conductor_type != "compacted_litz"

    # Element sizes (raw SI, scaled by 1/refinement_factor)
    inv_r = 1.0 / refinement_factor
    lc_ag_circ = (math.pi * cand.airgap_diameter_m / n_sb_full)
    lc_tip = min(base_sizing.lc_bridge_or_tip_m, cand.tooth_tip_height_m / 3.0, 0.00025) * inv_r
    lc_mag_corner = min(base_sizing.lc_magnet_corner_m, cand.magnet_corner_chamfer_m) * inv_r
    lc_tooth = base_sizing.lc_tooth_m * inv_r
    lc_yoke = base_sizing.lc_stator_yoke_m * inv_r
    lc_cu = (
        base_sizing.lc_conductor_m * inv_r
        if (resolve_conductor_eddy and base_sizing.lc_conductor_m is not None)
        else min(0.0009, base_sizing.lc_tooth_m * 1.45) * inv_r
    )
    lc_liner = min(0.00032, max(0.00022, wc.slot_liner_thickness_m * 1.05)) * inv_r

    # Eddy-current skin-depth cap at 2*f_sw (40 kHz) for solid magnets, CFRP sleeve, and hub
    f_eddy = 2.0 * el.f_switching_pwm_hz
    delta_hub = skin_depth_m(_DEFAULT_HUB_RESISTIVITY_OHM_M, f_eddy)
    lc_hub = min(base_sizing.lc_rotor_yoke_m, delta_hub / 2.5) * inv_r
    lc_mag = (
        (base_sizing.lc_magnet_eddy_m if base_sizing.lc_magnet_eddy_m is not None else 0.001)
        * inv_r
    )
    lc_cfrp = (
        (base_sizing.lc_cfrp_sleeve_m if base_sizing.lc_cfrp_sleeve_m is not None else 0.0008)
        * inv_r
    )
    lc_bore_sl = min(0.00025, max(0.00018, wc.stator_bore_sleeve_thickness_m / 2.0)) * inv_r

    alpha_s = 2.0 * math.pi / cand.num_slots
    alpha_m = 2.0 * math.pi / n_mag_total
    theta_dom = 2.0 * math.pi / sector_sym
    c_chamfer = cand.magnet_corner_chamfer_m
    t_lin = wc.slot_liner_thickness_m
    t_sep = wc.phase_separator_thickness_m
    w_t = cand.tooth_width_m
    b_s0 = cand.slot_opening_m
    has_bore_sleeve = wc.stator_bore_sleeve_thickness_m > 1e-9

    # Transfinite division split across one stator slot pitch on r_bore_sleeve_in
    # so the nodes on r_bore_sleeve_in remain EXACTLY uniform for MovingBand2D.
    phi_open = math.asin(0.5 * b_s0 / r_s)
    frac_open = (2.0 * phi_open) / alpha_s
    n_open = max(4, int(round(frac_open * n_sb_per_slot)))
    if (n_sb_per_slot - n_open) % 2 != 0:
        n_open += 1
    n_shoe = (n_sb_per_slot - n_open) // 2
    assert 2 * n_shoe + n_open == n_sb_per_slot and n_shoe >= 2

    out_path = Path(output_msh_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    physical_groups: dict[str, int] = {
        "RotorHub": TAG_ROTOR_HUB,
        "RotorSleeve": TAG_ROTOR_SLEEVE,
        "RotorAirgap": TAG_ROTOR_AIRGAP,
        "StatorAirgap": TAG_STATOR_AIRGAP,
        "StatorIron": TAG_STATOR_IRON,
        "SlotOpening": TAG_SLOT_OPENING,
        "SlotWedge": TAG_SLOT_WEDGE,
        "SlotLiner": TAG_SLOT_LINER,
        "MagnetAdhesive": TAG_MAGNET_ADHESIVE,
    }
    if has_bore_sleeve:
        physical_groups["StatorBoreSleeve"] = TAG_STATOR_BORE_SLEEVE

    magnet_segments: list[dict[str, Any]] = []

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    try:
        gmsh.model.add("fe_s13_rear_mgu_v2_2d" + ("_full" if full_domain else "_sector"))
        geo = gmsh.model.geo
        origin = geo.addPoint(0.0, 0.0, 0.0, lc_yoke)

        # =====================================================================
        # A. STATOR (n_slots_dom cells, tooth-centered periodic cut theta = 0)
        # =====================================================================
        stator_iron_surfs: list[int] = []
        slot_open_surfs: list[int] = []
        slot_wedge_surfs: list[int] = []
        slot_liner_surfs: list[int] = []
        bore_sleeve_surfs: list[int] = []
        stator_ag_surfs: list[int] = []
        stator_mb_curves: list[int] = []
        mst_curves: list[int] = []
        outer_bnd_curves: list[int] = []
        layer_in_surfs: list[int] = []
        layer_out_surfs: list[int] = []

        # Track boundary node arrays along k = 0 .. n_slots_dom (index n_slots_dom wraps to 0 if full_domain)
        def _new_slot_boundary(theta_b: float) -> dict[str, int]:
            return {
                "mb": geo.addPoint(*_pt_xy(r_mb_stator, theta_b), 0.0, lc_ag_circ),
                "mst": geo.addPoint(*_pt_xy(r_mst, theta_b), 0.0, lc_ag_circ),
                "bs_in": geo.addPoint(*_pt_xy(r_bore_sl_in, theta_b), 0.0, lc_ag_circ),
                "s": geo.addPoint(*_pt_xy(r_s, theta_b), 0.0, lc_tip),
                "od": geo.addPoint(*_pt_xy(r_stator_od, theta_b), 0.0, lc_yoke),
            }

        b_nodes: list[dict[str, int]] = []
        for k in range(n_slots_dom):
            b_nodes.append(_new_slot_boundary(k * alpha_s))
        if full_domain:
            b_nodes.append(b_nodes[0])
        else:
            b_nodes.append(_new_slot_boundary(theta_dom))

        # Radial curves at boundary indices (only create distinct radial lines once per boundary)
        b_rad: list[dict[str, int]] = []
        for idx in range(n_slots_dom if full_domain else n_slots_dom + 1):
            bn = b_nodes[idx]
            l_ag_in = geo.addLine(bn["mb"], bn["mst"])
            l_ag_out = geo.addLine(bn["mst"], bn["bs_in"])
            geo.mesh.setTransfiniteCurve(l_ag_in, 2)
            geo.mesh.setTransfiniteCurve(l_ag_out, 2)
            d: dict[str, int] = {"ag_in": l_ag_in, "ag_out": l_ag_out}
            if has_bore_sleeve:
                l_bs = geo.addLine(bn["bs_in"], bn["s"])
                geo.mesh.setTransfiniteCurve(l_bs, 3)  # 2 radial divisions (0.20 mm each)
                d["bs"] = l_bs
            l_st = geo.addLine(bn["s"], bn["od"])
            d["st"] = l_st
            b_rad.append(d)
        if full_domain:
            b_rad.append(b_rad[0])

        master_stator_curves = [b_rad[0]["ag_in"], b_rad[0]["ag_out"]]
        slave_stator_curves = [b_rad[-1]["ag_in"], b_rad[-1]["ag_out"]]
        if has_bore_sleeve:
            master_stator_curves.append(b_rad[0]["bs"])
            slave_stator_curves.append(b_rad[-1]["bs"])
        master_stator_curves.append(b_rad[0]["st"])
        slave_stator_curves.append(b_rad[-1]["st"])

        phi_open_out = math.asin(0.5 * b_s0 / r_lip_out)
        phi_w_in = math.asin((0.5 * w_t) / r_cu_in)
        phi_w_bot = math.asin((0.5 * w_t) / r_slot_bot)
        phi_cu_in = math.asin((0.5 * w_t + t_lin) / (r_cu_in + t_lin))
        phi_cu_m1 = math.asin((0.5 * w_t + t_lin) / (r_layer_mid - 0.5 * t_sep))
        phi_cu_m2 = math.asin((0.5 * w_t + t_lin) / (r_layer_mid + 0.5 * t_sep))
        phi_cu_bot = math.asin((0.5 * w_t + t_lin) / (r_slot_bot - t_lin))

        for k in range(n_slots_dom):
            t0 = k * alpha_s
            t1 = (k + 1) * alpha_s
            tc = (k + 0.5) * alpha_s
            bn0, bn1 = b_nodes[k], b_nodes[k + 1]
            br0, br1 = b_rad[k], b_rad[k + 1]

            # -- StatorAirgap (2 exact structured transfinite layers) --
            c_mb = geo.addCircleArc(bn0["mb"], origin, bn1["mb"])
            c_mst = geo.addCircleArc(bn0["mst"], origin, bn1["mst"])
            c_bs_in = geo.addCircleArc(bn0["bs_in"], origin, bn1["bs_in"])
            for c_arc in (c_mb, c_mst, c_bs_in):
                geo.mesh.setTransfiniteCurve(c_arc, n_sb_per_slot + 1)
            stator_mb_curves.append(c_mb)
            mst_curves.append(c_mst)

            cl_ag1 = geo.addCurveLoop([c_mb, br1["ag_in"], -c_mst, -br0["ag_in"]])
            s_ag1 = geo.addPlaneSurface([cl_ag1])
            geo.mesh.setTransfiniteSurface(s_ag1, arrangement="Alternate", cornerTags=[bn0["mb"], bn1["mb"], bn1["mst"], bn0["mst"]])
            cl_ag2 = geo.addCurveLoop([c_mst, br1["ag_out"], -c_bs_in, -br0["ag_out"]])
            s_ag2 = geo.addPlaneSurface([cl_ag2])
            geo.mesh.setTransfiniteSurface(s_ag2, arrangement="Alternate", cornerTags=[bn0["mst"], bn1["mst"], bn1["bs_in"], bn0["bs_in"]])
            stator_ag_surfs.extend([s_ag1, s_ag2])

            # -- Slot opening points on r_s and r_lip_out --
            p_so_s_l = geo.addPoint(*_pt_xy(r_s, tc - phi_open), 0.0, lc_tip)
            p_so_s_r = geo.addPoint(*_pt_xy(r_s, tc + phi_open), 0.0, lc_tip)
            c_s_l = geo.addCircleArc(bn0["s"], origin, p_so_s_l)
            c_s_m = geo.addCircleArc(p_so_s_l, origin, p_so_s_r)
            c_s_r = geo.addCircleArc(p_so_s_r, origin, bn1["s"])
            geo.mesh.setTransfiniteCurve(c_s_l, n_shoe + 1)
            geo.mesh.setTransfiniteCurve(c_s_m, n_open + 1)
            geo.mesh.setTransfiniteCurve(c_s_r, n_shoe + 1)

            if has_bore_sleeve:
                # Single conformal StatorBoreSleeve block matching uniform c_bs_in nodes
                # (n_sb_per_slot intervals) to exact tooth-shoe / slot-opening nodes on r_s
                # (n_shoe + n_open + n_shoe = n_sb_per_slot intervals).
                cl_bs = geo.addCurveLoop([c_bs_in, br1["bs"], -c_s_r, -c_s_m, -c_s_l, -br0["bs"]])
                s_bs = geo.addPlaneSurface([cl_bs])
                bore_sleeve_surfs.append(s_bs)

            # -- SlotOpening (r_s to r_lip_out) --
            p_so_o_l = geo.addPoint(*_pt_xy(r_lip_out, tc - phi_open_out), 0.0, lc_tip)
            p_so_o_r = geo.addPoint(*_pt_xy(r_lip_out, tc + phi_open_out), 0.0, lc_tip)
            l_so_l = geo.addLine(p_so_s_l, p_so_o_l)
            l_so_r = geo.addLine(p_so_s_r, p_so_o_r)
            c_so_out = geo.addCircleArc(p_so_o_l, origin, p_so_o_r)
            cl_so = geo.addCurveLoop([c_s_m, l_so_r, -c_so_out, -l_so_l])
            slot_open_surfs.append(geo.addPlaneSurface([cl_so]))

            # -- Slot body / tooth walls (r_cu_in to r_slot_bot) --
            p_w_in_l = geo.addPoint(*_pt_xy(r_cu_in, t0 + phi_w_in), 0.0, lc_liner)
            p_w_in_r = geo.addPoint(*_pt_xy(r_cu_in, t1 - phi_w_in), 0.0, lc_liner)
            p_w_bot_l = geo.addPoint(*_pt_xy(r_slot_bot, t0 + phi_w_bot), 0.0, lc_tooth)
            p_w_bot_r = geo.addPoint(*_pt_xy(r_slot_bot, t1 - phi_w_bot), 0.0, lc_tooth)

            l_wed_l = geo.addLine(p_so_o_l, p_w_in_l)
            l_wed_r = geo.addLine(p_so_o_r, p_w_in_r)
            c_w_in = geo.addCircleArc(p_w_in_l, origin, p_w_in_r)
            cl_wed = geo.addCurveLoop([c_so_out, l_wed_r, -c_w_in, -l_wed_l])
            slot_wedge_surfs.append(geo.addPlaneSurface([cl_wed]))

            l_slot_l = geo.addLine(p_w_in_l, p_w_bot_l)
            l_slot_r = geo.addLine(p_w_in_r, p_w_bot_r)
            c_slot_bot = geo.addCircleArc(p_w_bot_l, origin, p_w_bot_r)
            cl_slot_outer = geo.addCurveLoop([c_w_in, l_slot_r, -c_slot_bot, -l_slot_l])

            # -- Double-layer winding coils inset by slot_liner_thickness_m & separated by phase_separator --
            r_i0 = r_cu_in + t_lin
            r_i1 = r_layer_mid - 0.5 * t_sep
            r_o0 = r_layer_mid + 0.5 * t_sep
            r_o1 = r_slot_bot - t_lin

            # Inner layer (closest to bore)
            pi_0 = geo.addPoint(*_pt_xy(r_i0, t0 + phi_cu_in), 0.0, lc_cu)
            pi_1 = geo.addPoint(*_pt_xy(r_i0, t1 - phi_cu_in), 0.0, lc_cu)
            pi_2 = geo.addPoint(*_pt_xy(r_i1, t1 - phi_cu_m1), 0.0, lc_cu)
            pi_3 = geo.addPoint(*_pt_xy(r_i1, t0 + phi_cu_m1), 0.0, lc_cu)
            ci_b = geo.addCircleArc(pi_0, origin, pi_1)
            li_r = geo.addLine(pi_1, pi_2)
            ci_t = geo.addCircleArc(pi_3, origin, pi_2)
            li_l = geo.addLine(pi_0, pi_3)
            cl_cu_in = geo.addCurveLoop([ci_b, li_r, -ci_t, -li_l])
            layer_in_surfs.append(geo.addPlaneSurface([cl_cu_in]))

            # Outer layer (closest to yoke)
            po_0 = geo.addPoint(*_pt_xy(r_o0, t0 + phi_cu_m2), 0.0, lc_cu)
            po_1 = geo.addPoint(*_pt_xy(r_o0, t1 - phi_cu_m2), 0.0, lc_cu)
            po_2 = geo.addPoint(*_pt_xy(r_o1, t1 - phi_cu_bot), 0.0, lc_cu)
            po_3 = geo.addPoint(*_pt_xy(r_o1, t0 + phi_cu_bot), 0.0, lc_cu)
            co_b = geo.addCircleArc(po_0, origin, po_1)
            lo_r = geo.addLine(po_1, po_2)
            co_t = geo.addCircleArc(po_3, origin, po_2)
            lo_l = geo.addLine(po_0, po_3)
            cl_cu_out = geo.addCurveLoop([co_b, lo_r, -co_t, -lo_l])
            layer_out_surfs.append(geo.addPlaneSurface([cl_cu_out]))

            # SlotLiner + phase separator region (exact outer loop minus two coil holes)
            slot_liner_surfs.append(geo.addPlaneSurface([cl_slot_outer, cl_cu_in, cl_cu_out]))

            # -- StatorIron (two half-teeth + yoke around the slot) --
            c_od = geo.addCircleArc(bn0["od"], origin, bn1["od"])
            outer_bnd_curves.append(c_od)
            cl_iron = geo.addCurveLoop([
                c_s_l, l_so_l, l_wed_l, l_slot_l, c_slot_bot,
                -l_slot_r, -l_wed_r, -l_so_r, c_s_r,
                br1["st"], -c_od, -br0["st"],
            ])
            stator_iron_surfs.append(geo.addPlaneSurface([cl_iron]))

        # =====================================================================
        # B. ROTOR (n_mag_dom chamfered Halbach blocks + adhesive + sleeve + hub)
        # =====================================================================
        rotor_hub_surfs: list[int] = []
        rotor_sleeve_surfs: list[int] = []
        rotor_ag_surfs: list[int] = []
        adhesive_surfs: list[int] = []
        magnet_surfs: list[int] = []
        rotor_mb_curves: list[int] = []
        inner_bnd_curves: list[int] = []

        def _new_mag_boundary(theta_b: float) -> dict[str, int]:
            return {
                "hub_in": geo.addPoint(*_pt_xy(r_hub_in, theta_b), 0.0, lc_hub),
                "mag_in": geo.addPoint(*_pt_xy(r_mag_in, theta_b), 0.0, lc_mag_corner),
                "mag_in_c": geo.addPoint(*_pt_xy(r_mag_in + c_chamfer, theta_b), 0.0, lc_mag_corner),
                "mag_out_c": geo.addPoint(*_pt_xy(r_mag_out - c_chamfer, theta_b), 0.0, lc_mag_corner),
                "mag_out": geo.addPoint(*_pt_xy(r_mag_out, theta_b), 0.0, lc_mag_corner),
                "sl_out": geo.addPoint(*_pt_xy(r_sl_out, theta_b), 0.0, lc_ag_circ),
                "ag_r1": geo.addPoint(*_pt_xy(r_ag_r1, theta_b), 0.0, lc_ag_circ),
                "mb": geo.addPoint(*_pt_xy(r_mb_rotor, theta_b), 0.0, lc_ag_circ),
            }

        m_nodes: list[dict[str, int]] = []
        for j in range(n_mag_dom):
            m_nodes.append(_new_mag_boundary(j * alpha_m))
        if full_domain:
            m_nodes.append(m_nodes[0])
        else:
            m_nodes.append(_new_mag_boundary(theta_dom))

        m_rad: list[dict[str, int]] = []
        for idx in range(n_mag_dom if full_domain else n_mag_dom + 1):
            mn = m_nodes[idx]
            l_hub = geo.addLine(mn["hub_in"], mn["mag_in"])
            l_mc_i = geo.addLine(mn["mag_in"], mn["mag_in_c"])
            l_m_mid = geo.addLine(mn["mag_in_c"], mn["mag_out_c"])
            l_mc_o = geo.addLine(mn["mag_out_c"], mn["mag_out"])
            l_sl = geo.addLine(mn["mag_out"], mn["sl_out"])
            l_ag1 = geo.addLine(mn["sl_out"], mn["ag_r1"])
            l_ag2 = geo.addLine(mn["ag_r1"], mn["mb"])
            geo.mesh.setTransfiniteCurve(l_mc_i, 2)
            geo.mesh.setTransfiniteCurve(l_mc_o, 2)
            geo.mesh.setTransfiniteCurve(l_ag1, 2)
            geo.mesh.setTransfiniteCurve(l_ag2, 2)
            m_rad.append({
                "hub": l_hub,
                "mc_i": l_mc_i,
                "m_mid": l_m_mid,
                "mc_o": l_mc_o,
                "sl": l_sl,
                "ag1": l_ag1,
                "ag2": l_ag2,
            })
        if full_domain:
            m_rad.append(m_rad[0])

        master_rotor_curves = [
            m_rad[0]["hub"], m_rad[0]["mc_i"], m_rad[0]["m_mid"],
            m_rad[0]["mc_o"], m_rad[0]["sl"], m_rad[0]["ag1"], m_rad[0]["ag2"],
        ]
        slave_rotor_curves = [
            m_rad[-1]["hub"], m_rad[-1]["mc_i"], m_rad[-1]["m_mid"],
            m_rad[-1]["mc_o"], m_rad[-1]["sl"], m_rad[-1]["ag1"], m_rad[-1]["ag2"],
        ]

        dth_in = c_chamfer / r_mag_in
        dth_out = c_chamfer / r_mag_out
        seg_per_pp = 2 * cand.halbach_segments_per_pole

        for j in range(n_mag_dom):
            t0 = j * alpha_m
            t1 = (j + 1) * alpha_m
            tc = 0.5 * (t0 + t1)
            mn0, mn1 = m_nodes[j], m_nodes[j + 1]
            mr0, mr1 = m_rad[j], m_rad[j + 1]

            # -- RotorAirgap (2 exact structured transfinite layers) --
            c_sl_out = geo.addCircleArc(mn0["sl_out"], origin, mn1["sl_out"])
            c_ag_r1 = geo.addCircleArc(mn0["ag_r1"], origin, mn1["ag_r1"])
            c_mb_r = geo.addCircleArc(mn0["mb"], origin, mn1["mb"])
            for c_arc in (c_sl_out, c_ag_r1, c_mb_r):
                geo.mesh.setTransfiniteCurve(c_arc, n_sb_per_mag + 1)
            rotor_mb_curves.append(c_mb_r)

            cl_rag1 = geo.addCurveLoop([c_sl_out, mr1["ag1"], -c_ag_r1, -mr0["ag1"]])
            s_rag1 = geo.addPlaneSurface([cl_rag1])
            geo.mesh.setTransfiniteSurface(s_rag1, arrangement="Alternate", cornerTags=[mn0["sl_out"], mn1["sl_out"], mn1["ag_r1"], mn0["ag_r1"]])
            cl_rag2 = geo.addCurveLoop([c_ag_r1, mr1["ag2"], -c_mb_r, -mr0["ag2"]])
            s_rag2 = geo.addPlaneSurface([cl_rag2])
            geo.mesh.setTransfiniteSurface(s_rag2, arrangement="Alternate", cornerTags=[mn0["ag_r1"], mn1["ag_r1"], mn1["mb"], mn0["mb"]])
            rotor_ag_surfs.extend([s_rag1, s_rag2])

            # -- 4-corner chamfered Halbach magnet segment & adhesive corner pockets --
            pi_l = geo.addPoint(*_pt_xy(r_mag_in, t0 + dth_in), 0.0, lc_mag_corner)
            pi_r = geo.addPoint(*_pt_xy(r_mag_in, t1 - dth_in), 0.0, lc_mag_corner)
            po_l = geo.addPoint(*_pt_xy(r_mag_out, t0 + dth_out), 0.0, lc_mag_corner)
            po_r = geo.addPoint(*_pt_xy(r_mag_out, t1 - dth_out), 0.0, lc_mag_corner)

            c_mi_cl = geo.addCircleArc(mn0["mag_in"], origin, pi_l)
            c_mi_mid = geo.addCircleArc(pi_l, origin, pi_r)
            c_mi_cr = geo.addCircleArc(pi_r, origin, mn1["mag_in"])
            c_mo_cl = geo.addCircleArc(mn0["mag_out"], origin, po_l)
            c_mo_mid = geo.addCircleArc(po_l, origin, po_r)
            c_mo_cr = geo.addCircleArc(po_r, origin, mn1["mag_out"])
            for c_ch in (c_mi_cl, c_mi_cr, c_mo_cl, c_mo_cr):
                geo.mesh.setTransfiniteCurve(c_ch, 2)

            l_ch_il = geo.addLine(pi_l, mn0["mag_in_c"])
            l_ch_ir = geo.addLine(pi_r, mn1["mag_in_c"])
            l_ch_ol = geo.addLine(mn0["mag_out_c"], po_l)
            l_ch_or = geo.addLine(mn1["mag_out_c"], po_r)

            # 4 corner adhesive pocket triangles
            adhesive_surfs.append(geo.addPlaneSurface([geo.addCurveLoop([c_mi_cl, l_ch_il, -mr0["mc_i"]])]))
            adhesive_surfs.append(geo.addPlaneSurface([geo.addCurveLoop([c_mi_cr, mr1["mc_i"], -l_ch_ir])]))
            adhesive_surfs.append(geo.addPlaneSurface([geo.addCurveLoop([mr0["mc_o"], c_mo_cl, -l_ch_ol])]))
            adhesive_surfs.append(geo.addPlaneSurface([geo.addCurveLoop([-mr1["mc_o"], l_ch_or, c_mo_cr])]))

            # Main chamfered magnet surface
            cl_mag = geo.addCurveLoop([
                c_mi_mid, l_ch_ir, mr1["m_mid"], l_ch_or,
                -c_mo_mid, -l_ch_ol, -mr0["m_mid"], -l_ch_il,
            ])
            s_mag = geo.addPlaneSurface([cl_mag])
            magnet_surfs.append(s_mag)

            # Outward-focusing Halbach magnetization vector: M_r = M0 cos(p*th), M_th = -M0 sin(p*th)
            m_rel_deg = -((j % seg_per_pp) * (360.0 / seg_per_pp))
            m_global_deg = math.degrees(tc) + m_rel_deg
            magnet_segments.append({
                "index": j,
                "physical_tag": TAG_MAGNET_BASE + j,
                "theta_start_deg": math.degrees(t0),
                "theta_end_deg": math.degrees(t1),
                "theta_center_deg": math.degrees(tc),
                "m_angle_from_radial_deg": m_rel_deg,
                "m_global_angle_deg": m_global_deg,
            })

            # -- RotorSleeve (conformal with Magnets + Adhesive + RotorAirgap) --
            cl_slv = geo.addCurveLoop([
                c_mo_cl, c_mo_mid, c_mo_cr, mr1["sl"], -c_sl_out, -mr0["sl"],
            ])
            rotor_sleeve_surfs.append(geo.addPlaneSurface([cl_slv]))

            # -- RotorHub (Ti-6Al-4V non-magnetic hub) --
            c_hub_in = geo.addCircleArc(mn0["hub_in"], origin, mn1["hub_in"])
            inner_bnd_curves.append(c_hub_in)
            cl_hub = geo.addCurveLoop([
                c_hub_in, mr1["hub"], -c_mi_cr, -c_mi_mid, -c_mi_cl, -mr0["hub"],
            ])
            rotor_hub_surfs.append(geo.addPlaneSurface([cl_hub]))

        # Assign interior magnet / sleeve / hub mesh sizes via point characteristic lengths
        geo.synchronize()

        # Apply regional size constraints (skin-depth & thickness caps)
        gmsh.model.mesh.setSize(
            gmsh.model.getEntitiesInBoundingBox(-r_mag_out, -r_mag_out, -1, r_mag_out, r_mag_out, 1, dim=0),
            lc_mag,
        )
        # Re-apply tighter corner & hub sizes via explicit point sets after sync
        # Set lc_cfrp on sleeve surface boundary nodes? Easier: use MeshSize field for clean grading!
        field_list: list[int] = []
        # Distance/Threshold field keeps magnet & sleeve interior capped at skin depth without coarsening airgap
        f_mag_const = gmsh.model.mesh.field.add("Constant")
        gmsh.model.mesh.field.setNumbers(f_mag_const, "SurfacesList", magnet_surfs)
        gmsh.model.mesh.field.setNumber(f_mag_const, "VIn", lc_mag)
        gmsh.model.mesh.field.setNumber(f_mag_const, "VOut", lc_yoke)
        field_list.append(f_mag_const)

        f_slv_const = gmsh.model.mesh.field.add("Constant")
        gmsh.model.mesh.field.setNumbers(f_slv_const, "SurfacesList", rotor_sleeve_surfs)
        gmsh.model.mesh.field.setNumber(f_slv_const, "VIn", lc_cfrp)
        gmsh.model.mesh.field.setNumber(f_slv_const, "VOut", lc_yoke)
        field_list.append(f_slv_const)

        f_hub_const = gmsh.model.mesh.field.add("Constant")
        gmsh.model.mesh.field.setNumbers(f_hub_const, "SurfacesList", rotor_hub_surfs)
        gmsh.model.mesh.field.setNumber(f_hub_const, "VIn", lc_hub)
        gmsh.model.mesh.field.setNumber(f_hub_const, "VOut", lc_yoke)
        field_list.append(f_hub_const)

        f_cu_const = gmsh.model.mesh.field.add("Constant")
        gmsh.model.mesh.field.setNumbers(f_cu_const, "SurfacesList", layer_in_surfs + layer_out_surfs)
        gmsh.model.mesh.field.setNumber(f_cu_const, "VIn", lc_cu)
        gmsh.model.mesh.field.setNumber(f_cu_const, "VOut", lc_yoke)
        field_list.append(f_cu_const)

        f_lin_const = gmsh.model.mesh.field.add("Constant")
        gmsh.model.mesh.field.setNumbers(f_lin_const, "SurfacesList", slot_liner_surfs)
        gmsh.model.mesh.field.setNumber(f_lin_const, "VIn", lc_liner)
        gmsh.model.mesh.field.setNumber(f_lin_const, "VOut", lc_yoke)
        field_list.append(f_lin_const)

        f_tip_const = gmsh.model.mesh.field.add("Constant")
        gmsh.model.mesh.field.setNumbers(f_tip_const, "SurfacesList", slot_open_surfs + slot_wedge_surfs)
        gmsh.model.mesh.field.setNumber(f_tip_const, "VIn", lc_tip)
        gmsh.model.mesh.field.setNumber(f_tip_const, "VOut", lc_yoke)
        field_list.append(f_tip_const)

        if has_bore_sleeve:
            f_bs_const = gmsh.model.mesh.field.add("Constant")
            gmsh.model.mesh.field.setNumbers(f_bs_const, "SurfacesList", bore_sleeve_surfs)
            gmsh.model.mesh.field.setNumber(f_bs_const, "VIn", lc_bore_sl)
            gmsh.model.mesh.field.setNumber(f_bs_const, "VOut", lc_yoke)
            field_list.append(f_bs_const)

        # Reset oversized global point cap back to lc_yoke and let Min field govern
        f_min = gmsh.model.mesh.field.add("Min")
        gmsh.model.mesh.field.setNumbers(f_min, "FieldsList", field_list)
        gmsh.model.mesh.field.setAsBackgroundMesh(f_min)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 1)
        gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 1)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
        gmsh.option.setNumber("Mesh.CharacteristicLengthMax", lc_yoke)

        # Enforce exact periodic curve pairing for sector solves
        if not full_domain:
            rot_mat = _rot_affine_4x4(theta_dom)
            for c_m, c_s in zip(master_stator_curves, slave_stator_curves):
                gmsh.model.mesh.setPeriodic(1, [c_s], [c_m], rot_mat)
            for c_m, c_s in zip(master_rotor_curves, slave_rotor_curves):
                gmsh.model.mesh.setPeriodic(1, [c_s], [c_m], rot_mat)

        # Physical groups (strictly disjoint for MSH v2.2)
        gmsh.model.addPhysicalGroup(2, rotor_hub_surfs, tag=TAG_ROTOR_HUB, name="RotorHub")
        gmsh.model.addPhysicalGroup(2, rotor_sleeve_surfs, tag=TAG_ROTOR_SLEEVE, name="RotorSleeve")
        gmsh.model.addPhysicalGroup(2, rotor_ag_surfs, tag=TAG_ROTOR_AIRGAP, name="RotorAirgap")
        gmsh.model.addPhysicalGroup(2, stator_ag_surfs, tag=TAG_STATOR_AIRGAP, name="StatorAirgap")
        if has_bore_sleeve:
            gmsh.model.addPhysicalGroup(2, bore_sleeve_surfs, tag=TAG_STATOR_BORE_SLEEVE, name="StatorBoreSleeve")
        gmsh.model.addPhysicalGroup(2, stator_iron_surfs, tag=TAG_STATOR_IRON, name="StatorIron")
        gmsh.model.addPhysicalGroup(2, slot_open_surfs, tag=TAG_SLOT_OPENING, name="SlotOpening")
        gmsh.model.addPhysicalGroup(2, slot_wedge_surfs, tag=TAG_SLOT_WEDGE, name="SlotWedge")
        gmsh.model.addPhysicalGroup(2, slot_liner_surfs, tag=TAG_SLOT_LINER, name="SlotLiner")
        gmsh.model.addPhysicalGroup(2, adhesive_surfs, tag=TAG_MAGNET_ADHESIVE, name="MagnetAdhesive")

        for j, s_mag in enumerate(magnet_surfs):
            tag = TAG_MAGNET_BASE + j
            name = f"Magnet_{j}"
            gmsh.model.addPhysicalGroup(2, [s_mag], tag=tag, name=name)
            physical_groups[name] = tag

        for k in range(n_slots_dom):
            t_in = TAG_SLOT_LAYER_IN_BASE + k
            t_out = TAG_SLOT_LAYER_OUT_BASE + k
            n_in = f"SlotLayerIn_{k}"
            n_out = f"SlotLayerOut_{k}"
            gmsh.model.addPhysicalGroup(2, [layer_in_surfs[k]], tag=t_in, name=n_in)
            gmsh.model.addPhysicalGroup(2, [layer_out_surfs[k]], tag=t_out, name=n_out)
            physical_groups[n_in] = t_in
            physical_groups[n_out] = t_out

        gmsh.model.addPhysicalGroup(1, rotor_mb_curves, tag=TAG_BND_ROTOR_MB, name="RotorBndMB")
        gmsh.model.addPhysicalGroup(1, stator_mb_curves, tag=TAG_BND_STATOR_MB, name="StatorBndMB")
        gmsh.model.addPhysicalGroup(1, mst_curves, tag=TAG_BND_MST_CONTOUR, name="MSTContour")
        gmsh.model.addPhysicalGroup(1, outer_bnd_curves, tag=TAG_BND_OUTER, name="OuterBnd")
        gmsh.model.addPhysicalGroup(1, inner_bnd_curves, tag=TAG_BND_INNER, name="InnerBnd")
        physical_groups.update({
            "RotorBndMB": TAG_BND_ROTOR_MB,
            "StatorBndMB": TAG_BND_STATOR_MB,
            "MSTContour": TAG_BND_MST_CONTOUR,
            "OuterBnd": TAG_BND_OUTER,
            "InnerBnd": TAG_BND_INNER,
        })
        if not full_domain:
            gmsh.model.addPhysicalGroup(1, master_rotor_curves, tag=TAG_BND_MASTER_ROTOR, name="MasterRotorBnd")
            gmsh.model.addPhysicalGroup(1, slave_rotor_curves, tag=TAG_BND_SLAVE_ROTOR, name="SlaveRotorBnd")
            gmsh.model.addPhysicalGroup(1, master_stator_curves, tag=TAG_BND_MASTER_STATOR, name="MasterStatorBnd")
            gmsh.model.addPhysicalGroup(1, slave_stator_curves, tag=TAG_BND_SLAVE_STATOR, name="SlaveStatorBnd")
            physical_groups.update({
                "MasterRotorBnd": TAG_BND_MASTER_ROTOR,
                "SlaveRotorBnd": TAG_BND_SLAVE_ROTOR,
                "MasterStatorBnd": TAG_BND_MASTER_STATOR,
                "SlaveStatorBnd": TAG_BND_SLAVE_STATOR,
            })

        # Generate 2D mesh & preserve boundary/transfinite nodes during smoothing
        gmsh.option.setNumber("Mesh.MshFileVersion", 2.2)
        gmsh.option.setNumber("Mesh.Algorithm", 6)
        gmsh.option.setNumber("Mesh.ElementOrder", 1)
        gmsh.option.setNumber("Mesh.SaveAll", 0)
        gmsh.model.mesh.generate(2)
        gmsh.model.mesh.optimize("Relocate2D", niter=5)

        # Evaluate quality metrics
        elem_types, elem_tags, _ = gmsh.model.mesh.getElements(2)
        all_tri_tags = np.concatenate([t for et, t in zip(elem_types, elem_tags) if et == 2])
        all_sicn = np.asarray(gmsh.model.mesh.getElementQualities(all_tri_tags.tolist(), "minSICN"), dtype=float)
        min_sicn_global = float(np.min(all_sicn))
        inverted_elements = int(np.sum(all_sicn <= 0.0))

        ag_tags_list: list[int] = []
        for s_tag in rotor_ag_surfs + stator_ag_surfs:
            etypes_s, etags_s, _ = gmsh.model.mesh.getElements(2, s_tag)
            for et, t in zip(etypes_s, etags_s):
                if et == 2:
                    ag_tags_list.extend(int(x) for x in t)
        ag_sicn = np.asarray(gmsh.model.mesh.getElementQualities(ag_tags_list, "minSICN"), dtype=float)
        min_sicn_airgap = float(np.min(ag_sicn))

        # Count sliding-band line segments on RotorBndMB and StatorBndMB
        rotor_mb_segs = 0
        for c_tag in rotor_mb_curves:
            _, ltags, _ = gmsh.model.mesh.getElements(1, c_tag)
            rotor_mb_segs += sum(len(t) for t in ltags)
        stator_mb_segs = 0
        for c_tag in stator_mb_curves:
            _, ltags, _ = gmsh.model.mesh.getElements(1, c_tag)
            stator_mb_segs += sum(len(t) for t in ltags)

        gmsh.write(str(out_path))
    finally:
        gmsh.finalize()

    updated_sizing = replace(
        base_sizing,
        lc_airgap_circ_m=lc_ag_circ,
        sliding_band_nodes_full_circle=n_sb_full,
        sliding_band_nodes_sector=n_sb_sector,
        angular_node_pitch_deg=360.0 / n_sb_full,
    )

    passed = (
        inverted_elements == 0
        and min_sicn_global >= updated_sizing.min_sicn_global
        and min_sicn_airgap >= updated_sizing.min_sicn_airgap
        and rotor_mb_segs == n_sb_sector
        and stator_mb_segs == n_sb_sector
    )

    return MeshBuildResult(
        msh_path=out_path,
        full_domain=full_domain,
        sector_symmetry=sector_sym,
        boundary_condition=bc_type,
        refinement_factor=refinement_factor,
        sizing=updated_sizing,
        stepping_plan=stepping_plan,
        radii_m=radii,
        physical_groups=physical_groups,
        magnet_segments=magnet_segments,
        slot_count_in_mesh=n_slots_dom,
        total_triangles=int(len(all_tri_tags)),
        airgap_triangles=int(len(ag_tags_list)),
        rotor_mb_segments=rotor_mb_segs,
        stator_mb_segments=stator_mb_segs,
        min_sicn_global=min_sicn_global,
        min_sicn_airgap=min_sicn_airgap,
        inverted_elements=inverted_elements,
        passed=passed,
    )


def generate_mesh_inspection_plot(
    result: MeshBuildResult,
    output_png_path: Path | str = DEFAULT_INSPECTION_PNG_PATH,
) -> Path:
    """Render a 3-panel inspection PNG from the exported MSH v2.2 sector mesh."""
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
    import matplotlib
    import meshio

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.tri as mtri
    from matplotlib.patches import Patch

    msh = meshio.read(result.msh_path)
    pts = msh.points[:, :2] * 1e3  # mm for visual readability

    tri_blocks = []
    phys_blocks = []
    for cell_block, phys_block in zip(msh.cells, msh.cell_data.get("gmsh:physical", [])):
        if cell_block.type == "triangle":
            tri_blocks.append(cell_block.data)
            phys_blocks.append(phys_block)
    tris = np.vstack(tri_blocks)
    phys = np.concatenate(phys_blocks)

    # Category coloring
    cat = np.zeros(len(phys), dtype=int)
    cat[phys == TAG_ROTOR_HUB] = 0
    cat[(phys >= TAG_MAGNET_BASE) & (phys < TAG_MAGNET_BASE + 100)] = 1
    cat[phys == TAG_MAGNET_ADHESIVE] = 2
    cat[phys == TAG_ROTOR_SLEEVE] = 3
    cat[(phys == TAG_ROTOR_AIRGAP) | (phys == TAG_STATOR_AIRGAP)] = 4
    cat[phys == TAG_STATOR_BORE_SLEEVE] = 5
    cat[phys == TAG_STATOR_IRON] = 6
    cat[phys == TAG_SLOT_OPENING] = 7
    cat[phys == TAG_SLOT_WEDGE] = 8
    cat[phys == TAG_SLOT_LINER] = 9
    cat[(phys >= TAG_SLOT_LAYER_IN_BASE) & (phys < TAG_SLOT_LAYER_IN_BASE + 100)] = 10
    cat[(phys >= TAG_SLOT_LAYER_OUT_BASE) & (phys < TAG_SLOT_LAYER_OUT_BASE + 100)] = 11

    palette = [
        "#8c96a0",  # 0 Hub (Ti-6Al-4V)
        "#d95f02",  # 1 Magnets (RECOMA 35E)
        "#e7298a",  # 2 Adhesive corner pockets
        "#252525",  # 3 CFRP sleeve
        "#a6cee3",  # 4 Airgap (Rotor + Stator)
        "#6a3d9a",  # 5 Stator bore sleeve
        "#4e79a7",  # 6 Stator iron (VACOFLUX 48)
        "#e0f3f8",  # 7 Slot opening
        "#b2df8a",  # 8 Wedge
        "#ffd92f",  # 9 Liner + separator
        "#e31a1c",  # 10 Coil layer inner
        "#ff7f00",  # 11 Coil layer outer
    ]
    labels = [
        "Ti-6Al-4V Hub",
        "RECOMA 35E Halbach",
        "Adhesive Pocket",
        "CFRP Sleeve",
        "Airgap (3-Band MB)",
        "Stator Bore Sleeve",
        "VACOFLUX 48 Core",
        "Slot Opening",
        "Slot Wedge",
        "Liner / Separator",
        "Coil Layer (Inner)",
        "Coil Layer (Outer)",
    ]
    from matplotlib.colors import ListedColormap

    cmap = ListedColormap(palette)
    triang = mtri.Triangulation(pts[:, 0], pts[:, 1], tris)

    fig = plt.figure(figsize=(13.5, 8.0), dpi=150)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.25, 1.0], hspace=0.28, wspace=0.22)
    ax_full = fig.add_subplot(gs[:, 0])
    ax_gap = fig.add_subplot(gs[0, 1])
    ax_mag = fig.add_subplot(gs[1, 1])

    # Panel 1: Full domain/sector
    ax_full.tripcolor(triang, facecolors=cat, cmap=cmap, vmin=-0.5, vmax=11.5, edgecolors="none")
    ax_full.set_aspect("equal")
    domain_lbl = "Full 360°" if result.full_domain else f"90° Periodic 2-Pole Sector (sym={result.sector_symmetry})"
    ax_full.set_title(f"1. 2D FEA Mesh — {domain_lbl}", fontsize=11, fontweight="bold")
    ax_full.set_xlabel("x (mm)")
    ax_full.set_ylabel("y (mm)")
    ax_full.grid(True, alpha=0.25)

    handles = [Patch(facecolor=palette[i], edgecolor="#333333", lw=0.4, label=labels[i]) for i in range(len(labels))]
    ax_full.legend(handles=handles, loc="upper right", fontsize=7.0, ncol=2, framealpha=0.92)
    stats_text = (
        f"Triangles: {result.total_triangles:,} (airgap: {result.airgap_triangles:,})\n"
        f"minSICN global: {result.min_sicn_global:.3f} (req >= {result.sizing.min_sicn_global:.2f})\n"
        f"minSICN airgap: {result.min_sicn_airgap:.3f} (req >= {result.sizing.min_sicn_airgap:.2f})\n"
        f"Inverted: {result.inverted_elements} | MB segs: {result.rotor_mb_segments}/{result.stator_mb_segments}\n"
        f"Step: Δθ = {result.stepping_plan.delta_theta_mech_deg:.4f}° mech "
        f"({result.stepping_plan.delta_theta_elec_deg:.2f}° elec)"
    )
    ax_full.text(
        0.02,
        0.02,
        stats_text,
        transform=ax_full.transAxes,
        fontsize=7.3,
        va="bottom",
        family="monospace",
        bbox={"boxstyle": "round,pad=0.35", "fc": "#f8f9fa", "ec": "#888888"},
    )

    # Panel 2: Zoom on tooth tips, slot opening, 0.40 mm bore sleeve & 3-band MovingBand2D airgap
    tc_zoom = math.radians(3.75)  # Center of Slot 0
    cx = result.radii_m["r_stator_bore"] * 1e3 * math.cos(tc_zoom)
    cy = result.radii_m["r_stator_bore"] * 1e3 * math.sin(tc_zoom)
    ax_gap.tripcolor(triang, facecolors=cat, cmap=cmap, vmin=-0.5, vmax=11.5, edgecolors="#222222", lw=0.28)
    # Overlay MSTContour circle arc
    th_arc = np.linspace(0.0, math.radians(15.0), 120)
    r_mst_mm = result.radii_m["r_mst_contour"] * 1e3
    ax_gap.plot(r_mst_mm * np.cos(th_arc), r_mst_mm * np.sin(th_arc), "r--", lw=1.2, label="MSTContour")
    ax_gap.set_xlim(cx - 5.5, cx + 5.5)
    ax_gap.set_ylim(cy - 3.6, cy + 3.6)
    ax_gap.set_aspect("equal")
    ax_gap.set_title("2. Zoom: Tooth Tip, Bore Sleeve & 3-Band Airgap", fontsize=10, fontweight="bold")
    ax_gap.set_xlabel("x (mm)")
    ax_gap.set_ylabel("y (mm)")
    ax_gap.legend(loc="upper right", fontsize=7.5)

    # Panel 3: Zoom on 0.30 mm chamfered Halbach magnet corner + adhesive pocket + sleeve
    ang_m = math.radians(22.5)  # Seam between Magnet_0 and Magnet_1
    mx = result.radii_m["r_mag_out"] * 1e3 * math.cos(ang_m)
    my = result.radii_m["r_mag_out"] * 1e3 * math.sin(ang_m)
    ax_mag.tripcolor(triang, facecolors=cat, cmap=cmap, vmin=-0.5, vmax=11.5, edgecolors="#222222", lw=0.35)
    ax_mag.set_xlim(mx - 2.6, mx + 2.6)
    ax_mag.set_ylim(my - 2.0, my + 2.0)
    ax_mag.set_aspect("equal")
    ax_mag.set_title("3. Zoom: 0.30 mm Magnet Chamfer & Adhesive Pocket", fontsize=10, fontweight="bold")
    ax_mag.set_xlabel("x (mm)")
    ax_mag.set_ylabel("y (mm)")

    fig.suptitle(
        "Stage 6.2 Gmsh 2D FEA Mesh Inspection — FE_S13_Rear_MGU_v2 (Rank #3 Baseline)",
        fontsize=12.5,
        fontweight="bold",
        y=0.975,
    )
    out_png = Path(output_png_path)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=150, bbox_inches="tight")
    plt.close(fig)
    return out_png


def main(argv: list[str] | None = None) -> int:
    del argv
    root = Path(__file__).resolve().parents[2]
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand = load_candidate_geometry(root / DEFAULT_CANDIDATE_PATH)

    res_sector = generate_motor_mesh(
        cfg, cand, root / DEFAULT_SECTOR_MSH_PATH, full_domain=False, for_moving_band=True
    )
    res_full = generate_motor_mesh(
        cfg, cand, root / DEFAULT_FULL_MSH_PATH, full_domain=True, for_moving_band=True
    )
    plot_path = generate_mesh_inspection_plot(res_sector, root / DEFAULT_INSPECTION_PNG_PATH)

    meta = {
        "sector": {
            "msh_path": str(DEFAULT_SECTOR_MSH_PATH),
            "full_domain": res_sector.full_domain,
            "sector_symmetry": res_sector.sector_symmetry,
            "boundary_condition": res_sector.boundary_condition,
            "slot_count_in_mesh": res_sector.slot_count_in_mesh,
            "total_triangles": res_sector.total_triangles,
            "airgap_triangles": res_sector.airgap_triangles,
            "rotor_mb_segments": res_sector.rotor_mb_segments,
            "stator_mb_segments": res_sector.stator_mb_segments,
            "min_sicn_global": res_sector.min_sicn_global,
            "min_sicn_airgap": res_sector.min_sicn_airgap,
            "inverted_elements": res_sector.inverted_elements,
            "passed": res_sector.passed,
            "sizing": asdict(res_sector.sizing),
            "stepping_plan": asdict(res_sector.stepping_plan),
            "radii_m": res_sector.radii_m,
            "physical_groups": res_sector.physical_groups,
            "magnet_segments": res_sector.magnet_segments,
        },
        "full_360": {
            "msh_path": str(DEFAULT_FULL_MSH_PATH),
            "full_domain": res_full.full_domain,
            "sector_symmetry": res_full.sector_symmetry,
            "boundary_condition": res_full.boundary_condition,
            "slot_count_in_mesh": res_full.slot_count_in_mesh,
            "total_triangles": res_full.total_triangles,
            "airgap_triangles": res_full.airgap_triangles,
            "rotor_mb_segments": res_full.rotor_mb_segments,
            "stator_mb_segments": res_full.stator_mb_segments,
            "min_sicn_global": res_full.min_sicn_global,
            "min_sicn_airgap": res_full.min_sicn_airgap,
            "inverted_elements": res_full.inverted_elements,
            "passed": res_full.passed,
            "sizing": asdict(res_full.sizing),
            "stepping_plan": asdict(res_full.stepping_plan),
            "radii_m": res_full.radii_m,
            "physical_groups": res_full.physical_groups,
            "magnet_segments": res_full.magnet_segments,
        },
    }
    meta_path = root / DEFAULT_METADATA_PATH
    meta_path.parent.mkdir(parents=True, exist_ok=True)
    meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    for label, r in (("Sector (90°)", res_sector), ("Full (360°)", res_full)):
        print(
            f"[{('PASS' if r.passed else 'FAIL')}] {label}: tris={r.total_triangles:,} "
            f"(airgap={r.airgap_triangles:,}), MB={r.rotor_mb_segments}/{r.stator_mb_segments}, "
            f"minSICN_global={r.min_sicn_global:.4f}, minSICN_airgap={r.min_sicn_airgap:.4f}, "
            f"inverted={r.inverted_elements}"
        )
    print(f"Metadata saved: {meta_path}")
    print(f"Inspection plot saved: {plot_path}")
    return 0 if (res_sector.passed and res_full.passed) else 1


if __name__ == "__main__":
    sys.exit(main())
