"""Stage A Engineering Study — Multi-Web Rotor-to-Shaft Hub Fix Evaluation.

Evaluates replacing the baseline single central 25 mm Ti-6Al-4V hub web with:
  (0) Baseline: 1 central web (25.0 mm)
  (1) Primary 4-web sweep: 2 end + 2 equally spaced inner webs (6.00, 6.25, 6.50 mm + lightened)
  (2) 2 end webs (12.0, 12.5 mm)
  (3) 3 equally spaced webs (8.00, 8.333, 8.50 mm)
  (4) Engineering tweaks: asymmetric 4-web (8.5/4.0 mm), higher shrink-fit interference (55/60 um),
      stepped-seat shaft OD adjustment, and air-gap / post-grind sensitivity diagnostics.

Strictly Stage A (read-only on config/deliverables/Gate 7): writes only to ``docs/handoff/``.
Uses raw SI units internally and reuses the synced ``src/mechanics/``, ``src/cad/``,
``src/config_adapters.py``, and ``src/postproc/bom_and_mass.py`` modules directly.

Run from repository root::

    MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.handoff.rotor_4web_fix_study
"""

from __future__ import annotations

import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import linalg

from src.cad.geometry_model import (
    RadialMotorCadGeometry,
    build_cad_geometry_from_config,
    compute_geometry_volumes_m3,
    compute_hub_web_max_lighten_fraction,
)
from src.config_adapters import (
    build_cfrp_sleeve_kwargs,
    build_hub_web_rotordynamics_kwargs,
    build_shaft_hub_shrink_fit_kwargs,
)
from src.config_loader import DesignRequirements, load_design_requirements
from src.fea.mesh_generator import DEFAULT_CANDIDATE_PATH, DEFAULT_CONFIG_PATH
from src.materials.material_defaults import AssumedProperty
from src.mechanics.rotor_mechanics import (
    HubWebStiffnessResult,
    _assemble_coupled_rotor_system,
    _find_1x_critical_speeds,
    _OrthotropicLayer,
    _SegmentedMagnetLayer,
    _solve_mag_sleeve_for_inner_u,
    compute_rotor_inertias_kg_m2,
    evaluate_cfrp_sleeve_4corner,
    evaluate_coupled_rotor_rotordynamics,
    evaluate_dynamic_airgap_budget,
    evaluate_hub_axial_growth_profile,
    evaluate_hub_web_stiffness,
    evaluate_shrink_fit_combined_load,
    evaluate_shrink_fits,
    evaluate_unbalance_and_balancing,
    estimate_initial_unbalance_budget,
)
from src.postproc.bom_and_mass import build_bom_and_mass_rollup
from src.postproc.build_stage7_deliverables import (
    BEARING_JOURNAL_DIAMETER_M,
    DEFAULT_3D_MULTIPHYSICS_JSON_PATH,
    DEFAULT_DETAILED_BOM_CSV_PATH,
    SHAFT_CENTER_SPAN_M,
    _load_detailed_non_active_bom_items,
    cfg_for_frozen_0p85mm_eval,
)
# Pinned historical Stage A baseline interference (1-web 25 mm @ 45 um)
HUB_WEB_RADIAL_INTERFERENCE_M = 45.0e-6
from src.postproc.results_analyzer import DEFAULT_RESULTS_JSON_PATH as DEFAULT_63B_JSON_PATH
from src.sizing.analytical_baseline import BEARING_RADIAL_CLEARANCE_M
from src.sizing.electrical_analysis import estimate_end_winding_rl

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DELIVERABLES_SUMMARY_PATH = Path("docs/deliverables/design_package_summary.json")
OUT_JSON_PATH = Path("docs/handoff/rotor_4web_fix_study_results.json")
OUT_MD_PATH = Path("docs/handoff/rotor_4web_fix_study.md")
PLOT_CAMPBELL_PATH = Path("docs/handoff/rotor_4web_campbell.png")
PLOT_UNBALANCE_PATH = Path("docs/handoff/rotor_4web_unbalance_response.png")
PLOT_AXIAL_PATH = Path("docs/handoff/rotor_4web_axial_hub_growth.png")
PLOT_SUMMARY_PATH = Path("docs/handoff/rotor_4web_comparison_summary.png")

# Explicit study constants (labeled in report assumptions table)
SHAFT_CTE_17_4PH_PER_K = 1.15e-5  # Matches build_shaft_hub_shrink_fit_kwargs default
SHAFT_POISSON_17_4PH = 0.28  # Matches build_shaft_hub_shrink_fit_kwargs default
HUB_POISSON_TI64 = 0.30  # Matches build_cfrp_sleeve_kwargs / shrink-fit default
SHRINK_FIT_MU = 0.15  # Matches build_shaft_hub_shrink_fit_kwargs default
SLEEVE_NU_THETA_R = 0.28  # Matches build_cfrp_sleeve_kwargs default
SHAFT_BENDING_DEFLECTION_M = 3.0e-5  # Matches build_stage7_deliverables.py
MANUFACTURING_RUNOUT_M = 5.0e-5  # Matches build_stage7_deliverables.py
ASSEMBLY_TEMP_C = 20.0
MIN_RUNNING_GAP_M = 0.00025  # 0.25 mm project limit
MAX_DYNAMIC_CLOSURE_PCT = 35.0  # 35% project limit
MIN_CRITICAL_SPEED_RATIO = 1.30  # 1.3x N_overspeed project limit
MIN_SHRINK_FIT_SF = 1.25  # >= 1.25 project limit
MIN_SLEEVE_SF = 1.50  # >= 1.5 project limit
UNEVEN_TORQUE_SHARE_FACTOR = 1.25  # Conservative 25% load maldistribution across N webs
LN2_TEMP_C = -196.0
ASSEMBLY_CLEARANCE_TARGET_M = 4.0e-5  # +40 um radial slip clearance for safe insertion
HUB_PREHEAT_MAX_C = 180.0
TI64_OXIDATION_CAUTION_C = 350.0


@dataclass(frozen=True)
class CandidateSpec:
    id: str
    label: str
    group: str
    web_count: int
    web_thickness_m: float
    spacing_m: float | None
    lighten_fraction: float
    radial_interference_m: float
    notes: str = ""
    # Optional custom per-web thicknesses (for asymmetric 4-web tweak)
    custom_web_thicknesses_m: tuple[float, ...] | None = None
    # Optional stepped seat diameters per web (for stepped-shaft tweak)
    custom_seat_diameters_m: tuple[float, ...] | None = None


def _extract_geometry_radii(cfg: DesignRequirements, cand: dict[str, Any]) -> dict[str, float]:
    g = cand["geom"]
    l_stk = float(g["stack_length_m"])
    d_g = float(g["airgap_diameter_m"])
    g_mech = float(g["mechanical_airgap_m"])
    t_sl = float(g["rotor_sleeve_thickness_m"])
    h_m = float(g["magnet_thickness_m"])
    h_hub = float(g["rotor_hub_thickness_m"])
    od_core = float(g["stator_outer_diameter_m"])
    d_shaft = float(g["shaft_outer_diameter_m"])
    r_ro = 0.5 * d_g - g_mech
    r_mag_out = r_ro - t_sl
    r_hub_out = r_mag_out - h_m
    r_ri = r_hub_out - h_hub
    return {
        "l_stk": l_stk,
        "d_g": d_g,
        "g_mech": g_mech,
        "t_sl": t_sl,
        "h_m": h_m,
        "h_hub": h_hub,
        "od_core": od_core,
        "d_shaft": d_shaft,
        "r_sh_in": 0.5 * float(cfg.rotor_core_and_shaft.shaft_inner_diameter_m),
        "r_sh_out": 0.5 * d_shaft,
        "r_ri": r_ri,
        "r_hub_out": r_hub_out,
        "r_mag_out": r_mag_out,
        "r_ro": r_ro,
        "sleeve_interference": float(g["sleeve_radial_interference_m"]),
        "l_span_cand": float(g["bearing_span_m"]),
        "l_span_cfg": float(cfg.rotor_core_and_shaft.bearing_span_m),
    }


def _build_cad_for_spec(
    cfg: DesignRequirements,
    cand: dict[str, Any],
    spec: CandidateSpec,
    bearing_span_m: float,
) -> RadialMotorCadGeometry:
    g = cand["geom"]
    r = _extract_geometry_radii(cfg, cand)
    t_cad = spec.web_thickness_m
    sp_cad = spec.spacing_m if spec.web_count >= 2 else None
    return build_cad_geometry_from_config(
        cfg=cfg_for_frozen_0p85mm_eval(cfg),
        pole_pairs=int(g["pole_pairs"]),
        num_slots=int(g["num_slots"]),
        stator_outer_diameter_m=r["od_core"],
        stator_inner_diameter_m=r["d_g"],
        rotor_outer_diameter_m=2.0 * r["r_ro"],
        rotor_inner_diameter_m=2.0 * r["r_ri"],
        active_stack_length_m=r["l_stk"],
        slot_opening_m=float(g["slot_opening_m"]),
        tooth_tip_height_m=0.0012,
        slot_body_height_m=float(g["slot_height_m"]),
        tooth_width_m=float(g["tooth_width_m"]),
        magnet_thickness_m=r["h_m"],
        magnet_pole_arc_ratio=1.0,
        halbach_segments_per_pole=2,
        sleeve_thickness_m=r["t_sl"],
        shaft_outer_diameter_m=r["d_shaft"],
        rotor_shaft_interface_type="hub_web",
        hub_web_axial_thickness_m=t_cad,
        hub_web_lighten_fraction=spec.lighten_fraction,
        hub_web_count=spec.web_count,
        hub_web_axial_spacing_m=sp_cad,
        bearing_journal_diameter_m=BEARING_JOURNAL_DIAMETER_M,
        bearing_span_m=bearing_span_m,
    )


def _compute_winding_refs(cfg: DesignRequirements, cand: dict[str, Any]) -> tuple[float, float]:
    g = cand["geom"]
    wc = cfg.winding_and_cooling
    el = cfg.electrical_operating_limits
    layers = int(wc.coils_per_slot_layers or 2)
    a_cu_slot = float(cand["k_cu_net"]) * float(g["slot_body_width_m"]) * float(g["slot_height_m"])
    a_cu_turn = a_cu_slot / (layers * int(g["turns_per_coil"]))
    ew_20 = estimate_end_winding_rl(
        num_slots=int(g["num_slots"]),
        pole_pairs=int(g["pole_pairs"]),
        num_phases=int(el.num_phases),
        coil_span_slots=int(g["coil_span_slots"]),
        turns_per_coil=int(g["turns_per_coil"]),
        coils_per_slot_layers=layers,
        parallel_paths=int(g["parallel_paths"]),
        airgap_diameter_m=float(g["airgap_diameter_m"]),
        slot_height_m=float(g["slot_height_m"]),
        stack_length_m=float(g["stack_length_m"]),
        end_winding_overhang_m=float(cfg.rotor_core_and_shaft.overhang_length_m),
        a_cu_turn_m2=a_cu_turn,
        temp_c=20.0,
        winding_type=cfg.machine_topology.winding_type,
        flux_direction=cfg.machine_topology.flux_direction,
    )
    return float(ew_20.l_ew_per_turn_m), float(a_cu_slot)


def _rotor_body_mass_and_inertia(
    cfg: DesignRequirements,
    cand: dict[str, Any],
    geom: RadialMotorCadGeometry,
    *,
    web_thicknesses_m: tuple[float, ...] | None = None,
    seat_diameters_m: tuple[float, ...] | None = None,
    lighten_fraction: float = 0.0,
) -> tuple[float, float, float, float]:
    """Return (m_body_kg, j_polar_kg_m2, i_transverse_kg_m2, m_webs_kg) excluding shaft."""
    r = _extract_geometry_radii(cfg, cand)
    rho_hub = float(cfg.rotor_core_and_shaft.mass_density_kg_m3)
    rot_in = compute_rotor_inertias_kg_m2(
        stack_length_m=r["l_stk"],
        shaft_outer_radius_m=r["r_sh_out"],
        shaft_inner_radius_m=r["r_sh_out"],
        shaft_length_m=r["l_stk"],
        shaft_density_kg_m3=0.0,
        hub_inner_radius_m=r["r_ri"],
        hub_outer_radius_m=r["r_hub_out"],
        hub_density_kg_m3=rho_hub,
        magnet_inner_radius_m=r["r_hub_out"],
        magnet_outer_radius_m=r["r_mag_out"],
        magnet_density_kg_m3=float(cfg.permanent_magnet.mass_density_kg_m3),
        sleeve_inner_radius_m=r["r_mag_out"],
        sleeve_outer_radius_m=r["r_ro"],
        sleeve_density_kg_m3=float(cfg.rotor_sleeve.mass_density_kg_m3),
    )
    zcs = geom.hub_web_z_centers_m
    if web_thicknesses_m is not None:
        ts = web_thicknesses_m
    else:
        ts = tuple(float(geom.hub_web_axial_thickness_m) for _ in zcs)
    if seat_diameters_m is not None:
        r_ins = tuple(0.5 * d for d in seat_diameters_m)
    else:
        r_ins = tuple(r["r_sh_out"] for _ in zcs)

    m_webs = 0.0
    jp_webs = 0.0
    id_webs = 0.0
    for zc, tw, r_in in zip(zcs, ts, r_ins):
        m_i = math.pi * (r["r_ri"] ** 2 - r_in**2) * tw * (1.0 - lighten_fraction) * rho_hub
        m_webs += m_i
        jp_webs += 0.5 * m_i * (r_in**2 + r["r_ri"] ** 2)
        id_webs += (1.0 / 12.0) * m_i * (3.0 * (r_in**2 + r["r_ri"] ** 2) + tw**2) + m_i * (zc**2)

    return (
        rot_in.total_rotor_mass_kg + m_webs,
        rot_in.j_polar_kg_m2 + jp_webs,
        rot_in.i_transverse_kg_m2 + id_webs,
        m_webs,
    )


def _compute_full_z_interfaces(
    cfg: DesignRequirements,
    cand: dict[str, Any],
    ax_audit: Any,
    web_z_centers: tuple[float, ...],
    web_thickness_m: float,
) -> dict[str, Any]:
    """Evaluate exact hub-magnet and sleeve contact pressures at every axial node z_i."""
    r = _extract_geometry_radii(cfg, cand)
    mag_cte = 0.5 * (
        float(cfg.permanent_magnet.cte_parallel_per_k)
        + float(cfg.permanent_magnet.cte_perp_per_k)
    )
    mag = _SegmentedMagnetLayer(
        r_in=r["r_hub_out"],
        r_out=r["r_mag_out"],
        rho=float(cfg.permanent_magnet.mass_density_kg_m3),
        e_r=float(cfg.permanent_magnet.youngs_modulus_pa),
        alpha_r=mag_cte,
    )
    slv = _OrthotropicLayer(
        r_in=r["r_mag_out"],
        r_out=r["r_ro"],
        rho=float(cfg.rotor_sleeve.mass_density_kg_m3),
        e_theta=float(cfg.rotor_sleeve.youngs_modulus_hoop_pa),
        e_r=float(cfg.rotor_sleeve.youngs_modulus_radial_pa),
        nu_theta_r=SLEEVE_NU_THETA_R,
        alpha_theta=float(cfg.rotor_sleeve.cte_hoop_per_k),
        alpha_r=float(cfg.rotor_sleeve.cte_radial_per_k),
    )

    # Identify bay midspans (between adjacent webs) and overhangs (if any)
    bay_mids: list[float] = []
    if len(web_z_centers) >= 2:
        for z0, z1 in zip(web_z_centers[:-1], web_z_centers[1:]):
            bay_mids.append(0.5 * (z0 + z1))
    else:
        bay_mids.append(0.5 * (0.5 * web_thickness_m + 0.5 * r["l_stk"]))
        bay_mids.append(-0.5 * (0.5 * web_thickness_m + 0.5 * r["l_stk"]))

    profiles_by_corner: dict[str, dict[str, Any]] = {}
    global_min_p_hm = float("inf")
    global_min_p_hm_corner = ""
    global_min_p_hm_z = 0.0
    global_min_p_slv = float("inf")
    global_min_p_slv_corner = ""
    global_min_p_slv_z = 0.0
    global_max_u_slv = 0.0
    global_max_u_slv_corner = ""
    global_max_u_slv_z = 0.0

    for c in ax_audit.corners:
        omega = c.speed_rpm * 2.0 * math.pi / 60.0
        dt = c.temp_c - ASSEMBLY_TEMP_C
        z_arr = np.asarray(c.z_m, dtype=float)
        u_arr = np.asarray(c.u_hub_m, dtype=float)
        p_hm_arr = np.empty_like(z_arr)
        p_slv_arr = np.empty_like(z_arr)
        u_slv_arr = np.empty_like(z_arr)
        for i, u_ho in enumerate(u_arr):
            p_hm, p_slv, u_so = _solve_mag_sleeve_for_inner_u(
                mag, slv, r["r_hub_out"], r["r_mag_out"], r["r_ro"],
                float(u_ho), r["sleeve_interference"], omega, dt, dt,
            )
            p_hm_arr[i] = p_hm
            p_slv_arr[i] = p_slv
            u_slv_arr[i] = u_so

        idx_hm_min = int(np.argmin(p_hm_arr))
        idx_slv_min = int(np.argmin(p_slv_arr))
        idx_u_max = int(np.argmax(u_slv_arr))

        if p_hm_arr[idx_hm_min] < global_min_p_hm:
            global_min_p_hm = float(p_hm_arr[idx_hm_min])
            global_min_p_hm_corner = c.corner_name
            global_min_p_hm_z = float(z_arr[idx_hm_min])
        if p_slv_arr[idx_slv_min] < global_min_p_slv:
            global_min_p_slv = float(p_slv_arr[idx_slv_min])
            global_min_p_slv_corner = c.corner_name
            global_min_p_slv_z = float(z_arr[idx_slv_min])
        if u_slv_arr[idx_u_max] > global_max_u_slv:
            global_max_u_slv = float(u_slv_arr[idx_u_max])
            global_max_u_slv_corner = c.corner_name
            global_max_u_slv_z = float(z_arr[idx_u_max])

        web_idxs = [int(np.argmin(np.abs(z_arr - zw))) for zw in web_z_centers]
        bay_idxs = [int(np.argmin(np.abs(z_arr - zb))) for zb in bay_mids]
        end_idxs = [0, len(z_arr) - 1]

        profiles_by_corner[c.corner_name] = {
            "temp_c": c.temp_c,
            "speed_rpm": c.speed_rpm,
            "u_hub_web_m": float(np.mean(u_arr[web_idxs])),
            "u_hub_bay_min_m": float(np.min(u_arr[bay_idxs])),
            "u_hub_end_m": float(np.max(u_arr[end_idxs])),
            "u_hub_global_min_m": float(np.min(u_arr)),
            "u_hub_global_max_m": float(np.max(u_arr)),
            "belling_end_minus_web_m": c.belling_delta_m,
            "belling_peak_to_peak_m": float(np.max(u_arr) - np.min(u_arr)),
            "p_hub_magnet_web_min_pa": float(np.min(p_hm_arr[web_idxs])),
            "p_hub_magnet_bay_min_pa": float(np.min(p_hm_arr[bay_idxs])),
            "p_hub_magnet_end_min_pa": float(np.min(p_hm_arr[end_idxs])),
            "p_hub_magnet_global_min_pa": float(p_hm_arr[idx_hm_min]),
            "p_hub_magnet_global_min_z_m": float(z_arr[idx_hm_min]),
            "p_sleeve_web_min_pa": float(np.min(p_slv_arr[web_idxs])),
            "p_sleeve_bay_min_pa": float(np.min(p_slv_arr[bay_idxs])),
            "p_sleeve_end_min_pa": float(np.min(p_slv_arr[end_idxs])),
            "p_sleeve_global_min_pa": float(p_slv_arr[idx_slv_min]),
            "u_sleeve_out_web_m": float(np.mean(u_slv_arr[web_idxs])),
            "u_sleeve_out_bay_max_m": float(np.max(u_slv_arr[bay_idxs])),
            "u_sleeve_out_end_max_m": float(np.max(u_slv_arr[end_idxs])),
            "u_sleeve_out_global_max_m": float(u_slv_arr[idx_u_max]),
            "hub_axial_bend_stress_max_pa": c.hub_axial_bend_stress_max_pa,
            "g_running_end_min_m": c.g_running_end_min_m,
            "end_dynamic_closure_pct": c.end_dynamic_closure_pct,
        }
        # Save full axial arrays for key corners for plotting
        if c.corner_name in ("cold_overspeed", "hot_0", "hot_nmax", "hot_overspeed"):
            profiles_by_corner[c.corner_name]["z_m"] = z_arr.tolist()
            profiles_by_corner[c.corner_name]["u_hub_m"] = u_arr.tolist()
            profiles_by_corner[c.corner_name]["u_sleeve_out_m"] = u_slv_arr.tolist()
            profiles_by_corner[c.corner_name]["p_hub_magnet_pa"] = p_hm_arr.tolist()
            profiles_by_corner[c.corner_name]["p_sleeve_pa"] = p_slv_arr.tolist()

    return {
        "global_min_p_hub_magnet_pa": global_min_p_hm,
        "global_min_p_hub_magnet_corner": global_min_p_hm_corner,
        "global_min_p_hub_magnet_z_m": global_min_p_hm_z,
        "global_min_p_sleeve_pa": global_min_p_slv,
        "global_min_p_sleeve_corner": global_min_p_slv_corner,
        "global_min_p_sleeve_z_m": global_min_p_slv_z,
        "global_max_u_sleeve_out_m": global_max_u_slv,
        "global_max_u_sleeve_out_corner": global_max_u_slv_corner,
        "global_max_u_sleeve_out_z_m": global_max_u_slv_z,
        "all_positive_contact": (global_min_p_hm > 0.0 and global_min_p_slv > 0.0),
        "corners": profiles_by_corner,
    }


def run_multiphysics_3d_flexible_web_crosscheck(
    cfg: DesignRequirements,
    cand: dict[str, Any],
    web_stiffness: HubWebStiffnessResult,
    web_z_centers_m: tuple[float, ...],
    m_body_kg: float,
    j_p_body_kg_m2: float,
    i_d_body_kg_m2: float,
    *,
    bearing_span_m: float,
    stepped_shaft: bool,
) -> dict[str, Any]:
    """Cross-check multiphysics_3d_fea.py 4-DOF/node Euler-Bernoulli shaft with flexible web springs.

    Replaces the lumped rotor-on-shaft-nodes (nodes 2,3,4) coupling of
    ``src/handoff/multiphysics_3d_fea.py:run_3d_gyroscopic_rotordynamics()`` with a separate
    4-DOF rigid rotor body ``[u_rx, u_ry, th_rx, th_ry]`` coupled to exact shaft web nodes
    via single-web radial (K_r1) and tilting (K_th1) springs. Includes the 35 mm DE stub overhang.
    """
    rc = cfg.rotor_core_and_shaft
    reg = cfg.regulatory_envelope
    d_o = float(cand["geom"]["shaft_outer_diameter_m"])
    d_i = float(rc.shaft_inner_diameter_m)
    d_j = BEARING_JOURNAL_DIAMETER_M if stepped_shaft else d_o
    l_ov = float(rc.overhang_length_m)
    e_sh = float(rc.shaft_youngs_modulus_pa)
    rho_sh = float(rc.shaft_mass_density_kg_m3)
    k_brg = float(rc.bearing_radial_stiffness_n_m)
    n_os_rpm = float(reg.max_operating_speed_rpm) * float(reg.overspeed_factor)
    half_span = 0.5 * bearing_span_m
    half_center = 0.5 * min(SHAFT_CENTER_SPAN_M, bearing_span_m)

    # Exact axial coordinates matching bearing at z=0 and z=l_span, stub at z=l_span+l_ov,
    # centered stack midpoint at z=half_span, plus exact web locations and step shoulders.
    key_pts = {0.0, half_span, bearing_span_m, bearing_span_m + l_ov}
    if stepped_shaft and 1e-5 < half_center < half_span - 1e-5:
        key_pts.add(half_span - half_center)
        key_pts.add(half_span + half_center)
    for zw in web_z_centers_m:
        key_pts.add(half_span + float(zw))
    sorted_keys = sorted(key_pts)
    dz_max = bearing_span_m / 12.0
    z_list = [sorted_keys[0]]
    for z0, z1 in zip(sorted_keys[:-1], sorted_keys[1:]):
        seg = z1 - z0
        if seg < 1e-9:
            continue
        n_sub = max(1, int(math.ceil(seg / dz_max)))
        for s in range(1, n_sub + 1):
            z_list.append(z0 + seg * (s / n_sub))
    z_nodes = np.asarray(z_list, dtype=float)
    n_nodes = len(z_nodes)
    idx_rot = 4 * n_nodes  # [u_rx, u_ry, th_rx, th_ry]
    n_dof = 4 * n_nodes + 4

    m_mat = np.zeros((n_dof, n_dof), dtype=float)
    g_mat = np.zeros((n_dof, n_dof), dtype=float)
    k_mat = np.zeros((n_dof, n_dof), dtype=float)

    for e in range(n_nodes - 1):
        z0 = float(z_nodes[e])
        z1 = float(z_nodes[e + 1])
        le = z1 - z0
        z_mid = 0.5 * (z0 + z1)
        is_journal = stepped_shaft and (abs(z_mid - half_span) > half_center + 1e-9)
        d_el = d_j if is_journal else d_o
        area_el = 0.25 * math.pi * (d_el**2 - d_i**2)
        i_el = (math.pi / 64.0) * (d_el**4 - d_i**4)
        c_k = e_sh * i_el / (le**3)
        k_1d = c_k * np.array(
            [
                [12.0, 6.0 * le, -12.0, 6.0 * le],
                [6.0 * le, 4.0 * le**2, -6.0 * le, 2.0 * le**2],
                [-12.0, -6.0 * le, 12.0, -6.0 * le],
                [6.0 * le, 2.0 * le**2, -6.0 * le, 4.0 * le**2],
            ]
        )
        m_1d = (rho_sh * area_el * le / 420.0) * np.array(
            [
                [156.0, 22.0 * le, 54.0, -13.0 * le],
                [22.0 * le, 4.0 * le**2, 13.0 * le, -3.0 * le**2],
                [54.0, 13.0 * le, 156.0, -22.0 * le],
                [-13.0 * le, -3.0 * le**2, -22.0 * le, 4.0 * le**2],
            ]
        )
        ix = [4 * e, 4 * e + 3, 4 * (e + 1), 4 * (e + 1) + 3]  # [ux, thy]
        iy = [4 * e + 1, 4 * e + 2, 4 * (e + 1) + 1, 4 * (e + 1) + 2]  # [uy, thx]
        sy = np.array([1.0, -1.0, 1.0, -1.0])
        k_mat[np.ix_(ix, ix)] += k_1d
        k_mat[np.ix_(iy, iy)] += (sy[:, None] * sy[None, :]) * k_1d
        m_mat[np.ix_(ix, ix)] += m_1d
        m_mat[np.ix_(iy, iy)] += (sy[:, None] * sy[None, :]) * m_1d

    # Separate rigid rotor body (right-hand rule: thx = -duy/dz, thy = dux/dz)
    m_mat[idx_rot + 0, idx_rot + 0] = m_body_kg
    m_mat[idx_rot + 1, idx_rot + 1] = m_body_kg
    m_mat[idx_rot + 2, idx_rot + 2] = i_d_body_kg_m2
    m_mat[idx_rot + 3, idx_rot + 3] = i_d_body_kg_m2
    g_mat[idx_rot + 2, idx_rot + 3] = j_p_body_kg_m2
    g_mat[idx_rot + 3, idx_rot + 2] = -j_p_body_kg_m2

    # Bearings at z=0 and z=bearing_span_m
    for z_b in (0.0, bearing_span_m):
        bi = int(np.argmin(np.abs(z_nodes - z_b)))
        k_mat[4 * bi, 4 * bi] += k_brg
        k_mat[4 * bi + 1, 4 * bi + 1] += k_brg

    # Flexible web spring couplings (x-z and y-z planes)
    kr1 = web_stiffness.single_web_k_radial_n_m
    kth1 = web_stiffness.single_web_k_tilting_nm_rad
    for zw in web_z_centers_m:
        ni = int(np.argmin(np.abs(z_nodes - (half_span + float(zw)))))
        zw_ex = float(z_nodes[ni] - half_span)
        # x-displacement at web: u_sx - (u_rx + z_w * th_ry)
        cx = np.zeros(n_dof)
        cx[4 * ni] = 1.0
        cx[idx_rot + 0] = -1.0
        cx[idx_rot + 3] = -zw_ex
        k_mat += kr1 * np.outer(cx, cx)
        # y-displacement at web: u_sy - (u_ry - z_w * th_rx)
        cy = np.zeros(n_dof)
        cy[4 * ni + 1] = 1.0
        cy[idx_rot + 1] = -1.0
        cy[idx_rot + 2] = zw_ex
        k_mat += kr1 * np.outer(cy, cy)
        # Tilting springs: th_sx - th_rx and th_sy - th_ry
        ctx = np.zeros(n_dof)
        ctx[4 * ni + 2] = 1.0
        ctx[idx_rot + 2] = -1.0
        k_mat += kth1 * np.outer(ctx, ctx)
        cty = np.zeros(n_dof)
        cty[4 * ni + 3] = 1.0
        cty[idx_rot + 3] = -1.0
        k_mat += kth1 * np.outer(cty, cty)

    # Regularize zero rotary inertia? No, M is strictly SPD with consistent mass matrix.
    m_inv = np.linalg.inv(m_mat)
    speeds = np.linspace(0.0, 31680.0, 17)
    campbell: list[dict[str, float]] = []
    for spd in speeds:
        om = float(spd) * 2.0 * math.pi / 60.0
        a_sys = np.block(
            [
                [np.zeros((n_dof, n_dof)), np.eye(n_dof)],
                [-m_inv @ k_mat, -om * (m_inv @ g_mat)],
            ]
        )
        eigs = linalg.eigvals(a_sys)
        pos_hz = sorted(float(np.abs(ev.imag) / (2.0 * math.pi)) for ev in eigs if ev.imag > 10.0)
        campbell.append(
            {
                "speed_rpm": float(spd),
                "sync_1x_hz": float(spd) / 60.0,
                "bw1_hz": pos_hz[0],
                "fw1_hz": pos_hz[1],
                "bw2_hz": pos_hz[2],
                "fw2_hz": pos_hz[3],
            }
        )

    def _cross(key: str) -> float:
        sp = np.array([c["speed_rpm"] for c in campbell])
        df = np.array([c[key] - c["sync_1x_hz"] for c in campbell])
        if df[-1] > 0.0:
            slope = (df[-1] - df[-2]) / (sp[-1] - sp[-2])
            return float(sp[-1] - df[-1] / min(slope, -1e-6))
        for i in range(len(df) - 1):
            if df[i] >= 0.0 and df[i + 1] <= 0.0:
                return float(sp[i] + df[i] / (df[i] - df[i + 1]) * (sp[i + 1] - sp[i]))
        return float("nan")

    # Also compute exact 1X synchronous modes directly via K v = Omega^2 (M - s*G_skew) -> Hermitian
    # Use state-space crossing on campbell for BW1/FW1/BW2/FW2
    n_bw1 = _cross("bw1_hz")
    n_fw1 = _cross("fw1_hz")
    n_bw2 = _cross("bw2_hz")
    n_fw2 = _cross("fw2_hz")
    return {
        "stepped_shaft": stepped_shaft,
        "bearing_span_m": bearing_span_m,
        "n_nodes": n_nodes,
        "n_cr1_bw_rpm": n_bw1,
        "n_cr1_fw_rpm": n_fw1,
        "n_cr2_bw_rpm": n_bw2,
        "n_cr2_fw_rpm": n_fw2,
        "n_cr1_bw_to_overspeed_ratio": n_bw1 / n_os_rpm,
        "n_cr1_fw_to_overspeed_ratio": n_fw1 / n_os_rpm,
        "campbell_0_rpm_hz": {k: campbell[0][k] for k in ("bw1_hz", "fw1_hz", "bw2_hz", "fw2_hz")},
    }


def _compute_thermal_assembly_budget(
    cfg: DesignRequirements,
    spec: CandidateSpec,
    r: dict[str, float],
) -> dict[str, Any]:
    """Compute analytical thermal ΔT required for shrink-fit insertion of web(s) onto shaft."""
    delta_r = spec.radial_interference_m
    r_if = r["r_sh_out"]
    cte_hub = float(cfg.rotor_core_and_shaft.cte_per_k)
    cte_sh = SHAFT_CTE_17_4PH_PER_K
    needed_radial_exp = delta_r + ASSEMBLY_CLEARANCE_TARGET_M

    # Hub-only heating (shaft at 20 C)
    dt_hub_only = needed_radial_exp / (r_if * cte_hub)
    t_hub_only_c = ASSEMBLY_TEMP_C + dt_hub_only

    # LN2 shaft cooling (-196 C) alone
    sh_shrink_ln2 = r_if * cte_sh * (ASSEMBLY_TEMP_C - LN2_TEMP_C)
    clear_ln2_only = sh_shrink_ln2 - delta_r

    # Combined LN2 shaft (-196 C) + modest hub preheat (150 C / 180 C)
    hub_exp_150 = r_if * cte_hub * (150.0 - ASSEMBLY_TEMP_C)
    hub_exp_180 = r_if * cte_hub * (180.0 - ASSEMBLY_TEMP_C)
    clear_ln2_150 = sh_shrink_ln2 + hub_exp_150 - delta_r
    clear_ln2_180 = sh_shrink_ln2 + hub_exp_180 - delta_r

    rho_hub = float(cfg.rotor_core_and_shaft.mass_density_kg_m3)
    m_web1 = math.pi * (r["r_ri"] ** 2 - r_if**2) * spec.web_thickness_m * (1.0 - spec.lighten_fraction) * rho_hub
    return {
        "radial_interference_m": delta_r,
        "target_assembly_radial_clearance_m": ASSEMBLY_CLEARANCE_TARGET_M,
        "needed_total_radial_expansion_m": needed_radial_exp,
        "hub_only_temp_c": t_hub_only_c,
        "hub_only_exceeds_ti_caution": t_hub_only_c > TI64_OXIDATION_CAUTION_C,
        "ln2_shaft_radial_shrink_m": sh_shrink_ln2,
        "ln2_only_radial_clearance_m": clear_ln2_only,
        "ln2_plus_hub150_radial_clearance_m": clear_ln2_150,
        "ln2_plus_hub180_radial_clearance_m": clear_ln2_180,
        "single_web_mass_kg": m_web1,
        "single_web_heat_capacity_j_k": m_web1 * 526.0,  # Ti-6Al-4V cp ~ 526 J/(kg*K)
        "seat_length_over_d_single": spec.web_thickness_m / (2.0 * r_if),
        "seat_length_over_d_total": (spec.web_count * spec.web_thickness_m) / (2.0 * r_if),
    }


def _evaluate_asymmetric_4web(
    cfg: DesignRequirements,
    cand: dict[str, Any],
    spec: CandidateSpec,
    t_sc_pk: float,
    baseline_bom_ctx: dict[str, Any],
) -> dict[str, Any]:
    """Evaluate 2 thicker outer webs (8.5 mm) + 2 thinner inner webs (4.0 mm) = 25.0 mm total."""
    assert spec.custom_web_thicknesses_m is not None
    t_out, t_in1, t_in2, t_out2 = spec.custom_web_thicknesses_m
    r = _extract_geometry_radii(cfg, cand)
    l_stk = r["l_stk"]
    # Outer webs flush with stack ends; 2 inner webs equally spaced between outer web centers
    s_outer = l_stk - t_out
    z_centers = (-0.5 * s_outer, -s_outer / 6.0, +s_outer / 6.0, +0.5 * s_outer)
    ts = (t_out, t_in1, t_in2, t_out2)
    e_hub = float(cfg.rotor_core_and_shaft.youngs_modulus_pa)

    ws_out = evaluate_hub_web_stiffness(
        r["r_sh_out"], r["r_ri"], t_out, e_hub, web_poisson=HUB_POISSON_TI64, web_count=1
    )
    ws_in = evaluate_hub_web_stiffness(
        r["r_sh_out"], r["r_ri"], t_in1, e_hub, web_poisson=HUB_POISSON_TI64, web_count=1
    )
    kr_tot = 2.0 * ws_out.k_radial_n_m + 2.0 * ws_in.k_radial_n_m
    kz_tot = 2.0 * ws_out.k_axial_n_m + 2.0 * ws_in.k_axial_n_m
    ktor_tot = 2.0 * ws_out.k_torsional_nm_rad + 2.0 * ws_in.k_torsional_nm_rad
    kth_tot = (
        2.0 * ws_out.k_tilting_nm_rad
        + 2.0 * ws_in.k_tilting_nm_rad
        + ws_out.k_radial_n_m * (z_centers[0] ** 2 + z_centers[3] ** 2)
        + ws_in.k_radial_n_m * (z_centers[1] ** 2 + z_centers[2] ** 2)
    )

    # Exact mass & inertia
    geom_ref = _build_cad_for_spec(cfg, cand, spec, r["l_span_cand"])
    m_body, jp_body, id_body, m_webs = _rotor_body_mass_and_inertia(
        cfg, cand, geom_ref, web_thicknesses_m=ts
    )
    rho_hub = float(cfg.rotor_core_and_shaft.mass_density_kg_m3)
    delta_m_web = m_webs - baseline_bom_ctx["baseline_web_mass_kg"]

    # Direct coupled rotordynamics via _assemble_coupled_rotor_system with per-web stiffness!
    rc = cfg.rotor_core_and_shaft
    reg = cfg.regulatory_envelope
    n_os = float(reg.max_operating_speed_rpm) * float(reg.overspeed_factor)
    l_span = r["l_span_cand"]
    # Assemble exact system summing outer and inner webs independently
    m_o, k_o, g_o, meta_o = _assemble_coupled_rotor_system(
        bearing_span_m=l_span,
        bearing_radial_stiffness_n_m=float(rc.bearing_radial_stiffness_n_m),
        shaft_outer_diameter_m=r["d_shaft"],
        shaft_inner_diameter_m=float(rc.shaft_inner_diameter_m),
        shaft_youngs_modulus_pa=float(rc.shaft_youngs_modulus_pa),
        shaft_density_kg_m3=float(rc.shaft_mass_density_kg_m3),
        rotor_body_mass_kg=m_body,
        rotor_polar_inertia_kg_m2=jp_body,
        rotor_transverse_inertia_kg_m2=id_body,
        web_z_positions_m=z_centers,
        web_k_radial_each_n_m=0.0,
        web_k_tilting_each_nm_rad=0.0,
        shaft_poisson=SHAFT_POISSON_17_4PH,
        bearing_journal_diameter_m=BEARING_JOURNAL_DIAMETER_M,
        center_section_length_m=SHAFT_CENTER_SPAN_M,
        hub_length_m=l_stk,
    )
    idx_ru = int(meta_o["idx_rotor_u"])  # type: ignore[arg-type]
    idx_rp = int(meta_o["idx_rotor_phi"])  # type: ignore[arg-type]
    web_nodes = meta_o["web_node_indices"]  # type: ignore[assignment]
    web_zs = meta_o["web_z_positions_m"]  # type: ignore[assignment]
    n_dof = int(meta_o["n_dof"])  # type: ignore[arg-type]
    for wn, zw, tw_i in zip(web_nodes, web_zs, ts):  # type: ignore[arg-type]
        ws_i = ws_out if math.isclose(tw_i, t_out) else ws_in
        cr = np.zeros(n_dof)
        cr[2 * wn] = 1.0
        cr[idx_ru] = -1.0
        cr[idx_rp] = -zw
        k_o += ws_i.k_radial_n_m * np.outer(cr, cr)
        ct = np.zeros(n_dof)
        ct[2 * wn + 1] = 1.0
        ct[idx_rp] = -1.0
        k_o += ws_i.k_tilting_nm_rad * np.outer(ct, ct)
    tbw, tfw, lbw, lfw = _find_1x_critical_speeds(m_o, k_o, g_o, idx_rp, 31680.0)
    n_cr_min = min(v for v in (tbw, tfw, lbw, lfw) if v is not None)

    # Outer-web shrink-fit seat (8.5 mm vs 6.25 mm)
    # Torque share proportional to thickness (or equal 1/4 conservative & 1.25x uneven)
    t_share_thick = t_out / sum(ts)
    sf_tot = evaluate_shrink_fit_combined_load(
        **build_shaft_hub_shrink_fit_kwargs(
            cfg, geom_ref, radial_interference_m=spec.radial_interference_m, t_sc_pk_nm=t_sc_pk, fit_length_m=sum(ts)
        ),
        m_bend_nm=1.0,
        f_radial_n=40.0,
        dissimilar_materials=True,
    )
    sf_end_prop = evaluate_shrink_fit_combined_load(
        **build_shaft_hub_shrink_fit_kwargs(
            cfg, geom_ref, radial_interference_m=spec.radial_interference_m, t_sc_pk_nm=t_sc_pk * t_share_thick, fit_length_m=t_out
        ),
        m_bend_nm=0.5,
        f_radial_n=20.0,
        dissimilar_materials=True,
    )
    sf_end_uneven = evaluate_shrink_fit_combined_load(
        **build_shaft_hub_shrink_fit_kwargs(
            cfg, geom_ref, radial_interference_m=spec.radial_interference_m, t_sc_pk_nm=UNEVEN_TORQUE_SHARE_FACTOR * t_sc_pk * t_share_thick, fit_length_m=t_out
        ),
        m_bend_nm=0.5,
        f_radial_n=20.0,
        dissimilar_materials=True,
    )
    return {
        "id": spec.id,
        "label": spec.label,
        "web_thicknesses_mm": [t * 1e3 for t in ts],
        "web_z_centers_mm": [z * 1e3 for z in z_centers],
        "total_web_thickness_mm": sum(ts) * 1e3,
        "m_webs_kg": m_webs,
        "delta_active_mass_kg": delta_m_web,
        "active_plus_insul_nom_kg": baseline_bom_ctx["baseline_active_insul_nom_kg"] + delta_m_web,
        "k_radial_n_m": kr_tot,
        "k_tilting_nm_rad": kth_tot,
        "k_axial_n_m": kz_tot,
        "k_torsional_nm_rad": ktor_tot,
        "n_cr_trans_bw_rpm": tbw,
        "n_cr_trans_fw_rpm": tfw,
        "n_cr_tilting_bw_rpm": lbw,
        "n_cr_tilting_fw_rpm": lfw,
        "n_cr_min_rpm": n_cr_min,
        "n_cr_min_margin_ratio": n_cr_min / n_os,
        "shrink_total_sf": sf_tot.slip_sf_combined,
        "shrink_end_prop_sf": sf_end_prop.slip_sf_combined,
        "shrink_end_uneven_sf": sf_end_uneven.slip_sf_combined,
        "end_web_l_over_d": t_out / r["d_shaft"],
        "schema_note": "RadialMotorCadGeometry currently enforces uniform hub_web_axial_thickness_m; asymmetric webs would require CAD schema extension.",
    }


def _evaluate_stepped_seat_tweak(
    cfg: DesignRequirements,
    cand: dict[str, Any],
    spec: CandidateSpec,
    baseline_bom_ctx: dict[str, Any],
) -> dict[str, Any]:
    """Quantify mass delta and seat geometry for stepped-diameter shrink-fit seats."""
    assert spec.custom_seat_diameters_m is not None
    r = _extract_geometry_radii(cfg, cand)
    d0 = r["d_shaft"]
    rho_hub = float(cfg.rotor_core_and_shaft.mass_density_kg_m3)
    rho_sh = float(cfg.rotor_core_and_shaft.shaft_mass_density_kg_m3)
    tw = spec.web_thickness_m
    ds = spec.custom_seat_diameters_m
    # Active mass delta (outer webs lose inner annulus where bore grows from d0 to d_i)
    delta_m_hub = 0.0
    for d_i in ds:
        delta_m_hub -= math.pi * ((0.5 * d_i) ** 2 - (0.5 * d0) ** 2) * tw * rho_hub
    # Non-active shaft mass delta (each step spans approx L_stk / N)
    l_step = r["l_stk"] / len(ds)
    delta_m_shaft = 0.0
    for d_i in ds:
        delta_m_shaft += math.pi * ((0.5 * d_i) ** 2 - (0.5 * d0) ** 2) * l_step * rho_sh
    return {
        "id": spec.id,
        "label": spec.label,
        "web_count": spec.web_count,
        "web_thickness_mm": tw * 1e3,
        "seat_diameters_mm": [d * 1e3 for d in ds],
        "radial_step_between_adjacent_mm": 0.5 * (ds[-1] - ds[0]) * 1e3 / max(1, len(ds) - 1),
        "delta_active_mass_kg": delta_m_hub,
        "delta_shaft_non_active_mass_kg": delta_m_shaft,
        "active_plus_insul_nom_kg": baseline_bom_ctx["baseline_active_insul_nom_kg"] + delta_m_hub,
        "min_radial_clearance_over_previous_seat_mm": 0.5 * min(d1 - d0_s for d0_s, d1 in zip(ds[:-1], ds[1:])) * 1e3,
        "insertion_benefit": "Eliminates sliding interference over preceding seats during axial assembly; still requires tight coaxial bore grinding and step chamfers.",
    }


def _evaluate_airgap_sensitivity(
    cfg: DesignRequirements,
    cand: dict[str, Any],
    spec: CandidateSpec,
    full_z: dict[str, Any],
) -> dict[str, Any]:
    """Compare strict raw vs REG-33 1.00 mm gap vs post-grind operational datum (diagnostic only)."""
    r = _extract_geometry_radii(cfg, cand)
    bore_slv = float(cfg.winding_and_cooling.stator_bore_sleeve_thickness_m)
    u_raw_max = float(full_z["global_max_u_sleeve_out_m"])

    # Compute (20 C, 0 rpm) sleeve OD growth datum for post-OD-grind diagnostic
    mag_cte = 0.5 * (
        float(cfg.permanent_magnet.cte_parallel_per_k)
        + float(cfg.permanent_magnet.cte_perp_per_k)
    )
    slv_2d_ref = evaluate_hub_axial_growth_profile(
        r_shaft_in_m=r["r_sh_in"],
        r_shaft_out_m=r["r_sh_out"],
        r_hub_in_m=r["r_ri"],
        r_hub_out_m=r["r_hub_out"],
        r_mag_out_m=r["r_mag_out"],
        r_sleeve_out_m=r["r_ro"],
        stack_length_m=r["l_stk"],
        radial_interference_m=r["sleeve_interference"],
        web_thickness_m=spec.web_thickness_m,
        web_count=spec.web_count,
        web_axial_spacing_m=spec.spacing_m or 0.0,
        web_lighten_fraction=spec.lighten_fraction,
        t_cold_c=20.0,
        t_hot_c=20.0,
        n_max_rpm=0.0,
        n_overspeed_rpm=0.0,
        hub_density_kg_m3=float(cfg.rotor_core_and_shaft.mass_density_kg_m3),
        hub_youngs_modulus_pa=float(cfg.rotor_core_and_shaft.youngs_modulus_pa),
        hub_poisson=HUB_POISSON_TI64,
        hub_cte_per_k=float(cfg.rotor_core_and_shaft.cte_per_k),
        mag_density_kg_m3=float(cfg.permanent_magnet.mass_density_kg_m3),
        mag_youngs_modulus_pa=float(cfg.permanent_magnet.youngs_modulus_pa),
        mag_poisson=0.24,
        mag_cte_per_k=mag_cte,
        sleeve_density_kg_m3=float(cfg.rotor_sleeve.mass_density_kg_m3),
        sleeve_e_hoop_pa=float(cfg.rotor_sleeve.youngs_modulus_hoop_pa),
        sleeve_e_radial_pa=float(cfg.rotor_sleeve.youngs_modulus_radial_pa),
        sleeve_nu_theta_r=SLEEVE_NU_THETA_R,
        sleeve_cte_hoop_per_k=float(cfg.rotor_sleeve.cte_hoop_per_k),
        sleeve_cte_radial_per_k=float(cfg.rotor_sleeve.cte_radial_per_k),
        shaft_density_kg_m3=float(cfg.rotor_core_and_shaft.shaft_mass_density_kg_m3),
        shaft_youngs_modulus_pa=float(cfg.rotor_core_and_shaft.shaft_youngs_modulus_pa),
        shaft_poisson=SHAFT_POISSON_17_4PH,
        shaft_cte_per_k=SHAFT_CTE_17_4PH_PER_K,
        shaft_hub_interference_m=spec.radial_interference_m,
        n_elem=240,
    )
    u_datum_20c_0rpm = max(slv_2d_ref.corners[0].u_sleeve_out_web_m, slv_2d_ref.corners[0].u_sleeve_out_end_m)
    u_op_only = max(0.0, u_raw_max - u_datum_20c_0rpm)

    cases: list[dict[str, Any]] = []
    for label, g_mech_val, u_growth, is_strict in (
        ("strict_frozen_0p85mm_raw", r["g_mech"], u_raw_max, True),
        ("reg33_1p00mm_raw", r["g_mech"] + 0.00015, u_raw_max, False),
        ("diag_frozen_0p85mm_post_grind_delta", r["g_mech"], u_op_only, False),
        ("diag_reg33_1p00mm_post_grind_delta", r["g_mech"] + 0.00015, u_op_only, False),
    ):
        aud = evaluate_dynamic_airgap_budget(
            g_mech_nominal_m=g_mech_val,
            stator_bore_sleeve_thickness_m=bore_slv,
            rotor_sleeve_thickness_m=r["t_sl"],
            rotor_radial_growth_m=u_growth,
            bearing_radial_clearance_m=BEARING_RADIAL_CLEARANCE_M,
            shaft_bending_deflection_m=SHAFT_BENDING_DEFLECTION_M,
            manufacturing_runout_m=MANUFACTURING_RUNOUT_M,
            min_running_clearance_m=MIN_RUNNING_GAP_M,
        )
        cases.append(
            {
                "case": label,
                "is_strict_verdict": is_strict,
                "g_mech_nominal_m": g_mech_val,
                "net_static_clearance_m": aud.net_static_clearance_m,
                "rotor_growth_used_m": u_growth,
                "g_running_min_m": aud.g_running_min_m,
                "dynamic_closure_pct_of_net_gap": aud.dynamic_closure_pct_of_net_gap,
                "passes_min_gap_0p25mm": aud.g_running_min_m >= MIN_RUNNING_GAP_M,
                "passes_closure_35pct": aud.dynamic_closure_pct_of_net_gap < MAX_DYNAMIC_CLOSURE_PCT,
            }
        )
    return {
        "u_raw_max_m": u_raw_max,
        "u_datum_20c_0rpm_m": u_datum_20c_0rpm,
        "u_operational_only_m": u_op_only,
        "cases": cases,
    }


def _evaluate_candidate(
    cfg: DesignRequirements,
    cand: dict[str, Any],
    spec: CandidateSpec,
    t_sc_pk: float,
    baseline_bom_ctx: dict[str, Any],
    *,
    compute_fine_sweeps: bool = False,
) -> dict[str, Any]:
    r = _extract_geometry_radii(cfg, cand)
    reg = cfg.regulatory_envelope
    rc = cfg.rotor_core_and_shaft
    pm = cfg.permanent_magnet
    n_max = float(reg.max_operating_speed_rpm)
    n_os = n_max * float(reg.overspeed_factor)
    l_stk = r["l_stk"]
    k_b = float(rc.bearing_radial_stiffness_n_m)

    geom = _build_cad_for_spec(cfg, cand, spec, r["l_span_cand"])
    m_body, jp_body, id_body, m_webs = _rotor_body_mass_and_inertia(
        cfg, cand, geom, lighten_fraction=spec.lighten_fraction
    )

    # Mass rollup anchored to baseline CAD solid volumes (adds exact delta_web_vol)
    vols_ana = compute_geometry_volumes_m3(geom, k_cu_net=float(cand["k_cu_net"]))
    delta_web_vol = vols_ana["rotor_hub_web"] - baseline_bom_ctx["baseline_web_vol_m3"]
    cad_vols = dict(baseline_bom_ctx["baseline_cad_vols_m3"])
    cad_vols["rotor_core"] = cad_vols["rotor_core"] + delta_web_vol
    bom = build_bom_and_mass_rollup(
        cfg=cfg,
        geom=geom,
        k_cu_net=float(cand["k_cu_net"]),
        peak_torque_nm=baseline_bom_ctx["peak_torque_nm"],
        weighted_loss_kw=baseline_bom_ctx["weighted_loss_kw"],
        cad_volumes_m3=cad_vols,
        custom_non_active_items=baseline_bom_ctx["detailed_non_active"],
        l_ew_per_turn_m=baseline_bom_ctx["l_ew_per_turn_m"],
        a_cu_slot_m2=baseline_bom_ctx["a_cu_slot_m2"],
    )
    bs = bom.summary

    # 1. Hub-web stiffness
    web_kw, rd_kw, rd_assumptions = build_hub_web_rotordynamics_kwargs(
        cfg,
        geom,
        rotor_body_mass_kg=m_body,
        rotor_polar_inertia_kg_m2=jp_body,
        rotor_transverse_inertia_kg_m2=id_body,
        bearing_span_m=r["l_span_cand"],
    )
    ws = evaluate_hub_web_stiffness(**web_kw)

    # 2. Coupled gyroscopic rotordynamics (215 mm CAD/5.2b span AND 265 mm config span)
    rd_215 = evaluate_coupled_rotor_rotordynamics(
        **rd_kw,
        web_stiffness=ws,
        center_section_length_m=SHAFT_CENTER_SPAN_M,
        max_campbell_rpm=max(1.2 * n_os, 31680.0),
        n_campbell_points=33,
        bearing_stiffness_sweep_n_m=(0.5 * k_b, k_b, 2.0 * k_b),
    )
    _, rd_kw_265, _ = build_hub_web_rotordynamics_kwargs(
        cfg,
        geom,
        rotor_body_mass_kg=m_body,
        rotor_polar_inertia_kg_m2=jp_body,
        rotor_transverse_inertia_kg_m2=id_body,
        bearing_span_m=r["l_span_cfg"],
    )
    rd_265 = evaluate_coupled_rotor_rotordynamics(
        **rd_kw_265,
        web_stiffness=ws,
        center_section_length_m=SHAFT_CENTER_SPAN_M,
        max_campbell_rpm=max(1.2 * n_os, 31680.0),
        n_campbell_points=17,
        bearing_stiffness_sweep_n_m=(0.5 * k_b, k_b, 2.0 * k_b),
    )

    # 3. Unbalance & balancing (G2.5 & G1.0)
    corr_span = l_stk - 0.010  # 140 mm (outer faces of end webs / hub ends)
    ub = evaluate_unbalance_and_balancing(
        bearing_span_m=r["l_span_cand"],
        bearing_radial_stiffness_n_m=k_b,
        shaft_outer_diameter_m=r["d_shaft"],
        shaft_inner_diameter_m=float(rc.shaft_inner_diameter_m),
        shaft_youngs_modulus_pa=float(rc.shaft_youngs_modulus_pa),
        shaft_density_kg_m3=float(rc.shaft_mass_density_kg_m3),
        rotor_body_mass_kg=m_body,
        rotor_polar_inertia_kg_m2=jp_body,
        rotor_transverse_inertia_kg_m2=id_body,
        hub_length_m=l_stk,
        correction_plane_span_m=corr_span,
        r_hub_in_m=r["r_ri"],
        web_stiffness=ws,
        web_yield_strength_pa=float(rc.yield_strength_pa),
        n_max_rpm=n_max,
        n_overspeed_rpm=n_os,
        balance_grades_g_mm_s=(2.5, 1.0),
        speeds_rpm=(n_max, n_os),
        shaft_poisson=SHAFT_POISSON_17_4PH,
        bearing_journal_diameter_m=BEARING_JOURNAL_DIAMETER_M,
        center_section_length_m=SHAFT_CENTER_SPAN_M,
    )
    mag_seg_count = int(2 * int(cand["geom"]["pole_pairs"]) * 2 * round(l_stk / float(pm.axial_segment_length_m)))
    r_mag_cg = 0.5 * (r["r_hub_out"] + r["r_mag_out"])
    r_corr_mid_web = 0.5 * (r["r_sh_out"] + r["r_ri"])
    ub_budget_mid = estimate_initial_unbalance_budget(
        rotor_body_mass_kg=m_body,
        magnet_total_mass_kg=float(baseline_bom_ctx["m_mag_kg"]),
        magnet_segment_count=mag_seg_count,
        r_magnet_cg_m=r_mag_cg,
        hub_length_m=l_stk,
        r_correction_m=r_corr_mid_web,
        correction_plane_span_m=corr_span,
        rotor_polar_inertia_kg_m2=jp_body,
        rotor_transverse_inertia_kg_m2=id_body,
        n_max_rpm=n_max,
    )
    ub_budget_hub = estimate_initial_unbalance_budget(
        rotor_body_mass_kg=m_body,
        magnet_total_mass_kg=float(baseline_bom_ctx["m_mag_kg"]),
        magnet_segment_count=mag_seg_count,
        r_magnet_cg_m=r_mag_cg,
        hub_length_m=l_stk,
        r_correction_m=r["r_ri"],
        correction_plane_span_m=corr_span,
        rotor_polar_inertia_kg_m2=jp_body,
        rotor_transverse_inertia_kg_m2=id_body,
        n_max_rpm=n_max,
    )

    ub_sweep_data: dict[str, Any] | None = None
    if compute_fine_sweeps:
        spd_sweep = np.linspace(2000.0, n_os, 25)
        ub_sw = evaluate_unbalance_and_balancing(
            bearing_span_m=r["l_span_cand"],
            bearing_radial_stiffness_n_m=k_b,
            shaft_outer_diameter_m=r["d_shaft"],
            shaft_inner_diameter_m=float(rc.shaft_inner_diameter_m),
            shaft_youngs_modulus_pa=float(rc.shaft_youngs_modulus_pa),
            shaft_density_kg_m3=float(rc.shaft_mass_density_kg_m3),
            rotor_body_mass_kg=m_body,
            rotor_polar_inertia_kg_m2=jp_body,
            rotor_transverse_inertia_kg_m2=id_body,
            hub_length_m=l_stk,
            correction_plane_span_m=corr_span,
            r_hub_in_m=r["r_ri"],
            web_stiffness=ws,
            web_yield_strength_pa=float(rc.yield_strength_pa),
            n_max_rpm=n_max,
            n_overspeed_rpm=n_os,
            balance_grades_g_mm_s=(2.5, 1.0),
            speeds_rpm=tuple(float(s) for s in spd_sweep),
            shaft_poisson=SHAFT_POISSON_17_4PH,
            bearing_journal_diameter_m=BEARING_JOURNAL_DIAMETER_M,
            center_section_length_m=SHAFT_CENTER_SPAN_M,
        )
        ub_sweep_data = {}
        for grade in (2.5, 1.0):
            pts = [c for c in ub_sw.cases if c.balance_grade_g_mm_s == grade and c.load_case == "combined"]
            ub_sweep_data[f"g{grade:.1f}".replace(".", "p")] = {
                "speeds_rpm": [p.speed_rpm for p in pts],
                "bearing_load_n": [p.bearing_load_max_n for p in pts],
                "hub_end_runout_m": [p.hub_end_runout_m for p in pts],
                "web_vm_stress_pa": [p.web_von_mises_stress_pa for p in pts],
            }

    # 4. Axial hub radial growth ("belling") + full-Z interface pressures
    mag_cte = 0.5 * (float(pm.cte_parallel_per_k) + float(pm.cte_perp_per_k))
    ax = evaluate_hub_axial_growth_profile(
        r_shaft_in_m=r["r_sh_in"],
        r_shaft_out_m=r["r_sh_out"],
        r_hub_in_m=r["r_ri"],
        r_hub_out_m=r["r_hub_out"],
        r_mag_out_m=r["r_mag_out"],
        r_sleeve_out_m=r["r_ro"],
        stack_length_m=l_stk,
        radial_interference_m=r["sleeve_interference"],
        web_thickness_m=spec.web_thickness_m,
        web_count=spec.web_count,
        web_axial_spacing_m=spec.spacing_m or 0.0,
        web_lighten_fraction=spec.lighten_fraction,
        t_cold_c=float(reg.t_ambient_min_c),
        t_hot_c=float(pm.t_magnet_max_c),
        n_max_rpm=n_max,
        n_overspeed_rpm=n_os,
        hub_density_kg_m3=float(rc.mass_density_kg_m3),
        hub_youngs_modulus_pa=float(rc.youngs_modulus_pa),
        hub_poisson=HUB_POISSON_TI64,
        hub_cte_per_k=float(rc.cte_per_k),
        mag_density_kg_m3=float(pm.mass_density_kg_m3),
        mag_youngs_modulus_pa=float(pm.youngs_modulus_pa),
        mag_poisson=0.24,
        mag_cte_per_k=mag_cte,
        sleeve_density_kg_m3=float(cfg.rotor_sleeve.mass_density_kg_m3),
        sleeve_e_hoop_pa=float(cfg.rotor_sleeve.youngs_modulus_hoop_pa),
        sleeve_e_radial_pa=float(cfg.rotor_sleeve.youngs_modulus_radial_pa),
        sleeve_nu_theta_r=SLEEVE_NU_THETA_R,
        sleeve_cte_hoop_per_k=float(cfg.rotor_sleeve.cte_hoop_per_k),
        sleeve_cte_radial_per_k=float(cfg.rotor_sleeve.cte_radial_per_k),
        shaft_density_kg_m3=float(rc.shaft_mass_density_kg_m3),
        shaft_youngs_modulus_pa=float(rc.shaft_youngs_modulus_pa),
        shaft_poisson=SHAFT_POISSON_17_4PH,
        shaft_cte_per_k=SHAFT_CTE_17_4PH_PER_K,
        shaft_hub_interference_m=spec.radial_interference_m,
        g_mech_nominal_m=r["g_mech"],
        stator_bore_sleeve_thickness_m=float(cfg.winding_and_cooling.stator_bore_sleeve_thickness_m),
        bearing_radial_clearance_m=BEARING_RADIAL_CLEARANCE_M,
        shaft_bending_deflection_m=SHAFT_BENDING_DEFLECTION_M,
        manufacturing_runout_m=MANUFACTURING_RUNOUT_M,
        min_running_clearance_m=MIN_RUNNING_GAP_M,
        max_dynamic_closure_pct=MAX_DYNAMIC_CLOSURE_PCT,
        n_elem=240,
    )
    full_z = _compute_full_z_interfaces(cfg, cand, ax, geom.hub_web_z_centers_m, spec.web_thickness_m)

    # 5. Shrink-fit under combined torque + couple bending (3 cases: total, single equal, single 1.25x uneven)
    c_ub_worst = max(ub.cases, key=lambda c: c.web_tilting_moment_nm)
    m_coup_tot = ub.max_couple_moment_nm
    f_rad_tot = ub.max_bearing_load_n

    sf_tot = evaluate_shrink_fit_combined_load(
        **build_shaft_hub_shrink_fit_kwargs(
            cfg, geom, radial_interference_m=spec.radial_interference_m, t_sc_pk_nm=t_sc_pk,
            shaft_cte_per_k=SHAFT_CTE_17_4PH_PER_K, shaft_poisson=SHAFT_POISSON_17_4PH,
            hub_poisson=HUB_POISSON_TI64, mu_friction=SHRINK_FIT_MU,
        ),
        m_bend_nm=m_coup_tot,
        f_radial_n=f_rad_tot,
        safety_factor_min=MIN_SHRINK_FIT_SF,
        dissimilar_materials=True,
    )
    sf_single_eq = evaluate_shrink_fit_combined_load(
        **build_shaft_hub_shrink_fit_kwargs(
            cfg, geom, radial_interference_m=spec.radial_interference_m,
            t_sc_pk_nm=t_sc_pk / spec.web_count, fit_length_m=spec.web_thickness_m,
            shaft_cte_per_k=SHAFT_CTE_17_4PH_PER_K, shaft_poisson=SHAFT_POISSON_17_4PH,
            hub_poisson=HUB_POISSON_TI64, mu_friction=SHRINK_FIT_MU,
        ),
        m_bend_nm=c_ub_worst.web_tilting_moment_nm,
        f_radial_n=c_ub_worst.web_radial_force_n,
        safety_factor_min=MIN_SHRINK_FIT_SF,
        dissimilar_materials=True,
    )
    sf_single_uneven = evaluate_shrink_fit_combined_load(
        **build_shaft_hub_shrink_fit_kwargs(
            cfg, geom, radial_interference_m=spec.radial_interference_m,
            t_sc_pk_nm=UNEVEN_TORQUE_SHARE_FACTOR * t_sc_pk / spec.web_count,
            fit_length_m=spec.web_thickness_m,
            shaft_cte_per_k=SHAFT_CTE_17_4PH_PER_K, shaft_poisson=SHAFT_POISSON_17_4PH,
            hub_poisson=HUB_POISSON_TI64, mu_friction=SHRINK_FIT_MU,
        ),
        m_bend_nm=c_ub_worst.web_tilting_moment_nm,
        f_radial_n=c_ub_worst.web_radial_force_n,
        safety_factor_min=MIN_SHRINK_FIT_SF,
        dissimilar_materials=True,
    )

    asm_budget = _compute_thermal_assembly_budget(cfg, spec, r)

    def _pack_sf(sf_res: Any, fit_len_m: float) -> dict[str, Any]:
        axi = sf_res.axisymmetric_audit
        sh_ys = float(rc.shaft_yield_strength_pa)
        hub_ys = float(rc.yield_strength_pa)
        in_ysf = sh_ys / axi.sigma_vm_inner_max_pa if axi.sigma_vm_inner_max_pa > 0.0 else float("inf")
        out_ysf = hub_ys / axi.sigma_vm_outer_max_pa if axi.sigma_vm_outer_max_pa > 0.0 else float("inf")
        return {
            "fit_length_m": fit_len_m,
            "p_cold_pa": axi.p_contact_cold_pa,
            "p_hot_pa": axi.p_contact_hot_pa,
            "slip_torque_min_nm": sf_res.slip_torque_min_nm,
            "slip_sf_combined": sf_res.slip_sf_combined,
            "p_edge_min_pa": sf_res.p_edge_min_pa,
            "p_edge_max_pa": sf_res.p_edge_max_pa,
            "delta_p_bend_edge_pa": sf_res.delta_p_bend_edge_pa,
            "tau_torsion_pa": sf_res.tau_torsion_pa,
            "tau_radial_shear_pa": sf_res.tau_radial_shear_pa,
            "edge_gapping": sf_res.edge_gapping,
            "edge_slip_ratio": sf_res.edge_slip_ratio,
            "fretting_risk_flagged": sf_res.fretting_risk_flagged,
            "fretting_notes": list(sf_res.fretting_notes),
            "inner_yield_sf": in_ysf,
            "outer_yield_sf": out_ysf,
            "sigma_vm_inner_max_pa": axi.sigma_vm_inner_max_pa,
            "sigma_vm_outer_max_pa": axi.sigma_vm_outer_max_pa,
            "passed": sf_res.passed,
            "violations": list(sf_res.violations),
        }

    def _pack_rd(rd_res: Any) -> dict[str, Any]:
        return {
            "n_cr_trans_bw_rpm": rd_res.n_cr_trans_bw_rpm,
            "n_cr_trans_fw_rpm": rd_res.n_cr_trans_fw_rpm,
            "n_cr_tilting_bw_rpm": rd_res.n_cr_tilting_bw_rpm,
            "n_cr_tilting_fw_rpm": rd_res.n_cr_tilting_fw_rpm,
            "n_cr_trans_min_rpm": rd_res.n_cr_trans_min_rpm,
            "n_cr_tilting_min_rpm": rd_res.n_cr_tilting_min_rpm,
            "n_cr_min_rpm": rd_res.n_cr_min_rpm,
            "n_cr_min_margin_ratio": rd_res.n_cr_min_margin_ratio,
            "n_cr_tilting_margin_ratio": rd_res.n_cr_tilting_margin_ratio,
            "governing_mode_label": rd_res.governing_mode_label,
            "passed": rd_res.passed,
            "violations": list(rd_res.violations),
            "bearing_sweep": [
                {
                    "kb_n_m": pt.bearing_stiffness_n_m,
                    "n_cr1_bw_rpm": pt.n_cr1_bw_rpm,
                    "n_cr1_fw_rpm": pt.n_cr1_fw_rpm,
                    "n_cr_tilting_bw_rpm": pt.n_cr_tilting_bw_rpm,
                    "n_cr_tilting_fw_rpm": pt.n_cr_tilting_fw_rpm,
                    "n_cr_min_rpm": pt.n_cr_min_rpm,
                    "ratio_vs_overspeed": pt.n_cr_min_rpm / n_os if pt.n_cr_min_rpm else None,
                }
                for pt in rd_res.bearing_sweep_results
            ],
            "campbell_speeds_rpm": list(rd_res.campbell_speeds_rpm),
            "campbell_modes_hz": {k: list(v) for k, v in rd_res.campbell_modes_hz.items()},
        }

    # Combine unique assumptions
    all_assumptions: list[dict[str, Any]] = []
    seen_a: set[str] = set()
    for a in (*rd_assumptions, *ub.assumptions, *ub_budget_mid.assumptions, *sf_tot.assumptions):
        if a.name not in seen_a:
            seen_a.add(a.name)
            all_assumptions.append(a.model_dump())

    return {
        "id": spec.id,
        "label": spec.label,
        "group": spec.group,
        "notes": spec.notes,
        "geometry": {
            "web_count": spec.web_count,
            "web_thickness_m": spec.web_thickness_m,
            "total_web_thickness_m": geom.hub_web_total_axial_thickness_m,
            "web_axial_spacing_m": spec.spacing_m or 0.0,
            "web_z_centers_m": list(geom.hub_web_z_centers_m),
            "lighten_fraction": spec.lighten_fraction,
            "radial_interference_m": spec.radial_interference_m,
            "shaft_outer_diameter_m": r["d_shaft"],
            "rotor_inner_diameter_m": 2.0 * r["r_ri"],
            "bearing_span_cad_m": r["l_span_cand"],
            "bearing_span_cfg_m": r["l_span_cfg"],
        },
        "mass_and_inertia": {
            "m_webs_kg": m_webs,
            "m_rotor_body_excl_shaft_kg": m_body,
            "j_polar_body_kg_m2": jp_body,
            "i_transverse_body_kg_m2": id_body,
            "delta_active_mass_vs_baseline_kg": bs.active_plus_insulation_rss_kg.nom_kg
            - baseline_bom_ctx["baseline_active_insul_nom_kg"],
            "active_em_nom_kg": bs.active_em_rss_kg.nom_kg,
            "active_plus_insul_rss_min_kg": bs.active_plus_insulation_rss_kg.min_kg,
            "active_plus_insul_rss_nom_kg": bs.active_plus_insulation_rss_kg.nom_kg,
            "active_plus_insul_rss_max_kg": bs.active_plus_insulation_rss_kg.max_kg,
            "active_plus_insul_wc_max_kg": bs.active_plus_insulation_worst_case_kg.max_kg,
            "active_margin_nom_kg": bs.active_mass_margin_nom_kg,
            "active_margin_rss_max_kg": bs.regulatory_active_mass_limit_kg - bs.active_plus_insulation_rss_kg.max_kg,
            "active_margin_wc_max_kg": bs.active_mass_margin_worst_max_kg,
            "passes_active_mass_nom": bs.passes_active_mass_nom,
            "passes_active_mass_wc": bs.passes_active_mass_worst_case,
        },
        "hub_web_stiffness": {
            "k_radial_n_m": ws.k_radial_n_m,
            "k_tilting_nm_rad": ws.k_tilting_nm_rad,
            "k_axial_n_m": ws.k_axial_n_m,
            "k_torsional_nm_rad": ws.k_torsional_nm_rad,
            "single_web_k_radial_n_m": ws.single_web_k_radial_n_m,
            "single_web_k_tilting_nm_rad": ws.single_web_k_tilting_nm_rad,
            "k_tilting_bending_only_nm_rad": ws.k_tilting_bending_only_nm_rad,
            "k_tilting_shear_only_nm_rad": ws.k_tilting_shear_only_nm_rad,
        },
        "rotordynamics_215mm": _pack_rd(rd_215),
        "rotordynamics_265mm": _pack_rd(rd_265),
        "unbalance": {
            "correction_plane_span_m": corr_span,
            "correction_plane_z_m": [-0.5 * corr_span, 0.5 * corr_span],
            "max_bearing_load_n": ub.max_bearing_load_n,
            "max_hub_end_runout_m": ub.max_hub_end_runout_m,
            "max_web_von_mises_stress_pa": ub.max_web_von_mises_stress_pa,
            "min_web_safety_factor": ub.min_web_safety_factor,
            "max_couple_moment_nm": ub.max_couple_moment_nm,
            "dynamic_amplification_ratio": ub.dynamic_amplification_ratio,
            "low_speed_two_plane_valid": ub.low_speed_two_plane_valid,
            "balance_validity_notes": list(ub.balance_validity_notes),
            "cases": [
                {
                    "grade": c.balance_grade_g_mm_s,
                    "load_case": c.load_case,
                    "speed_rpm": c.speed_rpm,
                    "bearing_load_max_n": c.bearing_load_max_n,
                    "hub_end_runout_m": c.hub_end_runout_m,
                    "web_radial_force_n": c.web_radial_force_n,
                    "web_tilting_moment_nm": c.web_tilting_moment_nm,
                    "web_von_mises_stress_pa": c.web_von_mises_stress_pa,
                    "web_safety_factor": c.web_safety_factor,
                }
                for c in ub.cases
            ],
            "initial_budget_mid_web_r30p9mm": {
                "r_correction_m": r_corr_mid_web,
                "static_rss_kg_m": ub_budget_mid.static_rss_kg_m,
                "static_wc_kg_m": ub_budget_mid.static_worst_case_kg_m,
                "couple_rss_kg_m2": ub_budget_mid.couple_rss_kg_m2,
                "couple_wc_kg_m2": ub_budget_mid.couple_worst_case_kg_m2,
                "equiv_iso_g_rss_mm_s": ub_budget_mid.equiv_iso_g_rss_mm_s,
                "equiv_iso_g_wc_mm_s": ub_budget_mid.equiv_iso_g_worst_mm_s,
                "correction_mass_per_plane_rss_kg": ub_budget_mid.correction_mass_per_plane_rss_kg,
                "correction_mass_per_plane_wc_kg": ub_budget_mid.correction_mass_per_plane_worst_kg,
                "contributors_static_kg_m": ub_budget_mid.contributors_static_kg_m,
                "contributors_couple_kg_m2": ub_budget_mid.contributors_couple_kg_m2,
            },
            "initial_budget_hub_id_r37p8mm": {
                "r_correction_m": r["r_ri"],
                "correction_mass_per_plane_rss_kg": ub_budget_hub.correction_mass_per_plane_rss_kg,
                "correction_mass_per_plane_wc_kg": ub_budget_hub.correction_mass_per_plane_worst_kg,
            },
            "speed_sweep": ub_sweep_data,
        },
        "axial_growth": {
            "max_belling_delta_m": ax.max_belling_delta_m,
            "max_u_sleeve_out_end_m": ax.max_u_sleeve_out_end_m,
            "min_p_hub_magnet_web_pa": ax.min_p_hub_magnet_web_pa,
            "min_p_sleeve_contact_pa": ax.min_p_sleeve_contact_pa,
            "max_hub_axial_bend_stress_pa": ax.max_hub_axial_bend_stress_pa,
            "min_g_running_end_m": ax.min_g_running_end_m,
            "max_dynamic_closure_pct": ax.max_dynamic_closure_pct,
            "passed": ax.passed,
            "violations": list(ax.violations),
            "full_z": full_z,
        },
        "shrink_fit": {
            "total_seat": _pack_sf(sf_tot, float(geom.hub_web_total_axial_thickness_m)),
            "single_end_web_equal_share": _pack_sf(sf_single_eq, spec.web_thickness_m),
            "single_end_web_uneven_1p25x": _pack_sf(sf_single_uneven, spec.web_thickness_m),
        },
        "assembly_thermal": asm_budget,
        "assumptions": all_assumptions,
    }


def _generate_plots(results: dict[str, Any], out_dir: Path) -> None:
    by_id = {c["id"]: c for c in results["candidates"]}
    n_max = float(results["limits"]["n_max_rpm"])
    n_os = float(results["limits"]["n_overspeed_rpm"])
    n_1p3 = MIN_CRITICAL_SPEED_RATIO * n_os

    colors = {
        "1web_25p0mm": "#4b5563",
        "4web_6p25mm": "#dc2626",
        "2web_12p5mm": "#2563eb",
        "3web_8p33mm": "#059669",
    }
    labels = {
        "1web_25p0mm": "Baseline: 1-web (25.0 mm)",
        "4web_6p25mm": "4-web (4×6.25 mm)",
        "2web_12p5mm": "2-web (2×12.5 mm)",
        "3web_8p33mm": "3-web (3×8.33 mm)",
    }

    # --- Plot 1: Campbell Diagram & Bearing Stiffness Sensitivity ---
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.4), dpi=180)
    for cid, ls in (("1web_25p0mm", "--"), ("2web_12p5mm", "-."), ("4web_6p25mm", "-")):
        rd = by_id[cid]["rotordynamics_215mm"]
        sp = np.asarray(rd["campbell_speeds_rpm"])
        for mkey, alpha in (("mode_1", 1.0), ("mode_2", 0.85), ("mode_3", 0.55)):
            ax1.plot(sp, rd["campbell_modes_hz"][mkey], color=colors[cid], linestyle=ls, alpha=alpha, lw=1.7,
                     label=f"{labels[cid]} ({mkey})" if mkey == "mode_1" else None)
    sp_line = np.linspace(0.0, 31680.0, 50)
    ax1.plot(sp_line, sp_line / 60.0, "k:", lw=1.5, label="1X synchronous line")
    ax1.axvline(n_max, color="#6b7280", ls="--", lw=1.0, label=f"N_max ({n_max:.0f} rpm)")
    ax1.axvline(n_os, color="#ea580c", ls="--", lw=1.1, label=f"N_os ({n_os:.0f} rpm)")
    ax1.set_title("Coupled Gyroscopic Campbell Diagram (215 mm span)")
    ax1.set_xlabel("Rotor Speed (rpm)")
    ax1.set_ylabel("Whirl Frequency (Hz)")
    ax1.set_xlim(0, 31680)
    ax1.set_ylim(0, 1650)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", fontsize=7.5, ncol=2)

    for span_key, mk, ls in (("rotordynamics_215mm", "o", "-"), ("rotordynamics_265mm", "s", "--")):
        span_tag = "215 mm" if "215" in span_key else "265 mm"
        for cid in ("1web_25p0mm", "2web_12p5mm", "4web_6p25mm"):
            sw = by_id[cid][span_key]["bearing_sweep"]
            kbs = [p["kb_n_m"] / 1e6 for p in sw]
            ncrs = [p["n_cr_min_rpm"] / 1e3 for p in sw]
            ax2.plot(kbs, ncrs, color=colors[cid], marker=mk, ls=ls, lw=1.6,
                     label=f"{cid.split('_')[0]} ({span_tag})")
    ax2.axhline(n_1p3 / 1e3, color="#dc2626", ls=":", lw=1.8, label=f"1.3× N_os ({n_1p3/1e3:.2f} krpm)")
    ax2.set_title("Min 1X Critical Speed vs. Bearing Stiffness")
    ax2.set_xlabel("Bearing Radial Stiffness (MN/m)")
    ax2.set_ylabel("Lowest 1X Critical Speed (krpm)")
    ax2.set_xticks([125, 250, 500])
    ax2.set_ylim(24, 82)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper left", fontsize=7.5, ncol=2)
    fig.tight_layout()
    fig.savefig(out_dir / PLOT_CAMPBELL_PATH.name)
    plt.close(fig)

    # --- Plot 2: Unbalance Response (G2.5 & G1.0 combined) ---
    fig, axes = plt.subplots(1, 3, figsize=(15.0, 4.7), dpi=180)
    for cid in ("1web_25p0mm", "2web_12p5mm", "3web_8p33mm", "4web_6p25mm"):
        sw = by_id[cid]["unbalance"]["speed_sweep"]
        for gkey, ls, lbl_suffix in (("g2p5", "-", "G2.5"), ("g1p0", "--", "G1.0")):
            d = sw[gkey]
            sp_k = np.asarray(d["speeds_rpm"]) / 1e3
            lbl = f"{labels[cid]} ({lbl_suffix})" if gkey == "g2p5" else None
            axes[0].plot(sp_k, d["bearing_load_n"], color=colors[cid], ls=ls, lw=1.6, label=lbl)
            axes[1].plot(sp_k, np.asarray(d["hub_end_runout_m"]) * 1e6, color=colors[cid], ls=ls, lw=1.6)
            axes[2].plot(sp_k, np.asarray(d["web_vm_stress_pa"]) / 1e6, color=colors[cid], ls=ls, lw=1.6)
    for ax in axes:
        ax.axvline(n_max / 1e3, color="#6b7280", ls=":", lw=1.0)
        ax.axvline(n_os / 1e3, color="#ea580c", ls=":", lw=1.1)
        ax.set_xlabel("Rotor Speed (krpm)")
        ax.grid(True, alpha=0.3)
    axes[0].set_title("Max Bearing Load (solid=G2.5, dash=G1.0)")
    axes[0].set_ylabel("Bearing Force (N)")
    axes[0].legend(fontsize=7.5, loc="upper left")
    axes[1].set_title("Hub-End Runout (Combined Static+Couple)")
    axes[1].set_ylabel("End Runout (µm)")
    axes[2].set_title("Inner-Edge Web von Mises Stress")
    axes[2].set_ylabel("von Mises Stress (MPa)")
    fig.tight_layout()
    fig.savefig(out_dir / PLOT_UNBALANCE_PATH.name)
    plt.close(fig)

    # --- Plot 3: Axial Hub Radial Growth & Interface Pressures ---
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.8), dpi=180)
    # Shade 4-web positions in background
    g4 = by_id["4web_6p25mm"]["geometry"]
    tw4 = g4["web_thickness_m"] * 1e3
    for zc in g4["web_z_centers_m"]:
        for ax in axes:
            ax.axvspan(zc * 1e3 - 0.5 * tw4, zc * 1e3 + 0.5 * tw4, color="#fee2e2", alpha=0.6, zorder=0)
    for cid in ("1web_25p0mm", "2web_12p5mm", "3web_8p33mm", "4web_6p25mm"):
        fz = by_id[cid]["axial_growth"]["full_z"]["corners"]
        z_mm = np.asarray(fz["hot_overspeed"]["z_m"]) * 1e3
        axes[0].plot(z_mm, np.asarray(fz["hot_overspeed"]["u_hub_m"]) * 1e6, color=colors[cid], lw=1.8, label=labels[cid])
        axes[0].plot(z_mm, np.asarray(fz["hot_0"]["u_hub_m"]) * 1e6, color=colors[cid], ls=":", lw=1.1, alpha=0.8)
        axes[1].plot(z_mm, np.asarray(fz["hot_overspeed"]["u_sleeve_out_m"]) * 1e6, color=colors[cid], lw=1.8)
        axes[2].plot(z_mm, np.asarray(fz["cold_overspeed"]["p_hub_magnet_pa"]) / 1e6, color=colors[cid], lw=1.8)
    axes[0].set_title("Hub OD Radial Disp. (solid=hot_os, dot=hot_0)")
    axes[0].set_ylabel("u_hub (µm)")
    axes[0].legend(fontsize=7.5, loc="lower center")
    axes[1].set_title("Sleeve OD Growth (hot_overspeed)")
    axes[1].set_ylabel("u_sleeve_out (µm)")
    axes[2].set_title("Hub–Magnet Contact Pressure (cold_os)")
    axes[2].set_ylabel("p_hub_magnet (MPa)")
    axes[2].axhline(0.0, color="#dc2626", ls="--", lw=1.2)
    for ax in axes:
        ax.set_xlabel("Axial Position z (mm)  [pink=4-web seats]")
        ax.set_xlim(-75, 75)
        ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_dir / PLOT_AXIAL_PATH.name)
    plt.close(fig)

    # --- Plot 4: Multi-Metric Comparison Dashboard ---
    dash_ids = ["1web_25p0mm", "4web_6p00mm", "4web_6p25mm", "4web_6p50mm", "2web_12p5mm", "3web_8p33mm", "2web_12p5mm_55um"]
    short_lbls = ["1-web\n25mm", "4-web\n6.0mm", "4-web\n6.25mm", "4-web\n6.5mm", "2-web\n12.5mm", "3-web\n8.33mm", "2-web\n12.5/55µm"]
    bar_cols = ["#6b7280", "#f87171", "#dc2626", "#991b1b", "#2563eb", "#059669", "#1d4ed8"]
    x = np.arange(len(dash_ids))

    fig, axes = plt.subplots(2, 3, figsize=(15.5, 8.2), dpi=180)
    # (0,0) K_theta
    vals = [by_id[i]["hub_web_stiffness"]["k_tilting_nm_rad"] / 1e6 for i in dash_ids]
    axes[0, 0].bar(x, vals, color=bar_cols)
    axes[0, 0].set_title("Total Hub-Web Tilting Stiffness K_θ")
    axes[0, 0].set_ylabel("MN·m/rad")

    # (0,1) Min 1X critical speed ratio (215 mm & 265 mm)
    v215 = [by_id[i]["rotordynamics_215mm"]["n_cr_min_margin_ratio"] for i in dash_ids]
    v265 = [by_id[i]["rotordynamics_265mm"]["n_cr_min_margin_ratio"] for i in dash_ids]
    axes[0, 1].bar(x - 0.18, v215, width=0.36, color=bar_cols, label="215 mm span")
    axes[0, 1].bar(x + 0.18, v265, width=0.36, color=bar_cols, alpha=0.45, edgecolor="k", lw=0.6, label="265 mm span")
    axes[0, 1].axhline(1.30, color="#dc2626", ls="--", lw=1.4, label="1.30× limit")
    axes[0, 1].set_title("Min 1X Critical Speed / N_overspeed")
    axes[0, 1].set_ylabel("Ratio (N_cr,min / N_os)")
    axes[0, 1].set_ylim(0, 2.85)
    axes[0, 1].legend(loc="upper left", fontsize=7.5, ncol=2)

    # (0,2) Hub axial bending stress
    vals = [by_id[i]["axial_growth"]["max_hub_axial_bend_stress_pa"] / 1e6 for i in dash_ids]
    axes[0, 2].bar(x, vals, color=bar_cols)
    axes[0, 2].set_title("Peak Hub Axial Bending Stress (hot_0)")
    axes[0, 2].set_ylabel("MPa (Ti-6Al-4V Sy = 880 MPa)")

    # (1,0) Shrink-fit combined SF (total vs 1.25x uneven single web)
    sft = [by_id[i]["shrink_fit"]["total_seat"]["slip_sf_combined"] for i in dash_ids]
    sfu = [by_id[i]["shrink_fit"]["single_end_web_uneven_1p25x"]["slip_sf_combined"] for i in dash_ids]
    axes[1, 0].bar(x - 0.18, sft, width=0.36, color=bar_cols, label="Total seat")
    axes[1, 0].bar(x + 0.18, sfu, width=0.36, color=bar_cols, alpha=0.45, edgecolor="k", lw=0.6, label="Single web (1.25×/N)")
    axes[1, 0].axhline(1.25, color="#dc2626", ls="--", lw=1.4, label="SF = 1.25 limit")
    axes[1, 0].set_title("Shrink-Fit Combined Slip SF (Cold T_sc)")
    axes[1, 0].set_ylabel("Safety Factor")
    axes[1, 0].set_ylim(0, 2.2)
    axes[1, 0].legend(fontsize=7.5)

    # (1,1) Dynamic air-gap closure % (raw frozen 0.85 mm net)
    vals = [by_id[i]["axial_growth"]["max_dynamic_closure_pct"] for i in dash_ids]
    axes[1, 1].bar(x, vals, color=bar_cols)
    axes[1, 1].axhline(35.0, color="#dc2626", ls="--", lw=1.4, label="35% limit")
    axes[1, 1].set_title("Dynamic Air-Gap Closure (Frozen 0.85 mm)")
    axes[1, 1].set_ylabel("% of Net Static Gap")
    axes[1, 1].set_ylim(0, 75)
    axes[1, 1].legend(fontsize=7.5)

    # (1,2) Active + insulation mass vs 24.0 kg cap
    vals = [by_id[i]["mass_and_inertia"]["active_plus_insul_rss_nom_kg"] for i in dash_ids]
    axes[1, 2].bar(x, vals, color=bar_cols)
    axes[1, 2].axhline(24.0, color="#dc2626", ls="--", lw=1.4, label="24.0 kg cap")
    axes[1, 2].set_title("Active + Insulation Mass (Nominal)")
    axes[1, 2].set_ylabel("Mass (kg)")
    axes[1, 2].set_ylim(23.80, 24.05)
    axes[1, 2].legend(fontsize=7.5)

    for ax in axes.flat:
        ax.set_xticks(x)
        ax.set_xticklabels(short_lbls, fontsize=7.5)
        ax.grid(True, axis="y", alpha=0.3)
    fig.suptitle("Multi-Web Rotor-to-Shaft Study — Key Metrics vs. Project Limits", fontsize=12.5, fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(out_dir / PLOT_SUMMARY_PATH.name)
    plt.close(fig)


def _write_markdown_report(results: dict[str, Any], out_md: Path) -> None:
    by_id = {c["id"]: c for c in results["candidates"]}
    c0 = by_id["1web_25p0mm"]
    c4 = by_id["4web_6p25mm"]
    c4_lo = by_id["4web_6p00mm"]
    c4_hi = by_id["4web_6p50mm"]
    c4_lt = by_id["4web_6p25mm_lightened"]
    c2 = by_id["2web_12p5mm"]
    c3 = by_id["3web_8p33mm"]
    c4_55 = by_id["4web_6p25mm_55um"]
    c2_55 = by_id["2web_12p5mm_55um"]
    asym = results["tweaks"]["asymmetric_4web"]
    step2 = results["tweaks"]["stepped_2web"]
    step4 = results["tweaks"]["stepped_4web"]
    xchk = results["crosscheck_3d"]
    lim = results["limits"]
    bpar = results["baseline_parity"]

    lines: list[str] = [
        "# Stage A Study: 4-Web Rotor-to-Shaft Hub Fix Evaluation",
        "",
        f"**Project:** `{results['project_name']}` | **Stage:** A (Study Only — no config/deliverable/Gate 7 changes) | **Date:** `2026-12-26`",
        "",
        "## Executive Summary & Go/No-Go Recommendation",
        "",
        "> **Verdict — 4-Web Primary (`4 × 6.25 mm`, solid, `45 µm` fit): CONDITIONAL NO-GO as-is.**  ",
        "> Splitting the single central `25.0 mm` web into 4 equally spaced `6.25 mm` webs delivers a **16.5× increase in tilting stiffness** (`5.14 → 84.92 MN·m/rad`) and raises the lowest 1X critical speed from **`39,750` to `59,297 rpm` (`2.25× N_os` at 215 mm; `1.71×` at 265 mm)** with **zero active mass penalty** (`Δm = 0.000 kg`). However, **4 issues limit the monolithic 4-web 6.25 mm candidate** compared to a **2-end-web (`2 × 12.5 mm`) alternative**:",
        "> 1. **Air-gap closure (`FAIL` on all configs):** Frozen `0.85 mm` net static clearance (`1.25 mm` gap − `0.40 mm` bore sleeve) exhibits **`63.2%` raw dynamic closure (`> 35%` limit)** on 4-web (vs `55.9%` baseline) because restraining the ends shifts peak sleeve OD growth up from `379.8 µm` to **`441.8 µm` (`+62 µm`)** — see Air-Gap Diagnostic below (post-OD-grind datum reduces operational growth substantially, **but raw model still exceeds 35%**).",
        "> 2. **Peak hub axial bending stress (`2.5×` worse than 2-web):** Narrow `6.25 mm` interior webs induce sharp axial shell curvature (`503.6 MPa` at `hot_0`, `208.6 MPa` at `hot_overspeed`, Ti-6Al-4V `Sy = 880 MPa`), vs `203.3 MPa` (`hot_0`) / `84.2 MPa` (`hot_overspeed`) for `2 × 12.5 mm`.",
        "> 3. **Short-seat shrink-fit & uneven load sharing:** Total-seat (`4 × 6.25 = 25 mm`) cold `T_sc,pk = 456.34 N·m` gives **`SF = 1.441 ≥ 1.25`**, **but** each individual `6.25 mm` web has `L/D = 0.130` (severe edge-bending/fretting geometry) and drops to **`SF = 1.153 < 1.25`** under a conservative `1.25×` uneven torque share at `45 µm` interference. Raising interference to **`55 µm`** restores **`SF = 1.409 ≥ 1.25`**.",
        "> 4. **Manufacturing & thermal-lock assembly risk:** Machining 3 deep internal bays between 4 coaxial `6.25 mm` webs (`150 mm` bore reach) and shrink-fitting 4 thin rings (`73.8 g` each) over a `150 mm` shaft creates high galling/premature thermal-lock risk with dissimilar Ti-6Al-4V / 17-4PH alloys.",
        "",
        "**Recommended Path Forward for Stage B:**  ",
        "Prefer **`2 end webs (2 × 12.5 mm, Δm = 0.000 kg)`** over `4 × 6.25 mm`: it yields **higher `K_θ` (`140.0` vs `84.9 MN·m/rad`)**, **slightly higher `N_cr,min` (`59,383` vs `59,297 rpm`)**, **`2.5×` lower hub axial bending stress (`203` vs `504 MPa`)**, **`2×` better seat `L/D` (`0.260` vs `0.130`)**, and dramatically simpler CNC access & stepped-seat (`48.0 / 48.2 mm`) or end-cap assembly. Pair with **`55 µm` radial interference** (raises `1.25×` uneven single-seat SF from `1.15 → 1.41`) and anti-fretting coating (or positive key/spline torque lock). Address the frozen `0.85 mm` net gap / REG-33 separately before Gate 7 closure.",
        "",
        "### Top-Level Limit Check & Candidate Matrix",
        "",
        "| Candidate | `m_web` (kg) | Active+Insul nom (kg) | `Δm` vs base (kg) | `K_θ` (MN·m/rad) | `N_cr,min` 215/265 mm (×`N_os`) | Hub `σ_bend` max (MPa) | Fit SF tot / 1.25× single | Raw Gap Clos. (%) | Min `p_hm` (MPa) | Overall Status |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for cid in ("1web_25p0mm", "4web_6p00mm", "4web_6p25mm", "4web_6p50mm", "4web_6p25mm_lightened", "2web_12p5mm", "3web_8p33mm", "4web_6p25mm_55um", "2web_12p5mm_55um"):
        c = by_id[cid]
        mi = c["mass_and_inertia"]
        kth = c["hub_web_stiffness"]["k_tilting_nm_rad"] / 1e6
        r215 = c["rotordynamics_215mm"]["n_cr_min_margin_ratio"]
        r265 = c["rotordynamics_265mm"]["n_cr_min_margin_ratio"]
        sig_b = c["axial_growth"]["max_hub_axial_bend_stress_pa"] / 1e6
        sft = c["shrink_fit"]["total_seat"]["slip_sf_combined"]
        sfu = c["shrink_fit"]["single_end_web_uneven_1p25x"]["slip_sf_combined"]
        cl = c["axial_growth"]["max_dynamic_closure_pct"]
        phm = c["axial_growth"]["full_z"]["global_min_p_hub_magnet_pa"] / 1e6
        st = "FAIL (gap)" if (r215 >= 1.3 and r265 >= 1.3 and sft >= 1.25 and sfu >= 1.25 and mi["active_plus_insul_rss_nom_kg"] <= 24.0 and cl >= 35.0) else "FAIL (multi)"
        lines.append(
            f"| `{cid}` | {mi['m_webs_kg']:.4f} | {mi['active_plus_insul_rss_nom_kg']:.4f} | {mi['delta_active_mass_vs_baseline_kg']:+.4f} | "
            f"{kth:.2f} | {r215:.2f}× / {r265:.2f}× | {sig_b:.1f} | {sft:.3f} / {sfu:.3f} | {cl:.1f}% | {phm:.2f} | {st} |"
        )

    lines += [
        "",
        "### Direct Answers to Principal-Engineer Questions",
        "",
        f"1. **Does the 4-web design (`2` end + `2` inner, `~25 mm` total) pass all limits, and what limits it?**  \n"
        f"   **No** — it passes rotordynamics (`2.25×` at 215 mm; `1.71×` at 265 mm), sleeve containment (`SF = 1.615 ≥ 1.5`, positive pressure everywhere including inner bays `min p_hm = {c4['axial_growth']['full_z']['global_min_p_hub_magnet_pa']/1e6:.2f} MPa`), nominal active mass (`23.936 kg ≤ 24.0 kg`), and total-seat shrink-fit (`SF = 1.441 ≥ 1.25`, zero edge gapping). It **FAILS** raw dynamic air-gap closure (`63.2% > 35%` on the frozen `0.85 mm` net gap), **FAILS** active mass on RSS-max/worst-case (`24.42 / 24.98 kg > 24.0 kg`), **FAILS** single-web shrink-fit under `1.25×` uneven torque sharing (`SF = 1.153 < 1.25` at `45 µm`), flags **fretting risk** (dissimilar Ti/steel, `L/D = 0.130`), and incurs **`503.6 MPa` peak hub axial bending stress** at `hot_0`.",
        f"2. **What is the exact mass delta vs. the `24.0 kg` active mass cap?**  \n"
        f"   - Baseline `1 × 25.0 mm`: Active+Insul nom **`{c0['mass_and_inertia']['active_plus_insul_rss_nom_kg']:.4f} kg`** (`+{c0['mass_and_inertia']['active_margin_nom_kg']:.4f} kg` margin; RSS max `{c0['mass_and_inertia']['active_plus_insul_rss_max_kg']:.4f} kg`, WC max `{c0['mass_and_inertia']['active_plus_insul_wc_max_kg']:.4f} kg`).  \n"
        f"   - `4 × 6.25 mm` (solid): **`Δm = {c4['mass_and_inertia']['delta_active_mass_vs_baseline_kg']:+.4f} kg`** (`+{c4['mass_and_inertia']['active_margin_nom_kg']:.4f} kg` nominal margin; zero net change).  \n"
        f"   - `4 × 6.00 mm` (solid): **`Δm = {c4_lo['mass_and_inertia']['delta_active_mass_vs_baseline_kg']:+.4f} kg`** (but total-seat shrink-fit SF drops to `1.383`).  \n"
        f"   - `4 × 6.50 mm` (solid): **`Δm = {c4_hi['mass_and_inertia']['delta_active_mass_vs_baseline_kg']:+.4f} kg`** (nominal margin narrows to `+{c4_hi['mass_and_inertia']['active_margin_nom_kg']:.4f} kg`).  \n"
        f"   - `4 × 6.25 mm` lightened (`lighten={c4_lt['geometry']['lighten_fraction']:.4f}`, 6×`r=5.38 mm` holes): **`Δm = {c4_lt['mass_and_inertia']['delta_active_mass_vs_baseline_kg']:+.4f} kg`** (active+insul nom `{c4_lt['mass_and_inertia']['active_plus_insul_rss_nom_kg']:.4f} kg`, NOT recommended without 3D FEA because holes disrupt Lamé bore hoop continuity).  \n"
        f"   - Web thickness sensitivity: **`11.815 g/mm`** of total Ti-6Al-4V web thickness (`ρ = 4,430 kg/m³`).",
        f"3. **Is 4-web assembly on the shaft practically manufacturable, or do you recommend 2 end webs / 3 webs / stepped seats / anti-fretting features instead?**  \n"
        f"   **Recommend `2 end webs (2 × 12.5 mm)` + `55 µm` interference (or stepped `48.0 / 48.2 mm` seats) + anti-fretting coating (MoS₂/DLC/TiN or Cu-Ni-In) or positive key/spline backup.** Monolithic 4-web requires blind internal grooving to `r_ri = 37.75 mm` through a `150 mm` bore with only `41.7 mm` bay pitch, followed by sliding 4 coaxial `6.25 mm` (`73.8 g`) Ti webs over `150 mm` of cold steel — high risk of premature thermal-lock or Ti/steel galling before the inner webs reach final axial seats.",
        f"4. **Which assumptions govern the answer most?**  \n"
        f"   (i) **Sleeve OD growth datum** (`u_sleeve_out` raw from stress-free cure/interference vs. post-OD-grind operational delta — shifts gap closure by `~20–30%`), (ii) **Bearing span discrepancy** (`215 mm` in `5.2b`/3D CAD vs. `265 mm` in `config/design_requirements.json` — flips 1-web from PASS `1.51×` to FAIL `1.16×`), (iii) **Coefficient of friction `µ = 0.15`** and **edge concentration factor `k_edge = 1.5`**, (iv) **Torque-sharing maldistribution (`1.25×/N`)** across independent seats, and (v) **Assumed bearing stiffness (`250 MN/m`)** & modal damping (`ζ = 0.02`).",
        "",
        "---",
        "",
        "## Baseline Parity Check",
        "",
        f"- Active + Insulation nominal mass: Study **`{c0['mass_and_inertia']['active_plus_insul_rss_nom_kg']:.4f} kg`** vs frozen `design_package_summary.json` **`{bpar['frozen_active_insul_nom_kg']:.4f} kg`** (`Δ = {bpar['mass_diff_kg']:+.5f} kg`).",
        f"- Axisymmetric shaft-hub shrink-fit (`L=25 mm, δ=45 µm`): uniform-`T` study (`-20/200 °C`, `α_sh=11.5e-6`, `ν_sh=0.28`, `ν_hub=0.30`) gives cold **`{c0['shrink_fit']['total_seat']['p_cold_pa']/1e6:.2f} MPa`** / hot **`{c0['shrink_fit']['total_seat']['p_hot_pa']/1e6:.2f} MPa`** / slip torque **`{c0['shrink_fit']['total_seat']['slip_torque_min_nm']:.2f} N·m`**; exact `6.3b` parity reproduction (`α_sh=11.3e-6`, `ν_sh=0.27`, `ν_hub=0.34`, `T_shaft,hot=180 °C` vs `T_hub,hot=200 °C`) gives cold **`{bpar['sf_63b_p_cold_mpa']:.2f} MPa`** / hot **`{bpar['sf_63b_p_hot_mpa']:.2f} MPa`** / slip torque **`{bpar['sf_63b_slip_torque_nm']:.2f} N·m`** (vs `6.3b_fea_audit_results.json`: `47.99 / 60.21 MPa`, `651.37 N·m`). Note: a `20 °C` hotter hub relative to shaft drops hot contact pressure by `~9.7 MPa`.",
        f"- CFRP sleeve 4-corner (`build_cfrp_sleeve_kwargs`): hoop SF = **`{bpar['sleeve_hoop_sf']:.4f}`** (`≥ 1.50`), min sleeve contact = **`{bpar['sleeve_p_contact_min_mpa']:.2f} MPa`**, min hub–magnet = **`{bpar['sleeve_p_hub_mag_min_mpa']:.2f} MPa`**, radial stress compressive = **`{bpar['sleeve_radial_compressive']}`**.",
        f"- Lightening hole geometric ceiling (`compute_hub_web_max_lighten_fraction`): **`{bpar['max_lighten_fraction']:.4f}`** (6 holes × `r_max = {bpar['max_lighten_hole_radius_mm']:.2f} mm`, min wall `1.5 mm`).",
        "",
        "---",
        "",
        "## Analysis 1 — Hub-Web Elastic Stiffness",
        "",
        "| Config | `K_r` (GN/m) | `K_θ` total (MN·m/rad) | `K_θ` vs 1-web | `K_θ` bend / shear (1 web, MN·m/rad) | `K_z` (MN/m) | `K_tor` (MN·m/rad) |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    kth0 = c0["hub_web_stiffness"]["k_tilting_nm_rad"]
    for cid in ("1web_25p0mm", "4web_6p00mm", "4web_6p25mm", "4web_6p50mm", "4web_6p25mm_lightened", "2web_12p5mm", "3web_8p33mm"):
        k = by_id[cid]["hub_web_stiffness"]
        lines.append(
            f"| `{cid}` | {k['k_radial_n_m']/1e9:.3f} | {k['k_tilting_nm_rad']/1e6:.3f} | {k['k_tilting_nm_rad']/kth0:.1f}× | "
            f"{k['k_tilting_bending_only_nm_rad']/1e6:.2f} / {k['k_tilting_shear_only_nm_rad']/1e6:.2f} | "
            f"{k['k_axial_n_m']/1e6:.1f} | {k['k_torsional_nm_rad']/1e6:.3f} |"
        )
    lines.append(
        f"| `4web_asym_8p5_4p0mm` | {asym['k_radial_n_m']/1e9:.3f} | {asym['k_tilting_nm_rad']/1e6:.3f} | {asym['k_tilting_nm_rad']/kth0:.1f}× | "
        f"*(sum outer+inner)* | {asym['k_axial_n_m']/1e6:.1f} | {asym['k_torsional_nm_rad']/1e6:.3f} |"
    )
    lines += [
        "",
        "Because the parallel-axis term `K_r1 · Σ z_w²` dominates over individual web plate bending (`K_θ1`), spreading webs to the hub ends increases `K_θ` by **16.5× (4-web)**, **19.3× (3-web)**, and **27.2× (2-web)**. Note that `2 × 12.5 mm` beats `4 × 6.25 mm` in `K_θ` because 100% of the web mass sits at the maximum lever arm `±68.75 mm`, whereas half of the 4-web material sits near `±24.0 mm`.",
        "",
        "---",
        "",
        "## Analysis 2 — Coupled Gyroscopic Rotordynamics & 3D Cross-Check",
        "",
        f"![Campbell Diagram and Bearing Stiffness Sensitivity]({PLOT_CAMPBELL_PATH.name})",
        "",
        "### Stepped-Shaft Coupled Results (`215 mm` CAD/5.2b span vs `265 mm` config span)",
        "",
        "| Config | Span (mm) | Trans BW/FW (rpm) | Tilt BW/FW (rpm) | Min / `N_os` | `0.5× k_b` (`125 MN/m`) | `1.0× k_b` (`250 MN/m`) | `2.0× k_b` (`500 MN/m`) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for cid in ("1web_25p0mm", "4web_6p25mm", "2web_12p5mm", "3web_8p33mm"):
        for skey, s_mm in (("rotordynamics_215mm", 215), ("rotordynamics_265mm", 265)):
            rd = by_id[cid][skey]
            sw = rd["bearing_sweep"]
            lines.append(
                f"| `{cid}` | {s_mm} | {rd['n_cr_trans_bw_rpm']:.0f} / {rd['n_cr_trans_fw_rpm']:.0f} | "
                f"{rd['n_cr_tilting_bw_rpm']:.0f} / {rd['n_cr_tilting_fw_rpm']:.0f} | **{rd['n_cr_min_margin_ratio']:.2f}×** | "
                f"{sw[0]['n_cr_min_rpm']:.0f} ({sw[0]['ratio_vs_overspeed']:.2f}×) | "
                f"{sw[1]['n_cr_min_rpm']:.0f} ({sw[1]['ratio_vs_overspeed']:.2f}×) | "
                f"{sw[2]['n_cr_min_rpm']:.0f} ({sw[2]['ratio_vs_overspeed']:.2f}×) |"
            )
    lines += [
        "",
        "> **Important Discrepancy Flagged:** `config/design_requirements.json` lists `bearing_span_m = 0.265 m`, whereas `5.2b_selected_candidate.json` and `detailed_3d_cad_bom.py` place bearing centers at `±107.5 mm` (`0.215 m` span). At `265 mm`, the **1-web baseline FAILS (`1.16× < 1.30×`)**, while **2/3/4-web all PASS (`1.71–1.73×`)**. Reconciling this span value is a required Stage B/config hygiene item.",
        "",
        "### Cross-Check vs. `src/handoff/multiphysics_3d_fea.py` (4-DOF/Node Shaft + Flexible Web Springs)",
        "",
        f"Original `multiphysics_3d_results.json` (uniform `48 mm` shaft, **lumped** rotor on shaft nodes 2,3,4, `215 mm` span): `N_cr1,BW = {xchk['original_lumped_ncr1_bw_rpm']:.0f} rpm` (`{xchk['original_lumped_ncr1_bw_rpm']/26400:.2f}×`).",
        "",
        "| Config | 3D Uniform `48 mm` + Flex Webs `BW1 / FW1` (rpm) | 3D Stepped `48/35 mm` + Flex Webs `BW1 / FW1` (rpm) | Timoshenko `evaluate_coupled_rotor_rotordynamics` `BW1 / FW1` (rpm) | Stepped Diff (%) |",
        "|---|---:|---:|---:|---:|",
    ]
    for row in xchk["rows"]:
        lines.append(
            f"| `{row['id']}` | {row['u48_bw1_rpm']:.0f} / {row['u48_fw1_rpm']:.0f} | "
            f"{row['s35_bw1_rpm']:.0f} / {row['s35_fw1_rpm']:.0f} | "
            f"{row['timoshenko_bw1_rpm']:.0f} / {row['timoshenko_fw1_rpm']:.0f} | {row['diff_pct']:+.2f}% |"
        )
    lines += [
        "",
        "Replacing lumped coupling with flexible web springs confirms the exact physics trend: Timoshenko shear + stepped `35 mm` journals + flexible 4-web/2-web springs agree within a few percent (Euler-Bernoulli 3D shaft omits shear flexibility, so it reads slightly stiffer as expected).",
        "",
        "---",
        "",
        "## Analysis 3 — Static / Couple / Combined Unbalance & Balancing",
        "",
        f"![Unbalance Response Curves]({PLOT_UNBALANCE_PATH.name})",
        "",
        "| Config | Max `F_brg` (N) | End Runout (µm) | Web VM Stress (MPa) | Web SF | Max Couple `M` (N·m) | Amp. Ratio | 2-Plane Low-Speed Valid? |",
        "|---|---:|---:|---:|---:|---:|---:|---|",
    ]
    for cid in ("1web_25p0mm", "4web_6p00mm", "4web_6p25mm", "4web_6p25mm_lightened", "2web_12p5mm", "3web_8p33mm"):
        u = by_id[cid]["unbalance"]
        lines.append(
            f"| `{cid}` | {u['max_bearing_load_n']:.1f} | {u['max_hub_end_runout_m']*1e6:.2f} | "
            f"{u['max_web_von_mises_stress_pa']/1e6:.2f} | {u['min_web_safety_factor']:.1f} | "
            f"{u['max_couple_moment_nm']:.2f} | {u['dynamic_amplification_ratio']:.3f} | `{u['low_speed_two_plane_valid']}` |"
        )
    ub0 = c4["unbalance"]["initial_budget_mid_web_r30p9mm"]
    ubh = c4["unbalance"]["initial_budget_hub_id_r37p8mm"]
    lines += [
        "",
        f"- **Balance correction planes:** `z = ±{0.5*c4['unbalance']['correction_plane_span_m']*1e3:.1f} mm` (`140 mm` span = `93.3%` of hub length, excellent couple leverage).",
        f"- **Estimated as-built initial unbalance (`estimate_initial_unbalance_budget`, 1,200 magnet segments, assumed tolerances):**  \n"
        f"  - Static: RSS `{ub0['static_rss_kg_m']*1e6:.2f} g·mm` / WC `{ub0['static_wc_kg_m']*1e6:.2f} g·mm` (equiv. ISO **`G{ub0['equiv_iso_g_rss_mm_s']:.1f}` RSS / `G{ub0['equiv_iso_g_wc_mm_s']:.1f}` WC** at `22,000 rpm`).  \n"
        f"  - Couple: RSS `{ub0['couple_rss_kg_m2']*1e6:.2f} g·mm²` / WC `{ub0['couple_wc_kg_m2']*1e6:.2f} g·mm²`.  \n"
        f"  - Required correction mass per plane at mid-web `r = 30.88 mm`: RSS **`{ub0['correction_mass_per_plane_rss_kg']*1e3:.2f} g`** / WC **`{ub0['correction_mass_per_plane_wc_kg']*1e3:.2f} g`** (at hub ID `r = 37.75 mm`: `{ubh['correction_mass_per_plane_rss_kg']*1e3:.2f} g` RSS / `{ubh['correction_mass_per_plane_wc_kg']*1e3:.2f} g` WC).",
        "- **Low-speed two-plane balancing holds at `N_max`** for all configurations (dynamic amplification `1.09–1.21 ≤ 1.25`, `N_max = 22,000 rpm < 0.70 · N_cr,min`).",
        "",
        "---",
        "",
        "## Analysis 4 — Axial Hub Radial Growth (\"Belling\") & Full-Z Interface Audit",
        "",
        f"![Axial Hub Radial Growth and Contact Pressures]({PLOT_AXIAL_PATH.name})",
        "",
        f"*Mesh convergence check (`4web_6p25mm`, `n_elem = 80` vs `240`):* belling changed `{results['axial_mesh_convergence']['n80_belling_um']:.2f} → {results['axial_mesh_convergence']['n240_belling_um']:.2f} µm`, max `u_slv_out` `{results['axial_mesh_convergence']['n80_u_slv_um']:.1f} → {results['axial_mesh_convergence']['n240_u_slv_um']:.1f} µm`, `σ_bend` `{results['axial_mesh_convergence']['n80_bend_mpa']:.1f} → {results['axial_mesh_convergence']['n240_bend_mpa']:.1f} MPa` (reported results use **`n_elem = 240`**).",
        "",
        "| Config | Corner | `u_hub` web / bay / end (µm) | `p_hm` web / bay / end (MPa) | `p_slv` web / bay / end (MPa) | `u_slv_out` end (µm) | `σ_bend` (MPa) | Raw Gap Clos. (%) |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    for cid in ("1web_25p0mm", "4web_6p25mm", "2web_12p5mm", "3web_8p33mm"):
        fz = by_id[cid]["axial_growth"]["full_z"]["corners"]
        for cname in ("cold_overspeed", "hot_0", "hot_overspeed"):
            d = fz[cname]
            lines.append(
                f"| `{cid}` | `{cname}` | "
                f"{d['u_hub_web_m']*1e6:.1f} / {d['u_hub_bay_min_m']*1e6:.1f} / {d['u_hub_end_m']*1e6:.1f} | "
                f"{d['p_hub_magnet_web_min_pa']/1e6:.2f} / {d['p_hub_magnet_bay_min_pa']/1e6:.2f} / {d['p_hub_magnet_end_min_pa']/1e6:.2f} | "
                f"{d['p_sleeve_web_min_pa']/1e6:.1f} / {d['p_sleeve_bay_min_pa']/1e6:.1f} / {d['p_sleeve_end_min_pa']/1e6:.1f} | "
                f"{d['u_sleeve_out_end_max_m']*1e6:.1f} | {d['hub_axial_bend_stress_max_pa']/1e6:.1f} | {d['end_dynamic_closure_pct']:.1f}% |"
            )

    lines += [
        "",
        "### Air-Gap Closure Diagnostic (Strict Frozen vs. REG-33 `1.00 mm` vs. Post-Grind Datum)",
        "",
        "> **Note:** Only `strict_frozen_0p85mm_raw` governs project compliance. Post-OD-grind delta rows are diagnostic only (showing how much of `u_sleeve_out` is static assembly/interference expansion removed if the CFRP sleeve OD is final-ground after mounting onto the hub). Notice also that `1web_25p0mm` peaks at the **center web plane (`z=0`, `437.2 µm` → `62.6%`)** rather than the free end (`379.7 µm` → `55.9%` in Table 1), whereas 2/3/4-web peak directly at the **end webs (`z=±75 mm`, `441.6–443.2 µm` → `63.1–63.3%`)**.",
        "",
        "| Config | Case | Net Gap (mm) | `u_growth` used (µm) | `g_running,min` (mm) | Closure (%) | `< 35%`? |",
        "|---|---|---:|---:|---:|---:|---|",
    ]
    for cid, ags in results["airgap_sensitivity"].items():
        for row in ags["cases"]:
            lines.append(
                f"| `{cid}` | `{row['case']}` | {row['net_static_clearance_m']*1e3:.2f} | "
                f"{row['rotor_growth_used_m']*1e6:.1f} | {row['g_running_min_m']*1e3:.3f} | "
                f"{row['dynamic_closure_pct_of_net_gap']:.1f}% | `{row['passes_closure_35pct']}` |"
            )

    lines += [
        "",
        "---",
        "",
        "## Analysis 5 — Shrink-Fit (Combined Torque + Bending) & Manufacturing Feasibility",
        "",
        "| Config | Seat Case | `L_fit` (mm) | `p_cold / p_hot` (MPa) | `p_edge,min / max` (MPa) | Slip SF | Edge Gap? | Fretting? | Yield SF (sh/hub) |",
        "|---|---|---:|---:|---:|---:|---|---|---:|",
    ]
    for cid in ("1web_25p0mm", "4web_6p25mm", "4web_6p25mm_55um", "4web_6p25mm_60um", "2web_12p5mm", "2web_12p5mm_55um", "3web_8p33mm"):
        sf = by_id[cid]["shrink_fit"]
        for sname, sdict in (
            ("total", sf["total_seat"]),
            ("1-web eq", sf["single_end_web_equal_share"]),
            ("1-web 1.25×", sf["single_end_web_uneven_1p25x"]),
        ):
            lines.append(
                f"| `{cid}` | {sname} | {sdict['fit_length_m']*1e3:.2f} | "
                f"{sdict['p_cold_pa']/1e6:.1f} / {sdict['p_hot_pa']/1e6:.1f} | "
                f"{sdict['p_edge_min_pa']/1e6:.1f} / {sdict['p_edge_max_pa']/1e6:.1f} | "
                f"**{sdict['slip_sf_combined']:.3f}** | `{sdict['edge_gapping']}` | `{sdict['fretting_risk_flagged']}` | "
                f"{sdict['inner_yield_sf']:.2f} / {sdict['outer_yield_sf']:.2f} |"
            )

    lines += [
        "",
        "### Stepped-Seat & Asymmetric 4-Web Tweak Quantification",
        "",
        f"- **Asymmetric 4-web (`2 × 8.5 mm` outer + `2 × 4.0 mm` inner, total `25.0 mm`):** `Δm = {asym['delta_active_mass_kg']:+.4f} kg`, `K_θ = {asym['k_tilting_nm_rad']/1e6:.2f} MN·m/rad`, `N_cr,min = {asym['n_cr_min_rpm']:.0f} rpm` (`{asym['n_cr_min_margin_ratio']:.2f}×`), outer-web `L/D = {asym['end_web_l_over_d']:.3f}`, proportional end-web SF = `{asym['shrink_end_prop_sf']:.3f}`, `1.25×` uneven = `{asym['shrink_end_uneven_sf']:.3f}` *(requires `RadialMotorCadGeometry` schema extension if adopted)*.",
        f"- **Stepped 2-web (`48.0 / 48.2 mm` seats):** Active `Δm_hub = {step2['delta_active_mass_kg']*1e3:+.1f} g`, non-active `Δm_shaft = {step2['delta_shaft_non_active_mass_kg']*1e3:+.1f} g`, radial clearance over first seat = **`{step2['min_radial_clearance_over_previous_seat_mm']*1e3:.0f} µm`**.",
        f"- **Stepped 4-web (`48.0 / 48.2 / 48.4 / 48.6 mm` seats):** Active `Δm_hub = {step4['delta_active_mass_kg']*1e3:+.1f} g`, non-active `Δm_shaft = {step4['delta_shaft_non_active_mass_kg']*1e3:+.1f} g`, radial step = **`{step4['min_radial_clearance_over_previous_seat_mm']*1e3:.0f} µm`**.",
        "",
        "### Thermal Shrink-Fit Assembly & Manufacturing Assessment",
        "",
        "| Config | `δ_r` (µm) | Hub-Only Temp (°C) | LN2-Only Clear. (µm) | LN2 + 150°C Hub Clear. (µm) | LN2 + 180°C Hub Clear. (µm) | Single Web Mass (g) | Single `L/D` |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for cid in ("1web_25p0mm", "4web_6p25mm", "4web_6p25mm_55um", "2web_12p5mm", "2web_12p5mm_55um"):
        at = by_id[cid]["assembly_thermal"]
        lines.append(
            f"| `{cid}` | {at['radial_interference_m']*1e6:.0f} | {at['hub_only_temp_c']:.0f} | "
            f"{at['ln2_only_radial_clearance_m']*1e6:+.1f} | {at['ln2_plus_hub150_radial_clearance_m']*1e6:+.1f} | "
            f"{at['ln2_plus_hub180_radial_clearance_m']*1e6:+.1f} | {at['single_web_mass_kg']*1e3:.1f} | {at['seat_length_over_d_single']:.3f} |"
        )
    lines += [
        "",
        "- **Hub-only heating is impractical** (`432–480 °C` risks Ti-6Al-4V alpha-case oxidation, distortion, and hot-fixture alignment errors). **LN2 shaft immersion (`-196 °C`) + modest `150–180 °C` hub preheat** gives `+41` to `+54 µm` radial slip clearance.",
        "- **4-web vs. 2-web CNC & insertion feasibility:** Monolithic 4-web requires deep internal grooving/EDM of 3 narrow cavities (`35.4 mm` axial bay gap, `13.75 mm` radial pocket depth). Each `6.25 mm` web holds only **`38.8 J/K`** of thermal mass — during a `150 mm` axial push over an LN2-cold shaft, frost/conduction can lock web #1/#2 mid-stroke. **2 end webs** cut bore passes in half, double web thermal mass (`77.7 J/K`), double seat `L/D` (`0.260`), and naturally pair with a `48.0 / 48.2 mm` stepped shaft (or bolt-on/pinned end-cap hub).",
        "- **Anti-fretting recommendations:** Apply DLC/TiN/MoS₂ or Cu-Ni-In anti-fretting coating on the 17-4PH / Ti-6Al-4V seats (re-verify `µ` by torque-slip coupon test), add lead-in chamfers (`1.0 mm × 15°`) and stress-relief edge grooves (`1.5 mm`), and consider a **keyway or involute spline backup** if `µ < 0.12` cannot be ruled out.",
        "",
        f"![Multi-Metric Comparison Dashboard]({PLOT_SUMMARY_PATH.name})",
        "",
        "---",
        "",
        "## Governing Assumptions & `NOT_VERIFIED` Register",
        "",
        "### Key `AssumedProperty` Inputs",
        "",
        "| Parameter | Value | Unit | Basis / Impact |",
        "|---|---:|---|---|",
    ]
    for a in c4["assumptions"]:
        lines.append(f"| `{a['name']}` | `{a['value']}` | `{a['unit']}` | {a['reason']} |")
    lines += [
        "",
        "### `NOT_VERIFIED` Items (Require External Data / 3D FEA / Rig Testing)",
        "",
    ]
    for item in results["not_verified_register"]:
        lines.append(f"- **`{item['item']}`** — {item['needed']}")
    lines.append("")

    out_md.write_text("\n".join(lines), encoding="utf-8")


def run_study(project_root: Path | str | None = None) -> dict[str, Any]:
    root = Path(project_root).resolve() if project_root is not None else PROJECT_ROOT
    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand = json.loads((root / DEFAULT_CANDIDATE_PATH).read_text(encoding="utf-8"))
    audit63b = json.loads((root / DEFAULT_63B_JSON_PATH).read_text(encoding="utf-8"))
    mp3d = json.loads((root / DEFAULT_3D_MULTIPHYSICS_JSON_PATH).read_text(encoding="utf-8"))
    pkg_sum = json.loads((root / DEFAULT_DELIVERABLES_SUMMARY_PATH).read_text(encoding="utf-8"))

    r = _extract_geometry_radii(cfg, cand)
    l_stk = r["l_stk"]
    t_sc_pk = float(audit63b["sc_odes"]["worst_t_sc_pk_nm"])
    n_max = float(cfg.regulatory_envelope.max_operating_speed_rpm)
    n_os = n_max * float(cfg.regulatory_envelope.overspeed_factor)
    max_lf, max_rh = compute_hub_web_max_lighten_fraction(r["d_shaft"], 2.0 * r["r_ri"])

    # Baseline BOM anchor context (exact CAD solid volumes from design_package_summary.json)
    l_ew_per_turn_m, a_cu_slot_m2 = _compute_winding_refs(cfg, cand)
    detailed_non_active = _load_detailed_non_active_bom_items(root / DEFAULT_DETAILED_BOM_CSV_PATH)
    base_geom = _build_cad_for_spec(
        cfg,
        cand,
        CandidateSpec("1web_25p0mm", "Baseline 1-web (25 mm)", "baseline", 1, 0.025, None, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M),
        r["l_span_cand"],
    )
    base_ana = compute_geometry_volumes_m3(base_geom, k_cu_net=float(cand["k_cu_net"]))
    baseline_bom_ctx = {
        "baseline_cad_vols_m3": dict(pkg_sum["cad_manifest"]["cad_volumes_m3"]),
        "baseline_web_vol_m3": base_ana["rotor_hub_web"],
        "baseline_web_mass_kg": base_ana["rotor_hub_web"] * float(cfg.rotor_core_and_shaft.mass_density_kg_m3),
        "baseline_active_insul_nom_kg": float(pkg_sum["bom_and_mass"]["summary"]["active_plus_insulation_rss_kg"]["nom_kg"]),
        "peak_torque_nm": float(pkg_sum["em_summary"]["peak_torque_nm"]),
        "weighted_loss_kw": float(cand["losses_weighted_w"]["motor_total"]) / 1000.0,
        "detailed_non_active": detailed_non_active,
        "l_ew_per_turn_m": l_ew_per_turn_m,
        "a_cu_slot_m2": a_cu_slot_m2,
        "m_mag_kg": next(i["mass_nom_kg"] for i in pkg_sum["bom_and_mass"]["items"] if i["item_id"] == "BOM-03"),
    }

    # Exact Stage 6.3b shaft-hub shrink-fit parity check (incl. 20 C shaft-to-hub ΔT gradient)
    sf_63b_kw = build_shaft_hub_shrink_fit_kwargs(
        cfg,
        base_geom,
        radial_interference_m=HUB_WEB_RADIAL_INTERFERENCE_M,
        t_sc_pk_nm=t_sc_pk,
        shaft_cte_per_k=11.3e-6,
        shaft_poisson=0.27,
        hub_poisson=0.34,
        max_assembly_temp_c=350.0,
    )
    sf_63b_kw["t_inner_cold_c"] = float(cfg.regulatory_envelope.t_ambient_min_c)
    sf_63b_kw["t_outer_cold_c"] = float(cfg.regulatory_envelope.t_ambient_min_c)
    sf_63b_kw["t_inner_hot_c"] = float(cfg.permanent_magnet.t_magnet_max_c) - 20.0
    sf_63b_kw["t_outer_hot_c"] = float(cfg.permanent_magnet.t_magnet_max_c)
    sf_63b_ref = evaluate_shrink_fits(**sf_63b_kw)

    # CFRP sleeve 4-corner parity reference
    slv_4c = evaluate_cfrp_sleeve_4corner(
        **build_cfrp_sleeve_kwargs(
            cfg,
            r_hub_in_m=r["r_ri"],
            r_hub_out_m=r["r_hub_out"],
            r_mag_out_m=r["r_mag_out"],
            stack_length_m=l_stk,
            radial_interference_m=r["sleeve_interference"],
            t_sc_pk_nm=t_sc_pk,
            radial_thickness_m=r["t_sl"],
        )
    )

    specs: list[CandidateSpec] = [
        CandidateSpec("1web_25p0mm", "Baseline: 1 central web (25.0 mm)", "baseline", 1, 0.025, None, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "Frozen deliverables baseline"),
        CandidateSpec("4web_6p00mm", "4-web (4×6.00 mm)", "4web_sweep", 4, 0.0060, l_stk - 0.0060, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "2 end + 2 inner"),
        CandidateSpec("4web_6p25mm", "4-web Primary (4×6.25 mm)", "4web_primary", 4, 0.00625, l_stk - 0.00625, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "Mass-neutral primary candidate"),
        CandidateSpec("4web_6p50mm", "4-web (4×6.50 mm)", "4web_sweep", 4, 0.0065, l_stk - 0.0065, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "2 end + 2 inner"),
        CandidateSpec("4web_6p25mm_lightened", f"4-web (4×6.25 mm, lighten={max_lf:.3f})", "4web_sweep", 4, 0.00625, l_stk - 0.00625, max_lf, HUB_WEB_RADIAL_INTERFERENCE_M, "6 lightening holes; disrupts Lamé bore hoop"),
        CandidateSpec("2web_12p0mm", "2-web (2×12.0 mm)", "2web", 2, 0.0120, l_stk - 0.0120, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "2 end webs"),
        CandidateSpec("2web_12p5mm", "2-web (2×12.5 mm)", "2web", 2, 0.0125, l_stk - 0.0125, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "Mass-neutral 2 end webs"),
        CandidateSpec("3web_8p00mm", "3-web (3×8.00 mm)", "3web", 3, 0.0080, l_stk - 0.0080, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "2 end + 1 center"),
        CandidateSpec("3web_8p33mm", "3-web (3×8.33 mm)", "3web", 3, 0.025 / 3.0, l_stk - 0.025 / 3.0, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "Mass-neutral 3 webs"),
        CandidateSpec("3web_8p50mm", "3-web (3×8.50 mm)", "3web", 3, 0.0085, l_stk - 0.0085, 0.0, HUB_WEB_RADIAL_INTERFERENCE_M, "2 end + 1 center"),
        CandidateSpec("4web_6p25mm_55um", "4-web (4×6.25 mm, 55 µm fit)", "tweak", 4, 0.00625, l_stk - 0.00625, 0.0, 55.0e-6, "Raises uneven single-web SF >= 1.25"),
        CandidateSpec("4web_6p25mm_60um", "4-web (4×6.25 mm, 60 µm fit)", "tweak", 4, 0.00625, l_stk - 0.00625, 0.0, 60.0e-6, "Higher interference margin check"),
        CandidateSpec("2web_12p5mm_55um", "2-web (2×12.5 mm, 55 µm fit)", "tweak", 2, 0.0125, l_stk - 0.0125, 0.0, 55.0e-6, "Recommended tweak"),
    ]

    fine_ids = {"1web_25p0mm", "4web_6p25mm", "2web_12p5mm", "3web_8p33mm"}
    candidates_out: list[dict[str, Any]] = []
    for sp in specs:
        print(f"[Study] Evaluating {sp.id}...")
        candidates_out.append(
            _evaluate_candidate(cfg, cand, sp, t_sc_pk, baseline_bom_ctx, compute_fine_sweeps=(sp.id in fine_ids))
        )

    by_id = {c["id"]: c for c in candidates_out}

    # Axial mesh convergence check on 4web_6p25mm (n_elem = 80 vs 240)
    mag_cte = 0.5 * (float(cfg.permanent_magnet.cte_parallel_per_k) + float(cfg.permanent_magnet.cte_perp_per_k))
    ax80 = evaluate_hub_axial_growth_profile(
        r_shaft_in_m=r["r_sh_in"], r_shaft_out_m=r["r_sh_out"], r_hub_in_m=r["r_ri"], r_hub_out_m=r["r_hub_out"],
        r_mag_out_m=r["r_mag_out"], r_sleeve_out_m=r["r_ro"], stack_length_m=l_stk,
        radial_interference_m=r["sleeve_interference"], web_thickness_m=0.00625, web_count=4,
        web_axial_spacing_m=l_stk - 0.00625, t_cold_c=float(cfg.regulatory_envelope.t_ambient_min_c),
        t_hot_c=float(cfg.permanent_magnet.t_magnet_max_c), n_max_rpm=n_max, n_overspeed_rpm=n_os,
        hub_density_kg_m3=float(cfg.rotor_core_and_shaft.mass_density_kg_m3),
        hub_youngs_modulus_pa=float(cfg.rotor_core_and_shaft.youngs_modulus_pa),
        hub_poisson=HUB_POISSON_TI64, hub_cte_per_k=float(cfg.rotor_core_and_shaft.cte_per_k),
        mag_density_kg_m3=float(cfg.permanent_magnet.mass_density_kg_m3),
        mag_youngs_modulus_pa=float(cfg.permanent_magnet.youngs_modulus_pa), mag_poisson=0.24, mag_cte_per_k=mag_cte,
        sleeve_density_kg_m3=float(cfg.rotor_sleeve.mass_density_kg_m3),
        sleeve_e_hoop_pa=float(cfg.rotor_sleeve.youngs_modulus_hoop_pa),
        sleeve_e_radial_pa=float(cfg.rotor_sleeve.youngs_modulus_radial_pa),
        sleeve_nu_theta_r=SLEEVE_NU_THETA_R,
        sleeve_cte_hoop_per_k=float(cfg.rotor_sleeve.cte_hoop_per_k),
        sleeve_cte_radial_per_k=float(cfg.rotor_sleeve.cte_radial_per_k),
        shaft_density_kg_m3=float(cfg.rotor_core_and_shaft.shaft_mass_density_kg_m3),
        shaft_youngs_modulus_pa=float(cfg.rotor_core_and_shaft.shaft_youngs_modulus_pa),
        shaft_poisson=SHAFT_POISSON_17_4PH, shaft_cte_per_k=SHAFT_CTE_17_4PH_PER_K,
        shaft_hub_interference_m=HUB_WEB_RADIAL_INTERFERENCE_M, n_elem=80,
    )

    # 3D multiphysics_3d_fea.py cross-check
    xchk_rows: list[dict[str, Any]] = []
    for sp in (specs[0], specs[2], specs[6], specs[8]):
        geom = _build_cad_for_spec(cfg, cand, sp, r["l_span_cand"])
        m_b, jp_b, id_b, _ = _rotor_body_mass_and_inertia(cfg, cand, geom)
        web_kw, _, _ = build_hub_web_rotordynamics_kwargs(
            cfg, geom, rotor_body_mass_kg=m_b, rotor_polar_inertia_kg_m2=jp_b, rotor_transverse_inertia_kg_m2=id_b, bearing_span_m=r["l_span_cand"]
        )
        ws = evaluate_hub_web_stiffness(**web_kw)
        u48 = run_multiphysics_3d_flexible_web_crosscheck(
            cfg, cand, ws, geom.hub_web_z_centers_m, m_b, jp_b, id_b, bearing_span_m=r["l_span_cand"], stepped_shaft=False
        )
        s35 = run_multiphysics_3d_flexible_web_crosscheck(
            cfg, cand, ws, geom.hub_web_z_centers_m, m_b, jp_b, id_b, bearing_span_m=r["l_span_cand"], stepped_shaft=True
        )
        t_bw1 = float(by_id[sp.id]["rotordynamics_215mm"]["n_cr_trans_bw_rpm"])
        t_fw1 = float(by_id[sp.id]["rotordynamics_215mm"]["n_cr_trans_fw_rpm"])
        xchk_rows.append(
            {
                "id": sp.id,
                "u48_bw1_rpm": u48["n_cr1_bw_rpm"],
                "u48_fw1_rpm": u48["n_cr1_fw_rpm"],
                "s35_bw1_rpm": s35["n_cr1_bw_rpm"],
                "s35_fw1_rpm": s35["n_cr1_fw_rpm"],
                "timoshenko_bw1_rpm": t_bw1,
                "timoshenko_fw1_rpm": t_fw1,
                "diff_pct": 100.0 * (s35["n_cr1_bw_rpm"] - t_bw1) / t_bw1,
            }
        )

    # Tweaks: asymmetric 4-web & stepped seats
    asym_spec = CandidateSpec(
        "4web_asym_8p5_4p0mm", "Asymmetric 4-web (8.5/4.0/4.0/8.5 mm)", "tweak", 4, 0.00625, l_stk - 0.0085, 0.0,
        HUB_WEB_RADIAL_INTERFERENCE_M, custom_web_thicknesses_m=(0.0085, 0.0040, 0.0040, 0.0085)
    )
    asym_res = _evaluate_asymmetric_4web(cfg, cand, asym_spec, t_sc_pk, baseline_bom_ctx)
    step2_res = _evaluate_stepped_seat_tweak(
        cfg, cand,
        CandidateSpec("2web_stepped_48p0_48p2mm", "Stepped 2-web (48.0/48.2 mm)", "tweak", 2, 0.0125, l_stk - 0.0125, 0.0,
                      HUB_WEB_RADIAL_INTERFERENCE_M, custom_seat_diameters_m=(0.0480, 0.0482)),
        baseline_bom_ctx,
    )
    step4_res = _evaluate_stepped_seat_tweak(
        cfg, cand,
        CandidateSpec("4web_stepped_48p0_to_48p6mm", "Stepped 4-web (48.0–48.6 mm)", "tweak", 4, 0.00625, l_stk - 0.00625, 0.0,
                      HUB_WEB_RADIAL_INTERFERENCE_M, custom_seat_diameters_m=(0.0480, 0.0482, 0.0484, 0.0486)),
        baseline_bom_ctx,
    )

    airgap_sens = {
        cid: _evaluate_airgap_sensitivity(cfg, cand, next(s for s in specs if s.id == cid), by_id[cid]["axial_growth"]["full_z"])
        for cid in ("1web_25p0mm", "4web_6p25mm", "2web_12p5mm")
    }

    c0 = by_id["1web_25p0mm"]
    results: dict[str, Any] = {
        "project_name": cfg.project_metadata.project_name,
        "stage": "A_study_only",
        "t_sc_pk_cold_nm": t_sc_pk,
        "limits": {
            "n_max_rpm": n_max,
            "n_overspeed_rpm": n_os,
            "min_critical_speed_ratio": MIN_CRITICAL_SPEED_RATIO,
            "min_shrink_fit_sf": MIN_SHRINK_FIT_SF,
            "min_sleeve_sf": MIN_SLEEVE_SF,
            "min_running_gap_m": MIN_RUNNING_GAP_M,
            "max_dynamic_closure_pct": MAX_DYNAMIC_CLOSURE_PCT,
            "max_active_mass_kg": float(cfg.regulatory_envelope.max_active_mass_kg),
        },
        "baseline_parity": {
            "frozen_active_insul_nom_kg": baseline_bom_ctx["baseline_active_insul_nom_kg"],
            "study_active_insul_nom_kg": c0["mass_and_inertia"]["active_plus_insul_rss_nom_kg"],
            "mass_diff_kg": c0["mass_and_inertia"]["active_plus_insul_rss_nom_kg"] - baseline_bom_ctx["baseline_active_insul_nom_kg"],
            "sleeve_hoop_sf": slv_4c.hoop_safety_factor_achieved,
            "sleeve_p_contact_min_mpa": slv_4c.p_contact_min_pa / 1e6,
            "sleeve_p_hub_mag_min_mpa": slv_4c.p_hub_magnet_min_pa / 1e6,
            "sleeve_radial_compressive": slv_4c.sigma_radial_tensile_max_pa <= 1.0,
            "sf_63b_p_cold_mpa": sf_63b_ref.p_contact_cold_pa / 1e6,
            "sf_63b_p_hot_mpa": sf_63b_ref.p_contact_hot_pa / 1e6,
            "sf_63b_slip_torque_nm": sf_63b_ref.slip_torque_min_nm,
            "max_lighten_fraction": max_lf,
            "max_lighten_hole_radius_mm": max_rh * 1e3,
        },
        "axial_mesh_convergence": {
            "n80_belling_um": ax80.max_belling_delta_m * 1e6,
            "n240_belling_um": by_id["4web_6p25mm"]["axial_growth"]["max_belling_delta_m"] * 1e6,
            "n80_u_slv_um": ax80.max_u_sleeve_out_end_m * 1e6,
            "n240_u_slv_um": by_id["4web_6p25mm"]["axial_growth"]["max_u_sleeve_out_end_m"] * 1e6,
            "n80_bend_mpa": ax80.max_hub_axial_bend_stress_pa / 1e6,
            "n240_bend_mpa": by_id["4web_6p25mm"]["axial_growth"]["max_hub_axial_bend_stress_pa"] / 1e6,
        },
        "crosscheck_3d": {
            "original_lumped_ncr1_bw_rpm": float(mp3d["rotordynamics_3d_gyroscopic"]["n_cr1_bw_rpm"]),
            "rows": xchk_rows,
        },
        "candidates": candidates_out,
        "tweaks": {
            "asymmetric_4web": asym_res,
            "stepped_2web": step2_res,
            "stepped_4web": step4_res,
        },
        "airgap_sensitivity": airgap_sens,
        "not_verified_register": [
            {
                "item": "NOT_VERIFIED — Actual bearing radial stiffness k_b & damping vs. speed/preload",
                "needed": "Bearing vendor stiffness map (SKF 7007 CD/HCP4A preload curve) and housing bore elasticity.",
            },
            {
                "item": "NOT_VERIFIED — Measured Ti-6Al-4V / 17-4PH dry & coated shrink-fit µ_friction & fretting fatigue life",
                "needed": "Torque-slip coupon tests and fretting-fatigue S-N data at -20..200 °C across coating candidates.",
            },
            {
                "item": "NOT_VERIFIED — 3D cyclic-symmetry nonlinear contact FEA of hub-web fillets & lightening holes",
                "needed": "3D elastoplastic contact FEA (CalculiX/Ansys) to resolve fillet Kt, axial shear lag, and torque sharing.",
            },
            {
                "item": "NOT_VERIFIED — Measured as-built sleeve OD datum (post-grind vs. cure state) & spin-pit growth",
                "needed": "Manufacturing routing specifying final OD grind state + hot overspeed spin-pit radial growth measurement.",
            },
            {
                "item": "NOT_VERIFIED — True bearing span reconciliation (215 mm CAD/5.2b vs. 265 mm config/design_requirements.json)",
                "needed": "Principal-engineer sign-off updating config/design_requirements.json or detailed 3D CAD endbells.",
            },
            {
                "item": "NOT_VERIFIED — Magnet segment mass scatter, hub TIR, and shrink-fit cocking tolerances",
                "needed": "Production drawing GD&T callouts and incoming magnet lot mass inspection data.",
            },
        ],
    }

    out_dir = root / "docs" / "handoff"
    out_dir.mkdir(parents=True, exist_ok=True)
    _generate_plots(results, out_dir)
    (root / OUT_JSON_PATH).write_text(json.dumps(results, indent=2), encoding="utf-8")
    _write_markdown_report(results, root / OUT_MD_PATH)

    print(f"\n=== STAGE A 4-WEB STUDY COMPLETE ===")
    print(f"Report: {OUT_MD_PATH}")
    print(f"JSON:   {OUT_JSON_PATH}")
    print(f"Plots:  {PLOT_CAMPBELL_PATH.name}, {PLOT_UNBALANCE_PATH.name}, {PLOT_AXIAL_PATH.name}, {PLOT_SUMMARY_PATH.name}")
    return results


if __name__ == "__main__":
    run_study()
