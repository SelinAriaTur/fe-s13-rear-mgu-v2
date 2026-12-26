"""Deterministic 2D DXF/Axial and 3D STEP Isometric CAD PNG Renderer.

Reads directly from the freshly exported Stage 7 CAD artifacts under
``docs/deliverables/cad/{step,dxf}/`` and ``docs/deliverables/design_package_summary.json``
so every image is geometrically faithful to the frozen ``2 x 12.5 mm`` end-web design.

Run from repository root::

    MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u scripts/render_cad_pngs.py
"""

from __future__ import annotations

import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import json
import math
from pathlib import Path
from typing import Any

import ezdxf
import gmsh
import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from PIL import Image

from src.config_loader import load_design_requirements
from src.fea.mesh_generator import DEFAULT_CANDIDATE_PATH, DEFAULT_CONFIG_PATH
from src.postproc.build_stage7_deliverables import (
    BEARING_JOURNAL_DIAMETER_M,
    HUB_WEB_AXIAL_THICKNESS_M,
    HUB_WEB_COUNT,
    HUB_WEB_RADIAL_INTERFERENCE_M,
    SHAFT_CENTER_SPAN_M,
    build_frozen_cad_geometry,
)

PROJECT_ROOT = Path(__file__).resolve().parents[1]
CAD_DIR = PROJECT_ROOT / "docs" / "deliverables" / "cad"
STEP_DIR = CAD_DIR / "step"
DXF_DIR = CAD_DIR / "dxf"
PNG_DIR = CAD_DIR / "png"
RENDER_DIR = CAD_DIR / "render"
SUMMARY_JSON = PROJECT_ROOT / "docs" / "deliverables" / "design_package_summary.json"


# ---------------------------------------------------------------------------
# 1. 2D Axial R-Z Cutaway (motor_axial_section_2d.png)
# ---------------------------------------------------------------------------


def render_axial_section_2d(out_path: Path) -> None:
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    cand = json.loads((PROJECT_ROOT / DEFAULT_CANDIDATE_PATH).read_text(encoding="utf-8"))
    summary = json.loads(SUMMARY_JSON.read_text(encoding="utf-8"))
    geom = build_frozen_cad_geometry(cfg, cand)
    g = cand["geom"]

    l_stk = geom.active_stack_length_m * 1e3  # 150
    hl = 0.5 * l_stk
    l_ew = geom.end_winding_overhang_de_m * 1e3  # 35
    l_hs = geom.total_axial_envelope_m * 1e3  # 275
    hh = 0.5 * l_hs
    l_sh = geom.resolved_total_shaft_length_m * 1e3  # 315
    hsh = 0.5 * l_sh
    hc = 0.5 * SHAFT_CENTER_SPAN_M * 1e3  # 100

    r_sh_in = 0.5 * geom.shaft_inner_diameter_m * 1e3  # 11
    r_sh_out = 0.5 * geom.shaft_outer_diameter_m * 1e3  # 24
    r_j = 0.5 * BEARING_JOURNAL_DIAMETER_M * 1e3  # 17.5
    r_ri = 0.5 * geom.rotor_inner_diameter_m * 1e3  # 37.75
    r_hub_out = r_ri + float(g["rotor_hub_thickness_m"]) * 1e3  # 43.75
    r_mag_out = r_hub_out + geom.magnet_thickness_m * 1e3  # 56.75
    r_ro = 0.5 * geom.rotor_outer_diameter_m * 1e3  # 59.75
    r_si = 0.5 * geom.stator_inner_diameter_m * 1e3  # 61.0
    r_bs_in = r_si - geom.stator_bore_sleeve_thickness_m * 1e3  # 60.6
    r_so = 0.5 * geom.stator_outer_diameter_m * 1e3  # 93.0
    r_ho = 0.5 * geom.housing_outer_diameter_m * 1e3  # 103.0
    r_ew_in = r_si + (geom.tooth_tip_height_m + geom.slot_wedge_height_m) * 1e3
    r_ew_out = r_si + geom.slot_depth_m * 1e3

    tw_mm = HUB_WEB_AXIAL_THICKNESS_M * 1e3
    zcs_mm = [zc * 1e3 for zc in geom.hub_web_z_centers_m]
    sf_comb = float(summary["mechanical_summary"]["shrink_fit_combined_sf"])
    reg33_g_clear = (geom.airgap_mechanical_m - geom.stator_bore_sleeve_thickness_m) * 1e3

    fig, ax = plt.subplots(figsize=(11.2, 5.4), dpi=220)

    def _mirror_rect(z0: float, z1: float, r0: float, r1: float, fc: str, hatch: str = "", lw: float = 0.7, ec: str = "#1f2937", label: str | None = None) -> None:
        for idx, s in enumerate((1.0, -1.0)):
            r_lo = min(s * r0, s * r1)
            rect = mpatches.Rectangle(
                (z0, r_lo), z1 - z0, abs(r1 - r0),
                facecolor=fc, edgecolor=ec, linewidth=lw, hatch=hatch,
                label=(label if idx == 0 else None), zorder=3,
            )
            ax.add_patch(rect)

    _mirror_rect(-hh, hh, r_so, r_ho, "#9fb2c2", "//", label=f"Housing Envelope (OD {2*r_ho:.0f} mm)")
    _mirror_rect(-hl, hl, r_si, r_so, "#2a9d9f", "..", label=f"Stator Core ({2*r_si:.0f}/{2*r_so:.0f} mm)")
    _mirror_rect(-hl - l_ew, -hl, r_ew_in, r_ew_out, "#e9b93b", "xx", label=f"End-Windings ({l_ew:.0f} mm/side)")
    _mirror_rect(hl, hl + l_ew, r_ew_in, r_ew_out, "#e9b93b", "xx")
    _mirror_rect(-hl, hl, r_bs_in, r_si, "#e76f51", "", lw=0.4, label=f"Bore Sleeve ({geom.stator_bore_sleeve_thickness_m*1e3:.2f} mm)")
    _mirror_rect(-hl, hl, r_mag_out, r_ro, "#9c27b0", "", lw=0.6, label=f"CFRP Sleeve ({geom.sleeve_thickness_m*1e3:.1f} mm)")
    _mirror_rect(-hl, hl, r_hub_out, r_mag_out, "#d63b47", "", lw=0.6, label=f"Halbach Magnets ({geom.magnet_thickness_m*1e3:.1f} mm)")
    _mirror_rect(-hl, hl, r_ri, r_hub_out, "#43934d", "", lw=0.6, label=f"Rotor Hub (Ti-6Al-4V, ID {2*r_ri:.1f} mm)")

    web_lbl = f"End Hub Webs ({HUB_WEB_COUNT}×{tw_mm:.1f} mm, z=±{abs(zcs_mm[0]):.2f} mm)"
    for i, zc in enumerate(zcs_mm):
        _mirror_rect(
            zc - 0.5 * tw_mm, zc + 0.5 * tw_mm, r_sh_out, r_ri, "#6cc070", "\\\\", lw=0.8,
            label=(web_lbl if i == 0 else None),
        )

    # Stepped hollow shaft (48 mm center, 35 mm journals, 22 mm ID bore)
    _mirror_rect(-hc, hc, r_sh_in, r_sh_out, "#3489eb", "", lw=0.7, label=f"Hollow Shaft ({2*r_sh_out:.0f}/{2*r_j:.0f} mm OD, {2*r_sh_in:.0f} mm ID)")
    _mirror_rect(-hsh, -hc, r_sh_in, r_j, "#3489eb", "", lw=0.7)
    _mirror_rect(hc, hsh, r_sh_in, r_j, "#3489eb", "", lw=0.7)

    # 7007 hybrid ceramic bearings at |z| in [100.5, 114.5] mm, R in [17.5, 31.0] mm
    _mirror_rect(-114.5, -100.5, r_j, 31.0, "#e5e7eb", "++", lw=0.8, label="7007 Bearings (35/62×14 mm)")
    _mirror_rect(100.5, 114.5, r_j, 31.0, "#e5e7eb", "++", lw=0.8)

    # Centerline axes
    ax.axhline(0.0, color="#374151", ls="-.", lw=0.9, zorder=2)
    ax.axvline(0.0, color="#6b7280", ls=":", lw=0.8, zorder=2)

    # Callout annotations (clean, non-overlapping)
    web_txt = (
        f"{HUB_WEB_COUNT}× {tw_mm:.1f} mm Ti-6Al-4V end webs\n"
        f"(R={r_sh_out:.1f}→{r_ri:.2f} mm, {HUB_WEB_RADIAL_INTERFERENCE_M*1e6:.0f} µm fit)\n"
        f"SF_comb={sf_comb:.2f} | open central bay"
    )
    ax.annotate(
        web_txt,
        xy=(zcs_mm[1], 0.5 * (r_sh_out + r_ri)),
        xytext=(0.0, 2.0),
        ha="center",
        va="center",
        fontsize=6.8,
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#2e7d32", lw=0.85, alpha=0.96),
        arrowprops=dict(arrowstyle="->", color="#2e7d32", lw=0.95, connectionstyle="arc3,rad=0.10"),
        zorder=5,
    )
    ax.annotate(
        "",
        xy=(zcs_mm[0], 0.5 * (r_sh_out + r_ri)),
        xytext=(-28.0, 6.0),
        arrowprops=dict(arrowstyle="->", color="#2e7d32", lw=1.0, connectionstyle="arc3,rad=-0.12"),
        zorder=5,
    )
    ax.annotate(
        f"{2*r_j:.0f} mm stepped\nbearing journal",
        xy=(119.0, r_j),
        xytext=(124.0, 44.0),
        ha="center",
        va="center",
        fontsize=7.2,
        bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#1d4ed8", lw=0.85, alpha=0.95),
        arrowprops=dict(arrowstyle="->", color="#1d4ed8", lw=0.95),
        zorder=5,
    )

    ax.set_xlim(-168, 174)
    ax.set_ylim(-115, 115)
    ax.set_xlabel("Axial Position z (mm)", fontsize=10)
    ax.set_ylabel("Radial Position r (mm)", fontsize=10)
    ax.set_title(
        f"{cfg.project_metadata.project_name} — Axial Cross-Section (R-Z Cutaway) | "
        f"L_stk={l_stk:.0f} mm, L_tot={l_hs:.0f} mm, {HUB_WEB_COUNT}×{tw_mm:.1f} mm End Webs, "
        f"g_clear={reg33_g_clear:.2f} mm (REG-33 FAIL)",
        fontsize=10.5,
        fontweight="bold",
        pad=10,
    )
    ax.grid(True, alpha=0.22)
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5), fontsize=7.6, frameon=True)
    fig.tight_layout()
    fig.savefig(out_path, dpi=220, bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------------
# 2. 2D DXF Preview PNGs (stator, rotor, magnet, cross-section)
# ---------------------------------------------------------------------------


_DXF_LAYER_COLORS: dict[str, tuple[str, float]] = {
    "STATOR_LAM": ("#1f2937", 0.55),
    "WINDING_SLOT": ("#2563eb", 0.45),
    "ROTOR_CORE": ("#16a34a", 0.65),
    "HUB_WEB": ("#2563eb", 0.70),
    "MAGNETS": ("#dc2626", 0.70),
    "ROTOR_SLEEVE": ("#374151", 0.75),
    "BORE_SLEEVE": ("#ea580c", 0.65),
    "AIRGAP_REF": ("#06b6d4", 0.45),
    "SHAFT": ("#1d4ed8", 0.75),
    "HOUSING_ENV": ("#334155", 0.70),
    "CENTERLINES": ("#9ca3af", 0.45),
    "ANNOTATIONS": ("#111827", 0.80),
}


def render_dxf_preview_png(dxf_path: Path, out_path: Path) -> None:
    doc = ezdxf.readfile(str(dxf_path))
    msp = doc.modelspace()

    segs_by_layer: dict[str, list[list[tuple[float, float]]]] = {}
    texts: list[tuple[float, float, float, str]] = []
    xs: list[float] = []
    ys: list[float] = []

    def _add_seg(layer: str, p0: tuple[float, float], p1: tuple[float, float]) -> None:
        segs_by_layer.setdefault(layer, []).append([p0, p1])
        xs.extend([p0[0], p1[0]])
        ys.extend([p0[1], p1[1]])

    for e in msp:
        layer = e.dxf.layer
        et = e.dxftype()
        if et == "LINE":
            _add_seg(layer, (e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y))
        elif et == "CIRCLE":
            cx, cy, r = e.dxf.center.x, e.dxf.center.y, e.dxf.radius
            angs = np.linspace(0.0, 2.0 * math.pi, 181)
            pts = np.column_stack([cx + r * np.cos(angs), cy + r * np.sin(angs)])
            segs_by_layer.setdefault(layer, []).append(pts.tolist())
            xs.extend([cx - r, cx + r])
            ys.extend([cy - r, cy + r])
        elif et == "ARC":
            cx, cy, r = e.dxf.center.x, e.dxf.center.y, e.dxf.radius
            a0 = e.dxf.start_angle
            a1 = e.dxf.end_angle
            if a1 < a0:
                a1 += 360.0
            n = max(12, int(round((a1 - a0) / 2.0)))
            angs = np.radians(np.linspace(a0, a1, n))
            pts = np.column_stack([cx + r * np.cos(angs), cy + r * np.sin(angs)])
            segs_by_layer.setdefault(layer, []).append(pts.tolist())
            xs.extend(pts[:, 0].tolist())
            ys.extend(pts[:, 1].tolist())
        elif et in ("LWPOLYLINE", "POLYLINE"):
            raw = [(p[0], p[1]) for p in e.get_points("xy")] if et == "LWPOLYLINE" else [(v.dxf.location.x, v.dxf.location.y) for v in e.vertices]
            if e.is_closed and len(raw) > 1:
                raw.append(raw[0])
            if len(raw) > 1:
                segs_by_layer.setdefault(layer, []).append(raw)
                xs.extend([p[0] for p in raw])
                ys.extend([p[1] for p in raw])
        elif et == "TEXT":
            texts.append((e.dxf.insert.x, e.dxf.insert.y, e.dxf.height, e.dxf.text))

    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    span_x = max_x - min_x
    span_y = max_y - min_y
    pad_x = 0.08 * span_x
    pad_top = 0.08 * span_y
    pad_bot = 0.18 * span_y

    fig, ax = plt.subplots(figsize=(8.6, 5.2), dpi=300)
    fig.patch.set_facecolor("white")
    ax.set_facecolor("white")

    for layer, polys in segs_by_layer.items():
        col, lw = _DXF_LAYER_COLORS.get(layer, ("#111827", 0.55))
        ls = "-" if layer != "CENTERLINES" else "-"
        ax.add_collection(LineCollection(polys, colors=col, linewidths=lw, linestyles=ls))

    for tx, ty, _th, txt in texts:
        ax.text(
            0.5 * (min_x + max_x), min_y - 0.075 * span_y, txt,
            fontsize=8.2, color="#111827", ha="center", va="top", family="sans-serif",
        )

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(min_x - pad_x, max_x + pad_x)
    ax.set_ylim(min_y - pad_bot, max_y + pad_top)
    ax.axis("off")
    fig.savefig(out_path, dpi=300, bbox_inches="tight", pad_inches=0.08, facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------------------
# 3. 3D STEP Isometric Cutaway Rasterizer (Gmsh OCC + Vectorized Z-Buffer)
# ---------------------------------------------------------------------------


def _normalize(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return v / np.maximum(n, 1e-12)


def _camera_basis(eye: np.ndarray, target: np.ndarray, up: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    fwd = _normalize(target - eye)
    right = _normalize(np.cross(fwd, up))
    true_up = np.cross(right, fwd)
    return right, true_up, fwd


def _cut_wedge_tool(r_mm: float, z0_mm: float, z1_mm: float, a0_deg: float, a1_deg: float) -> tuple[int, int]:
    """Build a solid cylindrical sector wedge spanning [a0_deg, a1_deg] for OCC boolean cutaway."""
    pts = [(0.0, 0.0)]
    n = max(12, int(round(abs(a1_deg - a0_deg) / 6.0)))
    for a in np.linspace(math.radians(a0_deg), math.radians(a1_deg), n + 1):
        pts.append((r_mm * math.cos(a), r_mm * math.sin(a)))
    pt_tags = [gmsh.model.occ.addPoint(x, y, z0_mm) for x, y in pts]
    lines = [gmsh.model.occ.addLine(pt_tags[i], pt_tags[(i + 1) % len(pt_tags)]) for i in range(len(pt_tags))]
    loop = gmsh.model.occ.addCurveLoop(lines)
    face = gmsh.model.occ.addPlaneSurface([loop])
    ext = gmsh.model.occ.extrude([(2, face)], 0.0, 0.0, z1_mm - z0_mm)
    return next(dt for dt in ext if dt[0] == 3)


def _extract_part_mesh(
    vol_tags: list[tuple[int, int]],
    color_fn,
    shininess: float,
    specular: float,
    mesh_size_mm: float,
    crease_angle_deg: float = 28.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Extract triangles (N,3,3), per-tri normals (N,3), per-tri colors (N,3), material params, and crease edges (E,2,3)."""
    gmsh.model.occ.synchronize()
    surf_tags = set()
    for _, vt in vol_tags:
        b = gmsh.model.getBoundary([(3, vt)], oriented=False, recursive=False)
        for dim, st in b:
            if dim == 2:
                surf_tags.add(st)
    gmsh.option.setNumber("Mesh.MeshSizeMin", max(0.4, 0.35 * mesh_size_mm))
    gmsh.option.setNumber("Mesh.MeshSizeMax", mesh_size_mm)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 18)
    gmsh.option.setNumber("Mesh.Algorithm", 6)
    gmsh.model.mesh.generate(2)

    node_tags, node_coords, _ = gmsh.model.mesh.getNodes()
    coord_map = node_coords.reshape(-1, 3)
    tag_to_idx = {int(t): i for i, t in enumerate(node_tags)}

    tris_list: list[np.ndarray] = []
    cols_list: list[np.ndarray] = []
    for st in sorted(surf_tags):
        etypes, _, enodes = gmsh.model.mesh.getElements(2, st)
        for et, nds in zip(etypes, enodes):
            if et != 2 or len(nds) == 0:
                continue
            arr = np.array([tag_to_idx[int(t)] for t in nds], dtype=np.int32).reshape(-1, 3)
            tri_pts = coord_map[arr]
            tris_list.append(tri_pts)
            # Determine solid/face color from centroid
            c_xyz = tri_pts.mean(axis=(0, 1))
            rgb = np.array(color_fn(c_xyz), dtype=np.float32) / 255.0
            cols_list.append(np.repeat(rgb[None, :], len(tri_pts), axis=0))

    if not tris_list:
        empty = np.zeros((0, 3, 3), dtype=np.float32)
        return empty, np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32), np.array([shininess, specular], dtype=np.float32), np.zeros((0, 2, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32)

    tris = np.concatenate(tris_list, axis=0).astype(np.float32)
    cols = np.concatenate(cols_list, axis=0).astype(np.float32)
    # Use surface-level vertex normal for smooth cylindrical shading while keeping crease crispness
    nrms = _normalize(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])).astype(np.float32)

    # Extract CAD boundary curve segments as crisp outline edges (filtered by dihedral angle)
    edge_segs: list[np.ndarray] = []
    curve_tags = set()
    for st in surf_tags:
        b = gmsh.model.getBoundary([(2, st)], oriented=False, recursive=False)
        for dim, ct in b:
            if dim == 1:
                curve_tags.add(abs(ct))
    for ct in sorted(curve_tags):
        etypes, _, enodes = gmsh.model.mesh.getElements(1, ct)
        for et, nds in zip(etypes, enodes):
            if et != 1 or len(nds) == 0:
                continue
            arr = np.array([tag_to_idx[int(t)] for t in nds], dtype=np.int32).reshape(-1, 2)
            edge_segs.append(coord_map[arr])
    edges = np.concatenate(edge_segs, axis=0).astype(np.float32) if edge_segs else np.zeros((0, 2, 3), dtype=np.float32)
    del crease_angle_deg
    return tris, nrms, cols, np.array([shininess, specular], dtype=np.float32), edges, np.zeros((0, 3), dtype=np.float32)


def _load_step_part_mesh(
    step_path: Path,
    color_fn,
    *,
    shininess: float = 28.0,
    specular: float = 0.25,
    mesh_size_mm: float = 4.5,
    cut_wedge: tuple[float, float, float, float, float] | None = None,
    translate_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rotate_z_deg: float = 0.0,
    per_solid_color_fn=None,
) -> dict[str, Any]:
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("part")
    try:
        gmsh.model.occ.importShapes(str(step_path))
        gmsh.model.occ.synchronize()
        vols = gmsh.model.getEntities(3)
        if rotate_z_deg != 0.0:
            gmsh.model.occ.rotate(vols, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, math.radians(rotate_z_deg))
            gmsh.model.occ.synchronize()
            vols = gmsh.model.getEntities(3)
        if cut_wedge is not None:
            tool = _cut_wedge_tool(*cut_wedge)
            res, _ = gmsh.model.occ.cut(vols, [tool], removeObject=True, removeTool=True)
            gmsh.model.occ.synchronize()
            vols = [dt for dt in res if dt[0] == 3]
        if translate_xyz != (0.0, 0.0, 0.0):
            gmsh.model.occ.translate(vols, *translate_xyz)
            gmsh.model.occ.synchronize()

        # Assign per-solid color BEFORE meshing (great for Halbach pole coloring!)
        solid_colors: dict[int, tuple[int, int, int]] = {}
        surf_to_solid: dict[int, int] = {}
        for _, vt in vols:
            com = gmsh.model.occ.getCenterOfMass(3, vt)
            if per_solid_color_fn is not None:
                solid_colors[vt] = per_solid_color_fn(com)
            else:
                solid_colors[vt] = color_fn(com)
            for dim, st in gmsh.model.getBoundary([(3, vt)], oriented=False, recursive=False):
                if dim == 2:
                    surf_to_solid[abs(st)] = vt

        gmsh.option.setNumber("Mesh.MeshSizeMin", max(0.35, 0.35 * mesh_size_mm))
        gmsh.option.setNumber("Mesh.MeshSizeMax", mesh_size_mm)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 18)
        gmsh.option.setNumber("Mesh.Algorithm", 6)
        gmsh.model.mesh.generate(2)

        node_tags, node_coords, _ = gmsh.model.mesh.getNodes()
        coord_map = node_coords.reshape(-1, 3)
        tag_to_idx = {int(t): i for i, t in enumerate(node_tags)}

        tris_list, nrms_list, cols_list = [], [], []
        surf_edge_curves: set[int] = set()
        for st in sorted(surf_to_solid.keys()):
            vt = surf_to_solid[st]
            rgb = np.array(solid_colors[vt], dtype=np.float32) / 255.0
            # Collect face boundary curves for crease edges
            for dim, ct in gmsh.model.getBoundary([(2, st)], oriented=False, recursive=False):
                if dim == 1:
                    surf_edge_curves.add(abs(ct))
            etypes, _, enodes = gmsh.model.mesh.getElements(2, st)
            for et, nds in zip(etypes, enodes):
                if et != 2 or len(nds) == 0:
                    continue
                arr = np.array([tag_to_idx[int(t)] for t in nds], dtype=np.int32).reshape(-1, 3)
                tri_pts = coord_map[arr]
                fn = _normalize(np.cross(tri_pts[:, 1] - tri_pts[:, 0], tri_pts[:, 2] - tri_pts[:, 0]))
                # Smooth vertex normals per surface patch (preserves crisp CAD edges across faces!)
                unique_ids, inv = np.unique(arr.ravel(), return_inverse=True)
                vn = np.zeros((len(unique_ids), 3), dtype=np.float64)
                np.add.at(vn, inv, np.repeat(fn, 3, axis=0))
                vn = _normalize(vn).astype(np.float32)
                tri_vn = vn[inv].reshape(-1, 3, 3)
                tris_list.append(tri_pts.astype(np.float32))
                nrms_list.append(tri_vn)
                cols_list.append(np.repeat(rgb[None, :], len(tri_pts), axis=0))

        # Keep only sharp/boundary curves (skip smooth internal facet lines)
        edge_segs = []
        for ct in sorted(surf_edge_curves):
            etypes, _, enodes = gmsh.model.mesh.getElements(1, ct)
            for et, nds in zip(etypes, enodes):
                if et != 1 or len(nds) == 0:
                    continue
                arr = np.array([tag_to_idx[int(t)] for t in nds], dtype=np.int32).reshape(-1, 2)
                edge_segs.append(coord_map[arr].astype(np.float32))

        return {
            "tris": np.concatenate(tris_list, axis=0),
            "vnorms": np.concatenate(nrms_list, axis=0),
            "colors": np.concatenate(cols_list, axis=0),
            "shininess": shininess,
            "specular": specular,
            "edges": np.concatenate(edge_segs, axis=0) if edge_segs else np.zeros((0, 2, 3), dtype=np.float32),
        }
    finally:
        gmsh.finalize()


def _render_scene_orthographic(
    parts: list[dict[str, Any]],
    out_path: Path,
    *,
    eye_dir: tuple[float, float, float],
    up_vec: tuple[float, float, float] = (0.0, 0.0, 1.0),
    roll_deg: float = 0.0,
    width_px: int = 2400,
    height_px: int = 1650,
    supersample: int = 2,
    pad_frac: float = 0.06,
    edge_opacity: float = 0.72,
    draw_edges: bool = True,
) -> None:
    """Fast vectorized NumPy Z-buffered Phong/metallic orthographic renderer with crisp CAD outlines."""
    W = width_px * supersample
    H = height_px * supersample

    all_pts = np.concatenate([p["tris"].reshape(-1, 3) for p in parts], axis=0)
    center = 0.5 * (all_pts.min(axis=0) + all_pts.max(axis=0))
    eye_d = _normalize(np.array(eye_dir, dtype=np.float64))
    right, up, fwd = _camera_basis(eye_d, np.zeros(3), np.array(up_vec, dtype=np.float64))
    if roll_deg != 0.0:
        rr = math.radians(roll_deg)
        c_r, s_r = math.cos(rr), math.sin(rr)
        right, up = c_r * right + s_r * up, -s_r * right + c_r * up
    # view dir from scene toward camera is -fwd = eye_d
    view_dir = eye_d.astype(np.float32)

    # Project bounds to fit cleanly with padding
    rel = all_pts - center
    px_all = rel @ right
    py_all = rel @ up
    xmin, xmax = float(px_all.min()), float(px_all.max())
    ymin, ymax = float(py_all.min()), float(py_all.max())
    span_x = xmax - xmin
    span_y = ymax - ymin
    scale = min((W * (1.0 - 2.0 * pad_frac)) / span_x, (H * (1.0 - 2.0 * pad_frac)) / span_y)
    cx_w = 0.5 * (xmin + xmax)
    cy_w = 0.5 * (ymin + ymax)

    # Studio 3-point lighting in camera frame
    l1 = _normalize(0.55 * right + 0.72 * up + 0.75 * view_dir).astype(np.float32)  # key
    l2 = _normalize(-0.75 * right + 0.25 * up + 0.50 * view_dir).astype(np.float32)  # fill
    l3 = _normalize(0.10 * right - 0.55 * up + 0.35 * view_dir).astype(np.float32)  # rim/bounce
    h1 = _normalize(l1 + view_dir).astype(np.float32)

    img = np.ones((H, W, 3), dtype=np.float32)  # white studio background
    zbuf = np.full((H, W), -1e18, dtype=np.float32)

    for part in parts:
        tris = part["tris"] - center.astype(np.float32)
        vnorms = part["vnorms"]
        colors = part["colors"]
        shin = float(part["shininess"])
        spec_k = float(part["specular"])

        # Project vertices: x right, y up (image row flips y), z toward camera
        sx = (tris @ right.astype(np.float32) - cx_w) * scale + 0.5 * W
        sy = 0.5 * H - (tris @ up.astype(np.float32) - cy_w) * scale
        sz = tris @ view_dir  # larger = closer to camera

        # Flip normals facing away from camera (for two-sided safety on open shells)
        fn = _normalize(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]))
        flip = (fn @ view_dir) < 0.0
        vnorms_use = vnorms.copy()
        vnorms_use[flip] = -vnorms_use[flip]

        n_tri = len(tris)
        for i in range(n_tri):
            x0, x1, x2 = sx[i, 0], sx[i, 1], sx[i, 2]
            y0, y1, y2 = sy[i, 0], sy[i, 1], sy[i, 2]
            denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
            if abs(denom) < 1e-6:
                continue
            bx0 = max(0, int(math.floor(min(x0, x1, x2))))
            bx1 = min(W - 1, int(math.ceil(max(x0, x1, x2))))
            by0 = max(0, int(math.floor(min(y0, y1, y2))))
            by1 = min(H - 1, int(math.ceil(max(y0, y1, y2))))
            if bx1 < bx0 or by1 < by0:
                continue
            xs_grid = np.arange(bx0, bx1 + 1, dtype=np.float32) + 0.5
            ys_grid = np.arange(by0, by1 + 1, dtype=np.float32) + 0.5
            xx, yy = np.meshgrid(xs_grid, ys_grid)
            inv_d = 1.0 / denom
            w0 = ((y1 - y2) * (xx - x2) + (x2 - x1) * (yy - y2)) * inv_d
            w1 = ((y2 - y0) * (xx - x2) + (x0 - x2) * (yy - y2)) * inv_d
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
            if not np.any(inside):
                continue
            zz = w0 * sz[i, 0] + w1 * sz[i, 1] + w2 * sz[i, 2]
            zb_sub = zbuf[by0 : by1 + 1, bx0 : bx1 + 1]
            mask = inside & (zz > zb_sub)
            if not np.any(mask):
                continue
            zb_sub[mask] = zz[mask]
            # Interpolate normal
            wm0, wm1, wm2 = w0[mask], w1[mask], w2[mask]
            n_px = (
                wm0[:, None] * vnorms_use[i, 0]
                + wm1[:, None] * vnorms_use[i, 1]
                + wm2[:, None] * vnorms_use[i, 2]
            )
            n_px = _normalize(n_px)
            # Lighting: ambient + hemisphere + key + fill + specular
            nd1 = np.maximum(0.0, n_px @ l1)
            nd2 = np.maximum(0.0, n_px @ l2)
            nd3 = np.maximum(0.0, n_px @ l3)
            spec = np.power(np.maximum(0.0, n_px @ h1), shin) * spec_k
            hemi = 0.5 * (n_px[:, 1] + 1.0)
            amb = 0.24 + 0.14 * hemi
            diff = amb + 0.58 * nd1 + 0.24 * nd2 + 0.12 * nd3
            base = colors[i]
            shaded = np.clip(base[None, :] * diff[:, None] + spec[:, None] * np.array([1.0, 0.99, 0.97], dtype=np.float32), 0.0, 1.0)
            img[by0 : by1 + 1, bx0 : bx1 + 1][mask] = shaded

    # Crisp B-rep CAD edges (depth-tested slightly biased toward camera)
    if draw_edges:
        edge_col = np.array([0.10, 0.12, 0.15], dtype=np.float32)
        z_bias = 0.65  # mm bias in front of surface
        lw_px = max(1, supersample)
        for part in parts:
            edges = part["edges"]
            if len(edges) == 0:
                continue
            ep = edges - center.astype(np.float32)
            ex = (ep @ right.astype(np.float32) - cx_w) * scale + 0.5 * W
            ey = 0.5 * H - (ep @ up.astype(np.float32) - cy_w) * scale
            ez = ep @ view_dir
            for i in range(len(edges)):
                x0, y0, z0 = float(ex[i, 0]), float(ey[i, 0]), float(ez[i, 0])
                x1, y1, z1 = float(ex[i, 1]), float(ey[i, 1]), float(ez[i, 1])
                steps = int(max(abs(x1 - x0), abs(y1 - y0)))
                if steps <= 0:
                    continue
                t = np.linspace(0.0, 1.0, steps + 1, dtype=np.float32)
                xs_l = np.rint(x0 + (x1 - x0) * t).astype(np.int32)
                ys_l = np.rint(y0 + (y1 - y0) * t).astype(np.int32)
                zs_l = z0 + (z1 - z0) * t
                ok = (xs_l >= 0) & (xs_l < W) & (ys_l >= 0) & (ys_l < H)
                xs_l, ys_l, zs_l = xs_l[ok], ys_l[ok], zs_l[ok]
                vis = zs_l >= (zbuf[ys_l, xs_l] - z_bias)
                if not np.any(vis):
                    continue
                xv, yv = xs_l[vis], ys_l[vis]
                for dx in range(0, lw_px):
                    for dy in range(0, lw_px):
                        xx = np.clip(xv + dx, 0, W - 1)
                        yy = np.clip(yv + dy, 0, H - 1)
                        img[yy, xx] = (1.0 - edge_opacity) * img[yy, xx] + edge_opacity * edge_col

    pil_img = Image.fromarray(np.clip(img * 255.0, 0, 255).astype(np.uint8), mode="RGB")
    if supersample > 1:
        pil_img = pil_img.resize((width_px, height_px), resample=Image.Resampling.LANCZOS)
    pil_img.save(out_path, dpi=(300, 300))


def _halbach_pole_color(com_xyz: tuple[float, float, float]) -> tuple[int, int, int]:
    ang = math.degrees(math.atan2(com_xyz[1], com_xyz[0])) % 360.0
    # 8 poles (45 deg each): alternate red/blue matching reference renders
    pole_idx = int(ang // 45.0)
    return (214, 68, 60) if (pole_idx % 2 == 0) else (62, 118, 204)


def render_3d_isometrics() -> None:
    eye = (0.72, -0.82, 0.56)
    up = (0.0, 0.0, 1.0)
    # Roll -58 deg puts the motor Z-axis along the classic lower-left -> upper-right isometric diagonal.
    # Cutaway wedge spanning -105 deg to +15 deg faces the camera and exposes both axial ends & interior.
    cut_120 = (130.0, -140.0, 140.0, -105.0, 15.0)
    shaft_col = lambda _: (224, 229, 236)

    print("[Render 3D] rotor_section_isometric.png...")
    rs_parts = [
        _load_step_part_mesh(STEP_DIR / "rotor_shaft.step", shaft_col, shininess=56.0, specular=0.58, mesh_size_mm=3.5),
        _load_step_part_mesh(STEP_DIR / "rotor_core.step", lambda _: (132, 140, 150), shininess=26.0, specular=0.28, mesh_size_mm=3.2, cut_wedge=cut_120),
        _load_step_part_mesh(STEP_DIR / "rotor_magnets.step", _halbach_pole_color, per_solid_color_fn=_halbach_pole_color, shininess=18.0, specular=0.14, mesh_size_mm=3.2, cut_wedge=cut_120),
        _load_step_part_mesh(STEP_DIR / "rotor_sleeve.step", lambda _: (62, 66, 72), shininess=16.0, specular=0.12, mesh_size_mm=3.5, cut_wedge=cut_120),
    ]
    _render_scene_orthographic(rs_parts, RENDER_DIR / "rotor_section_isometric.png", eye_dir=eye, up_vec=up, roll_deg=58.0, width_px=2400, height_px=1650, supersample=2, pad_frac=0.04)

    print("[Render 3D] rotor_isometric.png...")
    cut_window = (65.0, -52.0, 52.0, -90.0, 0.0)
    ri_parts = [
        _load_step_part_mesh(STEP_DIR / "rotor_shaft.step", shaft_col, shininess=56.0, specular=0.58, mesh_size_mm=3.5),
        _load_step_part_mesh(STEP_DIR / "rotor_core.step", lambda _: (132, 140, 150), shininess=26.0, specular=0.28, mesh_size_mm=3.5),
        _load_step_part_mesh(STEP_DIR / "rotor_magnets.step", _halbach_pole_color, per_solid_color_fn=_halbach_pole_color, shininess=18.0, specular=0.14, mesh_size_mm=3.5),
        _load_step_part_mesh(STEP_DIR / "rotor_sleeve.step", lambda _: (62, 66, 72), shininess=16.0, specular=0.12, mesh_size_mm=3.5, cut_wedge=cut_window),
    ]
    _render_scene_orthographic(ri_parts, RENDER_DIR / "rotor_isometric.png", eye_dir=eye, up_vec=up, roll_deg=58.0, width_px=2400, height_px=1650, supersample=2, pad_frac=0.04)

    print("[Render 3D] motor_cutaway_isometric.png...")
    mc_parts = [
        _load_step_part_mesh(STEP_DIR / "rotor_shaft.step", shaft_col, shininess=56.0, specular=0.58, mesh_size_mm=4.0),
        _load_step_part_mesh(STEP_DIR / "rotor_core.step", lambda _: (132, 140, 150), shininess=26.0, specular=0.28, mesh_size_mm=3.8, cut_wedge=cut_120),
        _load_step_part_mesh(STEP_DIR / "rotor_magnets.step", _halbach_pole_color, per_solid_color_fn=_halbach_pole_color, shininess=18.0, specular=0.14, mesh_size_mm=4.0, cut_wedge=cut_120),
        _load_step_part_mesh(STEP_DIR / "rotor_sleeve.step", lambda _: (62, 66, 72), shininess=16.0, specular=0.12, mesh_size_mm=4.2, cut_wedge=cut_120),
        _load_step_part_mesh(STEP_DIR / "stator_core.step", lambda _: (168, 176, 184), shininess=24.0, specular=0.22, mesh_size_mm=4.8, cut_wedge=cut_120),
        _load_step_part_mesh(STEP_DIR / "winding_envelope.step", lambda _: (198, 114, 48), shininess=30.0, specular=0.30, mesh_size_mm=4.5, cut_wedge=cut_120),
        _load_step_part_mesh(STEP_DIR / "housing_envelope.step", lambda _: (116, 150, 186), shininess=26.0, specular=0.26, mesh_size_mm=5.2, cut_wedge=cut_120),
    ]
    _render_scene_orthographic(mc_parts, RENDER_DIR / "motor_cutaway_isometric.png", eye_dir=eye, up_vec=up, roll_deg=58.0, width_px=2400, height_px=1850, supersample=2, pad_frac=0.04)

    print("[Render 3D] motor_exploded_isometric.png...")
    me_parts = [
        _load_step_part_mesh(STEP_DIR / "rotor_shaft.step", shaft_col, shininess=56.0, specular=0.58, mesh_size_mm=4.2, translate_xyz=(0.0, 0.0, -250.0)),
        _load_step_part_mesh(STEP_DIR / "rotor_core.step", lambda _: (132, 140, 150), shininess=26.0, specular=0.28, mesh_size_mm=3.8, cut_wedge=cut_120, translate_xyz=(0.0, 0.0, -250.0)),
        _load_step_part_mesh(STEP_DIR / "rotor_magnets.step", _halbach_pole_color, per_solid_color_fn=_halbach_pole_color, shininess=18.0, specular=0.14, mesh_size_mm=4.2, translate_xyz=(0.0, 0.0, -45.0)),
        _load_step_part_mesh(STEP_DIR / "rotor_sleeve.step", lambda _: (62, 66, 72), shininess=16.0, specular=0.12, mesh_size_mm=4.5, translate_xyz=(0.0, 0.0, 125.0)),
        _load_step_part_mesh(STEP_DIR / "stator_core.step", lambda _: (168, 176, 184), shininess=24.0, specular=0.22, mesh_size_mm=5.5, translate_xyz=(0.0, 0.0, 325.0)),
        _load_step_part_mesh(STEP_DIR / "winding_envelope.step", lambda _: (198, 114, 48), shininess=30.0, specular=0.30, mesh_size_mm=5.0, translate_xyz=(0.0, 0.0, 325.0)),
        _load_step_part_mesh(STEP_DIR / "housing_envelope.step", lambda _: (116, 150, 186), shininess=26.0, specular=0.26, mesh_size_mm=5.8, translate_xyz=(0.0, 0.0, 565.0)),
    ]
    _render_scene_orthographic(me_parts, RENDER_DIR / "motor_exploded_isometric.png", eye_dir=(0.76, -0.78, 0.50), up_vec=up, roll_deg=58.0, width_px=2600, height_px=1560, supersample=2, pad_frac=0.04)


def main() -> None:
    PNG_DIR.mkdir(parents=True, exist_ok=True)
    RENDER_DIR.mkdir(parents=True, exist_ok=True)

    print("[Render 2D] motor_axial_section_2d.png...")
    render_axial_section_2d(PNG_DIR / "motor_axial_section_2d.png")

    for name in ("stator_lamination_2d", "rotor_lamination_2d", "magnet_segment_2d", "motor_cross_section_2d"):
        print(f"[Render 2D] {name}.png...")
        render_dxf_preview_png(DXF_DIR / f"{name}.dxf", PNG_DIR / f"{name}.png")

    render_3d_isometrics()
    print("\n=== ALL CAD PNGS REGENERATED SUCCESSFULLY ===")


if __name__ == "__main__":
    main()
