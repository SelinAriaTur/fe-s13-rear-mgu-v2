"""Render the axial section and DXF preview PNGs in ``docs/deliverables/cad/png/``.

Reads the Stage 7 DXF files and ``docs/deliverables/design_package_summary.json``. The images in
``docs/deliverables/cad/render/`` come from other scripts: ``render_cad_2d.py`` (coloured 2D) and
``render_cad_tessellate.py`` + ``render_cad_blender.py`` (3D isometrics).

Run from repository root::

    MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u scripts/render_cad_pngs.py
"""

from __future__ import annotations

import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import json
import math
from pathlib import Path

import ezdxf
import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection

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
DXF_DIR = CAD_DIR / "dxf"
PNG_DIR = CAD_DIR / "png"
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
    web_label = ax.annotate(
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
        xytext=(0.0, 2.0),
        arrowprops=dict(
            arrowstyle="->",
            color="#2e7d32",
            lw=0.95,
            connectionstyle="arc3,rad=-0.10",
            patchA=web_label.get_bbox_patch(),  # start at the label border, not across its text
        ),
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


def main() -> None:
    PNG_DIR.mkdir(parents=True, exist_ok=True)

    print("[Render 2D] motor_axial_section_2d.png...")
    render_axial_section_2d(PNG_DIR / "motor_axial_section_2d.png")

    for name in ("stator_lamination_2d", "rotor_lamination_2d", "magnet_segment_2d", "motor_cross_section_2d"):
        print(f"[Render 2D] {name}.png...")
        render_dxf_preview_png(DXF_DIR / f"{name}.dxf", PNG_DIR / f"{name}.png")

    print("\n=== AXIAL SECTION AND DXF PREVIEWS REGENERATED SUCCESSFULLY ===")


if __name__ == "__main__":
    main()
