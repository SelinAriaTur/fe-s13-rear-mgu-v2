"""Render coloured 2D CAD cross-sections with FEA-matched Halbach magnetisation arrows.

Magnet block colours and arrow directions are read directly from the frozen CAD model
(``build_motor_2d_profiles(build_frozen_cad_geometry(...))``) — never hardcoded.

Palette (shared across 2D and 3D renders):
  - Outward radial: #D8453C (white arrow)
  - Inward radial:  #3B78C2 (white arrow)
  - Tangential:     #C8BFA8 (dark #15181C arrow)

Usage::

    MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python scripts/render_cad_2d.py docs/deliverables/cad/render
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import ezdxf
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Wedge

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.cad.geometry_model import (
    _angle_diff_mod360_deg,
    _magnet_loop_center_angle_deg,
    build_motor_2d_profiles,
)
from src.config_loader import load_design_requirements
from src.fea.mesh_generator import DEFAULT_CANDIDATE_PATH, DEFAULT_CONFIG_PATH
from src.postproc.build_stage7_deliverables import build_frozen_cad_geometry

DXF_DIR = PROJECT_ROOT / "docs" / "deliverables" / "cad" / "dxf"

COLORS = {
    "HOUSING_ENV": "#7FA0C2",
    "STATOR_LAM": "#BCC2C9",
    "CU": "#D9793A",
    "OPEN": "#EEF0F2",
    "BORE_SLEEVE": "#2FA39A",
    "ROTOR_SLEEVE": "#33373D",
    "OUTWARD": "#D8453C",
    "INWARD": "#3B78C2",
    "TANGENTIAL": "#C8BFA8",
    "ROTOR_CORE": "#8C959E",
    "SHAFT": "#D3D7DB",
    "HUB_WEB": "#A7AFB7",
}
EDGE = "#15181C"


def _classify_direction(m_rel_deg: float) -> str:
    mag_rel = abs(m_rel_deg)
    if mag_rel < 45.0:
        return "OUTWARD"
    if abs(mag_rel - 180.0) < 45.0:
        return "INWARD"
    return "TANGENTIAL"


def _load_cad_magnet_blocks() -> list[dict[str, float | str]]:
    cfg = load_design_requirements(PROJECT_ROOT / DEFAULT_CONFIG_PATH)
    cand = json_load(PROJECT_ROOT / DEFAULT_CANDIDATE_PATH)
    geom = build_frozen_cad_geometry(cfg, cand)
    profiles = build_motor_2d_profiles(geom)
    blocks: list[dict[str, float | str]] = []
    for lp in profiles.magnet_loops:
        if lp.magnetization_angle_rad is None:
            raise ValueError(f"CAD magnet loop {lp.label} missing magnetization_angle_rad.")
        c_deg = _magnet_loop_center_angle_deg(lp)
        m_glob_deg = math.degrees(lp.magnetization_angle_rad)
        m_rel_deg = _angle_diff_mod360_deg(m_glob_deg, c_deg)
        blocks.append(
            {
                "label": lp.label,
                "theta_center_deg": c_deg,
                "m_global_rad": lp.magnetization_angle_rad,
                "m_rel_deg": m_rel_deg,
                "category": _classify_direction(m_rel_deg),
            }
        )
    return blocks


def json_load(path: Path) -> dict:
    import json

    return json.loads(path.read_text(encoding="utf-8"))


def _match_block(poly_xy: np.ndarray, cad_blocks: list[dict[str, float | str]]) -> dict[str, float | str]:
    center = poly_xy.mean(axis=0)
    ang_deg = math.degrees(math.atan2(float(center[1]), float(center[0]))) % 360.0
    best = min(
        cad_blocks,
        key=lambda b: abs(_angle_diff_mod360_deg(float(b["theta_center_deg"]), ang_deg)),
    )
    if abs(_angle_diff_mod360_deg(float(best["theta_center_deg"]), ang_deg)) > 1.0:
        raise ValueError(f"No CAD magnet block within 1 deg of DXF polygon center {ang_deg:.2f} deg.")
    return best


def _clip_polygon_to_box(poly: np.ndarray, xmin: float, xmax: float, ymin: float, ymax: float) -> np.ndarray:
    """Sutherland-Hodgman clip of a 2D polygon to an axis-aligned rectangle."""

    def _clip_edge(pts: list[tuple[float, float]], inside_fn, intersect_fn) -> list[tuple[float, float]]:
        if not pts:
            return []
        out: list[tuple[float, float]] = []
        s = pts[-1]
        for e in pts:
            if inside_fn(e):
                if not inside_fn(s):
                    out.append(intersect_fn(s, e))
                out.append(e)
            elif inside_fn(s):
                out.append(intersect_fn(s, e))
            s = e
        return out

    def _ix_x(x_val: float):
        def _fn(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
            t = (x_val - a[0]) / (b[0] - a[0]) if abs(b[0] - a[0]) > 1e-12 else 0.0
            return (x_val, a[1] + t * (b[1] - a[1]))

        return _fn

    def _ix_y(y_val: float):
        def _fn(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
            t = (y_val - a[1]) / (b[1] - a[1]) if abs(b[1] - a[1]) > 1e-12 else 0.0
            return (a[0] + t * (b[0] - a[0]), y_val)

        return _fn

    pts = [(float(x), float(y)) for x, y in poly]
    pts = _clip_edge(pts, lambda p: p[0] >= xmin, _ix_x(xmin))
    pts = _clip_edge(pts, lambda p: p[0] <= xmax, _ix_x(xmax))
    pts = _clip_edge(pts, lambda p: p[1] >= ymin, _ix_y(ymin))
    pts = _clip_edge(pts, lambda p: p[1] <= ymax, _ix_y(ymax))
    return np.array(pts, dtype=float) if pts else np.empty((0, 2), dtype=float)


def _poly_centroid(poly: np.ndarray) -> tuple[float, float]:
    """Area-weighted centroid of a closed 2D polygon (falls back to mean vertex)."""
    if len(poly) < 3:
        m = poly.mean(axis=0)
        return float(m[0]), float(m[1])
    x = poly[:, 0]
    y = poly[:, 1]
    x_next = np.roll(x, -1)
    y_next = np.roll(y, -1)
    cross = x * y_next - x_next * y
    area2 = float(np.sum(cross))
    if abs(area2) < 1e-9:
        m = poly.mean(axis=0)
        return float(m[0]), float(m[1])
    cx = float(np.sum((x + x_next) * cross) / (3.0 * area2))
    cy = float(np.sum((y + y_next) * cross) / (3.0 * area2))
    return cx, cy


def _max_centered_arrow_len(
    cx: float, cy: float, ang_rad: float, poly: np.ndarray, pad: float
) -> float:
    """Largest arrow length centered at (cx, cy) staying at least ``pad`` inside polygon edges."""
    ux, uy = math.cos(ang_rad), math.sin(ang_rad)
    min_half = float("inf")
    n = len(poly)
    for i in range(n):
        ax, ay = float(poly[i, 0]), float(poly[i, 1])
        bx, by = float(poly[(i + 1) % n, 0]), float(poly[(i + 1) % n, 1])
        ex, ey = bx - ax, by - ay
        det = ux * ey - uy * ex
        if abs(det) < 1e-10:
            continue
        dx, dy = ax - cx, ay - cy
        t = (dx * ey - dy * ex) / det
        s = (dx * uy - dy * ux) / det
        if -1e-6 <= s <= 1.0 + 1e-6:
            min_half = min(min_half, max(0.0, abs(t) - pad))
    if not math.isfinite(min_half):
        return 0.0
    return 2.0 * min_half


def _draw_mag_arrow(
    ax: plt.Axes,
    cx: float,
    cy: float,
    ang_rad: float,
    length: float,
    color: str,
    lw: float,
    mutation_scale: float,
    zorder: float,
) -> None:
    dx = 0.5 * length * math.cos(ang_rad)
    dy = 0.5 * length * math.sin(ang_rad)
    patch = FancyArrowPatch(
        (cx - dx, cy - dy),
        (cx + dx, cy + dy),
        arrowstyle="-|>",
        mutation_scale=mutation_scale,
        linewidth=lw,
        color=color,
        shrinkA=0.0,
        shrinkB=0.0,
        capstyle="round",
        joinstyle="round",
        zorder=zorder,
    )
    ax.add_patch(patch)


def load_dxf(name: str) -> dict:
    msp = ezdxf.readfile(str(DXF_DIR / f"{name}.dxf")).modelspace()
    g: dict = {}
    for e in msp:
        t = e.dxftype()
        if t == "CIRCLE":
            g.setdefault(e.dxf.layer, {}).setdefault("r", []).append(e.dxf.radius)
        elif t in ("LINE", "ARC"):
            p = [e.dxf.start, e.dxf.end] if t == "LINE" else list(e.flattening(0.002))
            g.setdefault(e.dxf.layer, {}).setdefault("c", []).append(np.array([(q.x, q.y) for q in p]))
    return g


def loops(curves: list[np.ndarray], k: int) -> list[np.ndarray]:
    """Assemble consecutive groups of ``k`` curves into verified closed loops."""
    out: list[np.ndarray] = []
    for i in range(0, len(curves), k):
        grp = list(curves[i : i + k])
        p = grp.pop(0)
        while grp:
            for j, c in enumerate(grp):
                if np.hypot(*(c[0] - p[-1])) < 1e-3:
                    break
                if np.hypot(*(c[-1] - p[-1])) < 1e-3:
                    c = c[::-1]
                    break
            else:
                raise SystemExit("open loop")
            p = np.r_[p, c[1:]]
            grp.pop(j)
        assert np.hypot(*(p[0] - p[-1])) < 1e-3, "open loop"
        out.append(p)
    return out


def make_fig(xl: tuple[float, float], yl: tuple[float, float], px: int = 3600):
    w, h = xl[1] - xl[0], yl[1] - yl[0]
    w_in = px / 300.0 * min(1.0, w / h)
    f = plt.figure(figsize=(w_in, w_in * h / w))
    a = f.add_axes([0, 0, 1, 1])
    a.set_xlim(xl)
    a.set_ylim(yl)
    a.axis("off")
    return f, a


def main() -> int:
    outdir = Path(sys.argv[1]) if len(sys.argv) > 1 else (PROJECT_ROOT / "docs" / "deliverables" / "cad" / "render")
    outdir.mkdir(parents=True, exist_ok=True)

    cad_blocks = _load_cad_magnet_blocks()
    z = [0]

    def ring(a: plt.Axes, rs: list[float], c: str, lw: float) -> None:
        z[0] += 1
        ro, ri = max(rs), (min(rs) if len(rs) > 1 else 0.0)
        patch = (
            Wedge((0, 0), ro, 0, 360, width=ro - ri, fc=c, ec="none", zorder=z[0])
            if ri
            else Circle((0, 0), ro, fc=c, ec="none", zorder=z[0])
        )
        a.add_patch(patch)
        if lw:
            for r in rs:
                a.add_patch(Circle((0, 0), r, fill=False, ec=EDGE, lw=lw, zorder=z[0] + 0.5))

    def poly(a: plt.Axes, p: np.ndarray, c: str, lw: float = 0.0) -> None:
        z[0] += 1
        a.add_patch(Polygon(p, fc=c, ec=EDGE if lw else "none", lw=lw, joinstyle="round", zorder=z[0]))

    def stator(a: plt.Axes, g: dict, lw: float, filled: bool) -> None:
        ro = g["STATOR_LAM"]["r"][0]
        ri = min(np.hypot(*c[0]) for c in g["STATOR_LAM"]["c"])
        slots = loops(g["WINDING_SLOT"]["c"], 8)
        assert len(slots) == 48
        ring(a, [ro], COLORS["STATOR_LAM"], lw)
        for s in slots:
            poly(a, s, COLORS["OPEN"] if filled else "white")
            if filled:
                q = s[:-1]
                r = np.hypot(*q.T)
                q = q[r > np.sort(r)[3] + 1e-6]
                assert len(q) == 4
                poly(a, q, COLORS["CU"], lw * 0.8)
        ring(a, [ri], "white", 0.0)
        z[0] += 1
        a.add_collection(LineCollection(g["STATOR_LAM"]["c"], colors=EDGE, lw=lw, zorder=z[0], capstyle="round"))

    def core(a: plt.Axes, g: dict, lw: float) -> None:
        ring(a, g["HUB_WEB"]["r"], COLORS["HUB_WEB"], 0.0)
        ring(a, g["ROTOR_CORE"]["r"], COLORS["ROTOR_CORE"], lw)
        ring(a, g["SHAFT"]["r"], COLORS["SHAFT"], lw)

    def rotor(
        a: plt.Axes,
        g: dict,
        lw: float,
        *,
        arrow_len: float,
        arrow_lw: float,
        arrow_ms: float,
        view_box: tuple[float, float, float, float] | None = None,
    ) -> None:
        ring(a, g["ROTOR_SLEEVE"]["r"], COLORS["ROTOR_SLEEVE"], lw)
        mags = loops(g["MAGNETS"]["c"], 4)
        assert len(mags) == 16
        for p in mags:
            blk = _match_block(p, cad_blocks)
            cat = str(blk["category"])
            poly(a, p, COLORS[cat], lw)
            # Determine arrow center: clip to viewport when rendering zoomed detail so partial blocks stay visible.
            p_raw = p[:-1]
            if view_box is not None:
                xmin, xmax, ymin, ymax = view_box
                clipped = _clip_polygon_to_box(p_raw, xmin + 1.0, xmax - 1.0, ymin + 1.0, ymax - 1.0)
                if len(clipped) < 3:
                    continue
                cx, cy = _poly_centroid(clipped)
                fit_len = _max_centered_arrow_len(cx, cy, float(blk["m_global_rad"]), clipped, pad=1.2)
                local_len = min(arrow_len, fit_len)
                if local_len < 1.5:
                    continue
            else:
                cx, cy = _poly_centroid(p_raw)
                local_len = arrow_len
            arr_col = "#FFFFFF" if cat in ("OUTWARD", "INWARD") else EDGE
            _draw_mag_arrow(
                a,
                cx,
                cy,
                float(blk["m_global_rad"]),
                length=local_len,
                color=arr_col,
                lw=arrow_lw,
                mutation_scale=arrow_ms,
                zorder=z[0] + 0.8,
            )
        core(a, g, lw)

    def motor(
        a: plt.Axes,
        g: dict,
        lw: float,
        *,
        arrow_len: float,
        arrow_lw: float,
        arrow_ms: float,
        view_box: tuple[float, float, float, float] | None = None,
    ) -> None:
        ring(a, g["HOUSING_ENV"]["r"], COLORS["HOUSING_ENV"], lw)
        stator(a, g, lw, True)
        ri = min(np.hypot(*c[0]) for c in g["STATOR_LAM"]["c"])
        ring(a, [ri, g["BORE_SLEEVE"]["r"][0]], COLORS["BORE_SLEEVE"], 0.0)
        ring(a, g["BORE_SLEEVE"]["r"], "white", lw * 0.6)
        rotor(a, g, lw, arrow_len=arrow_len, arrow_lw=arrow_lw, arrow_ms=arrow_ms, view_box=view_box)

    def save(f: plt.Figure, name: str) -> None:
        f.savefig(str(outdir / f"{name}.png"), dpi=300, facecolor="white")
        plt.close(f)
        print(name, flush=True)

    x = load_dxf("motor_cross_section_2d")
    mg = load_dxf("magnet_segment_2d")
    st = load_dxf("stator_lamination_2d")
    ro = load_dxf("rotor_lamination_2d")
    sq = lambda r: ((-r * 1.05, r * 1.05), (-r * 1.05, r * 1.05))

    # 1. Full motor 2D coloured cross-section (3600 x 3600)
    f, a = make_fig(*sq(103.0))
    motor(a, x, 1.2, arrow_len=7.6, arrow_lw=2.8, arrow_ms=20.0)
    save(f, "motor_cross_section_2d_coloured")

    # 2. Motor pole detail 2D coloured (3600 x 2982); tall enough for full-length arrows in both cut-off blocks
    pole_box = (36.0, 106.0, -29.0, 29.0)
    f, a = make_fig((pole_box[0], pole_box[1]), (pole_box[2], pole_box[3]))
    motor(a, x, 2.2, arrow_len=7.2, arrow_lw=6.0, arrow_ms=44.0, view_box=pole_box)
    save(f, "motor_pole_detail_2d_coloured")

    # 3. Rotor 2D coloured cross-section (3600 x 3600)
    f, a = make_fig(*sq(59.75))
    rotor(a, x, 1.6, arrow_len=7.6, arrow_lw=4.8, arrow_ms=34.0)
    save(f, "rotor_cross_section_2d_coloured")

    # 4. Magnet pole segment 2D coloured (3600 x 1685), rotated +90 deg CCW to sit arch-up
    f, a = make_fig((-23.5, 23.5), (37.5, 59.5))
    up = lambda p: np.c_[-p[:, 1], p[:, 0]]
    for p in loops(mg["MAGNETS"]["c"], 4):
        blk = _match_block(p, cad_blocks)
        cat = str(blk["category"])
        p_up = up(p)
        poly(a, p_up, COLORS[cat], 3.0)
        cx, cy = _poly_centroid(p_up[:-1])
        ang_up = float(blk["m_global_rad"]) + 0.5 * math.pi
        arr_col = "#FFFFFF" if cat in ("OUTWARD", "INWARD") else EDGE
        _draw_mag_arrow(
            a,
            cx,
            cy,
            ang_up,
            length=6.4,
            color=arr_col,
            lw=9.0,
            mutation_scale=68.0,
            zorder=z[0] + 0.8,
        )
    save(f, "magnet_segment_2d_coloured")

    # 5. Stator and rotor lamination 2D coloured (3600 x 3600 each)
    f, a = make_fig(*sq(93.0))
    stator(a, st, 1.6, False)
    save(f, "stator_lamination_2d_coloured")
    f, a = make_fig(*sq(43.75))
    core(a, ro, 1.8)
    save(f, "rotor_lamination_2d_coloured")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
