"""Reusable 2D CAD image renderer reading DXF geometry + canonical CAD magnet directions.

Produces 7 publication-quality PNGs on a white background:
1. ``motor_cross_section_2d_coloured.png``
2. ``motor_pole_detail_2d_coloured.png``
3. ``rotor_cross_section_2d_coloured.png``
4. ``magnet_segment_2d_coloured.png``
5. ``stator_lamination_2d_coloured.png``
6. ``rotor_lamination_2d_coloured.png``
7. ``motor_axial_section_2d.png``

Uses ``ezdxf`` when installed and falls back automatically to a pure-Python DXF
``ENTITIES`` parser supporting both R12 (AC1009) and R2010 (AC1024) files.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Literal, Mapping, Sequence

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle, Wedge

from src.cad.geometry_model import (
    CadMagnetBlock,
    RadialMotorCadGeometry,
    angle_diff_mod360_deg,
    extract_cad_magnet_blocks,
)
from src.cad.render_common import (
    COLOR_EDGE,
    PART_COLORS,
    arrow_color_for_hex,
    magnet_color_from_relative_angle_deg,
    match_magnet_block_for_point,
)

IMAGE_NAMES_2D: tuple[str, ...] = (
    "motor_cross_section_2d_coloured",
    "motor_pole_detail_2d_coloured",
    "rotor_cross_section_2d_coloured",
    "magnet_segment_2d_coloured",
    "stator_lamination_2d_coloured",
    "rotor_lamination_2d_coloured",
    "motor_axial_section_2d",
)

RENDER_PRESETS_2D: dict[str, dict[str, int]] = {
    "draft": {"px": 1200, "dpi": 150},
    "final": {"px": 3600, "dpi": 300},
}


def _flatten_arc(
    cx: float,
    cy: float,
    r: float,
    start_deg: float,
    end_deg: float,
    max_sag_mm: float = 0.01,
) -> np.ndarray:
    span = (end_deg - start_deg) % 360.0
    if span == 0.0:
        span = 360.0
    if r > max_sag_mm and r > 0.0:
        step_rad = 2.0 * math.acos(max(-1.0, min(1.0, 1.0 - max_sag_mm / r)))
        n_seg = max(8, min(360, int(math.ceil(math.radians(span) / max(step_rad, 1e-4)))))
    else:
        n_seg = 24
    angs = np.radians(np.linspace(start_deg, start_deg + span, n_seg + 1))
    return np.column_stack([cx + r * np.cos(angs), cy + r * np.sin(angs)])


def load_dxf_layers(dxf_path: Path) -> dict[str, dict[str, list]]:
    """Read ``CIRCLE``, ``LINE``, and ``ARC`` entities grouped by layer from a DXF file."""
    if not dxf_path.is_file():
        raise FileNotFoundError(f"DXF file not found: {dxf_path}")
    try:
        import ezdxf  # type: ignore[import-untyped]

        msp = ezdxf.readfile(str(dxf_path)).modelspace()
        layers: dict[str, dict[str, list]] = {}
        for ent in msp:
            etype = ent.dxftype()
            lname = str(ent.dxf.layer)
            if etype == "CIRCLE":
                layers.setdefault(lname, {}).setdefault("r", []).append(float(ent.dxf.radius))
            elif etype == "LINE":
                p0 = ent.dxf.start
                p1 = ent.dxf.end
                layers.setdefault(lname, {}).setdefault("c", []).append(
                    np.array([[float(p0.x), float(p0.y)], [float(p1.x), float(p1.y)]], dtype=float)
                )
            elif etype == "ARC":
                pts = list(ent.flattening(0.01))
                layers.setdefault(lname, {}).setdefault("c", []).append(
                    np.array([(float(q.x), float(q.y)) for q in pts], dtype=float)
                )
        return layers
    except ImportError:
        return _load_dxf_layers_pure_python(dxf_path)


def _load_dxf_layers_pure_python(dxf_path: Path) -> dict[str, dict[str, list]]:
    lines = [ln.strip() for ln in dxf_path.read_text(encoding="utf-8", errors="ignore").splitlines()]
    layers: dict[str, dict[str, list]] = {}
    in_entities = False
    current_type: str | None = None
    ent_layer = "0"
    vals: dict[str, float] = {}

    def _flush() -> None:
        if current_type == "CIRCLE" and "40" in vals:
            layers.setdefault(ent_layer, {}).setdefault("r", []).append(vals["40"])
        elif current_type == "LINE" and {"10", "20", "11", "21"}.issubset(vals):
            layers.setdefault(ent_layer, {}).setdefault("c", []).append(
                np.array([[vals["10"], vals["20"]], [vals["11"], vals["21"]]], dtype=float)
            )
        elif current_type == "ARC" and {"10", "20", "40", "50", "51"}.issubset(vals):
            layers.setdefault(ent_layer, {}).setdefault("c", []).append(
                _flatten_arc(vals["10"], vals["20"], vals["40"], vals["50"], vals["51"])
            )

    i = 0
    while i + 1 < len(lines):
        code, val = lines[i], lines[i + 1]
        i += 2
        if code == "2" and val == "ENTITIES":
            in_entities = True
            continue
        if in_entities and code == "0" and val == "ENDSEC":
            _flush()
            break
        if not in_entities:
            continue
        if code == "0":
            _flush()
            current_type = val
            ent_layer = "0"
            vals = {}
        elif code == "8":
            ent_layer = val
        elif code in ("10", "20", "11", "21", "40", "50", "51"):
            try:
                vals[code] = float(val)
            except ValueError:
                pass
    return layers


def assemble_closed_loops(curves: Sequence[np.ndarray], segs_per_loop: int, tol: float = 5e-3) -> list[np.ndarray]:
    """Assemble consecutive groups of ``segs_per_loop`` curves into closed 2D polygon loops."""
    if not curves:
        return []
    if len(curves) % segs_per_loop != 0:
        raise ValueError(
            f"Expected curve count divisible by {segs_per_loop}, got {len(curves)}."
        )
    out: list[np.ndarray] = []
    for i in range(0, len(curves), segs_per_loop):
        grp = [np.asarray(c, dtype=float) for c in curves[i : i + segs_per_loop]]
        poly = grp.pop(0)
        while grp:
            matched_idx: int | None = None
            matched_curve: np.ndarray | None = None
            for j, c in enumerate(grp):
                if float(np.hypot(*(c[0] - poly[-1]))) < tol:
                    matched_idx, matched_curve = j, c
                    break
                if float(np.hypot(*(c[-1] - poly[-1]))) < tol:
                    matched_idx, matched_curve = j, c[::-1]
                    break
            if matched_idx is None or matched_curve is None:
                raise ValueError(f"Open curve loop detected at segment group {i // segs_per_loop}.")
            poly = np.vstack([poly, matched_curve[1:]])
            grp.pop(matched_idx)
        if float(np.hypot(*(poly[0] - poly[-1]))) >= tol:
            raise ValueError(f"Loop {i // segs_per_loop} did not close within tol={tol} mm.")
        out.append(poly)
    return out


def _poly_centroid(poly: np.ndarray) -> tuple[float, float]:
    if len(poly) < 3:
        m = poly.mean(axis=0)
        return float(m[0]), float(m[1])
    x, y = poly[:, 0], poly[:, 1]
    xn, yn = np.roll(x, -1), np.roll(y, -1)
    cross = x * yn - xn * y
    area2 = float(np.sum(cross))
    if abs(area2) < 1e-9:
        m = poly.mean(axis=0)
        return float(m[0]), float(m[1])
    return (
        float(np.sum((x + xn) * cross) / (3.0 * area2)),
        float(np.sum((y + yn) * cross) / (3.0 * area2)),
    )


def _clip_polygon_to_box(
    poly: np.ndarray, xmin: float, xmax: float, ymin: float, ymax: float
) -> np.ndarray:
    def _clip_edge(pts: list[tuple[float, float]], inside_fn, intersect_fn):
        if not pts:
            return []
        res: list[tuple[float, float]] = []
        s = pts[-1]
        for e in pts:
            if inside_fn(e):
                if not inside_fn(s):
                    res.append(intersect_fn(s, e))
                res.append(e)
            elif inside_fn(s):
                res.append(intersect_fn(s, e))
            s = e
        return res

    def _ix_x(xv: float):
        def _fn(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
            t = (xv - a[0]) / (b[0] - a[0]) if abs(b[0] - a[0]) > 1e-12 else 0.0
            return (xv, a[1] + t * (b[1] - a[1]))

        return _fn

    def _ix_y(yv: float):
        def _fn(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
            t = (yv - a[1]) / (b[1] - a[1]) if abs(b[1] - a[1]) > 1e-12 else 0.0
            return (a[0] + t * (b[0] - a[0]), yv)

        return _fn

    pts = [(float(x), float(y)) for x, y in poly]
    pts = _clip_edge(pts, lambda p: p[0] >= xmin, _ix_x(xmin))
    pts = _clip_edge(pts, lambda p: p[0] <= xmax, _ix_x(xmax))
    pts = _clip_edge(pts, lambda p: p[1] >= ymin, _ix_y(ymin))
    pts = _clip_edge(pts, lambda p: p[1] <= ymax, _ix_y(ymax))
    return np.array(pts, dtype=float) if pts else np.empty((0, 2), dtype=float)


def _max_centered_arrow_len(
    cx: float, cy: float, ang_rad: float, poly: np.ndarray, pad: float
) -> float:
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
    ax,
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
    ax.add_patch(
        FancyArrowPatch(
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
    )


def _make_fig(xl: tuple[float, float], yl: tuple[float, float], px: int, dpi: int):
    w, h = xl[1] - xl[0], yl[1] - yl[0]
    w_in = (px / dpi) * min(1.0, w / max(h, 1e-9))
    fig = Figure(figsize=(w_in, w_in * h / max(w, 1e-9)), dpi=dpi, facecolor="white")
    FigureCanvasAgg(fig)
    ax = fig.add_axes((0.0, 0.0, 1.0, 1.0))
    ax.set_xlim(xl)
    ax.set_ylim(yl)
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")
    return fig, ax


def _save_fig(fig: Figure, path: Path, dpi: int) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(path), dpi=dpi, facecolor="white")
    return path


def _segments_intersect_rect(
    p0: tuple[float, float],
    p1: tuple[float, float],
    rect: tuple[float, float, float, float],
    shrink: float = 1e-6,
) -> bool:
    """Liang-Barsky check whether segment ``p0 -> p1`` crosses the interior of ``rect``."""
    xmin, ymin, xmax, ymax = rect[0] + shrink, rect[1] + shrink, rect[2] - shrink, rect[3] - shrink
    if xmin >= xmax or ymin >= ymax:
        return False
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, p0[0] - xmin), (dx, xmax - p0[0]), (-dy, p0[1] - ymin), (dy, ymax - p0[1])):
        if abs(p) < 1e-12:
            if q < 0.0:
                return False
        else:
            r = q / p
            if p < 0.0:
                if r > t1:
                    return False
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return False
                if r < t1:
                    t1 = r
    return t0 < t1


def check_label_and_leader_overlaps(
    label_boxes: Sequence[tuple[float, float, float, float]],
    leader_segments: Sequence[tuple[tuple[float, float], tuple[float, float]]],
) -> list[str]:
    """Return human-readable overlap errors if label boxes overlap or leaders cross text."""
    issues: list[str] = []
    for i in range(len(label_boxes)):
        ax0, ay0, ax1, ay1 = label_boxes[i]
        for j in range(i + 1, len(label_boxes)):
            bx0, by0, bx1, by1 = label_boxes[j]
            if ax0 < bx1 and bx0 < ax1 and ay0 < by1 and by0 < ay1:
                issues.append(f"Label boxes {i} and {j} overlap.")
    for l_idx, (p0, p1) in enumerate(leader_segments):
        for b_idx, box in enumerate(label_boxes):
            if _segments_intersect_rect(p0, p1, box):
                issues.append(f"Leader segment {l_idx} crosses interior of label box {b_idx}.")
    return issues


def _compute_pole_detail_view_box(
    geom: RadialMotorCadGeometry,
    mags_mm: Sequence[np.ndarray],
    cad_blocks: Sequence[CadMagnetBlock],
    arrow_len_mm: float,
    *,
    pad_mm: float = 0.8,
) -> tuple[float, float, float, float]:
    """Derive zoomed pole-detail view box, widening vertically if a cut-off magnet cannot fit a full arrow."""
    pole_pitch_rad = math.pi / geom.pole_pairs
    r_inner = (
        0.5 * geom.rotor_core_inner_diameter_m * 1000.0
        if geom.flux_direction == "radial_inner_rotor"
        else 0.5 * geom.stator_inner_diameter_m * 1000.0
    )
    r_outer = 0.5 * geom.housing_outer_diameter_m * 1000.0
    # Target one full pole centered on +x (with small margin into adjacent blocks).
    half_angle = min(0.75 * pole_pitch_rad, math.radians(48.0))
    xmin = max(0.0, r_inner * math.cos(half_angle) - 4.0)
    xmax = r_outer * 1.03
    half_y = max(r_outer * math.sin(half_angle), 0.35 * (xmax - xmin))
    max_half_y = 0.85 * (xmax - xmin)

    for _ in range(8):
        ymin, ymax = -half_y, half_y
        all_fit = True
        for poly in mags_mm:
            p_raw = poly[:-1] if len(poly) > 1 and np.allclose(poly[0], poly[-1]) else poly
            cx_raw, cy_raw = _poly_centroid(p_raw)
            blk = match_magnet_block_for_point(cx_raw, cy_raw, 0.0, cad_blocks, geom, skew_deg_override=0.0)
            clipped = _clip_polygon_to_box(p_raw, xmin + 0.5, xmax - 0.5, ymin + 0.5, ymax - 0.5)
            if len(clipped) < 3:
                continue
            # Ignore tiny corner slivers from distant blocks outside the pole window.
            span_y = float(clipped[:, 1].max() - clipped[:, 1].min())
            raw_span_y = max(float(p_raw[:, 1].max() - p_raw[:, 1].min()), 1e-6)
            if span_y < 0.35 * raw_span_y:
                continue
            cx, cy = _poly_centroid(clipped)
            fit_len = _max_centered_arrow_len(
                cx, cy, math.radians(blk.m_global_angle_deg), clipped, pad=pad_mm
            )
            if fit_len < arrow_len_mm:
                all_fit = False
                break
        if all_fit or half_y >= max_half_y:
            return (xmin, xmax, -min(half_y, max_half_y), min(half_y, max_half_y))
        half_y = min(half_y * 1.15, max_half_y)
    return (xmin, xmax, -half_y, half_y)


def _draw_2d_cross_sections(
    geom: RadialMotorCadGeometry,
    dxf_dir: Path,
    out_dir: Path,
    *,
    px: int,
    dpi: int,
) -> tuple[list[Path], float]:
    cad_blocks = extract_cad_magnet_blocks(geom)
    z_order = [0]

    def _ring(ax, rs: Sequence[float], color: str, lw: float) -> None:
        if not rs:
            return
        z_order[0] += 1
        ro = max(rs)
        ri = min(rs) if len(rs) > 1 else 0.0
        patch = (
            Wedge((0.0, 0.0), ro, 0.0, 360.0, width=ro - ri, fc=color, ec="none", zorder=z_order[0])
            if ri > 1e-6
            else Circle((0.0, 0.0), ro, fc=color, ec="none", zorder=z_order[0])
        )
        ax.add_patch(patch)
        if lw > 0.0:
            for r in rs:
                ax.add_patch(Circle((0.0, 0.0), r, fill=False, ec=COLOR_EDGE, lw=lw, zorder=z_order[0] + 0.5))

    def _poly(ax, pts: np.ndarray, color: str, lw: float = 0.0) -> None:
        z_order[0] += 1
        ax.add_patch(
            Polygon(pts, fc=color, ec=(COLOR_EDGE if lw > 0.0 else "none"), lw=lw, joinstyle="round", zorder=z_order[0])
        )

    def _draw_stator(ax, dxf_layers: dict, lw: float, filled_slots: bool) -> None:
        stat_layer = dxf_layers["STATOR_LAM"]
        slot_curves = dxf_layers["WINDING_SLOT"]["c"]
        slots = assemble_closed_loops(slot_curves, 8)
        assert len(slots) == geom.num_slots

        if geom.flux_direction == "radial_inner_rotor":
            ro = max(stat_layer["r"])
            ri = min(float(np.hypot(*c[0])) for c in stat_layer["c"])
            _ring(ax, [ro], PART_COLORS["stator"], lw)
            for s in slots:
                _poly(ax, s, PART_COLORS["slot_open"] if filled_slots else "white")
                if filled_slots:
                    q = s[:-1]
                    rr = np.hypot(q[:, 0], q[:, 1])
                    cu_q = q[rr > np.sort(rr)[3] + 1e-6]
                    if len(cu_q) >= 3:
                        _poly(ax, cu_q, PART_COLORS["copper"], lw * 0.8)
            _ring(ax, [ri], "white", 0.0)
        else:
            ri = min(stat_layer["r"])
            ro = max(float(np.hypot(*c[0])) for c in stat_layer["c"])
            _ring(ax, [ro, ri], PART_COLORS["stator"], lw)
            for s in slots:
                _poly(ax, s, PART_COLORS["slot_open"] if filled_slots else "white")
                if filled_slots:
                    q = s[:-1]
                    rr = np.hypot(q[:, 0], q[:, 1])
                    cu_q = q[rr < np.sort(rr)[3] - 1e-6]
                    if len(cu_q) >= 3:
                        _poly(ax, cu_q, PART_COLORS["copper"], lw * 0.8)
            _ring(ax, [ri], "white", 0.0)
        z_order[0] += 1
        ax.add_collection(
            LineCollection(stat_layer["c"], colors=COLOR_EDGE, lw=lw, zorder=z_order[0], capstyle="round")
        )

    def _draw_core_and_shaft(ax, dxf_layers: dict, lw: float) -> None:
        if "HUB_WEB" in dxf_layers and dxf_layers["HUB_WEB"].get("r"):
            _ring(ax, dxf_layers["HUB_WEB"]["r"], PART_COLORS["hub_web"], lw * 0.6)
        elif geom.has_hub_web:
            _ring(
                ax,
                [0.5 * geom.shaft_outer_diameter_m * 1000.0, 0.5 * geom.rotor_inner_diameter_m * 1000.0],
                PART_COLORS["hub_web"],
                lw * 0.6,
            )
        if "ROTOR_CORE" in dxf_layers and dxf_layers["ROTOR_CORE"].get("r"):
            _ring(ax, dxf_layers["ROTOR_CORE"]["r"], PART_COLORS["core"], lw)
        if "SHAFT" in dxf_layers and dxf_layers["SHAFT"].get("r"):
            _ring(ax, dxf_layers["SHAFT"]["r"], PART_COLORS["shaft"], lw)
        if geom.shaft_inner_diameter_m > 0.0:
            _ring(ax, [0.5 * geom.shaft_inner_diameter_m * 1000.0], "white", lw * 0.8)

    def _draw_magnets(
        ax,
        mags: Sequence[np.ndarray],
        lw: float,
        *,
        arrow_len: float,
        arrow_lw: float,
        arrow_ms: float,
        view_box: tuple[float, float, float, float] | None = None,
    ) -> list[float]:
        drawn_arrow_lengths: list[float] = []
        for poly in mags:
            p_raw = poly[:-1] if len(poly) > 1 and np.allclose(poly[0], poly[-1]) else poly
            cx_raw, cy_raw = _poly_centroid(p_raw)
            blk = match_magnet_block_for_point(
                cx_raw, cy_raw, 0.0, cad_blocks, geom, skew_deg_override=0.0
            )
            fill_col = magnet_color_from_relative_angle_deg(blk.m_angle_from_radial_deg)
            _poly(ax, poly, fill_col, lw)
            if view_box is not None:
                xmin, xmax, ymin, ymax = view_box
                clipped = _clip_polygon_to_box(p_raw, xmin + 0.5, xmax - 0.5, ymin + 0.5, ymax - 0.5)
                if len(clipped) < 3:
                    continue
                span_y = float(clipped[:, 1].max() - clipped[:, 1].min())
                if span_y < 0.35 * max(float(p_raw[:, 1].max() - p_raw[:, 1].min()), 1e-6):
                    continue
                cx, cy = _poly_centroid(clipped)
                # Ensure drawn arrow fits inside the clipped block; never shorten silently.
                if (
                    _max_centered_arrow_len(
                        cx, cy, math.radians(blk.m_global_angle_deg), clipped, pad=0.4
                    )
                    < arrow_len
                ):
                    continue
            else:
                cx, cy = cx_raw, cy_raw
            _draw_mag_arrow(
                ax,
                cx,
                cy,
                math.radians(blk.m_global_angle_deg),
                length=arrow_len,
                color=arrow_color_for_hex(fill_col),
                lw=arrow_lw,
                mutation_scale=arrow_ms,
                zorder=z_order[0] + 0.8,
            )
            drawn_arrow_lengths.append(arrow_len)
        return drawn_arrow_lengths

    def _draw_rotor(
        ax,
        dxf_layers: dict,
        lw: float,
        *,
        arrow_len: float,
        arrow_lw: float,
        arrow_ms: float,
        view_box: tuple[float, float, float, float] | None = None,
    ) -> list[float]:
        is_ipm = geom.rotor_type.startswith("ipm_")
        mags = assemble_closed_loops(dxf_layers["MAGNETS"]["c"], 4)
        assert len(mags) == len(cad_blocks)
        if geom.flux_direction == "radial_inner_rotor":
            if not is_ipm and "ROTOR_SLEEVE" in dxf_layers and dxf_layers["ROTOR_SLEEVE"].get("r"):
                _ring(ax, dxf_layers["ROTOR_SLEEVE"]["r"], PART_COLORS["sleeve"], lw)
            if is_ipm:
                _draw_core_and_shaft(ax, dxf_layers, lw)
                lens = _draw_magnets(
                    ax, mags, lw, arrow_len=arrow_len, arrow_lw=arrow_lw, arrow_ms=arrow_ms, view_box=view_box
                )
            else:
                lens = _draw_magnets(
                    ax, mags, lw, arrow_len=arrow_len, arrow_lw=arrow_lw, arrow_ms=arrow_ms, view_box=view_box
                )
                _draw_core_and_shaft(ax, dxf_layers, lw)
        else:
            _draw_core_and_shaft(ax, dxf_layers, lw)
            lens = _draw_magnets(
                ax, mags, lw, arrow_len=arrow_len, arrow_lw=arrow_lw, arrow_ms=arrow_ms, view_box=view_box
            )
        return lens

    def _draw_motor(
        ax,
        dxf_layers: dict,
        lw: float,
        *,
        arrow_len: float,
        arrow_lw: float,
        arrow_ms: float,
        view_box: tuple[float, float, float, float] | None = None,
    ) -> list[float]:
        _ring(ax, dxf_layers["HOUSING_ENV"]["r"], PART_COLORS["housing"], lw)
        if geom.flux_direction == "radial_inner_rotor":
            _draw_stator(ax, dxf_layers, lw, True)
            if "BORE_SLEEVE" in dxf_layers and dxf_layers["BORE_SLEEVE"].get("r"):
                r_si = 0.5 * geom.stator_inner_diameter_m * 1000.0
                r_bs = dxf_layers["BORE_SLEEVE"]["r"][0]
                _ring(ax, [r_si, r_bs], PART_COLORS["bore_sleeve"], 0.0)
                _ring(ax, [r_bs], "white", lw * 0.6)
            return _draw_rotor(
                ax, dxf_layers, lw, arrow_len=arrow_len, arrow_lw=arrow_lw, arrow_ms=arrow_ms, view_box=view_box
            )
        # Outer rotor: draw rotor ring & magnets outside stator
        lens = _draw_rotor(
            ax, dxf_layers, lw, arrow_len=arrow_len, arrow_lw=arrow_lw, arrow_ms=arrow_ms, view_box=view_box
        )
        r_so = 0.5 * geom.stator_outer_diameter_m * 1000.0
        r_gap = r_so + (geom.stator_bore_sleeve_thickness_m * 1000.0)
        _ring(ax, [r_gap], "white", 0.0)
        if "BORE_SLEEVE" in dxf_layers and dxf_layers["BORE_SLEEVE"].get("r"):
            r_bs = dxf_layers["BORE_SLEEVE"]["r"][0]
            _ring(ax, [r_bs, r_so], PART_COLORS["bore_sleeve"], 0.0)
        _draw_stator(ax, dxf_layers, lw, True)
        if geom.shaft_outer_diameter_m > 0.0:
            _ring(ax, [0.5 * geom.shaft_outer_diameter_m * 1000.0], PART_COLORS["shaft"], lw)
        if geom.shaft_inner_diameter_m > 0.0:
            _ring(ax, [0.5 * geom.shaft_inner_diameter_m * 1000.0], "white", lw * 0.8)
        return lens

    x_dxf = load_dxf_layers(dxf_dir / "motor_cross_section_2d.dxf")
    mg_dxf = load_dxf_layers(dxf_dir / "magnet_segment_2d.dxf")
    st_dxf = load_dxf_layers(dxf_dir / "stator_lamination_2d.dxf")
    ro_dxf = load_dxf_layers(dxf_dir / "rotor_lamination_2d.dxf")

    r_hs = 0.5 * geom.housing_outer_diameter_m * 1000.0
    r_ro = 0.5 * geom.rotor_outer_diameter_m * 1000.0
    r_so = 0.5 * geom.stator_outer_diameter_m * 1000.0
    r_rc = 0.5 * geom.rotor_core_outer_diameter_m * 1000.0
    sq = lambda r: ((-r * 1.05, r * 1.05), (-r * 1.05, r * 1.05))
    arr_len_mm = max(geom.magnet_thickness_m * 1000.0 * 0.55, 1.5)
    scale_px = px / 3600.0
    written: list[Path] = []

    # 1. Full motor 2D coloured cross-section
    f, a = _make_fig(*sq(r_hs), px=px, dpi=dpi)
    _draw_motor(
        a, x_dxf, max(0.8, 1.2 * scale_px),
        arrow_len=arr_len_mm, arrow_lw=max(1.2, 2.8 * scale_px), arrow_ms=max(6.0, 20.0 * scale_px),
    )
    written.append(_save_fig(f, out_dir / "motor_cross_section_2d_coloured.png", dpi))

    # 2. Motor pole detail 2D coloured (uniform arrow length enforced; view widens if needed)
    mags_full = assemble_closed_loops(x_dxf["MAGNETS"]["c"], 4)
    pole_arr_len = max(geom.magnet_thickness_m * 1000.0 * 0.50, 1.4)
    pole_box = _compute_pole_detail_view_box(geom, mags_full, cad_blocks, pole_arr_len)
    f, a = _make_fig((pole_box[0], pole_box[1]), (pole_box[2], pole_box[3]), px=px, dpi=dpi)
    pole_lens = _draw_motor(
        a, x_dxf, max(1.0, 1.8 * scale_px),
        arrow_len=pole_arr_len, arrow_lw=max(1.8, 3.6 * scale_px), arrow_ms=max(8.0, 22.0 * scale_px),
        view_box=pole_box,
    )
    if pole_lens:
        assert max(pole_lens) - min(pole_lens) < 1e-9, "All pole-detail arrows must have identical length."
    written.append(_save_fig(f, out_dir / "motor_pole_detail_2d_coloured.png", dpi))

    # 3. Rotor 2D coloured cross-section
    f, a = _make_fig(*sq(r_ro), px=px, dpi=dpi)
    _draw_rotor(
        a, x_dxf, max(1.0, 1.6 * scale_px),
        arrow_len=arr_len_mm, arrow_lw=max(1.8, 4.6 * scale_px), arrow_ms=max(9.0, 32.0 * scale_px),
    )
    written.append(_save_fig(f, out_dir / "rotor_cross_section_2d_coloured.png", dpi))

    # 4. Magnet pole segment 2D coloured (rotated +90 deg CCW to sit arch-up, dynamic bbox)
    seg_mags = assemble_closed_loops(mg_dxf["MAGNETS"]["c"], 4)
    up = lambda p: np.column_stack([-p[:, 1], p[:, 0]])
    up_mags = [up(p) for p in seg_mags]
    all_up = np.vstack(up_mags)
    pad_m = max(geom.magnet_thickness_m * 1000.0 * 0.25, 2.0)
    xl_m = (float(all_up[:, 0].min()) - pad_m, float(all_up[:, 0].max()) + pad_m)
    yl_m = (float(all_up[:, 1].min()) - pad_m, float(all_up[:, 1].max()) + pad_m)
    seg_arr_len = max(geom.magnet_thickness_m * 1000.0 * 0.48, 1.4)
    f, a = _make_fig(xl_m, yl_m, px=px, dpi=dpi)
    for p_orig, p_up in zip(seg_mags, up_mags):
        p_raw = p_orig[:-1] if len(p_orig) > 1 and np.allclose(p_orig[0], p_orig[-1]) else p_orig
        cx0, cy0 = _poly_centroid(p_raw)
        blk = match_magnet_block_for_point(cx0, cy0, 0.0, cad_blocks, geom, skew_deg_override=0.0)
        fill_col = magnet_color_from_relative_angle_deg(blk.m_angle_from_radial_deg)
        _poly(a, p_up, fill_col, max(1.4, 3.0 * scale_px))
        cx, cy = _poly_centroid(p_up[:-1] if np.allclose(p_up[0], p_up[-1]) else p_up)
        _draw_mag_arrow(
            a, cx, cy, math.radians(blk.m_global_angle_deg) + 0.5 * math.pi,
            length=seg_arr_len, color=arrow_color_for_hex(fill_col),
            lw=max(2.5, 8.0 * scale_px), mutation_scale=max(14.0, 60.0 * scale_px),
            zorder=z_order[0] + 0.8,
        )
    written.append(_save_fig(f, out_dir / "magnet_segment_2d_coloured.png", dpi))

    # 5. Stator lamination 2D coloured
    f, a = _make_fig(*sq(r_so), px=px, dpi=dpi)
    _draw_stator(a, st_dxf, max(1.0, 1.6 * scale_px), False)
    written.append(_save_fig(f, out_dir / "stator_lamination_2d_coloured.png", dpi))

    # 6. Rotor lamination 2D coloured
    f, a = _make_fig(*sq(r_rc), px=px, dpi=dpi)
    _draw_core_and_shaft(a, ro_dxf, max(1.1, 1.8 * scale_px))
    if geom.rotor_type.startswith("ipm_") and ro_dxf.get("ROTOR_CORE", {}).get("c"):
        for pk in assemble_closed_loops(ro_dxf["ROTOR_CORE"]["c"], 4):
            _poly(a, pk, "white", max(0.8, 1.2 * scale_px))
    written.append(_save_fig(f, out_dir / "rotor_lamination_2d_coloured.png", dpi))

    return written, pole_arr_len


def render_axial_section_2d(
    geom: RadialMotorCadGeometry,
    out_path: Path,
    *,
    px: int = 3600,
    dpi: int = 300,
    design_summary: Mapping[str, Any] | None = None,
    project_name: str = "",
) -> Path:
    """Render parametric R-Z axial cutaway directly from ``geom`` and optional ``design_summary``."""
    l_stk = geom.active_stack_length_m * 1e3
    hl = 0.5 * l_stk
    l_ew_de = geom.end_winding_overhang_de_m * 1e3
    l_ew_nde = geom.end_winding_overhang_nde_m * 1e3
    l_env = geom.total_axial_envelope_m * 1e3
    hh = 0.5 * l_env
    l_sh = geom.resolved_total_shaft_length_m * 1e3
    hsh = 0.5 * l_sh

    r_sh_in = 0.5 * geom.shaft_inner_diameter_m * 1e3
    r_sh_out = 0.5 * geom.shaft_outer_diameter_m * 1e3
    r_j = 0.5 * (geom.bearing_journal_diameter_m or geom.shaft_outer_diameter_m) * 1e3
    has_stepped_shaft = geom.bearing_journal_diameter_m is not None and geom.bearing_journal_diameter_m < geom.shaft_outer_diameter_m
    hc = (
        0.5 * geom.bearing_span_m * 1e3
        if geom.bearing_span_m is not None
        else min(hsh, hl + 10.0)
    )

    r_ri = 0.5 * geom.rotor_inner_diameter_m * 1e3
    r_ro = 0.5 * geom.rotor_outer_diameter_m * 1e3
    r_si = 0.5 * geom.stator_inner_diameter_m * 1e3
    r_so = 0.5 * geom.stator_outer_diameter_m * 1e3
    r_ho = 0.5 * geom.housing_outer_diameter_m * 1e3
    is_inner = geom.flux_direction == "radial_inner_rotor"
    is_ipm = geom.rotor_type.startswith("ipm_")

    if is_inner:
        r_ew_in = r_si + (geom.tooth_tip_height_m + geom.slot_wedge_height_m) * 1e3
        r_ew_out = r_si + geom.slot_depth_m * 1e3
        r_bs_in = r_si - geom.stator_bore_sleeve_thickness_m * 1e3
        r_mag_out = r_ro - geom.sleeve_thickness_m * 1e3
        r_mag_in = r_mag_out - geom.magnet_thickness_m * 1e3
        r_core_out = r_ro if is_ipm else r_mag_in
    else:
        r_ew_out = r_so - (geom.tooth_tip_height_m + geom.slot_wedge_height_m) * 1e3
        r_ew_in = r_so - geom.slot_depth_m * 1e3
        r_bs_out = r_so + geom.stator_bore_sleeve_thickness_m * 1e3
        r_mag_in = r_ri
        r_mag_out = r_ri + geom.magnet_thickness_m * 1e3
        r_core_in = r_ri if is_ipm else r_mag_out

    fig_w = max(8.0, min(12.0, px / dpi))
    fig = Figure(figsize=(fig_w, fig_w * 0.48), dpi=dpi, facecolor="white")
    FigureCanvasAgg(fig)
    ax = fig.add_subplot(111)

    def _mirror(z0: float, z1: float, r0: float, r1: float, fc: str, hatch: str = "", lw: float = 0.7, label: str | None = None) -> None:
        if r1 <= r0 + 1e-6 or z1 <= z0 + 1e-6:
            return
        for idx, s in enumerate((1.0, -1.0)):
            r_lo = min(s * r0, s * r1)
            ax.add_patch(
                Rectangle(
                    (z0, r_lo), z1 - z0, r1 - r0,
                    facecolor=fc, edgecolor=COLOR_EDGE, linewidth=lw, hatch=hatch,
                    label=(label if idx == 0 else None), zorder=3,
                )
            )

    hs_inner = r_so if is_inner else r_ro
    _mirror(-hh, hh, hs_inner, r_ho, PART_COLORS["housing"], "//", label=f"Housing ({2*r_ho:.1f} mm OD)")
    _mirror(-hl, hl, r_si, r_so, PART_COLORS["stator"], "..", label=f"Stator Core ({2*r_si:.1f}/{2*r_so:.1f} mm)")
    if l_ew_nde > 0.1:
        _mirror(-hl - l_ew_nde, -hl, r_ew_in, r_ew_out, PART_COLORS["copper"], "xx", label="End-Windings")
    if l_ew_de > 0.1:
        _mirror(hl, hl + l_ew_de, r_ew_in, r_ew_out, PART_COLORS["copper"], "xx")

    if geom.stator_bore_sleeve_thickness_m > 0.0:
        if is_inner:
            _mirror(-hl, hl, r_bs_in, r_si, PART_COLORS["bore_sleeve"], lw=0.4, label=f"Bore Sleeve ({geom.stator_bore_sleeve_thickness_m*1e3:.2f} mm)")
        else:
            _mirror(-hl, hl, r_so, r_bs_out, PART_COLORS["bore_sleeve"], lw=0.4, label=f"Bore Sleeve ({geom.stator_bore_sleeve_thickness_m*1e3:.2f} mm)")

    if is_inner:
        if not is_ipm and geom.sleeve_thickness_m > 0.0:
            _mirror(-hl, hl, r_mag_out, r_ro, PART_COLORS["sleeve"], lw=0.6, label=f"Sleeve ({geom.sleeve_thickness_m*1e3:.2f} mm)")
        if not is_ipm:
            _mirror(-hl, hl, r_mag_in, r_mag_out, "#D8453C", lw=0.5, label=f"Magnets ({geom.magnet_thickness_m*1e3:.2f} mm)")
        _mirror(-hl, hl, r_ri, r_core_out, PART_COLORS["core"], lw=0.6, label=f"Rotor Core ({2*r_ri:.1f} mm ID)")
    else:
        if not is_ipm:
            _mirror(-hl, hl, r_mag_in, r_mag_out, "#D8453C", lw=0.5, label=f"Magnets ({geom.magnet_thickness_m*1e3:.2f} mm)")
        _mirror(-hl, hl, r_core_in, r_ro, PART_COLORS["core"], lw=0.6, label=f"Rotor Core ({2*r_ro:.1f} mm OD)")

    # Axial magnet segment joint lines (visual check aid)
    if geom.magnet_axial_segment_length_m is not None and geom.magnet_axial_segment_length_m < geom.active_stack_length_m and not is_ipm:
        n_ax = max(1, round(geom.active_stack_length_m / geom.magnet_axial_segment_length_m))
        for k in range(1, n_ax):
            zj = -hl + k * (l_stk / n_ax)
            for s in (1.0, -1.0):
                ax.plot([zj, zj], [s * r_mag_in, s * r_mag_out], color=COLOR_EDGE, lw=0.65, zorder=4)

    # Hub web(s) for inner rotor with radial gap
    if geom.has_hub_web and geom.hub_web_axial_thickness_m is not None:
        tw = geom.hub_web_axial_thickness_m * 1e3
        for idx, zc_m in enumerate(geom.hub_web_z_centers_m):
            zc = zc_m * 1e3
            _mirror(
                zc - 0.5 * tw, zc + 0.5 * tw, r_sh_out, r_ri,
                PART_COLORS["hub_web"], "\\\\", lw=0.8,
                label=(f"Hub Web ({geom.hub_web_count}x{tw:.1f} mm)" if idx == 0 else None),
            )

    # Shaft (stepped or uniform, solid or hollow)
    if has_stepped_shaft:
        _mirror(-hc, hc, r_sh_in, r_sh_out, PART_COLORS["shaft"], lw=0.7, label=f"Shaft ({2*r_sh_out:.1f}/{2*r_j:.1f} mm OD)")
        _mirror(-hsh, -hc, r_sh_in, r_j, PART_COLORS["shaft"], lw=0.7)
        _mirror(hc, hsh, r_sh_in, r_j, PART_COLORS["shaft"], lw=0.7)
    else:
        _mirror(-hsh, hsh, r_sh_in, r_sh_out, PART_COLORS["shaft"], lw=0.7, label=f"Shaft ({2*r_sh_out:.1f} mm OD)")

    ax.axhline(0.0, color="#374151", ls="-.", lw=0.8, zorder=2)
    ax.axvline(0.0, color="#6b7280", ls=":", lw=0.7, zorder=2)

    # Build clean non-overlapping callout labels anchored outside the text bounding boxes.
    z_lim = max(hh, hsh) * 1.14
    r_lim = r_ho * 1.24
    ax.set_xlim(-z_lim, z_lim)
    ax.set_ylim(-r_lim, r_lim)

    # Record callout boxes and leader segments so we verify zero overlaps programmatically.
    label_boxes_data: list[tuple[float, float, float, float]] = []
    leader_segments_data: list[tuple[tuple[float, float], tuple[float, float]]] = []

    if geom.has_hub_web and geom.hub_web_axial_thickness_m is not None:
        zcs = [z * 1e3 for z in geom.hub_web_z_centers_m]
        tw = geom.hub_web_axial_thickness_m * 1e3
        mech_sum = (design_summary or {}).get("mechanical_summary") if isinstance(design_summary, Mapping) else None
        sf_comb = mech_sum.get("shrink_fit_combined_sf") if isinstance(mech_sum, Mapping) else None
        extra = f"\nSF_comb={sf_comb:.2f}" if isinstance(sf_comb, (int, float)) else ""
        web_text = f"{geom.hub_web_count}x {tw:.1f} mm hub web{extra}"
        box_y = 0.0
        box_x = 0.0
        lbl = ax.text(
            box_x, box_y, web_text, ha="center", va="center", fontsize=6.6,
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#2e7d32", lw=0.85, alpha=0.98),
            zorder=6,
        )
        # Anchor leader start at the top edge of the box (never inside the text)
        bw = 0.24 * z_lim
        bh = 0.08 * r_lim
        label_boxes_data.append((box_x - 0.5 * bw, box_y - 0.5 * bh, box_x + 0.5 * bw, box_y + 0.5 * bh))
        r_mid_web = 0.5 * (r_sh_out + r_ri)
        for zc in (zcs[0], zcs[-1]) if len(zcs) >= 2 else (zcs[0],):
            start_x = box_x + (0.5 * bw if zc > box_x else (-0.5 * bw if zc < box_x else 0.0))
            start_y = box_y + (0.5 * bh if start_x == box_x else 0.0)
            ax.annotate(
                "", xy=(zc, r_mid_web), xytext=(start_x, start_y),
                arrowprops=dict(arrowstyle="->", color="#2e7d32", lw=0.9, patchA=lbl.get_bbox_patch()),
                zorder=5,
            )
            leader_segments_data.append(((start_x, start_y), (zc, r_mid_web)))

    g_clear_mm = geom.net_mechanical_airgap_m * 1e3
    title_name = project_name or (
        ((design_summary or {}).get("requirements") or {}).get("project_metadata", {}).get("project_name", "")
        if isinstance(design_summary, Mapping)
        else ""
    )
    prefix = f"{title_name} — " if title_name else ""
    ax.set_xlabel("Axial Position z (mm)", fontsize=9.5)
    ax.set_ylabel("Radial Position r (mm)", fontsize=9.5)
    ax.set_title(
        f"{prefix}Axial Section (R-Z) | L_stk={l_stk:.1f} mm, L_env={l_env:.1f} mm, g_clear={g_clear_mm:.3f} mm",
        fontsize=9.0,
        fontweight="bold",
        pad=10,
    )
    ax.grid(True, alpha=0.22)
    ax.legend(loc="center left", bbox_to_anchor=(1.01, 0.5), fontsize=7.5, frameon=True)
    fig.tight_layout()

    overlaps = check_label_and_leader_overlaps(label_boxes_data, leader_segments_data)
    if overlaps:
        raise ValueError("Axial section label/leader overlap detected: " + "; ".join(overlaps))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(out_path), dpi=dpi, facecolor="white", bbox_inches="tight", pad_inches=0.18)
    return out_path


def render_all_2d_images(
    geom: RadialMotorCadGeometry,
    dxf_dir: Path,
    out_dir: Path,
    *,
    mode: Literal["draft", "final"] = "final",
    design_summary: Mapping[str, Any] | None = None,
    project_name: str = "",
) -> list[Path]:
    """Render all 7 coloured 2D CAD PNGs into ``out_dir``."""
    preset = RENDER_PRESETS_2D[mode]
    out_dir.mkdir(parents=True, exist_ok=True)
    written, _ = _draw_2d_cross_sections(geom, dxf_dir, out_dir, px=preset["px"], dpi=preset["dpi"])
    axial_path = render_axial_section_2d(
        geom,
        out_dir / "motor_axial_section_2d.png",
        px=preset["px"],
        dpi=preset["dpi"],
        design_summary=design_summary,
        project_name=project_name,
    )
    written.append(axial_path)
    return written
