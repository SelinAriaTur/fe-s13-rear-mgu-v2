"""Shared palette, angle-blended magnet colours, skew matching, and metadata export for CAD renders."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Sequence

from src.cad.geometry_model import (
    CadMagnetBlock,
    CadVsFeaParityResult,
    RadialMotorCadGeometry,
    angle_diff_mod360_deg,
    extract_cad_magnet_blocks,
)

# Authoritative magnet direction palette shared identically across 2D and 3D renders.
COLOR_MAG_OUTWARD = "#D8453C"
COLOR_MAG_INWARD = "#3B78C2"
COLOR_MAG_TANGENTIAL = "#C8BFA8"
COLOR_EDGE = "#15181C"

PART_COLORS: dict[str, str] = {
    "housing": "#6F8FAF",
    "stator": "#A9AFB6",
    "copper": "#D9793A",
    "slot_open": "#EEF0F2",
    "bore_sleeve": "#2FA39A",
    "sleeve": "#2B2E33",
    "core": "#8C939B",
    "hub_web": "#A7AFB7",
    "shaft": "#D5D8DB",
    "bearing": "#E5E7EB",
    "edge": COLOR_EDGE,
}


def _hex_to_rgb(hex_col: str) -> tuple[int, int, int]:
    h = hex_col.lstrip("#")
    if len(h) != 6:
        raise ValueError(f"Expected 6-digit hex color, got {hex_col!r}.")
    return int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16)


def _rgb_to_hex(rgb: tuple[int, int, int]) -> str:
    r, g, b = (max(0, min(255, int(c))) for c in rgb)
    return f"#{r:02X}{g:02X}{b:02X}"


def magnet_color_from_relative_angle_deg(m_rel_deg: float) -> str:
    """Blend magnet fill colour continuously from its relative angle to local radial axis.

    Endpoints match the shared 2D/3D palette exactly:
    - ``0 deg`` (pure outward radial, cos = +1): ``#D8453C``
    - ``+/-180 deg`` (pure inward radial, cos = -1): ``#3B78C2``
    - ``+/-90 deg`` (pure tangential, cos = 0): ``#C8BFA8``

    Intermediate angles (such as +/-60 deg or +/-120 deg in 3-block Halbach poles)
    blend smoothly in sRGB by ``abs(cos(m_rel_deg))`` rather than snapping to three bins.
    """
    radial = math.cos(math.radians(m_rel_deg))
    t = min(1.0, max(0.0, abs(radial)))
    c_tan = _hex_to_rgb(COLOR_MAG_TANGENTIAL)
    c_rad = _hex_to_rgb(COLOR_MAG_OUTWARD if radial >= 0.0 else COLOR_MAG_INWARD)
    blended = tuple(round((1.0 - t) * c_tan[i] + t * c_rad[i]) for i in range(3))
    return _rgb_to_hex(blended)


def _relative_luminance(hex_col: str) -> float:
    def _chan(v: int) -> float:
        s = v / 255.0
        return (s / 12.92) if s <= 0.04045 else ((s + 0.055) / 1.055) ** 2.4

    r, g, b = _hex_to_rgb(hex_col)
    return 0.2126 * _chan(r) + 0.7152 * _chan(g) + 0.0722 * _chan(b)


def arrow_color_for_hex(hex_col: str) -> str:
    """Pick high-contrast arrow color (#FFFFFF or #15181C) against a magnet fill color."""
    lum = _relative_luminance(hex_col)
    return "#FFFFFF" if lum < 0.36 else COLOR_EDGE


def skew_angle_deg_for_z_mm(z_mm: float, geom: RadialMotorCadGeometry) -> float:
    """Return the discrete axial skew rotation (deg) at axial coordinate ``z_mm``.

    Matches ``src.cad.step_exporter._build_magnet_solids()`` identically.
    """
    if geom.axial_skew_steps <= 1 or geom.total_skew_angle_mech_deg <= 0.0:
        return 0.0
    l_stk_mm = geom.active_stack_length_m * 1000.0
    n_slices = geom.axial_skew_steps
    frac = (z_mm + 0.5 * l_stk_mm) / max(l_stk_mm, 1e-9)
    s_idx = int(min(n_slices - 1, max(0, math.floor(frac * n_slices))))
    return geom.total_skew_angle_mech_deg * ((s_idx + 0.5) / n_slices - 0.5)


def match_magnet_block_for_point(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    blocks: Sequence[CadMagnetBlock],
    geom: RadialMotorCadGeometry,
    *,
    skew_deg_override: float | None = None,
) -> CadMagnetBlock:
    """Match a 3D point on a (possibly skewed or cut) magnet solid back to its CAD block.

    Removes the axial slice skew angle at ``z_mm`` before matching against unskewed CAD
    block angular intervals ``[a0_deg, a1_deg]`` (falling back to nearest center mod 360).
    """
    if not blocks:
        raise ValueError("blocks must be non-empty.")
    skew_deg = skew_angle_deg_for_z_mm(z_mm, geom) if skew_deg_override is None else float(skew_deg_override)
    ang_unskewed_deg = (math.degrees(math.atan2(y_mm, x_mm)) - skew_deg) % 360.0

    # Check interval containment first (robust even for wedge-cut partial solids).
    for blk in blocks:
        half_span = 0.5 * abs(blk.a1_deg - blk.a0_deg)
        if abs(angle_diff_mod360_deg(ang_unskewed_deg, blk.theta_center_deg)) <= half_span + 0.05:
            return blk

    return min(
        blocks,
        key=lambda b: abs(angle_diff_mod360_deg(b.theta_center_deg, ang_unskewed_deg)),
    )


def build_magnet_angles_payload(geom: RadialMotorCadGeometry) -> dict[str, Any]:
    """Build serializable per-block magnet direction metadata directly from the CAD model."""
    blocks = extract_cad_magnet_blocks(geom)
    payload_blocks: list[dict[str, Any]] = []
    for blk in blocks:
        col = magnet_color_from_relative_angle_deg(blk.m_angle_from_radial_deg)
        payload_blocks.append(
            {
                "index": blk.index,
                "label": blk.label,
                "theta_center_deg": round(blk.theta_center_deg, 6),
                "a0_deg": round(blk.a0_deg, 6),
                "a1_deg": round(blk.a1_deg, 6),
                "m_angle_from_radial_deg": round(blk.m_angle_from_radial_deg, 6),
                "m_global_angle_deg": round(blk.m_global_angle_deg, 6),
                "radial_component": round(blk.radial_component, 6),
                "color_hex": col,
                "arrow_color_hex": arrow_color_for_hex(col),
            }
        )
    return {
        "flux_direction": geom.flux_direction,
        "rotor_type": geom.rotor_type,
        "halbach_pole_axis_alignment": geom.halbach_pole_axis_alignment,
        "active_stack_length_mm": geom.active_stack_length_m * 1000.0,
        "axial_skew_steps": geom.axial_skew_steps,
        "total_skew_angle_mech_deg": geom.total_skew_angle_mech_deg,
        "blocks": payload_blocks,
    }


def export_magnet_angles_metadata(
    geom: RadialMotorCadGeometry,
    out_path: Path,
    *,
    parity_result: CadVsFeaParityResult | None = None,
) -> dict[str, Any]:
    """Write ``magnet_angles.json`` from CAD after confirming parity (when supplied)."""
    if parity_result is not None:
        if parity_result.passed is not True or not parity_result.magnet_angles_verified:
            raise ValueError(
                "Refusing to export magnet_angles.json before CAD/FEA geometry & magnet-angle parity passes."
            )
    payload = build_magnet_angles_payload(geom)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return payload
