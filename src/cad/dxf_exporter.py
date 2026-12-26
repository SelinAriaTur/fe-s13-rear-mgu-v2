"""Manufacturing-ready 2D DXF exporter (mm) with ezdxf + zero-dependency DXF R12 fallback."""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Sequence

from src.cad.geometry_model import (
    ArcSegment2D,
    CadFileRecord,
    Circle2D,
    ClosedLoop2D,
    LineSegment2D,
    Point2D,
    RadialMotorCadGeometry,
    build_motor_2d_profiles,
)

# AutoCAD ACI color codes per subsystem layer
DXF_LAYERS: dict[str, int] = {
    "STATOR_LAM": 4,       # Cyan
    "ROTOR_CORE": 3,       # Green
    "HUB_WEB": 3,          # Green (structural web joining shaft to rotor core)
    "MAGNETS": 1,          # Red
    "ROTOR_SLEEVE": 6,     # Magenta
    "SHAFT": 5,            # Blue
    "BORE_SLEEVE": 30,     # Orange
    "AIRGAP_REF": 8,       # Dark grey
    "HOUSING_ENV": 9,      # Light grey
    "WINDING_SLOT": 2,     # Yellow
    "CENTERLINES": 8,      # Grey
    "ANNOTATIONS": 7,      # White / Black
}

# High-contrast dark-on-white hex colors for white-background PNG previews
# (authoritative DXF ACI layer colors in DXF_LAYERS remain unchanged).
DXF_PREVIEW_LAYER_COLORS: dict[str, str] = {
    "STATOR_LAM": "#006b76",     # Dark teal/cyan
    "ROTOR_CORE": "#1b6e2d",     # Dark forest green
    "HUB_WEB": "#2e7d32",        # Medium forest green (web section hatch)
    "MAGNETS": "#c62828",        # Crimson red
    "ROTOR_SLEEVE": "#8e24aa",   # Deep purple/magenta
    "SHAFT": "#1565c0",          # Strong cobalt blue
    "BORE_SLEEVE": "#d84315",    # Burnt orange
    "AIRGAP_REF": "#546e7a",     # Slate grey
    "HOUSING_ENV": "#455a64",    # Charcoal grey (legible vs. pale ACI 9)
    "WINDING_SLOT": "#b8860b",   # Dark goldenrod (legible vs. pale yellow ACI 2)
    "CENTERLINES": "#78909c",    # Medium blue-grey
    "ANNOTATIONS": "#111111",    # Near-black
}


@dataclass(frozen=True)
class DxfVerificationResult:
    """Integrity verification summary for an exported 2D DXF file."""

    path: str
    passed: bool
    format_version: str
    entity_count: int
    layers_found: tuple[str, ...]
    bbox_min_mm: tuple[float, float]
    bbox_max_mm: tuple[float, float]
    errors: tuple[str, ...]


class _DxfCanvas:
    """Unified DXF writer supporting ezdxf (R2010) and pure-Python DXF R12 (AC1009)."""

    def __init__(self) -> None:
        self.entities: list[dict[str, object]] = []
        self.layers_used: set[str] = set()
        self.min_x = math.inf
        self.min_y = math.inf
        self.max_x = -math.inf
        self.max_y = -math.inf

    def _track_point(self, x_mm: float, y_mm: float) -> None:
        self.min_x = min(self.min_x, x_mm)
        self.min_y = min(self.min_y, y_mm)
        self.max_x = max(self.max_x, x_mm)
        self.max_y = max(self.max_y, y_mm)

    def add_line(self, x1_mm: float, y1_mm: float, x2_mm: float, y2_mm: float, layer: str) -> None:
        self.layers_used.add(layer)
        self._track_point(x1_mm, y1_mm)
        self._track_point(x2_mm, y2_mm)
        self.entities.append(
            {"type": "LINE", "layer": layer, "x1": x1_mm, "y1": y1_mm, "x2": x2_mm, "y2": y2_mm}
        )

    def add_circle(self, cx_mm: float, cy_mm: float, r_mm: float, layer: str) -> None:
        self.layers_used.add(layer)
        self._track_point(cx_mm - r_mm, cy_mm - r_mm)
        self._track_point(cx_mm + r_mm, cy_mm + r_mm)
        self.entities.append(
            {"type": "CIRCLE", "layer": layer, "cx": cx_mm, "cy": cy_mm, "r": r_mm}
        )

    def add_arc(
        self,
        cx_mm: float,
        cy_mm: float,
        r_mm: float,
        start_deg: float,
        end_deg: float,
        layer: str,
        ccw: bool = True,
    ) -> None:
        self.layers_used.add(layer)
        if not ccw:
            start_deg, end_deg = end_deg, start_deg
        s = start_deg % 360.0
        e = end_deg % 360.0
        # Conservative radial bound tracking for arc endpoints + cardinal extrema
        self._track_point(
            cx_mm + r_mm * math.cos(math.radians(s)),
            cy_mm + r_mm * math.sin(math.radians(s)),
        )
        self._track_point(
            cx_mm + r_mm * math.cos(math.radians(e)),
            cy_mm + r_mm * math.sin(math.radians(e)),
        )
        span = (e - s) % 360.0
        if span == 0.0:
            span = 360.0
        for cardinal in (0.0, 90.0, 180.0, 270.0):
            if (cardinal - s) % 360.0 <= span:
                self._track_point(
                    cx_mm + r_mm * math.cos(math.radians(cardinal)),
                    cy_mm + r_mm * math.sin(math.radians(cardinal)),
                )
        self.entities.append(
            {
                "type": "ARC",
                "layer": layer,
                "cx": cx_mm,
                "cy": cy_mm,
                "r": r_mm,
                "start_deg": s,
                "end_deg": e,
            }
        )

    def add_text(self, x_mm: float, y_mm: float, height_mm: float, text: str, layer: str = "ANNOTATIONS") -> None:
        self.layers_used.add(layer)
        self.entities.append(
            {"type": "TEXT", "layer": layer, "x": x_mm, "y": y_mm, "height": height_mm, "text": text}
        )

    def add_loop(self, loop: ClosedLoop2D, layer: str) -> None:
        for seg in loop.segments:
            if isinstance(seg, LineSegment2D):
                self.add_line(
                    seg.start.x_m * 1000.0,
                    seg.start.y_m * 1000.0,
                    seg.end.x_m * 1000.0,
                    seg.end.y_m * 1000.0,
                    layer,
                )
            elif isinstance(seg, ArcSegment2D):
                self.add_arc(
                    seg.center.x_m * 1000.0,
                    seg.center.y_m * 1000.0,
                    seg.radius_m * 1000.0,
                    math.degrees(seg.start_angle_rad),
                    math.degrees(seg.end_angle_rad),
                    layer,
                    ccw=seg.ccw,
                )

    def add_circle_2d(self, c: Circle2D, layer: str) -> None:
        self.add_circle(c.center.x_m * 1000.0, c.center.y_m * 1000.0, c.radius_m * 1000.0, layer)

    def add_centerlines(self, radius_mm: float) -> None:
        ext = radius_mm * 1.1
        self.add_line(-ext, 0.0, ext, 0.0, "CENTERLINES")
        self.add_line(0.0, -ext, 0.0, ext, "CENTERLINES")

    def write(self, path: Path) -> str:
        """Write DXF file via ezdxf if installed, else pure-Python DXF R12 (AC1009)."""
        path.parent.mkdir(parents=True, exist_ok=True)
        try:
            import ezdxf  # type: ignore

            doc = ezdxf.new("R2010")
            doc.header["$INSUNITS"] = 4  # millimeters
            doc.header["$MEASUREMENT"] = 1  # metric
            for lname, color in DXF_LAYERS.items():
                if lname not in doc.layers:
                    doc.layers.add(lname, color=color)
            msp = doc.modelspace()
            for ent in self.entities:
                etype = ent["type"]
                layer = str(ent["layer"])
                if etype == "LINE":
                    msp.add_line(
                        (float(ent["x1"]), float(ent["y1"])),
                        (float(ent["x2"]), float(ent["y2"])),
                        dxfattribs={"layer": layer},
                    )
                elif etype == "CIRCLE":
                    msp.add_circle(
                        (float(ent["cx"]), float(ent["cy"])),
                        float(ent["r"]),
                        dxfattribs={"layer": layer},
                    )
                elif etype == "ARC":
                    msp.add_arc(
                        (float(ent["cx"]), float(ent["cy"])),
                        float(ent["r"]),
                        float(ent["start_deg"]),
                        float(ent["end_deg"]),
                        dxfattribs={"layer": layer},
                    )
                elif etype == "TEXT":
                    msp.add_text(
                        str(ent["text"]),
                        height=float(ent["height"]),
                        dxfattribs={"layer": layer, "insert": (float(ent["x"]), float(ent["y"]))},
                    )
            doc.saveas(str(path))
            return "DXF_R2010"
        except ImportError:
            self._write_r12_ascii(path)
            return "DXF_R12"

    def _write_r12_ascii(self, path: Path) -> None:
        ext_min_x = 0.0 if math.isinf(self.min_x) else self.min_x
        ext_min_y = 0.0 if math.isinf(self.min_y) else self.min_y
        ext_max_x = 0.0 if math.isinf(self.max_x) else self.max_x
        ext_max_y = 0.0 if math.isinf(self.max_y) else self.max_y

        lines: list[str] = [
            "0", "SECTION",
            "2", "HEADER",
            "9", "$ACADVER", "1", "AC1009",
            "9", "$MEASUREMENT", "70", "1",
            "9", "$EXTMIN", "10", f"{ext_min_x:.6f}", "20", f"{ext_min_y:.6f}", "30", "0.0",
            "9", "$EXTMAX", "10", f"{ext_max_x:.6f}", "20", f"{ext_max_y:.6f}", "30", "0.0",
            "0", "ENDSEC",
            "0", "SECTION",
            "2", "TABLES",
            "0", "TABLE",
            "2", "LAYER",
            "70", str(len(DXF_LAYERS)),
        ]
        for lname, color in DXF_LAYERS.items():
            lines.extend([
                "0", "LAYER",
                "2", lname,
                "70", "0",
                "62", str(color),
                "6", "CONTINUOUS",
            ])
        lines.extend([
            "0", "ENDTAB",
            "0", "ENDSEC",
            "0", "SECTION",
            "2", "ENTITIES",
        ])

        for ent in self.entities:
            etype = ent["type"]
            layer = str(ent["layer"])
            if etype == "LINE":
                lines.extend([
                    "0", "LINE",
                    "8", layer,
                    "10", f"{float(ent['x1']):.6f}",
                    "20", f"{float(ent['y1']):.6f}",
                    "30", "0.0",
                    "11", f"{float(ent['x2']):.6f}",
                    "21", f"{float(ent['y2']):.6f}",
                    "31", "0.0",
                ])
            elif etype == "CIRCLE":
                lines.extend([
                    "0", "CIRCLE",
                    "8", layer,
                    "10", f"{float(ent['cx']):.6f}",
                    "20", f"{float(ent['cy']):.6f}",
                    "30", "0.0",
                    "40", f"{float(ent['r']):.6f}",
                ])
            elif etype == "ARC":
                lines.extend([
                    "0", "ARC",
                    "8", layer,
                    "10", f"{float(ent['cx']):.6f}",
                    "20", f"{float(ent['cy']):.6f}",
                    "30", "0.0",
                    "40", f"{float(ent['r']):.6f}",
                    "50", f"{float(ent['start_deg']):.6f}",
                    "51", f"{float(ent['end_deg']):.6f}",
                ])
            elif etype == "TEXT":
                lines.extend([
                    "0", "TEXT",
                    "8", layer,
                    "10", f"{float(ent['x']):.6f}",
                    "20", f"{float(ent['y']):.6f}",
                    "30", "0.0",
                    "40", f"{float(ent['height']):.6f}",
                    "1", str(ent["text"]),
                ])

        lines.extend(["0", "ENDSEC", "0", "EOF"])
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _record_dxf(
    path: Path,
    base_dir: Path,
    fmt: str,
    subsystem: str,
    canvas: _DxfCanvas,
) -> CadFileRecord:
    data = path.read_bytes()
    bmin = (
        0.0 if math.isinf(canvas.min_x) else round(canvas.min_x, 4),
        0.0 if math.isinf(canvas.min_y) else round(canvas.min_y, 4),
        0.0,
    )
    bmax = (
        0.0 if math.isinf(canvas.max_x) else round(canvas.max_x, 4),
        0.0 if math.isinf(canvas.max_y) else round(canvas.max_y, 4),
        0.0,
    )
    rel = str(path.relative_to(base_dir)) if path.is_relative_to(base_dir) else path.name
    return CadFileRecord(
        filename=path.name,
        relative_path=rel,
        format=fmt,  # type: ignore[arg-type]
        units="mm",
        subsystem=subsystem,
        entity_count=len(canvas.entities),
        solid_count=0,
        volume_m3=None,
        bbox_min_mm=bmin,
        bbox_max_mm=bmax,
        layers=tuple(sorted(canvas.layers_used)),
        bytes=len(data),
        sha256=hashlib.sha256(data).hexdigest(),
    )


def _add_hub_web_2d(canvas: _DxfCanvas, geom: RadialMotorCadGeometry) -> None:
    """Draw the radial hub web bridging shaft OD to rotor core ID (with section hatch)."""
    if not geom.has_hub_web or geom.hub_web_axial_thickness_m is None:
        return
    r_in_mm = 0.5 * geom.shaft_outer_diameter_m * 1000.0
    r_out_mm = 0.5 * geom.rotor_core_inner_diameter_m * 1000.0
    if r_out_mm <= r_in_mm + 0.05:
        return
    canvas.add_circle_2d(Circle2D(center=Point2D(0.0, 0.0), radius_m=0.5 * geom.shaft_outer_diameter_m), "HUB_WEB")
    canvas.add_circle_2d(Circle2D(center=Point2D(0.0, 0.0), radius_m=0.5 * geom.rotor_core_inner_diameter_m), "HUB_WEB")
    n_spokes = 24
    for k in range(n_spokes):
        ang = k * (2.0 * math.pi / n_spokes)
        canvas.add_line(
            r_in_mm * math.cos(ang),
            r_in_mm * math.sin(ang),
            r_out_mm * math.cos(ang),
            r_out_mm * math.sin(ang),
            "HUB_WEB",
        )
    if geom.hub_web_lighten_fraction > 0.0:
        n_holes = 6
        annulus_area = math.pi * (r_out_mm**2 - r_in_mm**2)
        hole_area_each = (annulus_area * geom.hub_web_lighten_fraction) / n_holes
        r_hole_max = max(0.0, 0.5 * (r_out_mm - r_in_mm) - 1.5)
        r_hole = min(math.sqrt(hole_area_each / math.pi), r_hole_max)
        if r_hole > 0.25:
            r_mid_m = 0.5 * (r_in_mm + r_out_mm) / 1000.0
            for k in range(n_holes):
                ang = k * (2.0 * math.pi / n_holes)
                canvas.add_circle_2d(
                    Circle2D(
                        center=Point2D(r_mid_m * math.cos(ang), r_mid_m * math.sin(ang)),
                        radius_m=r_hole / 1000.0,
                    ),
                    "HUB_WEB",
                )


def export_dxf_package(
    geom: RadialMotorCadGeometry,
    output_dir: Path,
    project_name: str = "",
) -> list[CadFileRecord]:
    """Export stator, rotor, magnet pole, and full cross-section 2D DXFs (mm)."""
    output_dir.mkdir(parents=True, exist_ok=True)
    profiles = build_motor_2d_profiles(geom)
    records: list[CadFileRecord] = []
    title_prefix = f"{project_name} | " if project_name else ""

    # 1. Stator lamination 2D DXF
    c_stat = _DxfCanvas()
    if geom.flux_direction == "radial_inner_rotor":
        c_stat.add_circle_2d(profiles.stator_outer_circle, "STATOR_LAM")
    else:
        c_stat.add_circle_2d(profiles.stator_inner_circle, "STATOR_LAM")
    c_stat.add_loop(profiles.stator_lamination_boundary, "STATOR_LAM")
    for slot in profiles.slot_loops:
        c_stat.add_loop(slot, "WINDING_SLOT")
    r_stat_max_mm = 0.5 * geom.stator_outer_diameter_m * 1000.0
    c_stat.add_centerlines(r_stat_max_mm)
    c_stat.add_text(
        -r_stat_max_mm,
        -r_stat_max_mm - 12.0,
        3.5,
        f"{title_prefix}STATOR LAMINATION | Qs={geom.num_slots} 2p={2*geom.pole_pairs} "
        f"OD={geom.stator_outer_diameter_m*1e3:.2f}mm ID={geom.stator_inner_diameter_m*1e3:.2f}mm "
        f"t_lam={geom.lamination_thickness_m*1e3:.3f}mm k_st={geom.stacking_factor_kst:.3f}",
    )
    p_stat = output_dir / "stator_lamination_2d.dxf"
    fmt = c_stat.write(p_stat)
    records.append(_record_dxf(p_stat, output_dir, fmt, "stator_lamination", c_stat))

    # 2. Rotor lamination / hub 2D DXF
    c_rot = _DxfCanvas()
    if profiles.rotor_core_outer_circle is not None:
        c_rot.add_circle_2d(profiles.rotor_core_outer_circle, "ROTOR_CORE")
    if profiles.rotor_core_inner_circle is not None:
        c_rot.add_circle_2d(profiles.rotor_core_inner_circle, "ROTOR_CORE")
    for pocket in profiles.ipm_pocket_loops:
        c_rot.add_loop(pocket, "ROTOR_CORE")
    c_rot.add_circle_2d(profiles.shaft_outer_circle, "SHAFT")
    if profiles.shaft_inner_circle is not None:
        c_rot.add_circle_2d(profiles.shaft_inner_circle, "SHAFT")
    _add_hub_web_2d(c_rot, geom)
    r_rot_core_max_mm = 0.5 * geom.rotor_core_outer_diameter_m * 1000.0
    c_rot.add_centerlines(r_rot_core_max_mm)
    if geom.has_hub_web and geom.hub_web_axial_thickness_m is not None:
        web_suffix = (
            f" web={geom.hub_web_count}x{geom.hub_web_axial_thickness_m*1e3:.1f}mm"
            if geom.hub_web_count >= 2
            else f" web={geom.hub_web_axial_thickness_m*1e3:.1f}mm"
        )
    else:
        web_suffix = ""
    c_rot.add_text(
        -r_rot_core_max_mm,
        -r_rot_core_max_mm - 10.0,
        3.0,
        f"{title_prefix}ROTOR CORE | {geom.rotor_type} | OD={geom.rotor_core_outer_diameter_m*1e3:.2f}mm "
        f"ID={geom.rotor_core_inner_diameter_m*1e3:.2f}mm{web_suffix}",
    )
    p_rot = output_dir / "rotor_lamination_2d.dxf"
    fmt = c_rot.write(p_rot)
    records.append(_record_dxf(p_rot, output_dir, fmt, "rotor_core", c_rot))

    # 3. Magnet pole segment(s) 2D DXF (pole 0 with magnetization orientation arrows)
    c_mag = _DxfCanvas()
    segs_per_pole = len(profiles.magnet_loops) // (2 * geom.pole_pairs)
    pole0_loops = profiles.magnet_loops[: max(segs_per_pole, 1)]
    for mloop in pole0_loops:
        c_mag.add_loop(mloop, "MAGNETS")
        if mloop.magnetization_angle_rad is not None:
            # Compute centroid of loop vertices for arrow annotation
            pts: list[Point2D] = []
            for seg in mloop.segments:
                pts.append(seg.start)
                pts.append(seg.end)
            cx_mm = sum(p.x_m for p in pts) / len(pts) * 1000.0
            cy_mm = sum(p.y_m for p in pts) / len(pts) * 1000.0
            ang = mloop.magnetization_angle_rad
            arr_len = max(geom.magnet_thickness_m * 1000.0 * 0.4, 1.5)
            dx = arr_len * math.cos(ang)
            dy = arr_len * math.sin(ang)
            tail_x = cx_mm - 0.5 * dx
            tail_y = cy_mm - 0.5 * dy
            tip_x = cx_mm + 0.5 * dx
            tip_y = cy_mm + 0.5 * dy
            c_mag.add_line(tail_x, tail_y, tip_x, tip_y, "ANNOTATIONS")
            head_len = 0.28 * arr_len
            head_half_angle = math.radians(25.0)
            for sign in (-1.0, 1.0):
                wing_ang = ang + math.pi + sign * head_half_angle
                c_mag.add_line(
                    tip_x,
                    tip_y,
                    tip_x + head_len * math.cos(wing_ang),
                    tip_y + head_len * math.sin(wing_ang),
                    "ANNOTATIONS",
                )
    is_ipm = geom.rotor_type.startswith("ipm_")
    if not is_ipm:
        if geom.flux_direction == "radial_inner_rotor":
            r_mag_out_m = 0.5 * geom.rotor_outer_diameter_m - geom.sleeve_thickness_m
            r_mag_in_m = r_mag_out_m - geom.magnet_thickness_m
        else:
            r_mag_in_m = 0.5 * geom.rotor_inner_diameter_m
            r_mag_out_m = r_mag_in_m + geom.magnet_thickness_m
        r_mag_frame_mm = r_mag_out_m * 1000.0
        mag_dims_prefix = f"OD={2.0 * r_mag_out_m * 1e3:.2f}mm ID={2.0 * r_mag_in_m * 1e3:.2f}mm "
    else:
        r_mag_frame_mm = 0.5 * geom.rotor_outer_diameter_m * 1000.0
        mag_dims_prefix = ""
    c_mag.add_centerlines(r_mag_frame_mm)
    c_mag.add_text(
        -r_mag_frame_mm,
        -r_mag_frame_mm - 10.0,
        3.0,
        f"{title_prefix}MAGNET POLE | {geom.rotor_type} | {mag_dims_prefix}"
        f"t_mag={geom.magnet_thickness_m*1e3:.2f}mm "
        f"arc_ratio={geom.magnet_pole_arc_ratio:.3f} segs/pole={segs_per_pole}",
    )
    p_mag = output_dir / "magnet_segment_2d.dxf"
    fmt = c_mag.write(p_mag)
    records.append(_record_dxf(p_mag, output_dir, fmt, "magnet_pole", c_mag))

    # 4. Full 360-degree cross-section assembly DXF
    c_full = _DxfCanvas()
    c_full.add_circle_2d(profiles.housing_outer_circle, "HOUSING_ENV")
    if geom.flux_direction == "radial_inner_rotor":
        c_full.add_circle_2d(profiles.stator_outer_circle, "STATOR_LAM")
    else:
        c_full.add_circle_2d(profiles.stator_inner_circle, "STATOR_LAM")
    c_full.add_loop(profiles.stator_lamination_boundary, "STATOR_LAM")
    for slot in profiles.slot_loops:
        c_full.add_loop(slot, "WINDING_SLOT")
    if profiles.bore_sleeve_inner_circle is not None:
        c_full.add_circle_2d(profiles.bore_sleeve_inner_circle, "BORE_SLEEVE")
    c_full.add_circle_2d(profiles.airgap_ref_circle, "AIRGAP_REF")
    if profiles.sleeve_outer_circle is not None:
        c_full.add_circle_2d(profiles.sleeve_outer_circle, "ROTOR_SLEEVE")
    if profiles.sleeve_inner_circle is not None:
        c_full.add_circle_2d(profiles.sleeve_inner_circle, "ROTOR_SLEEVE")
    if profiles.rotor_core_outer_circle is not None:
        c_full.add_circle_2d(profiles.rotor_core_outer_circle, "ROTOR_CORE")
    if profiles.rotor_core_inner_circle is not None:
        c_full.add_circle_2d(profiles.rotor_core_inner_circle, "ROTOR_CORE")
    for mloop in profiles.magnet_loops:
        c_full.add_loop(mloop, "MAGNETS")
    c_full.add_circle_2d(profiles.shaft_outer_circle, "SHAFT")
    if profiles.shaft_inner_circle is not None:
        c_full.add_circle_2d(profiles.shaft_inner_circle, "SHAFT")
    _add_hub_web_2d(c_full, geom)
    r_hs_mm = 0.5 * geom.housing_outer_diameter_m * 1000.0
    c_full.add_centerlines(r_hs_mm)
    bore_slv_suffix = ""
    if geom.stator_bore_sleeve_thickness_m > 0.0:
        g_clear_mm = (geom.airgap_mechanical_m - geom.stator_bore_sleeve_thickness_m) * 1e3
        bore_slv_suffix = (
            f" t_slv={geom.stator_bore_sleeve_thickness_m*1e3:.3f}mm "
            f"g_clear={g_clear_mm:.3f}mm"
        )
    if geom.has_hub_web and geom.hub_web_axial_thickness_m is not None:
        full_web_suffix = (
            f" web={geom.hub_web_count}x{geom.hub_web_axial_thickness_m*1e3:.1f}mm"
            if geom.hub_web_count >= 2
            else f" web={geom.hub_web_axial_thickness_m*1e3:.1f}mm"
        )
    else:
        full_web_suffix = ""
    c_full.add_text(
        -r_hs_mm,
        -r_hs_mm - 12.0,
        3.5,
        f"{title_prefix}ASSEMBLY CROSS SECTION | {geom.flux_direction} / {geom.rotor_type} | "
        f"L_stk={geom.active_stack_length_m*1e3:.2f}mm g={geom.airgap_mechanical_m*1e3:.3f}mm"
        f"{bore_slv_suffix}{full_web_suffix}",
    )
    p_full = output_dir / "motor_cross_section_2d.dxf"
    fmt = c_full.write(p_full)
    records.append(_record_dxf(p_full, output_dir, fmt, "assembly_2d", c_full))

    return records


def verify_dxf_file(
    path: Path,
    expected_layers: Sequence[str] | None = None,
    expected_outer_diameter_mm: float | None = None,
    tol_mm: float = 0.5,
) -> DxfVerificationResult:
    """Verify DXF structure, zero NaNs, layer presence, and optional bounding-box OD."""
    errors: list[str] = []
    if not path.is_file():
        return DxfVerificationResult(
            path=str(path),
            passed=False,
            format_version="MISSING",
            entity_count=0,
            layers_found=(),
            bbox_min_mm=(0.0, 0.0),
            bbox_max_mm=(0.0, 0.0),
            errors=(f"File does not exist: {path}",),
        )

    text = path.read_text(encoding="utf-8", errors="ignore")
    if "nan" in text.lower() or "inf" in text.lower():
        # Guard against numeric NaN/Inf in coordinates (avoid false positive on words like "winding")
        for line in text.splitlines():
            s = line.strip().lower()
            if s in ("nan", "-nan", "inf", "-inf", "+inf"):
                errors.append(f"Invalid numeric token in DXF: {s}")
                break

    if "SECTION" not in text or "ENTITIES" not in text or "EOF" not in text:
        errors.append("Missing required DXF SECTION/ENTITIES/EOF markers.")

    lines = [ln.strip() for ln in text.splitlines()]
    fmt_ver = "DXF_R12" if "AC1009" in text else ("DXF_R2010" if "AC1024" in text else "DXF_UNKNOWN")

    # Parse ENTITIES group-code pairs
    in_entities = False
    entity_count = 0
    layers_found: set[str] = set()
    min_x, min_y = math.inf, math.inf
    max_x, max_y = -math.inf, -math.inf

    idx = 0
    current_ent: str | None = None
    ent_coords: dict[str, float] = {}

    def _flush_ent() -> None:
        nonlocal min_x, min_y, max_x, max_y
        if current_ent in ("CIRCLE", "ARC") and "40" in ent_coords and "10" in ent_coords and "20" in ent_coords:
            cx, cy, r = ent_coords["10"], ent_coords["20"], ent_coords["40"]
            if current_ent == "CIRCLE":
                min_x = min(min_x, cx - r)
                min_y = min(min_y, cy - r)
                max_x = max(max_x, cx + r)
                max_y = max(max_y, cy + r)
            else:
                a0 = math.radians(ent_coords.get("50", 0.0))
                a1 = math.radians(ent_coords.get("51", 0.0))
                for ang in (a0, a1):
                    min_x = min(min_x, cx + r * math.cos(ang))
                    min_y = min(min_y, cy + r * math.sin(ang))
                    max_x = max(max_x, cx + r * math.cos(ang))
                    max_y = max(max_y, cy + r * math.sin(ang))
        elif current_ent == "LINE":
            if "10" in ent_coords and "20" in ent_coords:
                min_x = min(min_x, ent_coords["10"])
                min_y = min(min_y, ent_coords["20"])
                max_x = max(max_x, ent_coords["10"])
                max_y = max(max_y, ent_coords["20"])
            if "11" in ent_coords and "21" in ent_coords:
                min_x = min(min_x, ent_coords["11"])
                min_y = min(min_y, ent_coords["21"])
                max_x = max(max_x, ent_coords["11"])
                max_y = max(max_y, ent_coords["21"])

    while idx + 1 < len(lines):
        code = lines[idx]
        val = lines[idx + 1]
        idx += 2
        if code == "2" and val == "ENTITIES":
            in_entities = True
            continue
        if in_entities and code == "0" and val == "ENDSEC":
            _flush_ent()
            in_entities = False
            break
        if in_entities:
            if code == "0":
                _flush_ent()
                current_ent = val
                ent_coords = {}
                entity_count += 1
            elif code == "8":
                layers_found.add(val)
            elif code in ("10", "20", "11", "21", "40", "50", "51"):
                try:
                    ent_coords[code] = float(val)
                except ValueError:
                    errors.append(f"Non-numeric coordinate in DXF ({code}={val}).")

    if entity_count == 0:
        errors.append("Zero entities found in ENTITIES section.")

    if expected_layers:
        missing = [lyr for lyr in expected_layers if lyr not in layers_found]
        if missing:
            errors.append(f"Missing expected DXF layers: {missing}")

    if math.isinf(min_x):
        bmin = (0.0, 0.0)
        bmax = (0.0, 0.0)
    else:
        bmin = (round(min_x, 4), round(min_y, 4))
        bmax = (round(max_x, 4), round(max_y, 4))

    if expected_outer_diameter_mm is not None and not math.isinf(max_x):
        # Centerlines extend 1.1x radius; check active span is at least expected OD - tol
        span_x = max_x - min_x
        if span_x + tol_mm < expected_outer_diameter_mm:
            errors.append(
                f"DXF X-span {span_x:.3f} mm smaller than expected OD {expected_outer_diameter_mm:.3f} mm."
            )

    return DxfVerificationResult(
        path=str(path),
        passed=len(errors) == 0,
        format_version=fmt_ver,
        entity_count=entity_count,
        layers_found=tuple(sorted(layers_found)),
        bbox_min_mm=bmin,
        bbox_max_mm=bmax,
        errors=tuple(errors),
    )


def render_dxf_to_png(
    dxf_path: Path | str,
    png_path: Path | str,
    dpi: int = 300,
    layer_colors: Mapping[str, str] | None = None,
) -> Path | None:
    """Render a 2D DXF to a high-contrast dark-on-white PNG preview if ezdxf + matplotlib are installed.

    Returns the written PNG path, or None gracefully when optional drawing dependencies are unavailable.
    Never modifies the source DXF file or its authoritative ACI layer colors.
    """
    src_path = Path(dxf_path)
    out_path = Path(png_path)
    if not src_path.is_file():
        raise FileNotFoundError(f"DXF file not found: {src_path}")

    try:
        import ezdxf  # type: ignore[import-untyped]
        from ezdxf.addons.drawing import Frontend, RenderContext  # type: ignore[import-untyped]
        from ezdxf.addons.drawing.matplotlib import MatplotlibBackend  # type: ignore[import-untyped]
        from matplotlib.backends.backend_agg import FigureCanvasAgg  # type: ignore[import-untyped]
        from matplotlib.figure import Figure  # type: ignore[import-untyped]
    except ImportError:
        return None

    doc = ezdxf.readfile(str(src_path))
    ctx = RenderContext(doc)
    palette = DXF_PREVIEW_LAYER_COLORS if layer_colors is None else layer_colors
    for lname, hex_color in palette.items():
        key = lname.lower()
        if key in ctx.layers:
            ctx.layers[key].color = hex_color
        elif lname in ctx.layers:
            ctx.layers[lname].color = hex_color

    fig = Figure(figsize=(8.0, 8.0), dpi=dpi, facecolor="white")
    FigureCanvasAgg(fig)
    ax = fig.add_axes((0.02, 0.02, 0.96, 0.96))
    ax.set_facecolor("white")
    backend = MatplotlibBackend(ax)
    try:
        from ezdxf.addons.drawing.config import BackgroundPolicy, Configuration  # type: ignore[import-untyped]

        cfg = Configuration(background_policy=BackgroundPolicy.WHITE)
        Frontend(ctx, backend, config=cfg).draw_layout(doc.modelspace(), finalize=True)
    except ImportError:
        Frontend(ctx, backend).draw_layout(doc.modelspace(), finalize=True)
    ax.set_aspect("equal", adjustable="box")
    ax.autoscale_view()
    ax.axis("off")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(out_path), dpi=dpi, facecolor="white", bbox_inches="tight")
    return out_path
