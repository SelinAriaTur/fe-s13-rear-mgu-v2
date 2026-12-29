"""Parametric SI geometry contract, shared 2D profile engine, and volume calculator."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal, Mapping, Optional, Sequence

from pydantic import BaseModel, ConfigDict, Field, model_validator

from src.config_loader import DesignRequirements


HUB_WEB_LIGHTEN_HOLES: int = 6
HUB_WEB_MIN_WALL_M: float = 0.0015
HUB_WEB_MIN_HOLE_RADIUS_M: float = 0.00025


def compute_hub_web_max_lighten_fraction(
    shaft_outer_diameter_m: float,
    rotor_inner_diameter_m: float,
    *,
    n_holes: int = HUB_WEB_LIGHTEN_HOLES,
    min_wall_m: float = HUB_WEB_MIN_WALL_M,
    min_hole_radius_m: float = HUB_WEB_MIN_HOLE_RADIUS_M,
) -> tuple[float, float]:
    """Return ``(max_achievable_fraction, max_hole_radius_m)`` for an annular hub web.

    Enforces both radial rim clearance and circumferential spoke ligament clearance
    between adjacent circular lightening holes.
    """
    if n_holes < 1:
        raise ValueError(f"n_holes must be >= 1, got {n_holes}.")
    r_in = 0.5 * shaft_outer_diameter_m
    r_out = 0.5 * rotor_inner_diameter_m
    if r_out <= r_in:
        return 0.0, 0.0
    r_mid = 0.5 * (r_in + r_out)
    r_radial_max = 0.5 * (r_out - r_in) - min_wall_m
    r_circ_max = (
        r_mid * math.sin(math.pi / n_holes) - 0.5 * min_wall_m
        if n_holes > 1
        else r_radial_max
    )
    r_hole_max = min(r_radial_max, r_circ_max)
    if r_hole_max < min_hole_radius_m:
        return 0.0, 0.0
    annulus_area = math.pi * (r_out**2 - r_in**2)
    max_area = n_holes * math.pi * (r_hole_max**2)
    return min(max_area / annulus_area, 1.0), r_hole_max


def resolve_hub_web_lighten_geometry(
    shaft_outer_diameter_m: float,
    rotor_inner_diameter_m: float,
    requested_fraction: float,
    *,
    n_holes: int = HUB_WEB_LIGHTEN_HOLES,
    min_wall_m: float = HUB_WEB_MIN_WALL_M,
    min_hole_radius_m: float = HUB_WEB_MIN_HOLE_RADIUS_M,
) -> tuple[float, float, int]:
    """Validate and resolve ``(achieved_fraction, hole_radius_m, n_holes)`` for hub web holes.

    Raises ``ValueError`` when the requested fraction cannot be realized with ``n_holes``
    circular holes respecting ``min_wall_m`` and ``min_hole_radius_m``.
    """
    if not (0.0 <= requested_fraction < 1.0):
        raise ValueError(
            f"hub_web_lighten_fraction must be in [0.0, 1.0), got {requested_fraction}."
        )
    if requested_fraction == 0.0:
        return 0.0, 0.0, n_holes
    max_frac, r_hole_max = compute_hub_web_max_lighten_fraction(
        shaft_outer_diameter_m,
        rotor_inner_diameter_m,
        n_holes=n_holes,
        min_wall_m=min_wall_m,
        min_hole_radius_m=min_hole_radius_m,
    )
    if requested_fraction > max_frac + 1e-9:
        raise ValueError(
            f"Requested hub_web_lighten_fraction={requested_fraction:.4f} exceeds the maximum "
            f"achievable fraction {max_frac:.4f} ({n_holes} holes, "
            f"shaft_od={shaft_outer_diameter_m*1e3:.2f} mm, rotor_id={rotor_inner_diameter_m*1e3:.2f} mm, "
            f"min_wall={min_wall_m*1e3:.2f} mm, max_hole_radius={r_hole_max*1e3:.2f} mm)."
        )
    r_in = 0.5 * shaft_outer_diameter_m
    r_out = 0.5 * rotor_inner_diameter_m
    annulus_area = math.pi * (r_out**2 - r_in**2)
    r_hole = math.sqrt((annulus_area * requested_fraction) / (n_holes * math.pi))
    if r_hole < min_hole_radius_m:
        min_frac = (n_holes * math.pi * (min_hole_radius_m**2)) / annulus_area
        raise ValueError(
            f"Requested hub_web_lighten_fraction={requested_fraction:.6f} yields hole radius "
            f"{r_hole*1e3:.3f} mm < minimum {min_hole_radius_m*1e3:.3f} mm "
            f"(minimum positive fraction={min_frac:.4f}, or set 0.0)."
        )
    return requested_fraction, r_hole, n_holes


class StrictCadModel(BaseModel):
    """Base model forbidding undeclared fields."""

    model_config = ConfigDict(extra="forbid", frozen=False)


class ManufacturingTolerances(StrictCadModel):
    """Manufacturing tolerances in raw SI units for CAD & mass range propagation."""

    stator_od_tol_m: float = Field(default=0.00005, ge=0.0)
    stator_id_tol_m: float = Field(default=0.00005, ge=0.0)
    rotor_od_tol_m: float = Field(default=0.00005, ge=0.0)
    stack_length_tol_m: float = Field(default=0.0005, ge=0.0)
    magnet_thickness_tol_m: float = Field(default=0.00005, ge=0.0)
    magnet_arc_tol_deg: float = Field(default=0.2, ge=0.0)
    sleeve_thickness_tol_m: float = Field(default=0.00005, ge=0.0)
    stacking_factor_tol: float = Field(default=0.015, ge=0.0, le=0.2)
    airgap_eccentricity_pct: float = Field(default=5.0, ge=0.0, le=50.0)


class RadialMotorCadGeometry(StrictCadModel):
    """Complete radial-flux PM motor geometry specification in raw SI units (m, deg)."""

    flux_direction: Literal["radial_inner_rotor", "radial_outer_rotor"]
    rotor_type: Literal["spm_halbach", "spm_radial", "ipm_v", "ipm_delta", "ipm_flat"]
    pole_pairs: int = Field(ge=1)
    num_slots: int = Field(ge=3)
    axial_skew_steps: int = Field(default=1, ge=1)
    total_skew_angle_mech_deg: float = Field(default=0.0, ge=0.0)

    # Radial dimensions (m)
    shaft_inner_diameter_m: float = Field(ge=0.0)
    shaft_outer_diameter_m: float = Field(gt=0.0)
    rotor_inner_diameter_m: float = Field(gt=0.0)
    rotor_outer_diameter_m: float = Field(gt=0.0)
    airgap_mechanical_m: float = Field(gt=0.0)
    stator_bore_sleeve_thickness_m: float = Field(default=0.0, ge=0.0)
    stator_inner_diameter_m: float = Field(gt=0.0)
    stator_outer_diameter_m: float = Field(gt=0.0)
    housing_outer_diameter_m: float = Field(gt=0.0)

    # Axial dimensions (m)
    active_stack_length_m: float = Field(gt=0.0)
    end_winding_overhang_de_m: float = Field(default=0.025, ge=0.0)
    end_winding_overhang_nde_m: float = Field(default=0.025, ge=0.0)
    non_active_axial_allowance_m: float = Field(default=0.03, ge=0.0)
    total_shaft_length_m: Optional[float] = Field(default=None, gt=0.0)
    magnet_axial_segment_length_m: Optional[float] = Field(default=None, gt=0.0)

    # Stator slot profile (m)
    slot_opening_m: float = Field(gt=0.0)
    tooth_tip_height_m: float = Field(gt=0.0)
    slot_wedge_height_m: float = Field(default=0.001, ge=0.0)
    slot_depth_m: float = Field(gt=0.0)
    tooth_width_m: float = Field(gt=0.0)
    slot_corner_fillet_m: float = Field(default=0.0003, ge=0.0)

    # Rotor magnet & sleeve profile (m, ratio)
    magnet_thickness_m: float = Field(gt=0.0)
    magnet_pole_arc_ratio: float = Field(default=0.85, gt=0.0, le=1.0)
    halbach_segments_per_pole: int = Field(default=1, ge=1, le=8)
    halbach_pole_axis_alignment: Literal["joint_centered", "block_centered"] = "joint_centered"
    magnet_corner_chamfer_m: float = Field(default=0.0003, ge=0.0)
    sleeve_thickness_m: float = Field(default=0.0, ge=0.0)

    # IPM pocket parameters (required when rotor_type starts with "ipm_")
    ipm_magnet_width_m: Optional[float] = Field(default=None, gt=0.0)
    ipm_v_angle_deg: float = Field(default=120.0, gt=20.0, lt=180.0)
    ipm_bridge_thickness_m: Optional[float] = Field(default=None, gt=0.0)
    ipm_center_post_thickness_m: float = Field(default=0.002, ge=0.0)

    # Lamination & shaft features
    lamination_thickness_m: float = Field(default=0.00015, gt=0.0)
    stacking_factor_kst: float = Field(default=0.92, gt=0.0, le=1.0)
    rotor_shaft_interface_type: Literal["direct_shrink_fit", "hub_web"] = "direct_shrink_fit"
    hub_web_axial_thickness_m: Optional[float] = Field(default=None, gt=0.0)
    hub_web_lighten_fraction: float = Field(default=0.0, ge=0.0, lt=0.85)
    hub_web_count: int = Field(default=1, ge=1)
    hub_web_axial_spacing_m: Optional[float] = Field(default=None, gt=0.0)
    bearing_journal_diameter_m: Optional[float] = Field(default=None, gt=0.0)
    bearing_span_m: Optional[float] = Field(default=None, gt=0.0)
    keyway_width_m: float = Field(default=0.0, ge=0.0)
    keyway_depth_m: float = Field(default=0.0, ge=0.0)
    tolerances: ManufacturingTolerances = Field(default_factory=ManufacturingTolerances)

    @property
    def resolved_total_shaft_length_m(self) -> float:
        if self.total_shaft_length_m is not None:
            return self.total_shaft_length_m
        return (
            self.active_stack_length_m
            + self.end_winding_overhang_de_m
            + self.end_winding_overhang_nde_m
            + self.non_active_axial_allowance_m
            + 0.04
        )

    @property
    def total_axial_envelope_m(self) -> float:
        return (
            self.active_stack_length_m
            + self.end_winding_overhang_de_m
            + self.end_winding_overhang_nde_m
            + self.non_active_axial_allowance_m
        )

    @property
    def slot_yoke_thickness_m(self) -> float:
        stator_radial_build = 0.5 * (self.stator_outer_diameter_m - self.stator_inner_diameter_m)
        return stator_radial_build - self.slot_depth_m

    @property
    def slot_body_height_m(self) -> float:
        """Radial height (m) of the winding body excluding tooth tip and slot wedge."""
        return self.slot_depth_m - self.tooth_tip_height_m - self.slot_wedge_height_m

    @property
    def has_hub_web(self) -> bool:
        """True when an inner-rotor hub bore exceeds shaft OD and requires a bridging web."""
        return (
            self.flux_direction == "radial_inner_rotor"
            and self.rotor_inner_diameter_m > self.shaft_outer_diameter_m + 1e-4
        )

    @property
    def hub_web_z_centers_m(self) -> tuple[float, ...]:
        """Axial center coordinates (m) of equally spaced rotor hub webs relative to stack center."""
        if not self.has_hub_web or self.hub_web_axial_thickness_m is None:
            return ()
        if self.hub_web_count == 1:
            return (0.0,)
        s = float(self.hub_web_axial_spacing_m) if self.hub_web_axial_spacing_m is not None else 0.0
        pitch = s / (self.hub_web_count - 1)
        return tuple(-0.5 * s + i * pitch for i in range(self.hub_web_count))

    @property
    def hub_web_total_axial_thickness_m(self) -> float:
        """Combined axial thickness (m) of all rotor hub webs."""
        if not self.has_hub_web or self.hub_web_axial_thickness_m is None:
            return 0.0
        return float(self.hub_web_count) * float(self.hub_web_axial_thickness_m)

    @property
    def rotor_core_outer_diameter_m(self) -> float:
        """True rotor core/hub outer diameter (m), excluding SPM magnets and containment sleeve."""
        if not self.rotor_type.startswith("ipm_") and self.flux_direction == "radial_inner_rotor":
            return self.rotor_outer_diameter_m - 2.0 * (self.sleeve_thickness_m + self.magnet_thickness_m)
        return self.rotor_outer_diameter_m

    @property
    def rotor_core_inner_diameter_m(self) -> float:
        """True rotor core/hub inner diameter (m), excluding outer-rotor SPM magnets."""
        if not self.rotor_type.startswith("ipm_") and self.flux_direction == "radial_outer_rotor":
            return self.rotor_inner_diameter_m + 2.0 * self.magnet_thickness_m
        return self.rotor_inner_diameter_m

    @property
    def net_mechanical_airgap_m(self) -> float:
        """Net radial clearance (m) between rotor surface and nearest stator surface (gap minus bore sleeve)."""
        return self.airgap_mechanical_m - self.stator_bore_sleeve_thickness_m

    @model_validator(mode="after")
    def _validate_geometry_invariants(self) -> "RadialMotorCadGeometry":
        if self.shaft_inner_diameter_m >= self.shaft_outer_diameter_m:
            raise ValueError("shaft_inner_diameter_m must be strictly < shaft_outer_diameter_m.")

        if self.stator_bore_sleeve_thickness_m >= self.airgap_mechanical_m:
            raise ValueError("stator_bore_sleeve_thickness_m must be < airgap_mechanical_m.")

        if self.flux_direction == "radial_inner_rotor":
            if not (
                self.shaft_outer_diameter_m
                <= self.rotor_inner_diameter_m
                < self.rotor_outer_diameter_m
                < self.stator_inner_diameter_m
                < self.stator_outer_diameter_m
                <= self.housing_outer_diameter_m
            ):
                raise ValueError(
                    "radial_inner_rotor radial ordering violated: require "
                    "shaft_od <= rotor_id < rotor_od < stator_id < stator_od <= housing_od."
                )
            gap_actual = 0.5 * (self.stator_inner_diameter_m - self.rotor_outer_diameter_m)
            if self.rotor_inner_diameter_m > self.shaft_outer_diameter_m + 1e-4:
                if self.rotor_shaft_interface_type != "hub_web":
                    raise ValueError(
                        f"Floating rotor detected: radial gap between shaft_outer_diameter_m "
                        f"({self.shaft_outer_diameter_m:.5f} m) and rotor_inner_diameter_m "
                        f"({self.rotor_inner_diameter_m:.5f} m) under rotor_shaft_interface_type="
                        f"{self.rotor_shaft_interface_type!r}. Match shaft_outer_diameter_m == "
                        "rotor_inner_diameter_m for 'direct_shrink_fit', or set "
                        "rotor_shaft_interface_type='hub_web' with hub_web_axial_thickness_m."
                    )
                if self.hub_web_axial_thickness_m is None:
                    raise ValueError(
                        "hub_web_axial_thickness_m is required when rotor_shaft_interface_type='hub_web' "
                        "and rotor_inner_diameter_m > shaft_outer_diameter_m."
                    )
                if self.hub_web_axial_thickness_m > self.active_stack_length_m + 1e-9:
                    raise ValueError(
                        f"hub_web_axial_thickness_m ({self.hub_web_axial_thickness_m:.5f} m) must be "
                        f"<= active_stack_length_m ({self.active_stack_length_m:.5f} m)."
                    )
            if self.hub_web_count >= 2:
                if not self.has_hub_web:
                    raise ValueError(
                        f"hub_web_count={self.hub_web_count} requires a radial gap between "
                        "shaft_outer_diameter_m and rotor_inner_diameter_m with "
                        "rotor_shaft_interface_type='hub_web'."
                    )
                if self.hub_web_axial_thickness_m is None or self.hub_web_axial_spacing_m is None:
                    raise ValueError(
                        f"hub_web_count={self.hub_web_count} requires both hub_web_axial_thickness_m "
                        "and hub_web_axial_spacing_m."
                    )
                pitch = self.hub_web_axial_spacing_m / (self.hub_web_count - 1)
                if pitch < self.hub_web_axial_thickness_m + 1e-4:
                    raise ValueError(
                        f"Overlapping hub webs: adjacent center pitch "
                        f"({pitch:.5f} m across {self.hub_web_count} webs) must be >= "
                        f"hub_web_axial_thickness_m + 0.1 mm ({self.hub_web_axial_thickness_m + 1e-4:.5f} m)."
                    )
                if self.hub_web_axial_spacing_m + self.hub_web_axial_thickness_m > self.active_stack_length_m + 1e-9:
                    raise ValueError(
                        f"Multi hub webs extend beyond active_stack_length_m: spacing + thickness "
                        f"({self.hub_web_axial_spacing_m + self.hub_web_axial_thickness_m:.5f} m) > "
                        f"active_stack_length_m ({self.active_stack_length_m:.5f} m)."
                    )
            elif self.hub_web_axial_spacing_m is not None:
                raise ValueError(
                    "hub_web_axial_spacing_m is only valid when hub_web_count >= 2."
                )
        else:
            if self.hub_web_count >= 2:
                raise ValueError(
                    f"hub_web_count={self.hub_web_count} is only valid for radial_inner_rotor hub_web topologies."
                )
            if self.hub_web_axial_spacing_m is not None:
                raise ValueError("hub_web_axial_spacing_m is only valid when hub_web_count >= 2.")
            if not (
                self.shaft_outer_diameter_m
                <= self.stator_inner_diameter_m
                < self.stator_outer_diameter_m
                < self.rotor_inner_diameter_m
                < self.rotor_outer_diameter_m
                <= self.housing_outer_diameter_m
            ):
                raise ValueError(
                    "radial_outer_rotor radial ordering violated: require "
                    "shaft_od <= stator_id < stator_od < rotor_id < rotor_od <= housing_od."
                )
            gap_actual = 0.5 * (self.rotor_inner_diameter_m - self.stator_outer_diameter_m)

        if abs(gap_actual - self.airgap_mechanical_m) > 1e-4:
            raise ValueError(
                f"airgap_mechanical_m ({self.airgap_mechanical_m:.6f} m) disagrees with radial "
                f"diameters ({gap_actual:.6f} m)."
            )

        # Stator yoke & slot body positive clearance checks
        if self.slot_yoke_thickness_m <= 0.001:
            raise ValueError(
                f"Stator back-iron yoke must exceed 1 mm, got {self.slot_yoke_thickness_m * 1e3:.3f} mm."
            )
        if self.slot_depth_m <= (self.tooth_tip_height_m + self.slot_wedge_height_m + 0.0005):
            raise ValueError("slot_depth_m must exceed tooth_tip_height_m + slot_wedge_height_m + 0.5 mm.")

        alpha = math.pi / self.num_slots
        r_si = 0.5 * self.stator_inner_diameter_m
        r_so = 0.5 * self.stator_outer_diameter_m
        if self.flux_direction == "radial_inner_rotor":
            r_slot_inner = r_si + self.tooth_tip_height_m + self.slot_wedge_height_m
            r_slot_outer = r_si + self.slot_depth_m
            r_bore = r_si
        else:
            r_slot_inner = r_so - self.slot_depth_m
            r_slot_outer = r_so - self.tooth_tip_height_m - self.slot_wedge_height_m
            r_bore = r_so

        if 0.5 * self.slot_opening_m >= r_bore * math.sin(alpha) * 0.95:
            raise ValueError("slot_opening_m exceeds available slot pitch at stator bore.")

        y_inner = r_slot_inner * math.tan(alpha) - (0.5 * self.tooth_width_m) / math.cos(alpha)
        y_outer = r_slot_outer * math.tan(alpha) - (0.5 * self.tooth_width_m) / math.cos(alpha)
        if y_inner <= 0.0002 or y_outer <= 0.0002:
            raise ValueError(
                "tooth_width_m leaves non-positive slot body width; reduce tooth_width_m or num_slots."
            )

        rotor_radial_build = 0.5 * (self.rotor_outer_diameter_m - self.rotor_inner_diameter_m)
        is_ipm = self.rotor_type.startswith("ipm_")
        if is_ipm:
            if self.sleeve_thickness_m != 0.0:
                raise ValueError("IPM topologies must have sleeve_thickness_m == 0.0.")
            if self.ipm_magnet_width_m is None or self.ipm_bridge_thickness_m is None:
                raise ValueError("IPM topologies require ipm_magnet_width_m and ipm_bridge_thickness_m.")
            if rotor_radial_build <= (self.magnet_thickness_m + self.ipm_bridge_thickness_m + 0.001):
                raise ValueError("Rotor radial build insufficient for IPM magnet thickness + bridge.")
        elif self.flux_direction == "radial_inner_rotor":
            if self.sleeve_thickness_m <= 0.0:
                raise ValueError("Inner-rotor SPM topologies require sleeve_thickness_m > 0.")
            if rotor_radial_build <= (self.sleeve_thickness_m + self.magnet_thickness_m + 0.001):
                raise ValueError(
                    "Rotor radial build (OD-ID)/2 must exceed sleeve_thickness_m + magnet_thickness_m + 1 mm."
                )
        else:
            if self.sleeve_thickness_m != 0.0:
                raise ValueError("Outer-rotor SPM must have sleeve_thickness_m == 0.0 (retained by rotor ring).")
            if rotor_radial_build <= (self.magnet_thickness_m + 0.001):
                raise ValueError("Outer-rotor radial build must exceed magnet_thickness_m + 1 mm.")

        if self.hub_web_lighten_fraction > 0.0:
            if not self.has_hub_web:
                raise ValueError(
                    "hub_web_lighten_fraction > 0 requires an inner-rotor hub web "
                    "(rotor_inner_diameter_m > shaft_outer_diameter_m)."
                )
            resolve_hub_web_lighten_geometry(
                self.shaft_outer_diameter_m,
                self.rotor_inner_diameter_m,
                self.hub_web_lighten_fraction,
            )

        if self.total_shaft_length_m is not None and self.total_shaft_length_m < self.active_stack_length_m:
            raise ValueError("total_shaft_length_m must be >= active_stack_length_m.")
        if self.bearing_journal_diameter_m is not None:
            if not (self.shaft_inner_diameter_m < self.bearing_journal_diameter_m <= self.shaft_outer_diameter_m):
                raise ValueError(
                    f"bearing_journal_diameter_m ({self.bearing_journal_diameter_m:.5f} m) must satisfy "
                    f"shaft_inner_diameter_m ({self.shaft_inner_diameter_m:.5f} m) < journal <= "
                    f"shaft_outer_diameter_m ({self.shaft_outer_diameter_m:.5f} m)."
                )
        if self.bearing_span_m is not None:
            if not (self.active_stack_length_m < self.bearing_span_m < self.resolved_total_shaft_length_m):
                raise ValueError(
                    f"bearing_span_m ({self.bearing_span_m:.5f} m) must satisfy "
                    f"active_stack_length_m ({self.active_stack_length_m:.5f} m) < span < "
                    f"resolved_total_shaft_length_m ({self.resolved_total_shaft_length_m:.5f} m)."
                )
        return self


@dataclass(frozen=True)
class Point2D:
    x_m: float
    y_m: float


@dataclass(frozen=True)
class LineSegment2D:
    start: Point2D
    end: Point2D


@dataclass(frozen=True)
class ArcSegment2D:
    center: Point2D
    radius_m: float
    start_angle_rad: float
    end_angle_rad: float
    ccw: bool = True

    @property
    def start(self) -> Point2D:
        return Point2D(
            self.center.x_m + self.radius_m * math.cos(self.start_angle_rad),
            self.center.y_m + self.radius_m * math.sin(self.start_angle_rad),
        )

    @property
    def end(self) -> Point2D:
        return Point2D(
            self.center.x_m + self.radius_m * math.cos(self.end_angle_rad),
            self.center.y_m + self.radius_m * math.sin(self.end_angle_rad),
        )


@dataclass(frozen=True)
class Circle2D:
    center: Point2D
    radius_m: float


@dataclass(frozen=True)
class ClosedLoop2D:
    segments: tuple[LineSegment2D | ArcSegment2D, ...]
    label: str = ""
    magnetization_angle_rad: float | None = None


@dataclass(frozen=True)
class CadFileRecord:
    """Metadata record for an exported CAD artifact (STEP or DXF)."""

    filename: str
    relative_path: str
    format: Literal["STEP_AP214", "DXF_R2010", "DXF_R12"]
    units: Literal["mm"]
    subsystem: str
    entity_count: int
    solid_count: int
    volume_m3: float | None
    bbox_min_mm: tuple[float, float, float]
    bbox_max_mm: tuple[float, float, float]
    layers: tuple[str, ...]
    bytes: int
    sha256: str


@dataclass(frozen=True)
class Motor2DProfiles:
    """Shared 2D geometric profiles consumed identically by DXF and STEP exporters."""

    stator_outer_circle: Circle2D
    stator_inner_circle: Circle2D
    stator_lamination_boundary: ClosedLoop2D
    slot_loops: tuple[ClosedLoop2D, ...]
    rotor_outer_circle: Circle2D
    rotor_inner_circle: Circle2D
    rotor_core_outer_circle: Circle2D | None
    rotor_core_inner_circle: Circle2D | None
    magnet_loops: tuple[ClosedLoop2D, ...]
    ipm_pocket_loops: tuple[ClosedLoop2D, ...]
    sleeve_inner_circle: Circle2D | None
    sleeve_outer_circle: Circle2D | None
    shaft_outer_circle: Circle2D
    shaft_inner_circle: Circle2D | None
    bore_sleeve_inner_circle: Circle2D | None
    airgap_ref_circle: Circle2D
    housing_outer_circle: Circle2D


def _rotate_pt(pt: Point2D, angle_rad: float) -> Point2D:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return Point2D(pt.x_m * c - pt.y_m * s, pt.x_m * s + pt.y_m * c)


def _rect_loop(
    cx_m: float,
    cy_m: float,
    length_m: float,
    thickness_m: float,
    tilt_rad: float,
    pole_angle_rad: float,
    mag_angle_local_rad: float,
    label: str,
) -> ClosedLoop2D:
    hl = 0.5 * length_m
    ht = 0.5 * thickness_m
    local_corners = [
        Point2D(-ht, -hl),
        Point2D(ht, -hl),
        Point2D(ht, hl),
        Point2D(-ht, hl),
    ]
    pts: list[Point2D] = []
    for p in local_corners:
        pr = _rotate_pt(p, tilt_rad)
        pt = Point2D(pr.x_m + cx_m, pr.y_m + cy_m)
        pts.append(_rotate_pt(pt, pole_angle_rad))
    segs = tuple(LineSegment2D(pts[i], pts[(i + 1) % 4]) for i in range(4))
    return ClosedLoop2D(
        segments=segs,
        label=label,
        magnetization_angle_rad=pole_angle_rad + mag_angle_local_rad,
    )


def _build_single_slot_points(geom: RadialMotorCadGeometry) -> list[Point2D]:
    """Return CCW polygon points (in slot-centered local frame, +X radial) for one stator slot."""
    alpha = math.pi / geom.num_slots
    r_si = 0.5 * geom.stator_inner_diameter_m
    r_so = 0.5 * geom.stator_outer_diameter_m
    y_open = 0.5 * geom.slot_opening_m

    if geom.flux_direction == "radial_inner_rotor":
        x_bore = math.sqrt(max(r_si**2 - y_open**2, 1e-12))
        x_tip = r_si + geom.tooth_tip_height_m
        x_body_start = x_tip + geom.slot_wedge_height_m
        x_bot = r_si + geom.slot_depth_m
        y_body_start = x_body_start * math.tan(alpha) - (0.5 * geom.tooth_width_m) / math.cos(alpha)
        y_bot = x_bot * math.tan(alpha) - (0.5 * geom.tooth_width_m) / math.cos(alpha)
        pts = [
            Point2D(x_bore, -y_open),
            Point2D(x_tip, -y_open),
            Point2D(x_body_start, -y_body_start),
            Point2D(x_bot, -y_bot),
            Point2D(x_bot, y_bot),
            Point2D(x_body_start, y_body_start),
            Point2D(x_tip, y_open),
            Point2D(x_bore, y_open),
        ]
    else:
        x_bore = math.sqrt(max(r_so**2 - y_open**2, 1e-12))
        x_tip = r_so - geom.tooth_tip_height_m
        x_body_start = x_tip - geom.slot_wedge_height_m
        x_bot = r_so - geom.slot_depth_m
        y_body_start = x_body_start * math.tan(alpha) - (0.5 * geom.tooth_width_m) / math.cos(alpha)
        y_bot = x_bot * math.tan(alpha) - (0.5 * geom.tooth_width_m) / math.cos(alpha)
        pts = [
            Point2D(x_bore, y_open),
            Point2D(x_tip, y_open),
            Point2D(x_body_start, y_body_start),
            Point2D(x_bot, y_bot),
            Point2D(x_bot, -y_bot),
            Point2D(x_body_start, -y_body_start),
            Point2D(x_tip, -y_open),
            Point2D(x_bore, -y_open),
        ]
    return pts


def _build_stator_lamination_boundary(geom: RadialMotorCadGeometry) -> ClosedLoop2D:
    """Build unified single closed loop for the slotted stator bore/outer bore contour."""
    origin = Point2D(0.0, 0.0)
    r_bore = 0.5 * (
        geom.stator_inner_diameter_m
        if geom.flux_direction == "radial_inner_rotor"
        else geom.stator_outer_diameter_m
    )
    local_pts = _build_single_slot_points(geom)
    # Remove duplicate bore closing edge; trace slot interior then bore arc to next slot.
    # For radial_outer_rotor, traverse the slot contour from -y_open to +y_open so the
    # CCW outer-bore tooth-tip arc spans [theta_k + theta_open, (k+1)*slot_pitch - theta_open].
    boundary_pts = (
        local_pts if geom.flux_direction == "radial_inner_rotor" else list(reversed(local_pts))
    )
    slot_pitch = 2.0 * math.pi / geom.num_slots

    segments: list[LineSegment2D | ArcSegment2D] = []
    for k in range(geom.num_slots):
        theta_k = k * slot_pitch
        rot_pts = [_rotate_pt(p, theta_k) for p in boundary_pts]
        for idx in range(len(rot_pts) - 1):
            segments.append(LineSegment2D(rot_pts[idx], rot_pts[idx + 1]))
        p_end_k = rot_pts[-1]
        p_start_next = _rotate_pt(boundary_pts[0], (k + 1) * slot_pitch)
        a_start = math.atan2(p_end_k.y_m, p_end_k.x_m)
        a_end = math.atan2(p_start_next.y_m, p_start_next.x_m)
        # Ensure shortest positive CCW arc delta around circle
        delta = (a_end - a_start) % (2.0 * math.pi)
        segments.append(
            ArcSegment2D(
                center=origin,
                radius_m=r_bore,
                start_angle_rad=a_start,
                end_angle_rad=a_start + delta,
                ccw=True,
            )
        )
    return ClosedLoop2D(segments=tuple(segments), label="stator_bore_slotted_contour")


def build_motor_2d_profiles(geom: RadialMotorCadGeometry) -> Motor2DProfiles:
    """Build exact shared 2D profiles for both DXF and STEP generation."""
    origin = Point2D(0.0, 0.0)
    r_si = 0.5 * geom.stator_inner_diameter_m
    r_so = 0.5 * geom.stator_outer_diameter_m
    r_ri = 0.5 * geom.rotor_inner_diameter_m
    r_ro = 0.5 * geom.rotor_outer_diameter_m

    slot_pts_local = _build_single_slot_points(geom)
    slot_loops: list[ClosedLoop2D] = []
    for k in range(geom.num_slots):
        theta_k = k * (2.0 * math.pi / geom.num_slots)
        rpts = [_rotate_pt(p, theta_k) for p in slot_pts_local]
        segs = tuple(LineSegment2D(rpts[i], rpts[(i + 1) % len(rpts)]) for i in range(len(rpts)))
        slot_loops.append(ClosedLoop2D(segments=segs, label=f"slot_{k+1:02d}"))

    stator_lam_boundary = _build_stator_lamination_boundary(geom)

    # Magnet and rotor core rings
    n_poles = 2 * geom.pole_pairs
    pole_pitch = 2.0 * math.pi / n_poles
    magnet_loops: list[ClosedLoop2D] = []
    ipm_pocket_loops: list[ClosedLoop2D] = []
    sleeve_inner: Circle2D | None = None
    sleeve_outer: Circle2D | None = None
    rotor_core_outer: Circle2D | None = None
    rotor_core_inner: Circle2D | None = None

    rotor_core_inner = Circle2D(origin, 0.5 * geom.rotor_core_inner_diameter_m)
    rotor_core_outer = Circle2D(origin, 0.5 * geom.rotor_core_outer_diameter_m)

    is_ipm = geom.rotor_type.startswith("ipm_")
    if not is_ipm:
        if geom.flux_direction == "radial_inner_rotor":
            r_mag_out = r_ro - geom.sleeve_thickness_m
            r_mag_in = r_mag_out - geom.magnet_thickness_m
            sleeve_inner = Circle2D(origin, r_mag_out)
            sleeve_outer = Circle2D(origin, r_ro)
        else:
            r_mag_in = r_ri
            r_mag_out = r_ri + geom.magnet_thickness_m

        n_seg = geom.halbach_segments_per_pole if geom.rotor_type == "spm_halbach" else 1
        pole_arc = pole_pitch * geom.magnet_pole_arc_ratio
        seg_arc = pole_arc / n_seg
        # Leave tiny tangential gap between multi-segment Halbach blocks so CAD solids remain separate
        tiny_gap_rad = 0.0002 if n_seg > 1 else 0.0

        for p_idx in range(n_poles):
            pole_center = p_idx * pole_pitch
            polarity = 1.0 if (p_idx % 2 == 0) else -1.0
            for s_idx in range(n_seg):
                a0 = pole_center - 0.5 * pole_arc + s_idx * seg_arc + 0.5 * tiny_gap_rad
                a1 = pole_center - 0.5 * pole_arc + (s_idx + 1) * seg_arc - 0.5 * tiny_gap_rad
                a_mid = 0.5 * (a0 + a1)
                p_in_0 = Point2D(r_mag_in * math.cos(a0), r_mag_in * math.sin(a0))
                p_out_0 = Point2D(r_mag_out * math.cos(a0), r_mag_out * math.sin(a0))
                p_out_1 = Point2D(r_mag_out * math.cos(a1), r_mag_out * math.sin(a1))
                p_in_1 = Point2D(r_mag_in * math.cos(a1), r_mag_in * math.sin(a1))
                segs = (
                    LineSegment2D(p_in_0, p_out_0),
                    ArcSegment2D(origin, r_mag_out, a0, a1, ccw=True),
                    LineSegment2D(p_out_1, p_in_1),
                    ArcSegment2D(origin, r_mag_in, a1, a0, ccw=False),
                )
                if n_seg == 1:
                    mag_angle = a_mid if polarity > 0 else (a_mid + math.pi)
                else:
                    # Discrete Halbach rotation across pole: -offset concentrates outward (inner rotor),
                    # +offset concentrates inward toward stator bore (outer rotor).
                    # Pole-axis alignment only affects even n_seg (odd n_seg always centers on the middle block):
                    # - "joint_centered": outward pole axis lies on the block joint between segments
                    #   (e.g. +/-45 deg for n_seg = 2).
                    # - "block_centered": outward pole axis lies at the center of block s_idx = n_seg // 2
                    #   (e.g. 0, -90, -180, -270 deg for inner rotor n_seg = 2).
                    if geom.halbach_pole_axis_alignment == "block_centered" and n_seg % 2 == 0:
                        offset_frac = (s_idx - (n_seg // 2)) / n_seg
                    else:
                        offset_frac = (s_idx + 0.5) / n_seg - 0.5
                    halbach_sign = -1.0 if geom.flux_direction == "radial_inner_rotor" else 1.0
                    mag_angle = (
                        a_mid + halbach_sign * offset_frac * math.pi + (0.0 if polarity > 0 else math.pi)
                    )
                magnet_loops.append(
                    ClosedLoop2D(
                        segments=segs,
                        label=f"mag_p{p_idx+1}_s{s_idx+1}",
                        magnetization_angle_rad=mag_angle,
                    )
                )
    else:
        bridge = geom.ipm_bridge_thickness_m or 0.001
        w_mag = geom.ipm_magnet_width_m or 0.012
        t_mag = geom.magnet_thickness_m
        r_limit = (r_ro - bridge) if geom.flux_direction == "radial_inner_rotor" else (r_ri + bridge)

        for p_idx in range(n_poles):
            pole_angle = p_idx * pole_pitch
            pol = 0.0 if (p_idx % 2 == 0) else math.pi
            pol_dir = pol if geom.flux_direction == "radial_inner_rotor" else (pol + math.pi)
            if geom.rotor_type == "ipm_flat":
                hw = 0.5 * w_mag
                if geom.flux_direction == "radial_inner_rotor":
                    x_outer = math.sqrt(max(r_limit**2 - hw**2, (r_ri + t_mag + 0.001) ** 2))
                    cx = x_outer - 0.5 * t_mag
                else:
                    cx = r_limit + 0.5 * t_mag
                loop = _rect_loop(
                    cx_m=cx,
                    cy_m=0.0,
                    length_m=w_mag,
                    thickness_m=t_mag,
                    tilt_rad=0.0,
                    pole_angle_rad=pole_angle,
                    mag_angle_local_rad=pol_dir,
                    label=f"ipm_flat_p{p_idx+1}",
                )
                magnet_loops.append(loop)
                ipm_pocket_loops.append(loop)
            else:
                half_v = math.radians(0.5 * geom.ipm_v_angle_deg)
                c_post = max(geom.ipm_center_post_thickness_m, 0.001)
                hl = 0.5 * w_mag
                ht = 0.5 * t_mag
                for side in (-1.0, 1.0):
                    if geom.flux_direction == "radial_inner_rotor":
                        tilt_rad = -side * (0.5 * math.pi - half_v)
                        mag_local = pol + tilt_rad
                    else:
                        tilt_rad = side * (0.5 * math.pi - half_v)
                        mag_local = math.pi + pol + tilt_rad
                    corners_rot = [
                        _rotate_pt(Point2D(sx * ht, sy * hl), tilt_rad)
                        for sx in (-1.0, 1.0)
                        for sy in (-1.0, 1.0)
                    ]
                    max_dy = max(abs(c.y_m) for c in corners_rot)
                    cy = side * (0.5 * c_post + max_dy)
                    if geom.flux_direction == "radial_inner_rotor":
                        cx = min(
                            math.sqrt(max(r_limit**2 - (cy + c.y_m) ** 2, (r_ri + 0.002) ** 2)) - c.x_m
                            for c in corners_rot
                        )
                    else:
                        cx = max(
                            math.sqrt(max(r_limit**2 - (cy + c.y_m) ** 2, 1e-6)) - c.x_m
                            for c in corners_rot
                        )
                    loop = _rect_loop(
                        cx_m=cx,
                        cy_m=cy,
                        length_m=w_mag,
                        thickness_m=t_mag,
                        tilt_rad=tilt_rad,
                        pole_angle_rad=pole_angle,
                        mag_angle_local_rad=mag_local,
                        label=f"ipm_v_p{p_idx+1}_{'p' if side > 0 else 'n'}",
                    )
                    magnet_loops.append(loop)
                    ipm_pocket_loops.append(loop)

                if geom.rotor_type == "ipm_delta":
                    # Add outer tangential bridge magnet bar
                    w_outer = 0.65 * w_mag
                    hw = 0.5 * w_outer
                    cx_d = (
                        math.sqrt(max(r_limit**2 - hw**2, (r_ri + 0.8 * t_mag + 0.002) ** 2)) - 0.4 * t_mag
                        if geom.flux_direction == "radial_inner_rotor"
                        else r_limit + 0.4 * t_mag
                    )
                    loop_d = _rect_loop(
                        cx_m=cx_d,
                        cy_m=0.0,
                        length_m=w_outer,
                        thickness_m=0.8 * t_mag,
                        tilt_rad=0.0,
                        pole_angle_rad=pole_angle,
                        mag_angle_local_rad=pol_dir,
                        label=f"ipm_delta_outer_p{p_idx+1}",
                    )
                    magnet_loops.append(loop_d)
                    ipm_pocket_loops.append(loop_d)

    shaft_outer = Circle2D(origin, 0.5 * geom.shaft_outer_diameter_m)
    shaft_inner = (
        Circle2D(origin, 0.5 * geom.shaft_inner_diameter_m)
        if geom.shaft_inner_diameter_m > 0.0
        else None
    )

    if geom.flux_direction == "radial_inner_rotor":
        r_gap_mid = 0.5 * (r_ro + r_si)
        bore_sleeve = (
            Circle2D(origin, r_si - geom.stator_bore_sleeve_thickness_m)
            if geom.stator_bore_sleeve_thickness_m > 0.0
            else None
        )
    else:
        r_gap_mid = 0.5 * (r_so + r_ri)
        bore_sleeve = (
            Circle2D(origin, r_so + geom.stator_bore_sleeve_thickness_m)
            if geom.stator_bore_sleeve_thickness_m > 0.0
            else None
        )

    return Motor2DProfiles(
        stator_outer_circle=Circle2D(origin, r_so),
        stator_inner_circle=Circle2D(origin, r_si),
        stator_lamination_boundary=stator_lam_boundary,
        slot_loops=tuple(slot_loops),
        rotor_outer_circle=Circle2D(origin, r_ro),
        rotor_inner_circle=Circle2D(origin, r_ri),
        rotor_core_outer_circle=rotor_core_outer,
        rotor_core_inner_circle=rotor_core_inner,
        magnet_loops=tuple(magnet_loops),
        ipm_pocket_loops=tuple(ipm_pocket_loops),
        sleeve_inner_circle=sleeve_inner,
        sleeve_outer_circle=sleeve_outer,
        shaft_outer_circle=shaft_outer,
        shaft_inner_circle=shaft_inner,
        bore_sleeve_inner_circle=bore_sleeve,
        airgap_ref_circle=Circle2D(origin, r_gap_mid),
        housing_outer_circle=Circle2D(origin, 0.5 * geom.housing_outer_diameter_m),
    )


def _polygon_area(pts: list[Point2D]) -> float:
    area = 0.0
    for i in range(len(pts)):
        p0 = pts[i]
        p1 = pts[(i + 1) % len(pts)]
        area += p0.x_m * p1.y_m - p1.x_m * p0.y_m
    return 0.5 * abs(area)


def compute_geometry_volumes_m3(
    geom: RadialMotorCadGeometry,
    k_cu_net: float = 0.55,
    *,
    l_ew_per_turn_m: float | None = None,
    a_cu_slot_m2: float | None = None,
) -> dict[str, float]:
    """Compute analytical SI volumes (m^3) for all active and structural motor subsystems."""
    if not (0.0 < k_cu_net <= 1.0):
        raise ValueError(f"k_cu_net must be in (0, 1], got {k_cu_net}")

    l_stk = geom.active_stack_length_m
    r_si = 0.5 * geom.stator_inner_diameter_m
    r_so = 0.5 * geom.stator_outer_diameter_m
    r_ri = 0.5 * geom.rotor_inner_diameter_m
    r_ro = 0.5 * geom.rotor_outer_diameter_m
    r_sh_in = 0.5 * geom.shaft_inner_diameter_m
    r_sh_out = 0.5 * geom.shaft_outer_diameter_m
    r_hs_out = 0.5 * geom.housing_outer_diameter_m

    slot_area_one = _polygon_area(_build_single_slot_points(geom))
    slot_area_total = geom.num_slots * slot_area_one
    stator_annulus_area = math.pi * (r_so**2 - r_si**2)
    stator_core_gross_area = max(stator_annulus_area - slot_area_total, 0.0)

    # Magnet & sleeve areas
    n_poles = 2 * geom.pole_pairs
    is_ipm = geom.rotor_type.startswith("ipm_")
    if not is_ipm:
        if geom.flux_direction == "radial_inner_rotor":
            r_mag_out = r_ro - geom.sleeve_thickness_m
            r_mag_in = r_mag_out - geom.magnet_thickness_m
            sleeve_area = math.pi * (r_ro**2 - r_mag_out**2)
            rotor_core_area = math.pi * (r_mag_in**2 - r_ri**2)
        else:
            r_mag_in = r_ri
            r_mag_out = r_ri + geom.magnet_thickness_m
            sleeve_area = 0.0
            rotor_core_area = math.pi * (r_ro**2 - r_mag_out**2)
        magnet_area = geom.magnet_pole_arc_ratio * math.pi * (r_mag_out**2 - r_mag_in**2)
    else:
        sleeve_area = 0.0
        w_mag = geom.ipm_magnet_width_m or 0.012
        if geom.rotor_type == "ipm_flat":
            mag_per_pole = w_mag * geom.magnet_thickness_m
        elif geom.rotor_type == "ipm_v":
            mag_per_pole = 2.0 * w_mag * geom.magnet_thickness_m
        else:
            mag_per_pole = 2.0 * w_mag * geom.magnet_thickness_m + (0.65 * w_mag) * (0.8 * geom.magnet_thickness_m)
        magnet_area = n_poles * mag_per_pole
        rotor_core_area = max(math.pi * (r_ro**2 - r_ri**2) - magnet_area, 0.0)

    if geom.has_hub_web and geom.hub_web_axial_thickness_m is not None:
        achieved_lighten_frac, _, _ = resolve_hub_web_lighten_geometry(
            geom.shaft_outer_diameter_m,
            geom.rotor_inner_diameter_m,
            geom.hub_web_lighten_fraction,
        )
        rotor_hub_web_vol = (
            math.pi
            * (r_ri**2 - r_sh_out**2)
            * geom.hub_web_total_axial_thickness_m
            * (1.0 - achieved_lighten_frac)
        )
    else:
        rotor_hub_web_vol = 0.0

    # Copper volumes: prefer explicit 3D end-turn length and slot copper area when provided
    l_ew_avg = 0.5 * (geom.end_winding_overhang_de_m + geom.end_winding_overhang_nde_m)
    cu_area_total = (
        geom.num_slots * a_cu_slot_m2 if a_cu_slot_m2 is not None else slot_area_total * k_cu_net
    )
    active_cu_vol = cu_area_total * l_stk
    if l_ew_per_turn_m is not None:
        end_winding_cu_vol = cu_area_total * (0.5 * l_ew_per_turn_m)
    else:
        end_winding_cu_vol = cu_area_total * (2.0 * l_ew_avg * 1.15)
    insulation_vol = max(slot_area_total - cu_area_total, 0.0) * (l_stk + 1.5 * l_ew_avg)

    if geom.bearing_journal_diameter_m is not None and geom.bearing_journal_diameter_m < geom.shaft_outer_diameter_m:
        r_j = 0.5 * geom.bearing_journal_diameter_m
        l_tot_sh = geom.resolved_total_shaft_length_m
        l_center = (
            geom.bearing_span_m
            if geom.bearing_span_m is not None
            else min(l_tot_sh, l_stk + 0.02)
        )
        l_ends = max(0.0, l_tot_sh - l_center)
        shaft_vol = (
            math.pi * (r_sh_out**2 - r_sh_in**2) * l_center
            + math.pi * (r_j**2 - r_sh_in**2) * l_ends
        )
    else:
        shaft_vol = math.pi * (r_sh_out**2 - r_sh_in**2) * geom.resolved_total_shaft_length_m

    housing_area = (
        math.pi * (r_hs_out**2 - r_so**2)
        if geom.flux_direction == "radial_inner_rotor"
        else math.pi * (r_hs_out**2 - r_ro**2)
    )

    return {
        "stator_core_gross": stator_core_gross_area * l_stk,
        "stator_core_steel_net": stator_core_gross_area * l_stk * geom.stacking_factor_kst,
        "rotor_core": rotor_core_area * l_stk,
        "rotor_hub_web": rotor_hub_web_vol,
        "magnets": magnet_area * l_stk,
        "rotor_sleeve": sleeve_area * l_stk,
        "shaft": shaft_vol,
        "slot_total": slot_area_total * l_stk,
        "active_copper": active_cu_vol,
        "end_winding_copper": end_winding_cu_vol,
        "slot_insulation_and_potting": insulation_vol,
        "housing_envelope": max(housing_area, 0.0) * geom.total_axial_envelope_m,
    }


@dataclass(frozen=True)
class CadMagnetBlock:
    """Single magnet block geometry & magnetisation angles extracted directly from the CAD model."""

    index: int
    label: str
    theta_center_deg: float
    a0_deg: float
    a1_deg: float
    m_angle_from_radial_deg: float
    m_global_angle_deg: float
    radial_component: float


@dataclass(frozen=True)
class CadVsFeaParityResult:
    """Parity audit comparing CAD radii, slot area, and magnetisation angles against 2D FEA."""

    passed: bool | None
    max_radius_err_m: float
    slot_area_rel_err_pct: float | None
    checked_radii: dict[str, tuple[float, float]]
    errors: tuple[str, ...]
    max_magnetization_angle_err_deg: float | None = None
    checked_magnet_segments: int = 0
    magnet_angles_verified: bool = False


def angle_diff_mod360_deg(a_deg: float, b_deg: float) -> float:
    """Return signed angular difference ``a_deg - b_deg`` wrapped to ``[-180, 180)`` deg."""
    return ((a_deg - b_deg + 180.0) % 360.0) - 180.0


_angle_diff_mod360_deg = angle_diff_mod360_deg


def magnet_loop_center_angle_deg(loop: ClosedLoop2D) -> float:
    """Return angular center of a magnet 2D loop in ``[0, 360)`` deg."""
    if len(loop.segments) >= 2 and isinstance(loop.segments[1], ArcSegment2D):
        arc = loop.segments[1]
        return math.degrees(0.5 * (arc.start_angle_rad + arc.end_angle_rad)) % 360.0
    pts: list[Point2D] = []
    for seg in loop.segments:
        pts.append(seg.start)
        pts.append(seg.end)
    cx = sum(p.x_m for p in pts) / len(pts)
    cy = sum(p.y_m for p in pts) / len(pts)
    return math.degrees(math.atan2(cy, cx)) % 360.0


_magnet_loop_center_angle_deg = magnet_loop_center_angle_deg


def _magnet_loop_span_deg(loop: ClosedLoop2D) -> tuple[float, float]:
    """Return angular span ``(a0_deg, a1_deg)`` in degrees around the loop center."""
    if len(loop.segments) >= 2 and isinstance(loop.segments[1], ArcSegment2D):
        arc = loop.segments[1]
        return math.degrees(arc.start_angle_rad), math.degrees(arc.end_angle_rad)
    c_deg = magnet_loop_center_angle_deg(loop)
    offsets: list[float] = []
    for seg in loop.segments:
        for pt in (seg.start, seg.end):
            ang = math.degrees(math.atan2(pt.y_m, pt.x_m))
            offsets.append(angle_diff_mod360_deg(ang, c_deg))
    return c_deg + min(offsets), c_deg + max(offsets)


def extract_cad_magnet_blocks(geom: RadialMotorCadGeometry) -> tuple[CadMagnetBlock, ...]:
    """Extract canonical magnetisation direction metadata for every magnet block from CAD."""
    profiles = build_motor_2d_profiles(geom)
    blocks: list[CadMagnetBlock] = []
    for idx, lp in enumerate(profiles.magnet_loops):
        if lp.magnetization_angle_rad is None:
            raise ValueError(f"CAD magnet loop {lp.label!r} is missing magnetization_angle_rad.")
        c_deg = magnet_loop_center_angle_deg(lp)
        a0_deg, a1_deg = _magnet_loop_span_deg(lp)
        m_glob_deg = math.degrees(lp.magnetization_angle_rad) % 360.0
        m_rel_deg = angle_diff_mod360_deg(m_glob_deg, c_deg)
        blocks.append(
            CadMagnetBlock(
                index=idx,
                label=lp.label,
                theta_center_deg=c_deg,
                a0_deg=a0_deg,
                a1_deg=a1_deg,
                m_angle_from_radial_deg=m_rel_deg,
                m_global_angle_deg=m_glob_deg,
                radial_component=math.cos(math.radians(m_rel_deg)),
            )
        )
    return tuple(blocks)


def verify_cad_matches_fea_geometry(
    geom: RadialMotorCadGeometry,
    fea_radii_m: dict[str, float],
    *,
    fea_slot_area_m2: float | None = None,
    radius_tol_m: float = 5e-5,
    area_rel_tol: float = 0.01,
    fea_magnet_segments: Sequence[Mapping[str, float | int]] | None = None,
    magnet_center_tol_deg: float = 0.25,
    magnet_angle_tol_deg: float = 0.1,
) -> CadVsFeaParityResult:
    """Verify CAD radii, slot area, and per-magnet global magnetisation angles against 2D FEA.

    For PM rotors, omitting ``fea_magnet_segments`` leaves ``magnet_angles_verified=False``
    and returns ``passed=None`` (unset, so Gate 7 stays ``PENDING``) whenever radii/area
    checks pass, rather than returning ``passed=True`` without verifying magnet directions.
    """
    r_si = 0.5 * geom.stator_inner_diameter_m
    r_so = 0.5 * geom.stator_outer_diameter_m
    r_ri = 0.5 * geom.rotor_inner_diameter_m
    r_ro = 0.5 * geom.rotor_outer_diameter_m

    if geom.flux_direction == "radial_inner_rotor":
        cad_body_start = r_si + geom.tooth_tip_height_m + geom.slot_wedge_height_m
        cad_slot_bot = r_si + geom.slot_depth_m
        cad_bore_sleeve = r_si - geom.stator_bore_sleeve_thickness_m
    else:
        cad_body_start = r_so - geom.tooth_tip_height_m - geom.slot_wedge_height_m
        cad_slot_bot = r_so - geom.slot_depth_m
        cad_bore_sleeve = r_so + geom.stator_bore_sleeve_thickness_m

    alias_to_cad: dict[str, float] = {
        "r_stator_bore": r_si,
        "r_si": r_si,
        "r_slot_body_start": cad_body_start,
        "r_lip_out": cad_body_start,
        "r_slot_bot": cad_slot_bot,
        "r_stator_od": r_so,
        "r_so": r_so,
        "r_rotor_od": r_ro,
        "r_sl_out": r_ro,
        "r_ro": r_ro,
        "r_rotor_id": r_ri,
        "r_hub_in": r_ri,
        "r_ri": r_ri,
        "r_bore_sleeve_in": cad_bore_sleeve,
    }

    checked: dict[str, tuple[float, float]] = {}
    errors: list[str] = []
    max_err = 0.0
    for key, fea_val in fea_radii_m.items():
        if key not in alias_to_cad:
            continue
        cad_val = alias_to_cad[key]
        checked[key] = (cad_val, float(fea_val))
        err = abs(cad_val - float(fea_val))
        max_err = max(max_err, err)
        if err > radius_tol_m:
            errors.append(
                f"Radius mismatch for {key}: CAD={cad_val*1e3:.3f} mm vs FEA={float(fea_val)*1e3:.3f} mm "
                f"(|err|={err*1e3:.3f} mm > {radius_tol_m*1e3:.3f} mm)."
            )

    area_err_pct: float | None = None
    if fea_slot_area_m2 is not None:
        if fea_slot_area_m2 <= 0.0:
            raise ValueError(f"fea_slot_area_m2 must be > 0, got {fea_slot_area_m2}.")
        cad_slot_area = _polygon_area(_build_single_slot_points(geom))
        area_err_pct = abs(cad_slot_area - fea_slot_area_m2) / fea_slot_area_m2 * 100.0
        if (area_err_pct / 100.0) > area_rel_tol:
            errors.append(
                f"Single-slot area mismatch: CAD={cad_slot_area*1e6:.2f} mm^2 vs "
                f"FEA={fea_slot_area_m2*1e6:.2f} mm^2 ({area_err_pct:.2f}% > {area_rel_tol*100.0:.2f}%)."
            )

    max_mag_angle_err_deg: float | None = None
    checked_magnet_segments = 0
    magnet_angles_verified = False

    if fea_magnet_segments is not None:
        cad_blocks = extract_cad_magnet_blocks(geom)
        if len(fea_magnet_segments) == 0:
            errors.append("fea_magnet_segments is empty; expected metadata for every magnet segment.")
        elif len(fea_magnet_segments) != len(cad_blocks):
            errors.append(
                f"Magnet segment count mismatch: FEA has {len(fea_magnet_segments)} segments "
                f"but CAD has {len(cad_blocks)}."
            )
        else:
            used_cad_indices: set[int] = set()
            max_mag_angle_err_deg = 0.0
            mag_errors_before = len(errors)
            for pos, seg in enumerate(fea_magnet_segments):
                seg_idx = seg.get("index", pos)
                if "theta_center_deg" not in seg or "m_global_angle_deg" not in seg:
                    errors.append(
                        f"FEA magnet segment {seg_idx} missing required field(s) "
                        "(require theta_center_deg and m_global_angle_deg)."
                    )
                    continue
                fea_center_deg = float(seg["theta_center_deg"]) % 360.0
                best_block: CadMagnetBlock | None = None
                best_cdiff = float("inf")
                for blk in cad_blocks:
                    cdiff = abs(angle_diff_mod360_deg(blk.theta_center_deg, fea_center_deg))
                    if cdiff < best_cdiff:
                        best_cdiff = cdiff
                        best_block = blk
                if best_block is None or best_cdiff > magnet_center_tol_deg:
                    errors.append(
                        f"Magnet segment {seg_idx} at theta_center={fea_center_deg:.2f} deg has no CAD block "
                        f"within {magnet_center_tol_deg:.2f} deg (nearest diff={best_cdiff:.3f} deg)."
                    )
                    continue
                if best_block.index in used_cad_indices:
                    errors.append(
                        f"Magnet segment {seg_idx} at theta_center={fea_center_deg:.2f} deg duplicated "
                        f"match to CAD block {best_block.label}."
                    )
                    continue
                used_cad_indices.add(best_block.index)
                checked_magnet_segments += 1
                fea_m_global_deg = float(seg["m_global_angle_deg"])
                err = abs(angle_diff_mod360_deg(best_block.m_global_angle_deg, fea_m_global_deg))
                if "m_angle_from_radial_deg" in seg:
                    fea_m_rel_deg = float(seg["m_angle_from_radial_deg"])
                    err_rel = abs(angle_diff_mod360_deg(best_block.m_angle_from_radial_deg, fea_m_rel_deg))
                    err = max(err, err_rel)
                max_mag_angle_err_deg = max(max_mag_angle_err_deg, err)
                if err > magnet_angle_tol_deg:
                    fea_rel_str = (
                        f"{float(seg['m_angle_from_radial_deg']):+.2f}"
                        if "m_angle_from_radial_deg" in seg
                        else "n/a"
                    )
                    errors.append(
                        f"Magnetisation angle mismatch for seg {seg_idx} ({best_block.label}) at "
                        f"theta_center={fea_center_deg:.2f} deg: "
                        f"CAD global={best_block.m_global_angle_deg:.2f} deg (rel={best_block.m_angle_from_radial_deg:+.2f} deg) "
                        f"vs FEA global={fea_m_global_deg:.2f} deg (rel={fea_rel_str} deg), "
                        f"|err|={err:.3f} deg > {magnet_angle_tol_deg:.3f} deg."
                    )
            magnet_angles_verified = (
                len(errors) == mag_errors_before and checked_magnet_segments == len(cad_blocks)
            )

    if errors:
        passed: bool | None = False
    elif fea_magnet_segments is None:
        # PM rotors cannot report parity PASS without verified per-magnet angles.
        passed = None
    else:
        passed = magnet_angles_verified

    return CadVsFeaParityResult(
        passed=passed,
        max_radius_err_m=max_err,
        slot_area_rel_err_pct=area_err_pct,
        checked_radii=checked,
        errors=tuple(errors),
        max_magnetization_angle_err_deg=max_mag_angle_err_deg,
        checked_magnet_segments=checked_magnet_segments,
        magnet_angles_verified=magnet_angles_verified,
    )


def build_cad_geometry_from_config(
    cfg: DesignRequirements,
    pole_pairs: int,
    num_slots: int,
    stator_outer_diameter_m: float,
    stator_inner_diameter_m: float,
    rotor_outer_diameter_m: float,
    rotor_inner_diameter_m: float,
    active_stack_length_m: float,
    slot_opening_m: float,
    tooth_tip_height_m: float,
    slot_depth_m: float | None = None,
    tooth_width_m: float = 0.0,
    magnet_thickness_m: float = 0.0,
    magnet_pole_arc_ratio: float = 0.85,
    halbach_segments_per_pole: int | None = None,
    halbach_pole_axis_alignment: Literal["joint_centered", "block_centered"] = "joint_centered",
    sleeve_thickness_m: float | None = None,
    ipm_magnet_width_m: float | None = None,
    ipm_v_angle_deg: float = 120.0,
    ipm_bridge_thickness_m: float | None = None,
    shaft_outer_diameter_m: float | None = None,
    slot_body_height_m: float | None = None,
    rotor_shaft_interface_type: Literal["direct_shrink_fit", "hub_web"] = "direct_shrink_fit",
    hub_web_axial_thickness_m: float | None = None,
    hub_web_lighten_fraction: float = 0.0,
    hub_web_count: int = 1,
    hub_web_axial_spacing_m: float | None = None,
    bearing_journal_diameter_m: float | None = None,
    bearing_span_m: float | None = None,
    tolerances: ManufacturingTolerances | None = None,
) -> RadialMotorCadGeometry:
    """Construct a validated RadialMotorCadGeometry directly from DesignRequirements (v2.3).

    Pass EXACTLY ONE of:
    - ``slot_depth_m``: TOTAL radial depth from stator bore to slot bottom
      (``tooth_tip_height_m + wedge_height_m + slot_body_height_m``).
    - ``slot_body_height_m``: radial height of the winding body ONLY (excluding
      tooth tip and slot wedge); total ``slot_depth_m`` is computed automatically.
    """
    if (slot_depth_m is None) == (slot_body_height_m is None):
        raise ValueError(
            "Provide exactly one of slot_depth_m (full depth incl. tooth tip + wedge) "
            "or slot_body_height_m (winding body only, excl. tooth tip + wedge)."
        )
    env = cfg.regulatory_envelope
    topo = cfg.machine_topology
    wind = cfg.winding_and_cooling
    rotor = cfg.rotor_core_and_shaft
    stator = cfg.stator_steel
    mag = cfg.permanent_magnet

    resolved_slot_depth = (
        slot_depth_m
        if slot_depth_m is not None
        else (tooth_tip_height_m + wind.wedge_height_m + float(slot_body_height_m))
    )

    gap_actual = (
        0.5 * (stator_inner_diameter_m - rotor_outer_diameter_m)
        if topo.flux_direction == "radial_inner_rotor"
        else 0.5 * (rotor_inner_diameter_m - stator_outer_diameter_m)
    )
    net_clearance = gap_actual - wind.stator_bore_sleeve_thickness_m
    if net_clearance < env.mechanical_airgap_min_m - 1e-6:
        raise ValueError(
            f"Net mechanical airgap clearance {net_clearance:.6f} m "
            f"(iron-to-rotor gap {gap_actual:.6f} m - bore sleeve {wind.stator_bore_sleeve_thickness_m:.6f} m) "
            f"< regulatory floor {env.mechanical_airgap_min_m:.6f} m."
        )
    if shaft_outer_diameter_m is not None:
        resolved_shaft_od = shaft_outer_diameter_m
    elif (
        topo.flux_direction == "radial_inner_rotor"
        and rotor_shaft_interface_type == "direct_shrink_fit"
        and rotor_inner_diameter_m >= rotor.shaft_outer_diameter_min_m - 1e-9
    ):
        resolved_shaft_od = rotor_inner_diameter_m
    else:
        resolved_shaft_od = rotor.shaft_outer_diameter_min_m
    if resolved_shaft_od < rotor.shaft_outer_diameter_min_m - 1e-9:
        raise ValueError(
            f"shaft_outer_diameter_m {resolved_shaft_od:.6f} m < minimum {rotor.shaft_outer_diameter_min_m:.6f} m."
        )

    if cfg.rotor_sleeve is None:
        if sleeve_thickness_m is not None and sleeve_thickness_m != 0.0:
            raise ValueError(
                f"sleeve_thickness_m must be None or 0.0 when cfg.rotor_sleeve is null, got {sleeve_thickness_m}."
            )
        resolved_sleeve = 0.0
    else:
        resolved_sleeve_opt = (
            sleeve_thickness_m if sleeve_thickness_m is not None else cfg.rotor_sleeve.radial_thickness_m
        )
        if resolved_sleeve_opt is None or resolved_sleeve_opt <= 0.0:
            raise ValueError(
                "sleeve_thickness_m must be provided (> 0) when cfg.rotor_sleeve is configured "
                "and cfg.rotor_sleeve.radial_thickness_m is null."
            )
        resolved_sleeve = resolved_sleeve_opt
    resolved_halbach = (
        halbach_segments_per_pole
        if halbach_segments_per_pole is not None
        else (3 if topo.rotor_type == "spm_halbach" else 1)
    )
    housing_od = (
        stator_outer_diameter_m + 2.0 * env.stator_housing_radial_thickness_m
        if topo.flux_direction == "radial_inner_rotor"
        else rotor_outer_diameter_m + 2.0 * env.stator_housing_radial_thickness_m
    )

    return RadialMotorCadGeometry(
        flux_direction=topo.flux_direction,
        rotor_type=topo.rotor_type,
        pole_pairs=pole_pairs,
        num_slots=num_slots,
        axial_skew_steps=topo.axial_skew_steps,
        total_skew_angle_mech_deg=topo.total_skew_angle_mech_deg,
        shaft_inner_diameter_m=rotor.shaft_inner_diameter_m,
        shaft_outer_diameter_m=resolved_shaft_od,
        rotor_inner_diameter_m=rotor_inner_diameter_m,
        rotor_outer_diameter_m=rotor_outer_diameter_m,
        airgap_mechanical_m=gap_actual,
        stator_bore_sleeve_thickness_m=wind.stator_bore_sleeve_thickness_m,
        stator_inner_diameter_m=stator_inner_diameter_m,
        stator_outer_diameter_m=stator_outer_diameter_m,
        housing_outer_diameter_m=housing_od,
        active_stack_length_m=active_stack_length_m,
        end_winding_overhang_de_m=wind.end_winding_overhang_est_m,
        end_winding_overhang_nde_m=wind.end_winding_overhang_est_m,
        non_active_axial_allowance_m=env.non_active_axial_allowance_m,
        magnet_axial_segment_length_m=mag.axial_segment_length_m,
        slot_opening_m=slot_opening_m,
        tooth_tip_height_m=tooth_tip_height_m,
        slot_wedge_height_m=wind.wedge_height_m,
        slot_depth_m=resolved_slot_depth,
        tooth_width_m=tooth_width_m,
        magnet_thickness_m=magnet_thickness_m,
        magnet_pole_arc_ratio=magnet_pole_arc_ratio,
        halbach_segments_per_pole=resolved_halbach,
        halbach_pole_axis_alignment=halbach_pole_axis_alignment,
        sleeve_thickness_m=resolved_sleeve,
        ipm_magnet_width_m=ipm_magnet_width_m,
        ipm_v_angle_deg=ipm_v_angle_deg,
        ipm_bridge_thickness_m=ipm_bridge_thickness_m,
        lamination_thickness_m=stator.lamination_thickness_m,
        stacking_factor_kst=stator.stacking_factor_kst,
        rotor_shaft_interface_type=rotor_shaft_interface_type,
        hub_web_axial_thickness_m=hub_web_axial_thickness_m,
        hub_web_lighten_fraction=hub_web_lighten_fraction,
        hub_web_count=hub_web_count,
        hub_web_axial_spacing_m=hub_web_axial_spacing_m,
        bearing_journal_diameter_m=bearing_journal_diameter_m,
        bearing_span_m=bearing_span_m,
        tolerances=tolerances or ManufacturingTolerances(),
    )
