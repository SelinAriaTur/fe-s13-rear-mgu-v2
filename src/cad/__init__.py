"""Parametric CAD geometry, 2D DXF export, and 3D STEP AP214 export modules."""

from src.cad.dxf_exporter import (
    DXF_LAYERS,
    DXF_PREVIEW_LAYER_COLORS,
    DxfVerificationResult,
    export_dxf_package,
    render_dxf_to_png,
    verify_dxf_file,
)
from src.cad.geometry_model import (
    ArcSegment2D,
    CadFileRecord,
    Circle2D,
    ClosedLoop2D,
    LineSegment2D,
    ManufacturingTolerances,
    Motor2DProfiles,
    Point2D,
    RadialMotorCadGeometry,
    build_cad_geometry_from_config,
    build_motor_2d_profiles,
    compute_geometry_volumes_m3,
)
from src.cad.step_exporter import (
    CadExportManifest,
    StepVerificationResult,
    export_step_package,
    verify_step_file,
)

__all__ = [
    "ArcSegment2D",
    "CadExportManifest",
    "CadFileRecord",
    "Circle2D",
    "ClosedLoop2D",
    "DXF_LAYERS",
    "DXF_PREVIEW_LAYER_COLORS",
    "DxfVerificationResult",
    "LineSegment2D",
    "ManufacturingTolerances",
    "Motor2DProfiles",
    "Point2D",
    "RadialMotorCadGeometry",
    "StepVerificationResult",
    "build_cad_geometry_from_config",
    "build_motor_2d_profiles",
    "compute_geometry_volumes_m3",
    "export_dxf_package",
    "export_step_package",
    "render_dxf_to_png",
    "verify_dxf_file",
    "verify_step_file",
]
