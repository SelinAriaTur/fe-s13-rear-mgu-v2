"""Single-command CAD image pipeline: ``--draft``, ``--final``, and ``--check``.

Reads frozen ``RadialMotorCadGeometry`` (from ``--geometry-json`` or
``docs/deliverables/design_package_summary.json``), verifies CAD/FEA geometry and
per-magnet angle parity prior to rendering, renders 2D coloured DXF views and 3D
Blender Cycles isometrics into a staging folder, and atomically publishes only after
manifest and consistency checks pass.
"""

from __future__ import annotations

import sys

if sys.version_info < (3, 11):
    sys.stderr.write(
        f"Error: Python 3.11+ is required (running {sys.version.split()[0]} via {sys.executable}).\n"
        "Activate your virtual environment first (e.g. `source .venv/bin/activate`).\n"
    )
    raise SystemExit(1)

import argparse
import json
import os
import shutil
import tempfile
from pathlib import Path
from typing import Any

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.cad.geometry_model import (  # noqa: E402
    RadialMotorCadGeometry,
    verify_cad_matches_fea_geometry,
)
from src.cad.render_2d import RENDER_PRESETS_2D, render_all_2d_images  # noqa: E402
from src.cad.render_3d import (  # noqa: E402
    BLENDER_SETUP_INSTRUCTIONS,
    RENDER_PRESETS_3D,
    build_3d_scene_plan,
    find_blender_python,
    run_blender_render,
    tessellate_plan,
)
from src.cad.render_common import export_magnet_angles_metadata  # noqa: E402
from src.cad.render_manifest import (  # noqa: E402
    build_expected_image_map,
    verify_rendered_images,
    write_image_manifest,
)


def _load_geometry_and_summary(
    *,
    geometry_json: Path | None,
    summary_json: Path | None,
) -> tuple[RadialMotorCadGeometry, dict[str, Any] | None]:
    summary: dict[str, Any] | None = None
    if summary_json is not None and summary_json.is_file():
        summary = json.loads(summary_json.read_text(encoding="utf-8"))
    if geometry_json is not None:
        raw_geom = json.loads(geometry_json.read_text(encoding="utf-8"))
        return RadialMotorCadGeometry.model_validate(raw_geom), summary
    if summary is not None and isinstance(summary.get("geometry"), dict):
        return RadialMotorCadGeometry.model_validate(summary["geometry"]), summary
    raise FileNotFoundError(
        "Could not load RadialMotorCadGeometry: provide --geometry-json or a valid "
        "--summary-json containing a 'geometry' object."
    )


def _load_fea_parity_inputs(fea_metadata_path: Path) -> tuple[dict[str, float], float | None, list[dict[str, Any]] | None]:
    meta = json.loads(fea_metadata_path.read_text(encoding="utf-8"))
    section = meta.get("full_360") if isinstance(meta.get("full_360"), dict) else meta
    radii_raw = section.get("radii_m") if isinstance(section.get("radii_m"), dict) else meta.get("radii_m", {})
    radii = {str(k): float(v) for k, v in radii_raw.items() if isinstance(v, (int, float))}
    slot_area = section.get("slot_area_m2", meta.get("slot_area_m2"))
    slot_area_f = float(slot_area) if isinstance(slot_area, (int, float)) else None
    mag_segs = section.get("magnet_segments", meta.get("magnet_segments"))
    return radii, slot_area_f, mag_segs if isinstance(mag_segs, list) else None


def _available_step_parts(step_dir: Path) -> set[str]:
    if not step_dir.is_dir():
        return set()
    return {p.stem for p in step_dir.glob("*.step")}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    mode_grp = parser.add_mutually_exclusive_group(required=True)
    mode_grp.add_argument("--draft", action="store_true", help="Render fast draft 2D + 3D images.")
    mode_grp.add_argument("--final", action="store_true", help="Render 3600 px / 300 dpi / 160 spp final images.")
    mode_grp.add_argument("--check", action="store_true", help="Verify published images are present, scripted, and up-to-date.")

    parser.add_argument("--cad-dir", type=Path, default=PROJECT_ROOT / "docs" / "deliverables" / "cad")
    parser.add_argument("--out-dir", type=Path, default=PROJECT_ROOT / "docs" / "deliverables" / "cad" / "render")
    parser.add_argument(
        "--summary-json",
        type=Path,
        default=PROJECT_ROOT / "docs" / "deliverables" / "design_package_summary.json",
    )
    parser.add_argument("--geometry-json", type=Path, default=None)
    parser.add_argument("--fea-metadata", type=Path, default=None)
    parser.add_argument("--blender-python", type=Path, default=None)
    parser.add_argument("--only-2d", action="store_true", help="Render/check 2D images only.")
    args = parser.parse_args(argv)

    cad_dir = args.cad_dir.resolve()
    out_dir = args.out_dir.resolve()
    step_dir = cad_dir / "step"
    dxf_dir = cad_dir / "dxf"

    geom, summary = _load_geometry_and_summary(
        geometry_json=args.geometry_json,
        summary_json=args.summary_json,
    )
    available_parts = _available_step_parts(step_dir)
    include_3d = not args.only_2d

    if args.check:
        res = verify_rendered_images(
            out_dir,
            cad_dir,
            geom,
            require_3d=include_3d,
            available_step_parts=available_parts or None,
        )
        if res.passed:
            print(f"OK: {res.checked_images} rendered CAD image(s) verified against manifest and source CAD.")
            return 0
        sys.stderr.write("FAIL: CAD image check failed:\n")
        for err in res.errors:
            sys.stderr.write(f"  - {err}\n")
        return 1

    mode = "draft" if args.draft else "final"

    # Enforce CAD/FEA geometry + per-magnet angle parity before rendering.
    if args.fea_metadata is not None:
        radii, slot_area, mag_segs = _load_fea_parity_inputs(args.fea_metadata)
        parity = verify_cad_matches_fea_geometry(
            geom, radii, fea_slot_area_m2=slot_area, fea_magnet_segments=mag_segs
        )
        if parity.passed is not True or not parity.magnet_angles_verified:
            sys.stderr.write("FAIL: CAD/FEA parity did not pass (refusing to render):\n")
            if parity.passed is None:
                sys.stderr.write("  - Missing fea_magnet_segments metadata; magnet angles unverified.\n")
            for err in parity.errors:
                sys.stderr.write(f"  - {err}\n")
            return 1
        parity_passed: bool | None = True
        mag_angles_ok = True
    elif isinstance(summary, dict) and isinstance(summary.get("em_summary"), dict):
        em_sum = summary["em_summary"]
        parity_passed = em_sum.get("cad_vs_fea_parity_passed")
        mag_angles_ok = bool(em_sum.get("cad_vs_fea_magnet_angles_verified"))
        if parity_passed is not True or not mag_angles_ok:
            sys.stderr.write(
                "FAIL: design_package_summary.json does not confirm passing CAD/FEA geometry and "
                "magnet-angle parity (pass --fea-metadata or update summary first).\n"
            )
            return 1
    else:
        sys.stderr.write(
            "FAIL: No FEA parity source provided (--fea-metadata or design_package_summary.json with "
            "cad_vs_fea_parity_passed=True and cad_vs_fea_magnet_angles_verified=True).\n"
        )
        return 1

    # Fail fast before rendering if 3D is requested and Blender Cycles (bpy) is absent.
    blender_py: Path | None = None
    if include_3d:
        blender_py = find_blender_python(explicit=args.blender_python, project_root=PROJECT_ROOT)
        if blender_py is None:
            sys.stderr.write(BLENDER_SETUP_INSTRUCTIONS + "\n")
            return 2

    out_dir.parent.mkdir(parents=True, exist_ok=True)
    staging_dir = Path(tempfile.mkdtemp(dir=out_dir.parent, prefix=".render_staging_"))
    mesh_dir = Path(tempfile.mkdtemp(prefix="em_cad_mesh_"))
    backup_dir: Path | None = None
    try:
        render_all_2d_images(
            geom, dxf_dir, staging_dir, mode=mode, design_summary=summary  # type: ignore[arg-type]
        )

        if include_3d:
            plan = build_3d_scene_plan(geom, available_step_parts=available_parts or None)
            mag_json = mesh_dir / "magnet_angles.json"
            export_magnet_angles_metadata(geom, mag_json)
            tessellate_plan(plan, step_dir, mesh_dir)
            run_blender_render(
                plan,
                mesh_dir,
                staging_dir,
                mag_json,
                mode=mode,  # type: ignore[arg-type]
                blender_python=blender_py,
                project_root=PROJECT_ROOT,
            )

        expected_map = build_expected_image_map(
            geom, available_step_parts=available_parts or None, include_3d=include_3d
        )
        rendered_names = sorted(expected_map.keys())
        write_image_manifest(
            staging_dir,
            cad_dir,
            expected_map,
            mode=mode,
            render_settings={
                "2d": dict(RENDER_PRESETS_2D[mode]),
                "3d": dict(RENDER_PRESETS_3D[mode]) if include_3d else {},
            },
            cad_vs_fea_parity_passed=parity_passed,
            magnet_angles_verified=mag_angles_ok,
            rendered_files=rendered_names,
        )
        check_res = verify_rendered_images(
            staging_dir,
            cad_dir,
            geom,
            require_3d=include_3d,
            available_step_parts=available_parts or None,
        )
        if not check_res.passed:
            raise RuntimeError(
                "Staged render verification failed:\n" + "\n".join(f"  - {e}" for e in check_res.errors)
            )

        # Atomic swap: preserve existing out_dir until staging succeeds.
        if out_dir.exists():
            backup_dir = out_dir.parent / f".render_backup_{staging_dir.name}"
            out_dir.rename(backup_dir)
        staging_dir.rename(out_dir)
        if backup_dir is not None and backup_dir.exists():
            shutil.rmtree(backup_dir, ignore_errors=True)
        print(f"Published {len(rendered_names)} {mode} CAD image(s) to {out_dir}")
        return 0
    except Exception as exc:
        if backup_dir is not None and backup_dir.exists() and not out_dir.exists():
            backup_dir.rename(out_dir)
        sys.stderr.write(f"ERROR: {exc}\n")
        return 1
    finally:
        if staging_dir.exists():
            shutil.rmtree(staging_dir, ignore_errors=True)
        if mesh_dir.exists():
            shutil.rmtree(mesh_dir, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
