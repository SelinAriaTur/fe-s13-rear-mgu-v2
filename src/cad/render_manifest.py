"""Canonical geometry-only CAD hashing, image manifest I/O, and stale-image detection."""

from __future__ import annotations

import hashlib
import json
import re
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Sequence

from src.cad.geometry_model import RadialMotorCadGeometry
from src.cad.render_2d import IMAGE_NAMES_2D
from src.cad.render_3d import build_3d_scene_plan

IMAGE_MANIFEST_FILENAME = "image_manifest.json"
DEFAULT_RENDER_SCRIPT = "scripts/render_cad.py"

_STEP_ENTITY_ID_RE = re.compile(r"#\d+")
_STEP_NEG_ZERO_RE = re.compile(r"(?<![0-9A-Za-z_])-0\.0+(?![0-9A-Za-z_])")
_STEP_COMMENT_RE = re.compile(r"/\*.*?\*/", re.DOTALL)


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _sha256_file(path: Path) -> str:
    return _sha256_bytes(path.read_bytes())


def canonical_step_hash(step_path: Path) -> str:
    """Hash STEP ``DATA;`` geometry while ignoring ``HEADER;`` timestamps and ``#ID`` numbering."""
    text = step_path.read_text(encoding="utf-8", errors="ignore")
    text = _STEP_COMMENT_RE.sub("", text)
    m_start = re.search(r"\bDATA\s*;", text)
    if m_start is None:
        raise ValueError(f"STEP file missing DATA; section: {step_path}")
    data_body = text[m_start.end() :]
    m_end = re.search(r"\bENDSEC\s*;", data_body)
    if m_end is not None:
        data_body = data_body[: m_end.start()]
    normalized_lines: list[str] = []
    for raw_ln in data_body.splitlines():
        ln = raw_ln.strip()
        if not ln:
            continue
        ln = _STEP_ENTITY_ID_RE.sub("#ID", ln)
        ln = _STEP_NEG_ZERO_RE.sub("0.0", ln)
        ln = re.sub(r"\s+", " ", ln)
        normalized_lines.append(ln)
    canonical = "\n".join(normalized_lines).encode("utf-8")
    return _sha256_bytes(canonical)


def canonical_dxf_hash(dxf_path: Path) -> str:
    """Hash DXF ``ENTITIES`` geometry while ignoring header timestamps, GUIDs, and handles."""
    lines = [ln.strip() for ln in dxf_path.read_text(encoding="utf-8", errors="ignore").splitlines()]
    in_entities = False
    tokens: list[str] = []
    skip_codes = {"5", "105", "330", "360"}
    i = 0
    while i + 1 < len(lines):
        code, val = lines[i], lines[i + 1]
        i += 2
        if code == "2" and val == "ENTITIES":
            in_entities = True
            continue
        if in_entities and code == "0" and val == "ENDSEC":
            break
        if not in_entities:
            continue
        if code in skip_codes:
            continue
        if code in ("10", "20", "30", "11", "21", "31", "40", "50", "51"):
            try:
                fval = float(val)
                if fval == 0.0:
                    fval = 0.0
                val = f"{fval:.6f}"
            except ValueError:
                pass
        tokens.append(f"{code}:{val}")
    return _sha256_bytes("\n".join(tokens).encode("utf-8"))


def canonical_cad_hash(path: Path) -> str:
    """Dispatch canonical geometry hashing by CAD file extension (``.step`` or ``.dxf``)."""
    suf = path.suffix.lower()
    if suf in (".step", ".stp"):
        return canonical_step_hash(path)
    if suf == ".dxf":
        return canonical_dxf_hash(path)
    raise ValueError(f"Unsupported CAD file type for canonical hashing: {path}")


def build_expected_image_map(
    geom: RadialMotorCadGeometry,
    *,
    available_step_parts: set[str] | None = None,
    include_3d: bool = True,
) -> dict[str, dict[str, Any]]:
    """Single registry mapping every expected PNG filename to its script and source CAD files."""
    dxf_sources_map: dict[str, list[str]] = {
        "motor_cross_section_2d_coloured.png": ["dxf/motor_cross_section_2d.dxf"],
        "motor_pole_detail_2d_coloured.png": ["dxf/motor_cross_section_2d.dxf"],
        "rotor_cross_section_2d_coloured.png": ["dxf/motor_cross_section_2d.dxf"],
        "magnet_segment_2d_coloured.png": ["dxf/magnet_segment_2d.dxf"],
        "stator_lamination_2d_coloured.png": ["dxf/stator_lamination_2d.dxf"],
        "rotor_lamination_2d_coloured.png": ["dxf/rotor_lamination_2d.dxf"],
        "motor_axial_section_2d.png": ["dxf/motor_cross_section_2d.dxf"],
    }
    expected: dict[str, dict[str, Any]] = {}
    for stem in IMAGE_NAMES_2D:
        fname = f"{stem}.png"
        expected[fname] = {
            "kind": "2d",
            "script": DEFAULT_RENDER_SCRIPT,
            "sources": dxf_sources_map[fname],
        }

    if include_3d:
        plan = build_3d_scene_plan(geom, available_step_parts=available_step_parts)
        job_to_part = {j.mesh_name: j.step_part for j in plan.jobs}
        for sc in plan.scenes:
            parts = sorted({job_to_part[mesh] for mesh, _, _ in sc.parts})
            expected[f"{sc.name}.png"] = {
                "kind": "3d",
                "script": DEFAULT_RENDER_SCRIPT,
                "sources": [f"step/{p}.step" for p in parts],
            }
    return expected


def _read_png_dimensions(path: Path) -> tuple[int, int]:
    try:
        from PIL import Image

        with Image.open(path) as im:
            return int(im.size[0]), int(im.size[1])
    except Exception:
        data = path.read_bytes()
        if data[:8] == b"\x89PNG\r\n\x1a\n" and len(data) >= 24:
            w = int.from_bytes(data[16:20], "big")
            h = int.from_bytes(data[20:24], "big")
            return w, h
        return (0, 0)


def write_image_manifest(
    render_dir: Path,
    cad_dir: Path,
    expected_map: Mapping[str, Mapping[str, Any]],
    *,
    mode: str,
    render_settings: Mapping[str, Any],
    cad_vs_fea_parity_passed: bool | None,
    magnet_angles_verified: bool,
    rendered_files: Sequence[str],
) -> Path:
    """Write ``image_manifest.json`` recording source CAD canonical hashes, scripts, and PNG hashes."""
    images_entry: dict[str, dict[str, Any]] = {}
    for fname in sorted(rendered_files):
        meta = expected_map[fname]
        img_path = render_dir / fname
        w, h = _read_png_dimensions(img_path)
        src_hashes: dict[str, str] = {}
        for rel_src in meta["sources"]:
            src_path = cad_dir / rel_src
            src_hashes[rel_src] = canonical_cad_hash(src_path)
        images_entry[fname] = {
            "kind": meta["kind"],
            "script": meta["script"],
            "image_sha256": _sha256_file(img_path),
            "width_px": w,
            "height_px": h,
            "source_cad_hashes": src_hashes,
            "render_settings": dict(render_settings.get(meta["kind"], {})),
        }

    payload = {
        "schema_version": "1.0",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "mode": mode,
        "cad_vs_fea_parity_passed": cad_vs_fea_parity_passed,
        "magnet_angles_verified": bool(magnet_angles_verified),
        "images": images_entry,
    }
    manifest_path = render_dir / IMAGE_MANIFEST_FILENAME
    manifest_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return manifest_path


@dataclass(frozen=True)
class RenderCheckResult:
    """Result of validating published CAD images against ``image_manifest.json`` and source CAD."""

    passed: bool
    checked_images: int
    errors: tuple[str, ...]


def verify_rendered_images(
    render_dir: Path,
    cad_dir: Path,
    geom: RadialMotorCadGeometry,
    *,
    require_3d: bool = True,
    available_step_parts: set[str] | None = None,
) -> RenderCheckResult:
    """Fail if any image is missing, unscripted, orphaned, tampered, or stale vs. source CAD."""
    errors: list[str] = []
    manifest_path = render_dir / IMAGE_MANIFEST_FILENAME
    if not manifest_path.is_file():
        return RenderCheckResult(
            passed=False,
            checked_images=0,
            errors=(f"Image manifest missing: {manifest_path}",),
        )
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except Exception as exc:
        return RenderCheckResult(
            passed=False,
            checked_images=0,
            errors=(f"Image manifest invalid JSON: {exc}",),
        )

    if manifest.get("cad_vs_fea_parity_passed") is not True or not manifest.get("magnet_angles_verified"):
        errors.append(
            "Image manifest does not confirm passing CAD/FEA geometry & magnet-angle parity."
        )

    images = manifest.get("images")
    if not isinstance(images, dict):
        return RenderCheckResult(
            passed=False,
            checked_images=0,
            errors=(*errors, "Image manifest missing 'images' dict."),
        )

    expected_map = build_expected_image_map(
        geom, available_step_parts=available_step_parts, include_3d=require_3d
    )

    for fname in sorted(expected_map):
        if fname not in images:
            errors.append(f"Expected image missing from manifest: {fname}")

    # Every PNG published in render_dir must have a manifest entry and script reference.
    if render_dir.is_dir():
        for png in sorted(render_dir.glob("*.png")):
            if png.name not in images:
                errors.append(f"Published image has no manifest entry / script: {png.name}")

    checked = 0
    for fname, entry in sorted(images.items()):
        checked += 1
        if not isinstance(entry, dict):
            errors.append(f"Manifest entry for {fname} is not a dict.")
            continue
        script_val = entry.get("script")
        if not isinstance(script_val, str) or not script_val.strip():
            errors.append(f"Image {fname} has no generating script recorded in manifest.")
        img_path = render_dir / fname
        if not img_path.is_file():
            errors.append(f"Image file missing on disk: {fname}")
            continue
        expected_img_sha = entry.get("image_sha256")
        if expected_img_sha:
            actual_img_sha = _sha256_file(img_path)
            if actual_img_sha != expected_img_sha:
                errors.append(f"Image hash drift detected for {fname} (file modified since manifest).")
        src_hashes = entry.get("source_cad_hashes")
        if not isinstance(src_hashes, dict) or not src_hashes:
            errors.append(f"Image {fname} has no source_cad_hashes recorded.")
            continue
        for rel_src, recorded_hash in src_hashes.items():
            src_path = cad_dir / rel_src
            if not src_path.is_file():
                errors.append(f"Source CAD file missing for {fname}: {rel_src}")
                continue
            current_hash = canonical_cad_hash(src_path)
            if current_hash != recorded_hash:
                errors.append(
                    f"Stale image {fname}: source CAD geometry changed in {rel_src}."
                )

    return RenderCheckResult(passed=len(errors) == 0, checked_images=checked, errors=tuple(errors))
