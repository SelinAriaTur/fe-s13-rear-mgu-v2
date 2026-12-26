"""Render photorealistic 3D isometric CAD PNGs using Blender Cycles (bpy).

Adapted from the original scratchpad Blender render script with temporary paths removed
and FEA-matched 3-colour Halbach magnet assignment read from ``magnet_angles.json``
(exported from the frozen CAD model by ``scripts/render_cad_tessellate.py``).

Palette (shared across 2D and 3D renders):
  - Outward radial (N): #D8453C
  - Inward radial  (P): #3B78C2
  - Tangential     (T): #C8BFA8

Needs its own Python 3.11 environment, because ``bpy`` pins the interpreter version. The published
images used ``bpy`` 4.5.18 with ``numpy`` 1.26.4 and Pillow. Keep it in ``.venv-render/`` (gitignored)
and run ``render_cad_tessellate.py --all`` with the normal ``.venv`` first.

Setup::

    /opt/homebrew/bin/python3.11 -m venv .venv-render
    .venv-render/bin/pip install bpy==4.5.18 numpy==1.26.4 Pillow

Usage::

    .venv-render/bin/python scripts/render_cad_blender.py --mesh-dir /tmp/fe_s13_cad_mesh \\
        docs/deliverables/cad/render 3600 160 \\
        motor_cutaway_isometric motor_exploded_isometric rotor_isometric rotor_section_isometric
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector
from PIL import Image, ImageFilter

DEFAULT_MESH_DIR = Path("/tmp/fe_s13_cad_mesh")


def _lin(hex_col: str) -> tuple[float, float, float, float]:
    vals = []
    for i in (0, 2, 4):
        c = int(hex_col[i : i + 2], 16) / 255.0
        vals.append((c / 12.92) if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4)
    return (vals[0], vals[1], vals[2], 1.0)


# Colour, metallic, roughness
MATS: dict[str, tuple[str, float, float]] = {
    "housing": ("6F8FAF", 0.35, 0.38),
    "stator": ("A9AFB6", 0.50, 0.45),
    "copper": ("D9793A", 0.75, 0.30),
    "outward": ("D8453C", 0.15, 0.35),
    "inward": ("3B78C2", 0.15, 0.35),
    "tangential": ("C8BFA8", 0.15, 0.35),
    "sleeve": ("2B2E33", 0.10, 0.32),
    "core": ("8C939B", 0.60, 0.35),
    "shaft": ("D5D8DB", 0.80, 0.25),
    "edge": ("15181C", 0.00, 0.90),
}

CATEGORY_TO_MAT_IDX = {
    "outward": 0,
    "inward": 1,
    "tangential": 2,
}


def _angle_diff_mod360(a_deg: float, b_deg: float) -> float:
    return ((a_deg - b_deg + 180.0) % 360.0) - 180.0


def _transform(a: np.ndarray) -> np.ndarray:
    """Map motor axis z -> toward viewer (-Y); 1 BU = 100 mm."""
    return np.stack([a[:, 0], -a[:, 2], a[:, 1]], axis=1) / 100.0


def _setup(spp: int):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    pr = bpy.context.preferences.addons["cycles"].preferences
    try:
        pr.compute_device_type = "METAL"
        pr.get_devices()
        for d in pr.devices:
            d.use = d.type == "METAL"
        sc.cycles.device = "GPU"
    except Exception as exc:
        print("CPU", exc)
    sc.cycles.samples = spp
    sc.cycles.use_denoising = True
    sc.cycles.max_bounces = 6
    sc.view_settings.view_transform = "Standard"
    sc.render.film_transparent = True
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGBA"
    w = bpy.data.worlds.new("w")
    sc.world = w
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (1, 1, 1, 1)
    w.node_tree.nodes["Background"].inputs[1].default_value = 0.55
    mats = {}
    for k, (c, me, ro) in MATS.items():
        mat = bpy.data.materials.new(k)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes["Principled BSDF"]
        bsdf.inputs["Base Color"].default_value = _lin(c)
        bsdf.inputs["Metallic"].default_value = me
        bsdf.inputs["Roughness"].default_value = ro
        mats[k] = mat
    return sc, mats


def _add_part(
    mats: dict,
    mesh_dir: Path,
    magnet_blocks: list[dict[str, float | str]],
    name_scene: str,
    name: str,
    mat_key: str,
    dz: float = 0.0,
    pts: list[np.ndarray] | None = None,
) -> None:
    d = np.load(mesh_dir / f"{name}.npz")
    off = np.array([0.0, 0.0, dz])
    verts = _transform(d["V"] + off)
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts.tolist(), [], d["F"].tolist())
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)

    if mat_key == "mag":
        me.materials.append(mats["outward"])
        me.materials.append(mats["inward"])
        me.materials.append(mats["tangential"])
        idx = np.zeros(len(d["F"]), dtype=np.int32)
        for s in np.unique(d["S"]):
            q = d["S"] == s
            c = d["V"][np.unique(d["F"][q])].mean(axis=0)
            a_deg = math.degrees(math.atan2(float(c[1]), float(c[0]))) % 360.0
            best = min(
                magnet_blocks,
                key=lambda b: abs(_angle_diff_mod360(float(b["theta_center_deg"]), a_deg)),
            )
            idx[q] = CATEGORY_TO_MAT_IDX[str(best["category"])]
        me.polygons.foreach_set("material_index", idx)
    else:
        me.materials.append(mats[mat_key])

    me.polygons.foreach_set("use_smooth", np.ones(len(d["F"]), dtype=bool))
    me.update()
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(25))
    ob.select_set(False)

    cu = bpy.data.curves.new(f"{name}_e", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = 0.0042 if "exploded" in name_scene else 0.0022
    cu.bevel_resolution = 1
    ep = _transform(d["E"] + off)
    i = 0
    for n in d["EL"]:
        n_i = int(n)
        sp = cu.splines.new("POLY")
        sp.points.add(n_i - 1)
        sp.points.foreach_set("co", np.c_[ep[i : i + n_i], np.ones(n_i)].ravel())
        i += n_i
    cu.materials.append(mats["edge"])
    eo = bpy.data.objects.new(f"{name}_e", cu)
    bpy.context.collection.objects.link(eo)
    if pts is not None:
        pts.append(verts)


def _add_light(loc: Vector, size: float, power: float, tgt: Vector) -> None:
    lt = bpy.data.lights.new("a", "AREA")
    lt.size = size
    lt.energy = power
    ob = bpy.data.objects.new("a", lt)
    bpy.context.collection.objects.link(ob)
    ob.location = loc
    ob.rotation_euler = (tgt - loc).to_track_quat("-Z", "Y").to_euler()


SCENES: dict[str, list[tuple]] = {
    "motor_cutaway_isometric": [
        ("housing_cut", "housing"),
        ("stator_cut", "stator"),
        ("wind_cut", "copper"),
        ("sleeve_cut", "sleeve"),
        ("mag", "mag"),
        ("core", "core"),
        ("shaft", "shaft"),
    ],
    "motor_exploded_isometric": [
        ("housing", "housing", -350),
        ("stator", "stator", 0),
        ("wind", "copper", 0),
        ("sleeve", "sleeve", 290),
        ("mag", "mag", 485),
        ("core_q", "core", 785),
        ("shaft", "shaft", 785),
    ],
    "rotor_isometric": [
        ("sleeve_cut", "sleeve"),
        ("mag", "mag"),
        ("core", "core"),
        ("shaft", "shaft"),
    ],
    "rotor_section_isometric": [
        ("sleeve_q", "sleeve"),
        ("mag_q", "mag"),
        ("core_q", "core"),
        ("shaft", "shaft"),
    ],
    "stator_isometric": [
        ("stator", "stator"),
        ("wind_front", "copper"),
    ],
    "stator_core_isometric": [
        ("stator", "stator"),
    ],
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mesh-dir", type=Path, default=DEFAULT_MESH_DIR)
    parser.add_argument("outdir", type=Path)
    parser.add_argument("width", type=int)
    parser.add_argument("samples", type=int)
    parser.add_argument("scenes", nargs="+")
    args = parser.parse_args()

    args.outdir.mkdir(parents=True, exist_ok=True)
    mag_meta = json.loads((args.mesh_dir / "magnet_angles.json").read_text(encoding="utf-8"))
    magnet_blocks = mag_meta["blocks"]

    for name in args.scenes:
        t0 = time.time()
        sc, mats = _setup(args.samples)
        pts: list[np.ndarray] = []
        for it in SCENES[name]:
            dz = float(it[2]) if len(it) > 2 else 0.0
            _add_part(mats, args.mesh_dir, magnet_blocks, name, it[0], it[1], dz=dz, pts=pts)

        all_pts = np.concatenate(pts)
        view_dir = Vector((1, -1, 1)).normalized()
        quat = view_dir.to_track_quat("Z", "Y")
        rot = np.array(quat.to_matrix())  # true isometric
        proj = all_pts @ rot
        lo, hi = proj.min(axis=0), proj.max(axis=0)
        center = rot @ ((lo + hi) / 2.0)
        w, h = (hi - lo)[:2] * 1.12
        span = max(float(w), float(h))

        cam = bpy.data.cameras.new("c")
        cam.type = "ORTHO"
        cam.ortho_scale = span
        cam.clip_end = 500
        cam_ob = bpy.data.objects.new("c", cam)
        bpy.context.collection.objects.link(cam_ob)
        cam_ob.rotation_euler = quat.to_euler()
        cam_ob.location = Vector(center) + view_dir * 60.0
        sc.camera = cam_ob
        sc.render.resolution_x = int(args.width * w / span)
        sc.render.resolution_y = int(args.width * h / span)

        k = (span / 3.0) ** 2
        r = span * 1.3
        c_vec = Vector(center)
        for v, sz, pw in (((-0.3, -1.0, 1.3), 1.4, 265), ((1.5, -0.2, 0.6), 1.2, 150), ((0.2, 1.0, 1.2), 1.2, 120)):
            _add_light(c_vec + Vector(v) * r, sz * span, pw * k, c_vec)

        z_floor = float(all_pts[:, 2].min()) - 0.002
        bpy.ops.mesh.primitive_plane_add(size=span * 8.0, location=(float(center[0]), float(center[1]), z_floor))
        plane = bpy.context.object
        plane.is_shadow_catcher = True

        tmp_file = args.outdir / f"{name}_tmp.png"
        sc.render.filepath = str(tmp_file)
        plane.hide_render = True
        bpy.ops.render.render(write_still=True)
        im = Image.open(tmp_file).convert("RGBA")
        im.load()

        plane.hide_render = False
        sc.render.resolution_percentage = 25
        sc.cycles.samples = 48  # shadow-only pass
        for o in bpy.data.objects:
            if o.type in ("MESH", "CURVE") and o is not plane:
                o.visible_camera = False
        bpy.ops.render.render(write_still=True)
        sh = (
            Image.open(tmp_file)
            .convert("RGBA")
            .split()[3]
            .filter(ImageFilter.GaussianBlur(args.width / 500.0))
            .resize(im.size, Image.BICUBIC)
        )
        os.remove(tmp_file)

        al = np.asarray(sh, dtype=float) / 255.0
        al = np.clip(al - 0.10, 0.0, 1.0) * 0.42
        hh, ww = al.shape
        edge_fn = lambda n: np.clip(np.minimum(np.arange(n), np.arange(n)[::-1]) / (0.16 * n), 0.0, 1.0)
        smooth_fn = lambda x: x * x * (3.0 - 2.0 * x)
        al *= smooth_fn(edge_fn(hh))[:, None] * smooth_fn(edge_fn(ww))[None]
        g = np.round(255.0 * (1.0 - al)).astype(np.uint8)
        bg = Image.fromarray(np.dstack([g] * 3)).convert("RGBA")
        bg.alpha_composite(im)
        bg.convert("RGB").save(args.outdir / f"{name}.png", dpi=(300, 300), optimize=True)
        print("DONE", name, im.size, round(time.time() - t0, 1), "s", sc.cycles.device, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
