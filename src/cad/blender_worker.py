"""Standalone Blender Cycles (bpy) worker executed inside ``.venv-render/bin/python``.

Reads a single JSON job specification produced by ``src/cad/render_3d.py`` and renders
orthographic true-isometric PNGs on a white background with soft shadow catcher and
thin dark edges (including 3+ face axial segment joint lines).
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector
from PIL import Image, ImageFilter

DEFAULT_MATERIAL_FINISH: dict[str, tuple[float, float]] = {
    "housing": (0.35, 0.38),
    "stator": (0.50, 0.45),
    "copper": (0.75, 0.30),
    "sleeve": (0.10, 0.32),
    "core": (0.60, 0.35),
    "hub_web": (0.55, 0.38),
    "shaft": (0.80, 0.25),
    "edge": (0.00, 0.90),
    "magnet": (0.15, 0.35),
}


def _hex_to_lin_rgba(hex_col: str) -> tuple[float, float, float, float]:
    h = hex_col.lstrip("#")
    vals = []
    for i in (0, 2, 4):
        c = int(h[i : i + 2], 16) / 255.0
        vals.append((c / 12.92) if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4)
    return vals[0], vals[1], vals[2], 1.0


def _angle_diff_mod360(a_deg: float, b_deg: float) -> float:
    return ((a_deg - b_deg + 180.0) % 360.0) - 180.0


def _skew_deg_for_z(z_mm: float, mag_meta: dict) -> float:
    n_slices = int(mag_meta.get("axial_skew_steps", 1))
    total_skew = float(mag_meta.get("total_skew_angle_mech_deg", 0.0))
    if n_slices <= 1 or total_skew <= 0.0:
        return 0.0
    l_stk_mm = float(mag_meta.get("active_stack_length_mm", 1.0))
    frac = (z_mm + 0.5 * l_stk_mm) / max(l_stk_mm, 1e-9)
    s_idx = int(min(n_slices - 1, max(0, math.floor(frac * n_slices))))
    return total_skew * ((s_idx + 0.5) / n_slices - 0.5)


def _match_block_for_centroid(centroid_mm: np.ndarray, mag_meta: dict) -> dict:
    blocks = mag_meta["blocks"]
    skew_deg = _skew_deg_for_z(float(centroid_mm[2]), mag_meta)
    ang_deg = (math.degrees(math.atan2(float(centroid_mm[1]), float(centroid_mm[0]))) - skew_deg) % 360.0
    for blk in blocks:
        half_span = 0.5 * abs(float(blk["a1_deg"]) - float(blk["a0_deg"]))
        if abs(_angle_diff_mod360(ang_deg, float(blk["theta_center_deg"]))) <= half_span + 0.05:
            return blk
    return min(
        blocks,
        key=lambda b: abs(_angle_diff_mod360(float(b["theta_center_deg"]), ang_deg)),
    )


def _transform(arr_mm: np.ndarray) -> np.ndarray:
    """Map motor axis +z -> toward viewer (-Y); 1 Blender unit = 100 mm."""
    return np.stack([arr_mm[:, 0], -arr_mm[:, 2], arr_mm[:, 1]], axis=1) / 100.0


def _make_material(name: str, hex_col: str, metallic: float, roughness: float):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = _hex_to_lin_rgba(hex_col)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return mat


def _setup_scene(samples: int, part_colors: dict[str, str], mag_meta: dict):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    try:
        pr = bpy.context.preferences.addons["cycles"].preferences
        pr.compute_device_type = "METAL"
        pr.get_devices()
        for dev in pr.devices:
            dev.use = dev.type == "METAL"
        sc.cycles.device = "GPU"
    except Exception:
        sc.cycles.device = "CPU"
    sc.cycles.samples = samples
    sc.cycles.use_denoising = True
    sc.cycles.max_bounces = 6
    sc.view_settings.view_transform = "Standard"
    sc.render.film_transparent = True
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGBA"

    world = bpy.data.worlds.new("w")
    sc.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (1, 1, 1, 1)
    world.node_tree.nodes["Background"].inputs[1].default_value = 0.55

    mats: dict[str, object] = {}
    for key, hex_col in part_colors.items():
        me, ro = DEFAULT_MATERIAL_FINISH.get(key, (0.35, 0.40))
        mats[key] = _make_material(key, hex_col, me, ro)

    # Create one material per distinct angle-blended magnet hex color.
    mag_me, mag_ro = DEFAULT_MATERIAL_FINISH["magnet"]
    mag_hex_to_mat: dict[str, object] = {}
    for blk in mag_meta["blocks"]:
        hcol = str(blk["color_hex"]).upper()
        if hcol not in mag_hex_to_mat:
            mag_hex_to_mat[hcol] = _make_material(f"mag_{hcol.lstrip('#')}", hcol, mag_me, mag_ro)
    return sc, mats, mag_hex_to_mat


def _add_part(
    mats: dict,
    mag_hex_to_mat: dict,
    mag_meta: dict,
    mesh_dir: Path,
    scene_name: str,
    mesh_name: str,
    mat_key: str,
    dz_mm: float,
    pts_out: list[np.ndarray],
) -> None:
    data = np.load(mesh_dir / f"{mesh_name}.npz")
    off = np.array([0.0, 0.0, dz_mm])
    verts = _transform(data["V"] + off)
    me = bpy.data.meshes.new(mesh_name)
    me.from_pydata(verts.tolist(), [], data["F"].tolist())
    ob = bpy.data.objects.new(mesh_name, me)
    bpy.context.collection.objects.link(ob)

    if mat_key == "mag":
        hex_order = list(mag_hex_to_mat.keys())
        hex_to_idx = {h: i for i, h in enumerate(hex_order)}
        for h in hex_order:
            me.materials.append(mag_hex_to_mat[h])
        idx = np.zeros(len(data["F"]), dtype=np.int32)
        for sol in np.unique(data["S"]):
            mask = data["S"] == sol
            centroid_mm = data["V"][np.unique(data["F"][mask])].mean(axis=0)
            blk = _match_block_for_centroid(centroid_mm, mag_meta)
            idx[mask] = hex_to_idx[str(blk["color_hex"]).upper()]
        me.polygons.foreach_set("material_index", idx)
    else:
        me.materials.append(mats[mat_key])

    me.polygons.foreach_set("use_smooth", np.ones(len(data["F"]), dtype=bool))
    me.update()
    bpy.context.view_layer.objects.active = ob
    ob.select_set(True)
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(25))
    ob.select_set(False)

    if len(data["EL"]) > 0:
        cu = bpy.data.curves.new(f"{mesh_name}_e", "CURVE")
        cu.dimensions = "3D"
        cu.bevel_depth = 0.0042 if "exploded" in scene_name else 0.0022
        cu.bevel_resolution = 1
        ep = _transform(data["E"] + off)
        pos = 0
        for n in data["EL"]:
            n_i = int(n)
            sp = cu.splines.new("POLY")
            sp.points.add(n_i - 1)
            sp.points.foreach_set("co", np.c_[ep[pos : pos + n_i], np.ones(n_i)].ravel())
            pos += n_i
        cu.materials.append(mats["edge"])
        eo = bpy.data.objects.new(f"{mesh_name}_e", cu)
        bpy.context.collection.objects.link(eo)
    pts_out.append(verts)


def _add_area_light(loc: Vector, size: float, power: float, target: Vector) -> None:
    lt = bpy.data.lights.new("area", "AREA")
    lt.size = size
    lt.energy = power
    ob = bpy.data.objects.new("area", lt)
    bpy.context.collection.objects.link(ob)
    ob.location = loc
    ob.rotation_euler = (target - loc).to_track_quat("-Z", "Y").to_euler()


def main() -> int:
    if len(sys.argv) != 2:
        sys.stderr.write("Usage: blender_worker.py <render_3d_job.json>\n")
        return 2
    job = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    mesh_dir = Path(job["mesh_dir"])
    out_dir = Path(job["out_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)
    mag_meta = json.loads(Path(job["magnet_angles_path"]).read_text(encoding="utf-8"))
    width = int(job["width"])
    dpi = int(job["dpi"])
    samples = int(job["samples"])
    shadow_samples = int(job["shadow_samples"])
    part_colors = dict(job["part_colors"])

    for sc_spec in job["scenes"]:
        t0 = time.time()
        name = str(sc_spec["name"])
        sc, mats, mag_hex_to_mat = _setup_scene(samples, part_colors, mag_meta)
        pts_list: list[np.ndarray] = []
        for p_spec in sc_spec["parts"]:
            _add_part(
                mats,
                mag_hex_to_mat,
                mag_meta,
                mesh_dir,
                name,
                str(p_spec["mesh"]),
                str(p_spec["material"]),
                float(p_spec.get("dz_mm", 0.0)),
                pts_list,
            )

        all_pts = np.concatenate(pts_list)
        view_dir = Vector((1.0, -1.0, 1.0)).normalized()
        quat = view_dir.to_track_quat("Z", "Y")
        rot = np.array(quat.to_matrix())
        proj = all_pts @ rot
        lo, hi = proj.min(axis=0), proj.max(axis=0)
        center = rot @ ((lo + hi) / 2.0)
        w, h = (hi - lo)[:2] * 1.12
        span = max(float(w), float(h))

        cam = bpy.data.cameras.new("c")
        cam.type = "ORTHO"
        cam.ortho_scale = span
        cam.clip_end = max(500.0, span * 40.0)
        cam_ob = bpy.data.objects.new("c", cam)
        bpy.context.collection.objects.link(cam_ob)
        cam_ob.rotation_euler = quat.to_euler()
        cam_ob.location = Vector(center) + view_dir * max(span * 15.0, 10.0)
        sc.camera = cam_ob
        sc.render.resolution_x = max(1, int(width * w / span))
        sc.render.resolution_y = max(1, int(width * h / span))

        k = (span / 3.0) ** 2
        r = span * 1.3
        c_vec = Vector(center)
        for v_dir, sz, pw in (
            ((-0.3, -1.0, 1.3), 1.4, 265.0),
            ((1.5, -0.2, 0.6), 1.2, 150.0),
            ((0.2, 1.0, 1.2), 1.2, 120.0),
        ):
            _add_area_light(c_vec + Vector(v_dir) * r, sz * span, pw * k, c_vec)

        z_floor = float(all_pts[:, 2].min()) - 0.002 * span
        bpy.ops.mesh.primitive_plane_add(
            size=span * 8.0, location=(float(center[0]), float(center[1]), z_floor)
        )
        plane = bpy.context.object
        plane.is_shadow_catcher = True

        tmp_file = out_dir / f"{name}_tmp.png"
        sc.render.filepath = str(tmp_file)
        plane.hide_render = True
        bpy.ops.render.render(write_still=True)
        im = Image.open(tmp_file).convert("RGBA")
        im.load()

        plane.hide_render = False
        sc.render.resolution_percentage = 25
        sc.cycles.samples = shadow_samples
        for obj in bpy.data.objects:
            if obj.type in ("MESH", "CURVE") and obj is not plane:
                obj.visible_camera = False
        bpy.ops.render.render(write_still=True)
        sh = (
            Image.open(tmp_file)
            .convert("RGBA")
            .split()[3]
            .filter(ImageFilter.GaussianBlur(max(1.0, width / 500.0)))
            .resize(im.size, Image.BICUBIC)
        )
        os.remove(tmp_file)

        al = np.asarray(sh, dtype=float) / 255.0
        al = np.clip(al - 0.10, 0.0, 1.0) * 0.42
        hh, ww = al.shape
        edge_fn = lambda n: np.clip(np.minimum(np.arange(n), np.arange(n)[::-1]) / (0.16 * max(n, 1)), 0.0, 1.0)
        smooth_fn = lambda x: x * x * (3.0 - 2.0 * x)
        al *= smooth_fn(edge_fn(hh))[:, None] * smooth_fn(edge_fn(ww))[None]
        g = np.round(255.0 * (1.0 - al)).astype(np.uint8)
        bg = Image.fromarray(np.dstack([g] * 3)).convert("RGBA")
        bg.alpha_composite(im)
        bg.convert("RGB").save(out_dir / f"{name}.png", dpi=(dpi, dpi), optimize=True)
        print("DONE", name, im.size, round(time.time() - t0, 1), "s", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
