"""Headless Blender 4.3 demo & verification script for DermaSim (Day 2).

Generates two showcase scenes:
  1. Organic skin pinch & stretch (01_rest_skin.png, 02_stretched_skin_pbr.png, 03_strain_heatmap.png)
  2. Skeletal joint bending + bone capsule collision (04_joint_bent_pbr.png, 05_joint_bent_heatmap.png)

Run via:
  /Applications/Blender.app/Contents/MacOS/Blender --background --python demo_scene.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import bpy
import numpy as np

ADDON_PARENT = str(Path(__file__).resolve().parent.parent)
if ADDON_PARENT not in sys.path:
    sys.path.insert(0, ADDON_PARENT)

from dermasim.bridge import (
    DermaCapsule,
    DermaConfig,
    DermaPinchHandle,
    NativeSkinSolver,
)
from dermasim.shader_builder import (
    COMP_DIR_ATTR_NAME,
    STRAIN_ATTR_NAME,
    build_derma_skin_material,
    ensure_derma_attributes,
    set_heatmap_mode,
)

OUT_DIR = Path(__file__).resolve().parent.parent.parent / "renders"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def setup_studio(cam_loc, cam_rot_deg, samples: int = 40):
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = samples
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.exposure = -0.35

    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.025, 0.03, 0.04, 1.0)
        bg.inputs["Strength"].default_value = 0.45

    # Warm grazing key light (accentuates skin micro-wrinkles & organic volume)
    key_data = bpy.data.lights.new("KeyLight", type="AREA")
    key_data.energy = 85.0
    key_data.size = 0.65
    key_data.color = (1.0, 0.93, 0.86)
    key_obj = bpy.data.objects.new("KeyLight", key_data)
    key_obj.location = (0.95, -0.70, 0.72)
    key_obj.rotation_euler = (math.radians(54), math.radians(8), math.radians(52))
    bpy.context.collection.objects.link(key_obj)

    # Cool soft rim light (highlights SSS translucency on stretched skin)
    rim_data = bpy.data.lights.new("RimLight", type="AREA")
    rim_data.energy = 55.0
    rim_data.size = 1.0
    rim_data.color = (0.76, 0.86, 1.0)
    rim_obj = bpy.data.objects.new("RimLight", rim_data)
    rim_obj.location = (-0.95, 0.75, 0.65)
    rim_obj.rotation_euler = (math.radians(-48), math.radians(-12), math.radians(-130))
    bpy.context.collection.objects.link(rim_obj)

    cam_data = bpy.data.cameras.new("Camera")
    cam_data.lens = 52.0
    cam_obj = bpy.data.objects.new("Camera", cam_data)
    cam_obj.location = cam_loc
    cam_obj.rotation_euler = tuple(math.radians(a) for a in cam_rot_deg)
    bpy.context.collection.objects.link(cam_obj)
    scene.camera = cam_obj


def sync_mesh(obj: bpy.types.Object, solver: NativeSkinSolver) -> None:
    obj.data.vertices.foreach_set("co", solver.positions_view())
    obj.data.color_attributes[STRAIN_ATTR_NAME].data.foreach_set("color", solver.strain_rgba_view())
    obj.data.color_attributes[COMP_DIR_ATTR_NAME].data.foreach_set("color", solver.comp_dir_rgba_view())
    obj.data.update()


def create_curved_skin_patch(nx: int = 96, ny: int = 96, size: float = 1.0):
    mesh = bpy.data.meshes.new("SkinPatchMesh")
    obj = bpy.data.objects.new("SkinPatch", mesh)
    bpy.context.collection.objects.link(obj)

    verts = []
    pins = np.zeros(nx * ny, dtype=np.float32)
    for j in range(ny):
        for i in range(nx):
            u = i / (nx - 1) - 0.5
            v = j / (ny - 1) - 0.5
            x = u * size
            y = v * size
            z = 0.09 * math.cos(u * math.pi * 0.92) * math.cos(v * math.pi * 0.92)
            verts.append((x, y, z))
            if i == 0 or i == nx - 1 or j == 0 or j == ny - 1:
                pins[j * nx + i] = 1.0

    faces = []
    tris = []
    for j in range(ny - 1):
        for i in range(nx - 1):
            v00 = j * nx + i
            v10 = v00 + 1
            v01 = v00 + nx
            v11 = v01 + 1
            faces.append((v00, v10, v11, v01))
            tris.append((v00, v10, v11))
            tris.append((v00, v11, v01))

    mesh.from_pydata(verts, [], faces)
    mesh.update()
    for poly in mesh.polygons:
        poly.use_smooth = True

    return obj, np.array(verts, dtype=np.float32), np.array(tris, dtype=np.uint32), pins


def run_pinch_demo():
    clear_scene()
    setup_studio(cam_loc=(0.0, -1.05, 0.82), cam_rot_deg=(51.0, 0.0, 0.0), samples=28)

    skin_obj, coords, tris, pins = create_curved_skin_patch(96, 96, 1.0)
    ensure_derma_attributes(skin_obj.data)
    mat = build_derma_skin_material("DermaSim_Skin_Mat", heatmap=False)
    skin_obj.data.materials.append(mat)

    cfg = DermaConfig(1.5e-4, 4.0e-4, 1.2e-3, 3.0e-4, 5.0e-2, 0.06, 6, 4, 4, 4.5)
    solver = NativeSkinSolver(coords, tris, pinned_weights=pins, config=cfg)

    # 1. Rest pose
    sync_mesh(skin_obj, solver)
    bpy.context.scene.render.filepath = str(OUT_DIR / "01_rest_skin.png")
    bpy.ops.render.render(write_still=True)

    # 2. Non-overlapping Gaussian pinch & stretch -> clean central compression ridge + taut flanks
    h_left = DermaPinchHandle()
    h_left.restPos[:] = (-0.22, 0.0, 0.068)
    h_left.radius = 0.20
    h_left.stiffness = 0.45
    h_left.active = 1

    h_right = DermaPinchHandle()
    h_right.restPos[:] = (0.22, 0.0, 0.068)
    h_right.radius = 0.20
    h_right.stiffness = 0.45
    h_right.active = 1

    times = []
    for f in range(1, 31):
        a = f / 30.0
        h_left.pos[:] = (-0.22 + 0.060 * a, 0.0, 0.068 + 0.025 * a)
        h_right.pos[:] = (0.22 - 0.060 * a, 0.0, 0.068 + 0.025 * a)
        solver.set_pinch_handles([h_left, h_right])
        times.append(solver.step(1.0 / 60.0).lastStepMs)

    st = solver.stats()
    print(
        f"[PinchDemo] {st.vertexCount} verts, {st.bendingCount} bends | "
        f"avg={np.mean(times):.2f} ms | stretch={st.maxStretch:.3f}, comp={st.maxCompression:.3f}"
    )

    sync_mesh(skin_obj, solver)
    set_heatmap_mode(mat, False)
    bpy.context.scene.render.filepath = str(OUT_DIR / "02_stretched_skin_pbr.png")
    bpy.ops.render.render(write_still=True)

    set_heatmap_mode(mat, True)
    bpy.context.scene.render.filepath = str(OUT_DIR / "03_strain_heatmap.png")
    bpy.ops.render.render(write_still=True)

    set_heatmap_mode(mat, False)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT_DIR / "dermasim_pinch_demo.blend"))
    solver.close()


def create_limb_tube(n_rings: int = 84, n_seg: int = 56, length: float = 0.90, radius: float = 0.115):
    mesh = bpy.data.meshes.new("LimbSkinMesh")
    obj = bpy.data.objects.new("LimbSkin", mesh)
    bpy.context.collection.objects.link(obj)

    verts = []
    pins = np.zeros(n_rings * n_seg, dtype=np.float32)
    for r in range(n_rings):
        u = r / (n_rings - 1)  # 0..1 along X
        x = (u - 0.5) * length
        # Subtle anatomical taper (upper arm slightly thicker than wrist)
        rad = radius * (1.06 - 0.16 * u + 0.06 * math.sin(u * math.pi))
        for s in range(n_seg):
            ang = 2.0 * math.pi * s / n_seg
            y = rad * math.cos(ang)
            z = rad * math.sin(ang)
            verts.append((x, y, z))
            if r <= 1 or r >= n_rings - 2:
                pins[r * n_seg + s] = 1.0

    faces = []
    tris = []
    for r in range(n_rings - 1):
        for s in range(n_seg):
            s_next = (s + 1) % n_seg
            v00 = r * n_seg + s
            v10 = (r + 1) * n_seg + s
            v11 = (r + 1) * n_seg + s_next
            v01 = r * n_seg + s_next
            faces.append((v00, v10, v11, v01))
            tris.append((v00, v10, v11))
            tris.append((v00, v11, v01))

    mesh.from_pydata(verts, [], faces)
    mesh.update()
    for poly in mesh.polygons:
        poly.use_smooth = True

    return obj, np.array(verts, dtype=np.float32), np.array(tris, dtype=np.uint32), pins


def lbs_bend_limb(rest_pos: np.ndarray, bend_rad: float) -> np.ndarray:
    """Smooth 2-bone Linear Blend Skinning around elbow pivot (0, 0, 0) in X-Z plane."""
    x = rest_pos[:, 0]
    y = rest_pos[:, 1]
    z = rest_pos[:, 2]

    # Smooth bone-1 weight across elbow joint [-0.14, +0.14]
    t = np.clip((x + 0.14) / 0.28, 0.0, 1.0)
    w1 = t * t * (3.0 - 2.0 * t)
    w0 = 1.0 - w1

    c = math.cos(bend_rad)
    s = math.sin(bend_rad)
    # Rotate bone-1 vertices around Y axis by -bend_rad (forearm bends upward toward +Z)
    rx = x * c - z * s
    rz = x * s + z * c

    out = np.empty_like(rest_pos)
    out[:, 0] = w0 * x + w1 * rx
    out[:, 1] = y
    out[:, 2] = w0 * z + w1 * rz
    return out


def run_joint_bending_demo():
    clear_scene()
    setup_studio(cam_loc=(0.08, -1.18, 0.42), cam_rot_deg=(78.0, 0.0, 6.0), samples=28)

    limb_obj, rest_coords, tris, pins = create_limb_tube(n_rings=84, n_seg=56)
    ensure_derma_attributes(limb_obj.data)
    mat = build_derma_skin_material("DermaSim_Skin_Mat", heatmap=False)
    limb_obj.data.materials.append(mat)

    cfg = DermaConfig(1.5e-4, 4.0e-4, 1.5e-3, 1.5e-4, 4.0e-2, 0.06, 6, 4, 4, 4.5)
    solver = NativeSkinSolver(rest_coords, tris, pinned_weights=pins, config=cfg)

    times = []
    max_bend = math.radians(68.0)
    for f in range(1, 31):
        ang = max_bend * (f / 30.0)
        base_pos = lbs_bend_limb(rest_coords, ang)
        solver.update_base_positions(base_pos)

        # Two internal bone capsules preventing inner/outer skin collapse into the bone
        c0 = DermaCapsule()
        c0.p0[:] = (-0.42, 0.0, 0.0)
        c0.p1[:] = (0.0, 0.0, 0.0)
        c0.radius = 0.082

        c1 = DermaCapsule()
        c1.p0[:] = (0.0, 0.0, 0.0)
        c1.p1[:] = (0.42 * math.cos(ang), 0.0, 0.42 * math.sin(ang))
        c1.radius = 0.076

        solver.set_capsules([c0, c1])
        times.append(solver.step(1.0 / 60.0).lastStepMs)

    st = solver.stats()
    print(
        f"[JointDemo] {st.vertexCount} verts, {st.bendingCount} bends | "
        f"avg={np.mean(times):.2f} ms | stretch={st.maxStretch:.3f}, comp={st.maxCompression:.3f}"
    )

    sync_mesh(limb_obj, solver)
    set_heatmap_mode(mat, False)
    bpy.context.scene.render.filepath = str(OUT_DIR / "04_joint_bent_pbr.png")
    bpy.ops.render.render(write_still=True)

    set_heatmap_mode(mat, True)
    bpy.context.scene.render.filepath = str(OUT_DIR / "05_joint_bent_heatmap.png")
    bpy.ops.render.render(write_still=True)

    set_heatmap_mode(mat, False)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT_DIR / "dermasim_joint_demo.blend"))
    solver.close()


def main():
    run_pinch_demo()
    run_joint_bending_demo()
    print(f"[DermaSim] Day 2 renders saved to {OUT_DIR}")


if __name__ == "__main__":
    main()
