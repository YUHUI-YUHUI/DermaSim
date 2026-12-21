"""Headless Blender 4.3 demo & verification script for DermaSim.

Run via:
  /Applications/Blender.app/Contents/MacOS/Blender --background --python demo_scene.py
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import bmesh
import bpy
import numpy as np

ADDON_PARENT = str(Path(__file__).resolve().parent.parent)
if ADDON_PARENT not in sys.path:
    sys.path.insert(0, ADDON_PARENT)

from dermasim.bridge import DermaConfig, DermaPinchHandle, NativeSkinSolver
from dermasim.shader_builder import (
    build_derma_skin_material,
    ensure_strain_attribute,
    set_heatmap_mode,
)

OUT_DIR = Path(__file__).resolve().parent.parent.parent / "renders"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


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
            # Gentle organic cheek/forearm curvature
            z = 0.08 * math.cos(u * math.pi * 0.9) * math.cos(v * math.pi * 0.9)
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

    coords = np.array(verts, dtype=np.float32)
    tri_arr = np.array(tris, dtype=np.uint32)
    return obj, coords, tri_arr, pins


def setup_studio_lighting_and_camera():
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 48
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"
    scene.view_settings.view_transform = "AgX"

    # Dark neutral studio world
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.04, 0.045, 0.055, 1.0)
        bg.inputs["Strength"].default_value = 0.6

    # Key light (warm grazing angle to make micro-wrinkles & skin relief pop!)
    key_data = bpy.data.lights.new("KeyLight", type="AREA")
    key_data.energy = 140.0
    key_data.size = 0.9
    key_data.color = (1.0, 0.95, 0.90)
    key_obj = bpy.data.objects.new("KeyLight", key_data)
    key_obj.location = (0.85, -0.75, 0.95)
    key_obj.rotation_euler = (math.radians(42), math.radians(10), math.radians(48))
    bpy.context.collection.objects.link(key_obj)

    # Rim / Fill light (cool soft contrast)
    rim_data = bpy.data.lights.new("RimLight", type="AREA")
    rim_data.energy = 60.0
    rim_data.size = 1.2
    rim_data.color = (0.78, 0.88, 1.0)
    rim_obj = bpy.data.objects.new("RimLight", rim_data)
    rim_obj.location = (-0.95, 0.80, 0.85)
    rim_obj.rotation_euler = (math.radians(-40), math.radians(-15), math.radians(-130))
    bpy.context.collection.objects.link(rim_obj)

    # Camera angled closely at the skin surface
    cam_data = bpy.data.cameras.new("Camera")
    cam_data.lens = 55.0
    cam_obj = bpy.data.objects.new("Camera", cam_data)
    cam_obj.location = (0.0, -0.92, 0.78)
    cam_obj.rotation_euler = (math.radians(50), 0.0, 0.0)
    bpy.context.collection.objects.link(cam_obj)
    scene.camera = cam_obj


def main():
    clear_scene()
    setup_studio_lighting_and_camera()

    skin_obj, coords, tris, pins = create_curved_skin_patch(96, 96, 1.0)
    ensure_strain_attribute(skin_obj.data)
    mat = build_derma_skin_material("DermaSim_Skin_Mat", heatmap=False)
    skin_obj.data.materials.append(mat)

    solver = NativeSkinSolver(coords, tris, pinned_weights=pins)
    st0 = solver.stats()
    print(
        f"[DermaSim] Initialized: {st0.vertexCount} verts, {st0.edgeCount} edges, "
        f"{st0.triangleCount} tris, color groups={st0.edgeColorGroups}/{st0.triColorGroups}"
    )

    # 1. Render Rest Pose
    skin_obj.data.vertices.foreach_set("co", solver.positions_view())
    skin_obj.data.color_attributes["DermaStrain"].data.foreach_set("color", solver.strain_rgba_view())
    skin_obj.data.update()
    bpy.context.scene.render.filepath = str(OUT_DIR / "01_rest_skin.png")
    bpy.ops.render.render(write_still=True)

    # 2. Apply realistic dual pinch + pull deformation across 30 frames
    # Handle A pulls left-center outward (-X, +Z), Handle B pushes right-center inward (-X) to create clear compression wrinkles!
    h_pull = DermaPinchHandle()
    h_pull.restPos[0], h_pull.restPos[1], h_pull.restPos[2] = -0.16, 0.0, 0.07
    h_pull.radius = 0.24
    h_pull.stiffness = 0.85
    h_pull.active = 1

    h_push = DermaPinchHandle()
    h_push.restPos[0], h_push.restPos[1], h_push.restPos[2] = 0.16, 0.0, 0.07
    h_push.radius = 0.24
    h_push.stiffness = 0.85
    h_push.active = 1

    step_times = []
    for f in range(1, 31):
        alpha = f / 30.0
        # Pull left side further left & lift slightly (stretch on right of pull, compress on left of pull)
        h_pull.pos[0] = -0.16 - 0.11 * alpha
        h_pull.pos[1] = 0.02 * alpha
        h_pull.pos[2] = 0.07 + 0.05 * alpha

        # Pinch right side toward center-left & lift slightly (strong central compression ridge!)
        h_push.pos[0] = 0.16 - 0.13 * alpha
        h_push.pos[1] = -0.02 * alpha
        h_push.pos[2] = 0.07 + 0.03 * alpha

        solver.set_pinch_handles([h_pull, h_push])
        st = solver.step(1.0 / 60.0)
        step_times.append(st.lastStepMs)

    st_final = solver.stats()
    print(
        f"[DermaSim] 30 frames solved: avg={np.mean(step_times):.3f} ms/frame | "
        f"maxStretch={st_final.maxStretch:.3f}, maxCompress={st_final.maxCompression:.3f}, maxSlide={st_final.maxSlide:.3f}"
    )

    skin_obj.data.vertices.foreach_set("co", solver.positions_view())
    skin_obj.data.color_attributes["DermaStrain"].data.foreach_set("color", solver.strain_rgba_view())
    skin_obj.data.update()

    # Render Stretched/Pinched PBR Skin
    set_heatmap_mode(mat, False)
    bpy.context.scene.render.filepath = str(OUT_DIR / "02_stretched_skin_pbr.png")
    bpy.ops.render.render(write_still=True)

    # Render Strain Heatmap (Red=Stretch, Blue=Compression, Green=Slide)
    set_heatmap_mode(mat, True)
    bpy.context.scene.render.filepath = str(OUT_DIR / "03_strain_heatmap.png")
    bpy.ops.render.render(write_still=True)

    # Save .blend file for interactive inspection in Blender UI
    set_heatmap_mode(mat, False)
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT_DIR / "dermasim_demo.blend"))
    print(f"[DermaSim] Saved renders and demo .blend to {OUT_DIR}")


if __name__ == "__main__":
    main()
