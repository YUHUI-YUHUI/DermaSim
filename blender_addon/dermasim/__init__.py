"""DermaSim Blender Add-on: C++17 XPBD Skin Stretching & Strain-Driven PBR Shader."""

bl_info = {
    "name": "DermaSim - XPBD Skin & Strain Shader",
    "author": "Bingxu Wang (王炳旭)",
    "version": (0, 1, 0),
    "blender": (4, 3, 0),
    "location": "View3D > Sidebar > DermaSim",
    "description": "C++17 graph-colored XPBD skin stretching/sliding solver with strain-driven wrinkle & SSS shader.",
    "category": "Physics",
}

import bmesh
import bpy
import numpy as np

from .bridge import DermaConfig, DermaPinchHandle, NativeSkinSolver
from .shader_builder import (
    COMP_DIR_ATTR_NAME,
    STRAIN_ATTR_NAME,
    build_derma_skin_material,
    ensure_derma_attributes,
    set_heatmap_mode,
)

# Runtime registry of active native solvers keyed by object name
_ACTIVE_SOLVERS: dict[str, NativeSkinSolver] = {}


def _extract_mesh_triangles(obj: bpy.types.Object):
    mesh = obj.data
    n_verts = len(mesh.vertices)
    coords = np.empty(n_verts * 3, dtype=np.float32)
    mesh.vertices.foreach_get("co", coords)

    # Triangulate copy via bmesh without altering original polygon mesh
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    bm.verts.ensure_lookup_table()
    tris = np.array([[v.index for v in f.verts] for f in bm.faces], dtype=np.uint32)
    # Pin boundary edges automatically so skin patch border stays anchored
    pins = np.zeros(n_verts, dtype=np.float32)
    for v in bm.verts:
        if v.is_boundary:
            pins[v.index] = 1.0
    bm.free()
    return coords.reshape(-1, 3), tris, pins


def _collect_handles(scene: bpy.types.Scene, skin_obj: bpy.types.Object) -> list[DermaPinchHandle]:
    inv_mat = skin_obj.matrix_world.inverted()
    handles: list[DermaPinchHandle] = []
    for obj in scene.objects:
        if obj.get("dermasim_handle"):
            local_pos = inv_mat @ obj.matrix_world.translation
            rest = obj.get("dermasim_rest_pos", (0.0, 0.0, 0.0))
            h = DermaPinchHandle()
            h.pos[0], h.pos[1], h.pos[2] = float(local_pos.x), float(local_pos.y), float(local_pos.z)
            h.restPos[0], h.restPos[1], h.restPos[2] = float(rest[0]), float(rest[1]), float(rest[2])
            h.radius = float(obj.get("dermasim_radius", 0.22))
            h.stiffness = float(obj.get("dermasim_stiffness", 0.85))
            h.active = 1 if not obj.hide_viewport else 0
            handles.append(h)
    return handles


def _sync_solver_to_mesh(obj: bpy.types.Object, solver: NativeSkinSolver) -> None:
    mesh = obj.data
    mesh.vertices.foreach_set("co", solver.positions_view())
    strain_attr, dir_attr = ensure_derma_attributes(mesh)
    strain_attr.data.foreach_set("color", solver.strain_rgba_view())
    dir_attr.data.foreach_set("color", solver.comp_dir_rgba_view())
    mesh.update()


def _frame_change_handler(scene: bpy.types.Scene) -> None:
    if not _ACTIVE_SOLVERS:
        return
    fps = scene.render.fps / max(scene.render.fps_base, 1e-6)
    dt = 1.0 / max(fps, 1.0)
    for name, solver in list(_ACTIVE_SOLVERS.items()):
        obj = scene.objects.get(name)
        if obj is None or obj.type != "MESH":
            continue
        if scene.frame_current == scene.frame_start:
            solver.reset()
        handles = _collect_handles(scene, obj)
        solver.set_pinch_handles(handles)
        solver.step(dt)
        _sync_solver_to_mesh(obj, solver)


class DERMASIM_OT_InitSkin(bpy.types.Operator):
    bl_idname = "dermasim.init_skin"
    bl_label = "Initialize C++ Skin Solver"
    bl_description = "Bind the active mesh to the C++17 XPBD skin solver and attach strain-driven PBR shader"

    def execute(self, context):
        obj = context.active_object
        if obj is None or obj.type != "MESH":
            self.report({"ERROR"}, "Select a Mesh object first.")
            return {"CANCELLED"}

        coords, tris, pins = _extract_mesh_triangles(obj)
        solver = NativeSkinSolver(coords, tris, pinned_weights=pins)
        _ACTIVE_SOLVERS[obj.name] = solver

        ensure_derma_attributes(obj.data)
        mat = build_derma_skin_material("DermaSim_Skin_Mat", heatmap=False)
        if obj.data.materials:
            obj.data.materials[0] = mat
        else:
            obj.data.materials.append(mat)
        _sync_solver_to_mesh(obj, solver)

        st = solver.stats()
        self.report(
            {"INFO"},
            f"DermaSim ready: {st.vertexCount} verts, {st.edgeCount} edges, "
            f"{st.edgeColorGroups}/{st.triColorGroups} color groups.",
        )
        return {"FINISHED"}


class DERMASIM_OT_AddHandle(bpy.types.Operator):
    bl_idname = "dermasim.add_handle"
    bl_label = "Add Pinch/Pull Handle"

    def execute(self, context):
        loc = context.scene.cursor.location.copy()
        empty = bpy.data.objects.new("DermaHandle", None)
        empty.empty_display_type = "SPHERE"
        empty.empty_display_size = 0.08
        empty.location = loc
        empty["dermasim_handle"] = True
        empty["dermasim_rest_pos"] = (float(loc.x), float(loc.y), float(loc.z))
        empty["dermasim_radius"] = 0.24
        empty["dermasim_stiffness"] = 0.85
        context.collection.objects.link(empty)
        return {"FINISHED"}


class DERMASIM_OT_ToggleHeatmap(bpy.types.Operator):
    bl_idname = "dermasim.toggle_heatmap"
    bl_label = "Toggle Strain Heatmap"

    def execute(self, context):
        mat = bpy.data.materials.get("DermaSim_Skin_Mat")
        if mat and mat.use_nodes:
            sw = mat.node_tree.nodes.get("DermaVizSwitch")
            if sw:
                cur = sw.inputs["Factor"].default_value > 0.5
                set_heatmap_mode(mat, not cur)
        return {"FINISHED"}


class DERMASIM_PT_Panel(bpy.types.Panel):
    bl_label = "DermaSim XPBD"
    bl_idname = "DERMASIM_PT_panel"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "DermaSim"

    def draw(self, context):
        layout = self.layout
        layout.operator("dermasim.init_skin", icon="MOD_SOFT")
        layout.operator("dermasim.add_handle", icon="EMPTY_AXIS")
        layout.operator("dermasim.toggle_heatmap", icon="SHADING_RENDERED")

        obj = context.active_object
        if obj and obj.name in _ACTIVE_SOLVERS:
            st = _ACTIVE_SOLVERS[obj.name].stats()
            box = layout.box()
            box.label(text=f"Verts: {st.vertexCount} | Tris: {st.triangleCount}")
            box.label(text=f"Colors: E={st.edgeColorGroups}, T={st.triColorGroups}")
            box.label(text=f"Step: {st.lastStepMs:.2f} ms")
            box.label(text=f"Stretch: {st.maxStretch:.3f} | Comp: {st.maxCompression:.3f}")


_CLASSES = (
    DERMASIM_OT_InitSkin,
    DERMASIM_OT_AddHandle,
    DERMASIM_OT_ToggleHeatmap,
    DERMASIM_PT_Panel,
)


def register():
    for cls in _CLASSES:
        bpy.utils.register_class(cls)
    if _frame_change_handler not in bpy.app.handlers.frame_change_post:
        bpy.app.handlers.frame_change_post.append(_frame_change_handler)


def unregister():
    if _frame_change_handler in bpy.app.handlers.frame_change_post:
        bpy.app.handlers.frame_change_post.remove(_frame_change_handler)
    for s in _ACTIVE_SOLVERS.values():
        s.close()
    _ACTIVE_SOLVERS.clear()
    for cls in reversed(_CLASSES):
        bpy.utils.unregister_class(cls)
