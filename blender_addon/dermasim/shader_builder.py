"""Procedural PBR Skin Shader driven by DermaSim per-vertex strain & principal compression direction."""

from __future__ import annotations

import bpy

STRAIN_ATTR_NAME = "DermaStrain"
COMP_DIR_ATTR_NAME = "DermaCompDir"


def ensure_derma_attributes(mesh: bpy.types.Mesh) -> tuple[bpy.types.Attribute, bpy.types.Attribute]:
    strain = mesh.color_attributes.get(STRAIN_ATTR_NAME)
    if strain is None:
        strain = mesh.color_attributes.new(
            name=STRAIN_ATTR_NAME, type="FLOAT_COLOR", domain="POINT"
        )
    comp_dir = mesh.color_attributes.get(COMP_DIR_ATTR_NAME)
    if comp_dir is None:
        comp_dir = mesh.color_attributes.new(
            name=COMP_DIR_ATTR_NAME, type="FLOAT_COLOR", domain="POINT"
        )
    return strain, comp_dir


# Backwards-compatible alias
def ensure_strain_attribute(mesh: bpy.types.Mesh) -> bpy.types.Attribute:
    return ensure_derma_attributes(mesh)[0]


def build_derma_skin_material(name: str = "DermaSim_Skin_Mat", heatmap: bool = False) -> bpy.types.Material:
    mat = bpy.data.materials.get(name)
    if mat is None:
        mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    nodes = nt.nodes
    links = nt.links

    out = nodes.new("ShaderNodeOutputMaterial")
    out.location = (1150, 0)

    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (820, 80)
    # Rich, natural warm skin tone (avoids washed-out look under studio AgX lighting)
    bsdf.inputs["Base Color"].default_value = (0.58, 0.36, 0.27, 1.0)
    bsdf.inputs["Roughness"].default_value = 0.44
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.42
    if "Subsurface Weight" in bsdf.inputs:
        bsdf.inputs["Subsurface Weight"].default_value = 0.28
    if "Subsurface Scale" in bsdf.inputs:
        bsdf.inputs["Subsurface Scale"].default_value = 0.015
    if "Subsurface Radius" in bsdf.inputs:
        bsdf.inputs["Subsurface Radius"].default_value = (1.0, 0.32, 0.18)
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = 0.06
    if "Coat Roughness" in bsdf.inputs:
        bsdf.inputs["Coat Roughness"].default_value = 0.28

    # Read DermaStrain: R=Stretch, G=Compression, B=Slide
    attr_strain = nodes.new("ShaderNodeAttribute")
    attr_strain.attribute_name = STRAIN_ATTR_NAME
    attr_strain.location = (-1000, 180)

    sep_strain = nodes.new("ShaderNodeSeparateColor")
    sep_strain.location = (-780, 180)
    links.new(attr_strain.outputs["Color"], sep_strain.inputs["Color"])

    # Read DermaCompDir: RGB = 0.5 * unit_comp_dir + 0.5
    attr_dir = nodes.new("ShaderNodeAttribute")
    attr_dir.attribute_name = COMP_DIR_ATTR_NAME
    attr_dir.location = (-1000, -340)

    # Decode direction from [0,1] -> [-1,1]
    dir_mul = nodes.new("ShaderNodeVectorMath")
    dir_mul.operation = "SCALE"
    dir_mul.inputs["Scale"].default_value = 2.0
    dir_mul.location = (-780, -340)
    links.new(attr_dir.outputs["Color"], dir_mul.inputs[0])

    dir_sub = nodes.new("ShaderNodeVectorMath")
    dir_sub.operation = "SUBTRACT"
    dir_sub.inputs[1].default_value = (1.0, 1.0, 1.0)
    dir_sub.location = (-580, -340)
    links.new(dir_mul.outputs["Vector"], dir_sub.inputs[0])

    dir_norm = nodes.new("ShaderNodeVectorMath")
    dir_norm.operation = "NORMALIZE"
    dir_norm.location = (-380, -340)
    links.new(dir_sub.outputs["Vector"], dir_norm.inputs[0])

    # --- 1. Base Color Modulation (Subtle organic skin pigment + tension blanch + crease shadow) ---
    tex_coord = nodes.new("ShaderNodeTexCoord")
    tex_coord.location = (-1000, -120)

    melanin_noise = nodes.new("ShaderNodeTexNoise")
    melanin_noise.location = (-740, 420)
    melanin_noise.inputs["Scale"].default_value = 14.0
    melanin_noise.inputs["Detail"].default_value = 5.0
    links.new(tex_coord.outputs["Object"], melanin_noise.inputs["Vector"])

    skin_base_mix = nodes.new("ShaderNodeMix")
    skin_base_mix.data_type = "RGBA"
    skin_base_mix.location = (-460, 400)
    skin_base_mix.inputs["A"].default_value = (0.54, 0.33, 0.24, 1.0)
    skin_base_mix.inputs["B"].default_value = (0.64, 0.41, 0.31, 1.0)
    links.new(melanin_noise.outputs["Fac"], skin_base_mix.inputs["Factor"])

    # Stretched skin: slightly lighter/blanched & warm-blushed dermis
    mix_stretch_col = nodes.new("ShaderNodeMix")
    mix_stretch_col.data_type = "RGBA"
    mix_stretch_col.location = (60, 280)
    mix_stretch_col.inputs["B"].default_value = (0.72, 0.46, 0.38, 1.0)
    links.new(sep_strain.outputs["Red"], mix_stretch_col.inputs["Factor"])
    links.new(skin_base_mix.outputs["Result"], mix_stretch_col.inputs["A"])

    # Compressed skin: subtle warm crease darkening
    mix_comp_col = nodes.new("ShaderNodeMix")
    mix_comp_col.data_type = "RGBA"
    mix_comp_col.location = (300, 280)
    mix_comp_col.inputs["B"].default_value = (0.42, 0.23, 0.17, 1.0)
    links.new(sep_strain.outputs["Green"], mix_comp_col.inputs["Factor"])
    links.new(mix_stretch_col.outputs["Result"], mix_comp_col.inputs["A"])

    # --- 2. Dynamic Roughness (Taut stretched skin = shinier; compressed = rougher) ---
    sub_strain = nodes.new("ShaderNodeMath")
    sub_strain.operation = "SUBTRACT"
    sub_strain.location = (-180, 60)
    links.new(sep_strain.outputs["Red"], sub_strain.inputs[0])
    links.new(sep_strain.outputs["Green"], sub_strain.inputs[1])

    map_rough = nodes.new("ShaderNodeMapRange")
    map_rough.location = (60, 60)
    map_rough.inputs["From Min"].default_value = -1.0
    map_rough.inputs["From Max"].default_value = 1.0
    map_rough.inputs["To Min"].default_value = 0.56
    map_rough.inputs["To Max"].default_value = 0.30
    links.new(sub_strain.outputs["Value"], map_rough.inputs["Value"])
    links.new(map_rough.outputs["Result"], bsdf.inputs["Roughness"])

    # --- 3. Dynamic SSS Weight (Stretched skin thins -> increased subsurface scattering) ---
    if "Subsurface Weight" in bsdf.inputs:
        map_sss = nodes.new("ShaderNodeMapRange")
        map_sss.location = (300, 60)
        map_sss.inputs["From Min"].default_value = 0.0
        map_sss.inputs["From Max"].default_value = 1.0
        map_sss.inputs["To Min"].default_value = 0.24
        map_sss.inputs["To Max"].default_value = 0.58
        links.new(sep_strain.outputs["Red"], map_sss.inputs["Value"])
        links.new(map_sss.outputs["Result"], bsdf.inputs["Subsurface Weight"])

    # --- 4. Anisotropic Compression-Aligned Micro-Wrinkles + Skin Pores ---
    # Project Object position onto local principal compression axis: phase = dot(P, d_comp)
    # Since sin(dot(P, d_comp) * freq) varies along d_comp, its ridges run PERPENDICULAR to d_comp!
    dot_phase = nodes.new("ShaderNodeVectorMath")
    dot_phase.operation = "DOT_PRODUCT"
    dot_phase.location = (-160, -280)
    links.new(tex_coord.outputs["Object"], dot_phase.inputs[0])
    links.new(dir_norm.outputs["Vector"], dot_phase.inputs[1])

    # Organic distortion noise so wrinkles look biological, never mechanical stripes
    org_noise = nodes.new("ShaderNodeTexNoise")
    org_noise.location = (-560, -560)
    org_noise.inputs["Scale"].default_value = 16.0
    org_noise.inputs["Detail"].default_value = 4.0
    org_noise.inputs["Roughness"].default_value = 0.55
    links.new(tex_coord.outputs["Object"], org_noise.inputs["Vector"])

    # Combine phase * frequency + organic warp -> smooth wrinkle profile (lower freq avoids aliasing)
    mul_freq = nodes.new("ShaderNodeMath")
    mul_freq.operation = "MULTIPLY"
    mul_freq.inputs[1].default_value = 52.0
    mul_freq.location = (20, -280)
    links.new(dot_phase.outputs["Value"], mul_freq.inputs[0])

    mul_warp = nodes.new("ShaderNodeMath")
    mul_warp.operation = "MULTIPLY"
    mul_warp.inputs[1].default_value = 4.2
    mul_warp.location = (-180, -520)
    links.new(org_noise.outputs["Fac"], mul_warp.inputs[0])

    add_phase = nodes.new("ShaderNodeMath")
    add_phase.operation = "ADD"
    add_phase.location = (200, -340)
    links.new(mul_freq.outputs["Value"], add_phase.inputs[0])
    links.new(mul_warp.outputs["Value"], add_phase.inputs[1])

    sin_wrinkle = nodes.new("ShaderNodeMath")
    sin_wrinkle.operation = "SINE"
    sin_wrinkle.location = (360, -340)
    links.new(add_phase.outputs["Value"], sin_wrinkle.inputs[0])

    # Fine skin pores (Voronoi + Noise, smoothed out where Stretch R is high)
    pore_noise = nodes.new("ShaderNodeTexNoise")
    pore_noise.location = (-560, -120)
    pore_noise.inputs["Scale"].default_value = 130.0
    pore_noise.inputs["Detail"].default_value = 6.0
    pore_noise.inputs["Roughness"].default_value = 0.65
    links.new(tex_coord.outputs["Object"], pore_noise.inputs["Vector"])

    pore_atten = nodes.new("ShaderNodeMapRange")
    pore_atten.location = (-160, -100)
    pore_atten.inputs["From Min"].default_value = 0.0
    pore_atten.inputs["From Max"].default_value = 1.0
    pore_atten.inputs["To Min"].default_value = 0.16
    pore_atten.inputs["To Max"].default_value = 0.03
    links.new(sep_strain.outputs["Red"], pore_atten.inputs["Value"])

    bump_pores = nodes.new("ShaderNodeBump")
    bump_pores.location = (180, -140)
    bump_pores.inputs["Distance"].default_value = 0.0018
    links.new(pore_atten.outputs["Result"], bump_pores.inputs["Strength"])
    links.new(pore_noise.outputs["Fac"], bump_pores.inputs["Height"])

    # Modulate anisotropic wrinkle bump strictly by Compression (G)
    wrinkle_str = nodes.new("ShaderNodeMapRange")
    wrinkle_str.location = (360, -160)
    wrinkle_str.inputs["From Min"].default_value = 0.08
    wrinkle_str.inputs["From Max"].default_value = 0.90
    wrinkle_str.inputs["To Min"].default_value = 0.0
    wrinkle_str.inputs["To Max"].default_value = 0.65
    links.new(sep_strain.outputs["Green"], wrinkle_str.inputs["Value"])

    bump_wrinkles = nodes.new("ShaderNodeBump")
    bump_wrinkles.location = (580, -240)
    bump_wrinkles.inputs["Distance"].default_value = 0.0032
    links.new(wrinkle_str.outputs["Result"], bump_wrinkles.inputs["Strength"])
    links.new(sin_wrinkle.outputs["Value"], bump_wrinkles.inputs["Height"])
    links.new(bump_pores.outputs["Normal"], bump_wrinkles.inputs["Normal"])
    links.new(bump_wrinkles.outputs["Normal"], bsdf.inputs["Normal"])

    # --- 5. Debug Strain Heatmap Switch (Red=Stretch, Blue=Compression, Green=Slide) ---
    heat_combine = nodes.new("ShaderNodeCombineColor")
    heat_combine.location = (340, 480)
    links.new(sep_strain.outputs["Red"], heat_combine.inputs["Red"])
    links.new(sep_strain.outputs["Blue"], heat_combine.inputs["Green"])
    links.new(sep_strain.outputs["Green"], heat_combine.inputs["Blue"])

    viz_switch = nodes.new("ShaderNodeMix")
    viz_switch.name = "DermaVizSwitch"
    viz_switch.data_type = "RGBA"
    viz_switch.location = (560, 320)
    viz_switch.inputs["Factor"].default_value = 1.0 if heatmap else 0.0
    links.new(mix_comp_col.outputs["Result"], viz_switch.inputs["A"])
    links.new(heat_combine.outputs["Color"], viz_switch.inputs["B"])
    links.new(viz_switch.outputs["Result"], bsdf.inputs["Base Color"])

    links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return mat


def set_heatmap_mode(mat: bpy.types.Material, enabled: bool) -> None:
    if not mat or not mat.use_nodes:
        return
    node = mat.node_tree.nodes.get("DermaVizSwitch")
    if node is not None:
        node.inputs["Factor"].default_value = 1.0 if enabled else 0.0
