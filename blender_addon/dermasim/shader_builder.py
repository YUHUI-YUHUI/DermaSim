"""Procedural PBR Skin Shader driven by DermaSim per-vertex strain attributes."""

from __future__ import annotations

import bpy

STRAIN_ATTR_NAME = "DermaStrain"


def ensure_strain_attribute(mesh: bpy.types.Mesh) -> bpy.types.Attribute:
    attr = mesh.color_attributes.get(STRAIN_ATTR_NAME)
    if attr is None:
        attr = mesh.color_attributes.new(
            name=STRAIN_ATTR_NAME, type="FLOAT_COLOR", domain="POINT"
        )
    return attr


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
    out.location = (950, 0)

    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (620, 80)
    # Realistic skin defaults for Blender 4.3 Principled BSDF
    bsdf.inputs["Base Color"].default_value = (0.76, 0.54, 0.43, 1.0)
    bsdf.inputs["Roughness"].default_value = 0.42
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.45
    if "Subsurface Weight" in bsdf.inputs:
        bsdf.inputs["Subsurface Weight"].default_value = 0.35
    if "Subsurface Scale" in bsdf.inputs:
        bsdf.inputs["Subsurface Scale"].default_value = 0.018
    if "Subsurface Radius" in bsdf.inputs:
        bsdf.inputs["Subsurface Radius"].default_value = (1.0, 0.35, 0.20)
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = 0.08
    if "Coat Roughness" in bsdf.inputs:
        bsdf.inputs["Coat Roughness"].default_value = 0.25

    # Read DermaStrain Color Attribute: R=Stretch, G=Compression, B=Slide
    attr_node = nodes.new("ShaderNodeAttribute")
    attr_node.attribute_name = STRAIN_ATTR_NAME
    attr_node.location = (-820, 120)

    sep = nodes.new("ShaderNodeSeparateColor")
    sep.location = (-600, 120)
    links.new(attr_node.outputs["Color"], sep.inputs["Color"])

    # --- 1. Base Color Modulation (Stretch blanch/blush + Compression fold deepening) ---
    mix_stretch_col = nodes.new("ShaderNodeMix")
    mix_stretch_col.data_type = "RGBA"
    mix_stretch_col.location = (60, 260)
    mix_stretch_col.inputs["A"].default_value = (0.76, 0.54, 0.43, 1.0)  # Neutral skin
    mix_stretch_col.inputs["B"].default_value = (0.86, 0.57, 0.50, 1.0)  # Stretched thin/blush
    links.new(sep.outputs["Red"], mix_stretch_col.inputs["Factor"])

    mix_comp_col = nodes.new("ShaderNodeMix")
    mix_comp_col.data_type = "RGBA"
    mix_comp_col.location = (280, 260)
    mix_comp_col.inputs["B"].default_value = (0.58, 0.36, 0.28, 1.0)     # Compressed crease shadow
    links.new(sep.outputs["Green"], mix_comp_col.inputs["Factor"])
    links.new(mix_stretch_col.outputs["Result"], mix_comp_col.inputs["A"])

    # --- 2. Dynamic Roughness (Stretch -> smoother/taut, Compress -> rougher micro-folds) ---
    map_rough = nodes.new("ShaderNodeMapRange")
    map_rough.location = (60, 40)
    map_rough.inputs["From Min"].default_value = -1.0
    map_rough.inputs["From Max"].default_value = 1.0
    map_rough.inputs["To Min"].default_value = 0.54  # compressed
    map_rough.inputs["To Max"].default_value = 0.28  # stretched taut
    sub_strain = nodes.new("ShaderNodeMath")
    sub_strain.operation = "SUBTRACT"
    sub_strain.location = (-160, 40)
    links.new(sep.outputs["Red"], sub_strain.inputs[0])
    links.new(sep.outputs["Green"], sub_strain.inputs[1])
    links.new(sub_strain.outputs["Value"], map_rough.inputs["Value"])
    links.new(map_rough.outputs["Result"], bsdf.inputs["Roughness"])

    # --- 3. Dynamic SSS Weight (Stretched skin thins -> higher subsurface scattering) ---
    if "Subsurface Weight" in bsdf.inputs:
        map_sss = nodes.new("ShaderNodeMapRange")
        map_sss.location = (280, 40)
        map_sss.inputs["From Min"].default_value = 0.0
        map_sss.inputs["From Max"].default_value = 1.0
        map_sss.inputs["To Min"].default_value = 0.30
        map_sss.inputs["To Max"].default_value = 0.65
        links.new(sep.outputs["Red"], map_sss.inputs["Value"])
        links.new(map_sss.outputs["Result"], bsdf.inputs["Subsurface Weight"])

    # --- 4. Procedural Skin Pores + Compression-Driven Dynamic Micro-Wrinkles ---
    tex_coord = nodes.new("ShaderNodeTexCoord")
    tex_coord.location = (-820, -260)

    # Fine skin pores (attenuated by stretch)
    pore_noise = nodes.new("ShaderNodeTexNoise")
    pore_noise.location = (-560, -200)
    pore_noise.inputs["Scale"].default_value = 95.0
    pore_noise.inputs["Detail"].default_value = 6.0
    pore_noise.inputs["Roughness"].default_value = 0.65
    links.new(tex_coord.outputs["Object"], pore_noise.inputs["Vector"])

    # Compression wrinkles: layered wave + noise distortion
    wrinkle_wave = nodes.new("ShaderNodeTexWave")
    wrinkle_wave.location = (-560, -440)
    wrinkle_wave.wave_type = "BANDS"
    wrinkle_wave.bands_direction = "Y"
    wrinkle_wave.wave_profile = "SIN"
    wrinkle_wave.inputs["Scale"].default_value = 18.0
    wrinkle_wave.inputs["Distortion"].default_value = 5.5
    wrinkle_wave.inputs["Detail"].default_value = 3.0
    links.new(tex_coord.outputs["Object"], wrinkle_wave.inputs["Vector"])

    # Attenuate pores under stretch: pore_weight = 1 - 0.65 * stretch
    pore_atten = nodes.new("ShaderNodeMapRange")
    pore_atten.location = (-320, -160)
    pore_atten.inputs["From Min"].default_value = 0.0
    pore_atten.inputs["From Max"].default_value = 1.0
    pore_atten.inputs["To Min"].default_value = 0.14
    pore_atten.inputs["To Max"].default_value = 0.04
    links.new(sep.outputs["Red"], pore_atten.inputs["Value"])

    bump_pores = nodes.new("ShaderNodeBump")
    bump_pores.location = (60, -220)
    bump_pores.inputs["Distance"].default_value = 0.0025
    links.new(pore_atten.outputs["Result"], bump_pores.inputs["Strength"])
    links.new(pore_noise.outputs["Fac"], bump_pores.inputs["Height"])

    # Amplify wrinkle bump strictly where Compression (G) > 0
    wrinkle_strength = nodes.new("ShaderNodeMapRange")
    wrinkle_strength.location = (-120, -420)
    wrinkle_strength.inputs["From Min"].default_value = 0.05
    wrinkle_strength.inputs["From Max"].default_value = 0.85
    wrinkle_strength.inputs["To Min"].default_value = 0.0
    wrinkle_strength.inputs["To Max"].default_value = 0.85
    links.new(sep.outputs["Green"], wrinkle_strength.inputs["Value"])

    bump_wrinkles = nodes.new("ShaderNodeBump")
    bump_wrinkles.location = (320, -280)
    bump_wrinkles.inputs["Distance"].default_value = 0.008
    links.new(wrinkle_strength.outputs["Result"], bump_wrinkles.inputs["Strength"])
    links.new(wrinkle_wave.outputs["Fac"], bump_wrinkles.inputs["Height"])
    links.new(bump_pores.outputs["Normal"], bump_wrinkles.inputs["Normal"])
    links.new(bump_wrinkles.outputs["Normal"], bsdf.inputs["Normal"])

    # --- 5. Optional Strain Heatmap Visualization Switch ---
    # Red = Stretch, Cyan/Blue = Compression, Neutral = Dark Gray
    heat_combine = nodes.new("ShaderNodeCombineColor")
    heat_combine.location = (280, 480)
    links.new(sep.outputs["Red"], heat_combine.inputs["Red"])
    links.new(sep.outputs["Blue"], heat_combine.inputs["Green"])
    links.new(sep.outputs["Green"], heat_combine.inputs["Blue"])

    viz_switch = nodes.new("ShaderNodeMix")
    viz_switch.name = "DermaVizSwitch"
    viz_switch.data_type = "RGBA"
    viz_switch.location = (440, 320)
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
