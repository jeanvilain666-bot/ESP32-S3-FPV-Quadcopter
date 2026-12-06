import json
import math
import os
import random
import sys

import bmesh
import bpy
import mathutils


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from render_paths import next_render_path

SIM_DATA_PATH = os.path.join(SCRIPT_DIR, "flight_sim_data.json")
OUT_BLEND_PATH = os.path.join(SCRIPT_DIR, "fpv_drone_sim.blend")
OUT_PREVIEW_PATH = next_render_path("images", "preview_flight", "png")
OUT_HERO_PATH = next_render_path("images", "render_hero_closeup", "png")
OUT_PAD_PATH = next_render_path("images", "render_pad_closeup", "png")
OUT_CHASE_PATH = next_render_path("images", "render_chase_flight", "png")
OUT_FPV_PATH = next_render_path("images", "render_fpv_view", "png")
OUT_VIDEO_PATH = next_render_path("videos", "fpv_drone_sim", "mp4")


# ---------------------------------------------------------------------------
# Procedural PBR Material Library (Blender 5.1 safe)
# ---------------------------------------------------------------------------

def _new_mat(name):
    mat = bpy.data.materials.new(name=name)
    if mat.node_tree is None:
        mat.use_nodes = True
    return mat


def _get_bsdf(mat):
    return next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")


def _set_input(node, name, value):
    if name in node.inputs:
        node.inputs[name].default_value = value


def make_basic_pbr(
    name,
    color,
    metallic=0.0,
    roughness=0.4,
    coat=0.0,
    coat_roughness=0.1,
    transmission=0.0,
    ior=1.45,
    emission=None,
    emission_strength=0.0,
    thin_film_nm=0.0,
    thin_film_ior=1.38,
    alpha=1.0,
):
    mat = _new_mat(name)
    bsdf = _get_bsdf(mat)
    _set_input(bsdf, "Base Color", (*color, 1.0))
    _set_input(bsdf, "Metallic", metallic)
    _set_input(bsdf, "Roughness", roughness)
    _set_input(bsdf, "IOR", ior)
    _set_input(bsdf, "Coat Weight", coat)
    _set_input(bsdf, "Coat Roughness", coat_roughness)
    _set_input(bsdf, "Transmission Weight", transmission)
    _set_input(bsdf, "Alpha", alpha)
    if thin_film_nm > 0.0:
        _set_input(bsdf, "Thin Film Thickness", thin_film_nm)
        _set_input(bsdf, "Thin Film IOR", thin_film_ior)
    if emission is not None and emission_strength > 0.0:
        _set_input(bsdf, "Emission Color", (*emission, 1.0))
        _set_input(bsdf, "Emission Strength", emission_strength)
    mat.diffuse_color = (*color, alpha)
    return mat


def make_carbon_fiber_mat(name="CarbonFiber3K"):
    """Procedural 3K twill woven carbon fiber with resin clearcoat & micro-bump."""
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tex_coord = nodes.new("ShaderNodeTexCoord")
    mapping = nodes.new("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (240.0, 240.0, 240.0)
    mapping.inputs["Rotation"].default_value = (0.0, 0.0, math.radians(45.0))
    links.new(tex_coord.outputs["Object"], mapping.inputs["Vector"])

    checker = nodes.new("ShaderNodeTexChecker")
    checker.inputs["Scale"].default_value = 4.0
    checker.inputs["Color1"].default_value = (0.012, 0.014, 0.017, 1.0)
    checker.inputs["Color2"].default_value = (0.060, 0.064, 0.074, 1.0)
    links.new(mapping.outputs["Vector"], checker.inputs["Vector"])

    wave = nodes.new("ShaderNodeTexWave")
    wave.wave_type = "BANDS"
    wave.bands_direction = "DIAGONAL"
    wave.inputs["Scale"].default_value = 6.0
    wave.inputs["Distortion"].default_value = 0.20
    links.new(mapping.outputs["Vector"], wave.inputs["Vector"])

    mix_col = nodes.new("ShaderNodeMix")
    mix_col.data_type = "RGBA"
    mix_col.inputs["Factor"].default_value = 0.35
    links.new(checker.outputs["Color"], mix_col.inputs[6])
    links.new(wave.outputs["Color"], mix_col.inputs[7])

    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.0
    ramp.color_ramp.elements[0].color = (0.010, 0.011, 0.014, 1.0)
    ramp.color_ramp.elements[1].position = 1.0
    ramp.color_ramp.elements[1].color = (0.072, 0.076, 0.088, 1.0)
    links.new(mix_col.outputs[2], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])

    rough_mr = nodes.new("ShaderNodeMapRange")
    rough_mr.inputs["To Min"].default_value = 0.16
    rough_mr.inputs["To Max"].default_value = 0.42
    links.new(checker.outputs["Fac"], rough_mr.inputs["Value"])
    links.new(rough_mr.outputs["Result"], bsdf.inputs["Roughness"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.16
    bump.inputs["Distance"].default_value = 0.0005
    links.new(checker.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set_input(bsdf, "Metallic", 0.22)
    _set_input(bsdf, "Coat Weight", 0.65)
    _set_input(bsdf, "Coat Roughness", 0.10)
    mat.diffuse_color = (0.04, 0.045, 0.052, 1.0)
    return mat


def make_anodized_metal_mat(name, color, roughness=0.20):
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tc = nodes.new("ShaderNodeTexCoord")
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 460.0
    noise.inputs["Detail"].default_value = 6.0
    links.new(tc.outputs["Object"], noise.inputs["Vector"])

    mr = nodes.new("ShaderNodeMapRange")
    mr.inputs["To Min"].default_value = max(0.08, roughness - 0.06)
    mr.inputs["To Max"].default_value = min(0.55, roughness + 0.07)
    links.new(noise.outputs["Fac"], mr.inputs["Value"])
    links.new(mr.outputs["Result"], bsdf.inputs["Roughness"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.04
    bump.inputs["Distance"].default_value = 0.0002
    links.new(noise.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set_input(bsdf, "Base Color", (*color, 1.0))
    _set_input(bsdf, "Metallic", 0.95)
    _set_input(bsdf, "Coat Weight", 0.30)
    _set_input(bsdf, "Coat Roughness", 0.08)
    mat.diffuse_color = (*color, 1.0)
    return mat


def make_copper_winding_mat(name="CopperWindings"):
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tc = nodes.new("ShaderNodeTexCoord")
    wave = nodes.new("ShaderNodeTexWave")
    wave.wave_type = "RINGS"
    wave.rings_direction = "Z"
    wave.inputs["Scale"].default_value = 380.0
    links.new(tc.outputs["Object"], wave.inputs["Vector"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.34
    bump.inputs["Distance"].default_value = 0.0004
    links.new(wave.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set_input(bsdf, "Base Color", (0.88, 0.38, 0.12, 1.0))
    _set_input(bsdf, "Metallic", 0.98)
    _set_input(bsdf, "Roughness", 0.22)
    _set_input(bsdf, "Coat Weight", 0.40)
    _set_input(bsdf, "Coat Roughness", 0.10)
    mat.diffuse_color = (0.85, 0.40, 0.14, 1.0)
    return mat


def make_tpu_mat(name="TpuOrange", color=(0.90, 0.20, 0.015)):
    """3D-printed tangerine TPU with subtle horizontal FDM layer-line bump."""
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tc = nodes.new("ShaderNodeTexCoord")
    wave = nodes.new("ShaderNodeTexWave")
    wave.wave_type = "BANDS"
    wave.bands_direction = "Z"
    wave.inputs["Scale"].default_value = 520.0
    wave.inputs["Distortion"].default_value = 0.30
    links.new(tc.outputs["Object"], wave.inputs["Vector"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.10
    bump.inputs["Distance"].default_value = 0.0003
    links.new(wave.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set_input(bsdf, "Base Color", (*color, 1.0))
    _set_input(bsdf, "Roughness", 0.40)
    _set_input(bsdf, "Subsurface Weight", 0.06)
    _set_input(bsdf, "Coat Weight", 0.15)
    _set_input(bsdf, "Coat Roughness", 0.28)
    mat.diffuse_color = (*color, 1.0)
    return mat


def make_asphalt_mat(name="AirfieldAsphalt"):
    """Rich weathered dark tarmac with aggregate grain, macro oil patches, and crack variation."""
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tc = nodes.new("ShaderNodeTexCoord")

    n_macro = nodes.new("ShaderNodeTexNoise")
    n_macro.inputs["Scale"].default_value = 0.14
    n_macro.inputs["Detail"].default_value = 7.0
    n_macro.inputs["Roughness"].default_value = 0.65
    links.new(tc.outputs["Object"], n_macro.inputs["Vector"])

    n_fine = nodes.new("ShaderNodeTexNoise")
    n_fine.inputs["Scale"].default_value = 18.0
    n_fine.inputs["Detail"].default_value = 12.0
    n_fine.inputs["Roughness"].default_value = 0.78
    links.new(tc.outputs["Object"], n_fine.inputs["Vector"])

    vor = nodes.new("ShaderNodeTexVoronoi")
    vor.feature = "F1"
    vor.inputs["Scale"].default_value = 55.0
    links.new(tc.outputs["Object"], vor.inputs["Vector"])

    mix_col = nodes.new("ShaderNodeMix")
    mix_col.data_type = "FLOAT"
    mix_col.inputs["Factor"].default_value = 0.42
    links.new(n_macro.outputs["Fac"], mix_col.inputs[2])
    links.new(n_fine.outputs["Fac"], mix_col.inputs[3])

    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.24
    ramp.color_ramp.elements[0].color = (0.018, 0.020, 0.023, 1.0)
    e_mid = ramp.color_ramp.elements.new(0.54)
    e_mid.color = (0.038, 0.041, 0.046, 1.0)
    ramp.color_ramp.elements[2].position = 0.82
    ramp.color_ramp.elements[2].color = (0.068, 0.070, 0.074, 1.0)
    links.new(mix_col.outputs[0], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])

    rough_mr = nodes.new("ShaderNodeMapRange")
    rough_mr.inputs["From Min"].default_value = 0.22
    rough_mr.inputs["From Max"].default_value = 0.78
    rough_mr.inputs["To Min"].default_value = 0.56
    rough_mr.inputs["To Max"].default_value = 0.92
    links.new(n_macro.outputs["Fac"], rough_mr.inputs["Value"])
    links.new(rough_mr.outputs["Result"], bsdf.inputs["Roughness"])

    mix_bump = nodes.new("ShaderNodeMix")
    mix_bump.data_type = "FLOAT"
    mix_bump.inputs["Factor"].default_value = 0.45
    links.new(n_fine.outputs["Fac"], mix_bump.inputs[2])
    links.new(vor.outputs["Distance"], mix_bump.inputs[3])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.55
    bump.inputs["Distance"].default_value = 0.015
    links.new(mix_bump.outputs[0], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    mat.diffuse_color = (0.04, 0.042, 0.046, 1.0)
    return mat


def make_concrete_mat(name="HelipadConcrete"):
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tc = nodes.new("ShaderNodeTexCoord")
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 4.2
    noise.inputs["Detail"].default_value = 10.0
    noise.inputs["Roughness"].default_value = 0.72
    links.new(tc.outputs["Object"], noise.inputs["Vector"])

    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.24
    ramp.color_ramp.elements[0].color = (0.10, 0.105, 0.110, 1.0)
    ramp.color_ramp.elements[1].position = 0.80
    ramp.color_ramp.elements[1].color = (0.22, 0.222, 0.220, 1.0)
    links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.30
    bump.inputs["Distance"].default_value = 0.008
    links.new(noise.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set_input(bsdf, "Roughness", 0.85)
    mat.diffuse_color = (0.16, 0.165, 0.17, 1.0)
    return mat


def make_meadow_mat(name="MeadowTerrain"):
    """Natural olive/golden dry meadow grass with multi-scale soil & tuft variation."""
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tc = nodes.new("ShaderNodeTexCoord")
    n1 = nodes.new("ShaderNodeTexNoise")
    n1.inputs["Scale"].default_value = 0.06
    n1.inputs["Detail"].default_value = 9.0
    n1.inputs["Roughness"].default_value = 0.68
    links.new(tc.outputs["Object"], n1.inputs["Vector"])

    n2 = nodes.new("ShaderNodeTexNoise")
    n2.inputs["Scale"].default_value = 9.5
    n2.inputs["Detail"].default_value = 10.0
    n2.inputs["Roughness"].default_value = 0.76
    links.new(tc.outputs["Object"], n2.inputs["Vector"])

    mix_f = nodes.new("ShaderNodeMix")
    mix_f.data_type = "FLOAT"
    mix_f.inputs["Factor"].default_value = 0.42
    links.new(n1.outputs["Fac"], mix_f.inputs[2])
    links.new(n2.outputs["Fac"], mix_f.inputs[3])

    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.22
    ramp.color_ramp.elements[0].color = (0.025, 0.055, 0.015, 1.0)
    e_mid = ramp.color_ramp.elements.new(0.55)
    e_mid.color = (0.060, 0.095, 0.022, 1.0)
    ramp.color_ramp.elements[2].position = 0.82
    ramp.color_ramp.elements[2].color = (0.125, 0.110, 0.038, 1.0)
    links.new(mix_f.outputs[0], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.60
    bump.inputs["Distance"].default_value = 0.06
    links.new(n2.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set_input(bsdf, "Roughness", 0.92)
    mat.diffuse_color = (0.06, 0.09, 0.025, 1.0)
    return mat


def make_foliage_mat(name, base_dark, base_light):
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tc = nodes.new("ShaderNodeTexCoord")
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 4.5
    noise.inputs["Detail"].default_value = 10.0
    noise.inputs["Roughness"].default_value = 0.78
    links.new(tc.outputs["Object"], noise.inputs["Vector"])

    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.25
    ramp.color_ramp.elements[0].color = (*base_dark, 1.0)
    ramp.color_ramp.elements[1].position = 0.78
    ramp.color_ramp.elements[1].color = (*base_light, 1.0)
    links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.55
    bump.inputs["Distance"].default_value = 0.08
    links.new(noise.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set_input(bsdf, "Roughness", 0.86)
    _set_input(bsdf, "Subsurface Weight", 0.12)
    mat.diffuse_color = (*base_light, 1.0)
    return mat


def make_gate_fabric_mat(name="GateStealthNylon", color=(0.032, 0.036, 0.044)):
    """Matte ripstop racing gate nylon with subtle weave bump."""
    mat = _new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _get_bsdf(mat)

    tc = nodes.new("ShaderNodeTexCoord")
    chk = nodes.new("ShaderNodeTexChecker")
    chk.inputs["Scale"].default_value = 90.0
    links.new(tc.outputs["Object"], chk.inputs["Vector"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.08
    bump.inputs["Distance"].default_value = 0.002
    links.new(chk.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set_input(bsdf, "Base Color", (*color, 1.0))
    _set_input(bsdf, "Roughness", 0.65)
    _set_input(bsdf, "Sheen Weight", 0.35)
    mat.diffuse_color = (*color, 1.0)
    return mat


# ---------------------------------------------------------------------------
# Precision BMesh Geometry Helpers
# ---------------------------------------------------------------------------

def _link_obj(obj, parent=None):
    bpy.context.collection.objects.link(obj)
    if parent is not None:
        obj.parent = parent
    return obj


def _set_smooth(mesh, smooth=True):
    for p in mesh.polygons:
        p.use_smooth = smooth


def add_bevel_box(name, size, loc, mat, parent=None, rot_euler=(0.0, 0.0, 0.0), bevel=0.0005, segs=2):
    mesh = bpy.data.meshes.new(name + "_Mesh")
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=size, verts=bm.verts)
    if bevel > 0.0:
        bmesh.ops.bevel(
            bm,
            geom=list(bm.edges),
            offset=bevel,
            segments=segs,
            affect="EDGES",
            clamp_overlap=True,
        )
    bm.to_mesh(mesh)
    bm.free()
    _set_smooth(mesh, segs >= 2 and bevel > 0.0)
    obj = bpy.data.objects.new(name, mesh)
    obj.location = loc
    obj.rotation_euler = rot_euler
    obj.data.materials.append(mat)
    return _link_obj(obj, parent)


def add_extruded_plate(name, pts_2d, thickness, loc, mat, parent=None, rot_euler=(0.0, 0.0, 0.0), bevel=0.00035):
    mesh = bpy.data.meshes.new(name + "_Mesh")
    bm = bmesh.new()
    verts = [bm.verts.new((x, y, -0.5 * thickness)) for x, y in pts_2d]
    face = bm.faces.new(verts)
    ret = bmesh.ops.extrude_face_region(bm, geom=[face])
    extruded_verts = [e for e in ret["geom"] if isinstance(e, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, vec=(0.0, 0.0, thickness), verts=extruded_verts)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    if bevel > 0.0:
        bmesh.ops.bevel(
            bm,
            geom=list(bm.edges),
            offset=bevel,
            segments=2,
            affect="EDGES",
            clamp_overlap=True,
        )
    bm.to_mesh(mesh)
    bm.free()
    _set_smooth(mesh, False)
    obj = bpy.data.objects.new(name, mesh)
    obj.location = loc
    obj.rotation_euler = rot_euler
    obj.data.materials.append(mat)
    return _link_obj(obj, parent)


def add_cyl(name, r_bot, r_top, depth, loc, mat, parent=None, rot_euler=(0.0, 0.0, 0.0), verts=28, bevel=0.0003):
    mesh = bpy.data.meshes.new(name + "_Mesh")
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        cap_tris=False,
        segments=verts,
        radius1=r_bot,
        radius2=r_top,
        depth=depth,
    )
    if bevel > 0.0:
        cap_edges = [e for e in bm.edges if abs(e.verts[0].co.z - e.verts[1].co.z) < 1e-5]
        bmesh.ops.bevel(
            bm,
            geom=cap_edges,
            offset=bevel,
            segments=2,
            affect="EDGES",
            clamp_overlap=True,
        )
    bm.to_mesh(mesh)
    bm.free()
    _set_smooth(mesh, True)
    obj = bpy.data.objects.new(name, mesh)
    obj.location = loc
    obj.rotation_euler = rot_euler
    obj.data.materials.append(mat)
    return _link_obj(obj, parent)


def add_hex_bolt(name, loc, mat, parent, radius=0.0018, head_h=0.0014, rot_euler=(0.0, 0.0, 0.0)):
    return add_cyl(name, radius, radius, head_h, loc, mat, parent, rot_euler=rot_euler, verts=12, bevel=0.00025)


def add_wire_curve(name, points, radius, mat, parent=None, res=6):
    curve_data = bpy.data.curves.new(name + "_Curve", type="CURVE")
    curve_data.dimensions = "3D"
    curve_data.bevel_depth = radius
    curve_data.bevel_resolution = res
    curve_data.resolution_u = 10
    spline = curve_data.splines.new("NURBS")
    spline.points.add(len(points) - 1)
    for i, pt in enumerate(points):
        spline.points[i].co = (pt[0], pt[1], pt[2], 1.0)
    spline.use_endpoint_u = True
    obj = bpy.data.objects.new(name, curve_data)
    obj.data.materials.append(mat)
    return _link_obj(obj, parent)


# ---------------------------------------------------------------------------
# High-Detail 3.5" FPV Quadcopter Sub-Assemblies
# ---------------------------------------------------------------------------

def build_airfoil_propeller(name, radius, ccw, loc, mat_prop, mat_steel, parent):
    """Realistic curved, twisted-airfoil 3.5-inch tri-blade polycarbonate propeller."""
    hub_empty = bpy.data.objects.new(name + "_Pivot", None)
    hub_empty.empty_display_size = 0.008
    hub_empty.location = loc
    hub_empty.parent = parent
    bpy.context.collection.objects.link(hub_empty)

    add_cyl(name + "_Hub", 0.0056, 0.0050, 0.0052, (0.0, 0.0, 0.0), mat_prop, hub_empty, verts=24, bevel=0.0004)
    add_cyl(name + "_SpinnerNut", 0.0028, 0.0018, 0.0032, (0.0, 0.0, 0.0030), mat_steel, hub_empty, verts=6, bevel=0.0002)

    pitch_sign = 1.0 if ccw else -1.0

    stations = [
        (0.11, 0.0054, 0.0022, 30.0, 0.0000, 0.0000),
        (0.24, 0.0088, 0.0016, 26.0, 0.0008, 0.0002),
        (0.42, 0.0118, 0.0013, 21.5, 0.0014, 0.0004),
        (0.62, 0.0126, 0.0011, 17.5, 0.0012, 0.0005),
        (0.80, 0.0110, 0.0009, 14.5, -0.0004, 0.0005),
        (0.93, 0.0078, 0.0007, 12.5, -0.0022, 0.0003),
        (1.00, 0.0036, 0.0005, 11.0, -0.0034, 0.0001),
    ]
    profile_u = [
        (-0.50, 0.00),
        (-0.30, 0.48),
        (0.00, 0.62),
        (0.30, 0.42),
        (0.50, 0.00),
        (0.28, -0.18),
        (0.00, -0.14),
        (-0.28, -0.22),
    ]

    mesh = bpy.data.meshes.new(name + "_BladesMesh")
    bm = bmesh.new()
    n_prof = len(profile_u)

    for b_idx in range(3):
        az = b_idx * (2.0 * math.pi / 3.0)
        ca, sa = math.cos(az), math.sin(az)
        rings = []
        for r_frac, chord, thick, p_deg, sweep_y, z_off in stations:
            r = radius * r_frac
            ang = math.radians(p_deg) * pitch_sign
            cp, sp = math.cos(ang), math.sin(ang)
            ring = []
            for py, pz in profile_u:
                ly = py * chord * pitch_sign
                lz = pz * thick
                ry = ly * cp - lz * sp + sweep_y * pitch_sign
                rz = ly * sp + lz * cp + z_off
                wx = r * ca - ry * sa
                wy = r * sa + ry * ca
                ring.append(bm.verts.new((wx, wy, rz)))
            rings.append(ring)

        for s_i in range(len(rings) - 1):
            r0 = rings[s_i]
            r1 = rings[s_i + 1]
            for k in range(n_prof):
                kn = (k + 1) % n_prof
                bm.faces.new((r0[k], r1[k], r1[kn], r0[kn]))
        bm.faces.new(list(reversed(rings[0])))
        bm.faces.new(rings[-1])

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    _set_smooth(mesh, True)

    blades_obj = bpy.data.objects.new(name + "_Blades", mesh)
    blades_obj.data.materials.append(mat_prop)
    _link_obj(blades_obj, hub_empty)
    if hasattr(blades_obj, "cycles") and hasattr(blades_obj.cycles, "motion_steps"):
        blades_obj.cycles.motion_steps = 7
    if hasattr(hub_empty, "cycles") and hasattr(hub_empty.cycles, "motion_steps"):
        hub_empty.cycles.motion_steps = 7

    return hub_empty


def build_1404_motor(name, mx, my, z_mount, mats, parent):
    """Detailed 1404 brushless motor: gunmetal base, 12 copper stator coils, red CNC bell."""
    add_cyl(name + "_Base", 0.0088, 0.0084, 0.0022, (mx, my, z_mount + 0.0011), mats["gunmetal"], parent, verts=24, bevel=0.0002)

    stator_r = 0.0058
    for c_i in range(12):
        ang = c_i * (2.0 * math.pi / 12.0)
        cx = mx + stator_r * math.cos(ang)
        cy = my + stator_r * math.sin(ang)
        add_cyl(
            f"{name}_Coil_{c_i}",
            0.0016,
            0.0016,
            0.0046,
            (cx, cy, z_mount + 0.0045),
            mats["copper"],
            parent,
            verts=10,
            bevel=0.0002,
        )

    # Slotted open-bell look: lower chamfer ring + 6 vertical bell ribs revealing copper inside + upper rim + top spokes
    add_cyl(name + "_BellLowerRing", 0.0096, 0.0097, 0.0014, (mx, my, z_mount + 0.0031), mats["steel"], parent, verts=28, bevel=0.0002)
    add_cyl(name + "_BellMidRing", 0.0097, 0.0096, 0.0036, (mx, my, z_mount + 0.0064), mats["red_alu"], parent, verts=28, bevel=0.0003)
    add_cyl(name + "_BellTopSilver", 0.0094, 0.0086, 0.0010, (mx, my, z_mount + 0.0089), mats["steel"], parent, verts=28, bevel=0.0002)
    add_cyl(name + "_BellCrown", 0.0082, 0.0052, 0.0014, (mx, my, z_mount + 0.0098), mats["red_alu"], parent, verts=24, bevel=0.0002)
    for s_i in range(6):
        ang = s_i * (math.pi / 3.0)
        sx = mx + 0.0058 * math.cos(ang)
        sy = my + 0.0058 * math.sin(ang)
        add_bevel_box(
            f"{name}_Spoke_{s_i}",
            (0.0056, 0.0016, 0.0009),
            (sx, sy, z_mount + 0.0102),
            mats["red_alu"],
            parent,
            rot_euler=(0.0, 0.0, ang),
            bevel=0.00015,
            segs=1,
        )
    add_cyl(name + "_Shaft", 0.0018, 0.0018, 0.0040, (mx, my, z_mount + 0.0112), mats["steel"], parent, verts=16, bevel=0.0001)

    for b_i in range(4):
        ang = b_i * (math.pi / 2.0) + math.pi / 4.0
        bx = mx + 0.0045 * math.cos(ang)
        by = my + 0.0045 * math.sin(ang)
        add_hex_bolt(f"{name}_Bolt_{b_i}", (bx, by, z_mount - 0.0038), mats["steel"], parent, radius=0.0011, head_h=0.0009)


def build_detailed_drone(mats):
    """High-detail 3.5-inch ESP32-S3 Freestyle FPV Quadcopter."""
    quad_root = bpy.data.objects.new("QuadRoot", None)
    quad_root.empty_display_type = "ARROWS"
    quad_root.empty_display_size = 0.08
    quad_root.rotation_mode = "QUATERNION"
    bpy.context.collection.objects.link(quad_root)

    z_arm = 0.0100
    z_top = 0.0345

    # Bottom & Top CNC Carbon Fiber Plates
    bottom_pts = [
        (0.052, 0.014), (0.044, 0.022), (0.018, 0.022), (0.012, 0.017),
        (-0.012, 0.017), (-0.018, 0.022), (-0.044, 0.021), (-0.052, 0.013),
        (-0.052, -0.013), (-0.044, -0.021), (-0.018, -0.022), (-0.012, -0.017),
        (0.012, -0.017), (0.018, -0.022), (0.044, -0.022), (0.052, -0.014),
    ]
    add_extruded_plate("BottomPlate", bottom_pts, 0.0028, (0.0, 0.0, z_arm), mats["carbon"], quad_root, bevel=0.0004)
    add_bevel_box("CenterBracePlate", (0.036, 0.030, 0.0020), (0.0, 0.0, z_arm - 0.0022), mats["carbon"], quad_root, bevel=0.0003)

    top_pts = [
        (0.044, 0.013), (0.036, 0.019), (-0.042, 0.019), (-0.052, 0.012),
        (-0.052, -0.012), (-0.042, -0.019), (0.036, -0.019), (0.044, -0.013),
    ]
    add_extruded_plate("TopPlate", top_pts, 0.0020, (-0.003, 0.0, z_top), mats["carbon"], quad_root, bevel=0.00035)
    add_bevel_box("BatteryGripPad", (0.062, 0.026, 0.0016), (-0.006, 0.0, z_top + 0.0016), mats["rubber"], quad_root, bevel=0.0004)

    # 6 Knurled Anodized Red Aluminum Standoffs + Titanium Hex Bolts
    standoff_coords = [
        (0.036, 0.014), (0.036, -0.014),
        (-0.004, 0.015), (-0.004, -0.015),
        (-0.042, 0.013), (-0.042, -0.013),
    ]
    for sx, sy in standoff_coords:
        add_cyl(f"Standoff_{sx:+.3f}_{sy:+.3f}", 0.0024, 0.0024, 0.0225, (sx, sy, 0.5 * (z_arm + z_top)), mats["red_alu"], quad_root, verts=8, bevel=0.0003)
        add_cyl(f"StandoffCollarT_{sx:+.3f}_{sy:+.3f}", 0.0028, 0.0028, 0.0022, (sx, sy, z_top - 0.0024), mats["red_alu"], quad_root, verts=16, bevel=0.0002)
        add_hex_bolt(f"BoltTop_{sx:+.3f}_{sy:+.3f}", (sx, sy, z_top + 0.0014), mats["steel"], quad_root)
        add_hex_bolt(f"BoltBot_{sx:+.3f}_{sy:+.3f}", (sx, sy, z_arm - 0.0020), mats["steel"], quad_root)

    # 4 Tapered CNC Carbon Arms + TPU Skid Bumpers + Zip-Ties
    k_arm = 0.0585
    motors_spec = [
        ("M1_RR", -k_arm, -k_arm, True),
        ("M2_FR", +k_arm, -k_arm, False),
        ("M3_RL", -k_arm, +k_arm, False),
        ("M4_FL", +k_arm, +k_arm, True),
    ]
    arm_len = math.hypot(k_arm, k_arm)
    for m_name, mx, my, _ in motors_spec:
        ang = math.atan2(my, mx)
        arm_pts = [
            (0.010, 0.0072), (arm_len - 0.010, 0.0052),
            (arm_len - 0.002, 0.0102), (arm_len + 0.008, 0.0085),
            (arm_len + 0.011, 0.0038), (arm_len + 0.011, -0.0038),
            (arm_len + 0.008, -0.0085), (arm_len - 0.002, -0.0102),
            (arm_len - 0.010, -0.0052), (0.010, -0.0072),
        ]
        add_extruded_plate(f"Arm_{m_name}", arm_pts, 0.0036, (0.0, 0.0, z_arm), mats["carbon"], quad_root, rot_euler=(0.0, 0.0, ang), bevel=0.0004)

        ux, uy = mx / arm_len, my / arm_len
        add_cyl(
            f"Skid_{m_name}",
            0.0092,
            0.0106,
            0.0082,
            (mx + ux * 0.0015, my + uy * 0.0015, 0.0041),
            mats["tpu"],
            quad_root,
            verts=20,
            bevel=0.0012,
        )
        for zf in (0.42, 0.68):
            zx, zy = mx * zf, my * zf
            add_bevel_box(
                f"ZipTie_{m_name}_{zf:.2f}",
                (0.0026, 0.0132, 0.0062),
                (zx, zy, z_arm + 0.0006),
                mats["rubber"],
                quad_root,
                rot_euler=(0.0, 0.0, ang),
                bevel=0.0004,
            )

    # Electronics Stack: 4-in-1 ESC + ESP32-S3 FC
    for sx in (-0.010, 0.010):
        for sy in (-0.010, 0.010):
            add_cyl(f"StackGrommet_{sx:+.3f}_{sy:+.3f}", 0.0022, 0.0022, 0.016, (sx, sy, z_arm + 0.0095), mats["tpu"], quad_root, verts=12, bevel=0.0002)
            add_cyl(f"StackNut_{sx:+.3f}_{sy:+.3f}", 0.0018, 0.0018, 0.0016, (sx, sy, z_arm + 0.018), mats["steel"], quad_root, verts=6, bevel=0.00015)

    z_esc = z_arm + 0.0048
    add_bevel_box("ESC_4in1_PCB", (0.030, 0.030, 0.0020), (0.0, 0.0, z_esc), mats["pcb_black"], quad_root, bevel=0.0003)
    for cx in (-1, 1):
        for cy in (-1, 1):
            for k in (-1, 0, 1):
                add_bevel_box(
                    f"ESC_FET_{cx}_{cy}_{k}",
                    (0.0030, 0.0026, 0.0009),
                    (cx * 0.0095 + k * 0.0006, cy * 0.0095 + k * 0.0028, z_esc + 0.0013),
                    mats["gunmetal"],
                    quad_root,
                    bevel=0.00015,
                    segs=1,
                )
            add_bevel_box(
                f"ESC_Pad_{cx}_{cy}",
                (0.0032, 0.0055, 0.0007),
                (cx * 0.0132, cy * 0.0105, z_esc + 0.0012),
                mats["solder"],
                quad_root,
                bevel=0.0002,
                segs=1,
            )

    wire_mats = [mats["wire_black"], mats["wire_red"], mats["wire_dark"]]
    for m_name, mx, my, _ in motors_spec:
        sx = 0.013 if mx > 0 else -0.013
        sy = 0.010 if my > 0 else -0.010
        ang = math.atan2(my, mx)
        px, py = -math.sin(ang), math.cos(ang)
        for w_i, offset in enumerate((-0.0024, 0.0, 0.0024)):
            pts = [
                (sx + px * offset * 0.6, sy + py * offset * 0.6, z_esc + 0.0016),
                (mx * 0.40 + px * offset, my * 0.40 + py * offset, z_arm + 0.0028),
                (mx * 0.72 + px * offset, my * 0.72 + py * offset, z_arm + 0.0028),
                (mx * 0.88 + px * offset * 0.5, my * 0.88 + py * offset * 0.5, z_arm + 0.0022),
            ]
            add_wire_curve(f"MotorWire_{m_name}_{w_i}", pts, 0.00085, wire_mats[w_i], quad_root, res=4)

    add_cyl("ESC_CapBody", 0.0042, 0.0042, 0.0125, (-0.026, 0.0, z_esc + 0.0025), mats["cap_black"], quad_root, rot_euler=(0.0, math.pi / 2.0, 0.0), verts=20, bevel=0.0005)
    add_cyl("ESC_CapTop", 0.0038, 0.0038, 0.0008, (-0.0324, 0.0, z_esc + 0.0025), mats["steel"], quad_root, rot_euler=(0.0, math.pi / 2.0, 0.0), verts=20, bevel=0.0001)
    add_bevel_box("ESC_CapGoldStripe", (0.0105, 0.0014, 0.0012), (-0.026, 0.0039, z_esc + 0.0025), mats["gold"], quad_root, bevel=0.0001, segs=1)

    z_fc = z_arm + 0.0122
    add_bevel_box("FC_ESP32S3_PCB", (0.038, 0.026, 0.0018), (0.002, 0.0, z_fc), mats["pcb_blue"], quad_root, bevel=0.00025)
    add_bevel_box("ESP32_RF_Can", (0.016, 0.014, 0.0026), (-0.006, 0.0, z_fc + 0.0020), mats["steel"], quad_root, bevel=0.00035)
    add_bevel_box("IMU_ICM42688", (0.0042, 0.0042, 0.0010), (0.009, 0.0, z_fc + 0.0013), mats["gunmetal"], quad_root, bevel=0.00015, segs=1)
    add_bevel_box("FC_USB_C", (0.0076, 0.0090, 0.0032), (0.004, 0.0115, z_fc + 0.0022), mats["steel"], quad_root, bevel=0.0005)
    for hy in (-0.0105, 0.0105):
        add_bevel_box(f"FC_HeaderGold_{hy:+.3f}", (0.024, 0.0018, 0.0005), (-0.002, hy, z_fc + 0.0011), mats["gold"], quad_root, bevel=0.0001, segs=1)
    add_bevel_box("LED_FC_Power", (0.0018, 0.0012, 0.0009), (0.015, 0.006, z_fc + 0.0013), mats["led_green"], quad_root, bevel=0.0001, segs=1)
    add_bevel_box("LED_FC_Status", (0.0018, 0.0012, 0.0009), (0.015, -0.006, z_fc + 0.0013), mats["led_cyan"], quad_root, bevel=0.0001, segs=1)

    add_bevel_box("RearLED_Bar", (0.0030, 0.022, 0.0032), (-0.052, 0.0, z_arm + 0.0065), mats["pcb_black"], quad_root, bevel=0.0003)
    for ly in (-0.0075, -0.0025, 0.0025, 0.0075):
        add_bevel_box(f"RearLED_{ly:+.4f}", (0.0012, 0.0032, 0.0022), (-0.0536, ly, z_arm + 0.0065), mats["led_rear"], quad_root, bevel=0.0001, segs=1)

    # Front FPV Camera Cage & Caddx Ratel 2 Camera
    for sy in (-0.0125, 0.0125):
        cam_plate = [(0.026, -0.011), (0.049, -0.010), (0.052, 0.006), (0.042, 0.012), (0.026, 0.012)]
        add_extruded_plate(
            f"CamSidePlate_{sy:+.3f}",
            cam_plate,
            0.0018,
            (0.0, sy, 0.5 * (z_arm + z_top)),
            mats["carbon"],
            quad_root,
            rot_euler=(math.pi / 2.0, 0.0, 0.0),
            bevel=0.00025,
        )
    add_bevel_box("CamMount_TPU_Top", (0.018, 0.028, 0.0042), (0.043, 0.0, z_top - 0.001), mats["tpu"], quad_root, bevel=0.0010)
    add_bevel_box("CamMount_TPU_Bot", (0.016, 0.028, 0.0040), (0.045, 0.0, z_arm + 0.0015), mats["tpu"], quad_root, bevel=0.0010)

    cam_pivot = bpy.data.objects.new("FPV_Cam_BodyPivot", None)
    cam_pivot.location = (0.041, 0.0, z_arm + 0.0130)
    cam_pivot.rotation_euler = (0.0, -math.radians(20.0), 0.0)
    _link_obj(cam_pivot, quad_root)

    add_bevel_box("CamHousing", (0.016, 0.019, 0.019), (0.0, 0.0, 0.0), mats["gunmetal"], cam_pivot, bevel=0.0012)
    add_cyl("CamLensBase", 0.0076, 0.0074, 0.0055, (0.0102, 0.0, 0.0), mats["gunmetal"], cam_pivot, rot_euler=(0.0, math.pi / 2.0, 0.0), verts=28, bevel=0.0003)
    add_cyl("CamLensRedRing", 0.0077, 0.0077, 0.0014, (0.0132, 0.0, 0.0), mats["red_alu"], cam_pivot, rot_euler=(0.0, math.pi / 2.0, 0.0), verts=28, bevel=0.0002)
    add_cyl("CamLensBarrel", 0.0073, 0.0070, 0.0050, (0.0160, 0.0, 0.0), mats["rubber"], cam_pivot, rot_euler=(0.0, math.pi / 2.0, 0.0), verts=28, bevel=0.0003)
    mesh_lens = bpy.data.meshes.new("CamLensGlass_Mesh")
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=14, radius=0.0062)
    bmesh.ops.scale(bm, vec=(0.38, 1.0, 1.0), verts=bm.verts)
    bm.to_mesh(mesh_lens)
    bm.free()
    _set_smooth(mesh_lens, True)
    lens_obj = bpy.data.objects.new("CamLensGlass", mesh_lens)
    lens_obj.location = (0.0182, 0.0, 0.0)
    lens_obj.data.materials.append(mats["lens_glass"])
    _link_obj(lens_obj, cam_pivot)

    # Rear VTX Lollipop + ELRS Immortal-T Dipole
    add_bevel_box("RearAntennaMount_TPU", (0.014, 0.026, 0.018), (-0.048, 0.0, z_arm + 0.016), mats["tpu"], quad_root, bevel=0.0015)
    add_cyl("VTX_SMA_Nut", 0.0040, 0.0040, 0.0055, (-0.049, 0.006, z_top + 0.002), mats["gold"], quad_root, rot_euler=(0.0, -0.36, 0.0), verts=6, bevel=0.0003)
    add_cyl("VTX_CoaxStem", 0.0018, 0.0018, 0.036, (-0.056, 0.006, z_top + 0.019), mats["rubber"], quad_root, rot_euler=(0.0, -0.36, 0.0), verts=16, bevel=0.0002)
    add_cyl("VTX_LollipopHead", 0.0068, 0.0062, 0.0115, (-0.063, 0.006, z_top + 0.038), mats["tpu"], quad_root, rot_euler=(0.0, -0.36, 0.0), verts=24, bevel=0.0018)
    add_cyl("VTX_LollipopRing", 0.0073, 0.0073, 0.0022, (-0.0625, 0.006, z_top + 0.036), mats["gunmetal"], quad_root, rot_euler=(0.0, -0.36, 0.0), verts=24, bevel=0.0003)

    add_cyl("ELRS_Stem", 0.0012, 0.0012, 0.016, (-0.055, -0.006, z_arm + 0.015), mats["rubber"], quad_root, rot_euler=(0.0, math.pi / 2.0, 0.0), verts=12, bevel=0.0001)
    add_cyl("ELRS_Dipole", 0.0016, 0.0016, 0.064, (-0.063, -0.006, z_arm + 0.015), mats["rubber"], quad_root, rot_euler=(math.pi / 2.0, 0.0, 0.0), verts=14, bevel=0.0003)
    add_cyl("ELRS_CenterBoot", 0.0026, 0.0026, 0.009, (-0.063, -0.006, z_arm + 0.015), mats["tpu"], quad_root, rot_euler=(math.pi / 2.0, 0.0, 0.0), verts=14, bevel=0.0004)

    # Top-Mounted 4S 850mAh LiPo + Kevlar Strap + XT30 Leads
    z_bat = z_top + 0.0135
    add_bevel_box("LiPo_4S_850", (0.064, 0.028, 0.0215), (-0.006, 0.0, z_bat), mats["lipo_blue"], quad_root, bevel=0.0024, segs=3)
    add_bevel_box("LiPo_AccentBand", (0.022, 0.0284, 0.0218), (0.012, 0.0, z_bat), mats["gunmetal"], quad_root, bevel=0.0018, segs=2)
    add_bevel_box("LiPo_OrangeStripe", (0.006, 0.0286, 0.0220), (0.019, 0.0, z_bat), mats["tpu"], quad_root, bevel=0.0010, segs=2)
    add_bevel_box("BatteryStrap_Loop", (0.0155, 0.0315, 0.0265), (-0.006, 0.0, z_bat - 0.0018), mats["strap"], quad_root, bevel=0.0018, segs=2)
    add_bevel_box("BatteryStrap_Buckle", (0.0170, 0.0030, 0.0085), (-0.006, -0.0165, z_bat + 0.004), mats["steel"], quad_root, bevel=0.0005, segs=2)

    add_bevel_box("XT30_Plug", (0.0115, 0.0056, 0.0105), (-0.042, -0.012, z_top + 0.007), mats["xt30_yellow"], quad_root, rot_euler=(0.0, 0.25, -0.35), bevel=0.0006)
    add_wire_curve("BatLead_Red", [(-0.036, -0.005, z_bat + 0.002), (-0.048, -0.014, z_bat - 0.002), (-0.044, -0.013, z_top + 0.008)], 0.0017, mats["wire_red"], quad_root)
    add_wire_curve("BatLead_Black", [(-0.036, -0.009, z_bat - 0.002), (-0.050, -0.018, z_bat - 0.005), (-0.044, -0.011, z_top + 0.005)], 0.0017, mats["wire_black"], quad_root)
    add_wire_curve("EscPigtail_Red", [(-0.014, -0.004, z_esc + 0.001), (-0.032, -0.010, z_esc + 0.005), (-0.040, -0.012, z_top + 0.005)], 0.0016, mats["wire_red"], quad_root)
    add_wire_curve("EscPigtail_Black", [(-0.014, -0.008, z_esc + 0.001), (-0.033, -0.014, z_esc + 0.003), (-0.040, -0.011, z_top + 0.003)], 0.0016, mats["wire_black"], quad_root)
    add_bevel_box("BalancePlug_JST", (0.012, 0.006, 0.005), (-0.022, 0.015, z_bat - 0.002), mats["white_plastic"], quad_root, bevel=0.0004)

    # 4x 1404 Motors + Airfoil Tri-Blade Props
    prop_pivots = []
    for m_name, mx, my, is_ccw in motors_spec:
        build_1404_motor(m_name, mx, my, z_arm + 0.0018, mats, quad_root)
        piv = build_airfoil_propeller(
            m_name + "_Prop",
            radius=0.0445,
            ccw=is_ccw,
            loc=(mx, my, z_arm + 0.0138),
            mat_prop=mats["prop_green"],
            mat_steel=mats["steel"],
            parent=quad_root,
        )
        prop_pivots.append((piv, is_ccw))

    return quad_root, prop_pivots, z_arm


# ---------------------------------------------------------------------------
# Realistic Proving Ground / FPV Airfield Environment
# ---------------------------------------------------------------------------

def build_racing_gate(name, cx, cy, yaw_rad, width, height, mats):
    """Sleek modern FPV Pro-Racing Arch Gate: stealth charcoal sleeve, safety-orange inner rim, LED strip."""
    gate_root = bpy.data.objects.new(name, None)
    gate_root.location = (cx, cy, 0.0)
    gate_root.rotation_euler = (0.0, 0.0, yaw_rad)
    _link_obj(gate_root)

    half_w = width * 0.5
    post_h = height * 0.48
    arch_h = height - post_h

    # Smooth continuous arch profile (no kinks)
    pts = []
    # Left leg (bottom to shoulder)
    for k in range(5):
        pts.append((0.0, -half_w, post_h * (k / 4.0)))
    # Top semicircular arch
    n_arc = 18
    for i in range(1, n_arc):
        th = math.pi - i * (math.pi / n_arc)
        py = half_w * math.cos(th)
        pz = post_h + arch_h * math.sin(th)
        pts.append((0.0, py, pz))
    # Right leg (shoulder to ground)
    for k in range(5):
        pts.append((0.0, half_w, post_h * (1.0 - k / 4.0)))

    # Extrude clean arch sleeve with separate material slots (0=stealth charcoal outer, 1=vibrant orange inner lip)
    banner_depth = 0.46
    thick = 0.28
    mesh = bpy.data.meshes.new(name + "_ArchMesh")
    bm = bmesh.new()
    rings = []
    for idx, (_, py, pz) in enumerate(pts):
        p_prev = pts[max(0, idx - 1)]
        p_next = pts[min(len(pts) - 1, idx + 1)]
        ty, tz = p_next[1] - p_prev[1], p_next[2] - p_prev[2]
        ln = math.hypot(ty, tz) + 1e-6
        # Outward normal in YZ
        ny, nz = -tz / ln, ty / ln
        if ny * py + nz * (pz - post_h * 0.5) < 0:
            ny, nz = -ny, -nz
        ring = [
            bm.verts.new((-0.5 * banner_depth, py, pz)),
            bm.verts.new((+0.5 * banner_depth, py, pz)),
            bm.verts.new((+0.5 * banner_depth, py + ny * thick, pz + nz * thick)),
            bm.verts.new((-0.5 * banner_depth, py + ny * thick, pz + nz * thick)),
        ]
        rings.append(ring)

    for i in range(len(rings) - 1):
        r0, r1 = rings[i], rings[i + 1]
        for k in range(4):
            kn = (k + 1) % 4
            f = bm.faces.new((r0[k], r0[kn], r1[kn], r1[k]))
            # k==0 is inner opening surface (vibrant orange); sides alternating accents near crown
            if k == 0:
                f.material_index = 1
            elif 10 <= i <= 15 and k in (1, 3):
                f.material_index = 2
            else:
                f.material_index = 0

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    _set_smooth(mesh, False)
    arch_obj = bpy.data.objects.new(name + "_Arch", mesh)
    arch_obj.data.materials.append(mats["gate_dark"])
    arch_obj.data.materials.append(mats["gate_orange"])
    arch_obj.data.materials.append(mats["paint_white"])
    _link_obj(arch_obj, gate_root)

    # Inner glowing LED tube tracing the inside edge of the gate
    add_wire_curve(name + "_LEDStrip", pts[1:-1], 0.016, mats["gate_led"], gate_root, res=4)

    # Weighted steel bases & sandbags on both feet
    for side in (-1.0, 1.0):
        add_bevel_box(f"{name}_Foot_{side:+.0f}", (0.62, 0.44, 0.035), (0.0, side * (half_w + 0.14), 0.0175), mats["gunmetal"], gate_root, bevel=0.008)
        add_bevel_box(f"{name}_Sandbag_{side:+.0f}", (0.38, 0.26, 0.11), (0.0, side * (half_w + 0.16), 0.085), mats["rubber"], gate_root, bevel=0.038, segs=3)


def build_helipad(name, cx, cy, label_h, mats):
    """Concrete helipad whose top surface sits flush at z=0.000 so drone skids rest cleanly on top."""
    pad_root = bpy.data.objects.new(name, None)
    pad_root.location = (cx, cy, 0.0)
    _link_obj(pad_root)

    add_cyl(name + "_Slab", 0.72, 0.68, 0.014, (0.0, 0.0, -0.007), mats["concrete"], pad_root, verts=48, bevel=0.003)
    for i in range(16):
        ang = i * (2.0 * math.pi / 16.0)
        rx, ry = 0.56 * math.cos(ang), 0.56 * math.sin(ang)
        add_bevel_box(f"{name}_Ring_{i}", (0.055, 0.14, 0.0012), (rx, ry, 0.0004), mats["paint_yellow"], pad_root, rot_euler=(0.0, 0.0, ang), bevel=0.0002, segs=1)
    if label_h:
        add_bevel_box(name + "_H_L", (0.36, 0.055, 0.0012), (0.0, 0.125, 0.0004), mats["paint_yellow"], pad_root, bevel=0.0002, segs=1)
        add_bevel_box(name + "_H_R", (0.36, 0.055, 0.0012), (0.0, -0.125, 0.0004), mats["paint_yellow"], pad_root, bevel=0.0002, segs=1)
        add_bevel_box(name + "_H_C", (0.055, 0.25, 0.0012), (0.0, 0.0, 0.0004), mats["paint_yellow"], pad_root, bevel=0.0002, segs=1)

    for ang_deg in (45, 135, 225, 315):
        a = math.radians(ang_deg)
        lx, ly = 0.80 * math.cos(a), 0.80 * math.sin(a)
        add_cyl(f"{name}_LightBase_{ang_deg}", 0.045, 0.040, 0.020, (lx, ly, 0.005), mats["gunmetal"], pad_root, verts=16, bevel=0.003)
        add_cyl(f"{name}_LightLens_{ang_deg}", 0.028, 0.022, 0.014, (lx, ly, 0.019), mats["led_rear"], pad_root, verts=16, bevel=0.004)


def build_organic_tree(name, tx, ty, height, rng, mats):
    """Organic multi-cluster displaced foliage tree (replaces toy cones with realistic silhouette)."""
    tree_root = bpy.data.objects.new(name, None)
    tree_root.location = (tx, ty, 0.0)
    _link_obj(tree_root)

    trunk_h = height * 0.42
    add_cyl(name + "_Trunk", 0.16, 0.09, trunk_h, (0.0, 0.0, trunk_h * 0.5), mats["bark"], tree_root, rot_euler=(rng.uniform(-0.04, 0.04), rng.uniform(-0.04, 0.04), 0.0), verts=10, bevel=0.01)

    # 5 overlapping organically displaced foliage lobes
    mesh = bpy.data.meshes.new(name + "_CanopyMesh")
    bm = bmesh.new()
    clusters = [
        (0.0, 0.0, height * 0.72, height * 0.28),
        (height * 0.14, height * 0.09, height * 0.56, height * 0.23),
        (-height * 0.13, height * 0.11, height * 0.58, height * 0.22),
        (height * 0.08, -height * 0.14, height * 0.54, height * 0.24),
        (-height * 0.12, -height * 0.10, height * 0.62, height * 0.21),
    ]
    for cx, cy, cz, rad in clusters:
        ret = bmesh.ops.create_icosphere(bm, subdivisions=2, radius=rad)
        for v in ret["verts"]:
            # Organic fractal-like lumpy displacement
            n = (
                math.sin(v.co.x * 3.1 + tx) * math.cos(v.co.y * 2.9 + ty) * 0.18
                + math.sin((v.co.x + v.co.z) * 5.2) * 0.10
            )
            v.co.x = v.co.x * (1.0 + n) + cx
            v.co.y = v.co.y * (1.0 + n) + cy
            v.co.z = v.co.z * (0.85 + n) + cz
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    _set_smooth(mesh, True)
    canopy = bpy.data.objects.new(name + "_Canopy", mesh)
    canopy.data.materials.append(mats["foliage_dark"] if rng.random() < 0.5 else mats["foliage_mid"])
    _link_obj(canopy, tree_root)


def build_airfield_hangar(cx, cy, yaw_rad, mats):
    """Weathered industrial drone-test airfield hangar building in the background."""
    h_root = bpy.data.objects.new("AirfieldHangar", None)
    h_root.location = (cx, cy, 0.0)
    h_root.rotation_euler = (0.0, 0.0, yaw_rad)
    _link_obj(h_root)

    # Main corrugated steel shell + arched/pitched roof + dark recessed hangar bay door
    add_bevel_box("Hangar_Walls", (14.0, 10.0, 4.6), (0.0, 0.0, 2.3), mats["hangar_wall"], h_root, bevel=0.05)
    add_bevel_box("Hangar_Roof", (14.6, 10.6, 0.45), (0.0, 0.0, 4.75), mats["gunmetal"], h_root, bevel=0.04)
    add_bevel_box("Hangar_OrangeTrim", (14.1, 10.1, 0.35), (0.0, 0.0, 4.35), mats["gate_orange"], h_root, bevel=0.02)
    add_bevel_box("Hangar_BayDoor", (7.4, 0.25, 3.6), (0.0, -5.02, 1.8), mats["rubber"], h_root, bevel=0.02)
    # Interior warm hangar bay light glow strip
    add_bevel_box("Hangar_DoorLight", (6.8, 0.10, 0.14), (0.0, -5.05, 3.68), mats["gate_led"], h_root, bevel=0.01)


def build_windsock(cx, cy, mats):
    """Aviation orange/white striped windsock on a steel mast."""
    ws_root = bpy.data.objects.new("AirfieldWindsock", None)
    ws_root.location = (cx, cy, 0.0)
    _link_obj(ws_root)
    add_cyl("WindsockMast", 0.035, 0.024, 4.2, (0.0, 0.0, 2.1), mats["steel"], ws_root, verts=16, bevel=0.002)
    # 5 tapered alternating orange/white sock segments streaming gently in the breeze
    for i in range(5):
        r0 = 0.22 - i * 0.025
        r1 = 0.22 - (i + 1) * 0.025
        m = mats["tpu"] if i % 2 == 0 else mats["paint_white"]
        add_cyl(
            f"WindsockSeg_{i}",
            r0,
            r1,
            0.30,
            (0.22 + i * 0.29, 0.0, 4.10 - i * 0.04),
            m,
            ws_root,
            rot_euler=(0.0, math.radians(98.0), 0.0),
            verts=18,
            bevel=0.002,
        )


def build_airfield_environment(mats):
    """Realistic sunlit outdoor drone proving ground & FPV racing circuit."""
    # Rolling meadow terrain extending cleanly to distant hills (360m x 360m)
    mesh_terr = bpy.data.meshes.new("MeadowTerrain_Mesh")
    bm = bmesh.new()
    bmesh.ops.create_grid(bm, x_segments=72, y_segments=72, size=200.0)
    for v in bm.verts:
        wx = v.co.x + 24.0
        wy = v.co.y + 4.0
        v.co.x = wx
        v.co.y = wy
        dist_corridor = max(0.0, abs(wy - 2.0) - 11.0)
        dist_ends = max(0.0, max(-14.0 - wx, wx - 50.0))
        d_flat = max(dist_corridor, dist_ends)
        if d_flat > 0.0:
            hill = 0.0016 * (d_flat ** 1.72) * (0.60 + 0.40 * math.sin(wx * 0.04) * math.cos(wy * 0.05))
            v.co.z = -0.025 + min(22.0, hill)
        else:
            v.co.z = -0.025
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh_terr)
    bm.free()
    _set_smooth(mesh_terr, True)
    terr_obj = bpy.data.objects.new("MeadowTerrain", mesh_terr)
    terr_obj.data.materials.append(mats["meadow"])
    _link_obj(terr_obj)

    # Weathered dark asphalt runway strip (72m x 16m, top at z=-0.004 so flush z=0 helipads sit crisply proud)
    add_bevel_box("AsphaltRunway", (72.0, 16.0, 0.05), (18.0, 2.0, -0.029), mats["asphalt"], bevel=0.015, segs=2)

    # Concrete runway curbs + Jersey safety barriers along edges
    for cy in (-6.15, 10.15):
        add_bevel_box(f"RunwayCurb_{cy:+.1f}", (72.0, 0.30, 0.12), (18.0, cy, 0.036), mats["concrete"], bevel=0.02, segs=2)
    for bx in range(0, 44, 8):
        add_bevel_box(f"JerseyBarrier_{bx}", (2.4, 0.42, 0.72), (float(bx), 10.6, 0.36), mats["concrete"], bevel=0.05, segs=2)

    # Runway edge lines & threshold markings
    for cy in (-5.55, 9.55):
        add_bevel_box(f"EdgeStripe_{cy:+.1f}", (68.0, 0.14, 0.002), (18.0, cy, -0.003), mats["paint_white"], bevel=0.0, segs=1)
    for mx in range(-4, 48, 5):
        add_bevel_box(f"CenterDash_{mx}", (2.2, 0.16, 0.002), (float(mx), 2.0, -0.003), mats["paint_white"], bevel=0.0, segs=1)

    # Takeoff & Landing Concrete Helipads
    build_helipad("TakeoffPad_LZ1", 0.0, 0.0, True, mats)
    build_helipad("LandingPad_LZ2", 31.17, 6.74, True, mats)

    # 3 Pro-Racing FPV Air-Gates centered on the exact 3D flight trajectory
    gate_specs = [
        ("AirGate_01", 6.54, -2.17, math.radians(15.8), 3.3, 3.05),
        ("AirGate_02", 15.32, 0.97, math.radians(25.0), 3.3, 3.05),
        ("AirGate_03", 24.36, 4.82, math.radians(18.0), 3.3, 3.05),
    ]
    for gname, gx, gy, gyaw, gw, gh in gate_specs:
        build_racing_gate(gname, gx, gy, gyaw, gw, gh, mats)

    # Aviation cones
    cone_coords = [
        (-1.4, -1.6), (-1.4, 1.6), (3.0, -5.0), (10.5, -5.0),
        (19.0, -5.0), (28.0, -4.5), (4.0, 8.8), (14.0, 8.8), (24.0, 8.8),
    ]
    for idx, (cx, cy) in enumerate(cone_coords):
        add_bevel_box(f"ConeBase_{idx}", (0.28, 0.28, 0.025), (cx, cy, 0.0125), mats["rubber"], bevel=0.005)
        add_cyl(f"ConeBody_{idx}", 0.11, 0.024, 0.44, (cx, cy, 0.24), mats["tpu"], verts=18, bevel=0.004)
        add_cyl(f"ConeBand_{idx}", 0.068, 0.052, 0.09, (cx, cy, 0.30), mats["paint_white"], verts=18, bevel=0.002)

    # Airfield Hangar & Windsock in background
    build_airfield_hangar(22.0, 21.0, math.radians(-8.0), mats)
    build_windsock(11.0, 12.2, mats)

    # Field Pilot Pit Table & Pelican Case
    tx, ty = -2.4, 3.2
    add_bevel_box("PilotTable_Top", (1.20, 0.62, 0.045), (tx, ty, 0.74), mats["white_plastic"], bevel=0.008)
    for lx in (-0.52, 0.52):
        for ly in (-0.25, 0.25):
            add_cyl(f"TableLeg_{lx:+.2f}_{ly:+.2f}", 0.015, 0.015, 0.74, (tx + lx, ty + ly, 0.37), mats["gunmetal"], verts=12, bevel=0.002)
    add_bevel_box("FieldCase_Pelican", (0.44, 0.34, 0.16), (tx + 0.22, ty, 0.84), mats["tpu"], rot_euler=(0.0, 0.0, 0.18), bevel=0.014, segs=3)
    add_bevel_box("RadioTx_Case", (0.20, 0.18, 0.07), (tx - 0.30, ty - 0.04, 0.80), mats["gunmetal"], rot_euler=(0.0, 0.0, -0.25), bevel=0.008, segs=2)

    # Natural Organic Treeline around the distant meadow perimeter (keeps hangar clear)
    rng = random.Random(77)
    tree_spots = []
    for x in range(-22, 80, 7):
        if not (12 <= x <= 32):
            tree_spots.append((x + rng.uniform(-2.5, 2.5), 22.0 + rng.uniform(0.0, 22.0)))
        tree_spots.append((x + rng.uniform(-2.5, 2.5), -15.0 - rng.uniform(0.0, 22.0)))
    for y in range(-18, 28, 7):
        tree_spots.append((62.0 + rng.uniform(0.0, 20.0), y + rng.uniform(-2.5, 2.5)))

    for t_i, (tx, ty) in enumerate(tree_spots):
        h = rng.uniform(5.2, 10.5)
        build_organic_tree(f"Tree_{t_i}", tx, ty, h, rng, mats)


# ---------------------------------------------------------------------------
# Golden-Hour Physical Sky & Cycles OptiX Configuration
# ---------------------------------------------------------------------------

def configure_world_and_cycles(scene, samples=96, motion_blur=True):
    world = bpy.data.worlds.new("GoldenHourSky")
    scene.world = world
    if world.node_tree is None:
        world.use_nodes = True
    nt = world.node_tree
    nodes = nt.nodes
    links = nt.links
    nodes.clear()

    out_node = nodes.new("ShaderNodeOutputWorld")
    bg = nodes.new("ShaderNodeBackground")
    sky = nodes.new("ShaderNodeTexSky")
    valid_sky = [i.identifier for i in sky.bl_rna.properties["sky_type"].enum_items]
    for candidate in ("MULTIPLE_SCATTERING", "NISHITA", "SINGLE_SCATTERING", "HOSEK_WILKIE"):
        if candidate in valid_sky:
            sky.sky_type = candidate
            break
    if hasattr(sky, "sun_disc"):
        sky.sun_disc = True
    if hasattr(sky, "sun_size"):
        sky.sun_size = math.radians(0.85)
    if hasattr(sky, "sun_intensity"):
        sky.sun_intensity = 0.85
    if hasattr(sky, "sun_elevation"):
        sky.sun_elevation = math.radians(13.0)
    if hasattr(sky, "sun_rotation"):
        sky.sun_rotation = math.radians(242.0)
    if hasattr(sky, "air_density"):
        sky.air_density = 1.45
    if hasattr(sky, "altitude"):
        sky.altitude = 120.0

    # Calibrated physical sky strength + AgX filmic exposure for rich golden-hour contrast (no blown highlights!)
    bg.inputs["Strength"].default_value = 0.50
    links.new(sky.outputs["Color"], bg.inputs["Color"])
    links.new(bg.outputs["Background"], out_node.inputs["Surface"])

    for vt in ("AgX", "Filmic", "Standard"):
        try:
            scene.view_settings.view_transform = vt
            break
        except TypeError:
            continue
    for lk in ("AgX - Medium High Contrast", "AgX - Punchy", "None"):
        try:
            scene.view_settings.look = lk
            break
        except TypeError:
            continue
    scene.view_settings.exposure = -2.75

    scene.render.engine = "CYCLES"
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.02
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 8
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 4
    scene.cycles.transmission_bounces = 6
    scene.cycles.transparent_max_bounces = 6

    prefs = bpy.context.preferences.addons["cycles"].preferences
    gpu_enabled = False
    for backend in ("OPTIX", "CUDA"):
        try:
            prefs.compute_device_type = backend
            devices = prefs.get_devices_for_type(backend)
            if any(d.type == backend for d in devices):
                for d in devices:
                    d.use = (d.type == backend)
                scene.cycles.device = "GPU"
                if backend == "OPTIX":
                    try:
                        scene.cycles.denoiser = "OPTIX"
                    except TypeError:
                        pass
                gpu_enabled = True
                print(f"Cycles GPU enabled via {backend}")
                break
        except Exception:
            continue
    if not gpu_enabled:
        scene.cycles.device = "CPU"
        print("Cycles running on CPU")

    scene.render.use_motion_blur = motion_blur
    scene.render.motion_blur_shutter = 0.40
    if hasattr(scene.cycles, "motion_blur_position"):
        scene.cycles.motion_blur_position = "CENTER"


def _set_linear_interp(obj):
    if obj.animation_data and obj.animation_data.action:
        action = obj.animation_data.action
        fcurves = getattr(action, "fcurves", None)
        if fcurves is not None:
            for fc in fcurves:
                for kp in fc.keyframe_points:
                    kp.interpolation = "LINEAR"


def build_scene(render_stills=True, render_video=False, samples=96, video_samples=28, video_step=1, show_trail=False, only_chase_still=False):
    if not os.path.exists(SIM_DATA_PATH):
        raise FileNotFoundError(f"Missing simulation trajectory: {SIM_DATA_PATH}")

    with open(SIM_DATA_PATH, "r", encoding="utf-8") as f:
        sim = json.load(f)

    frames = sim["frames"]
    fps = int(sim.get("fps", 50))

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0
    scene.render.fps = fps
    scene.frame_start = 1
    scene.frame_end = len(frames)

    mats = {
        "carbon": make_carbon_fiber_mat("CarbonFiber3K"),
        "red_alu": make_anodized_metal_mat("AnodizedRed", (0.72, 0.035, 0.055), roughness=0.18),
        "steel": make_anodized_metal_mat("MachinedTitanium", (0.74, 0.76, 0.80), roughness=0.20),
        "gunmetal": make_anodized_metal_mat("GunmetalAlu", (0.08, 0.09, 0.105), roughness=0.32),
        "gold": make_anodized_metal_mat("GoldPlated", (0.90, 0.66, 0.15), roughness=0.16),
        "solder": make_anodized_metal_mat("SolderTin", (0.82, 0.84, 0.88), roughness=0.14),
        "copper": make_copper_winding_mat("CopperWindings"),
        "tpu": make_tpu_mat("TpuTangerine", (0.92, 0.20, 0.015)),
        "pcb_blue": make_basic_pbr("PcbCobalt", (0.02, 0.14, 0.44), metallic=0.08, roughness=0.26, coat=0.50, coat_roughness=0.14),
        "pcb_black": make_basic_pbr("PcbMatteBlack", (0.025, 0.028, 0.034), metallic=0.05, roughness=0.34, coat=0.28),
        "cap_black": make_basic_pbr("ElectrolyticCap", (0.022, 0.025, 0.030), metallic=0.15, roughness=0.24, coat=0.45),
        "lipo_blue": make_basic_pbr("LiPoShrinkBlue", (0.025, 0.18, 0.50), metallic=0.24, roughness=0.30, coat=0.50, coat_roughness=0.16),
        "strap": make_basic_pbr("VelcroStrap", (0.82, 0.20, 0.02), metallic=0.0, roughness=0.82),
        "rubber": make_basic_pbr("SiliconeMatte", (0.032, 0.035, 0.038), metallic=0.0, roughness=0.78),
        "wire_red": make_basic_pbr("SiliconeWireRed", (0.72, 0.035, 0.035), metallic=0.0, roughness=0.40),
        "wire_black": make_basic_pbr("SiliconeWireBlack", (0.024, 0.026, 0.030), metallic=0.0, roughness=0.44),
        "wire_dark": make_basic_pbr("SiliconeWireSlate", (0.11, 0.12, 0.14), metallic=0.0, roughness=0.44),
        "xt30_yellow": make_basic_pbr("XT30Yellow", (0.92, 0.68, 0.03), metallic=0.0, roughness=0.32),
        "white_plastic": make_basic_pbr("NylonWhite", (0.78, 0.78, 0.76), metallic=0.0, roughness=0.45),
        "prop_green": make_basic_pbr(
            "PropPolycarbEmerald",
            (0.04, 0.85, 0.30),
            metallic=0.0,
            roughness=0.12,
            coat=0.75,
            coat_roughness=0.06,
            transmission=0.50,
            ior=1.58,
        ),
        "lens_glass": make_basic_pbr(
            "LensCoatedGlass",
            (0.015, 0.03, 0.10),
            metallic=0.18,
            roughness=0.02,
            coat=1.0,
            coat_roughness=0.01,
            ior=1.52,
            thin_film_nm=460.0,
            thin_film_ior=1.36,
        ),
        "led_green": make_basic_pbr("LedGreen", (0.1, 1.0, 0.3), emission=(0.15, 1.0, 0.35), emission_strength=35.0),
        "led_cyan": make_basic_pbr("LedCyan", (0.1, 0.85, 1.0), emission=(0.10, 0.85, 1.0), emission_strength=45.0),
        "led_rear": make_basic_pbr("LedTailAmber", (1.0, 0.18, 0.02), emission=(1.0, 0.22, 0.03), emission_strength=40.0),
        "gate_led": make_basic_pbr("GateLedGlow", (1.0, 0.42, 0.04), emission=(1.0, 0.38, 0.04), emission_strength=18.0),
        "trail": make_basic_pbr("FlightTrailMat", (0.08, 0.78, 1.0), roughness=0.2, emission=(0.08, 0.75, 1.0), emission_strength=14.0),
        "asphalt": make_asphalt_mat("AirfieldAsphalt"),
        "concrete": make_concrete_mat("HelipadConcrete"),
        "meadow": make_meadow_mat("MeadowTerrain"),
        "gate_dark": make_gate_fabric_mat("GateStealthNylon", (0.030, 0.034, 0.042)),
        "gate_orange": make_gate_fabric_mat("GateSafetyOrange", (0.88, 0.20, 0.015)),
        "hangar_wall": make_basic_pbr("HangarSteel", (0.20, 0.22, 0.25), metallic=0.65, roughness=0.45),
        "paint_yellow": make_basic_pbr("RunwayYellow", (0.82, 0.56, 0.04), roughness=0.60),
        "paint_white": make_basic_pbr("RunwayWhite", (0.76, 0.77, 0.75), roughness=0.64),
        "bark": make_basic_pbr("TreeBark", (0.11, 0.075, 0.045), roughness=0.92),
        "foliage_dark": make_foliage_mat("FoliageDark", (0.018, 0.045, 0.014), (0.042, 0.082, 0.022)),
        "foliage_mid": make_foliage_mat("FoliageMid", (0.032, 0.068, 0.018), (0.072, 0.115, 0.030)),
    }

    build_airfield_environment(mats)
    quad_root, prop_pivots, z_arm = build_detailed_drone(mats)

    # Dynamic Trailing Telemetry Flight Path (grows strictly BEHIND the drone!)
    curve_data = bpy.data.curves.new("FlightTrailCurve", type="CURVE")
    curve_data.dimensions = "3D"
    curve_data.bevel_depth = 0.0038
    curve_data.bevel_resolution = 4
    curve_data.use_map_taper = False
    if hasattr(curve_data, "bevel_factor_mapping_end"):
        curve_data.bevel_factor_mapping_end = "SPLINE"
    spline = curve_data.splines.new("POLY")
    spline.points.add(len(frames) - 1)
    # Compute cumulative arc-length so bevel_factor_end tracks the drone's exact tail position!
    cum_len = [0.0]
    for idx, fr in enumerate(frames):
        px, py, pz = fr["pos"]
        spline.points[idx].co = (px, py, pz + 0.012, 1.0)
        if idx > 0:
            p0 = frames[idx - 1]["pos"]
            seg = math.sqrt((px - p0[0]) ** 2 + (py - p0[1]) ** 2 + (pz - p0[2]) ** 2)
            cum_len.append(cum_len[-1] + seg)
    total_len = max(1e-5, cum_len[-1])

    trail_obj = bpy.data.objects.new("FlightTrail", curve_data)
    trail_obj.data.materials.append(mats["trail"])
    trail_obj.hide_render = not show_trail
    trail_obj.hide_viewport = not show_trail
    _link_obj(trail_obj)

    for idx in range(len(frames)):
        frac = min(1.0, max(0.0, (cum_len[idx] - 0.08) / total_len))
        curve_data.bevel_factor_end = frac
        curve_data.keyframe_insert(data_path="bevel_factor_end", frame=idx + 1)

    # Animate QuadRoot & Spinning Propellers
    prop_angles = [0.0, 0.0, 0.0, 0.0]
    dt_frame = 1.0 / float(fps)
    for idx, fr in enumerate(frames):
        frame_num = idx + 1
        px, py, pz = fr["pos"]
        m_rows = fr["mat"]
        rot_mat = mathutils.Matrix((m_rows[0], m_rows[1], m_rows[2]))
        quat = rot_mat.to_quaternion()

        quad_root.location = (px, py, pz)
        quad_root.rotation_quaternion = quat
        quad_root.keyframe_insert(data_path="location", frame=frame_num)
        quad_root.keyframe_insert(data_path="rotation_quaternion", frame=frame_num)

        m_cmds = fr["motors"]
        for m_i, (piv, is_ccw) in enumerate(prop_pivots):
            if m_cmds[m_i] <= 0.005:
                spin_rad_s = 0.0
            else:
                spin_rad_s = (35.0 + 360.0 * m_cmds[m_i]) * (1.0 if is_ccw else -1.0)
            prop_angles[m_i] += spin_rad_s * dt_frame
            piv.rotation_euler = (0.0, 0.0, prop_angles[m_i])
            piv.keyframe_insert(data_path="rotation_euler", frame=frame_num)

    for piv, _ in prop_pivots:
        _set_linear_interp(piv)

    # --- Cameras ---
    # 1. Onboard FPV Camera (placed cleanly outside lens glass at x=0.064, 12mm ultra-wide lens!)
    bpy.ops.object.camera_add(location=(0.064, 0.0, z_arm + 0.020))
    fpv_cam = bpy.context.active_object
    fpv_cam.name = "FPV_Cam"
    fpv_cam.parent = quad_root
    fpv_cam.rotation_euler = (math.radians(108.0), 0.0, math.radians(-90.0))
    fpv_cam.data.lens = 12.0
    fpv_cam.data.clip_start = 0.005
    fpv_cam.data.clip_end = 400.0

    # Visual center empty (z=0.030) so macro/chase cameras frame the entire drone + LiPo + VTX antenna cleanly
    drone_center = bpy.data.objects.new("DroneCenterTarget", None)
    drone_center.empty_display_size = 0.01
    drone_center.location = (0.0, 0.0, 0.030)
    _link_obj(drone_center, quad_root)

    # 2. Tight Cinematic Smooth-Damped Chase Camera
    bpy.ops.object.camera_add(location=(-0.58, -0.45, 0.30))
    chase_cam = bpy.context.active_object
    chase_cam.name = "ChaseCam"
    chase_cam.data.lens = 42.0
    chase_cam.data.clip_start = 0.02
    chase_cam.data.clip_end = 500.0
    chase_cam.data.dof.use_dof = True
    chase_cam.data.dof.focus_object = drone_center
    chase_cam.data.dof.aperture_fstop = 4.5
    track = chase_cam.constraints.new(type="TRACK_TO")
    track.target = drone_center
    track.track_axis = "TRACK_NEGATIVE_Z"
    track.up_axis = "UP_Y"

    cam_pos = mathutils.Vector((-0.55, -0.45, 0.28))
    fwd_smooth = mathutils.Vector((1.0, 0.0, 0.0))
    for idx, fr in enumerate(frames):
        frame_num = idx + 1
        p = mathutils.Vector(fr["pos"])
        p_next = mathutils.Vector(frames[min(len(frames) - 1, idx + 8)]["pos"])
        dp = p_next - p
        dp.z = 0.0
        if dp.length > 0.10:
            fwd_smooth = fwd_smooth.lerp(dp.normalized(), 0.10).normalized()
        right = mathutils.Vector((fwd_smooth.y, -fwd_smooth.x, 0.0)).normalized()

        if idx < 110:
            t_frac = idx / 110.0
            desired = p + mathutils.Vector((-0.52 + 0.12 * t_frac, -0.42 - 0.12 * t_frac, 0.22))
        else:
            # Close dynamic chase so the drone is bold & detailed while racing through the gates
            desired = p - fwd_smooth * 0.56 + right * 0.24 + mathutils.Vector((0.0, 0.0, 0.18))

        desired.z = max(0.18, desired.z)
        cam_pos = cam_pos.lerp(desired, 0.14 if idx > 0 else 1.0)
        chase_cam.location = cam_pos
        chase_cam.keyframe_insert(data_path="location", frame=frame_num)

    # 3. Drone-Mounted Tracking Hero Macro Camera (parented to QuadRoot -> full drone framed sharp + spinning prop blur!)
    bpy.ops.object.camera_add(location=(0.29, 0.27, 0.145))
    hero_cam = bpy.context.active_object
    hero_cam.name = "HeroMacroCam"
    hero_cam.parent = quad_root
    hero_cam.data.lens = 48.0
    hero_cam.data.clip_start = 0.01
    hero_cam.data.clip_end = 500.0
    hero_cam.data.dof.use_dof = True
    hero_cam.data.dof.focus_object = drone_center
    hero_cam.data.dof.aperture_fstop = 7.1
    h_track = hero_cam.constraints.new(type="TRACK_TO")
    h_track.target = drone_center
    h_track.track_axis = "TRACK_NEGATIVE_Z"
    h_track.up_axis = "UP_Y"

    # 4. Grounded Helipad Macro Showcase Camera (Frame 1: full drone + antenna + all 4 airfoil props cleanly framed!)
    bpy.ops.object.camera_add(location=(0.28, -0.26, 0.155))
    pad_cam = bpy.context.active_object
    pad_cam.name = "PadShowcaseCam"
    pad_cam.data.lens = 48.0
    pad_cam.data.clip_start = 0.01
    pad_cam.data.clip_end = 500.0
    pad_cam.data.dof.use_dof = True
    pad_cam.data.dof.focus_object = drone_center
    pad_cam.data.dof.aperture_fstop = 7.1
    p_track = pad_cam.constraints.new(type="TRACK_TO")
    p_track.target = drone_center
    p_track.track_axis = "TRACK_NEGATIVE_Z"
    p_track.up_axis = "UP_Y"

    scene.camera = chase_cam
    configure_world_and_cycles(scene, samples=samples, motion_blur=True)

    bpy.ops.wm.save_as_mainfile(filepath=OUT_BLEND_PATH)
    print(f"Saved detailed Blender simulation scene to {OUT_BLEND_PATH}")

    if render_stills or only_chase_still:
        scene.render.image_settings.file_format = "PNG"
        if hasattr(scene.render.image_settings, "media_type"):
            scene.render.image_settings.media_type = "IMAGE"
        scene.render.resolution_x = 1920
        scene.render.resolution_y = 1080
        scene.render.resolution_percentage = 100

        if not only_chase_still:
            # 1) Grounded Pad Macro Showcase (Frame 1)
            trail_obj.hide_render = True
            scene.camera = pad_cam
            scene.frame_set(1)
            scene.cycles.samples = max(samples, 128)
            scene.render.filepath = OUT_PAD_PATH
            bpy.ops.render.render(write_still=True)
            print(f"Rendered helipad close-up to {OUT_PAD_PATH}")

            # 2) Mid-Flight Tracking Hero Macro (Frame 365)
            trail_obj.hide_render = True
            scene.camera = hero_cam
            scene.frame_set(min(365, len(frames)))
            scene.cycles.samples = max(samples, 128)
            scene.render.filepath = OUT_HERO_PATH
            bpy.ops.render.render(write_still=True)
            print(f"Rendered hero mid-flight close-up to {OUT_HERO_PATH}")

        # 3) Close Chase Action Simulation Shot (Frame 352)
        trail_obj.hide_render = not show_trail
        scene.camera = chase_cam
        scene.frame_set(min(352, len(frames)))
        scene.cycles.samples = samples
        scene.render.filepath = OUT_CHASE_PATH
        bpy.ops.render.render(write_still=True)
        print(f"Rendered chase flight shot to {OUT_CHASE_PATH}")

        # Update preview_flight.png (1280x720 chase view)
        scene.render.resolution_x = 1280
        scene.render.resolution_y = 720
        scene.cycles.samples = max(48, samples // 2)
        scene.render.filepath = OUT_PREVIEW_PATH
        bpy.ops.render.render(write_still=True)
        print(f"Updated preview image at {OUT_PREVIEW_PATH}")

        if not only_chase_still:
            # 4) Onboard 12mm FPV Pilot View (Frame 364)
            trail_obj.hide_render = True
            scene.camera = fpv_cam
            scene.frame_set(min(364, len(frames)))
            scene.render.resolution_x = 1920
            scene.render.resolution_y = 1080
            scene.cycles.samples = samples
            scene.render.filepath = OUT_FPV_PATH
            bpy.ops.render.render(write_still=True)
            print(f"Rendered onboard FPV view to {OUT_FPV_PATH}")

        trail_obj.hide_render = not show_trail
        scene.camera = chase_cam

    if render_video:
        trail_obj.hide_render = not show_trail
        scene.camera = chase_cam
        scene.frame_start = 1
        scene.frame_end = len(frames)
        scene.frame_step = video_step
        scene.render.fps = max(1, fps // video_step)
        scene.render.resolution_x = 1280
        scene.render.resolution_y = 720
        scene.render.resolution_percentage = 100
        scene.render.use_persistent_data = True
        scene.cycles.samples = video_samples
        scene.cycles.adaptive_threshold = 0.04
        if hasattr(scene.render.image_settings, "media_type"):
            scene.render.image_settings.media_type = "VIDEO"
        scene.render.image_settings.file_format = "FFMPEG"
        scene.render.ffmpeg.format = "MPEG4"
        scene.render.ffmpeg.codec = "H264"
        scene.render.ffmpeg.constant_rate_factor = "HIGH"
        scene.render.filepath = OUT_VIDEO_PATH
        bpy.ops.render.render(animation=True)
        print(f"Rendered detailed simulation video to {OUT_VIDEO_PATH}")


def _parse_int_arg(flag, default):
    if flag in sys.argv:
        i = sys.argv.index(flag)
        if i + 1 < len(sys.argv):
            return int(sys.argv[i + 1])
    return default


if __name__ == "__main__":
    no_render = "--no-render" in sys.argv
    do_video = "--render-video" in sys.argv
    only_video = "--only-video" in sys.argv
    only_chase_still = "--chase-still" in sys.argv
    show_trail = "--show-trail" in sys.argv
    samples = _parse_int_arg("--samples", 96)
    video_samples = _parse_int_arg("--video-samples", 28)
    video_step = _parse_int_arg("--video-step", 1)
    build_scene(
        render_stills=(not no_render and not only_video and not only_chase_still),
        render_video=do_video or only_video,
        samples=samples,
        video_samples=video_samples,
        video_step=video_step,
        show_trail=show_trail,
        only_chase_still=only_chase_still,
    )
