"""
Render the FreeCAD 26.3 parametric CAD model (Drone.FCStd) inside the golden-hour
outdoor Cycles flight environment from blender/fpv_drone_sim.blend.

Usage:
  blender --background --python tools/render_freecad_hero_outdoor.py -- \
      --mesh-dir <dir_with_stl_and_manifest> \
      --output renders/images/render_hero_closeup_freecad.png \
      --samples 160
"""

import json
import math
import os
import sys

import bpy
import mathutils


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)
DEFAULT_BLEND = os.path.join(REPO_ROOT, "blender", "fpv_drone_sim.blend")
DEFAULT_OUT = os.path.join(REPO_ROOT, "renders", "images", "render_hero_closeup_freecad.png")


def _parse_arg(flag, default=None):
    if flag in sys.argv:
        idx = sys.argv.index(flag)
        if idx + 1 < len(sys.argv):
            return sys.argv[idx + 1]
    return default


def _new_mat(name):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    return mat


def _bsdf(mat):
    return next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")


def _set(node, key, val):
    if key in node.inputs:
        node.inputs[key].default_value = val


def make_pbr(name, color, metallic=0.0, roughness=0.35, coat=0.0, coat_roughness=0.12,
             transmission=0.0, ior=1.45, emission=None, emission_strength=0.0):
    mat = _new_mat(name)
    bsdf = _bsdf(mat)
    _set(bsdf, "Base Color", (*color, 1.0))
    _set(bsdf, "Metallic", metallic)
    _set(bsdf, "Roughness", roughness)
    _set(bsdf, "Coat Weight", coat)
    _set(bsdf, "Coat Roughness", coat_roughness)
    _set(bsdf, "Transmission Weight", transmission)
    _set(bsdf, "IOR", ior)
    if emission is not None and emission_strength > 0.0:
        _set(bsdf, "Emission Color", (*emission, 1.0))
        _set(bsdf, "Emission Strength", emission_strength)
    return mat


def make_cad_carbon_mat():
    """Crisp satin 3K twill carbon fiber that reads cleanly in golden-hour light without crushing to mud."""
    mat = _new_mat("FC_CarbonFiber3K")
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _bsdf(mat)

    tex_coord = nodes.new("ShaderNodeTexCoord")
    mapping = nodes.new("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (420.0, 420.0, 420.0)
    mapping.inputs["Rotation"].default_value = (0.0, 0.0, math.radians(45.0))

    checker = nodes.new("ShaderNodeTexChecker")
    checker.inputs["Scale"].default_value = 3.0
    checker.inputs["Color1"].default_value = (0.042, 0.046, 0.053, 1.0)
    checker.inputs["Color2"].default_value = (0.082, 0.088, 0.098, 1.0)

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.06
    bump.inputs["Distance"].default_value = 0.00018

    links.new(tex_coord.outputs["Object"], mapping.inputs["Vector"])
    links.new(mapping.outputs["Vector"], checker.inputs["Vector"])
    links.new(checker.outputs["Color"], bsdf.inputs["Base Color"])
    links.new(checker.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])

    _set(bsdf, "Metallic", 0.20)
    _set(bsdf, "Roughness", 0.30)
    _set(bsdf, "Coat Weight", 0.45)
    _set(bsdf, "Coat Roughness", 0.16)
    return mat


def build_freecad_materials():
    """Photorealistic Cycles PBR materials faithful to the crisp FreeCAD Drone.FCStd palette."""
    return {
        "carbon": make_cad_carbon_mat(),
        "red_alu": make_pbr("FC_RedAlu", (0.76, 0.038, 0.045), metallic=0.88, roughness=0.20, coat=0.25),
        "steel": make_pbr("FC_Steel", (0.78, 0.80, 0.84), metallic=0.92, roughness=0.20),
        "gunmetal": make_pbr("FC_Gunmetal", (0.13, 0.145, 0.165), metallic=0.72, roughness=0.30),
        "gold": make_pbr("FC_Gold", (0.90, 0.66, 0.15), metallic=0.95, roughness=0.18),
        "solder": make_pbr("FC_Solder", (0.82, 0.84, 0.88), metallic=0.92, roughness=0.16),
        "copper": make_pbr("FC_Copper", (0.85, 0.36, 0.12), metallic=0.95, roughness=0.24),
        "tpu": make_pbr("FC_TpuOrange", (0.94, 0.25, 0.025), metallic=0.0, roughness=0.38, coat=0.15),
        "pcb_blue": make_pbr("FC_PcbBlue", (0.04, 0.20, 0.56), metallic=0.08, roughness=0.26, coat=0.45),
        "pcb_black": make_pbr("FC_PcbBlack", (0.035, 0.040, 0.048), metallic=0.06, roughness=0.32, coat=0.28),
        "cap_black": make_pbr("FC_CapBlack", (0.04, 0.045, 0.055), metallic=0.15, roughness=0.24, coat=0.45),
        "lipo_blue": make_pbr("FC_LiPoBlue", (0.065, 0.26, 0.72), metallic=0.12, roughness=0.26, coat=0.55, coat_roughness=0.14),
        "strap": make_pbr("FC_StrapCharcoal", (0.075, 0.080, 0.090), metallic=0.0, roughness=0.78),
        "rubber": make_pbr("FC_Rubber", (0.045, 0.048, 0.054), metallic=0.0, roughness=0.72),
        "wire_red": make_pbr("FC_WireRed", (0.78, 0.045, 0.040), metallic=0.0, roughness=0.38),
        "wire_black": make_pbr("FC_WireBlack", (0.035, 0.038, 0.044), metallic=0.0, roughness=0.42),
        "wire_dark": make_pbr("FC_WireDark", (0.14, 0.155, 0.18), metallic=0.0, roughness=0.42),
        "xt30_yellow": make_pbr("FC_XT30Yellow", (0.95, 0.72, 0.04), metallic=0.0, roughness=0.30),
        "white_plastic": make_pbr("FC_WhitePlastic", (0.86, 0.86, 0.84), metallic=0.0, roughness=0.40),
        "prop_green": make_pbr(
            "FC_PropGreen",
            (0.08, 0.86, 0.34),
            metallic=0.0,
            roughness=0.12,
            coat=0.75,
            coat_roughness=0.06,
            transmission=0.42,
            ior=1.56,
        ),
        "lens_glass": make_pbr(
            "FC_LensGlass",
            (0.03, 0.10, 0.22),
            metallic=0.18,
            roughness=0.03,
            coat=1.0,
            coat_roughness=0.01,
            ior=1.52,
        ),
        "led_green": make_pbr("FC_LedGreen", (0.10, 1.0, 0.30), emission=(0.15, 1.0, 0.35), emission_strength=32.0),
        "led_cyan": make_pbr("FC_LedCyan", (0.10, 0.85, 1.0), emission=(0.10, 0.85, 1.0), emission_strength=40.0),
        "led_rear": make_pbr("FC_LedRear", (1.0, 0.16, 0.03), emission=(1.0, 0.20, 0.04), emission_strength=38.0),
    }


def hide_subtree(root_obj, keep_names):
    for obj in list(bpy.data.objects):
        cur = obj.parent
        under_root = False
        while cur is not None:
            if cur == root_obj:
                under_root = True
                break
            cur = cur.parent
        if under_root and obj.name not in keep_names:
            obj.hide_render = True
            obj.hide_viewport = True


def import_stl_mesh(filepath):
    before = set(bpy.data.objects)
    if hasattr(bpy.ops.wm, "stl_import"):
        bpy.ops.wm.stl_import(filepath=filepath)
    else:
        bpy.ops.import_mesh.stl(filepath=filepath)
    after = set(bpy.data.objects)
    new_objs = list(after - before)
    if not new_objs:
        raise RuntimeError(f"Failed to import STL: {filepath}")
    return new_objs[0]


def apply_cad_shading(obj):
    mesh = obj.data
    mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    mesh.update()
    mod = obj.modifiers.new(name="CADEdgeSplit", type="EDGE_SPLIT")
    mod.use_edge_angle = True
    mod.split_angle = math.radians(32.0)


def main():
    mesh_dir = _parse_arg("--mesh-dir")
    out_path = _parse_arg("--output", DEFAULT_OUT)
    blend_path = _parse_arg("--blend", DEFAULT_BLEND)
    samples = int(_parse_arg("--samples", "160"))
    frame_num = int(_parse_arg("--frame", "365"))

    if not mesh_dir or not os.path.isdir(mesh_dir):
        raise FileNotFoundError(f"Missing --mesh-dir: {mesh_dir}")

    manifest_path = os.path.join(mesh_dir, "manifest.json")
    with open(manifest_path, "r", encoding="utf-8") as f:
        manifest = json.load(f)

    bpy.ops.wm.open_mainfile(filepath=blend_path)
    scene = bpy.context.scene

    quad_root = bpy.data.objects.get("QuadRoot")
    hero_cam = bpy.data.objects.get("HeroMacroCam")
    drone_center = bpy.data.objects.get("DroneCenterTarget")
    trail_obj = bpy.data.objects.get("FlightTrail")
    if quad_root is None or hero_cam is None:
        raise RuntimeError("fpv_drone_sim.blend missing QuadRoot or HeroMacroCam")

    if trail_obj is not None:
        trail_obj.hide_render = True
        trail_obj.hide_viewport = True

    # Hide all procedural Blender drone parts while preserving QuadRoot, cameras & DroneCenterTarget
    keep_names = {"HeroMacroCam", "DroneCenterTarget", "FPV_Cam"}
    hide_subtree(quad_root, keep_names)

    # Create a dedicated collection for the FreeCAD model
    fc_coll = bpy.data.collections.new("FreeCAD_Drone")
    scene.collection.children.link(fc_coll)

    mats = build_freecad_materials()

    # Exact FreeCAD motor shaft positions (meters) & rotation directions
    k_arm = 0.0585
    z_prop = 0.0100 + 0.0138  # 0.0238 m
    prop_specs = {
        "M1_RR": ((-k_arm, -k_arm, z_prop), +1.0),
        "M2_FR": ((+k_arm, -k_arm, z_prop), -1.0),
        "M3_RL": ((-k_arm, +k_arm, z_prop), -1.0),
        "M4_FL": ((+k_arm, +k_arm, z_prop), +1.0),
    }

    # Build spinning propeller pivots parented to QuadRoot
    prop_pivots = {}
    fps = float(scene.render.fps or 50)
    spin_rad_s = 145.0  # crisp translucent rotor blur with subtle airfoil blade form
    for m_name, (loc, sign) in prop_specs.items():
        piv = bpy.data.objects.new(f"FC_PropPivot_{m_name}", None)
        piv.location = loc
        piv.parent = quad_root
        fc_coll.objects.link(piv)
        # Linear spin keyframes around target frame so Cycles motion blur sweeps cleanly
        base_ang = 0.45 * (1 if sign > 0 else -1)
        for f_k in range(frame_num - 4, frame_num + 5):
            dt = (f_k - frame_num) / fps
            piv.rotation_euler = (0.0, 0.0, base_ang + sign * spin_rad_s * dt)
            piv.keyframe_insert(data_path="rotation_euler", frame=f_k)
        if piv.animation_data and piv.animation_data.action:
            fcurves = getattr(piv.animation_data.action, "fcurves", None)
            if fcurves is not None:
                for fc in fcurves:
                    for kp in fc.keyframe_points:
                        kp.interpolation = "LINEAR"
        prop_pivots[m_name] = (piv, mathutils.Vector(loc))

    # Import all FreeCAD solid meshes, scale mm -> m, assign PBR materials & CAD edge-split normals
    imported_count = 0
    for item in manifest:
        stl_path = os.path.join(mesh_dir, item["file"])
        obj = import_stl_mesh(stl_path)
        obj.name = f"FC_{item['name']}"

        # Move into FreeCAD_Drone collection cleanly
        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        fc_coll.objects.link(obj)

        # Convert vertices from mm -> meters directly in mesh data
        scale_mat = mathutils.Matrix.Scale(0.001, 4)
        obj.data.transform(scale_mat)
        obj.location = (0.0, 0.0, 0.0)
        obj.rotation_euler = (0.0, 0.0, 0.0)
        obj.scale = (1.0, 1.0, 1.0)

        # Check if this part belongs to a spinning propeller assembly
        matched_prop = None
        for m_name in prop_specs:
            if item["name"].startswith(f"{m_name}_Prop"):
                matched_prop = m_name
                break

        if matched_prop is not None:
            piv, piv_loc = prop_pivots[matched_prop]
            obj.data.transform(mathutils.Matrix.Translation(-piv_loc))
            obj.parent = piv
        else:
            obj.parent = quad_root

        apply_cad_shading(obj)

        mat_key = item.get("material_key", "carbon")
        mat = mats.get(mat_key, mats["carbon"])
        obj.data.materials.clear()
        obj.data.materials.append(mat)
        imported_count += 1

    print(f"Imported {imported_count} FreeCAD CAD meshes into outdoor flight scene.")

    # Refine HeroMacroCam for razor-sharp FreeCAD CAD presentation + rich bokeh background
    if drone_center is not None:
        drone_center.location = (0.012, 0.008, 0.029)
    hero_cam.location = (0.295, 0.265, 0.148)
    hero_cam.data.lens = 50.0
    hero_cam.data.dof.use_dof = True
    hero_cam.data.dof.focus_object = drone_center
    hero_cam.data.dof.aperture_fstop = 8.0

    # Add a subtle warm-sky bounce fill light parented to QuadRoot so shaded CAD bevels,
    # carbon weave, red standoffs, and blue FC PCB read crisply without washing out golden-hour contrast
    fill_data = bpy.data.lights.new("HeroCADBounceFill", type="AREA")
    fill_data.shape = "RECTANGLE"
    fill_data.size = 0.60
    fill_data.size_y = 0.45
    fill_data.energy = 2.8
    fill_data.color = (0.86, 0.91, 1.0)
    fill_obj = bpy.data.objects.new("HeroCADBounceFill", fill_data)
    fill_obj.location = (0.35, 0.42, 0.22)
    fill_obj.parent = quad_root
    fc_coll.objects.link(fill_obj)
    tr = fill_obj.constraints.new(type="TRACK_TO")
    tr.target = drone_center
    tr.track_axis = "TRACK_NEGATIVE_Z"
    tr.up_axis = "UP_Y"

    # Subtle warm ground-bounce underside fill so carbon arms & copper windings catch warm light
    under_data = bpy.data.lights.new("HeroGroundBounce", type="AREA")
    under_data.shape = "DISK"
    under_data.size = 0.70
    under_data.energy = 1.4
    under_data.color = (1.0, 0.82, 0.58)
    under_obj = bpy.data.objects.new("HeroGroundBounce", under_data)
    under_obj.location = (0.12, 0.18, -0.35)
    under_obj.parent = quad_root
    fc_coll.objects.link(under_obj)
    tr2 = under_obj.constraints.new(type="TRACK_TO")
    tr2.target = drone_center
    tr2.track_axis = "TRACK_NEGATIVE_Z"
    tr2.up_axis = "UP_Y"

    # Balanced golden-hour AgX exposure (slightly brighter than -2.75 so CAD details shine!)
    scene.view_settings.exposure = -2.35
    scene.camera = hero_cam
    scene.frame_set(frame_num)

    # Ensure GPU Cycles OptiX + crisp motion blur
    scene.render.engine = "CYCLES"
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.015
    scene.cycles.use_denoising = True
    scene.render.use_motion_blur = True
    scene.render.motion_blur_shutter = 0.36
    if hasattr(scene.cycles, "motion_blur_position"):
        scene.cycles.motion_blur_position = "CENTER"

    prefs = bpy.context.preferences.addons["cycles"].preferences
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
                print(f"Cycles GPU enabled via {backend}")
                break
        except Exception:
            continue

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    scene.render.image_settings.file_format = "PNG"
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "IMAGE"
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.render.resolution_percentage = 100
    scene.render.filepath = out_path

    bpy.ops.render.render(write_still=True)
    print(f"Rendered FreeCAD outdoor hero shot to {out_path}")


if __name__ == "__main__":
    main()
