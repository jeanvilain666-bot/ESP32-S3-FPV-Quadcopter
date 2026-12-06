"""
Headless Blender 5.1 PBR Thumbnail Renderer for all 37 Drone Part Groups (D-01..D-37).
Reads hardware/ESP32_S3_FPV_Quadcopter.glb and renders a clean, auto-framed isometric
studio thumbnail (320x240 PNG) for every single part into hardware/part_thumbnails/.

Usage:
  blender --factory-startup --background --python tools/render_drone_part_thumbnails.py
"""

import fnmatch
import math
import os
import bpy
import mathutils

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
GLB_PATH = os.path.join(ROOT_DIR, "hardware", "ESP32_S3_FPV_Quadcopter.glb")
OUT_DIR = os.path.join(ROOT_DIR, "hardware", "part_thumbnails")

# Exact node-name patterns per part ID (D-01 through D-37)
PART_PATTERNS = [
    ("D-01", ["BottomPlate"]),
    ("D-02", ["CenterBracePlate"]),
    ("D-03", ["TopPlate"]),
    ("D-04", ["BatteryGripPad"]),
    ("D-05", ["Standoff_+0.036_+0.014", "StandoffCollarT_+0.036_+0.014"]),
    ("D-06", ["BoltTop_+0.036_+0.014"]),
    ("D-07", ["Arm_M2_FR"]),
    ("D-08", ["Skid_M2_FR"]),
    ("D-09", ["ZipTie_M2_FR_0.42"]),
    ("D-10", ["M2_FR_Base", "M2_FR_Bolt_*"]),
    ("D-11", ["M2_FR_Coil_*"]),
    ("D-12", ["M2_FR_Bell*", "M2_FR_Spoke_*"]),
    ("D-13", ["M2_FR_Shaft"]),
    ("D-14", ["M2_FR_Prop_Blades"]),
    ("D-15", ["M2_FR_Prop_Hub"]),
    ("D-16", ["M2_FR_Prop_SpinnerNut"]),
    ("D-17", ["StackGrommet_*", "StackNut_*"]),
    ("D-18", ["ESC_4in1_PCB"]),
    ("D-19", ["ESC_FET_*", "ESC_Pad_*"]),
    ("D-20", ["MotorWire_M2_FR_*"]),
    ("D-21", ["ESC_Cap*"]),
    ("D-22", ["FC_ESP32S3_PCB", "FC_HeaderGold_*"]),
    ("D-23", ["ESP32_RF_Can"]),
    ("D-24", ["IMU_ICM42688"]),
    ("D-25", ["FC_USB_C", "LED_FC_*"]),
    ("D-26", ["CamSidePlate_*"]),
    ("D-27", ["CamMount_TPU_*"]),
    ("D-28", ["CamHousing", "CamLens*"]),
    ("D-29", ["RearAntennaMount_TPU"]),
    ("D-30", ["VTX_*"]),
    ("D-31", ["ELRS_*"]),
    ("D-32", ["RearLED_*"]),
    ("D-33", ["LiPo_*"]),
    ("D-34", ["BatteryStrap_*"]),
    ("D-35", ["XT30_Plug"]),
    ("D-36", ["BatLead_*", "EscPigtail_*"]),
    ("D-37", ["BalancePlug_JST"]),
]


def match_objects(all_meshes, patterns):
    matched = []
    for obj in all_meshes:
        for pat in patterns:
            if fnmatch.fnmatch(obj.name, pat):
                matched.append(obj)
                break
    return matched


def compute_world_bbox(objs):
    min_v = mathutils.Vector((1e9, 1e9, 1e9))
    max_v = mathutils.Vector((-1e9, -1e9, -1e9))
    for obj in objs:
        for corner in obj.bound_box:
            wc = obj.matrix_world @ mathutils.Vector(corner)
            min_v.x = min(min_v.x, wc.x)
            min_v.y = min(min_v.y, wc.y)
            min_v.z = min(min_v.z, wc.z)
            max_v.x = max(max_v.x, wc.x)
            max_v.y = max(max_v.y, wc.y)
            max_v.z = max(max_v.z, wc.z)
    center = 0.5 * (min_v + max_v)
    size = max_v - min_v
    radius = max(size.length * 0.5, 0.001)
    return center, size, radius


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=GLB_PATH)
    bpy.context.view_layer.update()

    all_meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    print(f"Loaded {len(all_meshes)} meshes from {GLB_PATH}")

    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = 320
    scene.render.resolution_y = 240
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.exposure = -0.35

    # Soft cool-slate studio backdrop so BOTH dark carbon AND bright steel/white/yellow parts pop cleanly
    world = bpy.data.worlds.new("ThumbWorld")
    scene.world = world
    nt = world.node_tree
    bg = nt.nodes.get("Background")
    if bg:
        bg.inputs[0].default_value = (0.48, 0.54, 0.62, 1.0)
        bg.inputs[1].default_value = 0.85

    # Camera (orthographic gives crisp CAD-catalog framing with zero perspective distortion)
    cam_data = bpy.data.cameras.new("ThumbCam")
    cam_data.type = "ORTHO"
    cam_data.clip_start = 0.0001
    cam_data.clip_end = 10.0
    cam_obj = bpy.data.objects.new("ThumbCam", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    # Balanced 3-point studio lighting (zero highlight clipping on steel/white/yellow parts)
    def add_sun(name, rot_deg, energy, color=(1.0, 1.0, 1.0)):
        ld = bpy.data.lights.new(name, type="SUN")
        ld.energy = energy
        ld.color = color
        ld.angle = math.radians(22.0)
        lo = bpy.data.objects.new(name, ld)
        lo.rotation_euler = tuple(math.radians(a) for a in rot_deg)
        scene.collection.objects.link(lo)

    add_sun("KeySun", (52, 14, -40), 2.1, (1.0, 0.98, 0.95))
    add_sun("FillSun", (62, -20, 135), 0.85, (0.86, 0.93, 1.0))
    add_sun("RimSun", (-35, 0, 150), 0.70, (1.0, 1.0, 1.0))

    # Isometric 3/4 view direction (+X front, -Y right, +Z up)
    view_dir = mathutils.Vector((1.05, -0.95, 0.72)).normalized()

    # Hide all meshes initially
    for o in all_meshes:
        o.hide_render = True
        o.hide_viewport = True

    rendered = 0
    for pid, pats in PART_PATTERNS:
        objs = match_objects(all_meshes, pats)
        if not objs:
            raise RuntimeError(f"No meshes matched for {pid}: {pats}")

        for o in objs:
            o.hide_render = False
            o.hide_viewport = False

        # Custom optimal angles for specific parts
        if pid == "D-28":
            vd = mathutils.Vector((1.35, -0.55, 0.35)).normalized()
        elif pid == "D-32":
            vd = mathutils.Vector((-1.25, -0.60, 0.45)).normalized()
        elif pid in ("D-14", "D-19"):
            vd = mathutils.Vector((0.75, -0.75, 1.25)).normalized()
        else:
            vd = view_dir

        center, size, radius = compute_world_bbox(objs)
        dist = max(radius * 4.5, 0.05)
        cam_obj.location = center + vd * dist
        cam_obj.rotation_euler = (center - cam_obj.location).to_track_quat("-Z", "Y").to_euler()

        # Project all 8 corners of each object onto camera local XY for tight auto-framing
        bpy.context.view_layer.update()
        cam_inv = cam_obj.matrix_world.inverted()
        max_x, max_y = 1e-6, 1e-6
        for o in objs:
            for c in o.bound_box:
                p_cam = cam_inv @ (o.matrix_world @ mathutils.Vector(c))
                max_x = max(max_x, abs(p_cam.x))
                max_y = max(max_y, abs(p_cam.y))
        aspect = 320.0 / 240.0
        # Ortho scale is the larger dimension (horizontal for landscape)
        ortho_w = max(2.0 * max_x, 2.0 * max_y * aspect) * 1.24
        cam_data.ortho_scale = max(ortho_w, 0.002)

        out_path = os.path.join(OUT_DIR, f"{pid}.png")
        scene.render.filepath = out_path
        bpy.ops.render.render(write_still=True)
        rendered += 1

        for o in objs:
            o.hide_render = True
            o.hide_viewport = True

    print(f"Successfully rendered {rendered}/37 part thumbnails into {OUT_DIR}")


if __name__ == "__main__":
    main()
