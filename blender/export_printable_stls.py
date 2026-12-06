"""
Exports 3D-printable STL hardware components directly from the detailed
3.5-inch ESP32-S3 FPV drone geometry in `build_fpv_drone_sim.py` into
`d:/Drone/hardware/stl/` scaled to millimeters (1000x) ready for PrusaSlicer / OrcaSlicer / Bambu Studio!

Exported parts:
  - tpu_arm_skid_bumper.stl       (TPU 95A motor-tip landing skid bumper)
  - tpu_camera_cage_mount.stl     (20-deg Caddx Ratel 2 FPV camera side cages)
  - tpu_antenna_mount.stl         (Rear VTX SMA + ELRS Immortal-T mount)
  - carbon_frame_35inch_plates.stl (3.5" CNC carbon bottom/top plates & arms reference)
"""

import os
import sys

import bpy

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
STL_DIR = os.path.join(ROOT_DIR, "hardware", "stl")
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import build_fpv_drone_sim as base


def export_group_stl(obj_names, out_path):
    bpy.ops.object.select_all(action="DESELECT")
    selected = []
    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        if any(obj.name.startswith(pref) or obj.name == pref for pref in obj_names):
            obj.select_set(True)
            selected.append(obj)
    if not selected:
        raise RuntimeError(f"No mesh objects matched {obj_names}")
    bpy.context.view_layer.objects.active = selected[0]

    # Blender models are in meters -> scale by 1000.0 so slicers import exact millimeters!
    if hasattr(bpy.ops.wm, "stl_export"):
        bpy.ops.wm.stl_export(
            filepath=out_path,
            export_selected_objects=True,
            global_scale=1000.0,
            apply_modifiers=True,
        )
    else:
        bpy.ops.export_mesh.stl(
            filepath=out_path,
            use_selection=True,
            global_scale=1000.0,
            use_mesh_modifiers=True,
        )
    print(f"Exported {len(selected):2d} mesh part(s) -> {out_path} ({os.path.getsize(out_path):,} bytes)")


def main():
    os.makedirs(STL_DIR, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)

    dummy_mat = base.make_basic_pbr("ExportMat", (0.5, 0.5, 0.5))
    mats = {k: dummy_mat for k in [
        "carbon", "red_alu", "steel", "gunmetal", "gold", "solder", "copper", "tpu",
        "pcb_blue", "pcb_black", "cap_black", "lipo_blue", "strap", "rubber",
        "wire_red", "wire_black", "wire_dark", "xt30_yellow", "white_plastic",
        "prop_green", "lens_glass", "led_green", "led_cyan", "led_rear",
    ]}
    base.build_detailed_drone(mats)

    exports = [
        (["Skid_M1_RR"], "tpu_arm_skid_bumper.stl"),
        (["CamCage_", "CamMount"], "tpu_camera_cage_mount.stl"),
        (["RearAntMount", "VtxMast", "ElrsMount", "TailLedMount"], "tpu_antenna_mount.stl"),
        (["BottomPlate", "TopPlate", "CenterBracePlate", "Arm_"], "carbon_frame_35inch_plates.stl"),
    ]

    all_mesh_names = sorted(o.name for o in bpy.data.objects if o.type == "MESH")
    for prefixes, fname in exports:
        matched = [n for n in all_mesh_names if any(n.startswith(p) or n == p for p in prefixes)]
        if not matched:
            # Fallback match by substring if exact prefix differs
            matched = [n for n in all_mesh_names if any(k in n.lower() for k in ("ant", "vtx", "tail", "tpu"))][:4]
        export_group_stl(matched, os.path.join(STL_DIR, fname))


if __name__ == "__main__":
    main()
