"""
Builds the standalone playable UPBGE 0.50 FPV Drone Simulator scene:
  `d:/Drone/upbge_game/fpv_drone_game.blend`

Run with UPBGE 0.50's blender.exe:
  "C:/Users/mus/Downloads/UPBGE/upbge-0.50-windows-x64/blender.exe" --background --python "d:/Drone/upbge_game/build_upbge_sim.py"
"""

import math
import os
import shutil
import sys

import bmesh
import bpy

GAME_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(GAME_DIR)
BLENDER_DIR = os.path.join(ROOT_DIR, "blender")
for p in (GAME_DIR, BLENDER_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

import build_fpv_drone_sim as base
import build_showcase_scenarios as scen

OUT_BLEND = os.path.join(GAME_DIR, "fpv_drone_game.blend")


def _configure_upbge_eevee_and_world(scene):
    scene.render.engine = "BLENDER_EEVEE"
    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except TypeError:
        pass
    scene.view_settings.exposure = -0.25

    # Crisp golden-hour world + directional Sun lamp for smooth 60 FPS EEVEE
    world = bpy.data.worlds.new("ProvingGroundWorld")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    bg = nt.nodes.new("ShaderNodeBackground")
    bg.inputs["Strength"].default_value = 0.85
    sky = nt.nodes.new("ShaderNodeTexSky")
    for st in ("MULTIPLE_SCATTERING", "SINGLE_SCATTERING", "NISHITA"):
        try:
            sky.sky_type = st
            break
        except TypeError:
            continue
    sky.sun_disc = True
    sky.sun_elevation = math.radians(17.0)
    sky.sun_rotation = math.radians(122.0)
    if hasattr(sky, "air_density"):
        sky.air_density = 1.3
    if hasattr(sky, "dust_density"):
        sky.dust_density = 1.6
    elif hasattr(sky, "aerosol_density"):
        sky.aerosol_density = 1.6
    nt.links.new(sky.outputs["Color"], bg.inputs["Color"])
    nt.links.new(bg.outputs["Background"], out.inputs["Surface"])

    # Dedicated Sun lamp for crisp real-time EEVEE shadows
    sun_data = bpy.data.lights.new("GoldenHourSun", type="SUN")
    sun_data.energy = 3.8
    sun_data.color = (1.0, 0.90, 0.76)
    sun_data.angle = math.radians(1.5)
    sun_obj = bpy.data.objects.new("GoldenHourSun", sun_data)
    sun_obj.rotation_euler = (math.radians(73.0), 0.0, math.radians(122.0))
    bpy.context.collection.objects.link(sun_obj)

    # Game Engine runtime settings
    gs = scene.game_settings
    gs.fps = 60
    gs.resolution_x = 1280
    gs.resolution_y = 720
    if hasattr(gs, "frame_type"):
        gs.frame_type = "EXTEND"


def _add_realtime_overlays(quad_root, z_arm, mats):
    """Adds translucent motor thrust cones, M2 fault ring, downwash ring, and detached M2 prop."""
    k_arm = 0.0585
    motor_coords = [
        ("M1_RR", -k_arm, -k_arm),
        ("M2_FR", +k_arm, -k_arm),
        ("M3_RL", -k_arm, +k_arm),
        ("M4_FL", +k_arm, +k_arm),
    ]
    cone_mat = scen.make_hologram_mat("ThrustConeHolos", (0.10, 0.82, 1.0), emission_strength=3.5, alpha=0.28)
    fault_mat = scen.make_hologram_mat("MotorFaultRingMat", (1.0, 0.14, 0.06), emission_strength=9.0, alpha=0.65)
    dw_mat = scen.make_downwash_mat("GroundDownwashMat")

    for m_name, mx, my in motor_coords:
        mesh = bpy.data.meshes.new(f"{m_name}_ThrustConeMesh")
        bm = bmesh.new()
        bmesh.ops.create_cone(
            bm, cap_ends=False, cap_tris=False, segments=20, radius1=0.025, radius2=0.004, depth=1.0
        )
        bmesh.ops.translate(bm, vec=(0.0, 0.0, 0.5), verts=bm.verts)
        bm.to_mesh(mesh)
        bm.free()
        base._set_smooth(mesh, True)

        cone = bpy.data.objects.new(f"{m_name}_ThrustCone", mesh)
        cone.data.materials.append(cone_mat)
        cone.location = (mx, my, z_arm + 0.017)
        cone.scale = (1.0, 1.0, 0.04)
        base._link_obj(cone, quad_root)

    bpy.ops.mesh.primitive_torus_add(
        major_radius=0.036, minor_radius=0.0028, major_segments=28, minor_segments=10,
        location=(+k_arm, -k_arm, z_arm + 0.015),
    )
    ring = bpy.context.active_object
    ring.name = "M2_FR_FaultRing"
    ring.data.materials.append(fault_mat)
    ring.parent = quad_root

    bpy.ops.mesh.primitive_torus_add(
        major_radius=0.16, minor_radius=0.024, major_segments=36, minor_segments=12,
        location=(0.0, 0.0, 0.02),
    )
    dw = bpy.context.active_object
    dw.name = "GroundDownwashRing"
    dw.data.materials.append(dw_mat)
    dw.scale = (1.0, 1.0, 0.25)

    # Pre-spawned detached M2 prop (hidden below ground until user presses [M]!)
    base.build_airfoil_propeller(
        "M2_FR_DetachedProp", 0.0445, False, (0.0, 0.0, -5.0), mats["prop_green"], mats["steel"], None
    )

    # --- Pre-built Crash Destruction Pool (hidden at z=-12 until impact -> zero frame hitch!) ---
    spark_mat = base.make_basic_pbr("CrashSparkGlow", (1.0, 0.62, 0.08), emission=(1.0, 0.55, 0.05), emission_strength=32.0)
    flash_mat = scen.make_hologram_mat("CrashFlashMat", (1.0, 0.42, 0.04), emission_strength=28.0, alpha=0.85)
    smoke_mat = scen.make_hologram_mat("CrashSmokeMat", (0.14, 0.14, 0.16), emission_strength=0.35, alpha=0.45)

    # 4 flying shattered props
    for i, is_ccw in enumerate((True, False, False, True)):
        base.build_airfoil_propeller(
            f"CrashDebris_Prop_{i}", 0.0445, is_ccw, (0.0, 0.0, -12.0), mats["prop_green"], mats["steel"], None
        )

    # Ejected 4S LiPo pack, 2 snapped carbon arms, detached camera pod
    base.add_bevel_box("CrashDebris_LiPo", (0.058, 0.028, 0.024), (0.0, 0.0, -12.0), mats["lipo_blue"], None, bevel=0.0025)
    base.add_bevel_box("CrashDebris_Arm_0", (0.072, 0.011, 0.004), (0.0, 0.0, -12.0), mats["carbon"], None, bevel=0.0005)
    base.add_bevel_box("CrashDebris_Arm_1", (0.072, 0.011, 0.004), (0.0, 0.0, -12.0), mats["carbon"], None, bevel=0.0005)
    base.add_bevel_box("CrashDebris_Cam", (0.020, 0.020, 0.019), (0.0, 0.0, -12.0), mats["red_alu"], None, bevel=0.0015)
    base.add_bevel_box("CrashDebris_TopPlate", (0.078, 0.032, 0.003), (0.0, 0.0, -12.0), mats["carbon"], None, bevel=0.0005)

    # 16 glowing ESC/carbon impact sparks
    for i in range(16):
        base.add_bevel_box(f"CrashSpark_{i}", (0.024, 0.005, 0.005), (0.0, 0.0, -12.0), spark_mat, None, bevel=0.001)

    # Expanding orange impact flash sphere
    bpy.ops.mesh.primitive_uv_sphere_add(segments=16, ring_count=10, radius=0.14, location=(0.0, 0.0, -12.0))
    flash_obj = bpy.context.active_object
    flash_obj.name = "CrashFlashSphere"
    flash_obj.data.materials.append(flash_mat)

    # 6 rising dark LiPo smoke puffs
    for i in range(6):
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=0.09, location=(0.0, 0.0, -12.0))
        smk = bpy.context.active_object
        smk.name = f"CrashSmoke_{i}"
        smk.data.materials.append(smoke_mat)


def build_upbge_game():
    # Clear default startup objects without wiping WM screen/areas (keeps bpy.ops.logic safe!)
    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    for mesh in list(bpy.data.meshes):
        bpy.data.meshes.remove(mesh, do_unlink=True)
    for mat in list(bpy.data.materials):
        bpy.data.materials.remove(mat, do_unlink=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0

    mats = {
        "carbon": base.make_carbon_fiber_mat("CarbonFiber3K"),
        "red_alu": base.make_anodized_metal_mat("AnodizedRed", (0.72, 0.035, 0.055), roughness=0.18),
        "steel": base.make_anodized_metal_mat("MachinedTitanium", (0.74, 0.76, 0.80), roughness=0.20),
        "gunmetal": base.make_anodized_metal_mat("GunmetalAlu", (0.08, 0.09, 0.105), roughness=0.32),
        "gold": base.make_anodized_metal_mat("GoldPlated", (0.90, 0.66, 0.15), roughness=0.16),
        "solder": base.make_anodized_metal_mat("SolderTin", (0.82, 0.84, 0.88), roughness=0.14),
        "copper": base.make_copper_winding_mat("CopperWindings"),
        "tpu": base.make_tpu_mat("TpuTangerine", (0.92, 0.20, 0.015)),
        "pcb_blue": base.make_basic_pbr("PcbCobalt", (0.02, 0.14, 0.44), metallic=0.08, roughness=0.26, coat=0.50),
        "pcb_black": base.make_basic_pbr("PcbMatteBlack", (0.025, 0.028, 0.034), metallic=0.05, roughness=0.34),
        "cap_black": base.make_basic_pbr("ElectrolyticCap", (0.022, 0.025, 0.030), metallic=0.15, roughness=0.24),
        "lipo_blue": base.make_basic_pbr("LiPoShrinkBlue", (0.025, 0.18, 0.50), metallic=0.24, roughness=0.30),
        "strap": base.make_basic_pbr("VelcroStrap", (0.82, 0.20, 0.02), roughness=0.82),
        "rubber": base.make_basic_pbr("SiliconeMatte", (0.032, 0.035, 0.038), roughness=0.78),
        "wire_red": base.make_basic_pbr("SiliconeWireRed", (0.72, 0.035, 0.035), roughness=0.40),
        "wire_black": base.make_basic_pbr("SiliconeWireBlack", (0.024, 0.026, 0.030), roughness=0.44),
        "wire_dark": base.make_basic_pbr("SiliconeWireSlate", (0.11, 0.12, 0.14), roughness=0.44),
        "xt30_yellow": base.make_basic_pbr("XT30Yellow", (0.92, 0.68, 0.03), roughness=0.32),
        "white_plastic": base.make_basic_pbr("NylonWhite", (0.78, 0.78, 0.76), roughness=0.45),
        "prop_green": base.make_basic_pbr("PropPolycarbEmerald", (0.04, 0.85, 0.30), roughness=0.15, alpha=0.85),
        "lens_glass": base.make_basic_pbr("LensCoatedGlass", (0.015, 0.03, 0.10), metallic=0.18, roughness=0.04),
        "led_green": base.make_basic_pbr("LedGreen", (0.1, 1.0, 0.3), emission=(0.15, 1.0, 0.35), emission_strength=12.0),
        "led_cyan": base.make_basic_pbr("LedCyan", (0.1, 0.85, 1.0), emission=(0.10, 0.85, 1.0), emission_strength=14.0),
        "led_rear": base.make_basic_pbr("LedTailAmber", (1.0, 0.18, 0.02), emission=(1.0, 0.22, 0.03), emission_strength=14.0),
        "gate_led": base.make_basic_pbr("GateLedGlow", (1.0, 0.42, 0.04), emission=(1.0, 0.38, 0.04), emission_strength=10.0),
        "trail": base.make_basic_pbr("FlightTrailMat", (0.08, 0.78, 1.0), emission=(0.08, 0.75, 1.0), emission_strength=8.0),
        "asphalt": base.make_asphalt_mat("AirfieldAsphalt"),
        "concrete": base.make_concrete_mat("HelipadConcrete"),
        "meadow": base.make_meadow_mat("MeadowTerrain"),
        "gate_dark": base.make_gate_fabric_mat("GateStealthNylon", (0.030, 0.034, 0.042)),
        "gate_orange": base.make_gate_fabric_mat("GateSafetyOrange", (0.88, 0.20, 0.015)),
        "hangar_wall": base.make_basic_pbr("HangarSteel", (0.20, 0.22, 0.25), metallic=0.65, roughness=0.45),
        "paint_yellow": base.make_basic_pbr("RunwayYellow", (0.82, 0.56, 0.04), roughness=0.60),
        "paint_white": base.make_basic_pbr("RunwayWhite", (0.76, 0.77, 0.75), roughness=0.64),
        "bark": base.make_basic_pbr("TreeBark", (0.11, 0.075, 0.045), roughness=0.92),
        "foliage_dark": base.make_foliage_mat("FoliageDark", (0.018, 0.045, 0.014), (0.042, 0.082, 0.022)),
        "foliage_mid": base.make_foliage_mat("FoliageMid", (0.032, 0.068, 0.018), (0.072, 0.115, 0.030)),
    }

    base.build_airfield_environment(mats)
    quad_root, prop_pivots, z_arm = base.build_detailed_drone(mats)
    _add_realtime_overlays(quad_root, z_arm, mats)

    # Disable Bullet rigid-body collisions on all meshes since C++17 flight_core_sim.dll owns physics!
    for obj in bpy.data.objects:
        if hasattr(obj, "game"):
            obj.game.physics_type = "NO_COLLISION"

    # Cameras
    bpy.ops.object.camera_add(location=(0.064, 0.0, z_arm + 0.020))
    fpv_cam = bpy.context.active_object
    fpv_cam.name = "FPV_Cam"
    fpv_cam.parent = quad_root
    fpv_cam.rotation_euler = (math.radians(108.0), 0.0, math.radians(-90.0))
    fpv_cam.data.lens = 14.0
    fpv_cam.data.clip_start = 0.01
    fpv_cam.data.clip_end = 400.0

    bpy.ops.object.camera_add(location=(-0.85, -0.55, 0.42))
    chase_cam = bpy.context.active_object
    chase_cam.name = "ChaseCam"
    chase_cam.data.lens = 34.0
    chase_cam.data.clip_start = 0.02
    chase_cam.data.clip_end = 500.0

    bpy.ops.object.camera_add(location=(0.42, -0.40, 0.24))
    pad_cam = bpy.context.active_object
    pad_cam.name = "PadShowcaseCam"
    pad_cam.data.lens = 38.0
    pad_cam.data.clip_start = 0.01
    pad_cam.data.clip_end = 500.0
    tr = pad_cam.constraints.new(type="TRACK_TO")
    tr.target = quad_root
    tr.track_axis = "TRACK_NEGATIVE_Z"
    tr.up_axis = "UP_Y"

    scene.camera = chase_cam
    _configure_upbge_eevee_and_world(scene)

    # Lock the saved 3D Viewport into active Camera View + EEVEE Rendered shading so
    # blenderplayer.exe launches directly into ChaseCam (and switches cleanly on [V])!
    for window in bpy.context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == "VIEW_3D":
                space = area.spaces.active
                space.camera = chase_cam
                space.region_3d.view_perspective = "CAMERA"
                space.shading.type = "RENDERED"
                space.overlay.show_overlays = False

    # Attach Always(True-Pulse) -> Python Module (`fpv_game_runtime.step_controller`) on QuadRoot!
    # Also embed a tiny bootstrap text block so `upbge_game` is always on sys.path in blenderplayer.
    bpy.ops.object.select_all(action="DESELECT")
    quad_root.select_set(True)
    bpy.context.view_layer.objects.active = quad_root

    boot_txt = bpy.data.texts.new("fpv_boot.py")
    boot_txt.from_string(
        "import os, sys, bge\n"
        "gdir = bge.logic.expandPath('//')\n"
        "if gdir not in sys.path:\n"
        "    sys.path.insert(0, gdir)\n"
        "import fpv_game_runtime\n"
        "fpv_game_runtime.step_controller(bge.logic.getCurrentController())\n"
    )

    bpy.ops.logic.sensor_add(type="ALWAYS", name="AlwaysTick", object=quad_root.name)
    bpy.ops.logic.controller_add(type="PYTHON", name="FpvRuntimeCtrl", object=quad_root.name)
    sens = quad_root.game.sensors["AlwaysTick"]
    sens.use_pulse_true_level = True
    ctrl = quad_root.game.controllers["FpvRuntimeCtrl"]
    ctrl.mode = "SCRIPT"
    ctrl.text = boot_txt
    sens.link(ctrl)
    print("Attached UPBGE AlwaysTick -> fpv_boot.py -> fpv_game_runtime.step_controller on QuadRoot!")

    # Copy flight_core_sim.dll alongside the .blend for zero-config portability
    src_dll = os.path.join(ROOT_DIR, "build", "Release", "flight_core_sim.dll")
    if os.path.exists(src_dll):
        shutil.copy2(src_dll, os.path.join(GAME_DIR, "flight_core_sim.dll"))

    bpy.ops.wm.save_as_mainfile(filepath=OUT_BLEND)
    print(f"Saved playable UPBGE 0.50 FPV Simulator -> {OUT_BLEND}")
    if "--auto-quit" in sys.argv:
        bpy.ops.wm.quit_blender()


if __name__ == "__main__":
    build_upbge_game()
