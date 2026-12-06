"""
Showcase Scenario Builder & Cycles OptiX Renderer for the DIY ESP32-S3 FPV Digital Twin.

Reuses the exact high-detail 3.5" quadcopter and golden-hour proving ground from
`build_fpv_drone_sim.py` and adds:
  - Toggleable 3D Physics Overlays: translucent motor thrust cones scaled live
    from motors[0..3] + dynamic ground-effect downwash vortex ring below 0.75 m.
  - `--scenario failure`: Mid-air M2_FR propeller detachment (tumbles away under
    gravity!) + 3-motor relaxed-hover recovery & upright touchdown.
  - `--scenario ghost_pid`: Tuned hero drone vs. translucent Oscillating (crimson)
    and Sluggish (cyan) PID ghost drones flying the same course simultaneously.
  - `--scenario sim2real`: 500 Hz Blackbox real flight vs. translucent Digital Twin
    ghost drone replayed from the exact decoded stick inputs.
  - `--scenario telemetry`: Renders synchronized ChaseCam (with physics overlays)
    and onboard FPV_Cam frame sequences for `compose_telemetry_showcase.py`.
"""

import json
import math
import os
import sys

import bmesh
import bpy
import mathutils

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import build_fpv_drone_sim as base
from render_paths import next_render_path


def make_hologram_mat(name, color, emission_strength=6.0, alpha=0.28):
    """Translucent Fresnel-edged holographic Cycles material for ghosts & thrust cones."""
    mat = base._new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    nodes.clear()

    out = nodes.new("ShaderNodeOutputMaterial")
    mix = nodes.new("ShaderNodeMixShader")
    transp = nodes.new("ShaderNodeBsdfTransparent")
    emit = nodes.new("ShaderNodeEmission")
    emit.inputs["Color"].default_value = (*color, 1.0)
    emit.inputs["Strength"].default_value = emission_strength

    lw = nodes.new("ShaderNodeLayerWeight")
    lw.inputs["Blend"].default_value = 0.38
    mr = nodes.new("ShaderNodeMapRange")
    mr.inputs["From Min"].default_value = 0.0
    mr.inputs["From Max"].default_value = 1.0
    mr.inputs["To Min"].default_value = alpha * 0.45
    mr.inputs["To Max"].default_value = min(0.92, alpha * 2.4)

    links.new(lw.outputs["Facing"], mr.inputs["Value"])
    links.new(mr.outputs["Result"], mix.inputs["Fac"])
    links.new(transp.outputs["BSDF"], mix.inputs[1])
    links.new(emit.outputs["Emission"], mix.inputs[2])
    links.new(mix.outputs["Shader"], out.inputs["Surface"])
    mat.diffuse_color = (*color, alpha)
    return mat


def make_downwash_mat(name="GroundDownwashMat"):
    """Soft dusty-gold aerodynamic ground-effect downwash vortex ring."""
    mat = base._new_mat(name)
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    nodes.clear()

    out = nodes.new("ShaderNodeOutputMaterial")
    mix = nodes.new("ShaderNodeMixShader")
    transp = nodes.new("ShaderNodeBsdfTransparent")
    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    base._set_input(bsdf, "Base Color", (0.85, 0.78, 0.65, 1.0))
    base._set_input(bsdf, "Roughness", 0.9)
    base._set_input(bsdf, "Emission Color", (0.72, 0.88, 1.0, 1.0))
    base._set_input(bsdf, "Emission Strength", 1.8)

    tex = nodes.new("ShaderNodeTexNoise")
    tex.inputs["Scale"].default_value = 18.0
    tex.inputs["Detail"].default_value = 4.0
    mr = nodes.new("ShaderNodeMapRange")
    mr.inputs["From Min"].default_value = 0.25
    mr.inputs["From Max"].default_value = 0.75
    mr.inputs["To Min"].default_value = 0.05
    mr.inputs["To Max"].default_value = 0.34

    links.new(tex.outputs["Fac"], mr.inputs["Value"])
    links.new(mr.outputs["Result"], mix.inputs["Fac"])
    links.new(transp.outputs["BSDF"], mix.inputs[1])
    links.new(bsdf.outputs["BSDF"], mix.inputs[2])
    links.new(mix.outputs["Shader"], out.inputs["Surface"])
    return mat


def add_physics_overlays(quad_root, z_arm, frames, fps, show_overlays=True):
    """Adds 4 live motor thrust cones + a dynamic ground-effect downwash ring."""
    k_arm = 0.0585
    motor_coords = [
        ("M1_RR", -k_arm, -k_arm),
        ("M2_FR", +k_arm, -k_arm),
        ("M3_RL", -k_arm, +k_arm),
        ("M4_FL", +k_arm, +k_arm),
    ]
    cone_mat = make_hologram_mat("ThrustConeHolos", (0.10, 0.78, 1.0), emission_strength=4.5, alpha=0.22)
    fault_ring_mat = make_hologram_mat("MotorFaultRingMat", (1.0, 0.14, 0.06), emission_strength=14.0, alpha=0.55)
    downwash_mat = make_downwash_mat("GroundDownwashMat")

    cones = []
    fault_rings = []
    for m_name, mx, my in motor_coords:
        # Open-ended tapered thrust vector cone rising along +Z above the prop hub
        mesh = bpy.data.meshes.new(f"{m_name}_ThrustConeMesh")
        bm = bmesh.new()
        bmesh.ops.create_cone(
            bm,
            cap_ends=False,
            cap_tris=False,
            segments=24,
            radius1=0.026,
            radius2=0.004,
            depth=1.0,
        )
        # Shift bottom to z = 0 so scale.z stretches purely upward along +Z
        bmesh.ops.translate(bm, vec=(0.0, 0.0, 0.5), verts=bm.verts)
        bm.to_mesh(mesh)
        bm.free()
        base._set_smooth(mesh, True)

        cone = bpy.data.objects.new(f"{m_name}_ThrustCone", mesh)
        cone.data.materials.append(cone_mat)
        cone.location = (mx, my, z_arm + 0.017)
        cone.scale = (1.0, 1.0, 0.05)
        cone.hide_render = not show_overlays
        cone.hide_viewport = not show_overlays
        base._link_obj(cone, quad_root)
        cones.append(cone)

        # Red fault indicator ring (only shown if this motor fails mid-flight)
        bpy.ops.mesh.primitive_torus_add(
            major_radius=0.036,
            minor_radius=0.0028,
            major_segments=32,
            minor_segments=10,
            location=(mx, my, z_arm + 0.015),
        )
        ring = bpy.context.active_object
        ring.name = f"{m_name}_FaultRing"
        ring.data.materials.append(fault_ring_mat)
        ring.parent = quad_root
        ring.hide_render = True
        ring.hide_viewport = True
        fault_rings.append(ring)

    # Ground-effect downwash vortex ring hovering just above ground directly below the drone
    bpy.ops.mesh.primitive_torus_add(
        major_radius=0.16,
        minor_radius=0.024,
        major_segments=48,
        minor_segments=14,
        location=(0.0, 0.0, 0.018),
    )
    dw_ring = bpy.context.active_object
    dw_ring.name = "GroundDownwashRing"
    dw_ring.data.materials.append(downwash_mat)
    dw_ring.scale = (1.0, 1.0, 0.28)
    dw_ring.hide_render = not show_overlays
    dw_ring.hide_viewport = not show_overlays

    # Keyframe cones & ground-effect ring from trajectory
    for idx, fr in enumerate(frames):
        fnum = idx + 1
        motors = fr["motors"]
        fault_m = int(fr.get("fault", -1))
        prop_lost = bool(fr.get("prop_lost", False))
        px, py, pz = fr["pos"]
        mean_m = sum(motors) * 0.25

        for m_i, cone in enumerate(cones):
            u = float(motors[m_i])
            if show_overlays and u > 0.03:
                cone.scale = (0.7 + 0.55 * u, 0.7 + 0.55 * u, 0.025 + 0.145 * u)
                cone.hide_render = False
                cone.hide_viewport = False
            else:
                cone.scale = (0.01, 0.01, 0.01)
                cone.hide_render = True
                cone.hide_viewport = True
            cone.keyframe_insert(data_path="scale", frame=fnum)
            cone.keyframe_insert(data_path="hide_render", frame=fnum)

            show_fault = show_overlays and (fault_m == m_i or (prop_lost and m_i == 1))
            fault_rings[m_i].hide_render = not show_fault
            fault_rings[m_i].hide_viewport = not show_fault
            fault_rings[m_i].keyframe_insert(data_path="hide_render", frame=fnum)

        # Ground effect downwash ring visible when alt < 0.85 m and spinning
        if show_overlays and pz < 0.85 and mean_m > 0.06:
            prox = max(0.0, 1.0 - pz / 0.85)
            rad = (0.65 + 1.45 * prox) * (0.6 + 0.9 * mean_m)
            dw_ring.location = (px, py, 0.018)
            dw_ring.scale = (rad, rad, 0.22 + 0.18 * prox)
            dw_ring.hide_render = False
            dw_ring.hide_viewport = False
        else:
            dw_ring.location = (px, py, -1.0)
            dw_ring.scale = (0.01, 0.01, 0.01)
            dw_ring.hide_render = True
            dw_ring.hide_viewport = True
        dw_ring.keyframe_insert(data_path="location", frame=fnum)
        dw_ring.keyframe_insert(data_path="scale", frame=fnum)
        dw_ring.keyframe_insert(data_path="hide_render", frame=fnum)

    return cones, fault_rings, dw_ring


def build_ghost_drone(prefix, ghost_mat, frames, fps):
    """Builds a sleek, recognizable translucent ghost quadcopter driven by a comparison track."""
    root = bpy.data.objects.new(f"{prefix}_Root", None)
    root.rotation_mode = "QUATERNION"
    bpy.context.collection.objects.link(root)

    z_arm = 0.010
    k_arm = 0.0585
    base.add_bevel_box(f"{prefix}_Body", (0.095, 0.038, 0.028), (0.0, 0.0, z_arm + 0.014), ghost_mat, root, bevel=0.003)
    base.add_bevel_box(f"{prefix}_Battery", (0.056, 0.028, 0.022), (-0.006, 0.0, z_arm + 0.039), ghost_mat, root, bevel=0.002)
    for m_name, mx, my in [("M1", -k_arm, -k_arm), ("M2", k_arm, -k_arm), ("M3", -k_arm, k_arm), ("M4", k_arm, k_arm)]:
        ang = math.atan2(my, mx)
        arm_len = math.hypot(k_arm, k_arm)
        base.add_bevel_box(
            f"{prefix}_Arm_{m_name}", (arm_len, 0.012, 0.004), (mx * 0.5, my * 0.5, z_arm),
            ghost_mat, root, rot_euler=(0.0, 0.0, ang), bevel=0.001,
        )
        base.add_cyl(f"{prefix}_Motor_{m_name}", 0.0095, 0.0095, 0.012, (mx, my, z_arm + 0.007), ghost_mat, root, verts=20)
        base.add_cyl(f"{prefix}_PropDisc_{m_name}", 0.044, 0.044, 0.0025, (mx, my, z_arm + 0.016), ghost_mat, root, verts=28)

    # Smooth translucent flight ribbon behind each ghost to make divergence visually unmistakable
    curve_data = bpy.data.curves.new(f"{prefix}_RibbonCurve", type="CURVE")
    curve_data.dimensions = "3D"
    curve_data.bevel_depth = 0.0045
    curve_data.bevel_resolution = 4
    spline = curve_data.splines.new("POLY")
    spline.points.add(len(frames) - 1)
    for idx, fr in enumerate(frames):
        px, py, pz = fr["pos"]
        spline.points[idx].co = (px, py, pz + 0.014, 1.0)
    ribbon = bpy.data.objects.new(f"{prefix}_Ribbon", curve_data)
    ribbon.data.materials.append(ghost_mat)
    base._link_obj(ribbon)

    for idx, fr in enumerate(frames):
        fnum = idx + 1
        root.location = tuple(fr["pos"])
        m_rows = fr["mat"]
        root.rotation_quaternion = mathutils.Matrix((m_rows[0], m_rows[1], m_rows[2])).to_quaternion()
        root.keyframe_insert(data_path="location", frame=fnum)
        root.keyframe_insert(data_path="rotation_quaternion", frame=fnum)

    return root, ribbon


def setup_base_scene(frames, fps):
    """Creates clean Blender scene with full materials, airfield, and detailed hero drone."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0
    scene.render.fps = fps
    scene.frame_start = 1
    scene.frame_end = len(frames)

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
        "pcb_black": base.make_basic_pbr("PcbMatteBlack", (0.025, 0.028, 0.034), metallic=0.05, roughness=0.34, coat=0.28),
        "cap_black": base.make_basic_pbr("ElectrolyticCap", (0.022, 0.025, 0.030), metallic=0.15, roughness=0.24, coat=0.45),
        "lipo_blue": base.make_basic_pbr("LiPoShrinkBlue", (0.025, 0.18, 0.50), metallic=0.24, roughness=0.30, coat=0.50),
        "strap": base.make_basic_pbr("VelcroStrap", (0.82, 0.20, 0.02), roughness=0.82),
        "rubber": base.make_basic_pbr("SiliconeMatte", (0.032, 0.035, 0.038), roughness=0.78),
        "wire_red": base.make_basic_pbr("SiliconeWireRed", (0.72, 0.035, 0.035), roughness=0.40),
        "wire_black": base.make_basic_pbr("SiliconeWireBlack", (0.024, 0.026, 0.030), roughness=0.44),
        "wire_dark": base.make_basic_pbr("SiliconeWireSlate", (0.11, 0.12, 0.14), roughness=0.44),
        "xt30_yellow": base.make_basic_pbr("XT30Yellow", (0.92, 0.68, 0.03), roughness=0.32),
        "white_plastic": base.make_basic_pbr("NylonWhite", (0.78, 0.78, 0.76), roughness=0.45),
        "prop_green": base.make_basic_pbr("PropPolycarbEmerald", (0.04, 0.85, 0.30), roughness=0.12, coat=0.75, transmission=0.50, ior=1.58),
        "lens_glass": base.make_basic_pbr("LensCoatedGlass", (0.015, 0.03, 0.10), metallic=0.18, roughness=0.02, coat=1.0, ior=1.52, thin_film_nm=460.0),
        "led_green": base.make_basic_pbr("LedGreen", (0.1, 1.0, 0.3), emission=(0.15, 1.0, 0.35), emission_strength=35.0),
        "led_cyan": base.make_basic_pbr("LedCyan", (0.1, 0.85, 1.0), emission=(0.10, 0.85, 1.0), emission_strength=45.0),
        "led_rear": base.make_basic_pbr("LedTailAmber", (1.0, 0.18, 0.02), emission=(1.0, 0.22, 0.03), emission_strength=40.0),
        "gate_led": base.make_basic_pbr("GateLedGlow", (1.0, 0.42, 0.04), emission=(1.0, 0.38, 0.04), emission_strength=18.0),
        "trail": base.make_basic_pbr("FlightTrailMat", (0.08, 0.78, 1.0), roughness=0.2, emission=(0.08, 0.75, 1.0), emission_strength=14.0),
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

    prop_angles = [0.0, 0.0, 0.0, 0.0]
    dt_frame = 1.0 / float(fps)
    for idx, fr in enumerate(frames):
        fnum = idx + 1
        quad_root.location = tuple(fr["pos"])
        m_rows = fr["mat"]
        quad_root.rotation_quaternion = mathutils.Matrix((m_rows[0], m_rows[1], m_rows[2])).to_quaternion()
        quad_root.keyframe_insert(data_path="location", frame=fnum)
        quad_root.keyframe_insert(data_path="rotation_quaternion", frame=fnum)

        m_cmds = fr["motors"]
        for m_i, (piv, is_ccw) in enumerate(prop_pivots):
            spin_rad_s = 0.0 if m_cmds[m_i] <= 0.005 else (35.0 + 360.0 * m_cmds[m_i]) * (1.0 if is_ccw else -1.0)
            prop_angles[m_i] += spin_rad_s * dt_frame
            piv.rotation_euler = (0.0, 0.0, prop_angles[m_i])
            piv.keyframe_insert(data_path="rotation_euler", frame=fnum)

    for piv, _ in prop_pivots:
        base._set_linear_interp(piv)

    drone_center = bpy.data.objects.new("DroneCenterTarget", None)
    drone_center.location = (0.0, 0.0, 0.030)
    base._link_obj(drone_center, quad_root)

    bpy.ops.object.camera_add(location=(0.064, 0.0, z_arm + 0.020))
    fpv_cam = bpy.context.active_object
    fpv_cam.name = "FPV_Cam"
    fpv_cam.parent = quad_root
    fpv_cam.rotation_euler = (math.radians(108.0), 0.0, math.radians(-90.0))
    fpv_cam.data.lens = 12.0
    fpv_cam.data.clip_start = 0.005
    fpv_cam.data.clip_end = 400.0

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

    return scene, mats, quad_root, prop_pivots, z_arm, drone_center, fpv_cam, chase_cam


def animate_chase_cam(chase_cam, frames, dist=0.58, side=0.25, z_off=0.18):
    cam_pos = mathutils.Vector(frames[0]["pos"]) + mathutils.Vector((-0.55, -0.45, 0.28))
    fwd_smooth = mathutils.Vector((1.0, 0.0, 0.0))
    for idx, fr in enumerate(frames):
        fnum = idx + 1
        p = mathutils.Vector(fr["pos"])
        p_next = mathutils.Vector(frames[min(len(frames) - 1, idx + 8)]["pos"])
        dp = p_next - p
        dp.z = 0.0
        if dp.length > 0.08:
            fwd_smooth = fwd_smooth.lerp(dp.normalized(), 0.10).normalized()
        right = mathutils.Vector((fwd_smooth.y, -fwd_smooth.x, 0.0)).normalized()
        if idx < 80:
            desired = p + mathutils.Vector((-dist * 0.9, -dist * 0.75, z_off + 0.05))
        else:
            desired = p - fwd_smooth * dist + right * side + mathutils.Vector((0.0, 0.0, z_off))
        desired.z = max(0.22, desired.z)
        cam_pos = cam_pos.lerp(desired, 0.14 if idx > 0 else 1.0)
        chase_cam.location = cam_pos
        chase_cam.keyframe_insert(data_path="location", frame=fnum)


def run_failure_scenario(render_video=True, samples=96, video_samples=22, video_step=2):
    data = json.load(open(os.path.join(SCRIPT_DIR, "failure_sim_data.json")))
    frames = data["frames"]
    fps = int(data.get("fps", 50))
    fail_frame = int(data.get("failure_frame", 161))

    scene, mats, quad_root, prop_pivots, z_arm, drone_center, fpv_cam, chase_cam = setup_base_scene(frames, fps)
    add_physics_overlays(quad_root, z_arm, frames, fps, show_overlays=True)

    # Visually detach M2_FR propeller (index 1) at fail_frame and tumble it away under gravity!
    m2_piv, _ = prop_pivots[1]
    detached_prop = base.build_airfoil_propeller("M2_FR_DetachedProp", 0.0445, False, (0.0, 0.0, 0.0), mats["prop_green"], mats["steel"], None)

    fail_idx = max(0, min(len(frames) - 1, fail_frame - 1))
    fr_fail = frames[fail_idx]
    q_fail = mathutils.Matrix((fr_fail["mat"][0], fr_fail["mat"][1], fr_fail["mat"][2])).to_quaternion()
    p_fail = mathutils.Vector(fr_fail["pos"])
    v_fail = mathutils.Vector(fr_fail["vel"])
    # Local M2_FR hub offset in drone body frame
    local_hub = mathutils.Vector((0.0585, -0.0585, z_arm + 0.0155))
    start_world = p_fail + q_fail @ local_hub
    # Eject slightly forward-right-upward so the detached prop is dramatically visible in camera!
    eject_vel = v_fail + q_fail @ mathutils.Vector((0.85, -1.35, 1.35))
    dt = 1.0 / float(fps)

    # Hide/show attached M2_FR blades vs detached world prop
    m2_children = list(m2_piv.children)
    det_children = list(detached_prop.children)

    pos_p = start_world.copy()
    vel_p = eject_vel.copy()
    rot_p = mathutils.Euler((0.0, 0.0, 0.0))

    for idx in range(len(frames)):
        fnum = idx + 1
        lost = (fnum >= fail_frame)
        for ch in m2_children:
            ch.hide_render = lost
            ch.hide_viewport = lost
            ch.keyframe_insert(data_path="hide_render", frame=fnum)
        for ch in det_children:
            ch.hide_render = not lost
            ch.hide_viewport = not lost
            ch.keyframe_insert(data_path="hide_render", frame=fnum)

        if not lost:
            detached_prop.location = start_world
            detached_prop.rotation_euler = (0.0, 0.0, 0.0)
        else:
            if fnum > fail_frame:
                vel_p.z -= 9.81 * dt
                pos_p += vel_p * dt
                if pos_p.z < 0.006:
                    pos_p.z = 0.006
                    vel_p.z = -0.35 * vel_p.z
                    vel_p.x *= 0.65
                    vel_p.y *= 0.65
                rot_p.x += 18.0 * dt
                rot_p.y += 11.0 * dt
                rot_p.z += 36.0 * dt
            detached_prop.location = pos_p
            detached_prop.rotation_euler = rot_p
        detached_prop.keyframe_insert(data_path="location", frame=fnum)
        detached_prop.keyframe_insert(data_path="rotation_euler", frame=fnum)

    # Frame the failure & spinning descent dramatically with ChaseCam
    animate_chase_cam(chase_cam, frames, dist=0.62, side=0.28, z_off=0.20)

    scene.camera = chase_cam
    base.configure_world_and_cycles(scene, samples=samples, motion_blur=True)

    out_blend = os.path.join(SCRIPT_DIR, "fpv_failure_recovery.blend")
    bpy.ops.wm.save_as_mainfile(filepath=out_blend)
    print(f"Saved failure recovery scene -> {out_blend}")

    # 1) Dramatic 1080p hero still right after M2 prop flies off (fail_frame + 11: prop flying off in mid-air!)
    still_frame = min(len(frames), fail_frame + 11)
    scene.frame_set(still_frame)
    scene.render.image_settings.file_format = "PNG"
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "IMAGE"
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.cycles.samples = samples
    out_still = next_render_path("images", "render_failure_midair", "png")
    scene.render.filepath = out_still
    bpy.ops.render.render(write_still=True)
    print(f"Rendered mid-air failure hero still -> {out_still}")

    if render_video:
        scene.frame_start = 1
        scene.frame_end = len(frames)
        scene.frame_step = video_step
        scene.render.fps = max(1, fps // video_step)
        scene.render.resolution_x = 1280
        scene.render.resolution_y = 720
        scene.render.use_persistent_data = True
        scene.cycles.samples = video_samples
        scene.cycles.adaptive_threshold = 0.04
        if hasattr(scene.render.image_settings, "media_type"):
            scene.render.image_settings.media_type = "VIDEO"
        scene.render.image_settings.file_format = "FFMPEG"
        scene.render.ffmpeg.format = "MPEG4"
        scene.render.ffmpeg.codec = "H264"
        scene.render.ffmpeg.constant_rate_factor = "HIGH"
        out_vid = next_render_path("videos", "fpv_failure_recovery", "mp4")
        scene.render.filepath = out_vid
        bpy.ops.render.render(animation=True)
        print(f"Rendered 3-motor failure recovery video -> {out_vid}")


def run_ghost_pid_scenario(samples=96):
    data = json.load(open(os.path.join(SCRIPT_DIR, "ghost_pid_data.json")))
    tuned = data["tracks"]["tuned"]
    osc = data["tracks"]["oscillating"]
    slug = data["tracks"]["sluggish"]
    fps = int(data.get("fps", 50))

    scene, mats, quad_root, prop_pivots, z_arm, drone_center, fpv_cam, chase_cam = setup_base_scene(tuned, fps)

    mat_osc = make_hologram_mat("GhostOscillatingRed", (1.0, 0.16, 0.08), emission_strength=8.0, alpha=0.45)
    mat_slug = make_hologram_mat("GhostSluggishCyan", (0.06, 0.82, 1.0), emission_strength=7.5, alpha=0.42)
    build_ghost_drone("Ghost_Oscillating", mat_osc, osc, fps)
    build_ghost_drone("Ghost_Sluggish", mat_slug, slug, fps)

    # Side-quarter chase framing at frame 200 where all 3 tracks diverge clearly through the turn!
    shot_idx = min(len(tuned) - 1, 200)
    p_t = mathutils.Vector(tuned[shot_idx]["pos"])
    p_o = mathutils.Vector(osc[shot_idx]["pos"])
    p_s = mathutils.Vector(slug[shot_idx]["pos"])
    mid = (p_t + p_o + p_s) / 3.0
    span = max((p_t - mid).length, (p_o - mid).length, (p_s - mid).length, 0.35)

    aim = bpy.data.objects.new("GhostClusterAim", None)
    aim.location = mid
    base._link_obj(aim)

    dist = max(1.15, span * 2.4)
    bpy.ops.object.camera_add(location=(mid.x - dist * 0.72, mid.y - dist * 0.85, max(0.85, mid.z + dist * 0.36)))
    gcam = bpy.context.active_object
    gcam.name = "GhostCompareCam"
    gcam.data.lens = 34.0
    gcam.data.dof.use_dof = False
    tr = gcam.constraints.new(type="TRACK_TO")
    tr.target = aim
    tr.track_axis = "TRACK_NEGATIVE_Z"
    tr.up_axis = "UP_Y"

    scene.camera = gcam
    scene.frame_set(shot_idx + 1)
    base.configure_world_and_cycles(scene, samples=samples, motion_blur=True)

    out_blend = os.path.join(SCRIPT_DIR, "fpv_ghost_pid.blend")
    bpy.ops.wm.save_as_mainfile(filepath=out_blend)

    scene.render.image_settings.file_format = "PNG"
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "IMAGE"
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    out_still = next_render_path("images", "render_ghost_pid", "png")
    scene.render.filepath = out_still
    bpy.ops.render.render(write_still=True)
    print(f"Rendered Ghost PID Comparison still -> {out_still}")


def run_sim2real_scenario(samples=96):
    data = json.load(open(os.path.join(SCRIPT_DIR, "sim2real_replay_data.json")))
    real_tr = data["tracks"]["real"]
    sim_tr = data["tracks"]["sim"]
    fps = int(data.get("fps", 50))

    scene, mats, quad_root, prop_pivots, z_arm, drone_center, fpv_cam, chase_cam = setup_base_scene(real_tr, fps)
    mat_sim = make_hologram_mat("GhostSimTwinEmerald", (0.10, 1.0, 0.65), emission_strength=8.5, alpha=0.45)
    build_ghost_drone("Ghost_DigitalTwin", mat_sim, sim_tr, fps)

    shot_idx = min(len(real_tr) - 1, 275)
    p_r = mathutils.Vector(real_tr[shot_idx]["pos"])
    p_s = mathutils.Vector(sim_tr[shot_idx]["pos"])
    mid = (p_r + p_s) * 0.5
    span = max((p_r - mid).length, 0.35)

    aim = bpy.data.objects.new("Sim2RealAim", None)
    aim.location = mid
    base._link_obj(aim)

    dist = max(1.65, span * 2.6)
    bpy.ops.object.camera_add(location=(mid.x - dist * 0.75, mid.y - dist * 0.78, max(0.95, mid.z + dist * 0.25)))
    scam = bpy.context.active_object
    scam.name = "Sim2RealCam"
    scam.data.lens = 32.0
    tr = scam.constraints.new(type="TRACK_TO")
    tr.target = aim
    tr.track_axis = "TRACK_NEGATIVE_Z"
    tr.up_axis = "UP_Y"

    scene.camera = scam
    scene.frame_set(shot_idx + 1)
    base.configure_world_and_cycles(scene, samples=samples, motion_blur=True)

    out_blend = os.path.join(SCRIPT_DIR, "fpv_sim2real_replay.blend")
    bpy.ops.wm.save_as_mainfile(filepath=out_blend)

    scene.render.image_settings.file_format = "PNG"
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "IMAGE"
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    out_still = next_render_path("images", "render_sim2real_ghost", "png")
    scene.render.filepath = out_still
    bpy.ops.render.render(write_still=True)
    print(f"Rendered Sim-to-Real Ghost Replay still -> {out_still}")


def run_telemetry_frames(video_samples=20, video_step=2):
    """Renders synchronized ChaseCam (with 3D physics overlays) + FPV_Cam PNG sequences."""
    data = json.load(open(os.path.join(SCRIPT_DIR, "flight_sim_data.json")))
    frames = data["frames"]
    fps = int(data.get("fps", 50))

    scene, mats, quad_root, prop_pivots, z_arm, drone_center, fpv_cam, chase_cam = setup_base_scene(frames, fps)
    add_physics_overlays(quad_root, z_arm, frames, fps, show_overlays=True)
    animate_chase_cam(chase_cam, frames, dist=0.58, side=0.24, z_off=0.18)

    base.configure_world_and_cycles(scene, samples=video_samples, motion_blur=True)
    scene.render.use_persistent_data = True
    scene.cycles.adaptive_threshold = 0.045
    scene.render.image_settings.file_format = "PNG"
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "IMAGE"

    out_blend = os.path.join(SCRIPT_DIR, "fpv_telemetry_scene.blend")
    bpy.ops.wm.save_as_mainfile(filepath=out_blend)

    chase_dir = os.path.join(SCRIPT_DIR, "_telemetry_frames", "chase")
    fpv_dir = os.path.join(SCRIPT_DIR, "_telemetry_frames", "fpv")
    os.makedirs(chase_dir, exist_ok=True)
    os.makedirs(fpv_dir, exist_ok=True)

    # Render ChaseCam sequence (1280x720)
    scene.camera = chase_cam
    scene.frame_start = 1
    scene.frame_end = len(frames)
    scene.frame_step = video_step
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.cycles.samples = video_samples
    scene.render.filepath = os.path.join(chase_dir, "frame_")
    bpy.ops.render.render(animation=True)

    # Render synchronized onboard FPV_Cam PiP sequence (420x236, super fast!)
    scene.camera = fpv_cam
    scene.render.resolution_x = 420
    scene.render.resolution_y = 236
    scene.cycles.samples = max(14, video_samples - 4)
    scene.render.filepath = os.path.join(fpv_dir, "frame_")
    bpy.ops.render.render(animation=True)
    print(f"Rendered synchronized telemetry Chase & FPV sequences to {os.path.join(SCRIPT_DIR, '_telemetry_frames')}")


def run_autonomous_race_scenario(render_video=True, samples=96, video_samples=18, video_step=2):
    """Renders the Autonomous SE(3) Minimum-Snap Gate Race + 360-deg Acro Backflip + LZ-2 Landing."""
    data = json.load(open(os.path.join(SCRIPT_DIR, "autonomous_race_data.json")))
    frames = data["frames"]
    fps = int(data.get("fps", 50))

    scene, mats, quad_root, prop_pivots, z_arm, drone_center, fpv_cam, chase_cam = setup_base_scene(frames, fps)
    add_physics_overlays(quad_root, z_arm, frames, fps, show_overlays=True)
    animate_chase_cam(chase_cam, frames, dist=0.68, side=0.30, z_off=0.22)

    scene.camera = chase_cam
    base.configure_world_and_cycles(scene, samples=samples, motion_blur=True)

    out_blend = os.path.join(SCRIPT_DIR, "fpv_autonomous_race.blend")
    bpy.ops.wm.save_as_mainfile(filepath=out_blend)

    # Find exact inverted apex frame during the 360-degree Acro backflip for the 1080p hero still!
    flip_idx = min(range(len(frames)), key=lambda i: frames[i]["mat"][2][2])
    scene.frame_set(flip_idx + 1)
    scene.render.image_settings.file_format = "PNG"
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "IMAGE"
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.cycles.samples = samples
    out_still = next_render_path("images", "render_autonomous_powerloop", "png")
    scene.render.filepath = out_still
    bpy.ops.render.render(write_still=True)
    print(f"Rendered inverted 360 Acro flip hero still (frame {flip_idx + 1}) -> {out_still}")

    if render_video:
        scene.frame_start = 1
        scene.frame_end = len(frames)
        scene.frame_step = video_step
        scene.render.fps = max(1, fps // video_step)
        scene.render.resolution_x = 1280
        scene.render.resolution_y = 720
        scene.render.use_persistent_data = True
        scene.cycles.samples = video_samples
        scene.cycles.adaptive_threshold = 0.045
        if hasattr(scene.render.image_settings, "media_type"):
            scene.render.image_settings.media_type = "VIDEO"
        scene.render.image_settings.file_format = "FFMPEG"
        scene.render.ffmpeg.format = "MPEG4"
        scene.render.ffmpeg.codec = "H264"
        scene.render.ffmpeg.constant_rate_factor = "HIGH"
        out_vid = next_render_path("videos", "fpv_autonomous_race", "mp4")
        scene.render.filepath = out_vid
        bpy.ops.render.render(animation=True)
        print(f"Rendered autonomous gate race + flip video -> {out_vid}")


def run_autotune_scenario(samples=96):
    """Renders Before Auto-Tune (amber ghost) vs. After Auto-Tune (hero drone) comparison."""
    data = json.load(open(os.path.join(SCRIPT_DIR, "autotune_comparison_data.json")))
    after_tr = data["tracks"]["after"]
    before_tr = data["tracks"]["before"]
    fps = int(data.get("fps", 50))

    scene, mats, quad_root, prop_pivots, z_arm, drone_center, fpv_cam, chase_cam = setup_base_scene(after_tr, fps)
    mat_before = make_hologram_mat("GhostBeforeAutoTuneAmber", (1.0, 0.45, 0.06), emission_strength=8.5, alpha=0.45)
    build_ghost_drone("Ghost_BeforeAutoTune", mat_before, before_tr, fps)

    shot_idx = min(len(after_tr) - 1, 185)
    p_a = mathutils.Vector(after_tr[shot_idx]["pos"])
    p_b = mathutils.Vector(before_tr[shot_idx]["pos"])
    mid = (p_a + p_b) * 0.5
    span = max((p_a - mid).length, 0.35)

    aim = bpy.data.objects.new("AutoTuneAim", None)
    aim.location = mid
    base._link_obj(aim)

    dist = max(1.35, span * 2.5)
    bpy.ops.object.camera_add(location=(mid.x - dist * 0.72, mid.y - dist * 0.80, max(0.85, mid.z + dist * 0.32)))
    acam = bpy.context.active_object
    acam.name = "AutoTuneCompareCam"
    acam.data.lens = 34.0
    tr = acam.constraints.new(type="TRACK_TO")
    tr.target = aim
    tr.track_axis = "TRACK_NEGATIVE_Z"
    tr.up_axis = "UP_Y"

    scene.camera = acam
    scene.frame_set(shot_idx + 1)
    base.configure_world_and_cycles(scene, samples=samples, motion_blur=True)

    out_blend = os.path.join(SCRIPT_DIR, "fpv_autotune_comparison.blend")
    bpy.ops.wm.save_as_mainfile(filepath=out_blend)

    scene.render.image_settings.file_format = "PNG"
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "IMAGE"
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    out_still = next_render_path("images", "render_autotune_comparison", "png")
    scene.render.filepath = out_still
    bpy.ops.render.render(write_still=True)
    print(f"Rendered Before vs. After Auto-Tune comparison still -> {out_still}")


def _parse_str_arg(flag, default):
    if flag in sys.argv:
        i = sys.argv.index(flag)
        if i + 1 < len(sys.argv):
            return sys.argv[i + 1]
    return default


def _parse_int_arg(flag, default):
    if flag in sys.argv:
        i = sys.argv.index(flag)
        if i + 1 < len(sys.argv):
            return int(sys.argv[i + 1])
    return default


if __name__ == "__main__":
    scenario = _parse_str_arg("--scenario", "failure")
    samples = _parse_int_arg("--samples", 96)
    video_samples = _parse_int_arg("--video-samples", 22)
    video_step = _parse_int_arg("--video-step", 2)
    no_video = "--no-video" in sys.argv

    if scenario == "failure":
        run_failure_scenario(render_video=not no_video, samples=samples, video_samples=video_samples, video_step=video_step)
    elif scenario == "ghost_pid":
        run_ghost_pid_scenario(samples=samples)
    elif scenario == "sim2real":
        run_sim2real_scenario(samples=samples)
    elif scenario == "telemetry":
        run_telemetry_frames(video_samples=video_samples, video_step=video_step)
    elif scenario == "autonomous_race":
        run_autonomous_race_scenario(render_video=not no_video, samples=samples, video_samples=video_samples, video_step=video_step)
    elif scenario == "autotune":
        run_autotune_scenario(samples=samples)
    else:
        raise ValueError(f"Unknown scenario: {scenario}")
