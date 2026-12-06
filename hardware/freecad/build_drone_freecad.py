"""
Parametric FreeCAD CAD generator for the 3.5-inch ESP32-S3 Freestyle FPV Quadcopter
(matching blender/build_fpv_drone_sim.py).

Units: millimeters (mm)
Coordinate frame:
  +X = Front (FPV camera)
  -X = Rear  (VTX lollipop + ELRS Immortal-T + Rear LED)
  +Y = Left  (M3_RL, M4_FL)
  -Y = Right (M1_RR, M2_FR)
  +Z = Up

Usage (headless):
  freecadcmd hardware/freecad/build_drone_freecad.py

Outputs:
  - hardware/freecad/Drone.FCStd  (full multi-group FreeCAD assembly)
  - hardware/freecad/Drone.step   (STEP AP214 solid CAD exchange file)
"""

try:
    import FreeCAD as App
    import Part
except ImportError:
    import os
    import sys
    _freecad_bin = os.environ.get("FREECAD_BIN", "")
    if _freecad_bin and os.path.isdir(_freecad_bin) and _freecad_bin not in sys.path:
        sys.path.insert(0, _freecad_bin)
    import FreeCAD as App
    import Part

# Note: FreeCADInit resets __main__ globals on first import, so import stdlib after FreeCAD
import math
import os
import sys


OUT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_FCSTD = os.path.join(OUT_DIR, "Drone.FCStd")
OUT_STEP = os.path.join(OUT_DIR, "Drone.step")


# ---------------------------------------------------------------------------
# Color Palette (used when GUI is active or stored for reference)
# ---------------------------------------------------------------------------
COLORS = {
    "carbon": (0.10, 0.11, 0.13),
    "red_alu": (0.78, 0.09, 0.09),
    "steel": (0.72, 0.74, 0.78),
    "gunmetal": (0.20, 0.22, 0.25),
    "gold": (0.85, 0.65, 0.18),
    "solder": (0.75, 0.77, 0.80),
    "copper": (0.82, 0.38, 0.14),
    "tpu": (0.92, 0.26, 0.04),
    "pcb_blue": (0.06, 0.22, 0.58),
    "pcb_black": (0.08, 0.09, 0.10),
    "cap_black": (0.10, 0.10, 0.12),
    "lipo_blue": (0.10, 0.30, 0.75),
    "strap": (0.14, 0.14, 0.16),
    "rubber": (0.12, 0.12, 0.13),
    "wire_red": (0.82, 0.10, 0.10),
    "wire_black": (0.09, 0.09, 0.10),
    "wire_dark": (0.22, 0.24, 0.28),
    "xt30_yellow": (0.95, 0.78, 0.08),
    "white_plastic": (0.90, 0.90, 0.90),
    "prop_green": (0.12, 0.75, 0.28),
    "lens_glass": (0.12, 0.32, 0.45),
    "led_green": (0.10, 0.95, 0.25),
    "led_cyan": (0.10, 0.85, 0.95),
    "led_rear": (0.95, 0.12, 0.08),
}


# ---------------------------------------------------------------------------
# CAD Geometry Helpers (millimeters)
# ---------------------------------------------------------------------------

def make_placement(loc=(0.0, 0.0, 0.0), rot_euler_rad=(0.0, 0.0, 0.0)):
    """Create FreeCAD Placement from position (mm) and XYZ intrinsic/extrinsic Euler angles (rad)."""
    rx, ry, rz = [math.degrees(a) for a in rot_euler_rad]
    # Blender default XYZ Euler applies X, then Y, then Z around fixed world axes:
    # q = qz * qy * qx
    qx = App.Rotation(App.Vector(1, 0, 0), rx)
    qy = App.Rotation(App.Vector(0, 1, 0), ry)
    qz = App.Rotation(App.Vector(0, 0, 1), rz)
    rot = qz.multiply(qy).multiply(qx)
    return App.Placement(App.Vector(*loc), rot)


def safe_fillet(shape, radius):
    """Apply edge fillet safely, returning the original shape if radius is too large."""
    if radius <= 0.0:
        return shape
    try:
        filleted = shape.makeFillet(radius, shape.Edges)
        if filleted.isValid() and filleted.Volume > 0:
            return filleted
    except Exception:
        pass
    return shape


def add_part(doc, group, name, shape, color_key="carbon", transparency=0):
    """Add a Part::Feature to the document and group, validating shape."""
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = shape
    obj.addProperty("App::PropertyString", "MaterialKey", "Drone", "Material key for GUI coloring").MaterialKey = color_key
    obj.addProperty("App::PropertyInteger", "TransparencyPct", "Drone", "Transparency percentage").TransparencyPct = transparency
    if group is not None:
        group.addObject(obj)
    if App.GuiUp and obj.ViewObject is not None:
        rgb = COLORS.get(color_key, (0.6, 0.6, 0.6))
        try:
            obj.ViewObject.ShapeColor = rgb
            obj.ViewObject.Transparency = transparency
        except Exception:
            pass
    return obj


def make_box(size, loc=(0.0, 0.0, 0.0), rot_euler=(0.0, 0.0, 0.0), fillet=0.0):
    """Centered box of (dx, dy, dz) mm, optionally filleted and placed."""
    dx, dy, dz = size
    shape = Part.makeBox(dx, dy, dz, App.Vector(-0.5 * dx, -0.5 * dy, -0.5 * dz))
    if fillet > 0.0:
        max_r = 0.40 * min(dx, dy, dz)
        shape = safe_fillet(shape, min(fillet, max_r))
    shape.Placement = make_placement(loc, rot_euler)
    return shape


def make_extruded_plate(pts_2d, thickness, loc=(0.0, 0.0, 0.0), rot_euler=(0.0, 0.0, 0.0),
                        fillet=0.0, holes=None):
    """Extrude closed 2D polygon centered in Z, optionally cut cylindrical holes (x, y, dia), then place."""
    vecs = [App.Vector(x, y, -0.5 * thickness) for x, y in pts_2d]
    vecs.append(vecs[0])
    wire = Part.makePolygon(vecs)
    face = Part.Face(wire)
    shape = face.extrude(App.Vector(0, 0, thickness))
    if holes:
        for hx, hy, hdia in holes:
            cyl = Part.makeCylinder(
                0.5 * hdia,
                thickness + 2.0,
                App.Vector(hx, hy, -0.5 * thickness - 1.0),
            )
            shape = shape.cut(cyl)
    if fillet > 0.0:
        shape = safe_fillet(shape, min(fillet, 0.35 * thickness))
    shape.Placement = make_placement(loc, rot_euler)
    return shape


def make_cyl(r_bot, r_top, depth, loc=(0.0, 0.0, 0.0), rot_euler=(0.0, 0.0, 0.0),
             sides=0, fillet=0.0):
    """Centered cylinder/frustum or N-sided prism (when sides >= 3) along Z."""
    z0 = -0.5 * depth
    if sides >= 3:
        pts_bot = []
        pts_top = []
        for i in range(sides):
            ang = 2.0 * math.pi * i / sides
            pts_bot.append(App.Vector(r_bot * math.cos(ang), r_bot * math.sin(ang), z0))
            pts_top.append(App.Vector(r_top * math.cos(ang), r_top * math.sin(ang), z0 + depth))
        pts_bot.append(pts_bot[0])
        pts_top.append(pts_top[0])
        w_bot = Part.makePolygon(pts_bot)
        w_top = Part.makePolygon(pts_top)
        shape = Part.makeLoft([w_bot, w_top], True, True)
    else:
        if abs(r_bot - r_top) < 1e-6:
            shape = Part.makeCylinder(r_bot, depth, App.Vector(0, 0, z0))
        else:
            shape = Part.makeCone(r_bot, r_top, depth, App.Vector(0, 0, z0))
    if fillet > 0.0:
        max_r = 0.30 * min(r_bot, r_top, depth)
        shape = safe_fillet(shape, min(fillet, max_r))
    shape.Placement = make_placement(loc, rot_euler)
    return shape


def make_hex_bolt(loc, rot_euler=(0.0, 0.0, 0.0), radius=1.8, head_h=1.4):
    """Hexagonal socket cap bolt head."""
    return make_cyl(radius, radius, head_h, loc=loc, rot_euler=rot_euler, sides=6, fillet=0.2)


def make_swept_wire(points, radius):
    """Sweep a circular cross-section along a smooth BSpline path through 3D points (mm)."""
    vecs = [App.Vector(*p) for p in points]
    curve = Part.BSplineCurve()
    curve.interpolate(vecs)
    edge = curve.toShape()
    path_wire = Part.Wire([edge])

    p0 = vecs[0]
    tangent = curve.tangent(curve.FirstParameter)[0]
    circle = Part.makeCircle(radius, p0, tangent)
    profile = Part.Wire([circle])

    pipe = path_wire.makePipeShell([profile], True, True)
    return pipe


# ---------------------------------------------------------------------------
# Sub-Assembly Builders
# ---------------------------------------------------------------------------

def build_1404_motor(doc, group, name, mx, my, z_mount):
    """Detailed 1404 brushless motor: gunmetal base, 12 copper coils, open CNC red bell, shaft, 4 bolts."""
    add_part(doc, group, f"{name}_Base",
             make_cyl(8.8, 8.4, 2.2, loc=(mx, my, z_mount + 1.1), fillet=0.2), "gunmetal")

    stator_r = 5.8
    coils = []
    for c_i in range(12):
        ang = c_i * (2.0 * math.pi / 12.0)
        cx = mx + stator_r * math.cos(ang)
        cy = my + stator_r * math.sin(ang)
        coils.append(make_cyl(1.6, 1.6, 4.6, loc=(cx, cy, z_mount + 4.5), fillet=0.2))
    add_part(doc, group, f"{name}_StatorCoils", Part.makeCompound(coils), "copper")

    add_part(doc, group, f"{name}_BellLowerRing",
             make_cyl(9.6, 9.7, 1.4, loc=(mx, my, z_mount + 3.1), fillet=0.2), "steel")
    add_part(doc, group, f"{name}_BellMidRing",
             make_cyl(9.7, 9.6, 3.6, loc=(mx, my, z_mount + 6.4), fillet=0.25), "red_alu")
    add_part(doc, group, f"{name}_BellTopSilver",
             make_cyl(9.4, 8.6, 1.0, loc=(mx, my, z_mount + 8.9), fillet=0.15), "steel")
    add_part(doc, group, f"{name}_BellCrown",
             make_cyl(8.2, 5.2, 1.4, loc=(mx, my, z_mount + 9.8), fillet=0.15), "red_alu")

    spokes = []
    for s_i in range(6):
        ang = s_i * (math.pi / 3.0)
        sx = mx + 5.8 * math.cos(ang)
        sy = my + 5.8 * math.sin(ang)
        spokes.append(make_box((5.6, 1.6, 0.9), loc=(sx, sy, z_mount + 10.2),
                               rot_euler=(0.0, 0.0, ang), fillet=0.12))
    add_part(doc, group, f"{name}_BellSpokes", Part.makeCompound(spokes), "red_alu")

    add_part(doc, group, f"{name}_Shaft",
             make_cyl(1.8, 1.8, 4.0, loc=(mx, my, z_mount + 11.2), fillet=0.1), "steel")

    bolts = []
    for b_i in range(4):
        ang = b_i * (math.pi / 2.0) + math.pi / 4.0
        bx = mx + 4.5 * math.cos(ang)
        by = my + 4.5 * math.sin(ang)
        bolts.append(make_hex_bolt((bx, by, z_mount - 3.8), radius=1.1, head_h=0.9))
    add_part(doc, group, f"{name}_MountBolts", Part.makeCompound(bolts), "steel")


def build_airfoil_propeller(doc, group, name, radius_mm, ccw, loc):
    """3.5-inch twisted-airfoil tri-blade polycarbonate propeller using lofted airfoil sections."""
    lx, ly, lz = loc
    add_part(doc, group, f"{name}_Hub",
             make_cyl(5.6, 5.0, 5.2, loc=(lx, ly, lz), fillet=0.35), "prop_green", transparency=20)
    add_part(doc, group, f"{name}_SpinnerNut",
             make_cyl(2.8, 1.8, 3.2, loc=(lx, ly, lz + 3.0), sides=6, fillet=0.2), "steel")

    pitch_sign = 1.0 if ccw else -1.0
    stations = [
        (0.11, 5.4, 2.2, 30.0, 0.0, 0.0),
        (0.24, 8.8, 1.6, 26.0, 0.8, 0.2),
        (0.42, 11.8, 1.3, 21.5, 1.4, 0.4),
        (0.62, 12.6, 1.1, 17.5, 1.2, 0.5),
        (0.80, 11.0, 0.9, 14.5, -0.4, 0.5),
        (0.93, 7.8, 0.7, 12.5, -2.2, 0.3),
        (1.00, 3.6, 0.5, 11.0, -3.4, 0.1),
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

    blades = []
    for b_idx in range(3):
        az = b_idx * (2.0 * math.pi / 3.0)
        ca, sa = math.cos(az), math.sin(az)
        wires = []
        for r_frac, chord, thick, p_deg, sweep_y, z_off in stations:
            r = radius_mm * r_frac
            ang = math.radians(p_deg) * pitch_sign
            cp, sp = math.cos(ang), math.sin(ang)
            pts = []
            for py, pz in profile_u:
                ly_p = py * chord * pitch_sign
                lz_p = pz * thick
                ry = ly_p * cp - lz_p * sp + sweep_y * pitch_sign
                rz = ly_p * sp + lz_p * cp + z_off
                wx = lx + r * ca - ry * sa
                wy = ly + r * sa + ry * ca
                wz = lz + rz
                pts.append(App.Vector(wx, wy, wz))
            bs = Part.BSplineCurve()
            bs.interpolate(pts, PeriodicFlag=True)
            wires.append(Part.Wire([bs.toShape()]))

        blade_solid = Part.makeLoft(wires, True, False)
        blades.append(blade_solid)

    add_part(doc, group, f"{name}_Blades", Part.makeCompound(blades), "prop_green", transparency=20)


def build_drone_assembly():
    doc = App.newDocument("Drone")

    grp_frame = doc.addObject("App::DocumentObjectGroup", "01_Frame")
    grp_elec = doc.addObject("App::DocumentObjectGroup", "02_Electronics_Stack")
    grp_cam = doc.addObject("App::DocumentObjectGroup", "03_FPV_Camera_And_Antennas")
    grp_power = doc.addObject("App::DocumentObjectGroup", "04_Power_LiPo_4S")
    grp_prop = doc.addObject("App::DocumentObjectGroup", "05_Propulsion_1404_And_Props")

    z_arm = 10.0
    z_top = 34.5

    standoff_coords = [
        (36.0, 14.0), (36.0, -14.0),
        (-4.0, 15.0), (-4.0, -15.0),
        (-42.0, 13.0), (-42.0, -13.0),
    ]
    stack_coords = [(-10.0, -10.0), (-10.0, 10.0), (10.0, -10.0), (10.0, 10.0)]

    # ------------------------------------------------------------------
    # 01_Frame: CNC Carbon Plates, Arms, Standoffs, TPU Skids, Zip-Ties
    # ------------------------------------------------------------------
    bottom_pts = [
        (52.0, 14.0), (44.0, 22.0), (18.0, 22.0), (12.0, 17.0),
        (-12.0, 17.0), (-18.0, 22.0), (-44.0, 21.0), (-52.0, 13.0),
        (-52.0, -13.0), (-44.0, -21.0), (-18.0, -22.0), (-12.0, -17.0),
        (12.0, -17.0), (18.0, -22.0), (44.0, -22.0), (52.0, -14.0),
    ]
    bottom_holes = [(sx, sy, 2.2) for sx, sy in standoff_coords] + [(sx, sy, 3.2) for sx, sy in stack_coords]
    add_part(doc, grp_frame, "BottomPlate",
             make_extruded_plate(bottom_pts, 2.8, loc=(0.0, 0.0, z_arm), fillet=0.4, holes=bottom_holes),
             "carbon")

    brace_shape = make_box((36.0, 30.0, 2.0), loc=(0.0, 0.0, z_arm - 2.2), fillet=0.3)
    for sx, sy in stack_coords:
        brace_shape = brace_shape.cut(Part.makeCylinder(1.6, 5.0, App.Vector(sx, sy, z_arm - 4.5)))
    add_part(doc, grp_frame, "CenterBracePlate", brace_shape, "carbon")

    top_pts = [
        (44.0, 13.0), (36.0, 19.0), (-42.0, 19.0), (-52.0, 12.0),
        (-52.0, -12.0), (-42.0, -19.0), (36.0, -19.0), (44.0, -13.0),
    ]
    # TopPlate is offset -3mm in X, so standoff holes shift +3mm in plate local X
    top_holes = [(sx + 3.0, sy, 2.2) for sx, sy in standoff_coords]
    top_plate_shape = make_extruded_plate(top_pts, 2.0, loc=(-3.0, 0.0, z_top), fillet=0.35, holes=top_holes)
    # Battery strap cutout slots on top plate
    for slot_y in (-13.5, 13.5):
        slot = make_box((16.0, 2.4, 4.0), loc=(-6.0, slot_y, z_top), fillet=0.4)
        top_plate_shape = top_plate_shape.cut(slot)
    add_part(doc, grp_frame, "TopPlate", top_plate_shape, "carbon")

    add_part(doc, grp_frame, "BatteryGripPad",
             make_box((62.0, 26.0, 1.6), loc=(-6.0, 0.0, z_top + 1.6), fillet=0.4), "rubber")

    # 6 Anodized Red Aluminum Standoffs + Collars + Hex Bolts
    for idx, (sx, sy) in enumerate(standoff_coords, start=1):
        add_part(doc, grp_frame, f"Standoff_{idx}",
                 make_cyl(2.4, 2.4, 22.5, loc=(sx, sy, 0.5 * (z_arm + z_top)), sides=8, fillet=0.25), "red_alu")
        add_part(doc, grp_frame, f"StandoffCollar_{idx}",
                 make_cyl(2.8, 2.8, 2.2, loc=(sx, sy, z_top - 2.4), fillet=0.2), "red_alu")
        add_part(doc, grp_frame, f"BoltTop_{idx}",
                 make_hex_bolt((sx, sy, z_top + 1.4)), "steel")
        add_part(doc, grp_frame, f"BoltBot_{idx}",
                 make_hex_bolt((sx, sy, z_arm - 2.0)), "steel")

    # 4 Tapered CNC Carbon Arms + TPU Skids + Zip-Ties
    k_arm = 58.5
    motors_spec = [
        ("M1_RR", -k_arm, -k_arm, True),
        ("M2_FR", +k_arm, -k_arm, False),
        ("M3_RL", -k_arm, +k_arm, False),
        ("M4_FL", +k_arm, +k_arm, True),
    ]
    arm_len = math.hypot(k_arm, k_arm)
    arm_pts = [
        (10.0, 7.2), (arm_len - 10.0, 5.2),
        (arm_len - 2.0, 10.2), (arm_len + 8.0, 8.5),
        (arm_len + 11.0, 3.8), (arm_len + 11.0, -3.8),
        (arm_len + 8.0, -8.5), (arm_len - 2.0, -10.2),
        (arm_len - 10.0, -5.2), (10.0, -7.2),
    ]
    # Motor holes in local arm frame (motor sits at X = arm_len, Y = 0)
    arm_motor_holes = [(arm_len, 0.0, 4.0)]
    for b_i in range(4):
        ang_b = b_i * (math.pi / 2.0) + math.pi / 4.0
        arm_motor_holes.append((arm_len + 4.5 * math.cos(ang_b), 4.5 * math.sin(ang_b), 2.1))

    for m_name, mx, my, _ in motors_spec:
        ang = math.atan2(my, mx)
        add_part(doc, grp_frame, f"Arm_{m_name}",
                 make_extruded_plate(arm_pts, 3.6, loc=(0.0, 0.0, z_arm), rot_euler=(0.0, 0.0, ang),
                                     fillet=0.4, holes=arm_motor_holes),
                 "carbon")

        ux, uy = mx / arm_len, my / arm_len
        add_part(doc, grp_frame, f"Skid_{m_name}",
                 make_cyl(9.2, 10.6, 8.2, loc=(mx + ux * 1.5, my + uy * 1.5, 4.1), fillet=1.0),
                 "tpu")

        for zf in (0.42, 0.68):
            zx, zy = mx * zf, my * zf
            add_part(doc, grp_frame, f"ZipTie_{m_name}_{int(zf*100)}",
                     make_box((2.6, 13.2, 6.2), loc=(zx, zy, z_arm + 0.6),
                              rot_euler=(0.0, 0.0, ang), fillet=0.4),
                     "rubber")

    # ------------------------------------------------------------------
    # 02_Electronics_Stack: 4-in-1 ESC + ESP32-S3 FC + Wires + Rear LED
    # ------------------------------------------------------------------
    for idx, (sx, sy) in enumerate(stack_coords, start=1):
        add_part(doc, grp_elec, f"StackGrommet_{idx}",
                 make_cyl(2.2, 2.2, 16.0, loc=(sx, sy, z_arm + 9.5), fillet=0.2), "tpu")
        add_part(doc, grp_elec, f"StackNut_{idx}",
                 make_cyl(1.8, 1.8, 1.6, loc=(sx, sy, z_arm + 18.0), sides=6, fillet=0.15), "steel")

    z_esc = z_arm + 4.8
    esc_pcb = make_box((30.0, 30.0, 2.0), loc=(0.0, 0.0, z_esc), fillet=0.3)
    for sx, sy in stack_coords:
        esc_pcb = esc_pcb.cut(Part.makeCylinder(1.6, 4.0, App.Vector(sx, sy, z_esc - 2.0)))
    add_part(doc, grp_elec, "ESC_4in1_PCB", esc_pcb, "pcb_black")

    fets = []
    pads = []
    for cx in (-1, 1):
        for cy in (-1, 1):
            for k in (-1, 0, 1):
                fets.append(make_box((3.0, 2.6, 0.9),
                                     loc=(cx * 9.5 + k * 0.6, cy * 9.5 + k * 2.8, z_esc + 1.3),
                                     fillet=0.12))
            pads.append(make_box((3.2, 5.5, 0.7),
                                 loc=(cx * 13.2, cy * 10.5, z_esc + 1.2), fillet=0.15))
    add_part(doc, grp_elec, "ESC_MOSFETs", Part.makeCompound(fets), "gunmetal")
    add_part(doc, grp_elec, "ESC_SolderPads", Part.makeCompound(pads), "solder")

    # ESC Wires (3 phases per motor)
    wire_colors = ["wire_black", "wire_red", "wire_dark"]
    for m_name, mx, my, _ in motors_spec:
        sx = 13.0 if mx > 0 else -13.0
        sy = 10.0 if my > 0 else -10.0
        ang = math.atan2(my, mx)
        px, py = -math.sin(ang), math.cos(ang)
        for w_i, offset in enumerate((-2.4, 0.0, 2.4)):
            pts = [
                (sx + px * offset * 0.6, sy + py * offset * 0.6, z_esc + 1.6),
                (mx * 0.40 + px * offset, my * 0.40 + py * offset, z_arm + 2.8),
                (mx * 0.72 + px * offset, my * 0.72 + py * offset, z_arm + 2.8),
                (mx * 0.88 + px * offset * 0.5, my * 0.88 + py * offset * 0.5, z_arm + 2.2),
            ]
            add_part(doc, grp_elec, f"MotorWire_{m_name}_{w_i}",
                     make_swept_wire(pts, 0.85), wire_colors[w_i])

    add_part(doc, grp_elec, "ESC_CapBody",
             make_cyl(4.2, 4.2, 12.5, loc=(-26.0, 0.0, z_esc + 2.5),
                      rot_euler=(0.0, math.pi / 2.0, 0.0), fillet=0.5),
             "cap_black")
    add_part(doc, grp_elec, "ESC_CapTop",
             make_cyl(3.8, 3.8, 0.8, loc=(-32.4, 0.0, z_esc + 2.5),
                      rot_euler=(0.0, math.pi / 2.0, 0.0), fillet=0.1),
             "steel")
    add_part(doc, grp_elec, "ESC_CapGoldStripe",
             make_box((10.5, 1.4, 1.2), loc=(-26.0, 3.9, z_esc + 2.5), fillet=0.1),
             "gold")

    # ESP32-S3 Flight Controller Stack Top Board
    z_fc = z_arm + 12.2
    fc_pcb = make_box((38.0, 26.0, 1.8), loc=(2.0, 0.0, z_fc), fillet=0.25)
    for sx, sy in stack_coords:
        fc_pcb = fc_pcb.cut(Part.makeCylinder(1.6, 4.0, App.Vector(sx, sy, z_fc - 2.0)))
    add_part(doc, grp_elec, "FC_ESP32S3_PCB", fc_pcb, "pcb_blue")
    add_part(doc, grp_elec, "ESP32_RF_Can",
             make_box((16.0, 14.0, 2.6), loc=(-6.0, 0.0, z_fc + 2.0), fillet=0.35), "steel")
    add_part(doc, grp_elec, "IMU_ICM42688",
             make_box((4.2, 4.2, 1.0), loc=(9.0, 0.0, z_fc + 1.3), fillet=0.15), "gunmetal")
    add_part(doc, grp_elec, "FC_USB_C",
             make_box((7.6, 9.0, 3.2), loc=(4.0, 11.5, z_fc + 2.2), fillet=0.5), "steel")
    for idx, hy in enumerate((-10.5, 10.5), start=1):
        add_part(doc, grp_elec, f"FC_HeaderGold_{idx}",
                 make_box((24.0, 1.8, 0.5), loc=(-2.0, hy, z_fc + 1.1), fillet=0.1), "gold")
    add_part(doc, grp_elec, "LED_FC_Power",
             make_box((1.8, 1.2, 0.9), loc=(15.0, 6.0, z_fc + 1.3), fillet=0.1), "led_green")
    add_part(doc, grp_elec, "LED_FC_Status",
             make_box((1.8, 1.2, 0.9), loc=(15.0, -6.0, z_fc + 1.3), fillet=0.1), "led_cyan")

    # Rear LED Bar
    add_part(doc, grp_elec, "RearLED_Bar",
             make_box((3.0, 22.0, 3.2), loc=(-52.0, 0.0, z_arm + 6.5), fillet=0.3), "pcb_black")
    rear_leds = [
        make_box((1.2, 3.2, 2.2), loc=(-53.6, ly, z_arm + 6.5), fillet=0.1)
        for ly in (-7.5, -2.5, 2.5, 7.5)
    ]
    add_part(doc, grp_elec, "RearLED_Diodes", Part.makeCompound(rear_leds), "led_rear")

    # ------------------------------------------------------------------
    # 03_FPV_Camera_And_Antennas: Cage, Caddx Ratel 2 (20 deg), VTX, ELRS
    # ------------------------------------------------------------------
    cam_plate = [(26.0, -11.0), (49.0, -10.0), (52.0, 6.0), (42.0, 12.0), (26.0, 12.0)]
    for side_name, sy in (("R", -12.5), ("L", 12.5)):
        add_part(doc, grp_cam, f"CamSidePlate_{side_name}",
                 make_extruded_plate(cam_plate, 1.8, loc=(0.0, sy, 0.5 * (z_arm + z_top)),
                                     rot_euler=(math.pi / 2.0, 0.0, 0.0), fillet=0.25),
                 "carbon")
    add_part(doc, grp_cam, "CamMount_TPU_Top",
             make_box((18.0, 28.0, 4.2), loc=(43.0, 0.0, z_top - 1.0), fillet=1.0), "tpu")
    add_part(doc, grp_cam, "CamMount_TPU_Bot",
             make_box((16.0, 28.0, 4.0), loc=(45.0, 0.0, z_arm + 1.5), fillet=1.0), "tpu")

    # Camera housing & lens barrel pitched up 20 degrees around pivot (41.0, 0.0, z_arm + 13.0)
    cam_pivot = make_placement((41.0, 0.0, z_arm + 13.0), (0.0, -math.radians(20.0), 0.0))

    def cam_place(local_shape):
        local_shape.Placement = cam_pivot.multiply(local_shape.Placement)
        return local_shape

    add_part(doc, grp_cam, "CamHousing",
             cam_place(make_box((16.0, 19.0, 19.0), fillet=1.2)), "gunmetal")
    add_part(doc, grp_cam, "CamLensBase",
             cam_place(make_cyl(7.6, 7.4, 5.5, loc=(10.2, 0.0, 0.0),
                                rot_euler=(0.0, math.pi / 2.0, 0.0), fillet=0.3)),
             "gunmetal")
    add_part(doc, grp_cam, "CamLensRedRing",
             cam_place(make_cyl(7.7, 7.7, 1.4, loc=(13.2, 0.0, 0.0),
                                rot_euler=(0.0, math.pi / 2.0, 0.0), fillet=0.2)),
             "red_alu")
    add_part(doc, grp_cam, "CamLensBarrel",
             cam_place(make_cyl(7.3, 7.0, 5.0, loc=(16.0, 0.0, 0.0),
                                rot_euler=(0.0, math.pi / 2.0, 0.0), fillet=0.3)),
             "rubber")
    lens_sphere = Part.makeSphere(6.2)
    mat_scale = App.Matrix()
    mat_scale.scale(0.38, 1.0, 1.0)
    lens_glass = lens_sphere.transformGeometry(mat_scale)
    lens_glass.Placement = make_placement((18.2, 0.0, 0.0))
    add_part(doc, grp_cam, "CamLensGlass", cam_place(lens_glass), "lens_glass", transparency=35)

    # Rear VTX Lollipop + ELRS Immortal-T Dipole
    add_part(doc, grp_cam, "RearAntennaMount_TPU",
             make_box((14.0, 26.0, 18.0), loc=(-48.0, 0.0, z_arm + 16.0), fillet=1.5), "tpu")
    add_part(doc, grp_cam, "VTX_SMA_Nut",
             make_cyl(4.0, 4.0, 5.5, loc=(-49.0, 6.0, z_top + 2.0),
                      rot_euler=(0.0, -0.36, 0.0), sides=6, fillet=0.25), "gold")
    add_part(doc, grp_cam, "VTX_CoaxStem",
             make_cyl(1.8, 1.8, 36.0, loc=(-56.0, 6.0, z_top + 19.0),
                      rot_euler=(0.0, -0.36, 0.0), fillet=0.2), "rubber")
    add_part(doc, grp_cam, "VTX_LollipopHead",
             make_cyl(6.8, 6.2, 11.5, loc=(-63.0, 6.0, z_top + 38.0),
                      rot_euler=(0.0, -0.36, 0.0), fillet=1.6), "tpu")
    add_part(doc, grp_cam, "VTX_LollipopRing",
             make_cyl(7.3, 7.3, 2.2, loc=(-62.5, 6.0, z_top + 36.0),
                      rot_euler=(0.0, -0.36, 0.0), fillet=0.3), "gunmetal")

    add_part(doc, grp_cam, "ELRS_Stem",
             make_cyl(1.2, 1.2, 16.0, loc=(-55.0, -6.0, z_arm + 15.0),
                      rot_euler=(0.0, math.pi / 2.0, 0.0), fillet=0.1), "rubber")
    add_part(doc, grp_cam, "ELRS_Dipole",
             make_cyl(1.6, 1.6, 64.0, loc=(-63.0, -6.0, z_arm + 15.0),
                      rot_euler=(math.pi / 2.0, 0.0, 0.0), fillet=0.3), "rubber")
    add_part(doc, grp_cam, "ELRS_CenterBoot",
             make_cyl(2.6, 2.6, 9.0, loc=(-63.0, -6.0, z_arm + 15.0),
                      rot_euler=(math.pi / 2.0, 0.0, 0.0), fillet=0.4), "tpu")

    # ------------------------------------------------------------------
    # 04_Power_LiPo_4S: Top-Mounted 4S 850mAh LiPo + Strap + XT30 Leads
    # ------------------------------------------------------------------
    z_bat = z_top + 13.5
    add_part(doc, grp_power, "LiPo_4S_850",
             make_box((64.0, 28.0, 21.5), loc=(-6.0, 0.0, z_bat), fillet=2.4), "lipo_blue")
    add_part(doc, grp_power, "LiPo_AccentBand",
             make_box((22.0, 28.4, 21.8), loc=(12.0, 0.0, z_bat), fillet=1.8), "gunmetal")
    add_part(doc, grp_power, "LiPo_OrangeStripe",
             make_box((6.0, 28.6, 22.0), loc=(19.0, 0.0, z_bat), fillet=1.0), "tpu")
    add_part(doc, grp_power, "BatteryStrap_Loop",
             make_box((15.5, 31.5, 26.5), loc=(-6.0, 0.0, z_bat - 1.8), fillet=1.8), "strap")
    add_part(doc, grp_power, "BatteryStrap_Buckle",
             make_box((17.0, 3.0, 8.5), loc=(-6.0, -16.5, z_bat + 4.0), fillet=0.5), "steel")

    add_part(doc, grp_power, "XT30_Plug",
             make_box((11.5, 5.6, 10.5), loc=(-42.0, -12.0, z_top + 7.0),
                      rot_euler=(0.0, 0.25, -0.35), fillet=0.6), "xt30_yellow")
    add_part(doc, grp_power, "BalancePlug_JST",
             make_box((12.0, 6.0, 5.0), loc=(-22.0, 15.0, z_bat - 2.0), fillet=0.4), "white_plastic")

    add_part(doc, grp_power, "BatLead_Red",
             make_swept_wire([(-36.0, -5.0, z_bat + 2.0), (-48.0, -14.0, z_bat - 2.0), (-44.0, -13.0, z_top + 8.0)], 1.7),
             "wire_red")
    add_part(doc, grp_power, "BatLead_Black",
             make_swept_wire([(-36.0, -9.0, z_bat - 2.0), (-50.0, -18.0, z_bat - 5.0), (-44.0, -11.0, z_top + 5.0)], 1.7),
             "wire_black")
    add_part(doc, grp_power, "EscPigtail_Red",
             make_swept_wire([(-14.0, -4.0, z_esc + 1.0), (-32.0, -10.0, z_esc + 5.0), (-40.0, -12.0, z_top + 5.0)], 1.6),
             "wire_red")
    add_part(doc, grp_power, "EscPigtail_Black",
             make_swept_wire([(-14.0, -8.0, z_esc + 1.0), (-33.0, -14.0, z_esc + 3.0), (-40.0, -11.0, z_top + 3.0)], 1.6),
             "wire_black")

    # ------------------------------------------------------------------
    # 05_Propulsion_1404_And_Props: 4x 1404 Motors + 3.5" Tri-Blade Props
    # ------------------------------------------------------------------
    for m_name, mx, my, is_ccw in motors_spec:
        build_1404_motor(doc, grp_prop, m_name, mx, my, z_arm + 1.8)
        build_airfoil_propeller(doc, grp_prop, f"{m_name}_Prop", 44.5, is_ccw, (mx, my, z_arm + 13.8))

    doc.recompute()

    # Validate every Part::Feature in the document
    part_objs = [o for o in doc.Objects if o.isDerivedFrom("Part::Feature")]
    invalid = [o.Name for o in part_objs if not o.Shape.isValid()]
    total_vol_cm3 = sum(o.Shape.Volume for o in part_objs) / 1000.0

    doc.saveAs(OUT_FCSTD)
    Part.export(part_objs, OUT_STEP)

    print(f"Generated {len(part_objs)} CAD solid parts across 5 sub-assemblies.")
    print(f"Invalid shapes: {len(invalid)} {invalid if invalid else ''}")
    print(f"Total solid volume: {total_vol_cm3:.2f} cm^3")
    print(f"Saved FreeCAD document: {OUT_FCSTD} ({os.path.getsize(OUT_FCSTD):,} bytes)")
    print(f"Saved STEP exchange:    {OUT_STEP} ({os.path.getsize(OUT_STEP):,} bytes)")


if __name__ == "__main__":
    build_drone_assembly()
