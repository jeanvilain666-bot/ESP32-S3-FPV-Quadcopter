"""
Interactive WASD FPV Flight Controller inside Blender (no addon install required,
OR install this single file as a Blender Add-on for a permanent N-panel button).

Option A (No install):
  1. Open d:/Manpads/blender/fpv_drone_sim.blend in Blender
  2. Switch to the Scripting workspace, open this file, and click Run Script

Option B (Optional 1-click Add-on):
  Edit -> Preferences -> Add-ons -> Install from Disk -> select this file.
  Then press 'N' in the 3D Viewport -> 'FPV Sim' tab -> 'Fly FPV (WASD)'.

Controls while flying:
  T           : Arm / Disarm (Turn drone ON/OFF on the ground)
  SPACE       : Throttle Up / Take Off / Climb
  C / SHIFT   : Descend / Land cleanly on the ground
  W / S       : Pitch Forward / Backward
  A / D       : Roll Left / Right
  Q / E       : Yaw Left / Right (Spin)
  F           : Toggle Angle / Acro mode
  B           : Toggle Auto-Brake (stops horizontal drift when you release WASD)
  X           : Panic Recover (instant self-level + hover brake!)
  V           : Toggle Realism (vibration, battery sag, wind, ground effect)
  G           : Cycle Wind (0 / 2.5 / 5.0 m/s)
  R           : Reset to helipad (Disarmed)
  ESC         : Stop flight
"""

bl_info = {
    "name": "DIY FPV Drone WASD Simulator",
    "author": "Manpads FPV Project",
    "version": (1, 0, 0),
    "blender": (4, 0, 0),
    "location": "View3D > Sidebar (N) > FPV Sim",
    "description": "Fly the 3.5-inch FPV drone live in Blender using C++ flight_core_sim.dll",
    "category": "Physics",
}

import ctypes
import math
import os
import sys
import time

import bpy
import mathutils

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
_TOOLS_DIR = os.path.normpath(os.path.join(_SCRIPT_DIR, "..", "tools"))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)
try:
    from gamepad_input import FpvGamepadReader
except ImportError:
    FpvGamepadReader = None

DLL_PATH = os.path.normpath(os.path.join(_SCRIPT_DIR, "..", "build", "Release", "flight_core_sim.dll"))
if not os.path.exists(DLL_PATH):
    DLL_PATH = os.path.normpath(os.path.join(_SCRIPT_DIR, "..", "build", "flight_core_sim.dll"))


class SimState(ctypes.Structure):
    _fields_ = [
        ("pos_b", ctypes.c_float * 3),
        ("vel_b", ctypes.c_float * 3),
        ("mat_b", ctypes.c_float * 9),
        ("att_deg", ctypes.c_float * 3),
        ("motors", ctypes.c_float * 4),
        ("armed", ctypes.c_int32),
        ("vbat_volts", ctypes.c_float),
        ("wind_mps", ctypes.c_float),
    ]


class FPV_OT_wasd_fly(bpy.types.Operator):
    bl_idname = "fpv.wasd_fly"
    bl_label = "Fly FPV Drone (WASD)"
    bl_description = "Fly the FPV drone live in the 3D Viewport with WASD keys (ESC to stop)"

    _timer = None
    _area = None
    _lib = None
    _handle = None
    _state = None
    _keys = set()
    _armed = False
    _target_alt = 0.0
    _angle_mode = True
    _brake_on = True
    _realism_on = True
    _wind_levels = [0.0, 2.5, 5.0]
    _wind_idx = 1
    _last_t = 0.0
    _smooth_pitch = 0.0
    _smooth_roll = 0.0
    _smooth_yaw = 0.0
    _prop_angles = [0.0, 0.0, 0.0, 0.0]
    _gamepad = None

    def _arm_cleanly(self):
        self._lib.sim_set_realism(
            self._handle,
            1 if self._realism_on else 0,
            self._wind_levels[self._wind_idx],
        )
        self._lib.sim_set_controls(self._handle, 0.0, 0.0, 0.0, 0.0, 0, 1 if self._angle_mode else 0)
        self._lib.sim_step(self._handle, 0.005)
        self._lib.sim_set_controls(self._handle, 0.0, 0.0, 0.0, 0.0, 1, 1 if self._angle_mode else 0)
        self._lib.sim_step(self._handle, 0.005)
        self._lib.sim_get_state(self._handle, ctypes.byref(self._state))

    def modal(self, context, event):
        if event.type == "ESC":
            self.cancel(context)
            return {"CANCELLED"}

        if event.type in {"W", "A", "S", "D", "Q", "E", "SPACE", "C", "LEFT_SHIFT", "RIGHT_SHIFT", "UP_ARROW", "DOWN_ARROW"}:
            if event.value == "PRESS":
                self._keys.add(event.type)
            elif event.value == "RELEASE":
                self._keys.discard(event.type)
            return {"RUNNING_MODAL"}

        if event.type == "T" and event.value == "PRESS":
            self._armed = not self._armed
            if self._armed:
                self._arm_cleanly()
                # Keep drone on ground at idle until user presses SPACE to take off
                if float(self._state.pos_b[2]) < 0.15:
                    self._target_alt = 0.0
            return {"RUNNING_MODAL"}

        if event.type == "F" and event.value == "PRESS":
            self._angle_mode = not self._angle_mode
            return {"RUNNING_MODAL"}

        if event.type == "B" and event.value == "PRESS":
            self._brake_on = not self._brake_on
            return {"RUNNING_MODAL"}

        if event.type == "X" and event.value == "PRESS":
            # Panic recover: instant self-level + hover brake
            self._angle_mode = True
            self._brake_on = True
            self._keys.clear()
            if self._armed:
                self._target_alt = max(1.5, float(self._state.pos_b[2]))
            return {"RUNNING_MODAL"}

        if event.type == "V" and event.value == "PRESS":
            self._realism_on = not self._realism_on
            self._lib.sim_set_realism(
                self._handle,
                1 if self._realism_on else 0,
                self._wind_levels[self._wind_idx],
            )
            return {"RUNNING_MODAL"}

        if event.type == "G" and event.value == "PRESS":
            self._wind_idx = (self._wind_idx + 1) % len(self._wind_levels)
            self._lib.sim_set_realism(
                self._handle,
                1 if self._realism_on else 0,
                self._wind_levels[self._wind_idx],
            )
            return {"RUNNING_MODAL"}

        if event.type == "M" and event.value == "PRESS":
            if hasattr(self._lib, "sim_inject_motor_failure"):
                self._lib.sim_inject_motor_failure(self._handle, 1)
            return {"RUNNING_MODAL"}

        if event.type == "U" and event.value == "PRESS":
            if hasattr(self._lib, "sim_start_autotune"):
                self._lib.sim_start_autotune(self._handle, ctypes.c_float(0.075))
            return {"RUNNING_MODAL"}

        if event.type == "R" and event.value == "PRESS":
            self._lib.sim_reset(self._handle)
            self._armed = False
            self._target_alt = 0.0
            self._lib.sim_set_realism(
                self._handle,
                1 if self._realism_on else 0,
                self._wind_levels[self._wind_idx],
            )
            self._lib.sim_get_state(self._handle, ctypes.byref(self._state))
            return {"RUNNING_MODAL"}

        if event.type == "TIMER":
            now = time.perf_counter()
            dt = min(0.05, max(0.005, now - self._last_t))
            self._last_t = now

            if self._gamepad is None and FpvGamepadReader is not None:
                self._gamepad = FpvGamepadReader()
            gp = self._gamepad.poll() if self._gamepad is not None else None

            if gp is not None and gp.connected:
                if gp.reset_trigger:
                    self._lib.sim_reset(self._handle)
                    self._armed = False
                if gp.fail_trigger and hasattr(self._lib, "sim_inject_motor_failure"):
                    self._lib.sim_inject_motor_failure(self._handle, 1)
                if gp.arm_switch and not self._armed:
                    self._arm_cleanly()
                self._armed = gp.arm_switch
                self._angle_mode = gp.angle_mode
                thr, roll, pitch, yaw = gp.throttle, gp.roll, gp.pitch, gp.yaw
            else:
                raw_pitch = (-0.50 if "W" in self._keys else 0.0) + (0.50 if "S" in self._keys else 0.0)
                raw_roll = (-0.50 if "A" in self._keys else 0.0) + (0.50 if "D" in self._keys else 0.0)
                raw_yaw = (-0.60 if "Q" in self._keys else 0.0) + (0.60 if "E" in self._keys else 0.0)
                climb_up = ("SPACE" in self._keys) or ("UP_ARROW" in self._keys)
                climb_dn = ("C" in self._keys) or ("LEFT_SHIFT" in self._keys) or ("RIGHT_SHIFT" in self._keys) or ("DOWN_ARROW" in self._keys)
                climb = (1.0 if climb_up else 0.0) + (-1.0 if climb_dn else 0.0)

                alt = float(self._state.pos_b[2])
                vz = float(self._state.vel_b[2])

                # Body-frame horizontal velocity braking when WASD keys are released
                if self._armed and self._angle_mode and self._brake_on and alt > 0.15:
                    m = self._state.mat_b
                    vx, vy = float(self._state.vel_b[0]), float(self._state.vel_b[1])
                    v_fwd = m[0] * vx + m[3] * vy + m[6] * vz
                    v_left = m[1] * vx + m[4] * vy + m[7] * vz
                    if raw_pitch == 0.0:
                        raw_pitch = max(-0.45, min(0.45, 0.14 * v_fwd))
                    if raw_roll == 0.0:
                        raw_roll = max(-0.45, min(0.45, 0.14 * v_left))

                # Smooth keyboard stick ramping so taps feel natural instead of twitchy
                alpha = min(1.0, dt * 10.0)
                self._smooth_pitch += alpha * (raw_pitch - self._smooth_pitch)
                self._smooth_roll += alpha * (raw_roll - self._smooth_roll)
                self._smooth_yaw += alpha * (raw_yaw - self._smooth_yaw)
                pitch, roll, yaw = self._smooth_pitch, self._smooth_roll, self._smooth_yaw

                if not self._armed:
                    thr = 0.0
                    roll = pitch = yaw = 0.0
                else:
                    self._target_alt = max(0.0, min(20.0, self._target_alt + climb * 2.5 * dt))
                    if self._target_alt <= 0.02:
                        # Landing / ground idle: stay below hover so ground effect doesn't float the drone
                        if alt < 0.08:
                            thr = 0.0  # Idle spin on the ground
                        else:
                            thr = max(0.02, min(0.24, 0.16 - 0.12 * vz))
                    else:
                        r_rad = math.radians(float(self._state.att_deg[0]))
                        p_rad = math.radians(float(self._state.att_deg[1]))
                        tilt_cos = max(0.45, math.cos(r_rad) * math.cos(p_rad))
                        hover_u = 0.385 / (tilt_cos ** 0.66)
                        thr = max(0.06, min(0.95, hover_u + 0.22 * (self._target_alt - alt) - 0.14 * vz))

            self._lib.sim_set_controls(
                self._handle,
                thr,
                roll,
                pitch,
                yaw,
                1 if self._armed else 0,
                1 if self._angle_mode else 0,
            )
            self._lib.sim_step(self._handle, dt)
            self._lib.sim_get_state(self._handle, ctypes.byref(self._state))

            quad = bpy.data.objects.get("QuadRoot")
            if quad:
                quad.location = (self._state.pos_b[0], self._state.pos_b[1], self._state.pos_b[2])
                m = self._state.mat_b
                rot_mat = mathutils.Matrix(
                    ((m[0], m[1], m[2]), (m[3], m[4], m[5]), (m[6], m[7], m[8]))
                )
                quad.rotation_mode = "QUATERNION"
                quad.rotation_quaternion = rot_mat.to_quaternion()

            prop_names = [
                ("M1_RR_Prop_Pivot", 1.0),
                ("M2_FR_Prop_Pivot", -1.0),
                ("M3_RL_Prop_Pivot", -1.0),
                ("M4_FL_Prop_Pivot", 1.0),
            ]
            for idx, (pname, sign) in enumerate(prop_names):
                piv = bpy.data.objects.get(pname)
                if piv:
                    m_val = float(self._state.motors[idx])
                    if m_val > 0.01:
                        self._prop_angles[idx] += sign * (8.0 + 75.0 * m_val) * dt
                        piv.rotation_euler = (0.0, 0.0, self._prop_angles[idx])

            if self._area:
                arm_label = "ARMED" if self._state.armed else "DISARMED (Press T to Turn ON)"
                brk_label = "BRAKE:ON" if self._brake_on else "BRAKE:OFF"
                self._area.header_text_set(
                    f"FPV WASD | {arm_label} | {'ANGLE' if self._angle_mode else 'ACRO'} | {brk_label} | "
                    f"Alt:{alt:.2f}m | Vbat:{self._state.vbat_volts:.2f}V | X=Recover | ESC=Stop"
                )

        return {"PASS_THROUGH"}

    def invoke(self, context, event):
        return self.execute(context)

    def execute(self, context):
        if not os.path.exists(DLL_PATH):
            self.report({"ERROR"}, f"Missing {DLL_PATH}")
            return {"CANCELLED"}

        self._lib = ctypes.CDLL(DLL_PATH)
        self._lib.sim_create.restype = ctypes.c_void_p
        self._lib.sim_destroy.argtypes = [ctypes.c_void_p]
        self._lib.sim_reset.argtypes = [ctypes.c_void_p]
        self._lib.sim_set_realism.argtypes = [ctypes.c_void_p, ctypes.c_int32, ctypes.c_float]
        self._lib.sim_set_controls.argtypes = [
            ctypes.c_void_p,
            ctypes.c_float,
            ctypes.c_float,
            ctypes.c_float,
            ctypes.c_float,
            ctypes.c_int32,
            ctypes.c_int32,
        ]
        self._lib.sim_step.argtypes = [ctypes.c_void_p, ctypes.c_float]
        self._lib.sim_get_state.argtypes = [ctypes.c_void_p, ctypes.POINTER(SimState)]

        # Clear baked animation on QuadRoot and props so live flight owns transforms
        for obj_name in (
            "QuadRoot",
            "M1_RR_Prop_Pivot",
            "M2_FR_Prop_Pivot",
            "M3_RL_Prop_Pivot",
            "M4_FL_Prop_Pivot",
        ):
            obj = bpy.data.objects.get(obj_name)
            if obj and obj.animation_data:
                obj.animation_data_clear()

        self._handle = self._lib.sim_create()
        self._state = SimState()
        self._keys.clear()
        self._armed = False
        self._target_alt = 0.0
        self._last_t = time.perf_counter()
        self._lib.sim_set_realism(
            self._handle,
            1 if self._realism_on else 0,
            self._wind_levels[self._wind_idx],
        )
        self._lib.sim_get_state(self._handle, ctypes.byref(self._state))

        self._area = context.area
        fpv_cam = bpy.data.objects.get("FPV_Cam")
        if fpv_cam:
            context.scene.camera = fpv_cam
            for area in context.screen.areas:
                if area.type == "VIEW_3D":
                    area.spaces[0].region_3d.view_perspective = "CAMERA"
                    if self._area is None:
                        self._area = area

        wm = context.window_manager
        self._timer = wm.event_timer_add(0.02, window=context.window)
        wm.modal_handler_add(self)
        return {"RUNNING_MODAL"}

    def cancel(self, context):
        wm = context.window_manager
        if self._timer:
            wm.event_timer_remove(self._timer)
        if self._lib and self._handle:
            self._lib.sim_destroy(self._handle)
            self._handle = None
        if self._area:
            self._area.header_text_set(None)


class FPV_PT_sim_panel(bpy.types.Panel):
    bl_label = "FPV Drone Simulator"
    bl_idname = "FPV_PT_sim_panel"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "FPV Sim"

    def draw(self, context):
        layout = self.layout
        layout.operator("fpv.wasd_fly", icon="PLAY")
        col = layout.column(align=True)
        col.label(text="T: Arm/Turn ON | Space: Takeoff/Up")
        col.label(text="C / Shift: Descend & Land")
        col.label(text="W/S: Pitch | A/D: Roll | Q/E: Yaw")
        col.label(text="X: Panic Recover | B: Auto-Brake")
        col.label(text="F: Angle/Acro | V: Realism | G: Wind")
        col.label(text="R: Reset on Pad | ESC: Stop")


CLASSES = (FPV_OT_wasd_fly, FPV_PT_sim_panel)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)


def unregister():
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)


if __name__ == "__main__":
    for cls in reversed(CLASSES):
        try:
            bpy.utils.unregister_class(cls)
        except Exception:
            pass
    register()
    for area in bpy.context.screen.areas:
        if area.type == "VIEW_3D":
            with bpy.context.temp_override(area=area):
                bpy.ops.fpv.wasd_fly("INVOKE_DEFAULT")
            break
