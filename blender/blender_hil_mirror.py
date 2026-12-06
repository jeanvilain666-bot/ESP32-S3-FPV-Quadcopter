"""
Live ESP32-S3 Wi-Fi / Desktop HIL Attitude & Motor Mirror for Blender.

Receives 50 Hz UDP JSON telemetry packets on port 9877 (from either a physical
ESP32-S3 running `src/wifi_hil.cpp` or `tools/hil_bridge.py`) and mirrors the
drone's live pose, spinning propellers, and translucent thrust cones directly
onto `fpv_drone_sim.blend` in the Blender 3D Viewport.

Usage:
  1. Open d:/Drone/blender/fpv_drone_sim.blend in Blender.
  2. Run `python tools/hil_bridge.py` (or connect to ESP32-S3 SoftAP).
  3. Run this script in Blender's Scripting workspace (or install as an Add-on
     and click View3D -> Sidebar (N) -> FPV HIL -> Start Live HIL Mirror).
"""

bl_info = {
    "name": "ESP32-S3 Live HIL Mirror",
    "author": "DIY ESP32-S3 FPV Digital Twin",
    "version": (1, 0, 0),
    "blender": (4, 0, 0),
    "location": "View3D > Sidebar (N) > FPV HIL",
    "description": "Mirror real-time ESP32-S3 Wi-Fi or C++ HIL telemetry onto the 3D drone",
    "category": "Physics",
}

import json
import math
import socket
import time

import bpy
import mathutils

UDP_PORT = 9877


class FPV_OT_hil_mirror(bpy.types.Operator):
    bl_idname = "fpv.hil_mirror"
    bl_label = "Start Live HIL Mirror (UDP 9877)"
    bl_description = "Mirror live ESP32-S3 Wi-Fi or hil_bridge.py telemetry onto QuadRoot (ESC to stop)"

    _timer = None
    _sock = None
    _prop_angles = [0.0, 0.0, 0.0, 0.0]
    _last_t = 0.0

    def modal(self, context, event):
        if event.type == "ESC":
            self.cancel(context)
            return {"CANCELLED"}

        if event.type == "TIMER":
            now = time.perf_counter()
            dt = max(0.001, min(0.05, now - self._last_t))
            self._last_t = now

            latest = None
            while True:
                try:
                    data, _ = self._sock.recvfrom(4096)
                    latest = json.loads(data.decode("utf-8"))
                except BlockingIOError:
                    break
                except (OSError, json.JSONDecodeError):
                    break

            if latest is not None:
                self._apply_packet(latest, dt, context)

        return {"PASS_THROUGH"}

    def _apply_packet(self, pkt: dict, dt: float, context):
        root = bpy.data.objects.get("QuadRoot")
        if root is None:
            return

        if "pos" in pkt and len(pkt["pos"]) == 3:
            root.location = tuple(pkt["pos"])

        if "mat" in pkt and len(pkt["mat"]) == 9:
            m = pkt["mat"]
            mat3 = mathutils.Matrix((
                (m[0], m[1], m[2]),
                (m[3], m[4], m[5]),
                (m[6], m[7], m[8]),
            ))
            root.rotation_mode = "QUATERNION"
            root.rotation_quaternion = mat3.to_quaternion()
        elif "att" in pkt and len(pkt["att"]) == 3:
            r, p, y = [math.radians(a) for a in pkt["att"]]
            root.rotation_mode = "XYZ"
            root.rotation_euler = (r, -p, -y)

        motors = pkt.get("m", [0.0, 0.0, 0.0, 0.0])
        prop_names = ["M1_RR_Prop_Pivot", "M2_FR_Prop_Pivot", "M3_RL_Prop_Pivot", "M4_FL_Prop_Pivot"]
        cone_names = ["M1_RR_ThrustCone", "M2_FR_ThrustCone", "M3_RL_ThrustCone", "M4_FL_ThrustCone"]
        spin_dir = [1.0, -1.0, -1.0, 1.0]

        for i in range(4):
            u = float(motors[i]) if i < len(motors) else 0.0
            self._prop_angles[i] += spin_dir[i] * (5.0 + 95.0 * u) * dt
            prop = bpy.data.objects.get(prop_names[i])
            if prop is not None:
                prop.rotation_mode = "XYZ"
                prop.rotation_euler.z = self._prop_angles[i]
            cone = bpy.data.objects.get(cone_names[i])
            if cone is not None:
                cone.scale.z = max(0.02, u * 1.4)
                cone.hide_viewport = (u < 0.04)

        att = pkt.get("att", [0.0, 0.0, 0.0])
        fault = pkt.get("fault", -1)
        status = f"FAULT M{fault + 1} (3-MOTOR)" if fault >= 0 else ("ARMED" if pkt.get("armed") else "DISARMED")
        context.area.header_text_set(
            f"HIL LIVE [{status}] | R:{att[0]:+.1f} P:{att[1]:+.1f} Y:{att[2]:+.1f} | "
            f"VBAT:{pkt.get('vbat', 0.0):.2f}V | NOTCH:{pkt.get('notch_hz', 220.0):.0f}Hz | ESC=Stop"
        )

    def execute(self, context):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", UDP_PORT))
        self._sock.setblocking(False)
        self._last_t = time.perf_counter()

        wm = context.window_manager
        self._timer = wm.event_timer_add(1.0 / 60.0, window=context.window)
        wm.modal_handler_add(self)
        return {"RUNNING_MODAL"}

    def cancel(self, context):
        if self._timer is not None:
            context.window_manager.event_timer_remove(self._timer)
            self._timer = None
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        if context.area:
            context.area.header_text_set(None)


class FPV_PT_hil_panel(bpy.types.Panel):
    bl_label = "ESP32-S3 Live HIL"
    bl_idname = "FPV_PT_hil_panel"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "FPV HIL"

    def draw(self, context):
        layout = self.layout
        layout.label(text="UDP Port 9877 Telemetry Mirror")
        layout.operator("fpv.hil_mirror", icon="PLAY")


def register():
    bpy.utils.register_class(FPV_OT_hil_mirror)
    bpy.utils.register_class(FPV_PT_hil_panel)


def unregister():
    bpy.utils.unregister_class(FPV_PT_hil_panel)
    bpy.utils.unregister_class(FPV_OT_hil_mirror)


if __name__ == "__main__":
    try:
        unregister()
    except Exception:
        pass
    register()
    bpy.ops.fpv.hil_mirror()
