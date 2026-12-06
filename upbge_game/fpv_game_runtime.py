"""
UPBGE 0.50 Real-Time FPV Drone Simulator Runtime (`FpvDroneComponent`).

Drives the detailed 3.5" ESP32-S3 quadcopter inside UPBGE / blenderplayer.exe
directly from the compiled C++17 `flight_core_sim.dll` 6-DoF rigid-body & flight
control core, featuring:
  - Identical ESP32-S3 C++17 flight math (128-pt Dynamic FFT Notch, 4S LiPo sag,
    wind gusts, propwash, ground effect, CRSF safety, 3-motor fault recovery)
  - Real-time WASD keyboard + zero-dependency RadioMaster USB-HID / Xbox gamepad
  - Live synthesized 4-motor harmonic audio + M2 prop-snap + gate-pass chime (`aud`)
  - Live Betaflight-style Aerospace HUD (`gpu` + `blf`) with artificial horizon,
    4-motor thrust bars, dynamic notch Hz, and 3-gate race + LZ-2 lap timer
  - Camera switching (`ChaseCam`, `FPV_Cam`, `PadShowcaseCam`) & toggleable 3D
    motor thrust cones / ground-effect downwash ring
"""

from __future__ import annotations

from collections import OrderedDict
import ctypes
import math
import os
import sys
import time
import wave

import aud
try:
    import bge
except ImportError:
    bge = None
import blf
import gpu
from gpu_extras.batch import batch_for_shader
import mathutils
import numpy as np

GAME_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(GAME_DIR)
TOOLS_DIR = os.path.join(ROOT_DIR, "tools")
SFX_DIR = os.path.join(GAME_DIR, "sfx")

for p in (GAME_DIR, TOOLS_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

try:
    from gamepad_input import FpvGamepadReader
except ImportError:
    FpvGamepadReader = None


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


class SimTelemetryExt(ctypes.Structure):
    _fields_ = [
        ("raw_gyro_dps", ctypes.c_float * 3),
        ("filt_gyro_dps", ctypes.c_float * 3),
        ("pid_roll", ctypes.c_float * 4),
        ("pid_pitch", ctypes.c_float * 4),
        ("pid_yaw", ctypes.c_float * 4),
        ("dyn_notch_hz", ctypes.c_float),
        ("resonance_hz", ctypes.c_float),
        ("ground_effect", ctypes.c_float),
        ("fault_active", ctypes.c_int32),
        ("failed_motor", ctypes.c_int32),
        ("spectrum_bins", ctypes.c_float * 64),
    ]


def _resolve_dll() -> str:
    candidates = [
        os.path.join(GAME_DIR, "flight_core_sim.dll"),
        os.path.join(ROOT_DIR, "build", "Release", "flight_core_sim.dll"),
        os.path.join(ROOT_DIR, "build", "flight_core_sim.dll"),
    ]
    for c in candidates:
        if os.path.exists(c):
            return c
    raise FileNotFoundError(f"Could not find flight_core_sim.dll in {candidates}")


def _ensure_game_sfx():
    """Generates seamless loopable motor audio, prop-snap SFX, and gate chime WAVs."""
    os.makedirs(SFX_DIR, exist_ok=True)
    sr = 44100

    motor_wav = os.path.join(SFX_DIR, "motor_loop.wav")
    if not os.path.exists(motor_wav):
        # Seamless 1.0s loop at base 240 Hz BPF (exact integer cycles for click-free loop!)
        n = sr
        t = np.arange(n, dtype=np.float64) / sr
        f0 = 240.0
        sig = (
            0.48 * np.sin(2.0 * math.pi * f0 * t)
            + 0.28 * np.sin(2.0 * math.pi * (2.0 * f0) * t + 0.4)
            + 0.16 * np.sin(2.0 * math.pi * (3.0 * f0) * t + 1.1)
            + 0.10 * np.sin(2.0 * math.pi * (f0 * 7.0 / 3.0) * t)
            + 0.08 * np.sin(2.0 * math.pi * (f0 * 1.015) * t)
        )
        rng = np.random.default_rng(7)
        noise = rng.standard_normal(n) * 0.10
        sig = np.tanh((sig + noise) * 1.1) * 0.72
        pcm = (sig * 32767.0).astype(np.int16)
        with wave.open(motor_wav, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(sr)
            wf.writeframes(pcm.tobytes())

    snap_wav = os.path.join(SFX_DIR, "prop_snap.wav")
    if not os.path.exists(snap_wav):
        n = int(0.42 * sr)
        t = np.arange(n, dtype=np.float64) / sr
        rng = np.random.default_rng(99)
        crack = rng.standard_normal(n) * np.exp(-t / 0.015) * 0.95
        whip_hz = 1600.0 * np.exp(-t / 0.16) + 260.0
        whip = np.sin(np.cumsum(2.0 * math.pi * whip_hz / sr)) * np.exp(-t / 0.13) * 0.50
        pcm = (np.tanh((crack + whip) * 1.2) * 0.85 * 32767.0).astype(np.int16)
        with wave.open(snap_wav, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(sr)
            wf.writeframes(pcm.tobytes())

    chime_wav = os.path.join(SFX_DIR, "gate_chime.wav")
    if not os.path.exists(chime_wav):
        n = int(0.28 * sr)
        t = np.arange(n, dtype=np.float64) / sr
        s = (
            np.sin(2.0 * math.pi * 880.0 * t) * np.exp(-t / 0.08)
            + 0.7 * np.sin(2.0 * math.pi * 1320.0 * t) * np.exp(-np.maximum(0.0, t - 0.06) / 0.10) * (t >= 0.06)
        )
        pcm = (np.clip(s * 0.55, -0.95, 0.95) * 32767.0).astype(np.int16)
        with wave.open(chime_wav, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(sr)
            wf.writeframes(pcm.tobytes())

    crash_wav = os.path.join(SFX_DIR, "crash_boom.wav")
    if not os.path.exists(crash_wav):
        n = int(1.15 * sr)
        t = np.arange(n, dtype=np.float64) / sr
        rng = np.random.default_rng(777)
        # Low impact thud + carbon-fiber crunch + 4-prop shatter + electrical ESC sizzle
        thud_hz = 115.0 * np.exp(-t / 0.08) + 34.0
        thud = np.sin(np.cumsum(2.0 * math.pi * thud_hz / sr)) * np.exp(-t / 0.14) * 0.95
        crunch = rng.standard_normal(n) * np.exp(-t / 0.065) * 0.85
        shatter = (
            rng.standard_normal(n)
            * np.exp(-np.maximum(0.0, t - 0.025) / 0.12)
            * (t >= 0.025)
            * (0.5 + 0.5 * np.sin(2.0 * math.pi * 620.0 * t))
            * 0.55
        )
        sizzle = rng.standard_normal(n) * np.exp(-np.maximum(0.0, t - 0.10) / 0.45) * (t >= 0.10) * 0.18
        sig = np.tanh((thud + crunch + shatter + sizzle) * 1.35) * 0.90
        pcm = (sig * 32767.0).astype(np.int16)
        with wave.open(crash_wav, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(sr)
            wf.writeframes(pcm.tobytes())

    return motor_wav, snap_wav, chime_wav, crash_wav


# Racing gate centers & pillar geometry in Blender world space (name, x, y, yaw_rad, width, height)
GATE_GEOM = [
    ("AIRGATE 01", 6.54, -2.17, math.radians(15.8), 3.3, 3.05),
    ("AIRGATE 02", 15.32, 0.97, math.radians(25.0), 3.3, 3.05),
    ("AIRGATE 03", 24.36, 4.82, math.radians(18.0), 3.3, 3.05),
]
GATE_TARGETS = [
    ("GATE 1", mathutils.Vector((6.54, -2.17, 1.80)), 2.2),
    ("GATE 2", mathutils.Vector((15.32, 0.97, 1.85)), 2.2),
    ("GATE 3", mathutils.Vector((24.36, 4.82, 1.80)), 2.2),
]
LZ2_POS = mathutils.Vector((31.17, 6.74, 0.0))


class FpvDroneSim:
    """Main UPBGE 0.50 FPV Drone Simulator controller attached to QuadRoot."""

    def __init__(self, owner):
        self.object = owner

    def start(self, args):
        self.wind_levels = [0.0, 2.5, 5.0, 8.0]
        self.wind_idx = 1
        self.show_overlays = bool(args.get("ShowOverlays", True))
        self.enable_audio = bool(args.get("EnableAudio", True))

        # 1) Load C++17 flight_core_sim.dll
        dll_path = _resolve_dll()
        self.lib = ctypes.CDLL(dll_path)
        self.lib.sim_create.restype = ctypes.c_void_p
        self.lib.sim_destroy.argtypes = [ctypes.c_void_p]
        self.lib.sim_reset.argtypes = [ctypes.c_void_p]
        self.lib.sim_set_realism.argtypes = [ctypes.c_void_p, ctypes.c_int32, ctypes.c_float]
        self.lib.sim_set_controls.argtypes = [
            ctypes.c_void_p, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_float, ctypes.c_int32, ctypes.c_int32,
        ]
        self.lib.sim_step.argtypes = [ctypes.c_void_p, ctypes.c_float]
        self.lib.sim_get_state.argtypes = [ctypes.c_void_p, ctypes.POINTER(SimState)]
        self.lib.sim_get_telemetry_ext.argtypes = [ctypes.c_void_p, ctypes.POINTER(SimTelemetryExt)]
        self.lib.sim_inject_motor_failure.argtypes = [ctypes.c_void_p, ctypes.c_int32]
        self.lib.sim_start_autotune.argtypes = [ctypes.c_void_p, ctypes.c_float]
        self.lib.sim_get_autotune_status.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        self.lib.sim_get_autotune_status.restype = ctypes.c_int32

        self.handle = self.lib.sim_create()
        self.lib.sim_set_realism(self.handle, 1, float(args.get("WindSpeed", 2.0)))
        self.state = SimState()
        self.ext = SimTelemetryExt()
        self.lib.sim_get_state(self.handle, ctypes.byref(self.state))

        # 2) Scene object references
        self.scene = bge.logic.getCurrentScene()
        objs = self.scene.objects
        self.prop_pivots = [
            objs.get("M1_RR_Prop_Pivot"),
            objs.get("M2_FR_Prop_Pivot"),
            objs.get("M3_RL_Prop_Pivot"),
            objs.get("M4_FL_Prop_Pivot"),
        ]
        self.thrust_cones = [
            objs.get("M1_RR_ThrustCone"),
            objs.get("M2_FR_ThrustCone"),
            objs.get("M3_RL_ThrustCone"),
            objs.get("M4_FL_ThrustCone"),
        ]
        self.fault_ring = objs.get("M2_FR_FaultRing")
        self.downwash_ring = objs.get("GroundDownwashRing")
        self.detached_prop = objs.get("M2_FR_DetachedProp_Pivot")

        # Pre-built crash destruction pool
        self.crash_debris_objs = [
            objs.get(n) for n in (
                "CrashDebris_Prop_0_Pivot", "CrashDebris_Prop_1_Pivot",
                "CrashDebris_Prop_2_Pivot", "CrashDebris_Prop_3_Pivot",
                "CrashDebris_LiPo", "CrashDebris_Arm_0", "CrashDebris_Arm_1",
                "CrashDebris_Cam", "CrashDebris_TopPlate",
            ) if objs.get(n) is not None
        ]
        self.crash_spark_objs = [objs.get(f"CrashSpark_{i}") for i in range(16) if objs.get(f"CrashSpark_{i}") is not None]
        self.crash_flash_obj = objs.get("CrashFlashSphere")
        self.crash_smoke_objs = [objs.get(f"CrashSmoke_{i}") for i in range(6) if objs.get(f"CrashSmoke_{i}") is not None]
        self.crash_debris_state = []
        self.crash_spark_state = []
        self.crash_smoke_state = []
        self.crashed = False
        self.crash_reason = ""
        self.crash_t = 0.0
        self.crash_pos = mathutils.Vector((0.0, 0.0, 0.0))
        self.crash_impact_speed = 0.0
        self.was_airborne = False
        self.prev_alt = 0.0
        self.prev_vel = mathutils.Vector((0.0, 0.0, 0.0))
        self.peak_speed = 0.0
        self.peak_alt = 0.0
        self.crash_rng = np.random.default_rng(2026)

        self.cameras = [
            ("CHASE CAM", objs.get("ChaseCam")),
            ("ONBOARD 12mm FPV", objs.get("FPV_Cam")),
            ("PAD / TRACK CAM", objs.get("PadShowcaseCam")),
        ]
        self.cam_idx = 0
        if self.cameras[0][1] is not None:
            self.scene.active_camera = self.cameras[0][1]
        self.chase_cam_pos = mathutils.Vector((-0.85, -0.55, 0.42))
        self.fwd_smooth = mathutils.Vector((1.0, 0.0, 0.0))

        # 3) Control & flight state
        self.gamepad = FpvGamepadReader() if FpvGamepadReader is not None else None
        self.armed = False
        self.angle_mode = True
        self.brake_on = True
        self.target_alt = 0.0
        self.acro_throttle = 0.36
        self.smooth_pitch = 0.0
        self.smooth_roll = 0.0
        self.smooth_yaw = 0.0
        self.prop_angles = [0.0, 0.0, 0.0, 0.0]
        self.m2_detached = False
        self.det_pos = mathutils.Vector((0.0, 0.0, -5.0))
        self.det_vel = mathutils.Vector((0.0, 0.0, 0.0))
        self.det_rot = mathutils.Euler((0.0, 0.0, 0.0))
        self.last_t = time.perf_counter()
        self.status_banner = "Press [T] to ARM, [SPACE] to Take Off, or plug in a RadioMaster / Xbox controller!"
        self.banner_until = time.perf_counter() + 8.0

        # Race course state
        self.next_gate_idx = 0
        self.race_start_t = None
        self.race_elapsed_s = 0.0
        self.best_run_s = None
        self.race_finished = False

        # 4) Audio setup (`aud`)
        self.aud_dev = None
        self.motor_handle = None
        self.snap_snd = None
        self.chime_snd = None
        self.crash_snd = None
        if self.enable_audio:
            try:
                motor_wav, snap_wav, chime_wav, crash_wav = _ensure_game_sfx()
                self.aud_dev = aud.Device()
                snd_motor = aud.Sound(motor_wav).cache()
                self.motor_handle = self.aud_dev.play(snd_motor)
                self.motor_handle.loop_count = -1
                self.motor_handle.volume = 0.0
                self.motor_handle.pitch = 0.6
                self.snap_snd = aud.Sound(snap_wav).cache()
                self.chime_snd = aud.Sound(chime_wav).cache()
                self.crash_snd = aud.Sound(crash_wav).cache()
            except Exception as exc:
                print("[UPBGE Audio Warn]", exc)

        # 5) Register live GPU/BLF HUD post-draw overlay
        self._shader = gpu.shader.from_builtin("UNIFORM_COLOR")
        if self._draw_hud not in self.scene.post_draw:
            self.scene.post_draw.append(self._draw_hud)

        self._hide_detached_prop(True)
        self._hide_crash_fx()
        self._smoke_mode = os.environ.get("UPBGE_SMOKE_TEST", "") == "1"
        self._crash_test_mode = os.environ.get("UPBGE_CRASH_TEST", "") == "1"
        self._smoke_ticks = 0
        self._active_keys_str = "IDLE"

    def _set_banner(self, text: str, duration: float = 3.5):
        self.status_banner = text
        self.banner_until = time.perf_counter() + duration

    def _hide_detached_prop(self, hide: bool):
        if self.detached_prop is not None:
            self.detached_prop.setVisible(not hide, True)
            if hide:
                self.detached_prop.worldPosition = (0.0, 0.0, -5.0)

    def _arm_cleanly(self):
        self.lib.sim_set_controls(self.handle, 0.0, 0.0, 0.0, 0.0, 0, 1 if self.angle_mode else 0)
        self.lib.sim_step(self.handle, 0.01)
        self.lib.sim_set_controls(self.handle, 0.0, 0.0, 0.0, 0.0, 1, 1 if self.angle_mode else 0)
        self.lib.sim_step(self.handle, 0.01)
        self.lib.sim_get_state(self.handle, ctypes.byref(self.state))

    def _trigger_m2_failure(self):
        if self.m2_detached:
            return
        self.lib.sim_inject_motor_failure(self.handle, 1)
        self.m2_detached = True
        if self.prop_pivots[1] is not None:
            self.prop_pivots[1].setVisible(False, True)
        # Spawn detached prop flying radially off M2_FR
        p = mathutils.Vector((self.state.pos_b[0], self.state.pos_b[1], self.state.pos_b[2]))
        v = mathutils.Vector((self.state.vel_b[0], self.state.vel_b[1], self.state.vel_b[2]))
        m = self.state.mat_b
        rmat = mathutils.Matrix(((m[0], m[1], m[2]), (m[3], m[4], m[5]), (m[6], m[7], m[8])))
        self.det_pos = p + rmat @ mathutils.Vector((0.0585, -0.0585, 0.026))
        self.det_vel = v + rmat @ mathutils.Vector((0.8, -1.4, 1.5))
        self.det_rot = mathutils.Euler((0.0, 0.0, 0.0))
        self._hide_detached_prop(False)
        if self.aud_dev is not None and self.snap_snd is not None:
            try:
                self.aud_dev.play(self.snap_snd)
            except Exception:
                pass
        self._set_banner("WARNING: M2 PROPELLER DETACHED! Engaging 3-Motor Relaxed-Hover Recovery!", 4.5)

    def _hide_crash_fx(self):
        for o in self.crash_debris_objs:
            o.setVisible(False, True)
            o.worldPosition = (0.0, 0.0, -12.0)
        for o in self.crash_spark_objs:
            o.setVisible(False, False)
            o.worldPosition = (0.0, 0.0, -12.0)
        if self.crash_flash_obj is not None:
            self.crash_flash_obj.setVisible(False, False)
            self.crash_flash_obj.worldPosition = (0.0, 0.0, -12.0)
        for o in self.crash_smoke_objs:
            o.setVisible(False, False)
            o.worldPosition = (0.0, 0.0, -12.0)

    def _check_crash(self, pos: mathutils.Vector, vel: mathutils.Vector, rmat: mathutils.Matrix):
        if not self.armed or self.crashed:
            return None
        if pos.z > 0.30:
            self.was_airborne = True

        # 1) Inverted slam or violent ground impact
        up_cos = float(rmat[2][2])
        spd = vel.length
        prev_spd = self.prev_vel.length
        if pos.z <= 0.065 and self.was_airborne:
            if up_cos < 0.35:
                return f"INVERTED GROUND SLAM ({max(spd, prev_spd):.1f} m/s)"
            if self.prev_vel.z < -3.6 or prev_spd > 5.4:
                return f"HARD GROUND IMPACT ({max(abs(self.prev_vel.z), prev_spd):.1f} m/s)"

        # 2) Racing Gate Arch & Pillar Collisions (exact rotated gate frames)
        for gname, gx, gy, gyaw, gw, gh in GATE_GEOM:
            dx = pos.x - gx
            dy = pos.y - gy
            ca, sa = math.cos(-gyaw), math.sin(-gyaw)
            lx = dx * ca - dy * sa   # Along gate thickness
            ly = dx * sa + dy * ca   # Across gate width
            if abs(lx) < 0.32 and pos.z < gh + 0.28:
                half_w = gw * 0.5
                # Left or right vertical pylon hit
                if (half_w - 0.24) <= abs(ly) <= (half_w + 0.32) and pos.z < gh:
                    return f"COLLISION: {gname} PYLON ({spd:.1f} m/s)"
                # Top arch crossbar hit
                if abs(ly) <= (half_w + 0.28) and (gh - 0.26) <= pos.z <= (gh + 0.28):
                    return f"COLLISION: {gname} TOP ARCH ({spd:.1f} m/s)"

        # 3) Airfield Hangar Building Collision (approx [-7..+7, +9.5..+21, 0..5.8])
        if -7.2 <= pos.x <= 7.2 and 9.2 <= pos.y <= 21.5 and pos.z < 5.8:
            return f"COLLISION: AIRFIELD HANGAR ({spd:.1f} m/s)"

        return None

    def _trigger_crash(self, reason: str, pos: mathutils.Vector, vel: mathutils.Vector):
        if self.crashed:
            return
        self.crashed = True
        self.armed = False
        self.state.armed = 0
        for i in range(4):
            self.state.motors[i] = 0.0
        self.crash_reason = reason
        self.crash_t = 0.0
        self.crash_pos = pos.copy()
        self.crash_impact_speed = max(vel.length, self.prev_vel.length)

        # Cut motor audio immediately and play carbon-crunch / prop-shatter SFX!
        if self.motor_handle is not None:
            self.motor_handle.volume = 0.0
        if self.aud_dev is not None and self.crash_snd is not None:
            try:
                self.aud_dev.play(self.crash_snd)
            except Exception:
                pass

        # Hide attached props, thrust cones, and downwash ring on the wrecked chassis
        for piv in self.prop_pivots:
            if piv is not None:
                piv.setVisible(False, True)
        for cone in self.thrust_cones:
            if cone is not None:
                cone.setVisible(False, False)
        if self.fault_ring is not None:
            self.fault_ring.setVisible(False, False)
        if self.downwash_ring is not None:
            self.downwash_ring.setVisible(False, False)
        self._hide_detached_prop(True)

        # Switch to ChaseCam so the player gets a dramatic view of the wreckage & explosion!
        if self.cameras[0][1] is not None:
            self.cam_idx = 0
            self.scene.active_camera = self.cameras[0][1]

        # Rest wrecked chassis slightly tilted on the ground/impact point
        wreck_z = max(0.025, pos.z)
        self.object.worldPosition = (pos.x, pos.y, wreck_z)
        self.wreck_vel = mathutils.Vector((vel.x * 0.25, vel.y * 0.25, max(0.6, abs(vel.z) * 0.25)))
        self.wreck_pos = mathutils.Vector((pos.x, pos.y, wreck_z))
        self.wreck_rot = mathutils.Euler((0.35, -0.45, float(self.crash_rng.uniform(-3.14, 3.14))))

        # Launch 9 flying hardware debris chunks (4 props, LiPo, 2 arms, camera, top plate)!
        self.crash_debris_state = []
        for idx, obj in enumerate(self.crash_debris_objs):
            ang = idx * (2.0 * math.pi / max(1, len(self.crash_debris_objs))) + float(self.crash_rng.uniform(-0.35, 0.35))
            spd_out = float(self.crash_rng.uniform(1.6, 4.4))
            dv = mathutils.Vector((
                vel.x * 0.35 + math.cos(ang) * spd_out,
                vel.y * 0.35 + math.sin(ang) * spd_out,
                float(self.crash_rng.uniform(1.8, 4.2)),
            ))
            dp = pos + mathutils.Vector((math.cos(ang) * 0.05, math.sin(ang) * 0.05, 0.04))
            drot = mathutils.Euler((0.0, 0.0, ang))
            dspin = mathutils.Vector((
                float(self.crash_rng.uniform(-18.0, 18.0)),
                float(self.crash_rng.uniform(-18.0, 18.0)),
                float(self.crash_rng.uniform(-28.0, 28.0)),
            ))
            obj.setVisible(True, True)
            obj.worldPosition = dp
            self.crash_debris_state.append([obj, dp, dv, drot, dspin])

        # Launch 16 bright glowing ESC/carbon impact sparks!
        self.crash_spark_state = []
        for obj in self.crash_spark_objs:
            ang = float(self.crash_rng.uniform(0.0, 2.0 * math.pi))
            spd_s = float(self.crash_rng.uniform(2.5, 7.2))
            sv = mathutils.Vector((
                vel.x * 0.2 + math.cos(ang) * spd_s,
                vel.y * 0.2 + math.sin(ang) * spd_s,
                float(self.crash_rng.uniform(1.4, 5.2)),
            ))
            sp = pos + mathutils.Vector((0.0, 0.0, 0.05))
            life = float(self.crash_rng.uniform(0.45, 1.05))
            obj.setVisible(True, False)
            obj.worldPosition = sp
            self.crash_spark_state.append([obj, sp, sv, life])

        # Flash sphere at impact origin
        if self.crash_flash_obj is not None:
            self.crash_flash_obj.setVisible(True, False)
            self.crash_flash_obj.worldPosition = pos + mathutils.Vector((0.0, 0.0, 0.04))
            self.crash_flash_obj.localScale = (0.3, 0.3, 0.3)

        # Initialize 6 continuously rising LiPo smoke puffs
        self.crash_smoke_state = []
        for idx, obj in enumerate(self.crash_smoke_objs):
            age = idx * 0.38
            obj.setVisible(True, False)
            self.crash_smoke_state.append([obj, age, float(self.crash_rng.uniform(-0.35, 0.35)), float(self.crash_rng.uniform(-0.35, 0.35))])

    def _step_crash_fx(self, dt: float):
        self.crash_t += dt

        # Tumble wrecked chassis onto ground and come to rest
        if self.wreck_pos.z > 0.025 or self.wreck_vel.length > 0.05:
            self.wreck_vel.z -= 9.81 * dt
            self.wreck_pos += self.wreck_vel * dt
            if self.wreck_pos.z < 0.025:
                self.wreck_pos.z = 0.025
                self.wreck_vel.z = -0.25 * self.wreck_vel.z if abs(self.wreck_vel.z) > 0.5 else 0.0
                self.wreck_vel.x *= 0.80
                self.wreck_vel.y *= 0.80
            else:
                self.wreck_rot.x += 5.5 * dt
                self.wreck_rot.y += 4.0 * dt
            self.object.worldPosition = self.wreck_pos
            self.object.worldOrientation = self.wreck_rot.to_matrix()

        # Step ballistic debris chunks (props, LiPo, carbon arms, camera)
        for item in self.crash_debris_state:
            obj, dp, dv, drot, dspin = item
            dv.z -= 9.81 * dt
            dp += dv * dt
            if dp.z < 0.015:
                dp.z = 0.015
                dv.z = -0.38 * dv.z if abs(dv.z) > 0.45 else 0.0
                dv.x *= 0.78
                dv.y *= 0.78
                dspin *= 0.82
            drot.x += dspin.x * dt
            drot.y += dspin.y * dt
            drot.z += dspin.z * dt
            obj.worldPosition = dp
            obj.worldOrientation = drot.to_matrix()

        # Step glowing spark streaks
        for item in self.crash_spark_state:
            obj, sp, sv, life = item
            if self.crash_t > life:
                obj.setVisible(False, False)
                continue
            sv.z -= 9.81 * dt
            sp += sv * dt
            if sp.z < 0.01:
                sp.z = 0.01
                sv.z = -0.45 * sv.z
                sv.x *= 0.75
                sv.y *= 0.75
            obj.worldPosition = sp
            if sv.length > 0.1:
                obj.worldOrientation = sv.normalized().to_track_quat("X", "Z").to_matrix()
            sc = max(0.15, 1.0 - self.crash_t / life)
            obj.localScale = (sc * 1.4, sc, sc)

        # Quick bright orange ESC/LiPo impact flash (expands & fades in 0.28s)
        if self.crash_flash_obj is not None:
            if self.crash_t < 0.28:
                u = self.crash_t / 0.28
                s = 0.4 + 2.8 * math.sin(u * math.pi)
                self.crash_flash_obj.worldPosition = self.wreck_pos + mathutils.Vector((0.0, 0.0, 0.06))
                self.crash_flash_obj.localScale = (s, s, s)
            else:
                self.crash_flash_obj.setVisible(False, False)

        # Continuously rising dark smoke plume from the wrecked LiPo/ESC
        for item in self.crash_smoke_state:
            obj, age, ox, oy = item
            age = (age + dt) % 2.4
            item[1] = age
            frac = age / 2.4
            p_smk = self.wreck_pos + mathutils.Vector((
                ox * frac + 0.25 * frac,
                oy * frac,
                0.06 + frac * 1.65,
            ))
            sc = 0.45 + 2.1 * frac
            obj.worldPosition = p_smk
            obj.localScale = (sc, sc, sc)

        # Impact camera shake (0.35s) -> smooth slow-orbit around smoking wreckage
        chase_cam = self.cameras[0][1]
        if chase_cam is not None:
            ang = 0.45 * self.crash_t + 0.6
            rad = 1.35 + min(0.55, self.crash_t * 0.25)
            desired = self.wreck_pos + mathutils.Vector((math.cos(ang) * rad, math.sin(ang) * rad, 0.62))
            if self.crash_t < 0.35:
                shake = (1.0 - self.crash_t / 0.35) * 0.09
                desired += mathutils.Vector((
                    float(self.crash_rng.uniform(-shake, shake)),
                    float(self.crash_rng.uniform(-shake, shake)),
                    float(self.crash_rng.uniform(-shake, shake)),
                ))
            self.chase_cam_pos = self.chase_cam_pos.lerp(desired, min(1.0, dt * 6.0))
            chase_cam.worldPosition = self.chase_cam_pos
            aim = (self.wreck_pos + mathutils.Vector((0.0, 0.0, 0.12)) - self.chase_cam_pos).normalized()
            chase_cam.worldOrientation = aim.to_track_quat("-Z", "Y").to_matrix()

    def _reset_sim(self):
        self.lib.sim_reset(self.handle)
        self.lib.sim_set_realism(self.handle, 1, self.wind_levels[self.wind_idx])
        self.lib.sim_get_state(self.handle, ctypes.byref(self.state))
        self.armed = False
        self.crashed = False
        self.crash_reason = ""
        self.crash_t = 0.0
        self.was_airborne = False
        self.prev_alt = 0.0
        self.prev_vel = mathutils.Vector((0.0, 0.0, 0.0))
        self.peak_speed = 0.0
        self.peak_alt = 0.0
        self.target_alt = 0.0
        self.acro_throttle = 0.36
        self.m2_detached = False
        for piv in self.prop_pivots:
            if piv is not None:
                piv.setVisible(True, True)
        self._hide_detached_prop(True)
        self._hide_crash_fx()
        self.next_gate_idx = 0
        self.race_start_t = None
        self.race_elapsed_s = 0.0
        self.race_finished = False
        self._set_banner("Airframe Repaired on LZ-1! Press [SPACE] to Take Off!", 3.0)

    def update(self):
        now = time.perf_counter()
        dt = max(0.004, min(0.05, now - self.last_t))
        self.last_t = now

        kb = bge.logic.keyboard.inputs
        JUST = bge.logic.KX_INPUT_JUST_ACTIVATED
        ACT = bge.logic.KX_INPUT_ACTIVE

        def key_just(code):
            ev = kb.get(code)
            if ev is None:
                return False
            return bool(getattr(ev, "activated", False)) or (JUST in ev.status)

        def key_down(code):
            ev = kb.get(code)
            if ev is None:
                return False
            return bool(getattr(ev, "active", False)) or bool(getattr(ev, "activated", False)) or (ACT in ev.status) or (JUST in ev.status)

        # Track active keys for live HUD confirmation
        active_labels = []
        for lbl, kcode in [
            ("W", bge.events.WKEY), ("A", bge.events.AKEY), ("S", bge.events.SKEY), ("D", bge.events.DKEY),
            ("Q", bge.events.QKEY), ("E", bge.events.EKEY), ("SPACE", bge.events.SPACEKEY), ("SHIFT", bge.events.LEFTSHIFTKEY),
        ]:
            if key_down(kcode):
                active_labels.append(lbl)
        self._active_keys_str = " ".join(active_labels) if active_labels else "IDLE"

        # If already crashed -> animate wreckage/smoke/sparks & wait for [R] or [ENTER] to respawn!
        if self.crashed:
            self._step_crash_fx(dt)
            if self._crash_test_mode:
                self._smoke_ticks += 1
                if self._smoke_ticks == 135:
                    shot_path = os.path.join(ROOT_DIR, "renders", "images", "upbge_crash_gameover_screenshot.png")
                    bge.render.makeScreenshot(shot_path)
                    print(f"[UPBGE CRASH SMOKE PASS] reason='{self.crash_reason}' shot={shot_path}")
                if self._smoke_ticks >= 142:
                    bge.logic.endGame()
            if key_just(bge.events.RKEY) or key_just(bge.events.RETKEY) or key_just(bge.events.PADENTER):
                self._reset_sim()
            return

        # One-shot hotkey actions
        if key_just(bge.events.TKEY):
            self.armed = not self.armed
            if self.armed:
                self._arm_cleanly()
                if float(self.state.pos_b[2]) < 0.15:
                    self.target_alt = 0.0
                self._set_banner("ARMED! Hold [SPACE] to take off & climb!", 3.0)
            else:
                self._set_banner("DISARMED. Press [T] or [SPACE] to arm.", 2.5)

        # Friendly Auto-Arm & Takeoff if player presses SPACE while disarmed on the pad!
        if not self.armed and (key_just(bge.events.SPACEKEY) or key_just(bge.events.UPARROWKEY)):
            self.armed = True
            self._arm_cleanly()
            self.target_alt = max(1.5, float(self.state.pos_b[2]) + 1.2)
            self._set_banner("AUTO-ARMED & TAKING OFF! Use [W/A/S/D] to fly, [Q/E] to turn!", 3.5)

        if key_just(bge.events.FKEY):
            self.angle_mode = not self.angle_mode
            self._set_banner(f"Flight Mode -> {'ANGLE (Self-Level)' if self.angle_mode else 'ACRO (Full 360 Freestyle!)'}", 2.5)

        if key_just(bge.events.BKEY):
            self.brake_on = not self.brake_on
            self._set_banner(f"Auto-Brake -> {'ON' if self.brake_on else 'OFF'}", 2.0)

        if key_just(bge.events.VKEY):
            self.cam_idx = (self.cam_idx + 1) % len(self.cameras)
            cam_name, cam_obj = self.cameras[self.cam_idx]
            if cam_obj is not None:
                self.scene.active_camera = cam_obj
            self._set_banner(f"Camera -> {cam_name}", 2.0)

        if key_just(bge.events.HKEY):
            self.show_overlays = not self.show_overlays
            self._set_banner(f"3D Physics Overlays -> {'ON' if self.show_overlays else 'OFF'}", 2.0)

        if key_just(bge.events.GKEY):
            self.wind_idx = (self.wind_idx + 1) % len(self.wind_levels)
            w = self.wind_levels[self.wind_idx]
            self.lib.sim_set_realism(self.handle, 1, w)
            self._set_banner(f"Ambient Wind Gusts -> {w:.1f} m/s", 2.0)

        if key_just(bge.events.MKEY):
            self._trigger_m2_failure()

        if key_just(bge.events.UKEY):
            self.lib.sim_start_autotune(self.handle, 0.075)
            self._set_banner("Running Online Astrom-Hagglund Relay PID Auto-Tune...", 3.5)

        if key_just(bge.events.RKEY):
            self._reset_sim()

        if key_just(bge.events.KKEY):
            cur_p = mathutils.Vector((self.state.pos_b[0], self.state.pos_b[1], max(0.05, self.state.pos_b[2])))
            cur_v = mathutils.Vector((self.state.vel_b[0], self.state.vel_b[1], self.state.vel_b[2]))
            if cur_v.length < 1.0:
                cur_v = mathutils.Vector((4.5, -1.0, -4.8))
            self._trigger_crash("TEST IMPACT — AIRFRAME SHATTERED", cur_p, cur_v)
            return

        # Poll Gamepad / RadioMaster USB-HID or Keyboard
        gp = self.gamepad.poll() if self.gamepad is not None else None
        if self._smoke_mode or self._crash_test_mode:
            self._smoke_ticks += 1
            if self._smoke_ticks == 5:
                self.armed = True
                self._arm_cleanly()
                self.target_alt = 1.6
                self._set_banner("UPBGE 0.50 LIVE SIMULATOR · C++17 FLIGHT CORE ACTIVE!", 5.0)
            alt = float(self.state.pos_b[2])
            vz = float(self.state.vel_b[2])
            thr = max(0.08, min(0.88, 0.382 + 0.24 * (self.target_alt - alt) - 0.14 * vz)) if self.armed else 0.0
            roll, pitch, yaw = 0.0, (-0.24 if self._smoke_ticks > 25 else 0.0), 0.0
            if self._crash_test_mode and self._smoke_ticks == 75:
                cp = mathutils.Vector((self.state.pos_b[0], self.state.pos_b[1], max(0.15, alt)))
                cv = mathutils.Vector((6.4, -1.2, -4.8))
                self._trigger_crash("COLLISION: AIRGATE 01 PYLON (8.1 m/s)", cp, cv)
                return
            if self._smoke_mode and self._smoke_ticks == 85:
                shot_path = os.path.join(ROOT_DIR, "renders", "images", "upbge_live_sim_screenshot.png")
                bge.render.makeScreenshot(shot_path)
                print(f"[UPBGE SMOKE PASS] alt={alt:.2f}m vbat={self.state.vbat_volts:.2f}V notch={self.ext.dyn_notch_hz:.1f}Hz shot={shot_path}")
            if self._smoke_mode and self._smoke_ticks >= 92:
                bge.logic.endGame()
        elif gp is not None and gp.connected:
            if gp.reset_trigger:
                self._reset_sim()
            if gp.fail_trigger:
                self._trigger_m2_failure()
            if gp.arm_switch and not self.armed:
                self._arm_cleanly()
            self.armed = gp.arm_switch
            self.angle_mode = gp.angle_mode
            thr, roll, pitch, yaw = gp.throttle, gp.roll, gp.pitch, gp.yaw
        else:
            raw_pitch = (-0.55 if key_down(bge.events.WKEY) else 0.0) + (0.55 if key_down(bge.events.SKEY) else 0.0)
            raw_roll = (-0.55 if key_down(bge.events.AKEY) else 0.0) + (0.55 if key_down(bge.events.DKEY) else 0.0)
            raw_yaw = (-0.65 if key_down(bge.events.QKEY) else 0.0) + (0.65 if key_down(bge.events.EKEY) else 0.0)
            climb_up = key_down(bge.events.SPACEKEY) or key_down(bge.events.UPARROWKEY)
            climb_dn = key_down(bge.events.CKEY) or key_down(bge.events.LEFTSHIFTKEY) or key_down(bge.events.DOWNARROWKEY)
            climb = (1.0 if climb_up else 0.0) + (-1.0 if climb_dn else 0.0)

            alt = float(self.state.pos_b[2])
            vz = float(self.state.vel_b[2])

            if self.armed and self.angle_mode and self.brake_on and alt > 0.18 and not self.ext.fault_active:
                m = self.state.mat_b
                vx, vy = float(self.state.vel_b[0]), float(self.state.vel_b[1])
                v_fwd = m[0] * vx + m[3] * vy + m[6] * vz
                v_left = m[1] * vx + m[4] * vy + m[7] * vz
                if raw_pitch == 0.0:
                    raw_pitch = max(-0.45, min(0.45, 0.14 * v_fwd))
                if raw_roll == 0.0:
                    raw_roll = max(-0.45, min(0.45, 0.14 * v_left))

            alpha = min(1.0, dt * 11.0)
            self.smooth_pitch += alpha * (raw_pitch - self.smooth_pitch)
            self.smooth_roll += alpha * (raw_roll - self.smooth_roll)
            self.smooth_yaw += alpha * (raw_yaw - self.smooth_yaw)
            pitch, roll, yaw = self.smooth_pitch, self.smooth_roll, self.smooth_yaw

            if not self.armed:
                thr = 0.0
                roll = pitch = yaw = 0.0
            elif not self.angle_mode:
                # Direct throttle control in Acro freestyle mode
                self.acro_throttle = max(0.05, min(0.95, self.acro_throttle + climb * 0.55 * dt))
                thr = self.acro_throttle
            else:
                self.target_alt = max(0.0, min(25.0, self.target_alt + climb * 3.0 * dt))
                if self.ext.fault_active:
                    tgt_vz = -0.85 if alt > 0.35 else -0.35
                    thr = max(0.14, min(0.85, 0.35 + 0.18 * (tgt_vz - vz) + climb * 0.25))
                elif self.target_alt <= 0.02:
                    thr = 0.0 if alt < 0.08 else max(0.02, min(0.24, 0.16 - 0.12 * vz))
                else:
                    r_rad = math.radians(float(self.state.att_deg[0]))
                    p_rad = math.radians(float(self.state.att_deg[1]))
                    tilt_cos = max(0.45, math.cos(r_rad) * math.cos(p_rad))
                    hover_u = 0.382 / (tilt_cos ** 0.66)
                    thr = max(0.06, min(0.95, hover_u + 0.22 * (self.target_alt - alt) - 0.14 * vz))

        # Step C++17 6-DoF flight physics core!
        self.lib.sim_set_controls(self.handle, thr, roll, pitch, yaw, 1 if self.armed else 0, 1 if self.angle_mode else 0)
        self.lib.sim_step(self.handle, dt)
        self.lib.sim_get_state(self.handle, ctypes.byref(self.state))
        self.lib.sim_get_telemetry_ext(self.handle, ctypes.byref(self.ext))

        # Apply pose to QuadRoot
        pos = mathutils.Vector((self.state.pos_b[0], self.state.pos_b[1], self.state.pos_b[2]))
        vel = mathutils.Vector((self.state.vel_b[0], self.state.vel_b[1], self.state.vel_b[2]))
        m = self.state.mat_b
        rmat = mathutils.Matrix(((m[0], m[1], m[2]), (m[3], m[4], m[5]), (m[6], m[7], m[8])))

        self.peak_alt = max(self.peak_alt, float(pos.z))
        self.peak_speed = max(self.peak_speed, float(vel.length))

        # Check for real-time crash (ground slam, inverted impact, gate pylon, hangar)
        crash_reason = self._check_crash(pos, vel, rmat)
        self.prev_alt = float(pos.z)
        self.prev_vel = vel.copy()
        if crash_reason is not None:
            self._trigger_crash(crash_reason, pos, vel)
            return

        self.object.worldPosition = pos
        self.object.worldOrientation = rmat

        # Spin propellers & scale 3D physics overlays
        spin_dir = [1.0, -1.0, -1.0, 1.0]
        mean_m = 0.0
        for i in range(4):
            u = float(self.state.motors[i])
            mean_m += u * 0.25
            piv = self.prop_pivots[i]
            if piv is not None and not (self.m2_detached and i == 1):
                self.prop_angles[i] += spin_dir[i] * (20.0 + 240.0 * u) * dt
                piv.localOrientation = mathutils.Euler((0.0, 0.0, self.prop_angles[i])).to_matrix()
            cone = self.thrust_cones[i]
            if cone is not None:
                vis = self.show_overlays and u > 0.03
                cone.setVisible(vis, False)
                if vis:
                    cone.localScale = (0.7 + 0.55 * u, 0.7 + 0.55 * u, 0.025 + 0.145 * u)

        if self.fault_ring is not None:
            self.fault_ring.setVisible(self.show_overlays and (self.m2_detached or self.ext.fault_active != 0), False)

        if self.downwash_ring is not None:
            dw_vis = self.show_overlays and pos.z < 0.85 and mean_m > 0.06
            self.downwash_ring.setVisible(dw_vis, False)
            if dw_vis:
                prox = max(0.0, 1.0 - pos.z / 0.85)
                rad = (0.65 + 1.45 * prox) * (0.6 + 0.9 * mean_m)
                self.downwash_ring.worldPosition = (pos.x, pos.y, 0.02)
                self.downwash_ring.localScale = (rad, rad, 0.25)

        # Ballistic detached M2 prop animation
        if self.m2_detached and self.detached_prop is not None:
            self.det_vel.z -= 9.81 * dt
            self.det_pos += self.det_vel * dt
            if self.det_pos.z < 0.008:
                self.det_pos.z = 0.008
                self.det_vel.z = -0.35 * self.det_vel.z
                self.det_vel.x *= 0.65
                self.det_vel.y *= 0.65
            self.det_rot.x += 18.0 * dt
            self.det_rot.y += 11.0 * dt
            self.det_rot.z += 36.0 * dt
            self.detached_prop.worldPosition = self.det_pos
            self.detached_prop.worldOrientation = self.det_rot.to_matrix()

        # Smooth ChaseCam tracking behind drone
        chase_cam = self.cameras[0][1]
        if chase_cam is not None:
            fwd = rmat @ mathutils.Vector((1.0, 0.0, 0.0))
            fwd.z = 0.0
            if fwd.length > 0.1:
                self.fwd_smooth = self.fwd_smooth.lerp(fwd.normalized(), min(1.0, dt * 4.0)).normalized()
            desired_cam = pos - self.fwd_smooth * 0.88 + mathutils.Vector((0.0, 0.0, 0.34))
            desired_cam.z = max(0.24, desired_cam.z)
            self.chase_cam_pos = self.chase_cam_pos.lerp(desired_cam, min(1.0, dt * 8.0))
            chase_cam.worldPosition = self.chase_cam_pos
            aim_dir = (pos + mathutils.Vector((0.0, 0.0, 0.03)) - self.chase_cam_pos).normalized()
            chase_cam.worldOrientation = aim_dir.to_track_quat("-Z", "Y").to_matrix()

        # Update live motor audio pitch & volume
        if self.motor_handle is not None:
            if mean_m > 0.02:
                self.motor_handle.volume = min(0.65, 0.08 + 0.65 * mean_m)
                self.motor_handle.pitch = 0.45 + 2.1 * (mean_m ** 0.85)
            else:
                self.motor_handle.volume = 0.0

        # Check 3-Gate Racing Course & LZ-2 Landing!
        if self.armed and pos.z > 0.35 and self.race_start_t is None and not self.race_finished:
            self.race_start_t = now
        if self.race_start_t is not None and not self.race_finished:
            self.race_elapsed_s = now - self.race_start_t
            if self.next_gate_idx < len(GATE_TARGETS):
                gname, gpos, grad = GATE_TARGETS[self.next_gate_idx]
                if (pos - gpos).length < grad:
                    self.next_gate_idx += 1
                    if self.aud_dev is not None and self.chime_snd is not None:
                        try:
                            self.aud_dev.play(self.chime_snd)
                        except Exception:
                            pass
                    if self.next_gate_idx == len(GATE_TARGETS):
                        self._set_banner(f"ALL 3 GATES CLEARED ({self.race_elapsed_s:.2f}s)! Land on LZ-2 to finish!", 4.0)
                    else:
                        self._set_banner(f"{gname} CLEARED! ({self.race_elapsed_s:.2f}s)", 2.2)
            elif (mathutils.Vector((pos.x, pos.y, 0.0)) - LZ2_POS).length < 1.6 and pos.z < 0.12:
                self.race_finished = True
                if self.best_run_s is None or self.race_elapsed_s < self.best_run_s:
                    self.best_run_s = self.race_elapsed_s
                self._set_banner(f"COURSE COMPLETE! Time: {self.race_elapsed_s:.2f}s (Best: {self.best_run_s:.2f}s)", 6.0)

    def _draw_rect(self, x, y, w, h, color):
        gpu.state.blend_set("ALPHA")
        verts = [(x, y), (x + w, y), (x + w, y + h), (x, y), (x + w, y + h), (x, y + h)]
        batch = batch_for_shader(self._shader, "TRIS", {"pos": verts})
        self._shader.bind()
        self._shader.uniform_float("color", color)
        batch.draw(self._shader)

    def _draw_line(self, x1, y1, x2, y2, color):
        gpu.state.blend_set("ALPHA")
        batch = batch_for_shader(self._shader, "LINES", {"pos": [(x1, y1), (x2, y2)]})
        self._shader.bind()
        self._shader.uniform_float("color", color)
        batch.draw(self._shader)

    def _draw_text(self, x, y, text, size=15, color=(0.92, 0.96, 1.0, 1.0)):
        blf.position(0, x, y, 0)
        blf.size(0, size)
        blf.color(0, *color)
        blf.draw(0, text)

    def _draw_hud(self):
        W = bge.render.getWindowWidth()
        H = bge.render.getWindowHeight()
        if W <= 0 or H <= 0:
            return

        gpu.state.blend_set("ALPHA")
        with gpu.matrix.push_pop():
            gpu.matrix.load_identity()
            # Map pixel coordinates (0..W, 0..H) directly to NDC (-1..1, -1..1)
            scale_m = mathutils.Matrix.Diagonal((2.0 / W, 2.0 / H, 1.0, 1.0))
            trans_m = mathutils.Matrix.Translation((-1.0, -1.0, 0.0))
            gpu.matrix.load_projection_matrix(trans_m @ scale_m)

            # 1) Top Telemetry Strip
            self._draw_rect(12, H - 46, W - 24, 34, (0.04, 0.06, 0.09, 0.78))
            alt = float(self.state.pos_b[2])
            spd = math.hypot(float(self.state.vel_b[0]), float(self.state.vel_b[1]))
            vz = float(self.state.vel_b[2])
            vbat = float(self.state.vbat_volts)
            mode = (
                f"3-MOTOR RECOVERY (M{self.ext.failed_motor + 1} LOST)"
                if self.ext.fault_active
                else ("ANGLE" if self.angle_mode else "ACRO 360")
            )
            arm_s = "CRASHED" if self.crashed else ("ARMED" if self.state.armed else "DISARMED (Press SPACE or T)")
            cam_lbl = self.cameras[self.cam_idx][0]
            gate_str = f"GATES {self.next_gate_idx}/3  T+{self.race_elapsed_s:05.2f}s"
            hdr = (
                f"ESP32-S3 DIGITAL TWIN  |  {arm_s} · {mode}  |  ALT {alt:4.2f}m  SPD {spd:4.1f}m/s  "
                f"4S {vbat:5.2f}V  NOTCH {self.ext.dyn_notch_hz:5.1f}Hz  |  {gate_str}  [{cam_lbl}]  KEY:{self._active_keys_str}"
            )
            self._draw_text(24, H - 35, hdr, size=14, color=(0.38, 0.82, 1.0, 1.0))

            # 2) Artificial Horizon (center screen in FPV camera)
            if self.cam_idx == 1:
                cx, cy = W * 0.5, H * 0.5
                roll_r = math.radians(-float(self.state.att_deg[0]))
                pitch_px = max(-140.0, min(140.0, float(self.state.att_deg[1]) * 3.5))
                cr, sr = math.cos(roll_r), math.sin(roll_r)
                for deg_off in (-15, 0, 15):
                    yo = pitch_px + deg_off * 3.5
                    hl = 95.0 if deg_off == 0 else 42.0
                    col = (0.28, 0.98, 0.52, 0.9) if deg_off == 0 else (0.78, 0.92, 1.0, 0.65)
                    self._draw_line(cx - hl * cr - yo * sr, cy - hl * sr + yo * cr,
                                    cx + hl * cr - yo * sr, cy + hl * sr + yo * cr, col)
                self._draw_line(cx - 18, cy, cx - 5, cy, (1.0, 0.75, 0.20, 0.95))
                self._draw_line(cx + 5, cy, cx + 18, cy, (1.0, 0.75, 0.20, 0.95))

            # 3) Bottom-Left: 4-Motor Thrust Bars
            self._draw_rect(12, 12, 276, 108, (0.04, 0.06, 0.09, 0.78))
            self._draw_text(22, 100, "MOTORS (C++17 FLIGHT CORE)", size=12, color=(0.45, 0.80, 1.0, 1.0))
            labels = ["M1", "M2", "M3", "M4"]
            for i in range(4):
                u = max(0.0, min(1.0, float(self.state.motors[i])))
                bx = 24 + i * 64
                self._draw_rect(bx, 32, 44, 60, (0.10, 0.14, 0.20, 0.85))
                is_lost = (self.m2_detached and i == 1) or (self.ext.fault_active and self.ext.failed_motor == i)
                col = (0.95, 0.24, 0.20, 0.95) if is_lost else (0.20, 0.78, 1.0, 0.90)
                self._draw_rect(bx + 2, 34, 40, max(2.0, u * 56.0), col)
                self._draw_text(bx + 10, 17, f"{labels[i]} {'XX' if is_lost else f'{int(u*100):2d}%'}", size=11)

            # 4) Bottom-Right: Controls Legend
            self._draw_rect(W - 432, 12, 420, 108, (0.04, 0.06, 0.09, 0.78))
            self._draw_text(W - 420, 98, "CONTROLS (WASD OR RADIOMASTER / XBOX GAMEPAD)", size=12, color=(0.45, 0.80, 1.0, 1.0))
            self._draw_text(W - 420, 76, "[T] Arm/Disarm   [SPACE/SHIFT] Climb/Descend   [WASD/QE] Fly", size=12)
            self._draw_text(W - 420, 56, "[F] Angle/Acro   [V] Switch Camera   [H] 3D Thrust Overlays", size=12)
            self._draw_text(W - 420, 36, "[M] Detach M2 Prop   [U] Relay Auto-Tune   [K] Test Crash FX", size=12, color=(1.0, 0.72, 0.35, 1.0))
            self._draw_text(W - 420, 18, "[G] Cycle Wind   [B] Auto-Brake   [R] Reset   [ESC] Quit", size=12)

            # 5) Dynamic Status Banner
            if not self.crashed and time.perf_counter() < self.banner_until and self.status_banner:
                bw = min(W - 40, max(440, len(self.status_banner) * 9 + 36))
                bx = (W - bw) * 0.5
                self._draw_rect(bx, H - 92, bw, 32, (0.08, 0.14, 0.22, 0.86))
                self._draw_text(bx + 16, H - 82, self.status_banner, size=14, color=(1.0, 0.90, 0.45, 1.0))

            # 6) Broadcast-Grade GAME OVER / AIRFRAME DESTROYED Overlay!
            # Wait 0.45s so the player sees the unobstructed impact flash & debris burst first,
            # then fade in the translucent Game Over card above the smoking wreckage!
            if self.crashed and self.crash_t >= 0.45:
                fade = min(1.0, (self.crash_t - 0.45) / 0.45)
                # Subtle translucent crimson vignette keeping the smoking 3D wreckage clearly visible!
                self._draw_rect(0, 0, W, H, (0.18, 0.02, 0.02, 0.24 * fade))

                cw, ch = 560, 265
                cx0 = (W - cw) * 0.5
                cy0 = H - ch - 78
                # Outer crimson glow border + translucent dark aerospace panel
                self._draw_rect(cx0 - 3, cy0 - 3, cw + 6, ch + 6, (0.95, 0.20, 0.15, 0.85 * fade))
                self._draw_rect(cx0, cy0, cw, ch, (0.04, 0.06, 0.09, 0.82 * fade))
                self._draw_rect(cx0, cy0 + ch - 52, cw, 52, (0.68, 0.10, 0.09, 0.88 * fade))

                self._draw_text(cx0 + 135, cy0 + ch - 36, "GAME OVER  —  CRASHED", size=24, color=(1.0, 0.96, 0.95, fade))
                self._draw_text(cx0 + 28, cy0 + ch - 82, f"CAUSE:   {self.crash_reason}", size=15, color=(1.0, 0.48, 0.42, fade))
                self._draw_line(cx0 + 24, cy0 + ch - 94, cx0 + cw - 24, cy0 + ch - 94, (0.35, 0.42, 0.52, 0.65 * fade))

                self._draw_text(cx0 + 28, cy0 + ch - 122, f"IMPACT SPEED:   {self.crash_impact_speed:5.1f} m/s", size=14, color=(0.92, 0.95, 1.0, fade))
                self._draw_text(cx0 + 300, cy0 + ch - 122, f"PEAK SPEED:   {self.peak_speed:5.1f} m/s", size=14, color=(0.92, 0.95, 1.0, fade))
                self._draw_text(cx0 + 28, cy0 + ch - 148, f"PEAK ALTITUDE:  {self.peak_alt:5.2f} m", size=14, color=(0.92, 0.95, 1.0, fade))
                self._draw_text(cx0 + 300, cy0 + ch - 148, f"GATES CLEARED: {self.next_gate_idx} / 3", size=14, color=(0.38, 0.86, 1.0, fade))
                self._draw_text(cx0 + 28, cy0 + ch - 174, f"FLIGHT TIME:    {self.race_elapsed_s:5.2f} s", size=14, color=(0.92, 0.95, 1.0, fade))
                self._draw_text(cx0 + 300, cy0 + ch - 174, f"FINAL 4S VBAT: {float(self.state.vbat_volts):5.2f} V", size=14, color=(0.92, 0.95, 1.0, fade))

                # Action CTA bar
                self._draw_rect(cx0 + 24, cy0 + 18, cw - 48, 42, (0.12, 0.42, 0.78, 0.90 * fade))
                self._draw_text(cx0 + 52, cy0 + 32, "PRESS [R] OR [ENTER] TO REPAIR & RESPAWN   |   [ESC] QUIT", size=14, color=(1.0, 1.0, 1.0, fade))

        gpu.state.blend_set("NONE")


# Module-mode entry point for classic UPBGE Always(True-Pulse) -> Python Controller!
_INSTANCE = None


def step_controller(cont):
    """UPBGE Python Controller entry point (`fpv_game_runtime.step_controller`)."""
    global _INSTANCE
    if _INSTANCE is None:
        comp = FpvDroneSim(cont.owner)
        comp.start({"WindSpeed": 2.0, "ShowOverlays": True, "EnableAudio": True})
        _INSTANCE = comp
    _INSTANCE.update()

