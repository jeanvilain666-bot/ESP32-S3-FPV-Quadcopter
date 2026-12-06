"""Real-time WASD 3D FPV Flight Simulator backed by C++ flight_core_sim.dll."""

import argparse
import ctypes
import math
import os
import sys
import time
import tkinter as tk
import numpy as np


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DLL_PATH = os.path.abspath(
    os.path.join(SCRIPT_DIR, "..", "build", "Release", "flight_core_sim.dll")
)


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


class FlightCoreBridge:
    def __init__(self, dll_path=DEFAULT_DLL_PATH):
        if not os.path.exists(dll_path):
            raise FileNotFoundError(
                f"Missing {dll_path}. Build with: cmake --build build --config Release"
            )
        self.lib = ctypes.CDLL(dll_path)
        self.lib.sim_create.restype = ctypes.c_void_p
        self.lib.sim_destroy.argtypes = [ctypes.c_void_p]
        self.lib.sim_reset.argtypes = [ctypes.c_void_p]
        self.lib.sim_set_controls.argtypes = [
            ctypes.c_void_p,
            ctypes.c_float,
            ctypes.c_float,
            ctypes.c_float,
            ctypes.c_float,
            ctypes.c_int32,
            ctypes.c_int32,
        ]
        self.lib.sim_step.argtypes = [ctypes.c_void_p, ctypes.c_float]
        self.lib.sim_get_state.argtypes = [ctypes.c_void_p, ctypes.POINTER(SimState)]
        self.lib.sim_set_realism.argtypes = [ctypes.c_void_p, ctypes.c_int32, ctypes.c_float]

        self.handle = self.lib.sim_create()
        self.state = SimState()

    def set_realism(self, enabled, wind_mps=2.5):
        self.lib.sim_set_realism(self.handle, 1 if enabled else 0, float(wind_mps))

    def close(self):
        if self.handle:
            self.lib.sim_destroy(self.handle)
            self.handle = None

    def reset(self):
        self.lib.sim_reset(self.handle)

    def arm_cleanly(self, angle_mode=True):
        """Follows SafetyController pre-arm sequence: switch LOW -> switch HIGH at 0 throttle."""
        self.step(0.005, 0.0, 0.0, 0.0, 0.0, False, angle_mode)
        return self.step(0.005, 0.0, 0.0, 0.0, 0.0, True, angle_mode)

    def step(self, dt_s, throttle, roll, pitch, yaw, armed, angle_mode):
        self.lib.sim_set_controls(
            self.handle,
            float(throttle),
            float(roll),
            float(pitch),
            float(yaw),
            1 if armed else 0,
            1 if angle_mode else 0,
        )
        self.lib.sim_step(self.handle, float(dt_s))
        self.lib.sim_get_state(self.handle, ctypes.byref(self.state))
        return self.state


def build_world_segments():
    """Returns list of (p0_xyz, p1_xyz, color, width) segments for the 3D FPV arena."""
    segs = []

    # Ground grid (-30..50m in X, -30..30m in Y)
    for gx in range(-20, 65, 5):
        col = "#364454" if gx % 10 != 0 else "#4a5c70"
        segs.append(((gx, -30.0, 0.0), (gx, 30.0, 0.0), col, 1))
    for gy in range(-30, 35, 5):
        col = "#364454" if gy % 10 != 0 else "#4a5c70"
        segs.append(((-20.0, gy, 0.0), (60.0, gy, 0.0), col, 1))

    # Helipad 'H' at origin
    segs.append(((-0.5, -0.5, 0.01), (0.5, -0.5, 0.01), "#f0b429", 2))
    segs.append(((0.5, -0.5, 0.01), (0.5, 0.5, 0.01), "#f0b429", 2))
    segs.append(((0.5, 0.5, 0.01), (-0.5, 0.5, 0.01), "#f0b429", 2))
    segs.append(((-0.5, 0.5, 0.01), (-0.5, -0.5, 0.01), "#f0b429", 2))
    segs.append(((-0.25, -0.2, 0.01), (0.25, -0.2, 0.01), "#f0b429", 2))
    segs.append(((-0.25, 0.2, 0.01), (0.25, 0.2, 0.01), "#f0b429", 2))
    segs.append(((0.0, -0.2, 0.01), (0.0, 0.2, 0.01), "#f0b429", 2))

    # FPV Air Gates along a scenic course
    gates = [
        (6.0, 0.0, 2.0, 0.0),
        (14.0, 2.5, 2.4, 0.25),
        (22.0, 5.0, 2.6, 0.4),
        (30.0, 1.0, 2.2, -0.3),
        (26.0, -7.0, 2.5, -1.2),
        (15.0, -9.0, 2.2, -2.8),
        (5.0, -6.0, 2.0, -2.6),
    ]
    for gx, gy, gz, yaw_rad in gates:
        hw = 1.4
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        # Local Y span rotated by yaw
        lx0, ly0 = -s * (-hw), c * (-hw)
        lx1, ly1 = -s * hw, c * hw
        p_bl = (gx + lx0, gy + ly0, 0.0)
        p_br = (gx + lx1, gy + ly1, 0.0)
        p_tl = (gx + lx0, gy + ly0, gz)
        p_tr = (gx + lx1, gy + ly1, gz)
        segs.append((p_bl, p_tl, "#ff6b2b", 3))
        segs.append((p_br, p_tr, "#ff6b2b", 3))
        segs.append((p_tl, p_tr, "#ffd166", 3))

    return segs


class WasdFpvApp:
    WIDTH = 1100
    HEIGHT = 680

    def __init__(self, root):
        self.root = root
        self.root.title("DIY FPV Drone - WASD Real-Time Flight Simulator (C++ flight_core)")
        self.canvas = tk.Canvas(
            root, width=self.WIDTH, height=self.HEIGHT, bg="#14181f", highlightthickness=0
        )
        self.canvas.pack(fill=tk.BOTH, expand=True)

        self.sim = FlightCoreBridge()
        self.armed = False
        self.angle_mode = True
        self.alt_hold = True
        self.brake_on = True
        self.realism_on = True
        self.wind_levels = [0.0, 2.5, 5.0]
        self.wind_idx = 1
        self.target_alt = 0.0
        self.manual_throttle = 0.0
        self.smooth_pitch = 0.0
        self.smooth_roll = 0.0
        self.smooth_yaw = 0.0
        self.keys = set()
        self.sim.set_realism(self.realism_on, self.wind_levels[self.wind_idx])

        # Precompute static world segment endpoints
        raw_segs = build_world_segments()
        self.p0 = np.array([s[0] for s in raw_segs], dtype=np.float32)
        self.p1 = np.array([s[1] for s in raw_segs], dtype=np.float32)
        self.seg_colors = [s[2] for s in raw_segs]
        self.seg_widths = [s[3] for s in raw_segs]

        # Onboard FPV camera mount: +X_drone forward tilted 20 deg UP.
        # Columns of R_drone_from_cam:
        #   col0 (cam +X right) = (0, -1, 0)
        #   col1 (cam +Y up)    = (-sin(tilt), 0, cos(tilt))
        #   col2 (cam +Z back)  = (-cos(tilt), 0, -sin(tilt))
        tilt = math.radians(20.0)
        self.r_cam_from_drone = np.array(
            [
                [0.0, -math.sin(tilt), -math.cos(tilt)],
                [-1.0, 0.0, 0.0],
                [0.0, math.cos(tilt), -math.sin(tilt)],
            ],
            dtype=np.float32,
        )
        self.focal = 0.52 * self.WIDTH
        self.prop_phase = [0.0, 0.0]
        self.last_t = time.perf_counter()

        root.bind("<KeyPress>", self.on_key_down)
        root.bind("<KeyRelease>", self.on_key_up)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.tick()

    def on_key_down(self, event):
        k = event.keysym.lower()
        self.keys.add(k)
        if k in ("t", "tab"):
            self.armed = not self.armed
            if self.armed:
                self.sim.arm_cleanly(self.angle_mode)
                if float(self.sim.state.pos_b[2]) < 0.15:
                    self.target_alt = 0.0
        elif k == "f":
            self.angle_mode = not self.angle_mode
        elif k == "b":
            self.brake_on = not self.brake_on
        elif k == "x":
            # Panic recover: instant self-level + hover brake
            self.angle_mode = True
            self.alt_hold = True
            self.brake_on = True
            self.keys.clear()
            if self.armed:
                self.target_alt = max(1.5, float(self.sim.state.pos_b[2]))
        elif k == "h":
            self.alt_hold = not self.alt_hold
        elif k == "v":
            self.realism_on = not self.realism_on
            self.sim.set_realism(self.realism_on, self.wind_levels[self.wind_idx])
        elif k == "g":
            self.wind_idx = (self.wind_idx + 1) % len(self.wind_levels)
            self.sim.set_realism(self.realism_on, self.wind_levels[self.wind_idx])
        elif k == "r":
            self.sim.reset()
            self.sim.set_realism(self.realism_on, self.wind_levels[self.wind_idx])
            self.target_alt = 0.0
            self.manual_throttle = 0.0
            self.armed = False

    def on_key_up(self, event):
        self.keys.discard(event.keysym.lower())

    def on_close(self):
        self.sim.close()
        self.root.destroy()

    def compute_controls(self, dt):
        # W/S = forward/back pitch (negative FRD pitch tilts nose down -> flies forward)
        raw_pitch = 0.0
        if "w" in self.keys:
            raw_pitch -= 0.50
        if "s" in self.keys:
            raw_pitch += 0.50

        # A/D = roll left/right
        raw_roll = 0.0
        if "a" in self.keys:
            raw_roll -= 0.50
        if "d" in self.keys:
            raw_roll += 0.50

        # Q/E or Left/Right = yaw left/right
        raw_yaw = 0.0
        if "q" in self.keys or "left" in self.keys:
            raw_yaw -= 0.60
        if "e" in self.keys or "right" in self.keys:
            raw_yaw += 0.60

        # Space/Up = climb, C/Shift/Down = descend
        climb = 0.0
        if "space" in self.keys or "up" in self.keys:
            climb += 1.0
        if "c" in self.keys or "shift_l" in self.keys or "shift_r" in self.keys or "down" in self.keys:
            climb -= 1.0

        if not self.armed:
            self.smooth_pitch = self.smooth_roll = self.smooth_yaw = 0.0
            return 0.0, 0.0, 0.0, 0.0

        alt = float(self.sim.state.pos_b[2])
        vz = float(self.sim.state.vel_b[2])
        if self.angle_mode and self.brake_on and alt > 0.15:
            m = self.sim.state.mat_b
            vx, vy = float(self.sim.state.vel_b[0]), float(self.sim.state.vel_b[1])
            v_fwd = m[0] * vx + m[3] * vy + m[6] * vz
            v_left = m[1] * vx + m[4] * vy + m[7] * vz
            if raw_pitch == 0.0:
                raw_pitch = max(-0.45, min(0.45, 0.14 * v_fwd))
            if raw_roll == 0.0:
                raw_roll = max(-0.45, min(0.45, 0.14 * v_left))

        alpha = min(1.0, dt * 10.0)
        self.smooth_pitch += alpha * (raw_pitch - self.smooth_pitch)
        self.smooth_roll += alpha * (raw_roll - self.smooth_roll)
        self.smooth_yaw += alpha * (raw_yaw - self.smooth_yaw)
        pitch, roll, yaw = self.smooth_pitch, self.smooth_roll, self.smooth_yaw

        if self.alt_hold:
            self.target_alt = max(0.0, min(20.0, self.target_alt + climb * 2.5 * dt))
            alt = float(self.sim.state.pos_b[2])
            vz = float(self.sim.state.vel_b[2])
            if self.target_alt <= 0.02:
                # Ground idle / clean landing through ground effect
                if alt < 0.08:
                    thr = 0.0
                else:
                    thr = max(0.02, min(0.24, 0.16 - 0.12 * vz))
            else:
                r_rad = math.radians(float(self.sim.state.att_deg[0]))
                p_rad = math.radians(float(self.sim.state.att_deg[1]))
                tilt_cos = max(0.45, math.cos(r_rad) * math.cos(p_rad))
                hover_u = 0.385 / (tilt_cos ** 0.66)
                thr = hover_u + 0.22 * (self.target_alt - alt) - 0.14 * vz
                thr = max(0.06, min(0.95, thr))
        else:
            self.manual_throttle = max(0.0, min(1.0, self.manual_throttle + climb * 0.45 * dt))
            thr = self.manual_throttle

        return thr, roll, pitch, yaw

    def project_points(self, pts_world, cam_pos, r_world_from_cam):
        # Transform world -> cam: p_cam = R^T * (p_world - cam_pos)
        rel = pts_world - cam_pos
        return rel @ r_world_from_cam  # Since R_wc^T = R_wc^-1, row vec * R_wc = R_wc^T * col

    def draw_horizon(self, r_world_from_cam):
        # World up vector (0, 0, 1) expressed in camera frame
        up_cam = r_world_from_cam.T @ np.array([0.0, 0.0, 1.0], dtype=np.float32)
        # Horizon plane normal in camera coords is up_cam: up_cam[0]*x + up_cam[1]*y + up_cam[2]*z = 0
        # On screen at z_cam = -focal, x = u - cx, y = cy - v:
        # Draw sky/ground fill via large quad + horizon line
        cx, cy = self.WIDTH * 0.5, self.HEIGHT * 0.5
        nx, ny, nz = float(up_cam[0]), float(up_cam[1]), float(up_cam[2])

        # Horizon line: nx * dx + ny * (-dy_scr) + nz * (-focal) = 0  => nx*dx - ny*dy_scr = nz*focal
        # Approximate pitch & bank directly on screen
        if abs(ny) > 1e-4 or abs(nx) > 1e-4:
            # Find two points along horizon line across screen
            pts = []
            if abs(ny) >= abs(nx):
                for dx in (-self.WIDTH, self.WIDTH):
                    dy_scr = (nx * dx - nz * self.focal) / ny
                    pts.append((cx + dx, cy + dy_scr))
            else:
                for dy_scr in (-self.HEIGHT, self.HEIGHT):
                    dx = (ny * dy_scr + nz * self.focal) / nx
                    pts.append((cx + dx, cy + dy_scr))

            # Build sky polygon above horizon in direction of (nx, -ny)
            x0, y0 = pts[0]
            x1, y1 = pts[1]
            # Screen-space up normal: (nx, -ny)
            sky_dir_x, sky_dir_y = nx * 2500.0, -ny * 2500.0
            self.canvas.create_polygon(
                x0, y0, x1, y1, x1 + sky_dir_x, y1 + sky_dir_y, x0 + sky_dir_x, y0 + sky_dir_y,
                fill="#20354d", outline=""
            )
            self.canvas.create_polygon(
                x0, y0, x1, y1, x1 - sky_dir_x, y1 - sky_dir_y, x0 - sky_dir_x, y0 - sky_dir_y,
                fill="#1b2128", outline=""
            )
            self.canvas.create_line(x0, y0, x1, y1, fill="#6ea8fe", width=2)

    def tick(self):
        now = time.perf_counter()
        dt = min(0.05, max(0.002, now - self.last_t))
        self.last_t = now

        thr, roll, pitch, yaw = self.compute_controls(dt)
        st = self.sim.step(dt, thr, roll, pitch, yaw, self.armed, self.angle_mode)

        pos_b = np.array([st.pos_b[0], st.pos_b[1], st.pos_b[2]], dtype=np.float32)
        mat_b = np.array(st.mat_b, dtype=np.float32).reshape(3, 3)

        # Camera position slightly forward & above drone center
        cam_pos = pos_b + mat_b @ np.array([0.055, 0.0, 0.032], dtype=np.float32)
        r_world_from_cam = mat_b @ self.r_cam_from_drone

        self.canvas.delete("all")
        self.draw_horizon(r_world_from_cam)

        # Project all 3D world line segments
        c0 = self.project_points(self.p0, cam_pos, r_world_from_cam)
        c1 = self.project_points(self.p1, cam_pos, r_world_from_cam)

        # Camera looks along -Z_cam, so forward depth = -z_cam
        z0 = -c0[:, 2]
        z1 = -c1[:, 2]
        near = 0.12
        cx, cy = self.WIDTH * 0.5, self.HEIGHT * 0.5

        for i in range(len(self.seg_colors)):
            za, zb = float(z0[i]), float(z1[i])
            if za < near and zb < near:
                continue
            xa, ya = float(c0[i, 0]), float(c0[i, 1])
            xb, yb = float(c1[i, 0]), float(c1[i, 1])

            if za < near:
                t = (near - za) / (zb - za + 1e-8)
                xa = xa + t * (xb - xa)
                ya = ya + t * (yb - ya)
                za = near
            elif zb < near:
                t = (near - zb) / (za - zb + 1e-8)
                xb = xb + t * (xa - xb)
                yb = yb + t * (ya - yb)
                zb = near

            sx0 = cx + (xa / za) * self.focal
            sy0 = cy - (ya / za) * self.focal
            sx1 = cx + (xb / zb) * self.focal
            sy1 = cy - (yb / zb) * self.focal
            self.canvas.create_line(
                sx0, sy0, sx1, sy1, fill=self.seg_colors[i], width=self.seg_widths[i]
            )

        # Draw spinning front prop tips in lower FPV frame corners
        if st.motors[3] > 0.01:
            self.prop_phase[0] += dt * (4.0 + 45.0 * st.motors[3])
        if st.motors[1] > 0.01:
            self.prop_phase[1] -= dt * (4.0 + 45.0 * st.motors[1])
        for side_idx, (px_c, py_c) in enumerate([(130, self.HEIGHT - 55), (self.WIDTH - 130, self.HEIGHT - 55)]):
            ang = self.prop_phase[side_idx]
            for b in range(3):
                a = ang + b * (2.0 * math.pi / 3.0)
                dx = math.cos(a) * 115.0
                dy = math.sin(a) * 28.0
                self.canvas.create_line(
                    px_c, py_c, px_c + dx, py_c + dy, fill="#20d47a", width=6
                )

        # Center FPV crosshair
        self.canvas.create_line(cx - 14, cy, cx - 5, cy, fill="#ffffff", width=2)
        self.canvas.create_line(cx + 5, cy, cx + 14, cy, fill="#ffffff", width=2)
        self.canvas.create_line(cx, cy - 10, cx, cy + 10, fill="#ffffff", width=2)

        # Betaflight-style OSD telemetry
        speed = math.sqrt(st.vel_b[0] ** 2 + st.vel_b[1] ** 2 + st.vel_b[2] ** 2)
        arm_str = "ARMED" if st.armed else "DISARMED"
        arm_col = "#3ddc84" if st.armed else "#ff5c5c"
        mode_str = "ANGLE" if self.angle_mode else "ACRO"
        thr_mode = "ALT-HOLD" if self.alt_hold else "RAW THR"
        real_str = "REALISM:ON" if self.realism_on else "IDEAL"
        vbat = float(st.vbat_volts)
        vbat_col = "#3ddc84" if vbat > 14.8 else ("#f0b429" if vbat > 14.0 else "#ff5c5c")

        self.canvas.create_text(
            20, 20, anchor="nw", fill=arm_col, font=("Consolas", 15, "bold"),
            text=f"{arm_str} | {mode_str} | {thr_mode} | {real_str}"
        )
        self.canvas.create_text(
            20, 48, anchor="nw", fill="#e6edf3", font=("Consolas", 12),
            text=(
                f"ALT: {st.pos_b[2]:5.2f} m (tgt {self.target_alt:4.1f} m)  GND-EFF:{'ON' if (self.realism_on and st.pos_b[2] < 0.4) else 'OFF'}\n"
                f"SPD: {speed:5.2f} m/s   THR: {thr * 100:4.0f}%   WIND: {st.wind_mps:4.1f} m/s\n"
                f"ATT: R={st.att_deg[0]:+5.1f}  P={st.att_deg[1]:+5.1f}  Y={st.att_deg[2]:+6.1f}"
            )
        )
        self.canvas.create_text(
            20, 108, anchor="nw", fill=vbat_col, font=("Consolas", 13, "bold"),
            text=f"4S VBAT: {vbat:5.2f} V ({vbat / 4.0:4.2f} V/cell)"
        )

        # Motor bars M1..M4
        for m_i in range(4):
            bx = self.WIDTH - 150 + m_i * 32
            by_bot = 110
            h = int(st.motors[m_i] * 75)
            self.canvas.create_rectangle(bx, by_bot - 75, bx + 22, by_bot, outline="#6e7681")
            self.canvas.create_rectangle(bx + 1, by_bot - h, bx + 21, by_bot, fill="#20d47a", outline="")
            self.canvas.create_text(
                bx + 11, by_bot + 12, text=f"M{m_i+1}", fill="#c9d1d9", font=("Consolas", 10)
            )

        self.canvas.create_text(
            cx, self.HEIGHT - 20,
            fill="#c9d1d9",
            font=("Consolas", 10),
            text="T: Arm | Space/C: Up/Down | WASD+QE: Fly | X: Panic Recover | B: Auto-Brake | F: Angle/Acro | V: Realism | G: Wind | R: Reset",
        )

        self.root.after(16, self.tick)


def run_headless_self_test():
    # 1. Verify camera mount orientation & horizon/gate projection when level
    tilt = math.radians(20.0)
    r_cam_from_drone = np.array(
        [
            [0.0, -math.sin(tilt), -math.cos(tilt)],
            [-1.0, 0.0, 0.0],
            [0.0, math.cos(tilt), -math.sin(tilt)],
        ],
        dtype=np.float32,
    )
    up_cam = r_cam_from_drone.T @ np.array([0.0, 0.0, 1.0], dtype=np.float32)
    assert abs(float(up_cam[0])) < 1e-5, f"Level horizon must not be tilted: up_cam={up_cam}"
    assert float(up_cam[1]) > 0.9, f"Level camera +Y must point up: up_cam={up_cam}"
    # Gate post at x=6m, y=-1m (right side), z=0..2m
    p_bot = np.array([6.0, -1.0, 0.0], dtype=np.float32) @ r_cam_from_drone
    p_top = np.array([6.0, -1.0, 2.0], dtype=np.float32) @ r_cam_from_drone
    assert -p_bot[2] > 5.0 and -p_top[2] > 5.0, "Gate must be in front (-Z_cam)"
    assert p_bot[0] > 0.9 and p_top[1] > p_bot[1], "Right post must be +X_cam and top > bot in +Y_cam"

    sim = FlightCoreBridge()
    sim.set_realism(True, 3.0)
    sim.arm_cleanly(True)
    # Take off for 1.5s, then pitch forward (W) for 1.0s under full realism (vib + sag + 3 m/s wind)
    for _ in range(90):
        st = sim.step(1.0 / 60.0, 0.55, 0.0, 0.0, 0.0, True, True)
    alt_takeoff = st.pos_b[2]
    for _ in range(60):
        st = sim.step(1.0 / 60.0, 0.44, 0.0, -0.45, 0.0, True, True)
    x_fwd = st.pos_b[0]
    vbat = st.vbat_volts
    sim.close()
    assert alt_takeoff > 0.5, f"Expected takeoff alt > 0.5m, got {alt_takeoff}"
    assert x_fwd > 0.5, f"Expected forward motion > 0.5m, got {x_fwd}"
    assert 13.0 < vbat < 16.8, f"Expected realistic 4S sagged vbat, got {vbat}"
    print(f"WASD C++ Sim Bridge Self-Test OK: takeoff_alt={alt_takeoff:.2f}m, fwd_x={x_fwd:.2f}m, vbat={vbat:.2f}V")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        run_headless_self_test()
        sys.exit(0)

    root = tk.Tk()
    app = WasdFpvApp(root)
    root.mainloop()
