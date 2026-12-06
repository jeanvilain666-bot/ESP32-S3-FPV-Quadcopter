"""
Aerospace Telemetry Split-Screen & Betaflight-Style OSD Compositor.

Combines synchronized `ChaseCam` (1280x720 with 3D motor thrust cones + ground-effect
downwash) and onboard `FPV_Cam` (420x236 PiP) frames with a crisp, real-time
engineering HUD driven directly by `flight_sim_data.json`:
  - Dynamic Pitch/Roll Artificial Horizon & Heading Tape
  - Live 4-Motor Thrust Bars (M1..M4)
  - 4S LiPo Voltage Sag & Estimated Current Draw
  - Live Roll/Pitch P-I-D Term Effort Bars
  - Active Dynamic FFT Notch Frequency (Hz), Wind Speed (m/s), Ground Effect Factor
  - Exports hero still `render_telemetry_osd.png` and uses Blender's built-in VSE
    H.264 encoder to produce `fpv_telemetry_showcase.mp4`!
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

BLENDER_DIR = os.path.dirname(os.path.abspath(__file__))
if BLENDER_DIR not in sys.path:
    sys.path.insert(0, BLENDER_DIR)
from render_paths import next_render_path

DATA_PATH = os.path.join(BLENDER_DIR, "flight_sim_data.json")
FRAMES_ROOT = os.path.join(BLENDER_DIR, "_telemetry_frames")
CHASE_DIR = os.path.join(FRAMES_ROOT, "chase")
FPV_DIR = os.path.join(FRAMES_ROOT, "fpv")
COMP_DIR = os.path.join(FRAMES_ROOT, "composited")
OUT_STILL = next_render_path("images", "render_telemetry_osd", "png")
OUT_MP4 = next_render_path("videos", "fpv_telemetry_showcase", "mp4")

BLENDER_EXE = os.environ.get("BLENDER_EXE", "blender")


def load_font(size: int, bold: bool = False):
    candidates = [
        "C:/Windows/Fonts/consolab.ttf" if bold else "C:/Windows/Fonts/consola.ttf",
        "C:/Windows/Fonts/arialbd.ttf" if bold else "C:/Windows/Fonts/arial.ttf",
    ]
    for path in candidates:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size)
            except OSError:
                pass
    return ImageFont.load_default()


F_BIG = load_font(18, bold=True)
F_MED = load_font(14, bold=True)
F_SM = load_font(12, bold=False)
F_XS = load_font(11, bold=True)


def draw_panel(overlay: Image.Image, box, fill=(10, 15, 22, 182), outline=(65, 130, 195, 190)):
    d = ImageDraw.Draw(overlay, "RGBA")
    d.rounded_rectangle(box, radius=8, fill=fill, outline=outline, width=1)
    return d


def composite_frame(chase_path: str, fpv_path: str, fr: dict, frame_idx: int, total_frames: int) -> Image.Image:
    base = Image.open(chase_path).convert("RGBA")
    W, H = base.size
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov, "RGBA")

    t_s = float(fr["t"])
    pos = fr["pos"]
    vel = fr.get("vel", [0.0, 0.0, 0.0])
    att = fr["att"]  # roll, pitch, yaw
    motors = fr["motors"]
    thr = float(fr.get("thr", 0.0))
    vbat = float(fr.get("vbat", 16.5))
    wind = float(fr.get("wind", 2.0))
    notch_hz = float(fr.get("notch_hz", 220.0))
    ge = float(fr.get("ge", 1.0))
    pid_r = fr.get("pid_r", [0.0, 0.0, 0.0])
    pid_p = fr.get("pid_p", [0.0, 0.0, 0.0])
    fault = int(fr.get("fault", -1))
    spd = math.hypot(vel[0], vel[1])

    # 1) Top Telemetry Strip
    draw_panel(ov, [14, 12, W - 14, 52], fill=(9, 14, 21, 195), outline=(64, 165, 255, 165))
    mode_txt = f"3-MOTOR RECOVERY (M{fault+1} LOST)" if fault >= 0 else ("ARMED · ANGLE MODE · C++17 FLIGHT CORE" if sum(motors) > 0.05 else "DISARMED · READY")
    mode_col = (255, 86, 76, 255) if fault >= 0 else ((63, 224, 130, 255) if sum(motors) > 0.05 else (180, 195, 210, 255))
    d.text((28, 22), "ESP32-S3 DIGITAL TWIN", fill=(96, 196, 255, 255), font=F_BIG)
    d.text((270, 24), mode_txt, fill=mode_col, font=F_MED)
    right_hdr = f"T+{t_s:05.2f}s  |  ALT {pos[2]:4.2f}m  |  SPD {spd:4.1f}m/s  |  VZ {vel[2]:+4.1f}m/s  |  4S {vbat:5.2f}V"
    d.text((W - 565, 24), right_hdr, fill=(235, 242, 250, 255), font=F_MED)

    # 2) Top-Right Onboard FPV PiP with Betaflight Artificial Horizon OSD
    if os.path.exists(fpv_path):
        fpv_img = Image.open(fpv_path).convert("RGBA")
        pw, ph = fpv_img.size
        px0 = W - pw - 20
        py0 = 64
        draw_panel(ov, [px0 - 6, py0 - 24, px0 + pw + 6, py0 + ph + 6], fill=(9, 14, 21, 210), outline=(88, 166, 255, 220))
        d.text((px0 + 4, py0 - 20), "ONBOARD 12mm FPV CAM · LIVE OSD", fill=(110, 215, 255, 255), font=F_XS)
        base.alpha_composite(fpv_img, (px0, py0))

        # Draw crisp Betaflight-style artificial horizon inside FPV PiP
        cx = px0 + pw // 2
        cy = py0 + ph // 2
        roll_rad = math.radians(-att[0])
        pitch_px = max(-65.0, min(65.0, att[1] * 2.2))
        cos_r, sin_r = math.cos(roll_rad), math.sin(roll_rad)
        for deg_off in (-10, 0, 10):
            y_off = pitch_px + deg_off * 2.2
            half_len = 62 if deg_off == 0 else 28
            x1 = cx - half_len * cos_r - y_off * sin_r
            y1 = cy - half_len * sin_r + y_off * cos_r
            x2 = cx + half_len * cos_r - y_off * sin_r
            y2 = cy + half_len * sin_r + y_off * cos_r
            if py0 + 8 < y1 < py0 + ph - 8 and py0 + 8 < y2 < py0 + ph - 8:
                col = (70, 255, 140, 220) if deg_off == 0 else (200, 245, 255, 165)
                d.line([(x1, y1), (x2, y2)], fill=col, width=2 if deg_off == 0 else 1)
        # Center FPV reticle
        d.line([(cx - 14, cy), (cx - 4, cy)], fill=(255, 196, 60, 235), width=2)
        d.line([(cx + 4, cy), (cx + 14, cy)], fill=(255, 196, 60, 235), width=2)
        d.ellipse([cx - 2, cy - 2, cx + 2, cy + 2], fill=(255, 196, 60, 235))
        d.text((px0 + 8, py0 + ph - 18), f"THR {int(thr*100):3d}%   R:{att[0]:+5.1f}  P:{att[1]:+5.1f}  Y:{att[2]:+5.0f}",
               fill=(240, 248, 255, 235), font=F_XS)

    # 3) Bottom-Left: 4-Motor Live Thrust Bars + Ground Effect & Wind
    bx0, by0, bx1, by1 = 14, H - 154, 345, H - 14
    draw_panel(ov, [bx0, by0, bx1, by1])
    d.text((bx0 + 12, by0 + 8), "MOTOR THRUST ALLOCATION", fill=(110, 200, 255, 255), font=F_XS)
    labels = ["M1 RR", "M2 FR", "M3 RL", "M4 FL"]
    bar_w = 56
    for i in range(4):
        u = max(0.0, min(1.0, float(motors[i])))
        mx = bx0 + 16 + i * 78
        my_bot = by1 - 28
        max_h = 74
        d.rectangle([mx, my_bot - max_h, mx + bar_w, my_bot], fill=(22, 30, 42, 210), outline=(52, 68, 90, 210))
        bh = int(u * max_h)
        bar_col = (248, 81, 73, 235) if fault == i else ((64, 210, 255, 235) if u < 0.72 else (255, 155, 64, 235))
        if bh > 1:
            d.rectangle([mx + 2, my_bot - bh, mx + bar_w - 2, my_bot - 1], fill=bar_col)
        d.text((mx + 8, my_bot + 5), labels[i], fill=(210, 222, 234, 240), font=F_XS)
        pct_txt = "LOST" if fault == i else f"{int(u*100):2d}%"
        d.text((mx + 14, my_bot - max_h + 4), pct_txt, fill=(245, 250, 255, 245), font=F_XS)

    # 4) Bottom-Right: Live PID Effort + Dynamic FFT Notch + Aerodynamics
    rx0, ry0, rx1, ry1 = W - 388, H - 154, W - 14, H - 14
    draw_panel(ov, [rx0, ry0, rx1, ry1])
    d.text((rx0 + 12, ry0 + 8), "FLIGHT CORE DSP & LIVE PID EFFORT", fill=(110, 200, 255, 255), font=F_XS)
    d.text((rx0 + 12, ry0 + 28), f"DYN FFT NOTCH: {notch_hz:5.1f} Hz   |  WIND: {wind:4.1f} m/s", fill=(235, 242, 250, 240), font=F_SM)
    ge_txt = f"GROUND EFFECT: {ge:.2f}x" + (" (ACTIVE DOWNWASH)" if ge > 1.03 else " (FREE AIR)")
    ge_col = (255, 205, 90, 245) if ge > 1.03 else (155, 175, 195, 230)
    d.text((rx0 + 12, ry0 + 46), ge_txt, fill=ge_col, font=F_SM)

    # Horizontal centered PID bars for Roll P/I/D and Pitch P/I/D
    terms = [
        ("Roll P", pid_r[0], (88, 166, 255, 235)),
        ("Roll I", pid_r[1], (63, 210, 128, 235)),
        ("Roll D", pid_r[2], (255, 166, 87, 235)),
        ("Pitch P", pid_p[0], (165, 130, 255, 235)),
    ]
    mid_x = rx0 + 235
    for idx_t, (lbl, val, col) in enumerate(terms):
        ty = ry0 + 70 + idx_t * 16
        d.text((rx0 + 14, ty - 2), lbl, fill=(195, 210, 225, 240), font=F_XS)
        d.rectangle([rx0 + 115, ty, rx1 - 16, ty + 10], fill=(22, 30, 42, 210))
        d.line([(mid_x, ty - 1), (mid_x, ty + 11)], fill=(120, 135, 155, 200), width=1)
        px = int(max(-110, min(110, val * 420.0)))
        if px >= 0:
            d.rectangle([mid_x, ty + 1, mid_x + px, ty + 9], fill=col)
        else:
            d.rectangle([mid_x + px, ty + 1, mid_x, ty + 9], fill=col)

    out = Image.alpha_composite(base, ov).convert("RGB")
    return out


def encode_mp4_via_blender(comp_dir: str, out_mp4: str, fps: int = 25):
    """Encodes PNG sequence to H.264 MP4 using Blender's built-in FFmpeg/VSE."""
    files = sorted(f for f in os.listdir(comp_dir) if f.endswith(".png"))
    if not files:
        raise RuntimeError(f"No composited PNGs found in {comp_dir}")

    vse_script = f"""
import os, bpy
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.sequence_editor_create()
comp_dir = r"{comp_dir}"
files = sorted(f for f in os.listdir(comp_dir) if f.endswith(".png"))
seq = scene.sequence_editor.strips.new_image(
    name="TelemetrySeq",
    filepath=os.path.join(comp_dir, files[0]),
    channel=1,
    frame_start=1,
)
for fn in files[1:]:
    seq.elements.append(fn)
scene.frame_start = 1
scene.frame_end = len(files)
scene.render.fps = {fps}
scene.render.resolution_x = 1280
scene.render.resolution_y = 720
scene.render.resolution_percentage = 100
if hasattr(scene.render.image_settings, "media_type"):
    scene.render.image_settings.media_type = "VIDEO"
scene.render.image_settings.file_format = "FFMPEG"
scene.render.ffmpeg.format = "MPEG4"
scene.render.ffmpeg.codec = "H264"
scene.render.ffmpeg.constant_rate_factor = "HIGH"
scene.render.filepath = r"{out_mp4}"
bpy.ops.render.render(animation=True)
print("Encoded MP4:", r"{out_mp4}")
"""
    tmp_py = os.path.join(FRAMES_ROOT, "_encode_vse.py")
    with open(tmp_py, "w", encoding="utf-8") as f:
        f.write(vse_script)
    subprocess.run([BLENDER_EXE, "--factory-startup", "--background", "--python", tmp_py], check=True)


def main():
    data = json.load(open(DATA_PATH, "r", encoding="utf-8"))
    frames = data["frames"]
    os.makedirs(COMP_DIR, exist_ok=True)

    chase_files = sorted(f for f in os.listdir(CHASE_DIR) if f.endswith(".png"))
    if not chase_files:
        raise FileNotFoundError(f"No ChaseCam frames found in {CHASE_DIR}. Run build_showcase_scenarios.py --scenario telemetry first.")

    hero_saved = False
    for idx_out, fname in enumerate(chase_files):
        # Blender writes frame_0001.png, frame_0003.png, etc.
        num_str = os.path.splitext(fname)[0].split("_")[-1]
        frame_num = int(num_str)
        sim_idx = max(0, min(len(frames) - 1, frame_num - 1))

        chase_p = os.path.join(CHASE_DIR, fname)
        fpv_p = os.path.join(FPV_DIR, fname)
        comp = composite_frame(chase_p, fpv_p, frames[sim_idx], idx_out, len(chase_files))
        out_p = os.path.join(COMP_DIR, f"comp_{idx_out + 1:04d}.png")
        comp.save(out_p)

        if frame_num >= 351 and not hero_saved:
            comp.save(OUT_STILL)
            hero_saved = True

    if not hero_saved and chase_files:
        Image.open(os.path.join(COMP_DIR, f"comp_{len(chase_files)//2 + 1:04d}.png")).save(OUT_STILL)

    print(f"Composited {len(chase_files)} telemetry OSD frames + hero still -> {OUT_STILL}")
    encode_mp4_via_blender(COMP_DIR, OUT_MP4, fps=25)
    print(f"Done! Split-screen OSD showcase video saved to {OUT_MP4}")


if __name__ == "__main__":
    main()
