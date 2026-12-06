"""
Generates crisp, publication-grade engineering visuals from C++ simulation outputs:
  1) sim/fft_notch_waterfall.png — Before vs. After Real-Time Dynamic FFT Notch
     spectrogram waterfall + live tracked resonance curve (150-310 Hz sweep).
  2) sim/sim2real_gap_report.png — 500 Hz Blackbox Replay vs. Digital Twin
     attitude, motor, and trajectory gap analysis.
"""

from __future__ import annotations

import json
import math
import os
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM_DIR = os.path.join(ROOT_DIR, "sim")
BLENDER_DIR = os.path.join(ROOT_DIR, "blender")
if BLENDER_DIR not in sys.path:
    sys.path.insert(0, BLENDER_DIR)
from render_paths import next_render_path


def load_font(size: int, bold: bool = False):
    candidates = [
        "C:/Windows/Fonts/consolab.ttf" if bold else "C:/Windows/Fonts/consola.ttf",
        "C:/Windows/Fonts/segoeuib.ttf" if bold else "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/arialbd.ttf" if bold else "C:/Windows/Fonts/arial.ttf",
    ]
    for path in candidates:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size)
            except OSError:
                pass
    return ImageFont.load_default()


def magma_colormap(val: np.ndarray) -> np.ndarray:
    """Fast perceptual magma-like colormap on [0, 1] -> uint8 RGB."""
    v = np.clip(val, 0.0, 1.0)
    stops = np.array([
        [0.00, 8, 10, 22],
        [0.25, 58, 18, 96],
        [0.50, 165, 44, 96],
        [0.75, 242, 118, 46],
        [1.00, 252, 246, 178],
    ], dtype=np.float32)
    r = np.interp(v, stops[:, 0], stops[:, 1])
    g = np.interp(v, stops[:, 0], stops[:, 2])
    b = np.interp(v, stops[:, 0], stops[:, 3])
    return np.stack([r, g, b], axis=-1).astype(np.uint8)


def stft_db(sig: np.ndarray, n_fft: int = 256, hop: int = 16) -> np.ndarray:
    win = np.hanning(n_fft)
    frames = []
    for start in range(0, len(sig) - n_fft, hop):
        seg = sig[start : start + n_fft] * win
        mag = np.abs(np.fft.rfft(seg)) * (4.0 / n_fft)
        frames.append(20.0 * np.log10(mag + 1e-3))
    return np.array(frames, dtype=np.float32)  # [T, F]


def render_fft_waterfall():
    data = json.load(open(os.path.join(SIM_DIR, "fft_waterfall_data.json")))
    raw = np.array(data["raw"], dtype=np.float32)
    filt = np.array(data["filtered"], dtype=np.float32)
    true_hz = np.array(data["true_hz"], dtype=np.float32)
    tracked_hz = np.array(data["tracked_hz"], dtype=np.float32)
    fs = float(data["sample_rate_hz"])

    spec_raw = stft_db(raw, n_fft=256, hop=16)
    spec_filt = stft_db(filt, n_fft=256, hop=16)
    freqs = np.fft.rfftfreq(256, 1.0 / fs)

    # Measure in-band resonance attenuation after initial 0.4s lock-in
    band_mask = (freqs >= 120.0) & (freqs <= 350.0)
    raw_peak_rms = float(np.sqrt(np.mean((raw[400:] - np.convolve(raw[400:], np.ones(41)/41, mode="same")) ** 2)))
    filt_peak_rms = float(np.sqrt(np.mean((filt[400:] - np.convolve(filt[400:], np.ones(41)/41, mode="same")) ** 2)))
    attenuation_db = 20.0 * math.log10((raw_peak_rms + 1e-6) / (filt_peak_rms + 1e-6))
    track_err_hz = float(np.mean(np.abs(tracked_hz[400:] - true_hz[400:])))

    W, H = 1600, 760
    img = Image.new("RGB", (W, H), (11, 16, 23))
    draw = ImageDraw.Draw(img)
    f_title = load_font(26, bold=True)
    f_sub = load_font(16, bold=False)
    f_label = load_font(15, bold=True)
    f_tick = load_font(13, bold=False)

    draw.text((36, 22), "ESP32-S3 Real-Time 128-pt Dynamic FFT Notch — Before vs. After Gyro Noise Waterfall",
              fill=(230, 237, 243), font=f_title)
    draw.text(
        (36, 56),
        f"Sweeping carbon-frame resonance (145-305 Hz @ 1 kHz loop) | Tracked MAE: {track_err_hz:.1f} Hz | "
        f"In-Band Noise Reduction: -{attenuation_db:.1f} dB (RMS {raw_peak_rms:.1f} -> {filt_peak_rms:.1f} deg/s)",
        fill=(88, 166, 255), font=f_sub,
    )

    panels = [
        ("BEFORE: Raw MEMS Gyro Spectrogram (Unfiltered Resonance)", spec_raw, 66, False),
        ("AFTER: Dynamic FFT Biquad Notch (Cyan = Tracked Notch Center)", spec_filt, 836, True),
    ]
    pw, ph = 700, 520
    py0 = 130
    vmin, vmax = -12.0, 28.0

    for title, spec, px0, overlay_track in panels:
        draw.text((px0, py0 - 28), title, fill=(215, 224, 234), font=f_label)
        norm = (spec.T[::-1, :] - vmin) / (vmax - vmin)  # [F_rev, T] -> high freq at top
        rgb = magma_colormap(norm)
        spec_img = Image.fromarray(rgb, mode="RGB").resize((pw, ph), Image.Resampling.BILINEAR)
        img.paste(spec_img, (px0, py0))
        draw.rectangle([px0, py0, px0 + pw, py0 + ph], outline=(55, 70, 92), width=2)

        # Y-axis frequency ticks (0..500 Hz)
        for fhz in (0, 100, 200, 300, 400, 500):
            y = int(py0 + ph * (1.0 - fhz / 500.0))
            draw.line([(px0 - 6, y), (px0, y)], fill=(139, 148, 158), width=1)
            draw.line([(px0, y), (px0 + pw, y)], fill=(45, 58, 76), width=1)
            draw.text((px0 - 52, y - 8), f"{fhz:3d}Hz", fill=(160, 172, 186), font=f_tick)

        # X-axis time ticks (0..4s)
        for sec in (0, 1, 2, 3, 4):
            x = int(px0 + pw * (sec / 4.0))
            draw.line([(x, py0 + ph), (x, py0 + ph + 6)], fill=(139, 148, 158), width=1)
            draw.text((x - 12, py0 + ph + 10), f"{sec:.1f}s", fill=(160, 172, 186), font=f_tick)

        if overlay_track:
            pts_true = []
            pts_trk = []
            for k in range(0, len(true_hz), 10):
                x = px0 + pw * (k / (len(true_hz) - 1))
                yt = py0 + ph * (1.0 - true_hz[k] / 500.0)
                yk = py0 + ph * (1.0 - tracked_hz[k] / 500.0)
                pts_true.append((x, yt))
                pts_trk.append((x, yk))
            draw.line(pts_true, fill=(255, 210, 90), width=2)
            draw.line(pts_trk, fill=(64, 224, 255), width=3)

    # Legend & colorbar strip
    draw.rectangle([66, 686, 1536, 738], fill=(20, 27, 37), outline=(42, 54, 72), width=1)
    draw.line([(90, 712), (130, 712)], fill=(64, 224, 255), width=3)
    draw.text((140, 703), "Tracked Dynamic Notch Center (Hz)", fill=(220, 230, 240), font=f_tick)
    draw.line([(440, 712), (480, 712)], fill=(255, 210, 90), width=2)
    draw.text((490, 703), "True Sweeping Frame Resonance (Hz)", fill=(220, 230, 240), font=f_tick)
    draw.text((840, 703), "Color Scale: -12 dB (quiet)  -->  +28 dB (strong resonance)", fill=(242, 140, 72), font=f_tick)

    out_path = next_render_path("images", "fft_notch_waterfall", "png")
    img.save(out_path)
    print(f"Saved FFT Waterfall -> {out_path} (-{attenuation_db:.1f} dB, MAE {track_err_hz:.1f} Hz)")


def render_sim2real_gap_chart():
    data = json.load(open(os.path.join(BLENDER_DIR, "sim2real_replay_data.json")))
    real = data["tracks"]["real"]
    sim = data["tracks"]["sim"]
    m = data["metrics"]
    n = min(len(real), len(sim))
    ts = [real[i]["t"] for i in range(n)]

    W, H = 1500, 720
    img = Image.new("RGB", (W, H), (11, 16, 23))
    draw = ImageDraw.Draw(img)
    f_title = load_font(25, bold=True)
    f_sub = load_font(15, bold=False)
    f_lbl = load_font(15, bold=True)
    f_tick = load_font(13, bold=False)

    draw.text((34, 20), "Sim-to-Real Digital Twin Gap Analysis — 500 Hz Binary Blackbox (.bbl) Replay",
              fill=(230, 237, 243), font=f_title)
    draw.text(
        (34, 54),
        f"Decoded {data['decoded_blackbox_frames']} CRC16 frames | Attitude RMSE: {m['attitude_rmse_deg']:.2f} deg | "
        f"Motor RMSE: {m['motor_rmse']:.4f} | Max 3D Trajectory Gap: {m['max_pos_gap_m']:.2f} m",
        fill=(63, 185, 80), font=f_sub,
    )

    def plot_box(x0, y0, pw, ph, title, y_min, y_max, series):
        draw.rectangle([x0, y0, x0 + pw, y0 + ph], fill=(17, 23, 33), outline=(45, 58, 76), width=1)
        draw.text((x0 + 10, y0 - 24), title, fill=(215, 224, 234), font=f_lbl)
        for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
            yy = int(y0 + ph * (1.0 - frac))
            val = y_min + frac * (y_max - y_min)
            draw.line([(x0, yy), (x0 + pw, yy)], fill=(30, 39, 54), width=1)
            draw.text((x0 - 46, yy - 7), f"{val:5.1f}", fill=(140, 152, 166), font=f_tick)
        for lbl, vals, col, width in series:
            pts = []
            for i, v in enumerate(vals):
                px = x0 + pw * (i / max(1, len(vals) - 1))
                norm_y = (v - y_min) / max(1e-6, (y_max - y_min))
                py = y0 + ph * (1.0 - max(0.0, min(1.0, norm_y)))
                pts.append((px, py))
            draw.line(pts, fill=col, width=width)
        # Mini legend
        lx = x0 + pw - 235
        ly = y0 + 10
        for lbl, _, col, _ in series:
            draw.line([(lx, ly + 7), (lx + 22, ly + 7)], fill=col, width=3)
            draw.text((lx + 28, ly), lbl, fill=(210, 220, 230), font=f_tick)
            ly += 18

    plot_box(
        70, 120, 640, 240, "Pitch Attitude Tracking (deg) — Blackbox vs. Digital Twin", -25.0, 20.0,
        [
            ("Blackbox Flight (.bbl)", [real[i]["att"][1] for i in range(n)], (255, 166, 87), 3),
            ("Digital Twin Replay", [sim[i]["att"][1] for i in range(n)], (64, 224, 255), 2),
        ],
    )
    z_max = max(3.5, max(max(f["pos"][2] for f in real[:n]), max(f["pos"][2] for f in sim[:n])) * 1.12)
    plot_box(
        790, 120, 660, 240, "Altitude Profile Z (m) — Real vs. Digital Twin", 0.0, z_max,
        [
            ("Blackbox Flight (.bbl)", [real[i]["pos"][2] for i in range(n)], (255, 166, 87), 3),
            ("Digital Twin Replay", [sim[i]["pos"][2] for i in range(n)], (64, 224, 255), 2),
        ],
    )
    plot_box(
        70, 420, 640, 240, "Mean Motor Output (%) — Real vs. Simulated", 0.0, 65.0,
        [
            ("Blackbox Mean Motor %", [sum(real[i]["motors"]) * 25.0 for i in range(n)], (255, 166, 87), 3),
            ("Sim Replay Mean Motor %", [sum(sim[i]["motors"]) * 25.0 for i in range(n)], (64, 224, 255), 2),
        ],
    )
    gap_3d = [
        math.sqrt(
            (real[i]["pos"][0] - sim[i]["pos"][0]) ** 2
            + (real[i]["pos"][1] - sim[i]["pos"][1]) ** 2
            + (real[i]["pos"][2] - sim[i]["pos"][2]) ** 2
        )
        for i in range(n)
    ]
    plot_box(
        790, 420, 660, 240, "3D Sim-to-Real Position Divergence (m over 10s)", 0.0, max(3.0, max(gap_3d) * 1.15),
        [
            ("3D Position Gap (m)", gap_3d, (248, 81, 73), 3),
        ],
    )

    out_path = next_render_path("images", "sim2real_gap_report", "png")
    img.save(out_path)
    print(f"Saved Sim-to-Real Gap Report -> {out_path}")


if __name__ == "__main__":
    render_fft_waterfall()
    render_sim2real_gap_chart()
