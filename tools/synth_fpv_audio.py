"""
Physically Modeled 4-Motor FPV Quadcopter Audio Synthesizer & Blender VSE Muxer.

Synthesizes realistic 48 kHz stereo PCM WAV audio directly from C++ 6-DoF
simulation trajectories (`motors[0..3]`, `vel`, `failure_frame`) using pure NumPy:
  - 4 independent 1404 brushless motors with realistic KV spread (+/- 2.2%)
  - 3-blade propeller blade-pass fundamental (3 * rev/s) + 2nd/3rd/4th harmonics
  - 14-pole BLDC stator electrical whine (7 * rev/s)
  - Throttle-squared aerodynamic downwash noise & airspeed wind-rush bandpass
  - Sharp polycarbonate crack/whip + tumbling whistle at M2 prop detachment
  - Stereo panning + subtle speed-based Doppler pitch shift

Uses Blender 5.1's built-in FFmpeg/VSE to mux the stereo AAC soundtrack cleanly
into versioned MP4 files inside `d:/Drone/renders/videos/`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import wave

import numpy as np

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BLENDER_DIR = os.path.join(ROOT_DIR, "blender")
AUDIO_DIR = os.path.join(ROOT_DIR, "renders", "audio")
if BLENDER_DIR not in sys.path:
    sys.path.insert(0, BLENDER_DIR)
from render_paths import VIDEOS_DIR, next_render_path

BLENDER_EXE = os.environ.get("BLENDER_EXE", "blender")


def _one_pole_lpf(x: np.ndarray, alpha: float) -> np.ndarray:
    """Fast vectorized-friendly smoothed noise filter using FFT spectral shaping."""
    n = len(x)
    freqs = np.fft.rfftfreq(n, 1.0 / 48000.0)
    spec = np.fft.rfft(x)
    # alpha maps to cutoff frequency
    fc = max(120.0, alpha * 12000.0)
    resp = 1.0 / np.sqrt(1.0 + (freqs / fc) ** 2)
    return np.fft.irfft(spec * resp, n=n)


def synthesize_fpv_wav(json_path: str, wav_path: str, sr: int = 48000) -> float:
    data = json.load(open(json_path, "r", encoding="utf-8"))
    frames = data["frames"]
    fps = float(data.get("fps", 50.0))
    duration_s = float(frames[-1]["t"]) if frames else 10.0
    if duration_s <= 0.1:
        duration_s = len(frames) / fps

    n_samples = int(round(duration_s * sr))
    t_audio = np.linspace(0.0, duration_s, n_samples, endpoint=False, dtype=np.float64)
    t_frames = np.array([float(f["t"]) for f in frames], dtype=np.float64)

    motors_f = np.array([f["motors"] for f in frames], dtype=np.float64)  # [F, 4]
    vel_f = np.array([f.get("vel", [0.0, 0.0, 0.0]) for f in frames], dtype=np.float64)
    spd_f = np.linalg.norm(vel_f, axis=1)
    spd = np.interp(t_audio, t_frames, spd_f)

    # Subtle Doppler shift from horizontal speed changes
    doppler = 1.0 + np.clip(np.gradient(spd, 1.0 / sr) * 0.008, -0.05, 0.05)

    # Realistic 1404 3800KV 4S motor scatter + stereo placement (RR, FR, RL, FL)
    kv_scatter = [0.982, 1.018, 0.974, 1.021]
    pan_lr = [(0.42, 0.58), (0.38, 0.62), (0.62, 0.38), (0.58, 0.42)]

    rng = np.random.default_rng(42)
    left = np.zeros(n_samples, dtype=np.float64)
    right = np.zeros(n_samples, dtype=np.float64)

    for m_i in range(4):
        u = np.interp(t_audio, t_frames, motors_f[:, m_i])
        active = np.clip((u - 0.015) / 0.03, 0.0, 1.0)

        # 3.5" 1404 3800KV on 4S: idle ~55 rev/s (3300 RPM), hover ~260 rev/s (15.6k RPM), punch ~520 rev/s (31k RPM)
        rev_hz = (52.0 + 485.0 * (np.clip(u, 0.0, 1.0) ** 0.85)) * kv_scatter[m_i] * doppler

        # 3-blade propeller blade-pass fundamental = 3 * rev_hz
        bpf_hz = 3.0 * rev_hz
        phase_bpf = np.cumsum(2.0 * math.pi * bpf_hz / sr)
        # 14-pole BLDC stator electrical whine = 7 * rev_hz
        phase_elec = np.cumsum(2.0 * math.pi * (7.0 * rev_hz) / sr)

        amp = active * (0.09 + 0.38 * (np.clip(u, 0.0, 1.0) ** 1.15))
        tone = amp * (
            0.55 * np.sin(phase_bpf)
            + 0.32 * np.sin(2.0 * phase_bpf + 0.4)
            + 0.16 * np.sin(3.0 * phase_bpf + 1.1)
            + 0.08 * np.sin(4.0 * phase_bpf + 2.0)
            + 0.11 * np.sin(phase_elec)  # crisp brushless whine
        )

        # Prop-tip turbulent hiss modulated at blade-pass rate
        raw_n = rng.standard_normal(n_samples)
        tip_noise = _one_pole_lpf(raw_n, 0.24) * active * (0.04 + 0.26 * (u ** 1.4)) * (0.75 + 0.25 * np.sin(phase_bpf))
        sig = tone + tip_noise

        gl, gr = pan_lr[m_i]
        left += sig * gl
        right += sig * gr

    # Ambient aerodynamic wind-rush proportional to airspeed
    wind_raw = rng.standard_normal(n_samples)
    wind_l = _one_pole_lpf(wind_raw, 0.08) * (0.015 + 0.045 * np.clip(spd / 7.0, 0.0, 1.5))
    wind_r = _one_pole_lpf(rng.standard_normal(n_samples), 0.08) * (0.015 + 0.045 * np.clip(spd / 7.0, 0.0, 1.5))
    left += wind_l
    right += wind_r

    # Optional M2 Propeller Detachment Snap & Tumble Whistle SFX!
    fail_frame = data.get("failure_frame", None)
    if fail_frame is not None:
        t_fail = max(0.0, (int(fail_frame) - 1) / fps)
        idx0 = int(t_fail * sr)
        snap_len = int(0.45 * sr)
        if idx0 + snap_len < n_samples:
            ts = np.arange(snap_len, dtype=np.float64) / sr
            # Sharp polycarbonate snap impulse + high-speed spinning prop fly-off chirp
            crack = rng.standard_normal(snap_len) * np.exp(-ts / 0.016) * 0.95
            whip_hz = 1650.0 * np.exp(-ts / 0.18) + 280.0
            whip = np.sin(np.cumsum(2.0 * math.pi * whip_hz / sr)) * np.exp(-ts / 0.14) * 0.48
            sfx = crack + whip
            left[idx0 : idx0 + snap_len] += sfx * 0.45
            right[idx0 : idx0 + snap_len] += sfx * 0.90  # M2_FR is on the right!

    # Soft-clip limiter & normalize to -1.5 dBFS
    stereo = np.stack([left, right], axis=-1)
    peak = max(1e-6, float(np.max(np.abs(stereo))))
    stereo = np.tanh((stereo / peak) * 1.35) * 0.84
    pcm = (stereo * 32767.0).astype(np.int16)

    os.makedirs(os.path.dirname(wav_path), exist_ok=True)
    with wave.open(wav_path, "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(pcm.tobytes())
    print(f"Synthesized {duration_s:.2f}s stereo 48kHz FPV audio -> {wav_path}")
    return duration_s


def mux_audio_into_mp4(video_in: str, wav_in: str, video_out: str, fps: int = 25):
    """Muxes synthesized stereo WAV into an existing MP4 using Blender's VSE/FFmpeg."""
    script = f"""
import bpy
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.sequence_editor_create()
vstrip = scene.sequence_editor.strips.new_movie(
    name="Video", filepath=r"{video_in}", channel=1, frame_start=1
)
astrip = scene.sequence_editor.strips.new_sound(
    name="FpvAudio", filepath=r"{wav_in}", channel=2, frame_start=1
)
scene.frame_start = 1
scene.frame_end = int(vstrip.frame_final_duration)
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
scene.render.ffmpeg.audio_codec = "AAC"
scene.render.ffmpeg.audio_bitrate = 192
scene.render.filepath = r"{video_out}"
bpy.ops.render.render(animation=True)
print("Muxed audio+video ->", r"{video_out}")
"""
    os.makedirs(AUDIO_DIR, exist_ok=True)
    tmp_py = os.path.join(AUDIO_DIR, "_mux_vse.py")
    with open(tmp_py, "w", encoding="utf-8") as f:
        f.write(script)
    subprocess.run([BLENDER_EXE, "--factory-startup", "--background", "--python", tmp_py], check=True)


def main():
    ap = argparse.ArgumentParser(description="Synthesize 4-motor FPV audio and mux into showcase videos")
    ap.add_argument("--json", help="Single trajectory JSON path")
    ap.add_argument("--video-in", help="Optional input MP4 to mux")
    ap.add_argument("--stem", help="Output video stem inside renders/videos/")
    ap.add_argument("--all", action="store_true", help="Synthesize & mux all showcase videos")
    args = ap.parse_args()

    os.makedirs(AUDIO_DIR, exist_ok=True)

    if args.all:
        jobs = [
            (
                os.path.join(BLENDER_DIR, "flight_sim_data.json"),
                os.path.join(VIDEOS_DIR, "fpv_telemetry_showcase.mp4"),
                "fpv_telemetry_showcase_audio",
            ),
            (
                os.path.join(BLENDER_DIR, "failure_sim_data.json"),
                os.path.join(VIDEOS_DIR, "fpv_failure_recovery.mp4"),
                "fpv_failure_recovery_audio",
            ),
        ]
        for jpath, vin, stem in jobs:
            if not os.path.exists(jpath) or not os.path.exists(vin):
                print(f"Skipping {stem} (missing {jpath} or {vin})")
                continue
            wav_p = os.path.join(AUDIO_DIR, f"{stem}.wav")
            synthesize_fpv_wav(jpath, wav_p)
            vout = next_render_path("videos", stem, "mp4")
            mux_audio_into_mp4(vin, wav_p, vout, fps=25)
    elif args.json:
        stem = args.stem or os.path.splitext(os.path.basename(args.json))[0]
        wav_p = os.path.join(AUDIO_DIR, f"{stem}.wav")
        synthesize_fpv_wav(args.json, wav_p)
        if args.video_in and os.path.exists(args.video_in):
            vout = next_render_path("videos", stem, "mp4")
            mux_audio_into_mp4(args.video_in, wav_p, vout, fps=25)


if __name__ == "__main__":
    main()
