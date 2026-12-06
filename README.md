# DIY ESP32-S3 FPV Quadcopter — Single-Source-of-Truth Digital Twin

![Flight Certification](https://img.shields.io/badge/Flight%20Certification-6%2F6%20PASS-brightgreen)
![C++17](https://img.shields.io/badge/Flight%20Core-C%2B%2B17%20Zero--Heap-blue)
![ESP32-S3](https://img.shields.io/badge/Target-ESP32--S3%20%2B%20Wi--Fi%20HIL-orange)
![Blender 5.1](https://img.shields.io/badge/Digital%20Twin-Blender%205.1%20Cycles%20OptiX-blueviolet)

A modular, scratch-built **C++17 FPV quadcopter flight controller & 6-DoF Digital Twin** where the **exact same flight control library (`lib/flight_core/`)** runs on a \$7 **ESP32-S3** microcontroller *and* inside a real-time 6-DoF rigid-body simulator driving live Hardware-in-the-Loop (HIL) mirroring and path-traced Cycles OptiX renders in Blender 5.1.

- **Complete Piece-by-Piece User Manual (All 37 Part Groups `D-01`–`D-37`):** [`USER_MANUAL.md`](USER_MANUAL.md) | Printable PDF: [`ESP32_S3_FPV_Drone_Complete_Manual.pdf`](ESP32_S3_FPV_Drone_Complete_Manual.pdf)
- **Interactive 3D Models on Sketchfab (Free CC BY 4.0 Downloads, 9 Interactive 3D Annotations Each):**
  - **FreeCAD Parametric Assembly `(CAD)`:** https://sketchfab.com/3d-models/esp32-s3-35-fpv-quadcopter-cad-31033ad36ab442998770eceb3c1be2b3
  - **Blender Digital Twin `(Blender)`:** https://sketchfab.com/3d-models/esp32-s3-35-fpv-quadcopter-blender-0c1b62afd65a48caa55ac5fee5b18a7b ([`https://skfb.ly/pRnpX`](https://skfb.ly/pRnpX))
- **Parametric FreeCAD 26.3 CAD, STEP AP214 & Vector A3 Blueprints:** [`hardware/freecad/Drone.FCStd`](hardware/freecad/Drone.FCStd) · [`hardware/freecad/Drone.step`](hardware/freecad/Drone.step) · [`hardware/freecad/Drone_Blueprints.pdf`](hardware/freecad/Drone_Blueprints.pdf) · Exploded & Ortho Renders + 360° Turntable in [`hardware/freecad/renders/`](hardware/freecad/renders/)
- **Standalone 3D Models (`.glb`, uncompressed glTF 2.0, CC BY 4.0):** [`hardware/ESP32_S3_FPV_Quadcopter_CAD.glb`](hardware/ESP32_S3_FPV_Quadcopter_CAD.glb) (156 FreeCAD CAD parts) · [`hardware/ESP32_S3_FPV_Quadcopter.glb`](hardware/ESP32_S3_FPV_Quadcopter.glb) (249 Blender meshes)
- **3D-Printable & CNC Hardware:** [`hardware/stl/`](hardware/stl/) (`carbon_frame_35inch_plates.stl`, TPU arm skids, camera cage & antenna mount)

![Exploded FreeCAD 3.5-inch ESP32-S3 FPV Quadcopter Assembly](hardware/freecad/renders/drone_exploded.png)

> **Note:** If your goal is simply to fly reliably right away rather than learn/write flight firmware, standard STM32 flight controllers running **Betaflight** or **iNav** are safer and more battle-tested. This codebase is built for learning, control-systems research, and custom microcontroller FPV builds.

---

## Automated Flight Certification Suite (`CERT-1` – `CERT-6`)

Every push and pull request runs the full unit test suite and 6-DoF realism certification gauntlet ([`ci/flight-certification.yml`](ci/flight-certification.yml) — copy into `.github/workflows/` to activate GitHub Actions) on Linux and Windows:

| Check | Test Case | Measured Telemetry | Certification Limit | Status |
|---|---|---|---|---|
| **CERT-1** | Takeoff Overshoot & Hover Settle | `overshoot=9.2%, settle=2.07s, drift=0.18m` | overshoot < 18%, settle < 2.2s, drift < 0.25m | **PASS** |
| **CERT-2** | Vib + Sweeping Resonance + 4 m/s Wind + Sag | `max_alt=2.30m, min_vbat=15.02V, settle=(R=0.45,P=2.17 deg)` | alt 1.4–3.2 m, vbat 13–15.8 V, att err < 6° | **PASS** |
| **CERT-3** | 10 m/s Crosswind Gust Rejection | `peak_tilt=1.07 deg, min_alt=2.66m, recovery_err=0.57 deg` | peak_tilt < 20°, min_alt > 1.4 m, recovery < 5° | **PASS** |
| **CERT-4** | Propwash Descent & Ground Effect | `max_alt=3.68m, final_alt=0.12m, final_tilt=0.11 deg` | max_alt > 2.5 m, final_alt < 0.35 m, tilt < 8° | **PASS** |
| **CERT-5** | CRSF Link-Loss Failsafe Cut | `failsafe_latency=251ms, post_cut_motor=0.0000` | latency ≤ 255 ms, motor < 0.01 | **PASS** |
| **CERT-6** | Mid-Air M2 Motor Loss 3-Motor Recovery | `detect=77ms (M2), max_tilt=36.9 deg, landed=YES (vz=0.33 m/s)` | detect < 250 ms, max_tilt < 48°, upright vz < 2.2 m/s | **PASS** |

---

## Flagship Engineering Capabilities

### 1. Mid-Air Single-Motor Failure Recovery & Ghost PID Comparison
- **Fault-Tolerant 3-Motor Relaxed-Hover Control (`lib/flight_core/fault_tolerant.*`):** Detects single-motor/propeller loss in **77 ms** directly from coupled roll/pitch/yaw gyro divergence, sacrifices yaw authority into a stabilized spin using a spin-safe gravity-vector attitude estimator (`lib/flight_core/filters.*`), and executes a controlled upright touchdown (`0.33 m/s`).
- **Blender Visual Proof:** Detached `M2_FR` propeller tumbles away under gravity while translucent cyan thrust cones visualize the diagonal 3-motor hover load (`renders/images/render_failure_midair.png`, `renders/videos/fpv_failure_recovery.mp4`).
- **Ghost PID Comparison (`renders/images/render_ghost_pid.png`):** Flies **Tuned** (hero), **Oscillating** (crimson ghost), and **Sluggish** (cyan ghost) controllers simultaneously through the exact same gate course.

### 2. Aerospace Telemetry Split-Screen & 3D Physics Overlays
- **Synchronized Chase + Onboard 12mm FPV PiP (`blender/compose_telemetry_showcase.py`):** Composites `ChaseCam` (with live motor thrust cones and `< 0.75 m` ground-effect downwash rings) alongside the onboard `FPV_Cam` feed with a live **Betaflight-style OSD** (artificial horizon, 4-motor thrust bars, 4S LiPo sag, live P/I/D bars, dynamic notch Hz, wind speed) into `renders/videos/fpv_telemetry_showcase.mp4` and `renders/images/render_telemetry_osd.png`.

### 3. 500 Hz Binary Blackbox Logger & Sim-to-Real Ghost Replay
- **Zero-Heap 64-byte CRC16 Blackbox (`lib/flight_core/blackbox.*`):** Encodes/decodes 250–500 Hz RC sticks, raw/filtered gyro, attitude, motors, Vbat, dynamic notch Hz, and fault flags (`sim/sample_real_flight.bbl` + `.csv`).
- **Quantitative Sim-to-Real Gap (`renders/images/sim2real_gap_report.png`, `renders/images/render_sim2real_ghost.png`):** Replays decoded blackbox stick inputs through the nominal digital twin to measure Attitude RMSE (`1.68°`), Motor RMSE (`0.0077`), and 3D divergence side-by-side in Blender.

### 4. ESP32-S3 Real-Time Dynamic FFT Notch & Zero-Cable Wi-Fi HIL
- **128-pt Dynamic FFT Notch Filter (`lib/flight_core/dynamic_notch.*`):** Tracks sweeping motor/frame resonance (`110–380 Hz`) at 62.5 Hz spectral refresh with parabolic peak interpolation (optional `esp-dsp` SIMD hook on ESP32-S3), visualized before/after in `renders/images/fft_notch_waterfall.png`.
- **ESP32-S3 Wi-Fi HIL & Browser PID Tuner (`src/wifi_hil.*`, `tools/hil_bridge.py`, `blender/blender_hil_mirror.py`):** Hosts a zero-cable browser PID tuner + live 128-pt FFT spectrum dashboard (safety-locked when armed) and streams 50 Hz UDP telemetry on port `9877` directly into Blender to mirror live board tilt, prop spin, and thrust cones.

### 5. Autonomous SE(3) Gate Racing, Relay Auto-Tune, Synthesized Audio & Printable Hardware
- **Minimum-Snap SE(3) Autonomous Gate Racer (`lib/flight_core/trajectory.*`, `sim/sim_advanced_scenarios.cpp`):** Threads all three air-gates within `0.41–0.46 m`, executes a full **360° Acro backflip** (`min_cos = -1.00`), and lands within `0.27 m` of `LZ-2` (`renders/images/render_autonomous_powerloop.png`, `renders/videos/fpv_autonomous_race_audio.mp4`).
- **Online Åström–Hägglund Relay PID Auto-Tuner (`lib/flight_core/autotune.*`):** Injects bounded limit-cycle pulses to identify ultimate gain $K_u$ and period $T_u$ and computes damped FPV gains automatically (`renders/images/render_autotune_comparison.png`).
- **Physically Modeled 4-Motor Stereo FPV Audio (`tools/synth_fpv_audio.py`):** Synthesizes 48 kHz stereo 3-blade harmonics, 1404 BLDC electrical whine, Doppler shift, wind rush, and the mid-air M2 polycarbonate prop-snap SFX muxed into `renders/videos/*_audio.mp4`.
- **Zero-Dependency USB-HID RadioMaster & Xbox Controller Support (`tools/gamepad_input.py`):** Fly the exact C++17 flight core in `tools/hil_bridge.py` or `blender/blender_wasd_fly.py` using a RadioMaster Pocket/Boxer/TX16S (EdgeTX USB-HID) or XInput gamepad.
- **Hardware-Ready Firmware & 3D-Printable STLs:** Adds ESP32-S3 RMT **DShot300** (`src/dshot_output.*`, `lib/flight_core/dshot.hpp`), **NVS Flash** PID persistence (`src/config_store.*`), **250 Hz LittleFS `.bbl`** blackbox recording (`src/blackbox_storage.*`), and millimeter-scaled `.stl` exports in `hardware/stl/` (`blender/export_printable_stls.py`).
- **Versioned Render Outputs (`blender/render_paths.py`):** All stills and videos save to `renders/images/` and `renders/videos/` with automatic `_v002`, `_v003`, ... versioning so earlier showcases are never overwritten.

### 6. Playable Real-Time UPBGE 0.50 FPV Simulator (`Play_FPV_Sim.bat`)
- **60 FPS Playable Simulator (`upbge_game/fpv_drone_game.blend` + `upbge_game/fpv_game_runtime.py`):** Double-click **`Play_FPV_Sim.bat`** (or pass `--fullscreen`) to launch the standalone UPBGE 0.50 EEVEE game powered directly by your compiled C++17 `flight_core_sim.dll`.
- **In-Game Features:** Live Betaflight-style GPU/BLF HUD (altitude, speed, 4S LiPo sag, Dynamic FFT Notch Hz, artificial horizon in FPV view, 4-motor thrust bars), live synthesized 4-motor audio + prop-snap & gate-chime SFX (`aud`), 3-gate racing lap timer + `LZ-2` landing finish, live camera switching (`ChaseCam` / `FPV_Cam` / `PadShowcaseCam`), on-demand **M2 propeller detachment** (`M`), **online Relay PID Auto-Tune** (`U`), and automatic **WASD or RadioMaster USB-HID / Xbox controller** support.
- **Standalone `.exe` Export:** Open `Open_UPBGE_Editor.bat` -> *File -> Export -> Save As Game Engine Runtime* to distribute as a standalone Windows `.exe` (keep `upbge_game/flight_core_sim.dll`, `upbge_game/fpv_game_runtime.py`, and `tools/gamepad_input.py` alongside it).

---

## 1. Recommended Beginner Hardware (3"–3.5" Micro Freestyle Build)

A **3–3.5" sub-250g build** is ideal for a first custom FPV drone: cheaper, quieter, less fragile in crashes, and much safer to test than a 5" quad.

| Component | Recommended Spec / Example | Notes |
|---|---|---|
| **MCU (Flight Controller)** | **ESP32-S3 DevKitC-1** | Dual-core 240 MHz, native USB-CDC, Wi-Fi SoftAP HIL, hardware LEDC PWM |
| **IMU Sensor** | **ICM-42688-P** (SPI) or **MPU6050** (I2C) | MPU6050 works for bench/first hover; ICM-42688-P is far better with prop vibration |
| **Frame** | 3" or 3.5" carbon freestyle frame (e.g., Apex 3", BabyApe/Crux35 style) | Mount IMU with soft silicone standoffs/foam tape to reduce motor noise |
| **4-in-1 ESC** | 20–35A BLHeli_S / Bluejay / AM32 4-in-1 ESC | Supports OneShot125 (default) or 400 Hz PWM; includes 5V BEC or use external 5V BEC |
| **Motors (x4)** | 1404 ~3800KV (4S) or 1505 ~2600KV (4S/6S) | Match KV to battery cell count and 3"–3.5" tri-blade props |
| **RC Receiver & Radio** | **ExpressLRS (ELRS) 2.4 GHz** Nano RX (e.g., RadioMaster RP1) + RadioMaster Pocket/Boxer | Uses **CRSF** over UART at `420000` baud |
| **FPV Video (Analog)** | Analog FPV Camera (Caddx Ratel 2) + 5.8 GHz VTX (Rush Tank / TBS Unify) + 5.8 GHz Goggles | Wires Camera -> VTX directly (no FC code needed for basic video) |
| **Battery** | 3S or 4S 650–850 mAh LiPo + XT30 | Add a 100k / 10k resistor divider to `kPinVbatAdc` for voltage monitoring |

---

## 2. Wiring & Quad-X Motor Layout

```text
        Front (+X)
   M4 (CCW)     M2 (CW)
        \       /
         \     /
          \   /
          /   \
         /     \
        /       \
   M3 (CW)      M1 (CCW)
         Rear (-X)
```

- **Body Axes (FRD):** `+X` Forward, `+Y` Right, `+Z` Down.
- Check `remap_mpu6050_to_frd()` / `remap_icm_to_frd()` in `src/` if your IMU breakout is rotated.

| Signal | ESP32-S3 GPIO | Connects To |
|---|---|---|
| I2C SDA / SCL (`USE_MPU6050`) | `GPIO 8` / `GPIO 9` | MPU6050 `SDA` / `SCL` (3.3V!) |
| SPI SCK / MISO / MOSI / CS (`USE_ICM42688`) | `12 / 13 / 11 / 10` | ICM-42688-P SPI breakout (3.3V!) |
| Motor 1 (Rear-Right, CCW) | `GPIO 4` | ESC Signal 1 |
| Motor 2 (Front-Right, CW) | `GPIO 5` | ESC Signal 2 |
| Motor 3 (Rear-Left, CW) | `GPIO 6` | ESC Signal 3 |
| Motor 4 (Front-Left, CCW) | `GPIO 7` | ESC Signal 4 |
| CRSF RX / TX | `GPIO 18` / `GPIO 17` | ELRS RX `TX` / `RX` (crossed!) |
| Battery Voltage ADC | `GPIO 1` | 100k / 10k resistor divider (max 3.3V at pin!) |

---

## 3. Building, Testing, HIL & Blender Workflows

### Build & Run Unit Tests + Flight Certification Gauntlet (CMake)
```powershell
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure -V
.\build\Release\sim_stress_test.exe --report-json sim/certification_report.json --report-md sim/certification_report.md
```

### Generate All Digital Twin Scenarios & Analysis Charts
```powershell
.\build\Release\quad_sim.exe blender/flight_sim_data.json
.\build\Release\sim_scenarios.exe .
python sim/generate_fft_waterfall.py
```

### Launch Live Browser PID Tuner & Blender HIL Mirror
```powershell
python tools/hil_bridge.py                 # Opens web PID tuner + FFT at http://127.0.0.1:8765 & streams UDP :9877
# In Blender with blender/fpv_drone_sim.blend open:
# Run blender/blender_hil_mirror.py (or install as Add-on -> N-panel -> FPV HIL)
```

### Render Blender 5.1 Cycles OptiX Showcases
```powershell
$bl = if ($env:BLENDER_EXE) { $env:BLENDER_EXE } else { "blender" }
& $bl --factory-startup --background --python blender/build_showcase_scenarios.py -- --scenario failure
& $bl --factory-startup --background --python blender/build_showcase_scenarios.py -- --scenario ghost_pid
& $bl --factory-startup --background --python blender/build_showcase_scenarios.py -- --scenario sim2real
& $bl --factory-startup --background --python blender/build_showcase_scenarios.py -- --scenario telemetry
python blender/compose_telemetry_showcase.py
```

### Flash ESP32-S3 Firmware (PlatformIO)
```powershell
pio run -e esp32s3 -t upload       # Minimal flight controller
pio run -e esp32s3_hil -t upload   # Flight controller + Wi-Fi SoftAP PID Tuner & UDP HIL mirror
pio device monitor -b 115200
```

---

## 4. Mandatory Bench Safety Checklist (Before Putting Props On!)
1. **Never attach propellers** during USB testing, CLI `motor_test`, Wi-Fi HIL bench mirroring, or first radio checks.
2. Verify ESC ground shares common ground with the ESP32-S3.
3. In the Serial Monitor (`115200` baud), run `imu` and tilt the frame:
   - Tilt **right wing down** -> `Att R` must go **positive** (`+`).
   - Tilt **nose up** -> `Att P` must go **positive** (`+`).
4. Run `rc` and confirm AETR channels (`CH1=Roll`, `CH2=Pitch`, `CH3=Throttle`, `CH4=Yaw`, `CH5=Arm`, `CH6=Angle`).
5. Run `motor_test <1-4> 8` (with props OFF) to verify each motor matches the Quad-X corner and spins in the correct CCW/CW direction.
6. Test **failsafe** with props OFF: arm at zero throttle, turn off your radio transmitter, and confirm all motors stop within 250 ms.
