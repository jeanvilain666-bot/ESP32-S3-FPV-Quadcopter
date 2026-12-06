# DIY ESP32-S3 3.5" FPV Quadcopter — Complete Engineering, Assembly & Operations User Manual

> **Document Revision:** 1.0  
> **Platform:** 3.5-inch Sub-250g Freestyle Quad-X FPV Drone (`ESP32-S3` + `ICM-42688-P` / `MPU6050` + 6-DoF Digital Twin)  
> **Companion PDF:** [`ESP32_S3_FPV_Drone_Complete_Manual.pdf`](ESP32_S3_FPV_Drone_Complete_Manual.pdf) | **A3 CAD Blueprints:** [`hardware/freecad/Drone_Blueprints.pdf`](hardware/freecad/Drone_Blueprints.pdf)  
> **Parametric CAD & STEP:** [`hardware/freecad/Drone.FCStd`](hardware/freecad/Drone.FCStd) · [`hardware/freecad/Drone.step`](hardware/freecad/Drone.step)  
> **3D Digital Twin:** [`hardware/ESP32_S3_FPV_Quadcopter.glb`](hardware/ESP32_S3_FPV_Quadcopter.glb) · [Sketchfab Interactive 3D](https://sketchfab.com/3d-models/esp32-s3-35-fpv-quadcopter-digital-twin-0c1b62afd65a48caa55ac5fee5b18a7b) · [`blender/fpv_drone_sim.blend`](blender/fpv_drone_sim.blend)

![Exploded 3.5-inch ESP32-S3 FPV Quadcopter](hardware/freecad/renders/drone_exploded.png)

---

## Table of Contents
1. [System Overview & Key Specifications](#1-system-overview--key-specifications)
2. [Complete Piece-by-Piece Component Catalog (Every Part Explained)](#2-complete-piece-by-piece-component-catalog-every-part-explained)
   - [2.1 Airframe & Structural Chassis (D-01 to D-09)](#21-airframe--structural-chassis-d-01-to-d-09)
   - [2.2 Propulsion & Aerodynamics (D-10 to D-16)](#22-propulsion--aerodynamics-d-10-to-d-16)
   - [2.3 Power & Electronics Stack (D-17 to D-25)](#23-power--electronics-stack-d-17-to-d-25)
   - [2.4 FPV Vision, RF Telemetry & Lighting (D-26 to D-32)](#24-fpv-vision-rf-telemetry--lighting-d-26-to-d-32)
   - [2.5 Battery & High-Current Power Harness (D-33 to D-37)](#25-battery--high-current-power-harness-d-33-to-d-37)
3. [3D-Printable & CNC Hardware Fabrication Guide](#3-3d-printable--cnc-hardware-fabrication-guide)
4. [Electrical Wiring Diagram & GPIO Pinout](#4-electrical-wiring-diagram--gpio-pinout)
5. [Step-by-Step Mechanical & Electronics Assembly](#5-step-by-step-mechanical--electronics-assembly)
6. [Flight Controller Firmware Architecture (`lib/flight_core/`)](#6-flight-controller-firmware-architecture-libflight_core)
7. [Bench Safety, Calibration & First-Flight Commissioning](#7-bench-safety-calibration--first-flight-commissioning)
8. [Digital Twin, Wi-Fi HIL Tuner & Playable UPBGE 0.50 Simulator](#8-digital-twin-wi-fi-hil-tuner--playable-upbge-050-simulator)
9. [Troubleshooting & Maintenance Schedule](#9-troubleshooting--maintenance-schedule)

---

## 1. System Overview & Key Specifications

This manual documents every mechanical, electrical, aerodynamic, and software component of the **DIY ESP32-S3 3.5" FPV Quadcopter Digital Twin**. The aircraft is engineered around a **Single-Source-of-Truth** architecture: the exact zero-heap C++17 flight control core (`lib/flight_core/`) that runs at **1,000 Hz** on a \$7 ESP32-S3 microcontroller also executes identically inside the C++ 6-DoF rigid-body simulator, the automated CI flight-certification suite (`CERT-1`–`CERT-6`), the Blender 5.1 Cycles visualization pipeline, and the 60 FPS playable UPBGE 0.50 game engine.

| Parameter | Specification | Notes |
|---|---|---|
| **Airframe Class** | 3.5" True-X Micro Freestyle (`165 mm` diagonal wheelbase) | `±58.5 mm` motor X/Y spacing (`arm_len = 82.7 mm`) |
| **Target All-Up Weight (AUW)** | **~235–248 g** (with 4S 850 mAh LiPo) | Sub-250 g micro freestyle class |
| **Frame Structure** | 3K Twill Carbon Fiber (`3.6 mm` arms, `2.8 mm` bottom, `2.0 mm` top) | CNC-milled plates + 6× red anodized 7075-T6 standoffs |
| **Flight Controller** | **ESP32-S3** Dual-Core 240 MHz + 1,000 Hz Zero-Heap C++17 Core | Native USB-C, NVS PID flash, 250 Hz LittleFS `.bbl` blackbox |
| **IMU Sensor** | **ICM-42688-P** (SPI, primary) or **MPU6050** (I2C, bench fallback) | Soft-mounted on TPU vibration-isolation grommets |
| **ESC Stack** | 20–35A 4-in-1 BLHeli_S / Bluejay / AM32 (`30 × 30 mm` PCB) | RMT **DShot300**, OneShot125, or 400 Hz PWM |
| **Motors & Props** | 4× **1404 ~3800 KV** BLDC + **3.5" (Ø89 mm)** tri-blade airfoil props | M1/M4 CCW, M2/M3 CW (Quad-X Betaflight order) |
| **Battery** | **4S 850 mAh LiPo** (14.8 V nom / 16.8 V full) + XT30 + 1000 µF ESR cap | Top-mounted on anti-slip pad with Kevlar strap |
| **RC Link & Failsafe** | **ExpressLRS (ELRS) 2.4 GHz** CRSF @ `420,000` baud | `250 ms` hard motor-cut failsafe (`CERT-5: 251 ms`) |
| **FPV Video System** | Analog **Caddx Ratel 2** (20° uptilt) + 5.8 GHz VTX + RHCP Lollipop | Zero-latency analog link; Betaflight-style OSD in digital twin |
| **Control & Safety Suite** | 128-pt Dynamic FFT Notch (`110–380 Hz`) + 3-Motor Failure Recovery | Detects M2 loss in **77 ms**; upright touchdown at `0.33 m/s` |

---

## 2. Complete Piece-by-Piece Component Catalog (Every Part Explained)

Every single modeled piece in [`blender/fpv_drone_sim.blend`](blender/fpv_drone_sim.blend) and [`hardware/ESP32_S3_FPV_Quadcopter.glb`](hardware/ESP32_S3_FPV_Quadcopter.glb) is itemized below with its exact part code, Blender object name, dimensions, material, quantity, and functional role.

### 2.1 Airframe & Structural Chassis (D-01 to D-09)

| ID | Part Name (`CAD / Blender Object`) | Qty | Dimensions & Material | Engineering Purpose & How It Works |
|---|---|---|---|---|
| **D-01** | **Main Bottom Chassis Plate** (`BottomPlate`) | 1 | `104 × 44 × 2.8 mm` · 3K Twill Carbon Fiber | Primary load-bearing structural backbone of the quadcopter. Anchors the four carbon arms, electronics stack grommets, lower camera cage, and rear antenna block while resisting bending under hard freestyle dives. |
| **D-02** | **Lower Center Brace Plate** (`CenterBracePlate`) | 1 | `36 × 30 × 2.0 mm` · 3K Twill Carbon Fiber | Clamps the root overlap of all four arms beneath `BottomPlate`, doubling torsional stiffness around the center electronics stack and preventing arm flex from injecting low-frequency resonance into the IMU. |
| **D-03** | **Top Deck Plate** (`TopPlate`) | 1 | `96 × 38 × 2.0 mm` · 3K Twill Carbon Fiber | Forms the upper flange of the frame's box-section truss (`24.5 mm` above `BottomPlate`). Supports the 4S LiPo battery, battery strap, and top mounting tab of the VTX antenna while protecting the ESP32-S3 stack during inverted crashes. |
| **D-04** | **Anti-Slip Battery Grip Pad** (`BatteryGripPad`) | 1 | `62 × 26 × 1.6 mm` · High-Friction Silicone Rubber | Bonded to the upper face of `TopPlate`. Provides high shear friction against the LiPo shrink-wrap so the battery cannot eject forward or sideways during 10+ G freestyle snap rolls or hard landings. |
| **D-05** | **Knurled Aluminum Standoffs & Collars** (`Standoff_*`, `StandoffCollarT_*`) | 6 | `Ø4.8 × 22.5 mm` (+ `Ø5.6 mm` top collar) · Anodized Red 7075-T6 Al | Six precision M3 female-threaded spacers (front, mid, and rear pairs) setting the `24.5 mm` vertical bay height between `BottomPlate` and `TopPlate` and transferring crash impacts evenly across both carbon decks. |
| **D-06** | **Titanium / Steel M3 Frame Bolts** (`BoltTop_*`, `BoltBot_*`) | 12 | `M3` socket-head (`Ø3.6 mm` head) · Stainless / Grade-5 Ti | Fastens top and bottom carbon plates into the six aluminum standoffs. Always assemble with medium-strength blue threadlocker (Loctite 243) so high-RPM motor vibration cannot back out screws in flight. |
| **D-07** | **Tapered Quad-X Motor Arms** (`Arm_M1_RR` .. `Arm_M4_FL`) | 4 | `82.7 mm` motor radius × `3.6 mm` thick · 3K Twill Carbon Fiber | Four diagonal cantilevered beams (`±45°`, `±135°`) tapered from `14.4 mm` root width to `10.4 mm` mid-span and flared to a protective `20.4 mm` motor-guard tip. High in-plane stiffness keeps structural resonance above `180 Hz` for clean PID tuning. |
| **D-08** | **TPU Arm Skid Bumpers** (`Skid_M1_RR` .. `Skid_M4_FL`) | 4 | `Ø18.4–21.2 × 8.2 mm` · 95A Tangerine TPU (`tpu_arm_skid_bumper.stl`) | Slip-on flexible landing feet & impact bumpers beneath each motor pod. Absorb tarmac touchdown energy, shield carbon arm tips from delamination, and keep motor mounting screws elevated off concrete/grass. |
| **D-09** | **Motor-Wire Retention Zip-Ties** (`ZipTie_M*`) | 8 | `2.6 × 13.2 × 6.2 mm` loop · Nylon (2 per arm) | Secures the three silicone motor phase leads flat along the top of each carbon arm (`42%` and `68%` span) so loose wires can never lift into the spinning tri-blade propeller disc. |

### 2.2 Propulsion & Aerodynamics (D-10 to D-16)

| ID | Part Name (`CAD / Blender Object`) | Qty | Dimensions & Material | Engineering Purpose & How It Works |
|---|---|---|---|---|
| **D-10** | **1404 BLDC Motor Base & Mount Bolts** (`M*_Base`, `M*_Bolt_0..3`) | 4 bases + 16 bolts | `Ø17.6 × 2.2 mm` CNC base + 4× `M2` bolts · Gunmetal 7075 Al / Steel | Bolts each brushless motor onto its carbon arm tip using a standard `9 × 9 mm` (or `12 × 12 mm`) M2 pattern. Bolt length must clear the stator windings underneath by ≥ 1.0 mm to prevent shorting the motor coils. |
| **D-11** | **12-Slot Copper Stator Windings** (`M*_Coil_0..11`) | 48 (12/motor) | `Ø3.2 × 4.6 mm` coils @ `5.8 mm` stator pitch · Enameled Copper (`3800 KV`) | Stationary electromagnetic core energized in three-phase commutation sequence by the 4-in-1 ESC. Produces high torque-to-weight ratio for rapid sub-30 ms attitude corrections on a 3.5" prop. |
| **D-12** | **Slotted CNC Rotating Rotor Bell** (`M*_BellLowerRing`, `BellMidRing`, `BellTopSilver`, `BellCrown`, `Spoke_0..5`) | 4 assemblies | `Ø19.4 mm` OD × `7.5 mm` height · Anodized Red Al + Machined Steel Ring | Houses the permanent N52H arc magnets that rotate around the copper stator. Open top-spoke & chamfered-ring geometry pumps cooling air across the windings while minimizing rotational inertia. |
| **D-13** | **Hardened Motor Shaft** (`M*_Shaft`) | 4 | `Ø3.6 mm` boss / `1.5–5 mm` prop shaft · Hardened Alloy Steel | Concentrically links the rotating rotor bell to the propeller hub via precision bearings inside the stator base. |
| **D-14** | **3.5" Tri-Blade Airfoil Propeller Blades** (`M*_Prop_Blades`) | 4 (12 blades) | `Ø89.0 mm` (`R = 44.5 mm`), 7-station twisted airfoil (`30°` root → `11°` tip) · Translucent Emerald Polycarbonate | Generates upward lift and reactive yaw torque. **M1 (Rear-Right)** & **M4 (Front-Left)** spin **CCW**; **M2 (Front-Right)** & **M3 (Rear-Left)** spin **CW** (props-in Quad-X layout) to cancel net reaction torque in hover. |
| **D-15** | **Propeller Center Hub** (`M*_Prop_Hub`) | 4 | `Ø11.2 × 5.2 mm` · Injection-Molded Polycarbonate | Joins all three swept blades symmetrically around the motor shaft axis and transfers torque without slipping under instant full-throttle punchouts. |
| **D-16** | **Propeller Hex Locknut / Spinner** (`M*_Prop_SpinnerNut`) | 4 | `M5` / `T-Mount` hex locknut (`Ø5.6 × 3.2 mm`) · Stainless Steel | Clamps the propeller hub tightly against the motor bell crown to eliminate prop-slip during aggressive braking and reverse-pitch maneuvers. |

### 2.3 Power & Electronics Stack (D-17 to D-25)

| ID | Part Name (`CAD / Blender Object`) | Qty | Dimensions & Material | Engineering Purpose & How It Works |
|---|---|---|---|---|
| **D-17** | **Vibration-Isolation Stack Grommets & Nuts** (`StackGrommet_*`, `StackNut_*`) | 4 + 4 | `Ø4.4 × 16.0 mm` sleeves (`20 × 20 mm` pattern) · 95A TPU + M2 Steel Nuts | Mechanically decouples the 4-in-1 ESC and ESP32-S3 flight controller from high-frequency carbon frame vibrations, reducing raw gyro noise before it ever reaches the Dynamic FFT Notch filter. |
| **D-18** | **4-in-1 20–35A Brushless ESC PCB** (`ESC_4in1_PCB`) | 1 | `30 × 30 × 2.0 mm` · Matte Black Multi-Layer High-Copper PCB | Houses four independent 3-phase BLDC speed controllers on one compact lower stack board (`z = +4.8 mm` above bottom plate). Accepts DShot300 or OneShot125 commands from ESP32-S3 GPIOs `4, 5, 6, 7`. |
| **D-19** | **Power MOSFET Arrays & Motor Solder Pads** (`ESC_FET_*`, `ESC_Pad_*`) | 48 FETs + 12 pads | `3.0 × 2.6 mm` DFN MOSFETs + tinned copper pads · Silicon / Lead-Free Solder | High-current half-bridge switching transistors (12 per motor channel) delivering up to 35 A burst per motor with minimal `Rds(on)` heat dissipation. |
| **D-20** | **Silicone 3-Phase Motor Leads** (`MotorWire_M*_0..2`) | 12 (3/motor) | `Ø1.7 mm` (`20–22 AWG`) · Flexible Silicone-Insulated Stranded Copper | Carries high-frequency switched 3-phase power from the ESC corner pads along each carbon arm to the four 1404 motors. Swapping any two of the three wires reverses motor spin direction if needed. |
| **D-21** | **Low-ESR Input Filter Capacitor** (`ESC_CapBody`, `ESC_CapTop`, `ESC_CapGoldStripe`) | 1 | `Ø8.4 × 12.5 mm` (`470–1000 µF 35V`) · Aluminum Electrolytic | Soldered directly across the ESC `VBAT+ / GND` input pads at the rear of the stack. Absorbs inductive back-EMF voltage spikes from rapid motor braking, protecting the ESP32-S3 regulator and eliminating analog FPV video lines. |
| **D-22** | **ESP32-S3 Flight Controller PCB & Pin Headers** (`FC_ESP32S3_PCB`, `FC_HeaderGold_*`) | 1 | `38 × 26 × 1.8 mm` · Cobalt-Blue FR-4 PCB + Gold-Plated Headers | Upper stack board (`z = +12.2 mm` above bottom plate). Runs the 1,000 Hz C++17 attitude/rate PID loop, Dynamic FFT Notch, 3-motor failure detector, CRSF parser, NVS parameter storage, LittleFS blackbox, and Wi-Fi HIL server. |
| **D-23** | **ESP32-S3 Dual-Core MCU & RF Shield Can** (`ESP32_RF_Can`) | 1 | `16 × 14 × 2.6 mm` · Nickel-Silver EMI Shield over Dual-Core 240 MHz SoC | Executes `lib/flight_core/` deterministically with zero dynamic heap allocation on Core 1 while Core 0 serves the 2.4 GHz Wi-Fi SoftAP browser PID tuner and 50 Hz UDP Blender HIL stream. |
| **D-24** | **6-Axis MEMS Gyro/Accel IMU** (`IMU_ICM42688`) | 1 | `4.2 × 4.2 × 1.0 mm` LGA package · **ICM-42688-P** (SPI) or MPU6050 (I2C) | Measures 3-axis angular velocity (`°/s`) and linear acceleration (`g`) aligned to body **FRD** axes (`+X` Forward, `+Y` Right, `+Z` Down). Feeds the spin-safe gravity-vector attitude estimator and rate PID controller. |
| **D-25** | **USB-C Port & Flight Status LEDs** (`FC_USB_C`, `LED_FC_Power`, `LED_FC_Status`) | 1 port + 2 LEDs | `7.6 × 9.0 × 3.2 mm` USB-C + Green Power & Cyan Status SMD LEDs | Side-accessible USB-C port for firmware flashing (`PlatformIO`), `115200` baud CLI bench calibration (`imu`, `rc`, `motor_test`), and blackbox `.bbl` log downloads; dual SMD LEDs confirm 3.3V power and arming/fault state. |

### 2.4 FPV Vision, RF Telemetry & Lighting (D-26 to D-32)

| ID | Part Name (`CAD / Blender Object`) | Qty | Dimensions & Material | Engineering Purpose & How It Works |
|---|---|---|---|---|
| **D-26** | **Carbon FPV Camera Side Plates** (`CamSidePlate_*`) | 2 | `26 × 23 × 1.8 mm` · 3K Twill Carbon Fiber | Vertical structural cheek plates flanking the nose bay (`y = ±12.5 mm`) that lock the camera pivot bolts at the pilot's chosen uptilt angle (`20°` nominal) and shield the lens housing in head-on gate collisions. |
| **D-27** | **TPU Camera Cage Bumper Mounts** (`CamMount_TPU_Top`, `CamMount_TPU_Bot`) | 2 | `18 × 28 × 4.2 mm` upper & `16 × 28 × 4.0 mm` lower · 95A TPU (`tpu_camera_cage_mount.stl`) | Flexible nose-guard cushions framing the FPV camera top and bottom to absorb frontal crash energy and prevent lens jello. |
| **D-28** | **Caddx Ratel 2 Analog FPV Camera & Optical Lens** (`CamHousing`, `CamLensBase`, `CamLensRedRing`, `CamLensBarrel`, `CamLensGlass`) | 1 assembly | `19 × 19 × 16 mm` micro cube + `Ø15.4 mm` multi-coated 2.1 mm wide-angle lens (tilted `+20°` up) | Captures low-latency (`< 10 ms`) analog FPV video for the pilot's 5.8 GHz goggles (and matches the `FPV_Cam` viewpoint in the Blender/UPBGE Digital Twin). Red anodized focus-lock ring holds infinity focus under vibration. |
| **D-29** | **Rear TPU Antenna & VTX Mount** (`RearAntennaMount_TPU`) | 1 | `14 × 26 × 18 mm` · 95A Tangerine TPU (`tpu_antenna_mount.stl`) | Clamps onto the two rear frame standoffs (`x = -48 mm`) and holds both the 5.8 GHz VTX SMA bulkhead and the 2.4 GHz ELRS dipole safely clear of the rear propellers. |
| **D-30** | **5.8 GHz VTX Lollipop Antenna & Gold SMA Connector** (`VTX_SMA_Nut`, `VTX_CoaxStem`, `VTX_LollipopHead`, `VTX_LollipopRing`) | 1 assembly | `Ø13.6 mm` omnidirectional head on `36 mm` semi-rigid coax (`20°` aft rake) | Transmits circularly polarized (RHCP) 5.8 GHz FPV video above the carbon frame & battery shadow zone for clean multipathing rejection around gates and trees. |
| **D-31** | **ExpressLRS 2.4 GHz Immortal-T Dipole Antenna** (`ELRS_Stem`, `ELRS_Dipole`, `ELRS_CenterBoot`) | 1 assembly | `64 mm` horizontal span (`Ø3.2 mm` coated elements) + TPU T-boot | Receives low-latency **CRSF** (`420,000` baud) control packets from a RadioMaster Pocket/Boxer/TX16S transmitter. Horizontal orientation maximizes link margin during pitched-forward freestyle flight. |
| **D-32** | **Rear Programmable Orientation LED Bar** (`RearLED_Bar`, `RearLED_*`) | 1 bar (4 LEDs) | `3.0 × 22.0 × 3.2 mm` PCB + 4 high-brightness crimson tail LEDs | Mounted at the rear tail (`x = -52 mm`) for line-of-sight (LOS) orientation tracking, chase-pilot visibility during group races, and visual arming/low-battery/fault indication. |

### 2.5 Battery & High-Current Power Harness (D-33 to D-37)

| ID | Part Name (`CAD / Blender Object`) | Qty | Dimensions & Material | Engineering Purpose & How It Works |
|---|---|---|---|---|
| **D-33** | **4S 850 mAh High-Discharge LiPo Pack** (`LiPo_4S_850`, `LiPo_AccentBand`, `LiPo_OrangeStripe`) | 1 | `64 × 28 × 21.5 mm` (`~95 g`) · 4-Cell `14.8 V` nominal (`16.8 V` full, `80C–120C`) | Primary energy store supplying high burst currents (`40–60 A`) for 4–6 minutes of freestyle flight. Monitored continuously by the ESP32-S3 via `GPIO 1` voltage divider (`100 kΩ / 10 kΩ`) for voltage-sag compensation and OSD warnings. |
| **D-34** | **Kevlar Battery Strap & Steel Buckle** (`BatteryStrap_Loop`, `BatteryStrap_Buckle`) | 1 | `15.5 mm` wide woven Kevlar/nylon loop + stainless cinch buckle | Loops beneath `TopPlate` and locks the LiPo tightly onto `BatteryGripPad`. Always verify snug cinching before arming so center-of-gravity (CG) never shifts mid-flight. |
| **D-35** | **XT30 High-Current Power Connector** (`XT30_Plug`) | 1 mated pair | `11.5 × 5.6 × 10.5 mm` · Keyed Yellow Nylon + Gold-Plated 2 mm Bullets | Polarity-keyed `30 A` continuous / `60 A` burst quick-disconnect coupling between the 4S LiPo battery and the 4-in-1 ESC power bus. |
| **D-36** | **16 AWG Silicone Power Leads & ESC Pigtail** (`BatLead_Red/Black`, `EscPigtail_Red/Black`) | 4 leads | `Ø3.4 mm` (`16 AWG`) · Red (`+VBAT`) & Black (`GND`) Silicone Wire | Routes main battery power cleanly from the rear of the pack down to the ESC main pads while kept short and tucked away from rear props (`M1`, `M3`). |
| **D-37** | **JST-XH 5-Pin Balance Lead** (`BalancePlug_JST`) | 1 | `12 × 6 × 5 mm` · White Nylon 5-Pin Header | Exposes individual cell voltages (`Cell 1–4`) for safe balance charging and field cell-checker inspection. **Always tuck the balance plug under the battery strap before flight** so a spinning propeller cannot sever it and short the pack. |

---

## 3. 3D-Printable & CNC Hardware Fabrication Guide

Ready-to-fabricate geometry files live in [`hardware/stl/`](hardware/stl/) (regenerated directly from the Blender digital twin via [`blender/export_printable_stls.py`](blender/export_printable_stls.py)):

| File | Manufacturing Process | Recommended Material & Settings |
|---|---|---|
| [`carbon_frame_35inch_plates.stl`](hardware/stl/carbon_frame_35inch_plates.stl) | 3-Axis CNC Router (water-bath or dust extraction) | **3K Matte Twill Carbon Fiber Sheet** (`3.6 mm` arms, `2.8 mm` bottom plate, `2.0 mm` top plate, `1.8 mm` cam plates). De-burr edges with 400-grit wet sandpaper so sharp carbon cannot slice silicone wire insulation. |
| [`tpu_arm_skid_bumper.stl`](hardware/stl/tpu_arm_skid_bumper.stl) | FDM 3D Print (print **4×**) | **95A TPU** · `0.20 mm` layer height · `3` walls · `35–40%` gyroid infill · No supports needed. |
| [`tpu_camera_cage_mount.stl`](hardware/stl/tpu_camera_cage_mount.stl) | FDM 3D Print | **95A TPU** · `0.16 mm` layer height · `3` walls · `30%` infill. |
| [`tpu_antenna_mount.stl`](hardware/stl/tpu_antenna_mount.stl) | FDM 3D Print | **95A TPU** · `0.16 mm` layer height · `4` walls · `50%` infill for firm SMA & Immortal-T retention. |

---

## 4. Electrical Wiring Diagram & GPIO Pinout

### Quad-X Motor Order & Spin Direction (FRD Body Frame: `+X` Forward, `+Y` Right, `+Z` Down)

```text
           Front (+X)
     M4 (CCW)       M2 (CW)
          \           /
           \  [CAM]  /
            +-------+
            | ESP32 |
            |  -S3  |
            +-------+
           /  [ANT]  \
          /           \
     M3 (CW)        M1 (CCW)
            Rear (-X)
```

### ESP32-S3 DevKitC-1 Pin Mapping (`src/config.hpp`)

| Function | ESP32-S3 GPIO | Connects To | Electrical Notes |
|---|---|---|---|
| **Motor 1 (Rear-Right, CCW)** | `GPIO 4` | 4-in-1 ESC `S1` | DShot300 (RMT) / OneShot125 / 400 Hz PWM |
| **Motor 2 (Front-Right, CW)** | `GPIO 5` | 4-in-1 ESC `S2` | Shared common ground with ESC `GND` |
| **Motor 3 (Rear-Left, CW)** | `GPIO 6` | 4-in-1 ESC `S3` | Shared common ground with ESC `GND` |
| **Motor 4 (Front-Left, CCW)** | `GPIO 7` | 4-in-1 ESC `S4` | Shared common ground with ESC `GND` |
| **IMU I2C (MPU6050 fallback)** | `GPIO 8` (SDA) / `GPIO 9` (SCL) | MPU6050 `SDA` / `SCL` | **3.3 V logic only** (`#define USE_MPU6050`) |
| **IMU SPI (ICM-42688-P primary)** | `GPIO 12` (SCK) / `13` (MISO) / `11` (MOSI) / `10` (CS) | ICM-42688-P breakout | **3.3 V logic only** (`#define USE_ICM42688`) |
| **ELRS CRSF Receiver** | `GPIO 18` (RX) / `GPIO 17` (TX) | ELRS Nano RX `TX` / `RX` | Crossed UART (`RX↔TX`), `420,000` baud |
| **Battery Voltage Sense (VBAT)** | `GPIO 1` (ADC) | `100 kΩ` (to VBAT+) / `10 kΩ` (to GND) divider | Scale = `11.0` (`16.8 V` → `1.53 V`, safe `< 3.3 V`) |
| **Status LED** | `GPIO 2` | Onboard / tail status indicator | Arming & fault blink codes |
| **5V Regulated Power** | `5V` + `GND` | ESC 5V BEC (or external 5V 2A BEC) | Never feed raw 4S (`16.8 V`) into ESP32-S3! |
| **FPV Video Loop** | Direct Analog | Caddx Ratel 2 `VID` → VTX `VID` (common `GND`) | Powers from regulated 5V or filtered VBAT per VTX spec |

---

## 5. Step-by-Step Mechanical & Electronics Assembly

1. **Dry-Fit Carbon Frame:** Sand carbon edges lightly, sandwich the four arms (`D-07`) between `BottomPlate` (`D-01`) and `CenterBracePlate` (`D-02`), and install the four `20 × 20 mm` M2 stack bolts upward with TPU grommets (`D-17`).
2. **Mount Motors & Route Phase Wires:** Press TPU skids (`D-08`) onto the four arm tips and bolt down the four 1404 motors (`D-10`–`D-13`) with blue Loctite. **Verify screw tips do not touch the copper stator windings.** Trim motor phase leads (`D-20`) cleanly to reach the 4-in-1 ESC corner pads and zip-tie (`D-09`) flat along each arm.
3. **Solder 4-in-1 ESC & Low-ESR Capacitor:** Pre-tin all ESC pads (`D-19`), solder the 12 motor leads, solder the `16 AWG` XT30 pigtail (`D-35`–`D-36`), and solder the `470–1000 µF 35V` low-ESR capacitor (`D-21`) with correct polarity (`-` stripe to `GND`). **Check with a multimeter in continuity mode across XT30 `+` and `-` — there must be NO dead short** (a brief capacitive beep is normal).
4. **Install ESP32-S3 Flight Controller & IMU:** Mount the ESP32-S3 FC (`D-22`–`D-25`) on top of the ESC via TPU grommets with the USB-C port facing outward for easy bench access. Wire `GPIO 4–7` (`S1–S4`) + `GND` + `5V BEC`, connect the IMU (`ICM-42688-P` SPI or `MPU6050` I2C) flat and aligned to FRD axes, wire the `100 kΩ / 10 kΩ` VBAT divider to `GPIO 1`, and connect the ELRS Nano RX to `GPIO 18/17`.
5. **Smoke-Stopper First Power-Up (PROPS OFF):** Plug a **smoke stopper** (or current-limited bench PSU set to `15 V / 1 A`) between the 4S battery and XT30 before ever powering straight from a LiPo. Confirm green power LED (`D-25`), `3.3 V` rail stability, and ESC startup tones.
6. **Install FPV Camera, Antennas & Top Deck:** Fit the Caddx Ratel 2 (`D-28`) between the carbon side plates (`D-26`) and TPU mounts (`D-27`) at ~20° uptilt. Mount the rear TPU antenna holder (`D-29`) with the 5.8 GHz lollipop (`D-30`) and ELRS Immortal-T (`D-31`) plus rear LED bar (`D-32`). Bolt down the six red standoffs (`D-05`) and `TopPlate` (`D-03`), stick on `BatteryGripPad` (`D-04`), and thread the Kevlar strap (`D-34`).

---

## 6. Flight Controller Firmware Architecture (`lib/flight_core/`)

All flight-critical code lives in zero-heap portable C++17 modules under [`lib/flight_core/`](lib/flight_core/):

- **`filters.hpp/.cpp`:** Spin-safe gravity-vector complementary attitude estimator (remains accurate even during continuous yaw spins in 3-motor fault recovery) + PT1/biquad gyro low-pass filtering.
- **`dynamic_notch.hpp/.cpp`:** Real-time 128-point radix-2 FFT spectral tracker (`62.5 Hz` update) with parabolic peak interpolation that continuously tracks sweeping frame/motor resonance across `110–380 Hz`.
- **`pid.hpp/.cpp`:** Cascaded Angle-mode outer loop + 1,000 Hz Rate-mode inner PID with derivative-on-measurement, anti-windup clamping, and live P/I/D telemetry export.
- **`fault_tolerant.hpp/.cpp`:** Monitors coupled roll/pitch/yaw gyro divergence to detect a lost motor or snapped propeller within **~77 ms** and smoothly transitions into **3-motor relaxed-hover control** (sacrificing yaw to maintain upright attitude and a controlled `0.33 m/s` descent).
- **`autotune.hpp/.cpp`:** Online Åström–Hägglund relay limit-cycle identifier that measures ultimate gain $K_u$ and period $T_u$ to auto-compute damped FPV PID gains.
- **`trajectory.hpp/.cpp`:** Minimum-snap `SE(3)` autonomous gate-racing and 360° Acro powerloop trajectory planner.
- **`blackbox.hpp/.cpp` & `crsf.hpp/.cpp` & `dshot.hpp/.cpp` & `safety.hpp/.cpp`:** 64-byte CRC16 binary `.bbl` flight recorder, ExpressLRS CRSF frame parser, DShot300 digital ESC packet encoder, and `250 ms` link-loss arming/failsafe state machine.

---

## 7. Bench Safety, Calibration & First-Flight Commissioning

> **CRITICAL SAFETY RULE:** Keep **ALL FOUR PROPELLERS REMOVED** during USB connection, firmware flashing, CLI testing, motor spin checks, and Wi-Fi HIL bench mirroring. Carbon/polycarbonate 3.5" props spinning at 25,000+ RPM can cause severe lacerations.

### Firmware Flash & CLI Check
```powershell
pio run -e esp32s3 -t upload       # Minimal flight controller
pio run -e esp32s3_hil -t upload   # Flight controller + Wi-Fi SoftAP PID Tuner & UDP HIL
pio device monitor -b 115200
```

### Mandatory Pre-Prop Commissioning Checklist
1. **IMU Orientation (`imu`):** Tilt right wing down → `Att R` must go **positive (`+`)**. Tilt nose up → `Att P` must go **positive (`+`)**. If inverted, adjust `remap_icm_to_frd()` / `remap_mpu6050_to_frd()` in `src/`.
2. **Radio Channels (`rc`):** Confirm AETR mapping: `CH1=Roll`, `CH2=Pitch`, `CH3=Throttle`, `CH4=Yaw`, `CH5=Arm`, `CH6=Angle/Acro`. Verify throttle reads `0%` at stick bottom.
3. **Motor Order & Direction (`motor_test <1-4> 8`):** Test one motor at a time with props OFF. Confirm M1 (Rear-Right) = **CCW**, M2 (Front-Right) = **CW**, M3 (Rear-Left) = **CW**, M4 (Front-Left) = **CCW**.
4. **Failsafe Test (Props OFF):** Arm at idle throttle, power off your radio transmitter, and verify all four motors cut to `0.00` within **≤ 255 ms**.
5. **Prop Installation & First Hover:** Install CCW props on M1/M4 and CW props on M2/M3 with the thicker leading edge facing the spin direction. Tighten locknuts firmly, tuck the JST-XH balance lead under the battery strap, and perform your first hover test in an open grass area at least 10 m clear of people and obstacles.

---

## 8. Digital Twin, Wi-Fi HIL Tuner & Playable UPBGE 0.50 Simulator

### Run Automated C++ Flight Certification (`CERT-1` – `CERT-6`)
```powershell
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure -V
.\build\Release\sim_stress_test.exe --report-json sim/certification_report.json --report-md sim/certification_report.md
```

### Launch Zero-Cable Wi-Fi HIL Dashboard & Blender Mirror
```powershell
python tools/hil_bridge.py
# Opens live browser PID Tuner + 128-pt FFT spectrum at http://127.0.0.1:8765
# Streams 50 Hz UDP telemetry on port 9877 into blender/fpv_drone_sim.blend (blender/blender_hil_mirror.py)
```

### Fly the Real-Time UPBGE 0.50 Simulator
1. Build `flight_core_sim.dll` via CMake (`cmake --build build --config Release`).
2. Set `UPBGE_DIR` to your UPBGE 0.50 installation directory and run `Play_FPV_Sim.bat` (or `Play_FPV_Sim.bat --fullscreen`).
3. **Controls:** Connect a **RadioMaster USB-HID** transmitter or **Xbox controller**, or fly with **WASD / Arrow keys**. Press **`C`** to switch cameras (`ChaseCam` / `FPV_Cam` / `PadShowcaseCam`), **`M`** to trigger a mid-air M2 propeller detachment and watch 3-motor fault recovery live, and **`U`** to engage online Relay PID Auto-Tune.

---

## 9. Troubleshooting & Maintenance Schedule

| Symptom | Likely Cause | Resolution |
|---|---|---|
| Instant flip on takeoff ("death roll") | Wrong motor mapping, wrong spin direction, inverted IMU axis, or prop mounted upside-down | Remove props immediately; re-verify Steps 1–3 of Section 7 (`imu`, `motor_test`, prop leading edge). |
| Hot motors or rapid oscillation | Excessive `Kd` gain, loose stack/arm bolts, or bent propeller | Inspect frame screws & props; enable Dynamic FFT Notch (`dyn=1`) and check `fft_notch_waterfall.png` / live FFT peak. |
| Failsafe won't arm | Throttle not at `0%`, CRSF link absent, or board tilted > arming threshold | Confirm `rc` shows valid CRSF packets and zero throttle on level ground. |
| Video noise lines under throttle | Missing/damaged low-ESR capacitor or poor ground loop | Verify `470–1000 µF` capacitor (`D-21`) solder joints and keep VTX/camera grounds tied cleanly to the FC/ESC star ground. |

**Post-Crash Maintenance:** After any hard crash, inspect all four carbon arms (`D-07`) for hairline delamination, replace chipped/bent polycarbonate props (`D-14`), check TPU skids (`D-08`) and antenna mounts (`D-29`–`D-31`), and inspect the 4S LiPo cells (`D-33`) for puffing or voltage imbalance via the JST-XH plug (`D-37`).
