#include <Arduino.h>

#include "blackbox.hpp"
#include "blackbox_storage.hpp"
#include "cli.hpp"
#include "config.hpp"
#include "config_store.hpp"
#include "crsf_uart.hpp"
#include "dshot_output.hpp"
#include "dynamic_notch.hpp"
#include "esc_output.hpp"
#include "fault_tolerant.hpp"
#include "filters.hpp"
#include "imu_icm42688.hpp"
#include "imu_mpu6050.hpp"
#include "mixer.hpp"
#include "pid.hpp"
#include "safety.hpp"
#include "wifi_hil.hpp"

using namespace fc;
using namespace fc::hw;

namespace {

#if defined(USE_ICM42688)
Icm42688Driver g_imu(kPinSpiSck, kPinSpiMiso, kPinSpiMosi, kPinImuCs);
#else
Mpu6050Driver g_imu(kPinI2cSda, kPinI2cScl);
#endif

#if defined(USE_DSHOT300)
DShotOutput g_dshot(kMotorPins, kUseBidirectionalDShot);
#endif
EscOutput g_esc(kMotorPins, kUseOneShot125);
CrsfUart g_crsf(Serial1, kPinCrsfRx, kPinCrsfTx);
ConfigStore g_store;
BlackboxStorage g_blackbox;
FlightConfig g_cfg{};
bool g_prev_armed = false;
FlightControllerCore g_fc(g_cfg);
SafetyController g_safety(kRcTimeoutUs);
AttitudeEstimator g_attitude(g_cfg.complementary_alpha);

BiquadLowPass g_gyro_lpf[3];
BiquadNotch g_gyro_notch[3];
DynamicNotchFilter g_dyn_notch[3];
MotorFailureDetector g_fault_det;
FaultTolerantController g_ft_ctrl;
Pt1LowPass g_vbat_lpf;
SerialCli g_cli;
WifiHilServer g_wifi_hil;

uint64_t g_next_loop_us = 0;
uint64_t g_last_loop_us = 0;
uint32_t g_led_counter = 0;
float g_vbat_volts = 0.0f;
ImuSample g_last_imu{};

float read_vbat_volts() {
  const int raw = analogRead(kPinVbatAdc);
  const float pin_v = (static_cast<float>(raw) / 4095.0f) * kVbatAdcRef;
  return g_vbat_lpf.apply(pin_v * kVbatDividerScale);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(kPinLed, OUTPUT);
  digitalWrite(kPinLed, LOW);

  analogReadResolution(12);
  g_vbat_lpf.configure(5.0f, g_cfg.loop_hz);

  if (g_store.load(g_cfg)) {
    g_fc.configure(g_cfg);
    Serial.println("[OK] Loaded persisted PID & filter config from NVS flash.");
  }
  if (g_blackbox.begin()) {
    Serial.println("[OK] LittleFS blackbox storage mounted.");
  }

#if defined(USE_DSHOT300)
  if (!g_dshot.begin()) {
    Serial.println("[ERR] Failed to initialize DShot300 RMT outputs!");
  }
  g_dshot.write_disarmed();
#else
  if (!g_esc.begin()) {
    Serial.println("[ERR] Failed to initialize ESC LEDC outputs!");
  }
  g_esc.write_disarmed();
#endif

  g_crsf.begin();

  for (int i = 0; i < 3; ++i) {
    g_gyro_notch[i].configure(g_cfg.gyro_notch_hz, g_cfg.gyro_notch_q, g_cfg.loop_hz);
    g_dyn_notch[i].configure(g_cfg.loop_hz, g_cfg.dyn_notch_min_hz, g_cfg.dyn_notch_max_hz,
                             g_cfg.dyn_notch_q, g_cfg.gyro_notch_hz);
    g_gyro_lpf[i].configure(g_cfg.gyro_lpf_hz, g_cfg.loop_hz);
  }
  g_wifi_hil.begin();

  if (!g_imu.begin()) {
    Serial.printf("[ERR] %s init failed! Check wiring.\n", g_imu.name());
  } else {
    Serial.printf("[OK] %s initialized. Calibrating gyro (keep still)...\n", g_imu.name());
    if (g_imu.calibrate_gyro(500)) {
      Serial.println("[OK] Gyro calibrated.");
    } else {
      Serial.println("[WARN] Gyro calibration failed.");
    }
  }

  Serial.println("FPV Flight Controller ready. Type 'help' for CLI.");
  const uint64_t now = micros();
  g_last_loop_us = now;
  g_next_loop_us = now + kLoopPeriodUs;
}

void loop() {
  const uint64_t now = micros();

  // Always drain incoming CRSF bytes smoothly between control ticks
  g_crsf.poll(now);

  if (static_cast<int64_t>(now - g_next_loop_us) < 0) {
    return;
  }

  float dt_s = static_cast<float>(now - g_last_loop_us) * 1e-6f;
  if (dt_s <= 0.0f || dt_s > 0.02f) {
    dt_s = 1.0f / g_cfg.loop_hz;
  }
  g_last_loop_us = now;
  g_next_loop_us += kLoopPeriodUs;
  if (static_cast<int64_t>(now - g_next_loop_us) > 0) {
    // Re-sync if a frame overran
    g_next_loop_us = now + kLoopPeriodUs;
  }

  // 1. Read & filter IMU (Dynamic FFT Notch or Static Notch -> LowPass)
  g_last_imu = g_imu.read();
  Vec3 notched_gyro{};
  if (g_cfg.enable_dynamic_notch) {
    notched_gyro.x = g_dyn_notch[0].apply(g_last_imu.gyro_dps.x);
    notched_gyro.y = g_dyn_notch[1].apply(g_last_imu.gyro_dps.y);
    notched_gyro.z = g_dyn_notch[2].apply(g_last_imu.gyro_dps.z);
  } else {
    notched_gyro.x = g_gyro_notch[0].apply(g_last_imu.gyro_dps.x);
    notched_gyro.y = g_gyro_notch[1].apply(g_last_imu.gyro_dps.y);
    notched_gyro.z = g_gyro_notch[2].apply(g_last_imu.gyro_dps.z);
  }
  const Vec3 filt_gyro{
      g_gyro_lpf[0].apply(notched_gyro.x),
      g_gyro_lpf[1].apply(notched_gyro.y),
      g_gyro_lpf[2].apply(notched_gyro.z),
  };

  // 2. Estimate attitude (roll/pitch/yaw + spin-safe gravity vector)
  const AttitudeState att = g_attitude.update(filt_gyro, g_last_imu.accel_g, dt_s);

  // 3. Evaluate RC setpoints & safety state machine
  const RcSetpoints rc = g_crsf.setpoints(now, kRcTimeoutUs);
  const ArmState arm_state =
      g_safety.update(rc, g_last_imu.healthy, now, g_crsf.last_packet_us());
  const bool armed = (arm_state == ArmState::ARMED);

  // 4. Compute PID + Fault-Tolerant 3-Motor Recovery or Quad-X mixing
  const AxisCommands cmd = g_fc.step(rc, filt_gyro, att, dt_s, armed);
  const FaultStatus fault =
      g_fault_det.update(armed, rc.throttle, filt_gyro, cmd.roll, cmd.pitch, cmd.yaw, dt_s);
  const MotorOutputs motors =
      (armed && fault.fault_active)
          ? g_ft_ctrl.step(rc.throttle, rc.roll, rc.pitch, g_attitude.gravity_body(), filt_gyro,
                           fault.failed_motor, g_cfg.motor_idle)
          : mix_quad_x(rc.throttle, cmd, armed, g_cfg.motor_idle);

  // 5. Output to ESCs (DShot300 RMT or OneShot125/PWM)
#if defined(USE_DSHOT300)
  if (armed) {
    g_dshot.write(motors, true, false);
  } else {
    g_dshot.write_disarmed();
  }
#else
  if (armed) {
    g_esc.write(motors);
  } else {
    g_esc.write_disarmed();
  }
#endif

  // 5b. 250 Hz LittleFS Binary Blackbox Logging (auto-starts on arm, flushes on disarm)
  if (armed && !g_prev_armed) {
    g_blackbox.start_session();
  } else if (!armed && g_prev_armed) {
    g_blackbox.stop_session();
  }
  g_prev_armed = armed;
  if (armed && (g_led_counter % 4) == 0) {
    BlackboxFrame bb{};
    bb.time_us = static_cast<uint32_t>(now);
    bb.rc_throttle = rc.throttle;
    bb.rc_roll = rc.roll;
    bb.rc_pitch = rc.pitch;
    bb.rc_yaw = rc.yaw;
    bb.gyro_raw_dps[0] = g_last_imu.gyro_dps.x;
    bb.gyro_raw_dps[1] = g_last_imu.gyro_dps.y;
    bb.gyro_raw_dps[2] = g_last_imu.gyro_dps.z;
    bb.gyro_filt_dps[0] = filt_gyro.x;
    bb.gyro_filt_dps[1] = filt_gyro.y;
    bb.gyro_filt_dps[2] = filt_gyro.z;
    bb.att_deg[0] = att.roll_deg;
    bb.att_deg[1] = att.pitch_deg;
    bb.att_deg[2] = att.yaw_deg;
    for (int i = 0; i < 4; ++i) bb.motors[i] = motors.m[i];
    bb.vbat_volts = g_vbat_volts;
    bb.dyn_notch_hz = g_cfg.enable_dynamic_notch ? g_dyn_notch[0].center_hz() : g_cfg.gyro_notch_hz;
    bb.flags = kBbFlagArmed | (rc.angle_mode ? kBbFlagAngleMode : 0) |
               (fault.fault_active ? kBbFlagFaultActive : 0);
    bb.failed_motor = fault.failed_motor;
    g_blackbox.log_frame(bb);
  }

  // 6. House-keeping (Vbat, LED heartbeat, Wi-Fi HIL telemetry, Serial CLI)
  g_vbat_volts = read_vbat_volts();
  ++g_led_counter;
  if (armed) {
    digitalWrite(kPinLed, HIGH);
  } else if (arm_state == ArmState::FAILSAFE) {
    digitalWrite(kPinLed, (g_led_counter % 100) < 50 ? HIGH : LOW);
  } else {
    digitalWrite(kPinLed, (g_led_counter % 1000) < 100 ? HIGH : LOW);
  }

  if ((g_led_counter % 20) == 0) {
    const float notch_hz =
        g_cfg.enable_dynamic_notch ? g_dyn_notch[0].center_hz() : g_cfg.gyro_notch_hz;
    g_wifi_hil.poll(g_fc, g_cfg, armed, att, g_last_imu.gyro_dps, filt_gyro, motors,
                    g_vbat_volts, notch_hz, g_dyn_notch[0].spectrum_bins(), fault, now);
  }

  if (!armed) {
    g_cli.poll(g_fc, g_imu, g_esc, g_safety, g_crsf, g_last_imu, att, g_vbat_volts);
  }
}
