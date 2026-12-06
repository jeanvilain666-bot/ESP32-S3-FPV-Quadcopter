#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include "autotune.hpp"
#include "blackbox.hpp"
#include "crsf.hpp"
#include "dynamic_notch.hpp"
#include "fault_tolerant.hpp"
#include "filters.hpp"
#include "mixer.hpp"
#include "pid.hpp"
#include "safety.hpp"
#include "trajectory.hpp"
#include "types.hpp"

namespace fc::sim {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kRadToDeg = 180.0f / kPi;
constexpr float kGravity = 9.80665f;

struct Quat {
  float w = 1.0f;
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;

  Quat normalized() const {
    const float n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n < 1e-8f) return {};
    return {w / n, x / n, y / n, z / n};
  }

  Vec3 rotate_body_to_world(const Vec3& v) const {
    const float qw = w, qx = x, qy = y, qz = z;
    const float ix = qw * v.x + qy * v.z - qz * v.y;
    const float iy = qw * v.y + qz * v.x - qx * v.z;
    const float iz = qw * v.z + qx * v.y - qy * v.x;
    const float iw = -qx * v.x - qy * v.y - qz * v.z;
    return {
        ix * qw + iw * -qx + iy * -qz - iz * -qy,
        iy * qw + iw * -qy + iz * -qx - ix * -qz,
        iz * qw + iw * -qz + ix * -qy - iy * -qx,
    };
  }

  Vec3 rotate_world_to_body(const Vec3& v) const {
    const Quat inv{w, -x, -y, -z};
    return inv.rotate_body_to_world(v);
  }

  void integrate(const Vec3& omega_rad_s, float dt) {
    const float dw = 0.5f * (-x * omega_rad_s.x - y * omega_rad_s.y - z * omega_rad_s.z);
    const float dx = 0.5f * (w * omega_rad_s.x + y * omega_rad_s.z - z * omega_rad_s.y);
    const float dy = 0.5f * (w * omega_rad_s.y - x * omega_rad_s.z + z * omega_rad_s.x);
    const float dz = 0.5f * (w * omega_rad_s.z + x * omega_rad_s.y - y * omega_rad_s.x);
    w += dw * dt;
    x += dx * dt;
    y += dy * dt;
    z += dz * dt;
    *this = normalized();
  }

  void to_matrix(float r[9]) const {
    const float xx = x * x, yy = y * y, zz = z * z;
    const float xy = x * y, xz = x * z, yz = y * z;
    const float wx = w * x, wy = w * y, wz = w * z;
    r[0] = 1.0f - 2.0f * (yy + zz);
    r[1] = 2.0f * (xy - wz);
    r[2] = 2.0f * (xz + wy);
    r[3] = 2.0f * (xy + wz);
    r[4] = 1.0f - 2.0f * (xx + zz);
    r[5] = 2.0f * (yz - wx);
    r[6] = 2.0f * (xz - wy);
    r[7] = 2.0f * (yz + wx);
    r[8] = 1.0f - 2.0f * (xx + yy);
  }
};

struct RealismConfig {
  bool enable_vibration_and_noise = true;
  bool enable_battery_sag = true;
  bool enable_motor_asymmetry = true;
  bool enable_aerodynamics = true;
  bool enable_crsf_loop = true;
  bool enable_fault_recovery = true;

  float wind_speed_mps = 2.5f;         // Mean ambient gust amplitude
  float gyro_noise_rms_dps = 1.4f;     // Broadband MEMS gyro noise
  float frame_resonance_dps = 22.0f;   // Carbon frame resonance amplitude
  float frame_resonance_hz = 220.0f;   // Base frame resonance frequency (Hz)
  float resonance_sweep_hz = 0.0f;     // Optional sinusoidal/throttle sweep amplitude (Hz)
  float initial_soc = 1.0f;            // 4S LiPo state of charge [0.15..1.0]
  Vec3 extra_wind_ned{0.0f, 0.0f, 0.0f};  // External gust pulse (e.g. 10 m/s certification gust)
  Vec3 cg_torque_bias{0.0f, 0.0f, 0.0f};  // Optional CG imbalance (for sim-to-real plant mismatch)
};

/// Fast deterministic PRNG (xorshift32 + Box-Muller approx) for reproducible sim tests.
class FastRng {
 public:
  explicit FastRng(uint32_t seed = 0x12345678u) : state_(seed ? seed : 1u) {}

  float uniform01() {
    uint32_t x = state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state_ = x;
    return static_cast<float>(x & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
  }

  // Irwin-Hall sum of 6 uniforms -> unit-variance ~Gaussian in [-sqrt(3)*2, +sqrt(3)*2]
  float gaussian() {
    float s = 0.0f;
    for (int i = 0; i < 6; ++i) s += uniform01();
    return (s - 3.0f) * 1.41421356f;
  }

 private:
  uint32_t state_;
};

/// 6-DoF quadcopter plant coupled directly to fc::FlightControllerCore,
/// fc::AttitudeEstimator, fc::BiquadNotch/LowPass, fc::CrsfParser,
/// fc::SafetyController, and fc::mix_quad_x.
class QuadSimPlant {
 public:
  static constexpr float kMassKg = 0.245f;
  static constexpr float kArmHalf = 0.0566f;
  static constexpr float kIxx = 2.8e-4f;
  static constexpr float kIyy = 3.1e-4f;
  static constexpr float kIzz = 5.2e-4f;
  static constexpr float kMaxThrustPerMotorN = 2.6f;
  static constexpr float kYawTorquePerN = 0.022f;
  static constexpr float kLinearDrag = 0.14f;
  static constexpr float kAngularDrag = 0.0002f;
  static constexpr float kDt = 0.001f;  // 1000 Hz

  explicit QuadSimPlant(const RealismConfig& realism = RealismConfig{})
      : realism_(realism) {
    cfg_.loop_hz = 1000.0f;
    cfg_.roll = {0.0014f, 0.0018f, 0.000022f, 0.00004f, 90.0f, 0.30f};
    cfg_.pitch = {0.0015f, 0.0019f, 0.000024f, 0.00004f, 90.0f, 0.30f};
    cfg_.yaw = {0.0022f, 0.0020f, 0.000000f, 0.00003f, 70.0f, 0.25f};
    cfg_.max_angle_deg = 35.0f;
    cfg_.angle_kp = 4.5f;
    reset();
  }

  void set_realism(const RealismConfig& realism) { realism_ = realism; }
  const RealismConfig& realism() const { return realism_; }

  void set_flight_config(const FlightConfig& cfg) {
    cfg_ = cfg;
    fc_core_.configure(cfg_);
    att_est_.set_alpha(cfg_.complementary_alpha);
    for (int i = 0; i < 3; ++i) {
      gyro_notch_[i].configure(cfg_.gyro_notch_hz, cfg_.gyro_notch_q, cfg_.loop_hz);
      dyn_notch_[i].configure(cfg_.loop_hz, cfg_.dyn_notch_min_hz, cfg_.dyn_notch_max_hz,
                              cfg_.dyn_notch_q, cfg_.gyro_notch_hz);
      gyro_lpf_[i].configure(cfg_.gyro_lpf_hz, cfg_.loop_hz);
    }
  }
  const FlightConfig& flight_config() const { return cfg_; }

  /// Starts or aborts online Astrom-Hagglund relay PID auto-tuning while hovering.
  void start_autotune(float relay_cmd = 0.075f) { autotuner_.start(relay_cmd); }
  void abort_autotune() { autotuner_.abort(); }
  AutoTuneState autotune_state() const { return autotuner_.state(); }
  const AutoTuneResult& autotune_result() const { return autotuner_.result(); }
  float autotune_progress() const { return autotuner_.progress(); }

  /// Injects a physical single-motor / propeller loss (motor_idx in 0..3, or -1 to restore).
  void inject_motor_failure(int motor_idx) {
    phys_failed_motor_ = (motor_idx >= 0 && motor_idx < 4) ? motor_idx : -1;
  }
  int physical_failed_motor() const { return phys_failed_motor_; }

  void reset() {
    fc_core_.configure(cfg_);
    fc_core_.reset();
    att_est_ = AttitudeEstimator(cfg_.complementary_alpha);
    for (int i = 0; i < 3; ++i) {
      gyro_notch_[i].configure(cfg_.gyro_notch_hz, cfg_.gyro_notch_q, cfg_.loop_hz);
      gyro_notch_[i].reset(0.0f);
      dyn_notch_[i].configure(cfg_.loop_hz, cfg_.dyn_notch_min_hz, cfg_.dyn_notch_max_hz,
                              cfg_.dyn_notch_q, cfg_.gyro_notch_hz);
      dyn_notch_[i].reset(0.0f);
      gyro_lpf_[i].configure(cfg_.gyro_lpf_hz, cfg_.loop_hz);
      gyro_lpf_[i].reset(0.0f);
    }
    crsf_parser_.reset();
    safety_ = SafetyController(250000);
    fault_detector_.reset();
    ft_ctrl_.reset();
    autotuner_.abort();
    phys_failed_motor_ = -1;
    pos_ned_ = {0.0f, 0.0f, 0.0f};
    vel_ned_ = {0.0f, 0.0f, 0.0f};
    omega_body_ = {0.0f, 0.0f, 0.0f};
    q_body_ = Quat{};
    for (float& m : motor_actual_) m = 0.0f;
    for (float& p : motor_phase_rad_) p = 0.0f;
    sim_time_us_ = 0;
    last_crsf_packet_us_ = 0;
    battery_soc_ = clampf(realism_.initial_soc, 0.10f, 1.0f);
    vbat_volts_ = 16.8f;
    rng_ = FastRng(0xCAFEBABEu);
    wind_ned_ = {0.0f, 0.0f, 0.0f};
    last_raw_gyro_ = {};
    last_filt_gyro_ = {};
    last_rc_ = {};
    last_ground_effect_ = 1.0f;
    res_phase_rad_ = 0.0f;
    current_res_hz_ = realism_.frame_resonance_hz;
  }

  /// Packs RcSetpoints into a real 26-byte CRSF frame and feeds it through CrsfParser
  /// every 4 ms (250 Hz ELRS packet rate), unless link_drop is simulated.
  RcSetpoints process_crsf_link(const RcSetpoints& input_rc) {
    if (!realism_.enable_crsf_loop) {
      if (input_rc.link_ok && !input_rc.failsafe) {
        last_crsf_packet_us_ = sim_time_us_;
      }
      return input_rc;
    }

    if (input_rc.link_ok && !input_rc.failsafe && (sim_time_us_ % 4000 == 0)) {
      std::array<uint16_t, 16> ch{};
      ch.fill(992);
      auto to_bipolar_crsf = [](float v) -> uint16_t {
        return static_cast<uint16_t>(clampf(992.0f + v * 819.0f, 172.0f, 1811.0f));
      };
      ch[0] = to_bipolar_crsf(input_rc.roll);
      ch[1] = to_bipolar_crsf(input_rc.pitch);
      ch[2] = static_cast<uint16_t>(clampf(172.0f + input_rc.throttle * 1639.0f, 172.0f, 1811.0f));
      ch[3] = to_bipolar_crsf(input_rc.yaw);
      ch[4] = input_rc.arm_switch ? 1811 : 172;
      ch[5] = input_rc.angle_mode ? 1811 : 172;

      uint8_t frame[26] = {};
      frame[0] = CrsfParser::kSyncByte;
      frame[1] = 24;
      frame[2] = CrsfParser::kFrameRcChannels;
      uint32_t bit_buf = 0;
      int bit_count = 0;
      size_t byte_idx = 3;
      for (size_t i = 0; i < 16; ++i) {
        bit_buf |= static_cast<uint32_t>(ch[i] & 0x07FFu) << bit_count;
        bit_count += 11;
        while (bit_count >= 8) {
          frame[byte_idx++] = static_cast<uint8_t>(bit_buf & 0xFFu);
          bit_buf >>= 8;
          bit_count -= 8;
        }
      }
      frame[25] = CrsfParser::crc8_dvb_s2(&frame[2], 23);

      for (uint8_t b : frame) {
        if (crsf_parser_.feed_byte(b)) {
          last_crsf_packet_us_ = sim_time_us_;
        }
      }
    }

    const bool link_ok =
        (last_crsf_packet_us_ > 0) && ((sim_time_us_ - last_crsf_packet_us_) <= 250000);
    return crsf_parser_.to_setpoints(link_ok);
  }

  void step_1khz(const RcSetpoints& input_rc) {
    sim_time_us_ += 1000;
    const float t_s = static_cast<float>(sim_time_us_) * 1e-6f;

    // 0. Run CRSF serialization + parser + SafetyController
    const RcSetpoints rc = process_crsf_link(input_rc);

    // 1. Battery 4S LiPo voltage & internal resistance sag
    float current_a = 1.2f;  // FC + VTX + RX base draw
    for (float m : motor_actual_) {
      current_a += 10.5f * m * m;  // ~43 A peak 4-motor load
    }
    if (realism_.enable_battery_sag) {
      // 850 mAh = 0.85 Ah = 3060 As
      battery_soc_ = std::max(0.10f, battery_soc_ - (current_a * kDt) / 3060.0f);
      const float v_oc = 13.8f + 3.0f * battery_soc_;  // 16.8V -> 14.1V
      constexpr float kInternalResOhm = 0.035f;
      vbat_volts_ = clampf(v_oc - current_a * kInternalResOhm, 12.0f, 16.8f);
    } else {
      vbat_volts_ = 16.0f;
    }
    const float vbat_thrust_scale =
        realism_.enable_battery_sag ? std::pow(vbat_volts_ / 16.0f, 1.2f) : 1.0f;

    // 2. Motor thrusts (asymmetric motor tolerances + ground effect + physical motor failure)
    const float alt = std::max(0.0f, -pos_ned_.z);
    const float ground_effect =
        realism_.enable_aerodynamics ? (1.0f + 0.32f * std::exp(-alt / 0.14f)) : 1.0f;
    last_ground_effect_ = ground_effect;

    // Realistic slight motor KV/prop efficiency scatter (-2.5% .. +2.5%)
    constexpr float kAsymScale[4] = {0.985f, 1.020f, 0.978f, 1.015f};
    constexpr float kAsymTau[4] = {0.020f, 0.018f, 0.023f, 0.019f};

    float thrust_total = 0.0f;
    float thrusts[4];
    for (int i = 0; i < 4; ++i) {
      if (i == phys_failed_motor_) {
        motor_actual_[i] = 0.0f;
        thrusts[i] = 0.0f;
        continue;
      }
      const float m_scale = realism_.enable_motor_asymmetry ? kAsymScale[i] : 1.0f;
      thrusts[i] = kMaxThrustPerMotorN * m_scale * vbat_thrust_scale * ground_effect *
                   std::pow(clampf(motor_actual_[i], 0.0f, 1.0f), 1.5f);
      thrust_total += thrusts[i];
    }

    // 3. Simulate IMU measurements (with frame vibration, resonance, bias, quantization)
    Vec3 raw_gyro = omega_body_ * kRadToDeg;
    const Vec3 gravity_body = q_body_.rotate_world_to_body({0.0f, 0.0f, kGravity});
    Vec3 raw_accel{
        (-gravity_body.x) / kGravity,
        (-gravity_body.y) / kGravity,
        ((-thrust_total / kMassKg) - gravity_body.z) / kGravity,
    };

    if (realism_.enable_vibration_and_noise) {
      float vib_roll = 0.0f;
      float vib_pitch = 0.0f;
      float vib_yaw = 0.0f;
      float mean_m = 0.0f;
      for (int i = 0; i < 4; ++i) {
        mean_m += motor_actual_[i];
        const float freq_hz = 45.0f + 190.0f * motor_actual_[i];
        motor_phase_rad_[i] += 2.0f * kPi * freq_hz * kDt;
        const float amp = 8.5f * motor_actual_[i];
        vib_roll += amp * std::sin(motor_phase_rad_[i] + static_cast<float>(i) * 0.8f);
        vib_pitch += amp * std::cos(motor_phase_rad_[i] + static_cast<float>(i) * 1.1f);
        vib_yaw += 0.5f * amp * std::sin(2.0f * motor_phase_rad_[i]);
      }
      mean_m *= 0.25f;

      // Dominant carbon frame resonance mode (fixed or sweeping with time)
      current_res_hz_ =
          realism_.frame_resonance_hz + realism_.resonance_sweep_hz * std::sin(0.9f * t_s);
      res_phase_rad_ += 2.0f * kPi * current_res_hz_ * kDt;
      const float res_amp = realism_.frame_resonance_dps * std::max(0.25f, mean_m);
      vib_roll += res_amp * std::sin(res_phase_rad_);
      vib_pitch += 0.85f * res_amp * std::cos(res_phase_rad_ + 0.4f);

      raw_gyro.x += vib_roll + realism_.gyro_noise_rms_dps * rng_.gaussian() + 0.35f;
      raw_gyro.y += vib_pitch + realism_.gyro_noise_rms_dps * rng_.gaussian() - 0.25f;
      raw_gyro.z += vib_yaw + 0.8f * realism_.gyro_noise_rms_dps * rng_.gaussian() + 0.15f;

      // 16-bit MPU6050/ICM42688 quantization (16.4 LSB / dps)
      raw_gyro.x = std::round(raw_gyro.x * 16.4f) / 16.4f;
      raw_gyro.y = std::round(raw_gyro.y * 16.4f) / 16.4f;
      raw_gyro.z = std::round(raw_gyro.z * 16.4f) / 16.4f;

      raw_accel.x += 0.06f * rng_.gaussian();
      raw_accel.y += 0.06f * rng_.gaussian();
      raw_accel.z += 0.08f * rng_.gaussian();
    }
    last_raw_gyro_ = raw_gyro;

    // Firmware DSP pipeline: Dynamic FFT Notch (or fixed Notch) -> 110 Hz BiquadLowPass
    Vec3 notched_gyro{};
    if (cfg_.enable_dynamic_notch) {
      notched_gyro.x = dyn_notch_[0].apply(raw_gyro.x);
      notched_gyro.y = dyn_notch_[1].apply(raw_gyro.y);
      notched_gyro.z = dyn_notch_[2].apply(raw_gyro.z);
    } else {
      notched_gyro.x = gyro_notch_[0].apply(raw_gyro.x);
      notched_gyro.y = gyro_notch_[1].apply(raw_gyro.y);
      notched_gyro.z = gyro_notch_[2].apply(raw_gyro.z);
    }
    const Vec3 filt_gyro{
        gyro_lpf_[0].apply(notched_gyro.x),
        gyro_lpf_[1].apply(notched_gyro.y),
        gyro_lpf_[2].apply(notched_gyro.z),
    };
    last_filt_gyro_ = filt_gyro;
    last_rc_ = rc;

    const AttitudeState att = att_est_.update(filt_gyro, raw_accel, kDt);
    const ArmState arm_state =
        safety_.update(rc, true, sim_time_us_, last_crsf_packet_us_);
    const bool armed = (arm_state == ArmState::ARMED);

    AxisCommands cmd = fc_core_.step(rc, filt_gyro, att, kDt, armed);
    if (armed && autotuner_.state() != AutoTuneState::IDLE &&
        autotuner_.state() != AutoTuneState::COMPLETE) {
      float at_roll = 0.0f, at_pitch = 0.0f;
      if (autotuner_.step(filt_gyro, att, kDt, at_roll, at_pitch)) {
        cmd.roll = at_roll;
        cmd.pitch = at_pitch;
      }
      if (autotuner_.state() == AutoTuneState::COMPLETE && autotuner_.result().valid) {
        cfg_.roll = autotuner_.result().tuned_roll;
        cfg_.pitch = autotuner_.result().tuned_pitch;
        fc_core_.configure(cfg_);
      }
    }
    if (realism_.enable_fault_recovery && autotuner_.state() == AutoTuneState::IDLE) {
      fault_detector_.update(armed, rc.throttle, filt_gyro, cmd.roll, cmd.pitch, cmd.yaw, kDt);
    }

    MotorOutputs m_cmd{};
    if (armed && realism_.enable_fault_recovery && fault_detector_.status().fault_active) {
      m_cmd = ft_ctrl_.step(rc.throttle, rc.roll, rc.pitch, att_est_.gravity_body(), filt_gyro,
                            fault_detector_.status().failed_motor, cfg_.motor_idle);
    } else {
      m_cmd = mix_quad_x(rc.throttle, cmd, armed, cfg_.motor_idle);
    }

    // OneShot125 14-bit quantization + asymmetric motor lag
    for (int i = 0; i < 4; ++i) {
      if (i == phys_failed_motor_) {
        motor_actual_[i] = 0.0f;
        continue;
      }
      const float cmd_q = std::round(m_cmd.m[i] * 2048.0f) / 2048.0f;
      const float tau = realism_.enable_motor_asymmetry ? kAsymTau[i] : 0.020f;
      motor_actual_[i] += (kDt / tau) * (cmd_q - motor_actual_[i]);
    }

    // 4. Aerodynamic wind gusts & propwash disturbance torques
    Vec3 aero_torque = realism_.cg_torque_bias;
    if (realism_.enable_aerodynamics) {
      // Smooth continuous 3D gust field + any external gust pulse
      const float w = realism_.wind_speed_mps;
      wind_ned_.x = w * (0.65f * std::sin(0.7f * t_s) + 0.35f * std::cos(1.9f * t_s)) +
                    realism_.extra_wind_ned.x;
      wind_ned_.y = w * (0.55f * std::cos(0.55f * t_s) + 0.45f * std::sin(1.4f * t_s)) +
                    realism_.extra_wind_ned.y;
      wind_ned_.z = 0.2f * w * std::sin(1.1f * t_s) + realism_.extra_wind_ned.z;

      // Propwash turbulence when descending fast into own wake (vz_ned > 1.0 m/s down)
      if (vel_ned_.z > 1.0f && alt > 0.25f) {
        const float wash = std::min(1.0f, (vel_ned_.z - 1.0f) / 3.0f);
        aero_torque.x += 0.012f * wash * rng_.gaussian();
        aero_torque.y += 0.012f * wash * rng_.gaussian();
      }
      // Subtle aerodynamic gust moment
      const Vec3 rel_v_body = q_body_.rotate_world_to_body(vel_ned_ - wind_ned_);
      aero_torque.x += -0.0009f * rel_v_body.y;
      aero_torque.y += 0.0009f * rel_v_body.x;
    } else {
      wind_ned_ = realism_.extra_wind_ned;
    }

    // 5. Rigid-body rotational + translational dynamics
    const float tau_roll = kArmHalf * ((thrusts[2] + thrusts[3]) - (thrusts[0] + thrusts[1]));
    const float tau_pitch = kArmHalf * ((thrusts[1] + thrusts[3]) - (thrusts[0] + thrusts[2]));
    const float tau_yaw = kYawTorquePerN * ((thrusts[0] + thrusts[3]) - (thrusts[1] + thrusts[2]));

    // Realistic quadratic aerodynamic rotational drag (especially dominant during
    // high-rate yaw spin such as 3-motor fault recovery, terminal spin ~20 rad/s).
    constexpr float kQuadDragXY = 4.0e-5f;
    constexpr float kQuadDragZ = 1.4e-4f;
    const Vec3 tau_body{
        tau_roll - kAngularDrag * omega_body_.x -
            kQuadDragXY * std::fabs(omega_body_.x) * omega_body_.x + aero_torque.x,
        tau_pitch - kAngularDrag * omega_body_.y -
            kQuadDragXY * std::fabs(omega_body_.y) * omega_body_.y + aero_torque.y,
        tau_yaw - kAngularDrag * omega_body_.z -
            kQuadDragZ * std::fabs(omega_body_.z) * omega_body_.z + aero_torque.z,
    };

    const Vec3 Iw{kIxx * omega_body_.x, kIyy * omega_body_.y, kIzz * omega_body_.z};
    const Vec3 w_cross_Iw{
        omega_body_.y * Iw.z - omega_body_.z * Iw.y,
        omega_body_.z * Iw.x - omega_body_.x * Iw.z,
        omega_body_.x * Iw.y - omega_body_.y * Iw.x,
    };
    omega_body_.x += ((tau_body.x - w_cross_Iw.x) / kIxx) * kDt;
    omega_body_.y += ((tau_body.y - w_cross_Iw.y) / kIyy) * kDt;
    omega_body_.z += ((tau_body.z - w_cross_Iw.z) / kIzz) * kDt;
    q_body_.integrate(omega_body_, kDt);

    const Vec3 thrust_world = q_body_.rotate_body_to_world({0.0f, 0.0f, -thrust_total});
    const Vec3 v_rel = vel_ned_ - wind_ned_;
    const Vec3 accel_ned{
        (thrust_world.x - kLinearDrag * v_rel.x) / kMassKg,
        (thrust_world.y - kLinearDrag * v_rel.y) / kMassKg,
        (thrust_world.z - kLinearDrag * v_rel.z) / kMassKg + kGravity,
    };
    vel_ned_ = vel_ned_ + accel_ned * kDt;
    pos_ned_ = pos_ned_ + vel_ned_ * kDt;

    if (pos_ned_.z > 0.0f) {
      pos_ned_.z = 0.0f;
      if (vel_ned_.z > 0.0f) vel_ned_.z = 0.0f;
      vel_ned_.x *= 0.90f;
      vel_ned_.y *= 0.90f;
      omega_body_ = omega_body_ * 0.85f;
      q_body_.x *= 0.92f;
      q_body_.y *= 0.92f;
      q_body_ = q_body_.normalized();
    }
  }

  void get_blender_pose(float pos_b[3], float mat_b[9]) const {
    pos_b[0] = pos_ned_.x;
    pos_b[1] = -pos_ned_.y;
    pos_b[2] = -pos_ned_.z;

    float r_ned[9];
    q_body_.to_matrix(r_ned);
    const float s[3] = {1.0f, -1.0f, -1.0f};
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        mat_b[row * 3 + col] = s[row] * r_ned[row * 3 + col] * s[col];
      }
    }
  }

  const Vec3& pos_ned() const { return pos_ned_; }
  const Vec3& vel_ned() const { return vel_ned_; }
  const Vec3& wind_ned() const { return wind_ned_; }
  const Quat& quat_ned() const { return q_body_; }
  const AttitudeState& attitude() const { return att_est_.state(); }
  const Vec3& omega_body_rad_s() const { return omega_body_; }
  const Vec3& raw_gyro_dps() const { return last_raw_gyro_; }
  const Vec3& filt_gyro_dps() const { return last_filt_gyro_; }
  PidTelemetry pid_telemetry() const { return fc_core_.last_telemetry(); }
  FaultStatus fault_status() const { return fault_detector_.status(); }
  float dyn_notch_hz() const {
    return cfg_.enable_dynamic_notch ? dyn_notch_[0].center_hz() : cfg_.gyro_notch_hz;
  }
  const float* dyn_notch_spectrum() const { return dyn_notch_[0].spectrum_bins(); }
  float current_resonance_hz() const { return current_res_hz_; }
  float ground_effect_factor() const { return last_ground_effect_; }
  ArmState arm_state() const { return safety_.state(); }
  const float* motors() const { return motor_actual_; }
  float vbat_volts() const { return vbat_volts_; }
  float battery_soc() const { return battery_soc_; }
  uint64_t sim_time_us() const { return sim_time_us_; }

  /// Cosine of tilt angle relative to world vertical (1.0 = level upright, 0.0 = 90 deg, -1.0 = inverted).
  float upright_cos() const {
    float r[9];
    q_body_.to_matrix(r);
    return r[8];
  }

  BlackboxFrame capture_blackbox() const {
    BlackboxFrame f{};
    f.time_us = static_cast<uint32_t>(sim_time_us_);
    f.rc_throttle = last_rc_.throttle;
    f.rc_roll = last_rc_.roll;
    f.rc_pitch = last_rc_.pitch;
    f.rc_yaw = last_rc_.yaw;
    f.gyro_raw_dps[0] = last_raw_gyro_.x;
    f.gyro_raw_dps[1] = last_raw_gyro_.y;
    f.gyro_raw_dps[2] = last_raw_gyro_.z;
    f.gyro_filt_dps[0] = last_filt_gyro_.x;
    f.gyro_filt_dps[1] = last_filt_gyro_.y;
    f.gyro_filt_dps[2] = last_filt_gyro_.z;
    f.att_deg[0] = att_est_.state().roll_deg;
    f.att_deg[1] = att_est_.state().pitch_deg;
    f.att_deg[2] = att_est_.state().yaw_deg;
    for (int i = 0; i < 4; ++i) f.motors[i] = motor_actual_[i];
    f.vbat_volts = vbat_volts_;
    f.dyn_notch_hz = dyn_notch_hz();
    f.flags = 0;
    if (safety_.state() == ArmState::ARMED) f.flags |= kBbFlagArmed;
    if (last_rc_.angle_mode) f.flags |= kBbFlagAngleMode;
    if (safety_.state() == ArmState::FAILSAFE) f.flags |= kBbFlagFailsafe;
    if (fault_detector_.status().fault_active) f.flags |= kBbFlagFaultActive;
    f.failed_motor = fault_detector_.status().failed_motor;
    return f;
  }

 private:
  RealismConfig realism_{};
  FlightConfig cfg_{};
  FlightControllerCore fc_core_{};
  AttitudeEstimator att_est_{};
  BiquadNotch gyro_notch_[3]{};
  DynamicNotchFilter dyn_notch_[3]{};
  BiquadLowPass gyro_lpf_[3]{};
  CrsfParser crsf_parser_{};
  SafetyController safety_{};
  MotorFailureDetector fault_detector_{};
  FaultTolerantController ft_ctrl_{};
  PidAutoTuner autotuner_{};
  int phys_failed_motor_ = -1;

  Vec3 pos_ned_{};
  Vec3 vel_ned_{};
  Vec3 wind_ned_{};
  Vec3 omega_body_{};
  Quat q_body_{};
  Vec3 last_raw_gyro_{};
  Vec3 last_filt_gyro_{};
  RcSetpoints last_rc_{};
  float motor_actual_[4] = {};
  float motor_phase_rad_[4] = {};
  uint64_t sim_time_us_ = 0;
  uint64_t last_crsf_packet_us_ = 0;
  float battery_soc_ = 1.0f;
  float vbat_volts_ = 16.8f;
  float last_ground_effect_ = 1.0f;
  float res_phase_rad_ = 0.0f;
  float current_res_hz_ = 220.0f;
  FastRng rng_{};
};

}  // namespace fc::sim
