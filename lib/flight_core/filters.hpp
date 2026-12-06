#pragma once

#include "types.hpp"

namespace fc {

/// First-order RC low-pass filter (PT1).
class Pt1LowPass {
 public:
  void configure(float cutoff_hz, float sample_rate_hz);
  void reset(float initial = 0.0f);
  float apply(float input);

 private:
  float alpha_ = 1.0f;
  float state_ = 0.0f;
};

/// Second-order Butterworth low-pass biquad filter (Direct Form II Transposed).
class BiquadLowPass {
 public:
  void configure(float cutoff_hz, float sample_rate_hz);
  void reset(float initial = 0.0f);
  float apply(float input);

 private:
  float b0_ = 1.0f;
  float b1_ = 0.0f;
  float b2_ = 0.0f;
  float a1_ = 0.0f;
  float a2_ = 0.0f;
  float z1_ = 0.0f;
  float z2_ = 0.0f;
};

/// Second-order biquad notch filter to attenuate frame/motor resonance peaks.
class BiquadNotch {
 public:
  void configure(float center_hz, float q, float sample_rate_hz);
  void reset(float initial = 0.0f);
  float apply(float input);

 private:
  float b0_ = 1.0f;
  float b1_ = 0.0f;
  float b2_ = 0.0f;
  float a1_ = 0.0f;
  float a2_ = 0.0f;
  float z1_ = 0.0f;
  float z2_ = 0.0f;
};

/// Complementary AHRS estimator fusing gyro rates (deg/s) and accelerometer (g).
/// Body frame: +X forward, +Y right, +Z down.
class AttitudeEstimator {
 public:
  explicit AttitudeEstimator(float alpha = 0.996f);

  void set_alpha(float alpha);
  void reset(float roll_deg = 0.0f, float pitch_deg = 0.0f, float yaw_deg = 0.0f);

  /// Updates roll, pitch, yaw from gyro (deg/s) and accel (g) over timestep dt_s.
  AttitudeState update(const Vec3& gyro_dps, const Vec3& accel_g, float dt_s);
  const AttitudeState& state() const { return state_; }

  /// Body-frame unit gravity vector pointing toward Earth (+Z down at level hover).
  /// Remains accurate even under high-rate yaw spin (e.g. 3-motor failure recovery).
  const Vec3& gravity_body() const { return g_body_; }

 private:
  float alpha_ = 0.996f;
  AttitudeState state_{};
  Vec3 g_body_{0.0f, 0.0f, 1.0f};
};

}  // namespace fc
