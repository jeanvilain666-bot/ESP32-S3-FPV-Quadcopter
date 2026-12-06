#include "filters.hpp"

#include <cmath>

namespace fc {

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;
constexpr float kRadToDeg = 180.0f / kPi;
}  // namespace

void Pt1LowPass::configure(float cutoff_hz, float sample_rate_hz) {
  if (cutoff_hz <= 0.0f || sample_rate_hz <= 0.0f) {
    alpha_ = 1.0f;
    return;
  }
  const float dt = 1.0f / sample_rate_hz;
  const float rc = 1.0f / (2.0f * kPi * cutoff_hz);
  alpha_ = clampf(dt / (rc + dt), 0.0f, 1.0f);
}

void Pt1LowPass::reset(float initial) {
  state_ = initial;
}

float Pt1LowPass::apply(float input) {
  state_ += alpha_ * (input - state_);
  return state_;
}

void BiquadLowPass::configure(float cutoff_hz, float sample_rate_hz) {
  if (cutoff_hz <= 0.0f || sample_rate_hz <= 0.0f || cutoff_hz >= 0.49f * sample_rate_hz) {
    b0_ = 1.0f;
    b1_ = 0.0f;
    b2_ = 0.0f;
    a1_ = 0.0f;
    a2_ = 0.0f;
    return;
  }

  const float omega = 2.0f * kPi * cutoff_hz / sample_rate_hz;
  const float sn = std::sin(omega);
  const float cs = std::cos(omega);
  constexpr float q = 0.7071067811865475f;  // 1 / sqrt(2) Butterworth
  const float alpha = sn / (2.0f * q);

  const float a0 = 1.0f + alpha;
  b0_ = ((1.0f - cs) * 0.5f) / a0;
  b1_ = (1.0f - cs) / a0;
  b2_ = b0_;
  a1_ = (-2.0f * cs) / a0;
  a2_ = (1.0f - alpha) / a0;
}

void BiquadLowPass::reset(float initial) {
  // Steady-state internal delays for constant input = initial
  z1_ = initial * (1.0f - b0_);
  z2_ = initial * (b2_ - a2_);
}

float BiquadLowPass::apply(float input) {
  const float out = b0_ * input + z1_;
  z1_ = b1_ * input - a1_ * out + z2_;
  z2_ = b2_ * input - a2_ * out;
  return out;
}

void BiquadNotch::configure(float center_hz, float q, float sample_rate_hz) {
  if (center_hz <= 0.0f || q <= 0.0f || sample_rate_hz <= 0.0f ||
      center_hz >= 0.49f * sample_rate_hz) {
    b0_ = 1.0f;
    b1_ = 0.0f;
    b2_ = 0.0f;
    a1_ = 0.0f;
    a2_ = 0.0f;
    return;
  }

  const float omega = 2.0f * kPi * center_hz / sample_rate_hz;
  const float sn = std::sin(omega);
  const float cs = std::cos(omega);
  const float alpha = sn / (2.0f * q);

  const float a0 = 1.0f + alpha;
  b0_ = 1.0f / a0;
  b1_ = (-2.0f * cs) / a0;
  b2_ = 1.0f / a0;
  a1_ = (-2.0f * cs) / a0;
  a2_ = (1.0f - alpha) / a0;
}

void BiquadNotch::reset(float initial) {
  z1_ = initial * (1.0f - b0_);
  z2_ = initial * (b2_ - a2_);
}

float BiquadNotch::apply(float input) {
  const float out = b0_ * input + z1_;
  z1_ = b1_ * input - a1_ * out + z2_;
  z2_ = b2_ * input - a2_ * out;
  return out;
}

AttitudeEstimator::AttitudeEstimator(float alpha)
    : alpha_(clampf(alpha, 0.5f, 0.9999f)) {}

void AttitudeEstimator::set_alpha(float alpha) {
  alpha_ = clampf(alpha, 0.5f, 0.9999f);
}

void AttitudeEstimator::reset(float roll_deg, float pitch_deg, float yaw_deg) {
  state_.roll_deg = roll_deg;
  state_.pitch_deg = pitch_deg;
  state_.yaw_deg = yaw_deg;
  const float r = roll_deg * kDegToRad;
  const float p = pitch_deg * kDegToRad;
  g_body_.x = -std::sin(p);
  g_body_.y = std::sin(r) * std::cos(p);
  g_body_.z = std::cos(r) * std::cos(p);
}

AttitudeState AttitudeEstimator::update(const Vec3& gyro_dps, const Vec3& accel_g, float dt_s) {
  if (dt_s <= 0.0f) {
    return state_;
  }

  // Rotate body-frame unit gravity vector using exact kinematic transport:
  // dg/dt = -omega x g  (remains singularity-free even at 1000+ deg/s yaw spin!)
  const float wx = gyro_dps.x * kDegToRad;
  const float wy = gyro_dps.y * kDegToRad;
  const float wz = gyro_dps.z * kDegToRad;

  const Vec3 dg{
      -(wy * g_body_.z - wz * g_body_.y),
      -(wz * g_body_.x - wx * g_body_.z),
      -(wx * g_body_.y - wy * g_body_.x),
  };
  g_body_.x += dg.x * dt_s;
  g_body_.y += dg.y * dt_s;
  g_body_.z += dg.z * dt_s;

  // Normalize g_body_
  float gn = std::sqrt(g_body_.x * g_body_.x + g_body_.y * g_body_.y + g_body_.z * g_body_.z);
  if (gn > 1e-6f) {
    g_body_.x /= gn;
    g_body_.y /= gn;
    g_body_.z /= gn;
  } else {
    g_body_ = {0.0f, 0.0f, 1.0f};
  }

  // Trust accelerometer for gravity vector only near 1g (ignores heavy thrust/crash spikes).
  const float accel_mag_sq =
      accel_g.x * accel_g.x + accel_g.y * accel_g.y + accel_g.z * accel_g.z;

  if (accel_mag_sq > (0.75f * 0.75f) && accel_mag_sq < (1.25f * 1.25f)) {
    const float inv_mag = 1.0f / std::sqrt(accel_mag_sq);
    // At rest in FRD frame, MEMS accel measures specific force (0, 0, -1g), so -accel_g points down.
    const float agx = -accel_g.x * inv_mag;
    const float agy = -accel_g.y * inv_mag;
    const float agz = -accel_g.z * inv_mag;

    g_body_.x = alpha_ * g_body_.x + (1.0f - alpha_) * agx;
    g_body_.y = alpha_ * g_body_.y + (1.0f - alpha_) * agy;
    g_body_.z = alpha_ * g_body_.z + (1.0f - alpha_) * agz;

    gn = std::sqrt(g_body_.x * g_body_.x + g_body_.y * g_body_.y + g_body_.z * g_body_.z);
    if (gn > 1e-6f) {
      g_body_.x /= gn;
      g_body_.y /= gn;
      g_body_.z /= gn;
    }
  }

  // Extract roll & pitch directly from body-frame gravity vector
  state_.roll_deg = std::atan2(g_body_.y, g_body_.z) * kRadToDeg;
  const float horiz = std::sqrt(g_body_.y * g_body_.y + g_body_.z * g_body_.z);
  state_.pitch_deg = clampf(std::atan2(-g_body_.x, horiz) * kRadToDeg, -89.9f, 89.9f);

  // Integrate world-vertical yaw component
  state_.yaw_deg += (gyro_dps.x * g_body_.x + gyro_dps.y * g_body_.y + gyro_dps.z * g_body_.z) * dt_s;
  while (state_.yaw_deg > 180.0f) state_.yaw_deg -= 360.0f;
  while (state_.yaw_deg < -180.0f) state_.yaw_deg += 360.0f;

  return state_;
}

}  // namespace fc
