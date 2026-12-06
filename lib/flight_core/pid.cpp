#include "pid.hpp"

#include <cmath>

namespace fc {

void PidAxis::configure(const PidGains& gains, float loop_hz) {
  gains_ = gains;
  d_filter_.configure(gains.d_lpf_hz, loop_hz);
}

void PidAxis::reset() {
  integral_ = 0.0f;
  prev_meas_ = 0.0f;
  prev_setpoint_ = 0.0f;
  initialized_ = false;
  last_p_ = 0.0f;
  last_d_ = 0.0f;
  last_ff_ = 0.0f;
  d_filter_.reset(0.0f);
}

float PidAxis::update(float setpoint_dps, float meas_dps, float dt_s, bool allow_integral) {
  if (dt_s <= 0.0f) {
    return 0.0f;
  }

  if (!initialized_) {
    prev_meas_ = meas_dps;
    prev_setpoint_ = setpoint_dps;
    d_filter_.reset(0.0f);
    initialized_ = true;
  }

  const float error = setpoint_dps - meas_dps;

  // Proportional
  last_p_ = gains_.kp * error;

  // Integral with clamping & ground reset
  if (allow_integral) {
    integral_ += gains_.ki * error * dt_s;
    integral_ = clampf(integral_, -gains_.i_limit, gains_.i_limit);
  } else {
    integral_ = 0.0f;
  }

  // Derivative on measurement (avoids derivative kick on stick steps)
  const float raw_d_meas = (meas_dps - prev_meas_) / dt_s;
  const float filt_d_meas = d_filter_.apply(raw_d_meas);
  last_d_ = -gains_.kd * filt_d_meas;

  // Feedforward on setpoint rate of change
  const float d_sp = (setpoint_dps - prev_setpoint_) / dt_s;
  last_ff_ = gains_.ff * d_sp;

  prev_meas_ = meas_dps;
  prev_setpoint_ = setpoint_dps;

  return clampf(last_p_ + integral_ + last_d_ + last_ff_, -1.0f, 1.0f);
}

FlightControllerCore::FlightControllerCore(const FlightConfig& config) {
  configure(config);
}

void FlightControllerCore::configure(const FlightConfig& config) {
  cfg_ = config;
  roll_pid_.configure(cfg_.roll, cfg_.loop_hz);
  pitch_pid_.configure(cfg_.pitch, cfg_.loop_hz);
  yaw_pid_.configure(cfg_.yaw, cfg_.loop_hz);
}

void FlightControllerCore::reset() {
  roll_pid_.reset();
  pitch_pid_.reset();
  yaw_pid_.reset();
}

namespace {
// Mild cubic super-rate curve for smooth center stick + snappy full deflection.
float apply_expo(float stick, float expo = 0.25f) {
  const float s = clampf(stick, -1.0f, 1.0f);
  return (1.0f - expo) * s + expo * s * s * s;
}
}  // namespace

AxisCommands FlightControllerCore::step(const RcSetpoints& rc,
                                        const Vec3& filtered_gyro_dps,
                                        const AttitudeState& attitude,
                                        float dt_s,
                                        bool armed) {
  if (!armed) {
    reset();
    return {};
  }

  float target_roll_dps = 0.0f;
  float target_pitch_dps = 0.0f;

  if (rc.angle_mode) {
    // Outer angle P-loop maps stick -> target angle -> target angular velocity
    const float target_roll_deg = clampf(rc.roll, -1.0f, 1.0f) * cfg_.max_angle_deg;
    const float target_pitch_deg = clampf(rc.pitch, -1.0f, 1.0f) * cfg_.max_angle_deg;
    target_roll_dps = clampf((target_roll_deg - attitude.roll_deg) * cfg_.angle_kp,
                             -cfg_.max_rate_roll_dps, cfg_.max_rate_roll_dps);
    target_pitch_dps = clampf((target_pitch_deg - attitude.pitch_deg) * cfg_.angle_kp,
                              -cfg_.max_rate_pitch_dps, cfg_.max_rate_pitch_dps);
  } else {
    target_roll_dps = apply_expo(rc.roll) * cfg_.max_rate_roll_dps;
    target_pitch_dps = apply_expo(rc.pitch) * cfg_.max_rate_pitch_dps;
  }

  const float target_yaw_dps = apply_expo(rc.yaw) * cfg_.max_rate_yaw_dps;

  // Do not wind up integral on the bench/ground at near-zero throttle
  const bool allow_i = rc.throttle > 0.06f;

  AxisCommands cmd;
  cmd.roll = roll_pid_.update(target_roll_dps, filtered_gyro_dps.x, dt_s, allow_i);
  cmd.pitch = pitch_pid_.update(target_pitch_dps, filtered_gyro_dps.y, dt_s, allow_i);
  cmd.yaw = yaw_pid_.update(target_yaw_dps, filtered_gyro_dps.z, dt_s, allow_i);
  return cmd;
}

}  // namespace fc
