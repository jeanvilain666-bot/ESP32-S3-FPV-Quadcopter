#pragma once

#include "filters.hpp"
#include "types.hpp"

namespace fc {

/// Single-axis angular rate PID controller with D-on-measurement,
/// D-term low-pass filtering, setpoint feedforward, and anti-windup.
class PidAxis {
 public:
  void configure(const PidGains& gains, float loop_hz);
  void reset();

  /// Computes normalized axis control effort [-1, 1].
  /// @param setpoint_dps Desired angular velocity in deg/s
  /// @param meas_dps Measured gyro angular velocity in deg/s
  /// @param dt_s Loop timestep in seconds
  /// @param allow_integral Enables integral accumulation (disable when disarmed or on ground)
  float update(float setpoint_dps, float meas_dps, float dt_s, bool allow_integral);

  float last_p() const { return last_p_; }
  float last_i() const { return integral_; }
  float last_d() const { return last_d_; }
  float last_ff() const { return last_ff_; }

 private:
  PidGains gains_{};
  Pt1LowPass d_filter_{};
  float integral_ = 0.0f;
  float prev_meas_ = 0.0f;
  float prev_setpoint_ = 0.0f;
  bool initialized_ = false;

  float last_p_ = 0.0f;
  float last_d_ = 0.0f;
  float last_ff_ = 0.0f;
};

struct AxisCommands {
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
};

/// Dual-mode (Acro rate / Angle self-level) 3-axis flight controller.
class FlightControllerCore {
 public:
  explicit FlightControllerCore(const FlightConfig& config = FlightConfig{});

  void configure(const FlightConfig& config);
  const FlightConfig& config() const { return cfg_; }
  void reset();

  /// Maps normalized RC stick [-1, 1] with expo/rates and computes PID outputs.
  AxisCommands step(const RcSetpoints& rc,
                    const Vec3& filtered_gyro_dps,
                    const AttitudeState& attitude,
                    float dt_s,
                    bool armed);

  /// Snapshot of the latest P, I, D, FF effort on all three axes for OSD / Blackbox / HIL.
  PidTelemetry last_telemetry() const {
    return PidTelemetry{
        {roll_pid_.last_p(), roll_pid_.last_i(), roll_pid_.last_d(), roll_pid_.last_ff()},
        {pitch_pid_.last_p(), pitch_pid_.last_i(), pitch_pid_.last_d(), pitch_pid_.last_ff()},
        {yaw_pid_.last_p(), yaw_pid_.last_i(), yaw_pid_.last_d(), yaw_pid_.last_ff()},
    };
  }

 private:
  FlightConfig cfg_{};
  PidAxis roll_pid_{};
  PidAxis pitch_pid_{};
  PidAxis yaw_pid_{};
};

}  // namespace fc
