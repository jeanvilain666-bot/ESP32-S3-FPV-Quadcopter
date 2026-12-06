#pragma once

#include <cstdint>

#include "types.hpp"

namespace fc {

/// Detects mid-air single-motor / propeller loss from sustained coupled
/// roll, pitch, and yaw angular-rate divergence against commanded torque.
class MotorFailureDetector {
 public:
  void reset();

  /// Updates failure detector at loop rate (e.g. 1000 Hz).
  /// @param armed True when flight controller is armed
  /// @param throttle Normalized collective throttle [0, 1]
  /// @param gyro_dps Filtered body angular velocity (deg/s)
  /// @param roll_cmd Normalized PID roll output [-1, 1]
  /// @param pitch_cmd Normalized PID pitch output [-1, 1]
  /// @param yaw_cmd Normalized PID yaw output [-1, 1]
  /// @param dt_s Timestep in seconds
  FaultStatus update(bool armed,
                     float throttle,
                     const Vec3& gyro_dps,
                     float roll_cmd,
                     float pitch_cmd,
                     float yaw_cmd,
                     float dt_s);

  /// Explicitly latch a known motor failure (e.g. ESC telemetry dropout or HIL test).
  void latch_failure(int8_t motor_idx);

  const FaultStatus& status() const { return status_; }

 private:
  FaultStatus status_{};
  float motor_score_[4] = {};
};

/// 3-motor Relaxed-Hover Fault-Tolerant Controller (sacrifices yaw authority to
/// preserve roll, pitch, and vertical thrust using the remaining 3 healthy motors).
///
/// Uses the body-frame gravity unit vector (accurate even under rapid yaw spin)
/// plus body-frame angular-rate damping with gyroscopic cross-coupling awareness.
class FaultTolerantController {
 public:
  void reset();

  /// Computes emergency 3-motor outputs with failed_motor forced to 0.0.
  /// @param throttle Collective thrust command [0, 1]
  /// @param rc_roll Pilot desired bank [-1, 1] (used gently during emergency descent)
  /// @param rc_pitch Pilot desired pitch [-1, 1]
  /// @param gravity_body Unit gravity vector in body FRD frame (+Z down at level)
  /// @param gyro_dps Filtered gyro rates in body FRD frame (deg/s)
  /// @param failed_motor Index of failed motor (0=M1_RR, 1=M2_FR, 2=M3_RL, 3=M4_FL)
  /// @param motor_idle Minimum idle spin for healthy motors
  MotorOutputs step(float throttle,
                    float rc_roll,
                    float rc_pitch,
                    const Vec3& gravity_body,
                    const Vec3& gyro_dps,
                    int8_t failed_motor,
                    float motor_idle = 0.055f);

 private:
  float spin_phase_ = 0.0f;
};

}  // namespace fc
