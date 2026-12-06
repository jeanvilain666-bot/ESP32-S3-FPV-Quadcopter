#include "fault_tolerant.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;

// Quad-X torque sign matrix per motor:
// m[0] M1 Rear-Right  (CCW): r=-1, p=-1, y=+1
// m[1] M2 Front-Right (CW):  r=-1, p=+1, y=-1
// m[2] M3 Rear-Left   (CW):  r=+1, p=-1, y=-1
// m[3] M4 Front-Left  (CCW): r=+1, p=+1, y=+1
constexpr float kRollSign[4] = {-1.0f, -1.0f, +1.0f, +1.0f};
constexpr float kPitchSign[4] = {-1.0f, +1.0f, -1.0f, +1.0f};
constexpr float kYawSign[4] = {+1.0f, -1.0f, -1.0f, +1.0f};

}  // namespace

void MotorFailureDetector::reset() {
  status_ = FaultStatus{};
  for (float& s : motor_score_) {
    s = 0.0f;
  }
}

void MotorFailureDetector::latch_failure(int8_t motor_idx) {
  if (motor_idx >= 0 && motor_idx < 4) {
    status_.fault_active = true;
    status_.failed_motor = motor_idx;
    status_.confidence = 1.0f;
  }
}

FaultStatus MotorFailureDetector::update(bool armed,
                                         float throttle,
                                         const Vec3& gyro_dps,
                                         float roll_cmd,
                                         float pitch_cmd,
                                         float yaw_cmd,
                                         float dt_s) {
  if (!armed || dt_s <= 0.0f) {
    reset();
    return status_;
  }
  if (status_.fault_active) {
    return status_;
  }

  // Only inspect when actively airborne / under meaningful thrust
  if (throttle < 0.22f) {
    for (float& s : motor_score_) {
      s = std::max(0.0f, s - 3.0f * dt_s);
    }
    return status_;
  }

  // If motor k loses thrust completely, the quad experiences an uncommanded torque
  // OPPOSITE to motor k's sign:
  //   roll_drop  ~ -kRollSign[k]
  //   pitch_drop ~ -kPitchSign[k]
  //   yaw_drop   ~ -kYawSign[k]
  // Meanwhile the PID reacts by saturating roll_cmd/pitch_cmd/yaw_cmd WITH kRollSign[k] etc.
  const float norm_rx = clampf(gyro_dps.x / 180.0f, -2.0f, 2.0f);
  const float norm_ry = clampf(gyro_dps.y / 180.0f, -2.0f, 2.0f);
  const float norm_rz = clampf(gyro_dps.z / 200.0f, -2.0f, 2.0f);

  float best_score = 0.0f;
  int best_idx = -1;

  for (int k = 0; k < 4; ++k) {
    // Agreement between observed tumbling direction and losing motor k:
    const float r_match = -kRollSign[k] * norm_rx;
    const float p_match = -kPitchSign[k] * norm_ry;
    const float y_match = -kYawSign[k] * norm_rz;

    // PID fighting hard in the direction of motor k trying to hold attitude:
    const float cmd_fight =
        kRollSign[k] * roll_cmd + kPitchSign[k] * pitch_cmd + 0.5f * kYawSign[k] * yaw_cmd;

    const bool multi_axis_signature =
        (r_match > 0.22f && p_match > 0.22f && (y_match > 0.05f || cmd_fight > 0.20f));

    if (multi_axis_signature) {
      const float evidence = (r_match + p_match + 0.5f * std::max(0.0f, y_match)) * 9.5f;
      motor_score_[k] = std::min(1.5f, motor_score_[k] + evidence * dt_s);
    } else {
      motor_score_[k] = std::max(0.0f, motor_score_[k] - 4.0f * dt_s);
    }

    if (motor_score_[k] > best_score) {
      best_score = motor_score_[k];
      best_idx = k;
    }
  }

  status_.confidence = clampf(best_score, 0.0f, 1.0f);
  if (best_score >= 1.0f && best_idx >= 0) {
    status_.fault_active = true;
    status_.failed_motor = static_cast<int8_t>(best_idx);
    status_.confidence = 1.0f;
  }
  return status_;
}

void FaultTolerantController::reset() {
  spin_phase_ = 0.0f;
}

MotorOutputs FaultTolerantController::step(float throttle,
                                           float rc_roll,
                                           float rc_pitch,
                                           const Vec3& gravity_body,
                                           const Vec3& gyro_dps,
                                           int8_t failed_motor,
                                           float motor_idle) {
  MotorOutputs out{};
  if (failed_motor < 0 || failed_motor > 3) {
    return out;
  }

  // Diagonal opposite of failed_motor (0<->3, 1<->2)
  const int d = 3 - failed_motor;
  // Remaining healthy diagonal pair (a, b) carries primary collective thrust
  int pair[2] = {};
  int pi = 0;
  for (int i = 0; i < 4; ++i) {
    if (i != failed_motor && i != d) {
      pair[pi++] = i;
    }
  }
  const int a = pair[0];
  const int b = pair[1];

  // Desired body-frame gravity target (level hover: g_des = (0, 0, +1)).
  const float des_gx = clampf(-0.15f * rc_pitch, -0.20f, 0.20f);
  const float des_gy = clampf(0.15f * rc_roll, -0.20f, 0.20f);
  const float eg_x = gravity_body.x - des_gx;
  const float eg_y = gravity_body.y - des_gy;
  const float gz_safe = std::max(0.35f, gravity_body.z);

  const float wx = gyro_dps.x * kDegToRad;
  const float wy = gyro_dps.y * kDegToRad;
  const float wz = clampf(gyro_dps.z * kDegToRad, -28.0f, 28.0f);

  // Exact reduced-attitude kinematics under rapid yaw spin (Mueller & D'Andrea):
  //   dg_x/dt = +wz * g_y - wy * g_z
  //   dg_y/dt = -wz * g_x + wx * g_z
  // Solving for desired (wx*, wy*) that cancels spin precession and drives (eg_x, eg_y) -> 0:
  constexpr float kKpAtt = 4.2f;    // rad/s per rad of tilt error
  constexpr float kKwRate = 0.085f; // linear thrust-units per (rad/s) rate error

  const float wx_des = clampf((wz * eg_x - kKpAtt * eg_y) / gz_safe, -8.0f, 8.0f);
  const float wy_des = clampf((wz * eg_y + kKpAtt * eg_x) / gz_safe, -8.0f, 8.0f);

  const float r_cmd = clampf(kKwRate * (wx_des - wx), -0.65f, 0.65f);
  const float p_cmd = clampf(kKwRate * (wy_des - wy), -0.65f, 0.65f);

  // Convert normalized collective throttle [0,1] into 3-motor thrust budget (linear thrust units).
  const float thr_clamped = clampf(throttle, 0.0f, 1.0f);
  const float t_total = clampf(4.0f * std::pow(thr_clamped, 1.5f), 0.14f, 2.20f);

  // Exact 3x3 linear inverse for (T_total, R, P) with T_failed = 0:
  //   T_d = 0.5 * (r_d * R + p_d * P)       (clamped >= 0; active whenever torque aligns with d)
  //   T_a = 0.5 * (T - T_d) + 0.25 * (r_a * R + p_a * P)
  //   T_b = 0.5 * (T - T_d) - 0.25 * (r_a * R + p_a * P)
  float t_d = clampf(0.5f * (kRollSign[d] * r_cmd + kPitchSign[d] * p_cmd), 0.0f, 0.55f);

  const float diff_ab = 0.25f * (kRollSign[a] * r_cmd + kPitchSign[a] * p_cmd);
  const float half_rem = 0.5f * std::max(0.10f, t_total - t_d);
  float t_a = half_rem + diff_ab;
  float t_b = half_rem - diff_ab;

  // Desaturate diagonal pair (a, b) if either exceeds [0.02, 1.0]
  const float max_ab = std::max(t_a, t_b);
  if (max_ab > 1.0f) {
    const float shift = max_ab - 1.0f;
    t_a -= shift;
    t_b -= shift;
  }
  const float min_ab = std::min(t_a, t_b);
  if (min_ab < 0.02f) {
    const float shift = 0.02f - min_ab;
    t_a += shift;
    t_b += shift;
  }

  t_a = clampf(t_a, 0.0f, 1.0f);
  t_b = clampf(t_b, 0.0f, 1.0f);

  auto thrust_to_cmd = [motor_idle](float t_lin) -> float {
    if (t_lin <= 1e-4f) return motor_idle;
    return clampf(std::pow(t_lin, 2.0f / 3.0f), motor_idle, 1.0f);
  };

  out.m[failed_motor] = 0.0f;
  out.m[a] = thrust_to_cmd(t_a);
  out.m[b] = thrust_to_cmd(t_b);
  out.m[d] = (t_d > 0.005f) ? thrust_to_cmd(t_d) : 0.0f;

  return out;
}

}  // namespace fc
