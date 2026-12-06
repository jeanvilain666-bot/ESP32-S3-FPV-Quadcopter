#pragma once

#include <cstdint>

namespace fc {

struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;

  constexpr Vec3 operator+(const Vec3& o) const {
    return {x + o.x, y + o.y, z + o.z};
  }
  constexpr Vec3 operator-(const Vec3& o) const {
    return {x - o.x, y - o.y, z - o.z};
  }
  constexpr Vec3 operator*(float s) const {
    return {x * s, y * s, z * s};
  }
};

struct AttitudeState {
  float roll_deg = 0.0f;
  float pitch_deg = 0.0f;
  float yaw_deg = 0.0f;
};

enum class FlightMode : uint8_t {
  ACRO = 0,
  ANGLE = 1,
};

enum class ArmState : uint8_t {
  DISARMED = 0,
  ARMED = 1,
  FAILSAFE = 2,
};

struct RcSetpoints {
  float throttle = 0.0f;    // [0.0, 1.0]
  float roll = 0.0f;        // [-1.0, 1.0] (+ right)
  float pitch = 0.0f;       // [-1.0, 1.0] (+ nose up)
  float yaw = 0.0f;         // [-1.0, 1.0] (+ nose right / CW)
  bool arm_switch = false;
  bool angle_mode = false;
  bool link_ok = false;
  bool failsafe = true;
};

struct PidGains {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
  float ff = 0.0f;
  float d_lpf_hz = 80.0f;
  float i_limit = 0.30f;
};

struct FlightConfig {
  float loop_hz = 1000.0f;
  float gyro_lpf_hz = 110.0f;
  float gyro_notch_hz = 220.0f;
  float gyro_notch_q = 2.5f;
  bool enable_dynamic_notch = true;
  float dyn_notch_min_hz = 110.0f;
  float dyn_notch_max_hz = 380.0f;
  float dyn_notch_q = 3.0f;
  float complementary_alpha = 0.996f;

  float max_rate_roll_dps = 500.0f;
  float max_rate_pitch_dps = 500.0f;
  float max_rate_yaw_dps = 400.0f;

  float max_angle_deg = 45.0f;
  float angle_kp = 4.5f;

  float motor_idle = 0.055f;

  // Default starting gains for a 3-3.5" micro quad (normalized output units).
  // Always bench-verify and tune conservatively on maiden flights.
  PidGains roll{0.0014f, 0.0018f, 0.000022f, 0.00008f, 90.0f, 0.30f};
  PidGains pitch{0.0015f, 0.0019f, 0.000024f, 0.00008f, 90.0f, 0.30f};
  PidGains yaw{0.0022f, 0.0020f, 0.000000f, 0.00005f, 70.0f, 0.25f};
};

struct PidAxisTerms {
  float p = 0.0f;
  float i = 0.0f;
  float d = 0.0f;
  float ff = 0.0f;
};

struct PidTelemetry {
  PidAxisTerms roll{};
  PidAxisTerms pitch{};
  PidAxisTerms yaw{};
};

struct FaultStatus {
  bool fault_active = false;
  int8_t failed_motor = -1;  // -1 = healthy, 0..3 = M1..M4 failed
  float confidence = 0.0f;   // [0.0, 1.0]
};

// Betaflight Quad-X motor numbering (props-in):
//
//   Front (+X)
//  M4(CCW)   M2(CW)
//      \   /
//       \ /
//       / \
//      /   \
//  M3(CW)    M1(CCW)
//    Rear (-X)
//
// m[0] = M1 Rear-Right  (CCW)
// m[1] = M2 Front-Right (CW)
// m[2] = M3 Rear-Left   (CW)
// m[3] = M4 Front-Left  (CCW)
struct MotorOutputs {
  float m[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

}  // namespace fc
