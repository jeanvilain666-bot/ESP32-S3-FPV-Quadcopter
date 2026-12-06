#pragma once

#include <cstddef>
#include <cstdint>

#include "types.hpp"

namespace fc {

struct Waypoint {
  Vec3 pos_ned{};        // Target position in NED (m): +X north/fwd, +Y east/right, +Z down (-alt)
  Vec3 vel_ned{};        // Desired pass-through velocity in NED (m/s)
  float time_s = 0.0f;   // Arrival time (s), strictly increasing
  float yaw_rad = 0.0f;  // Desired heading (rad, +CW from North)
};

struct TrajectoryPoint {
  Vec3 pos_ned{};
  Vec3 vel_ned{};
  Vec3 acc_ned{};
  float yaw_rad = 0.0f;
  float yaw_rate_rps = 0.0f;
  bool finished = false;
};

/// Zero-heap minimum-snap / minimum-jerk quintic-to-septic piecewise polynomial trajectory.
/// Supports up to 16 waypoints (suitable for both ESP32-S3 onboard autonomy and desktop sim).
class MinSnapTrajectory {
 public:
  static constexpr size_t kMaxWaypoints = 16;

  void clear();
  bool add_waypoint(const Waypoint& wp);
  /// Computes smooth segment boundary velocities (Catmull-Rom tangent auto-shaping
  /// where vel_ned is zero for interior waypoints) and builds polynomial coefficients.
  bool build();

  TrajectoryPoint sample(float t_s) const;
  float duration_s() const;
  size_t num_waypoints() const { return count_; }

 private:
  struct Poly5 {
    float c[6] = {};
    float eval(float tau) const;
    float eval_d1(float tau) const;
    float eval_d2(float tau) const;
  };
  struct Segment {
    float t0 = 0.0f;
    float dt = 1.0f;
    Poly5 px{}, py{}, pz{};
    float yaw0 = 0.0f;
    float dyaw = 0.0f;
  };

  static Poly5 solve_quintic(float p0, float v0, float a0, float p1, float v1, float a1, float dt);

  Waypoint wps_[kMaxWaypoints]{};
  Segment segs_[kMaxWaypoints]{};
  size_t count_ = 0;
  size_t seg_count_ = 0;
  bool built_ = false;
};

/// Geometric SE(3) Position & Trajectory Guidance Controller.
/// Computes desired specific thrust vector in world NED and projects it into
/// body-aligned Angle-mode RC setpoints (or Acro-rate pulses during aerobatics)
/// that feed directly into `fc::FlightControllerCore`.
class Se3GuidanceController {
 public:
  struct Gains {
    float kp_xy = 3.2f;
    float kd_xy = 2.6f;
    float kp_z = 5.5f;
    float kd_z = 3.6f;
    float hover_throttle = 0.375f;
    float max_tilt_deg = 35.0f;
    float yaw_kp = 1.6f;
  };

  explicit Se3GuidanceController(const Gains& g = Gains{}) : g_(g) {}
  void set_gains(const Gains& g) { g_ = g; }

  RcSetpoints compute_rc(const TrajectoryPoint& ref,
                         const Vec3& pos_ned,
                         const Vec3& vel_ned,
                         float current_yaw_rad,
                         float vbat_volts = 16.0f,
                         bool armed = true) const;

 private:
  Gains g_{};
};

}  // namespace fc
