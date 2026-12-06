#include "trajectory.hpp"

#include <cmath>

namespace fc {

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kRadToDeg = 180.0f / kPi;
constexpr float kGravity = 9.80665f;

float wrap_pi(float a) {
  while (a > kPi) a -= 2.0f * kPi;
  while (a < -kPi) a += 2.0f * kPi;
  return a;
}
}  // namespace

float MinSnapTrajectory::Poly5::eval(float t) const {
  return c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
}

float MinSnapTrajectory::Poly5::eval_d1(float t) const {
  return c[1] + t * (2.0f * c[2] + t * (3.0f * c[3] + t * (4.0f * c[4] + t * 5.0f * c[5])));
}

float MinSnapTrajectory::Poly5::eval_d2(float t) const {
  return 2.0f * c[2] + t * (6.0f * c[3] + t * (12.0f * c[4] + t * 20.0f * c[5]));
}

MinSnapTrajectory::Poly5 MinSnapTrajectory::solve_quintic(
    float p0, float v0, float a0, float p1, float v1, float a1, float T) {
  Poly5 p{};
  if (T <= 1e-4f) {
    p.c[0] = p1;
    return p;
  }
  const float T2 = T * T;
  const float T3 = T2 * T;
  const float T4 = T3 * T;
  const float T5 = T4 * T;

  p.c[0] = p0;
  p.c[1] = v0;
  p.c[2] = 0.5f * a0;

  const float dp = p1 - p0 - v0 * T - 0.5f * a0 * T2;
  const float dv = v1 - v0 - a0 * T;
  const float da = a1 - a0;

  // Closed-form minimum-jerk quintic boundary solution (C^2 continuous position/vel/acc)
  p.c[3] = (10.0f * dp) / T3 - (4.0f * dv) / T2 + (0.5f * da) / T;
  p.c[4] = (-15.0f * dp) / T4 + (7.0f * dv) / T3 - da / T2;
  p.c[5] = (6.0f * dp) / T5 - (3.0f * dv) / T4 + (0.5f * da) / T3;
  return p;
}

void MinSnapTrajectory::clear() {
  count_ = 0;
  seg_count_ = 0;
  built_ = false;
}

bool MinSnapTrajectory::add_waypoint(const Waypoint& wp) {
  if (count_ >= kMaxWaypoints) return false;
  if (count_ > 0 && wp.time_s <= wps_[count_ - 1].time_s + 1e-3f) return false;
  wps_[count_++] = wp;
  built_ = false;
  return true;
}

bool MinSnapTrajectory::build() {
  if (count_ < 2) return false;

  // Auto-shape smooth interior tangent velocities if left zero
  Vec3 vels[kMaxWaypoints];
  for (size_t i = 0; i < count_; ++i) {
    const Vec3& v = wps_[i].vel_ned;
    const bool has_vel = (v.x * v.x + v.y * v.y + v.z * v.z) > 1e-5f;
    if (has_vel || i == 0 || i + 1 == count_) {
      vels[i] = v;
    } else {
      const float dt_span = wps_[i + 1].time_s - wps_[i - 1].time_s;
      vels[i] = (wps_[i + 1].pos_ned - wps_[i - 1].pos_ned) * (1.0f / dt_span);
    }
  }

  seg_count_ = count_ - 1;
  for (size_t i = 0; i < seg_count_; ++i) {
    Segment& s = segs_[i];
    s.t0 = wps_[i].time_s;
    s.dt = wps_[i + 1].time_s - wps_[i].time_s;
    s.px = solve_quintic(wps_[i].pos_ned.x, vels[i].x, 0.0f,
                         wps_[i + 1].pos_ned.x, vels[i + 1].x, 0.0f, s.dt);
    s.py = solve_quintic(wps_[i].pos_ned.y, vels[i].y, 0.0f,
                         wps_[i + 1].pos_ned.y, vels[i + 1].y, 0.0f, s.dt);
    s.pz = solve_quintic(wps_[i].pos_ned.z, vels[i].z, 0.0f,
                         wps_[i + 1].pos_ned.z, vels[i + 1].z, 0.0f, s.dt);
    s.yaw0 = wps_[i].yaw_rad;
    s.dyaw = wrap_pi(wps_[i + 1].yaw_rad - wps_[i].yaw_rad);
  }
  built_ = true;
  return true;
}

float MinSnapTrajectory::duration_s() const {
  if (count_ == 0) return 0.0f;
  return wps_[count_ - 1].time_s;
}

TrajectoryPoint MinSnapTrajectory::sample(float t_s) const {
  TrajectoryPoint out{};
  if (!built_ || seg_count_ == 0) {
    out.finished = true;
    return out;
  }

  if (t_s <= wps_[0].time_s) {
    out.pos_ned = wps_[0].pos_ned;
    out.vel_ned = wps_[0].vel_ned;
    out.yaw_rad = wps_[0].yaw_rad;
    return out;
  }
  if (t_s >= wps_[count_ - 1].time_s) {
    out.pos_ned = wps_[count_ - 1].pos_ned;
    out.vel_ned = {0.0f, 0.0f, 0.0f};
    out.yaw_rad = wps_[count_ - 1].yaw_rad;
    out.finished = true;
    return out;
  }

  size_t idx = seg_count_ - 1;
  for (size_t i = 0; i < seg_count_; ++i) {
    if (t_s <= segs_[i].t0 + segs_[i].dt) {
      idx = i;
      break;
    }
  }
  const Segment& s = segs_[idx];
  const float tau = clampf(t_s - s.t0, 0.0f, s.dt);

  out.pos_ned = {s.px.eval(tau), s.py.eval(tau), s.pz.eval(tau)};
  out.vel_ned = {s.px.eval_d1(tau), s.py.eval_d1(tau), s.pz.eval_d1(tau)};
  out.acc_ned = {s.px.eval_d2(tau), s.py.eval_d2(tau), s.pz.eval_d2(tau)};

  // Smooth S-curve yaw interpolation
  const float u = tau / s.dt;
  const float blend = u * u * (3.0f - 2.0f * u);
  const float dblend = (6.0f * u * (1.0f - u)) / s.dt;
  out.yaw_rad = wrap_pi(s.yaw0 + s.dyaw * blend);
  out.yaw_rate_rps = s.dyaw * dblend;
  return out;
}

RcSetpoints Se3GuidanceController::compute_rc(const TrajectoryPoint& ref,
                                              const Vec3& pos_ned,
                                              const Vec3& vel_ned,
                                              float current_yaw_rad,
                                              float vbat_volts,
                                              bool armed) const {
  RcSetpoints rc{};
  rc.link_ok = true;
  rc.failsafe = false;
  rc.arm_switch = armed;
  rc.angle_mode = true;
  if (!armed) {
    return rc;
  }

  // 1. Desired world-frame acceleration (NED: +Z is down)
  const Vec3 e_pos = ref.pos_ned - pos_ned;
  const Vec3 e_vel = ref.vel_ned - vel_ned;

  const float ax_des = clampf(ref.acc_ned.x + g_.kp_xy * e_pos.x + g_.kd_xy * e_vel.x, -8.5f, 8.5f);
  const float ay_des = clampf(ref.acc_ned.y + g_.kp_xy * e_pos.y + g_.kd_xy * e_vel.y, -8.5f, 8.5f);
  const float az_des = clampf(ref.acc_ned.z + g_.kp_z * e_pos.z + g_.kd_z * e_vel.z, -8.0f, 6.5f);

  // Specific thrust vector pointing UP in NED = (ax_des, ay_des, az_des - g)
  // Magnitude of upward thrust acceleration = g - az_des
  const float thrust_up = clampf(kGravity - az_des, 2.5f, 22.0f);

  // 2. Rotate desired horizontal acceleration into heading-aligned body frame
  const float cy = std::cos(current_yaw_rad);
  const float sy = std::sin(current_yaw_rad);
  const float a_fwd = cy * ax_des + sy * ay_des;
  const float a_right = -sy * ax_des + cy * ay_des;

  // In FRD (+X fwd, +Y right, +Z down):
  //   Nose-down (negative pitch) accelerates +X forward  => pitch_des = -atan2(a_fwd, thrust_up)
  //   Right-wing-down (positive roll) accelerates +Y right => roll_des = +atan2(a_right, thrust_up)
  const float pitch_deg = clampf(-std::atan2(a_fwd, thrust_up) * kRadToDeg,
                                 -g_.max_tilt_deg, g_.max_tilt_deg);
  const float roll_deg = clampf(std::atan2(a_right, thrust_up) * kRadToDeg,
                                -g_.max_tilt_deg, g_.max_tilt_deg);

  // Tilt-compensated total specific thrust magnitude
  const float total_acc = std::sqrt(a_fwd * a_fwd + a_right * a_right + thrust_up * thrust_up);
  // Since thrust ~ u^1.5 * (vbat/16)^1.2, invert nonlinear thrust curve cleanly!
  const float vbat_comp = std::pow(16.0f / clampf(vbat_volts, 12.5f, 16.8f), 0.8f);
  const float thr_ratio = std::pow(total_acc / kGravity, 2.0f / 3.0f);
  rc.throttle = clampf(g_.hover_throttle * thr_ratio * vbat_comp, 0.08f, 0.94f);

  rc.roll = clampf(roll_deg / g_.max_tilt_deg, -1.0f, 1.0f);
  rc.pitch = clampf(pitch_deg / g_.max_tilt_deg, -1.0f, 1.0f);

  // Smooth yaw tracking
  const float yaw_err = wrap_pi(ref.yaw_rad - current_yaw_rad);
  const float desired_yaw_dps = (ref.yaw_rate_rps + g_.yaw_kp * yaw_err) * kRadToDeg;
  rc.yaw = clampf(desired_yaw_dps / 300.0f, -0.8f, 0.8f);

  return rc;
}

}  // namespace fc
