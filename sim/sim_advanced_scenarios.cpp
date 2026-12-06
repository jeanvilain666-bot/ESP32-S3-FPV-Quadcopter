#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "autotune.hpp"
#include "quad_physics.hpp"
#include "trajectory.hpp"

using namespace fc;
using namespace fc::sim;

namespace {

struct TrajFrame {
  float t = 0.0f;
  float pos_b[3] = {};
  float vel_b[3] = {};
  float mat_b[9] = {};
  float motors[4] = {};
  float att[3] = {};
  float thr = 0.0f;
  float vbat = 16.8f;
  float wind = 0.0f;
  float notch_hz = 220.0f;
  float ge = 1.0f;
  PidTelemetry pid{};
  bool acro_flip = false;
};

void capture_frame(const QuadSimPlant& plant, float t, float thr, bool acro_flip, TrajFrame& f) {
  f.t = t;
  plant.get_blender_pose(f.pos_b, f.mat_b);
  f.vel_b[0] = plant.vel_ned().x;
  f.vel_b[1] = -plant.vel_ned().y;
  f.vel_b[2] = -plant.vel_ned().z;
  for (int i = 0; i < 4; ++i) f.motors[i] = plant.motors()[i];
  f.att[0] = plant.attitude().roll_deg;
  f.att[1] = plant.attitude().pitch_deg;
  f.att[2] = plant.attitude().yaw_deg;
  f.thr = thr;
  f.vbat = plant.vbat_volts();
  const Vec3& w = plant.wind_ned();
  f.wind = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
  f.notch_hz = plant.dyn_notch_hz();
  f.ge = plant.ground_effect_factor();
  f.pid = plant.pid_telemetry();
  f.acro_flip = acro_flip;
}

void write_frame_json(std::ofstream& out, const TrajFrame& f) {
  out << "{\"t\": " << f.t
      << ", \"pos\": [" << f.pos_b[0] << ", " << f.pos_b[1] << ", " << f.pos_b[2] << "]"
      << ", \"vel\": [" << f.vel_b[0] << ", " << f.vel_b[1] << ", " << f.vel_b[2] << "]"
      << ", \"mat\": [[" << f.mat_b[0] << ", " << f.mat_b[1] << ", " << f.mat_b[2] << "], "
      << "[" << f.mat_b[3] << ", " << f.mat_b[4] << ", " << f.mat_b[5] << "], "
      << "[" << f.mat_b[6] << ", " << f.mat_b[7] << ", " << f.mat_b[8] << "]]"
      << ", \"motors\": [" << f.motors[0] << ", " << f.motors[1] << ", " << f.motors[2] << ", "
      << f.motors[3] << "]"
      << ", \"att\": [" << f.att[0] << ", " << f.att[1] << ", " << f.att[2] << "]"
      << ", \"thr\": " << f.thr
      << ", \"vbat\": " << f.vbat
      << ", \"wind\": " << f.wind
      << ", \"notch_hz\": " << f.notch_hz
      << ", \"ge\": " << f.ge
      << ", \"pid_r\": [" << f.pid.roll.p << ", " << f.pid.roll.i << ", " << f.pid.roll.d << "]"
      << ", \"pid_p\": [" << f.pid.pitch.p << ", " << f.pid.pitch.i << ", " << f.pid.pitch.d << "]"
      << ", \"acro_flip\": " << (f.acro_flip ? "true" : "false") << "}";
}

/// Scenario A: Autonomous SE(3) Minimum-Snap Gate Race + 360-deg Acro Backflip + LZ-2 Pinpoint Landing!
void generate_autonomous_gate_race(const std::string& out_path) {
  RealismConfig r;
  r.wind_speed_mps = 1.5f;
  QuadSimPlant plant(r);

  // Waypoints matching exact AirGate_01, AirGate_02, AirGate_03, and LZ-2 in Blender (NED: y=-Yb, z=-Zb):
  MinSnapTrajectory traj;
  traj.add_waypoint({{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.4f, 0.0f});
  traj.add_waypoint({{0.6f, 0.2f, -1.85f}, {2.2f, 0.8f, 0.0f}, 1.4f, 0.25f});
  traj.add_waypoint({{6.54f, 2.17f, -1.80f}, {5.2f, -0.5f, 0.0f}, 2.9f, -0.27f});     // AirGate_01 center
  traj.add_waypoint({{15.32f, -0.97f, -1.85f}, {5.5f, -2.0f, -0.8f}, 4.8f, -0.42f});  // AirGate_02 center
  traj.add_waypoint({{19.5f, -2.75f, -3.55f}, {3.2f, -1.5f, 0.0f}, 6.1f, -0.35f});    // High apex before Acro flip
  traj.add_waypoint({{24.36f, -4.82f, -1.80f}, {4.2f, -1.2f, 0.2f}, 7.6f, -0.31f});   // AirGate_03 center
  traj.add_waypoint({{31.17f, -6.74f, -0.90f}, {0.0f, 0.0f, 0.5f}, 9.5f, -0.20f});    // Hover over LZ-2
  traj.add_waypoint({{31.17f, -6.74f, 0.0f}, {0.0f, 0.0f, 0.0f}, 10.6f, -0.20f});     // Pinpoint LZ-2 landing
  traj.build();

  Se3GuidanceController se3;
  constexpr float kTotalS = 11.0f;
  constexpr int kSteps = static_cast<int>(kTotalS / QuadSimPlant::kDt);
  constexpr int kRecordEvery = 20;  // 50 fps

  std::vector<TrajFrame> frames;
  frames.reserve(kSteps / kRecordEvery + 2);

  float g1_min = 99.0f, g2_min = 99.0f, g3_min = 99.0f;
  bool did_flip = false;
  float min_up_during_flip = 1.0f;
  float flip_accum_deg = 0.0f;

  // Trigger a crisp 360-deg Acro pitch-up backflip right over the high apex (t = 5.65s .. 6.45s)!
  bool in_flip = false;

  for (int step = 0; step <= kSteps; ++step) {
    const float t = static_cast<float>(step) * QuadSimPlant::kDt;
    RcSetpoints rc{};
    rc.link_ok = true;
    rc.failsafe = false;
    rc.arm_switch = (t >= 0.2f && t <= 10.65f);
    rc.angle_mode = true;

    if (rc.arm_switch && t >= 0.4f) {
      // Extract true heading from quaternion for world->body SE(3) projection
      float rmat[9];
      plant.quat_ned().to_matrix(rmat);
      const float yaw_rad = std::atan2(rmat[3], rmat[0]);

      if (!did_flip && t >= 5.65f && (-plant.pos_ned().z) > 2.6f) {
        in_flip = true;
        flip_accum_deg = 0.0f;
      }

      if (in_flip) {
        // Pure Acro-Mode 360-degree Power-Loop / Backflip (+pitch rate!)
        rc.angle_mode = false;
        rc.pitch = 0.85f;   // ~400+ deg/s crisp backflip
        rc.roll = 0.0f;
        rc.yaw = 0.0f;
        // Cut throttle slightly while inverted so we don't accelerate downward, punch on exit!
        const float up_c = plant.upright_cos();
        min_up_during_flip = std::fmin(min_up_during_flip, up_c);
        rc.throttle = (up_c > 0.2f) ? 0.52f : 0.14f;
        flip_accum_deg += std::fabs(plant.omega_body_rad_s().y) * kRadToDeg * QuadSimPlant::kDt;
        if (flip_accum_deg >= 342.0f || t > 6.55f) {
          in_flip = false;
          did_flip = true;
        }
      } else {
        const TrajectoryPoint ref = traj.sample(t);
        rc = se3.compute_rc(ref, plant.pos_ned(), plant.vel_ned(), yaw_rad, plant.vbat_volts(), true);
        if (t > 10.45f && (-plant.pos_ned().z) < 0.12f) {
          rc.throttle = 0.0f;
        }
      }
    }

    plant.step_1khz(rc);

    const Vec3 p = plant.pos_ned();
    auto dist3 = [](const Vec3& a, const Vec3& b) {
      return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
    };
    g1_min = std::fmin(g1_min, dist3(p, {6.54f, 2.17f, -1.80f}));
    g2_min = std::fmin(g2_min, dist3(p, {15.32f, -0.97f, -1.85f}));
    g3_min = std::fmin(g3_min, dist3(p, {24.36f, -4.82f, -1.80f}));

    if (step % kRecordEvery == 0) {
      TrajFrame f{};
      capture_frame(plant, t, rc.throttle, in_flip, f);
      frames.push_back(f);
    }
  }

  const float lz2_err = std::hypot(plant.pos_ned().x - 31.17f, plant.pos_ned().y - (-6.74f));

  std::ofstream out(out_path);
  out << "{\n  \"fps\": 50,\n"
      << "  \"metrics\": {\n"
      << "    \"gate1_miss_m\": " << g1_min << ",\n"
      << "    \"gate2_miss_m\": " << g2_min << ",\n"
      << "    \"gate3_miss_m\": " << g3_min << ",\n"
      << "    \"lz2_landing_err_m\": " << lz2_err << ",\n"
      << "    \"acro_flip_completed\": " << (did_flip ? "true" : "false") << ",\n"
      << "    \"min_upright_cos\": " << min_up_during_flip << "\n  },\n"
      << "  \"frames\": [\n";
  for (size_t i = 0; i < frames.size(); ++i) {
    out << "    ";
    write_frame_json(out, frames[i]);
    out << (i + 1 < frames.size() ? "," : "") << "\n";
  }
  out << "  ]\n}\n";

  std::printf(
      "[Scenario A: Autonomous SE(3) Gate Race + 360 Flip] G1=%.2fm G2=%.2fm G3=%.2fm | flip=%s (min_cos=%.2f) | LZ2 err=%.2fm\n",
      g1_min, g2_min, g3_min, did_flip ? "YES" : "NO", min_up_during_flip, lz2_err);
}

/// Scenario B: Live Relay Auto-Tune Convergence + Before vs. After Step-Response Course
void generate_autotune_comparison(const std::string& out_path) {
  // 1) Start with intentionally detuned / sluggish gains
  QuadSimPlant tune_plant;
  FlightConfig bad_cfg = tune_plant.flight_config();
  bad_cfg.roll = {0.00042f, 0.00035f, 0.000004f, 0.00001f, 90.0f, 0.30f};
  bad_cfg.pitch = {0.00045f, 0.00035f, 0.000004f, 0.00001f, 90.0f, 0.30f};
  bad_cfg.angle_kp = 1.6f;
  tune_plant.set_flight_config(bad_cfg);
  tune_plant.reset();

  // Hover & execute live Astrom-Hagglund Relay Auto-Tune in-flight!
  RcSetpoints rc{};
  rc.link_ok = true;
  rc.failsafe = false;
  rc.angle_mode = true;
  for (int i = 0; i < 20; ++i) tune_plant.step_1khz(rc);
  rc.arm_switch = true;
  for (int i = 0; i < 20; ++i) tune_plant.step_1khz(rc);

  for (int step = 0; step < 5000; ++step) {
    const float alt = -tune_plant.pos_ned().z;
    const float vz_up = -tune_plant.vel_ned().z;
    rc.throttle = clampf(0.38f + 0.22f * (2.2f - alt) - 0.16f * vz_up, 0.10f, 0.88f);
    if (step == 1200) {
      tune_plant.start_autotune(0.075f);
    }
    tune_plant.step_1khz(rc);
    if (tune_plant.autotune_state() == AutoTuneState::COMPLETE) {
      break;
    }
  }

  FlightConfig tuned_cfg = tune_plant.flight_config();
  tuned_cfg.angle_kp = 4.6f;  // Restore crisp outer angle loop alongside auto-tuned inner rate PIDs
  const AutoTuneResult at_res = tune_plant.autotune_result();

  // 2) Fly both Before (bad_cfg) and After (tuned_cfg) through the exact same fast gate S-curve!
  auto run_course = [](const FlightConfig& cfg) {
    QuadSimPlant p;
    p.set_flight_config(cfg);
    p.reset();
    Se3GuidanceController se3;
    MinSnapTrajectory tr;
    tr.add_waypoint({{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.3f, 0.0f});
    tr.add_waypoint({{6.54f, 2.17f, -1.85f}, {4.5f, -0.5f, 0.0f}, 2.6f, -0.27f});
    tr.add_waypoint({{15.32f, -0.97f, -1.85f}, {4.8f, -1.8f, 0.0f}, 4.8f, -0.42f});
    tr.add_waypoint({{24.36f, -4.82f, -1.85f}, {2.0f, -0.6f, 0.0f}, 7.0f, -0.31f});
    tr.build();

    std::vector<TrajFrame> fs;
    constexpr int kSteps = 7200;
    constexpr int kRec = 20;
    for (int step = 0; step <= kSteps; ++step) {
      const float t = static_cast<float>(step) * QuadSimPlant::kDt;
      RcSetpoints c{};
      c.link_ok = true;
      c.failsafe = false;
      c.arm_switch = (t >= 0.2f);
      c.angle_mode = true;
      if (c.arm_switch && t >= 0.35f) {
        float rm[9];
        p.quat_ned().to_matrix(rm);
        const float yaw_r = std::atan2(rm[3], rm[0]);
        c = se3.compute_rc(tr.sample(t), p.pos_ned(), p.vel_ned(), yaw_r, p.vbat_volts(), true);
      }
      p.step_1khz(c);
      if (step % kRec == 0) {
        TrajFrame tf{};
        capture_frame(p, t, c.throttle, false, tf);
        fs.push_back(tf);
      }
    }
    return fs;
  };

  auto before_fs = run_course(bad_cfg);
  auto after_fs = run_course(tuned_cfg);

  std::ofstream out(out_path);
  out << "{\n  \"fps\": 50,\n"
      << "  \"autotune\": {\n"
      << "    \"valid\": " << (at_res.valid ? "true" : "false") << ",\n"
      << "    \"roll_ku\": " << at_res.roll_ku << ", \"roll_tu_s\": " << at_res.roll_tu_s << ",\n"
      << "    \"pitch_ku\": " << at_res.pitch_ku << ", \"pitch_tu_s\": " << at_res.pitch_tu_s << ",\n"
      << "    \"before_roll_kp\": " << bad_cfg.roll.kp << ", \"after_roll_kp\": " << tuned_cfg.roll.kp << ",\n"
      << "    \"after_roll_ki\": " << tuned_cfg.roll.ki << ", \"after_roll_kd\": " << tuned_cfg.roll.kd << "\n  },\n"
      << "  \"tracks\": {\n    \"before\": [\n";
  for (size_t i = 0; i < before_fs.size(); ++i) {
    out << "      ";
    write_frame_json(out, before_fs[i]);
    out << (i + 1 < before_fs.size() ? "," : "") << "\n";
  }
  out << "    ],\n    \"after\": [\n";
  for (size_t i = 0; i < after_fs.size(); ++i) {
    out << "      ";
    write_frame_json(out, after_fs[i]);
    out << (i + 1 < after_fs.size() ? "," : "") << "\n";
  }
  out << "    ]\n  }\n}\n";

  std::printf(
      "[Scenario B: Relay PID Auto-Tune] valid=%s | Roll Kp %.5f -> %.5f (Ku=%.5f, Tu=%.3fs)\n",
      at_res.valid ? "YES" : "NO", bad_cfg.roll.kp, tuned_cfg.roll.kp, at_res.roll_ku, at_res.roll_tu_s);
}

}  // namespace

int main(int argc, char** argv) {
  std::string root = (argc > 1) ? argv[1] : "d:/Drone";
  generate_autonomous_gate_race(root + "/blender/autonomous_race_data.json");
  generate_autotune_comparison(root + "/blender/autotune_comparison_data.json");
  return 0;
}
