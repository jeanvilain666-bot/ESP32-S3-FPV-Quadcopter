#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <vector>

#include "quad_physics.hpp"

using namespace fc;
using namespace fc::sim;

namespace {
struct FrameSample {
  float t = 0.0f;
  float pos_b[3] = {};
  float vel_b[3] = {};
  float b_mat[9] = {};
  float m[4] = {};
  float roll_deg = 0.0f, pitch_deg = 0.0f, yaw_deg = 0.0f;
  float throttle = 0.0f;
  float vbat = 16.8f;
  float wind_mps = 0.0f;
  float dyn_notch_hz = 220.0f;
  float ground_effect = 1.0f;
  PidTelemetry pid{};
  int failed_motor = -1;
  bool fault_active = false;
};
}  // namespace

int main(int argc, char** argv) {
  const char* out_path = (argc > 1) ? argv[1] : "d:/Drone/blender/flight_sim_data.json";

  QuadSimPlant plant;
  constexpr float kTotalTimeS = 10.0f;
  constexpr int kTotalSteps = static_cast<int>(kTotalTimeS / QuadSimPlant::kDt);
  constexpr int kRecordEvery = 20;  // 50 fps

  std::vector<FrameSample> frames;
  frames.reserve(kTotalSteps / kRecordEvery + 2);

  float max_alt_m = 0.0f;
  float max_att_err_deg = 0.0f;

  for (int step = 0; step <= kTotalSteps; ++step) {
    const float t = static_cast<float>(step) * QuadSimPlant::kDt;

    RcSetpoints rc{};
    rc.link_ok = true;
    rc.failsafe = false;
    rc.arm_switch = (t >= 0.3f && t <= 9.6f);
    rc.angle_mode = true;

    float target_alt = 0.0f;
    if (t >= 0.5f && t < 2.0f) {
      target_alt = 2.0f * ((t - 0.5f) / 1.5f);
    } else if (t >= 2.0f && t < 7.8f) {
      target_alt = 2.0f + 0.35f * std::sin(2.0f * kPi * (t - 2.0f) / 5.8f);
    } else if (t >= 7.8f && t < 9.4f) {
      target_alt = 2.0f * (1.0f - (t - 7.8f) / 1.6f);
    }

    if (t >= 2.2f && t < 4.2f) {
      rc.pitch = -0.38f * std::sin(kPi * (t - 2.2f) / 2.0f);
      rc.roll = 0.22f * std::sin(kPi * (t - 2.2f) / 2.0f);
      rc.yaw = 0.18f;
    } else if (t >= 4.2f && t < 6.4f) {
      rc.pitch = -0.30f * std::sin(kPi * (t - 4.2f) / 2.2f);
      rc.roll = -0.30f * std::sin(kPi * (t - 4.2f) / 2.2f);
      rc.yaw = -0.22f;
    } else if (t >= 6.4f && t < 7.8f) {
      rc.pitch = 0.20f * std::sin(kPi * (t - 6.4f) / 1.4f);
      rc.roll = 0.0f;
      rc.yaw = 0.0f;
    }

    if (rc.arm_switch) {
      if (t < 0.5f || t > 9.4f) {
        rc.throttle = 0.0f;
      } else {
        const float alt = -plant.pos_ned().z;
        const float vz_up = -plant.vel_ned().z;
        const float hover_u = 0.385f;
        const float alt_err = target_alt - alt;
        rc.throttle = clampf(hover_u + 0.22f * alt_err - 0.14f * vz_up, 0.08f, 0.90f);
      }
    }

    plant.step_1khz(rc);

    max_alt_m = std::max(max_alt_m, -plant.pos_ned().z);
    if (t > 1.0f && t < 2.1f) {
      max_att_err_deg = std::max(max_att_err_deg, std::fabs(plant.attitude().roll_deg));
    }

    if (step % kRecordEvery == 0) {
      FrameSample fs{};
      fs.t = t;
      plant.get_blender_pose(fs.pos_b, fs.b_mat);
      fs.vel_b[0] = plant.vel_ned().x;
      fs.vel_b[1] = -plant.vel_ned().y;
      fs.vel_b[2] = -plant.vel_ned().z;
      for (int i = 0; i < 4; ++i) fs.m[i] = plant.motors()[i];
      fs.roll_deg = plant.attitude().roll_deg;
      fs.pitch_deg = plant.attitude().pitch_deg;
      fs.yaw_deg = plant.attitude().yaw_deg;
      fs.throttle = rc.throttle;
      fs.vbat = plant.vbat_volts();
      const Vec3& w = plant.wind_ned();
      fs.wind_mps = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
      fs.dyn_notch_hz = plant.dyn_notch_hz();
      fs.ground_effect = plant.ground_effect_factor();
      fs.pid = plant.pid_telemetry();
      fs.failed_motor = plant.fault_status().failed_motor;
      fs.fault_active = plant.fault_status().fault_active;
      frames.push_back(fs);
    }
  }

  std::ofstream out(out_path);
  if (!out) {
    std::fprintf(stderr, "Failed to write %s\n", out_path);
    return 1;
  }

  out << "{\n  \"fps\": 50,\n  \"frames\": [\n";
  for (size_t i = 0; i < frames.size(); ++i) {
    const auto& f = frames[i];
    out << "    {\"t\": " << f.t
        << ", \"pos\": [" << f.pos_b[0] << ", " << f.pos_b[1] << ", " << f.pos_b[2] << "]"
        << ", \"vel\": [" << f.vel_b[0] << ", " << f.vel_b[1] << ", " << f.vel_b[2] << "]"
        << ", \"mat\": [[" << f.b_mat[0] << ", " << f.b_mat[1] << ", " << f.b_mat[2] << "], "
        << "[" << f.b_mat[3] << ", " << f.b_mat[4] << ", " << f.b_mat[5] << "], "
        << "[" << f.b_mat[6] << ", " << f.b_mat[7] << ", " << f.b_mat[8] << "]]"
        << ", \"motors\": [" << f.m[0] << ", " << f.m[1] << ", " << f.m[2] << ", " << f.m[3] << "]"
        << ", \"att\": [" << f.roll_deg << ", " << f.pitch_deg << ", " << f.yaw_deg << "]"
        << ", \"thr\": " << f.throttle
        << ", \"vbat\": " << f.vbat
        << ", \"wind\": " << f.wind_mps
        << ", \"notch_hz\": " << f.dyn_notch_hz
        << ", \"ge\": " << f.ground_effect
        << ", \"pid_r\": [" << f.pid.roll.p << ", " << f.pid.roll.i << ", " << f.pid.roll.d << "]"
        << ", \"pid_p\": [" << f.pid.pitch.p << ", " << f.pid.pitch.i << ", " << f.pid.pitch.d << "]"
        << ", \"fault\": " << (f.fault_active ? f.failed_motor : -1) << "}"
        << (i + 1 < frames.size() ? "," : "") << "\n";
  }
  out << "  ]\n}\n";

  std::printf("Simulated %zu frames (10.0s). Peak altitude: %.2f m, Hover roll dev: %.2f deg\n",
              frames.size(), max_alt_m, max_att_err_deg);
  return 0;
}
