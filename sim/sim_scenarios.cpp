#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "blackbox.hpp"
#include "quad_physics.hpp"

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
  int fault_motor = -1;
  bool phys_failed = false;
};

void capture_frame(const QuadSimPlant& plant, float t, float thr, TrajFrame& f) {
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
  f.fault_motor = plant.fault_status().fault_active ? plant.fault_status().failed_motor : -1;
  f.phys_failed = (plant.physical_failed_motor() >= 0);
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
      << ", \"fault\": " << f.fault_motor
      << ", \"prop_lost\": " << (f.phys_failed ? "true" : "false") << "}";
}

RcSetpoints eval_course_rc(float t, const QuadSimPlant& plant) {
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
  }

  if (rc.arm_switch) {
    if (t < 0.5f || t > 9.4f) {
      rc.throttle = 0.0f;
    } else {
      const float alt = -plant.pos_ned().z;
      const float vz_up = -plant.vel_ned().z;
      rc.throttle = clampf(0.385f + 0.22f * (target_alt - alt) - 0.14f * vz_up, 0.08f, 0.90f);
    }
  }
  return rc;
}

/// Scenario 1: Mid-air M2 Front-Right propeller detachment & 3-motor relaxed-hover survival!
void generate_failure_scenario(const std::string& out_path) {
  RealismConfig r;
  r.wind_speed_mps = 1.2f;
  r.enable_fault_recovery = true;
  QuadSimPlant plant(r);

  constexpr float kTotalS = 8.0f;
  constexpr int kSteps = static_cast<int>(kTotalS / QuadSimPlant::kDt);
  constexpr int kFailureStep = 3200;  // t = 3.2 s, flying briskly at ~3.0 m altitude
  constexpr int kRecordEvery = 20;    // 50 fps

  std::vector<TrajFrame> frames;
  frames.reserve(kSteps / kRecordEvery + 2);
  bool landed = false;
  int detect_step = -1;

  for (int step = 0; step <= kSteps; ++step) {
    const float t = static_cast<float>(step) * QuadSimPlant::kDt;
    RcSetpoints rc{};
    rc.link_ok = true;
    rc.failsafe = false;
    rc.angle_mode = true;
    rc.arm_switch = (t >= 0.25f && !landed);

    if (step == kFailureStep) {
      plant.inject_motor_failure(1);  // Detach M2_FR!
    }

    const float alt = -plant.pos_ned().z;
    const float vz_up = -plant.vel_ned().z;

    if (rc.arm_switch) {
      if (t < 0.45f) {
        rc.throttle = 0.0f;
      } else if (!plant.fault_status().fault_active) {
        const float tgt_alt = (t < 1.8f) ? (3.0f * (t - 0.45f) / 1.35f) : 3.0f;
        rc.throttle = clampf(0.405f + 0.22f * (tgt_alt - alt) - 0.14f * vz_up, 0.10f, 0.90f);
        if (t >= 1.8f && t < 3.4f) {
          rc.pitch = -0.26f;  // Cruises smoothly forward over runway before prop loss
        }
      } else {
        if (detect_step < 0) detect_step = step;
        // 3-motor emergency controlled descent & soft flare touchdown
        const float target_vz = (alt > 0.45f) ? -0.95f : -0.38f;
        rc.throttle = clampf(0.345f + 0.18f * (target_vz - vz_up), 0.14f, 0.85f);
        if (alt < 0.07f && step > kFailureStep + 800) {
          landed = true;
          rc.arm_switch = false;
          rc.throttle = 0.0f;
        }
      }
    }

    plant.step_1khz(rc);

    if (step % kRecordEvery == 0) {
      TrajFrame f{};
      capture_frame(plant, t, rc.throttle, f);
      frames.push_back(f);
    }
  }

  std::ofstream out(out_path);
  out << "{\n  \"fps\": 50,\n"
      << "  \"failure_frame\": " << (kFailureStep / kRecordEvery + 1) << ",\n"
      << "  \"detect_frame\": " << (detect_step > 0 ? (detect_step / kRecordEvery + 1) : -1) << ",\n"
      << "  \"failed_motor\": 1,\n"
      << "  \"frames\": [\n";
  for (size_t i = 0; i < frames.size(); ++i) {
    out << "    ";
    write_frame_json(out, frames[i]);
    out << (i + 1 < frames.size() ? "," : "") << "\n";
  }
  out << "  ]\n}\n";

  std::printf("[Scenario 1: Mid-Air M2 Failure] wrote %zu frames (detect_ms=%d, landed=%s) -> %s\n",
              frames.size(), detect_step - kFailureStep, landed ? "YES" : "NO", out_path.c_str());
}

/// Scenario 2: Ghost PID Comparison (Tuned Hero vs. Oscillating vs. Sluggish) on the same course
void generate_ghost_pid_scenario(const std::string& out_path) {
  auto run_with_cfg = [](const FlightConfig& cfg) {
    QuadSimPlant plant;
    plant.set_flight_config(cfg);
    plant.reset();

    constexpr int kSteps = 10000;
    constexpr int kRecordEvery = 20;
    std::vector<TrajFrame> frames;
    frames.reserve(kSteps / kRecordEvery + 2);
    for (int step = 0; step <= kSteps; ++step) {
      const float t = static_cast<float>(step) * QuadSimPlant::kDt;
      const RcSetpoints rc = eval_course_rc(t, plant);
      plant.step_1khz(rc);
      if (step % kRecordEvery == 0) {
        TrajFrame f{};
        capture_frame(plant, t, rc.throttle, f);
        frames.push_back(f);
      }
    }
    return frames;
  };

  // 1) Tuned baseline
  QuadSimPlant base;
  FlightConfig cfg_tuned = base.flight_config();

  // 2) Oscillating (over-gained P/I + aggressive outer angle loop -> visible wobble & overshoot!)
  FlightConfig cfg_osc = cfg_tuned;
  cfg_osc.enable_dynamic_notch = false;
  cfg_osc.gyro_notch_hz = 160.0f;  // Mis-tuned fixed notch lets 220 Hz vibration leak through
  cfg_osc.roll.kp *= 2.1f;
  cfg_osc.roll.kd *= 1.35f;
  cfg_osc.pitch.kp *= 2.1f;
  cfg_osc.pitch.kd *= 1.35f;
  cfg_osc.angle_kp = 7.2f;

  // 3) Sluggish (under-gained P/I -> wide, mushy, laggy arcs)
  FlightConfig cfg_slug = cfg_tuned;
  cfg_slug.roll.kp *= 0.30f;
  cfg_slug.roll.ki *= 0.20f;
  cfg_slug.pitch.kp *= 0.30f;
  cfg_slug.pitch.ki *= 0.20f;
  cfg_slug.angle_kp = 1.45f;

  auto f_tuned = run_with_cfg(cfg_tuned);
  auto f_osc = run_with_cfg(cfg_osc);
  auto f_slug = run_with_cfg(cfg_slug);

  std::ofstream out(out_path);
  out << "{\n  \"fps\": 50,\n  \"tracks\": {\n";
  auto dump_track = [&](const char* name, const std::vector<TrajFrame>& fs, bool comma) {
    out << "    \"" << name << "\": [\n";
    for (size_t i = 0; i < fs.size(); ++i) {
      out << "      ";
      write_frame_json(out, fs[i]);
      out << (i + 1 < fs.size() ? "," : "") << "\n";
    }
    out << "    ]" << (comma ? "," : "") << "\n";
  };
  dump_track("tuned", f_tuned, true);
  dump_track("oscillating", f_osc, true);
  dump_track("sluggish", f_slug, false);
  out << "  }\n}\n";

  std::printf("[Scenario 2: Ghost PID Comparison] wrote 3 tracks x %zu frames -> %s\n",
              f_tuned.size(), out_path.c_str());
}

/// Scenario 3: Sim-to-Real Blackbox Logger (.bbl/.csv) + Replay Gap Quantification
void generate_sim2real_scenario(const std::string& bbl_path,
                                const std::string& csv_path,
                                const std::string& json_path) {
  // "Real" hardware flight: slightly different real-world wind, slight battery wear,
  // and minor 2.5g nose-right CG offset (unmodeled in nominal digital twin).
  RealismConfig real_r;
  real_r.wind_speed_mps = 3.1f;
  real_r.initial_soc = 0.88f;
  real_r.cg_torque_bias = {0.0025f, -0.0018f, 0.0004f};
  QuadSimPlant real_plant(real_r);

  constexpr int kSteps = 10000;
  constexpr int kLogEvery = 2;     // 500 Hz binary blackbox!
  constexpr int kRecordEvery = 20; // 50 fps Blender export

  std::ofstream bbl_out(bbl_path, std::ios::binary);
  std::ofstream csv_out(csv_path);
  csv_out << blackbox_csv_header() << "\n";

  std::vector<TrajFrame> real_frames;
  std::vector<RcSetpoints> recorded_rc;
  recorded_rc.reserve(kSteps + 1);

  for (int step = 0; step <= kSteps; ++step) {
    const float t = static_cast<float>(step) * QuadSimPlant::kDt;
    const RcSetpoints rc = eval_course_rc(t, real_plant);
    recorded_rc.push_back(rc);
    real_plant.step_1khz(rc);

    if (step % kLogEvery == 0) {
      const BlackboxFrame bb = real_plant.capture_blackbox();
      uint8_t pkt[BlackboxFrame::kEncodedBytes];
      encode_blackbox_frame(bb, pkt);
      bbl_out.write(reinterpret_cast<const char*>(pkt), sizeof(pkt));

      char line[512];
      format_blackbox_csv(bb, line, sizeof(line));
      csv_out << line << "\n";
    }
    if (step % kRecordEvery == 0) {
      TrajFrame f{};
      capture_frame(real_plant, t, rc.throttle, f);
      real_frames.push_back(f);
    }
  }
  bbl_out.close();
  csv_out.close();

  // Now decode the binary .bbl file from disk and replay the EXACT decoded RC stick inputs
  // through the nominal digital twin (no CG bias, nominal wind) to measure Sim-to-Real gap!
  std::ifstream bbl_in(bbl_path, std::ios::binary);
  std::vector<BlackboxFrame> decoded;
  uint8_t pkt[BlackboxFrame::kEncodedBytes];
  while (bbl_in.read(reinterpret_cast<char*>(pkt), sizeof(pkt))) {
    BlackboxFrame f{};
    if (decode_blackbox_frame(pkt, f)) {
      decoded.push_back(f);
    }
  }

  RealismConfig sim_r;
  sim_r.wind_speed_mps = 2.5f;
  sim_r.initial_soc = 0.95f;
  QuadSimPlant sim_plant(sim_r);

  std::vector<TrajFrame> sim_frames;
  double att_sq_err = 0.0;
  double motor_sq_err = 0.0;
  size_t err_samples = 0;

  for (size_t i = 0; i < decoded.size(); ++i) {
    const auto& logf = decoded[i];
    RcSetpoints rc{};
    rc.link_ok = true;
    rc.failsafe = (logf.flags & kBbFlagFailsafe) != 0;
    rc.arm_switch = (logf.flags & kBbFlagArmed) != 0;
    rc.angle_mode = (logf.flags & kBbFlagAngleMode) != 0;
    rc.throttle = logf.rc_throttle;
    rc.roll = logf.rc_roll;
    rc.pitch = logf.rc_pitch;
    rc.yaw = logf.rc_yaw;

    // 500 Hz log -> 2 steps of 1 kHz sim per blackbox frame
    for (int sub = 0; sub < kLogEvery; ++sub) {
      sim_plant.step_1khz(rc);
    }

    const float dr = sim_plant.attitude().roll_deg - logf.att_deg[0];
    const float dp = sim_plant.attitude().pitch_deg - logf.att_deg[1];
    att_sq_err += static_cast<double>(dr * dr + dp * dp) * 0.5;
    for (int m = 0; m < 4; ++m) {
      const float dm = sim_plant.motors()[m] - logf.motors[m];
      motor_sq_err += static_cast<double>(dm * dm) * 0.25;
    }
    ++err_samples;

    if ((i * kLogEvery) % kRecordEvery == 0 && sim_frames.size() < real_frames.size()) {
      TrajFrame sf{};
      capture_frame(sim_plant, static_cast<float>(logf.time_us) * 1e-6f, rc.throttle, sf);
      sim_frames.push_back(sf);
    }
  }

  float max_pos_gap = 0.0f;
  const size_t n_common = std::min(real_frames.size(), sim_frames.size());
  for (size_t i = 0; i < n_common; ++i) {
    const float dx = real_frames[i].pos_b[0] - sim_frames[i].pos_b[0];
    const float dy = real_frames[i].pos_b[1] - sim_frames[i].pos_b[1];
    const float dz = real_frames[i].pos_b[2] - sim_frames[i].pos_b[2];
    max_pos_gap = std::fmax(max_pos_gap, std::sqrt(dx * dx + dy * dy + dz * dz));
  }
  const float att_rmse = std::sqrt(static_cast<float>(att_sq_err / std::max<size_t>(1, err_samples)));
  const float motor_rmse =
      std::sqrt(static_cast<float>(motor_sq_err / std::max<size_t>(1, err_samples)));

  std::ofstream out(json_path);
  out << "{\n  \"fps\": 50,\n"
      << "  \"decoded_blackbox_frames\": " << decoded.size() << ",\n"
      << "  \"metrics\": {\n"
      << "    \"attitude_rmse_deg\": " << att_rmse << ",\n"
      << "    \"motor_rmse\": " << motor_rmse << ",\n"
      << "    \"max_pos_gap_m\": " << max_pos_gap << "\n  },\n"
      << "  \"tracks\": {\n    \"real\": [\n";
  for (size_t i = 0; i < n_common; ++i) {
    out << "      ";
    write_frame_json(out, real_frames[i]);
    out << (i + 1 < n_common ? "," : "") << "\n";
  }
  out << "    ],\n    \"sim\": [\n";
  for (size_t i = 0; i < n_common; ++i) {
    out << "      ";
    write_frame_json(out, sim_frames[i]);
    out << (i + 1 < n_common ? "," : "") << "\n";
  }
  out << "    ]\n  }\n}\n";

  std::printf("[Scenario 3: Sim-to-Real Replay] decoded %zu BBL frames | att_rmse=%.2f deg, motor_rmse=%.4f, max_gap=%.2fm\n",
              decoded.size(), att_rmse, motor_rmse, max_pos_gap);
}

/// Scenario 4: Sweeping Resonance Before/After Dynamic FFT Notch Waterfall Dataset
void generate_fft_waterfall_data(const std::string& out_path) {
  DynamicNotchFilter dyn;
  dyn.configure(1000.0f, 110.0f, 380.0f, 3.0f, 180.0f);
  dyn.reset(0.0f);

  FastRng rng(0x53F71234u);
  constexpr int kSamples = 4000;  // 4.0 seconds @ 1000 Hz
  std::vector<float> raw_x(kSamples), filt_x(kSamples), true_hz(kSamples), tracked_hz(kSamples);

  float phase = 0.0f;
  float harm_phase = 0.0f;
  for (int i = 0; i < kSamples; ++i) {
    const float t = static_cast<float>(i) * 0.001f;
    // Sweep motor/frame resonance from 150 Hz up to 310 Hz and back down to 180 Hz
    const float f_res = 225.0f + 80.0f * std::sin(2.0f * kPi * 0.30f * t - 0.8f);
    phase += 2.0f * kPi * f_res * 0.001f;
    harm_phase += 2.0f * kPi * (f_res * 0.52f) * 0.001f;

    const float maneuver = 14.0f * std::sin(2.0f * kPi * 1.5f * t);
    const float noise = 2.2f * rng.gaussian();
    const float raw = maneuver + 28.0f * std::sin(phase) + 6.0f * std::sin(harm_phase) + noise;
    const float filt = dyn.apply(raw);

    raw_x[i] = raw;
    filt_x[i] = filt;
    true_hz[i] = f_res;
    tracked_hz[i] = dyn.center_hz();
  }

  std::ofstream out(out_path);
  out << "{\n  \"sample_rate_hz\": 1000,\n  \"raw\": [";
  for (int i = 0; i < kSamples; ++i) out << raw_x[i] << (i + 1 < kSamples ? "," : "");
  out << "],\n  \"filtered\": [";
  for (int i = 0; i < kSamples; ++i) out << filt_x[i] << (i + 1 < kSamples ? "," : "");
  out << "],\n  \"true_hz\": [";
  for (int i = 0; i < kSamples; ++i) out << true_hz[i] << (i + 1 < kSamples ? "," : "");
  out << "],\n  \"tracked_hz\": [";
  for (int i = 0; i < kSamples; ++i) out << tracked_hz[i] << (i + 1 < kSamples ? "," : "");
  out << "]\n}\n";

  std::printf("[Scenario 4: Dynamic Notch FFT Waterfall] wrote %d samples -> %s\n",
              kSamples, out_path.c_str());
}

}  // namespace

int main(int argc, char** argv) {
  std::string root = (argc > 1) ? argv[1] : "d:/Drone";
  generate_failure_scenario(root + "/blender/failure_sim_data.json");
  generate_ghost_pid_scenario(root + "/blender/ghost_pid_data.json");
  generate_sim2real_scenario(root + "/sim/sample_real_flight.bbl",
                             root + "/sim/sample_real_flight.csv",
                             root + "/blender/sim2real_replay_data.json");
  generate_fft_waterfall_data(root + "/sim/fft_waterfall_data.json");
  return 0;
}
