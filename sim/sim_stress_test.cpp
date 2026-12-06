#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "quad_physics.hpp"

using namespace fc;
using namespace fc::sim;

namespace {

struct CertResult {
  std::string id;
  std::string name;
  bool passed = false;
  std::string metric;
  std::string threshold;
};

std::vector<CertResult> g_results;
int g_failures = 0;

void record_cert(const std::string& id,
                 const std::string& name,
                 bool passed,
                 const std::string& metric,
                 const std::string& threshold) {
  g_results.push_back({id, name, passed, metric, threshold});
  std::printf("[%s] %s | %s (limit: %s)\n",
              passed ? "PASS" : "FAIL", name.c_str(), metric.c_str(), threshold.c_str());
  if (!passed) {
    ++g_failures;
  }
}

void arm_plant(QuadSimPlant& plant, RcSetpoints& rc) {
  rc.link_ok = true;
  rc.failsafe = false;
  rc.angle_mode = true;
  rc.throttle = 0.0f;
  rc.arm_switch = false;
  for (int i = 0; i < 20; ++i) plant.step_1khz(rc);
  rc.arm_switch = true;
  for (int i = 0; i < 20; ++i) plant.step_1khz(rc);
}

void cert_1_takeoff_overshoot_and_hover() {
  RealismConfig r;
  r.wind_speed_mps = 1.5f;
  QuadSimPlant plant(r);
  RcSetpoints rc{};
  arm_plant(plant, rc);

  const float target_alt = 2.0f;
  float max_alt = 0.0f;
  float max_hover_err = 0.0f;
  float settle_time_s = 99.0f;
  float alt_i = 0.0f;
  int settled_streak = 0;

  for (int step = 0; step < 3500; ++step) {
    const float t = static_cast<float>(step) * QuadSimPlant::kDt;
    const float alt = -plant.pos_ned().z;
    const float vz_up = -plant.vel_ned().z;
    const float err = target_alt - alt;
    if (std::fabs(err) < 0.4f) {
      alt_i = clampf(alt_i + 0.18f * err * QuadSimPlant::kDt, -0.10f, 0.10f);
    }
    rc.throttle = clampf(0.355f + 0.18f * err + alt_i - 0.19f * vz_up, 0.08f, 0.88f);
    plant.step_1khz(rc);

    const float new_alt = -plant.pos_ned().z;
    max_alt = std::fmax(max_alt, new_alt);
    if (std::fabs(new_alt - target_alt) < 0.15f) {
      ++settled_streak;
      if (settled_streak == 250 && settle_time_s > 90.0f) {
        settle_time_s = t - 0.25f;
      }
    } else {
      settled_streak = 0;
    }
    if (t > 2.2f) {
      max_hover_err = std::fmax(max_hover_err, std::fabs(new_alt - target_alt));
    }
  }

  const float overshoot_pct = std::fmax(0.0f, (max_alt - target_alt) / target_alt * 100.0f);
  char buf[160];
  std::snprintf(buf, sizeof(buf), "overshoot=%.1f%%, settle=%.2fs, drift=%.2fm",
                overshoot_pct, settle_time_s, max_hover_err);
  const bool ok = (overshoot_pct < 18.0f && settle_time_s < 2.2f && max_hover_err < 0.25f);
  record_cert("CERT-1", "Takeoff Overshoot & Hover Settle", ok, buf,
              "overshoot < 18%, settle < 2.2s, drift < 0.25m");
}

void cert_2_vibration_asymmetry_wind_sag() {
  RealismConfig r;
  r.wind_speed_mps = 4.0f;
  r.frame_resonance_dps = 28.0f;
  r.resonance_sweep_hz = 45.0f;  // Sweeping resonance 175-265 Hz
  r.initial_soc = 0.70f;

  QuadSimPlant plant(r);
  RcSetpoints rc{};
  arm_plant(plant, rc);

  float max_roll_err = 0.0f;
  float max_pitch_err = 0.0f;
  float min_vbat = 20.0f;
  float max_alt = 0.0f;

  for (int step = 0; step < 4000; ++step) {
    const float t = static_cast<float>(step) * QuadSimPlant::kDt;
    const float alt = -plant.pos_ned().z;
    const float vz_up = -plant.vel_ned().z;
    rc.pitch = (t > 1.5f && t < 2.5f) ? -0.35f : 0.0f;
    rc.throttle = clampf(0.41f + 0.22f * (2.0f - alt) - 0.14f * vz_up, 0.10f, 0.92f);
    plant.step_1khz(rc);

    max_alt = std::fmax(max_alt, -plant.pos_ned().z);
    min_vbat = std::fmin(min_vbat, plant.vbat_volts());
    if (t > 2.9f) {
      max_roll_err = std::fmax(max_roll_err, std::fabs(plant.attitude().roll_deg));
      max_pitch_err = std::fmax(max_pitch_err, std::fabs(plant.attitude().pitch_deg));
    }
  }

  char buf[160];
  std::snprintf(buf, sizeof(buf), "max_alt=%.2fm, min_vbat=%.2fV, settle=(R=%.2f,P=%.2f deg)",
                max_alt, min_vbat, max_roll_err, max_pitch_err);
  const bool ok = (max_alt > 1.4f && max_alt < 3.2f &&
                   min_vbat < 15.8f && min_vbat > 13.0f &&
                   max_roll_err < 6.0f && max_pitch_err < 6.0f);
  record_cert("CERT-2", "Vib + Sweeping Resonance + 4m/s Wind + Sag", ok, buf,
              "alt 1.4-3.2m, vbat 13-15.8V, att err < 6 deg");
}

void cert_3_extreme_10mps_wind_gust() {
  RealismConfig r;
  r.wind_speed_mps = 2.0f;
  QuadSimPlant plant(r);
  RcSetpoints rc{};
  arm_plant(plant, rc);

  float peak_tilt_deg = 0.0f;
  float post_gust_err_deg = 0.0f;
  float min_alt_during_gust = 99.0f;

  for (int step = 0; step < 4500; ++step) {
    const float t = static_cast<float>(step) * QuadSimPlant::kDt;
    // Apply a violent 10 m/s crosswind gust between t=1.8s and t=2.8s
    RealismConfig cur = plant.realism();
    if (t >= 1.8f && t <= 2.8f) {
      const float env = std::sin(kPi * (t - 1.8f));
      cur.extra_wind_ned = {8.5f * env, -5.5f * env, -1.5f * env};  // ~10.2 m/s peak gust
    } else {
      cur.extra_wind_ned = {0.0f, 0.0f, 0.0f};
    }
    plant.set_realism(cur);

    const float alt = -plant.pos_ned().z;
    const float vz_up = -plant.vel_ned().z;
    rc.throttle = clampf(0.405f + 0.24f * (2.5f - alt) - 0.16f * vz_up, 0.10f, 0.94f);
    plant.step_1khz(rc);

    const float tilt = std::fmax(std::fabs(plant.attitude().roll_deg),
                                 std::fabs(plant.attitude().pitch_deg));
    if (t >= 1.8f && t <= 3.0f) {
      peak_tilt_deg = std::fmax(peak_tilt_deg, tilt);
      min_alt_during_gust = std::fmin(min_alt_during_gust, -plant.pos_ned().z);
    }
    if (t > 3.5f) {
      post_gust_err_deg = std::fmax(post_gust_err_deg, tilt);
    }
  }

  char buf[160];
  std::snprintf(buf, sizeof(buf), "peak_tilt=%.2f deg, min_alt=%.2fm, recovery_err=%.2f deg",
                peak_tilt_deg, min_alt_during_gust, post_gust_err_deg);
  const bool ok = (peak_tilt_deg < 20.0f && min_alt_during_gust > 1.4f && post_gust_err_deg < 5.0f);
  record_cert("CERT-3", "10 m/s Crosswind Gust Rejection", ok, buf,
              "peak_tilt < 20 deg, min_alt > 1.4m, recovery < 5 deg");
}

void cert_4_propwash_descent_and_ground_effect() {
  RealismConfig r;
  r.wind_speed_mps = 1.5f;
  QuadSimPlant plant(r);
  RcSetpoints rc{};
  arm_plant(plant, rc);

  float max_alt = 0.0f;
  for (int step = 0; step < 4500; ++step) {
    const float t = static_cast<float>(step) * QuadSimPlant::kDt;
    const float alt = -plant.pos_ned().z;
    const float vz_up = -plant.vel_ned().z;
    const float tgt = (t < 1.8f) ? 3.5f : -0.35f;
    rc.throttle = clampf(0.40f + 0.22f * (tgt - alt) - 0.14f * vz_up, 0.08f, 0.90f);
    plant.step_1khz(rc);
    max_alt = std::fmax(max_alt, -plant.pos_ned().z);
  }

  const float final_alt = -plant.pos_ned().z;
  const float final_tilt =
      std::fmax(std::fabs(plant.attitude().roll_deg), std::fabs(plant.attitude().pitch_deg));
  char buf[160];
  std::snprintf(buf, sizeof(buf), "max_alt=%.2fm, final_alt=%.2fm, final_tilt=%.2f deg",
                max_alt, final_alt, final_tilt);
  const bool ok = (max_alt > 2.5f && final_alt < 0.35f && final_tilt < 8.0f);
  record_cert("CERT-4", "Propwash Descent & Ground Effect", ok, buf,
              "max_alt > 2.5m, final_alt < 0.35m, tilt < 8 deg");
}

void cert_5_crsf_failsafe_latency() {
  QuadSimPlant plant;
  RcSetpoints rc{};
  arm_plant(plant, rc);

  rc.throttle = 0.5f;
  for (int i = 0; i < 200; ++i) plant.step_1khz(rc);

  rc.link_ok = false;
  int failsafe_ms = -1;
  for (int ms = 1; ms <= 300; ++ms) {
    plant.step_1khz(rc);
    if (failsafe_ms < 0 && plant.arm_state() == ArmState::FAILSAFE) {
      failsafe_ms = ms;
    }
  }
  for (int i = 0; i < 200; ++i) plant.step_1khz(rc);
  const float max_motor =
      std::fmax(std::fmax(plant.motors()[0], plant.motors()[1]),
                std::fmax(plant.motors()[2], plant.motors()[3]));

  char buf[160];
  std::snprintf(buf, sizeof(buf), "failsafe_latency=%dms, post_cut_motor=%.4f",
                failsafe_ms, max_motor);
  const bool ok = (failsafe_ms > 0 && failsafe_ms <= 255 && max_motor < 0.01f);
  record_cert("CERT-5", "CRSF Link-Loss Failsafe Cut", ok, buf,
              "latency <= 255ms, motor < 0.01");
}

void cert_6_midair_motor_failure_survival() {
  RealismConfig r;
  r.wind_speed_mps = 1.0f;
  r.enable_fault_recovery = true;
  QuadSimPlant plant(r);
  RcSetpoints rc{};
  arm_plant(plant, rc);

  int detect_ms = -1;
  int detected_motor = -1;
  float min_upright_cos = 1.0f;
  float touchdown_vz = 0.0f;
  bool touched_down = false;
  bool failed_injected = false;

  // Climb to 3.2 m, detach M2_FR (index 1) at t = 2.0 s, survive & perform controlled descent!
  for (int step = 0; step < 7500; ++step) {
    const float alt = -plant.pos_ned().z;
    const float vz_up = -plant.vel_ned().z;

    if (step == 2000) {
      plant.inject_motor_failure(1);  // M2 Front-Right prop flies off!
      failed_injected = true;
    }

    if (!plant.fault_status().fault_active) {
      rc.throttle = clampf(0.405f + 0.22f * (3.2f - alt) - 0.14f * vz_up, 0.10f, 0.90f);
    } else {
      if (detect_ms < 0) {
        detect_ms = step - 2000;
        detected_motor = plant.fault_status().failed_motor;
      }
      // Emergency controlled descent at -0.95 m/s using 3-motor relaxed hover
      const float target_vz = (alt > 0.35f) ? -0.95f : -0.40f;
      rc.throttle = clampf(0.345f + 0.18f * (target_vz - vz_up), 0.14f, 0.85f);
      if (alt < 0.08f && step > 2800 && !touched_down) {
        touched_down = true;
        touchdown_vz = std::fabs(vz_up);
        rc.arm_switch = false;
        rc.throttle = 0.0f;
      }
    }

    plant.step_1khz(rc);

    if (failed_injected && !touched_down && step > 2150) {
      min_upright_cos = std::fmin(min_upright_cos, plant.upright_cos());
    }
  }

  const float max_tilt_deg = std::acos(clampf(min_upright_cos, -1.0f, 1.0f)) * kRadToDeg;
  char buf[180];
  std::snprintf(buf, sizeof(buf),
                "detect=%dms (M%d), max_tilt=%.1f deg, landed=%s (vz=%.2f m/s)",
                detect_ms, detected_motor + 1, max_tilt_deg,
                touched_down ? "YES" : "NO", touchdown_vz);
  const bool ok = (detect_ms > 0 && detect_ms < 250 && detected_motor == 1 &&
                   max_tilt_deg < 48.0f && touched_down && touchdown_vz < 2.2f);
  record_cert("CERT-6", "Mid-Air M2 Motor Loss 3-Motor Recovery", ok, buf,
              "detect < 250ms, max_tilt < 48 deg, upright landing vz < 2.2 m/s");
}

void write_reports(const std::string& json_path, const std::string& md_path) {
  if (!json_path.empty()) {
    std::ofstream out(json_path);
    if (out) {
      out << "{\n  \"passed\": " << (g_failures == 0 ? "true" : "false")
          << ",\n  \"failures\": " << g_failures
          << ",\n  \"checks\": [\n";
      for (size_t i = 0; i < g_results.size(); ++i) {
        const auto& r = g_results[i];
        out << "    {\"id\": \"" << r.id << "\", \"name\": \"" << r.name
            << "\", \"passed\": " << (r.passed ? "true" : "false")
            << ", \"metric\": \"" << r.metric
            << "\", \"threshold\": \"" << r.threshold << "\"}"
            << (i + 1 < g_results.size() ? "," : "") << "\n";
      }
      out << "  ]\n}\n";
    }
  }
  if (!md_path.empty()) {
    std::ofstream out(md_path);
    if (out) {
      out << "## Automated Flight Certification Report\n\n";
      out << "**Overall Status:** " << (g_failures == 0 ? "CERTIFIED (ALL PASS)" : "FAILED")
          << " (" << (g_results.size() - static_cast<size_t>(g_failures)) << "/"
          << g_results.size() << " checks passed)\n\n";
      out << "| Check | Test Case | Measured Telemetry | Certification Limit | Status |\n";
      out << "|---|---|---|---|---|\n";
      for (const auto& r : g_results) {
        out << "| " << r.id << " | " << r.name << " | `" << r.metric << "` | "
            << r.threshold << " | **" << (r.passed ? "PASS" : "FAIL") << "** |\n";
      }
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string json_path;
  std::string md_path;
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::strcmp(argv[i], "--report-json") == 0) {
      json_path = argv[++i];
    } else if (std::strcmp(argv[i], "--report-md") == 0) {
      md_path = argv[++i];
    }
  }

  cert_1_takeoff_overshoot_and_hover();
  cert_2_vibration_asymmetry_wind_sag();
  cert_3_extreme_10mps_wind_gust();
  cert_4_propwash_descent_and_ground_effect();
  cert_5_crsf_failsafe_latency();
  cert_6_midair_motor_failure_survival();

  write_reports(json_path, md_path);

  if (g_failures == 0) {
    std::printf("ALL 6 FLIGHT CERTIFICATION CHECKS PASSED\n");
    return 0;
  }
  std::printf("FLIGHT CERTIFICATION FAILURES: %d\n", g_failures);
  return 1;
}
