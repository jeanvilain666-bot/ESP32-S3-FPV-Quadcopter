#include "quad_physics.hpp"

#include <cmath>
#include <cstdint>

#if defined(_WIN32)
#define FC_EXPORT __declspec(dllexport)
#else
#define FC_EXPORT __attribute__((visibility("default")))
#endif

using namespace fc;
using namespace fc::sim;

extern "C" {

struct SimState {
  float pos_b[3];     // Blender Z-up position (m): +X fwd, +Y left, +Z up
  float vel_b[3];     // Blender Z-up velocity (m/s)
  float mat_b[9];     // Row-major 3x3 rotation matrix (body -> Blender world)
  float att_deg[3];   // roll, pitch, yaw (deg)
  float motors[4];    // normalized [0, 1]
  int32_t armed;      // 1 if ARMED else 0
  float vbat_volts;   // Simulated 4S LiPo voltage under load
  float wind_mps;     // Current wind gust speed (m/s)
};

struct SimHandle {
  QuadSimPlant plant;
  RcSetpoints rc;
};

FC_EXPORT SimHandle* sim_create() {
  auto* h = new SimHandle();
  h->rc.link_ok = true;
  h->rc.failsafe = false;
  return h;
}

FC_EXPORT void sim_destroy(SimHandle* h) {
  delete h;
}

FC_EXPORT void sim_reset(SimHandle* h) {
  if (!h) return;
  h->plant.reset();
  h->rc = RcSetpoints{};
  h->rc.link_ok = true;
  h->rc.failsafe = false;
}

FC_EXPORT void sim_set_realism(SimHandle* h, int32_t enabled, float wind_speed_mps) {
  if (!h) return;
  RealismConfig r = h->plant.realism();
  const bool on = (enabled != 0);
  r.enable_vibration_and_noise = on;
  r.enable_battery_sag = on;
  r.enable_motor_asymmetry = on;
  r.enable_aerodynamics = on;
  r.enable_crsf_loop = true;
  r.wind_speed_mps = on ? clampf(wind_speed_mps, 0.0f, 12.0f) : 0.0f;
  h->plant.set_realism(r);
}

FC_EXPORT void sim_set_controls(SimHandle* h,
                                float throttle,
                                float roll,
                                float pitch,
                                float yaw,
                                int32_t arm_switch,
                                int32_t angle_mode) {
  if (!h) return;
  h->rc.link_ok = true;
  h->rc.failsafe = false;
  h->rc.throttle = clampf(throttle, 0.0f, 1.0f);
  h->rc.roll = clampf(roll, -1.0f, 1.0f);
  h->rc.pitch = clampf(pitch, -1.0f, 1.0f);
  h->rc.yaw = clampf(yaw, -1.0f, 1.0f);
  h->rc.arm_switch = (arm_switch != 0);
  h->rc.angle_mode = (angle_mode != 0);
}

FC_EXPORT void sim_step(SimHandle* h, float dt_s) {
  if (!h || dt_s <= 0.0f) return;
  const int steps =
      std::max(1, std::min(200, static_cast<int>(std::lround(dt_s / QuadSimPlant::kDt))));
  for (int i = 0; i < steps; ++i) {
    h->plant.step_1khz(h->rc);
  }
}

FC_EXPORT void sim_get_state(const SimHandle* h, SimState* out) {
  if (!h || !out) return;
  h->plant.get_blender_pose(out->pos_b, out->mat_b);
  const Vec3& v = h->plant.vel_ned();
  out->vel_b[0] = v.x;
  out->vel_b[1] = -v.y;
  out->vel_b[2] = -v.z;

  const AttitudeState& att = h->plant.attitude();
  out->att_deg[0] = att.roll_deg;
  out->att_deg[1] = att.pitch_deg;
  out->att_deg[2] = att.yaw_deg;

  for (int i = 0; i < 4; ++i) {
    out->motors[i] = h->plant.motors()[i];
  }
  out->armed = (h->plant.arm_state() == ArmState::ARMED) ? 1 : 0;
  out->vbat_volts = h->plant.vbat_volts();
  const Vec3& w = h->plant.wind_ned();
  out->wind_mps = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
}

struct SimTelemetryExt {
  float raw_gyro_dps[3];
  float filt_gyro_dps[3];
  float pid_roll[4];    // P, I, D, FF
  float pid_pitch[4];   // P, I, D, FF
  float pid_yaw[4];     // P, I, D, FF
  float dyn_notch_hz;
  float resonance_hz;
  float ground_effect;
  int32_t fault_active;
  int32_t failed_motor;
  float spectrum_bins[64];
};

FC_EXPORT void sim_set_pid(SimHandle* h, int32_t axis, float kp, float ki, float kd, float ff) {
  if (!h || axis < 0 || axis > 2) return;
  FlightConfig cfg = h->plant.flight_config();
  PidGains* g = (axis == 0) ? &cfg.roll : (axis == 1 ? &cfg.pitch : &cfg.yaw);
  g->kp = clampf(kp, 0.0f, 0.05f);
  g->ki = clampf(ki, 0.0f, 0.05f);
  g->kd = clampf(kd, 0.0f, 0.005f);
  g->ff = clampf(ff, 0.0f, 0.005f);
  h->plant.set_flight_config(cfg);
}

FC_EXPORT void sim_set_dynamic_notch(SimHandle* h, int32_t enabled, float min_hz, float max_hz, float q) {
  if (!h) return;
  FlightConfig cfg = h->plant.flight_config();
  cfg.enable_dynamic_notch = (enabled != 0);
  if (min_hz > 20.0f) cfg.dyn_notch_min_hz = min_hz;
  if (max_hz > cfg.dyn_notch_min_hz + 10.0f) cfg.dyn_notch_max_hz = max_hz;
  if (q > 0.5f) cfg.dyn_notch_q = q;
  h->plant.set_flight_config(cfg);
}

FC_EXPORT void sim_inject_motor_failure(SimHandle* h, int32_t motor_idx) {
  if (!h) return;
  h->plant.inject_motor_failure(motor_idx);
}

FC_EXPORT void sim_start_autotune(SimHandle* h, float relay_cmd) {
  if (!h) return;
  h->plant.start_autotune(relay_cmd > 0.01f ? relay_cmd : 0.075f);
}

FC_EXPORT int32_t sim_get_autotune_status(const SimHandle* h, float* progress_out, float roll_pid_out[4], float pitch_pid_out[4]) {
  if (!h) return 0;
  if (progress_out) *progress_out = h->plant.autotune_progress();
  const FlightConfig& cfg = h->plant.flight_config();
  if (roll_pid_out) {
    roll_pid_out[0] = cfg.roll.kp;
    roll_pid_out[1] = cfg.roll.ki;
    roll_pid_out[2] = cfg.roll.kd;
    roll_pid_out[3] = cfg.roll.ff;
  }
  if (pitch_pid_out) {
    pitch_pid_out[0] = cfg.pitch.kp;
    pitch_pid_out[1] = cfg.pitch.ki;
    pitch_pid_out[2] = cfg.pitch.kd;
    pitch_pid_out[3] = cfg.pitch.ff;
  }
  return static_cast<int32_t>(h->plant.autotune_state());
}

FC_EXPORT void sim_get_telemetry_ext(const SimHandle* h, SimTelemetryExt* out) {
  if (!h || !out) return;
  const Vec3& rg = h->plant.raw_gyro_dps();
  const Vec3& fg = h->plant.filt_gyro_dps();
  out->raw_gyro_dps[0] = rg.x;
  out->raw_gyro_dps[1] = rg.y;
  out->raw_gyro_dps[2] = rg.z;
  out->filt_gyro_dps[0] = fg.x;
  out->filt_gyro_dps[1] = fg.y;
  out->filt_gyro_dps[2] = fg.z;

  const PidTelemetry pt = h->plant.pid_telemetry();
  out->pid_roll[0] = pt.roll.p;
  out->pid_roll[1] = pt.roll.i;
  out->pid_roll[2] = pt.roll.d;
  out->pid_roll[3] = pt.roll.ff;
  out->pid_pitch[0] = pt.pitch.p;
  out->pid_pitch[1] = pt.pitch.i;
  out->pid_pitch[2] = pt.pitch.d;
  out->pid_pitch[3] = pt.pitch.ff;
  out->pid_yaw[0] = pt.yaw.p;
  out->pid_yaw[1] = pt.yaw.i;
  out->pid_yaw[2] = pt.yaw.d;
  out->pid_yaw[3] = pt.yaw.ff;

  out->dyn_notch_hz = h->plant.dyn_notch_hz();
  out->resonance_hz = h->plant.current_resonance_hz();
  out->ground_effect = h->plant.ground_effect_factor();
  const FaultStatus fs = h->plant.fault_status();
  out->fault_active = fs.fault_active ? 1 : 0;
  out->failed_motor = fs.failed_motor;

  const float* bins = h->plant.dyn_notch_spectrum();
  for (int i = 0; i < 64; ++i) {
    out->spectrum_bins[i] = bins[i];
  }
}

}  // extern "C"
