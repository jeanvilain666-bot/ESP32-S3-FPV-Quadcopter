#pragma once

#include <cstdint>

#include "types.hpp"

namespace fc {

enum class AutoTuneState : uint8_t {
  IDLE = 0,
  EXCITING_ROLL = 1,
  EXCITING_PITCH = 2,
  COMPLETE = 3,
};

struct AutoTuneResult {
  bool valid = false;
  float roll_ku = 0.0f;       // Ultimate gain estimate (roll)
  float roll_tu_s = 0.0f;     // Ultimate oscillation period (s)
  float pitch_ku = 0.0f;      // Ultimate gain estimate (pitch)
  float pitch_tu_s = 0.0f;    // Ultimate oscillation period (s)
  PidGains tuned_roll{};
  PidGains tuned_pitch{};
};

/// Online Astrom-Hagglund Relay Feedback PID Auto-Tuner for Roll & Pitch axes.
///
/// Injects bounded +/- relay angular-rate excitation pulses around level hover,
/// measures the limit-cycle amplitude A_u and period T_u via zero-crossings,
/// computes ultimate gain K_u = (4 * d) / (pi * A_u), and derives well-damped
/// Tyreus-Luyben FPV PID gains automatically (safe for both ESP32-S3 and HIL).
class PidAutoTuner {
 public:
  void start(float relay_cmd = 0.075f, float max_rate_dps = 180.0f);
  void abort();

  /// Steps the auto-tuner at 1 kHz. Returns true while actively overriding axis commands.
  /// When active, fills `override_roll_cmd` / `override_pitch_cmd` (normalized [-1, 1]).
  bool step(const Vec3& filtered_gyro_dps,
            const AttitudeState& att,
            float dt_s,
            float& override_roll_cmd,
            float& override_pitch_cmd);

  AutoTuneState state() const { return state_; }
  const AutoTuneResult& result() const { return result_; }
  float progress() const;

 private:
  struct AxisTracker {
    int crossings = 0;
    float elapsed_s = 0.0f;
    float last_cross_t = 0.0f;
    float period_sum = 0.0f;
    int period_count = 0;
    float half_cycle_peak = 0.0f;
    float amp_sum = 0.0f;
    int amp_count = 0;
    int relay_sign = 1;
    float prev_rate = 0.0f;

    void reset();
    /// Returns true once enough clean limit cycles have been measured.
    bool update(float rate_dps, float angle_deg, float relay_d, float max_rate_dps, float dt_s,
                float& out_cmd);
    void compute_gains(float relay_d, float& ku_out, float& tu_out, PidGains& gains_out) const;
  };

  AutoTuneState state_ = AutoTuneState::IDLE;
  AutoTuneResult result_{};
  AxisTracker roll_trk_{};
  AxisTracker pitch_trk_{};
  float relay_d_ = 0.075f;
  float max_rate_dps_ = 180.0f;
};

}  // namespace fc
