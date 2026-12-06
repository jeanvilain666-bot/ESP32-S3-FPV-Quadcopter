#include "autotune.hpp"

#include <algorithm>
#include <cmath>

namespace fc {

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr int kTargetCrossings = 8;  // 4 full limit cycles per axis (~0.9-1.4s)
}  // namespace

void PidAutoTuner::AxisTracker::reset() {
  crossings = 0;
  elapsed_s = 0.0f;
  last_cross_t = 0.0f;
  period_sum = 0.0f;
  period_count = 0;
  half_cycle_peak = 0.0f;
  amp_sum = 0.0f;
  amp_count = 0;
  relay_sign = 1;
  prev_rate = 0.0f;
}

bool PidAutoTuner::AxisTracker::update(float rate_dps,
                                       float angle_deg,
                                       float relay_d,
                                       float max_rate_dps,
                                       float dt_s,
                                       float& out_cmd) {
  elapsed_s += dt_s;
  half_cycle_peak = std::max(half_cycle_peak, std::fabs(rate_dps));

  // Hysteresis relay switches sign when rate crosses +/- 35 deg/s or angle exceeds +/- 14 deg
  constexpr float kHystDps = 35.0f;
  const float safe_limit = std::min(max_rate_dps, 160.0f);

  bool switched = false;
  if (relay_sign > 0 && (rate_dps > kHystDps || angle_deg > 12.0f || rate_dps > safe_limit)) {
    relay_sign = -1;
    switched = true;
  } else if (relay_sign < 0 && (rate_dps < -kHystDps || angle_deg < -12.0f || rate_dps < -safe_limit)) {
    relay_sign = 1;
    switched = true;
  }

  if (switched) {
    ++crossings;
    // Discard first 2 transient half-cycles before averaging steady-state limit cycle
    if (crossings >= 3) {
      const float half_t = elapsed_s - last_cross_t;
      if (half_t > 0.025f && half_t < 0.80f) {
        period_sum += 2.0f * half_t;
        ++period_count;
      }
      if (half_cycle_peak > 5.0f) {
        amp_sum += half_cycle_peak;
        ++amp_count;
      }
    }
    last_cross_t = elapsed_s;
    half_cycle_peak = 0.0f;
  }

  prev_rate = rate_dps;
  out_cmd = static_cast<float>(relay_sign) * relay_d;

  return (crossings >= kTargetCrossings) || (elapsed_s > 2.2f && period_count >= 2);
}

void PidAutoTuner::AxisTracker::compute_gains(float relay_d,
                                              float& ku_out,
                                              float& tu_out,
                                              PidGains& g) const {
  const float tu = (period_count > 0) ? (period_sum / static_cast<float>(period_count)) : 0.16f;
  const float au = (amp_count > 0) ? (amp_sum / static_cast<float>(amp_count)) : 70.0f;

  // Astrom-Hagglund describing-function ultimate gain K_u = (4 * d) / (pi * A_u)
  const float ku = (4.0f * relay_d) / (kPi * std::max(10.0f, au));
  ku_out = ku;
  tu_out = tu;

  // Conservative Tyreus-Luyben / FPV-damped tuning rules for zero-overshoot flight:
  //   Kp = 0.45 * Ku
  //   Ti = 2.2 * Tu  -> Ki = Kp / Ti
  //   Td = Tu / 6.3  -> Kd = Kp * Td * 0.25 (scaled for 1 kHz MEMS gyro noise margin)
  g.kp = clampf(0.45f * ku, 0.0008f, 0.0030f);
  g.ki = clampf(g.kp / std::max(0.20f, 1.4f * tu), 0.0008f, 0.0040f);
  g.kd = clampf(g.kp * (tu / 9.5f) * 0.65f, 0.000010f, 0.000050f);
  g.ff = clampf(g.kp * 0.032f, 0.00002f, 0.00012f);
  g.d_lpf_hz = 90.0f;
  g.i_limit = 0.30f;
}

void PidAutoTuner::start(float relay_cmd, float max_rate_dps) {
  relay_d_ = clampf(relay_cmd, 0.03f, 0.16f);
  max_rate_dps_ = clampf(max_rate_dps, 80.0f, 260.0f);
  roll_trk_.reset();
  pitch_trk_.reset();
  result_ = AutoTuneResult{};
  state_ = AutoTuneState::EXCITING_ROLL;
}

void PidAutoTuner::abort() {
  state_ = AutoTuneState::IDLE;
}

float PidAutoTuner::progress() const {
  if (state_ == AutoTuneState::IDLE) return 0.0f;
  if (state_ == AutoTuneState::COMPLETE) return 1.0f;
  if (state_ == AutoTuneState::EXCITING_ROLL) {
    return 0.5f * clampf(static_cast<float>(roll_trk_.crossings) / kTargetCrossings, 0.0f, 1.0f);
  }
  return 0.5f + 0.5f * clampf(static_cast<float>(pitch_trk_.crossings) / kTargetCrossings, 0.0f, 1.0f);
}

bool PidAutoTuner::step(const Vec3& filtered_gyro_dps,
                        const AttitudeState& att,
                        float dt_s,
                        float& override_roll_cmd,
                        float& override_pitch_cmd) {
  if (state_ == AutoTuneState::IDLE || state_ == AutoTuneState::COMPLETE || dt_s <= 0.0f) {
    return false;
  }

  // Stabilize the non-excited axis with gentle proportional leveling during relay test
  const float level_roll = clampf((-att.roll_deg * 3.5f - filtered_gyro_dps.x) * 0.0014f, -0.25f, 0.25f);
  const float level_pitch = clampf((-att.pitch_deg * 3.5f - filtered_gyro_dps.y) * 0.0015f, -0.25f, 0.25f);

  if (state_ == AutoTuneState::EXCITING_ROLL) {
    override_pitch_cmd = level_pitch;
    if (roll_trk_.update(filtered_gyro_dps.x, att.roll_deg, relay_d_, max_rate_dps_, dt_s,
                         override_roll_cmd)) {
      roll_trk_.compute_gains(relay_d_, result_.roll_ku, result_.roll_tu_s, result_.tuned_roll);
      state_ = AutoTuneState::EXCITING_PITCH;
    }
    return true;
  }

  if (state_ == AutoTuneState::EXCITING_PITCH) {
    override_roll_cmd = level_roll;
    if (pitch_trk_.update(filtered_gyro_dps.y, att.pitch_deg, relay_d_, max_rate_dps_, dt_s,
                          override_pitch_cmd)) {
      pitch_trk_.compute_gains(relay_d_, result_.pitch_ku, result_.pitch_tu_s, result_.tuned_pitch);
      result_.valid = true;
      state_ = AutoTuneState::COMPLETE;
    }
    return true;
  }

  return false;
}

}  // namespace fc
