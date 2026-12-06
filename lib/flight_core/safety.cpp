#include "safety.hpp"

namespace fc {

SafetyController::SafetyController(uint32_t rc_timeout_us)
    : rc_timeout_us_(rc_timeout_us) {}

ArmState SafetyController::update(const RcSetpoints& rc,
                                  bool imu_healthy,
                                  uint64_t now_us,
                                  uint64_t last_rc_packet_us) {
  const bool rc_timed_out =
      (last_rc_packet_us == 0) || ((now_us - last_rc_packet_us) > rc_timeout_us_);
  const bool link_healthy = rc.link_ok && !rc.failsafe && !rc_timed_out;

  if (!link_healthy) {
    if (state_ == ArmState::ARMED || state_ == ArmState::FAILSAFE) {
      state_ = ArmState::FAILSAFE;
      require_switch_reset_ = true;
      block_reason_ = "rc_failsafe";
      return state_;
    }
    state_ = ArmState::DISARMED;
    require_switch_reset_ = true;
    block_reason_ = "no_rc_link";
    return state_;
  }

  // Link is healthy. Leave FAILSAFE once pilot lowers arm switch.
  if (state_ == ArmState::FAILSAFE) {
    if (!rc.arm_switch) {
      state_ = ArmState::DISARMED;
      require_switch_reset_ = false;
      block_reason_ = "none";
    } else {
      block_reason_ = "lower_arm_switch";
    }
    return state_;
  }

  if (!rc.arm_switch) {
    state_ = ArmState::DISARMED;
    require_switch_reset_ = false;
    block_reason_ = "none";
    return state_;
  }

  // Pilot has arm switch HIGH
  if (state_ == ArmState::ARMED) {
    if (!imu_healthy) {
      state_ = ArmState::DISARMED;
      require_switch_reset_ = true;
      block_reason_ = "imu_fault";
    }
    return state_;
  }

  // Transition DISARMED -> ARMED requires all pre-arm checks to pass
  if (require_switch_reset_) {
    block_reason_ = "switch_was_high";
    return state_;
  }
  if (!imu_healthy) {
    block_reason_ = "imu_unhealthy";
    return state_;
  }
  if (rc.throttle > 0.05f) {
    block_reason_ = "throttle_not_zero";
    return state_;
  }

  state_ = ArmState::ARMED;
  block_reason_ = "none";
  return state_;
}

}  // namespace fc
