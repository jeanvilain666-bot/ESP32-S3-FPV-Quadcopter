#pragma once

#include <cstdint>

#include "types.hpp"

namespace fc {

/// Pre-arm check and RC-loss failsafe state machine.
class SafetyController {
 public:
  explicit SafetyController(uint32_t rc_timeout_us = 250000);

  /// Updates safety state machine and returns current ArmState.
  ArmState update(const RcSetpoints& rc,
                  bool imu_healthy,
                  uint64_t now_us,
                  uint64_t last_rc_packet_us);

  ArmState state() const { return state_; }
  bool is_armed() const { return state_ == ArmState::ARMED; }
  const char* last_arm_block_reason() const { return block_reason_; }

 private:
  uint32_t rc_timeout_us_ = 250000;
  ArmState state_ = ArmState::DISARMED;
  bool require_switch_reset_ = true;  // Never arm if switch was already high at boot/failsafe
  const char* block_reason_ = "none";
};

}  // namespace fc
