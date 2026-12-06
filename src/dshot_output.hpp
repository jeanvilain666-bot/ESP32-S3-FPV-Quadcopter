#pragma once

#include <cstdint>

#include "dshot.hpp"
#include "types.hpp"

namespace fc::hw {

/// Hardware-timed ESP32-S3 RMT DShot300 ESC driver (3.33 us bit period:
/// T1H = 2.50 us / T1L = 0.83 us, T0H = 1.25 us / T0L = 2.08 us).
/// Supports standard and bidirectional inverted-CRC DShot300 frames.
class DShotOutput {
 public:
  explicit DShotOutput(const int motor_pins[4], bool bidirectional = false);

  bool begin();
  void write(const MotorOutputs& motors, bool armed, bool request_telemetry = false);
  void write_disarmed();

 private:
  int pins_[4] = {};
  bool bidirectional_ = false;
  bool initialized_ = false;
};

}  // namespace fc::hw
