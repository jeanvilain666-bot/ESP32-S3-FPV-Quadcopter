#pragma once

#include "types.hpp"

namespace fc::hw {

enum class EscProtocol : uint8_t {
  PWM_400HZ = 0,
  ONESHOT125 = 1,
  DSHOT300 = 2,
};

/// Drives 4 brushless ESC channels via ESP32 LEDC (OneShot125 / 400 Hz PWM)
/// or ESP32-S3 RMT hardware (DShot300 digital frames via fc::dshot_encode_frame).
class EscOutput {
 public:
  EscOutput(const int pins[4], bool oneshot125 = true, EscProtocol proto = EscProtocol::ONESHOT125);

  bool begin();
  void write_disarmed();
  void write(const MotorOutputs& outputs);
  void write_single(int motor_index, float normalized_throttle);
  EscProtocol protocol() const { return proto_; }

 private:
  void write_us(int motor_index, float pulse_us);
  void write_dshot300(int motor_index, uint16_t frame);

  int pins_[4];
  bool oneshot125_;
  EscProtocol proto_;
  uint32_t freq_hz_;
  float period_us_;
};

}  // namespace fc::hw
