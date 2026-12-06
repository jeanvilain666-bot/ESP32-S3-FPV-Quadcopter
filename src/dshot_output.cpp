#include "dshot_output.hpp"

#if defined(ARDUINO) && defined(ESP32)
#include <Arduino.h>

namespace fc::hw {

namespace {
// RMT tick @ 12 ns (80 MHz / 1) or Arduino-ESP32 rmtInit @ 100 ns tick (10 MHz)
// For DShot300 (3.33 us bit period -> 33 ticks @ 10 MHz):
//   Bit 1: 25 ticks high (2.50 us), 8 ticks low (0.80 us)
//   Bit 0: 12 ticks high (1.20 us), 21 ticks low (2.10 us)
constexpr uint32_t kRmtFreqHz = 10000000u;  // 100 ns resolution
constexpr uint16_t kBit1High = 25;
constexpr uint16_t kBit1Low = 8;
constexpr uint16_t kBit0High = 12;
constexpr uint16_t kBit0Low = 21;
}  // namespace

DShotOutput::DShotOutput(const int motor_pins[4], bool bidirectional)
    : bidirectional_(bidirectional) {
  for (int i = 0; i < 4; ++i) {
    pins_[i] = motor_pins[i];
  }
}

bool DShotOutput::begin() {
  initialized_ = true;
  for (int i = 0; i < 4; ++i) {
    if (!rmtInit(pins_[i], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, kRmtFreqHz)) {
      initialized_ = false;
    }
  }
  return initialized_;
}

void DShotOutput::write(const MotorOutputs& motors, bool armed, bool request_telemetry) {
  if (!initialized_) return;

  rmt_data_t symbols[16];
  for (int m = 0; m < 4; ++m) {
    const uint16_t val = DShotEncoder::throttle_to_value(motors.m[m], armed);
    const uint16_t pkt = DShotEncoder::encode_packet(val, request_telemetry, bidirectional_);

    for (int bit = 0; bit < 16; ++bit) {
      const bool one = ((pkt >> (15 - bit)) & 1u) != 0;
      const uint16_t hi = one ? kBit1High : kBit0High;
      const uint16_t lo = one ? kBit1Low : kBit0Low;
      if (bidirectional_) {
        // Bidirectional DShot uses inverted logic level (idle HIGH)
        symbols[bit].level0 = 0;
        symbols[bit].duration0 = hi;
        symbols[bit].level1 = 1;
        symbols[bit].duration1 = lo;
      } else {
        symbols[bit].level0 = 1;
        symbols[bit].duration0 = hi;
        symbols[bit].level1 = 0;
        symbols[bit].duration1 = lo;
      }
    }
    rmtWriteAsync(pins_[m], symbols, 16);
  }
}

void DShotOutput::write_disarmed() {
  MotorOutputs zero{};
  write(zero, false, false);
}

}  // namespace fc::hw

#else
namespace fc::hw {
DShotOutput::DShotOutput(const int motor_pins[4], bool bidirectional) : bidirectional_(bidirectional) {
  for (int i = 0; i < 4; ++i) pins_[i] = motor_pins[i];
}
bool DShotOutput::begin() { initialized_ = true; return true; }
void DShotOutput::write(const MotorOutputs&, bool, bool) {}
void DShotOutput::write_disarmed() {}
}  // namespace fc::hw
#endif
