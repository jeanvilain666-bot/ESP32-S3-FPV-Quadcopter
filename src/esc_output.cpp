#include "esc_output.hpp"

#include <Arduino.h>

#include "dshot.hpp"

namespace fc::hw {

namespace {
constexpr int kLedcResBits = 14;
constexpr uint32_t kLedcMaxDuty = (1u << kLedcResBits) - 1u;
}  // namespace

EscOutput::EscOutput(const int pins[4], bool oneshot125, EscProtocol proto)
    : oneshot125_(oneshot125),
      proto_(proto),
      freq_hz_(oneshot125 ? 1000u : 400u),
      period_us_(oneshot125 ? 1000.0f : 2500.0f) {
  for (int i = 0; i < 4; ++i) {
    pins_[i] = pins[i];
  }
}

bool EscOutput::begin() {
  if (proto_ == EscProtocol::DSHOT300) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    for (int i = 0; i < 4; ++i) {
      // 24 MHz RMT tick (~41.67 ns): DShot300 bit = 3.33 us (80 ticks), T1H=60 ticks, T0H=30 ticks
      if (!rmtInit(pins_[i], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 24000000)) {
        return false;
      }
    }
    write_disarmed();
    return true;
#endif
  }
  for (int i = 0; i < 4; ++i) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    if (!ledcAttach(pins_[i], freq_hz_, kLedcResBits)) {
      return false;
    }
#else
    ledcSetup(i, freq_hz_, kLedcResBits);
    ledcAttachPin(pins_[i], i);
#endif
  }
  write_disarmed();
  return true;
}

void EscOutput::write_dshot300(int motor_index, uint16_t frame) {
  if (motor_index < 0 || motor_index >= 4) return;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  rmt_data_t syms[16];
  for (int b = 0; b < 16; ++b) {
    const bool one = ((frame >> (15 - b)) & 1u) != 0;
    syms[b].level0 = 1;
    syms[b].duration0 = one ? 60 : 30;  // 2.50 us vs 1.25 us
    syms[b].level1 = 0;
    syms[b].duration1 = one ? 20 : 50;  // total bit = 80 ticks = 3.33 us (300 kbps)
  }
  rmtWriteAsync(pins_[motor_index], syms, 16);
#else
  (void)frame;
#endif
}

void EscOutput::write_us(int motor_index, float pulse_us) {
  if (motor_index < 0 || motor_index >= 4) {
    return;
  }
  const float duty_f = (pulse_us / period_us_) * static_cast<float>(kLedcMaxDuty);
  const uint32_t duty = static_cast<uint32_t>(clampf(duty_f, 0.0f, static_cast<float>(kLedcMaxDuty)));

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(pins_[motor_index], duty);
#else
  ledcWrite(motor_index, duty);
#endif
}

void EscOutput::write_disarmed() {
  if (proto_ == EscProtocol::DSHOT300) {
    const uint16_t f = dshot_encode_frame(0.0f, false, false, false);
    for (int i = 0; i < 4; ++i) write_dshot300(i, f);
    return;
  }
  const float min_us = oneshot125_ ? 125.0f : 1000.0f;
  for (int i = 0; i < 4; ++i) {
    write_us(i, min_us);
  }
}

void EscOutput::write(const MotorOutputs& outputs) {
  for (int i = 0; i < 4; ++i) {
    write_single(i, outputs.m[i]);
  }
}

void EscOutput::write_single(int motor_index, float normalized_throttle) {
  const float t = clampf(normalized_throttle, 0.0f, 1.0f);
  if (proto_ == EscProtocol::DSHOT300) {
    write_dshot300(motor_index, dshot_encode_frame(t, true, false, false));
    return;
  }
  const float min_us = oneshot125_ ? 125.0f : 1000.0f;
  const float span_us = oneshot125_ ? 125.0f : 1000.0f;
  write_us(motor_index, min_us + t * span_us);
}

}  // namespace fc::hw
