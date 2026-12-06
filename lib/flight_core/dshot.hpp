#pragma once

#include <cmath>
#include <cstdint>

#include "types.hpp"

namespace fc {

/// Spec-accurate DShot150/300/600 16-bit frame encoder (supports both standard
/// unidirectional and inverted-CRC bidirectional DShot for ESC RPM telemetry).
///
/// Frame layout (MSB first):
///   [15..5] 11-bit throttle value (0 = disarmed, 48..2047 = active throttle)
///   [4]     1-bit telemetry request flag
///   [3..0]  4-bit XOR checksum (bitwise-inverted for bidirectional DShot)
struct DShotEncoder {
  static constexpr uint16_t kCmdDisarm = 0;
  static constexpr uint16_t kThrottleMin = 48;
  static constexpr uint16_t kThrottleMax = 2047;

  static uint16_t throttle_to_value(float norm_throttle, bool armed) {
    if (!armed) {
      return kCmdDisarm;
    }
    const float u = clampf(norm_throttle, 0.0f, 1.0f);
    return static_cast<uint16_t>(
        kThrottleMin + std::lround(u * static_cast<float>(kThrottleMax - kThrottleMin)));
  }

  static uint16_t encode_packet(uint16_t value_11bit,
                                bool request_telemetry = false,
                                bool bidirectional = false) {
    const uint16_t v = static_cast<uint16_t>(value_11bit & 0x07FFu);
    const uint16_t payload = static_cast<uint16_t>((v << 1) | (request_telemetry ? 1u : 0u));
    uint16_t crc = static_cast<uint16_t>((payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0Fu);
    if (bidirectional) {
      crc = static_cast<uint16_t>((~crc) & 0x0Fu);
    }
    return static_cast<uint16_t>((payload << 4) | crc);
  }

  static bool verify_packet(uint16_t frame, bool bidirectional = false) {
    const uint16_t payload = static_cast<uint16_t>(frame >> 4);
    uint16_t expected = static_cast<uint16_t>((payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0Fu);
    if (bidirectional) {
      expected = static_cast<uint16_t>((~expected) & 0x0Fu);
    }
    return (frame & 0x0Fu) == expected;
  }
};

}  // namespace fc
