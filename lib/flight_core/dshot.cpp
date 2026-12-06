#include "dshot.hpp"

#include <cmath>

#include "types.hpp"

namespace fc {

namespace {

// Standard Betaflight/BLHeli_32/Bluejay 4-bit -> 5-bit GCR mapping table
constexpr uint8_t kNibbleToGcr[16] = {
    0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
    0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F,
};

int8_t gcr5_to_nibble(uint8_t sym5) {
  for (uint8_t i = 0; i < 16; ++i) {
    if (kNibbleToGcr[i] == sym5) {
      return static_cast<int8_t>(i);
    }
  }
  return -1;
}

}  // namespace

uint16_t dshot_encode_frame(float normalized_throttle,
                            bool armed,
                            bool telemetry_req,
                            bool bidirectional) {
  uint16_t value = 0;
  if (armed) {
    const float t = clampf(normalized_throttle, 0.0f, 1.0f);
    value = static_cast<uint16_t>(48u + static_cast<uint16_t>(std::lround(t * 1999.0f)));
    if (value > 2047u) value = 2047u;
  }

  const uint16_t payload = static_cast<uint16_t>((value << 1) | (telemetry_req ? 1u : 0u));
  uint16_t crc = static_cast<uint16_t>((payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0Fu);
  if (bidirectional) {
    crc = static_cast<uint16_t>((~crc) & 0x0Fu);
  }
  return static_cast<uint16_t>((payload << 4) | crc);
}

uint32_t dshot_encode_gcr_erpm(uint32_t erpm_period_us) {
  // Pack period_us into 3-bit shift exponent eee + 9-bit mantissa mmmmmmmmm
  uint32_t shift = 0;
  uint32_t mant = erpm_period_us;
  while (mant > 0x1FFu && shift < 7u) {
    mant >>= 1;
    ++shift;
  }
  if (mant > 0x1FFu) mant = 0x1FFu;

  const uint16_t val12 = static_cast<uint16_t>((shift << 9) | (mant & 0x1FFu));
  const uint16_t crc = static_cast<uint16_t>((~(val12 ^ (val12 >> 4) ^ (val12 >> 8))) & 0x0Fu);
  const uint16_t pkt16 = static_cast<uint16_t>((val12 << 4) | crc);

  // Map 4 nibbles -> 20-bit GCR
  uint32_t gcr20 = 0;
  for (int i = 3; i >= 0; --i) {
    const uint8_t nib = static_cast<uint8_t>((pkt16 >> (i * 4)) & 0x0Fu);
    gcr20 = (gcr20 << 5) | kNibbleToGcr[nib];
  }

  // Differential NRZ-I encoding: 21-bit wire word where (word ^ (word >> 1)) & 0xFFFFF == gcr20
  uint32_t gcr21 = 0;
  uint32_t prev_bit = 0;
  for (int b = 19; b >= 0; --b) {
    const uint32_t edge = (gcr20 >> b) & 1u;
    const uint32_t cur = prev_bit ^ edge;
    gcr21 |= (cur << b);
    prev_bit = cur;
  }
  return gcr21;
}

bool dshot_decode_gcr_erpm(uint32_t gcr21, uint32_t& out_erpm_period_us) {
  const uint32_t gcr20 = (gcr21 ^ (gcr21 >> 1)) & 0xFFFFFu;
  uint16_t pkt16 = 0;
  for (int i = 3; i >= 0; --i) {
    const uint8_t sym = static_cast<uint8_t>((gcr20 >> (i * 5)) & 0x1Fu);
    const int8_t nib = gcr5_to_nibble(sym);
    if (nib < 0) {
      return false;
    }
    pkt16 = static_cast<uint16_t>((pkt16 << 4) | static_cast<uint16_t>(nib));
  }

  const uint16_t val12 = static_cast<uint16_t>(pkt16 >> 4);
  const uint16_t rx_crc = static_cast<uint16_t>(pkt16 & 0x0Fu);
  const uint16_t exp_crc = static_cast<uint16_t>((~(val12 ^ (val12 >> 4) ^ (val12 >> 8))) & 0x0Fu);
  if (rx_crc != exp_crc) {
    return false;
  }

  const uint32_t shift = (val12 >> 9) & 0x07u;
  const uint32_t mant = val12 & 0x1FFu;
  out_erpm_period_us = mant << shift;
  return true;
}

float dshot_erpm_period_to_rpm(uint32_t erpm_period_us, int motor_poles) {
  if (erpm_period_us == 0 || erpm_period_us >= 65400u || motor_poles < 2) {
    return 0.0f;
  }
  // eRPM = 60,000,000 / period_us; mechanical RPM = eRPM / (poles / 2)
  const float erpm = 60000000.0f / static_cast<float>(erpm_period_us);
  return erpm / (static_cast<float>(motor_poles) * 0.5f);
}

}  // namespace fc
