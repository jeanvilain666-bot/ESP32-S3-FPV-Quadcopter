#include "crsf.hpp"

#include <cmath>

namespace fc {

namespace {
constexpr uint16_t kCrsfMin = 172;   // ~988 us
constexpr uint16_t kCrsfMid = 992;   // ~1500 us
constexpr uint16_t kCrsfMax = 1811;  // ~2012 us
}  // namespace

void CrsfParser::reset() {
  pos_ = 0;
  expected_len_ = 0;
}

uint8_t CrsfParser::crc8_dvb_s2(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 0x80) {
        crc = static_cast<uint8_t>((crc << 1) ^ 0xD5);
      } else {
        crc = static_cast<uint8_t>(crc << 1);
      }
    }
  }
  return crc;
}

bool CrsfParser::feed_byte(uint8_t byte) {
  if (pos_ == 0) {
    // Standard CRSF address bytes: 0xC8 (FC), 0xEE (TX/module), 0xEA (radio)
    if (byte != kSyncByte && byte != 0xEE && byte != 0xEA) {
      return false;
    }
    buf_[pos_++] = byte;
    return false;
  }

  if (pos_ == 1) {
    // Length covers [Type + Payload + CRC], valid range 2..62
    if (byte < 2 || byte > (kMaxFrameBytes - 2)) {
      reset();
      return false;
    }
    buf_[pos_++] = byte;
    expected_len_ = static_cast<size_t>(byte) + 2;
    return false;
  }

  buf_[pos_++] = byte;
  if (pos_ < expected_len_) {
    return false;
  }

  const bool decoded = decode_frame();
  reset();
  return decoded;
}

bool CrsfParser::decode_frame() {
  const uint8_t frame_len = buf_[1];  // Type + Payload + CRC
  const uint8_t* type_and_payload = &buf_[2];
  const uint8_t rx_crc = buf_[expected_len_ - 1];
  const uint8_t calc_crc = crc8_dvb_s2(type_and_payload, frame_len - 1);

  if (rx_crc != calc_crc) {
    ++crc_errors_;
    return false;
  }

  const uint8_t frame_type = buf_[2];
  const uint8_t* payload = &buf_[3];
  const size_t payload_len = frame_len - 2;

  if (frame_type == kFrameRcChannels && payload_len >= 22) {
    unpack_rc_channels(payload);
    ++valid_rc_frames_;
    return true;
  }

  if (frame_type == kFrameLinkStats && payload_len >= 10) {
    link_stats_.uplink_rssi_1 = payload[0];
    link_stats_.uplink_rssi_2 = payload[1];
    link_stats_.uplink_lq = payload[2];
    link_stats_.uplink_snr = static_cast<int8_t>(payload[3]);
    link_stats_.active_antenna = payload[4];
    link_stats_.rf_mode = payload[5];
    link_stats_.tx_power = payload[6];
    link_stats_.valid = true;
    return true;
  }

  return false;
}

void CrsfParser::unpack_rc_channels(const uint8_t* payload) {
  uint32_t bit_buf = 0;
  int bit_count = 0;
  size_t byte_idx = 0;

  for (size_t ch = 0; ch < 16; ++ch) {
    while (bit_count < 11) {
      bit_buf |= static_cast<uint32_t>(payload[byte_idx++]) << bit_count;
      bit_count += 8;
    }
    channels_[ch] = static_cast<uint16_t>(bit_buf & 0x07FFu);
    bit_buf >>= 11;
    bit_count -= 11;
  }
}

float CrsfParser::channel_to_bipolar(uint16_t raw, float deadband) {
  const float norm = (static_cast<float>(raw) - static_cast<float>(kCrsfMid)) /
                     static_cast<float>(kCrsfMax - kCrsfMid);
  const float clamped = clampf(norm, -1.0f, 1.0f);
  if (std::fabs(clamped) < deadband) {
    return 0.0f;
  }
  return clamped;
}

float CrsfParser::channel_to_unipolar(uint16_t raw) {
  const float norm = (static_cast<float>(raw) - static_cast<float>(kCrsfMin)) /
                     static_cast<float>(kCrsfMax - kCrsfMin);
  return clampf(norm, 0.0f, 1.0f);
}

RcSetpoints CrsfParser::to_setpoints(bool link_ok) const {
  RcSetpoints sp{};
  sp.link_ok = link_ok && valid_rc_frames_ > 0;
  sp.failsafe = !sp.link_ok;
  if (!sp.link_ok) {
    return sp;
  }

  sp.roll = channel_to_bipolar(channels_[0]);
  sp.pitch = channel_to_bipolar(channels_[1]);
  sp.throttle = channel_to_unipolar(channels_[2]);
  sp.yaw = channel_to_bipolar(channels_[3]);
  sp.arm_switch = channels_[4] > kCrsfMid;
  sp.angle_mode = channels_[5] > kCrsfMid;
  return sp;
}

}  // namespace fc
