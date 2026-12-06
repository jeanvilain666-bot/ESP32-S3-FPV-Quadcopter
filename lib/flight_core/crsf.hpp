#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "types.hpp"

namespace fc {

struct CrsfLinkStats {
  uint8_t uplink_rssi_1 = 0;
  uint8_t uplink_rssi_2 = 0;
  uint8_t uplink_lq = 0;
  int8_t uplink_snr = 0;
  uint8_t active_antenna = 0;
  uint8_t rf_mode = 0;
  uint8_t tx_power = 0;
  bool valid = false;
};

/// Streaming parser for Crossfire / ExpressLRS (CRSF) serial protocol (420000 baud).
class CrsfParser {
 public:
  static constexpr uint8_t kSyncByte = 0xC8;
  static constexpr uint8_t kFrameRcChannels = 0x16;
  static constexpr uint8_t kFrameLinkStats = 0x14;
  static constexpr size_t kMaxFrameBytes = 64;

  /// Feed one incoming UART byte. Returns true when a valid frame was decoded.
  bool feed_byte(uint8_t byte);

  /// Reset parser state.
  void reset();

  const std::array<uint16_t, 16>& channels_raw() const { return channels_; }
  const CrsfLinkStats& link_stats() const { return link_stats_; }
  uint32_t valid_rc_frames() const { return valid_rc_frames_; }
  uint32_t crc_errors() const { return crc_errors_; }

  /// Converts a raw CRSF channel (172..1811 -> 988..2012 us) to [-1, 1] with deadband.
  static float channel_to_bipolar(uint16_t raw, float deadband = 0.01f);

  /// Converts a raw CRSF channel (172..1811) to [0, 1] throttle.
  static float channel_to_unipolar(uint16_t raw);

  /// Builds standard RC setpoints using AETR channel mapping:
  /// CH1=Roll, CH2=Pitch, CH3=Throttle, CH4=Yaw, CH5=Arm (>1500us), CH6=AngleMode (>1500us).
  RcSetpoints to_setpoints(bool link_ok) const;

  static uint8_t crc8_dvb_s2(const uint8_t* data, size_t len);

 private:
  bool decode_frame();
  void unpack_rc_channels(const uint8_t* payload);

  uint8_t buf_[kMaxFrameBytes] = {};
  size_t pos_ = 0;
  size_t expected_len_ = 0;

  std::array<uint16_t, 16> channels_{};
  CrsfLinkStats link_stats_{};
  uint32_t valid_rc_frames_ = 0;
  uint32_t crc_errors_ = 0;
};

}  // namespace fc
