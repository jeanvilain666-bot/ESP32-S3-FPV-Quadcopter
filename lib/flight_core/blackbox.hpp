#pragma once

#include <cstddef>
#include <cstdint>

#include "types.hpp"

namespace fc {

/// Compact fixed-size binary flight recorder frame (64 bytes, zero heap)
/// designed for 250-500 Hz blackbox logging on ESP32-S3 (LittleFS/SD/Serial/Wi-Fi)
/// and deterministic Sim-to-Real replay in the desktop 6-DoF simulator.
struct BlackboxFrame {
  static constexpr uint16_t kMagic = 0xBB53u;
  static constexpr size_t kEncodedBytes = 64;

  uint32_t time_us = 0;
  float rc_throttle = 0.0f;
  float rc_roll = 0.0f;
  float rc_pitch = 0.0f;
  float rc_yaw = 0.0f;
  float gyro_raw_dps[3] = {};
  float gyro_filt_dps[3] = {};
  float att_deg[3] = {};       // roll, pitch, yaw
  float motors[4] = {};        // M1..M4 [0..1]
  float vbat_volts = 0.0f;
  float dyn_notch_hz = 220.0f;
  uint8_t flags = 0;           // bit0=armed, bit1=angle_mode, bit2=failsafe, bit3=fault_active
  int8_t failed_motor = -1;    // -1 healthy, 0..3 motor index
};

enum BlackboxFlags : uint8_t {
  kBbFlagArmed = 1u << 0,
  kBbFlagAngleMode = 1u << 1,
  kBbFlagFailsafe = 1u << 2,
  kBbFlagFaultActive = 1u << 3,
};

uint16_t blackbox_crc16(const uint8_t* data, size_t len);

/// Encodes a BlackboxFrame into exactly kEncodedBytes (64) bytes with magic + CRC16.
void encode_blackbox_frame(const BlackboxFrame& frame, uint8_t out_buf[BlackboxFrame::kEncodedBytes]);

/// Decodes a 64-byte packet and validates magic + CRC16. Returns true on success.
bool decode_blackbox_frame(const uint8_t in_buf[BlackboxFrame::kEncodedBytes], BlackboxFrame& out_frame);

/// Formats CSV header / row for human-readable blackbox export & Python/Blender analysis.
const char* blackbox_csv_header();
int format_blackbox_csv(const BlackboxFrame& frame, char* buf, size_t buf_size);

}  // namespace fc
