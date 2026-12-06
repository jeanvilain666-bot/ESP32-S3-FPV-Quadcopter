#include "blackbox.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace fc {

namespace {

inline void put_u16(uint8_t* dst, uint16_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void put_i16(uint8_t* dst, int16_t v) {
  put_u16(dst, static_cast<uint16_t>(v));
}

inline void put_u32(uint8_t* dst, uint32_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline uint16_t get_u16(const uint8_t* src) {
  return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}

inline int16_t get_i16(const uint8_t* src) {
  return static_cast<int16_t>(get_u16(src));
}

inline uint32_t get_u32(const uint8_t* src) {
  return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8) |
         (static_cast<uint32_t>(src[2]) << 16) | (static_cast<uint32_t>(src[3]) << 24);
}

inline int16_t quant_i16(float v, float scale) {
  const float s = clampf(v * scale, -32767.0f, 32767.0f);
  return static_cast<int16_t>(std::lround(s));
}

inline uint16_t quant_u16(float v, float scale) {
  const float s = clampf(v * scale, 0.0f, 65535.0f);
  return static_cast<uint16_t>(std::lround(s));
}

}  // namespace

uint16_t blackbox_crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x8000u) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

void encode_blackbox_frame(const BlackboxFrame& f, uint8_t buf[BlackboxFrame::kEncodedBytes]) {
  std::memset(buf, 0, BlackboxFrame::kEncodedBytes);
  put_u16(&buf[0], BlackboxFrame::kMagic);
  put_u32(&buf[2], f.time_us);
  put_u16(&buf[6], quant_u16(f.rc_throttle, 10000.0f));
  put_i16(&buf[8], quant_i16(f.rc_roll, 10000.0f));
  put_i16(&buf[10], quant_i16(f.rc_pitch, 10000.0f));
  put_i16(&buf[12], quant_i16(f.rc_yaw, 10000.0f));

  // Gyro raw & filtered at 0.05 deg/s resolution (range +/- 1638 deg/s)
  for (int i = 0; i < 3; ++i) {
    put_i16(&buf[14 + i * 2], quant_i16(f.gyro_raw_dps[i], 20.0f));
    put_i16(&buf[20 + i * 2], quant_i16(f.gyro_filt_dps[i], 20.0f));
  }

  // Attitude at 0.01 deg resolution
  for (int i = 0; i < 3; ++i) {
    put_i16(&buf[26 + i * 2], quant_i16(f.att_deg[i], 100.0f));
  }

  // Motors at 0.0001 resolution
  for (int i = 0; i < 4; ++i) {
    put_u16(&buf[32 + i * 2], quant_u16(f.motors[i], 10000.0f));
  }

  put_u16(&buf[40], quant_u16(f.vbat_volts, 1000.0f));
  put_u16(&buf[42], quant_u16(f.dyn_notch_hz, 50.0f));
  buf[44] = f.flags;
  buf[45] = static_cast<uint8_t>(f.failed_motor);
  // Bytes 46..61 reserved (0)

  const uint16_t crc = blackbox_crc16(buf, 62);
  put_u16(&buf[62], crc);
}

bool decode_blackbox_frame(const uint8_t buf[BlackboxFrame::kEncodedBytes], BlackboxFrame& f) {
  if (get_u16(&buf[0]) != BlackboxFrame::kMagic) {
    return false;
  }
  const uint16_t expected_crc = blackbox_crc16(buf, 62);
  if (get_u16(&buf[62]) != expected_crc) {
    return false;
  }

  f.time_us = get_u32(&buf[2]);
  f.rc_throttle = static_cast<float>(get_u16(&buf[6])) / 10000.0f;
  f.rc_roll = static_cast<float>(get_i16(&buf[8])) / 10000.0f;
  f.rc_pitch = static_cast<float>(get_i16(&buf[10])) / 10000.0f;
  f.rc_yaw = static_cast<float>(get_i16(&buf[12])) / 10000.0f;

  for (int i = 0; i < 3; ++i) {
    f.gyro_raw_dps[i] = static_cast<float>(get_i16(&buf[14 + i * 2])) / 20.0f;
    f.gyro_filt_dps[i] = static_cast<float>(get_i16(&buf[20 + i * 2])) / 20.0f;
    f.att_deg[i] = static_cast<float>(get_i16(&buf[26 + i * 2])) / 100.0f;
  }

  for (int i = 0; i < 4; ++i) {
    f.motors[i] = static_cast<float>(get_u16(&buf[32 + i * 2])) / 10000.0f;
  }

  f.vbat_volts = static_cast<float>(get_u16(&buf[40])) / 1000.0f;
  f.dyn_notch_hz = static_cast<float>(get_u16(&buf[42])) / 50.0f;
  f.flags = buf[44];
  f.failed_motor = static_cast<int8_t>(buf[45]);
  return true;
}

const char* blackbox_csv_header() {
  return "time_us,rc_thr,rc_roll,rc_pitch,rc_yaw,"
         "gyro_raw_x,gyro_raw_y,gyro_raw_z,"
         "gyro_filt_x,gyro_filt_y,gyro_filt_z,"
         "att_roll,att_pitch,att_yaw,"
         "m1,m2,m3,m4,vbat,dyn_notch_hz,flags,failed_motor";
}

int format_blackbox_csv(const BlackboxFrame& f, char* buf, size_t buf_size) {
  return std::snprintf(
      buf, buf_size,
      "%u,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.3f,%.1f,%u,%d",
      static_cast<unsigned>(f.time_us), f.rc_throttle, f.rc_roll, f.rc_pitch, f.rc_yaw,
      f.gyro_raw_dps[0], f.gyro_raw_dps[1], f.gyro_raw_dps[2],
      f.gyro_filt_dps[0], f.gyro_filt_dps[1], f.gyro_filt_dps[2],
      f.att_deg[0], f.att_deg[1], f.att_deg[2],
      f.motors[0], f.motors[1], f.motors[2], f.motors[3],
      f.vbat_volts, f.dyn_notch_hz,
      static_cast<unsigned>(f.flags), static_cast<int>(f.failed_motor));
}

}  // namespace fc
