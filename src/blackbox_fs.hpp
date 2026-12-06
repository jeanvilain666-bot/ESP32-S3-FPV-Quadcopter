#pragma once

#include <cstddef>
#include <cstdint>

#include "blackbox.hpp"

namespace fc::hw {

/// Buffered 250-500 Hz binary `.bbl` flight logger backed by ESP32-S3 LittleFS.
/// Accumulates 8 x 64-byte CRC16 frames (512 bytes) per sector write to keep
/// the 1 kHz flight loop deterministic and minimize flash wear.
class BlackboxFsLogger {
 public:
  bool begin(bool format_on_fail = true);
  bool start_new_flight();
  void log_frame(const BlackboxFrame& frame);
  void stop_and_flush();
  bool is_recording() const { return recording_; }
  uint32_t frames_logged() const { return frames_logged_; }

 private:
  void flush_buffer();

  static constexpr size_t kBufFrames = 8;
  uint8_t buf_[kBufFrames * BlackboxFrame::kEncodedBytes] = {};
  size_t buf_count_ = 0;
  uint32_t frames_logged_ = 0;
  bool fs_ready_ = false;
  bool recording_ = false;
};

}  // namespace fc::hw
