#pragma once

#include <cstddef>
#include <cstdint>

#include "blackbox.hpp"

namespace fc::hw {

/// Buffered LittleFS binary `.bbl` blackbox flight recorder for ESP32-S3.
/// Accumulates 64-byte CRC16 `BlackboxFrame` packets in RAM and flushes in
/// 1 KB chunks (16 frames) at 250 Hz to avoid stalling the 1 kHz flight loop.
class BlackboxStorage {
 public:
  static constexpr size_t kChunkFrames = 16;

  bool begin();
  bool start_session();
  void log_frame(const BlackboxFrame& frame);
  void stop_session();

  bool recording() const { return recording_; }
  uint32_t frames_written() const { return frames_written_; }
  const char* current_filename() const { return filename_; }

 private:
  void flush_buffer();

  uint8_t buf_[kChunkFrames * BlackboxFrame::kEncodedBytes] = {};
  size_t buffered_frames_ = 0;
  uint32_t frames_written_ = 0;
  bool mounted_ = false;
  bool recording_ = false;
  char filename_[32] = {};
};

}  // namespace fc::hw
