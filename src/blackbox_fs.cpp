#include "blackbox_fs.hpp"

#if defined(ARDUINO) && defined(ESP32)
#include <Arduino.h>
#include <LittleFS.h>
#include <cstdio>

namespace fc::hw {

namespace {
File g_bbl_file;
}

bool BlackboxFsLogger::begin(bool format_on_fail) {
  fs_ready_ = LittleFS.begin(format_on_fail);
  return fs_ready_;
}

bool BlackboxFsLogger::start_new_flight() {
  if (!fs_ready_) return false;
  stop_and_flush();
  char path[32];
  for (int idx = 1; idx <= 999; ++idx) {
    std::snprintf(path, sizeof(path), "/flight_%03d.bbl", idx);
    if (!LittleFS.exists(path)) {
      g_bbl_file = LittleFS.open(path, FILE_WRITE);
      if (g_bbl_file) {
        recording_ = true;
        frames_logged_ = 0;
        buf_count_ = 0;
        Serial.printf("[BBL] Recording started -> %s\n", path);
        return true;
      }
      return false;
    }
  }
  return false;
}

void BlackboxFsLogger::log_frame(const BlackboxFrame& frame) {
  if (!recording_) return;
  encode_blackbox_frame(frame, &buf_[buf_count_ * BlackboxFrame::kEncodedBytes]);
  ++buf_count_;
  ++frames_logged_;
  if (buf_count_ >= kBufFrames) {
    flush_buffer();
  }
}

void BlackboxFsLogger::flush_buffer() {
  if (g_bbl_file && buf_count_ > 0) {
    g_bbl_file.write(buf_, buf_count_ * BlackboxFrame::kEncodedBytes);
    buf_count_ = 0;
  }
}

void BlackboxFsLogger::stop_and_flush() {
  if (!recording_) return;
  flush_buffer();
  if (g_bbl_file) {
    g_bbl_file.close();
  }
  recording_ = false;
}

}  // namespace fc::hw

#else
namespace fc::hw {
bool BlackboxFsLogger::begin(bool) { return false; }
bool BlackboxFsLogger::start_new_flight() { return false; }
void BlackboxFsLogger::log_frame(const BlackboxFrame&) {}
void BlackboxFsLogger::flush_buffer() {}
void BlackboxFsLogger::stop_and_flush() {}
}  // namespace fc::hw
#endif
