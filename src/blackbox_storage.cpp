#include "blackbox_storage.hpp"

#if defined(ARDUINO) && defined(ESP32)
#include <LittleFS.h>
#include <cstdio>

namespace fc::hw {

namespace {
File g_bbl_file;
}

bool BlackboxStorage::begin() {
  mounted_ = LittleFS.begin(true);
  return mounted_;
}

bool BlackboxStorage::start_session() {
  if (!mounted_ || recording_) return false;
  for (int idx = 1; idx < 1000; ++idx) {
    std::snprintf(filename_, sizeof(filename_), "/flight_%03d.bbl", idx);
    if (!LittleFS.exists(filename_)) {
      break;
    }
  }
  g_bbl_file = LittleFS.open(filename_, FILE_WRITE);
  if (!g_bbl_file) return false;
  buffered_frames_ = 0;
  frames_written_ = 0;
  recording_ = true;
  return true;
}

void BlackboxStorage::log_frame(const BlackboxFrame& frame) {
  if (!recording_) return;
  encode_blackbox_frame(frame, &buf_[buffered_frames_ * BlackboxFrame::kEncodedBytes]);
  ++buffered_frames_;
  if (buffered_frames_ >= kChunkFrames) {
    flush_buffer();
  }
}

void BlackboxStorage::flush_buffer() {
  if (!recording_ || buffered_frames_ == 0 || !g_bbl_file) return;
  const size_t bytes = buffered_frames_ * BlackboxFrame::kEncodedBytes;
  g_bbl_file.write(buf_, bytes);
  frames_written_ += static_cast<uint32_t>(buffered_frames_);
  buffered_frames_ = 0;
}

void BlackboxStorage::stop_session() {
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
bool BlackboxStorage::begin() { return false; }
bool BlackboxStorage::start_session() { return false; }
void BlackboxStorage::log_frame(const BlackboxFrame&) {}
void BlackboxStorage::stop_session() {}
void BlackboxStorage::flush_buffer() {}
}  // namespace fc::hw
#endif
