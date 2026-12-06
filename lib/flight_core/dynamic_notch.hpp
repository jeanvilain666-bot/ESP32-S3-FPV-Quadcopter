#pragma once

#include <cstddef>
#include <cstdint>

#include "filters.hpp"

namespace fc {

/// Real-time FFT-driven dynamic notch filter for tracking motor/frame resonance.
///
/// Uses a zero-heap 128-point Hann-windowed radix-2 FFT (with optional ESP32-S3
/// esp-dsp SIMD acceleration when FC_USE_ESP_DSP is defined) updated every 16
/// samples (62.5 Hz spectral refresh at 1 kHz loop rate). Parabolic peak
/// interpolation resolves the dominant resonance peak to ~1 Hz precision and
/// smoothly retunes an internal BiquadNotch without resetting filter state.
class DynamicNotchFilter {
 public:
  static constexpr size_t kFftSize = 128;
  static constexpr size_t kNumBins = kFftSize / 2;  // 64 bins: [0 .. fs/2)
  static constexpr size_t kHopSize = 16;

  void configure(float sample_rate_hz,
                 float min_hz = 110.0f,
                 float max_hz = 380.0f,
                 float q = 3.0f,
                 float initial_center_hz = 220.0f);

  void reset(float initial = 0.0f);

  /// Feed one raw gyro sample (deg/s) and return the dynamically notched output.
  float apply(float raw_sample);

  float center_hz() const { return center_hz_; }
  float peak_magnitude() const { return peak_mag_; }
  float bin_resolution_hz() const { return sample_rate_hz_ / static_cast<float>(kFftSize); }
  const float* spectrum_bins() const { return spectrum_mag_; }
  uint32_t fft_updates() const { return fft_updates_; }

 private:
  void run_spectral_tracker();

  float sample_rate_hz_ = 1000.0f;
  float min_hz_ = 110.0f;
  float max_hz_ = 380.0f;
  float q_ = 3.0f;
  float center_hz_ = 220.0f;
  float peak_mag_ = 0.0f;
  uint32_t fft_updates_ = 0;

  float ring_[kFftSize] = {};
  float window_[kFftSize] = {};
  float spectrum_mag_[kNumBins] = {};
  size_t ring_head_ = 0;
  size_t hop_counter_ = 0;
  bool buffer_primed_ = false;

  BiquadNotch notch_{};
};

}  // namespace fc
