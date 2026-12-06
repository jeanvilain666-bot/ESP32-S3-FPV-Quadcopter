#include "dynamic_notch.hpp"

#include <algorithm>
#include <cmath>

#if defined(FC_USE_ESP_DSP) && defined(BOARD_ESP32_S3)
#include "dsps_fft2r.h"
#endif

namespace fc {

namespace {

constexpr float kPi = 3.14159265358979323846f;

/// Portable, zero-heap iterative radix-2 Cooley-Tukey FFT on interleaved (re, im) buffers.
void radix2_fft_inplace(float* re, float* im, size_t n) {
  // Bit-reversal permutation
  size_t j = 0;
  for (size_t i = 1; i < n; ++i) {
    size_t bit = n >> 1;
    while (j & bit) {
      j ^= bit;
      bit >>= 1;
    }
    j ^= bit;
    if (i < j) {
      std::swap(re[i], re[j]);
      std::swap(im[i], im[j]);
    }
  }

  for (size_t len = 2; len <= n; len <<= 1) {
    const float ang = -2.0f * kPi / static_cast<float>(len);
    const float wlen_re = std::cos(ang);
    const float wlen_im = std::sin(ang);
    const size_t half = len >> 1;
    for (size_t i = 0; i < n; i += len) {
      float w_re = 1.0f;
      float w_im = 0.0f;
      for (size_t k = 0; k < half; ++k) {
        const size_t u = i + k;
        const size_t v = u + half;
        const float t_re = re[v] * w_re - im[v] * w_im;
        const float t_im = re[v] * w_im + im[v] * w_re;
        re[v] = re[u] - t_re;
        im[v] = im[u] - t_im;
        re[u] += t_re;
        im[u] += t_im;
        const float next_w_re = w_re * wlen_re - w_im * wlen_im;
        w_im = w_re * wlen_im + w_im * wlen_re;
        w_re = next_w_re;
      }
    }
  }
}

}  // namespace

void DynamicNotchFilter::configure(float sample_rate_hz,
                                   float min_hz,
                                   float max_hz,
                                   float q,
                                   float initial_center_hz) {
  sample_rate_hz_ = (sample_rate_hz > 10.0f) ? sample_rate_hz : 1000.0f;
  const float nyquist_cap = 0.46f * sample_rate_hz_;
  min_hz_ = clampf(min_hz, 20.0f, nyquist_cap - 10.0f);
  max_hz_ = clampf(max_hz, min_hz_ + 10.0f, nyquist_cap);
  q_ = clampf(q, 0.8f, 12.0f);
  center_hz_ = clampf(initial_center_hz, min_hz_, max_hz_);

  for (size_t i = 0; i < kFftSize; ++i) {
    window_[i] = 0.5f * (1.0f - std::cos(2.0f * kPi * static_cast<float>(i) /
                                         static_cast<float>(kFftSize - 1)));
  }

#if defined(FC_USE_ESP_DSP) && defined(BOARD_ESP32_S3)
  dsps_fft2r_init_fc32(nullptr, static_cast<int>(kFftSize));
#endif

  notch_.configure(center_hz_, q_, sample_rate_hz_);
}

void DynamicNotchFilter::reset(float initial) {
  for (size_t i = 0; i < kFftSize; ++i) {
    ring_[i] = initial;
  }
  for (size_t i = 0; i < kNumBins; ++i) {
    spectrum_mag_[i] = 0.0f;
  }
  ring_head_ = 0;
  hop_counter_ = 0;
  buffer_primed_ = false;
  peak_mag_ = 0.0f;
  fft_updates_ = 0;
  notch_.reset(initial);
}

float DynamicNotchFilter::apply(float raw_sample) {
  ring_[ring_head_] = raw_sample;
  ring_head_ = (ring_head_ + 1) % kFftSize;
  if (ring_head_ == 0) {
    buffer_primed_ = true;
  }

  ++hop_counter_;
  if (buffer_primed_ && hop_counter_ >= kHopSize) {
    hop_counter_ = 0;
    run_spectral_tracker();
  }

  return notch_.apply(raw_sample);
}

void DynamicNotchFilter::run_spectral_tracker() {
  // Remove window DC mean so low-frequency flight maneuvers don't leak into noise band
  float mean = 0.0f;
  for (size_t i = 0; i < kFftSize; ++i) {
    mean += ring_[i];
  }
  mean /= static_cast<float>(kFftSize);

#if defined(FC_USE_ESP_DSP) && defined(BOARD_ESP32_S3)
  alignas(16) float interleaved[2 * kFftSize];
  for (size_t i = 0; i < kFftSize; ++i) {
    const size_t idx = (ring_head_ + i) % kFftSize;
    interleaved[2 * i] = (ring_[idx] - mean) * window_[i];
    interleaved[2 * i + 1] = 0.0f;
  }
  dsps_fft2r_fc32(interleaved, static_cast<int>(kFftSize));
  dsps_bit_rev_fc32(interleaved, static_cast<int>(kFftSize));
  const float norm = 4.0f / static_cast<float>(kFftSize);
  for (size_t b = 0; b < kNumBins; ++b) {
    const float r = interleaved[2 * b];
    const float im = interleaved[2 * b + 1];
    spectrum_mag_[b] = std::sqrt(r * r + im * im) * norm;
  }
#else
  float re[kFftSize];
  float im[kFftSize];
  for (size_t i = 0; i < kFftSize; ++i) {
    const size_t idx = (ring_head_ + i) % kFftSize;
    re[i] = (ring_[idx] - mean) * window_[i];
    im[i] = 0.0f;
  }
  radix2_fft_inplace(re, im, kFftSize);

  // Hann coherent gain is 0.5 -> scale single-sided amplitude by 4 / N
  const float norm = 4.0f / static_cast<float>(kFftSize);
  for (size_t b = 0; b < kNumBins; ++b) {
    spectrum_mag_[b] = std::sqrt(re[b] * re[b] + im[b] * im[b]) * norm;
  }
#endif

  ++fft_updates_;

  const float bin_hz = sample_rate_hz_ / static_cast<float>(kFftSize);
  const size_t min_bin =
      std::max<size_t>(2, static_cast<size_t>(std::floor(min_hz_ / bin_hz)));
  const size_t max_bin =
      std::min<size_t>(kNumBins - 2, static_cast<size_t>(std::ceil(max_hz_ / bin_hz)));

  size_t best_bin = min_bin;
  float best_mag = 0.0f;
  float noise_sum = 0.0f;
  size_t count = 0;
  for (size_t b = min_bin; b <= max_bin; ++b) {
    const float m = spectrum_mag_[b];
    noise_sum += m;
    ++count;
    if (m > best_mag) {
      best_mag = m;
      best_bin = b;
    }
  }
  const float noise_floor = (count > 0) ? (noise_sum / static_cast<float>(count)) : 0.0f;
  peak_mag_ = best_mag;

  // Require clear spectral peak above floor (> 2.2x average and > 1.5 deg/s) before slewing
  if (best_mag > 1.5f && best_mag > 2.2f * noise_floor) {
    // Parabolic interpolation around best_bin using log-magnitude or magnitude
    const float y_l = spectrum_mag_[best_bin - 1];
    const float y_c = spectrum_mag_[best_bin];
    const float y_r = spectrum_mag_[best_bin + 1];
    const float denom = (y_l - 2.0f * y_c + y_r);
    float delta = 0.0f;
    if (std::fabs(denom) > 1e-6f) {
      delta = clampf(0.5f * (y_l - y_r) / denom, -0.5f, 0.5f);
    }

    const float detected_hz =
        clampf((static_cast<float>(best_bin) + delta) * bin_hz, min_hz_, max_hz_);

    // Smooth exponential tracking avoids abrupt biquad coefficient jumps
    constexpr float kTrackAlpha = 0.35f;
    center_hz_ = clampf(center_hz_ + kTrackAlpha * (detected_hz - center_hz_), min_hz_, max_hz_);
    notch_.configure(center_hz_, q_, sample_rate_hz_);
  }
}

}  // namespace fc
