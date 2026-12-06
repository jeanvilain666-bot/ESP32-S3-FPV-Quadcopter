#pragma once

#include <cstdint>

#include "dynamic_notch.hpp"
#include "pid.hpp"
#include "types.hpp"

namespace fc::hw {

/// Non-blocking ESP32-S3 Wi-Fi SoftAP + HTTP/UDP Hardware-in-the-Loop server.
/// Hosts a zero-cable browser PID tuner + live gyro FFT spectrum dashboard and
/// streams 50 Hz attitude/motor/FFT telemetry over UDP (port 9877) for live
/// mirroring in Blender (`blender/blender_hil_mirror.py`).
///
/// Compiled when ENABLE_WIFI_HIL is defined (see `[env:esp32s3_hil]` in platformio.ini).
class WifiHilServer {
 public:
  void begin(const char* ap_ssid = "ESP32-S3-FPV-HIL",
             const char* ap_pass = "fpvdrone123",
             uint16_t udp_port = 9877);

  /// Poll HTTP requests & push 50 Hz UDP telemetry packets (call outside hard-RT inner loop
  /// or rate-limited at 50 Hz when disarmed / on Core 0).
  void poll(FlightControllerCore& fc_core,
            FlightConfig& cfg,
            bool armed,
            const AttitudeState& att,
            const Vec3& raw_gyro_dps,
            const Vec3& filt_gyro_dps,
            const MotorOutputs& motors,
            float vbat_volts,
            float dyn_notch_hz,
            const float* fft_bins_64,
            const FaultStatus& fault,
            uint64_t now_us);

 private:
  uint64_t last_udp_us_ = 0;
  uint16_t udp_port_ = 9877;
  bool started_ = false;
};

}  // namespace fc::hw
