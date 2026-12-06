#include "mixer.hpp"

#include <algorithm>

namespace fc {

MotorOutputs mix_quad_x(float throttle,
                        const AxisCommands& cmd,
                        bool armed,
                        float motor_idle) {
  MotorOutputs out{};
  if (!armed) {
    return out;
  }

  const float idle = clampf(motor_idle, 0.0f, 0.25f);
  const float base = idle + clampf(throttle, 0.0f, 1.0f) * (1.0f - idle);

  // Quad-X mix table:
  // m[0] M1 Rear-Right  (CCW): -roll, -pitch, +yaw
  // m[1] M2 Front-Right (CW):  -roll, +pitch, -yaw
  // m[2] M3 Rear-Left   (CW):  +roll, -pitch, -yaw
  // m[3] M4 Front-Left  (CCW): +roll, +pitch, +yaw
  float mix[4] = {
      -cmd.roll - cmd.pitch + cmd.yaw,
      -cmd.roll + cmd.pitch - cmd.yaw,
      +cmd.roll - cmd.pitch - cmd.yaw,
      +cmd.roll + cmd.pitch + cmd.yaw,
  };

  float min_mix = mix[0];
  float max_mix = mix[0];
  for (int i = 1; i < 4; ++i) {
    min_mix = std::min(min_mix, mix[i]);
    max_mix = std::max(max_mix, mix[i]);
  }

  // Scale down differential motor commands uniformly if total spread exceeds [idle, 1.0]
  const float available_range = 1.0f - idle;
  const float mix_range = max_mix - min_mix;
  if (mix_range > available_range && mix_range > 1e-6f) {
    const float scale = available_range / mix_range;
    for (float& v : mix) {
      v *= scale;
    }
  }

  float raw[4];
  float min_raw = 1e9f;
  float max_raw = -1e9f;
  for (int i = 0; i < 4; ++i) {
    raw[i] = base + mix[i];
    min_raw = std::min(min_raw, raw[i]);
    max_raw = std::max(max_raw, raw[i]);
  }

  // Shift collective throttle up/down so stabilization authority isn't clipped asymmetrically
  float shift = 0.0f;
  if (max_raw > 1.0f) {
    shift = 1.0f - max_raw;
  } else if (min_raw < idle) {
    shift = idle - min_raw;
  }

  for (int i = 0; i < 4; ++i) {
    out.m[i] = clampf(raw[i] + shift, idle, 1.0f);
  }
  return out;
}

}  // namespace fc
