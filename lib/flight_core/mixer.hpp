#pragma once

#include "pid.hpp"
#include "types.hpp"

namespace fc {

/// Mixes throttle + roll/pitch/yaw commands into 4 normalized [0, 1] motor outputs
/// using Betaflight Quad-X motor numbering and airmode-style desaturation.
MotorOutputs mix_quad_x(float throttle,
                        const AxisCommands& cmd,
                        bool armed,
                        float motor_idle = 0.055f);

}  // namespace fc
