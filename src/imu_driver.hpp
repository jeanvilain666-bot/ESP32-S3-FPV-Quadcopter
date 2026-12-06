#pragma once

#include "types.hpp"

namespace fc::hw {

struct ImuSample {
  Vec3 gyro_dps{};
  Vec3 accel_g{};
  bool healthy = false;
};

class ImuDriver {
 public:
  virtual ~ImuDriver() = default;
  virtual bool begin() = 0;
  virtual bool calibrate_gyro(int samples = 500) = 0;
  virtual ImuSample read() = 0;
  virtual const char* name() const = 0;
};

}  // namespace fc::hw
