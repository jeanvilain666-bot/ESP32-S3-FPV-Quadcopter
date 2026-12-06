#pragma once

#include "types.hpp"

namespace fc::hw {

/// Persists `FlightConfig` (PID gains, dynamic notch settings, rates) in
/// ESP32-S3 NVS Flash (`Preferences`) with schema versioning & CRC16 validation.
class ConfigStore {
 public:
  bool load(FlightConfig& cfg) const;
  bool save(const FlightConfig& cfg) const;
  bool clear() const;
};

}  // namespace fc::hw
