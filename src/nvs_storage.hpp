#pragma once

#include "types.hpp"

namespace fc::hw {

/// Persists PID & filter configuration in ESP32-S3 NVS flash across reboots.
class NvsConfigStorage {
 public:
  bool begin(const char* ns = "fpv_fc");
  bool load(FlightConfig& cfg);
  bool save(const FlightConfig& cfg);
  bool reset_defaults();

 private:
  bool ready_ = false;
  const char* ns_ = "fpv_fc";
};

}  // namespace fc::hw
