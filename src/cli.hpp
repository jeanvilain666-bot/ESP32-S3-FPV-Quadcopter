#pragma once

#include "crsf_uart.hpp"
#include "esc_output.hpp"
#include "imu_driver.hpp"
#include "pid.hpp"
#include "safety.hpp"
#include "types.hpp"

namespace fc::hw {

/// Interactive USB Serial CLI for bench inspection, calibration, PID tuning,
/// and props-off motor testing.
class SerialCli {
 public:
  void poll(FlightControllerCore& fc_core,
            ImuDriver& imu,
            EscOutput& esc,
            const SafetyController& safety,
            const CrsfUart& crsf,
            const ImuSample& last_imu,
            const AttitudeState& attitude,
            float vbat_volts);

 private:
  void handle_line(const char* line,
                   FlightControllerCore& fc_core,
                   ImuDriver& imu,
                   EscOutput& esc,
                   const SafetyController& safety,
                   const CrsfUart& crsf,
                   const ImuSample& last_imu,
                   const AttitudeState& attitude,
                   float vbat_volts);

  char buf_[96] = {};
  size_t len_ = 0;
};

}  // namespace fc::hw
