#pragma once

#include <HardwareSerial.h>
#include <cstdint>

#include "crsf.hpp"

namespace fc::hw {

class CrsfUart {
 public:
  CrsfUart(HardwareSerial& serial, int rx_pin, int tx_pin);

  void begin();
  void poll(uint64_t now_us);

  RcSetpoints setpoints(uint64_t now_us, uint32_t timeout_us) const;
  uint64_t last_packet_us() const { return last_packet_us_; }
  const CrsfParser& parser() const { return parser_; }

 private:
  HardwareSerial& serial_;
  int rx_pin_;
  int tx_pin_;
  CrsfParser parser_{};
  uint64_t last_packet_us_ = 0;
};

}  // namespace fc::hw
