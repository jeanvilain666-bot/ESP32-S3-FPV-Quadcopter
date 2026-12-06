#include "crsf_uart.hpp"

namespace fc::hw {

CrsfUart::CrsfUart(HardwareSerial& serial, int rx_pin, int tx_pin)
    : serial_(serial), rx_pin_(rx_pin), tx_pin_(tx_pin) {}

void CrsfUart::begin() {
  serial_.begin(420000, SERIAL_8N1, rx_pin_, tx_pin_);
}

void CrsfUart::poll(uint64_t now_us) {
  while (serial_.available() > 0) {
    const int b = serial_.read();
    if (b < 0) break;
    if (parser_.feed_byte(static_cast<uint8_t>(b))) {
      last_packet_us_ = now_us;
    }
  }
}

RcSetpoints CrsfUart::setpoints(uint64_t now_us, uint32_t timeout_us) const {
  const bool link_ok =
      (last_packet_us_ > 0) && ((now_us - last_packet_us_) <= timeout_us);
  return parser_.to_setpoints(link_ok);
}

}  // namespace fc::hw
