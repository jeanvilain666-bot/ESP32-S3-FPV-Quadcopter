#pragma once

#include "imu_driver.hpp"

namespace fc::hw {

/// SPI driver for TDK InvenSense ICM-42688-P (1 kHz ODR, +-2000 dps, +-16g).
class Icm42688Driver : public ImuDriver {
 public:
  Icm42688Driver(int sck_pin, int miso_pin, int mosi_pin, int cs_pin);

  bool begin() override;
  bool calibrate_gyro(int samples = 500) override;
  ImuSample read() override;
  const char* name() const override { return "ICM-42688-P"; }

 private:
  void write_reg(uint8_t reg, uint8_t val);
  uint8_t read_reg(uint8_t reg);
  void read_burst(uint8_t start_reg, uint8_t* buf, size_t len);
  bool read_raw(Vec3& gyro_dps, Vec3& accel_g);

  int sck_pin_;
  int miso_pin_;
  int mosi_pin_;
  int cs_pin_;
  Vec3 gyro_bias_dps_{};
  bool initialized_ = false;
};

}  // namespace fc::hw
