#pragma once

#include "imu_driver.hpp"

namespace fc::hw {

/// I2C driver for MPU6050 (address 0x68, 1 kHz output rate, +-2000 dps, +-8g).
/// Assumes sensor is mounted flat with chip +X forward, +Y right, +Z down.
/// Adjust remap_axes() in imu_mpu6050.cpp if your board orientation differs.
class Mpu6050Driver : public ImuDriver {
 public:
  explicit Mpu6050Driver(int sda_pin, int scl_pin, uint8_t i2c_addr = 0x68);

  bool begin() override;
  bool calibrate_gyro(int samples = 500) override;
  ImuSample read() override;
  const char* name() const override { return "MPU6050"; }

 private:
  bool write_reg(uint8_t reg, uint8_t val);
  bool read_regs(uint8_t start_reg, uint8_t* buf, size_t len);
  bool read_raw(Vec3& gyro_dps, Vec3& accel_g);

  int sda_pin_;
  int scl_pin_;
  uint8_t addr_;
  Vec3 gyro_bias_dps_{};
  bool initialized_ = false;
};

}  // namespace fc::hw
