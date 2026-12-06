#include "imu_mpu6050.hpp"

#include <Arduino.h>
#include <Wire.h>

namespace fc::hw {

namespace {
constexpr uint8_t kRegSmplrtDiv = 0x19;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelXoutH = 0x3B;
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegWhoAmI = 0x75;

constexpr float kGyroLsbPerDps = 16.4f;   // FS_SEL = 3 (+-2000 dps)
constexpr float kAccelLsbPerG = 4096.0f;  // AFS_SEL = 2 (+-8g)

inline int16_t to_i16(uint8_t hi, uint8_t lo) {
  return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}

// Adjust this mapping if you rotate the MPU6050 breakout on the frame.
// Standard MPU6050 silkscreen has +X right, +Y forward, +Z up.
// Converting to FRD body frame (+X forward, +Y right, +Z down):
//   body.x =  sensor.y
//   body.y =  sensor.x
//   body.z = -sensor.z
inline Vec3 remap_mpu6050_to_frd(const Vec3& s) {
  return {s.y, s.x, -s.z};
}
}  // namespace

Mpu6050Driver::Mpu6050Driver(int sda_pin, int scl_pin, uint8_t i2c_addr)
    : sda_pin_(sda_pin), scl_pin_(scl_pin), addr_(i2c_addr) {}

bool Mpu6050Driver::write_reg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool Mpu6050Driver::read_regs(uint8_t start_reg, uint8_t* buf, size_t len) {
  Wire.beginTransmission(addr_);
  Wire.write(start_reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const size_t got = Wire.requestFrom(addr_, static_cast<uint8_t>(len));
  if (got != len) {
    return false;
  }
  for (size_t i = 0; i < len; ++i) {
    buf[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool Mpu6050Driver::begin() {
  Wire.begin(sda_pin_, scl_pin_);
  Wire.setClock(400000);  // 400 kHz Fast Mode I2C

  uint8_t who = 0;
  if (!read_regs(kRegWhoAmI, &who, 1) || (who != 0x68 && who != 0x70 && who != 0x72)) {
    initialized_ = false;
    return false;
  }

  // Wake up & select PLL with X-axis gyro reference
  if (!write_reg(kRegPwrMgmt1, 0x01)) return false;
  delay(50);

  // DLPF_CFG = 2 (94 Hz accel / 98 Hz gyro bandwidth, 1 kHz internal rate)
  if (!write_reg(kRegConfig, 0x02)) return false;
  // SMPLRT_DIV = 0 -> 1 kHz sample rate
  if (!write_reg(kRegSmplrtDiv, 0x00)) return false;
  // Gyro full scale +-2000 dps
  if (!write_reg(kRegGyroConfig, 0x18)) return false;
  // Accel full scale +-8g
  if (!write_reg(kRegAccelConfig, 0x10)) return false;

  initialized_ = true;
  return true;
}

bool Mpu6050Driver::read_raw(Vec3& gyro_dps, Vec3& accel_g) {
  uint8_t buf[14] = {};
  if (!read_regs(kRegAccelXoutH, buf, sizeof(buf))) {
    return false;
  }

  const Vec3 raw_accel{
      static_cast<float>(to_i16(buf[0], buf[1])) / kAccelLsbPerG,
      static_cast<float>(to_i16(buf[2], buf[3])) / kAccelLsbPerG,
      static_cast<float>(to_i16(buf[4], buf[5])) / kAccelLsbPerG,
  };
  const Vec3 raw_gyro{
      static_cast<float>(to_i16(buf[8], buf[9])) / kGyroLsbPerDps,
      static_cast<float>(to_i16(buf[10], buf[11])) / kGyroLsbPerDps,
      static_cast<float>(to_i16(buf[12], buf[13])) / kGyroLsbPerDps,
  };

  accel_g = remap_mpu6050_to_frd(raw_accel);
  gyro_dps = remap_mpu6050_to_frd(raw_gyro);
  return true;
}

bool Mpu6050Driver::calibrate_gyro(int samples) {
  if (!initialized_ || samples <= 0) {
    return false;
  }

  Vec3 sum{};
  int good = 0;
  for (int i = 0; i < samples; ++i) {
    Vec3 g{}, a{};
    if (read_raw(g, a)) {
      sum = sum + g;
      ++good;
    }
    delay(2);
  }
  if (good < samples / 2) {
    return false;
  }
  gyro_bias_dps_ = sum * (1.0f / static_cast<float>(good));
  return true;
}

ImuSample Mpu6050Driver::read() {
  ImuSample sample{};
  if (!initialized_) {
    return sample;
  }

  Vec3 g{}, a{};
  if (!read_raw(g, a)) {
    return sample;
  }

  sample.gyro_dps = g - gyro_bias_dps_;
  sample.accel_g = a;
  sample.healthy = true;
  return sample;
}

}  // namespace fc::hw
