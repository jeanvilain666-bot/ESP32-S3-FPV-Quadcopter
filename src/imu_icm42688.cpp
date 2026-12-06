#include "imu_icm42688.hpp"

#include <Arduino.h>
#include <SPI.h>

namespace fc::hw {

namespace {
constexpr uint8_t kRegDeviceConfig = 0x11;
constexpr uint8_t kRegAccelDataX1 = 0x1F;
constexpr uint8_t kRegPwrMgmt0 = 0x4E;
constexpr uint8_t kRegGyroConfig0 = 0x4F;
constexpr uint8_t kRegAccelConfig0 = 0x50;
constexpr uint8_t kRegWhoAmI = 0x75;
constexpr uint8_t kWhoAmIValue = 0x47;

constexpr float kGyroLsbPerDps = 16.4f;   // +-2000 dps
constexpr float kAccelLsbPerG = 2048.0f;  // +-16g

inline int16_t to_i16(uint8_t hi, uint8_t lo) {
  return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}

inline Vec3 remap_icm_to_frd(const Vec3& s) {
  return {s.y, s.x, -s.z};
}
}  // namespace

Icm42688Driver::Icm42688Driver(int sck_pin, int miso_pin, int mosi_pin, int cs_pin)
    : sck_pin_(sck_pin), miso_pin_(miso_pin), mosi_pin_(mosi_pin), cs_pin_(cs_pin) {}

void Icm42688Driver::write_reg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_pin_, LOW);
  SPI.transfer(reg & 0x7Fu);
  SPI.transfer(val);
  digitalWrite(cs_pin_, HIGH);
  SPI.endTransaction();
}

uint8_t Icm42688Driver::read_reg(uint8_t reg) {
  SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_pin_, LOW);
  SPI.transfer(reg | 0x80u);
  const uint8_t val = SPI.transfer(0x00);
  digitalWrite(cs_pin_, HIGH);
  SPI.endTransaction();
  return val;
}

void Icm42688Driver::read_burst(uint8_t start_reg, uint8_t* buf, size_t len) {
  SPI.beginTransaction(SPISettings(12000000, MSBFIRST, SPI_MODE0));
  digitalWrite(cs_pin_, LOW);
  SPI.transfer(start_reg | 0x80u);
  for (size_t i = 0; i < len; ++i) {
    buf[i] = SPI.transfer(0x00);
  }
  digitalWrite(cs_pin_, HIGH);
  SPI.endTransaction();
}

bool Icm42688Driver::begin() {
  pinMode(cs_pin_, OUTPUT);
  digitalWrite(cs_pin_, HIGH);
  SPI.begin(sck_pin_, miso_pin_, mosi_pin_, cs_pin_);

  // Soft reset
  write_reg(kRegDeviceConfig, 0x01);
  delay(10);

  if (read_reg(kRegWhoAmI) != kWhoAmIValue) {
    initialized_ = false;
    return false;
  }

  // Enable Gyro + Accel in Low-Noise mode
  write_reg(kRegPwrMgmt0, 0x0F);
  delay(50);

  // Gyro +-2000 dps, 1 kHz ODR (0x06)
  write_reg(kRegGyroConfig0, 0x06);
  // Accel +-16g, 1 kHz ODR (0x06)
  write_reg(kRegAccelConfig0, 0x06);

  initialized_ = true;
  return true;
}

bool Icm42688Driver::read_raw(Vec3& gyro_dps, Vec3& accel_g) {
  uint8_t buf[12] = {};
  read_burst(kRegAccelDataX1, buf, sizeof(buf));

  const Vec3 raw_accel{
      static_cast<float>(to_i16(buf[0], buf[1])) / kAccelLsbPerG,
      static_cast<float>(to_i16(buf[2], buf[3])) / kAccelLsbPerG,
      static_cast<float>(to_i16(buf[4], buf[5])) / kAccelLsbPerG,
  };
  const Vec3 raw_gyro{
      static_cast<float>(to_i16(buf[6], buf[7])) / kGyroLsbPerDps,
      static_cast<float>(to_i16(buf[8], buf[9])) / kGyroLsbPerDps,
      static_cast<float>(to_i16(buf[10], buf[11])) / kGyroLsbPerDps,
  };

  accel_g = remap_icm_to_frd(raw_accel);
  gyro_dps = remap_icm_to_frd(raw_gyro);
  return true;
}

bool Icm42688Driver::calibrate_gyro(int samples) {
  if (!initialized_ || samples <= 0) {
    return false;
  }
  Vec3 sum{};
  for (int i = 0; i < samples; ++i) {
    Vec3 g{}, a{};
    read_raw(g, a);
    sum = sum + g;
    delay(1);
  }
  gyro_bias_dps_ = sum * (1.0f / static_cast<float>(samples));
  return true;
}

ImuSample Icm42688Driver::read() {
  ImuSample sample{};
  if (!initialized_) {
    return sample;
  }
  Vec3 g{}, a{};
  read_raw(g, a);
  sample.gyro_dps = g - gyro_bias_dps_;
  sample.accel_g = a;
  sample.healthy = true;
  return sample;
}

}  // namespace fc::hw
