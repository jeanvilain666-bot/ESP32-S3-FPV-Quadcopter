#pragma once

#include <cstdint>

namespace fc::hw {

// --- Sensor & ESC Mode Selection ---
// Uncomment USE_ICM42688 (SPI) if using an ICM-42688-P breakout instead of MPU6050 (I2C).
#define USE_MPU6050
// #define USE_ICM42688

// ESC Protocol Selection:
// Uncomment USE_DSHOT300 to drive BLHeli_S / Bluejay / AM32 ESCs digitally via ESP32-S3 RMT.
// Otherwise falls back to OneShot125 (kUseOneShot125 = true) or 400 Hz PWM.
// #define USE_DSHOT300
constexpr bool kUseBidirectionalDShot = false;
constexpr bool kUseOneShot125 = true;

// --- Pin Configuration ---
#if defined(BOARD_ESP32_S3)
constexpr int kPinI2cSda = 8;
constexpr int kPinI2cScl = 9;

constexpr int kPinSpiSck = 12;
constexpr int kPinSpiMiso = 13;
constexpr int kPinSpiMosi = 11;
constexpr int kPinImuCs = 10;

// M1 Rear-Right, M2 Front-Right, M3 Rear-Left, M4 Front-Left
constexpr int kMotorPins[4] = {4, 5, 6, 7};

constexpr int kPinCrsfRx = 18;  // Connect to ELRS RX TX pad
constexpr int kPinCrsfTx = 17;  // Connect to ELRS RX RX pad
constexpr int kPinVbatAdc = 1;  // Voltage divider ADC input
constexpr int kPinLed = 2;
#else
// Standard ESP32 DevKit v1
constexpr int kPinI2cSda = 21;
constexpr int kPinI2cScl = 22;

constexpr int kPinSpiSck = 18;
constexpr int kPinSpiMiso = 19;
constexpr int kPinSpiMosi = 23;
constexpr int kPinImuCs = 5;

constexpr int kMotorPins[4] = {13, 14, 26, 27};

constexpr int kPinCrsfRx = 16;  // UART2 RX -> ELRS TX
constexpr int kPinCrsfTx = 17;  // UART2 TX -> ELRS RX
constexpr int kPinVbatAdc = 34;
constexpr int kPinLed = 2;
#endif

// --- Battery Voltage Divider ---
// Example: 100k top resistor + 10k bottom resistor => scale = (100 + 10) / 10 = 11.0
constexpr float kVbatDividerScale = 11.0f;
constexpr float kVbatAdcRef = 3.3f;

// --- Timing ---
constexpr uint32_t kLoopPeriodUs = 1000;   // 1000 Hz flight loop
constexpr uint32_t kRcTimeoutUs = 250000;  // 250 ms RC failsafe timeout

}  // namespace fc::hw
