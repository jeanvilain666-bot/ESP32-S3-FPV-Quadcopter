#include "cli.hpp"

#include <Arduino.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace fc::hw {

namespace {
const char* arm_state_name(ArmState s) {
  switch (s) {
    case ArmState::DISARMED:
      return "DISARMED";
    case ArmState::ARMED:
      return "ARMED";
    case ArmState::FAILSAFE:
      return "FAILSAFE";
  }
  return "UNKNOWN";
}
}  // namespace

void SerialCli::poll(FlightControllerCore& fc_core,
                     ImuDriver& imu,
                     EscOutput& esc,
                     const SafetyController& safety,
                     const CrsfUart& crsf,
                     const ImuSample& last_imu,
                     const AttitudeState& attitude,
                     float vbat_volts) {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (len_ > 0) {
        buf_[len_] = '\0';
        handle_line(buf_, fc_core, imu, esc, safety, crsf, last_imu, attitude, vbat_volts);
        len_ = 0;
      }
    } else if (len_ + 1 < sizeof(buf_)) {
      buf_[len_++] = c;
    }
  }
}

void SerialCli::handle_line(const char* line,
                            FlightControllerCore& fc_core,
                            ImuDriver& imu,
                            EscOutput& esc,
                            const SafetyController& safety,
                            const CrsfUart& crsf,
                            const ImuSample& last_imu,
                            const AttitudeState& attitude,
                            float vbat_volts) {
  if (safety.is_armed()) {
    Serial.println("[CLI] Commands disabled while ARMED. Disarm first.");
    return;
  }

  if (std::strcmp(line, "help") == 0) {
    Serial.println("Commands:");
    Serial.println("  status                    - Show arm state, IMU, Vbat, RC link");
    Serial.println("  imu                       - Print latest gyro/accel/attitude");
    Serial.println("  rc                        - Print CRSF channels and link stats");
    Serial.println("  cal                       - Re-calibrate gyro bias (keep quad still)");
    Serial.println("  pid                       - Show current PID gains");
    Serial.println("  set <r|p|y> <kp|ki|kd|ff> <val> - Update a PID gain");
    Serial.println("  motor_test <1-4> <pct>    - Spin 1 motor briefly (REMOVE PROPS FIRST!)");
    return;
  }

  if (std::strcmp(line, "status") == 0) {
    Serial.printf("State: %s (block=%s) | IMU: %s (%s) | Vbat: %.2fV | CRSF frames: %lu (err=%lu)\n",
                  arm_state_name(safety.state()),
                  safety.last_arm_block_reason(),
                  imu.name(),
                  last_imu.healthy ? "OK" : "FAIL",
                  vbat_volts,
                  static_cast<unsigned long>(crsf.parser().valid_rc_frames()),
                  static_cast<unsigned long>(crsf.parser().crc_errors()));
    return;
  }

  if (std::strcmp(line, "imu") == 0) {
    Serial.printf("Gyro(dps): [%.2f, %.2f, %.2f] | Accel(g): [%.3f, %.3f, %.3f] | Att(deg): R=%.1f P=%.1f Y=%.1f\n",
                  last_imu.gyro_dps.x, last_imu.gyro_dps.y, last_imu.gyro_dps.z,
                  last_imu.accel_g.x, last_imu.accel_g.y, last_imu.accel_g.z,
                  attitude.roll_deg, attitude.pitch_deg, attitude.yaw_deg);
    return;
  }

  if (std::strcmp(line, "rc") == 0) {
    const auto& ch = crsf.parser().channels_raw();
    const auto& ls = crsf.parser().link_stats();
    Serial.printf("CH1-6: %u %u %u %u %u %u | LQ=%u RSSI=-%udBm\n",
                  ch[0], ch[1], ch[2], ch[3], ch[4], ch[5],
                  ls.uplink_lq, ls.uplink_rssi_1);
    return;
  }

  if (std::strcmp(line, "cal") == 0) {
    Serial.println("Calibrating gyro... keep still.");
    const bool ok = imu.calibrate_gyro(500);
    Serial.println(ok ? "Calibration OK." : "Calibration FAILED.");
    return;
  }

  if (std::strcmp(line, "pid") == 0) {
    const auto& c = fc_core.config();
    Serial.printf("Roll : P=%.6f I=%.6f D=%.6f FF=%.6f\n", c.roll.kp, c.roll.ki, c.roll.kd, c.roll.ff);
    Serial.printf("Pitch: P=%.6f I=%.6f D=%.6f FF=%.6f\n", c.pitch.kp, c.pitch.ki, c.pitch.kd, c.pitch.ff);
    Serial.printf("Yaw  : P=%.6f I=%.6f D=%.6f FF=%.6f\n", c.yaw.kp, c.yaw.ki, c.yaw.kd, c.yaw.ff);
    return;
  }

  char axis = 0;
  char term[8] = {};
  float val = 0.0f;
  if (std::sscanf(line, "set %c %7s %f", &axis, term, &val) == 3) {
    FlightConfig cfg = fc_core.config();
    PidGains* target = nullptr;
    if (axis == 'r') target = &cfg.roll;
    else if (axis == 'p') target = &cfg.pitch;
    else if (axis == 'y') target = &cfg.yaw;

    if (!target || val < 0.0f) {
      Serial.println("Invalid axis or negative value.");
      return;
    }
    if (std::strcmp(term, "kp") == 0) target->kp = val;
    else if (std::strcmp(term, "ki") == 0) target->ki = val;
    else if (std::strcmp(term, "kd") == 0) target->kd = val;
    else if (std::strcmp(term, "ff") == 0) target->ff = val;
    else {
      Serial.println("Unknown term (use kp, ki, kd, ff).");
      return;
    }
    fc_core.configure(cfg);
    Serial.println("Updated PID gain.");
    return;
  }

  int motor_num = 0;
  float pct = 0.0f;
  if (std::sscanf(line, "motor_test %d %f", &motor_num, &pct) == 2) {
    if (motor_num < 1 || motor_num > 4 || pct < 0.0f || pct > 25.0f) {
      Serial.println("Usage: motor_test <1-4> <0-25%> (capped at 25% for bench safety)");
      return;
    }
    Serial.printf("Spinning M%d at %.1f%% for 1s (PROPS MUST BE OFF)...\n", motor_num, pct);
    esc.write_single(motor_num - 1, pct / 100.0f);
    delay(1000);
    esc.write_disarmed();
    Serial.println("Motor test done.");
    return;
  }

  Serial.println("Unknown command. Type 'help'.");
}

}  // namespace fc::hw
