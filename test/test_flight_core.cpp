#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "autotune.hpp"
#include "blackbox.hpp"
#include "crsf.hpp"
#include "dshot.hpp"
#include "dynamic_notch.hpp"
#include "fault_tolerant.hpp"
#include "filters.hpp"
#include "mixer.hpp"
#include "pid.hpp"
#include "safety.hpp"
#include "trajectory.hpp"
#include "types.hpp"

using namespace fc;

namespace {

int g_failures = 0;

void check_true(bool cond, const char* expr, int line) {
  if (!cond) {
    std::printf("FAIL line %d: %s\n", line, expr);
    ++g_failures;
  }
}

void check_near(float actual, float expected, float tol, const char* expr, int line) {
  if (std::fabs(actual - expected) > tol) {
    std::printf("FAIL line %d: %s (got %.6f, expected %.6f, tol %.6f)\n",
                line, expr, actual, expected, tol);
    ++g_failures;
  }
}

#define CHECK_TRUE(c) check_true((c), #c, __LINE__)
#define CHECK_NEAR(a, e, t) check_near((a), (e), (t), #a " ~= " #e, __LINE__)

std::vector<uint8_t> build_crsf_rc_frame(const std::array<uint16_t, 16>& ch) {
  std::vector<uint8_t> frame;
  frame.push_back(CrsfParser::kSyncByte);
  frame.push_back(24);  // type (1) + payload (22) + crc (1)
  frame.push_back(CrsfParser::kFrameRcChannels);

  uint8_t payload[22] = {};
  uint32_t bit_buf = 0;
  int bit_count = 0;
  size_t byte_idx = 0;
  for (size_t i = 0; i < 16; ++i) {
    bit_buf |= static_cast<uint32_t>(ch[i] & 0x07FFu) << bit_count;
    bit_count += 11;
    while (bit_count >= 8) {
      payload[byte_idx++] = static_cast<uint8_t>(bit_buf & 0xFFu);
      bit_buf >>= 8;
      bit_count -= 8;
    }
  }
  for (uint8_t b : payload) {
    frame.push_back(b);
  }
  const uint8_t crc = CrsfParser::crc8_dvb_s2(&frame[2], 23);
  frame.push_back(crc);
  return frame;
}

void test_filters_and_attitude() {
  BiquadLowPass lpf;
  lpf.configure(50.0f, 1000.0f);
  lpf.reset(0.0f);

  float dc_out = 0.0f;
  for (int i = 0; i < 300; ++i) {
    dc_out = lpf.apply(10.0f);
  }
  CHECK_NEAR(dc_out, 10.0f, 0.01f);

  // 400 Hz high-frequency noise should be heavily attenuated by 50 Hz biquad
  lpf.reset(0.0f);
  float max_amp = 0.0f;
  for (int i = 0; i < 500; ++i) {
    const float sig = std::sin(2.0f * 3.14159265f * 400.0f * (static_cast<float>(i) / 1000.0f));
    const float y = lpf.apply(sig);
    if (i > 100) {
      max_amp = std::fmax(max_amp, std::fabs(y));
    }
  }
  CHECK_TRUE(max_amp < 0.05f);

  // Notch filter at 220 Hz must strongly reject 220 Hz frame resonance while passing DC
  BiquadNotch notch;
  notch.configure(220.0f, 2.5f, 1000.0f);
  notch.reset(0.0f);
  float notch_220_amp = 0.0f;
  for (int i = 0; i < 600; ++i) {
    const float sig = std::sin(2.0f * 3.14159265f * 220.0f * (static_cast<float>(i) / 1000.0f));
    const float y = notch.apply(sig);
    if (i > 200) {
      notch_220_amp = std::fmax(notch_220_amp, std::fabs(y));
    }
  }
  CHECK_TRUE(notch_220_amp < 0.06f);

  // Attitude estimator: flat quad measures accel = (0, 0, -1g) in FRD
  AttitudeEstimator est(0.95f);
  for (int i = 0; i < 200; ++i) {
    est.update({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, 0.001f);
  }
  CHECK_NEAR(est.state().roll_deg, 0.0f, 0.2f);
  CHECK_NEAR(est.state().pitch_deg, 0.0f, 0.2f);

  // Tilted +30 deg roll right: gy = -sin(30) = -0.5g, gz = -cos(30) = -0.866g
  for (int i = 0; i < 300; ++i) {
    est.update({0.0f, 0.0f, 0.0f}, {0.0f, -0.5f, -0.8660254f}, 0.001f);
  }
  CHECK_NEAR(est.state().roll_deg, 30.0f, 0.5f);

  // 3g shock spike must be ignored by accelerometer gate
  const float before_roll = est.state().roll_deg;
  est.update({0.0f, 0.0f, 0.0f}, {3.0f, 0.0f, 0.0f}, 0.001f);
  CHECK_NEAR(est.state().roll_deg, before_roll, 0.01f);
}

void test_pid_and_controller() {
  PidAxis pid;
  PidGains g{0.002f, 0.004f, 0.0001f, 0.0002f, 80.0f, 0.25f};
  pid.configure(g, 1000.0f);

  // First step with setpoint jump should NOT produce huge derivative kick because D is on measurement
  const float out0 = pid.update(100.0f, 0.0f, 0.001f, false);
  CHECK_NEAR(pid.last_d(), 0.0f, 1e-5f);
  CHECK_TRUE(out0 > 0.0f);

  // Integral windup must clamp at i_limit
  for (int i = 0; i < 5000; ++i) {
    pid.update(500.0f, 0.0f, 0.001f, true);
  }
  CHECK_NEAR(pid.last_i(), 0.25f, 1e-4f);

  // Disabling integral (ground idle) clears I-term
  pid.update(500.0f, 0.0f, 0.001f, false);
  CHECK_NEAR(pid.last_i(), 0.0f, 1e-6f);

  // Angle mode: level stick with +15 deg roll error must command negative roll torque to level back
  FlightConfig cfg;
  FlightControllerCore fc_core(cfg);
  RcSetpoints rc{};
  rc.throttle = 0.4f;
  rc.angle_mode = true;
  AttitudeState att{15.0f, 0.0f, 0.0f};
  const AxisCommands cmd = fc_core.step(rc, {0.0f, 0.0f, 0.0f}, att, 0.001f, true);
  CHECK_TRUE(cmd.roll < 0.0f);
}

void test_mixer_quad_x() {
  // Disarmed -> zero output
  const MotorOutputs disarmed = mix_quad_x(0.8f, {0.2f, 0.1f, -0.1f}, false, 0.055f);
  for (float m : disarmed.m) {
    CHECK_NEAR(m, 0.0f, 1e-6f);
  }

  // +Roll command -> left motors (M3, M4) > right motors (M1, M2)
  const MotorOutputs roll_pos = mix_quad_x(0.5f, {0.1f, 0.0f, 0.0f}, true, 0.055f);
  CHECK_TRUE(roll_pos.m[2] > roll_pos.m[0]);
  CHECK_TRUE(roll_pos.m[3] > roll_pos.m[1]);

  // +Pitch command -> front motors (M2, M4) > rear motors (M1, M3)
  const MotorOutputs pitch_pos = mix_quad_x(0.5f, {0.0f, 0.1f, 0.0f}, true, 0.055f);
  CHECK_TRUE(pitch_pos.m[1] > pitch_pos.m[0]);
  CHECK_TRUE(pitch_pos.m[3] > pitch_pos.m[2]);

  // +Yaw command -> CCW motors (M1, M4) > CW motors (M2, M3)
  const MotorOutputs yaw_pos = mix_quad_x(0.5f, {0.0f, 0.0f, 0.1f}, true, 0.055f);
  CHECK_TRUE(yaw_pos.m[0] > yaw_pos.m[1]);
  CHECK_TRUE(yaw_pos.m[3] > yaw_pos.m[2]);

  // Airmode desaturation: at 100% throttle + roll command, right motors must still drop below 1.0
  const MotorOutputs sat = mix_quad_x(1.0f, {0.15f, 0.0f, 0.0f}, true, 0.055f);
  CHECK_NEAR(sat.m[2], 1.0f, 1e-5f);
  CHECK_NEAR(sat.m[3], 1.0f, 1e-5f);
  CHECK_TRUE(sat.m[0] < 0.8f);
  CHECK_TRUE(sat.m[1] < 0.8f);
}

void test_crsf_parser() {
  std::array<uint16_t, 16> expected{};
  expected.fill(992);
  expected[0] = 1401;  // ~ +0.5 roll
  expected[1] = 582;   // ~ -0.5 pitch
  expected[2] = 172;   // 0 throttle
  expected[3] = 1811;  // +1.0 yaw
  expected[4] = 1800;  // Arm HIGH
  expected[5] = 200;   // Angle LOW

  auto frame = build_crsf_rc_frame(expected);

  CrsfParser parser;
  // Feed random garbage bytes before valid frame to verify resync
  CHECK_TRUE(!parser.feed_byte(0x00));
  CHECK_TRUE(!parser.feed_byte(0x55));

  bool decoded = false;
  for (uint8_t b : frame) {
    if (parser.feed_byte(b)) {
      decoded = true;
    }
  }
  CHECK_TRUE(decoded);
  CHECK_TRUE(parser.valid_rc_frames() == 1);
  CHECK_TRUE(parser.crc_errors() == 0);

  for (size_t i = 0; i < 16; ++i) {
    CHECK_TRUE(parser.channels_raw()[i] == expected[i]);
  }

  const RcSetpoints sp = parser.to_setpoints(true);
  CHECK_NEAR(sp.roll, 0.5f, 0.01f);
  CHECK_NEAR(sp.pitch, -0.5f, 0.01f);
  CHECK_NEAR(sp.throttle, 0.0f, 0.001f);
  CHECK_NEAR(sp.yaw, 1.0f, 0.001f);
  CHECK_TRUE(sp.arm_switch);
  CHECK_TRUE(!sp.angle_mode);

  // Corrupt CRC and verify rejection
  frame.back() ^= 0xFF;
  decoded = false;
  for (uint8_t b : frame) {
    if (parser.feed_byte(b)) {
      decoded = true;
    }
  }
  CHECK_TRUE(!decoded);
  CHECK_TRUE(parser.crc_errors() == 1);
}

void test_safety_state_machine() {
  SafetyController safety(250000);  // 250 ms timeout

  RcSetpoints rc{};
  rc.link_ok = true;
  rc.failsafe = false;
  rc.throttle = 0.0f;
  rc.arm_switch = true;  // High at boot!

  // 1. Must block arming if switch was already high at boot
  CHECK_TRUE(safety.update(rc, true, 100000, 99000) == ArmState::DISARMED);
  CHECK_TRUE(std::strcmp(safety.last_arm_block_reason(), "switch_was_high") == 0);

  // 2. Lower switch -> ready to arm
  rc.arm_switch = false;
  CHECK_TRUE(safety.update(rc, true, 110000, 109000) == ArmState::DISARMED);

  // 3. Block arming if throttle > 5%
  rc.throttle = 0.2f;
  rc.arm_switch = true;
  CHECK_TRUE(safety.update(rc, true, 120000, 119000) == ArmState::DISARMED);
  CHECK_TRUE(std::strcmp(safety.last_arm_block_reason(), "throttle_not_zero") == 0);

  // 4. Reset switch, zero throttle, healthy IMU -> arm succeeds
  rc.arm_switch = false;
  rc.throttle = 0.0f;
  safety.update(rc, true, 130000, 129000);
  rc.arm_switch = true;
  CHECK_TRUE(safety.update(rc, true, 140000, 139000) == ArmState::ARMED);

  // 5. RC packet timeout (>250 ms) triggers FAILSAFE immediately
  CHECK_TRUE(safety.update(rc, true, 500000, 139000) == ArmState::FAILSAFE);

  // 6. Link returns with switch still high -> remains in FAILSAFE until switch lowered
  CHECK_TRUE(safety.update(rc, true, 510000, 509000) == ArmState::FAILSAFE);
  rc.arm_switch = false;
  CHECK_TRUE(safety.update(rc, true, 520000, 519000) == ArmState::DISARMED);
}

void test_dynamic_notch_tracking() {
  DynamicNotchFilter dyn;
  dyn.configure(1000.0f, 110.0f, 380.0f, 3.0f, 160.0f);
  dyn.reset(0.0f);

  // Inject a strong 285 Hz resonance tone + low-frequency 2 Hz maneuver
  float max_residual_285 = 0.0f;
  for (int i = 0; i < 1200; ++i) {
    const float t = static_cast<float>(i) / 1000.0f;
    const float tone = 30.0f * std::sin(2.0f * 3.14159265f * 285.0f * t);
    const float y = dyn.apply(tone);
    if (i > 700) {
      max_residual_285 = std::fmax(max_residual_285, std::fabs(y));
    }
  }
  CHECK_TRUE(std::fabs(dyn.center_hz() - 285.0f) < 6.0f);
  CHECK_TRUE(max_residual_285 < 4.5f);  // >16 dB attenuation of tracked resonance!

  // Now shift resonance down to 175 Hz and verify it retunes automatically
  float max_residual_175 = 0.0f;
  for (int i = 0; i < 1200; ++i) {
    const float t = static_cast<float>(i) / 1000.0f;
    const float tone = 30.0f * std::sin(2.0f * 3.14159265f * 175.0f * t);
    const float y = dyn.apply(tone);
    if (i > 700) {
      max_residual_175 = std::fmax(max_residual_175, std::fabs(y));
    }
  }
  CHECK_TRUE(std::fabs(dyn.center_hz() - 175.0f) < 6.0f);
  CHECK_TRUE(max_residual_175 < 4.5f);
}

void test_fault_tolerant_detection_and_mixer() {
  MotorFailureDetector det;
  det.reset();

  // Simulate losing M2 Front-Right (index 1: r=-1, p=+1, y=-1):
  // Frame rolls RIGHT (+x), pitches DOWN (-y), yaws RIGHT (+z) while PID fights (-r, +p, -y)
  FaultStatus st{};
  for (int i = 0; i < 300; ++i) {
    st = det.update(true, 0.45f, {240.0f, -240.0f, 180.0f}, -0.6f, +0.6f, -0.4f, 0.001f);
  }
  CHECK_TRUE(st.fault_active);
  CHECK_TRUE(st.failed_motor == 1);

  // FaultTolerantController must zero failed motor 1 and allocate lift primarily to diagonal pair (0, 3)
  FaultTolerantController ft;
  const MotorOutputs m = ft.step(0.45f, 0.0f, 0.0f, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 400.0f}, 1, 0.055f);
  CHECK_NEAR(m.m[1], 0.0f, 1e-6f);
  CHECK_TRUE(m.m[0] > 0.30f && m.m[3] > 0.30f);

  // Spin-safe AttitudeEstimator: tilted 15 deg roll while spinning 720 deg/s in yaw
  AttitudeEstimator est(0.998f);
  est.reset(15.0f, 0.0f, 0.0f);
  // Pure body-Z spin rotates gravity vector in body XY without changing tilt magnitude |g_xy|
  for (int i = 0; i < 500; ++i) {
    est.update({0.0f, 0.0f, 720.0f}, {0.0f, 0.0f, -2.5f}, 0.001f);  // accel gated out during high thrust
  }
  const Vec3& gb = est.gravity_body();
  const float tilt_cos = gb.z;
  const float expected_cos = std::cos(15.0f * 3.14159265f / 180.0f);
  CHECK_NEAR(tilt_cos, expected_cos, 0.02f);
}

void test_blackbox_codec() {
  BlackboxFrame in{};
  in.time_us = 1234567u;
  in.rc_throttle = 0.425f;
  in.rc_roll = -0.35f;
  in.rc_pitch = 0.25f;
  in.rc_yaw = -0.15f;
  in.gyro_raw_dps[0] = 123.4f;
  in.gyro_raw_dps[1] = -45.6f;
  in.gyro_raw_dps[2] = 310.2f;
  in.gyro_filt_dps[0] = 12.1f;
  in.gyro_filt_dps[1] = -8.4f;
  in.gyro_filt_dps[2] = 290.0f;
  in.att_deg[0] = 14.25f;
  in.att_deg[1] = -9.75f;
  in.att_deg[2] = 132.5f;
  in.motors[0] = 0.41f;
  in.motors[1] = 0.0f;
  in.motors[2] = 0.12f;
  in.motors[3] = 0.43f;
  in.vbat_volts = 15.62f;
  in.dyn_notch_hz = 248.4f;
  in.flags = kBbFlagArmed | kBbFlagAngleMode | kBbFlagFaultActive;
  in.failed_motor = 1;

  uint8_t buf[BlackboxFrame::kEncodedBytes];
  encode_blackbox_frame(in, buf);

  BlackboxFrame out{};
  CHECK_TRUE(decode_blackbox_frame(buf, out));
  CHECK_TRUE(out.time_us == in.time_us);
  CHECK_NEAR(out.rc_throttle, in.rc_throttle, 0.001f);
  CHECK_NEAR(out.rc_roll, in.rc_roll, 0.001f);
  CHECK_NEAR(out.gyro_raw_dps[0], in.gyro_raw_dps[0], 0.1f);
  CHECK_NEAR(out.att_deg[2], in.att_deg[2], 0.05f);
  CHECK_NEAR(out.vbat_volts, in.vbat_volts, 0.005f);
  CHECK_NEAR(out.dyn_notch_hz, in.dyn_notch_hz, 0.05f);
  CHECK_TRUE(out.flags == in.flags);
  CHECK_TRUE(out.failed_motor == 1);

  // Flip a bit -> CRC16 must reject
  buf[15] ^= 0x04;
  CHECK_TRUE(!decode_blackbox_frame(buf, out));
}

void test_min_snap_trajectory_and_se3() {
  MinSnapTrajectory traj;
  traj.add_waypoint({{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.0f, 0.0f});
  traj.add_waypoint({{6.0f, 1.5f, -2.5f}, {0.0f, 0.0f, 0.0f}, 2.5f, 0.3f});
  traj.add_waypoint({{14.0f, -1.0f, -2.0f}, {0.0f, 0.0f, 0.0f}, 5.0f, -0.2f});
  CHECK_TRUE(traj.build());

  const TrajectoryPoint p0 = traj.sample(0.0f);
  CHECK_NEAR(p0.pos_ned.x, 0.0f, 1e-4f);
  const TrajectoryPoint p_mid = traj.sample(2.5f);
  CHECK_NEAR(p_mid.pos_ned.x, 6.0f, 1e-3f);
  CHECK_NEAR(p_mid.pos_ned.z, -2.5f, 1e-3f);
  const TrajectoryPoint p_end = traj.sample(5.0f);
  CHECK_NEAR(p_end.pos_ned.x, 14.0f, 1e-3f);
  CHECK_TRUE(p_end.finished);

  // SE(3) guidance: target ahead (+X) must command nose-down (negative pitch) and climbing throttle
  Se3GuidanceController se3;
  TrajectoryPoint ref{};
  ref.pos_ned = {5.0f, 0.0f, -2.5f};
  const RcSetpoints rc = se3.compute_rc(ref, {0.0f, 0.0f, -1.0f}, {0.0f, 0.0f, 0.0f}, 0.0f, 16.0f, true);
  CHECK_TRUE(rc.pitch < -0.2f);
  CHECK_TRUE(rc.throttle > 0.35f);
}

void test_relay_pid_autotuner() {
  PidAutoTuner tuner;
  tuner.start(0.075f, 180.0f);
  CHECK_TRUE(tuner.state() == AutoTuneState::EXCITING_ROLL);

  // Drive simple 2nd-order roll/pitch plant through relay excitation
  float r_rate = 0.0f, r_ang = 0.0f;
  float p_rate = 0.0f, p_ang = 0.0f;
  for (int i = 0; i < 4000 && tuner.state() != AutoTuneState::COMPLETE; ++i) {
    float cmd_r = 0.0f, cmd_p = 0.0f;
    tuner.step({r_rate, p_rate, 0.0f}, {r_ang, p_ang, 0.0f}, 0.001f, cmd_r, cmd_p);
    r_rate += (cmd_r * 16000.0f - 2.0f * r_rate) * 0.001f;
    r_ang += r_rate * 0.001f;
    p_rate += (cmd_p * 14500.0f - 2.0f * p_rate) * 0.001f;
    p_ang += p_rate * 0.001f;
  }
  CHECK_TRUE(tuner.state() == AutoTuneState::COMPLETE);
  CHECK_TRUE(tuner.result().valid);
  CHECK_TRUE(tuner.result().tuned_roll.kp >= 0.0008f && tuner.result().tuned_roll.kp <= 0.0030f);
  CHECK_TRUE(tuner.result().tuned_pitch.kp >= 0.0008f && tuner.result().tuned_pitch.kp <= 0.0030f);
}

void test_dshot300_protocol() {
  // Disarmed packet must encode throttle=0 and pass CRC check
  const uint16_t disarm_pkt = DShotEncoder::encode_packet(DShotEncoder::throttle_to_value(0.8f, false), false, false);
  CHECK_TRUE((disarm_pkt >> 5) == 0);
  CHECK_TRUE(DShotEncoder::verify_packet(disarm_pkt, false));

  // Full throttle armed -> 2047, telemetry bit set, both standard & bidirectional inverted CRC
  const uint16_t max_val = DShotEncoder::throttle_to_value(1.0f, true);
  CHECK_TRUE(max_val == 2047);
  const uint16_t std_pkt = DShotEncoder::encode_packet(max_val, true, false);
  const uint16_t bidir_pkt = DShotEncoder::encode_packet(max_val, true, true);
  CHECK_TRUE(DShotEncoder::verify_packet(std_pkt, false));
  CHECK_TRUE(DShotEncoder::verify_packet(bidir_pkt, true));
  CHECK_TRUE((std_pkt & 0x0Fu) == ((~bidir_pkt) & 0x0Fu));
  // Single bit flip must fail verification
  CHECK_TRUE(!DShotEncoder::verify_packet(static_cast<uint16_t>(std_pkt ^ 0x0100u), false));
}

}  // namespace

int main() {
  test_filters_and_attitude();
  test_pid_and_controller();
  test_mixer_quad_x();
  test_crsf_parser();
  test_safety_state_machine();
  test_dynamic_notch_tracking();
  test_fault_tolerant_detection_and_mixer();
  test_blackbox_codec();
  test_min_snap_trajectory_and_se3();
  test_relay_pid_autotuner();
  test_dshot300_protocol();

  if (g_failures == 0) {
    std::printf("ALL FLIGHT CORE TESTS PASSED\n");
    return 0;
  }
  std::printf("TOTAL FAILURES: %d\n", g_failures);
  return 1;
}
