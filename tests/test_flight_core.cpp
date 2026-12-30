#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

#include "helper_3dmath.h"
#include "Madgwick.h"
#include "Mahony.h"
#include "Control/Pid.h"
#include "Connect/Msp.hpp"
#include "Connect/MspParser.hpp"

using Espfc::Connect::MSP_BUF_OUT_SIZE;
using Espfc::Connect::MSP_BUF_SIZE;
using Espfc::Connect::MSP_STATE_IDLE;
using Espfc::Connect::MSP_STATE_RECEIVED;
using Espfc::Connect::MSP_TYPE_CMD;
using Espfc::Connect::MSP_TYPE_REPLY;
using Espfc::Connect::MSP_V1;
using Espfc::Connect::MSP_V2;
using Espfc::Connect::MspMessage;
using Espfc::Connect::MspParser;
using Espfc::Connect::MspResponse;
using Espfc::Control::Pid;

namespace {

constexpr float kEps = 1e-4f;

bool approx(float a, float b, float eps = kEps)
{
  return std::fabs(a - b) <= eps;
}

void test_inv_sqrt()
{
  assert(approx(invSqrt(4.0f), 0.5f));
  assert(approx(invSqrt(1.0f), 1.0f));
  assert(approx(invSqrt(0.25f), 2.0f));
  assert(invSqrt(0.0f) == 0.0f);
  assert(invSqrt(-4.0f) == 0.0f);
  assert(invSqrt(std::numeric_limits<float>::quiet_NaN()) == 0.0f);
  assert(invSqrt(std::numeric_limits<float>::infinity()) == 0.0f);
}

void test_madgwick_ahrs()
{
  Madgwick filter;
  filter.begin(500.0f);

  // Normal 6-DOF gravity-aligned steps remain finite and normalized.
  for (int i = 0; i < 100; ++i)
  {
    filter.update(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
  }
  Quaternion q = filter.getQuaternion();
  float norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  assert(approx(norm, 1.0f, 1e-3f));

  VectorFloat euler = filter.getEuler();
  assert(std::isfinite(euler.x) && std::isfinite(euler.y) && std::isfinite(euler.z));

  // NaN / Inf IMU samples must be rejected without poisoning quaternion state.
  const float nan_v = std::numeric_limits<float>::quiet_NaN();
  const float inf_v = std::numeric_limits<float>::infinity();
  filter.update(nan_v, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
  filter.update(0.0f, 0.0f, 0.0f, inf_v, 0.0f, 1.0f, 0.3f, 0.1f, -0.4f);
  Quaternion q_after = filter.getQuaternion();
  assert(std::isfinite(q_after.w) && std::isfinite(q_after.x) &&
         std::isfinite(q_after.y) && std::isfinite(q_after.z));

  // Pitch near +/-90 deg must never yield NaN from asinf() domain overshoot.
  Madgwick pitch_test;
  pitch_test.begin(200.0f);
  for (int i = 0; i < 400; ++i)
  {
    pitch_test.update(0.0f, 1.5707963f, 0.0f, -1.0f, 0.0f, 0.0f);
    VectorFloat e = pitch_test.getEuler();
    assert(std::isfinite(e.x) && std::isfinite(e.y) && std::isfinite(e.z));
  }
}

void test_mahony_ahrs()
{
  Mahony filter;
  filter.begin(500.0f);

  for (int i = 0; i < 100; ++i)
  {
    filter.update(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.4f, 0.0f, 0.2f);
  }
  Quaternion q = filter.getQuaternion();
  float norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  assert(approx(norm, 1.0f, 1e-3f));

  // Reject non-finite inputs cleanly.
  const float nan_v = std::numeric_limits<float>::quiet_NaN();
  filter.update(0.0f, nan_v, 0.0f, 0.0f, 0.0f, 1.0f);
  filter.update(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, nan_v, 0.0f, 0.0f);
  Quaternion q_after = filter.getQuaternion();
  assert(std::isfinite(q_after.w) && std::isfinite(q_after.x) &&
         std::isfinite(q_after.y) && std::isfinite(q_after.z));

  // Pitch near +/-90 deg stays finite.
  for (int i = 0; i < 300; ++i)
  {
    filter.update(0.0f, 1.5707963f, 0.0f, -1.0f, 0.0f, 0.0f);
    VectorFloat e = filter.getEuler();
    assert(std::isfinite(e.x) && std::isfinite(e.y) && std::isfinite(e.z));
  }
}

void test_pid_safety_and_recovery()
{
  Pid pid;
  pid.rate = 0.0f;
  pid.begin();
  assert(pid.dt == 0.0f);

  pid.rate = -100.0f;
  pid.begin();
  assert(pid.dt == 0.0f);

  pid.rate = 500.0f;
  pid.Kp = 0.5f;
  pid.Ki = 0.2f;
  pid.Kd = 0.01f;
  pid.Kf = 0.05f;
  pid.begin();
  assert(approx(pid.dt, 0.002f));

  // Enable PT1 filters so filter-state poisoning would latch if unguarded.
  Espfc::FilterConfig fc(Espfc::FILTER_PT1, 80);
  pid.ptermFilter.begin(fc, 500);
  pid.dtermFilter.begin(fc, 500);
  pid.ftermFilter.begin(fc, 500);

  float out1 = pid.update(1.0f, 0.2f);
  assert(std::isfinite(out1) && out1 > 0.0f);

  // Inject NaN and Inf sensor readings.
  float out_nan = pid.update(1.0f, std::numeric_limits<float>::quiet_NaN());
  assert(out_nan == 0.0f);
  float out_inf = pid.update(std::numeric_limits<float>::infinity(), 0.2f);
  assert(out_inf == 0.0f);

  // Very next valid tick must recover cleanly (filters and prevMeasurement unpoisoned).
  float out_recovered = pid.update(1.0f, 0.2f);
  assert(std::isfinite(out_recovered) && out_recovered > 0.0f);
}

void test_msp_v1_v2_and_bounds()
{
  MspParser parser;

  // 1. MSP V1 frame with high-bit checksum (>= 0x80) to verify signed-char fix.
  // Payload len = 2, cmd = 0xC8 (200), payload = {0x01, 0x02} -> xor = 2^200^1^2 = 201 (0xC9 >= 0x80).
  const uint8_t v1_frame[] = {'$', 'M', '<', 2, 0xC8, 0x01, 0x02, static_cast<uint8_t>(2 ^ 0xC8 ^ 0x01 ^ 0x02)};
  MspMessage msg;
  for (uint8_t b : v1_frame)
  {
    parser.parse(static_cast<char>(b), msg);
  }
  assert(msg.isReady());
  assert(msg.version == MSP_V1);
  assert(msg.isCmd());
  assert(msg.cmd == 0xC8);
  assert(msg.received == 2);
  assert(msg.readU8() == 0x01);
  assert(msg.readU8() == 0x02);
  // Out-of-bounds read must safely return 0 instead of reading past received.
  assert(msg.readU8() == 0);
  assert(msg.readU16() == 0);
  assert(msg.readU32() == 0);

  // 2. Repeated '$' resync before a valid V1 frame.
  MspMessage resync_msg;
  parser.parse('$', resync_msg);
  for (uint8_t b : v1_frame)
  {
    parser.parse(static_cast<char>(b), resync_msg);
  }
  assert(resync_msg.isReady());
  assert(resync_msg.cmd == 0xC8);

  // 3. MSP V2 serialize -> parse round-trip with high-bit uint32 payload.
  MspResponse resp;
  resp.version = MSP_V2;
  resp.cmd = 0x1002;
  resp.result = 1;
  resp.writeU32(0xDEADBEEFu);

  uint8_t wire[64] = {};
  size_t wire_len = resp.serialize(wire, sizeof(wire));
  assert(wire_len == 9 + 4);

  MspMessage v2_msg;
  for (size_t i = 0; i < wire_len; ++i)
  {
    parser.parse(static_cast<char>(wire[i]), v2_msg);
  }
  assert(v2_msg.isReady());
  assert(v2_msg.version == MSP_V2);
  assert(v2_msg.dir == MSP_TYPE_REPLY);
  assert(v2_msg.cmd == 0x1002);
  assert(v2_msg.readU32() == 0xDEADBEEFu);

  // 4. Buffer overflow clamping on MspMessage::append and MspResponse::writeU8/writeData/writeString.
  MspMessage big_msg;
  std::vector<uint8_t> chunk(MSP_BUF_SIZE + 50, 0xAA);
  uint16_t total = big_msg.append(chunk.data(), chunk.size());
  assert(total == MSP_BUF_SIZE);
  assert(big_msg.append(nullptr, 10) == MSP_BUF_SIZE);

  MspResponse big_resp;
  std::vector<char> big_data(MSP_BUF_OUT_SIZE + 50, 'X');
  big_resp.writeData(big_data.data(), static_cast<int>(big_data.size()));
  assert(big_resp.len == MSP_BUF_OUT_SIZE);
  big_resp.writeU8(0xFF);
  big_resp.writeString("overflow");
  big_resp.writeString(static_cast<const char*>(nullptr));
  assert(big_resp.len == MSP_BUF_OUT_SIZE);
  assert(big_resp.serialize(nullptr, 100) == 0);
}

} // namespace

int main()
{
  test_inv_sqrt();
  test_madgwick_ahrs();
  test_mahony_ahrs();
  test_pid_safety_and_recovery();
  test_msp_v1_v2_and_bounds();
  std::printf("[PASS] All 5 ESP32 flight controller core C++ unit test suites passed.\n");
  return 0;
}
