/*
 * Host C++17 unit tests for GPS UBX/NMEA parsers, CRSF MSP/CRC bounds,
 * and Kalman filter numerical safety.
 *
 * Build & run with sanitizers:
 *   g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *       -DUNIT_TEST -Itests/stubs_parsers -Ilib/Gps/src -Ilib/Espfc/src -Ilib/AHRS/src \
 *       tests/test_gps_crsf_and_kalman.cpp \
 *       lib/Espfc/src/Rc/Crsf.cpp \
 *       lib/Espfc/src/Connect/Msp.cpp \
 *       lib/Espfc/src/Utils/Crc.cpp \
 *       lib/AHRS/src/Kalman.cpp \
 *       -lm -o /tmp/test_gps_crsf_and_kalman && /tmp/test_gps_crsf_and_kalman
 */

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

#include "GpsParser.hpp"
#include "Rc/Crsf.h"
#include "Connect/Msp.hpp"
#include "Kalman.h"

using namespace Gps;
using namespace Espfc::Rc;
using namespace Espfc::Connect;

static void feedUbxPacket(UbxParser& parser, UbxMessage& msg, uint16_t msgId, const uint8_t* payload, uint16_t len)
{
  uint8_t hdr[6] = {
    UBX_SYNC0,
    UBX_SYNC1,
    static_cast<uint8_t>(msgId & 0xFF),
    static_cast<uint8_t>((msgId >> 8) & 0xFF),
    static_cast<uint8_t>(len & 0xFF),
    static_cast<uint8_t>((len >> 8) & 0xFF),
  };
  uint16_t crc = 0;
  for (int i = 2; i < 6; ++i) crc = ubxChecksum(crc, hdr[i]);
  for (uint16_t i = 0; i < len; ++i) crc = ubxChecksum(crc, payload[i]);

  for (uint8_t b : hdr) parser.parse(b, msg);
  for (uint16_t i = 0; i < len; ++i) parser.parse(payload[i], msg);
  parser.parse(static_cast<uint8_t>(crc & 0xFF), msg);
  parser.parse(static_cast<uint8_t>((crc >> 8) & 0xFF), msg);
}

static void testUbxParserBackToBackAndResync()
{
  UbxParser parser;
  UbxMessage msg;

  // Packet 1 (4 bytes)
  const uint8_t p1[4] = {0x11, 0x22, 0x33, 0x44};
  feedUbxPacket(parser, msg, UBX_NAV_PVT, p1, 4);
  assert(msg.isReady());
  assert(msg.length == 4);
  assert(msg.written == 4);
  assert(msg.payload[0] == 0x11 && msg.payload[3] == 0x44);

  // Packet 2 (2 bytes) with a preceding duplicate UBX_SYNC0 byte:
  // Before fix, m.written remained 4 so packet 2 got permanently stuck!
  parser.parse(UBX_SYNC0, msg);
  const uint8_t p2[2] = {0xAA, 0xBB};
  feedUbxPacket(parser, msg, UBX_ACK_ACK, p2, 2);
  assert(msg.isReady());
  assert(msg.msgId == UBX_ACK_ACK);
  assert(msg.length == 2);
  assert(msg.written == 2);
  assert(msg.payload[0] == 0xAA && msg.payload[1] == 0xBB);
}

static void testNmeaParserResetsBetweenSentencesAndRecoversEnd()
{
  NmeaParser parser;
  NmeaMessage msg;

  const std::string s1 = "$GPGGA,123456\r\n";
  for (char c : s1) parser.parse(static_cast<uint8_t>(c), msg);
  assert(msg.isReady());
  assert(std::string(msg.payload) == "GPGGA,123456");

  // Second sentence must reset m.length instead of concatenating onto s1
  const std::string s2 = "$GPRMC,999\r\n";
  for (char c : s2) parser.parse(static_cast<uint8_t>(c), msg);
  assert(msg.isReady());
  assert(std::string(msg.payload) == "GPRMC,999");

  // Malformed '\r' followed by non-'\n' recovers cleanly instead of sticking in NMEA_STATE_END
  const std::string s3 = "$BAD\rX$OK,1\r\n";
  for (char c : s3) parser.parse(static_cast<uint8_t>(c), msg);
  assert(msg.isReady());
  assert(std::string(msg.payload) == "OK,1");
}

static void testCrsfDecodeMspAndCrcBounds()
{
  CrsfMessage frame{};
  MspMessage msp{};
  uint8_t origin = 0;

  // Short malformed frame (size < 5) must be rejected without underflow/OOB read
  frame.size = 3;
  assert(Crsf::decodeMsp(frame, msp, origin) == 0);

  // Oversized frame.size (> CRSF_PAYLOAD_SIZE_MAX + 2) must not OOB-read in decodeMsp or crc()
  frame.size = 255;
  frame.type = CRSF_FRAMETYPE_MSP_REQ;
  assert(Crsf::decodeMsp(frame, msp, origin) == 0);
  uint8_t safe_crc = Crsf::crc(frame);
  (void)safe_crc;

  // Short frame.size < 2 in crc() must not underflow
  frame.size = 1;
  (void)Crsf::crc(frame);

  // Null/invalid pointers in encodeMspData must return safely
  assert(Crsf::encodeMspData(frame, 0xEA, 1, 0, true, nullptr, nullptr) == nullptr);
}

static void testKalmanNanAndZeroDenominatorSafety()
{
  Kalman k;
  k.setAngle(10.0f);
  // Zero R_measure must be ignored (preventing 0/0 division when P[0][0] == 0)
  k.setRmeasure(0.0f);
  assert(k.getRmeasure() > 0.0f);

  float a1 = k.getAngle(12.0f, 5.0f, 0.01f);
  assert(std::isfinite(a1));

  // NaN, Inf, or negative dt must not poison Kalman state
  const float nan_v = std::numeric_limits<float>::quiet_NaN();
  const float inf_v = std::numeric_limits<float>::infinity();
  assert(std::isfinite(k.getAngle(nan_v, 1.0f, 0.01f)));
  assert(std::isfinite(k.getAngle(12.0f, inf_v, 0.01f)));
  assert(std::isfinite(k.getAngle(12.0f, 1.0f, -0.5f)));

  // Subsequent valid update remains finite
  float a2 = k.getAngle(12.5f, 2.0f, 0.01f);
  assert(std::isfinite(a2));
}

int main()
{
  testUbxParserBackToBackAndResync();
  testNmeaParserResetsBetweenSentencesAndRecoversEnd();
  testCrsfDecodeMspAndCrcBounds();
  testKalmanNanAndZeroDenominatorSafety();
  std::printf("ALL 4 GPS, CRSF & KALMAN TESTS PASSED\n");
  return 0;
}
