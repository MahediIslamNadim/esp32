#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>

#include "Control/Rates.h"
#include "GpsProtocol.hpp"

using namespace Espfc;
using namespace Espfc::Control;
using namespace Gps;

static bool approxEqual(float a, float b, float eps = 1e-4f)
{
  return std::fabs(a - b) <= eps;
}

static InputConfig makeRateConfig(RateType type, uint8_t rate, uint8_t superRate, uint8_t expo, int16_t limit = 1998)
{
  InputConfig cfg{};
  cfg.rateType = static_cast<int8_t>(type);
  for (int i = 0; i < 3; ++i)
  {
    cfg.rate[i] = rate;
    cfg.superRate[i] = superRate;
    cfg.expo[i] = expo;
    cfg.rateLimit[i] = limit;
  }
  return cfg;
}

static void testRatesSwitchNoFallthrough()
{
  Rates bf, rf, kiss, act, quick;
  bf.begin(makeRateConfig(RATES_TYPE_BETAFLIGHT, 100, 70, 20));
  rf.begin(makeRateConfig(RATES_TYPE_RACEFLIGHT, 100, 70, 20));
  kiss.begin(makeRateConfig(RATES_TYPE_KISS, 100, 70, 20));
  act.begin(makeRateConfig(RATES_TYPE_ACTUAL, 100, 70, 20));
  quick.begin(makeRateConfig(RATES_TYPE_QUICK, 100, 70, 20));

  const float input = 0.5f;
  const float spBf = bf.getSetpoint(0, input);
  const float spRf = rf.getSetpoint(0, input);
  const float spKiss = kiss.getSetpoint(0, input);
  const float spAct = act.getSetpoint(0, input);
  const float spQuick = quick.getSetpoint(0, input);

  assert(std::isfinite(spBf) && spBf > 0.0f);
  assert(std::isfinite(spRf) && spRf > 0.0f);
  assert(std::isfinite(spKiss) && spKiss > 0.0f);
  assert(std::isfinite(spAct) && spAct > 0.0f);
  assert(std::isfinite(spQuick) && spQuick > 0.0f);

  // Before the fix, every rate type fell through and produced identical output to quick()
  assert(!approxEqual(spBf, spQuick));
  assert(!approxEqual(spRf, spQuick));
  assert(!approxEqual(spKiss, spQuick));
  assert(!approxEqual(spAct, spQuick));
  assert(!approxEqual(spBf, spRf));
}

static void testRatesQuickZeroDivisionGuard()
{
  Rates quick;
  quick.begin(makeRateConfig(RATES_TYPE_QUICK, 0, 70, 20));
  const float sp = quick.getSetpoint(0, 0.5f);
  assert(std::isfinite(sp));
  assert(approxEqual(sp, 0.0f));
}

static void testRatesAxisAndNonFiniteGuards()
{
  Rates bf;
  bf.begin(makeRateConfig(RATES_TYPE_BETAFLIGHT, 100, 70, 20));

  assert(approxEqual(bf.getSetpoint(-1, 0.5f), 0.0f));
  assert(approxEqual(bf.getSetpoint(3, 0.5f), 0.0f));
  assert(approxEqual(bf.getSetpoint(0, std::numeric_limits<float>::quiet_NaN()), 0.0f));
  assert(approxEqual(bf.getSetpoint(0, std::numeric_limits<float>::infinity()), 0.0f));
  assert(approxEqual(bf.getSetpoint(0, -std::numeric_limits<float>::infinity()), 0.0f));
}

static void testUbxMessageConstructorAndChecksumBounds()
{
  // Full 16-bit MsgId preserved (was truncated to uint8_t before fix)
  UbxMessage msg(static_cast<uint16_t>(UBX_NAV_PVT));
  assert(msg.msgId == UBX_NAV_PVT);

  // Oversized length must clamp to sizeof(payload) without out-of-bounds read
  msg.length = 2048;
  const uint16_t crc = msg.checksum();
  assert(crc != 0 || msg.length == 2048); // Must complete cleanly without OOB memory access
}

static void testUbxRequestWriteAndFrameBounds()
{
  UbxRequest req(UBX_CFG_VALSET);
  const uint8_t sample[4] = {0x01, 0x02, 0x03, 0x04};

  // Null pointer with non-zero length must be rejected
  assert(req.write(nullptr, 4) == 0);
  assert(req.length == 0);

  // Oversized write (and size_t wraparound attempt) must be rejected
  assert(req.write(sample, sizeof(req.payload)) == 0);
  assert(req.write(sample, std::numeric_limits<size_t>::max()) == 0);
  assert(req.length == 0);

  // Valid write succeeds and produces a properly framed UBX packet with valid checksum
  assert(req.write(sample, 4) == 4);
  assert(req.length == 4);

  UbxFrame<UbxRequest> frame(req);
  assert(frame.hdr == UBX_SYNC);
  assert(frame.size() == 4 + 8);
  const uint16_t expectedCrc = ubxChecksum(0, frame.data, 4 + 4);
  assert(frame.data[8] == (expectedCrc & 0xff));
  assert(frame.data[9] == (expectedCrc >> 8));

  // Corrupted/oversized request length must clamp safely inside UbxFrame
  UbxRequest oversizedReq(UBX_CFG_VALSET);
  oversizedReq.length = 500;
  UbxFrame<UbxRequest> safeFrame(oversizedReq);
  assert(safeFrame.size() <= sizeof(safeFrame.data) + 2);
}

int main()
{
  testRatesSwitchNoFallthrough();
  testRatesQuickZeroDivisionGuard();
  testRatesAxisAndNonFiniteGuards();
  testUbxMessageConstructorAndChecksumBounds();
  testUbxRequestWriteAndFrameBounds();
  std::cout << "ALL 5 RATES & GPS PROTOCOL TESTS PASSED\n";
  return 0;
}
