/*
 * Host C++17 ASan/UBSan unit tests for Espfc::Utils (Filter, Math, Sma, RingBuf).
 *
 * Build & run:
 *   g++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
 *       -DUNIT_TEST -Ilib/Espfc/src \
 *       tests/test_dsp_utils.cpp \
 *       lib/Espfc/src/Utils/Filter.cpp \
 *       -lm -o /tmp/test_dsp_utils && /tmp/test_dsp_utils
 */

#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>

#include "Utils/Filter.h"
#include "Utils/Math.hpp"
#include "Utils/RingBuf.h"
#include "Utils/Sma.ipp"

using namespace Espfc;
using namespace Espfc::Utils;

static int assertions = 0;

static void check(bool cond, const char* msg)
{
  if (!cond)
  {
    std::cerr << "FAIL: " << msg << "\n";
    std::exit(1);
  }
  assertions++;
}

static void testFilterBpfReconfigureAndGuards()
{
  // 1. BPF filter copy via reconfigure(const Filter&) must copy biquad coefficients
  Filter src;
  src.begin(FilterConfig(FILTER_BPF, 200, 150), 1000);
  Filter dst;
  dst.begin(FilterConfig(FILTER_NONE, 0, 0), 1000);
  dst.reconfigure(src);
  dst.reset();

  check(dst._conf.type == FILTER_BPF, "BPF type copied");
  check(std::fabs(dst._state.bq.b0 - src._state.bq.b0) < 1e-6f, "BPF b0 copied");
  check(std::fabs(dst._state.bq.b2 - src._state.bq.b2) < 1e-6f, "BPF b2 copied");
  check(std::fabs(dst._state.bq.a1 - src._state.bq.a1) < 1e-6f, "BPF a1 copied");
  check(std::fabs(dst._state.bq.a2 - src._state.bq.a2) < 1e-6f, "BPF a2 copied");
  check(std::fabs(dst.update(1.0f) - src.update(1.0f)) < 1e-6f, "BPF outputs match after reconfigure");

  // 2. Zero/negative rate sanitize turns filter off safely
  FilterConfig sanitized = FilterConfig(FILTER_PT1, 100, 0).sanitize(0);
  check(sanitized.type == FILTER_NONE && sanitized.freq == 0, "sanitize(0) disables filter");

  // 3. pt1Gain, Biquad::init, FirstOrder::init, getNotchQ/Approx reject zero/invalid inputs without NaN/Inf
  check(pt1Gain(0.0f, 100.0f) == 0.0f, "pt1Gain(0, freq) returns 0");
  check(pt1Gain(1000.0f, 0.0f) == 0.0f, "pt1Gain(rate, 0) returns 0");

  FilterStateBiquad bq{};
  bq.init(BIQUAD_FILTER_LPF, 0.0f, 100.0f, 0.707f);
  check(bq.b0 == 1.0f && bq.a1 == 0.0f && bq.a2 == 0.0f, "biquad zero rate falls back to passthrough");
  bq.init(BIQUAD_FILTER_NOTCH, 1000.0f, 100.0f, 0.0f);
  check(bq.b0 == 1.0f && bq.b1 == 0.0f, "biquad zero Q falls back to passthrough");

  FilterStateFirstOrder fo{};
  fo.init(0.0f, 100.0f);
  check(fo.b0 == 1.0f && fo.b1 == 0.0f && fo.a1 == 0.0f, "first-order zero rate falls back to passthrough");

  check(std::isfinite(src.getNotchQApprox(100.0f, 100.0f)), "getNotchQApprox(f==c) finite");
  check(std::isfinite(src.getNotchQApprox(100.0f, 0.0f)), "getNotchQApprox(c==0) finite");
  check(std::isfinite(src.getNotchQ(100.0f, 100.0f)), "getNotchQ(f==c) finite");
  check(std::isfinite(src.getNotchQ(100.0f, 0.0f)), "getNotchQ(c==0) finite");

  src.setWeight(std::numeric_limits<float>::quiet_NaN());
  check(src._output_weight == 1.0f && src._input_weight == 0.0f, "NaN weight defaults safely to 1.0");
}

static void testMathSafetyHelpers()
{
  check(mapi(50, 10, 10, 100, 200) == 100, "mapi equal input bounds returns out_min");
  check(map(50.f, 10.f, 10.f, 100.f, 200.f) == 100.f, "map equal input bounds returns out_min");
  check(alignToClock(80000000u, 0u) == 0, "alignToClock maxFreq==0 returns 0");
  check(alignAddressToWrite(128u, 16u, 0u) == 128u, "alignAddressToWrite alignment==0 returns addr");

  check(toAltitude(0.f) == 0.f, "toAltitude zero pressure returns 0");
  check(toAltitude(-10.f) == 0.f, "toAltitude negative pressure returns 0");
  check(toAltitude(101325.f, 0.f) == 0.f, "toAltitude zero sea level returns 0");
  check(std::fabs(toAltitude(101325.f, 101325.f)) < 1e-3f, "toAltitude at sea level is ~0m");

  // peakDetect null and begin_bin==0 guards (must not underflow or crash)
  float samples[6] = {0.f, 1.f, 5.f, 1.f, 0.f, 0.f};
  Peak peaks[2]{};
  peakDetect(nullptr, 1, 4, 10.f, peaks, 2);
  peakDetect(samples, 0, 4, 10.f, peaks, 2);
  check(peaks[0].value == 0.f, "peakDetect rejects begin_bin==0 safely");

  peakDetect(samples, 1, 4, 10.f, peaks, 2);
  check(std::fabs(peaks[0].freq - 20.f) < 1e-4f && peaks[0].value == 5.f, "peakDetect finds valid peak");

  peakSort(nullptr, 2);
  peakSort(peaks, 2);
  check(peaks[0].freq == 20.f && peaks[1].freq == 0.f, "peakSort keeps nonzero peaks before zeros");
}

static void testSmaInitializationAndResize()
{
  Sma<float, 4> sma;
  // Fresh Sma must be zero-initialized (no uninitialized memory UB)
  float r1 = sma.update(4.0f);
  check(std::fabs(r1 - 1.0f) < 1e-5f, "fresh Sma averages cleanly from zero state");
  float r2 = sma.update(4.0f);
  check(std::fabs(r2 - 2.0f) < 1e-5f, "second Sma sample yields 2.0");

  // begin(0) must not divide by zero
  sma.begin(0);
  float r0 = sma.update(7.5f);
  check(std::isfinite(r0) && std::fabs(r0 - 7.5f) < 1e-5f, "Sma begin(0) passes through safely");

  // Re-initializing to a smaller window resets index and stale samples
  sma.begin(2);
  check(std::fabs(sma.update(10.0f) - 5.0f) < 1e-5f, "resized Sma resets stale state");
  check(std::fabs(sma.update(10.0f) - 10.0f) < 1e-5f, "resized Sma converges to 10.0");
}

static void testRingBufNullAndWraparound()
{
  RingBuf<uint8_t, 4> rb;
  check(rb.push(static_cast<const uint8_t*>(nullptr), 3) == 0, "RingBuf bulk push ignores nullptr");
  check(rb.pop(static_cast<uint8_t*>(nullptr), 3) == 0, "RingBuf bulk pop ignores nullptr");

  const uint8_t in[5] = {1, 2, 3, 4, 5};
  check(rb.push(in, 5) == 4, "RingBuf clamps bulk push to capacity");
  check(rb.isFull() && rb.size() == 4, "RingBuf reports full");

  uint8_t out[4] = {};
  check(rb.pop(out, 2) == 2 && out[0] == 1 && out[1] == 2, "RingBuf pops FIFO");
  check(rb.push(in + 4, 1) == 1 && rb.size() == 3, "RingBuf wraps around cleanly");
}

int main()
{
  testFilterBpfReconfigureAndGuards();
  testMathSafetyHelpers();
  testSmaInitializationAndResize();
  testRingBufNullAndWraparound();
  std::cout << "ALL DSP & UTILS TESTS PASSED (" << assertions << " assertions)\n";
  return 0;
}
