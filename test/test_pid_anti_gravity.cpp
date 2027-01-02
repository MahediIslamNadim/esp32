#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

#include "../lib/Espfc/src/Utils/PidAntiGravity.hpp"

using Espfc::Utils::AntiGravityConfig;
using Espfc::Utils::ITermRelaxConfig;
using Espfc::Utils::PidAntiGravityRelax;

static void testSteadyHoverHasNoBoostAndFullITerm() {
  PidAntiGravityRelax helper;
  helper.reset(0.45f, 0.0f);

  for (int i = 0; i < 50; ++i) {
    float mult = helper.updateAntiGravity(0.45f, 0.001f);
    float relax = helper.updateITermRelaxFactor(0.0f, 0.001f);
    assert(std::fabs(mult - 1.0f) < 1e-4f);
    assert(std::fabs(relax - 1.0f) < 1e-4f);
  }
}

static void testThrottlePunchBoostsAndDecaysSmoothly() {
  AntiGravityConfig ag;
  ag.cutoffHz = 5.0f;
  ag.gainScale = 8.0f;
  ag.maxMultiplier = 3.5f;
  PidAntiGravityRelax helper(ag);
  helper.reset(0.30f, 0.0f);

  float peak = helper.updateAntiGravity(0.90f, 0.001f);
  assert(peak > 3.0f && peak <= 3.5f);

  float last = peak;
  for (int i = 0; i < 1000; ++i) {
    last = helper.updateAntiGravity(0.90f, 0.001f);
  }
  assert(last < 1.05f && last >= 1.0f);
}

static void testFastFlipRelaxesITermAndRecovers() {
  ITermRelaxConfig rc;
  rc.cutoffHz = 15.0f;
  rc.thresholdDegPerSec = 40.0f;
  PidAntiGravityRelax helper(AntiGravityConfig{}, rc);
  helper.reset(0.50f, 0.0f);

  float fFlip = helper.updateITermRelaxFactor(250.0f, 0.001f);
  assert(fFlip == 0.0f);

  float fSteady = 0.0f;
  for (int i = 0; i < 500; ++i) {
    fSteady = helper.updateITermRelaxFactor(250.0f, 0.001f);
  }
  assert(fSteady > 0.95f && fSteady <= 1.0f);
}

static void testNonFiniteAndInvalidDtGuards() {
  PidAntiGravityRelax helper;
  helper.reset(0.5f, 0.0f);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  assert(helper.updateAntiGravity(nan, 0.001f) == 1.0f);
  assert(helper.updateAntiGravity(0.8f, 0.0f) == 1.0f);
  assert(helper.updateITermRelaxFactor(nan, 0.001f) == 1.0f);
  assert(helper.updateITermRelaxFactor(100.0f, -0.01f) == 1.0f);
}

int main() {
  testSteadyHoverHasNoBoostAndFullITerm();
  testThrottlePunchBoostsAndDecaysSmoothly();
  testFastFlipRelaxesITermAndRecovers();
  testNonFiniteAndInvalidDtGuards();
  std::cout << "All 4 PidAntiGravityRelax C++17 tests passed!\n";
  return 0;
}
