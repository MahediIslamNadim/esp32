#include "../lib/Espfc/src/Utils/RpmNotchBank.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

int main() {
  using namespace Espfc::Utils;

  // 1. eRPM to mechanical Hz conversion (14-pole motor => 7 pole pairs)
  // 84,000 eRPM => 12,000 RPM => 200 Hz fundamental
  const float hz = RpmNotchBank<4, 3>::erpmToMechanicalHz(84000.0f, 14);
  assert(std::fabs(hz - 200.0f) < 1e-4f);

  // 2. Verify strong attenuation at 200 Hz fundamental while passing 50 Hz signal
  RpmNotchConfig cfg;
  cfg.sample_rate_hz = 2000.0f;
  cfg.motor_poles = 14;
  cfg.q_factor = 6.0f;
  cfg.min_hz = 80.0f;

  RpmNotchBank<4, 3> bank(cfg);
  bank.updateMotorErpm(0, 84000.0f);  // 200 Hz, 400 Hz, 600 Hz
  assert(bank.activeNotchCount() == 3);

  constexpr float kTwoPi = 6.28318530717958647692f;
  float peak_200hz = 0.0f;
  for (int i = 0; i < 600; ++i) {
    const float t = static_cast<float>(i) / cfg.sample_rate_hz;
    const float y = bank.apply(std::sin(kTwoPi * 200.0f * t));
    if (i >= 300) {
      peak_200hz = std::fmax(peak_200hz, std::fabs(y));
    }
  }
  assert(peak_200hz < 0.05f);  // >26 dB rejection at motor fundamental

  bank.reset();
  bank.updateMotorErpm(0, 84000.0f);
  float peak_50hz = 0.0f;
  for (int i = 0; i < 600; ++i) {
    const float t = static_cast<float>(i) / cfg.sample_rate_hz;
    const float y = bank.apply(std::sin(kTwoPi * 50.0f * t));
    if (i >= 300) {
      peak_50hz = std::fmax(peak_50hz, std::fabs(y));
    }
  }
  assert(peak_50hz > 0.90f);  // Low-frequency pilot/control band preserved

  // 3. Below min_hz and NaN/Inf resilience
  bank.updateMotorErpm(0, 1000.0f);  // ~2.4 Hz -> bypassed
  assert(bank.activeNotchCount() == 0);
  const float safe_nan = bank.apply(std::numeric_limits<float>::quiet_NaN());
  assert(std::isfinite(safe_nan) && safe_nan == 0.0f);

  std::cout << "All RpmNotchBank C++17 tests passed!\n";
  return 0;
}
