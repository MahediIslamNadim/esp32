#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace Espfc {
namespace Utils {

struct RpmNotchConfig {
  float sample_rate_hz = 2000.0f;
  uint8_t motor_poles = 14;         // Typical brushless 14-pole (7 pole pairs)
  float q_factor = 5.0f;            // Notch sharpness (Q = 4..8 typical)
  float min_hz = 80.0f;             // Floor below which notch bypasses
  float max_hz_ratio = 0.45f;       // Clamp below Nyquist (0.45 * sample_rate_hz)
  float fade_range_hz = 25.0f;      // Smooth attenuation fade-out near min_hz
};

class BiquadNotch {
 public:
  void reset() {
    z1_ = 0.0f;
    z2_ = 0.0f;
    b0_ = 1.0f;
    b1_ = 0.0f;
    b2_ = 0.0f;
    a1_ = 0.0f;
    a2_ = 0.0f;
    center_hz_ = 0.0f;
    active_ = false;
  }

  void configure(float center_hz, float sample_rate_hz, float q_factor, float weight = 1.0f) {
    if (!std::isfinite(center_hz) || !std::isfinite(sample_rate_hz) || !std::isfinite(q_factor) ||
        sample_rate_hz <= 0.0f || q_factor <= 0.1f || center_hz <= 0.0f || center_hz >= sample_rate_hz * 0.49f) {
      active_ = false;
      return;
    }

    const float w = weight < 0.0f ? 0.0f : (weight > 1.0f ? 1.0f : weight);
    if (w <= 1e-4f) {
      active_ = false;
      return;
    }

    constexpr float kTwoPi = 6.28318530717958647692f;
    const float omega = kTwoPi * center_hz / sample_rate_hz;
    const float sn = std::sin(omega);
    const float cs = std::cos(omega);
    const float alpha = sn / (2.0f * q_factor);

    const float inv_a0 = 1.0f / (1.0f + alpha);
    const float nb0 = 1.0f * inv_a0;
    const float nb1 = (-2.0f * cs) * inv_a0;
    const float nb2 = 1.0f * inv_a0;
    const float na1 = (-2.0f * cs) * inv_a0;
    const float na2 = (1.0f - alpha) * inv_a0;

    // Blend between unity pass-through and full notch via weight
    b0_ = 1.0f + w * (nb0 - 1.0f);
    b1_ = w * nb1;
    b2_ = w * nb2;
    a1_ = w * na1;
    a2_ = w * na2;
    center_hz_ = center_hz;
    active_ = true;
  }

  float apply(float x) {
    if (!std::isfinite(x)) {
      return 0.0f;
    }
    if (!active_) {
      return x;
    }
    const float y = b0_ * x + z1_;
    z1_ = b1_ * x - a1_ * y + z2_;
    z2_ = b2_ * x - a2_ * y;
    if (!std::isfinite(y) || !std::isfinite(z1_) || !std::isfinite(z2_)) {
      z1_ = 0.0f;
      z2_ = 0.0f;
      return x;
    }
    return y;
  }

  bool isActive() const { return active_; }
  float centerHz() const { return center_hz_; }

 private:
  float b0_ = 1.0f, b1_ = 0.0f, b2_ = 0.0f;
  float a1_ = 0.0f, a2_ = 0.0f;
  float z1_ = 0.0f, z2_ = 0.0f;
  float center_hz_ = 0.0f;
  bool active_ = false;
};

template <size_t kMotors = 4, size_t kHarmonics = 3>
class RpmNotchBank {
 public:
  explicit RpmNotchBank(const RpmNotchConfig& cfg = RpmNotchConfig{}) : cfg_(cfg) {
    reset();
  }

  void reset() {
    for (auto& motor_bank : notches_) {
      for (auto& f : motor_bank) {
        f.reset();
      }
    }
  }

  static float erpmToMechanicalHz(float erpm, uint8_t motor_poles) {
    if (!std::isfinite(erpm) || erpm <= 0.0f) return 0.0f;
    const float pole_pairs = static_cast<float>(motor_poles >= 2 ? (motor_poles / 2) : 1);
    return (erpm / pole_pairs) / 60.0f;
  }

  void updateMotorErpm(size_t motor_index, float erpm) {
    if (motor_index >= kMotors) return;
    const float base_hz = erpmToMechanicalHz(erpm, cfg_.motor_poles);
    const float max_hz = cfg_.sample_rate_hz * cfg_.max_hz_ratio;

    for (size_t h = 0; h < kHarmonics; ++h) {
      const float freq = base_hz * static_cast<float>(h + 1);
      if (freq < cfg_.min_hz || freq > max_hz) {
        notches_[motor_index][h].configure(0.0f, cfg_.sample_rate_hz, cfg_.q_factor, 0.0f);
        continue;
      }
      float weight = 1.0f;
      if (cfg_.fade_range_hz > 0.0f && freq < cfg_.min_hz + cfg_.fade_range_hz) {
        weight = (freq - cfg_.min_hz) / cfg_.fade_range_hz;
      }
      notches_[motor_index][h].configure(freq, cfg_.sample_rate_hz, cfg_.q_factor, weight);
    }
  }

  float apply(float sample) {
    if (!std::isfinite(sample)) return 0.0f;
    float out = sample;
    for (size_t m = 0; m < kMotors; ++m) {
      for (size_t h = 0; h < kHarmonics; ++h) {
        out = notches_[m][h].apply(out);
      }
    }
    return out;
  }

  size_t activeNotchCount() const {
    size_t count = 0;
    for (const auto& motor_bank : notches_) {
      for (const auto& f : motor_bank) {
        if (f.isActive()) ++count;
      }
    }
    return count;
  }

 private:
  RpmNotchConfig cfg_;
  std::array<std::array<BiquadNotch, kHarmonics>, kMotors> notches_;
};

}  // namespace Utils
}  // namespace Espfc
