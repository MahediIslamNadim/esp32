#pragma once

#include <cmath>
#include <cstdint>

namespace Espfc {
namespace Utils {

struct AntiGravityConfig {
  float cutoffHz = 5.0f;       // PT1 low-pass cutoff for throttle baseline
  float gainScale = 6.0f;      // Boost multiplier per unit throttle delta
  float maxMultiplier = 3.5f;  // Maximum I-term multiplier [1.0, 10.0]
};

struct ITermRelaxConfig {
  float cutoffHz = 15.0f;          // PT1 low-pass cutoff for setpoint baseline
  float thresholdDegPerSec = 40.0f; // Setpoint high-pass rate where I-term fully relaxes
};

/**
 * Zero-heap Anti-Gravity I-term booster and I-Term Relax windup suppressor
 * for ESP32 flight controller PID loops.
 */
class PidAntiGravityRelax {
 public:
  explicit PidAntiGravityRelax(
      const AntiGravityConfig& agCfg = AntiGravityConfig{},
      const ITermRelaxConfig& relaxCfg = ITermRelaxConfig{})
      : agCfg_(agCfg), relaxCfg_(relaxCfg) {
    sanitizeConfig();
  }

  void reset(float initialThrottle = 0.0f, float initialSetpointDps = 0.0f) {
    throttleLp_ = std::isfinite(initialThrottle) ? clamp01(initialThrottle) : 0.0f;
    setpointLp_ = std::isfinite(initialSetpointDps) ? initialSetpointDps : 0.0f;
    initialized_ = true;
  }

  /**
   * Returns I-term boost multiplier in [1.0, agCfg_.maxMultiplier].
   * Rapid throttle changes boost I-term to prevent pitch/roll dip on punches.
   */
  float updateAntiGravity(float throttle01, float dtSec) {
    if (!std::isfinite(throttle01) || !std::isfinite(dtSec) || dtSec <= 0.0f) {
      return 1.0f;
    }
    const float th = clamp01(throttle01);
    if (!initialized_) {
      throttleLp_ = th;
      initialized_ = true;
      return 1.0f;
    }

    const float alpha = pt1Alpha(agCfg_.cutoffHz, dtSec);
    throttleLp_ += alpha * (th - throttleLp_);
    const float hpDelta = std::fabs(th - throttleLp_);

    float mult = 1.0f + hpDelta * agCfg_.gainScale;
    if (mult < 1.0f) mult = 1.0f;
    if (mult > agCfg_.maxMultiplier) mult = agCfg_.maxMultiplier;
    return mult;
  }

  /**
   * Returns I-term attenuation factor in [0.0, 1.0].
   * 1.0 during steady flight (full I-term); smoothly drops toward 0.0 during
   * rapid stick movements to prevent I-term windup and bounce-back.
   */
  float updateITermRelaxFactor(float setpointDps, float dtSec) {
    if (!std::isfinite(setpointDps) || !std::isfinite(dtSec) || dtSec <= 0.0f) {
      return 1.0f;
    }
    const float alpha = pt1Alpha(relaxCfg_.cutoffHz, dtSec);
    setpointLp_ += alpha * (setpointDps - setpointLp_);
    const float hpRate = std::fabs(setpointDps - setpointLp_);

    if (hpRate >= relaxCfg_.thresholdDegPerSec) {
      return 0.0f;
    }
    const float factor = 1.0f - (hpRate / relaxCfg_.thresholdDegPerSec);
    return clamp01(factor);
  }

 private:
  static constexpr float kTwoPi = 6.28318530717958647692f;

  static float clamp01(float v) {
    if (!std::isfinite(v) || v <= 0.0f) return 0.0f;
    if (v >= 1.0f) return 1.0f;
    return v;
  }

  static float pt1Alpha(float cutoffHz, float dtSec) {
    const float rc = 1.0f / (kTwoPi * cutoffHz);
    return dtSec / (rc + dtSec);
  }

  void sanitizeConfig() {
    if (!std::isfinite(agCfg_.cutoffHz) || agCfg_.cutoffHz <= 0.1f) agCfg_.cutoffHz = 5.0f;
    if (!std::isfinite(agCfg_.gainScale) || agCfg_.gainScale < 0.0f) agCfg_.gainScale = 6.0f;
    if (!std::isfinite(agCfg_.maxMultiplier) || agCfg_.maxMultiplier < 1.0f) agCfg_.maxMultiplier = 3.5f;
    if (agCfg_.maxMultiplier > 10.0f) agCfg_.maxMultiplier = 10.0f;

    if (!std::isfinite(relaxCfg_.cutoffHz) || relaxCfg_.cutoffHz <= 0.1f) relaxCfg_.cutoffHz = 15.0f;
    if (!std::isfinite(relaxCfg_.thresholdDegPerSec) || relaxCfg_.thresholdDegPerSec < 1.0f) {
      relaxCfg_.thresholdDegPerSec = 40.0f;
    }
  }

  AntiGravityConfig agCfg_;
  ITermRelaxConfig relaxCfg_;
  float throttleLp_ = 0.0f;
  float setpointLp_ = 0.0f;
  bool initialized_ = false;
};

}  // namespace Utils
}  // namespace Espfc
