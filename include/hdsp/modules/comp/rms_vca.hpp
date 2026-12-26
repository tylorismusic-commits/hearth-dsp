// hearth-dsp shared module — rms_vca.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// RMS detector and feed-forward VCA helpers for the dbx-style and Drawmer-style
// models.  The RMS detector integrates the squared signal with separate
// attack and release constants, which is how the classic feed-forward RMS
// VCAs behave: steady-state level, not instantaneous peaks, drives the gain.
#pragma once

#include <algorithm>
#include <cmath>

#include "common.hpp"

namespace hdsp::modules::comp {

class RmsDetector {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    setTimes(1.0f, 120.0f);
    reset();
  }

  void setTimes(float attackMs, float releaseMs) noexcept {
    attackK_ = timeCoeff(std::max(attackMs, 0.01f), sr_);
    releaseK_ = timeCoeff(std::max(releaseMs, 0.1f), sr_);
  }

  // Returns the RMS level (linear, same units as the input signal).
  inline float process(float x) noexcept {
    const float sq = x * x;
    const float k = sq > meanSq_ ? attackK_ : releaseK_;
    meanSq_ += (sq - meanSq_) * (1.0f - k);
    if (meanSq_ < 1.0e-20f) {
      meanSq_ = 0.0f;
    }
    return std::sqrt(meanSq_);
  }

  void reset() noexcept { meanSq_ = 0.0f; }

private:
  float sr_ = 48000.0f;
  float attackK_ = 0.0f;
  float releaseK_ = 0.0f;
  float meanSq_ = 0.0f;
};

// One-sided peak follower with an explicit attack and release, used where a
// VCA model needs a fast peak path rather than RMS.
class PeakFollower {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    setTimes(1.0f, 100.0f);
    reset();
  }

  void setTimes(float attackMs, float releaseMs) noexcept {
    attackK_ = timeCoeff(std::max(attackMs, 0.005f), sr_);
    releaseK_ = timeCoeff(std::max(releaseMs, 0.05f), sr_);
  }

  inline float process(float level) noexcept {
    level = std::max(level, 0.0f);
    const float k = level > env_ ? attackK_ : releaseK_;
    env_ += (level - env_) * (1.0f - k);
    return env_;
  }

  void reset() noexcept { env_ = 0.0f; }

private:
  float sr_ = 48000.0f;
  float attackK_ = 0.0f;
  float releaseK_ = 0.0f;
  float env_ = 0.0f;
};

} // namespace hdsp::modules::comp
