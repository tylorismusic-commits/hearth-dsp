// hearth-dsp shared module — vari_mu.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Shared pieces of the variable-mu (remote-cutoff tube) models.
//
// A vari-mu compressor is not a gain computer followed by a VCA: the tube's
// transconductance sets the gain, the control voltage comes from the plate
// current of a remote-cutoff stage, and the recovery depends on how hard and
// how long the stage has been working.  That program dependence is the sound:
// after a loud passage the gain comes back in two stages, a quick initial
// recovery followed by a slower tail as the cathode network discharges.  The
// detector here is two parallel envelope followers (fast and slow release)
// blended by the caller, which gives that shape without any hidden state
// machine.
#pragma once

#include <algorithm>
#include <cmath>

#include "common.hpp"

namespace hdsp::modules::comp {

class VariMuDetector {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    set(10.0f, 300.0f, 0.5f, 2.5f);
    reset();
  }

  // attackMs: both branches rise with this time constant.
  // releaseMs: fast branch recovery; slow branch takes releaseMs * tail.
  // fastWeight: 0 = all slow tail, 1 = all fast recovery.
  void set(float attackMs, float releaseMs, float fastWeight = 0.5f,
           float tail = 2.5f) noexcept {
    attackK_ = timeCoeff(std::max(attackMs, 0.01f), sr_);
    fastK_ = timeCoeff(std::max(releaseMs, 1.0f), sr_);
    slowK_ = timeCoeff(std::max(releaseMs * std::max(tail, 1.0f), 1.0f), sr_);
    fastW_ = clampf(fastWeight, 0.0f, 1.0f);
  }

  // level is a linear peak/RMS magnitude.  Returns the blended envelope.
  inline float process(float level) noexcept {
    level = std::max(level, 0.0f);
    const float ka = 1.0f - attackK_;
    envFast_ += (level - envFast_) * (level > envFast_ ? ka : 1.0f - fastK_);
    envSlow_ += (level - envSlow_) * (level > envSlow_ ? ka : 1.0f - slowK_);
    return fastW_ * envFast_ + (1.0f - fastW_) * envSlow_;
  }

  void reset() noexcept {
    envFast_ = 0.0f;
    envSlow_ = 0.0f;
  }

  float fast() const noexcept { return envFast_; }
  float slow() const noexcept { return envSlow_; }

private:
  float sr_ = 48000.0f;
  float attackK_ = 0.0f;
  float fastK_ = 0.0f;
  float slowK_ = 0.0f;
  float fastW_ = 0.5f;
  float envFast_ = 0.0f;
  float envSlow_ = 0.0f;
};

// The static vari-mu law: a soft-knee gain computer with a small extra term
// that keeps bending above the knee.  A remote-cutoff pair never settles into
// a perfectly straight line, so the slope keeps creeping up gently instead of
// flattening out like a resistor divider VCA.
inline float variMuGainReductionDb(float levelDb, float thresholdDb,
                                   float ratio, float kneeDb) noexcept {
  const float gr = gainReductionDb(levelDb, thresholdDb, ratio, kneeDb);
  const float over = std::max(levelDb - thresholdDb, 0.0f);
  // ~1.5 dB extra at 12 dB over threshold, ~2 dB at 24 dB over; capped so the
  // gain can never collapse.
  const float bend = 0.45f * std::sqrt(over);
  return std::min(gr + bend, 42.0f);
}

// A remote-cutoff tube's transconductance rises with bias: as reduction
// deepens, the tube's own headroom shrinks and the stage dirties up slightly.
inline float variMuDriveForGr(float baseDrive, float grDb) noexcept {
  return baseDrive * (1.0f + 0.035f * std::min(std::max(grDb, 0.0f), 20.0f));
}

} // namespace hdsp::modules::comp
