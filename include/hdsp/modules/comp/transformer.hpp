// hearth-dsp shared module — transformer.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Iron and valve colour for the Comp Suite EXTRA models.  A transformer is
// three things in the audio band: finite primary inductance (a low-frequency
// high-pass), winding/leakage capacitance (a top-end roll-off), and a
// saturating core.  This stage puts those in one place so each model only
// chooses the corner frequencies and how hard its iron is driven.
#pragma once

#include <algorithm>
#include <cmath>

#include "biquad.hpp"
#include "common.hpp"

namespace hdsp::modules::comp {

class TransformerStage {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    reset();
    apply();
  }

  // lowCutHz: -3 dB point of the core's inductance roll-off.
  // highCutHz: single-pole leakage roll-off; a second, lower pole is derived
  //            so the top end falls at 12 dB/oct like a real output stage.
  // drive: saturator drive; 1 is almost clean, 2-3 is visibly coloured.
  // bias: DC offset into the core, which sets the even-harmonic balance.
  void set(float lowCutHz, float highCutHz, float drive,
           float bias) noexcept {
    lowCut_ = std::clamp(lowCutHz, 5.0f, 600.0f);
    highCut_ = std::clamp(highCutHz, 4000.0f, sr_ * 0.45f);
    drive_ = std::max(drive, 0.0f);
    bias_ = bias;
    apply();
  }

  inline float process(float x) noexcept {
    float y = hp_.process(x);
    y = lp2_.process(lp_.process(y));
    if (drive_ > 0.0f) {
      y = shaper_.process(y, drive_, bias_);
      // The asymmetric shaper shifts the mean; a second high-pass after it
      // blocks the DC the core bias would otherwise leave on the output.
      y = post_.process(y);
    }
    return y;
  }

  void reset() noexcept {
    hp_.reset();
    post_.reset();
    lp_.reset();
    lp2_.reset();
    shaper_.reset();
  }

private:
  void apply() noexcept {
    // Butterworth second-order high-pass: maximally flat above the corner, so
    // the core's low-frequency roll-off does not add a resonant bump.
    hp_.highPass(lowCut_, 0.707f, sr_);
    post_.highPass(lowCut_, 0.707f, sr_);
    lp_.set(highCut_, sr_);
    lp2_.set(std::min(highCut_ * 1.35f, sr_ * 0.45f), sr_);
  }

  float sr_ = 48000.0f;
  float lowCut_ = 30.0f;
  float highCut_ = 16000.0f;
  float drive_ = 1.0f;
  float bias_ = 0.03f;
  Biquad hp_;
  Biquad post_;
  OnePoleLP lp_;
  OnePoleLP lp2_;
  AsymShaper shaper_;
};

} // namespace hdsp::modules::comp
