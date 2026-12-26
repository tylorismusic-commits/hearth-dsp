// hearth-dsp shared module — urei1178.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "Twin 78" — two-channel FET limiter in the 1178 family.
//
// The 1178 is the two-channel sibling of the 1176: the same feed-forward FET
// gain cell and the same attack/release/ratio controls, but a wider-band,
// cleaner signal path and more headroom.  This model keeps the FET's fast
// peak catching and light odd-order colour, with less drive than the 76
// models so the "cleaner big brother" character comes through.
//   * Two independent detectors; the Link control fades from dual mono to
//     stereo-linked (both channels follow the louder one).
//   * Threshold is fixed after the Input drive, as on the hardware.
//   * Attack 20 us-2 ms, release 50 ms-2 s, ratio from the shared ladder.
#include <algorithm>
#include <cmath>

#include "common.hpp"
#include "transformer.hpp"

namespace hdsp::modules::comp {

struct Urei1178Controls {
  float input = 0.5f;    // 0..1 -> -18..+18 dB drive
  float attack = 0.5f;   // 0..1 -> 0.02..2 ms (log)
  float release = 0.5f;  // 0..1 -> 50 ms..2 s (log)
  float ratio = 3.0f;    // shared ladder step, 0..8
  float link = 1.0f;     // 0 dual mono, 1 linked
  float output = 0.5f;   // 0..1 -> -12..+12 dB trim
};

class Urei1178 {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    inputSmooth_.setTime(15.0f, sr_);
    outputSmooth_.setTime(15.0f, sr_);
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].prepare(sr_);
    }
    reset();
    setControls(controls_);
    inputSmooth_.snap();
    outputSmooth_.snap();
  }

  void setControls(const Urei1178Controls& c) noexcept {
    controls_ = c;
    const float in = clampf(c.input, 0.0f, 1.0f);
    inputSmooth_.setTarget(dbToGain(-18.0f + 36.0f * in));
    outputSmooth_.setTarget(
        dbToGain(-12.0f + 24.0f * clampf(c.output, 0.0f, 1.0f)));
    attackK_ = timeCoeff(0.02f * std::pow(100.0f, clampf(c.attack, 0.0f, 1.0f)),
                         sr_);
    releaseK_ = timeCoeff(50.0f * std::pow(40.0f, clampf(c.release, 0.0f, 1.0f)),
                          sr_);
    ratio_ = ratioFromStep(ratioStepFrom(c.ratio));
    link_ = clampf(c.link, 0.0f, 1.0f);
    const float drive = 0.8f + 0.5f * in;
    for (int ch = 0; ch < 2; ++ch) {
      // Wide bandwidth and only a trace of core asymmetry: this is the clean
      // member of the FET family.
      stage_[ch].set(10.0f, 20000.0f, drive, 0.015f);
    }
  }

  // Returns gain reduction in dB (>= 0).
  float process(float& left, float& right,
                const SidechainFrame& sc = {}) noexcept {
    const float in = inputSmooth_.next();
    const float xl = left * in;
    const float xr = right * in;
    const float dl = sc.active ? sc.left : xl;
    const float dr = sc.active ? sc.right : xr;
    const float lvlL = std::fabs(dl);
    const float lvlR = std::fabs(dr);
    const float loud = std::max(lvlL, lvlR);
    const float targetL = link_ * loud + (1.0f - link_) * lvlL;
    const float targetR = link_ * loud + (1.0f - link_) * lvlR;

    envL_ += (targetL - envL_) * (targetL > envL_ ? 1.0f - attackK_ : 1.0f - releaseK_);
    envR_ += (targetR - envR_) * (targetR > envR_ ? 1.0f - attackK_ : 1.0f - releaseK_);

    // Fixed threshold after the input drive; a shallow 2 dB knee keeps it
    // clean at low levels without making the ratio control feel soft.
    const float grL = gainReductionDb(gainToDb(std::max(envL_, 1.0e-9f)),
                                      kThresholdDb, ratio_, 2.0f);
    const float grR = gainReductionDb(gainToDb(std::max(envR_, 1.0e-9f)),
                                      kThresholdDb, ratio_, 2.0f);

    const float out = outputSmooth_.next();
    left = stage_[0].process(xl * dbToGain(-grL)) * out;
    right = stage_[1].process(xr * dbToGain(-grR)) * out;
    return std::max(grL, grR);
  }

  void reset() noexcept {
    envL_ = 0.0f;
    envR_ = 0.0f;
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].reset();
    }
  }

private:
  static constexpr float kThresholdDb = -12.0f;

  float sr_ = 48000.0f;
  Urei1178Controls controls_;
  float attackK_ = 0.0f;
  float releaseK_ = 0.0f;
  float ratio_ = 4.0f;
  float link_ = 1.0f;
  float envL_ = 0.0f;
  float envR_ = 0.0f;
  Smoothed inputSmooth_;
  Smoothed outputSmooth_;
  TransformerStage stage_[2];
};

} // namespace hdsp::modules::comp
