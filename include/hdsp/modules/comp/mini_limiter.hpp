// hearth-dsp shared module — mini_limiter.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "Mini" — small solid-state limiter in the Allen & Heath Mini Limiter family.
//
// A tiny transistor limiter with almost nothing to adjust: drive into a
// fast, fixed-ratio peak limiter, then a hard-working output stage.  The
// character is the point rather than transparency:
//   * the limiter is fast (a fraction of a millisecond) and steep (around
//     12:1), so consonants are pinned while the body of a vocal stays intact;
//   * the output stage saturates readily.  Crunch sets how hard the stage is
//     driven and how much of the upper-mid presence lift is applied around
//     3 kHz, which is the "defined" edge that sits a vocal forward;
//   * a 70 Hz high-pass keeps low-end out of the limiter and out of the
//     saturation, so the sound stays small and punchy rather than muddy.
#include <algorithm>
#include <cmath>

#include "biquad.hpp"
#include "common.hpp"
#include "transformer.hpp"
#include "vari_mu.hpp"

namespace hdsp::modules::comp {

struct MiniLimiterControls {
  float drive = 0.5f;   // 0..1 -> -18..+18 dB into the limiter
  float crunch = 0.5f;  // 0..1 -> output-stage drive and presence
  float output = 0.5f;  // 0..1 -> -12..+12 dB trim
};

class MiniLimiter {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    inputSmooth_.setTime(15.0f, sr_);
    outputSmooth_.setTime(15.0f, sr_);
    detector_.prepare(sr_);
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].prepare(sr_);
      presence_[ch].reset();
    }
    reset();
    setControls(controls_);
    inputSmooth_.snap();
    outputSmooth_.snap();
  }

  void setControls(const MiniLimiterControls& c) noexcept {
    controls_ = c;
    const float drive = clampf(c.drive, 0.0f, 1.0f);
    const float crunch = clampf(c.crunch, 0.0f, 1.0f);
    inputSmooth_.setTarget(dbToGain(-18.0f + 36.0f * drive));
    outputSmooth_.setTarget(
        dbToGain(-12.0f + 24.0f * clampf(c.output, 0.0f, 1.0f)));
    // Fast limiter, fixed short recovery with a little two-stage tail.
    detector_.set(0.25f, 80.0f, 0.7f, 2.2f);
    const float stageDrive = 1.0f + 1.6f * drive + 1.2f * crunch;
    const float presenceDb = 1.5f + 2.5f * drive + 2.0f * crunch;
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].set(70.0f, 16000.0f, stageDrive, 0.12f);
      presence_[ch].peak(3200.0f, presenceDb, 0.8f, sr_);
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
    const float level = std::max(std::fabs(dl), std::fabs(dr));
    const float env = detector_.process(level);
    const float grDb = variMuGainReductionDb(gainToDb(std::max(env, 1.0e-9f)),
                                             kThresholdDb, kRatio, kKneeDb);
    const float gain = dbToGain(-grDb);
    const float out = outputSmooth_.next();
    float yl = stage_[0].process(xl * gain);
    float yr = stage_[1].process(xr * gain);
    yl = presence_[0].process(yl) * out;
    yr = presence_[1].process(yr) * out;
    left = yl;
    right = yr;
    return grDb;
  }

  void reset() noexcept {
    detector_.reset();
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].reset();
      presence_[ch].reset();
    }
  }

private:
  static constexpr float kThresholdDb = -16.0f;
  static constexpr float kRatio = 12.0f;
  static constexpr float kKneeDb = 6.0f;

  float sr_ = 48000.0f;
  MiniLimiterControls controls_;
  Smoothed inputSmooth_;
  Smoothed outputSmooth_;
  VariMuDetector detector_;
  TransformerStage stage_[2];
  Biquad presence_[2];
};

} // namespace hdsp::modules::comp
