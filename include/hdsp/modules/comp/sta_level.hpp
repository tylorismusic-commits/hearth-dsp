// hearth-dsp shared module — sta_level.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "STA" — monophonic variable-mu tube leveler in the Gates STA-Level family.
//
// The STA-Level is the slow, gluey member of the vari-mu family.  Its
// remote-cutoff tube pair has a soft threshold and a long memory: attack is
// tens of milliseconds and the release position sets a recovery that runs
// from a quarter second to several seconds, with the heavier part of the tail
// arriving a few times later than the initial recovery.
//   * Input drive sets how hard the tube pair works; there is no threshold
//     control on the hardware and the ratio is fixed around 2.5:1.
//   * Release selects recovery time; it is stepped in the original, here the
//     same range is continuous.
//   * The output transformer is part of the sound: core colour increases
//     with input drive, and the top end rolls off gently at about 14 kHz.
#include <algorithm>
#include <cmath>

#include "common.hpp"
#include "transformer.hpp"
#include "vari_mu.hpp"

namespace hdsp::modules::comp {

struct StaLevelControls {
  float input = 0.5f;    // 0..1 -> -18..+18 dB drive
  float release = 0.5f;  // 0..1 -> 0.25..4 s recovery
  float output = 0.5f;   // 0..1 -> -12..+12 dB trim
};

class StaLevel {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    inputSmooth_.setTime(15.0f, sr_);
    outputSmooth_.setTime(15.0f, sr_);
    detector_.prepare(sr_);
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].prepare(sr_);
    }
    reset();
    setControls(controls_);
    inputSmooth_.snap();
    outputSmooth_.snap();
  }

  void setControls(const StaLevelControls& c) noexcept {
    controls_ = c;
    const float in = clampf(c.input, 0.0f, 1.0f);
    inputSmooth_.setTarget(dbToGain(-18.0f + 36.0f * in));
    outputSmooth_.setTarget(
        dbToGain(-12.0f + 24.0f * clampf(c.output, 0.0f, 1.0f)));
    // Gates documentation: about 3.3:1, attack 25 ms (Double) to 75 ms
    // (Single), recovery from 0.4 s to 11 s for 63% (with a long tail: the
    // stock unit gives 63% in 7 s and 90% in 28 s).  The faster recovery
    // settings are paired with the faster attack here.
    const float rel = clampf(c.release, 0.0f, 1.0f);
    const float releaseMs = 400.0f * std::pow(27.5f, rel);
    const float attackMs = 25.0f + 50.0f * rel;
    detector_.set(attackMs, releaseMs, 0.45f, 2.8f);
    const float drive = 0.9f + 1.1f * in;
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].set(30.0f, 14000.0f, drive, 0.06f);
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
    left = stage_[0].process(xl * gain) * out;
    right = stage_[1].process(xr * gain) * out;
    return grDb;
  }

  void reset() noexcept {
    detector_.reset();
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].reset();
    }
  }

private:
  static constexpr float kThresholdDb = -14.0f;
  static constexpr float kRatio = 3.3f;
  static constexpr float kKneeDb = 10.0f;

  float sr_ = 48000.0f;
  StaLevelControls controls_;
  Smoothed inputSmooth_;
  Smoothed outputSmooth_;
  VariMuDetector detector_;
  TransformerStage stage_[2];
};

} // namespace hdsp::modules::comp
