// hearth-dsp shared module — altec436.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "436" — push-pull variable-mu tube compressor in the Altec 436 family.
//
// The 436 uses a dual-triode remote-cutoff tube as a push-pull gain element,
// transformer coupled in and out.  Two things distinguish it from other
// vari-mu units:
//   * a Compress / Limit switch: the same side-chain drives the tube pair
//     gently (Compress) or hard into its cutoff region (Limit), which gives
//     a low ratio for leveling or a firm one for peaks;
//   * it is happy to be pushed.  The input transformer and the tube pair
//     start to saturate before the side-chain has finished asking for gain
//     reduction, so a driven 436 gets thick and slightly even-harmonic rather
//     than simply louder.
// Recovery is the only time control, matching the hardware's recovery switch
// range; attack is short-to-medium and speeds up as the tube is driven.
#include <algorithm>
#include <cmath>

#include "common.hpp"
#include "transformer.hpp"
#include "vari_mu.hpp"

namespace hdsp::modules::comp {

struct Altec436Controls {
  float input = 0.5f;   // 0..1 -> -18..+18 dB drive
  float release = 0.5f; // 0..1 -> 0.15..3 s recovery
  float output = 0.5f;  // 0..1 -> -12..+12 dB trim
  bool limit = false;   // false = Compress, true = Limit
};

class Altec436 {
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

  void setControls(const Altec436Controls& c) noexcept {
    controls_ = c;
    const float in = clampf(c.input, 0.0f, 1.0f);
    inputSmooth_.setTarget(dbToGain(-18.0f + 36.0f * in));
    outputSmooth_.setTarget(
        dbToGain(-12.0f + 24.0f * clampf(c.output, 0.0f, 1.0f)));
    ratio_ = c.limit ? 12.0f : 3.0f;
    kneeDb_ = c.limit ? 4.0f : 10.0f;
    const float releaseMs =
        150.0f * std::pow(20.0f, clampf(c.release, 0.0f, 1.0f));
    // Attack moves from about 16 ms down to about 4 ms as drive rises: the
    // harder the tube is driven, the quicker its operating point moves.
    const float attackMs = 16.0f - 12.0f * in;
    detector_.set(attackMs, releaseMs, 0.5f, 2.6f);
    // Heavier core bias than the other vari-mu models: the 436's transformer
    // saturation is a big part of its reputation.
    const float drive = 1.0f + 1.5f * in;
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].set(30.0f, 13500.0f, drive, 0.085f);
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
                                             kThresholdDb, ratio_, kneeDb_);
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
  static constexpr float kThresholdDb = -16.0f;

  float sr_ = 48000.0f;
  Altec436Controls controls_;
  float ratio_ = 3.0f;
  float kneeDb_ = 10.0f;
  Smoothed inputSmooth_;
  Smoothed outputSmooth_;
  VariMuDetector detector_;
  TransformerStage stage_[2];
};

} // namespace hdsp::modules::comp
