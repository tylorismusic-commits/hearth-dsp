// hearth-dsp shared module — drawmer_ds1.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "DS1" — feed-forward VCA compressor in the Drawmer DS-1 family.
//
// A late-70s British VCA unit: threshold, ratio, attack, release and output
// with a stereo-linked peak detector and a soft knee.  Its VCA and output
// stage are a shade warmer than a bus VCA, so a little asymmetric colour is
// kept on the output.  The Auto Release option lets the recovery follow how
// far the signal sits over the threshold: quick while the reduction is
// shallow, slower while it is deep.
#include <algorithm>
#include <cmath>

#include "common.hpp"
#include "rms_vca.hpp"
#include "transformer.hpp"

namespace hdsp::modules::comp {

struct DrawmerDs1Controls {
  float threshold = 0.5f;  // 0..1 -> -40..0 dBFS
  float ratio = 3.0f;      // shared ladder step 0..8
  float attack = 0.5f;     // 0..1 -> 0.2..50 ms
  float release = 0.5f;    // 0..1 -> 50 ms..2 s
  float output = 0.5f;     // 0..1 -> -12..+12 dB
  bool autoRelease = false;
};

class DrawmerDs1 {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    outputSmooth_.setTime(15.0f, sr_);
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].prepare(sr_);
    }
    reset();
    setControls(controls_);
    outputSmooth_.snap();
  }

  void setControls(const DrawmerDs1Controls& c) noexcept {
    controls_ = c;
    thresholdDb_ = -40.0f + 40.0f * clampf(c.threshold, 0.0f, 1.0f);
    ratio_ = ratioFromStep(ratioStepFrom(c.ratio));
    attackK_ = timeCoeff(0.2f * std::pow(250.0f, clampf(c.attack, 0.0f, 1.0f)),
                         sr_);
    releaseMs_ = 50.0f * std::pow(40.0f, clampf(c.release, 0.0f, 1.0f));
    releaseK_ = timeCoeff(releaseMs_, sr_);
    outputSmooth_.setTarget(
        dbToGain(-12.0f + 24.0f * clampf(c.output, 0.0f, 1.0f)));
    autoRelease_ = c.autoRelease;
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].set(15.0f, 18000.0f, 1.2f, 0.03f);
    }
  }

  // Returns gain reduction in dB (>= 0).
  float process(float& left, float& right,
                const SidechainFrame& sc = {}) noexcept {
    const float dl = sc.active ? sc.left : left;
    const float dr = sc.active ? sc.right : right;
    const float level = std::max(std::fabs(dl), std::fabs(dr));
    if (level > env_) {
      env_ += (level - env_) * (1.0f - attackK_);
    } else {
      float k = releaseK_;
      if (autoRelease_) {
        const float over = clampf(
            (gainToDb(std::max(env_, 1.0e-9f)) - thresholdDb_) / 20.0f, 0.0f,
            1.0f);
        k = timeCoeff(releaseMs_ * (1.0f + 6.0f * over), sr_);
      }
      env_ += (level - env_) * (1.0f - k);
    }
    const float grDb = gainReductionDb(gainToDb(std::max(env_, 1.0e-9f)),
                                       thresholdDb_, ratio_, 4.0f);
    const float gain = dbToGain(-grDb) * outputSmooth_.next();
    left = stage_[0].process(left * gain);
    right = stage_[1].process(right * gain);
    return grDb;
  }

  void reset() noexcept {
    env_ = 0.0f;
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].reset();
    }
  }

private:
  float sr_ = 48000.0f;
  DrawmerDs1Controls controls_;
  float thresholdDb_ = -20.0f;
  float ratio_ = 4.0f;
  float releaseMs_ = 300.0f;
  float attackK_ = 0.0f;
  float releaseK_ = 0.0f;
  bool autoRelease_ = false;
  float env_ = 0.0f;
  Smoothed outputSmooth_;
  TransformerStage stage_[2];
};

} // namespace hdsp::modules::comp
