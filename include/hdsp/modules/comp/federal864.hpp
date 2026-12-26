// hearth-dsp shared module — federal864.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "864" — broadcast variable-mu limiter in the Federal AM-864U family.
//
// These were built for transmitters, not studios: the limiter has to catch
// programme peaks and hold the carrier inside its modulation envelope, so
// attack is fast (a couple of milliseconds) and the ratio is high.  What made
// them prized in studios is the sound of the limiting itself:
//   * the tube bias control ("Bias" here) moves the operating point.  Low
//     bias lets the tubes conduct early: lower threshold, more colour.  High
//     bias makes the stage cleaner and lets more level through before the
//     limiter acts.
//   * the side-chain is broadband with a slow-ish release for a broadcast
//     limiter, and the transformer stack rolls the top end off around 12 kHz.
//   * input drive sets how hard the limiter is worked; output is a clean trim.
#include <algorithm>
#include <cmath>

#include "common.hpp"
#include "transformer.hpp"
#include "vari_mu.hpp"

namespace hdsp::modules::comp {

struct Federal864Controls {
  float input = 0.5f;  // 0..1 -> -18..+18 dB drive
  float bias = 0.5f;   // 0..1 -> early/conservative bias .. high/clean bias
  float output = 0.5f; // 0..1 -> -12..+12 dB trim
};

class Federal864 {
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

  void setControls(const Federal864Controls& c) noexcept {
    controls_ = c;
    const float in = clampf(c.input, 0.0f, 1.0f);
    const float bias = clampf(c.bias, 0.0f, 1.0f);
    inputSmooth_.setTarget(dbToGain(-18.0f + 36.0f * in));
    outputSmooth_.setTarget(
        dbToGain(-12.0f + 24.0f * clampf(c.output, 0.0f, 1.0f)));
    // Bias raises the threshold and cleans the stage; low bias is the gritty,
    // early-conducting broadcast setting.
    thresholdDb_ = -24.0f + 16.0f * bias;
    // Federal AM-864U data: 10:1 limiting, fixed attack (tens of ms) and a
    // slow fixed release around 2 s, with a two-stage tail for programme.
    detector_.set(25.0f, 2000.0f, 0.5f, 2.2f);
    const float drive = 1.2f + 1.2f * in + 0.6f * (1.0f - bias);
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].set(40.0f, 12000.0f, drive, 0.10f);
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
                                             thresholdDb_, 10.0f, 6.0f);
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
  float sr_ = 48000.0f;
  Federal864Controls controls_;
  float thresholdDb_ = -16.0f;
  Smoothed inputSmooth_;
  Smoothed outputSmooth_;
  VariMuDetector detector_;
  TransformerStage stage_[2];
};

} // namespace hdsp::modules::comp
