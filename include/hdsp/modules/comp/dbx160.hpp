// hearth-dsp shared module — dbx160.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "160" — feed-forward RMS VCA compressor in the dbx 160 family.
//
// Unlike the FET and vari-mu units, this is a true RMS compressor: a
// squaring detector with its own attack/release feeds a linear-dB gain
// computer, and a clean VCA applies the result.  There is no input drive
// stage; the threshold and Compression controls set the whole character.
//   * Compression runs from 1:1 to 20:1 on a log scale across the knob.
//   * The knee control is an optional OverEasy amount: the default centre
//     position is the hard knee of the 160 (and of the RF-16VU reference it
//     was calibrated against); turning it up adds up to 6 dB of soft knee.
//   * The RMS detector has a fixed fast attack and a short release, tuned
//     so a step recovers 63% of its gain reduction in about 100 ms like the
//     reference.
#include <algorithm>
#include <cmath>

#include "common.hpp"
#include "rms_vca.hpp"
#include "transformer.hpp"

namespace hdsp::modules::comp {

struct Dbx160Controls {
  float threshold = 0.5f;    // 0..1 -> -40..0 dBFS
  float compression = 0.375f;  // 0..1 -> 1:1..20:1
  float knee = 0.5f;         // 0..1 -> 0..12 dB soft knee (OverEasy)
  float output = 0.5f;       // 0..1 -> -15..+15 dB
};

class Dbx160 {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    outputSmooth_.setTime(15.0f, sr_);
    for (int ch = 0; ch < 2; ++ch) {
      rms_[ch].prepare(sr_);
      rms_[ch].setTimes(2.0f, 33.0f);
      stage_[ch].prepare(sr_);
    }
    reset();
    setControls(controls_);
    outputSmooth_.snap();
  }

  // Calibrated against Riverflux Audio's RF-16VU: threshold spans 0.01-3 V
  // RMS in the reference, which maps to about -55..-6 dBFS in the gain
  // computer; the compression law is the reference's 1:1 .. 30:1 curve and
  // the knee is hard at the centre of the knob.
  void setControls(const Dbx160Controls& c) noexcept {
    controls_ = c;
    thresholdDb_ = -52.6f + 49.5f * clampf(c.threshold, 0.0f, 1.0f);
    static constexpr float kRatios[9] = {1.0f, 1.7f, 2.2f, 2.9f, 3.9f,
                                         5.1f, 6.8f, 11.0f, 30.0f};
    const float comp = clampf(c.compression, 0.0f, 1.0f) * 8.0f;
    const int i0 = std::min(static_cast<int>(comp), 7);
    const float f = comp - static_cast<float>(i0);
    ratio_ = kRatios[i0] + (kRatios[i0 + 1] - kRatios[i0]) * f;
    // Centre = hard knee (the reference has none); clockwise adds up to 6 dB
    // of OverEasy soft knee.
    kneeDb_ = 12.0f * std::max(clampf(c.knee, 0.0f, 1.0f) - 0.5f, 0.0f);
    outputSmooth_.setTarget(
        dbToGain(-15.0f + 30.0f * clampf(c.output, 0.0f, 1.0f)));
    // Very gentle output-stage colour: the reference measures H3 near -66 dB
    // and H2 around -80 dB at working gain reduction, so the VCA stays clean.
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].set(5.0f, 20000.0f, 1.0f, 0.0035f);
    }
  }

  // Returns gain reduction in dB (>= 0).
  float process(float& left, float& right,
                const SidechainFrame& sc = {}) noexcept {
    const float dl = sc.active ? sc.left : left;
    const float dr = sc.active ? sc.right : right;
    const float rl = rms_[0].process(dl);
    const float rr = rms_[1].process(dr);
    // Stereo linked: both channels follow the louder RMS level.
    const float level = std::max(rl, rr);
    const float grDb = gainReductionDb(gainToDb(std::max(level, 1.0e-9f)),
                                       thresholdDb_, ratio_, kneeDb_);
    const float gain = dbToGain(-grDb) * outputSmooth_.next();
    left = stage_[0].process(left * gain);
    right = stage_[1].process(right * gain);
    return grDb;
  }

  void reset() noexcept {
    for (int ch = 0; ch < 2; ++ch) {
      rms_[ch].reset();
      stage_[ch].reset();
    }
  }

private:
  float sr_ = 48000.0f;
  Dbx160Controls controls_;
  float thresholdDb_ = -30.5f;
  float ratio_ = 3.9f;
  float kneeDb_ = 0.0f;
  Smoothed outputSmooth_;
  RmsDetector rms_[2];
  TransformerStage stage_[2];
};

} // namespace hdsp::modules::comp
