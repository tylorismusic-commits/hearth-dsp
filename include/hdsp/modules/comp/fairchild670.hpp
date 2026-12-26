// hearth-dsp shared module — fairchild670.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "670" — stereo variable-mu tube limiter in the Fairchild 670 family.
//
// Circuit notes (the parts that shape the sound):
//   * A pair of remote-cutoff tubes works push-pull as the gain element; their
//     shared cathode current is controlled by a bridge rectifier fed from the
//     side-chain amplifier, so gain falls as the control voltage rises.
//   * The six-position time-constant switch leaves attack fast (~1 ms) and
//     changes the release, from about 100 ms (positions 1-2) through 0.3 s,
//     0.9 s and 1.6 s to a slow, two-stage tail on position 6 (about 1 s to
//     63% recovery and 8 s to full recovery).
//   * The two channels can be independent (dual mono) or linked so both
//     follow the louder channel; the link control crossfades between them.
//   * Input and interstage transformers set the low and high corners and add
//     a little core colour.  The push-pull output cancels most even-order
//     distortion, so the bias here is small and odd-order colour dominates.
#include <algorithm>
#include <cmath>

#include "common.hpp"
#include "transformer.hpp"
#include "vari_mu.hpp"

namespace hdsp::modules::comp {

struct Fairchild670Controls {
  float input = 0.5f;      // 0..1 -> -12..+12 dB into the side-chain and tubes
  float threshold = 0.5f;  // 0..1 -> -24..0 dBFS
  float timeConst = 2.0f;  // 0..5, six-position switch
  float link = 1.0f;       // 0 dual mono, 1 stereo linked
  float output = 0.5f;     // 0..1 -> -12..+12 dB trim
};

class Fairchild670 {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    inputSmooth_.setTime(15.0f, sr_);
    outputSmooth_.setTime(15.0f, sr_);
    for (int ch = 0; ch < 2; ++ch) {
      det_[ch].prepare(sr_);
      stage_[ch].prepare(sr_);
    }
    reset();
    setControls(controls_);
    inputSmooth_.snap();
    outputSmooth_.snap();
  }

  // Calibrated against IK Multimedia's T-RackS VC-670 (six-position time
  // constant, input gain, threshold, output trim), using the same test
  // signals as tools/ref_tune.py.
  void setControls(const Fairchild670Controls& c) noexcept {
    controls_ = c;
    const float in = clampf(c.input, 0.0f, 1.0f);
    const float th = clampf(c.threshold, 0.0f, 1.0f);
    // Input gain: -10 dB .. +10 dB, matching the reference's quiet-level gain.
    inputSmooth_.setTarget(dbToGain(20.0f * in - 10.0f));
    // Output trim: -15 dB .. +15 dB.
    outputSmooth_.setTarget(dbToGain(30.0f * (clampf(c.output, 0.0f, 1.0f) - 0.5f)));
    // Threshold follows the reference: higher Threshold knob = lower
    // threshold (more compression), and higher Input feeds the side-chain.
    thresholdDb_ = 2.95f - 5.0f * in - 23.5f * th;
    // Static slope rises gently with the Threshold setting (about 3.6:1 at
    // 0.3 up to 5.9:1 at 0.7), with a 6 dB soft knee.
    const float slope = std::clamp(0.64f + 0.28f * th, 0.55f, 0.86f);
    ratio_ = 1.0f / (1.0f - slope);
    link_ = clampf(c.link, 0.0f, 1.0f);

    // Six-position time-constant switch.  Attack is fast in every position;
    // release runs from ~100 ms (positions 1-2) through ~0.3 s, ~0.9 s and
    // ~1.6 s to position 6's slow tail (about 1 s to 63%, 8 s to full).
    static constexpr float kAttackMs[6] = {0.3f, 0.3f, 0.3f, 0.3f, 0.3f, 0.3f};
    static constexpr float kFastMs[6] = {50.0f, 50.0f, 200.0f, 800.0f,
                                         1500.0f, 150.0f};
    static constexpr float kTail[6] = {3.0f, 3.0f, 2.0f, 1.125f, 1.15f, 23.0f};
    static constexpr float kWeight[6] = {0.5f, 0.5f, 0.35f, 0.5f, 0.5f, 0.55f};
    const int tc = std::clamp(static_cast<int>(std::lround(c.timeConst)), 0, 5);
    for (int ch = 0; ch < 2; ++ch) {
      det_[ch].set(kAttackMs[tc], kFastMs[tc], kWeight[tc], kTail[tc]);
    }
    // The reference is very clean (H2 below -55 dB, H3 below -65 dB at
    // working gain reduction), so the iron colour stays subtle.
    const float drive = 0.10f + 0.06f * in;
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].set(25.0f, 14000.0f, drive, 0.045f);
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

    const float envL = det_[0].process(link_ * loud + (1.0f - link_) * lvlL);
    const float envR = det_[1].process(link_ * loud + (1.0f - link_) * lvlR);
    const float grL = gainReductionDb(gainToDb(std::max(envL, 1.0e-9f)),
                                      thresholdDb_, ratio_, 6.0f);
    const float grR = gainReductionDb(gainToDb(std::max(envR, 1.0e-9f)),
                                      thresholdDb_, ratio_, 6.0f);

    // Push-pull output: little bias, so the colour is mostly odd-order.
    float yl = stage_[0].process(xl * dbToGain(-grL));
    float yr = stage_[1].process(xr * dbToGain(-grR));
    const float out = outputSmooth_.next();
    left = yl * out;
    right = yr * out;
    return std::max(grL, grR);
  }

  void reset() noexcept {
    for (int ch = 0; ch < 2; ++ch) {
      det_[ch].reset();
      stage_[ch].reset();
    }
  }

private:
  float sr_ = 48000.0f;
  Fairchild670Controls controls_;
  float thresholdDb_ = -17.0f;
  float ratio_ = 4.5f;
  float link_ = 1.0f;
  Smoothed inputSmooth_;
  Smoothed outputSmooth_;
  VariMuDetector det_[2];
  TransformerStage stage_[2];
};

} // namespace hdsp::modules::comp
