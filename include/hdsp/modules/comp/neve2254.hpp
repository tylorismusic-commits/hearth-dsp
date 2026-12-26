// hearth-dsp shared module — neve2254.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// "2254" — transformer-coupled diode-bridge compressor/limiter in the Neve
// 2254 family.
//
// The signal path is Class-A discrete through iron in and out, with a diode
// bridge as the gain element.  The side-chain is fed from the output
// (feedback), which is why the ratio control feels gentle at low settings and
// only firms up as the bridge is driven harder.  A separate fast limiter
// section catches peaks after the compressor; it is switchable here because
// some material wants the compressor alone.
//   * Threshold, Ratio (shared ladder), Attack 0.1-20 ms, Release 50 ms-3 s.
//   * Side-chain high-pass: 20 Hz fully anticlockwise, 120 Hz at noon, 400 Hz
//     fully clockwise (the console's usual 120 Hz setting).
//   * Make-up gain is applied before the transformer output stage so pushing
//     it also pushes the iron.
#include <algorithm>
#include <cmath>

#include "biquad.hpp"
#include "common.hpp"
#include "diode_bridge.hpp"
#include "transformer.hpp"

namespace hdsp::modules::comp {

struct Neve2254Controls {
  float threshold = 0.5f;    // 0..1 -> -40..-6 dBFS
  float ratio = 3.0f;        // shared ladder step 0..8
  float attack = 0.5f;       // 0..1 -> 0.1..20 ms
  float release = 0.5f;      // 0..1 -> 50 ms..3 s
  float makeup = 0.5f;       // 0..1 -> -12..+12 dB
  float sidechainHpf = 0.0f; // 0..1 -> 20..400 Hz
  bool limiter = false;      // fast limiter section
};

class Neve2254 {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    makeupSmooth_.setTime(15.0f, sr_);
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].prepare(sr_);
      bridge_[ch].prepare(sr_);
      scHp_[ch].reset();
    }
    limiterAttackK_ = timeCoeff(0.05f, sr_);
    limiterReleaseK_ = timeCoeff(60.0f, sr_);
    reset();
    setControls(controls_);
    makeupSmooth_.snap();
  }

  void setControls(const Neve2254Controls& c) noexcept {
    controls_ = c;
    thresholdDb_ = -40.0f + 34.0f * clampf(c.threshold, 0.0f, 1.0f);
    ratio_ = ratioFromStep(ratioStepFrom(c.ratio));
    attackK_ = timeCoeff(0.1f * std::pow(200.0f, clampf(c.attack, 0.0f, 1.0f)),
                         sr_);
    releaseK_ = timeCoeff(50.0f * std::pow(60.0f, clampf(c.release, 0.0f, 1.0f)),
                          sr_);
    makeupSmooth_.setTarget(
        dbToGain(24.0f * (clampf(c.makeup, 0.0f, 1.0f) - 0.5f)));
    hpfHz_ = 20.0f * std::pow(20.0f, clampf(c.sidechainHpf, 0.0f, 1.0f));
    for (int ch = 0; ch < 2; ++ch) {
      scHp_[ch].highPass(hpfHz_, 0.707f, sr_);
      // Marinair-style iron: low end held down to 30 Hz, top a little rolled
      // at 16 kHz, with a modest amount of core colour.
      stage_[ch].set(30.0f, 16000.0f, 1.05f, 0.035f);
    }
    limiter_ = c.limiter;
  }

  // Returns total gain reduction in dB (>= 0).
  float process(float& left, float& right,
                const SidechainFrame& sc = {}) noexcept {
    // Feedback detection: the bridge rectifier reads the previous output.
    float detL = sc.active ? sc.left : prevL_;
    float detR = sc.active ? sc.right : prevR_;
    if (hpfHz_ > 25.0f) {
      detL = scHp_[0].process(detL);
      detR = scHp_[1].process(detR);
    }
    const float level = std::max(std::fabs(detL), std::fabs(detR));
    const float k = level > env_ ? attackK_ : releaseK_;
    env_ += (level - env_) * (1.0f - k);

    // Feedback loop: the static curve the loop settles on is ratio:1.  Solve
    // the fixed point directly so the diode cell is driven with the actual
    // attenuation rather than a feed-forward estimate.
    const float over = std::max(gainToDb(std::max(env_, 1.0e-9f)) - thresholdDb_,
                                0.0f);
    const float slope = 1.0f - 1.0f / std::max(ratio_, 1.0f);
    float grDb = slope * over / std::max(1.0f + slope, 0.001f);
    // Smooth knee around the threshold so the feedback loop does not chatter
    // as the signal crosses it.
    const float knee = 3.0f;
    const float envDb = gainToDb(std::max(env_, 1.0e-9f));
    const float overKnee = envDb - thresholdDb_;
    if (overKnee <= 0.5f * knee && overKnee > -0.5f * knee) {
      const float t = overKnee + 0.5f * knee;
      grDb = slope * (t * t / (2.0f * knee)) / (1.0f + slope);
    }
    grDb = std::min(grDb, 36.0f);

    const float makeup = makeupSmooth_.next();
    const float control = DiodeBridgeCell::controlFor(grDb, 24.0f);
    // A bridge under bias conducts more: heavier reduction adds diode
    // saturation on top of the gain change.
    const float drive = 1.15f + 0.05f * grDb;
    float yl = bridge_[0].process(0, left, control, 24.0f, drive);
    float yr = bridge_[1].process(1, right, control, 24.0f, drive);
    float limDb = 0.0f;
    if (limiter_) {
      const float peak = std::max(std::fabs(yl), std::fabs(yr));
      const float lk = peak > limEnv_ ? limiterAttackK_ : limiterReleaseK_;
      limEnv_ += (peak - limEnv_) * (1.0f - lk);
      const float overL = gainToDb(std::max(limEnv_, 1.0e-9f)) - kLimiterDb;
      limDb = std::max(overL, 0.0f);
      const float lg = dbToGain(-limDb);
      yl *= lg;
      yr *= lg;
    }
    // Make-up is an output-stage gain, so pushing it also pushes the output
    // iron (the limiter above works on the pre-make-up level, like the
    // switchable limiter section sitting ahead of it).
    yl = stage_[0].process(yl * makeup);
    yr = stage_[1].process(yr * makeup);
    left = yl;
    right = yr;
    prevL_ = yl;
    prevR_ = yr;
    return grDb + limDb;
  }

  void reset() noexcept {
    env_ = 0.0f;
    limEnv_ = 0.0f;
    prevL_ = 0.0f;
    prevR_ = 0.0f;
    for (int ch = 0; ch < 2; ++ch) {
      stage_[ch].reset();
      bridge_[ch].reset();
      scHp_[ch].reset();
    }
  }

private:
  static constexpr float kLimiterDb = -6.0f;

  float sr_ = 48000.0f;
  Neve2254Controls controls_;
  float thresholdDb_ = -23.0f;
  float ratio_ = 4.0f;
  float attackK_ = 0.0f;
  float releaseK_ = 0.0f;
  float hpfHz_ = 20.0f;
  bool limiter_ = false;
  float env_ = 0.0f;
  float limEnv_ = 0.0f;
  float prevL_ = 0.0f;
  float prevR_ = 0.0f;
  float limiterAttackK_ = 0.0f;
  float limiterReleaseK_ = 0.0f;
  Smoothed makeupSmooth_;
  Biquad scHp_[2];
  DiodeBridgeCell bridge_[2];
  TransformerStage stage_[2];
};

} // namespace hdsp::modules::comp
