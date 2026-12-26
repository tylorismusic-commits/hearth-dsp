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

  // Ballpark-tuned against the compressor section of IK Multimedia's British
  // Channel (a 2254-style dynamics section): threshold maps the reference's
  // +10..-20 dB scale onto roughly +0.5..-29.5 dBFS, the effective static
  // ratio is gentler than the shared ladder suggests (about 2:1 at the 4:1
  // position and 2.9:1 at 8:1, as measured), attack runs 1-100 ms (the
  // reference's normal attack is around 60 ms, its Fast switch around 1 ms),
  // and release is calibrated to the measured 63%-recovery times.
  void setControls(const Neve2254Controls& c) noexcept {
    controls_ = c;
    thresholdDb_ = 3.3f - 30.0f * clampf(c.threshold, 0.0f, 1.0f);
    ratio_ = ratioFromStep(ratioStepFrom(c.ratio));
    attackK_ = timeCoeff(1.0f * std::pow(100.0f, clampf(c.attack, 0.0f, 1.0f)),
                         sr_);
    releaseK_ = timeCoeff(15.0f * std::pow(18.0f, clampf(c.release, 0.0f, 1.0f)),
                          sr_);
    makeupSmooth_.setTarget(
        dbToGain(24.0f * (clampf(c.makeup, 0.0f, 1.0f) - 0.5f)));
    hpfHz_ = 20.0f * std::pow(20.0f, clampf(c.sidechainHpf, 0.0f, 1.0f));
    for (int ch = 0; ch < 2; ++ch) {
      scHp_[ch].highPass(hpfHz_, 0.707f, sr_);
      // The reference's dynamics are very clean (H3 near -70 dB, almost no
      // second harmonic), so the iron and diode colour stay subtle.
      stage_[ch].set(30.0f, 16000.0f, 0.2f, 0.0008f);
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

    // The detector reads the output (feedback), so the loop is solved at
    // its fixed point here.  Effective static slope from the measured
    // reference curve: ~0.42 at 2:1, ~0.50 at 4:1, ~0.66 at 8:1, capped at
    // 0.8.  A small 3 dB knee rounds the threshold.
    const float envDb = gainToDb(std::max(env_, 1.0e-9f));
    const float eff = std::min(0.34f + 0.04f * ratio_, 0.80f);
    // Feedback loop: a forward slope s settles at s/(1+s), so the forward
    // slope is raised to eff/(1-eff) to land on the measured curve.
    const float forward = eff / (1.0f - eff);
    const float overKnee = envDb - thresholdDb_;
    float grDb = forward * std::max(overKnee, 0.0f);
    const float knee = 3.0f;
    if (overKnee <= 0.5f * knee && overKnee > -0.5f * knee) {
      const float t = overKnee + 0.5f * knee;
      grDb = eff * (t * t / (2.0f * knee));
    }
    grDb = std::min(grDb, 36.0f);

    const float makeup = makeupSmooth_.next();
    const float control = DiodeBridgeCell::controlFor(grDb, 24.0f);
    // A bridge under bias conducts more: heavier reduction adds diode
    // saturation on top of the gain change.
    const float drive = 0.08f + 0.008f * grDb;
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
