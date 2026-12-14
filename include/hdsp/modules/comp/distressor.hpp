// hearth-dsp shared module — distressor.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cmath>

#include "common.hpp"
#include "controls.hpp"

namespace hdsp::modules::comp {

// Feed-forward compressor with a fixed threshold, input-driven, in the style
// of the Distressor family.  Input drives the signal into the threshold, the
// ratio is a set of steps up to a 20:1 "nuke" setting, and the distortion
// selector adds even-order, odd-order, or hard-clip colour after the gain
// stage.  Distortion increases with gain reduction, as on the hardware.
class Distressor {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate;
    for (int ch = 0; ch < 2; ++ch) {
      sidechain_[ch].reset();
    }
    inputSmooth_.setTime(25.0f, sr_);
    inputSmooth_.reset(dbToGain(-80.0f));
    for (int ch = 0; ch < 2; ++ch) {
      dcLp_[ch].set(18.0f, sr_);
      dcLp_[ch].reset();
    }
    env_ = 0.0f;
    distPeak_ = 0.0f;
    setControls(controls_);
  }

  void setControls(const Controls& c) noexcept {
    controls_ = c;
    // The Input knob is the drive control.  Its travel follows the measured
    // reference taper, neutral at 0.6 like the other models in the suite.
    const float drive = clampf(c.input, 0.0f, 1.0f);
    inputSmooth_.setTarget(dbToGain(xpressInputDb(drive)));

    const int step = ratioStepFrom(c.ratio);
    // Compressor-family ratio bank: 1:1, 2, 3, 4, 6, 10, 20, MAX (20), with
    // the extra top step still acting as the extra-fast "nuke" position.
    static constexpr float kXpressRatios[9] = {1.0f,  2.0f,  3.0f,
                                               4.0f,  6.0f,  10.0f,
                                               20.0f, 20.0f, 30.0f};
    ratio_ = kXpressRatios[std::min(std::max(step, 0), 8)];
    nuke_ = step >= 8;

    attackMs_ = 0.1f * std::pow(500.0f, clampf(c.attack, 0.0f, 1.0f));
    releaseMs_ = 50.0f * std::pow(60.0f, clampf(c.release, 0.0f, 1.0f));
    if (nuke_) {
      attackMs_ *= 0.5f;
    }
    attackCoeff_ = timeCoeff(attackMs_, sr_);
    releaseCoeff_ = timeCoeff(releaseMs_, sr_);

    distortion_ = static_cast<int>(std::round(clampf(c.distortion, 0.0f, 1.0f) * 3.0f));
    outputGain_ = dbToGain(-12.0f + 24.0f * clampf(c.output, 0.0f, 1.0f));

    const float hpf = clampf(c.sidechainHpf, 0.0f, 1.0f);
    sidechainOn_ = hpf > 0.01f;
    if (sidechainOn_) {
      const float cutoff = 20.0f * std::pow(20.0f, hpf);
      for (auto& f : sidechain_) {
        f.set(cutoff, sr_);
      }
    }
  }

  // Processes one stereo frame in place.  Returns gain reduction in dB (>= 0).
  float process(float& left, float& right,
                const SidechainFrame& sc = {}) noexcept {
    const float inputGain = inputSmooth_.next();
    float inL = left * inputGain;
    float inR = right * inputGain;

    // How hard the input is driven decides how hard the distortion bites.
    const float inPeak = std::max(std::fabs(inL), std::fabs(inR));
    const float amount = clampf((gainToDb(inPeak) + 45.0f) / 35.0f, 0.0f, 1.0f);

    float detL = sc.active ? sc.left : inL;
    float detR = sc.active ? sc.right : inR;
    if (sidechainOn_) {
      detL = sidechain_[0].process(detL);
      detR = sidechain_[1].process(detR);
    }
    const float peak = std::max(std::fabs(detL), std::fabs(detR));
    if (peak > env_) {
      env_ = attackCoeff_ * env_ + (1.0f - attackCoeff_) * peak;
    } else {
      env_ = releaseCoeff_ * env_ + (1.0f - releaseCoeff_) * peak;
    }

    constexpr float kThresholdDb = -27.0f;
    constexpr float kKneeDb = 2.0f;
    const float grDb =
        gainReductionDb(gainToDb(env_), kThresholdDb, ratio_, kKneeDb);
    const float gain = dbToGain(-grDb);

    // The reference applies distortion after the gain cell (its DIST block
    // runs at the signal output), so it shapes the compressed signal.
    float outL = inL * gain;
    float outR = inR * gain;
    const float postPeak = std::max(std::fabs(outL), std::fabs(outR));
    const float pkCoef = postPeak > distPeak_ ? 0.08f : 0.0008f;
    distPeak_ += (postPeak - distPeak_) * pkCoef;
    const float distA = std::max(distPeak_, 1.0e-5f);
    const float modeLevelDb = gainToDb(std::max(env_, 1.0e-6f));
    outL = distort(outL, 0, amount, modeLevelDb, distA);
    outR = distort(outR, 1, amount, modeLevelDb, distA);
    // DC removal: the asymmetric modes offset the stage on low transients.
    outL -= dcLp_[0].process(outL);
    outR -= dcLp_[1].process(outR);
    left = outL * outputGain_;
    right = outR * outputGain_;
    return std::max(grDb, 0.0f);
  }

  void reset() noexcept {
    for (int ch = 0; ch < 2; ++ch) {
      sidechain_[ch].reset();
      dcLp_[ch].reset();
    }
    env_ = 0.0f;
    distPeak_ = 0.0f;
  }

private:
  // Measured input-gain taper of the reference compressor, in dB relative to
  // its neutral 0.6 position.
  static float xpressInputDb(float v) noexcept {
    static constexpr float kPos[] = {0.0f, 0.05f, 0.1f, 0.2f, 0.3f, 0.4f,
                                     0.5f, 0.6f,  0.7f, 0.8f, 0.9f, 1.0f};
    static constexpr float kDb[] = {-47.97f, -31.80f, -25.80f, -15.94f,
                                    -11.40f, -8.90f,  -5.42f,  0.0f,
                                    4.06f,   7.71f,   11.63f,  13.80f};
    constexpr int n = static_cast<int>(sizeof(kPos) / sizeof(kPos[0]));
    for (int i = 1; i < n; ++i) {
      if (v <= kPos[i]) {
        const float t = (v - kPos[i - 1]) / (kPos[i] - kPos[i - 1]);
        return kDb[i - 1] + t * (kDb[i] - kDb[i - 1]);
      }
    }
    return kDb[n - 1];
  }

  // Distortion is deliberately conservative.  The reference implementation
  // blends in a flattened copy (x^0.04), which is full-on at any level and
  // sounds synthetic; these are level-scaled waveshapers instead.
  static float smoothStep(float t) noexcept {
    t = std::min(std::max(t, 0.0f), 1.0f);
    return t * t * (3.0f - 2.0f * t);
  }

  // Activation curves measured from the reference's distortion modes.  They
  // are driven by the pre-gain-cell peak envelope in dBFS.
  static float table(const float* x, const float* y, int n, float v) noexcept {
    if (v <= x[0]) return y[0];
    for (int i = 1; i < n; ++i) {
      if (v <= x[i]) {
        const float t = (v - x[i - 1]) / (x[i] - x[i - 1]);
        return y[i - 1] + t * (y[i] - y[i - 1]);
      }
    }
    return y[n - 1];
  }

  static float activation2(float db) noexcept {
    static constexpr float kX[] = {-30.0f, -25.0f, -21.0f, -18.5f, -17.0f,
                                   -14.0f, -12.0f, -9.0f, -6.0f, 6.0f};
    static constexpr float kY[] = {0.0f, 0.004f, 0.15f, 0.62f, 0.72f,
                                   0.93f, 0.98f, 1.0f, 1.0f, 1.0f};
    return table(kX, kY, 10, db);
  }

  static float activation3(float db) noexcept {
    static constexpr float kX[] = {-30.0f, -23.0f, -18.0f, -15.0f, -12.0f,
                                   -9.0f, -7.0f, -3.0f, 0.0f, 6.0f};
    static constexpr float kY[] = {0.06f, 0.15f, 0.12f, 0.16f, 0.54f,
                                   0.95f, 1.0f, 1.0f, 1.0f, 1.0f};
    return table(kX, kY, 10, db);
  }

  // Normalised asymmetric soft shaper: keeps unity small-signal gain and
  // leaves the wave shape (hence THD) fixed as the level changes.
  static float normalizedShape(float u, float k, float bias) noexcept {
    const float tb = std::tanh(bias);
    return (std::tanh(k * u + bias) - tb) / (k * (1.0f - tb * tb));
  }

  float distort(float x, int ch, float amount, float levelDb,
                float A) noexcept {
    (void)ch;
    if (distortion_ == 3) {
      const float drive = 1.0f + 2.5f * amount;
      return std::tanh(x * drive) / drive;
    }
    // Faint odd-order colour that grows with level, like the reference's
    // clean audio path; unity at small signals.  The distortion modes blend
    // into this rather than jumping between unrelated tones.
    const float base = cleanColor(x);
    if (distortion_ == 1) {  // Dist 2: strong even-order plateau
      const float w = activation2(levelDb);
      if (w <= 0.0f) return base;
      const float u = std::min(std::max(x / A, -1.5f), 1.5f);
      const float wet = A * normalizedShape(u, 0.10f, 0.26f);
      return base + w * (wet - base);
    }
    if (distortion_ == 2) {  // Dist 3: mixed even/odd, level preserved
      const float w = activation3(levelDb);
      if (w <= 0.0f) return base;
      const float u = std::min(std::max(x / A, -1.5f), 1.5f);
      const float wet = A * normalizedShape(u, 0.32f, 0.05f);
      return base + w * (wet - base);
    }
    return base;
  }

  static float cleanColor(float x) noexcept {
    constexpr float k = 1.5f;
    constexpr float bias = 0.004f;
    const float tb = std::tanh(bias);
    return (std::tanh(k * x + bias) - tb) / (k * (1.0f - tb * tb));
  }

  float sr_ = 48000.0f;
  Controls controls_;

  float ratio_ = 4.0f;
  bool nuke_ = false;
  float attackMs_ = 1.0f;
  float releaseMs_ = 100.0f;
  float attackCoeff_ = 0.0f;
  float releaseCoeff_ = 0.0f;
  int distortion_ = 0;
  float outputGain_ = 1.0f;
  bool sidechainOn_ = false;
  float env_ = 0.0f;
  HighPass2 sidechain_[2];
  OnePoleLP dcLp_[2];
  float distPeak_ = 0.0f;
  Smoothed inputSmooth_;
};

} // namespace hdsp::modules::comp
