// hearth-dsp — Channel 4 Comp (console channel VCA compressor)
// SPDX-License-Identifier: GPL-3.0-or-later
//
// The compressor half of a classic large-format console channel dynamics
// section: stereo-linked feed-forward VCA with a soft knee, an RMS-weighted
// detector, continuous 1:1 .. infinity:1 ratio, +4 .. -26 dB threshold,
// 0.1 .. 4 s release (normal or REL automatic release) and a fixed normal /
// FAST ATTK attack pair.  It has no make-up amplifier, as on the console
// channel strip: level is restored on the channel output fader.  A touch of
// VCA colour sits on the gain cell.
#pragma once

#include <algorithm>
#include <cmath>

#include <hdsp/adaa.hpp>
#include <hdsp/db.hpp>
#include <hdsp/util.hpp>

namespace hdsp::modules {

struct Channel4CompControls {
  float ratio = 0.75f;       // 0..1 slope: 0 = 1:1, 1 = infinity:1
  float threshold = 0.5f;    // 0..1 -> +4 .. -26 dB
  float release = 0.5f;      // 0..1 -> 0.1 .. 4 s (log)
  bool fastAttack = false;   // FAST ATTK (3 ms instead of normal 30 ms)
  bool autoRelease = false;  // REL: program-dependent automatic release
  bool enabled = true;       // COMP IN
  float makeup = 0.5f;       // 0.5 = unity (not exposed on the console)
};

class Channel4Comp {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    rmsCoeff_ = hdsp::timeCoeff(2.0f, sr_);
    holdSamples_ = std::max(1, static_cast<int>(0.002f * sr_));
    reset();
    setControls(controls_);
  }

  void setControls(const Channel4CompControls& c) noexcept {
    controls_ = c;
    thresholdDb_ = 4.0f - 30.0f * hdsp::clampf(c.threshold, 0.0f, 1.0f);
    slope_ = hdsp::clampf(c.ratio, 0.0f, 1.0f);
    releaseMs_ = 100.0f * std::pow(40.0f, hdsp::clampf(c.release, 0.0f, 1.0f));
    attackMs_ = c.fastAttack ? 3.0f : 30.0f;
    attackCoeff_ = hdsp::timeCoeff(attackMs_, sr_);
    releaseCoeff_ = hdsp::timeCoeff(releaseMs_, sr_);
    autoRelease_ = c.autoRelease;
    enabled_ = c.enabled;
    makeupGain_ = hdsp::dbToGain(
        20.0f * (hdsp::clampf(c.makeup, 0.0f, 1.0f) - 0.5f));
  }

  // Processes one stereo frame in place.  Returns gain reduction in dB (>= 0).
  float process(float& left, float& right) noexcept {
    if (!enabled_) {
      lastGrDb_ = 0.0f;
      return 0.0f;
    }
    const float dryL = left;
    const float dryR = right;

    // Stereo-linked RMS-weighted detector.
    const float peak = std::max(std::fabs(dryL), std::fabs(dryR));
    rms_ += (peak * peak - rms_) * (1.0f - rmsCoeff_);
    const float level = std::sqrt(std::max(rms_, 0.0f));

    // Attack, short hold, then release (manual or REL automatic).
    if (level > env_) {
      env_ = attackCoeff_ * env_ + (1.0f - attackCoeff_) * level;
      hold_ = holdSamples_;
    } else if (hold_ > 0) {
      --hold_;
    } else {
      float ms = releaseMs_;
      if (autoRelease_) {
        // Program-dependent release: quicker while the reduction is light,
        // slower as it deepens.
        const float over = hdsp::clampf(
            (hdsp::gainToDb(std::max(env_, 1.0e-6f)) - thresholdDb_) / 20.0f,
            0.0f, 1.0f);
        ms = 150.0f + 1200.0f * over;
      }
      const float coeff = hdsp::timeCoeff(ms, sr_);
      env_ = coeff * env_ + (1.0f - coeff) * level;
    }

    // Soft-knee gain computer on the envelope in dB.
    const float levelDb = hdsp::gainToDb(std::max(env_, 1.0e-6f));
    const float over = levelDb - thresholdDb_;
    const float halfKnee = kKneeDb * 0.5f;
    float gr = 0.0f;
    if (over >= halfKnee) {
      gr = over * slope_;
    } else if (over > -halfKnee) {
      const float t = over + halfKnee;
      gr = slope_ * t * t / (2.0f * kKneeDb);
    }
    gr = std::max(gr, 0.0f);

    // VCA gain cell with a little colour.
    const float gain = hdsp::dbToGain(-gr) * makeupGain_;
    const float yl = shaper_[0].process(dryL * gain, 1.25f, 0.07f);
    const float yr = shaper_[1].process(dryR * gain, 1.25f, 0.07f);
    left = std::isfinite(yl) ? yl : 0.0f;
    right = std::isfinite(yr) ? yr : 0.0f;
    lastGrDb_ = gr;
    return gr;
  }

  void reset() noexcept {
    rms_ = 0.0f;
    env_ = 0.0f;
    hold_ = 0;
    shaper_[0].reset();
    shaper_[1].reset();
    lastGrDb_ = 0.0f;
  }

  int latencySamples() const noexcept { return 0; }
  float lastGrDb() const noexcept { return lastGrDb_; }

private:
  static constexpr float kKneeDb = 7.0f;

  float sr_ = 48000.0f;
  Channel4CompControls controls_;
  float thresholdDb_ = -11.0f;
  float slope_ = 0.75f;
  float releaseMs_ = 632.0f;
  float attackMs_ = 30.0f;
  float attackCoeff_ = 0.0f;
  float releaseCoeff_ = 0.0f;
  float rmsCoeff_ = 0.0f;
  float makeupGain_ = 1.0f;
  bool autoRelease_ = false;
  bool enabled_ = true;
  int holdSamples_ = 0;
  float rms_ = 0.0f;
  float env_ = 0.0f;
  int hold_ = 0;
  float lastGrDb_ = 0.0f;
  hdsp::AsymShaper shaper_[2];
};

} // namespace hdsp::modules
