// hearth-dsp shared module — diode_bridge.hpp
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Diode-bridge gain cell, the heart of the class-A British compressors.
// A bridge of four diodes sits between the audio path and ground.  Bias
// current through the bridge sets the diode's dynamic resistance, which shunts the
// signal; more bias means more attenuation.  The same current also limits how
// much signal the bridge can pass before it conducts on its own, so a cell
// that is reducing gain also colours more heavily.  That coupling is what
// gives these units their "iron and diodes" thickness under load.
#pragma once

#include <algorithm>
#include <cmath>

#include "common.hpp"

namespace hdsp::modules::comp {

class DiodeBridgeCell {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    reset();
  }

  void reset() noexcept {
    for (auto& s : shaper_) {
      s.reset();
    }
  }

  // Smoothstepped attenuation: quiet and clean at low control values, then
  // the bridge takes hold quickly as bias approaches maximum.
  static float attenuationDb(float control, float maxDb) noexcept {
    const float c = clampf(control, 0.0f, 1.0f);
    const float shaped = c * c * (3.0f - 2.0f * c);
    return std::max(maxDb, 0.0f) * shaped;
  }

  // x: sample, control 0..1, maxDb the bridge's full attenuation, drive >= 1
  // increases the diode conduction (symmetric, so odd harmonics dominate).
  inline float process(int channel, float x, float control, float maxDb,
                       float drive) noexcept {
    const float att = attenuationDb(control, maxDb);
    const float g = dbToGain(-att);
    // The bridge is AC-coupled and symmetric; a zero-bias tanh shaper gives
    // the soft odd-order conduction curve of a matched quad.
    const float k = std::max(drive, 0.0f);
    if (k < 1.0e-4f) {
      return x * g;
    }
    return shaper_[channel].process(x * g, k, 0.0f);
  }

  // Linear gain the cell applies for a control value (useful to callers that
  // want to apply their own make-up ahead of the diode conduction).
  static float gainFor(float control, float maxDb) noexcept {
    return dbToGain(-attenuationDb(control, maxDb));
  }

  // Inverse of attenuationDb: the control value that produces attDb of
  // attenuation.  Uses the closed-form inverse of the smoothstep.
  static float controlFor(float attDb, float maxDb) noexcept {
    if (maxDb <= 0.0f) {
      return 0.0f;
    }
    const float s = clampf(attDb / maxDb, 0.0f, 1.0f);
    const float c = 0.5f - std::sin(std::asin(1.0f - 2.0f * s) / 3.0f);
    return clampf(c, 0.0f, 1.0f);
  }

private:
  float sr_ = 48000.0f;
  AsymShaper shaper_[2];
};

} // namespace hdsp::modules::comp
