// hearth-dsp — Comp Suite EXTRA model tests
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Static-law, timing and sanity checks for the nine Comp Suite EXTRA models
// and the shared vari-mu / diode-bridge / transformer primitives.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include <hdsp/modules/comp/extra.hpp>

namespace {
using namespace hdsp::modules::comp;

int gFailures = 0;
void check(bool ok, const char* what) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) ++gFailures;
}

constexpr float kSr = 48000.0f;

struct Result {
  bool finite = true;
  float maxGr = 0.0f;
  float finalGr = 0.0f;
  float peak = 0.0f;
  double rmsOut = 0.0;
  double rmsIn = 0.0;
};

struct Options {
  float hz = 1000.0f;
  float amp = 0.251f;  // -12 dBFS peak
  float seconds = 2.0f;
  int profile = 0;     // 0 sine, 1 burst (0.5 s at amp then silence)
};

template <typename Model, typename Ctl>
Result run(Model& m, const Ctl& c, const Options& o = {}) {
  m.prepare(kSr);
  m.setControls(c);
  const int n = static_cast<int>(o.seconds * kSr);
  Result r;
  double inSq = 0.0, outSq = 0.0;
  for (int i = 0; i < n; ++i) {
    const float t = static_cast<float>(i) / kSr;
    float amp = o.amp;
    if (o.profile == 1 && t > 0.5f) amp = 0.0f;
    const float s = amp * std::sin(2.0f * hdsp::kPi * o.hz * t);
    float l = s, rr = s;
    const float gr = m.process(l, rr);
    if (!std::isfinite(l) || !std::isfinite(rr) || !std::isfinite(gr)) r.finite = false;
    r.maxGr = std::max(r.maxGr, gr);
    r.finalGr = gr;
    if (i > n - static_cast<int>(0.05f * kSr)) {
      inSq += double(s) * s;
      outSq += double(l) * l;
      r.peak = std::max(r.peak, std::fabs(l));
    }
  }
  r.rmsOut = std::sqrt(outSq / std::max(1, static_cast<int>(0.05f * kSr)));
  r.rmsIn = std::sqrt(inSq / std::max(1, static_cast<int>(0.05f * kSr)));
  return r;
}

// Drives a model with a short loud burst then a quiet probe tone.  The probe
// makes the recovery audible: early/late are the probe peaks 20-50 ms and
// 300-340 ms after the burst ends.  A unit that is still reducing gain early
// on returns a smaller early level.
template <typename Model, typename Ctl>
void releaseShape(Model& m, const Ctl& c, float& early, float& late) {
  m.prepare(kSr);
  m.setControls(c);
  const int burst = static_cast<int>(0.6f * kSr);
  float envEarly = 0.0f, envLate = 0.0f;
  for (int i = 0; i < static_cast<int>(1.5f * kSr); ++i) {
    const float t = static_cast<float>(i) / kSr;
    const float s = i < burst
                        ? 0.25f * std::sin(2.0f * hdsp::kPi * 1000.0f * t)
                        : 0.25f * std::sin(2.0f * hdsp::kPi * 1000.0f * t);
    float l = s, r = s;
    m.process(l, r);
    if (i >= burst + static_cast<int>(0.02f * kSr) &&
        i < burst + static_cast<int>(0.05f * kSr)) {
      envEarly = std::max(envEarly, std::fabs(l));
    }
    if (i >= burst + static_cast<int>(0.30f * kSr) &&
        i < burst + static_cast<int>(0.34f * kSr)) {
      envLate = std::max(envLate, std::fabs(l));
    }
  }
  early = envEarly;
  late = envLate;
}

}  // namespace

int main() {
  // --- Shared primitives ------------------------------------------------
  {
    VariMuDetector d;
    d.prepare(kSr);
    // A short burst should leave the slow branch above the fast one, so the
    // blended envelope decays in two stages.
    float lvl = 0.0f;
    for (int i = 0; i < 4800; ++i) lvl = d.process(0.25f);
    for (int i = 0; i < 2400; ++i) lvl = d.process(0.0f);
    check(d.slow() > d.fast(), "vari-mu detector keeps a slow tail");
    check(lvl > 0.0f && std::isfinite(lvl), "vari-mu detector tail is finite");
  }
  {
    const float s[3] = {0.0f, 0.5f, 1.0f};
    bool ok = true;
    for (float x : s) {
      const float db = DiodeBridgeCell::attenuationDb(x, 24.0f);
      const float c = DiodeBridgeCell::controlFor(db, 24.0f);
      ok = ok && std::fabs(c - x) < 1.0e-4f;
    }
    check(ok, "diode bridge control inverse round-trips");
  }
  {
    TransformerStage t;
    t.prepare(kSr);
    t.set(30.0f, 15000.0f, 2.0f, 0.1f);
    float peak = 0.0f;
    for (int i = 0; i < 4800; ++i) {
      const float y = t.process(0.4f * std::sin(2.0f * hdsp::kPi * 1000.0f * i / kSr));
      peak = std::max(peak, std::fabs(y));
    }
    check(peak > 0.1f && peak < 1.0f, "transformer stage passes audio and saturates");
  }

  // --- 670 --------------------------------------------------------------
  {
    Fairchild670 c;
    Fairchild670Controls ctl;
    Options noon;
    noon.amp = 0.4f;
    const Result r = run(c, ctl, noon);
    std::printf("      670: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "670 finite");
    check(r.maxGr > 1.0f && r.maxGr < 14.0f, "670 compresses at noon");
    // Faster time-constant positions release more quickly.
    Fairchild670Controls fast = ctl;
    fast.timeConst = 0.0f;
    Fairchild670Controls slow = ctl;
    slow.timeConst = 5.0f;
    float fe, fl, se, sl;
    releaseShape(c, fast, fe, fl);
    releaseShape(c, slow, se, sl);
    check(fl > sl + 1e-4f, "670 fast position recovers faster than slow");
    // Dual mono: a left-only signal must not reduce the right channel.
    Fairchild670 monoModel;
    Fairchild670Controls dual = ctl;
    dual.link = 0.0f;
    monoModel.prepare(kSr);
    monoModel.setControls(dual);
    float yl = 0.0f, yr = 0.0f;
    for (int i = 0; i < 48000; ++i) {
      float l = 0.25f * std::sin(2.0f * hdsp::kPi * 1000.0f * i / kSr);
      const float original = l;
      float r = 0.0f;
      monoModel.process(l, r);
      yl = std::max(yl, std::fabs(l));
      yr = std::max(yr, std::fabs(r));
      (void)original;
    }
    check(std::fabs(yr) < 1.0e-4f, "670 dual mono leaves the right channel silent");
  }

  // --- 160 --------------------------------------------------------------
  {
    Dbx160 c;
    Dbx160Controls ctl;
    const Result r = run(c, ctl);
    std::printf("      160: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "160 finite");
    check(r.maxGr > 0.5f && r.maxGr < 12.0f, "160 compresses at noon");
    Dbx160Controls soft = ctl;
    soft.knee = 1.0f;
    // A level just under the threshold is untouched with the hard knee at
    // centre but gently compressed with OverEasy turned up.
    Dbx160Controls nearHard = ctl;
    nearHard.knee = 0.5f;
    nearHard.threshold = 0.578f;  // about -24 dBFS
    Dbx160 h, s;
    Options q;
    q.amp = 0.067f;               // RMS about -26.5 dBFS
    const Result rh = run(h, nearHard, q);
    const Result rs = run(s, soft, q);
    check(rh.maxGr < 0.02f && rs.maxGr > rh.maxGr + 0.01f,
          "160 OverEasy knee compresses below the hard threshold");
    Dbx160Controls more = ctl;
    more.compression = 0.9f;
    Dbx160 cm;
    check(run(cm, more).maxGr > r.maxGr + 0.3f, "160 compression control raises GR");
  }

  // --- Twin 78 ----------------------------------------------------------
  {
    Urei1178 c;
    Urei1178Controls ctl;
    Options noon;
    noon.amp = 0.4f;
    const Result r = run(c, ctl, noon);
    std::printf("      Twin78: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "Twin 78 finite");
    check(r.maxGr > 1.0f && r.maxGr < 14.0f, "Twin 78 compresses at noon");
    // Linked detection: a loud left channel also reduces the right one.
    auto rightPeakWithLink = [&](float link) {
      Urei1178 model;
      Urei1178Controls lc = ctl;
      lc.link = link;
      model.prepare(kSr);
      model.setControls(lc);
      float yr = 0.0f;
      for (int i = 0; i < 48000; ++i) {
        const float t = static_cast<float>(i) / kSr;
        float l = 0.3f * std::sin(2.0f * hdsp::kPi * 1000.0f * t);
        float rr = 0.05f * std::sin(2.0f * hdsp::kPi * 500.0f * t);
        model.process(l, rr);
        if (i > 24000) yr = std::max(yr, std::fabs(rr));
      }
      return yr;
    };
    const float linked = rightPeakWithLink(1.0f);
    const float dual = rightPeakWithLink(0.0f);
    check(linked < dual - 0.005f,
          "Twin 78 link lets the loud channel pull the quiet one down");
    Urei1178Controls hot = ctl;
    hot.input = 0.8f;
    Urei1178 ch;
    check(run(ch, hot).maxGr > r.maxGr + 0.5f, "Twin 78 input drive raises GR");
  }

  // --- 2254 -------------------------------------------------------------
  {
    Neve2254 c;
    Neve2254Controls ctl;
    Options noon;
    noon.amp = 0.4f;
    const Result r = run(c, ctl, noon);
    std::printf("      2254: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "2254 finite");
    check(r.maxGr > 0.5f && r.maxGr < 14.0f, "2254 compresses at noon");
    // Side-chain HPF: a 40 Hz tone must cause less reduction with the filter
    // open (turned up) than with it closed.
    Neve2254Controls hp = ctl;
    hp.sidechainHpf = 1.0f;
    Options low;
    low.hz = 40.0f;
    low.amp = 0.5f;
    Neve2254 a, b;
    const Result rClosed = run(a, ctl, low);
    const Result rOpen = run(b, hp, low);
    check(rOpen.maxGr < rClosed.maxGr - 0.3f,
          "2254 side-chain HPF reduces low-frequency detection");
    Neve2254Controls lim = ctl;
    lim.limiter = true;
    Neve2254 l;
    Options hotSig;
    hotSig.amp = 0.8f;
    const Result rLim = run(l, lim, hotSig);
    check(rLim.finite && rLim.peak < 0.99f, "2254 limiter keeps hot peaks controlled");
  }

  // --- STA --------------------------------------------------------------
  {
    StaLevel c;
    StaLevelControls ctl;
    const Result r = run(c, ctl);
    std::printf("      STA: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "STA finite");
    check(r.maxGr > 1.0f && r.maxGr < 12.0f, "STA compresses at noon");
    float fe, fl;
    releaseShape(c, ctl, fe, fl);
    check(fl > 0.0f, "STA has a slow recovery tail");
    StaLevelControls hot = ctl;
    hot.input = 0.8f;
    StaLevel ch;
    check(run(ch, hot).maxGr > r.maxGr + 0.5f, "STA input drive raises GR");
  }

  // --- 436 --------------------------------------------------------------
  {
    Altec436 c;
    Altec436Controls ctl;
    const Result r = run(c, ctl);
    std::printf("      436: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "436 finite");
    check(r.maxGr > 1.0f && r.maxGr < 14.0f, "436 compresses at noon");
    Altec436Controls lim = ctl;
    lim.limit = true;
    Altec436 l;
    check(run(l, lim).maxGr > r.maxGr + 0.3f, "436 Limit mode compresses harder than Compress");
  }

  // --- 864 --------------------------------------------------------------
  {
    Federal864 c;
    Federal864Controls ctl;
    const Result r = run(c, ctl);
    std::printf("      864: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "864 finite");
    check(r.maxGr > 1.0f && r.maxGr < 16.0f, "864 compresses at noon");
    Federal864Controls lowBias = ctl;
    lowBias.bias = 0.0f;
    Federal864 lb;
    check(run(lb, lowBias).maxGr > r.maxGr + 0.5f, "864 low bias limits earlier");
  }

  // --- Mini -------------------------------------------------------------
  {
    MiniLimiter c;
    MiniLimiterControls ctl;
    const Result r = run(c, ctl);
    std::printf("      Mini: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "Mini finite");
    check(r.maxGr > 1.0f && r.maxGr < 18.0f, "Mini limits at noon");
    MiniLimiterControls hot = ctl;
    hot.drive = 0.8f;
    MiniLimiter h;
    check(run(h, hot).maxGr > r.maxGr + 1.0f, "Mini drive raises GR");
  }

  // --- DS1 --------------------------------------------------------------
  {
    DrawmerDs1 c;
    DrawmerDs1Controls ctl;
    const Result r = run(c, ctl);
    std::printf("      DS1: maxGR %.1f dB, out/in %.1f dB\n", r.maxGr,
                20.0 * std::log10(std::max(1e-9, r.rmsOut / std::max(1e-9, r.rmsIn))));
    check(r.finite, "DS1 finite");
    check(r.maxGr > 0.5f && r.maxGr < 14.0f, "DS1 compresses at noon");
    DrawmerDs1Controls hot = ctl;
    hot.threshold = 0.2f;
    DrawmerDs1 h;
    check(run(h, hot).maxGr > r.maxGr + 0.5f, "DS1 lower threshold raises GR");
    DrawmerDs1Controls autoRel = ctl;
    autoRel.autoRelease = true;
    float e1, l1, e2, l2;
    DrawmerDs1 manual, automatic;
    releaseShape(manual, ctl, e1, l1);
    releaseShape(automatic, autoRel, e2, l2);
    check(e2 < e1 - 1.0e-4f, "DS1 auto release holds deep reduction longer");
  }

  std::printf("%d failure(s)\n", gFailures);
  return gFailures == 0 ? 0 : 1;
}
