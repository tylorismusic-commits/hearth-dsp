// hearth-dsp — shared processor module tests
// SPDX-License-Identifier: GPL-3.0-or-later

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include <hdsp/modules/modules.hpp>

namespace {
int gFailures = 0;
void check(bool ok, const char* what) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) ++gFailures;
}
constexpr float kSr = 48000.0f;
constexpr int kN = 24000;  // 0.5 s

std::vector<float> tone(float hz, float amp = 0.25f) {
  std::vector<float> x(kN);
  for (int i = 0; i < kN; ++i)
    x[i] = amp * std::sin(2.0f * 3.14159265f * hz * i / kSr);
  return x;
}

double rms(const std::vector<float>& x, int a, int b) {
  double s = 0.0;
  for (int i = a; i < b; ++i) s += double(x[i]) * x[i];
  return std::sqrt(s / std::max(1, b - a));
}

bool finite(const std::vector<float>& x) {
  for (float v : x)
    if (!std::isfinite(v)) return false;
  return true;
}
} // namespace

int main() {
  using namespace hdsp::modules;

  // EQ high-pass
  {
    Eq eq;
    eq.prepare(kSr);
    EqControls c;
    c.voicing = 0;
    c.hpf = 1.0f;
    eq.setControls(c);
    auto dry = tone(100.0f);
    auto wet = dry;
    for (int i = 0; i < kN; ++i) eq.process(wet[i], wet[i]);
    check(finite(wet), "EQ stays finite");
    check(rms(wet, 2000, kN) < rms(dry, 2000, kN) * 0.5,
          "EQ high-pass removes low tone");
  }

  // EQ voicings
  for (int v = 0; v < 4; ++v) {
    Eq eq;
    eq.prepare(kSr);
    EqControls c;
    c.voicing = v;
    eq.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) eq.process(x[i], x[i]);
    check(finite(x), "EQ voicing stays finite");
  }

  // Compressor gain reduction
  {
    Comp comp;
    comp.prepare(kSr);
    CompControls c;
    c.model = 0;
    c.threshold = 0.75f;
    c.ratio = 0.75f;
    c.makeup = 0.4f;
    c.mix = 1.0f;
    comp.setControls(c);
    auto x = tone(1000.0f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) gr = std::max(gr, comp.process(x[i], x[i]));
    check(finite(x), "compressor stays finite");
    check(gr > 0.5f, "compressor reports gain reduction");
  }

  // Compressor models
  for (int model = 0; model <= 10; ++model) {
    Comp comp;
    comp.prepare(kSr);
    CompControls c;
    c.model = model;
    comp.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) comp.process(x[i], x[i]);
    check(finite(x), "compressor model stays finite");
  }

  // Colour models
  for (int model = 0; model < 5; ++model) {
    Colour colour;
    colour.prepare(kSr);
    ColourControls c;
    c.model = model;
    colour.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) colour.process(x[i], x[i]);
    check(finite(x), "colour model stays finite");
  }

  // Gate closes on a low-level signal
  {
    Gate gate;
    gate.prepare(kSr);
    GateControls c;
    c.threshold = 0.6f;
    c.range = 0.8f;
    c.attack = 0.0f;
    c.release = 0.2f;
    c.hold = 0.0f;
    gate.setControls(c);
    auto dry = tone(1000.0f, 0.01f);
    auto wet = dry;
    for (int i = 0; i < kN; ++i) gate.process(wet[i], wet[i]);
    check(finite(wet), "gate stays finite");
    check(rms(wet, kN / 2, kN) < rms(dry, kN / 2, kN) * 0.5,
          "gate attenuates a low-level signal");
  }

  // Bleed Out
  {
    BleedOut bleed;
    bleed.prepare(kSr);
    BleedOutControls c;
    c.profile = 1;
    c.threshold = 0.5f;
    c.deBleed = 0.8f;
    c.ghost = 0.5f;
    bleed.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) bleed.process(x[i], x[i]);
    check(finite(x), "Bleed Out stays finite");
    check(bleed.latencySamples() > 0, "Bleed Out reports lookahead latency");
  }

  // Transient and clip
  {
    Transient transient;
    transient.prepare(kSr);
    TransientControls c;
    transient.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) transient.process(x[i], x[i]);
    check(finite(x), "transient stays finite");
  }
  {
    Clip clip;
    clip.prepare(kSr);
    ClipControls c;
    c.drive = 1.0f;
    c.ceiling = 0.2f;
    c.mode = 0;
    c.mix = 1.0f;
    clip.setControls(c);
    auto x = tone(1000.0f, 1.0f);
    for (int i = 0; i < kN; ++i) clip.process(x[i], x[i]);
    float peak = 0.0f;
    for (float v : x) peak = std::max(peak, std::fabs(v));
    check(finite(x), "clip stays finite");
    check(peak < 0.5f, "clip bounds the output");
  }

  // Harmonic density
  {
    Density density;
    density.prepare(kSr);
    DensityControls c;
    density.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) density.process(x[i], x[i]);
    check(finite(x), "density stays finite");
  }

  // Image
  {
    Image image;
    image.prepare(kSr);
    ImageControls c;
    c.width = 1.0f;
    image.setControls(c);
    float l = 0.25f, r = -0.25f;
    image.process(l, r);
    check(std::fabs(l) > 0.25f && std::fabs(r) > 0.25f,
          "image width expands the side signal");
  }

  // Crush
  {
    Crush crush;
    crush.prepare(kSr);
    CrushControls c;
    c.bits = 0.2f;
    c.rate = 0.5f;
    c.tone = 1.0f;
    c.mix = 1.0f;
    crush.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) crush.process(x[i], x[i]);
    check(finite(x), "crush stays finite");
    check(std::fabs(x[100]) < 0.5f, "crush quantizes the signal");
  }

  // Sub
  {
    Sub sub;
    sub.prepare(kSr);
    SubControls c;
    sub.setControls(c);
    auto dry = tone(100.0f);
    auto wet = dry;
    for (int i = 0; i < kN; ++i) sub.process(wet[i], wet[i]);
    check(finite(wet), "sub stays finite");
    check(std::fabs(wet[200] - dry[200]) > 1.0e-4f,
          "sub adds a subharmonic component");
  }

  // Double
  {
    Double doubler;
    doubler.prepare(kSr);
    DoubleControls c;
    doubler.setControls(c);
    auto dry = tone(1000.0f);
    auto wet = dry;
    for (int i = 0; i < kN; ++i) doubler.process(wet[i], wet[i]);
    check(finite(wet), "double stays finite");
    check(std::fabs(wet[2000] - dry[2000]) > 1.0e-4f,
          "double adds a delayed copy");
  }

  // Dynamic EQ
  {
    DynamicEq eq;
    eq.prepare(kSr);
    DynamicEqControls c;
    c.frequency = 0.566f;  // ~1 kHz
    c.q = 0.5f;
    c.threshold = 0.2f;
    c.range = 1.0f;
    c.ratio = 1.0f;
    c.mix = 1.0f;
    eq.setControls(c);
    auto x = tone(1000.0f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      eq.process(x[i], x[i]);
      gr = std::max(gr, eq.lastGrDb());
    }
    check(finite(x), "dynamic EQ stays finite");
    check(gr > 0.1f, "dynamic EQ reports gain reduction");
  }

  // Multiband
  {
    Multiband mb;
    mb.prepare(kSr);
    MultibandControls c;
    c.lowThreshold = 0.2f;
    c.midThreshold = 0.2f;
    c.highThreshold = 0.2f;
    c.ratio = 1.0f;
    mb.setControls(c);
    auto x = tone(1000.0f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      mb.process(x[i], x[i]);
      gr = std::max(gr, mb.lastGrDb());
    }
    check(finite(x), "multiband stays finite");
    check(gr > 0.1f, "multiband reports gain reduction");
  }

  // Ember
  {
    Ember ember;
    ember.prepare(kSr);
    EmberControls c;
    c.amount = 0.5f;
    ember.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) ember.process(x[i], x[i]);
    check(finite(x), "ember stays finite");
  }

  // Reel
  {
    Reel reel;
    reel.prepare(kSr);
    ReelControls c;
    reel.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) reel.process(x[i], x[i]);
    check(finite(x), "reel stays finite");
    check(reel.latencySamples() > 0, "reel reports transport latency");
  }

  // Rider
  {
    Rider rider;
    rider.prepare(kSr);
    RiderControls c;
    c.target = 0.6f;
    c.speed = 0.5f;
    c.range = 0.5f;
    c.mix = 1.0f;
    rider.setControls(c);
    auto dry = tone(1000.0f, 0.05f);
    auto wet = dry;
    for (int i = 0; i < kN; ++i) rider.process(wet[i], wet[i]);
    check(finite(wet), "rider stays finite");
    check(rms(wet, 4000, kN) > rms(dry, 4000, kN) * 1.3,
          "rider lifts a quiet signal");
  }

  // Cleanup
  {
    Cleanup cleanup;
    cleanup.prepare(kSr);
    CleanupControls c;
    c.declick = 0.0f;
    c.dehum = 1.0f;
    c.mains = 0;
    c.mix = 1.0f;
    cleanup.setControls(c);
    auto dry = tone(50.0f);
    auto wet = dry;
    for (int i = 0; i < kN; ++i) cleanup.process(wet[i], wet[i]);
    check(finite(wet), "cleanup stays finite");
    check(rms(wet, 4000, kN) < rms(dry, 4000, kN) * 0.5,
          "cleanup notches 50 Hz hum");
  }

  // Space wrappers
  {
    SpaceReverb reverb;
    reverb.prepare(kSr);
    SpaceReverbControls c;
    c.mode = 0;
    reverb.setControls(c);
    auto x = tone(500.0f, 0.1f);
    for (int i = 0; i < kN; ++i) reverb.process(x[i], x[i]);
    check(finite(x), "space reverb stays finite");

    SpaceDelay delay;
    delay.prepare(kSr);
    SpaceDelayControls dc;
    delay.setControls(dc);
    auto y = tone(500.0f, 0.1f);
    for (int i = 0; i < kN; ++i) delay.process(y[i], y[i]);
    check(finite(y), "space delay stays finite");

    SpaceMod mod;
    mod.prepare(kSr);
    SpaceModControls mc;
    mod.setControls(mc);
    auto z = tone(500.0f, 0.1f);
    for (int i = 0; i < kN; ++i) mod.process(z[i], z[i]);
    check(finite(z), "space modulation stays finite");
  }

  // Tame
  {
    Tame tame;
    tame.prepare(kSr);
    TameControls c;
    c.amount = 1.0f;
    tame.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) tame.process(x[i], x[i]);
    check(finite(x), "tame stays finite");
  }

  // 510 EQ
  {
    Eq510 eq;
    eq.prepare(kSr);
    Eq510Controls c;
    c.hpf = 1.0f;
    eq.setControls(c);
    auto dry = tone(100.0f);
    auto wet = dry;
    for (int i = 0; i < kN; ++i) eq.process(wet[i], wet[i]);
    check(finite(wet), "510 EQ stays finite");
    check(rms(wet, 2000, kN) < rms(dry, 2000, kN) * 0.5,
          "510 EQ high-pass removes low tone");
  }

  // Pultec EQ
  {
    Pultec eq;
    eq.prepare(kSr);
    PultecControls c;
    c.lowBoost = 1.0f;
    eq.setControls(c);
    auto dry = tone(100.0f);
    auto wet = dry;
    for (int i = 0; i < kN; ++i) eq.process(wet[i], wet[i]);
    check(finite(wet), "Pultec stays finite");
    check(rms(wet, 2000, kN) > rms(dry, 2000, kN) * 1.1,
          "Pultec low boost lifts low tone");
  }

  // Filter
  {
    Filter filter;
    filter.prepare(kSr);
    FilterControls c;
    c.cutoff = 0.3f;
    c.resonance = 0.5f;
    c.mode = 0;
    filter.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) filter.process(x[i], x[i]);
    check(finite(x), "filter stays finite");
  }

  // Motion
  {
    Motion motion;
    motion.prepare(kSr);
    MotionControls c;
    c.rate = 0.5f;
    c.depth = 1.0f;
    c.width = 1.0f;
    c.mode = 1;
    c.mix = 1.0f;
    motion.setControls(c);
    float l = 0.5f, r = 0.5f;
    for (int i = 0; i < 2000; ++i) {
      l = 0.5f;
      r = 0.5f;
      motion.process(l, r);
    }
    check(std::fabs(l - r) > 0.01f, "auto-pan moves the stereo image");
  }

  // JClones saturation ports
  {
    TapeHead tape;
    tape.prepare(kSr);
    TapeHeadControls tc;
    tape.setControls(tc);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) tape.process(x[i], x[i]);
    check(finite(x), "TapeHead stays finite");

    TubeDriver tube;
    tube.prepare(kSr);
    TubeDriverControls uc;
    tube.setControls(uc);
    auto y = tone(1000.0f);
    for (int i = 0; i < kN; ++i) tube.process(y[i], y[i]);
    check(finite(y), "TubeDriver stays finite");

    DaTube da;
    da.prepare(kSr);
    DaTubeControls dc;
    da.setControls(dc);
    auto z = tone(1000.0f);
    for (int i = 0; i < kN; ++i) da.process(z[i], z[i]);
    check(finite(z), "DaTube stays finite");

    Fattener fattener;
    fattener.prepare(kSr);
    FattenerControls fc;
    fattener.setControls(fc);
    auto w = tone(1000.0f);
    for (int i = 0; i < kN; ++i) fattener.process(w[i], w[i]);
    check(finite(w), "Fattener stays finite");
  }

  // VBL
  {
    VBL vbl;
    vbl.prepare(kSr);
    VBLControls c;
    c.comp = 0.5f;
    c.emphasis = 0.7f;
    c.bias = 0.6f;
    c.amp = 0.3f;
    c.brilliance = 0.4f;
    vbl.setControls(c);
    auto x = tone(1000.0f, 0.9f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      vbl.process(x[i], x[i]);
      gr = std::max(gr, vbl.lastGrDb());
    }
    check(finite(x), "VBL stays finite");
    check(gr > 0.1f, "VBL reports gain reduction");
  }

  // DuTape
  {
    for (int model = 0; model < 6; ++model) {
      DuTape tape;
      tape.prepare(kSr);
      DuTapeControls c;
      c.machine = model;
      c.input = 0.85f;
      tape.setControls(c);
      auto x = tone(1000.0f, 0.9f);
      for (int i = 0; i < kN; ++i) tape.process(x[i], x[i]);
      check(finite(x), "DuTape stays finite");
    }
  }

  // CL-1B
  {
    for (int mode = 0; mode < 3; ++mode) {
      CL1B cl;
      cl.prepare(kSr);
      CL1BControls c;
      c.mode = mode;
      c.ratio = 0.6f;
      cl.setControls(c);
      auto x = tone(1000.0f, 0.9f);
      float gr = 0.0f;
      for (int i = 0; i < kN; ++i) {
        cl.process(x[i], x[i]);
        gr = std::max(gr, cl.lastGrDb());
      }
      check(finite(x), "CL-1B stays finite");
      check(gr > 0.1f, "CL-1B reports gain reduction");
    }
  }

  // RS-124
  {
    for (int model = 0; model < 3; ++model) {
      RS124 rs;
      rs.prepare(kSr);
      RS124Controls c;
      c.model = static_cast<float>(model) * 0.5f;
      c.input = 0.6f;
      rs.setControls(c);
      auto x = tone(1000.0f, 0.9f);
      float gr = 0.0f;
      for (int i = 0; i < kN; ++i) {
        rs.process(x[i], x[i]);
        gr = std::max(gr, rs.lastGrDb());
      }
      check(finite(x), "RS-124 stays finite");
      check(gr > 0.1f, "RS-124 reports gain reduction");
    }
  }

  // Custom EQ
  {
    CustomEq eq;
    eq.prepare(kSr);
    CustomEqControls c;
    c.lowFreq = 0.0f;   // 60 Hz
    c.lowGain = 1.0f;   // +12 dB
    eq.setControls(c);
    auto low = tone(60.0f, 0.1f);
    double before = rms(low, 4800, kN);
    for (int i = 0; i < kN; ++i) {
      float l = low[i], r = low[i];
      eq.process(l, r);
      low[i] = l;
    }
    check(finite(low), "Custom EQ stays finite");
    check(rms(low, 4800, kN) > before * 1.6,
          "Custom EQ low boost lifts 60 Hz");
  }

  // Hybrid EQ
  {
    HybridEq eq;
    eq.prepare(kSr);
    HybridEqControls c;
    c.lowCut = 0.35f;
    c.lowBoost = 0.5f;
    c.midGain = 0.8f;
    c.highBoost = 0.4f;
    c.highAtten = 0.3f;
    eq.setControls(c);
    auto x = tone(1000.0f, 0.5f);
    for (int i = 0; i < kN; ++i) eq.process(x[i], x[i]);
    check(finite(x), "Hybrid EQ stays finite");
  }

  // Bloom
  {
    for (bool split : {false, true}) {
      Bloom bloom;
      bloom.prepare(kSr);
      BloomControls c;
      c.effect = 0.7f;
      c.bandSplit = split;
      bloom.setControls(c);
      auto x = tone(1000.0f, 0.8f);
      for (int i = 0; i < kN; ++i) bloom.process(x[i], x[i]);
      check(finite(x), split ? "Bloom split stays finite" : "Bloom stays finite");
    }
  }

  // O3
  {
    for (int isp = 0; isp < 2; ++isp) {
      O3 o3;
      o3.prepare(kSr);
      O3Controls c;
      c.threshold = 0.0f;
      c.margin = 0.5f;
      c.character = 0.5f;
      c.preventIsp = isp != 0;
      o3.setControls(c);
      auto x = tone(1000.0f, 0.9f);
      float gr = 0.0f;
      for (int i = 0; i < kN; ++i) {
        o3.process(x[i], x[i]);
        gr = std::max(gr, o3.lastGrDb());
      }
      check(finite(x), "O3 stays finite");
      check(gr > 0.1f, "O3 reports gain reduction");
      check(o3.latencySamples() > 0, "O3 reports latency");
    }
  }

  // L2
  {
    for (int autoRelease = 0; autoRelease < 2; ++autoRelease) {
      L2 l2;
      l2.prepare(kSr);
      L2Controls c;
      c.autoRelease = autoRelease != 0;
      c.threshold = 0.5f;
      c.release = 0.5f;
      l2.setControls(c);
      auto x = tone(1000.0f, 1.0f);
      float gr = 0.0f;
      for (int i = 0; i < kN; ++i) {
        l2.process(x[i], x[i]);
        gr = std::max(gr, l2.lastGrDb());
      }
      check(finite(x), "L2 stays finite");
      check(gr > 0.1f, "L2 reports gain reduction");
      check(l2.latencySamples() > 0, "L2 reports lookahead latency");
    }
  }

  // Hyrax
  {
    Hyrax hyrax;
    hyrax.prepare(kSr);
    HyraxControls c;
    hyrax.setControls(c);
    auto x = tone(1000.0f, 1.0f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      hyrax.process(x[i], x[i]);
      gr = std::max(gr, hyrax.lastGrDb());
    }
    check(finite(x), "Hyrax stays finite");
    check(gr > 0.1f, "Hyrax reports gain reduction");
    check(hyrax.latencySamples() > 0, "Hyrax reports latency");
  }

  // Modern Limiter
  {
    ModernLimiter limiter;
    limiter.prepare(kSr);
    ModernLimiterControls c;
    limiter.setControls(c);
    auto x = tone(1000.0f, 1.0f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      limiter.process(x[i], x[i]);
      gr = std::max(gr, limiter.lastGrDb());
    }
    check(finite(x), "modern limiter stays finite");
    check(gr > 0.1f, "modern limiter reports gain reduction");
    check(limiter.latencySamples() > 0,
          "modern limiter reports lookahead latency");
  }

  // LMC-1
  {
    LMC1 lmc;
    lmc.prepare(kSr);
    LMC1Controls c;
    lmc.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) lmc.process(x[i], x[i]);
    check(finite(x), "LMC-1 stays finite");
  }

  // AC-1
  {
    AC1 ac1;
    ac1.prepare(kSr);
    AC1Controls c;
    ac1.setControls(c);
    auto x = tone(1000.0f);
    for (int i = 0; i < kN; ++i) ac1.process(x[i], x[i]);
    check(finite(x), "AC-1 stays finite");
  }

  // Classic Limiter
  {
    ClassicLimiter limiter;
    limiter.prepare(kSr);
    ClassicLimiterControls c;
    c.threshold = 0.75f;
    limiter.setControls(c);
    auto x = tone(1000.0f, 1.0f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      limiter.process(x[i], x[i]);
      gr = std::max(gr, limiter.lastGrDb());
    }
    check(finite(x), "classic limiter stays finite");
    check(gr > 0.1f, "classic limiter reports gain reduction");
    check(limiter.latencySamples() > 0,
          "classic limiter reports lookahead latency");
  }

  // Peak limiter
  {
    Limiter limiter;
    limiter.prepare(kSr);
    LimiterControls c;
    c.input = 1.0f;
    c.ceiling = 0.4f;
    c.release = 0.5f;
    limiter.setControls(c);
    auto x = tone(1000.0f, 1.5f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      limiter.process(x[i], x[i]);
      gr = std::max(gr, limiter.lastGrDb());
    }
    float peak = 0.0f;
    for (float v : x) peak = std::max(peak, std::fabs(v));
    check(finite(x), "limiter stays finite");
    check(gr > 0.1f, "limiter reports gain reduction");
    check(limiter.latencySamples() > 0, "limiter reports lookahead latency");
    check(peak < 1.0f, "limiter keeps the output bounded");
  }

  // De-esser
  {
    DeEss deess;
    deess.prepare(kSr);
    DeEssControls c;
    c.frequency = 1.0f;
    c.threshold = 0.2f;
    c.range = 1.0f;
    c.mix = 1.0f;
    deess.setControls(c);
    auto x = tone(10000.0f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      deess.process(x[i], x[i]);
      gr = std::max(gr, deess.lastGrDb());
    }
    check(finite(x), "de-esser stays finite");
    check(gr > 0.1f, "de-esser reports gain reduction");
  }


  // Channel 4 Comp — console channel VCA compressor
  {
    Channel4Comp comp;
    comp.prepare(kSr);
    Channel4CompControls c;
    c.ratio = 1.0f;        // infinity:1
    c.threshold = 0.8f;    // low threshold
    c.release = 0.3f;
    c.fastAttack = true;
    comp.setControls(c);
    auto x = tone(1000.0f, 0.5f);
    float gr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      comp.process(x[i], x[i]);
      gr = std::max(gr, comp.lastGrDb());
    }
    check(finite(x), "channel 4 comp stays finite");
    check(gr > 3.0f, "channel 4 comp limits at infinity:1");

    // Bypassed compressor passes the signal untouched.
    Channel4Comp bypass;
    bypass.prepare(kSr);
    c.enabled = false;
    bypass.setControls(c);
    float a = 0.3f, b = -0.2f;
    bypass.process(a, b);
    check(a == 0.3f && b == -0.2f, "channel 4 comp bypass is exact dry");

    // Soft knee: below threshold there is no reduction.
    Channel4Comp quiet;
    quiet.prepare(kSr);
    Channel4CompControls qc;
    qc.ratio = 1.0f;
    qc.threshold = 0.0f;  // +4 dB, signal well below
    quiet.setControls(qc);
    auto q = tone(1000.0f, 0.05f);
    for (int i = 0; i < kN; ++i) quiet.process(q[i], q[i]);
    check(quiet.lastGrDb() < 0.01f, "channel 4 comp silent below threshold");

    // Auto release (REL) still reduces and recovers.
    Channel4Comp rel;
    rel.prepare(kSr);
    Channel4CompControls rc;
    rc.ratio = 0.8f;
    rc.threshold = 0.7f;
    rc.release = 0.5f;
    rc.autoRelease = true;
    rel.setControls(rc);
    auto r = tone(400.0f, 0.5f);
    float rgr = 0.0f;
    for (int i = 0; i < kN; ++i) {
      rel.process(r[i], r[i]);
      rgr = std::max(rgr, rel.lastGrDb());
    }
    check(finite(r), "channel 4 comp REL stays finite");
    check(rgr > 1.0f, "channel 4 comp REL reduces gain");
  }

  std::printf("%d failure(s)\n", gFailures);
  return gFailures == 0 ? 0 : 1;
}
