// hearth-dsp — Comp Suite EXTRA model family
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Nine circuit-informed compressor/limiter models and the shared primitives
// they are built from (vari-mu detector, diode-bridge cell, transformer
// stage, RMS detector).  The models are self-contained: each one has its own
// controls struct in normalised 0..1 units and a stereo process() returning
// gain reduction in dB.  They are used by Comp Suite EXTRA and available to
// Suite Rack and other hearth-dsp consumers.
#pragma once

#include "altec436.hpp"
#include "dbx160.hpp"
#include "drawmer_ds1.hpp"
#include "fairchild670.hpp"
#include "federal864.hpp"
#include "mini_limiter.hpp"
#include "neve2254.hpp"
#include "sta_level.hpp"
#include "urei1178.hpp"
