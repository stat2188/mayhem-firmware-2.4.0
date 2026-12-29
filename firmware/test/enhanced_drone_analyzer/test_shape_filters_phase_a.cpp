/*
 * Copyright (C) 2023
 *
 * This file is part of PortaPack.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

/*
 * PHASE-A SHAPE-GATE HOST TESTS
 * =============================
 * Host-clean on purpose: this file includes ONLY constants.hpp,
 * shape_gate_logic.hpp and gate_line_math.hpp - never scanner.hpp/scanner.cpp
 * (they pull ch.h and need the ARM toolchain). Every helper under test is the
 * SINGLE-AUTHOR body scanner.cpp / gate_activity.cpp itself calls, so a
 * formula regression here is a formula regression on target; there is no
 * hand-written mirror left to drift.
 *
 * Restored together with firmware/test/enhanced_drone_analyzer/ — the
 * directory was referenced by EDA README.txt §21 and by
 * .github/workflows/enhanced_drone_analyzer.yml (host_build / unit_tests)
 * but was absent from the tree, so those jobs could not even `cd`.
 *
 * Build (from this directory):
 *   g++ -std=c++17 -O2 -Wall -Wextra -I../include \
 *       -I../../application/apps/enhanced_drone_analyzer \
 *       main.cpp test_shape_filters_phase_a.cpp -o build/enhanced_drone_analyzer_test
 */

#include "doctest.h"

#include "constants.hpp"
#include "shape_gate_logic.hpp"
#include "gate_line_math.hpp"

using namespace drone_analyzer;

TEST_SUITE_BEGIN("shape_filters_phase_a");

// ---------------------------------------------------------------------------
// A-1 — raw fallback: engage the Sens-OFF ladder only when easing silenced
// the WHOLE similarity group (fail-closed, never the other way round).
// ---------------------------------------------------------------------------
TEST_CASE("A-1: raw_fallback_engages never fires with Sens OFF") {
    CHECK_FALSE(raw_fallback_engages(false, 0u, 0u));
    CHECK_FALSE(raw_fallback_engages(false, 0u, SHAPE_SIM_MASK));
    CHECK_FALSE(raw_fallback_engages(false, SHAPE_SIM_MASK, SHAPE_SIM_MASK));
}

TEST_CASE("A-1: raw_fallback_engages fires only on eased-empty + raw-nonempty") {
    CHECK(raw_fallback_engages(true, 0u, SHAPE_SIM_MASK));
    // raw set must be scoped to the similarity mask: a raw set made ONLY of
    // non-similarity bits is not a similarity ladder to fall back to.
    CHECK_FALSE(raw_fallback_engages(true, 0u, 0u));
    CHECK_FALSE(raw_fallback_engages(true, 0u, uint16_t{0x20}));
    // eased group still has a seat => easing did NOT silence it => no fallback
    CHECK_FALSE(raw_fallback_engages(true, SHAPE_BIT_SHARPNESS, SHAPE_SIM_MASK));
    // both empty: nothing to fall back TO (raw empty too) — must stay silent
    CHECK_FALSE(raw_fallback_engages(true, 0u, 0u));
}

TEST_CASE("A-1: non-similarity bits are ignored on BOTH sides of the decision") {
    // sim_armed holds only bits outside SHAPE_SIM_MASK => the similarity group
    // IS empty, so a non-empty raw similarity set must still engage.
    CHECK(raw_fallback_engages(true, uint16_t{0x20}, SHAPE_SIM_MASK));
    // ...and a raw set of only non-similarity bits must not.
    CHECK_FALSE(raw_fallback_engages(true, uint16_t{0x20}, uint16_t{0x20}));
}

// ---------------------------------------------------------------------------
// A-3 — Step-10 structural flatness head (w-independent).
// ---------------------------------------------------------------------------
TEST_CASE("A-3: flatness_structural is disabled by F = 0") {
    CHECK_FALSE(flatness_structural(0u, 200u, FLATNESS_MIN_PEAK_MARGIN, 100u));
}

TEST_CASE("A-3: flatness_structural accepts on the margin floor alone") {
    CHECK(flatness_structural(DEFAULT_SPECTRUM_FLATNESS, FLATNESS_MIN_PEAK_MARGIN,
                              FLATNESS_MIN_PEAK_MARGIN, 1u));
    CHECK_FALSE(flatness_structural(DEFAULT_SPECTRUM_FLATNESS,
                                    uint8_t{FLATNESS_MIN_PEAK_MARGIN - 1},
                                    FLATNESS_MIN_PEAK_MARGIN, 1u));
}

TEST_CASE("A-3: wide-fragment waiver rescues a below-floor margin") {
    CHECK(flatness_structural(DEFAULT_SPECTRUM_FLATNESS, 10u, FLATNESS_MIN_PEAK_MARGIN,
                              FLATNESS_WIDE_WAIVER_BINS));
    CHECK_FALSE(flatness_structural(DEFAULT_SPECTRUM_FLATNESS, 10u,
                                    FLATNESS_MIN_PEAK_MARGIN,
                                    size_t{FLATNESS_WIDE_WAIVER_BINS - 1}));
}

// ---------------------------------------------------------------------------
// R-THRESHOLD (round-6) / A-5 — 3σ IQR auto-gate with the raw Mar as the
// FLOOR: nothing may measure below the value the cyan "R" line draws.
// ---------------------------------------------------------------------------
TEST_CASE("R-6: auto_gate_from_iqr floors a silent spectrum at the raw Mar") {
    // The R line draws raw Mar, so even 3σ = 0 must not return below it —
    // the old SHAPE_ADAPT_GATE_FLOOR (8) answer would sit UNDER R at every
    // Mar > 8 (the "detections below R" class).
    CHECK(auto_gate_from_iqr(0u, DEFAULT_SPECTRUM_MARGIN) == DEFAULT_SPECTRUM_MARGIN);
    CHECK(auto_gate_from_iqr(1u, DEFAULT_SPECTRUM_MARGIN) == DEFAULT_SPECTRUM_MARGIN);
    CHECK(auto_gate_from_iqr(0u, 40u) == 40u);
    CHECK(auto_gate_from_iqr(1u, 8u) == 8u);
}

TEST_CASE("R-6: auto_gate_from_iqr never returns below the raw Mar") {
    // Property sweep over every settings-allowed Mar (5..200) and a wide
    // IQR range: the returned gate is never weaker than the R threshold.
    for (uint16_t m = 5; m <= 200u; ++m) {
        const uint8_t mar = static_cast<uint8_t>(m);
        for (uint16_t i = 0; i <= 255u; i += 5) {
            CHECK(auto_gate_from_iqr(static_cast<uint8_t>(i), mar) >= mar);
        }
        CHECK(auto_gate_from_iqr(255u, mar) >= mar);  // last unprobed IQR
    }
    // Explicit tightening below the boundary still wins VERBATIM (A-5 rule
    // kept): the returned value IS the threshold there.
    CHECK(auto_gate_from_iqr(100u, 4u) == 4u);
    CHECK(auto_gate_from_iqr(255u, 7u) == 7u);
}

TEST_CASE("R-6: 3σ may exceed the Mar floor (noise adaptivity kept)") {
    // sigma3 = (IQR * 22 + 5) / 10 — the noise measurement wins when it is
    // STRICTER than the floor; that gap is what the cyan line shows when
    // the pair separates (round-6 inverted A-5's cap into this floor).
    CHECK(auto_gate_from_iqr(10u, 15u) == 22);   // 22 > 15 -> 3σ wins
    CHECK(auto_gate_from_iqr(4u, 15u) == 15);    // 9 < 15 -> the floor
    // ANTI-RUNAWAY CAP (audit 2026-12-29): the same silent-to-busy sweep no
    // longer runs away to the uint8 ceiling. At Mar 10 the gate stops at
    // SHAPE_ADAPT_GATE_CAP_MULTIPLIER × Mar (20 units = 4 dB), not 255
    // (51 dB) — the uncapped value that also floored the TBD confirm bar
    // through sweep_tbd_effective_threshold().
    CHECK(auto_gate_from_iqr(255u, 10u) ==
          static_cast<uint8_t>(10u * SHAPE_ADAPT_GATE_CAP_MULTIPLIER));
    // Cap saturation still precedes the uint8 narrowing: Mar 255 x 2 = 510
    // must clamp to 255, never wrap (510 -> 254 would sit UNDER the R floor).
    CHECK(auto_gate_from_iqr(255u, 255u) == 255u);
}

TEST_CASE("R-6 cap: gate stays inside [Mar, CAP_MULTIPLIER x Mar] for every input") {
    // Property sweep over every settings-allowed Mar (5..200) and a wide IQR
    // range: the R floor AND the new ceiling both hold, for the explicit-
    // tightening branch (Mar < SHAPE_ADAPT_GATE_FLOOR) included.
    for (uint16_t m = 5; m <= 200u; ++m) {
        const uint8_t mar = static_cast<uint8_t>(m);
        uint16_t cap = static_cast<uint16_t>(mar) * SHAPE_ADAPT_GATE_CAP_MULTIPLIER;
        if (cap > 255u) cap = 255u;
        for (uint16_t i = 0; i <= 255u; i += 5) {
            const uint8_t gate = auto_gate_from_iqr(static_cast<uint8_t>(i), mar);
            CHECK(gate >= mar);  // round-6 R threshold: never weaker than R
            CHECK(gate <= cap);  // 2026-12-29: never stricter than 2x R
        }
        CHECK(auto_gate_from_iqr(255u, mar) >= mar);  // last unprobed IQR
        CHECK(auto_gate_from_iqr(255u, mar) <= cap);
    }
    // The measurement stays ALIVE: multiplier 1 would collapse the clamp to
    // gate == Mar (the A-5 "3σ is dead at defaults" state round-6 fixed).
    CHECK(auto_gate_from_iqr(10u, 15u) > 15u);
}

// ---------------------------------------------------------------------------
// Step 7 — sharpness easing and the D5 dead-band ceiling.
// ---------------------------------------------------------------------------
TEST_CASE("Sharp: eased limit is the exact user value at w2 = 10000 (Sens OFF)") {
    CHECK(eased_sharpness_limit(DEFAULT_SPECTRUM_PEAK_SHARPNESS, 10000u) ==
          DEFAULT_SPECTRUM_PEAK_SHARPNESS);
    CHECK(eased_sharpness_limit(0u, 10000u) == 0);
    CHECK(eased_sharpness_limit(255u, 10000u) == 255);
}

TEST_CASE("Sharp: w2 = 0 collapses to the documented no-op ceiling") {
    CHECK(eased_sharpness_limit(DEFAULT_SPECTRUM_PEAK_SHARPNESS, 0u) ==
          SHARPNESS_NOOP_CEILING);
    CHECK(eased_sharpness_limit(0u, 0u) == SHARPNESS_NOOP_CEILING);
    CHECK(eased_sharpness_limit(255u, 0u) == SHARPNESS_NOOP_CEILING);
}

TEST_CASE("Sharp: a limit <= 100 sits in the dead-band for EVERY weight") {
    // The D5 dead-band proof: sharpness >= 100 on every frame, so an eased
    // limit at or below SHARPNESS_NOOP_CEILING can never reject. This pins
    // the exact range the informative-arming predicate must treat as
    // ABSTENTION rather than as an always-pass vote.
    const uint16_t weights[] = {0u, 25u, 100u, 225u, 2500u, 5000u, 7500u, 10000u};
    const uint8_t dead_band_users[] = {0u, 51u, 99u, 100u};
    for (const uint8_t u : dead_band_users) {
        for (const uint16_t w2 : weights) {
            CHECK(eased_sharpness_limit(u, w2) <= SHARPNESS_NOOP_CEILING);
        }
    }
    // ...and a user value above the ceiling DOES escape the dead-band when
    // the weight is high enough — i.e. the step is not permanently disarmed.
    CHECK(eased_sharpness_limit(DEFAULT_SPECTRUM_PEAK_SHARPNESS, 10000u) >
          SHARPNESS_NOOP_CEILING);
}

TEST_CASE("Sharp: eased limit is monotone in w2 (no threshold chatter)") {
    const uint16_t weights[] = {0u, 2500u, 5000u, 7500u, 10000u};
    // user > 100: the limit RISES toward the user value as w grows
    for (size_t i = 1; i < 5; ++i) {
        CHECK(eased_sharpness_limit(165u, weights[i]) >=
              eased_sharpness_limit(165u, weights[i - 1]));
    }
    // user < 100: the limit FALLS toward the user value as w grows
    for (size_t i = 1; i < 5; ++i) {
        CHECK(eased_sharpness_limit(50u, weights[i]) <=
              eased_sharpness_limit(50u, weights[i - 1]));
    }
}

// ---------------------------------------------------------------------------
// D5 DOMAIN CONTRACT — why the Step 7 numerator must be measured in the SAME
// buffer as margin_sum (audit fix in scanner.cpp).
//
// scanner.cpp Step 7 computes  sharpness = numerator * 100 / avg_margin
// where avg_margin is the mean of (data[i] - noise_floor) over the band.
// `data` is the spatial ENVELOPE by default (spectrum_envelope_enabled), so
// the band average is measured in the ENVELOPE domain. The numerator used to
// be peak_margin — the RAW peak. This test encodes the invariant the fix
// restores, plus the concrete counterexample that broke it.
// ---------------------------------------------------------------------------
TEST_CASE("D5: same-domain numerator keeps sharpness >= 100 on every band") {
    // Property: avg of (v - noise) over v <= band_max  =>  avg <= band_max - noise
    // => (band_max - noise) * 100 / avg >= 100. Brute-force it over a small
    // grid of envelope bands and noise floors.
    const int noises[] = {0, 10, 50, 100, 200};
    for (const int noise : noises) {
        // int counters on purpose: a uint8_t stepper would wrap past 255 and
        // never terminate the sweep.
        for (int a = noise; a <= 255; a += 37) {
            for (int b = noise; b <= 255; b += 53) {
                const int band_max = (a > b) ? a : b;
                int32_t sum = 0;
                int count = 0;
                const int band[] = {a, b};
                for (const int v : band) {
                    if (v > noise) {
                        sum += static_cast<int32_t>(v - noise);
                        ++count;
                    }
                }
                if (count == 0) continue;  // avg <= 0 is the documented REJECT
                const int32_t avg = sum / count;
                if (avg <= 0) continue;
                const int32_t numerator = static_cast<int32_t>(band_max - noise);
                CHECK((numerator * 100) / avg >= SHARPNESS_NOOP_CEILING);
            }
        }
    }
}

TEST_CASE("D5: a raw-peak numerator CAN fall below the no-op ceiling") {
    // Counterexample the domain fix removes: a strong emitter just OUTSIDE
    // [left..right] is lifted by the envelope into the band, so the band
    // average exceeds the RAW local peak's margin. With the raw peak as the
    // numerator the documented "a limit <= 100 can never reject" invariant
    // breaks and the SAME frame judges differently with the envelope ON/OFF.
    const int32_t noise = 50;
    const int32_t raw_peak = 100;          // local raw peak inside the band
    const int32_t envelope_band[] = {250, 250, 250};  // lifted by a neighbour
    int32_t sum = 0;
    size_t count = 0;
    for (const int32_t v : envelope_band) {
        if (v > noise) {
            sum += v - noise;
            ++count;
        }
    }
    const int32_t avg = sum / static_cast<int32_t>(count);
    const int32_t raw_numerator = raw_peak - noise;
    // The OLD numerator genuinely under-shoots the ceiling here...
    CHECK((raw_numerator * 100) / avg < SHARPNESS_NOOP_CEILING);
    // ...while the same-domain numerator (max of the band that fed the sum)
    // does not.
    int32_t band_max = 0;
    for (const int32_t v : envelope_band) {
        if (v > band_max) band_max = v;
    }
    CHECK(((band_max - noise) * 100) / avg >= SHARPNESS_NOOP_CEILING);
}

// ---------------------------------------------------------------------------
// Step 10 — flatness: entry guard, eased limit, abstention band, judgment cap.
// ---------------------------------------------------------------------------
TEST_CASE("Flat guard: flatness_min_peak_margin eases down to exactly the floor") {
    CHECK(flatness_min_peak_margin(0) == FLATNESS_MIN_PEAK_MARGIN);
    CHECK(flatness_min_peak_margin(-30) == FLATNESS_MIN_PEAK_MARGIN);
    CHECK(flatness_min_peak_margin(20) == FLATNESS_MIN_PEAK_MARGIN - 20);
    // rssi_sens is bounded at 25 by the Sens range, so the reachable minimum
    // lands exactly on FLATNESS_MIN_MARGIN_FLOOR — the documented floor is
    // attained, never under-shot, inside the reachable domain.
    CHECK(flatness_min_peak_margin(25) == FLATNESS_MIN_MARGIN_FLOOR);
    CHECK(flatness_min_peak_margin(25) >= FLATNESS_MIN_MARGIN_FLOOR);
    // Beyond the reachable domain the helper clamps to the floor outright.
    CHECK(flatness_min_peak_margin(40) == FLATNESS_MIN_MARGIN_FLOOR);
    CHECK(flatness_min_peak_margin(200) == FLATNESS_MIN_MARGIN_FLOOR);
}

TEST_CASE("Flat: eased limit is the exact user value at w2 = 10000 (Sens OFF)") {
    CHECK(eased_flatness_limit(DEFAULT_SPECTRUM_FLATNESS, 10000u) ==
          DEFAULT_SPECTRUM_FLATNESS);
    CHECK(eased_flatness_limit(0u, 10000u) == 0);
    CHECK(eased_flatness_limit(100u, 10000u) == 100);
}

TEST_CASE("Flat: w-easing relaxes toward 100 but never past the abstain ceiling") {
    // F1 eased-flat abstention band: at low weight the limit sits at/above
    // FLATNESS_EFFECTIVE_CEILING, i.e. a 0..99 Flat verdict is unreachable
    // and the step must be treated as an ABSTENTION, not an always-pass vote.
    CHECK(eased_flatness_limit(DEFAULT_SPECTRUM_FLATNESS, 0u) >=
          FLATNESS_EFFECTIVE_CEILING);
    CHECK(eased_flatness_limit(DEFAULT_SPECTRUM_FLATNESS, 25u) >=
          FLATNESS_EFFECTIVE_CEILING);   // w = 5
    CHECK(eased_flatness_limit(DEFAULT_SPECTRUM_FLATNESS, 100u) >=
          FLATNESS_EFFECTIVE_CEILING);   // w = 10
    // Re-arm at w = 15: the eased limit first drops below the ceiling.
    CHECK(eased_flatness_limit(DEFAULT_SPECTRUM_FLATNESS, 225u) <
          FLATNESS_EFFECTIVE_CEILING);
}

TEST_CASE("Flat: out-of-domain F is clamped, never underflowed") {
    // DOMAIN GUARD (audit D-CFG-RANGE): an F of 101..255 used to underflow
    // the (100 - F) term and yield garbage. The clamp must yield the
    // domain-guarded 100 instead, at every weight.
    const uint16_t weights[] = {0u, 2500u, 5000u, 10000u};
    for (const uint16_t w2 : weights) {
        CHECK(eased_flatness_limit(150u, w2) <= SPECTRUM_FLATNESS_PCT_MAX);
        CHECK(eased_flatness_limit(255u, w2) <= SPECTRUM_FLATNESS_PCT_MAX);
    }
    CHECK(eased_flatness_limit(150u, 10000u) == SPECTRUM_FLATNESS_PCT_MAX);
}

TEST_CASE("Flat: judgment cap binds at low weight and is inert at w2 = 10000") {
    // Cap: min(eased, max(F, FLAT_WIDE_BAR_PCT))
    CHECK(flatness_judgment_limit(DEFAULT_SPECTRUM_FLATNESS, 0u) == FLAT_WIDE_BAR_PCT);
    // Byte-identity at w2 = 10000: the cap must not move the user value.
    CHECK(flatness_judgment_limit(DEFAULT_SPECTRUM_FLATNESS, 10000u) ==
          DEFAULT_SPECTRUM_FLATNESS);
    CHECK(flatness_judgment_limit(90u, 10000u) == 90);
    CHECK(flatness_judgment_limit(100u, 10000u) == 100);
    // Out-of-domain F keeps the domain-guarded eased value (the bar would be
    // the raw 150, which is above the eased 100, so eased wins).
    CHECK(flatness_judgment_limit(150u, 10000u) == SPECTRUM_FLATNESS_PCT_MAX);
}

TEST_CASE("Flat: ARMING stays on the uncapped eased limit") {
    // The judgment cap may only lower a limit inside an ALREADY-ARMED seat.
    // If arming ever read the capped value the F1 phantom-seat band would
    // re-open. Compare the two authors directly: at w2 = 0 they must differ.
    CHECK(eased_flatness_limit(DEFAULT_SPECTRUM_FLATNESS, 0u) !=
          flatness_judgment_limit(DEFAULT_SPECTRUM_FLATNESS, 0u));
    CHECK(eased_flatness_limit(DEFAULT_SPECTRUM_FLATNESS, 0u) ==
          SPECTRUM_FLATNESS_PCT_MAX);
}

// ---------------------------------------------------------------------------
// Step 9 / Step 11 — valley (MAX polarity) and symmetry (MIN polarity).
// ---------------------------------------------------------------------------
TEST_CASE("Valley: eased limit is the exact user value at w2 = 10000") {
    CHECK(eased_valley_limit(100u, 60u, 10000u) == 100);
    CHECK(eased_valley_limit(0u, 60u, 10000u) == 0);
}

TEST_CASE("Valley: w2 = 0 adds the documented smooth-flank reach") {
    // D + (peak_margin/3 + 1)
    CHECK(eased_valley_limit(100u, 60u, 0u) == 100 + (60 / 3 + 1));
    CHECK(eased_valley_limit(100u, 0u, 0u) == 100 + 1);
}

TEST_CASE("Valley: a HIGHER limit is more permissive (MAX polarity)") {
    CHECK(eased_valley_limit(150u, 30u, 5000u) >
          eased_valley_limit(50u, 30u, 5000u));
}

TEST_CASE("Symmetry: eased limit is the exact user value at w2 = 10000") {
    CHECK(eased_sym_limit(DEFAULT_SPECTRUM_SYMMETRY, 10000u) ==
          DEFAULT_SPECTRUM_SYMMETRY);
    CHECK(eased_sym_limit(100u, 10000u) == 100);
}

TEST_CASE("Symmetry: w2 = 0 yields the vacuous 0 bar (never rejects)") {
    CHECK(eased_sym_limit(DEFAULT_SPECTRUM_SYMMETRY, 0u) == 0);
    // Integer truncation: user * w2 < 10000 still floors to 0.
    CHECK(eased_sym_limit(1u, 9999u) == 0);
    CHECK(eased_sym_limit(1u, 10000u) == 1);
}

TEST_CASE("Symmetry: a HIGHER limit is stricter (MIN polarity)") {
    CHECK(eased_sym_limit(80u, 10000u) > eased_sym_limit(20u, 10000u));
}

// ---------------------------------------------------------------------------
// Step 3 — SENS adaptive weight ramp above the effective gate.
// ---------------------------------------------------------------------------
TEST_CASE("Adapt: weight is 0 at or under the gate") {
    CHECK(shape_adapt_weight(0u, 10u) == 0);
    CHECK(shape_adapt_weight(10u, 10u) == 0);
    CHECK(shape_adapt_weight(9u, 10u) == 0);
}

TEST_CASE("Adapt: weight ramps linearly over SHAPE_ADAPT_SLACK_UNITS and saturates") {
    CHECK(shape_adapt_weight(uint8_t{10u + SHAPE_ADAPT_SLACK_UNITS / 2}, 10u) == 50);
    CHECK(shape_adapt_weight(uint8_t{10u + SHAPE_ADAPT_SLACK_UNITS}, 10u) == 100);
    CHECK(shape_adapt_weight(255u, 10u) == 100);  // saturated, no wrap-around
    CHECK(shape_adapt_weight(11u, 10u) == 5);     // 1 unit of 20 => 5%
}

// ---------------------------------------------------------------------------
// GATE LINE (round-4) - gate_line_math.hpp: the pass-minimum admission-bar
// ANCHOR and the ONE row mapping the drawn line and the drawn markers share.
// These are the two properties behind "a green marker can never stand under
// the gate line"; both are header-only scalars, so they are host-testable.
// ---------------------------------------------------------------------------

// -- anchor -----------------------------------------------------------------

TEST_CASE("Gate line: anchor stays invalid until a KNOWN gate is observed") {
    GateLineAnchor a{};
    CHECK_FALSE(a.valid);
    // gate == 0 means "the read was contended / never measured": shelf + 0 is
    // a bar no frame was ever judged against, so it must not become an anchor.
    gate_line_anchor_observe(a, 40u, 0u);
    CHECK_FALSE(a.valid);
    gate_line_anchor_observe(a, 40u, 10u);
    CHECK(a.valid);
    CHECK(a.bar == 50);
    CHECK(a.gate == 10);
    // A later unknown observation must not corrupt a known anchor either.
    gate_line_anchor_observe(a, 10u, 0u);
    CHECK(a.bar == 50);
    CHECK(a.gate == 10);
}

TEST_CASE("Gate line: anchor keeps the pass-minimum SUM and the gate that made it") {
    GateLineAnchor a{};
    gate_line_anchor_observe(a, 60u, 20u);  // bar 80
    gate_line_anchor_observe(a, 30u, 12u);  // bar 42 - new minimum
    gate_line_anchor_observe(a, 90u, 8u);   // bar 98 - ignored
    CHECK(a.bar == 42);
    CHECK(a.gate == 12);

    // Order independence: the minimum of a set does not depend on arrival
    // order, and the recorded gate always BELONGS to the recorded bar.
    GateLineAnchor b{};
    gate_line_anchor_observe(b, 90u, 8u);
    gate_line_anchor_observe(b, 30u, 12u);
    gate_line_anchor_observe(b, 60u, 20u);
    CHECK(b.bar == 42);
    CHECK(b.gate == 12);
}

TEST_CASE("Gate line: a TIE keeps the first observation (bar and gate stay a pair)") {
    GateLineAnchor a{};
    gate_line_anchor_observe(a, 40u, 10u);  // bar 50
    gate_line_anchor_observe(a, 45u, 5u);   // bar 50 again
    CHECK(a.bar == 50);
    CHECK(a.gate == 10);
}

TEST_CASE("Gate line: anchor bar clamps to the largest representable peak power") {
    GateLineAnchor a{};
    gate_line_anchor_observe(a, 250u, 100u);  // 350 > 255
    CHECK(a.bar == 255);
    CHECK(a.gate == 100);
}

TEST_CASE("Gate line: anchoring the SUM never exceeds the old two-frame anchor") {
    // The round-3 defect in miniature: noise (and the noise-adaptive gate)
    // rises during the pass, so min(shelf) + the PASS-END gate is computed
    // from two different frames and lands ABOVE the first frame's real bar.
    GateLineAnchor a{};
    gate_line_anchor_observe(a, 40u, 8u);                        // frame 0: bar 48
    gate_line_anchor_observe(a, 70u, 60u);                       // frame 1: bar 130
    const uint8_t old_anchor = static_cast<uint8_t>(40u + 60u);  // 100
    CHECK(a.bar == 48);
    CHECK(a.bar < old_anchor);  // the line can only move DOWN, never above a bar
    // min(shelf + gate) <= min(shelf) + max(gate) by construction, so a peak
    // admitted at ANY frame of the pass sits at or above the anchored bar.
    CHECK(a.bar <= static_cast<uint8_t>(40u + 60u));
}

// -- row mapping ------------------------------------------------------------

TEST_CASE("Gate line: line and marker rows are THE SAME mapping") {
    // If these two ever diverge, "power >= bar" stops implying "row >= row"
    // and a marker can be painted under the line that represents it.
    const uint16_t heights[] = {1u, 2u, 5u, 17u, 46u, 64u, 240u};
    size_t divergences = 0;
    for (const uint16_t h : heights) {
        for (uint16_t f = 0; f <= 255u; ++f) {
            const uint8_t floor = static_cast<uint8_t>(f);
            for (uint16_t x = 0; x <= 255u; ++x) {
                const uint8_t level = static_cast<uint8_t>(x);
                if (gate_line_rows(level, floor, h) !=
                    gate_marker_rows(level, floor, h)) {
                    ++divergences;
                }
            }
        }
    }
    CHECK(divergences == 0);
}

TEST_CASE("Gate line: the row mapping is monotone in the level") {
    const uint16_t heights[] = {1u, 2u, 5u, 17u, 46u, 64u, 240u};
    size_t regressions = 0;
    for (const uint16_t h : heights) {
        for (uint16_t f = 0; f <= 255u; ++f) {
            const uint8_t floor = static_cast<uint8_t>(f);
            uint32_t prev = 0;
            for (uint16_t x = 0; x <= 255u; ++x) {
                const uint32_t rows =
                    gate_marker_rows(static_cast<uint8_t>(x), floor, h);
                if (rows < prev) ++regressions;
                prev = rows;
            }
        }
    }
    CHECK(regressions == 0);
}

TEST_CASE("Gate line: rows are pinned to >= 2 and never exceed the chart") {
    const uint16_t heights[] = {1u, 2u, 5u, 17u, 46u, 64u, 240u};
    for (const uint16_t h : heights) {
        // The pin is max(2, .) then clamp to the chart height, so a 1-px
        // chart can only ever yield 1 row - and both mappings yield the SAME
        // 1 row, which is what the invariant needs.
        const uint32_t pinned = (h < 2u) ? h : 2u;
        for (uint16_t x = 0; x <= 255u; ++x) {
            const uint32_t rows = gate_line_rows(static_cast<uint8_t>(x), 0u, h);
            CHECK(rows >= pinned);
            CHECK(rows <= h);
        }
        // A level AT (or below) the display floor still reads as a row, and
        // the clamp to the chart height keeps both mappings identical there.
        CHECK(gate_line_rows(0u, 255u, h) == pinned);
        CHECK(gate_marker_rows(0u, 255u, h) == pinned);
    }
}

TEST_CASE("Gate line: the two round-3 divergence cases now agree") {
    // (1) TRUNCATION vs ROUNDING: (10 * 17) >> 8 == 0 truncated while the
    //     line rounded and pinned to 2 - the marker stood one row under the
    //     line that represented exactly its own level.
    CHECK(gate_marker_rows(10u, 0u, 17u) == 2u);
    CHECK(gate_line_rows(10u, 0u, 17u) == 2u);
    // (2) rounding alone still separated them: 26 * 17 = 442 -> 1 truncated
    //     (marker) vs (442 + 128) >> 8 == 2 (line).
    CHECK(gate_marker_rows(26u, 0u, 17u) == 2u);
    CHECK(gate_line_rows(26u, 0u, 17u) == 2u);
}

TEST_CASE("Gate line: invariant - a marker at or above the bar never lands under the line") {
    // The property the whole change exists for, checked exhaustively over the
    // level x floor x chart-height space the renderer can actually produce.
    const uint16_t heights[] = {1u, 2u, 5u, 17u, 46u, 64u, 240u};
    size_t violations = 0;
    for (const uint16_t h : heights) {
        for (uint16_t f = 0; f <= 255u; ++f) {
            const uint8_t floor = static_cast<uint8_t>(f);
            for (uint16_t b = 0; b <= 255u; ++b) {
                const uint8_t bar = static_cast<uint8_t>(b);
                const uint32_t line = gate_line_rows(bar, floor, h);
                // Only the levels a passing verdict can carry need checking:
                // power >= bar, i.e. everything from the bar up to 255.
                for (uint16_t p = b; p <= 255u; ++p) {
                    if (gate_marker_rows(static_cast<uint8_t>(p), floor, h) < line) {
                        ++violations;
                    }
                }
            }
        }
    }
    CHECK(violations == 0);
}

// -- raw-Mar THRESHOLD line (round-5 B3, real threshold since round-6) ------

TEST_CASE("Raw Mar: suppressed when it lands on the SAME row as the real line") {
    // A floor resolving to the SAME row as the real line carries no separate
    // information: on a clean spectrum (round-6) gate == Mar 10, and the
    // near pair 10/12 also maps to row 2 of a 46-px chart
    // (10*46+128)>>8 == 2, (12*46+128)>>8 == 2). Two coincident dashes
    // plus two coincident keys are worse information than one honest line,
    // so the cyan threshold stays hidden.
    CHECK(gate_line_rows(10u, 0u, 46u) == gate_line_rows(12u, 0u, 46u));
    CHECK_FALSE(gate_raw_line_visible(true, 10u, true, 10u, 0u, 46u));
    CHECK_FALSE(gate_raw_line_visible(true, 10u, true, 12u, 0u, 46u));

    // A noise-adaptive gate above the floor lands on its own row: now the
    // gap IS the information (how much stricter 3σ is than your Mar).
    CHECK(gate_raw_line_visible(true, 10u, true, 60u, 0u, 46u));
}

TEST_CASE("Raw Mar: validity rules are the magenta line's own") {
    // No measured raw anchor -> never drawn (never guess a reference).
    CHECK_FALSE(gate_raw_line_visible(false, 60u, true, 8u, 0u, 46u));
    // An UNKNOWN admission bar must not hide the one reference we do know:
    // line_valid == false short-circuits BEFORE any row comparison, even if
    // the two would have mapped to the same row.
    CHECK(gate_raw_line_visible(true, 10u, false, 0u, 0u, 46u));
    // ...and it is still drawn when it does map to a different row.
    CHECK(gate_raw_line_visible(true, 60u, false, 8u, 0u, 46u));
}

TEST_CASE("Raw Mar: in Sens mode the real line sits at or ABOVE the reference") {
    // round-6: gate = max(3σ, Mar) >= Mar, so min(shelf) + gate >=
    // min(shelf) + Mar by construction (the anchor clamps both sums to 255,
    // which is monotone and cannot invert the order). The cyan line is the
    // FLOOR: it can never stand above the magenta line, and it is drawn
    // exactly when the two bars resolve to different rows — never a
    // coincident pair, never a hidden distinct one. (Round-5 asserted the
    // OPPOSITE direction, when Mar was a CAP and gate <= Mar.)
    const uint16_t heights[] = {1u, 2u, 5u, 17u, 46u, 64u, 240u};
    const uint8_t shelves[] = {0u, 40u, 120u, 200u, 250u};
    size_t violations = 0;
    for (const uint16_t h : heights) {
        for (const uint8_t shelf : shelves) {
            for (uint16_t m = 5; m <= 200u; m += 5) {  // settings: 5..200
                const uint8_t mar = static_cast<uint8_t>(m);
                for (uint16_t g = m; g <= m + 60u && g <= 255u; ++g) {
                    // Sens: gate >= Mar (the R floor); noise may push it up
                    const uint8_t gate = static_cast<uint8_t>(g);
                    const uint32_t sum_line =
                        static_cast<uint32_t>(shelf) + gate;
                    const uint32_t sum_raw =
                        static_cast<uint32_t>(shelf) + mar;
                    const uint8_t line_bar = static_cast<uint8_t>(
                        (sum_line > 255u) ? 255u : sum_line);
                    const uint8_t raw_bar = static_cast<uint8_t>(
                        (sum_raw > 255u) ? 255u : sum_raw);
                    if (line_bar < raw_bar) ++violations;  // R floor violated
                    const bool visible =
                        gate_raw_line_visible(true, raw_bar, true, line_bar,
                                              0u, h);
                    if (visible !=
                        (gate_line_rows(raw_bar, 0u, h) !=
                         gate_line_rows(line_bar, 0u, h))) {
                        ++violations;
                    }
                }
            }
        }
    }
    CHECK(violations == 0);
}

// ---------------------------------------------------------------------------
// PHASE 3.1 — detector reject publication: match tolerance, frame cap, and
// the ONE-DIRECTIONAL merge the overlay's false-green fix stands on
// (shape_gate_logic.hpp — produced by process_spectrum_sweep, folded by
// evaluate_gate_verdicts; the slot<->ShapeGateBit tie is static_asserted in
// drone_scanner_ui.cpp, the cap/separation ties in scanner.hpp).
// ---------------------------------------------------------------------------
TEST_CASE("P3.1: match_shape_reject is empty-safe and distance-bounded") {
    ShapeRejectList empty{};
    CHECK(empty.count == 0);
    CHECK(match_shape_reject(empty, 100u) == nullptr);

    ShapeRejectList list{};
    CHECK(list.add(100u, SHAPE_SLOT_SCORE));
    CHECK(list.add(140u, SHAPE_SLOT_KURTOSIS));
    CHECK(list.count == 2);

    // Exact bin and every distance up to the tolerance match...
    CHECK(match_shape_reject(list, 100u) != nullptr);
    CHECK(match_shape_reject(list, 100u)->slot == SHAPE_SLOT_SCORE);
    CHECK(match_shape_reject(list, 96u) != nullptr);   // |d| == 4 == TOL
    CHECK(match_shape_reject(list, 104u) != nullptr);  // |d| == 4 == TOL
    // ...one bin beyond never does — the other side of the rule lives in
    // scanner.hpp (static_assert 2*TOL < CFAR_MIN_PEAK_SEPARATION).
    CHECK(match_shape_reject(list, 95u) == nullptr);   // |d| == 5
    CHECK(match_shape_reject(list, 105u) == nullptr);  // |d| == 5
    // A record the mirror never approaches stays invisible too.
    CHECK(match_shape_reject(list, 60u) == nullptr);
}

TEST_CASE("P3.1: match_shape_reject prefers the nearest record") {
    // Two records closer than production ever allows (CFAR keeps them >= 10
    // apart) — this pins the FUNCTION's nearest-wins, tie-to-first rule.
    ShapeRejectList list{};
    CHECK(list.add(50u, SHAPE_SLOT_KURTOSIS));
    CHECK(list.add(54u, SHAPE_SLOT_SCORE));
    // 53 sits 3 from the first and 1 from the second → nearest wins.
    const ShapeRejectRecord* r = match_shape_reject(list, 53u);
    CHECK(r != nullptr);
    CHECK(r->bin == 54u);
    CHECK(r->slot == SHAPE_SLOT_SCORE);
    // 52 is equidistant (2/2) → the FIRST record wins (the loop takes
    // `d < best_d`, never `<=`).
    r = match_shape_reject(list, 52u);
    CHECK(r != nullptr);
    CHECK(r->bin == 50u);
}

TEST_CASE("P3.1: ShapeRejectList::add saturates at the frame cap") {
    ShapeRejectList list{};
    for (uint8_t i = 0; i < SHAPE_REJECT_LIST_CAP; ++i) {
        CHECK(list.add(i, SHAPE_SLOT_SCORE));
    }
    CHECK(list.count == SHAPE_REJECT_LIST_CAP);
    // One record per CFAR peak is the design (scanner.hpp static_asserts
    // the tie); an overfill from a future producer DROPS, never wraps.
    CHECK_FALSE(list.add(200u, SHAPE_SLOT_SCORE));
    CHECK(list.count == SHAPE_REJECT_LIST_CAP);
    CHECK(list.records[SHAPE_REJECT_LIST_CAP - 1].bin ==
          SHAPE_REJECT_LIST_CAP - 1);
    CHECK(list.records[SHAPE_REJECT_LIST_CAP - 1].slot == SHAPE_SLOT_SCORE);
}

TEST_CASE("P3.1: merge reddens a mirror PASS and nothing else (one-way)") {
    // Mirror passed (no bits, reason -1) + detector rejected on the score
    // → red marker carrying the detector's slot: THE false-green fix.
    uint16_t mask = 0;
    int8_t reason = -1;
    merge_detector_reject(mask, reason, SHAPE_SLOT_SCORE);
    CHECK(mask == static_cast<uint16_t>(1u << SHAPE_SLOT_SCORE));
    CHECK(reason == SHAPE_SLOT_SCORE);

    // Mirror already failed EARLIER (Step 9 = slot 5): its first-fail keeps
    // precedence — the chain runs hard steps BEFORE the score combine — but
    // the score bit is still OR-ed in, so the label group draws both
    // letters (C next to V).
    mask = static_cast<uint16_t>(1u << 5);
    reason = 5;
    merge_detector_reject(mask, reason, SHAPE_SLOT_SCORE);
    CHECK(mask == static_cast<uint16_t>((1u << 5) | (1u << SHAPE_SLOT_SCORE)));
    CHECK(reason == 5);

    // "Not evaluated" (0x7F) yields to the detector's own outcome: grey
    // meant "no voice", and the detector has one.
    mask = 0;
    reason = 0x7F;
    merge_detector_reject(mask, reason, SHAPE_SLOT_KURTOSIS);
    CHECK(mask == static_cast<uint16_t>(1u << SHAPE_SLOT_KURTOSIS));
    CHECK(reason == SHAPE_SLOT_KURTOSIS);
}

TEST_CASE("P3.1: merge drops an out-of-range slot and is idempotent") {
    // A future ShapeGateBit slot that forgot to raise SHAPE_SLOT_MAX must
    // not shift a wrong bit into the mask.
    uint16_t mask = static_cast<uint16_t>(1u << 3);
    int8_t reason = -1;
    merge_detector_reject(mask, reason, SHAPE_SLOT_MAX + 1);
    CHECK(mask == static_cast<uint16_t>(1u << 3));
    CHECK(reason == -1);

    // Folding the same publication twice (same-column overwrite path in
    // evaluate_gate_verdicts can re-merge) changes nothing the second time.
    uint16_t m2 = 0;
    int8_t r2 = -1;
    merge_detector_reject(m2, r2, SHAPE_SLOT_SCORE);
    merge_detector_reject(m2, r2, SHAPE_SLOT_SCORE);
    CHECK(m2 == static_cast<uint16_t>(1u << SHAPE_SLOT_SCORE));
    CHECK(r2 == SHAPE_SLOT_SCORE);
}

// ---------------------------------------------------------------------------
// PHASE 3.2 — the Step 6b (emission extent) and Step 6c (wall-bridge) bodies
// moved verbatim into shape_gate_logic.hpp, so the detector (scanner.cpp,
// envelope data) and the gate mirror (gate_activity.cpp, raw data) judge the
// SAME rules from ONE implementation. These cases pin the RULES
// (data-independent); the residual envelope-vs-raw data difference stays
// documented as divergences (4)/(5) in gate_activity.*.
// ---------------------------------------------------------------------------

TEST_CASE("P3.2: shape_emission_extent bridges sub-fragment dips (D2)") {
    // noise 50, gate 6, margin 40:
    //   cont  = 50 + max(40/4, 6/3) = 60  (quarter power, audit D2 anchor)
    //   start = 50 + max(40/2, 6)   = 70  (half power, hysteresis trim)
    //   the Step-4 fragment bar would be 50 + 40/3 = 63.
    uint8_t buf[FFT_BIN_COUNT];
    for (size_t i = 0; i < FFT_BIN_COUNT; ++i) buf[i] = 50;
    buf[100] = 90;  // peak, margin 40
    buf[99] = 72;
    buf[98] = 62;  // dip BELOW the fragment bar (63) but >= cont (60)
    buf[97] = 75;  // second crest beyond the dip
    buf[96] = 62;
    buf[95] = 61;
    // buf[94] stays 50 (< cont) — the walk stops here.
    for (size_t i = 101; i <= 110; ++i) buf[i] = 80;
    buf[111] = 50;

    const SignalExtent ext = shape_emission_extent(
        [&buf](size_t i) { return buf[i]; },
        100, FFT_BIN_COUNT, /*gate=*/6, /*noise_floor=*/50,
        /*peak_margin=*/40, FFT_EDGE_SKIP, /*has_dc_gap=*/false);
    // The OLD half-power anchor would stop the left walk at 98 (62 < 70)
    // and trim to 99: quarter power crosses the sub-bar dip (98 stays
    // INSIDE the extent) and the trim anchors on the second crest (97) —
    // the extent EXCEEDS what the fragment walk (bar 63, stops at 99) can
    // see, which is the whole point of audit fix D2. Right side: walk to
    // 111, trim back to the first >= start bin (110).
    CHECK(ext.left == 97);
    CHECK(ext.right == 110);
    CHECK(ext.width() == 14);
}

TEST_CASE("P3.2: shape_emission_extent keeps the gate/3 floor (weak peaks)") {
    // noise 50, gate 6, margin 7 (≈ gate, the weak-peak regime):
    //   cont = 50 + max(7/4, 6/3) = 52 — the gate/3 floor, NOT the bare
    //   quarter power (50 + 1 = 51): a noise fluctuation one unit above
    //   the shelf must not carry the walk across to a far shoulder.
    //   start = 50 + max(7/2, 6) = 56.
    uint8_t buf[FFT_BIN_COUNT];
    for (size_t i = 0; i < FFT_BIN_COUNT; ++i) buf[i] = 50;
    buf[100] = 57;  // peak, margin 7
    buf[99] = 51;   // noise band: >= noise+1, < noise+gate/3
    buf[98] = 56;   // shoulder at exactly start level
    // buf[97] stays 50 — walk stop.
    buf[101] = 57;
    buf[102] = 50;

    SignalExtent ext = shape_emission_extent(
        [&buf](size_t i) { return buf[i]; },
        100, FFT_BIN_COUNT, /*gate=*/6, /*noise_floor=*/50,
        /*peak_margin=*/7, FFT_EDGE_SKIP, /*has_dc_gap=*/false);
    // Bin 99 (51) sits below cont (52): the walk never leaves the peak and
    // the 56 shoulder stays unreachable — bare quarter power (cont 51)
    // would have bridged it.
    CHECK(ext.left == 100);
    CHECK(ext.right == 101);

    // One unit up (52 == exactly cont) the walk crosses and the trim
    // anchors on the shoulder (56 >= start 56).
    buf[99] = 52;
    ext = shape_emission_extent(
        [&buf](size_t i) { return buf[i]; },
        100, FFT_BIN_COUNT, /*gate=*/6, /*noise_floor=*/50,
        /*peak_margin=*/7, FFT_EDGE_SKIP, /*has_dc_gap=*/false);
    CHECK(ext.left == 98);
}

TEST_CASE("P3.2: shape_emission_extent trims outer half-power shoulders") {
    // noise 50, gate 6, margin 40 → cont 60, start 70.
    uint8_t buf[FFT_BIN_COUNT];
    for (size_t i = 0; i < FFT_BIN_COUNT; ++i) buf[i] = 50;
    buf[100] = 90;  // peak
    buf[99] = 72;   // >= start — the trim anchor
    buf[98] = 65;   // shoulders: walked (>= cont) but never reached
    buf[97] = 65;   // start — noise shelf, trimmed away
    buf[101] = 75;
    buf[102] = 65;

    const SignalExtent ext = shape_emission_extent(
        [&buf](size_t i) { return buf[i]; },
        100, FFT_BIN_COUNT, /*gate=*/6, /*noise_floor=*/50,
        /*peak_margin=*/40, FFT_EDGE_SKIP, /*has_dc_gap=*/false);
    // Walk reaches 96 (left) / 103 (right) at cont; the trim cuts back to
    // the first bin >= start on each side: 99 and 101. The 65s at 97/98
    // and 102 are outside — MaxW maps to real bandwidth, not to shelf.
    CHECK(ext.left == 99);
    CHECK(ext.right == 101);
    CHECK(ext.width() == 3);
}

TEST_CASE("P3.2: shape_emission_extent degenerate bounds yield width 1") {
    uint8_t buf[16] = {};  // never read: the guard returns first
    auto fn = [&buf](size_t i) { return buf[i]; };
    // data_size <= edge_skip: the right walk would underflow upper_limit
    // to SIZE_MAX without the guard.
    CHECK(shape_emission_extent(fn, 5, 10, 6, 50, 40, 10, false).width() == 1);
    // peak outside the buffer: no read past the end.
    CHECK(shape_emission_extent(fn, 300, 256, 6, 50, 40, 10, false).width() == 1);
}

TEST_CASE("P3.2: shape_wall_bridge requires BOTH walls (no-DC buffer)") {
    // noise 50, gate 6, margin 40 → clip = 50 + max(40/2, 6/3) = 70.
    uint8_t buf[FFT_BIN_COUNT];
    for (size_t i = 0; i < FFT_BIN_COUNT; ++i) buf[i] = 75;
    const SignalExtent full{FFT_EDGE_SKIP_NARROW,
                            FFT_BIN_COUNT - FFT_EDGE_SKIP_NARROW - 1};  // 6..249
    auto bridge = [&buf, &full](size_t peak) {
        return shape_wall_bridge(
            [&buf](size_t i) { return buf[i]; },
            full, peak, FFT_BIN_COUNT, /*gate=*/6, /*noise_floor=*/50,
            /*peak_margin=*/40, FFT_EDGE_SKIP_NARROW, /*has_dc_gap=*/false);
    };
    // Wall-to-wall at half power → the whole-window emission (WiFi class).
    CHECK(bridge(100));
    // One wall bin below clip → not wall-to-wall (clip_level floor).
    buf[FFT_BIN_COUNT - FFT_EDGE_SKIP_NARROW - 1] = 69;
    CHECK_FALSE(bridge(100));
    buf[FFT_BIN_COUNT - FFT_EDGE_SKIP_NARROW - 1] = 75;
    buf[FFT_EDGE_SKIP_NARROW] = 69;
    CHECK_FALSE(bridge(100));
}

TEST_CASE("P3.2: shape_wall_bridge bridges the DC gap (sweep window)") {
    uint8_t buf[FFT_BIN_COUNT];
    for (size_t i = 0; i < FFT_BIN_COUNT; ++i) buf[i] = 75;
    buf[FFT_DC_SPIKE_START - 1] = 72;  // DC-adjacent left bin at half power
    const SignalExtent left_em{FFT_EDGE_SKIP_NARROW, FFT_DC_SPIKE_START - 1};
    auto left_bridge = [&buf, &left_em](size_t peak) {
        return shape_wall_bridge(
            [&buf](size_t i) { return buf[i]; },
            left_em, peak, FFT_BIN_COUNT, /*gate=*/6, /*noise_floor=*/50,
            /*peak_margin=*/40, FFT_EDGE_SKIP_NARROW, /*has_dc_gap=*/true);
    };
    // Left sideband [6..119] reaches its far wall, crosses the DC bridge
    // at half power, and the WHOLE right sideband [136..249] holds half
    // power — one wall-to-wall emission (the primary sweep WiFi gate,
    // audit D1).
    CHECK(left_bridge(100));  // peak in the left sideband
    // FPV relaxation (one-edge touch): the opposite sideband dips below
    // clip → the bridge fails, a wide analog peak at the window edge is
    // NOT rejected.
    buf[200] = 60;
    CHECK_FALSE(left_bridge(100));
    buf[200] = 75;
    // DC-adjacent bin below clip → no crossing.
    buf[FFT_DC_SPIKE_START - 1] = 69;
    CHECK_FALSE(left_bridge(100));
    buf[FFT_DC_SPIKE_START - 1] = 72;
    // Emission stops before the DC hole → it never attempted the bridge.
    const SignalExtent short_em{FFT_EDGE_SKIP_NARROW, 100};
    CHECK_FALSE(shape_wall_bridge(
        [&buf](size_t i) { return buf[i]; },
        short_em, 100, FFT_BIN_COUNT, 6, 50, 40, FFT_EDGE_SKIP_NARROW, true));

    // Right sideband [136..249] mirrored: wall + DC bridge + full left
    // sideband.
    const SignalExtent right_em{FFT_DC_SPIKE_END,
                                FFT_BIN_COUNT - FFT_EDGE_SKIP_NARROW - 1};
    auto right_bridge = [&buf, &right_em](size_t peak) {
        return shape_wall_bridge(
            [&buf](size_t i) { return buf[i]; },
            right_em, peak, FFT_BIN_COUNT, /*gate=*/6, /*noise_floor=*/50,
            /*peak_margin=*/40, FFT_EDGE_SKIP_NARROW, /*has_dc_gap=*/true);
    };
    CHECK(right_bridge(150));  // peak in the right sideband
    // One-edge touch: the LEFT sideband dips below clip → no bridge.
    buf[50] = 60;
    CHECK_FALSE(right_bridge(150));
}

TEST_CASE("P3.2: merge puts the 6b/6c publication at the earliest slot") {
    // The dual-producer slot: SHAPE_SLOT_MAXW is where BOTH the mirror's
    // raw 6b/6c walk and the detector's envelope-truth publication land
    // (the ShapeGateBit tie is static_asserted in drone_scanner_ui.cpp —
    // this host TU cannot see gate_activity.hpp).
    CHECK(SHAPE_SLOT_MAXW == 2);
    CHECK(SHAPE_SLOT_MAXW < SHAPE_SLOT_KURTOSIS);
    CHECK(SHAPE_SLOT_MAXW < SHAPE_SLOT_SCORE);

    // Detector rejected at 6b/6c, mirror passed everything it evaluated:
    // THE publication path — red at slot 2 (X).
    uint16_t mask = 0;
    int8_t reason = -1;
    merge_detector_reject(mask, reason, SHAPE_SLOT_MAXW);
    CHECK(mask == static_cast<uint16_t>(1u << 2));
    CHECK(reason == SHAPE_SLOT_MAXW);

    // Mirror first-failed LATER in the chain (Step 9 = slot 5): the
    // detector's 6b/6c reject sits EARLIER in chain order (chain order ==
    // slot order among every producible slot), so it becomes the displayed
    // first-fail — while the mask keeps BOTH bits, so both letters draw.
    mask = static_cast<uint16_t>(1u << 5);
    reason = 5;
    merge_detector_reject(mask, reason, SHAPE_SLOT_MAXW);
    CHECK(mask == static_cast<uint16_t>((1u << 5) | (1u << 2)));
    CHECK(reason == SHAPE_SLOT_MAXW);

    // Mirror first-failed EARLIER (Step 5 = slot 1): its first-fail keeps
    // precedence — the detector publication never claims a pass, only its
    // own reject, and slot 1 is the earlier reject of the merged chain.
    mask = static_cast<uint16_t>(1u << 1);
    reason = 1;
    merge_detector_reject(mask, reason, SHAPE_SLOT_MAXW);
    CHECK(mask == static_cast<uint16_t>((1u << 1) | (1u << 2)));
    CHECK(reason == 1);

    // "Not evaluated" (0x7F) yields to the detector's own outcome.
    mask = 0;
    reason = 0x7F;
    merge_detector_reject(mask, reason, SHAPE_SLOT_MAXW);
    CHECK(mask == static_cast<uint16_t>(1u << 2));
    CHECK(reason == SHAPE_SLOT_MAXW);
}

TEST_SUITE_END();
