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
 * Host-clean on purpose: this file includes ONLY constants.hpp and
 * shape_gate_logic.hpp — never scanner.hpp/scanner.cpp (they pull ch.h and
 * need the ARM toolchain). Every helper under test is the SINGLE-AUTHOR body
 * scanner.cpp itself calls, so a formula regression here is a formula
 * regression on target; there is no hand-written mirror left to drift.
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
// A-5 — 3σ IQR auto-gate clamp: floor, cap, and the measured middle.
// ---------------------------------------------------------------------------
TEST_CASE("A-5: auto_gate_from_iqr floors a silent spectrum at the gate floor") {
    CHECK(auto_gate_from_iqr(0u, DEFAULT_SPECTRUM_MARGIN) == SHAPE_ADAPT_GATE_FLOOR);
    CHECK(auto_gate_from_iqr(1u, DEFAULT_SPECTRUM_MARGIN) == SHAPE_ADAPT_GATE_FLOOR);
}

TEST_CASE("A-5: auto_gate_from_iqr never exceeds the RAW user margin") {
    CHECK(auto_gate_from_iqr(255u, DEFAULT_SPECTRUM_MARGIN) == DEFAULT_SPECTRUM_MARGIN);
    CHECK(auto_gate_from_iqr(100u, 4u) == 4u);  // user tightened below the floor: Mar wins
}

TEST_CASE("A-5: auto_gate_from_iqr measures 3σ in the middle of the range") {
    // sigma3 = (IQR * 22 + 5) / 10
    CHECK(auto_gate_from_iqr(4u, 255u) == 9);    // (88 + 5) / 10 = 9
    CHECK(auto_gate_from_iqr(10u, 255u) == 22);  // (220 + 5) / 10 = 22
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

TEST_SUITE_END();
