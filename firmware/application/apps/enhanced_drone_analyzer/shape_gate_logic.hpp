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

#ifndef SHAPE_GATE_LOGIC_HPP
#define SHAPE_GATE_LOGIC_HPP

/*
 * Pure shape-gate easing/arming helpers — SINGLE-AUTHOR formulas shared by
 * scanner.cpp (apply_shape_filters Steps 7-12 + the Step-13 EFFECTIVE-ARMING
 * mirror) and by the host-side regression tests (test_shape_filters_phase_a.cpp),
 * which could not include scanner.hpp (it pulls ch.h). Header-only, no ChibiOS
 * dependencies, no ScanConfig — every parameter is a scalar, so this header
 * compiles both on the ARM target and on the host test toolchain.
 *
 * Moved verbatim from scanner.cpp (audit F4 2026-10): the test suite
 * previously mirrored the eased limits by hand and therefore could not catch
 * arming-predicate regressions (audit F1); one formula, two consumers.
 * The structural/decision helpers (flatness_structural — A-3,
 * flatness_judgment_limit — FLAT_WIDE_BAR_PCT cap, raw_fallback_engages —
 * A-1, auto_gate_from_iqr — A-5) followed the same F4 pattern later in
 * 2026-10: their test mirrors were deleted, scanner.cpp and the host tests
 * call these single-author bodies instead.
 *
 * PHASE 3.1 (2026-12-19) added the detector reject PUBLICATION types and
 * rules (ShapeRejectRecord/List, match_shape_reject, merge_detector_reject)
 * to the same single-author contract: produced by scanner.cpp, folded into
 * the gate overlay by drone_scanner_ui.cpp, exercised by the host tests —
 * the overlay's false-green fix could not live in scanner.hpp (ch.h) or
 * gate_activity.hpp (UI headers), both invisible to the host toolchain.
 *
 * PHASE 3.2 (2026-12-20) moved the Step-6b emission-extent walk and the
 * Step-6c wall-bridge predicate here from scanner.hpp/scanner.cpp (bodies
 * verbatim, gate became an explicit parameter), so the detector and the
 * gate mirror judge the SAME two width sub-rules from ONE body — the
 * former mirror gap was KNOWN DIVERGENCE (3) in gate_activity.cpp. The
 * detector's actual 6b/6c outcome for evaluated peaks additionally
 * publishes through the PHASE 3.1 reject list (slot 2), closing the
 * envelope-vs-raw false-green on the sweep WiFi gate.
 */

#include <cstdint>
#include <cstddef>
#include <array>

#include "constants.hpp"

namespace drone_analyzer {

/**
 * @brief SENS adaptive stringency weight (0..100) for one peak (SHAPE_ADAPT_*).
 * @param peak_margin Peak elevation above the noise shelf (units)
 * @param gate Effective Step-3 gate this frame (shape_gate_margin())
 * @return 0 at/under the gate, ramping linearly to 100 at
 *         gate + SHAPE_ADAPT_SLACK_UNITS (+4 dB). Consumers apply w² easing
 *         (w2/10000), so thresholds sit near their permissive floor at small
 *         w and converge quadratically to the exact user value at w = 100.
 * @note apply_shape_filters forces w = 100 when sensitive_mode is OFF —
 *       every eased formula then collapses to the legacy behavior.
 * Stack: ~8 bytes (registers). Flash: ~40 bytes. No FP; division is by
 *       SHAPE_ADAPT_SLACK_UNITS, static_asserted > 0.
 */
inline uint8_t shape_adapt_weight(uint8_t peak_margin, uint8_t gate) noexcept {
    if (peak_margin <= gate) return 0;
    const uint32_t above = static_cast<uint32_t>(peak_margin - gate);
    const uint32_t w = (above * 100u) / static_cast<uint32_t>(SHAPE_ADAPT_SLACK_UNITS);
    return static_cast<uint8_t>((w > 100u) ? 100u : w);
}

/**
 * @brief Step-10 flatness entry guard floor (sensitivity easing stops here).
 * @note Documented: sens=95 (rssi_sens=20) => guard = max(40-20, 15) = 20.
 * Stack: 0. SRAM: 0. Flash: 0.
 */
constexpr uint8_t FLATNESS_MIN_MARGIN_FLOOR = 15;

/**
 * @brief Step-10 flatness entry guard: min peak margin for the step to run.
 * @param rssi_sens rssi_sens_units() of the same config (scanner.cpp — the
 *        expression needs ScanConfig and stays file-local there)
 * @return FLATNESS_MIN_PEAK_MARGIN (40) when rssi_sens <= 0 (threshold at
 *         or above the -95 dBm anchor, Sens <= 75), eased down by rssi_sens
 *         above the anchor, floored at FLATNESS_MIN_MARGIN_FLOOR.
 * @note SINGLE AUTHOR shared by apply_shape_filters Step 10 (run guard) and
 *       the Step-13 EFFECTIVE-ARMING flat term (audit M3 rev. 2): an armed
 *       Flat verdict may only be granted when the step would actually RUN
 *       for this peak. Byte-identical to the former inline expression —
 *       including the uint8 cast of rssi_sens — safe because the Sens
 *       range (0..100 ⇒ threshold -120..-20 dBm, RSSI_MIN_DBM floor)
 *       bounds rssi_sens at 25 <= 255, so the cast never truncates.
 * Stack: ~4 bytes. SRAM: 0. Flash: ~48 bytes. No FP.
 */
inline uint8_t flatness_min_peak_margin(int32_t rssi_sens) noexcept {
    if (rssi_sens <= 0) return FLATNESS_MIN_PEAK_MARGIN;
    return (FLATNESS_MIN_PEAK_MARGIN > static_cast<uint8_t>(rssi_sens))
        ? static_cast<uint8_t>(FLATNESS_MIN_PEAK_MARGIN - rssi_sens)
        : FLATNESS_MIN_MARGIN_FLOOR;
}

/**
 * @brief Sharpness limit above which Step 7 can mathematically REJECT.
 * @details Audit D5 dead-band: avg_margin is measured over [left..right]
 *          which INCLUDES the peak, so avg_margin <= peak_margin and
 *          sharpness = peak*100/avg >= 100 on EVERY frame. A limit of
 *          100 (or any value <= 100) can therefore never reject — a
 *          sharpness config in the dead-band is an ABSTENTION, not a
 *          verdict, and under the Sens similarity score it must not
 *          occupy a permanent ALWAYS-PASS seat (audit D-ARM — see the
 *          Step-7 arming comment in apply_shape_filters).
 * @note SINGLE AUTHOR of the dead-band ceiling: the Step-7 informative
 *       arming and the Step-13 EFFECTIVE-ARMING test
 *       (`armed_sharp_eff > SHARPNESS_NOOP_CEILING`) share it, so the
 *       score denominator and the wideband-ownership test cannot drift.
 * Stack: 0 (constexpr). SRAM: 0. Flash: 0.
 */
constexpr int32_t SHARPNESS_NOOP_CEILING = 100;

/**
 * @brief SENS eased sharpness limit — shared author of Step 7 and arming.
 * @param user_sharpness Raw ScanConfig::spectrum_peak_sharpness (0..255)
 * @param w2 adapt_w², 0..10000 (uint16: 100² fits exactly)
 * @return 100 + (user − 100)·w²/10000: the documented no-op (100) at
 *         w2 = 0 — avg includes the peak, so sharpness ≥ 100 by
 *         construction and a limit ≤ 100 can never reject (audit D5
 *         dead-band 51..100); the exact user value at w2 = 10000.
 * @note Consumed by apply_shape_filters Step 7 AND the Step-13
 *       EFFECTIVE-ARMING test (audit M3 rev. 2).
 * Stack: ~8 bytes (register). SRAM: 0. Flash: ~40 bytes. No FP.
 */
inline int32_t eased_sharpness_limit(uint8_t user_sharpness, uint16_t w2) noexcept {
    return 100 +
        ((static_cast<int32_t>(user_sharpness) - 100) *
         static_cast<int32_t>(w2)) / 10000;
}

/**
 * @brief SENS eased flatness limit — shared author of Step 10 and arming.
 * @param user_flatness Raw ScanConfig::spectrum_flatness (0..255)
 * @param w2 adapt_w², 0..10000
 * @return F + (100 − F)·(10000 − w²)/10000 after saturating F to
 *         SPECTRUM_FLATNESS_PCT_MAX: ≤ 100 always (pct > 100 unreachable ⇒
 *         100 is the abstain ceiling), exact user F at w2 = 10000.
 * @note DOMAIN GUARD (audit D-CFG-RANGE) lives here: the `(100 − F)` term
 *       is UNSIGNED — an F of 101..255 underflows it, the /10000 quotient
 *       then overflows the narrowing cast and the limit comes out as
 *       garbage. Shipped producers clamp 0..100 (settings_manager parse +
 *       NumberField), but this chain eats a raw ScanConfig. Consumed by
 *       apply_shape_filters Step 10 AND Step-13 EFFECTIVE-ARMING (M3 rev. 2).
 * @note ARMING COMPARISON: `< FLATNESS_EFFECTIVE_CEILING` (constants.hpp,
 *       audit F1 2026-10) — a limit of 99 is an abstention, not a verdict.
 * Stack: ~8 bytes. SRAM: 0. Flash: ~56 bytes. No FP.
 */
inline uint16_t eased_flatness_limit(uint8_t user_flatness, uint16_t w2) noexcept {
    const uint16_t flat_user =
        (user_flatness > SPECTRUM_FLATNESS_PCT_MAX)
            ? static_cast<uint16_t>(SPECTRUM_FLATNESS_PCT_MAX)
            : static_cast<uint16_t>(user_flatness);
    return static_cast<uint16_t>(flat_user +
        static_cast<uint16_t>(
            ((static_cast<uint32_t>(SPECTRUM_FLATNESS_PCT_MAX) - flat_user) *
             (10000u - w2)) / 10000u));
}

/**
 * @brief SENS eased valley-depth limit — shared author of Step 9 and arming.
 * @param user_valley_depth Raw ScanConfig::spectrum_valley_depth (0..200,
 *        settings clamp) — 0 is the documented DISABLE sentinel and is
 *        excluded by the valley_outer run guard before this helper runs.
 * @param peak_margin raw_peak − noise_floor (Step 3 gate already cleared,
 *        so >= 1).
 * @param w2 adapt_w², 0..10000.
 * @return D + (peak_margin/3 + 1)·(10000 − w²)/10000: the exact user D at
 *         w² = 10000 (Sens OFF byte-identity), the smooth-flank ceiling
 *         (margin/3 + 1) added at w² = 0. MAX-POLARITY (a HIGHER limit is
 *         MORE permissive: reject iff max_valley >= limit).
 * @note SMOOTH-FLANK REACH: the settings-preview scale reads the same bound
 *       from constants.hpp (SPECTRUM_VALLEY_SMOOTH_REACH = 84) — on a smooth
 *       monotone skirt the Step-4 walk caps the FIRST probed flank bin at
 *       peak_margin/3, so a user D above that bound can never reject there;
 *       only terrain that RISES inside the 6-bin window (plateau / second
 *       lobe beyond a one-bin edge dip) can. One bound, two documents.
 * @note Consumed by apply_shape_filters Step 9 AND the Step-9
 *       INFORMATIVE-ARMING capability test (audit D-ARM ext. 2026-10,
 *       regime (3) in constants.hpp): one formula, so the arming test
 *       cannot drift from what the chain runs. uint16: 200 + 86 = 286 max.
 * Stack: ~8 bytes (register). SRAM: 0. Flash: ~48 bytes. No FP.
 */
inline uint16_t eased_valley_limit(uint8_t user_valley_depth, uint8_t peak_margin, uint16_t w2) noexcept {
    return static_cast<uint16_t>(user_valley_depth) +
        static_cast<uint16_t>(
            (static_cast<uint32_t>(peak_margin / 3u + 1u) *
             (10000u - w2)) / 10000u);
}

/**
 * @brief SENS eased symmetry limit — shared author of Step 11 and arming.
 * @param user_symmetry Raw ScanConfig::spectrum_symmetry (0..100, settings
 *        clamp) — 0 is the documented DISABLE sentinel, excluded by the
 *        Step-11 run guard before this helper runs.
 * @param w2 adapt_w², 0..10000.
 * @return user·w²/10000 (MIN-POLARITY: reject iff sym_pct < limit). At
 *         w² = 10000 the exact user Y (Sens OFF byte-identity); the
 *         INTEGER TRUNCATION to 0 for user·w² < 10000 is the vacuous-bar
 *         regime: ok = (sym_pct >= 0) is then true for EVERY geometry, so
 *         a zero limit can never reject — see the Step-11
 *         INFORMATIVE-ARMING capability test (audit D-ARM ext. 2026-10,
 *         regime (4) in constants.hpp).
 * @note Consumed by apply_shape_filters Step 11 AND its arming — one
 *       formula, cannot drift.
 * Stack: ~4 bytes (register). SRAM: 0. Flash: ~32 bytes. No FP.
 */
inline uint8_t eased_sym_limit(uint8_t user_symmetry, uint16_t w2) noexcept {
    return static_cast<uint8_t>(
        (static_cast<uint32_t>(user_symmetry) * w2) / 10000u);
}

/**
 * @brief Step-10 STRUCTURAL flatness head — w-independent (A-3 2026-10).
 * @param user_flatness Raw ScanConfig::spectrum_flatness (F = 0 disables)
 * @param peak_margin raw_peak − noise_floor (Step 3 gate already cleared)
 * @param min_peak_margin flatness_min_peak_margin(rssi_sens) of the same
 *        config (FLATNESS_MIN_PEAK_MARGIN when Sens <= 75)
 * @param width DC-gap-corrected fragment width in bins (effective_width)
 * @return F > 0 AND (margin floor cleared OR wide-fragment waiver) — the
 *         exact conjunction scanner.cpp Step 10 arms on and the A-1 raw set
 *         reuses WITHOUT the w-term (raw_armed_flat).
 * @note SINGLE AUTHOR shared by apply_shape_filters (flat_structural,
 *       flat_outer) and the host-side A-3 tests (audit: the test mirror of
 *       this predicate is gone). The `w > 0` outer stays in scanner.cpp
 *       (flat_outer) — the structural head must not depend on w: A-1 needs
 *       it Sens-OFF-shaped. Stack: 0 (register). SRAM: 0. Flash: ~32 bytes.
 */
inline bool flatness_structural(uint8_t user_flatness, uint8_t peak_margin,
                                uint8_t min_peak_margin, size_t width) noexcept {
    if (user_flatness == 0) return false;
    return (peak_margin >= min_peak_margin) ||
           (width >= FLATNESS_WIDE_WAIVER_BINS);
}

/**
 * @brief Step-10 flatness PASS/FAIL limit — eased value capped at
 *        FLAT_WIDE_BAR_PCT (judgment cap 2026-10).
 * @param user_flatness Raw ScanConfig::spectrum_flatness (0..255)
 * @param w2 adapt_w² (0..10000); the A-1 fallback and Sens OFF both pass
 *        10000, where the cap is provably inert (eased = clamp(F) <=
 *        max(F, bar) ⇒ limit = eased for every F — raw F for in-domain
 *        F <= 100, the domain-guarded 100 for F > 100)
 * @return min(eased_flatness_limit(F, w2), max(F, FLAT_WIDE_BAR_PCT)):
 *         w-easing may relax the bar toward 100 for marginal peaks but
 *         never above FLAT_WIDE_BAR_PCT; a user F >= 85 is never tightened
 *         below what was asked (max(F, bar) ⇒ limit ≡ F for every in-domain
 *         F >= 85; out-of-domain F keeps the domain-guarded eased value,
 *         unchanged by the cap).
 * @note SCOPE: consumed ONLY by the Step-10 judgment site. ARMING keeps the
 *       uncapped eased_flatness_limit (see its @note in constants.hpp —
 *       capping the arming comparison would re-open the F1 phantom-seat
 *       band), and the Step-13 EFFECTIVE-ARMING mirror stays on the
 *       uncapped value for the same reason: the cap lowers a verdict limit
 *       only inside an ALREADY-ARMED seat, so it can only ADD rejection
 *       where the mirror already reads armed (safe direction, no drift).
 * Stack: ~8 bytes (register). SRAM: 0. Flash: ~40 bytes. No FP.
 */
inline uint16_t flatness_judgment_limit(uint8_t user_flatness, uint16_t w2) noexcept {
    const uint16_t eased = eased_flatness_limit(user_flatness, w2);
    const uint16_t bar = (user_flatness > FLAT_WIDE_BAR_PCT)
        ? static_cast<uint16_t>(user_flatness)
        : static_cast<uint16_t>(FLAT_WIDE_BAR_PCT);
    return (eased < bar) ? eased : bar;
}

/**
 * @brief A-1 raw-fallback decision (fail-closed, 2026-10): engage the
 *        Sens-OFF ladder exactly when easing silenced the WHOLE group.
 * @param sens_parallel config_.sensitive_mode (Sens OFF ⇒ never engages)
 * @param sim_armed the EASED armed set (ShapeVerdict::sim_armed pre-switch)
 * @param raw_armed the raw Sens-OFF armed set (limits at w2 = 10000)
 * @return true iff Sens ON AND the eased similarity set is empty AND the
 *         raw set is not — the caller then switches sim_armed to the raw
 *         set and w2 to 10000 (byte-identical Sens-OFF ladder).
 * @note SINGLE AUTHOR shared by apply_shape_filters and the host-side A-1
 *       tests (the test's mirror of this boolean is gone). SHAPE_SIM_MASK
 *       lives in constants.hpp (bits 0..4, the five similarity steps).
 * Stack: 0 (register). SRAM: 0. Flash: ~24 bytes.
 */
inline bool raw_fallback_engages(bool sens_parallel, uint16_t sim_armed,
                                 uint16_t raw_armed) noexcept {
    return sens_parallel &&
           ((sim_armed & SHAPE_SIM_MASK) == 0u) &&
           ((raw_armed & SHAPE_SIM_MASK) != 0u);
}

/**
 * @brief SENS auto-gate core: 3σ from the usable-bin IQR, with the RAW user
 *        margin as the FLOOR and a bounded multiple of it as the CAP
 *        (round-6 R-THRESHOLD + audit 2026-12-29 anti-runaway).
 *        Floor side: never below the Mar the cyan "R" line draws (A-5 2026-10
 *        had Mar as the CAP, which is exactly what let the gate sit under R —
 *        the "detections below R" class round-6 closes).
 *        Cap side: never above SHAPE_ADAPT_GATE_CAP_MULTIPLIER × Mar, so a
 *        busy spectrum cannot drive the gate (and, through
 *        sweep_tbd_effective_threshold, the TBD confirm floor) to the 13.2-51 dB
 *        the uncapped round-6 formula reached.
 * @param iqr p75 − p25 of the usable bins (0 if p75 <= noise floor), as
 *        extracted by the caller from its Step-1 scratch buffer
 * @param mar_floor the RAW user spectrum_margin (never the Sens-relaxed
 *        base — the old Mar − 2 cap collapsed the clamp to [8, 8] at
 *        default Mar 10 and killed the measurement)
 * @return clamp(max(3σ, raw Mar), raw Mar, MULTIPLIER × raw Mar):
 *         3σ ≈ (IQR×22 + 5)/10 (σ ≈ IQR/1.349); never below the user Mar
 *         (the R threshold), never above MULTIPLIER × it; the cap saturates
 *         at 255 BEFORE the uint8 narrowing (mar <= 200 × 2 = 400 would
 *         otherwise wrap — a bare cast would return 144 and violate the very
 *         floor this function exists to enforce). Explicit tightening
 *         (Mar < SHAPE_ADAPT_GATE_FLOOR) still wins VERBATIM, before the cap
 *         is even evaluated — an explicit tightening is always respected
 *         exactly (A-5 rule kept).
 * @note SINGLE AUTHOR shared by update_auto_gate() and the host-side
 *       R-threshold tests (audit: the test mirror of this clamp is gone).
 *       Stack: ~8 bytes (uint16 temps, registers). SRAM: 0. Flash: ~64 bytes.
 *       No FP. Every Step-3 gate, its display mirror and every sweep_tbd_*
 *       threshold read this one value, so they cannot disagree (audit DE-1).
 */
inline uint8_t auto_gate_from_iqr(uint8_t iqr, uint8_t mar_floor) noexcept {
    const uint16_t sigma3 = static_cast<uint16_t>(
        (static_cast<uint32_t>(iqr) * SHAPE_ADAPT_SIGMA3_NUM +
         SHAPE_ADAPT_SIGMA3_DEN / 2u) / SHAPE_ADAPT_SIGMA3_DEN);
    // Explicit tightening (Mar < FLOOR): Mar wins verbatim, 3σ ignored —
    // unchanged A-5 rule; the returned value IS the R threshold there.
    if (mar_floor < SHAPE_ADAPT_GATE_FLOOR) return mar_floor;
    // ANTI-RUNAWAY CAP (audit 2026-12-29): the measurement may tighten the
    // user's bar at most SHAPE_ADAPT_GATE_CAP_MULTIPLIER times. Saturated to
    // 255 here so the narrowing below can never wrap.
    uint16_t cap = static_cast<uint16_t>(mar_floor) *
                   SHAPE_ADAPT_GATE_CAP_MULTIPLIER;
    if (cap > 255u) cap = 255u;
    const uint16_t measured = (sigma3 > cap) ? cap : sigma3;
    // R THRESHOLD (round-6): never below the user's Mar; 3σ may exceed it up
    // to the cap — the noise-adaptive, STRICTER direction survives
    // (SHAPE_ADAPT_* #1), the runaway does not.
    return (measured > mar_floor) ? static_cast<uint8_t>(measured)
                                  : static_cast<uint8_t>(mar_floor);
}

// ============================================================================
// DETECTOR REJECT PUBLICATION — PHASE 3.1 (audit 2026-12-19)
// ============================================================================
//
// The gate overlay's mirrored chain (gate_activity.cpp::evaluate_candidate_
// gates) evaluates Steps 3..11 only: Steps 12-15 never run on the UI thread
// (gate_activity.hpp), and the Sens score combine (apply_shape_filters,
// "PARALLEL COMBINE") is scanner-internal state the mirror cannot re-derive
// without duplicating the whole D-ARM arming ladder. A candidate the
// DETECTOR rejected on exactly those paths therefore used to render green —
// the overlay's false-green defect (audit PHASE 3.1).
//
// PHASE 3.2 extended the SAME record with the Step 6b/6c width outcome
// (slot 2 — SHAPE_SLOT_MAXW): the mirror now computes both sub-rules from
// the shared bodies too, but on RAW bins while the detector walks the
// envelope, so the detector's verdict stays the authority the merge
// prefers (see ShapeRejectRecord below).
//
// The detector publishes those rejects PER FRAME through
// DroneScanner::process_spectrum_sweep(..., ShapeRejectList*), and
// DroneScannerUI::evaluate_gate_verdicts() folds them into its mirrored
// verdicts. ONE DIRECTIONAL by design: a publication can only REDDEN a
// candidate the mirror passed, never green one the mirror rejected — where
// the detector stayed silent the overlay keeps the gate-law prediction the
// KNOWN DIVERGENCES note (gate_activity.cpp) documents.
//
// Header-only scalar logic on purpose: scanner.cpp produces, drone_scanner_
// ui.cpp consumes, the host tests exercise both rules without scanner.hpp
// (ch.h) or the UI headers.

/** @brief One detector-side shape rejection the UI mirror cannot re-derive
 *  FAITHFULLY. Records the two mirror-silent reject paths (score combine,
 *  Step 12 kurtosis) AND — PHASE 3.2 — the Step 6b/6c outcome: the mirror
 *  now runs both sub-rules from the shared body, but on RAW bins and the
 *  p25 shelf, while the detector walks the spatial envelope and the
 *  demoted width_floor, so its verdict is the authority (one-directional
 *  merge below can only add red). Every other mirror-visible reject
 *  (Steps 3..11 fragment chain) stays UNRECORDED — the mirror already
 *  paints those from its own chain.
 */
struct ShapeRejectRecord {
    uint8_t bin{};   ///< CFAR peak apex bin (spectrum.db.data() indexing)
    uint8_t slot{};  ///< ShapeGateBit display SLOT of the rejecting step
};

/// Per-frame cap: a frame holds at most CFAR_MAX_CONCURRENT_PEAKS peaks.
/// That constant lives in scanner.hpp (ch.h), invisible to this header, so
/// the tie is a static_assert in scanner.hpp.
constexpr uint8_t SHAPE_REJECT_LIST_CAP = 8;

/** @brief Per-frame publication list: one record per mirror-silent reject,
 *  cleared by process_spectrum_sweep() on EVERY call before the peak loop —
 *  records can never outlive the frame that produced them.
 */
struct ShapeRejectList {
    std::array<ShapeRejectRecord, SHAPE_REJECT_LIST_CAP> records{};
    uint8_t count{0};

    /** @brief Append a record; drops it when the frame's cap is reached
     *  (cannot happen with one record per CFAR peak — belt and braces for
     *  future producers). Overfill drops are counted nowhere by design: an
     *  overlay letter is an annotation, never gate state.
     *  @return true when stored.
     */
    bool add(uint8_t bin, uint8_t slot) noexcept {
        if (count >= static_cast<uint8_t>(records.size())) return false;
        records[count] = ShapeRejectRecord{bin, slot};
        ++count;
        return true;
    }
};

/// ShapeGateBit slots the detector can publish. The mirror computes slots
/// 0..7 itself from its own chain; the publication therefore carries the
/// mirror-SILENT paths (11/12) PLUS the PHASE 3.2 6b/6c outcome at slot 2 —
/// the mirror walks those two sub-rules on RAW bins, so the detector's
/// ENVELOPE verdict is the authority the one-directional merge prefers.
constexpr uint8_t SHAPE_SLOT_MAXW = 2;       // ShapeGateBit::Step6_MaxWidth
constexpr uint8_t SHAPE_SLOT_KURTOSIS = 11;  // ShapeGateBit::Step12_Kurtosis
constexpr uint8_t SHAPE_SLOT_SCORE = 12;     // ShapeGateBit::Score_Combine
/// ShapeVerdict::reject_step "not recorded" sentinel: every reject the
/// mirror already paints stays unrecorded on purpose (no redundant work,
/// no double source of truth).
constexpr uint8_t SHAPE_REJECT_NONE = 0xFF;
/// Highest slot merge_detector_reject accepts — defense in depth for a
/// future slot added to ShapeGateBit but not to this rule.
constexpr uint8_t SHAPE_SLOT_MAX = 12;

/** @brief Matcher tolerance in bins between a mirrored candidate and a
 *  published detector peak.
 *  @note UNIQUENESS: CFAR non-max suppression keeps detector apexes
 *       >= CFAR_MIN_PEAK_SEPARATION (10) bins apart (scanner.hpp), and
 *       4 + 4 < 10, so two records can never both fall inside the
 *       tolerance of one candidate — the nearest match below is unique
 *       (a tie of equidistant records is impossible; the loop would take
 *       the lower index anyway).
 *  @note WHY A TOLERANCE AT ALL: both sides read the SAME frame buffer
 *       (raw_sp = spectrum.db.data(), scanner.cpp) but pick peaks
 *       differently — the detector refines to the crest apex
 *       (refine_crest_to_raw_apex), the mirror anchors a plateau on its
 *       LEFT edge (v > left && v >= right). The picks coincide on any
 *       strict peak and can differ by the plateau width on a flat top —
 *       a case the flatness gate usually rejects anyway.
 */
constexpr uint8_t SHAPE_REJECT_MATCH_TOL = 4;

/** @brief Nearest published detector reject for a mirrored candidate bin.
 *  @param list this frame's publication (never modified)
 *  @param bin the mirrored candidate's bin (GateVerdict::bin)
 *  @return the record within SHAPE_REJECT_MATCH_TOL bins, or nullptr when
 *          the list is empty or nothing is close enough.
 *  @note O(count), count <= 8, at most 4 candidate matches per slice —
 *       no early-exit subtleties worth the code.
 * Stack: ~8 bytes (one int32 distance). SRAM: 0. Flash: ~48 bytes. No FP.
 */
[[nodiscard]] inline const ShapeRejectRecord* match_shape_reject(
    const ShapeRejectList& list, uint8_t bin) noexcept {
    const ShapeRejectRecord* best = nullptr;
    int32_t best_d = static_cast<int32_t>(SHAPE_REJECT_MATCH_TOL) + 1;
    for (uint8_t i = 0; i < list.count; ++i) {
        const uint8_t rbin = list.records[i].bin;
        const int32_t d = (rbin > bin)
            ? static_cast<int32_t>(rbin) - static_cast<int32_t>(bin)
            : static_cast<int32_t>(bin) - static_cast<int32_t>(rbin);
        if (d <= static_cast<int32_t>(SHAPE_REJECT_MATCH_TOL) && d < best_d) {
            best = &list.records[i];
            best_d = d;
        }
    }
    return best;
}

/** @brief Fold one detector reject into a mirror verdict's failed-slot pair.
 *  ONE DIRECTIONAL (the phase's core rule) — the mask only ever GROWS:
 *  - the slot bit is OR-ed into gates_failed_mask — the label group then
 *    draws the detector's letter next to any mirror letters;
 *  - reject_reason (first-fail) becomes the detector's slot whenever that
 *    slot is EARLIER in the chain: -1 (mirror passed every evaluated gate)
 *    and 0x7F (mirror did not evaluate) both yield, and so does a mirror
 *    first-fail at a LATER slot — among every slot a producer can set,
 *    chain order == slot order (Step 3(0) .. Step 11(7), then the PHASE
 *    3.2 6b/6c sub-rules at slot 2, then kurtosis 11 / score 12), so the
 *    numerically smaller slot IS the earlier reject. A mirror first-fail at
 *    an EARLIER slot keeps precedence — the mirror saw that step reject on
 *    its own data, and the detector publication carries only the step that
 *    rejected for IT (never a claim the detector passed something);
 *  - a detector ACCEPT never touches the pair: the mirror's rejection (a
 *    documented divergence) stays drawn, and an accepted candidate keeps
 *    its mirror verdict untouched.
 *  An out-of-range slot (future ShapeGateBit edit that forgot this rule's
 *  constants) is dropped rather than shifted into a wrong bit.
 * Stack: 0 (references). SRAM: 0. Flash: ~40 bytes. No FP.
 */
inline void merge_detector_reject(uint16_t& gates_failed_mask,
                                  int8_t& reject_reason,
                                  uint8_t slot) noexcept {
    if (slot > SHAPE_SLOT_MAX) return;
    gates_failed_mask |= static_cast<uint16_t>(1u << slot);
    if (reject_reason == -1 || reject_reason == 0x7F || slot < static_cast<uint8_t>(reject_reason)) {
        reject_reason = static_cast<int8_t>(slot);
    }
}

// ============================================================================
// SHARED 6b/6c WIDTH SUB-RULES — PHASE 3.2 (audit 2026-12-20)
// ============================================================================
//
// Step 6b (emission extent — "the real MaxW semantics") and Step 6c
// (edge-clip wall-bridge guard, sweep only) live in scanner.cpp::
// apply_shape_filters. Both bodies moved HERE verbatim (audit F4
// pattern): the gate mirror (gate_activity.cpp::evaluate_candidate_gates)
// now judges the same two sub-rules from the same single-author code —
// its former "6b/6c not mirrored" gap was KNOWN DIVERGENCE (3).
//
// The ONLY member state the originals read was DroneScanner::
// shape_gate_margin(); the gate is an explicit parameter now. The detector
// passes its D3 SINGLE-SNAPSHOT gate_snapshot (the Step-6b walk used to
// re-derive the gate live mid-chain — the last remaining derivation the
// snapshot contract did not cover); the mirror passes overlay.margin_gate
// (byte-identical effective gate — GateOverlay contract).
//
// Data note: the detector walks the SPATIAL ENVELOPE (ScanConfig::
// spectrum_envelope_enabled, default ON) and the demoted width_floor,
// while the mirror walks RAW bins and the p25 shelf (KNOWN DIVERGENCES
// (4)/(5), gate_activity). The shared body makes that residual a pure
// DATA difference — never a rule difference — and the detector's actual
// 6b/6c outcome for evaluated peaks publishes through ShapeRejectList
// (SHAPE_SLOT_MAXW), so an evaluated candidate shows the detector's
// truth rather than the mirror's raw prediction.

/**
 * @brief Contiguous extent of the RF emission containing a peak.
 * @note Inclusive bin range [left, right]. width() == 1 for a degenerate
 *       (peak-only) extent.
 */
struct SignalExtent {
    size_t left;
    size_t right;
    [[nodiscard]] size_t width() const noexcept { return right - left + 1; }
};

/**
 * @brief Measure the FULL emission extent around a peak (two-level
 *        hysteresis segmentation over one frame or one envelope image).
 * @tparam BinFn Callable size_t -> uint8_t (bin power accessor). Non-virtual,
 *         inlined — zero-overhead abstraction. Pass a frame reader
 *         ([data](size_t i){ return data[i]; }) or a multi-frame
 *         OR-envelope reader for TBD.
 * @param peak_idx     Candidate peak bin
 * @param data_size    Buffer length (FFT_BIN_COUNT for raw spectrum,
 *                     COMPOSITE_SIZE for the LG buffer) — every walk and
 *                     trim indexes against it.
 * @param gate         Effective Step-3 gate for this chain run: the D3
 *                     single-snapshot gate_snapshot from the detector,
 *                     overlay.margin_gate (shape_gate_display_try value)
 *                     from the mirror. Drives the start/continuation
 *                     floors below.
 * @param noise_floor  Width-anchor shelf the levels are computed from:
 *                     the frame's p25 on a clean spectrum, the p10
 *                     fallback in an occupied band (audit fix W1 —
 *                     apply_shape_filters passes width_floor; the mirror
 *                     has only the p25 shelf — divergence (4)).
 * @param peak_margin  Elevation of the peak above the P25 shelf in the SAME
 *                     data (bin_value(peak_idx) - p25). Drives the
 *                     half-power continuation anchor.
 * @param edge_skip    Edge bins to skip (FFT_EDGE_SKIP / FFT_EDGE_SKIP_NARROW)
 * @param has_dc_gap   true = DC spike bins (120-135) are a hard boundary —
 *                     the walk NEVER bridges them (ADC offset energy)
 * @return Extent [left, right]: expansion continues while bins >= the
 *         QUARTER-POWER continuation level noise_floor +
 *         max(peak_margin/4, gate/3) — deliberately BELOW the Step-4
 *         fragment bar (noise + margin/3), so shallow dips the fragment
 *         stopped at still bridge and the extent can genuinely EXCEED
 *         the fragment. Hysteresis trim then removes outer shoulders that
 *         never reached noise_floor + max(gate, peak_margin/2)
 *         (half-power trim — for smooth skirts the extent therefore
 *         still ends at the -6 dB point, keeping MaxW ≈ real bandwidth).
 * @note QUARTER-POWER ANCHOR (audit fix D2): with the old half-power
 *       continuation anchor, cont >= Step-4 bar always held, so the extent
 *       was a strict SUBSET of the fragment by construction — the Step 6b
 *       MaxW check could never fire after Step 6 and dedup recorded only
 *       one crest of a rippled top. Quarter-power keeps
 *       cont_elevation <= margin/3 (margin/4 < margin/3; gate/3 <= margin/3
 *       since margin >= gate by Step 3) — STRICTLY below the fragment bar
 *       whenever margin > gate; at margin == gate the two levels coincide,
 *       which is behaviorally safe because Step 6 (the fragment check)
 *       then enforces the identical MaxW verdict — while the gate/3 floor
 *       keeps weak peaks (margin ≈ gate) out of the ~2-unit noise sigma
 *       band; interior dips deeper than quarter-power still split the
 *       emission (legit video+audio nulls), shallow ripples merge
 *       (WiFi crest-to-crest).
 * @pre peak_margin == bin_value(peak_idx) - THE P25 SHELF and
 *      peak_margin >= gate when called from apply_shape_filters (Step 3
 *      guarantees this; the gate mirror may feed a sub-gate candidate
 *      from its FULL CHAIN — the trim then collapses the extent to the
 *      peak itself, width() == 1, which can never falsely reject). The
 *      floor parameter may be the DEMOTED width-anchor shelf (audit fix
 *      W1: p10 in an occupied band), i.e. <= the p25 shelf the margin was
 *      measured from — every derived level then sits lower, the walk
 *      widens and the trim loosens, which is the intended
 *      contaminated-frame behavior. The trim loops are bounded by
 *      peak_idx and never extend the extent past the peak, and the peak
 *      stays >= start_level because start_level is computed from the same
 *      (lower or equal) floor.
 * @note Stack: ~24 bytes. Flash: ~140 bytes. No allocation, no float, O(n).
 */
template <typename BinFn>
[[nodiscard]] inline SignalExtent shape_emission_extent(
    BinFn&& bin_value,
    size_t peak_idx,
    size_t data_size,
    uint8_t gate,
    uint8_t noise_floor,
    uint8_t peak_margin,
    size_t edge_skip,
    bool has_dc_gap) noexcept {
    // Defense-in-depth guard (mirror of tbd_peak_is_narrowband). Callers
    // (apply_shape_filters Step 6b) guarantee validity, but data_size <=
    // edge_skip would underflow upper_limit to SIZE_MAX and free-run the
    // right walk out of bounds; peak_idx >= data_size would read past the
    // buffer on the first right-walk step. Degenerate extent: width()==1 —
    // passes any MaxW check and dedup records only the peak bin itself,
    // so the fallback cannot over-suppress neighbouring emissions.
    if (data_size <= edge_skip || peak_idx >= data_size) {
        return SignalExtent{peak_idx, peak_idx};
    }

    // Trim level: the emission must reach max(gate, −6 dB) = the
    // HALF-POWER start of the hysteresis pair (cont_level <= start_level
    // always: gate > gate/3). For weak peaks (peak_margin ≈ gate)
    // half_power < gate, so this is the Step 3 gate — unchanged legacy
    // behavior; for strong peaks the −6 dB band IS the emission.
    // uint16 arithmetic: noise_floor (<=255) + max(peak_margin/2, gate)
    // (<=200) cannot wrap.
    const uint8_t half_power = static_cast<uint8_t>(peak_margin / 2);
    const uint16_t start_level = static_cast<uint16_t>(noise_floor) + ((half_power > gate) ? half_power : gate);
    // Continuation anchor floor: gate/3 keeps weak peaks (peak_margin ≈
    // gate) out of the noise fluctuation band (callers supply gate >= 3,
    // so gate/3 >= 1; the ternary is defense-in-depth for the mirror's
    // gate-off cache). The anchor VALUE itself is quarter-power — see the
    // CONTINUATION ANCHOR comment below.
    const uint8_t gate_floor = (gate >= 3) ? static_cast<uint8_t>(gate / 3) : 1;
    // CONTINUATION ANCHOR (audit fix D2 — see @note above): quarter-power
    // sits strictly below the Step-4 fragment bar (margin/3, /2 when
    // very_strong) so the extent can exceed the fragment; the gate/3 floor
    // protects weak peaks. cont_elevation <= start_elevation by
    // construction (margin/4 <= margin/2, gate/3 <= gate), so the
    // hysteresis pair stays ordered (cont_level <= start_level).
    const uint8_t quarter_power = static_cast<uint8_t>(peak_margin / 4);
    const uint8_t cont_elevation = (quarter_power > gate_floor) ? quarter_power : gate_floor;
    const uint16_t cont_level =
        static_cast<uint16_t>(noise_floor) + cont_elevation;
    const size_t upper_limit = data_size - edge_skip;

    SignalExtent ext{peak_idx, peak_idx};
    while (ext.left > edge_skip) {
        const size_t prev = ext.left - 1;
        if (has_dc_gap && prev >= FFT_DC_SPIKE_START && prev < FFT_DC_SPIKE_END) break;
        if (bin_value(prev) < cont_level) break;
        --ext.left;
    }
    while (ext.right < upper_limit - 1) {
        const size_t next = ext.right + 1;
        if (has_dc_gap && next >= FFT_DC_SPIKE_START && next < FFT_DC_SPIKE_END) break;
        if (bin_value(next) < cont_level) break;
        ++ext.right;
    }
    // Hysteresis trim: an emission exists only where at least one bin
    // reached the trim level max(gate, −6 dB). Outer shoulders that stayed
    // between cont_level and start_level are noise shelf — trim them.
    // Bounded: the peak itself is >= start_level (see @pre).
    while (ext.left < peak_idx && bin_value(ext.left) < start_level) ++ext.left;
    while (ext.right > peak_idx && bin_value(ext.right) < start_level) --ext.right;
    return ext;
}

/**
 * @brief Step 6c WALL-BRIDGE edge-clip predicate (sweep only — the caller
 *        gates it on reject_edge_clipped=true).
 *
 * Moved verbatim from scanner.cpp::apply_shape_filters (the
 * reject_edge_clipped block); the rule rationale below is the detector's
 * own audit-trail comment, kept with the body it documents.
 *
 * BOTH-EDGES RULE (FPV-relaxed): an emission is a clipped fragment
 * ONLY when it spans the ENTIRE usable slice window (>= ~17.8 MHz
 * wall-to-wall at the half-power level), which no FPV channel does
 * (analog video at −6 dB: 8-14 MHz) but WiFi/BT-wide OFDM (20-40+
 * MHz) does at EVERY sweep position.
 * FIX (audit D1 — WAS DEAD CODE): the Step-4/emission walks are
 * DC-gap bounded (has_dc_gap=true), so a single extent can touch at
 * most ONE window wall (left sideband caps at bin 119, right starts
 * at 136) — the old `clip_left && clip_right` on one extent was
 * structurally false for EVERY peak and rejected nothing while the
 * docs called this "the primary sweep WiFi gate". The rule now
 * BRIDGES the DC gap: the emission must reach its FAR window wall at
 * half power, its DC-adjacent bin must hold half power, the opposite
 * DC-adjacent bin must hold half power, and the whole opposite
 * sideband must hold half power up to its own wall — one continuous
 * wall-to-wall emission across the window.
 * Why not single-edge: the retune grid (f_min + k*step) is FIXED
 * across passes, so a fat FPV peak (~10-15 MHz) sits at a fixed
 * phase inside the slice — if that phase puts one skirt on the
 * boundary, the old single-edge rule rejected it on EVERY pass
 * (the "wide FPV sails past the scanner almost always" failure).
 * One-edge touches never satisfy the bridge (the opposite sideband is
 * not full) → the FPV relaxation survives; two adjacent emitters
 * filling the window wall-to-wall are indistinguishable from one
 * 17.8 MHz emission across the DC hole and are rejected as such.
 * clip_level = half-power (peak − 6 dB floored at gate/3), as
 * documented — it is >= the emission walk's quarter-power walk level,
 * so wall tests are strictly stronger than the walk that found the
 * boundary. DB scan passes reject_edge_clipped=false: VTX drift may
 * sit at the DB window edge BY DESIGN and must not be rejected.
 *
 * @param data        Bin power accessor (the detector's shape_data
 *                    envelope / the mirror's raw slice).
 * @param emission    The Step-6b extent of the same peak — its wall
 *                    touches gate the O(width) sideband scans (PATCH 2,
 *                    audit D1 follow-up: the scans only run when the
 *                    emission already reached its FAR wall).
 * @param peak_idx    Candidate peak bin — selects the sideband branch.
 * @param data_size   Buffer length; upper_limit = data_size - edge_skip.
 * @param gate        Effective Step-3 gate (D3 snapshot / mirror gate).
 * @param noise_floor p25 shelf the clip level is anchored at.
 * @param peak_margin Peak elevation above that shelf.
 * @param edge_skip   Edge bins skipped (walk/scan bound).
 * @param has_dc_gap  true = DC gap splits the window into two sidebands.
 * @return true when the emission spans the whole usable window wall-to-
 *         wall across the DC bridge — the caller rejects.
 * @note Stack: ~20 bytes (levels, flags, counters). Flash: ~200 bytes.
 *        Worst case ~228 byte-compares, only when the emission already
 *        touches its far wall (rare) — no division, no float.
 */
template <typename BinFn>
[[nodiscard]] inline bool shape_wall_bridge(
    BinFn&& data,
    const SignalExtent& emission,
    size_t peak_idx,
    size_t data_size,
    uint8_t gate,
    uint8_t noise_floor,
    uint8_t peak_margin,
    size_t edge_skip,
    bool has_dc_gap) noexcept {
    // Gate from the SAME top-of-function snapshot as Step 3 (SINGLE-
    // SNAPSHOT GATE, dependency audit D3): one consistent view of config_
    // for the whole chain run — the detector passes gate_snapshot; the
    // mirror passes its shape_gate_display_try() overlay.margin_gate.
    const uint8_t half_power_6c = static_cast<uint8_t>(peak_margin / 2);
    const uint8_t gate_floor_6c =
        (gate >= 3) ? static_cast<uint8_t>(gate / 3) : 1;
    const uint8_t clip_elevation =
        (half_power_6c > gate_floor_6c) ? half_power_6c : gate_floor_6c;
    const uint16_t clip_level =
        static_cast<uint16_t>(noise_floor) + clip_elevation;
    const size_t upper_limit = data_size - edge_skip;

    bool spans_window = false;
    if (!has_dc_gap) {
        // Generic (DC-free) buffer: ONE walk can touch both walls —
        // original both-edges semantics apply directly.
        spans_window = (emission.left <= edge_skip) && (emission.right >= upper_limit - 1) && (data(edge_skip) >= clip_level) && (data(upper_limit - 1) >= clip_level);
    } else if (peak_idx < FFT_DC_SPIKE_START) {
        // Peak in the LEFT sideband [edge_skip..119]. Far wall = left
        // window edge; DC crossing = emission reached bin 119 at
        // continuation level (re-tested here at half power), and then
        // the whole right sideband must hold half power to its wall.
        // PATCH 2 (audit D1 follow-up): the O(width) sideband scan is
        // now gated on BOTH the near (DC) and the FAR wall —
        // spans_window requires wall_left anyway, so evaluating it
        // first is behavior-identical (spans_window = wall_left &&
        // wall_right unchanged) and makes the header comment ("~228
        // byte-compares only when the emission already touches its far
        // wall") literally true: emissions that reach the DC bridge
        // but leave through ONE wall never run the scan.
        // Stack: ~0 bytes (reuses existing locals).
        const bool wall_left = (emission.left <= edge_skip) && (data(edge_skip) >= clip_level);
        const bool dc_bridge = (emission.right >= FFT_DC_SPIKE_START - 1) && (data(FFT_DC_SPIKE_START - 1) >= clip_level);
        bool wall_right = dc_bridge && wall_left;
        for (size_t i = FFT_DC_SPIKE_END; wall_right && i < upper_limit; ++i) {
            if (data(i) < clip_level) wall_right = false;
        }
        spans_window = wall_left && wall_right;
    } else {
        // Peak in the RIGHT sideband [136..upper-1]: mirrored.
        const bool wall_right = (emission.right >= upper_limit - 1) && (data(upper_limit - 1) >= clip_level);
        const bool dc_bridge = (emission.left <= FFT_DC_SPIKE_END) && (data(FFT_DC_SPIKE_END) >= clip_level);
        bool wall_left = dc_bridge && wall_right;
        for (size_t i = FFT_DC_SPIKE_START - 1; wall_left && i >= edge_skip;) {
            if (data(i) < clip_level)
                wall_left = false;
            else if (i == edge_skip)
                break;
            else
                --i;
        }
        spans_window = wall_right && wall_left;
    }
    return spans_window;
}

}  // namespace drone_analyzer

#endif  // SHAPE_GATE_LOGIC_HPP
