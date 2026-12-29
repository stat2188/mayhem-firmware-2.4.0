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

#ifndef GATE_LINE_MATH_HPP
#define GATE_LINE_MATH_HPP

/*
 * Gate-line ANCHOR + altitude math — SINGLE-AUTHOR formulas shared by
 * gate_activity.cpp (the magenta Step-3 line and the verdict markers) and by
 * the host-side regression tests (test_shape_filters_phase_a.cpp), which
 * cannot include gate_activity.hpp (it pulls Painter/LCD). Header-only, no
 * ChibiOS dependencies, no ScanConfig — every parameter is a scalar, so this
 * header compiles both on the ARM target and on the host test toolchain.
 *
 * WHY THIS EXISTS (audit "MAR below the line", round 4)
 * ----------------------------------------------------
 * The chart drew the gate line at  min_k(shelf_k) + gate_at_pass_end  while a
 * marker is drawn at its own frame's power  shelf_k + margin_k. Whenever the
 * noise (and therefore the noise-adaptive gate) ROSE during the pass, the
 * pass-end gate exceeded an earlier frame's gate and a peak that its own
 * frame's Step 3 admitted was painted UNDER the line — a green "detection
 * below the line" that no code path had actually admitted. Two more defects
 * rode along:
 *   (a) the line ROUNDED its row height while the marker TRUNCATED it, so a
 *       marker sitting exactly on the bar could land one row under the line;
 *   (b) the line pinned itself to >= 2 rows while the marker pinned to 1, so
 *       a sub-floor level separated the two by a whole row.
 *
 * The fix is a change of ANCHOR plus one shared row mapping:
 *   line  = min_k(shelf_k + gate_k)   -- the LOWEST admission bar of the pass
 *   rows  = one function for the line AND the marker
 * so that "marker power >= line bar"  =>  "marker row >= line row" holds by
 * construction (both mappings are monotone in the level). The invariant is
 * asserted by the host tests: a green marker can never stand under the line.
 *
 * Both helpers are also the reason the anchor is accumulated as a SUM before
 * the minimum: min(shelf + gate) <= min(shelf) + gate(any single frame), so
 * the line can only move DOWN relative to the old anchor — it becomes a true
 * lower bound instead of an estimate.
 *
 * ROUND-5 (audit B3) adds a SECOND reference built from the very same anchor
 * with the CONFIG Mar in place of the per-frame gate:
 *   raw line = min_k(shelf_k + Mar)  =  min_k(shelf_k) + Mar
 * ROUND-6 (R-THRESHOLD) turns that reference into a REAL THRESHOLD: the
 * Sens gate is FLOORED at the raw Mar —
 *   gate = clamp(max(3σ, Mar), Mar, 2 × Mar) >= Mar   (auto_gate_from_iqr +
 *                                 the shape_gate_core floor and the audit
 *                                 2026-12-29 anti-runaway CAP; Mar <
 *                                 SHAPE_ADAPT_GATE_FLOOR still wins
 *                                 verbatim) —
 * so the raw line sits at or BELOW the real line: it is the bar no frame is
 * ever judged under, and the gap between the pair (drawn only when the noise
 * measurement pushes the real gate above the floor) is how much STRICTER the
 * adaptive gate is than your Mar — the opposite of the round-5 "headroom"
 * reading, where Mar was a CAP and detections between the lines were legal.
 * The renderer draws the cyan line only when it lands on a different ROW
 * (gate_raw_line_visible()), so a clean spectrum (gate == Mar, the two
 * coincide) still shows exactly one honest line at the threshold instead of
 * two coincident ones.
 */

#include <cstdint>

namespace drone_analyzer {

/**
 * @brief One band's pass-minimum admission bar (the gate LINE's anchor).
 *
 * @note `bar` is shelf + gate of the frame that produced the SMALLEST sum —
 *       shelf and gate therefore belong to the SAME observation (storing only
 *       the minimum shelf and pairing it with a later frame's gate is exactly
 *       the epoch mismatch this type removes).
 * @note `gate` is kept so the renderer's numeric key ("mNNN"/"MNNN") reads
 *       back the gate that actually produced the drawn altitude, not whatever
 *       the gate happened to be when the pass ended.
 * @note `valid` stays false until the first usable observation: an unknown
 *       anchor draws NO line (the same honesty rule as GateOverlay's valid
 *       bit) — a guessed altitude is the defect this field exists to prevent.
 * SRAM: 3 B (no padding, alignment 1). Stored per sweep window.
 */
struct GateLineAnchor {
    uint8_t bar{0};     ///< shelf + gate of the pass-minimum observation (units)
    uint8_t gate{0};    ///< the gate that produced `bar` (0 = never observed)
    bool valid{false};  ///< false until the first usable observation
};

/**
 * @brief Fold one observation into the pass-minimum admission bar.
 *
 * @param anchor IN/OUT accumulator (reset to {0,0,false} at pass start).
 * @param shelf  This frame's detector shelf (slice p25 + sweep_shelf_offset).
 * @param gate   This frame's EFFECTIVE Step-3 gate (shape_gate_display_try()).
 * @note A gate of 0 means "unknown" — the read was contended or the effective
 *       gate was never measured. shelf + 0 would then be a bar no frame was
 *       ever judged against, i.e. an anchor GUESSED from missing data, so the
 *       observation is dropped and the anchor keeps its previous (known)
 *       value. Never fail towards a lower line, never fail towards a higher
 *       one: fail towards "no line".
 * @note The sum is clamped to 255 because a peak's power is a uint8 — a bar
 *       above 255 can never be cleared, so clamping loses nothing the chart
 *       could have shown anyway.
 * @note On a TIE the first observation wins (the gate field must not be
 *       rewritten by an equal bar from a different frame).
 * Stack: ~4 B. Flash: ~40 bytes. No FP, no locks.
 */
inline void gate_line_anchor_observe(GateLineAnchor& anchor,
                                     const uint8_t shelf,
                                     const uint8_t gate) noexcept {
    if (gate == 0u) return;
    const uint32_t sum = static_cast<uint32_t>(shelf) + static_cast<uint32_t>(gate);
    const uint8_t bar = static_cast<uint8_t>((sum > 255u) ? 255u : sum);
    if (!anchor.valid) {
        anchor.bar = bar;
        anchor.gate = gate;
        anchor.valid = true;
        return;
    }
    if (bar < anchor.bar) {
        anchor.bar = bar;
        anchor.gate = gate;
    }
}

/**
 * @brief Units of a level above the chart's display floor (never negative).
 * @param level Shelf-relative level (bar or marker power, 0..255).
 * @param floor The bars' own display floor (raw_display_floor(noise_floor)).
 * @note Clamped at 0 — the line and the marker both draw AT the floor row
 *       when the level sits at or below it, which is what keeps the two
 *       comparable instead of letting one wrap to a huge unsigned value.
 */
[[nodiscard]] inline uint32_t gate_units_above_floor(const uint8_t level,
                                                     const uint8_t floor) noexcept {
    return (level > floor) ? static_cast<uint32_t>(level - floor) : uint32_t{0};
}

/**
 * @brief Map units above the display floor to chart rows — THE one mapping.
 *
 * @param units  Result of gate_units_above_floor() (>= 0).
 * @param height Chart height in pixels (0 = nothing to draw).
 * @return Row count in [2, height] (0 only when height == 0).
 *
 * @note ROUND-TO-NEAREST on the bars' own (units * height) >> 8 scale. The
 *       line used to round while the marker truncated; one monotone mapping
 *       for both is what makes "level >= bar" imply "rows >= rows" testable.
 * @note Pinned to >= 2 rows — the property the line already had ("never on
 *       the grey floor row"). The marker is pinned the same way: a marker at
 *       the floor would otherwise sit one row under a line that is itself at
 *       the floor, which is the (b) defect above. max(2, .) is monotone, so
 *       the invariant survives the pin.
 * @note Clamped to `height` afterwards so a full-scale level never draws
 *       outside the chart (also monotone).
 * Stack: ~4 B. Flash: ~40 bytes. No FP.
 */
[[nodiscard]] inline uint32_t gate_overlay_rows(const uint32_t units,
                                                const uint16_t height) noexcept {
    if (height == 0u) return 0u;
    uint32_t rows = (units * static_cast<uint32_t>(height) + 128u) >> 8;
    if (rows < 2u) rows = 2u;
    if (rows > static_cast<uint32_t>(height)) rows = static_cast<uint32_t>(height);
    return rows;
}

/**
 * @brief Chart rows for the gate LINE at `bar` (both clamps applied).
 * @note Kept as a named wrapper so the renderer reads as "the line's rows"
 *       and "the marker's rows" while sharing ONE body — the host tests
 *       assert the inequality between exactly these two functions.
 */
[[nodiscard]] inline uint32_t gate_line_rows(const uint8_t bar,
                                             const uint8_t floor,
                                             const uint16_t height) noexcept {
    return gate_overlay_rows(gate_units_above_floor(bar, floor), height);
}

/**
 * @brief Chart rows for a verdict MARKER at `power` (same two clamps).
 * @see gate_line_rows() — the pair the invariant is stated over.
 */
[[nodiscard]] inline uint32_t gate_marker_rows(const uint8_t power,
                                               const uint8_t floor,
                                               const uint16_t height) noexcept {
    return gate_overlay_rows(gate_units_above_floor(power, floor), height);
}

/**
 * @brief Is the SECOND (raw-Mar THRESHOLD) line worth drawing? (round-5 B3,
 *        a REAL threshold since round-6)
 *
 * @param raw_valid  The raw-Mar anchor was measured this pass
 *                   (gate_line_anchor_observe with the CONFIG Mar).
 * @param raw_bar    min over the pass of (shelf + raw config Mar).
 * @param line_valid The real admission-bar line (line_bar) is drawn.
 * @param line_bar   The real admission bar (min over pass of shelf + gate).
 * @param floor      The bars' display floor (raw_display_floor()).
 * @param height     Chart height in pixels.
 * @return true when the cyan raw-Mar line carries information the magenta
 *         line does not already show.
 *
 * @note The line is suppressed when it would land on the SAME ROW as the real
 *       line: on a clean spectrum at the shipped defaults (Mar 10,
 *       gate = max(3σ, 10) = 10) the two bars are EQUAL, and a near pair
 *       (within ~2 units) is a fraction of a row on every chart height —
 *       two coincident dashes plus two coincident keys are strictly worse
 *       information than one honest line. The test is done in ROWS and
 *       not in units because rows are what the user sees;
 *       gate_overlay_rows() is the shared monotone mapping, so "same row"
 *       here means "indistinguishable on screen".
 * @note An invalid real line (line_valid == false) never suppresses it: an
 *       unknown admission bar must not hide the one reference we do know.
 * Stack: ~8 B. No FP.
 */
[[nodiscard]] inline bool gate_raw_line_visible(const bool raw_valid,
                                                const uint8_t raw_bar,
                                                const bool line_valid,
                                                const uint8_t line_bar,
                                                const uint8_t floor,
                                                const uint16_t height) noexcept {
    if (!raw_valid) return false;
    if (!line_valid) return true;
    return gate_line_rows(raw_bar, floor, height) !=
           gate_line_rows(line_bar, floor, height);
}

}  // namespace drone_analyzer

#endif  // GATE_LINE_MATH_HPP
