#include "gate_activity.hpp"
#include "savitzky_golay.hpp"

namespace drone_analyzer {

// ============================================================================
// Gate evaluation helpers — integer-only, no heap, no FP.
// These mirror the shape-chain logic in scanner.cpp::apply_shape_filters()
// so the UI can show the SAME verdicts the detector computed.
// ============================================================================

/**
 * @brief FFT bin → absolute RF (Hz) for one sweep slice.
 * @note Byte-for-byte mirror of DroneScanner::fft_bin_to_freq()
 *       (scanner.hpp) — kept local so this UI-only translation unit does not
 *       drag scanner.hpp (and its ch.h / locking / database / hardware
 *       include chain) into a pure render module. The GEOMETRY itself is
 *       shared through constants.hpp (SWEEP_BIAS_UPPER, SWEEP_BIAS_LOWER,
 *       SWEEP_BIN_SIZE, FFT_DC_SPIKE_*), so only the two-way branch is
 *       duplicated: if the detector's formula ever changes, change it here
 *       too — the same contract sweep_processor.cpp already mirrors for its
 *       bin→pixel mapping.
 * @note Subtract-bias-first form avoids the unsigned underflow a
 *       `(bin − bias)` form would produce below bias·bin_size.
 * @return 0 when bin lies in the DC spike (no valid RF) or f_center is too
 *         low for the resulting frequency to exist.
 */
static FreqHz sweep_bin_to_freq(FreqHz f_center, size_t bin) noexcept {
    if (bin >= FFT_DC_SPIKE_START && bin < FFT_DC_SPIKE_END) return 0;
    const uint32_t bias = (bin >= FFT_DC_SPIKE_END)
        ? static_cast<uint32_t>(SWEEP_BIAS_LOWER)
        : static_cast<uint32_t>(SWEEP_BIAS_UPPER);
    const FreqHz offset = static_cast<FreqHz>(bias) * SWEEP_BIN_SIZE;
    const FreqHz freq = static_cast<FreqHz>(bin) * SWEEP_BIN_SIZE;
    if (f_center + freq < offset) return 0;
    return f_center - offset + freq;
}

/**
 * @brief Mirror of DroneScanner::VALLEY_PROBE_MAX_BINS (scanner.hpp).
 * @note The original is a PRIVATE static member, so it cannot be referenced
 *       here without including scanner.hpp — which would defeat the include
 *       isolation above. Keep the two in lockstep: the probe window must
 *       stay below CFAR_MIN_PEAK_SEPARATION (see the static_assert in
 *       scanner.hpp) or a distinct neighbour could hide inside the window.
 */
constexpr uint8_t VALLEY_PROBE_BINS = 6;

/** @brief Evaluate the shape chain for ONE candidate and record the verdict.
 *
 *  Mirrors scanner.cpp::apply_shape_filters() Steps 3-11 in the SAME reject
 *  order, so `reject_reason` names the step the detector would have rejected
 *  at first, and gate_step_label() turns it into the on-screen glyph.
 *
 *  @param spectrum    256-bin raw FFT power of ONE slice (read-only).
 *  @param bin         Candidate peak bin (0-255).
 *  @param f_center    Slice center of that frame — the only input that turns
 *                     `bin` into the absolute RF stored in verdict.freq.
 *  @param noise_floor p25 shelf of the usable bins.
 *  @param overlay     Gate limits — RAW ScanConfig values, 0 = gate off.
 *  @param verdict     Output: pass/fail per step + metrics + absolute RF.
 *  @return false when a step rejected (verdict.reject_reason = slot index of
 *          the FIRST rejecting step, detector order), true when the candidate
 *          cleared Steps 3-11.
 *  @note  FULL CHAIN (not first-fail short-circuit): every step is evaluated
 *         even after one has rejected, because the on-screen stacked labels
 *         must show ALL the reasons a candidate died (gates_failed_mask),
 *         not just the first one. `reject_reason` alone preserves the
 *         detector's first-fail order — it is written only while it is still
 *         -1, and the steps run in slot order, so it ends up being the lowest
 *         set bit of the failed mask. Cost is bounded: the chain runs at most
 *         GATE_VERDICTS_PER_WINDOW times per slice and each step is
 *         O(fragment) over an already-computed [left..right] width walk.
 *  @note  ENFORCED, not assumed: a bin in the DC spike or the edge rolloff is
 *         reported 0x7F "not evaluated" instead of measuring a width across
 *         the notch — the detector's CFAR selection guarantees this upstream,
 *         a UI caller may not.
 *  @note  Stack: ~56 bytes (two flank probes + accumulators, no arrays).
 *         Flash: ~450 bytes. No FP, no heap, no locks — UI-thread safe.
 *  @note  KNOWN DIVERGENCES from the detector (deliberate, documented):
 *         (1) Sens-mode easing (eased_*_limit, w²) is NOT applied — limits
 *             are the raw user values, i.e. exactly what Sens OFF judges.
 *             With Sens ON the detector is GENTLER near the gate, so this
 *             mirror can only be STRICTER, never looser: a red marker here
 *             with a green detection on the same frame means easing, not a
 *             bug in this file.
 *             STEP-3 EXCEPTION — the ONE case where the mirror could be
 *             LOOSER: with Sens > 75 and Sens-mode OFF the detector scales
 *             its entry gate UP by (Sens−75)/2 (shape_gate_margin()), and
 *             in Sens mode the detector gates on the noise-adaptive
 *             clamp(3σ, 8, Mar) — a candidate whose margin sits below that
 *             is REJECTED by the detector but would be judged here against
 *             the raw config value. CLOSED (drone_scanner_ui.cpp
 *             build_gate_overlay): overlay.margin_gate is populated from
 *             shape_gate_display_try() — byte-identical to
 *             shape_gate_margin(), UNCAPPED (the prefilter's
 *             SHAPE_ADAPT_PREFILTER_CAP must never reach this mirror: at
 *             <= 10 it pinned the gate line for every Mar in Sens mode and
 *             judged candidates looser than the detector, audit DE-1) —
 *             falling back to the raw config value ONLY on mutex
 *             contention — a rare, bounded window in which this mirror can
 *             still read looser than the detector (documented residual, not
 *             a silent hole).
 *         (2) Arming / abstention predicates (run_sharp, run_valley,
 *             run_flat, very_strong, dual-peak skip, A-1 raw fallback) are
 *             not mirrored — a step the detector would have skipped is judged
 *             here. Same direction: never a false "passed".
 *         (3) Step 6b (emission extent) and Step 6c (edge-clip guard) are not
 *             mirrored; only the Step-6 fragment width is.
 *         (4) width_floor ≈ noise_floor: the scanner demotes to p10 only in
 *             occupied frames (audit W1); the UI has only the p25 shelf.
 *  @pre    spectrum != nullptr is checked; the bin's sideband is checked.
 */
[[nodiscard]] bool evaluate_candidate_gates(
    const uint8_t* spectrum,
    size_t bin,
    FreqHz f_center,
    uint8_t noise_floor,
    const GateOverlay& overlay,
    GateVerdict& verdict
) noexcept {
    if (spectrum == nullptr) {
        verdict = GateVerdict{};
        verdict.reject_reason = 0x7F;  // not evaluated
        return false;
    }

    // Structural preconditions the detector guarantees upstream: enforce them
    // here too, so a malformed caller gets a grey "not evaluated" verdict
    // instead of a width measured across the DC notch or the edge rolloff.
    if (bin < FFT_EDGE_SKIP_NARROW ||
        bin >= (FFT_BIN_COUNT - FFT_EDGE_SKIP_NARROW) ||
        (bin >= FFT_DC_SPIKE_START && bin < FFT_DC_SPIKE_END)) {
        verdict = GateVerdict{};
        verdict.bin = static_cast<uint8_t>(bin);
        verdict.reject_reason = 0x7F;  // not evaluated
        return false;
    }

    const uint8_t peak = spectrum[bin];
    verdict.bin = static_cast<uint8_t>(bin);
    verdict.power = peak;
    verdict.margin = (peak > noise_floor) ? static_cast<uint8_t>(peak - noise_floor) : 0;
    verdict.width = 0;  // filled by the Step-4 walk below; 0 = never measured
    verdict.gates_failed_mask = 0;
    verdict.reject_reason = -1;
    // Absolute RF of the peak — the renderer's ONLY placement source.
    // (bin × SWEEP_BIN_SIZE is NOT the offset from f_min: a sweep window
    // spans many 20 MHz slices, so bin 0 belongs to whichever slice was
    // captured, never to the window's left edge.)
    verdict.freq = sweep_bin_to_freq(f_center, bin);

    // ---- Step 3: Peak Margin (entry gate) ----
    // FULL CHAIN: a rejection is RECORDED (failed slot + first-fail slot) and
    // the evaluation CONTINUES, so every later step still reports its own
    // verdict for the stacked labels. reject_reason is written only while it
    // is still -1 → it keeps the detector's first-reject order.
    if (overlay.margin_gate > 0 && verdict.margin < overlay.margin_gate) {
        verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step3_Margin);
        verdict.reject_reason = 0;  // slot 0 = Step3_Margin (first fail so far)
    }

    // ---- Step 4: measure emission width (NOT a gate — Steps 5-11 share it) --
    // Scanner bar (audit W1): width_floor + peak_margin / 3, where the /3 (vs
    // /4) keeps the bar above the 1-bin quantization noise for weak signals
    // and /2 is used only for very-strong peaks (not mirrored — divergence
    // (2)); the width_floor vs noise_floor anchor is divergence (4).
    // The anchor is the MEASURED margin of THIS peak; the configured entry
    // gate is a different quantity and made the walk depend on a knob the
    // width has nothing to do with.
    const uint16_t elevated_sum =
        static_cast<uint16_t>(noise_floor) +
        static_cast<uint16_t>(verdict.margin / 3u);
    const uint8_t elevated_threshold =
        (elevated_sum > 255) ? 255 : static_cast<uint8_t>(elevated_sum);

    constexpr size_t edge_skip = FFT_EDGE_SKIP_NARROW;                  // 6
    constexpr size_t upper_limit = FFT_BIN_COUNT - FFT_EDGE_SKIP_NARROW; // 250 (exclusive)

    // DC spike (bins 120-135) is a HARD WALL: the walk stops at it and never
    // bridges — ADC offset energy would otherwise inflate width by up to 16
    // bins (1.25 MHz) and glue two unrelated sidebands into one emission.
    size_t left = bin;
    while (left > edge_skip) {
        const size_t prev = left - 1;
        if (prev >= FFT_DC_SPIKE_START && prev < FFT_DC_SPIKE_END) break;
        if (spectrum[prev] < elevated_threshold) break;
        --left;
    }
    size_t right = bin;
    while (right < upper_limit - 1) {  // last readable bin is 249; 250-255 is rolloff
        const size_t next = right + 1;
        if (next >= FFT_DC_SPIKE_START && next < FFT_DC_SPIKE_END) break;
        if (spectrum[next] < elevated_threshold) break;
        ++right;
    }
    const size_t width = right - left + 1;
    verdict.width = static_cast<uint8_t>((width > 255) ? 255 : width);

    // Walk-stop classification (audit D8): a flank stopped by the window edge
    // or the DC wall is an OBSERVATION GAP, not a measurement — Steps 9 and 11
    // must not read a boundary artifact as shape evidence.
    const bool left_clipped =
        (left <= edge_skip) ||
        (bin >= FFT_DC_SPIKE_END && left == FFT_DC_SPIKE_END);
    const bool right_clipped =
        (right >= upper_limit - 1) ||
        (bin < FFT_DC_SPIKE_START && right == FFT_DC_SPIKE_START - 1);

    // ---- Step 5: Minimum width ----
    // The detector enforces config_.spectrum_min_width UNCONDITIONALLY (audit:
    // MinW is a user band edge, not a noise-adaptive threshold — no margin
    // gate participates). 0 rejects nothing, exactly like a config value of 0.
    if (overlay.minw_limit > 0 && width < overlay.minw_limit) {
        verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step5_MinWidth);
        if (verdict.reject_reason == -1) verdict.reject_reason = 1;  // slot 1 = Step5_MinWidth
    }

    // ---- Step 6: Maximum width ----
    // Only the Step-6 fragment check lives here; 6b (emission extent) and 6c
    // (edge-clip guard) need emission_extent() and are divergence (3).
    if (overlay.maxw_limit > 0 && width > overlay.maxw_limit) {
        verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step6_MaxWidth);
        if (verdict.reject_reason == -1) verdict.reject_reason = 2;  // slot 2 = Step6_MaxWidth
    }

    // ---- Step 7: Peak sharpness (enforce inverted-V shape) ----
    // README: sharpness = (peak_margin * 100) / avg_margin over [left..right]
    // and "Must exceed spectrum_peak_sharpness" → REJECT when BELOW the limit
    // (direction is the OPPOSITE of Flat: bigger = stricter here).
    // avg_margin averages POSITIVE MARGINS over the fragment (bins at or below
    // the shelf are not counted, DC bins skipped) — averaging raw power would
    // read the shelf into the denominator and understate sharpness by ~25-40 %,
    // rejecting clean inverted-V peaks the detector accepts.
    if (overlay.sharpness_limit > 0) {
        int32_t margin_sum = 0;
        size_t margin_count = 0;
        for (size_t i = left; i <= right; ++i) {
            if (i >= FFT_DC_SPIKE_START && i < FFT_DC_SPIKE_END) continue;  // defensive
            if (spectrum[i] > noise_floor) {
                margin_sum += static_cast<int32_t>(spectrum[i]) - static_cast<int32_t>(noise_floor);
                ++margin_count;
            }
        }
        const int32_t avg_margin =
            (margin_count > 0) ? (margin_sum / static_cast<int32_t>(margin_count)) : 0;
        // avg_margin == 0 is a REJECT in the legacy semantics, not an abstain.
        const int32_t sharp = (avg_margin > 0)
            ? (static_cast<int32_t>(verdict.margin) * 100) / avg_margin
            : 0;
        if (sharp < static_cast<int32_t>(overlay.sharpness_limit)) {
            verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step7_Sharpness);
            if (verdict.reject_reason == -1) verdict.reject_reason = 3;  // slot 3 = Step7_Sharpness
        }
    }

    // ---- Step 8: Peak-to-width ratio (the RAT setting) ----
    // README: ratio = (peak_margin * 10) / signal_width, "Must exceed
    // spectrum_peak_ratio (default 0 = disabled)". Its own limit field — the
    // chain reads flatness_limit here, which would judge Rat against the
    // Flatness knob and light the "R" label for the wrong reason.
    if (overlay.ratio_limit > 0) {
        const uint32_t ratio =
            (static_cast<uint32_t>(verdict.margin) * 10u) / static_cast<uint32_t>(width);
        if (ratio < static_cast<uint32_t>(overlay.ratio_limit)) {
            verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step8_PeakRatio);
            if (verdict.reject_reason == -1) verdict.reject_reason = 4;  // slot 4 = Step8_PeakRatio
        }
    }

    // ---- Step 9: Valley depth (deep valleys flanking peak = V-shape) ----
    // WINDOWED PROBE OUTSIDE THE FRAGMENT (audit D-VALLEY-PROBE): each flank
    // reads up to VALLEY_PROBE_BINS usable bins BEYOND the walk edge and takes
    // the maximum margin. Probing around the peak instead would read the
    // emission itself, measure ~0 and reject every well-formed V-shape.
    // Boundary-clipped sides contribute 0 (no veto), like the scanner.
    if (overlay.valley_limit > 0) {
        uint8_t left_flank = 0;
        uint8_t right_flank = 0;
        if (left > edge_skip) {
            size_t i = left - 1;
            for (uint8_t n = 0; n < VALLEY_PROBE_BINS; ++n) {
                if (i >= FFT_DC_SPIKE_START && i < FFT_DC_SPIKE_END) break;  // DC wall
                if (spectrum[i] > noise_floor) {
                    const uint8_t m = static_cast<uint8_t>(spectrum[i] - noise_floor);
                    if (m > left_flank) left_flank = m;
                }
                if (i <= edge_skip) break;
                --i;
            }
        }
        if (right < upper_limit - 1) {
            size_t i = right + 1;
            for (uint8_t n = 0; n < VALLEY_PROBE_BINS; ++n) {
                if (i >= FFT_DC_SPIKE_START && i < FFT_DC_SPIKE_END) break;
                if (spectrum[i] > noise_floor) {
                    const uint8_t m = static_cast<uint8_t>(spectrum[i] - noise_floor);
                    if (m > right_flank) right_flank = m;
                }
                if (i + 1 >= upper_limit) break;
                ++i;
            }
        }
        const uint8_t max_flank =
            (left_flank > right_flank) ? left_flank : right_flank;
        // Scanner: ok = (max_valley < valley_limit) — the flank must STAY
        // BELOW the depth (a deep valley is a LOW flank), so >= is the reject.
        if (max_flank >= overlay.valley_limit) {
            verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step9_Valley);
            if (verdict.reject_reason == -1) verdict.reject_reason = 5;  // slot 5 = Step9_Valley
        }
    }

    // ---- Step 10: Flatness (reject flat-top signals like WiFi/BT) ----
    // Threshold is NOISE-RELATIVE: noise_floor + 0.9 * peak_margin (audit F2).
    // 0.9 × raw_peak — the pre-F2 absolute form — shrinks the effective
    // elevation as the shelf rises (65 % of margin at noise 100, 50 % at 160)
    // and lets the verdict drift with gain while every other step is
    // noise-relative. Numerator counts ALL fragment bins >= the bar.
    // Denominator guard: FLATNESS_MIN_SIGNAL_WIDTH (= 4), same as arming.
    if (overlay.flatness_limit > 0 && width > FLATNESS_MIN_SIGNAL_WIDTH) {
        const uint16_t hp_sum =
            static_cast<uint16_t>(noise_floor) +
            static_cast<uint16_t>((static_cast<uint16_t>(verdict.margin) * 9u) / 10u);
        const uint8_t hp_threshold = (hp_sum > 255) ? 255 : static_cast<uint8_t>(hp_sum);
        uint16_t high_power = 0;
        for (size_t i = left; i <= right; ++i) {
            if (i >= FFT_DC_SPIKE_START && i < FFT_DC_SPIKE_END) continue;  // defensive
            if (spectrum[i] >= hp_threshold) ++high_power;
        }
        const uint8_t flat_pct = static_cast<uint8_t>(
            (static_cast<uint32_t>(high_power) * 100u) / static_cast<uint32_t>(width));
        // Scanner: ok = (pct <= limit) → strictly above the bar rejects.
        // (Flat's direction is the OPPOSITE of Sharp's: smaller = stricter.)
        if (flat_pct > overlay.flatness_limit) {
            verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step10_Flatness);
            if (verdict.reject_reason == -1) verdict.reject_reason = 6;  // slot 6 = Step10_Flatness
        }
    }

    // ---- Step 11: Symmetry (V-shape must have similar left/right width) ----
    // WIDTH-based, not energy-based: left_width = bin − left,
    // right_width = right − bin, sym = min*100/max (README Step 11). Summing
    // power over the two halves measures energy balance instead of geometry
    // and disagrees with the detector on every asymmetric-but-narrow peak.
    // A boundary-clipped flank is an observation gap → the scanner ABSTAINS;
    // mirroring that as "did not reject" keeps a signal parked at a window or
    // DC wall from being painted red for an asymmetry nobody observed (D8).
    if (overlay.symmetry_limit > 0 && width > 1 && !left_clipped && !right_clipped) {
        // width > 1 ⇒ left_width + right_width ≥ 1 ⇒ max_side ≥ 1 (no /0).
        const size_t left_width = bin - left;
        const size_t right_width = right - bin;
        const size_t max_side = (left_width > right_width) ? left_width : right_width;
        const size_t min_side = (left_width < right_width) ? left_width : right_width;
        const uint8_t sym_pct = static_cast<uint8_t>((min_side * 100u) / max_side);
        if (sym_pct < overlay.symmetry_limit) {
            verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step11_Symmetry);
            if (verdict.reject_reason == -1) verdict.reject_reason = 7;  // slot 7 = Step11_Symmetry
        }
    }

    // ---- Steps 12-15: Kurtosis, Neighbor, Mahalanobis, RSSI-variance ----
    // Not evaluated here: Step 12 needs SpectralKurtosis over the fragment and
    // Steps 13-15 are POST-filter trackers holding multi-frame state that does
    // not exist on the UI thread. Their slots therefore stay CLEAR in
    // gates_failed_mask — the overlay never paints a false red for them, and
    // gate_step_label() can never be asked for a letter whose step never ran.
    // (The former `|= passed` block here existed only under the old
    // passed-mask semantics and is gone with it.)

    // false ⇔ at least one step rejected (reject_reason = the first one).
    return verdict.reject_reason == -1;
}

uint8_t compute_slice_shelf(const uint8_t* spectrum) noexcept {
    if (spectrum == nullptr) return 0;

    // Same two usable sidebands the detector's p25 is taken over: the DC gap
    // (FFT_DC_SPIKE_START..FFT_DC_SPIKE_END) is ADC offset, not signal, and
    // the edge rolloff bins are the capture filter — including either would
    // drag the shelf in a direction that has nothing to do with the band.
    constexpr size_t lo_l = FFT_EDGE_SKIP_NARROW;                 // 6
    constexpr size_t hi_l = FFT_DC_SPIKE_START;                   // 120
    constexpr size_t lo_r = FFT_DC_SPIKE_END;                     // 136
    constexpr size_t hi_r = FFT_BIN_COUNT - FFT_EDGE_SKIP_NARROW; // 250
    constexpr size_t n = (hi_l - lo_l) + (hi_r - lo_r);           // 228
    constexpr size_t k = n / 4;                                   // 57 → p25

    // VALUE-DOMAIN SELECTION (bins are uint8_t): find the smallest v with
    // count(>v) <= n - (k + 1) ⇔ v IS the 0-indexed k-th smallest value.
    // Monotone predicate ⇒ plain binary search over [0, 255], exact result,
    // zero bytes of scratch — unlike quickselect, which needs a mutable copy
    // (and therefore a buffer; the removed overlay's 256 B scratch was the
    // last one this translation unit would have needed).
    constexpr size_t gt_budget = n - (k + 1);  // 170
    uint8_t lo = 0;
    uint8_t hi = 255;
    while (lo < hi) {
        const uint8_t mid = static_cast<uint8_t>(
            (static_cast<uint16_t>(lo) + static_cast<uint16_t>(hi)) / 2u);
        size_t gt = 0;
        for (size_t i = lo_l; i < hi_l; ++i) {
            if (spectrum[i] > mid) ++gt;
        }
        for (size_t i = lo_r; i < hi_r; ++i) {
            if (spectrum[i] > mid) ++gt;
        }
        if (gt <= gt_budget) {
            hi = mid;
        } else {
            lo = static_cast<uint8_t>(mid + 1u);  // mid < hi ⇒ mid+1 <= 255
        }
    }
    return lo;
}

// ============================================================================
// Label-group helpers — integer-only, no heap, no FP. File scope so each one
// owns its locals and render_gate_activity()'s own frame stays small.
// ============================================================================

/** @brief Glyph box of ui::font::fixed_5x8 (Font{5, 8} — one character, so
 *  the advance equals the glyph width) and the vertical stack pitch (the box
 *  height, so stacked letters touch without overlapping). */
constexpr int LABEL_GLYPH_W = 5;
constexpr int LABEL_GLYPH_H = 8;
constexpr int LABEL_STACK_ADV = 8;

/** @brief Geometry of ONE verdict's label group: 6 bytes, held in a fixed
 *  MAX_GATE_VERDICTS stack array by render_gate_activity().
 *  @note x/y are the SCREEN coordinates of the group's anchor letter — the
 *        BOTTOM letter of a vertical stack (letter j sits LABEL_STACK_ADV*j
 *        px above it) or the single row of a horizontal run (letter j sits
 *        LABEL_GLYPH_W*j px right of it). Every letter position is a pure
 *        function of (x, y, n, horz, j), which is what lets the collision
 *        test re-derive each already-placed letter from this record instead
 *        of storing per-letter rectangles (8 x 8 B would be the alternative).
 */
struct LabelGeom {
    uint16_t x;
    uint16_t y;
    uint8_t  n;     ///< failed-step letters in this group (0 = none placed)
    uint8_t  horz;  ///< 0 = vertical stack, 1 = horizontal run
};

/**
 * @brief Topmost screen row a glyph at footprint [fp_lo..fp_hi] would
 *        overprint: bars over the footprint widened by ±radius (+1 to the
 *        left) plus the white line's own pixels over the footprint proper.
 * @param top_y  Current best (the marker's own top) — refined, never raised.
 * @param noise_floor TRUE shelf — byte-identical to what the renderers fed
 *        the smoothing-line fit (the line did not move with the visual raise).
 * @param bar_floor  DISPLAY floor the bars actually draw on
 *        (raw_display_floor(noise_floor)) — the bar-top scan must use it or
 *        a reject letter could land on a visually raised column.
 * @param fp_lo,fp_hi Inclusive CHART column indices the glyph box covers.
 * @note The left widening (fp_lo − radius − 1) exists because the connector
 *       drawn AT the glyph's first column is built from line[fp_lo−1], whose
 *       fit window reaches one column further still; scanning those bars too
 *       is conservative by design (the label may sit higher than the strict
 *       minimum, never lower — and never ON the spectrum).
 * @note Stack: ~40 bytes. Flash: ~200 B. No heap, no FP.
 */
static int label_anchor_top(
    int top_y,
    const uint8_t* composite,
    size_t composite_size,
    uint16_t bar_count,
    uint8_t smooth_radius,
    uint8_t noise_floor,
    uint8_t bar_floor,
    uint16_t y0,
    uint16_t h,
    int fp_lo,
    int fp_hi
) noexcept {
    if (composite == nullptr) return top_y;

    const int radius = static_cast<int>(smooth_radius);
    int lo = fp_lo - radius - 1;
    int hi = fp_hi + radius;
    const int last_valid = static_cast<int>(composite_size) - 1;
    const int last_drawn = static_cast<int>(bar_count) - 1;
    int cap = (last_valid < last_drawn) ? last_valid : last_drawn;
    if (lo < 0) lo = 0;
    if (hi > cap) hi = cap;
    if (lo > hi) return top_y;

    // Line pixels exist only under the footprint proper: the dot at column c
    // plus the connector AT c, which is built from line[c-1] — hence the -1.
    const int line_lo = fp_lo - 1;
    const int line_hi = fp_hi;

    for (int c = lo; c <= hi; ++c) {
        const uint8_t raw = composite[static_cast<size_t>(c)];
        // Bar tops: the DISPLAY floor — byte-identical to the drawn columns
        // (visual raw raise, raw_display_floor()).
        const uint8_t bp = (raw > bar_floor)
            ? static_cast<uint8_t>(raw - bar_floor)
            : static_cast<uint8_t>(0);
        const uint16_t bh = static_cast<uint16_t>(
            (static_cast<uint32_t>(bp) * static_cast<uint32_t>(h)) >> 8);
        const uint16_t drawn = (bh > 0) ? bh : 1;
        const int by = static_cast<int>(y0 + h) - static_cast<int>(drawn);
        if (by < top_y) top_y = by;

        if (c >= line_lo && c <= line_hi) {
            // Measured through the SAME two helpers the renderers drew with:
            // the fit can stand ABOVE the tallest bar in the window (overshoot
            // + lift), so it is evaluated column by column, never assumed to
            // sit at bar height. cap+1 is exactly the renderers' bar_count.
            // TRUE shelf + TRUE bar power: the line did not move with the
            // visual raise, so its clamp must feed the unraised value.
            const uint8_t bp_true = (raw > noise_floor)
                ? static_cast<uint8_t>(raw - noise_floor)
                : static_cast<uint8_t>(0);
            const uint8_t lp = smoothed_line_power(
                composite,
                static_cast<uint16_t>(cap + 1),
                static_cast<uint16_t>(c),
                smooth_radius,
                noise_floor,
                bp_true);
            const int ly = static_cast<int>(smoothed_line_y(y0, h, lp));
            if (ly < top_y) top_y = ly;
        }
    }
    return top_y;
}

/** @brief Do two LABEL_GLYPH_W x LABEL_GLYPH_H boxes overlap? (Strict:
 *        touching edges are NOT an overlap — that is what lets a stack's
 *        letters sit flush at the 8-px pitch and a run's at 5 px.) */
static bool glyph_boxes_overlap(int ax, int ay, int bx, int by) noexcept {
    return ax < bx + LABEL_GLYPH_W && bx < ax + LABEL_GLYPH_W &&
           ay < by + LABEL_GLYPH_H && by < ay + LABEL_GLYPH_H;
}

/** @brief Is the 5x8 box at (lx, ly) already covered by a DRAWN letter?
 *  @param geoms  Per-verdict group geometry (positions re-derived, not stored).
 *  @param placed Per-verdict bitmask of letter indices actually drawn — a bit
 *                is set only when that letter passed every check, so this set
 *                IS "drawn before the current letter in draw order" (letters
 *                are attempted primary-first — see the pass-B loop).
 *  @note Markers are deliberately NOT obstacles: a letter is anchored one row
 *        above its own group's peak, and treating marker boxes as obstacles
 *        would drop letters for geometry the anchor already cleared.
 *  @note Stack: ~16 bytes. No heap, no FP.
 */
static bool label_box_taken(
    const LabelGeom* geoms,
    const uint8_t* placed,
    size_t n_verdicts,
    int lx,
    int ly
) noexcept {
    for (size_t k = 0; k < n_verdicts; ++k) {
        if (placed[k] == 0) continue;
        const LabelGeom& g = geoms[k];
        for (uint8_t m = 0; m < g.n; ++m) {
            if ((placed[k] & static_cast<uint8_t>(1u << m)) == 0) continue;
            const int ox = g.horz ? (static_cast<int>(g.x) + LABEL_GLYPH_W * m)
                                  : static_cast<int>(g.x);
            const int oy = g.horz ? static_cast<int>(g.y)
                                  : (static_cast<int>(g.y) - LABEL_STACK_ADV * m);
            if (glyph_boxes_overlap(lx, ly, ox, oy)) return true;
        }
    }
    return false;
}

/** @brief The `nth` (0-based) failed step of a verdict in CHAIN order —
 *        slots ascend with the detector's Steps 3→11, so nth 0 is the
 *        FIRST-fail step (the one `reject_reason` names) and sits closest
 *        to the peak in the stack.
 *  @return The corresponding ShapeGateBit, or 0 (label table → "?") when
 *          `nth` is out of range — unreachable: callers pass nth < popcount.
 */
static ShapeGateBit nth_failed_step(uint16_t failed_mask, uint8_t nth) noexcept {
    uint8_t seen = 0;
    for (uint8_t slot = 0; slot < 8; ++slot) {
        if ((failed_mask & static_cast<uint16_t>(1u << slot)) == 0) continue;
        if (seen == nth) return static_cast<ShapeGateBit>(1u << slot);
        ++seen;
    }
    return static_cast<ShapeGateBit>(0);
}

/** @brief Render gate-activity verdicts as a compact overlay on the spectrum.
 *  Draws, per placeable verdict: a 2-px marker at the candidate's true RF
 *  position and height (green = cleared the chain, red = a step rejected it,
 *  grey = not evaluated) plus the stacked letters of EVERY step that
 *  rejected — and always the two reference lines: the grey shelf floor and,
 *  when margin_gate != 0, the magenta dashed Step-3 entry gate keyed with
 *  its VALUE ("mNNN"/"MNNN" per GateMode) at its left end.
 *
 *  @param painter   UI painter.
 *  @param verdicts  Array of gate verdicts (from evaluate_candidate_gates).
 *  @param count     Number of valid verdicts (0..MAX_GATE_VERDICTS).
 *  @param x0,y0     TOP-LEFT of the CHART area — the plotting rectangle
 *                   render_composite_* uses, i.e. already past the band
 *                   header. Passing the band rect would offset every glyph
 *                   by the header height.
 *  @param w,h       Chart width/height in pixels. `h` must be the same
 *                   chart_height the bars were drawn with, so the height
 *                   mapping below is byte-identical to theirs.
 *  @param f_min,f_max Linear frequency bounds of the chart.
 *  @param noise_floor Current shelf (TRUE) — the display floor every
 *                   power-mapped element shares is derived from it via
 *                   raw_display_floor(), exactly as the bars derive theirs,
 *                   so markers and the gate line keep one vertical scale
 *                   with the drawn columns. It anchors the BARS only; the
 *                   gate line's altitude anchor is line_shelf (below).
 *  @param margin_gate Step-3 entry gate in units above the shelf (0 = off).
 *                   UNCAPPED detector value — see the gate-line block below.
 *  @param margin_gate_mode Which law produced it (key case: "m" adaptive vs
 *                   "M" fixed). Cosmetic only, no geometry change.
 *  @param line_shelf This band's detector shelf (slice p25 + offset, MIN over
 *                   the pass) — the gate line is drawn margin_gate units
 *                   ABOVE THIS, i.e. at the detector's real admission bar
 *                   (round-3 fix; see rule 1 in the gate-line block).
 *  @param line_shelf_valid false = never measured → no gate line and no key
 *                   are drawn (markers still are): an unknown anchor is
 *                   never guessed.
 *  @param glyph_log Optional OUT: the chart columns each verdict's label
 *                   group occupies (GlyphLog, anti-ghost contract). Cleared
 *                   on entry; nullptr = caller does not track labels.
 *  @param composite  This band's OWN bar series (the exact buffer the band
 *                    renderer drew its columns from), or nullptr. Used to
 *                    anchor each reject label above the drawn peak — see
 *                    the anchor helper below.
 *  @param composite_size Number of valid columns in `composite`.
 *  @param smooth_radius Radius of the white smoothing line — a (2r+1)-column
 *                    Savitzky-Golay fit of the same bars, clamped to each bar
 *                    and lifted SMOOTH_LINE_LIFT_PX above it
 *                    (savitzky_golay.hpp) — so the anchor scan widens by
 *                    ±radius + 1 column AND re-evaluates that fit under the
 *                    glyph's own footprint: the fit overshoots a rising
 *                    slope, i.e. the line can stand ABOVE the tallest bar the
 *                    widened scan already sees, and a label anchored on bars
 *                    alone would land on it.
 *  @note Stack: ~150 bytes (8 x 6 B label geometry + 8 B placement bits +
 *        ~40 B of scalars + 4 B key buffer) plus ~50 bytes in the anchor
 *        helper. No heap, no FP. Flash: ~1200 bytes.
 *  @note Column index uses the bars' OWN index space, not a w-rescale:
 *           px = (freq − f_min) * COMPOSITE_SIZE / range
 *        Rescaling by w instead would drift a marker away from its bar on
 *        any chart whose drawable width ≠ 240.
 *  @note Called by DroneDisplay::render_gate_overlay() from both band render
 *        paths, AFTER the bars are drawn (markers on top of the trace) and
 *        using the chart's own geometry, so a marker column and a bar column
 *        are the same pixel column.
 *  @note Repaints the COMPLETE marker+label set on every call: the
 *        incremental band path may have re-cleared columns that carry
 *        markers or letters, and this call — which runs at the end of every
 *        band render — restores them (the spans it logs are what let that
 *        path RE-MARK the right columns first, see GlyphLog).
 */
void render_gate_activity(
    Painter& painter,
    const GateVerdict* verdicts,
    size_t count,
    uint16_t x0,
    uint16_t y0,
    uint16_t w,
    uint16_t h,
    FreqHz f_min,
    FreqHz f_max,
    uint8_t noise_floor,
    uint8_t margin_gate,
    GateMode margin_gate_mode,
    uint8_t line_shelf,
    bool line_shelf_valid,
    const uint8_t* composite,
    size_t composite_size,
    uint8_t smooth_radius,
    GlyphLog* glyph_log
) noexcept {
    // Clear FIRST, before every early return: the anti-ghost contract says the
    // log means "what is on screen", and render_gate_overlay() may still draw
    // nothing after this call returns (w == 0, mismatched nullptr). A stale
    // span would make the incremental path re-mark columns for labels that no
    // longer exist.
    if (glyph_log != nullptr) glyph_log->count = 0;

    if (count != 0 && verdicts == nullptr) return;
    if (w == 0 || h == 0) return;

    const uint16_t bar_count = (static_cast<uint16_t>(COMPOSITE_SIZE) < w)
        ? static_cast<uint16_t>(COMPOSITE_SIZE)
        : w;
    const uint16_t floor_y = static_cast<uint16_t>(y0 + h - 1);  // 0-height baseline

    // VISUAL-ONLY raw raise (raw_display_floor(), RAW_VISUAL_HEADROOM): the
    // bars draw on the shelf MINUS the headroom, so every power-mapped
    // overlay element — the markers and the label bar scan — shares that
    // display floor to stay at the bars' level. The gate line uses the SAME
    // floor (bar_floor below) but a DIFFERENT anchor (line_shelf, the
    // detector's admission reference) — see rule 1. The chart's shelf still
    // feeds the white-line scan inside label_anchor_top (the smoothed line
    // did not move).
    const uint8_t bar_floor = raw_display_floor(noise_floor);

    // Noise-floor reference line: the bars are drawn shelf-subtracted, so the
    // shelf itself IS the chart's bottom row.
    painter.draw_hline({x0, floor_y}, bar_count, Color::darker_grey());

    // ---- Step-3 entry-gate line (magenta, dashed, keyed "mNNN"/"MNNN") -----
    // The altitude a peak must clear BEFORE any other shape gate is consulted
    // (evaluate_candidate_gates Step 3). Three rules make it self-explanatory
    // instead of a stray pink dash:
    //  (1) HONEST HEIGHT — THE DETECTOR'S OWN ADMISSION BAR (round-3 fix).
    //      The anchor is `line_shelf` = the slice p25 + sweep_shelf_offset the
    //      detector's Step 3 and THIS band's verdicts judged against (MIN over
    //      the pass), so the line sits exactly margin_gate units above the
    //      bar a peak had to clear to be admitted: a peak BELOW the line can
    //      never have produced a track, and a green marker can never stand
    //      under it. The former anchor — the chart's OWN shelf, p15 of the
    //      EMA max-hold persist buffer — sits above the slice p25 by the
    //      max-hold bias (a persisted maximum never dips below the frame that
    //      produced it), so the line was drawn ABOVE the real admission bar
    //      and below-line peaks entered the list (the round-3 defect).
    //      The anchor BEFORE that — the mean (power − margin) of the verdicts
    //      this band happened to show — mixed a SLICE statistic into a
    //      COMPOSITE chart and let one setting draw at two heights (audit
    //      DE-4); line_shelf is per-band, push-gated (valid bit) and never
    //      verdict-derived, so DE-4's rule (one setting = one altitude, never
    //      data-tracked) holds: it tracks the NOISE REFERENCE the detector
    //      itself uses, not the detections.
    //      bar_floor = raw_display_floor(noise_floor) keeps the line on the
    //      bars' own (power·h)>>8 scale; rounded to nearest — the old
    //      `(margin*h)>>8` truncated (10*17)>>8 == 0 at the defaults, which
    //      is exactly how the line merged with the grey floor row.
    //  (1a) NO ANCHOR, NO LINE — line_shelf_valid == false (this band's shelf
    //      never measured: no detector look yet this pass) draws neither the
    //      dashes nor the key. A line at a guessed altitude is the very
    //      defect rule 1 removes; the markers still draw (they carry their
    //      own measured power).
    //  (2) NEVER ON THE FLOOR ROW — pinned to >= 2 rows, so a sub-pixel
    //      margin still reads as a distinct dashed line above the shelf.
    //  (3) NUMERIC READBACK — the chart resolves 256/h units per row (15.06
    //      at the 17-px dual-sweep height, 5.57 at the 46-px single height)
    //      while the Mar encoder steps by 5, i.e. 0.33 px / 0.90 px per
    //      click; without a number the setting is provably invisible for
    //      every click that does not cross a row boundary (audit DE-3). The
    //      key's CASE carries the mode: 'm' = the gate is the per-frame
    //      noise measurement and Mar only CAPS it (Sens ON, the shipped
    //      default), 'M' = Mar IS the gate — so a stuck "m008" while the
    //      user raises Mar reads as "the measurement, not the knob, sets the
    //      gate" instead of "broken".
    // The key's BOX is computed together with the gate line, drawn right
    // there, and then also used as an OBSTACLE in Pass B: a label group
    // anchored over the left-most columns shares this colour and could
    // otherwise overprint the key that explains the line. (Verdict MARKERS
    // are still allowed to cross it — data beats legend, and a 2-px marker
    // can clip at most 2 of the key's columns; the letters are the ones that
    // would make it unreadable, so they are the ones that dodge it.)
    const bool m_key_on = (margin_gate > 0) && line_shelf_valid;
    const int m_key_x = static_cast<int>(x0) + 1;
    int m_key_y = static_cast<int>(y0);
    // Glyphs actually drawn for the key: "m"/"M" + 1..3 decimal digits.
    // Pass B must dodge EVERY one of them (the key used to be a single 5x8
    // cell; with the readback it is up to 4 cells wide). Stack: 1 byte.
    uint8_t m_key_glyphs = 0;
    if (m_key_on) {
        const int32_t above = static_cast<int32_t>(line_shelf)
                            + static_cast<int32_t>(margin_gate)
                            - static_cast<int32_t>(bar_floor);
        const uint32_t above_u = (above > 0)
            ? static_cast<uint32_t>(above) : uint32_t{0};
        uint32_t gate_h = (above_u * static_cast<uint32_t>(h) + 128u) >> 8;
        if (gate_h < 2u) gate_h = 2u;
        if (gate_h > static_cast<uint32_t>(h)) gate_h = static_cast<uint32_t>(h);
        const uint16_t gate_y =
            static_cast<uint16_t>(static_cast<uint32_t>(y0 + h) - gate_h);

        m_key_y = static_cast<int>(gate_y) - LABEL_GLYPH_H;
        if (m_key_y < static_cast<int>(y0)) m_key_y = static_cast<int>(y0);

        // Numeric readback — see rule (3) above. Stack: 4 B, no heap, no FP.
        char key[4];
        key[0] = (margin_gate_mode == GateMode::Adaptive) ? 'm' : 'M';
        key[1] = static_cast<char>('0' + ((margin_gate / 100u) % 10u));
        key[2] = static_cast<char>('0' + ((margin_gate / 10u) % 10u));
        key[3] = static_cast<char>('0' + (margin_gate % 10u));
        m_key_glyphs = static_cast<uint8_t>(
            (margin_gate >= 100u) ? 3u
            : (margin_gate >= 10u) ? 2u : 1u);

        // Transparent background (magenta = the draw_bitmap contract, see
        // lcd_ili9341.cpp): the key OVERLAYS the spectrum instead of
        // black-filling its 5x8 cells over the bars — the line must draw
        // over the picture, never eat it.
        painter.draw_string({static_cast<uint16_t>(x0 + 1),
                             static_cast<uint16_t>(m_key_y)},
                            ui::font::fixed_5x8, Color::RGB(COLOR_GATE_FLOOR),
                            Color::magenta(),
                            std::string_view(key,
                                static_cast<size_t>(1u + m_key_glyphs)));

        // Dashes start past the WIDEST possible key (4 glyphs = 20 px from
        // x0+1), so the dash PHASE never jumps when the value crosses 10 or
        // 100 — a shifting pattern would read as the line itself moving.
        constexpr uint16_t kDashStart =
            static_cast<uint16_t>(1 + LABEL_GLYPH_W * 4 + 1);  // x0 + 22
        for (uint16_t off = kDashStart; off < bar_count;
             off = static_cast<uint16_t>(off + 4)) {
            const uint16_t remain = static_cast<uint16_t>(bar_count - off);
            painter.draw_hline({static_cast<uint16_t>(x0 + off), gate_y},
                               (remain < 2) ? remain : 2,
                               Color::RGB(COLOR_GATE_FLOOR));
        }
    }

    if (verdicts == nullptr || count == 0) return;
    if (f_max <= f_min) return;

    const FreqHz range = f_max - f_min;

    const int min_glyph_y = static_cast<int>(y0) + 1;
    const int max_glyph_y = static_cast<int>(y0 + h) - LABEL_GLYPH_H - 1;

    // ---- PASS A: markers + per-verdict label geometry ----------------------
    // Stack: 8 x 6 B (LabelGeom) + 8 B placement bits + ~40 B scalars ≈ 100 B.
    LabelGeom geoms[MAX_GATE_VERDICTS]{};  // n == 0 for every unplaced verdict
    uint8_t placed[MAX_GATE_VERDICTS]{};   // per-verdict bitmask of drawn letters

    for (size_t i = 0; i < count && i < MAX_GATE_VERDICTS; ++i) {
        const GateVerdict& v = verdicts[i];
        geoms[i] = LabelGeom{};  // n = 0 unless the group gets placed below

        // No placeable RF (DC spike / underflow) or outside this chart — the
        // same frequencies the bars never paint.
        if (v.freq == 0) continue;
        if (v.freq < f_min || v.freq >= f_max) continue;

        const uint64_t px64 =
            (static_cast<uint64_t>(v.freq - f_min) * static_cast<uint64_t>(COMPOSITE_SIZE)) /
            static_cast<uint64_t>(range);
        if (px64 >= static_cast<uint64_t>(bar_count)) continue;
        const uint16_t px = static_cast<uint16_t>(px64);

        // Height on the bars' own scale: DISPLAY-floor-subtracted (visual raw
        // raise — same floor the bars draw with), ×h, ÷256 — and a 0-height
        // marker still occupies the bottom row, exactly as
        // draw_bar_with_envelope() floors final_height at 1.
        const uint8_t p = (v.power > bar_floor)
            ? static_cast<uint8_t>(v.power - bar_floor)
            : static_cast<uint8_t>(0);
        const uint16_t bar_h = static_cast<uint16_t>(
            (static_cast<uint32_t>(p) * static_cast<uint32_t>(h)) >> 8);
        const uint16_t drawn_h = (bar_h > 0) ? bar_h : 1;
        const uint16_t bar_y = static_cast<uint16_t>(y0 + h - drawn_h);

        // Green = cleared the chain, red = a step rejected, grey = not evaluated.
        const uint32_t color = (v.reject_reason == -1)  ? COLOR_LOW_THREAT :
                               (v.reject_reason == 0x7F) ? COLOR_UNKNOWN_THREAT :
                                                           COLOR_CRITICAL_THREAT;

        painter.fill_rectangle({x0 + px, bar_y, 2, drawn_h}, Color::RGB(color));

        // ---- Label group: EVERY failed step, not just the first one --------
        // Slots 0-7 only (Steps 12-15 are never evaluated here, so their bits
        // can never be set); -1 (cleared) and 0x7F (not evaluated) carry a
        // clear mask and therefore no glyph.
        const uint16_t failed = v.gates_failed_mask;
        uint8_t n = 0;
        for (uint8_t s = 0; s < 8; ++s) {
            if ((failed & static_cast<uint16_t>(1u << s)) != 0) ++n;
        }
        if (n == 0) continue;

        // Footprint anchor: the SAME left-shift clamp the draw applies — a
        // verdict in the last columns moves the glyph left of its marker, and
        // anchoring on raw px would miss the columns the glyph actually
        // covers (bars AND line fit), letting a letter land on the spectrum
        // exactly at the right edge. One footprint, one source of truth.
        int glyph_col = static_cast<int>(px);
        const int max_col = static_cast<int>(w) - LABEL_GLYPH_W;
        if (glyph_col > max_col) glyph_col = max_col;
        if (glyph_col < 0) glyph_col = 0;  // w < LABEL_GLYPH_W: pinned at x0

        // ---- Mode: BOTTOM-UP stack while the whole group fits, else run ----
        // The stack anchor runs first over the single-glyph footprint: its top
        // row gives the bottom letter's y, and (y − min_glyph_y)/8 + 1 letters
        // fit above that. Dual-sweep charts are only 17 px tall (SPECTRUM_H
        // 58 / 2 − WF_HEADER_H 10 − 2) → room for ONE letter, so a multi-fail
        // verdict there always takes the horizontal fallback.
        int top_y = label_anchor_top(
            static_cast<int>(bar_y), composite, composite_size, bar_count,
            smooth_radius, noise_floor, bar_floor, y0, h,
            glyph_col, glyph_col + LABEL_GLYPH_W - 1);

        int glyph_y = top_y - LABEL_GLYPH_H - 1;  // one row of air above the peak
        if (glyph_y < min_glyph_y) glyph_y = min_glyph_y;
        if (max_glyph_y >= min_glyph_y && glyph_y > max_glyph_y) {
            glyph_y = max_glyph_y;
        }

        uint8_t horz = 0;
        int fp_lo = glyph_col;
        int fp_hi = glyph_col + LABEL_GLYPH_W - 1;
        const int n_max = ((glyph_y - min_glyph_y) / LABEL_STACK_ADV) + 1;
        if (static_cast<int>(n) > n_max) {
            // Horizontal run: left to right in chain order (first-fail
            // leftmost), shifted left only when it would pass the right edge.
            horz = 1;
            const int run_w = LABEL_GLYPH_W * static_cast<int>(n);
            int run_left = glyph_col;
            const int max_run_left = static_cast<int>(w) - run_w;
            if (run_left > max_run_left) run_left = max_run_left;
            if (run_left < 0) run_left = 0;  // w < run_w: overflow letters dropped in pass B
            fp_lo = run_left;
            fp_hi = run_left + run_w - 1;
            // Re-anchor over the run's OWN 5n-column footprint: the run sits
            // left of the marker, i.e. over different bars than the stack
            // scan above, and its letters must clear those too.
            top_y = label_anchor_top(
                static_cast<int>(bar_y), composite, composite_size, bar_count,
                smooth_radius, noise_floor, bar_floor, y0, h, fp_lo, fp_hi);
            glyph_y = top_y - LABEL_GLYPH_H - 1;
            if (glyph_y < min_glyph_y) glyph_y = min_glyph_y;
            if (max_glyph_y >= min_glyph_y && glyph_y > max_glyph_y) {
                glyph_y = max_glyph_y;
            }
        }

        geoms[i].x = static_cast<uint16_t>(x0 + fp_lo);  // stack: fp_lo == glyph_col
        geoms[i].y = static_cast<uint16_t>(glyph_y);
        geoms[i].n = n;
        geoms[i].horz = horz;

        // Anti-ghost span: the WHOLE geometric group (even letters pass B may
        // drop), clamped to the drawn column range — see GlyphLog.
        if (glyph_log != nullptr && glyph_log->count < MAX_GATE_VERDICTS) {
            GlyphSpan sp;
            sp.first = static_cast<uint16_t>(fp_lo);
            int last = fp_hi;
            if (last > static_cast<int>(bar_count) - 1) last = static_cast<int>(bar_count) - 1;
            if (last < 0) last = 0;
            sp.last = static_cast<uint16_t>(last);
            glyph_log->spans[glyph_log->count++] = sp;
        }
    }

    // ---- PASS B: draw the letters, PRIMARY (first-fail) first --------------
    // The outer loop is the letter INDEX across verdicts, so every verdict's
    // first-fail letter is placed before any secondary — a primary is never
    // sacrificed to another verdict's secondary (nor to its own). A letter is
    // dropped when it would leave the chart or overprint an already-drawn
    // one; dropped letters keep their span recorded (over-recording is safe —
    // a few extra columns redrawn — under-recording is not).
    uint8_t max_n = 0;
    for (size_t i = 0; i < MAX_GATE_VERDICTS; ++i) {
        if (geoms[i].n > max_n) max_n = geoms[i].n;
    }

    for (uint8_t j = 0; j < max_n; ++j) {
        for (size_t i = 0; i < count && i < MAX_GATE_VERDICTS; ++i) {
            const LabelGeom& g = geoms[i];
            if (j >= g.n) continue;

            const int lx = g.horz ? (static_cast<int>(g.x) + LABEL_GLYPH_W * j)
                                  : static_cast<int>(g.x);
            const int ly = g.horz ? static_cast<int>(g.y)
                                  : (static_cast<int>(g.y) - LABEL_STACK_ADV * j);

            // Chart bounds — never past an edge, never outside the chart rows.
            // (The former `bar_y >= y0 + 8` guard silently DROPPED labels
            // instead of clamping, which is why only the low-margin "W"
            // rejections stayed visible near the top of a short chart.)
            if (lx < static_cast<int>(x0)) continue;
            if (lx + LABEL_GLYPH_W > static_cast<int>(x0) + static_cast<int>(w)) continue;
            if (ly < min_glyph_y || ly > max_glyph_y) continue;
            if (label_box_taken(geoms, placed, MAX_GATE_VERDICTS, lx, ly)) continue;
            // The key ("m015" = up to 4 glyphs) is a drawn glyph too — never
            // overprint it. Dodge EVERY cell it actually occupies (the real
            // width, m_key_glyphs), so no letter is dropped for space the
            // key never used.
            if (m_key_on) {
                bool key_hit = false;
                for (uint8_t k = 0; k < m_key_glyphs; ++k) {
                    const int kx = m_key_x + LABEL_GLYPH_W * static_cast<int>(k);
                    if (glyph_boxes_overlap(lx, ly, kx, m_key_y)) {
                        key_hit = true;
                        break;
                    }
                }
                if (key_hit) continue;
            }

            const GateVerdict& v = verdicts[i];
            const ShapeGateBit bit = nth_failed_step(v.gates_failed_mask, j);
            const uint32_t color = (v.reject_reason == -1)  ? COLOR_LOW_THREAT :
                                   (v.reject_reason == 0x7F) ? COLOR_UNKNOWN_THREAT :
                                                               COLOR_CRITICAL_THREAT;
            // Transparent background (magenta = draw_bitmap contract): a
            // reject letter overlays the spectrum — it never black-fills
            // its cell over the bars beneath it.
            painter.draw_string({static_cast<uint16_t>(lx), static_cast<uint16_t>(ly)},
                                ui::font::fixed_5x8, Color::RGB(color), Color::magenta(),
                                std::string_view(gate_step_label(bit), 1));
            placed[i] |= static_cast<uint8_t>(1u << j);
        }
    }
}

} // namespace drone_analyzer
