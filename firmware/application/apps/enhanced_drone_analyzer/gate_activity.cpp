#include "gate_activity.hpp"
#include "gate_line_math.hpp"
#include "savitzky_golay.hpp"
#include "shape_gate_logic.hpp"  // PHASE 3.2: shared 6b/6c bodies (single-author)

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
 *          cleared Steps 3-11 — including the Step 6b/6c width sub-rules
 *          (PHASE 3.2, folded into the Step-6 slot).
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
 *  @note  Stack: ~64 bytes (two flank probes + the PHASE 3.2 extent
 *         [8 B] + accumulators, no arrays). Flash: ~700 bytes (the two
 *         shared 6b/6c walks inline here AND in scanner.cpp). No FP, no
 *         heap, no locks — UI-thread safe.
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
 *             max(3σ, raw Mar) — a candidate whose margin sits below that
 *             is REJECTED by the detector but would be judged here against
 *             the raw config value. CLOSED (drone_scanner_ui.cpp
 *             build_gate_overlay): overlay.margin_gate is populated from
 *             shape_gate_display_try() — byte-identical to
 *             shape_gate_margin(), UNCAPPED (the prefilter's
 *             SHAPE_ADAPT_PREFILTER_CAP must never reach this mirror: at
 *             <= 10 it pinned the gate line for every Mar in Sens mode and
 *             judged candidates looser than the detector, audit DE-1) —
 *             falling back to the CACHED last effective gate on mutex
 *             contention (never the raw config value: in Sens mode the
 *             detector gates at max(3σ, raw Mar) >= raw Mar, so raw Mar
 *             judges looser — never stricter — than the detector), a rare,
 *             bounded window in which this mirror can
 *             still be one observation stale (documented residual, not
 *             a silent hole). NOTE (round-4): the drawn LINE no longer reads
 *             this value at all — it is anchored per slice, so a contended
 *             push can no longer move the line (only this Step-3 judgement
 *             still uses the cache).
 *         (2) Arming / abstention predicates (run_sharp, run_valley,
 *             run_flat, very_strong, dual-peak skip, A-1 raw fallback) are
 *             not mirrored — a step the detector would have skipped is judged
 *             here. Same direction: never a false "passed".
 *         (3) CLOSED (PHASE 3.2): Step 6b (emission extent) and Step 6c
 *             (wall-bridge edge-clip) are now mirrored from the detector's
 *             OWN bodies — shape_gate_logic.hpp::shape_emission_extent /
 *             shape_wall_bridge, shared single-author, folded into the
 *             Step-6 slot (X). Residual, all covered by (1)/(4)/(5): the
 *             mirror walks RAW bins (the detector walks the spatial
 *             envelope — divergence (5) in gate_activity.hpp) and the p25
 *             shelf (the detector feeds its demoted width_floor — (4));
 *             the detector's ACTUAL 6b/6c outcome for evaluated peaks
 *             therefore also publishes through the reject list and reddens
 *             one-directionally, so this mirror's raw verdict is a
 *             PREDICTION (never a false "passed" the publication cannot
 *             correct, never able to green what the detector rejected).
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
    // Only the FRAGMENT check lives here; 6b (emission extent) and 6c
    // (wall-bridge edge-clip) follow from the shared bodies — PHASE 3.2,
    // see below — and fold into this same slot (X).
    if (overlay.maxw_limit > 0 && width > overlay.maxw_limit) {
        verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step6_MaxWidth);
        if (verdict.reject_reason == -1) verdict.reject_reason = 2;  // slot 2 = Step6_MaxWidth
    }

    // ---- Step 6b: emission extent (MaxW over the WHOLE emission) ----
    // PHASE 3.2: the detector's OWN walk, shared single-author from
    // shape_gate_logic.hpp::shape_emission_extent (KNOWN DIVERGENCE (3)
    // closed). The fragment above measured the peak-relative /3 bar; the
    // extent runs at QUARTER power with a half-power trim, so shallow dips
    // the fragment stopped at bridge and MaxW sees the real emission
    // (audit D2). Gate = overlay.margin_gate (the byte-identical effective
    // gate Step 3 was judged with); shelf = this mirror's p25 (the
    // detector feeds its demoted width_floor — divergence (4)); data = the
    // RAW slice (the detector walks the spatial envelope — divergence
    // (5), gate_activity.hpp). The detector's actual 6b/6c outcome for
    // evaluated peaks publishes through the PHASE 3.1/3.2 reject list
    // (one-directional merge), so this raw walk is the PREDICTION for
    // candidates the detector never ran — never a claim it cannot back.
    const SignalExtent emission = shape_emission_extent(
        [spectrum](size_t i) noexcept { return spectrum[i]; },
        bin, FFT_BIN_COUNT, overlay.margin_gate, noise_floor,
        verdict.margin, edge_skip, /*has_dc_gap=*/true);
    if (overlay.maxw_limit > 0 && emission.width() > overlay.maxw_limit) {
        verdict.gates_failed_mask |= static_cast<uint16_t>(ShapeGateBit::Step6_MaxWidth);
        if (verdict.reject_reason == -1) verdict.reject_reason = 2;  // slot 2 = Step6_MaxWidth
    }

    // ---- Step 6c: edge-clip guard (sweep-only, always ON — no setting) ----
    // PHASE 3.2: the detector's wall-bridge rule from
    // shape_gate_logic.hpp::shape_wall_bridge (audit D1 — the emission
    // spans the whole usable window wall-to-wall ACROSS the DC gap; the
    // full rationale lives with the shared body). NOT gated on maxw_limit:
    // 6c is not user-configurable — the detector runs it whenever the
    // sweep chain reaches it, and this mirror is sweep-only. Folds into
    // the same Step-6 slot (X): chain order (Step 6 -> 6b -> 6c -> Step 7)
    // equals slot order, so first-fail bookkeeping stays intact.
    if (shape_wall_bridge(
            [spectrum](size_t i) noexcept { return spectrum[i]; },
            emission, bin, FFT_BIN_COUNT, overlay.margin_gate, noise_floor,
            verdict.margin, edge_skip, /*has_dc_gap=*/true)) {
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

/** @brief Does the 5x8 box at (lx, ly) collide with any cell of a gate-line
 *        KEY? (Pass B obstacle — used for BOTH keys.)
 *  @param on     false = that key is not drawn → never a hit.
 *  @param cells  Number of 5x8 cells the key actually occupies, i.e. its REAL
 *                width: an "m8" key must not reserve the columns of an
 *                "m008" one, or a letter would be dropped for space nothing
 *                was drawn in.
 *  @param kx,ky  Top-left of the key's first cell.
 *  @note Called for the magenta "mNNN"/"MNNN" key AND the cyan "RNNN" key
 *        (round-5), so a reject letter can never overprint either reference.
 *  @note Stack: ~8 bytes. No heap, no FP.
 */
static bool key_cells_hit(int lx,
                          int ly,
                          bool on,
                          int kx,
                          int ky,
                          uint8_t cells) noexcept {
    if (!on) return false;
    for (uint8_t k = 0; k < cells; ++k) {
        const int cx = kx + LABEL_GLYPH_W * static_cast<int>(k);
        if (glyph_boxes_overlap(lx, ly, cx, ky)) return true;
    }
    return false;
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
    const uint16_t* placed,
    size_t n_verdicts,
    int lx,
    int ly
) noexcept {
    for (size_t k = 0; k < n_verdicts; ++k) {
        if (placed[k] == 0) continue;
        const LabelGeom& g = geoms[k];
        for (uint8_t m = 0; m < g.n; ++m) {
            if ((placed[k] & static_cast<uint16_t>(1u << m)) == 0) continue;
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
 *        slots ascend with the detector's Steps 3→11 (then 11 = kurtosis,
 *        12 = score combine, both detector-published and running at or
 *        after their in-chain position), so nth 0 is the FIRST-fail step
 *        (the one `reject_reason` names) and sits closest to the peak in
 *        the stack.
 *  @return The corresponding ShapeGateBit, or 0 (label table → "?") when
 *          `nth` is out of range — unreachable: callers pass nth < popcount.
 */
static ShapeGateBit nth_failed_step(uint16_t failed_mask, uint8_t nth) noexcept {
    uint8_t seen = 0;
    for (uint8_t slot = 0; slot < SHAPE_GATE_SLOT_COUNT; ++slot) {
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
 *  rejected — and always the reference lines: the grey shelf floor, and (when
 *  line_valid) the magenta dashed Step-3 entry gate keyed with its VALUE
 *  ("mNNN"/"MNNN" per GateMode) at its left end, and (round-5 B3, real
 *  threshold since round-6, when
 *  raw_line_valid and it lands on a different row) the CYAN dashed raw-Mar
 *  THRESHOLD keyed "RNNN" — the bar nothing is admitted under.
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
 *                   gate line's altitude is line_bar (below).
 *  @param gate_mode Which law produced the drawn gate (key case: "m" adaptive
 *                   vs "M" fixed). Cosmetic only, no geometry change.
 *  @param line_bar  This band's pass-minimum admission bar (units) — the gate
 *                   line is drawn AT THIS, i.e. at the LOWEST detector bar of
 *                   the pass (round-4 fix; see rule 1 in the gate-line block).
 *  @param line_gate The gate that produced line_bar — the value the key reads
 *                   back, so number and altitude always belong together.
 *  @param line_valid false = never measured → no gate line and no key
 *                   are drawn (markers still are): an unknown anchor is
 *                   never guessed.
 *  @param raw_line_bar This band's raw-Mar THRESHOLD bar (units) — min over
 *                   the pass of (slice p25 + offset + the RAW config Mar),
 *                   i.e. the bar nothing may be admitted under (round-5 B3,
 *                   a REAL threshold since round-6: the detector's gate is
 *                   floored at this Mar). Drawn cyan, see rule 4.
 *  @param raw_line_gate The raw Mar that produced raw_line_bar — the value
 *                   the "RNNN" key reads back.
 *  @param raw_line_valid false = never measured → no cyan line and no "RNNN"
 *                   key. Independent of line_valid.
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
 *  @note Stack: ~155 bytes (8 x 6 B label geometry + 8 B placement bits +
 *        ~44 B of scalars + 8 B of key buffers) plus ~50 bytes in the anchor
 *        helper. No heap, no FP. Flash: ~1450 bytes.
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
    GateMode gate_mode,
    uint8_t line_bar,
    uint8_t line_gate,
    bool line_valid,
    uint8_t raw_line_bar,
    uint8_t raw_line_gate,
    bool raw_line_valid,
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
    // floor (bar_floor below) but a DIFFERENT anchor (line_bar, the pass-min
    // admission bar) — see rule 1. The chart's shelf still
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
    //  (1) HONEST HEIGHT — THE LOWEST DETECTOR BAR OF THE PASS (round-4 fix).
    //      The anchor is `line_bar` = min over the pass of (slice p25 +
    //      sweep_shelf_offset + THAT FRAME's effective Step-3 gate), i.e. the
    //      LOWEST bar a peak had to clear to be admitted in this band: a peak
    //      BELOW the line can never have produced a track, and a green marker
    //      can never stand under it — the row mapping is shared with the
    //      markers (gate_line_math.hpp), so the comparison is exact and not
    //      an artefact of rounding.
    //      ROUND-4 DEFECT THIS REMOVES: the round-3 anchor was
    //      min(shelf) + the gate read at PASS END. The gate is noise-
    //      adaptive, so whenever the noise rose during the pass the pass-end
    //      gate exceeded an EARLIER frame's gate, the line rode above that
    //      frame's real bar, and a peak its own Step 3 admitted was painted
    //      UNDER the line — a "detection below the line" no code path had
    //      admitted. Anchoring the SUM (shelf + gate of the same frame)
    //      before the minimum removes the epoch mismatch by construction:
    //      min(shelf + gate) <= min(shelf) + gate(any single frame).
    //      The anchor BEFORE that — the chart's OWN shelf, p15 of the
    //      EMA max-hold persist buffer — sits above the slice p25 by the
    //      max-hold bias (a persisted maximum never dips below the frame that
    //      produced it), so the line was drawn ABOVE the real admission bar
    //      and below-line peaks entered the list (the round-3 defect).
    //      The anchor BEFORE that — the mean (power − margin) of the verdicts
    //      this band happened to show — mixed a SLICE statistic into a
    //      COMPOSITE chart and let one setting draw at two heights (audit
    //      DE-4); line_bar is per-band, push-gated (valid bit) and never
    //      verdict-derived, so DE-4's rule (one setting = one altitude, never
    //      data-tracked) holds: it tracks the NOISE REFERENCE the detector
    //      itself uses, not the detections.
    //      bar_floor = raw_display_floor(noise_floor) keeps the line on the
    //      bars' own (power·h)>>8 scale; BOTH the line and the markers go
    //      through gate_overlay_rows() — rounded to nearest and pinned to
    //      >= 2 rows — so neither can land ON the grey floor row alone and
    //      neither can gain or lose a row against the other.
    //  (1a) NO ANCHOR, NO LINE — line_valid == false (this band's admission
    //      bar never measured: no detector look yet this pass, or every read
    //      was contended) draws neither the
    //      dashes nor the key. A line at a guessed altitude is the very
    //      defect rule 1 removes; the markers still draw (they carry their
    //      own measured power).
    //  (2) NEVER ON THE FLOOR ROW — pinned to >= 2 rows, so a sub-pixel
    //      margin still reads as a distinct dashed line above the shelf. The
    //      MARKERS are pinned by the same helper for the same reason: with
    //      only the line pinned, a marker whose level sits exactly at the
    //      bar landed one row UNDER the line that represents that very bar.
    //  (3) NUMERIC READBACK — the chart resolves 256/h units per row (15.06
    //      at the 17-px dual-sweep height, 5.57 at the 46-px single height)
    //      while the Mar encoder steps by 5, i.e. 0.33 px / 0.90 px per
    //      click; without a number the setting is provably invisible for
    //      every click that does not cross a row boundary (audit DE-3). The
    //      key's CASE carries the mode: 'm' = the gate is the per-frame
    //      noise measurement FLOORED at the raw Mar (Sens ON, the shipped
    //      default; round-6 — Mar is the floor, no longer a cap), 'M' = Mar
    //      IS the gate — so a stuck "m008" while the
    //      user raises Mar reads as "the measurement, not the knob, sets the
    //      gate" instead of "broken".
    // The key's BOX is computed together with the gate line, drawn right
    // there, and then also used as an OBSTACLE in Pass B: a label group
    // anchored over the left-most columns shares this colour and could
    // otherwise overprint the key that explains the line. (Verdict MARKERS
    // are still allowed to cross it — data beats legend, and a 2-px marker
    // can clip at most 2 of the key's columns; the letters are the ones that
    // would make it unreadable, so they are the ones that dodge it.)
    const bool m_key_on = line_valid && (line_gate > 0);
    const int m_key_x = static_cast<int>(x0) + 1;
    int m_key_y = static_cast<int>(y0);
    // Glyphs actually drawn for the key: "m"/"M" + 1..3 decimal digits.
    // Pass B must dodge EVERY one of them (the key used to be a single 5x8
    // cell; with the readback it is up to 4 cells wide). Stack: 1 byte.
    uint8_t m_key_glyphs = 0;
    // ---- RAW-MAR threshold line (cyan, dashed 1-on/3-off, keyed "RNNN") ----
    // round-5 B3 / a REAL threshold since round-6. Declared here, drawn below the magenta block, and
    // dodged by Pass B exactly like the magenta key. Stack: 4 + 4 + 1 B.
    const bool r_key_on = gate_raw_line_visible(raw_line_valid, raw_line_bar,
                                                line_valid, line_bar,
                                                bar_floor, h) &&
                          (raw_line_gate > 0);
    const int r_key_x_base = static_cast<int>(x0) + 1;
    int r_key_x = r_key_x_base;
    int r_key_y = static_cast<int>(y0);
    uint8_t r_key_glyphs = 0;
    // BOTH keys start at x0+1; the cyan one steps right by kRawKeyShift when
    // the two rows are closer than one glyph height (below). Its widest form
    // ("R200" = 4 glyphs) then ends at x0 + 1 + kRawKeyShift + 4*W.
    constexpr int kRawKeyShift = 1 + LABEL_GLYPH_W * 4 + 1;  // 22 px
    // Dashes start ONE pixel past that widest possible key block — for BOTH
    // reference lines — so the dash PHASE never jumps when a value crosses 10
    // or 100, and never when the cyan line appears or disappears: a shifting
    // pattern would read as the line itself moving, and a dash printed over
    // the key's last glyph would eat the number.
    constexpr uint16_t kDashStart =
        static_cast<uint16_t>(1 + kRawKeyShift + LABEL_GLYPH_W * 4);  // 43
    if (m_key_on) {
        // ONE mapping for the line AND the markers (gate_line_math.hpp):
        // round-to-nearest, pinned to >= 2 rows and clamped to the chart
        // height. Because both go through gate_overlay_rows(), a verdict
        // whose power is >= line_bar is guaranteed to be drawn at a row at
        // or above the line — the invariant the host tests assert.
        const uint32_t gate_h = gate_line_rows(line_bar, bar_floor, h);
        const uint16_t gate_y =
            static_cast<uint16_t>(static_cast<uint32_t>(y0 + h) - gate_h);

        m_key_y = static_cast<int>(gate_y) - LABEL_GLYPH_H;
        if (m_key_y < static_cast<int>(y0)) m_key_y = static_cast<int>(y0);

        // Numeric readback — see rule (3) above. The VALUE is line_gate, the
        // gate that produced the drawn altitude, never the gate that happened
        // to be current at push time (a different frame's measurement).
        // Stack: 4 B, no heap, no FP.
        char key[4];
        key[0] = (gate_mode == GateMode::Adaptive) ? 'm' : 'M';
        key[1] = static_cast<char>('0' + ((line_gate / 100u) % 10u));
        key[2] = static_cast<char>('0' + ((line_gate / 10u) % 10u));
        key[3] = static_cast<char>('0' + (line_gate % 10u));
        m_key_glyphs = static_cast<uint8_t>(
            (line_gate >= 100u) ? 3u
            : (line_gate >= 10u) ? 2u : 1u);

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

        // Dashes start past the WIDEST possible key block (kDashStart above),
        // so the dash PHASE never jumps when the value crosses 10 or 100 — a
        // shifting pattern would read as the line itself moving.
        for (uint16_t off = kDashStart; off < bar_count;
             off = static_cast<uint16_t>(off + 4)) {
            const uint16_t remain = static_cast<uint16_t>(bar_count - off);
            painter.draw_hline({static_cast<uint16_t>(x0 + off), gate_y},
                               (remain < 2) ? remain : 2,
                               Color::RGB(COLOR_GATE_FLOOR));
        }
    }

    // ---- RAW-MAR threshold line (round-5 B3, real since round-6) -----------
    //  (4) YOUR THRESHOLD vs WHAT THE DETECTOR DID. The cyan line sits
    //      at `raw_line_bar` = min over the pass of (slice p25 +
    //      sweep_shelf_offset + the RAW config spectrum_margin) — the bar the
    //      admission test can never sit under: since round-6 the Sens gate is
    //      FLOORED at this Mar — gate = max(3σ, Mar) >= Mar — so cyan sits at
    //      or BELOW the magenta line, and NOTHING (peaks, tracks, TBD
    //      confirmations) is ever admitted below it. When the noise
    //      measurement pushes the real gate above the floor the pair
    //      separates and the gap shows how much STRICTER the adaptive gate
    //      is than the Mar you set (round-5 read this gap as "headroom",
    //      when Mar was a CAP and detections between the lines were legal).
    //      On a clean spectrum (gate = Mar) the two coincide and the cyan
    //      line is SUPPRESSED (gate_raw_line_visible), because two
    //      coincident dashed lines with
    //      two coincident keys are strictly worse information than one.
    //      Anchor, validity and row mapping are the magenta line's own: the
    //      same GateLineAnchor accumulator, the same "unknown ⇒ no line"
    //      rule, the same gate_line_rows() — so the two lines are comparable
    //      row-for-row and neither can be a guess the other is not.
    //      Dash pattern 1-on/3-off (the magenta is 2-on/2-off) plus a
    //      different hue keeps them tellable apart where they sit close but
    //      not identical.
    if (r_key_on) {
        const uint32_t raw_h = gate_line_rows(raw_line_bar, bar_floor, h);
        const uint16_t raw_y =
            static_cast<uint16_t>(static_cast<uint32_t>(y0 + h) - raw_h);

        r_key_y = static_cast<int>(raw_y) - LABEL_GLYPH_H;
        if (r_key_y < static_cast<int>(y0)) r_key_y = static_cast<int>(y0);

        // Numeric readback — same rule as the magenta key: the VALUE belongs
        // to the altitude it is drawn at (the raw Mar observed with the bar).
        // Stack: 4 B, no heap, no FP.
        char rkey[4];
        rkey[0] = 'R';
        rkey[1] = static_cast<char>('0' + ((raw_line_gate / 100u) % 10u));
        rkey[2] = static_cast<char>('0' + ((raw_line_gate / 10u) % 10u));
        rkey[3] = static_cast<char>('0' + (raw_line_gate % 10u));
        r_key_glyphs = static_cast<uint8_t>(
            (raw_line_gate >= 100u) ? 3u
            : (raw_line_gate >= 10u) ? 2u : 1u);

        // The two keys share the chart's left edge. When their BOXES would
        // overlap they overprint each other (the NORMAL case at small Mar
        // gaps), so the cyan key steps RIGHT past the widest possible
        // magenta key. The test uses the FINAL key y positions — already
        // clamped to the chart top by the two blocks above — and not the raw
        // row distance, because the clamp can pull a key down onto its
        // neighbour while the rows stay far apart. The step is a CONSTANT
        // (never `m_key_glyphs * W`) so the cyan key — and therefore the
        // dash phase behind it — cannot jump when the magenta value crosses
        // 10 or 100.
        if (m_key_on) {
            const int key_dy = (r_key_y > m_key_y) ? (r_key_y - m_key_y)
                                                   : (m_key_y - r_key_y);
            if (key_dy < static_cast<int>(LABEL_GLYPH_H)) {
                r_key_x = r_key_x_base + kRawKeyShift;  // x0 + 23
            }
        }

        // Transparent background (cyan = draw_bitmap contract): the key
        // OVERLAYS the spectrum instead of eating it, exactly as the magenta
        // one does.
        painter.draw_string({static_cast<uint16_t>(r_key_x),
                             static_cast<uint16_t>(r_key_y)},
                            ui::font::fixed_5x8, Color::RGB(COLOR_GATE_RAW),
                            Color::magenta(),
                            std::string_view(rkey,
                                static_cast<size_t>(1u + r_key_glyphs)));

        for (uint16_t off = kDashStart; off < bar_count;
             off = static_cast<uint16_t>(off + 4)) {
            const uint16_t remain = static_cast<uint16_t>(bar_count - off);
            painter.draw_hline({static_cast<uint16_t>(x0 + off), raw_y},
                               (remain < 1) ? remain : 1,
                               Color::RGB(COLOR_GATE_RAW));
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
    // 16-bit since PHASE 3.1: a group can now carry the mirror's 8 slots
    // PLUS the detector-published 11/12 — indices >= 8 would have silently
    // dropped out of a uint8_t bitmask.
    uint16_t placed[MAX_GATE_VERDICTS]{};  // per-verdict bitmask of drawn letters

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
        // raise — same floor the bars draw with) through THE SAME mapping the
        // gate line uses (gate_marker_rows == gate_line_rows' body): rounded
        // to nearest, pinned to >= 2 rows, clamped to the chart height. One
        // shared, monotone mapping is what turns "v.power >= line_bar" into
        // "marker row >= line row" — the old path TRUNCATED here while the
        // line ROUNDED, so a marker sitting exactly on its frame's bar could
        // be painted one row under the line that represented it (and the
        // line's >= 2 pin separated the two by a whole row at the floor).
        const uint16_t drawn_h =
            static_cast<uint16_t>(gate_marker_rows(v.power, bar_floor, h));
        const uint16_t bar_y = static_cast<uint16_t>(y0 + h - drawn_h);

        // Green = cleared the chain, red = a step rejected, grey = not evaluated.
        const uint32_t color = (v.reject_reason == -1)  ? COLOR_LOW_THREAT :
                               (v.reject_reason == 0x7F) ? COLOR_UNKNOWN_THREAT :
                                                           COLOR_CRITICAL_THREAT;

        painter.fill_rectangle({x0 + px, bar_y, 2, drawn_h}, Color::RGB(color));

        // ---- Label group: EVERY failed step, not just the first one --------
        // Every slot either producer can set: 0-7 (the mirror's Steps 3-11)
        // plus 11/12 (kurtosis, Sens score — the detector reject publication,
        // PHASE 3.1); slots 8-10 have no producer and never count. -1
        // (cleared) and 0x7F (not evaluated) carry a clear mask and
        // therefore no glyph.
        const uint16_t failed = v.gates_failed_mask;
        uint8_t n = 0;
        for (uint8_t s = 0; s < SHAPE_GATE_SLOT_COUNT; ++s) {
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
            // The keys ("m015", "R060" = up to 4 glyphs each) are drawn
            // glyphs too — never overprint them. Dodge EVERY cell either key
            // actually occupies (the real widths), so no letter is dropped for
            // space the keys never used.
            if (key_cells_hit(lx, ly, m_key_on, m_key_x, m_key_y,
                              m_key_glyphs) ||
                key_cells_hit(lx, ly, r_key_on, r_key_x, r_key_y,
                              r_key_glyphs)) {
                continue;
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
            placed[i] |= static_cast<uint16_t>(1u << j);
        }
    }
}

} // namespace drone_analyzer
