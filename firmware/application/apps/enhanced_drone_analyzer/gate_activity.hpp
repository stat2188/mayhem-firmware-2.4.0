#ifndef GATE_ACTIVITY_HPP
#define GATE_ACTIVITY_HPP

#include <cstdint>
#include <cstddef>
#include <array>
#include <string_view>

#include "constants.hpp"
#include "drone_types.hpp"
#include "ui_widget.hpp"
#include "ui_font_fixed_5x8.hpp"

namespace drone_analyzer {

/**
 * @brief Bitmask slots for the shape-chain gates this module visualizes.
 *
 * BIT POSITIONS are display slots (bit0..bit11); the ENUM NAMES carry the
 * detector's own step numbering (EDA README §14 chain,
 * scanner.cpp::apply_shape_filters) so the two can be diffed line by line:
 *
 *   slot  scanner step         gate
 *   ----  -------------  ------------------------------------------
 *    0    Step 3  Margin        peak must clear the entry gate
 *    1    Step 5  Min Width     minimum emission width in bins
 *    2    Step 6  Max Width     maximum emission width in bins — the
 *                              FRAGMENT (Step 6), the whole-emission
 *                              EXTENT (6b) and the wall-to-wall BRIDGE
 *                              (6c) all fold here (PHASE 3.2): one
 *                              MaxW-family letter X, chain order intact
 *    3    Step 7  Sharpness     inverted-V: peak_margin*100/avg_margin
 *    4    Step 8  Peak Ratio    the RAT setting: margin*10/width
 *    5    Step 9  Valley Depth  flanks must stay BELOW the depth
 *    6    Step 10 Flatness      flat-top share must stay <= the limit
 *    7    Step 11 Symmetry      min/max flank width >= the limit
 *    8    Step 13 Neighbor      ┐ Steps 13-15 are post-filter trackers
 *    9    Step 15 RSSI-var      │ (multi-frame state the UI thread has
 *   10    Step 14 Mahalanobis   │ none of); Step 12 is in-frame but needs
 *   11    Step 12 Kurtosis      ┘ its own scratch pass — neither group is
 *   12    Score combine         similarity_pct >= threshold (Sens ON)
 *                                evaluated by the mirror. Slot 2 arrives
 *                                from BOTH producers (the mirror's raw
 *                                6b/6c walk AND the detector's envelope-
 *                                truth publication); slots 11/12 arrive
 *                                only through the DETECTOR reject
 *                                publication — PHASE 3.1/3.2, see
 *                                shape_gate_logic.hpp (match +
 *                                merge_detector_reject); slots 8-10 have
 *                                no producer at all.
 *
 * Step 4 is the width MEASUREMENT shared by Steps 5-11, not a gate — it has
 * no slot of its own. Steps 13-15 run outside apply_shape_filters entirely.
 * Slot 12 (the Sens score combine) likewise has no detector STEP number —
 * it is the PARALLEL COMBINE at the end of apply_shape_filters.
 *
 * @note The underlying type MUST stay wide enough for all thirteen bits. It
 *       was `uint8_t`: the four post-filter enumerators (1u<<8 .. 1u<<11)
 *       did not fit, and `mask |= static_cast<uint8_t>(...)` narrowed them
 *       to 0 — a silent no-op for every one of those steps. Both this enum
 *       and GateVerdict::gates_failed_mask are 16-bit now.
 * @note A verdict records the slots that REJECTED (gates_failed_mask), not
 *       the ones that passed: the chain is evaluated in full, so the failed
 *       set IS the complete per-step report and is what the on-screen
 *       stacked labels draw. Slots 8-10 are declared for the label table
 *       and the detector's own step numbering, but no producer can ever set
 *       them (Steps 13-15 are not evaluated on the UI thread); slots 11/12
 *       are never set by evaluate_candidate_gates either — only by the
 *       one-directional detector publication folded into a verdict after
 *       the mirror chain ran. Slot 2 (MaxW family) is the ONE slot with
 *       two producers: the mirror sets it from its raw Step 6/6b/6c walk,
 *       and the publication can add the detector's envelope-truth 6b/6c
 *       rejection on top (PHASE 3.2) — the merge only ever reddens.
 */
enum class ShapeGateBit : uint16_t {
    Step3_Margin       = 1u << 0,
    Step5_MinWidth     = 1u << 1,
    Step6_MaxWidth     = 1u << 2,
    Step7_Sharpness    = 1u << 3,
    Step8_PeakRatio    = 1u << 4,
    Step9_Valley       = 1u << 5,
    Step10_Flatness    = 1u << 6,
    Step11_Symmetry    = 1u << 7,
    Step13_Neighbor    = 1u << 8,
    Step15_RSSIVar     = 1u << 9,
    Step14_Mahalanobis = 1u << 10,
    Step12_Kurtosis    = 1u << 11,
    Score_Combine      = 1u << 12,  ///< PHASE 3.1: Sens score reject (slot 12)
};

/// Scan bound for every "iterate the mask's slots" renderer loop (label
/// group count, nth_failed_step): the mask's OWN width, deliberately not
/// "the highest slot in use" — a future ShapeGateBit anywhere in the 16-bit
/// range is then counted and drawn without touching this file, while slots
/// no producer can set (8-10) cost nothing because only SET bits are ever
/// acted on.
constexpr uint8_t SHAPE_GATE_SLOT_COUNT = 16;

/** @brief Per-candidate shape-chain gate verdict (16 bytes SRAM).
 *  Records EVERY shape step that rejected the detection candidate (the
 *  failed mask), which step rejected FIRST (the detector's own order), the
 *  measured metrics, and the candidate's absolute RF — so the UI can place a
 *  marker plus a stacked reject-label group on the spectrum without
 *  re-deriving bin geometry at paint time.
 *
 *  No heap, no virtuals, no FP. All integers.
 */
struct GateVerdict {
    uint8_t  bin{};               ///< FFT bin index (0-255) of the candidate peak
    uint8_t  power{};             ///< Peak power at that bin (0-255, pre-shelf)
    uint8_t  margin{};            ///< peak - noise_floor (units)
    uint8_t  width{};             ///< Measured emission width in bins (Step 4)
    uint16_t gates_failed_mask{}; ///< ShapeGateBit slots that REJECTED this
                                  ///< candidate (0 = none). The mirror sets
                                  ///< slots 0-7 (Steps 3-11, incl. the 6b/6c
                                  ///< width sub-rules at slot 2 — PHASE
                                  ///< 3.2); slots 11/12 (kurtosis, Sens
                                  ///< score) are OR-ed in by the detector
                                  ///< reject publication (PHASE 3.1,
                                  ///< merge_detector_reject), and slot 2
                                  ///< can arrive there too (the detector's
                                  ///< envelope-truth 6b/6c outcome, PHASE
                                  ///< 3.2); slots 8-10 have no producer at
                                  ///< all.
    int8_t   reject_reason{-1};   ///< -1  = cleared Steps 3-11,
                                  ///<  0..12 = ShapeGateBit slot of the step
                                  ///<          that rejected FIRST (the
                                  ///<          detector's reject order — the
                                  ///<          chain itself keeps running);
                                  ///<          the detector publication takes
                                  ///<          over only when the mirror has
                                  ///<          -1 or 0x7F,
                                  ///< 0x7F = not evaluated (null data, or a
                                  ///<          bin outside every sideband)
    uint8_t  pad{};               ///< Aligns `freq` to 8 bytes (struct = 16 B)
    FreqHz   freq{0};             ///< Absolute RF of the peak (Hz); 0 = no RF
                                  ///< placeable (DC spike / underflow).

    [[nodiscard]] bool passed_all() const noexcept { return reject_reason == -1; }
    /** @brief Did this step reject? false for a step that passed, for a gate
     *  that is switched off (limit 0), and for a step that was never run
     *  (Steps 12-15) — the mask only ever carries actual rejections.
     */
    [[nodiscard]] bool step_failed(ShapeGateBit bit) const noexcept {
        return (gates_failed_mask & static_cast<uint16_t>(bit)) != 0;
    }
    /** @brief Value equality — consumed by DroneDisplay::set_gate_verdicts()
     *  change detection (an identical re-push must NOT force a repaint).
     *  Compares every field incl. `pad`, which is zero-initialised by every
     *  producer, so padding bytes are stable.
     */
    [[nodiscard]] bool operator==(const GateVerdict& o) const noexcept {
        return bin == o.bin && power == o.power && margin == o.margin
            && width == o.width && gates_failed_mask == o.gates_failed_mask
            && reject_reason == o.reject_reason && pad == o.pad && freq == o.freq;
    }
};

/** @brief How the Step-3 entry gate was derived — drives the key's CASE.
 *  @note Adaptive → the key reads "mNNN" (noise-adaptive gate, the user's
 *        Mar only CAPS it — the shipped Sens default, so a stuck low number
 *        means "the measurement, not the knob, set the gate"); Fixed →
 *        "MNNN" (Mar IS the gate). Purely cosmetic feedback: 1 byte of
 *        GateOverlay, no behaviour change.
 *  @note Zero-initialised to Fixed, so a value-initialised GateOverlay{}
 *        (the clear path) and DroneDisplay's memcmp change detection stay
 *        correct across the added field. */
enum class GateMode : uint8_t {
    Fixed = 0,     ///< normal mode: gate = Mar (+ rssi_sens/2 above Sens 75)
    Adaptive = 1,  ///< sensitive_mode ON: gate = max(3σ, raw Mar) — R floor
};

/** @brief Gate overlay limits for spectrum visualization (Flash-resident).
 *  These are the boundaries the UI draws on the spectrum so the user sees
 *  what the gates would accept or reject.
 *  @note RAW ScanConfig user values — populate straight from
 *        DroneScanner::config_ (spectrum_min_width, spectrum_max_width,
 *        spectrum_valley_depth, ...). The ONE exception is margin_gate:
 *        see its field comment.
 *        Sens-mode easing (eased_*_limit, w²) is deliberately NOT applied;
 *        see the KNOWN DIVERGENCES note on evaluate_candidate_gates.
 *  @note Every field: 0 = that gate is off.
 */
struct GateOverlay {
    uint8_t  margin_gate{};       ///< Step-3 entry gate (units above noise floor).
                                  ///< Pass the detector's EFFECTIVE gate for the
                                  ///< frame — DroneScanner::
                                  ///< shape_gate_display_try() (UNCAPPED — see
                                  ///< its @warning) — NOT the raw config value:
                                  ///< at Sens > 75 with Sens-mode OFF the
                                  ///< detector scales its gate up by
                                  ///< (Sens−75)/2, and the raw value would make
                                  ///< this mirror LOOSER than the detector
                                  ///< (false green). On mutex contention the
                                  ///< call site falls back to its CACHED last
                                  ///< effective gate (never the raw config
                                  ///< value — that fallback drew the line at
                                  ///< Mar while the detector admitted at the
                                  ///< capped auto-gate, the round-3 "detections
                                  ///< below the line" defect); 0 only when no
                                  ///< effective gate was ever read = gate off.
    GateMode gate_mode{GateMode::Fixed};  ///< Which law produced line_gate
                                  ///< (and margin_gate, the Step-3 mirror):
                                  ///< Adaptive (Sens ON, noise-adaptive) vs
                                  ///< Fixed (Mar IS the gate) — the renderer
                                  ///< keys the line with "mNNN"/"MNNN".
    uint8_t  line_bar[2]{};       ///< PER-BAND pass-MINIMUM ADMISSION BAR
                                  ///< (min over the pass of slice p25 +
                                  ///< sweep_shelf_offset + that frame's
                                  ///< effective Step-3 gate) — the gate LINE's
                                  ///< altitude, in units, straight off the
                                  ///< bars' scale. Anchoring the SUM and not
                                  ///< the shelf alone is what makes the line a
                                  ///< lower bound of EVERY frame's bar: the old
                                  ///< min(shelf) + gate-at-pass-end anchor rose
                                  ///< above earlier frames whenever the noise
                                  ///< (and the noise-adaptive gate) rose during
                                  ///< the pass, and a peak its own frame
                                  ///< admitted was painted UNDER the line.
                                  ///< Index = display band (0 = upper, 1 =
                                  ///< lower). Meaningless unless the matching
                                  ///< line_valid bit is set.
    uint8_t  line_gate[2]{};      ///< PER-BAND gate that produced line_bar —
                                  ///< what the renderer's numeric key ("mNNN"
                                  ///< / "MNNN") must read back, so the number
                                  ///< and the altitude can never disagree (the
                                  ///< pass-end gate may be a DIFFERENT frame's).
                                  ///< 0 with the bit set = never observed.
    uint8_t  line_valid{};        ///< Bit N set = line_bar[N]/line_gate[N] were
                                  ///< measured this pass (bit0 = band 0, bit1 =
                                  ///< band 1). 0 = unknown → the renderer draws
                                  ///< NO gate line: a line at a guessed
                                  ///< altitude is the exact defect this field
                                  ///< removes (same honesty rule as FIX S-1
                                  ///< for gates that never run).
    uint8_t  line_bar_raw[2]{};   ///< PER-BAND RAW-MAR THRESHOLD bar (round-5
                                  ///< B3, a REAL threshold since round-6):
                                  ///< min over the pass of
                                  ///< (slice p25 + sweep_shelf_offset + the RAW
                                  ///< config spectrum_margin). Same anchor
                                  ///< machinery as line_bar, with the user's
                                  ///< Mar knob standing in for the per-frame
                                  ///< gate; the detector's gate is FLOORED
                                  ///< at that Mar (gate = max(3σ, Mar)), so
                                  ///< this sits at or BELOW line_bar — it is
                                  ///< the bar no frame is ever judged under.
                                  ///< The gap (when drawn) is how much
                                  ///< STRICTER the adaptive gate is than the
                                  ///< floor. Drawn cyan, and only
                                  ///< when it lands on a different ROW — see
                                  ///< gate_raw_line_visible().
    uint8_t  line_gate_raw[2]{};  ///< PER-BAND raw Mar that produced
                                  ///< line_bar_raw — the VALUE the "RNNN" key
                                  ///< reads back (== g_workspace_cfg.
                                  ///< spectrum_margin at observe time).
    uint8_t  line_valid_raw{};    ///< Same bit contract as line_valid, for the
                                  ///< raw-Mar pair. Independent of line_valid:
                                  ///< an unknown admission bar must not hide
                                  ///< the one reference we do know.
    uint8_t  maxw_limit{};        ///< Step-6 MaxW width cap in bins (0 = disabled)
    uint8_t  valley_limit{};      ///< Step-9 flank-max margin must be < this (0 = off)
    uint8_t  flatness_limit{};    ///< Step-10 flatness % must be <= this (0 = off)
    uint8_t  symmetry_limit{};    ///< Step-11 symmetry % must be >= this (0 = off)
    uint8_t  sharpness_limit{};   ///< Step-7 sharpness x100 must be >= this (0 = off)
    uint8_t  ratio_limit{};       ///< Step-8 Rat: margin*10/width must be >= this
                                  ///< (0 = disabled — DEFAULT_SPECTRUM_PEAK_RATIO
                                  ///< is 0, so Rat is inert until the user sets it)
    uint8_t  minw_limit{};        ///< Step-5 MinW in bins. The detector enforces
                                  ///< config_.spectrum_min_width UNCONDITIONALLY,
                                  ///< so pass that value (0 = reject nothing).
};

/** @brief Maximum concurrent gate verdicts we can visualize (top-K CFAR peaks).
 *  8 verdicts × 16 B = 128 B SRAM. Stored as a DroneDisplay member (128 B of
 *  the heap-allocated scanner view) and passed by reference to the renderer
 *  (128 B of stack at most) — never a heap allocation.
 */
constexpr size_t MAX_GATE_VERDICTS = 8;

/** @brief Gate verdicts each sweep window keeps for its pass (top-K by margin).
 *  4 × 16 B = 64 B + a counter per window. At pass end the pair's two windows
 *  are copied into MAX_GATE_VERDICTS (4+4 = 8 in dual mode, at most the 4 the
 *  single enabled window kept otherwise — a window can never store more than
 *  GATE_VERDICTS_PER_WINDOW), so the display array is never overflowed.
 */
constexpr size_t GATE_VERDICTS_PER_WINDOW = 4;

/**
 * @brief Chart columns one verdict's label group occupies (inclusive).
 * @note Chart-relative column indices (0 = leftmost bar column) — the exact
 *       index space render_composite_* marks in its incremental pass, so the
 *       anti-ghost re-mark can use them without re-deriving pixel geometry.
 */
struct GlyphSpan {
    uint16_t first{0};
    uint16_t last{0};
};

/**
 * @brief Label groups the LAST render_gate_activity() call placed.
 *
 * @note ANTI-GHOST CONTRACT (why this exists): a label's vertical anchor is
 *       scanned over its own footprint ± smooth_radius (bars AND the
 *       Savitzky-Golay line), i.e. over columns the glyph does NOT cover. A
 *       data delta in one of those OUTER columns can therefore MOVE the
 *       label while the label's own columns stay unmarked — the incremental
 *       path then repaints only part of the old glyph and the trailing
 *       render_gate_overlay() draws the new one beside the leftovers.
 *       render_composite_partial_band() reads these spans and re-marks every
 *       column of a span whose anchor window already carries a mark, so the
 *       label is always repainted onto cleared pixels.
 * @note Over-recording is safe (a few extra columns redrawn), under-
 *       recording is not — hence the span covers the WHOLE geometric group
 *       even when individual letters were dropped by the collision table.
 * @note SRAM: 8 x 4 B + 1 B = 33 B per band (one per BandRenderCtx).
 *       Stack: 0 B (member). No heap, no FP.
 */
struct GlyphLog {
    GlyphSpan spans[MAX_GATE_VERDICTS]{};
    uint8_t count{0};
};

/** @brief Convert a ShapeGateBit to a single-character label for on-screen display.
 *  @return Pointer to Flash-resident NUL-terminated string (1 char + NUL).
 */
[[nodiscard]] inline const char* gate_step_label(ShapeGateBit bit) noexcept {
    switch (bit) {
        case ShapeGateBit::Step3_Margin:       return "M";
        case ShapeGateBit::Step5_MinWidth:     return "W";
        case ShapeGateBit::Step6_MaxWidth:     return "X";
        case ShapeGateBit::Step7_Sharpness:    return "S";
        case ShapeGateBit::Step8_PeakRatio:    return "R";
        case ShapeGateBit::Step9_Valley:       return "V";
        case ShapeGateBit::Step10_Flatness:    return "F";
        case ShapeGateBit::Step11_Symmetry:    return "Y";
        case ShapeGateBit::Step13_Neighbor:    return "N";
        case ShapeGateBit::Step15_RSSIVar:     return "r";
        case ShapeGateBit::Step14_Mahalanobis: return "G";
        case ShapeGateBit::Step12_Kurtosis:    return "K";
        case ShapeGateBit::Score_Combine:      return "C";  ///< PHASE 3.1
    }
    return "?";
}

/** @brief Color for a gate step: green = passed, red = rejected, grey = not evaluated.
 *  @param passed true if the step passed.
 *  @return RGBA color constant from constants.hpp.
 */
[[nodiscard]] inline uint32_t gate_step_color(bool passed) noexcept {
    return passed ? COLOR_LOW_THREAT : COLOR_CRITICAL_THREAT;
}

/**
 * @brief Evaluate the in-frame shape chain (Steps 3-11) for ONE candidate.
 * @param spectrum  256-bin raw FFT power of ONE slice (read-only).
 * @param bin       Candidate peak bin (0-255).
 * @param f_center  Slice center of the frame `spectrum` came from — the only
 *                  input that turns `bin` into the absolute RF stored in
 *                  verdict.freq (a sweep window spans many 20 MHz slices, so
 *                  bin→Hz is meaningless without the slice it was captured in).
 * @param noise_floor p25 shelf of the usable bins.
 * @param overlay   Gate limits — RAW ScanConfig values, 0 = gate off.
 * @param verdict   Output: pass/fail per step + metrics + absolute frequency.
 * @return false when a step rejected (verdict.reject_reason = the FIRST
 *         rejecting slot), true when the candidate cleared Steps 3-11.
 * @note  FULL CHAIN: every step is evaluated even after one has rejected —
 *        the mirror's job is a complete per-step report for the stacked
 *        on-screen labels (gates_failed_mask), while `reject_reason` alone
 *        keeps the detector's first-fail order. Cost is bounded: at most
 *        GATE_VERDICTS_PER_WINDOW chain runs per slice, each O(fragment).
 * @note  Full semantics, cost budget and the list of deliberate divergences
 *        from scanner.cpp::apply_shape_filters() live with the definition in
 *        gate_activity.cpp — one doc, one author.
 * @note  Wired: DroneScannerUI::evaluate_gate_verdicts() is the producer (it
 *        owns the frame and its slice center), DroneDisplay the consumer.
 *        The producer runs on exactly the frames process_spectrum_sweep() was
 *        charged for, so the overlay can never claim a look the detector did
 *        not take. Ranking top-K BEFORE this call bounds its cost to
 *        GATE_VERDICTS_PER_WINDOW chain runs per slice.
 * @note  Divergence (5): `spectrum` is the RAW slice, while the detector
 *        smooths it first when ScanConfig::spectrum_envelope_enabled is ON.
 *        The width walk can therefore differ on a jagged slope — by ONE bin
 *        at the default envelope radius, and by UP TO
 *        ScanConfig::spectrum_smooth_radius bins (<= 4) when the "Smt:" knob
 *        in Settings widens the window to 2r+1 taps — the same class of
 *        divergence as (1)-(4) below, accepted deliberately (mirroring the
 *        smoothing would need a second 256 B scratch buffer, which is exactly
 *        what the RAM audit removed). PHASE 3.2: the shared 6b extent walk
 *        and 6c wall bridge read this same raw slice, so a divergence-(5)
 *        flip there is the residual of KNOWN DIVERGENCE (3) — for peaks the
 *        detector actually evaluated its ENVELOPE outcome publishes through
 *        the reject list and reddens the overlay one-directionally, leaving
 *        this mirror's raw walk as the prediction for the rest.
 *        FOLLOW-UP if the widened knob ever shows
 *        in the field: a transient (2r+1)-bin local window on the stack
 *        inside evaluate_candidate_gates (~200 B, zero persistent SRAM) would
 *        re-sync the mirror without resurrecting the removed buffers.
 */
[[nodiscard]] bool evaluate_candidate_gates(
    const uint8_t* spectrum,
    size_t bin,
    FreqHz f_center,
    uint8_t noise_floor,
    const GateOverlay& overlay,
    GateVerdict& verdict
) noexcept;

/**
 * @brief Frame shelf: the 25th percentile of the usable bins of ONE slice.
 * @param spectrum 256-bin raw FFT power of ONE slice (read-only, not copied).
 * @return p25 over [FFT_EDGE_SKIP_NARROW..FFT_DC_SPIKE_START) ∪
 *         [FFT_DC_SPIKE_END..FFT_BIN_COUNT-FFT_EDGE_SKIP_NARROW), the same
 *         region the detector's own shelf is taken from.
 * @note Exact order statistic WITHOUT a scratch copy: the values are bytes,
 *       so a binary search over the 0..255 value domain (≤8 iterations ×
 *       228 reads ≈ 1.8 K compares) returns the same answer a quickselect
 *       over a copied buffer would — at zero SRAM cost, which is the whole
 *       point: the removed overlay's 256 B scratch must not come back in a
 *       different guise.
 * @note The caller applies ScanConfig::sweep_shelf_offset (the detector
 *       applies the same offset to its own per-frame shelf).
 * @note Stack: 0 bytes. Flash: ~80 bytes. No heap, no FP, no locks.
 */
[[nodiscard]] uint8_t compute_slice_shelf(const uint8_t* spectrum) noexcept;

/**
 * @brief Render gate-activity verdicts as a compact overlay on the spectrum.
 * @param painter   UI painter.
 * @param verdicts  Array of gate verdicts (from evaluate_candidate_gates).
 * @param count     Number of valid verdicts (0..MAX_GATE_VERDICTS).
 * @param x0,y0     TOP-LEFT of the CHART area — the plotting rectangle
 *                  render_composite_* uses, i.e. already past the band header.
 *                  Passing the band rect instead would offset every glyph by
 *                  the header height.
 * @param w,h       Chart width/height in pixels (h == the bars' chart_height,
 *                  so the height mapping is byte-identical to theirs).
 * @param f_min,f_max Linear frequency bounds of the chart.
 * @param noise_floor Current shelf — markers are shifted by it exactly as the
 *                  bars are, so they share one vertical scale. This is the
 *                  CHART's shelf (p15 of the persist buffer): it derives the
 *                  bars' display floor, NOT the gate line's anchor (see
 *                  line_bar).
 * @param gate_mode Which law produced the drawn gate (key case only: "m"
 *                  adaptive vs. "M" fixed, see GateMode).
 * @param line_bar  This band's pass-MINIMUM ADMISSION BAR (GateOverlay::
 *                  line_bar[band]) — min over the pass of (slice p25 +
 *                  sweep_shelf_offset + that frame's effective Step-3 gate),
 *                  i.e. the LOWEST bar a peak had to clear to be admitted in
 *                  this band. Drawn dashed (2-on/2-off) on the bars' own
 *                  scale, so a green marker can never stand under it: every
 *                  accepted peak is >= its own frame's bar >= line_bar.
 *                  The former anchor — min(shelf) + the gate read at PASS END
 *                  — rose above earlier frames' bars as soon as the noise rose
 *                  mid-pass, which is exactly how below-line detections were
 *                  displayed (round-4 fix).
 * @param line_gate The gate that produced line_bar (GateOverlay::
 *                  line_gate[band]) — the VALUE the numeric key "mNNN"/"MNNN"
 *                  reads back, so the number always belongs to the altitude
 *                  that is drawn. Keyed at the line's left end so the line is
 *                  never an unexplained pink dash and the value is readable
 *                  even when the chart's integer rows cannot resolve a ±5 Mar
 *                  step (15.06 units/row at the 17-px dual height, 5.57 at the
 *                  46-px single height — one encoder click is 0.33/0.90 px).
 *                  0 = never observed → no line and no key.
 * @param line_valid false = this band's admission bar was never measured →
 *                  the gate line and its key are NOT drawn (markers still are):
 *                  an unknown anchor must not be guessed — that guess was the
 *                  defect this parameter removes.
 * @param raw_line_bar This band's RAW-MAR THRESHOLD bar (GateOverlay::
 *                  line_bar_raw[band], round-5 audit B3, a REAL threshold
 *                  since round-6) — min over the pass of (slice p25 +
 *                  sweep_shelf_offset + the RAW config spectrum_margin).
 *                  The detector's gate is floored at this Mar, so nothing
 *                  is admitted below it. Drawn CYAN (COLOR_GATE_RAW),
 *                  dashed 1-on/3-off so it stays tellable from the magenta
 *                  2-on/2-off line, and ONLY when gate_raw_line_visible()
 *                  says it lands on a different row — on a clean spectrum
 *                  (Mar 10 vs gate = max(3σ, 10) = 10) the two coincide,
 *                  and two coincident lines are worse than one honest one.
 * @param raw_line_gate The raw Mar that produced raw_line_bar — the VALUE the
 *                  "RNNN" key reads back. 'R' never collides with the mode
 *                  letters 'm'/'M' of the real key.
 * @param raw_line_valid false = this band's raw-Mar bar was never measured →
 *                  no cyan line and no "R" key. Independent of line_valid.
 * @note Altitude and marker heights share ONE mapping (gate_line_math.hpp:
 *                  gate_line_rows/gate_marker_rows): rounded to nearest,
 *                  pinned to >= 2 rows so a sub-pixel gate can never land ON
 *                  the grey floor row, and identical for both so the row
 *                  comparison the invariant rests on is exact.
 * @param glyph_log  Optional OUT: the chart columns each verdict's label
 *                  group occupies (see GlyphLog for the anti-ghost
 *                  contract). Cleared on entry; nullptr = caller does not
 *                  track labels.
 * @note Stack: ~110 bytes (8 x 6 B LabelGeom + 8 B placement bits + ~40 B
 *       of scalars) plus ~50 bytes in the anchor helper plus 4 B for the
 *       numeric key buffer ~= 160 bytes. Flash: ~1200 bytes. No heap, no FP.
 * @note Called through DroneDisplay::render_gate_overlay(), which
 *       render_composite_full_band() / render_composite_partial_band() invoke
 *       after the bars — the chart geometry (chart_start_x/y, chart_w/h,
 *       band freq range, band shelf) comes straight from the renderer, so the
 *       markers share the bars' column mapping and vertical scale exactly.
 *       Every invocation repaints the whole marker set, so a column redrawn by
 *       the incremental path gets its marker restored in the same call.
 * @note `count` may be 0 (limits-only call): all the reference lines are
 *       still drawn, only the marker loop is skipped.
 * @param composite      The band's OWN bar series (the exact buffer the band
 *                       renderer drew its columns from), or nullptr to anchor
 *                       labels on the marker top alone.
 * @param composite_size Number of valid columns in `composite`.
 * @param smooth_radius  Radius of the white smoothing line. That line is the
 *                       (2r+1)-column Savitzky-Golay fit of the same bars,
 *                       clamped to each bar and lifted SMOOTH_LINE_LIFT_PX
 *                       above it (savitzky_golay.hpp) — so it can stand ABOVE
 *                       every bar top (the fit overshoots a rising slope) and
 *                       a label anchored on the bars alone would land on it.
 *                       The anchor scan therefore widens by ±radius + 1
 *                       column and re-evaluates the fit itself.
 * @note LABEL CONTRACT — the three user-visible rules:
 *       (1) EVERY failed step of a placeable verdict gets its single-char
 *           label, not just the first-fail one: the chain is evaluated in
 *           full (evaluate_candidate_gates), so gates_failed_mask carries
 *           every rejection and the letters are laid out in chain order
 *           (slot ascending). The FIRST-fail letter stays closest to the
 *           peak, exactly where the old single letter sat.
 *       (2) Placement is BOTTOM-UP when the group fits: letter j sits 8 px
 *           above letter j-1, one row of air above the peak, clamped into
 *           the chart. When the chart is too short for the whole group —
 *           dual-sweep mode is only 17 px tall (SPECTRUM_H 58 / 2 −
 *           WF_HEADER_H 10 − 2), room for ONE letter — the group falls back
 *           to a single horizontal run above the peak, left to right in
 *           chain order, shifted left only when it would pass the right
 *           edge. A group of one is byte-identical to the old single letter.
 *       (3) A letter that would overprint an already-placed letter is
 *           DROPPED (letters are placed bottom-first, so a primary first-fail
 *           letter is never sacrificed to a secondary one), and no letter is
 *           ever drawn past an edge. Each letter keeps the old anchor rule:
 *           one row above the topmost pixel of everything it covers — the
 *           marker, the bars under its footprint and the white smoothing
 *           line over that footprint ± radius (that line is a fit clamped to
 *           the bars AND lifted above them, so it is measured column by
 *           column, never assumed to sit at bar height).
 *           The former `bar_y >= y0 + 8` guard silently discarded labels
 *           whose marker top came within 8 px of the chart top, which is why
 *           only the low-margin "W" (Min Width) rejections stayed visible.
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
) noexcept;

} // namespace drone_analyzer

#endif // GATE_ACTIVITY_HPP
