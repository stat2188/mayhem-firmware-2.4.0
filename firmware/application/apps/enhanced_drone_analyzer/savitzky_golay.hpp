#ifndef SAVITZKY_GOLAY_HPP
#define SAVITZKY_GOLAY_HPP

#include <cstdint>

#include "constants.hpp"

namespace drone_analyzer {

// ============================================================================
// Savitzky-Golay fit for the white "Smt:" helper line on the sweep chart
// ============================================================================
// WHY A FIT AND NOT THE OLD max-of-neighbours HOLD:
//   The old smoothed_column() returned max p[i-r .. i+r]. A max-hold can only
//   ever RAISE a column, so from radius 2 up its trace is a staircase of flat
//   plateaus joined by vertical steps — "angular and rectangular" — and it
//   slides every edge r columns toward the reader (the window's maximum
//   arrives before the signal does). A least-squares polynomial fit through
//   the SAME 2r+1 window follows slopes and rounds corners instead: that is
//   the Savitzky-Golay filter, and it is the shape an eye reads as "smoothed".
//
// WHY THE DETECTOR DOES NOT SHARE IT (spectrum_envelope.hpp):
//   The shape chain needs dst[i] >= src[i] (monotone-raising) so a weak peak
//   can never be pushed UNDER the Step-3 margin gate; a fit lowers peaks —
//   correct for a trace, unacceptable for a detection threshold. One "Smt:"
//   knob, two operators, each keeping its own invariant; the pairing is
//   documented at DroneDisplay::set_smooth_radius.
//
// INTEGER-ONLY (no FP, no heap, no allocation, no std:: containers):
//   The coefficients are the exact rational SG solution reduced to integer
//   taps over one common divisor (`norm`); the taps sum to `norm`, so a flat
//   window reproduces the flat value exactly. Cost is (2r+1) multiply-
//   accumulates plus one division per column (r <= 4 => 9 taps, |acc| <=
//   315 * 255 = 80,325 => comfortably inside int32).
// ============================================================================

/** @brief One SG smoothing kernel: integer taps over a common divisor. */
struct SavitzkyGolayKernel {
    int16_t coeff[9];  // left -> right across the (2r+1)-tap window; unused = 0
    uint16_t norm;     // divisor; coeff[] sums to norm exactly
};

/** @brief Largest radius this table carries a row for (the "Smt:" knob is 1..4). */
constexpr uint8_t SAVITZKY_GOLAY_MAX_RADIUS = 4;

static_assert(SPECTRUM_SMOOTH_RADIUS_MAX <= SAVITZKY_GOLAY_MAX_RADIUS,
    "Smt: raised its maximum — add a Savitzky-Golay kernel row in savitzky_golay.hpp");

/**
 * @brief Kernel rows, exact rational SG coefficients over a common divisor.
 *
 * Derived from the normal equations of a degree-p least-squares fit evaluated
 * at the window centre (integer Gaussian elimination, then one common
 * denominator), NOT transcribed from a table:
 *   r=1 (3 taps) uses p=1 because the degree-2 fit through 3 points
 *       interpolates them exactly — its centre coefficients are [0,1,0],
 *       i.e. NO smoothing at all, which is why the smallest window fits a
 *       straight line (= the classic 3-tap mean) instead;
 *   r=2,3,4 use p=2 (the degree-3 rows come out identical on a symmetric
 *       window — the odd term vanishes at the centre — so p=2 is the whole
 *       story and one table covers every radius);
 *   r=0 is the identity: "Env" OFF renders the raw vertex line.
 *
 * @note `inline` => ONE copy in Flash across all translation units.
 */
inline constexpr SavitzkyGolayKernel SAVITZKY_GOLAY_KERNELS[SAVITZKY_GOLAY_MAX_RADIUS + 1] = {
    /* r=0 */ {{1, 0, 0, 0, 0, 0, 0, 0, 0}, 1},
    /* r=1 */ {{1, 1, 1, 0, 0, 0, 0, 0, 0}, 3},
    /* r=2 */ {{-3, 12, 17, 12, -3, 0, 0, 0, 0}, 35},
    /* r=3 */ {{-2, 3, 6, 7, 6, 3, -2, 0, 0}, 21},
    /* r=4 */ {{-21, 14, 39, 54, 59, 54, 39, 14, -21}, 231},
};

/**
 * @brief Savitzky-Golay smoothed POWER for the white line at column i.
 *
 * Pipeline — deliberately in ONE place, because three call sites must agree
 * byte-for-byte (both chart renderers AND the gate-label anchor, which has to
 * clear whatever the renderers drew):
 *   1. FLOOR: every window sample gets the bars' own noise-floor subtraction
 *      FIRST (raw - shelf, clamped at 0), i.e. the fit runs on exactly the
 *      series the bars are drawn from. Fitting RAW instead would be a
 *      different trace (floor is monotone but NOT linear, so fit-then-floor
 *      != floor-then-fit) — and, worse, it would break the incremental
 *      renderer: line_power must be a pure function of band.shadow[], the
 *      1-byte-per-column history that renderer compares to decide what to
 *      repaint. Below the shelf floor() is many-to-one (every raw value maps
 *      to 0), so a RAW fit could move the trace while the shadow stayed
 *      equal — a missed delta, i.e. stale line pixels until the next full
 *      repaint. Fitting the floored series makes the shadow delta test
 *      EXACT: same window values => same fit, any window change => a shadow
 *      delta at that column => the [j-r, j+r+1] mark sweep covers it.
 *   2. FIT: the (2r+1)-tap kernel over that floored window. Columns outside
 *      the chart replicate the outermost sample (weights still sum to
 *      `norm`, so a flat window stays flat at the edges), then the integer
 *      result is clamped to [0,255] — negative weights on a replicated edge
 *      can push it below 0 or above 255, and both are artefacts of integer
 *      arithmetic, not signal.
 *   3. CLAMP: never below this column's own bar power. That keeps the line an
 *      ENVELOPE over the TRUE-scale bars: line_power >= bar_power means
 *      smoothed_line_y() puts it SMOOTH_LINE_LIFT_PX above the TRUE bin, and
 *      the gate-label anchor's "clear the line too" contract survives (the
 *      anchor re-evaluates THIS function byte-for-byte). The clamp binds
 *      exactly where the raw column beats the fit — local maxima and jitter
 *      tops — so peaks stay peaks and only valleys and slopes get smoothed.
 *      NOTE (visual raw raise, RAW_VISUAL_HEADROOM): the DRAWN bars use the
 *      display floor (shelf − headroom), so a sub-shelf column can now
 *      render while the line — gated on the TRUE line_power — stays inactive
 *      there: line_active is NO LONGER a superset of bar-active. Deliberate:
 *      the line is the source of truth and did not move with the raise; the
 *      delta test stays EXACT because (vis, noise_floor) still determines
 *      this function's whole floored window.
 *
 * @param data         RAW composite (pre-floor), read-only, never null here.
 * @param n            Column count the renderer drew (bar_count); every read
 *                     is clamped to [0, n) so the edge window matches the
 *                     chart's own column space.
 * @param i            Column to evaluate; i < n.
 * @param radius       Window radius in COLUMNS, 0..SAVITZKY_GOLAY_MAX_RADIUS
 *                     (0 = identity = the raw vertex line).
 * @param noise_floor  Shelf the bars were floor-subtracted with.
 * @param bar_power    This column's own floor-subtracted bar power.
 * @return Floor-subtracted, bar-clamped line power (>= bar_power).
 * @note Stack: ~24 bytes (acc + loop locals). Flash: ~150 B, inlined x3.
 *       No heap, no FP, no std:: containers — app-header CI rules hold.
 */
inline uint8_t smoothed_line_power(
    const uint8_t* data,
    uint16_t n,
    uint16_t i,
    uint8_t radius,
    uint8_t noise_floor,
    uint8_t bar_power
) noexcept {
    if (data == nullptr || n == 0 || i >= n) return bar_power;

    const uint8_t r = (radius > SAVITZKY_GOLAY_MAX_RADIUS) ? SAVITZKY_GOLAY_MAX_RADIUS : radius;
    const SavitzkyGolayKernel& kernel = SAVITZKY_GOLAY_KERNELS[r];
    const uint16_t taps = static_cast<uint16_t>(2u * static_cast<uint16_t>(r) + 1u);

    int32_t acc = 0;
    for (uint16_t t = 0; t < taps; ++t) {
        // Tap t sits at i + (t - r); clamp the index (replicated edge) so the
        // window keeps all 2r+1 taps and therefore its exact weight sum.
        int32_t j = static_cast<int32_t>(i) + static_cast<int32_t>(t) - static_cast<int32_t>(r);
        if (j < 0) {
            j = 0;
        } else if (j >= static_cast<int32_t>(n)) {
            j = static_cast<int32_t>(n) - 1;
        }
        const uint8_t raw = data[static_cast<uint16_t>(j)];
        const uint8_t sample = (raw > noise_floor)
            ? static_cast<uint8_t>(raw - noise_floor)
            : uint8_t{0};
        acc += static_cast<int32_t>(kernel.coeff[t]) * static_cast<int32_t>(sample);
    }

    int32_t fit = acc / static_cast<int32_t>(kernel.norm);
    if (fit < 0) fit = 0;
    if (fit > 255) fit = 255;

    uint8_t line_power = static_cast<uint8_t>(fit);
    if (line_power < bar_power) line_power = bar_power;
    return line_power;
}

/**
 * @brief Drawn Y of the white line for `line_power`: the bars' own height
 *        mapping ((power * chart_height) >> 8, floored at 1 px), then raised
 *        SMOOTH_LINE_LIFT_PX above the bin and clamped into the chart.
 *
 * THE single place the line's Y is computed — render_composite_full_band(),
 * the incremental path and the gate-label anchor in gate_activity.cpp all
 * call it, so the anchor can never drift from what is actually drawn. The
 * lift exists because a 1-px vertex sitting ON the bar top it traces is
 * indistinguishable from the bar: 3 px of air is what makes the trace
 * readable over the columns it passes (2 px also reads fine — one constant).
 *
 * @param chart_top     First row of the chart (chart_start_y / y0).
 * @param chart_height  Chart height in px (chart_height / h).
 * @param line_power    Value from smoothed_line_power().
 * @return Y in [chart_top, chart_top + chart_height - 1].
 * @note Top clamp is live, not decorative: a full-scale line maps to
 *       chart_height - 1, and minus the lift that lands ABOVE chart_top —
 *       it pins to the top row instead of wrapping through unsigned math.
 * @note Stack: ~8 bytes. Flash: ~60 B. No heap, no FP.
 */
inline uint16_t smoothed_line_y(uint16_t chart_top, uint16_t chart_height, uint8_t line_power) noexcept {
    uint16_t line_h = static_cast<uint16_t>(
        (static_cast<uint32_t>(line_power) * static_cast<uint32_t>(chart_height)) >> 8);
    if (line_h == 0) line_h = 1;

    int32_t y = static_cast<int32_t>(chart_top) + static_cast<int32_t>(chart_height)
        - static_cast<int32_t>(line_h) - static_cast<int32_t>(SMOOTH_LINE_LIFT_PX);
    if (y < static_cast<int32_t>(chart_top)) y = static_cast<int32_t>(chart_top);
    return static_cast<uint16_t>(y);
}

} // namespace drone_analyzer

#endif // SAVITZKY_GOLAY_HPP
