#ifndef SPECTRUM_ENVELOPE_HPP
#define SPECTRUM_ENVELOPE_HPP

#include <cstdint>
#include <cstddef>

namespace drone_analyzer {

/**
 * @brief Radius-N upper envelope (max-of-neighbours) over one contiguous run
 *        of FFT bins — the generalised "VBAT/VBW"-style spatial smoother for
 *        the shape detector.
 *
 * WHY THIS FILTER AND NOT MEAN/MEDIAN/EMA (filters-lie analysis):
 * Every smoother fabricates values that were never measured, so the question
 * is not "does it lie" (all do) but "does it lie in a DIRECTION that cannot
 * destroy a real detection". Mean/boxcar LOWERS the peak (a weak narrowband
 * target — ELRS/burst — falls under the Step-3 gate: sensitivity loss).
 * Median-3 DELETES a lone single-bin peak (median[n,P,n] == n: the very class
 * of transient bursts this detector exists for). EMA SHIFTS the peak ~0.5 bin
 * (~39 kHz frequency error). This envelope ONLY RAISES valleys: by construction
 * dst[i] >= src[i], so a peak's amplitude and the Step-3 margin can never
 * shrink, and a crest's frequency bin never moves. Its single lie — filling a
 * one-bin notch on a jagged slope — is exactly the lie that stops the raw
 * staircase from spawning phantom crests and truncated Step-4 edges.
 *
 * SCOPE — DETECTOR ONLY. The sweep chart's white helper line deliberately
 * does NOT run this operator: a max-hold can only raise a column, so from
 * radius 2 up its trace renders as flat rectangular steps joined by vertical
 * edges. The line runs a Savitzky-Golay fit over the SAME window instead —
 * see savitzky_golay.hpp. One "Smt:" knob, two operators, each keeping the
 * invariant its own consumer needs (this one's monotone-raising above, the
 * line's "never sinks below a bin" in smoothed_line_power()); the pairing is
 * documented at DroneDisplay::set_smooth_radius.
 *
 * INVARIANTS (relied on by the scanner; N = radius, window = 2N+1):
 *  - MONOTONE-RAISING: dst[i] >= src[i] for every i. A margin gate measured on
 *    the envelope is always >= the same gate on raw => no peak can be lost.
 *  - NOTCH-ONLY: a valley of width >= 2N+1 bins keeps its floor (dst uses only
 *    the (2N+1)-tap window; narrower valleys ARE filled — [H,L,L,H] ->
 *    [H,H,H,H] at N=1), so two genuinely separate emitters >= 2N+1 bins
 *    (~78 kHz each at 78.125 kHz/bin) apart are never merged. Sub-(2N+1)-bin
 *    nulls are the documented smoothing cost (default Valley=0 makes this a
 *    no-op at shipped settings; N=1 = the classic 3-tap behaviour exactly).
 *  - SEGMENT-LOCAL: the caller invokes this once per sideband; it never reads
 *    across the DC-spike gap or the window edge, so bin indices, the DC
 *    boundary and all frequency mappings stay valid.
 *
 * @param src Raw power bins (0..255 dB-compressed units). Read-only.
 * @param dst Output envelope. MUST NOT alias src. Same length as src.
 * @param lo  First index of the contiguous run (inclusive).
 * @param hi  Last  index of the contiguous run (inclusive), lo <= hi.
 * @param radius Neighbourhood each side (0 = raw copy of the run; 1 = the
 *        classic 3-tap window, byte-identical to the original
 *        compute_envelope_max3 — see the wrapper below).
 * @note Edge policy: the window is CLAMPED to [lo,hi] — for radius 1 this is
 *       byte-identical to the original edge replication (lo: max(lo,lo+1),
 *       hi: max(hi-1,hi)); no out-of-range read for ANY radius.
 * @note Cost: (2N+1) compares/bin; N<=4 ⇒ <= 9 × 236 ≈ 2.1 K compares/frame.
 * @note Stack: ~16 bytes (3 registers). SRAM: caller-owned dst. Flash: ~120 B.
 *       No float, no allocation, single pass, O((hi-lo+1)·(2N+1)).
 */
inline void compute_envelope_max_n(
    const uint8_t* src,
    uint8_t* dst,
    size_t lo,
    size_t hi,
    size_t radius
) noexcept {
    if (src == nullptr || dst == nullptr || lo > hi) return;

    for (size_t i = lo; i <= hi; ++i) {
        // Clamp FIRST: i > lo+radius guarantees i >= radius (no size_t
        // underflow in i - radius) and i - radius > lo (true max over the
        // window, not a clamped edge replicate). Single-bin run degenerates
        // to wlo == whi == i => dst[i] = src[i], as required.
        const size_t wlo = (i > lo + radius) ? (i - radius) : lo;
        const size_t whi = (i + radius < hi) ? (i + radius) : hi;
        uint8_t m = src[wlo];
        for (size_t j = wlo + 1; j <= whi; ++j) {
            if (src[j] > m) m = src[j];
        }
        dst[i] = m;
    }
}

/**
 * @brief Classic 3-tap envelope (radius 1) — kept as the narrow spelling so
 *        existing call sites and the default-config A/B read unchanged.
 * @note Byte-identical to the pre-generalisation implementation: at radius 1
 *       the clamped window is exactly {i-1, i, i+1} in the interior and the
 *       single valid neighbour at each edge (edge replication).
 * @note Stack: ~16 bytes (inlined into compute_envelope_max_n). Flash: 0 B
 *       extra once inlined (same code path as radius 1).
 */
inline void compute_envelope_max3(
    const uint8_t* src,
    uint8_t* dst,
    size_t lo,
    size_t hi
) noexcept {
    compute_envelope_max_n(src, dst, lo, hi, 1);
}

/**
 * @brief Fill the envelope for a full 256-bin FFT frame, processing the two
 *        sidebands as INDEPENDENT runs so the DC-spike gap (bins
 *        [FFT_DC_SPIKE_START, FFT_DC_SPIKE_END)) is never bridged.
 *
 * This is the scanner-facing convenience wrapper: it encodes the DC-gap
 * policy in ONE place so neither process_spectrum_message nor
 * process_spectrum_sweep can accidentally smooth across the ADC-offset hole.
 *
 * @param src Raw 256-bin spectrum (read-only).
 * @param dst Output 256-bin envelope. MUST NOT alias src.
 * @param edge_skip Lowest/highest usable bin index (FFT_EDGE_SKIP for DB,
 *        FFT_EDGE_SKIP_NARROW for sweep). Bins outside [edge_skip,
 *        256-edge_skip) are left untouched (they carry no signal).
 * @param dc_start First DC-spike bin (inclusive).
 * @param dc_end   First bin after the DC spike (exclusive).
 * @param radius   Neighbourhood in BINS (validated by ScanConfig to
 *        SPECTRUM_SMOOTH_RADIUS_MIN..MAX). 0 is coerced to 1 — "no smoothing"
 *        is expressed by NOT calling this function
 *        (spectrum_envelope_enabled == false), never by a zero radius.
 * @note Stack: ~16 bytes. Flash: ~40 B on top of compute_envelope_max_n.
 */
inline void compute_envelope_frame(
    const uint8_t* src,
    uint8_t* dst,
    size_t edge_skip,
    size_t dc_start,
    size_t dc_end,
    size_t radius
) noexcept {
    if (src == nullptr || dst == nullptr) return;
    if (edge_skip >= dc_start || dc_end >= (256 - edge_skip)) return;

    const size_t r = (radius > 0) ? radius : 1;
    // Lower sideband [edge_skip, dc_start-1].
    compute_envelope_max_n(src, dst, edge_skip, dc_start - 1, r);
    // Upper sideband [dc_end, 255-edge_skip].
    compute_envelope_max_n(src, dst, dc_end, 255 - edge_skip, r);
}

} // namespace drone_analyzer

#endif // SPECTRUM_ENVELOPE_HPP
