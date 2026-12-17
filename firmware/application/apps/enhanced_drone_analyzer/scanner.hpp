#ifndef SCANNER_HPP
#define SCANNER_HPP

#include <cstdint>
#include <cstddef>
#include <array>
#include "ch.h"
#include "drone_types.hpp"
#include "locking.hpp"
#include "constants.hpp"
#include "database.hpp"
#include "hardware_controller.hpp"
#include "audio_alerts.hpp"
#include "rssi_detector.hpp"
#include "median_filter.hpp"
#include "message.hpp"
#include "mahalanobis_gate.hpp"
#include "waterfall_history.hpp"
#include "spectral_kurtosis.hpp"
#include "adaptive_threshold.hpp"
#include "spectrum_envelope.hpp"

namespace drone_analyzer {

/**
 * @brief Scan configuration
 * @note ScannerState is defined in drone_types.hpp
 * @note Size: ~367 bytes (14×FreqHz=112B + sweep_det_win_*_mhz[4][5]×2×4B=160B + bools/uint8_t=~95B)
 * @note Passed by const reference (const ScanConfig&) to avoid copy overhead
 * @note Consider partitioning if future extensions increase size significantly
 */
struct ScanConfig {
    ScanningMode mode;
    FreqHz start_frequency;
    FreqHz end_frequency;
    uint32_t scan_interval_ms;
    int32_t rssi_threshold_dbm;
    int32_t threat_low_dbm{DEFAULT_THREAT_LOW_DBM};
    int32_t threat_medium_dbm{DEFAULT_THREAT_MEDIUM_DBM};
    int32_t threat_high_dbm{RSSI_HIGH_THREAT_THRESHOLD_DBM};
    int32_t threat_critical_dbm{RSSI_CRITICAL_THREAT_THRESHOLD_DBM};
    uint32_t stale_timeout_ms;

    // Sweep range (Hz) — window 1
    FreqHz sweep_start_freq;
    FreqHz sweep_end_freq;
    FreqHz sweep_step_freq;

    // Sweep range (Hz) — window 2 (2.4 GHz: drone control, Wi-Fi drones)
    // NOTE: disabled by default to match SettingsStruct defaults; the scanner
    //       ctor comment "all sweep windows disabled" documents this intent.
    // NOTE: sweep*_step_freq are persisted for round-trip only — the effective
    //       pitch is auto-derived gapless in SweepWindow::init() (any other
    //       pitch recreates blind notches). Defaults aligned to the real pitch
    //       so the SWP editor shows an honest value.
    FreqHz sweep2_start_freq{SWEEP2_DEFAULT_START_HZ};
    FreqHz sweep2_end_freq{SWEEP2_DEFAULT_END_HZ};
    FreqHz sweep2_step_freq{SWEEP_GAPLESS_STEP_MAX_HZ};
    bool sweep2_enabled{false};

    // Sweep range (Hz) — window 3 (1.2 GHz: long-range FPV)
    // NOTE: disabled by default to match SettingsStruct defaults.
    FreqHz sweep3_start_freq{SWEEP3_DEFAULT_START_HZ};
    FreqHz sweep3_end_freq{SWEEP3_DEFAULT_END_HZ};
    FreqHz sweep3_step_freq{SWEEP_GAPLESS_STEP_MAX_HZ};
    bool sweep3_enabled{false};

    // Sweep range (Hz) — window 4 (433 MHz + 868/915 MHz: control/telemetry)
    // NOTE: disabled by default to match SettingsStruct defaults.
    FreqHz sweep4_start_freq{SWEEP4_DEFAULT_START_HZ};
    FreqHz sweep4_end_freq{SWEEP4_DEFAULT_END_HZ};
    FreqHz sweep4_step_freq{SWEEP_GAPLESS_STEP_MAX_HZ};
    bool sweep4_enabled{false};

    // User shelf offset (units, -9..+9) — single source of truth shared by the
    // DISPLAY shelf (DroneDisplay composite-floor subtraction) and the
    // DETECTOR shelf (process_spectrum_sweep p25 noise + width anchor). See
    // constants.hpp SWEEP_SHELF_OFFSET_* for the full display/detector
    // coupling contract. Persisted via settings_manager (sweep_shelf_offset).
    int8_t sweep_shelf_offset{SWEEP_SHELF_OFFSET_DEFAULT};

    // Advanced detection features (ON by default — matches constructor)
    bool dwell_enabled{true};           // Stay on frequency when signal detected
    bool confirm_count_enabled{true};   // Require multiple confirmations before creating drone
    bool noise_blacklist_enabled{true}; // Skip frequencies with persistent noise
    bool spectrum_detection_enabled{true}; // Detect drone signals by spectrum shape (U/V peaks)
    bool median_enabled{true};               // Median filter for RSSI spike rejection (ON by default)
    // SPATIAL ENVELOPE (3-tap max-of-neighbours) for the SHAPE pipeline.
    // When ON (default): a monotone-RAISING envelope (dst[i] >= src[i], see
    //   spectrum_envelope.hpp) is computed once per frame and fed to the crest
    //   test and the shape chain's width-walk / emission-extent / valley /
    //   flatness / symmetry / kurtosis. It fills ONE-bin notches on jagged
    //   slopes (the "staircase" that spawns phantom crests and truncated peak
    //   edges) but can never lower a peak, shrink the Step-3 margin, or move a
    //   crest bin — so RSSI / frequency / waterfall stay on RAW.
    // When OFF: crest collection + apply_shape_filters read the RAW bins
    //   byte-for-byte — the legacy path. Field kill switch: uncheck to A/B.
    bool spectrum_envelope_enabled{true};    // Default ON — spatial smoothing
    // SPATIAL ENVELOPE RADIUS: window = 2·r+1 FFT BINS each side (r=1 → the
    //   classic 3-tap, byte-identical to the legacy compute_envelope_max3).
    //   Validated to [SPECTRUM_SMOOTH_RADIUS_MIN, SPECTRUM_SMOOTH_RADIUS_MAX]
    //   by DroneScanner::set_config(). The SAME number drives the sweep
    //   chart's white smoothing line in CHART-COLUMN units, with a
    //   Savitzky-Golay fit instead of this max-hold — both divergences
    //   (granularity AND operator) are documented at
    //   DroneDisplay::set_smooth_radius.
    uint8_t spectrum_smooth_radius{DEFAULT_SPECTRUM_SMOOTH_RADIUS};
    uint8_t spectrum_margin{DEFAULT_SPECTRUM_MARGIN};            // Peak margin above noise (5 ≈ 1 dB; CFAR + post-filters do FP rejection)
    uint8_t spectrum_min_width{DEFAULT_SPECTRUM_MIN_WIDTH};      // Min signal width in bins (rejects narrow noise spikes)
    uint8_t spectrum_max_width{DEFAULT_SPECTRUM_MAX_WIDTH};            // Max signal width (reject flat U/I shapes)
    uint8_t spectrum_peak_sharpness{DEFAULT_SPECTRUM_PEAK_SHARPNESS};  // Min sharpness ratio (rejects noise spikes)
    uint8_t spectrum_peak_ratio{DEFAULT_SPECTRUM_PEAK_RATIO};          // Peak-to-width ratio (inverted-V filter)
    uint8_t spectrum_valley_depth{DEFAULT_SPECTRUM_VALLEY_DEPTH};      // Valley depth threshold (V-shape flanks)
    uint8_t spectrum_flatness{DEFAULT_SPECTRUM_FLATNESS};              // Peak-to-average ratio (reject flat-top WiFi/FM)
    uint8_t spectrum_symmetry{DEFAULT_SPECTRUM_SYMMETRY};              // Left/right width symmetry % (reject asymmetric noise)

    // Mahalanobis Gate Filter
    bool mahalanobis_enabled{true};                                     // Default ON
    uint8_t mahalanobis_threshold_x10{DEFAULT_MAHALOBIS_THRESHOLD_X10};  // Mahalanobis threshold ×10

    // New anti-false-positive features
    int32_t neighbor_margin_db{DEFAULT_NEIGHBOR_MARGIN_DB};  // 0=disabled, 2=FPV default
    bool rssi_variance_enabled{true};                        // Default ON (analog FM RSSI stability)
    uint8_t confirm_count{DEFAULT_CONFIRM_COUNT};             // Configurable confirm count
    uint8_t miss_tolerance{DEFAULT_MISS_TOLERANCE};           // Consecutive misses before breaking lock (independent of confirm_count)

    // CFAR detection (Constant False Alarm Rate)
    CFARMode cfar_mode{DEFAULT_CFAR_MODE};                    // CFAR mode (OFF/CA/GO/SO/HYBRID/OS/VI)
    uint8_t cfar_ref_cells{DEFAULT_CFAR_REF_CELLS};          // Reference cells (8-64)
    uint8_t cfar_guard_cells{DEFAULT_CFAR_GUARD_CELLS};      // Guard cells (0-8)
    uint8_t cfar_threshold_x10{DEFAULT_CFAR_THRESHOLD_X10};  // Threshold ×10 (10-100 = 1.0-10.0)
    uint8_t cfar_hybrid_alpha{DEFAULT_CFAR_HYBRID_ALPHA};    // CA weight (0-100)
    uint8_t cfar_hybrid_beta{DEFAULT_CFAR_HYBRID_BETA};      // GO weight (0-100)
    uint8_t cfar_hybrid_gamma{DEFAULT_CFAR_HYBRID_GAMMA};    // SO weight (0-100)
    uint8_t os_cfar_k_percent{DEFAULT_OS_CFAR_K_PERCENT};    // OS-CFAR k-th order (50-90%)
    uint8_t vi_cfar_threshold_x10{DEFAULT_VI_CFAR_THRESHOLD_X10};  // VI-CFAR threshold ×10 (5-50)

    // Sweep detection windows — per window x 5 inclusive ranges, stored as a
    // MHz MIRROR (uint32), NOT FreqHz: a 20-slot FreqRangeHz array is 320 B
    // and breaks the 512 B static_assert below (regression caught by CI).
    // Slot ACTIVE iff start>0 && end>0 && start<=end (checked after MHz→Hz
    // expansion in the gate). A sweep window with NO active slot detects over
    // its ENTIRE range; otherwise detections are accepted ONLY inside the
    // active ranges. The sweep spectrum is ALWAYS drawn fully (no masking).
    uint32_t sweep_det_win_start_mhz[MAX_SWEEP_WINDOWS][DETECTION_WINDOWS_PER_WINDOW]{};
    uint32_t sweep_det_win_end_mhz[MAX_SWEEP_WINDOWS][DETECTION_WINDOWS_PER_WINDOW]{};
    // Detection-range LABELS — per-slot index into RANGE_NAMES (range_names.hpp);
    // 0 = no label ("Unknown" displayed). Edited in the SWP tab (lower-half
    // Range/Name editor), resolved at detection time by
    // DroneScanner::resolve_det_win_label_internal().
    // SRAM: +20 B — sizeof ~387 B, headroom inside the 512 B static_assert.
    uint8_t sweep_det_win_name_idx[MAX_SWEEP_WINDOWS][DETECTION_WINDOWS_PER_WINDOW]{};
    uint8_t rssi_decrease_cycles{5};  // Normal mode: seconds of RSSI decrease before threat decay. Sweep mode: missed full-pass budget (CYC; HIGH/CRIT 2xCYC)
    uint8_t freq_match_radius_mhz{DEFAULT_FREQ_MATCH_RADIUS_MHZ};  // 0-100, drone detection merge radius (0=disabled)

    // Spectral Kurtosis (higher-order statistics)
    bool kurtosis_enabled{false};        // Default OFF (opt-in — new feature, untested in field)
    int16_t kurtosis_min_x10{20};        // Minimum kurtosis × 10 (2.0) to accept signal

    // Adaptive CFAR threshold
    bool adaptive_cfar_enabled{false};   // Default OFF — auto-tunes threshold to maintain ≤5% FAR

    // Waterfall history (multi-frame analysis)
    bool waterfall_enabled{true};        // Default ON — reserved gate; currently
                                         // NOT read anywhere (TBD/Doppler run
                                         // unconditionally). Not persisted.
    // Sensitive ("Sens") mode — ADAPTIVE shape: the chain keeps RUNNING,
    // its thresholds self-tune to the observed SNR (constants.hpp
    // SHAPE_ADAPT_* contract). When ON (default):
    //   - the Step-3 gate becomes noise-adaptive: clamp(3σ_IQR, 8,
    //     spectrum_margin) — opens in clean noise, capped by the raw user
    //     value so Sens is never STRICTER than asked (±5..10 on "Mar"
    //     cannot cliff-kill a marginal target; A-5: the old Mar−2 cap
    //     collapsed the clamp to [8, 8] at the default Mar 10);
    //   - Steps 5-12 are NEVER skipped — each threshold eases with the
    //     weight w (peak distance above the gate, quadratic w² easing):
    //     marginal peaks are judged gently, strong peaks (gate + 4 dB) by
    //     the full user thresholds. Sharp/Valley/Flat/Sym/Kurt therefore
    //     still protect against WiFi in Sens mode — just proportionally.
    // When OFF: w = 100 forces every eased formula to the exact
    // user value — the legacy strict chain, byte-identical.
    bool sensitive_mode{true};           // Default ON — adaptive shape

    // Minimum SHARE (%) of the ARMED shape-similarity steps that must agree
    // for a candidate to pass while sensitive_mode is ON ("Shape score" in
    // the settings UI). 50 = majority-or-tie (never stricter than the legacy
    // ladder); 100 = legacy AND verdict; default 100 = strict AND (the
    // middle ground 75 = 4-of-5 stays a settings-UI opt-in).
    // Ignored when OFF.
    uint8_t shape_sim_threshold_pct{DEFAULT_SHAPE_SIM_THRESHOLD_PCT};

    // Very-strong signal shape-filter bypass (opt-in, default OFF)
    // When ON: peak_margin > 80 (~16 dB) narrows the width measurement
    //          (margin/2 threshold) and skips valley/symmetry/kurtosis;
    //          peak_margin > 96 (~19 dB) additionally skips the max_width
    //          check (see apply_shape_filters Step 6). Intended only for
    //          close-range WIDE FPV (15+ MHz) whose inflated width would
    //          otherwise exceed MaxW.
    // When OFF (default): ALL shape filters are enforced on EVERY signal —
    //          Settings values (MaxW/Vly/Sym) are authoritative at any
    //          signal strength; a strong flat WiFi/BT carrier can never
    //          bypass MaxW (previously bypass was implicit and always on,
    //          which let close-range wideband signals pass with MaxW=5).
    bool shape_bypass_enabled{false};

    // ROBUST WIDTH-ANCHOR FLOOR (audit fix W1, default ON — kill switch)
    // When ON: select_shape_floors() demotes the width-anchor shelf from p25
    //          to p10 whenever p25 - p10 >= WIDTH_FLOOR_CONTAM_DELTA_UNITS
    //          (the band is occupied and p25 is the signal). The Step-4 walk
    //          bar and the Step-6b emission extent then measure the emission
    //          from the TRUE shelf, so a WiFi/BT flat top filling >= ~75% of
    //          the usable bins is rejected by MaxW instead of passing as a
    //          1-3-bin "crest curvature". No-op on clean spectra (gated by
    //          the delta).
    // When OFF: the width anchor is the legacy p25 shelf byte-for-byte —
    //          the second (p10) quickselect is skipped entirely. Field kill
    //          switch: uncheck "RbF" in settings to A/B against the
    //          documented cost (a narrowband target adjacent to a wideband
    //          plateau can bridge into it and inherit its rejection).
    // In-class default true: old settings files lack the key and load the
    //          fix; ScanConfig's explicit constructors rely on this default
    //          (same pattern as shape_bypass_enabled).
    bool robust_width_floor_enabled{true};
    /**
     * @brief Default constructor
     */
    ScanConfig() noexcept;

    /**
     * @brief Constructor with values
     */
    ScanConfig(ScanningMode m, FreqHz start, FreqHz end) noexcept;
};

static_assert(sizeof(ScanConfig) <= 512, "ScanConfig too large for stack — exceeds 512 bytes");

/**
 * @brief Scan statistics
 */
struct ScanStatistics {
    uint32_t total_scan_cycles;
    uint32_t successful_cycles;
    uint32_t failed_cycles;
    uint32_t drones_detected;
    uint32_t drones_evicted;   ///< Times a weaker tracked drone was displaced by a stronger/fresher detection
    int32_t max_rssi_dbm;

    /**
     * @brief Default constructor
     */
    ScanStatistics() noexcept;

    /**
     * @brief Reset statistics
     */
    void reset() noexcept;
};

/**
 * @brief Multi-target CFAR peak descriptor.
 * @note Used by find_peaks() to return multiple detections per spectrum.
 *       SRAM cost: 2 bytes per peak (8 peaks = 16 bytes on stack).
 */
struct CFARPeak {
    // uint8_t, NOT size_t: the bin space is FFT_BIN_COUNT (256) — a uint8_t
    // holds every legal bin, so the struct packs to 2 bytes with no padding.
    // The old size_t field padded CFARPeak to 8 bytes, quadrupling the stack
    // footprint of every CFARPeak array while the doc comments claimed 2
    // bytes/peak. find_peaks() callers pass bin_count <= FFT_BIN_COUNT, so
    // the size_t -> uint8_t narrowing at collection sites never truncates.
    uint8_t bin;     ///< FFT bin index (0-255)
    uint8_t power;   ///< Peak power (0-255)
};

/**
 * @brief Minimum bin separation between CFAR peaks (non-maximum suppression).
 * @note ~780 kHz at 78 kHz/bin. Prevents detecting the same signal
 *       twice due to sidelobe contamination.
 */
constexpr size_t CFAR_MIN_PEAK_SEPARATION = 10;

/**
 * @brief Maximum concurrent CFAR detections per spectrum frame.
 */
constexpr size_t CFAR_MAX_CONCURRENT_PEAKS = 8;

/**
 * @brief Keep the K strongest candidates during a linear scan (in-place top-K).
 * @note Replaces the weakest slot when a stronger candidate arrives instead of
 *       truncating at the first K bins encountered. The old first-come
 *       behavior let a busy left sideband (wideband plateau = K+ passing
 *       bins) starve the right sideband entirely — the scan filled the buffer
 *       by ascending bin index and never revisited later bins. O(K) work per
 *       replacement, ZERO extra memory: the caller's fixed array is reused in
 *       place (no dynamic allocation, no VLAs — STM32F405 rules).
 * @tparam PeakT Aggregate exposing `.power` and `.bin` (CFARPeak, caller-local SimplePeak)
 * @param peaks Fixed-size candidate array (K deduced from the reference)
 * @param count In/out candidate count; 0 <= count <= K on every call
 * @param cand  New candidate to consider (kept if strictly stronger than the
 *              current weakest, or equal-power AND at least
 *              CFAR_MIN_PEAK_SEPARATION away from it — see tie note below)
 * @note Stack: ~12 bytes (index + compare). Flash: ~40 bytes (inlined).
 */
template <typename PeakT, size_t K>
void keep_strongest(PeakT (&peaks)[K], size_t& count, const PeakT& cand) noexcept {
    if (count < K) {
        peaks[count++] = cand;
        return;
    }
    size_t weakest = 0;
    for (size_t i = 1; i < K; ++i) {
        if (peaks[i].power < peaks[weakest].power) weakest = i;
    }
    if (cand.power > peaks[weakest].power) {
        peaks[weakest] = cand;
        return;
    }
    // EQUAL-POWER TIE (audit fix — D4 residual): a perfectly flat plateau
    // fills all K slots with the FIRST K bins by ascending index (strict `>`
    // never evicts equals), so an equal-power emitter on the far sideband
    // could still be starved — the exact failure D4 exists to prevent.
    // On a tie, swap in the candidate only when it is a DISTINCT location
    // (>= CFAR_MIN_PEAK_SEPARATION from the weakest slot): during the single
    // ascending scan the exchange slot then rotates across regions, admitting
    // the second region while adjacent plateau bins (< separation from the
    // current occupant) are still rejected. Post-conditions unchanged
    // (0 <= count <= K); the downstream Phase-2 sort + Phase-3 NMS absorb any
    // duplicate the distance test lets through. Stack: +8 bytes (2 indices),
    // registers only. Flash: ~24 bytes.
    if (cand.power == peaks[weakest].power) {
        const size_t a = static_cast<size_t>(cand.bin);
        const size_t b = static_cast<size_t>(peaks[weakest].bin);
        const size_t distance = (a > b) ? (a - b) : (b - a);
        if (distance >= CFAR_MIN_PEAK_SEPARATION) peaks[weakest] = cand;
    }
}

/**
 * @brief True iff bin `i` is the representative crest of its gate-passing run.
 * @details Called ONLY from FIXED-THRESHOLD candidate collection (DB
 *           analyze_spectrum_shape_multi and process_spectrum_sweep), where
 *           the acceptance gate is UNIFORM across the frame: every
 *           non-crest passing bin has a stronger passing neighbour by
 *           construction, so dropping non-crest bins cannot lose an
 *           emission — the run's apex still enters top-K. This is the
 *           audit HIGH-1 fix (F1): a flat plateau or monotone slope
 *           previously filled ALL top-K slots with bins of ONE emission,
 *           evicting a weaker distinct emitter from the other sideband
 *           BEFORE Phase-2 sort + Phase-3 NMS could collapse the plateau.
 *           Now each gate-passing run costs exactly ONE slot.
 * @param p  Raw power buffer (spectrum.db.data()) — not retained
 * @param i  Bin index; must lie inside [lo, hi]
 * @param lo First usable bin of the sideband containing `i` (inclusive)
 * @param hi Last usable bin of the sideband containing `i` (inclusive)
 * @return true for exactly one bin per run: `p[i] >= p[i-1] && p[i] > p[i+1]`
 *         with boundary-inclusive rules at the sideband edges (window edge
 *         and DC wall), so monotone runs ending on a wall still qualify.
 * @note NOT applied to the CFAR path: its per-CUT threshold is non-uniform
 *       (CA/GO/SO/OS/VI), so the uniform-gate losslessness proof does not
 *       hold there; CFAR keeps top-K + the equal-power tie in
 *       keep_strongest (default CFARMode::OFF limits exposure).
 * @note Residual edge case (accepted): a needle whose BOTH neighbours sit
 *       below `noise + margin/3` (fails Step 5 MinW) atop a strictly
 *       ascending ramp admits only the needle as crest — if the needle is
 *       MinW-rejected, the ramp's chain probe (which the old free-for-all
 *       collection allowed incidentally) no longer runs. The emission apex
 *       remains the authority for its own MinW verdict by design.
 * @note Stack: ~8 bytes (registers). Flash: ~48 bytes (inlined). No FP.
 */
[[nodiscard]] inline bool is_crest_bin(
    const uint8_t* p,
    size_t i,
    size_t lo,
    size_t hi) noexcept {
    if (p == nullptr || i < lo || i > hi) return false;
    const bool ge_left = (i == lo) || (p[i] >= p[i - 1]);
    const bool gt_right = (i == hi) || (p[i] > p[i + 1]);
    return ge_left && gt_right;
}

/**
 * @brief Refine an envelope-crest bin to the RAW-power apex of its plateau.
 * @details The 3-tap max envelope (spectrum_envelope.hpp) turns a spike or a
 *          filled one-bin notch into a full-height plateau [p,p,...,p];
 *          is_crest_bin's ge_left && gt_right rule (strict on the right) then
 *          anchors the crest at the plateau TAIL, whose raw power may sit
 *          below the collection gate (emission loss) or understate the
 *          emission's power/frequency (attribution error). This helper walks
 *          the equal-envelope-level run around `crest` and returns the bin
 *          with maximum RAW power — the true apex — so frequency and power
 *          attribution stay on the measured peak.
 * @param raw Raw 256-bin spectrum (read-only, MUST NOT alias env).
 * @param env Envelope buffer (read-only).
 * @param crest Envelope-crest bin (must lie in [lo, hi]).
 * @param lo First usable bin of the sideband (inclusive).
 * @param hi Last usable bin of the sideband (inclusive).
 * @return Bin index of the raw apex inside the plateau (== crest when the
 *         crest already is the apex — clean symmetric peaks, zero cost).
 * @note Called ONLY from the FIXED-THRESHOLD collection when
 *       config_.spectrum_envelope_enabled is ON (env active). CFAR paths do
 *       not need it: they pick the RAW peak bin themselves and run the chain
 *       on the envelope from that index.
 * @note Stack: ~16 bytes (3 indices + 2 registers). Flash: ~64 bytes
 *       (inlined). No float, no allocation. Worst case O(sideband) on a
 *       perfectly flat plateau — bounded by 118 bins (DB) / 114 (sweep).
 */
[[nodiscard]] inline size_t refine_crest_to_raw_apex(
    const uint8_t* raw,
    const uint8_t* env,
    size_t crest,
    size_t lo,
    size_t hi) noexcept {
    if (raw == nullptr || env == nullptr || crest < lo || crest > hi) {
        return crest;
    }

    const uint8_t level = env[crest];
    size_t best = crest;
    uint8_t best_raw = raw[crest];

    for (size_t i = crest; i > lo && env[i - 1] == level; --i) {
        if (raw[i - 1] > best_raw) {
            best_raw = raw[i - 1];
            best = i - 1;
        }
    }
    for (size_t i = crest; i < hi && env[i + 1] == level; ++i) {
        if (raw[i + 1] > best_raw) {
            best_raw = raw[i + 1];
            best = i + 1;
        }
    }
    return best;
}

/**
 * @brief CFAR (Constant False Alarm Rate) detector — sliding-window engine.
 * @details Adapts the detection threshold to the local noise level
 *          (CA/GO/SO/HYBRID/OS/VI modes). Formula (legacy parity):
 *          detect iff P(cut) > noise_estimate + offset, where offset is
 *          additive because spectrum.db is dB-compressed (0.2 dB/unit).
 *
 *          PERF REWRITE (audit CFAR-PERF): the legacy engine recomputed both
 *          reference windows from scratch for EVERY cut (O(ref_cells) per
 *          cut — adjacent cut windows differ by exactly ONE cell per side,
 *          so ~98% of the work was redundant), and OS-CFAR additionally
 *          re-collected and insertion-sorted up to 128 cells per cut
 *          (~2000 moves x ~220 cuts ~= 3.9 ms @168 MHz per frame). This
 *          engine pays O(2 * span) ONCE per frame in frame_begin(), then
 *          four guarded cell updates per cut in advance(). Estimated cost
 *          per 220-cut frame (ref=32): CA 88k -> 5.5k cycles (~16x),
 *          OS 650k -> 55k (~12x), VI 180k -> 13k (~14x).
 *
 *          BIT-EXACT vs legacy on every mode:
 *          - integer sums are associative/commutative, so sliding sums equal
 *            the legacy per-cut recomputation byte-for-byte;
 *          - VI variance uses the EXACT integer identity
 *            sum((x-m)^2) == sum(x^2) - 2*m*sum(x) + n*m*m with the SAME
 *            integer m = sum/n the legacy loop used (no rounding drift);
 *          - the OS k-th order statistic from the cumulative histogram equals
 *            cells[k_safe] of the same multiset legacy collected and sorted;
 *          - the usable-cell policy (band clip + DC-spike skip) is ONE shared
 *            predicate, semantically identical to the legacy per-loop checks.
 * @note Zero heap, zero FP, no virtuals, no statics, no VLAs. Stack:
 *       find_peaks ~104 B (state ~72 B + candidates 32 B); the OS fallback
 *       path (no histogram scratch) adds 128 B -> ~240 B worst case, under
 *       the 512 B cap. Flash: ~900 B.
 * @note Thread: find_peaks()/detect() run on the UI drain thread only — the
 *       same single-thread contract as adaptive_threshold_ / envelope_buf_.
 *       The optional os_hist_scratch buffer is caller-owned (e.g.
 *       DroneScanner::cfar_hist_buf_); this class keeps NO cross-call state.
 */
class CFARDetector {
public:
    /**
     * @brief Single-cell usable predicate — THE one cell policy for all modes.
     * @details A cell contributes to a noise estimate iff it lies inside the
     *          usable band [lo, hi) AND outside the DC-spike gap. Bounds are
     *          tested BEFORE the DC gap on purpose (RED-TEAM-2): window
     *          edges legally produce out-of-band indices (up to cbin +
     *          span + 1 <= 322 at span=72) and spectrum[k] must never be
     *          read before the bound check. Mirrors the legacy per-loop
     *          `k >= lo && k < hi` + DC-skip checks exactly.
     * @param k Cell index — may be negative or >= bin_count at window edges
     * @param lo First usable bin (inclusive)
     * @param hi One-past-last usable bin (exclusive, <= bin_count)
     * @return true iff spectrum[k] may contribute to a noise estimate
     * @note Stack: ~4 B (registers). Flash: ~28 B (inlined). No FP.
     */
    [[nodiscard]] static bool is_usable_cell(int32_t k, int32_t lo, int32_t hi) noexcept {
        if (k < lo || k >= hi) return false;  // bounds FIRST (RED-TEAM-2)
        if (k >= static_cast<int32_t>(FFT_DC_SPIKE_START) &&
            k < static_cast<int32_t>(FFT_DC_SPIKE_END)) {
            return false;  // DC-spike zone
        }
        return true;
    }

    /**
     * @brief Run CFAR detection on spectrum data (legacy single-cut API).
     * @details Source-compatible with the pre-rewrite signature (the appended
     *          os_hist_scratch parameter is defaulted). Now a one-shot
     *          wrapper over the sliding engine: O(span) window pre-roll +
     *          one evaluation. Bit-identical results to legacy detect().
     * @param spectrum FFT spectrum data (0-255 power values, not owned)
     * @param bin_count Total number of bins
     * @param cbin Cell Under Test index
     * @param mode CFAR mode (CA/GO/SO/HYBRID/OS/VI; OFF fails closed)
     * @param ref_cells Number of reference cells (clamped to [4,64])
     * @param guard_cells Number of guard cells (clamped to <=8)
     * @param threshold_x10 Threshold offset x10 in spectrum.db units
     *        (e.g. 50 = 5.0 units ~ 1 dB above noise; ADDITIVE, not
     *        multiplicative — spectrum.db is dB-compressed)
     * @param usable_lo First usable bin (inclusive) — reference windows are
     *        clipped to it: the filter-rolloff zone has artificially low
     *        power and would drag the noise estimate down at band edges
     *        (audit M-1) — same cell policy as Step 1 / extract_rssi
     * @param usable_hi One-past-last usable bin (exclusive), clamped to
     *        bin_count; the CUT must lie in [usable_lo, usable_hi) or the
     *        call fails closed
     * @param alpha CA weight for HYBRID mode x100
     * @param beta GO weight for HYBRID mode x100
     * @param gamma SO weight for HYBRID mode x100
     * @param os_k_percent OS-CFAR k-th order percentile (50-90)
     * @param vi_threshold_x10 VI-CFAR variability threshold x10 (5-50)
     * @param os_hist_scratch Optional 256 B OS histogram scratch (caller-
     *        owned). nullptr selects the legacy per-cut insertion-sort
     *        fallback (correct, just slower).
     * @return true if CUT power > adaptive threshold
     * @note Stack: ~80 B (state); +128 B only in the OS fallback path.
     */
    [[nodiscard]] static bool detect(
        const uint8_t* spectrum,
        size_t bin_count,
        size_t cbin,
        CFARMode mode,
        uint8_t ref_cells,
        uint8_t guard_cells,
        uint8_t threshold_x10,
        size_t usable_lo,                 // M-1: first usable bin (inclusive)
        size_t usable_hi,                 // M-1: one-past last usable bin (exclusive)
        uint8_t alpha = 50,
        uint8_t beta = 30,
        uint8_t gamma = 20,
        uint8_t os_k_percent = 75,
        uint8_t vi_threshold_x10 = 15,
        uint8_t* os_hist_scratch = nullptr
    ) noexcept {
        if (mode == CFARMode::OFF) return false;
        if (spectrum == nullptr || bin_count == 0) return false;
        if (usable_hi > bin_count) usable_hi = bin_count;
        if (usable_lo >= usable_hi) return false;
        // M-1 ROLLOFF BOUND: a CUT outside the usable band never evaluates.
        if (cbin < usable_lo || cbin >= usable_hi) return false;

        FrameState st{};
        frame_begin(st, spectrum, bin_count, mode, ref_cells, guard_cells,
                    threshold_x10, usable_lo, usable_hi, cbin,
                    alpha, beta, gamma, os_k_percent, vi_threshold_x10,
                    (mode == CFARMode::OS) ? os_hist_scratch : nullptr);
        return cut_pass(st);
    }

    /**
     * @brief Run CFAR on the entire spectrum; return ALL peaks above threshold.
     * @details Sliding-window scan: one O(span) pre-roll, then O(1) work per
     *          scanned bin. Phase 1 keeps the strongest candidates (top-K,
     *          audit fix D4), Phase 2 sorts by power descending, Phase 3 does
     *          non-maximum suppression at CFAR_MIN_PEAK_SEPARATION.
     * @param spectrum FFT spectrum data (not owned)
     * @param bin_count Total bins
     * @param out_peaks Caller-provided array for output peaks
     * @param max_peaks Capacity of out_peaks (its full size)
     * @param mode CFAR mode (OFF returns 0)
     * @param ref_cells Reference cells (clamped to [4,64])
     * @param guard_cells Guard cells (clamped to <=8)
     * @param threshold_x10 Threshold offset x10 (additive, dB-compressed units)
     * @param skip_start First usable bin (inclusive) — also the band start
     * @param skip_end Trailing skipped bins (edge/rolloff)
     * @param alpha CA weight for HYBRID mode x100
     * @param beta GO weight for HYBRID mode x100
     * @param gamma SO weight for HYBRID mode x100
     * @param os_k_percent OS-CFAR k-th order percentile (50-90)
     * @param vi_threshold_x10 VI-CFAR variability threshold x10 (5-50)
     * @param os_hist_scratch Optional 256 B histogram scratch for OS mode
     *        (pass a caller-owned member, e.g. DroneScanner::cfar_hist_buf_).
     *        nullptr in OS mode keeps the legacy insertion-sort fallback.
     * @return Number of output peaks (sorted by power descending, NMS-applied)
     * @note DC-gap cuts are NOT evaluated (legacy parity) but the windows
     *       STILL slide through them — advance() runs unconditionally every
     *       iteration (RED-TEAM-1: skipping it desyncs window sums by
     *       16 steps vs legacy near the DC walls).
     * @note Stack: ~104 B (state + candidates); +128 B only in the OS
     *       fallback path. No heap, no FP, no locks.
     */
    [[nodiscard]] static size_t find_peaks(
        const uint8_t* spectrum,
        size_t bin_count,
        CFARPeak* out_peaks,
        size_t max_peaks,
        CFARMode mode,
        uint8_t ref_cells,
        uint8_t guard_cells,
        uint8_t threshold_x10,
        size_t skip_start,
        size_t skip_end,
        uint8_t alpha = 50,
        uint8_t beta = 30,
        uint8_t gamma = 20,
        uint8_t os_k_percent = 75,
        uint8_t vi_threshold_x10 = 15,
        uint8_t* os_hist_scratch = nullptr
    ) noexcept {
        if (mode == CFARMode::OFF || spectrum == nullptr ||
            out_peaks == nullptr || max_peaks == 0) {
            return 0;
        }
        const size_t limit = (bin_count > skip_end) ? (bin_count - skip_end) : 0;
        if (skip_start >= limit) return 0;

        // Band == [skip_start, limit) — same values legacy passed to detect()
        // per cut, hoisted once here (clamps + threshold division included).
        FrameState st{};
        frame_begin(st, spectrum, bin_count, mode, ref_cells, guard_cells,
                    threshold_x10, skip_start, limit, skip_start,
                    alpha, beta, gamma, os_k_percent, vi_threshold_x10,
                    (mode == CFARMode::OS) ? os_hist_scratch : nullptr);

        // Phase 1: collect CFAR-passing bins (top-K — audit fix D4).
        // Stack: 32 B (CFARPeak[16] x 2 B). Guaranteed < 512 B.
        CFARPeak candidates[CFAR_MAX_CONCURRENT_PEAKS * 2]{};
        size_t candidate_count = 0;

        for (size_t i = skip_start; i < limit; ++i) {
            // DC-gap bins are not evaluated, but the windows slide through
            // them unconditionally (RED-TEAM-1).
            const bool is_cut = !(i >= FFT_DC_SPIKE_START && i < FFT_DC_SPIKE_END);
            if (is_cut && cut_pass(st)) {
                // uint8_t bin: i < limit <= bin_count <= FFT_BIN_COUNT (256)
                // at every call site — the cast never truncates.
                keep_strongest(candidates, candidate_count,
                               CFARPeak{static_cast<uint8_t>(i), spectrum[i]});
            }
            advance(st);  // O(1) — MUST run for every i, see RED-TEAM-1
        }

        if (candidate_count == 0) return 0;

        // Phase 2: sort by power descending (insertion sort — small array).
        for (size_t i = 1; i < candidate_count; ++i) {
            const CFARPeak key = candidates[i];
            size_t j = i;
            while (j > 0 && candidates[j - 1].power < key.power) {
                candidates[j] = candidates[j - 1];
                --j;
            }
            candidates[j] = key;
        }

        // Phase 3: non-maximum suppression — reject peaks within
        // CFAR_MIN_PEAK_SEPARATION of an already accepted stronger peak.
        size_t output_count = 0;
        for (size_t i = 0; i < candidate_count && output_count < max_peaks; ++i) {
            bool suppressed = false;
            for (size_t j = 0; j < output_count; ++j) {
                const size_t bin_diff = (candidates[i].bin > out_peaks[j].bin)
                    ? (candidates[i].bin - out_peaks[j].bin)
                    : (out_peaks[j].bin - candidates[i].bin);
                if (bin_diff < CFAR_MIN_PEAK_SEPARATION) {
                    suppressed = true;
                    break;
                }
            }
            if (!suppressed) {
                out_peaks[output_count++] = candidates[i];
            }
        }

        return output_count;
    }

private:
    /**
     * @brief One reference window's sliding statistics.
     * @note sq is maintained only when FrameState::track_sq (VI mode) —
     *       CA/GO/SO/OS/HYBRID pay zero multiplications for it.
     * @note Stack/registers: 12 bytes.
     */
    struct WindowAcc {
        int32_t sum;    ///< Sum of usable cells in the window
        int32_t sq;     ///< Sum of squares of usable cells (VI only)
        int32_t count;  ///< Usable cell count (0 at band/DC walls)
    };

    /**
     * @brief Per-frame CFAR state — built once by frame_begin(), advanced O(1)
     *        per cut. No heap, no statics: lives on the caller's stack.
     * @note Stack: ~72 bytes inside find_peaks()/detect().
     */
    struct FrameState {
        const uint8_t* spectrum;     ///< Read-only frame (NOT owned)
        uint8_t* hist;               ///< OS histogram CFAR_HIST_BINS B, indexed by
                                     ///< sample VALUE (NOT owned) or nullptr
        CFARMode mode;               ///< Per-frame mode (dispatch in cut_pass)
        int32_t cut;                 ///< Current cell under test
        int32_t lo;                  ///< Usable band [lo, hi)
        int32_t hi;                  ///< One-past-last usable bin (exclusive)
        int32_t span;                ///< guard + ref (window half-width)
        int32_t vi_threshold;        ///< VI threshold in legacy x1000/x10 form
                                     ///< (int32: up to 50 * 100 = 5000)
        uint8_t guard;               ///< Clamped guard cells
        uint8_t threshold_offset;    ///< threshold_x10 / CFAR_THRESHOLD_X10_DIV — hoisted
        uint8_t os_k_percent;        ///< OS k-th order percentile
        uint8_t alpha;               ///< HYBRID CA weight x100
        uint8_t beta;                ///< HYBRID GO weight x100
        uint8_t gamma;               ///< HYBRID SO weight x100
        bool track_sq;               ///< Maintain sq (true for VI only)
        WindowAcc left;              ///< Left window [cut-span .. cut-guard-1]
        WindowAcc right;             ///< Right window [cut+guard+1 .. cut+span]
    };

    /**
     * @brief Build per-frame state and pre-roll the windows for `first_cut`.
     * @details Clamps (ref/guard/band) and the threshold division happen ONCE
     *          here instead of per cut. The pre-roll pays the same O(2*span)
     *          cell walk the legacy engine paid per cut — but once per frame.
     * @param st Output state (zero-initialized by the caller)
     * @param spectrum Frame data (NOT owned)
     * @param bin_count Bins in spectrum
     * @param mode CFAR mode (selects sq maintenance for VI)
     * @param ref_cells Reference cells (clamped here to [4,64])
     * @param guard_cells Guard cells (clamped here to <=8)
     * @param threshold_x10 Threshold offset x10 (division hoisted here)
     * @param usable_lo Usable band start (inclusive)
     * @param usable_hi Usable band end (exclusive, clamped to bin_count)
     * @param first_cut CUT whose windows are pre-rolled
     * @param alpha HYBRID CA weight x100
     * @param beta HYBRID GO weight x100
     * @param gamma HYBRID SO weight x100
     * @param os_k_percent OS percentile (50-90)
     * @param vi_threshold_x10 VI threshold x10 (5-50)
     * @param hist CFAR_HIST_BINS B OS histogram indexed by sample VALUE
     *        (zeroed here once per frame) or nullptr
     * @note Stack: ~8 B locals. No FP. No allocation.
     */
    static void frame_begin(
        FrameState& st,
        const uint8_t* spectrum,
        size_t bin_count,
        CFARMode mode,
        uint8_t ref_cells,
        uint8_t guard_cells,
        uint8_t threshold_x10,
        size_t usable_lo,
        size_t usable_hi,
        size_t first_cut,
        uint8_t alpha,
        uint8_t beta,
        uint8_t gamma,
        uint8_t os_k_percent,
        uint8_t vi_threshold_x10,
        uint8_t* hist
    ) noexcept {
        // Legacy per-cut clamps, hoisted per frame (idempotent for detect()).
        if (usable_hi > bin_count) usable_hi = bin_count;
        if (ref_cells < CFAR_REF_CELLS_MIN) ref_cells = CFAR_REF_CELLS_MIN;
        if (ref_cells > CFAR_REF_CELLS_MAX) ref_cells = CFAR_REF_CELLS_MAX;
        if (guard_cells > CFAR_GUARD_CELLS_MAX) guard_cells = CFAR_GUARD_CELLS_MAX;

        st.spectrum = spectrum;
        st.hist = hist;
        st.mode = mode;
        st.cut = static_cast<int32_t>(first_cut);
        st.lo = static_cast<int32_t>(usable_lo);
        st.hi = static_cast<int32_t>(usable_hi);
        st.span = static_cast<int32_t>(ref_cells) + static_cast<int32_t>(guard_cells);
        st.vi_threshold = static_cast<int32_t>(vi_threshold_x10) * (CFAR_VI_SCALE / 10);  // legacy x1000/x10 form
        st.guard = guard_cells;
        st.threshold_offset = static_cast<uint8_t>(threshold_x10 / CFAR_THRESHOLD_X10_DIV);
        st.os_k_percent = os_k_percent;
        st.alpha = alpha;
        st.beta = beta;
        st.gamma = gamma;
        st.track_sq = (mode == CFARMode::VI);
        st.left = {0, 0, 0};
        st.right = {0, 0, 0};

        // OS histogram: zeroed ONCE per frame (legacy memset per cut is gone).
        if (st.hist != nullptr) {
            for (size_t i = 0; i < CFAR_HIST_BINS; ++i) st.hist[i] = 0;
        }

        // Pre-roll: the SAME cell sets the legacy per-cut loops observed for
        // this cut, filtered by the SAME predicate. Out-of-band indices are
        // rejected before any spectrum read (RED-TEAM-2).
        const int32_t c0 = st.cut;
        for (int32_t k = c0 - st.span; k < c0 - st.guard; ++k) {
            slide_add(st.left, st, k);
        }
        for (int32_t k = c0 + st.guard + 1; k <= c0 + st.span; ++k) {
            slide_add(st.right, st, k);
        }
    }

    /**
     * @brief Fold one cell INTO a window (validity-gated, O(1)).
     * @param w Window accumulator (in/out)
     * @param st Frame state (band, gates, histogram)
     * @param k Absolute cell index — may be negative or >= bin_count
     * @note Bounds are checked BEFORE spectrum[k] (RED-TEAM-2).
     *       Stack: ~8 B. Flash: ~48 B. No FP.
     */
    static void slide_add(WindowAcc& w, const FrameState& st, int32_t k) noexcept {
        if (!is_usable_cell(k, st.lo, st.hi)) return;
        const int32_t x = static_cast<int32_t>(st.spectrum[k]);
        w.sum += x;
        if (st.track_sq) w.sq += x * x;
        ++w.count;
        if (st.hist != nullptr) {
            // Bin = the cell's sample VALUE (0..255), NOT its index k: os_kth()
            // walks the histogram by value to recover the k-th order
            // STATISTIC (a spectrum.db level). Indexing by k would count
            // cells by position and cumulative positions would return a bin
            // index — a noise estimate unrelated to the actual levels.
            ++st.hist[x];
        }
    }

    /**
     * @brief Fold one cell OUT OF a window (validity-gated, O(1)).
     * @details Mirrors slide_add under the SAME predicate, so every added
     *          cell is subtracted exactly once when the window slides past
     *          it — accumulators never drift (hist included).
     * @param w Window accumulator (in/out)
     * @param st Frame state (band, gates, histogram)
     * @param k Absolute cell index — may be negative or >= bin_count
     * @note Stack: ~8 B. Flash: ~48 B. No FP.
     */
    static void slide_sub(WindowAcc& w, const FrameState& st, int32_t k) noexcept {
        if (!is_usable_cell(k, st.lo, st.hi)) return;
        const int32_t x = static_cast<int32_t>(st.spectrum[k]);
        w.sum -= x;
        if (st.track_sq) w.sq -= x * x;
        --w.count;
        if (st.hist != nullptr) {
            // Exact mirror of slide_add: subtract from the VALUE bin so the
            // histogram never drifts (see slide_add).
            --st.hist[x];
        }
    }

    /**
     * @brief Slide every window by +1 cut: drop 2 boundary cells, add 2.
     * @details Windows for cut i (legacy loops):
     *          L(i) = [i-span .. i-guard-1], R(i) = [i+guard+1 .. i+span].
     *          Therefore L(i+1) drops (i-span)      and adds (i-guard);
     *                   R(i+1) drops (i+guard+1)   and adds (i+1+span).
     * @param st Frame state (cut incremented at the end)
     * @note MUST run once per SCANNED bin — including DC-gap bins, which are
     *       not evaluated as cuts but still move the windows (RED-TEAM-1).
     *       Stack: ~8 B. Flash: ~72 B. No FP.
     */
    static void advance(FrameState& st) noexcept {
        const int32_t c = st.cut;
        slide_sub(st.left, st, c - st.span);
        slide_add(st.left, st, c - st.guard);
        slide_sub(st.right, st, c + st.guard + 1);
        slide_add(st.right, st, c + st.span + 1);
        ++st.cut;
    }

    /**
     * @brief Exact integer variance of a window — legacy-bit-identical.
     * @details Legacy computed m = sum/count (integer) then Σ(x-m)² by a full
     *          window walk. The algebraic expansion
     *              Σ(x-m)² == Σx² - 2*m*Σx + n*m*m
     *          is an EXACT identity in integers for that SAME integer m, so
     *          the result is bit-identical — not an approximation. Bounds:
     *          Σx² ≤ 128*255² = 8.3M, 2*m*Σx ≤ 16.6M, n*m² ≤ 8.3M — all
     *          int32-safe. Legacy parity: count <= 1 -> variance 0.
     * @param w Window accumulator (sum/sq/count)
     * @return Σ(x-m)² / count, or 0 when count <= 1
     * @note Stack: ~8 B. One division. No FP.
     */
    [[nodiscard]] static int32_t window_variance(const WindowAcc& w) noexcept {
        if (w.count <= 1) return 0;
        const int32_t m = w.sum / w.count;
        const int32_t var = w.sq - (2 * m * w.sum) + (w.count * m * m);
        return var / w.count;
    }

    /**
     * @brief OS-CFAR k-th order statistic via the sliding histogram.
     * @details The cumulative scan returns exactly cells[k_safe] of the
     *          multiset legacy collected into its 128 B array and sorted —
     *          bit-identical (multiset position == histogram cumulative
     *          position). The skip-empty preamble jumps over value regions
     *          no window cell occupies; worst case is still 256 steps.
     * @param st Frame state (hist MUST be non-null; at least one cell)
     * @return k-th order statistic value (0..255); 255 is an unreachable
     *         defensive return (fail-closed: max noise -> no false alarm)
     * @note Stack: ~8 B. One multiplication + one division for k_idx.
     */
    [[nodiscard]] static int32_t os_kth(const FrameState& st) noexcept {
        const int32_t n = st.left.count + st.right.count;
        if (n <= 0 || st.hist == nullptr) return 0;
        const int32_t k_idx = (n * static_cast<int32_t>(st.os_k_percent)) / CFAR_PERCENT_SCALE;
        const int32_t k_safe = (k_idx < n) ? k_idx : (n - 1);

        int32_t cum = 0;
        int32_t v = 0;
        while (v < static_cast<int32_t>(CFAR_HIST_BINS) && st.hist[v] == 0) ++v;  // skip empty low bins
        for (; v < static_cast<int32_t>(CFAR_HIST_BINS); ++v) {
            cum += st.hist[v];
            // First value whose cumulative count passes k_safe IS cells[k_safe].
            if (cum > k_safe) return v;
        }
        return static_cast<int32_t>(CFAR_HIST_BINS) - 1;  // unreachable (cum == n > k_safe) — defensive, fail-closed
    }

    /**
     * @brief Legacy OS fallback: collect cells + insertion sort (cold path).
     * @details Used ONLY when OS mode runs without histogram scratch. Walks
     *          both windows with the shared predicate (byte-identical cell
     *          set to legacy), sorts ascending, indexes k_safe — bit-exact
     *          with the pre-rewrite implementation, including the
     *          2*CFAR_REF_CELLS_MAX collection cap (unreachable: ref <= 64).
     * @param st Frame state with current windows for st.cut
     * @return k-th order statistic value, or 0 when no cells collected
     * @note Stack: 128 B (cells) + ~16 B locals; ~240 B worst case when
     *       nested inside find_peaks — under the 512 B cap. Flash: ~160 B.
     */
    [[nodiscard]] static int32_t os_kth_fallback(const FrameState& st) noexcept {
        uint8_t cells[CFAR_REF_CELLS_MAX * 2];
        size_t ref_idx = 0;

        for (int32_t k = st.cut - st.span;
             k < st.cut - st.guard && ref_idx < CFAR_REF_CELLS_MAX * 2; ++k) {
            if (is_usable_cell(k, st.lo, st.hi)) {
                cells[ref_idx++] = st.spectrum[k];
            }
        }
        for (int32_t k = st.cut + st.guard + 1;
             k <= st.cut + st.span && ref_idx < CFAR_REF_CELLS_MAX * 2; ++k) {
            if (is_usable_cell(k, st.lo, st.hi)) {
                cells[ref_idx++] = st.spectrum[k];
            }
        }
        if (ref_idx == 0) return 0;  // legacy: no cells -> no noise opinion

        for (size_t i = 1; i < ref_idx; ++i) {
            const uint8_t key = cells[i];
            size_t j = i;
            while (j > 0 && cells[j - 1] > key) {
                cells[j] = cells[j - 1];
                --j;
            }
            cells[j] = key;
        }
        const size_t k_idx = (ref_idx * st.os_k_percent) / CFAR_PERCENT_SCALE;
        const size_t k_safe = (k_idx < ref_idx) ? k_idx : ref_idx - 1;
        return static_cast<int32_t>(cells[k_safe]);
    }

    /**
     * @brief Evaluate the cut at st.cut against the adaptive threshold.
     * @details Per-mode noise estimate with MODE-GATED divisions: CA pays 1,
     *          GO/SO 2, HYBRID 3, OS 0, VI 6 — the legacy code always paid 3
     *          minimum (go/so were computed even in CA mode). One-sided
     *          degradation (audit M-1) and the HYBRID weight-sum divisor
     *          (audit L2, divide by the ACTUAL alpha+beta+gamma) are
     *          preserved verbatim.
     * @param st Frame state (windows current for st.cut)
     * @return true iff spectrum[cut] > noise + threshold_offset
     * @note Stack: ~24 B. No heap, no FP, no locks.
     */
    [[nodiscard]] static bool cut_pass(const FrameState& st) noexcept {
        const WindowAcc& L = st.left;
        const WindowAcc& R = st.right;
        const bool have_left = (L.count > 0);
        const bool have_right = (R.count > 0);
        // ONE-SIDED FALLBACK (audit M-1): a fully walled-off cut (every
        // reference cell outside the band or inside the DC gap) fails closed.
        if (!have_left && !have_right) return false;

        int32_t noise_estimate = 0;
        switch (st.mode) {
            case CFARMode::CA: {
                // CA-CFAR: average of ALL available reference cells.
                noise_estimate = (L.sum + R.sum) / (L.count + R.count);
                break;
            }

            case CFARMode::GO:
            case CFARMode::SO: {
                // GO: greatest of the available window averages.
                // SO: smallest (a missing side has no opinion — the
                //     available side IS the answer).
                const int32_t la = have_left ? (L.sum / L.count) : 0;
                const int32_t ra = have_right ? (R.sum / R.count) : 0;
                if (have_left && have_right) {
                    const bool take_left = (st.mode == CFARMode::GO) ? (la > ra) : (la < ra);
                    noise_estimate = take_left ? la : ra;
                } else {
                    noise_estimate = have_left ? la : ra;
                }
                break;
            }

            case CFARMode::HYBRID: {
                // Hybrid: w_hybrid = alpha*w_CA + beta*w_GO + gamma*w_SO.
                // WEIGHT-SUM DOMAIN (audit L2): divide by the ACTUAL weight
                // sum — a hand-edited .ini with sum != 100 must not scale the
                // noise estimate; sum == 0 falls back to CA (weighted is 0
                // then too, so the legacy fallback is unchanged).
                const int32_t ca = (L.sum + R.sum) / (L.count + R.count);
                const int32_t la = have_left ? (L.sum / L.count) : 0;
                const int32_t ra = have_right ? (R.sum / R.count) : 0;
                const int32_t go = (have_left && have_right)
                    ? ((la > ra) ? la : ra)
                    : (have_left ? la : ra);
                const int32_t so = (have_left && have_right)
                    ? ((la < ra) ? la : ra)
                    : (have_left ? la : ra);
                const int32_t weighted =
                    static_cast<int32_t>(st.alpha) * ca +
                    static_cast<int32_t>(st.beta) * go +
                    static_cast<int32_t>(st.gamma) * so;
                const int32_t wsum = static_cast<int32_t>(st.alpha) +
                    static_cast<int32_t>(st.beta) + static_cast<int32_t>(st.gamma);
                noise_estimate = (wsum > 0) ? (weighted / wsum) : ca;
                break;
            }

            case CFARMode::OS: {
                // OS-CFAR (Ordered Statistic): k-th order statistic of the
                // reference cells. Sliding histogram when scratch is
                // supplied (O(1) updates + cumulative scan), legacy per-cut
                // insertion sort otherwise (cold fallback, same result).
                noise_estimate = (st.hist != nullptr) ? os_kth(st) : os_kth_fallback(st);
                break;
            }

            case CFARMode::VI: {
                // VI-CFAR (Variability Index): adaptively select CA/GO/SO
                // from local homogeneity. VI = variance / mean² (x1000).
                // M-1: when only ONE side is usable, ca == go == so (all
                // collapse to that side's average), so the selection below
                // is side-count invariant — no special case needed.
                const int32_t ca = (L.sum + R.sum) / (L.count + R.count);
                const int32_t la = have_left ? (L.sum / L.count) : 0;
                const int32_t ra = have_right ? (R.sum / R.count) : 0;
                const int32_t go = (have_left && have_right)
                    ? ((la > ra) ? la : ra)
                    : (have_left ? la : ra);
                const int32_t so = (have_left && have_right)
                    ? ((la < ra) ? la : ra)
                    : (have_left ? la : ra);
                // Division-by-zero guards identical to legacy (mean_safe).
                // int64 intermediates: var can reach ~4.16M, x1000 overflows
                // int32 — same expression legacy used.
                const int32_t left_vi = static_cast<int32_t>(
                    (static_cast<int64_t>(window_variance(L)) * CFAR_VI_SCALE) /
                    (static_cast<int64_t>((la > 0) ? la : 1) * ((la > 0) ? la : 1)));
                const int32_t right_vi = static_cast<int32_t>(
                    (static_cast<int64_t>(window_variance(R)) * CFAR_VI_SCALE) /
                    (static_cast<int64_t>((ra > 0) ? ra : 1) * ((ra > 0) ? ra : 1)));

                if (left_vi < st.vi_threshold && right_vi < st.vi_threshold) {
                    noise_estimate = ca;   // homogeneous -> CA (best estimate)
                } else if (left_vi >= st.vi_threshold && right_vi >= st.vi_threshold) {
                    noise_estimate = go;   // clutter both sides -> GO (conservative)
                } else {
                    noise_estimate = so;   // mixed -> SO (use the cleaner side)
                }
                break;
            }

            default:
                return false;  // OFF / unknown mode — fail closed (legacy parity)
        }

        // Additive threshold: spectrum.db is dB-compressed (0.2 dB/unit), so
        // the offset is added, NOT multiplied (legacy semantics).
        return static_cast<int32_t>(st.spectrum[st.cut]) >
            (noise_estimate + static_cast<int32_t>(st.threshold_offset));
    }
};

/**
 * @brief Neighbor frequency margin checker (anti-false-positive)
 * @note Stores last N frequency/RSSI pairs in circular buffer
 * @note When signal detected, checks if current freq is stronger than neighbors
 * @note Eliminates wideband noise false positives (WiFi, BT, microwave)
 * @note Inspired by FPV detect app's MIN_NEIGHBOR_MARGIN_FOR_LOCK_DB
 */
class NeighborMarginChecker {
public:
    static constexpr size_t WINDOW = 8;

    /**
     * @brief Add frequency/RSSI sample
     * @param freq Tuned frequency
     * @param rssi RSSI in dBm
     */
    void add(FreqHz freq, int32_t rssi) noexcept {
        history_[head_] = {freq, rssi};
        head_ = (head_ + 1) % WINDOW;
        if (count_ < WINDOW) count_++;
    }

    /**
     * @brief Check if current frequency is stronger than neighbors
     * @param current_freq Current tuned frequency
     * @param current_rssi Current RSSI in dBm
     * @param min_margin_db Minimum dB margin over strongest neighbor
     * @return true if current freq dominates neighbors, false if wideband noise
     */
    [[nodiscard]] bool check_margin(FreqHz current_freq, int32_t current_rssi, int32_t min_margin_db) const noexcept {
        if (count_ < 2) return true;  // Not enough data — pass through
        int32_t best_neighbor_rssi = -120;
        // FIX: 10MHz frequency window — wide enough to prevent self-rejection when
        // audio subcarrier (5.5 MHz offset from video carrier) is scanned separately.
        // Previous 5 MHz window caused the second peak to be rejected as "wideband
        // noise" when the first peak was within 5 MHz. 10 MHz covers FPV dual-peak
        // span while still excluding cross-band interference (5.7 vs 5.8 GHz).
        constexpr FreqHz NEIGHBOR_WINDOW_HZ = 10'000'000ULL;
        for (uint8_t i = 0; i < count_; ++i) {
            const auto freq_diff = (history_[i].freq > current_freq)
                ? (history_[i].freq - current_freq)
                : (current_freq - history_[i].freq);
            if (history_[i].freq != current_freq && freq_diff <= NEIGHBOR_WINDOW_HZ && history_[i].rssi > best_neighbor_rssi) {
                best_neighbor_rssi = history_[i].rssi;
            }
        }
        return (current_rssi - best_neighbor_rssi) >= min_margin_db;
    }

    /**
     * @brief Reset checker state
     */
    void reset() noexcept {
        head_ = 0;
        count_ = 0;
    }

private:
    struct Entry { FreqHz freq; int32_t rssi; };
    Entry history_[WINDOW]{};
    uint8_t head_{0};
    uint8_t count_{0};
};

/**
 * @brief Alert callback function type
 * @param threat_level Threat level based on RSSI
 * @note Audio tone varies by threat: CRITICAL=1500Hz, HIGH=1200Hz, MEDIUM=1000Hz
 */
using ThreatAlertCallback = void(*)(ThreatLevel threat_level);

/**
 * @brief Drone scanner
 * @note Main scanning logic for drone detection
 * @note Simplified: removed wideband/hybrid/panoramic modes, removed FHSS detection
 * @note Thread-safe with mutex protection
 */
class DroneScanner {
public:
    /**
     * @brief Constructor
     * @param database Reference to database manager
     * @param hardware Reference to hardware controller
     */
    DroneScanner(DatabaseManager& database, HardwareController& hardware) noexcept;

    /**
     * @brief Destructor
     */
    ~DroneScanner() noexcept;

    // Delete copy and move operations
    DroneScanner(const DroneScanner&) = delete;
    DroneScanner& operator=(const DroneScanner&) = delete;
    DroneScanner(DroneScanner&&) = delete;
    DroneScanner& operator=(DroneScanner&&) = delete;

    /**
     * @brief Initialize scanner
     * @return ErrorCode::SUCCESS if initialized, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode initialize() noexcept;

    /**
     * @brief Start scanning
     * @return ErrorCode::SUCCESS if started, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode start_scanning() noexcept;

    /**
     * @brief Stop scanning
     * @return ErrorCode::SUCCESS if stopped, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode stop_scanning() noexcept;

    /**
     * @brief Pause scanning
     * @return ErrorCode::SUCCESS if paused, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode pause_scanning() noexcept;

    /**
     * @brief Resume scanning from paused state
     * @return ErrorCode::SUCCESS if resumed, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode resume_scanning() noexcept;

    /**
     * @brief Force resume scanning from LOCKING/TRACKING state
     * @note Called by scanner thread when max dwell time expires
     * @note Uses AtomicFlag trick to avoid mutex deadlock
     *       (scanner thread already can't hold the mutex)
     */
    void force_resume_scanning() noexcept;

    /**
     * @brief Consume force-resume flag and transition to SCANNING
     * @return true if flag was set and state transitioned, false otherwise
     * @note Thread-safe: uses AtomicFlag test_and_clear + mutex for state
     * @note Called by scanner thread BEFORE dwell logic to break out of LOCKING
     */
    bool try_consume_force_resume_flag() noexcept;

    /**
     * @brief Remove tracked drone on a specific frequency (no mutex)
     * @note Called by scanner thread after force-resume
     */
    void remove_drone_on_frequency(FreqHz frequency) noexcept;

    /**
     * @brief Increment noise count for a frequency (blacklist tracking)
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void increment_noise_count(FreqHz frequency) noexcept;

    /**
     * @brief Increment noise count — caller must already hold DATA_MUTEX
     * @note Internal variant for use inside process_spectrum_message()
     *       where DATA_MUTEX is already held. ChibiOS mutexes are NOT
     *       recursive — calling the locking version here would deadlock.
     */
    void increment_noise_count_internal(FreqHz frequency) noexcept;

    /**
     * @brief Reset noise count for a frequency (real signal confirmed)
     */
    void reset_noise_count(FreqHz frequency) noexcept;

    /**
     * @brief Check if frequency is blacklisted (persistent noise)
     */
    bool is_blacklisted(FreqHz frequency) const noexcept;

    /**
     * @brief Perform single scan cycle (frequency hop)
     * @note Called periodically by scanner thread
     * @return ErrorCode::SUCCESS if cycle completed, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     * @warning ChibiOS fast mutexes are NOT recursive. Nested calls from the
     *          same thread will deadlock. perform_scan_cycle_internal() must
     *          NOT acquire DATA_MUTEX again.
     * @note This method only advances the frequency; RSSI detection is done
     *       by the UI thread via process_spectrum_message().
     */
    [[nodiscard]] ErrorCode perform_scan_cycle() noexcept;

    /**
     * @brief Update tracked drones with new data
     * @param frequency Frequency of detected signal
     * @param rssi RSSI value
     * @param timestamp Timestamp of detection
     * @return ErrorCode::SUCCESS if updated, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode update_tracked_drones(
        FreqHz frequency,
        RssiValue rssi,
        SystemTime timestamp
    ) noexcept;

    /**
     * @brief Process spectrum with explicit frequency (avoids race with scanner thread)
     * @param spectrum Channel spectrum data
     * @param frequency Frequency this spectrum corresponds to
     * @return ErrorCode::SUCCESS if processed, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     * @note Updates tracked drones if RSSI above threshold
     * @note ALERT DEFER (audit D-ALERT-LOCK): threat alerts raised by the DB
     *       tracking path are STAGED, not fired, while DATA_MUTEX is held —
     *       the caller MUST invoke deliver_pending_alert() immediately after
     *       this function returns (see drone_scanner_ui::on_channel_spectrum).
     */
    [[nodiscard]] ErrorCode process_spectrum_message(const ChannelSpectrum& spectrum, FreqHz frequency) noexcept;

    /**
     * @brief Fire the threat alert staged by raise_alert(), if any.
     * @note Call AFTER releasing DATA_MUTEX (DB: right after
     *       process_spectrum_message() returns; sweep: end of
     *       apply_sweep_tracking()). The audio callback may busy-wait on a
     *       full baseband queue — firing it under the lock extends the hold
     *       and makes the UI thread's MutexTryLock fail (dropped FFT frames).
     * @note No locks taken. Stack: ~8 bytes (one local). SRAM: 0.
     */
    void deliver_pending_alert() noexcept;

    /**
     * @brief Get current frequency for spectrum association (thread-safe)
     * @return Current frequency under mutex lock
     */
    [[nodiscard]] FreqHz get_spectrum_frequency() noexcept;

    /** @brief Copy the top-N tracked drones by keep-order priority
     *         (threat desc -> recent strength desc -> freshness desc ->
     *         update_count desc — same key as eviction and the render sort).
     *  @param drones    Pre-allocated output buffer (caller-owned, fixed size).
     *  @param max_count Capacity of `drones`. May be < MAX_TRACKED_DRONES; only
     *                   the highest-priority max_count entries are copied.
     *  @return Number of entries written to drones[0..n-1] (<= max_count, <=
     *          tracked_count_). Entries are RANKED, not index-aligned with the
     *          persistent array — consumers must NOT assume drones[i] maps
     *          back to tracked_drones_[i] (evictions replace in place, so
     *          insertion order is not preserved).
     *  @pre  NONE — this function acquires DATA_MUTEX itself (blocking
     *        MutexLock). NEVER call it while holding DATA_MUTEX: ChibiOS
     *        mutexes are non-recursive and a caller honoring the old
     *        "caller holds DATA_MUTEX" contract self-deadlocked (the
     *        implementation has always locked internally — see scanner.cpp).
     *        Side effect: advances the trend hysteresis on the persistent
     *        originals BEFORE copying (see get_movement_trend hysteresis
     *        docs — evaluating on a copy would reset cached_trend_).
     *  @note Stack: bool[MAX_TRACKED_DRONES] = 25 B + locals (<512 B cap).
     *        O(select_n x tracked_count_) <= 12 x 25 compares. No heap.
     */
    [[nodiscard]] size_t get_tracked_drones(
        TrackedDrone* drones,
        size_t max_count
    ) const noexcept;

    /** @brief Get top-N tracked drones as compact display entries (render path).
     *  @param out        Pre-allocated output buffer (caller-owned, fixed size).
     *  @param max_count  Capacity of `out`. Only the highest-priority max_count
     *                    entries are considered.
     *  @param min_threat Entries whose threat_level is below this are dropped
     *                    during conversion (tracking itself is unaffected).
     *  @return Number of entries written to out[0..n-1] (<= max_count).
     *  @note Direct 160 B TrackedDrone → 48 B DisplayDroneEntry conversion
     *        under DATA_MUTEX — replaces the old get_tracked_drones() +
     *        caller-side TrackedDrone scratch array round-trip (the UI no
     *        longer needs ~1.9 KB of TrackedDrone[] heap scratch).
     *  @note Selection key is identical to get_tracked_drones() (threat desc,
     *        rssi desc, last_seen desc, update_count desc). The
     *        DisplayDroneEntry constructor evaluates get_movement_trend() on
     *        the PERSISTENT original — the required hysteresis-advance site
     *        (see get_tracked_drones hysteresis docs).
     *  @note Threat-descending order guarantees a sub-min_threat entry can
     *        never starve a qualifying entry out of the top-N window (all
     *        >= min_threat entries outrank all < min_threat ones), so the
     *        early filter cannot hide a displayable drone.
     *  @note Stack: bool[MAX_TRACKED_DRONES] = 25 B + scalars. No heap.
     */
    [[nodiscard]] size_t get_display_entries(
        DisplayDroneEntry* out,
        size_t max_count,
        ThreatLevel min_threat = ThreatLevel::LOW
    ) const noexcept;

    /** @brief Consume-and-reset the "a resident was evicted" notification.
     *  @return true when at least one tracked drone was EVICTED (displaced by
     *          a stronger/fresher detection) since the previous call.
     *  @note The UI polls this on the 100 ms slow tick: when true the status
     *        row briefly shows "Evict", so a displacement that does not change
     *        tracked_count_ is still visible to the operator.
     *  @pre  NONE — this function acquires DATA_MUTEX itself (blocking
     *        MutexLock at the top of the implementation). NEVER call it while
     *        holding DATA_MUTEX (non-recursive → self-deadlock); the previous
     *        "@pre Caller holds DATA_MUTEX" contract contradicted the code.
     *  @note Stack: 0 B, no heap.
     */
    [[nodiscard]] bool get_and_clear_eviction_pending() noexcept;

    /**
     * @brief Get scanner state
     * @return Current scanner state
     */
    [[nodiscard]] ScannerState get_state() const noexcept;

    /**
     * @brief Check if scanning is active
     * @return true if scanning, false otherwise
     */
    [[nodiscard]] bool is_scanning() const noexcept;

    /**
     * @brief Get scan configuration (thread-safe copy)
     * @return Copy of current scan configuration (~368 bytes)
     * @note Acquires mutex (LockOrder::DATA_MUTEX), returns by value
     *       to prevent data race on reference after mutex release.
     *       DO NOT change to const& — the mutex is released before
     *       the caller uses the reference, creating a data race.
     * @note Stack: 0 bytes (output parameter avoids 368B return temporary).
     *       Prefer targeted getters (get_threat_critical_dbm()) in hot paths.
     */
    void get_config(ScanConfig& out) const noexcept;

    /**
     * @brief Get critical threat RSSI threshold (thread-safe, no full config copy)
     * @return Critical threat threshold in dBm
     * @note Acquires mutex (LockOrder::DATA_MUTEX), copies only 4 bytes
     * @note Use instead of get_config().threat_critical_dbm in hot paths
     */
    [[nodiscard]] int32_t get_threat_critical_dbm() const noexcept;

    /**
     * @brief Get median filter enabled state (thread-safe, no full config copy)
     * @return true if median filter is enabled, false otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX), copies only 1 byte
     * @note Use instead of get_config().median_enabled to avoid 368B stack waste
     */
    [[nodiscard]] bool get_median_enabled() const noexcept;

    /**
     * @brief Get scan interval in milliseconds (thread-safe, no full config copy)
     * @return Scan interval in ms (default: SCANNER_SLEEP_MS)
     * @note Acquires mutex (LockOrder::DATA_MUTEX), copies only 4 bytes
     * @note Use instead of get_config().scan_interval_ms in hot paths
     */
    [[nodiscard]] uint32_t get_scan_interval_ms() const noexcept;

    /**
     * @brief Check if adaptive CFAR is enabled (thread-safe, no full config copy)
     * @return true if adaptive CFAR threshold auto-tuning is active
     * @note Acquires mutex (LockOrder::DATA_MUTEX), copies only 1 byte
     * @note Use instead of get_config().adaptive_cfar_enabled in hot paths
     */
    [[nodiscard]] bool is_adaptive_cfar_enabled() const noexcept;

    /**
     * @brief PREFILTER-capped Step-3 gate WITHOUT locking (UI-drain fast path).
     * @return shape_gate_margin() folded through SHAPE_ADAPT_PREFILTER_CAP
     *         in Sens mode (i.e. <= 10 there), or 0 if the mutex is contended.
     * @details This is the UI-drain PREFILTER accessor — its consumer keeps a
     *   frame when (peak - min_bin) >= returned/2, so the cap guarantees
     *   returned/2 <= TBD_MIN_ELEVATION_UNITS and the prefilter stays a
     *   provable SUBSET of the detector (see constants.hpp
     *   SHAPE_ADAPT_PREFILTER_CAP). Sweep runs on the UI thread with the
     *   scanner thread stopped, but perform_scan_cycle() may still hold
     *   DATA_MUTEX on entry/exit races. Blocking here would stall the 60 Hz
     *   DisplayFrameSync tick and drop FIFO frames (= sensitivity loss).
     *   TryLock + 0-fallback keeps the prefilter fail-open (0 margin =
     *   everything passes to full analysis).
     * @warning Do NOT use this to draw or mirror the detector's gate: the
     *          cap pins any display at <= 10 units for every Mar in Sens
     *          mode (the shipped default), so the on-screen line cannot move
     *          and the Step-3 mirror judges LOOSER than the detector (false
     *          green). Use shape_gate_display_try() for that — audit DE-1.
     * @note Stack: ~8 B. No heap, no FP.
     */
    [[nodiscard]] uint8_t shape_gate_margin_try() const noexcept;

    /**
     * @brief UNCAPPED Step-3 gate for the on-screen gate overlay / mirror.
     * @return The detector's EFFECTIVE gate (byte-identical to
     *         shape_gate_margin()), or 0 if the mutex is contended.
     * @details DISTINCT from shape_gate_margin_try(): that accessor is the
     *   UI-drain PREFILTER and folds in SHAPE_ADAPT_PREFILTER_CAP so its
     *   half-gate stays <= TBD_MIN_ELEVATION_UNITS. This one does NOT cap,
     *   because a display reading the prefilter's value draws the Step-3
     *   line at <= 10 units for every Mar in Sens mode — the line is then
     *   provably frozen across the whole 5..200 range, and the Step-3
     *   mirror judges candidates LOOSER than the detector (false green).
     *   One accessor, one contract: never fold a prefilter-only clamp into
     *   a value whose job is to MIRROR the detector (audit DE-1).
     * @note Same TryLock/0-fallback cadence as shape_gate_margin_try():
     *   called from DroneScannerUI::build_gate_overlay() at each sweep-pass
     *   boundary on the UI thread; blocking would stall the 60 Hz tick.
     *   0 means "contention" exclusively — the core can never return 0 for
     *   a valid config (settings clamp keeps spectrum_margin >= 5), so the
     *   caller's fallback is unambiguous: it uses its CACHED last effective
     *   gate (round-3 — never the raw config value, which at Sens defaults
     *   is a CAP far above the detector's real gate), and only a cold cache
     *   yields 0 = no line drawn.
     * @note Stack: ~8 B. No heap, no FP, no blocking.
     */
    [[nodiscard]] uint8_t shape_gate_display_try() const noexcept;

    /**
     * @brief Shape-detection enable flag WITHOUT blocking (sweep fast path).
     * @return ScanConfig::spectrum_detection_enabled, or TRUE if the mutex
     *         is contended (fail-open: the prefilter then evaluates with
     *         whatever margin shape_gate_margin_try() returned — 0 on the
     *         same contention — so everything passes to full analysis).
     * @details Companion to shape_gate_margin_try(): the UI drain prefilter
     *   must bypass the shape gate in RSSI-only mode exactly like the
     *   detector-side gate in process_spectrum_sweep() does.
     * @note Stack: ~4 B. No heap, no FP.
     */
    [[nodiscard]] bool is_spectrum_shape_enabled_try() const noexcept;

    /**
     * @brief TBD confirm threshold (raw units) WITHOUT blocking (sweep fast path).
     * @return sweep_tbd_threshold_units(config_.rssi_threshold_dbm, current
     *         total gain), or 0 if the mutex is contended.
     * @details Companion to shape_gate_margin_try()/is_spectrum_shape_enabled_try():
     *   the UI drain prefilter must apply the SAME TBD reachability rule as the
     *   detector (process_spectrum_sweep), otherwise a drained frame never
     *   reaches waterfall_history_ — the detector pushes the frame BEFORE its
     *   own gate, but a frame dropped by the UI gate is lost outright and the
     *   integrator loses its vote.
     * @note Contention is FAIL-OPEN in the sensitivity direction: the returned
     *   0 is floored by sweep_tbd_effective_threshold() inside the caller
     *   (noise_floor + max(TBD_MIN_ELEVATION_UNITS, gate)), so a contended
     *   read can only ever ADD frames to the integrator, never drop them.
     * @note Stack: ~8 B. No heap, no FP.
     */
    [[nodiscard]] uint8_t sweep_tbd_threshold_units_try() const noexcept;

    /**
     * @brief User shelf offset (units) WITHOUT blocking (sweep fast path).
     * @return ScanConfig::sweep_shelf_offset, or SWEEP_SHELF_OFFSET_MIN when the
     *         mutex is contended — fail-OPEN in the sensitivity direction: the
     *         minimum offset yields the LOWEST drain shelf, so both UI-side
     *         gates (half-gate prefilter, TBD reachability) are maximally
     *         permissive. A contended read can therefore only ADD frames to
     *         analysis, never drop one — the same policy as the 0-margin and
     *         0-units fallbacks above.
     * @details Companion to shape_gate_margin_try()/sweep_tbd_threshold_units_try():
     *   the UI drain prefilter must gate on clamp(min_bin + off) exactly like the
     *   detector gates on clamp(p25 + off). Sharing ONE offset keeps
     *   min + off <= p25 + off under the monotone [0,255] clamp, which is what
     *   makes the documented "UI test is a strict SUBSET of the detector test"
     *   proof hold for EVERY offset — including the negative ones, where the
     *   un-biased min shelf used to sit ABOVE the detector's p25 + off shelf
     *   and silently cost the frame its TBD vote.
     * @note Validated/clamped to [SWEEP_SHELF_OFFSET_MIN, SWEEP_SHELF_OFFSET_MAX]
     *       by set_config() and by the parse path, re-clamped here as belt-and-braces.
     * @note Stack: ~4 B. No heap, no FP.
     */
    [[nodiscard]] int8_t sweep_shelf_offset_try() const noexcept;

    /**
     * @brief Get sweep step frequency in Hz
     * @return Sweep step frequency (bins per step × bin size)
     * @note Uses unified constant SWEEP_BIN_SIZE from constants.hpp
     */
    [[nodiscard]] FreqHz get_sweep_step() const noexcept {
        return SWEEP_BINS_PER_STEP * SWEEP_BIN_SIZE;
    }

    /**
     * @brief Set scan configuration
     * @param config Configuration to apply
     * @return ErrorCode::SUCCESS if set, error code otherwise
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode set_config(const ScanConfig& config) noexcept;

    /**
     * @brief Get scan statistics
     * @return Current scan statistics
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ScanStatistics get_statistics() const noexcept;

    /**
     * @brief Reset scan statistics
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void reset_statistics() noexcept;

    /**
     * @brief Get current scan frequency
     * @return ErrorResult containing current frequency or error
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorResult<FreqHz> get_current_frequency() const noexcept;

    /**
     * @brief Set scan frequency directly (for continue after sweep)
     * @param frequency Frequency to set
     * @note After sweep exit, continue scanning from this frequency
     */
    void set_scan_frequency(FreqHz frequency) noexcept;

    /**
     * @brief Clear lock state (LOCKING/TRACKING → SCANNING, reset lock counters)
     * @note Called before entering sweep mode to prevent stale lock after resume
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void clear_lock_state() noexcept;

    /**
     * @brief Reset sweep temporal integrators (median + waterfall) between modes.
     * @note Called on sweep ENTER (after stop_scanning/clear_lock_state) AND on
     *       sweep EXIT (before DB scan resumes). Both resets are unconditional
     *       (no read-modify-write on the detector state): stale sweep frames
     *       must never seed the DB-scan TBD/median, and stale DB frames must
     *       never seed the sweep TBD/median. Costs one 2 KB zeroing per
     *       transition — negligible against a mode switch (PLL/baseband
     *       reconfiguration), zero cost in the hot per-frame path.
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void reset_sweep_integrators() noexcept;

    /**
     * @brief Get number of tracked drones
     * @return Number of tracked drones
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] size_t get_tracked_count() const noexcept;

    // ========================================================================
    // Fast Scanner Integration Methods
    // ========================================================================

    /**
     * @brief Get frequency lock count
     * @return Current lock count
     * @note Thread-safe: acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] uint32_t get_freq_lock_count() const noexcept;

    /**
     * @brief Set frequency lock count
     * @param count New lock count
     * @note Thread-safe: acquires mutex (LockOrder::DATA_MUTEX)
     */
    void set_freq_lock_count(uint32_t count) noexcept;

    /**
     * @brief Get locked frequency
     * @return Currently locked frequency (0 if not locked)
     * @note Thread-safe: acquires mutex (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] FreqHz get_locked_frequency() const noexcept;

    /**
     * @brief Get current drone type string
     * @param buffer Destination buffer for drone type string
     * @param buffer_size Size of destination buffer (must be >= 2)
     * @return ErrorCode::SUCCESS if copied, error otherwise
     * @note Only valid during LOCKING state
     * @note Thread-safe: acquires mutex (LockOrder::DATA_MUTEX)
     * @note Copies to caller's buffer while holding mutex to prevent race conditions
     */
    [[nodiscard]] ErrorCode get_current_drone_type(char* buffer, size_t buffer_size) const noexcept;

    /**
     * @brief Clear all tracked drones
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void clear_tracked_drones() noexcept;

    /**
     * @brief Reset scanner frequency to first database entry
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void reset_frequency() noexcept;

    /**
     * @brief Remove drones not seen since stale timeout
     * @param current_time Current system time
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void remove_stale_drones(SystemTime current_time) noexcept;

    /**
     * @brief Set the alert callback function
     * @param callback Function to call when alerts are triggered
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void set_alert_callback(ThreatAlertCallback callback) noexcept;

    /**
     * @brief Enable or disable median filter for RSSI spike rejection
     * @param enabled true to enable, false to disable
     * @note Acquires mutex (LockOrder::DATA_MUTEX)
     */
    void set_median_filter_enabled(bool enabled) noexcept;

    /**
     * @brief Reset neighbor margin checker state
     * @note Called on frequency change to prevent stale neighbor data
     */
    void reset_neighbor_checker() noexcept;

    /**
     * @brief Request dwell hold (called by UI thread when signal detected)
     * @note Thread-safe: uses AtomicFlag (lock-free)
     * @note Tells scanner thread to skip frequency hop on next cycle
     */
    void request_dwell() noexcept;

    /**
     * @brief Reset dwell cycle counter
     * @note Called when entering sweep mode to clear stale dwell state
     */
    void reset_dwell_cycles() noexcept { dwell_cycles_ = 0; }

    /**
     * @brief Check if scanner is currently in dwell (holding frequency)
     * @return true if dwelling, false if scanning normally
     */
    [[nodiscard]] bool is_dwelling() const noexcept { return dwell_cycles_ > 0; }

    /**
     * @brief Get filtered RSSI through median filter
     * @return Filtered or raw RSSI
     */
    [[nodiscard]] int32_t get_filtered_rssi() const noexcept {
        return median_filter_enabled_ ? rssi_median_filter_.get_median() : 0;
    }

    /**
     * @brief Set current frequency for sweep mode
     * @note Used by UI sweep loop to keep scanner frequency in sync
     * @note No mutex — called from UI thread during sweep (scanner thread stopped)
     */
    void set_sweep_frequency(FreqHz freq) noexcept {
        current_frequency_ = freq;
    }

    /**
     * @brief Convert FFT bin index (Looking Glass reordering) to actual RF frequency
     * @param f_center Slice center frequency (Hz)
     * @param bin FFT bin index (0-255, after Looking Glass reordering)
     * @return Actual RF frequency for this bin (Hz)
     * @note Looking Glass reordering: bin 0 = Nyquist, bin 128 = DC.
     *       Bins 136-253 (lower sideband):
     *         freq = f_center + (bin − SWEEP_BIAS_LOWER)·SWEEP_BIN_SIZE
     *       Bins 2-119 (upper sideband):
     *         freq = f_center + (bin − SWEEP_BIAS_UPPER)·SWEEP_BIN_SIZE
     *       Bins 120-135 and 0-1, 254-255 are DC spike / edge (should be skipped)
     *       — see the SWEEP_BIAS_* geometry block in constants.hpp.
     */
    static FreqHz fft_bin_to_freq(FreqHz f_center, size_t bin) noexcept {
        // Looking Glass bin reordering: bin 0 = Nyquist, bin 128 = DC.
        // Lower sideband (bin >= 136):
        //   freq = f_center − SWEEP_BIAS_LOWER·B + bin·B  (BIAS 120)
        // Upper sideband (bin < 120):
        //   freq = f_center − SWEEP_BIAS_UPPER·B + bin·B  (BIAS 126)
        //   The subtract-bias-first form avoids a negative cast
        //   ((bin − 256) would wrap uint64_t).
        // DC spike (120-135): no valid RF frequency — return 0.
        if (bin >= FFT_DC_SPIKE_START && bin < FFT_DC_SPIKE_END) return 0;
        if (bin >= FFT_DC_SPIKE_END) {
            const FreqHz offset = static_cast<FreqHz>(SWEEP_BIAS_LOWER) * SWEEP_BIN_SIZE;
            const FreqHz freq = static_cast<FreqHz>(bin) * SWEEP_BIN_SIZE;
            if (f_center + freq < offset) return 0;
            return f_center - offset + freq;
        }
        const FreqHz offset = static_cast<FreqHz>(SWEEP_BIAS_UPPER) * SWEEP_BIN_SIZE;
        const FreqHz freq = static_cast<FreqHz>(bin) * SWEEP_BIN_SIZE;
        if (f_center + freq < offset) return 0;
        return f_center - offset + freq;
    }

    /**
     * @brief Convert normal-mode FFT bin index to actual RF frequency
     * @param f_center Tuned center frequency (Hz)
     * @param bin FFT bin index (0-255, standard ordering)
     * @param sampling_rate Spectrum sampling rate (Hz); bin width = sampling_rate / FFT_BIN_COUNT
     * @return Actual RF frequency for this bin (Hz), or 0 if the rate/bin is invalid
     * @note Standard FFT: bin 0 = lowest freq, bin 128 = DC (center), bin 255 = highest
     *       Bin width depends on the actual baseband sampling rate: 2 MHz → 7812.5 Hz,
     *       20 MHz → 78125 Hz (= SWEEP_BIN_SIZE). CRIT-2 FIX: previously hardcoded
     *       SWEEP_BIN_SIZE (78125 Hz / 20 MHz) even in normal 2 MHz mode, which made
     *       secondary detection frequencies 10x too large (up to ~9 MHz error).
     */
    static FreqHz normal_bin_to_freq(FreqHz f_center, size_t bin, uint32_t sampling_rate) noexcept {
        if (sampling_rate == 0) return 0;
        const FreqHz bin_size = static_cast<FreqHz>(sampling_rate) / FFT_BIN_COUNT;
        if (bin_size == 0) return 0;
        constexpr size_t DC_BIN = FFT_BIN_COUNT / 2;  // 128
        if (bin >= DC_BIN) {
            return f_center + static_cast<FreqHz>(bin - DC_BIN) * bin_size;
        }
        const FreqHz offset = static_cast<FreqHz>(DC_BIN - bin) * bin_size;
        // Guard: prevent unsigned underflow when f_center < offset (low freq scanning)
        if (f_center < offset) return 0;
        return f_center - offset;
    }

    /**
     * @brief Maximum independent signal detections per FFT frame
     * @note 6 = primary (index 0, full hysteresis/confirm/lock pipeline) + up to
     *       5 secondaries tracked directly (scanner.cpp "Secondary detection
     *       tracking"). Sized for dense multi-target scenarios: e.g. an ELRS
     *       trio + FPV channel inside one ±10 MHz DB capture window.
     * @note Stack: 6 × sizeof(ShapeDetection) ≈ 96 B + CFAR/candidate arrays
     *       (~48 B + 144 B) — all on the UI thread (4 KB process stack),
     *       comfortably within the 512 B/frame budget alongside the existing
     *       256 B TBD buffer.
     */
    static constexpr size_t MAX_SHAPE_DETECTIONS = 6;

    /**
     * @brief Result of multi-peak shape analysis for a single FFT frame
     * @note Each entry represents an independent signal that passed shape filters.
     *       Secondary entries (index > 0) are weaker peaks in the same 20 MHz frame.
     * @note Stack: MAX_SHAPE_DETECTIONS × sizeof(ShapeDetection) ≈ 96 bytes
     */
    struct ShapeDetection {
        FreqHz frequency;    ///< Actual RF frequency of detected peak (Hz)
        int32_t rssi;        ///< Estimated RSSI in dBm after shape filters
        uint16_t bin_index;  ///< FFT bin index (0-255, for debug/display)
        uint8_t peak_power;  ///< Raw peak power value (0-255)
        /**
         * @brief Share (0..100) of the ARMED similarity steps that agreed.
         * @note Default 100 = "the chain fully owned the verdict". The legacy
         *       fail-fast path always ends with sim_pass == sim_armed on
         *       success, so it reports 100 by construction — consumers can
         *       read this field unconditionally, no mode check required.
         * @note Sens (parallel) path reports a value below 100 when the
         *       candidate was accepted by shape_sim_threshold_pct with one
         *       or more dissenting shape filters (e.g. 80 = 4 of 5 agreed).
         * @note sizeof contribution: 0 bytes — fits in the existing 1-byte
         *       trailing padding of the struct (4+4+2+1 = 11 -> 12).
         */
        uint8_t similarity_pct{100};
    };

    struct ShapeDetectionResult {
        ShapeDetection detections[MAX_SHAPE_DETECTIONS];  ///< Detected signals
        size_t count{0};                                   ///< Number of valid detections
        uint8_t noise_floor{0};                            ///< Computed noise floor
        // TBD-RESURRECTION GUARD: true when at least one candidate cleared the
        // Step 3 margin gate but failed a shape step (width/valley/sharpness/
        // flatness/symmetry). The DB-scan TBD pass consumes this to refuse
        // multi-frame confirmation of a signal the single-frame chain
        // explicitly rejected — TBD honors width gates only, so without the
        // flag Valley/Sharp/Flat/Sym rejections were silently resurrected
        // TBD_MIN_FRAMES later. Targets BELOW the margin gate do NOT set the
        // flag: multi-frame integration stays the weak-signal path (TBD's
        // entire purpose). Per-frame lifetime — zero-initialized by the
        // caller's aggregate init (scanner.cpp:752).
        bool shape_rejected_after_margin{false};
    };

    /**
     * @brief Lightweight spectrum processing for sweep mode
     * @param win_idx        Active sweep window index (0-3) — drives the
     *                       per-window detection-window gate
     * @param spectrum Channel spectrum data (256 bins)
     * @param center_freq Current slice center frequency
     * @param f_min Minimum frequency of sweep range (0 = no range check)
     * @param f_max Maximum frequency of sweep range (0 = no range check)
     * @note Peak detection (CFAR or fixed threshold) AND shape analysis both
     *       run on RAW FFT bins. The former LG-reordered-buffer shape path was
     *       removed: its wrap seam placed the two band edges adjacent, merging
     *       edge emissions and corrupting width/valley/flatness/symmetry. Raw
     *       bins are RF-monotonic and treat the DC spike (bins 120-135) as a
     *       hard measurement boundary — in lockstep with DB scan
     *       (analyze_spectrum_shape_impl).
     * @note Called from UI thread during sweep (scanner thread stopped, no mutex)
     * @note May be called MULTIPLE times per DisplayFrameSync tick: drained
     *       live frames (older FIFO captures at the SAME slice center, popped
     *       by the drain-to-newest consumer) are detected too, in FIFO order
     *       (oldest first), before the freshest frame — see the drain loop in
     *       the DisplayFrameSync handler of drone_scanner_ui.cpp.
     * @note Implementation in scanner.cpp — delegates tracking to apply_sweep_tracking()
     */
    void process_spectrum_sweep(
        uint8_t win_idx,
        const ChannelSpectrum& spectrum,
        FreqHz center_freq,
        FreqHz f_min = 0,
        FreqHz f_max = 0
    ) noexcept;

    /**
     * @brief Apply RSSI-based threat decay with mode-aware logic
     * @param is_sweep_mode If true, use cycle-based decay (sweep mode); if false, use time-based (normal mode)
     * @note NORMAL mode: time-based decay (rssi_decrease_cycles × 1000 = ms threshold)
     * @note SWEEP mode: cycle-based decay — missed-cycle budget IS rssi_decrease_cycles
     *       (CYC, 1..50, default 5) for LOW/MEDIUM and 2×CYC for HIGH/CRITICAL.
     *       The old hardcoded MAX_SWEEP_CYCLES_MISSED (3/6) ignored the CYC knob
     *       entirely, so a record decayed after 3 missed passes no matter what
     *       the user set — "CYC does not hold the entry".
     * @note Each drone: if RSSI did not increase for decay_threshold_ms (CYC × 1000ms in normal mode),
     *       OR if drone missed more than the CYC budget of full sweep cycles (in sweep mode),
     *       decay threat by one step. If RSSI increased or drone seen, reset counters.
     * @note Enforces minimum drone lifetime of DRONE_STALE_TIMEOUT_MS (5s) before removal.
     * @note Resets rssi_increased_ flag after each call.
     * @note Called from perform_scan_cycle_internal() (normal mode) and on_sweep_spectrum() (sweep mode)
     */
    void apply_rssi_decay(bool is_sweep_mode = false) noexcept {
        const uint32_t decay_threshold_ms =
            static_cast<uint32_t>(config_.rssi_decrease_cycles) * 1000U;
        const SystemTime now = chTimeNow();
        size_t write_idx = 0;
        for (size_t read_idx = 0; read_idx < tracked_count_; ++read_idx) {
            auto& drone = tracked_drones_[read_idx];
            if (drone.rssi_increased_) {
                drone.rssi_decrease_counter_ = 0;
                drone.last_increase_time_ = now;
                drone.sweep_cycles_missed_ = 0;
            } else {
                if (is_sweep_mode) {
                    // SWEEP mode: cycle-based decay. Budget = CYC (rssi_decrease_cycles,
                    // 1..50, clamped ≥1 so budget is never 0): LOW/MEDIUM survive
                    // CYC missed full passes, HIGH/CRITICAL 2×CYC.
                    drone.increment_missed_cycle();
                    const uint8_t cyc = (config_.rssi_decrease_cycles < 1)
                        ? 1 : config_.rssi_decrease_cycles;
                    const uint8_t max_missed = (drone.threat_level >= ThreatLevel::HIGH)
                        ? static_cast<uint8_t>(cyc * 2)  // HIGH/CRITICAL: 2×CYC
                        : cyc;                           // LOW/MEDIUM: CYC
                    if (drone.sweep_cycles_missed_ > max_missed) {
                        drone.rssi_decrease_counter_ = 1;
                    }
                } else {
                    // NORMAL mode: time-based decay (original logic)
                    const uint32_t elapsed = now - drone.last_increase_time_;
                    if (elapsed >= decay_threshold_ms) {
                        drone.rssi_decrease_counter_ = 1;
                    }
                }
            }
            drone.rssi_increased_ = false;
            if (drone.rssi_decrease_counter_ > 0) {
                // Enforce minimum lifetime before allowing removal
                const uint32_t lifetime = now - drone.created_time_;
                if (lifetime < DRONE_STALE_TIMEOUT_MS) {
                    // Too young to remove — keep even if threat would be NONE
                    if (write_idx != read_idx) {
                        tracked_drones_[write_idx] = tracked_drones_[read_idx];
                    }
                    ++write_idx;
                    continue;
                }
                if (drone.decay_threat()) {
                    drone.rssi_decrease_counter_ = 0;
                    continue;  // drone removed (threat = NONE)
                }
            }
            if (write_idx != read_idx) {
                tracked_drones_[write_idx] = tracked_drones_[read_idx];
            }
            ++write_idx;
        }
        tracked_count_ = static_cast<uint8_t>(write_idx);
    }

    /**
* @brief Hand off sweep-cycle peak RSSI for all tracked drones
     * @note Called at pair_complete (full sweep round-robin pass done).
     *       Copies each drone's last_cycle_peak_rssi_ → prev_cycle_peak_rssi_
     *       when the drone produced a real peak this pass, then resets
     *       last_cycle_peak_rssi_ to the sentinel so RECEDING trend works.
     * @pre Scanner thread stopped (sweep mode), no mutex needed.
     */
    void finalize_sweep_cycles() noexcept {
        for (size_t i = 0; i < tracked_count_; ++i) {
            tracked_drones_[i].finalize_sweep_cycle();
        }
    }

    /**
     * @brief Clear sweep-mode flag on all tracked drones
     * @note Called when returning to normal scanning mode.
     *       Re-enables rssi_history_-based trend calculation.
     */
    void clear_sweep_modes() noexcept {
        for (size_t i = 0; i < tracked_count_; ++i) {
            tracked_drones_[i].clear_sweep_mode();
        }
    }

    /**
     * @brief Get peak power from most recent spectrum frame.
     * @return Maximum FFT bin power (0-255), or 0 if no frame processed yet.
     * @note uint8_t reads are atomic on Cortex-M4 — no mutex needed.
     */
    [[nodiscard]] uint8_t get_last_peak_power() const noexcept {
        return last_peak_power_;
    }

    /**
     * @brief Get lock timeout counter (for monitoring and debugging)
     * @return Number of times scanner force-resumed due to lock timeout
     * @note uint32_t reads are atomic on Cortex-M4 — no mutex needed
     */
    [[nodiscard]] uint32_t get_lock_timeout_count() const noexcept {
        return lock_timeout_count_;
    }

private:
    /**
     * @brief Internal: Perform scan cycle
     * @note Called by perform_scan_cycle() with mutex held
     * @return ErrorCode::SUCCESS if cycle completed, error code otherwise
     * @pre Mutex must be held (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode perform_scan_cycle_internal() noexcept;

    /**
     * @brief Internal: Update tracked drone
     * @note Called by update_tracked_drones() and apply_sweep_tracking() with mutex held
     * @param frequency Frequency of detected signal. In DB mode this is the
     *                  tune/DB channel centre; in sweep mode it is already the
     *                  bin-measured peak frequency.
     * @param rssi RSSI value
     * @param timestamp Timestamp of detection
     * @param out_index Optional output: index of updated/created drone (SIZE_MAX if not found)
     * @param measured_freq Bin-corrected display frequency of THIS detection
     *                      (0 = none available). In DB mode the shape step
     *                      refines the tune centre; in sweep mode the caller's
     *                      `frequency` IS the measured value, so 0 is passed
     *                      and the key is shown.
     * @note MRG ANTI-REWRITE RULE: the record's signature (matching key +
     *       displayed frequency) is anchored ONLY by a record peak — see
     *       TrackedDrone::anchor_signature(). A weaker in-radius detection
     *       refreshes history/trend/decay but never rewrites the identity.
     * @return ErrorCode::SUCCESS if updated, error code otherwise
     * @pre Mutex must be held (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode update_tracked_drone_internal(
        FreqHz frequency,
        RssiValue rssi,
        SystemTime timestamp,
        size_t* out_index = nullptr,
        FreqHz measured_freq = 0
    ) noexcept;

    /**
     * @brief Internal: Find the tracked drone nearest to a detection frequency
     * @param frequency Frequency to match (Hz)
     * @param radius_hz Maximum allowed |difference| (Hz). Exact matches
     *                  (difference == 0) always win; among in-radius
     *                  candidates the smallest difference wins; ties resolve
     *                  to the oldest entry (lowest index).
     * @return ErrorResult containing the index of the best match, or failure
     *         when no tracked drone lies within radius_hz
     * @pre Caller must hold DATA_MUTEX, or have exclusive access to the
     *      tracker (sweep mode: scanner thread stopped, UI thread idle)
     * @note Stack: ~32 bytes. Flash: ~120 bytes. O(n), n <= MAX_TRACKED_DRONES.
     */
    [[nodiscard]] ErrorResult<size_t> find_nearest_drone_internal(
        FreqHz frequency,
        FreqHz radius_hz
    ) const noexcept;

    /**
     * @brief Internal: Match a detection to the nearest tracked drone AND
     *        consolidate near-duplicate entries within the match radius
     *
     *        Merge policy (MRG — "merge by radius around the STRONG entry"):
     *        1. Candidate set: every tracker entry within radius_hz of the
     *           DETECTION.
     *        2. ANCHOR = the strongest candidate: threat_level descending
     *           (a higher-severity threat is never absorbed into a
     *           lower-severity one), then recent_strength() descending (the
     *           strong one), then oldest created_time_ (longest trend
     *           history), then lowest index. Freshness is deliberately NOT a
     *           key here, unlike has_higher_priority(): the merge is
     *           destructive, so the newest sample must not decide which
     *           history survives.
     *        3. Absorb set: entries within radius_hz of the ANCHOR. The radius
     *           is re-measured around the anchor, NOT around the detection —
     *           a middling detection landing between two independent emitters
     *           (each within radius of the detection, up to 2 x radius apart)
     *           must not fuse them into one record.
     *        4. Every absorbed entry merges into the anchor via
     *           TrackedDrone::absorb_from: RSSI history, sweep cycle peaks,
     *           decay counters and Mahalanobis statistics merge, so the
     *           anchor's movement trend continues as ONE continuous stream.
     *        5. Absorbed entries are removed (array compacted) and the
     *           anchor's new index is returned. The caller then anchors the
     *           anchor's signature (key + displayed frequency) onto the
     *           detection IFF it is a record peak (see
     *           TrackedDrone::anchor_signature) and feeds the detection's RSSI
     *           through the normal update path.
     *
     *        This heals duplicates that pre-date the radius (created by older
     *        firmware, mode switches, or multi-window sweep races) which the
     *        read-only find_nearest_drone_internal() could never merge once
     *        both entries started receiving their own exact-matching hits.
     *
     * @param frequency Detection frequency (Hz)
     * @param radius_hz Maximum allowed |difference| (Hz)
     * @return ErrorResult containing the anchor's (post-compaction) index,
     *         or failure when no tracked drone lies within radius_hz
     * @pre Caller must hold DATA_MUTEX, or have exclusive access to the
     *      tracker (sweep mode: scanner thread stopped, UI thread idle)
     * @note Stack: ~32 bytes (bool in_radius[MAX_TRACKED_DRONES] + scalars).
     *       O(n) passes with n <= MAX_TRACKED_DRONES; absorb path is rare.
     *       Compaction is the same pattern as remove_stale_drones_internal().
     * @note Sets last_merge_absorbed_ to true ONLY when at least one entry was
     *       actually absorbed, so the caller's merge-threat-preservation guard
     *       cannot fire for a plain in-radius update.
     */
    [[nodiscard]] ErrorResult<size_t> match_and_consolidate_drone_internal(
        FreqHz frequency,
        FreqHz radius_hz
    ) noexcept;

    /** @brief Internal: "Current strength" of a drone for priority ordering.
     *  @note Uses last_rssi_ (latest sample), NOT the monotonic display peak
     *        (rssi). TrackedDrone::update_rssi() only RAISES rssi and never
     *        recomputes it, so a one-time strong spike would otherwise rank a
     *        currently-silent drone above every live signal forever, shield it
     *        from eviction, and skew the top-N render selection. last_rssi_
     *        carries the most recent sample and is refreshed on every
     *        detection; the constructors seed it with RSSI_NOISE_FLOOR_DBM.
     *  @note Stack: 0 B. No heap, no FP (int16_t -> int32_t widening).
     */
    [[nodiscard]] static RssiValue recent_strength(const TrackedDrone& d) noexcept {
        return static_cast<RssiValue>(d.last_rssi_);
    }

    /** @brief Internal: Wrap-safe "a is fresher than b" for chTimeNow() clocks.
     *  @note Direct `a > b` inverts when the 32-bit ms clock wraps (~49.7 days
     *        of uptime); the subtraction-plus-half-range test does not.
     */
    [[nodiscard]] static bool is_fresher(SystemTime a, SystemTime b) noexcept {
        return (a - b) < 0x80000000u;
    }

    /**
     * @brief Internal: True when drone `a` strictly outranks drone `b` in
     *        keep-order priority (used by eviction and render-list selection).
     * @note Priority keys (all integer, no FP, wrap-safe freshness):
     *       1) threat_level descending (CRITICAL first, NONE last) — "угрозы"
     *       2) recent_strength() descending (latest sample, self-decaying) —
     *          "сильные сигналы"
     *       3) last_seen descending (fresher detection first, wrap-safe)
     *       4) update_count descending (more-confirmed entry wins ties)
     * @note A NONE-threat entry can never outrank a LOW+ entry, so a weak
     *       one-off signal can never displace a confirmed threat.
     */
    [[nodiscard]] static bool has_higher_priority(
        const TrackedDrone& a,
        const TrackedDrone& b) noexcept {
        const uint8_t ta = static_cast<uint8_t>(a.threat_level);
        const uint8_t tb = static_cast<uint8_t>(b.threat_level);
        if (ta != tb) {
            return ta > tb;
        }
        const RssiValue sa = recent_strength(a);
        const RssiValue sb = recent_strength(b);
        if (sa != sb) {
            return sa > sb;
        }
        const bool a_newer = is_fresher(a.last_seen, b.last_seen);
        if (a_newer != is_fresher(b.last_seen, a.last_seen)) {
            return a_newer;
        }
        return a.update_count > b.update_count;
    }

    /**
     * @brief Internal: Compare a NOT-YET-CREATED drone candidate against an
     *        existing tracked drone. Same priority keys as
     *        has_higher_priority() — threat, recent strength, freshness — with
     *        two deliberate deviations:
     *        a) the candidate's strength IS its raw sample (it has no history)
     *           and is compared against the resident's LATEST sample, so the
     *           units match and a stale display peak cannot skew the verdict;
     *        b) on an equal-threat / equal-strength tie the CONFIRMED resident
     *           wins: drone.update_count > 0 short-circuits the freshness key.
     *           Freshness may only break a tie between two UNCONFIRMED entries
     *           (update_count == 0 — resident created but never re-detected).
     *           Without this ordering the freshness key would always favor the
     *           candidate ("now" > any last_seen), the update_count check
     *           would be unreachable, and a single blip of equal strength
     *           would displace a confirmed drone.
     * @param cand_threat_rank Threat rank of the candidate (0..4)
     * @param cand_rssi Candidate RSSI (dBm)
     * @param cand_time Candidate detection time (ms)
     * @param drone Existing tracked drone
     * @return +1 candidate outranks drone, -1 drone outranks candidate, 0 tie.
     */
    [[nodiscard]] static int compare_candidate_to_drone(
        uint8_t cand_threat_rank,
        RssiValue cand_rssi,
        SystemTime cand_time,
        const TrackedDrone& drone) noexcept {
        const uint8_t drone_threat = static_cast<uint8_t>(drone.threat_level);
        if (cand_threat_rank != drone_threat) {
            return (cand_threat_rank > drone_threat) ? 1 : -1;
        }
        const RssiValue drone_strength = recent_strength(drone);
        if (cand_rssi != drone_strength) {
            return (cand_rssi > drone_strength) ? 1 : -1;
        }
        if (drone.update_count == 0 && is_fresher(cand_time, drone.last_seen)) {
            return 1;  // both unconfirmed — the fresher detection wins
        }
        return (drone.update_count > 0) ? -1 : 0;  // confirmed resident wins ties
    }

    /**
     * @brief Internal: Map an RSSI value onto a threat rank using the active
     *        config thresholds (mirrors TrackedDrone::update_rssi()).
     * @param rssi_dbm RSSI value (dBm)
     * @return ThreatLevel value as uint8_t (0..4)
     */
    [[nodiscard]] uint8_t classify_threat_rank(RssiValue rssi_dbm) const noexcept {
        if (rssi_dbm >= config_.threat_critical_dbm) {
            return static_cast<uint8_t>(ThreatLevel::CRITICAL);
        }
        if (rssi_dbm >= config_.threat_high_dbm) {
            return static_cast<uint8_t>(ThreatLevel::HIGH);
        }
        if (rssi_dbm >= config_.threat_medium_dbm) {
            return static_cast<uint8_t>(ThreatLevel::MEDIUM);
        }
        if (rssi_dbm >= config_.threat_low_dbm) {
            return static_cast<uint8_t>(ThreatLevel::LOW);
        }
        return static_cast<uint8_t>(ThreatLevel::NONE);
    }

    /**
     * @brief Internal: May the candidate legally displace `victim` (the
     *        current weakest resident) when the tracker is full?
     * @param cand_threat_rank Threat rank of the candidate (0..4)
     * @param cand_rssi Candidate RSSI (dBm)
     * @param cand_time Candidate detection time (ms)
     * @param victim Resident that would be overwritten
     * @return true when displacement is allowed, false when the victim is
     *         protected (caller returns BUFFER_FULL).
     * @note Protection rules (defense against "full tracker = silent, permanent
     *       loss of a confirmed drone"; see add_tracked_drone_internal()):
     *       1) A HIGH or CRITICAL resident is NEVER evictable. The top two
     *          threat levels represent confirmed, operator-relevant targets
     *          and must not be destroyed by an unconfirmed one-off sample; a
     *          full tracker always offers a legal weaker victim otherwise.
     *       2) The drone frequency-matching locked_frequency_ is NEVER
     *          evictable: the frequency-lock state machine
     *          (perform_scan_cycle_internal / dwell logic) has no other way to
     *          learn its tracker entry vanished. Evicting it would (a) strand
     *          the lock on a ghost entry (UI keeps showing Lock/Track on a row
     *          that no longer exists) and (b) at dwell expiry make
     *          find_nearest_drone_internal(locked_freq) miss, so the frequency
     *          would be blacklisted as noise after NOISE_BLACKLIST_THRESHOLD
     *          expiries — suppressing the very drone just detected.
     *       3) Otherwise the strict composite compare must pass.
     * @pre Caller must hold DATA_MUTEX, or have exclusive tracker access.
     * @note Stack: ~24 bytes. No heap, no FP.
     */
    [[nodiscard]] bool can_evict_internal(
        uint8_t cand_threat_rank,
        RssiValue cand_rssi,
        SystemTime cand_time,
        const TrackedDrone& victim) const noexcept {
        if (victim.threat_level >= ThreatLevel::HIGH) {
            return false;  // rule 1 — confirmed HIGH+ is not disposable
        }
        if (locked_frequency_ != 0) {
            const FreqHz diff = (victim.frequency > locked_frequency_)
                ? victim.frequency - locked_frequency_
                : locked_frequency_ - victim.frequency;
            if (diff <= static_cast<FreqHz>(config_.freq_match_radius_mhz) * 1'000'000ULL) {
                return false;  // rule 2 — the locked drone is not disposable
            }
        }
        return compare_candidate_to_drone(
            cand_threat_rank, cand_rssi, cand_time, victim) > 0;  // rule 3
    }

    /**
     * @brief Internal: Pick the tracker slot where a NEW drone should be
     *        written, EVICTING the weakest EVICTABLE resident when the tracker
     *        is full.
     * @param rssi_dbm Candidate RSSI (dBm)
     * @param timestamp_ms Candidate detection time (ms)
     * @return Write index, or SIZE_MAX when the candidate is invalid, or the
     *         tracker is full AND the candidate cannot legally displace the
     *         weakest resident (nothing eligible to evict → caller returns
     *         BUFFER_FULL).
     * @pre Caller must hold DATA_MUTEX, or have exclusive tracker access.
     * @note Weakest-scan tie-break: among equal-priority residents the LOWEST
     *       index is chosen (oldest insertion era — matches the anchor rule
     *       in match_and_consolidate_drone_internal()). This is the single
     *       tie-break convention for BOTH selection (get_tracked_drones keeps
     *       the first best) and eviction (this keeps the first weakest).
     * @note Stack: ~24 bytes. O(n), n <= MAX_TRACKED_DRONES. No heap.
     */
    [[nodiscard]] size_t find_add_slot_internal(
        RssiValue rssi_dbm,
        SystemTime timestamp_ms) const noexcept {
        if (rssi_dbm < RSSI_MIN_DBM) {
            return SIZE_MAX;
        }
        if (tracked_count_ < MAX_TRACKED_DRONES) {
            return tracked_count_;  // free slot at the tail — no eviction needed
        }
        const uint8_t cand_threat = classify_threat_rank(rssi_dbm);
        // tracked_count_ == MAX_TRACKED_DRONES here (>= 1), so index 0 is valid.
        size_t weakest = 0;
        for (size_t i = 1; i < tracked_count_; ++i) {
            const bool i_worse = has_higher_priority(
                tracked_drones_[weakest], tracked_drones_[i]);
            const bool i_equal = !i_worse && !has_higher_priority(
                tracked_drones_[i], tracked_drones_[weakest]);
            if (i_worse || (i_equal && i < weakest)) {
                weakest = i;  // strictly worse, or equal priority + older index
            }
        }
        return can_evict_internal(
            cand_threat, rssi_dbm, timestamp_ms, tracked_drones_[weakest])
            ? weakest
            : SIZE_MAX;
    }

    /**
     * @brief Internal: Add new tracked drone. When the tracker is full, the
     *        weakest resident (lowest threat/RSSI/freshness) is EVICTED to
     *        make room — but only if the candidate strictly outranks it.
     * @param frequency_hz Frequency of detected signal (Hz)
     * @param rssi_dbm RSSI value (dBm)
     * @param timestamp_ms Timestamp of detection (ms)
     * @param out_index Optional output: index where the drone was written
     *                  (set on SUCCESS only). May differ from the previous
     *                  tracked_count_ when the weakest resident was evicted.
     * @param init_sweep_mode When true, mark the drone sweep_mode_active_
     *                        BEFORE update_rssi() so threat classification
     *                        uses the direct RSSI (not the contaminated
     *                        rssi_history_). Sweep-mode creations only.
     * @param classify_drone_type When true, look up the drone type from the
     *                            frequency database (DB-scan creations).
     *                            Sweep-mode creations keep DroneType::UNKNOWN.
     * @return ErrorCode::SUCCESS if added; ErrorCode::BUFFER_FULL when full
     *         and the candidate does not outrank the weakest resident
     *         (a weak one-off detection never displaces a confirmed drone).
     * @pre Mutex must be held (LockOrder::DATA_MUTEX)
     */
    [[nodiscard]] ErrorCode add_tracked_drone_internal(
        FreqHz frequency_hz,
        RssiValue rssi_dbm,
        SystemTime timestamp_ms,
        size_t* out_index = nullptr,
        bool init_sweep_mode = false,
        bool classify_drone_type = true
    ) noexcept;

    /**
     * @brief Internal: Remove stale drones
     * @note Called by remove_stale_drones() with mutex held
     * @param current_time Current system time
     * @pre Mutex must be held (LockOrder::DATA_MUTEX)
     */
    void remove_stale_drones_internal(SystemTime current_time) noexcept;

    /**
     * @brief Internal: Determine drone type from frequency
     * @param frequency Frequency to analyze
     * @return Drone type
     * @pre Mutex must be held (LockOrder::DATA_MUTEX)
     * @note Uses database_.find_entry() to look up drone type from freqman DB
     */
    [[nodiscard]] DroneType determine_drone_type_internal(FreqHz frequency) const noexcept;

    /**
     * @brief Internal: Validate scan configuration
     * @param config Configuration to validate
     * @return ErrorCode::SUCCESS if valid, error code otherwise
     */
    [[nodiscard]] ErrorCode validate_config_internal(const ScanConfig& config) const noexcept;

    /**
     * @brief Detection-window gate for the ACTIVE sweep window.
     * @param win_idx Active sweep window index (0-3)
     * @param freq    Candidate peak frequency (Hz)
     * @return true if freq may be tracked: either the window has NO active
     *         slot (full-range detection) or freq falls inside an active
     *         [start_hz, end_hz] slot. See DETECTION_WINDOWS_PER_WINDOW.
     * @note Sweep-only concept — normal DB scanning is NOT filtered.
     * @note O(5) integer compare, UI-thread only, no I/O, no allocations.
     * @note Delegates to the pure SweepProcessor::is_detection_window_allowed().
     */
    [[nodiscard]] bool is_detection_window_allowed(uint8_t win_idx, FreqHz freq) const noexcept;

    /**
     * @brief Resolve the detection-range LABEL for a sweep peak frequency
     * @param win_idx Sweep window index (0-3)
     * @param freq_hz Peak frequency in Hz
     * @return Index into RANGE_NAMES (range_names.hpp) of the FIRST active
     *         detection-window slot whose range contains freq_hz; 0 when no
     *         slot matches (→ drone list shows the plain type string).
     * @note Sweep-only — mirrors the MHz-window gate semantics (same active
     *       rule, same inclusive bounds, MHz resolution matching the SWP UI).
     * @note O(5) integer compare, UI/scanner thread only, no I/O, no heap.
     */
    [[nodiscard]] uint8_t resolve_det_win_label_internal(uint8_t win_idx, FreqHz freq_hz) const noexcept;

    /**
     * @brief Multi-peak spectrum shape analysis for detecting independent signals
     * @param spectrum Channel spectrum data (256 bins, 0-255 each)
     * @param out_result Output: array of shape detections (up to MAX_SHAPE_DETECTIONS)
     * @param center_freq Tuned center frequency for bin-to-RF conversion (Hz)
     * @return true if at least one drone-like signal detected
     * @note Finds ALL candidate peaks (CFAR multi-peak or the fixed-threshold
     *       fallback: every bin at/above the Step-3 gate, sorted strongest-
     *       first, NMS'd — same semantics as the sweep loop) and runs the shape
     *       chain on each independently. Critical for detecting multiple FPV
     *       transmitters in the same 20 MHz FFT frame — the old fallback (global
     *       max + two ±5-bin probes) structurally found ONE target per frame at
     *       the default CFARMode::OFF.
     * @note Stack: ≤ ~200 bytes (ShapeDetectionResult + non-CFAR
     *       candidates[12]×8 B + accepted extents[6]×8 B; CFAR branch swaps the
     *       96 B fallback array for a 12 B CFARPeak array) — inside the 512 B
     *       frame budget.
     * @note center_freq MUST be the frequency passed by the caller, NOT current_frequency_.
     *       The scanner thread mutates current_frequency_ concurrently — reading it from
     *       the UI thread causes a torn 64-bit read (non-atomic on Cortex-M4F).
     */
    [[nodiscard]] bool analyze_spectrum_shape_multi(
        const ChannelSpectrum& spectrum,
        ShapeDetectionResult& out_result,
        FreqHz center_freq
    ) noexcept;

    /**
     * @brief Spectrum margin with the sensitive-mode relaxation applied
     * @return spectrum_margin, reduced by 2 (min 1) when sensitive_mode is on
     * @note Single source of truth for the sensitive-mode BASE margin. In
     *       Sens mode this value is the PRE-MEASUREMENT fallback while
     *       no auto_gate_ exists yet (first frame / chain disabled); the
     *       noise-adaptive gate itself (update_auto_gate) clamps 3σ to
     *       [SHAPE_ADAPT_GATE_FLOOR, raw spectrum_margin] — the raw value
     *       is the cap, not this relaxed base (A-5 2026-10). The full
     *       Step 3 gate (including the high-sensitivity scaling) is
     *       shape_gate_margin().
     */
    [[nodiscard]] uint8_t effective_spectrum_margin() const noexcept;

    /**
     * @brief FULL apply_shape_filters Step 3 gate margin (single source of truth)
     * @return effective_spectrum_margin(), scaled UP by rssi_sens/2 when NOT in
     *         sensitive mode and the RSSI threshold sits BELOW the -95 dBm
     *         anchor (RSSI_DETECTION_THRESHOLD_DBM, Sens > 75 — high
     *         sensitivity): the RSSI gate is wide open there, so
     *         shape filters work harder. Sensitive mode opts out of scaling by
     *         design (the user explicitly chose max weak-signal sensitivity).
     * @note SENS ADAPTIVE (sensitive_mode ON): returns the per-frame
     *       noise-adaptive gate measured by update_auto_gate() —
     *       clamp(3σ_IQR, SHAPE_ADAPT_GATE_FLOOR, spectrum_margin) —
     *       or effective_spectrum_margin() while no measurement exists yet
     *       (auto_gate_ == 0 sentinel: first frame / chain disabled). Never
     *       stricter than the user's raw value (SHAPE_ADAPT_* contract #1;
     *       A-5: raw cap, not the relaxed Mar−2 base — the old base
     *       collapsed the clamp to [8, 8] at defaults).
     * @note Shared by apply_shape_filters() Step 3, the normal-mode secondary
     *       candidate gate, the sweep fixed-threshold candidate gate, and the
     *       TBD narrowband guard's width elevation anchor. Keeping all four on
     *       this one value guarantees that any peak which would pass Step 3 is
     *       measured by Step 4 at its exact threshold, and every peak below
     *       the gate (the TBD domain) gets the same elevation floor.
     * @note Overflow-safe: base <= 200 (settings clamp), scaling <= +15.
     */
    [[nodiscard]] uint8_t shape_gate_margin() const noexcept;

    /**
     * @brief SINGLE AUTHOR of the Step-3 gate arithmetic (lock-free core).
     * @param apply_prefilter_cap true  → also fold in SHAPE_ADAPT_PREFILTER_CAP
     *        (the UI-drain prefilter's rule ONLY); false → the detector's own
     *        value, byte-identical to shape_gate_margin().
     * @return The effective Step-3 gate; never 0 for a valid config.
     * @pre  The caller is on the scanner/UI-drain thread. DATA_MUTEX is held
     *       by the TryLock wrappers, or already held by the caller
     *       (shape_gate_margin()). This function must NOT take the mutex:
     *       ChibiOS fast mutexes are not recursive and every in-frame caller
     *       already owns it — a lock here is a self-deadlock.
     * @note Replaces the full-gate copies that lived in shape_gate_margin()
     *       and shape_gate_margin_try(); the BASE stays in
     *       effective_spectrum_margin() (its documented single source of
     *       truth) and is CALLED from here. Their comments used to say
     *       "any change there MUST be mirrored here" — manual mirroring is
     *       exactly how the prefilter cap leaked into the display read
     *       (audit DE-1).
     * @note Stack: ~12 B. SRAM: 0. Flash: ~90 B. No heap, no FP.
     */
    [[nodiscard]] uint8_t shape_gate_core(bool apply_prefilter_cap) const noexcept;

    /**
     * @brief Measure this frame's noise-adaptive Step-3 gate (Sens mode).
     * @param cells Caller's Step-1 scratch buffer holding this frame's usable
     *        bins (spectrum_sort_buf_ for DB / sweep_usable_buf_ for sweep) —
     *        the SAME cell set Step 1 fed to select_shape_floors(), already
     *        permuted by its quickselect. Quickselect is destructive but
     *        MULTISET-preserving, so p75 computed here is byte-identical to
     *        a p75 over the pristine extraction — the refill this function
     *        used to make from spectrum.db (~236 redundant bin reads per
     *        SENS frame) is gone.
     * @param count Number of cells in `cells` (usable-bin count).
     * @param noise_floor This frame's p25 shelf (Step 1 output)
     * @note Consumes `cells` in place (one more quickselect partition).
     *       Callers MUST NOT reuse the buffer's ORDER afterwards — both
     *       current callers re-fill it from scratch later (Step 12 kurtosis,
     *       next frame's Step 1), so the contract holds.
     * @note Takes p75 → IQR → 3σ, clamps to
     *       [SHAPE_ADAPT_GATE_FLOOR, spectrum_margin] and stores
     *       auto_gate_. Call immediately AFTER Step 1, i.e. strictly before
     *       this frame's candidate gates / shape chain / TBD anchors read
     *       shape_gate_margin(). sensitive_mode OFF → auto_gate_ = 0 (the
     *       gate code path does not consume it then anyway).
     * @invariant Writer: UI drain thread only (analyze_spectrum_shape_multi,
     *            process_spectrum_sweep) — same thread as every reader,
     *            including shape_gate_margin_try(); plain byte, no atomics.
     * @post auto_gate_ == 0 ⇔ "no measurement" (fallback = user base)
     * Stack: ~20 bytes. SRAM: +1 byte (auto_gate_). No heap, no FP, no locks.
     */
    void update_auto_gate(
        uint8_t* cells,
        size_t count,
        uint8_t noise_floor
    ) noexcept;

    // Forward declaration — full definition in the EMISSION EXTENT section below.
    struct SignalExtent;

    /**
     * @brief Similarity verdict bookkeeping of ONE successful apply_shape_filters() run.
     * @note Records ONLY the SIMILARITY group (Steps 7/9/10/11/12). The
     *       HARD envelope (Steps 3/5/6/6b/6c/8) is a scalar gate that keeps
     *       its early return, so on any path that reaches the publication
     *       point it has already passed by construction — carrying it would
     *       be state with no reader (zero-overhead principle).
     * @note Published ONLY when apply_shape_filters() returns true — the same
     *       success-only contract as out_extent (audit invariant F3).
     * @note ARMING IS INFORMATIVE (audit D-ARM): sim_armed records steps
     *       that both RAN and were structurally capable of REJECTING — a
     *       step whose limit sits in its documented no-op regime (Sharp in
     *       the D5 dead-band 51..100, Flat = 100, Valley with
     *       noise + limit > 255, Sym truncated to a 0 bar) abstains: it
     *       writes neither sim_pass nor sim_armed, so it can never dilute
     *       a real dissent toward the tie-passing threshold 50. Kurtosis
     *       has NO such regime (kurtosis_x10 can reach ≈ −30 while the
     *       clamped limit stays >= 0) and deliberately carries no
     *       capability term — see constants.hpp D-ARM regimes (1)-(5).
     * @note Stack: 4 bytes. SRAM: 0. Flash: ~40 bytes. No FP, no allocation.
     */
    struct ShapeVerdict {
        uint16_t sim_armed{0};  ///< Bitmask of informative, rejecting-capable similarity steps
        uint16_t sim_pass{0};   ///< Subset of sim_armed: steps that agreed

        /**
         * @brief Share of agreeing similarity steps, clamped to 0..100.
         * @return 100 when no similarity step was armed (an empty score is a
         *         full score: nothing disagreed, the hard envelope speaks),
         *         else 100 * popcount(pass) / popcount(armed).
         * @note A-1 FAIL-CLOSED GUARD (2026-10): the empty-set auto-pass
         *       below is only reachable for the Sens-OFF-ACCEPT cases —
         *       apply_shape_filters() (raw fallback) switches sim_armed to
         *       the raw, Sens-OFF-equivalent gate set whenever w-easing
         *       silences a non-empty user configuration, so an empty armed
         *       set HERE means "user gates OFF" or "gates structurally
         *       skipped for this peak", both of which Sens OFF accepts by
         *       the identical ladder. The wideband flat-top that used to
         *       slip through the gate..gate+SLACK band can no longer reach
         *       this return with a phantom 100.
         * @note SINGLE AUTHOR of the ratio — the Step-13 EFFECTIVE-ARMING
         *       test in scanner.cpp consumes this and must never re-derive it.
         * @note DENOMINATOR IS popcount(armed), NEVER the mask VALUE (audit
         *       D-SCORE): sim_armed is a BIT PATTERN, so Sharp|Flat = 0x05.
         *       Dividing by the pattern itself reported 2*100/5 = 40% for a
         *       PERFECT candidate and rejected every multi-armed target in
         *       Sens mode — Sens ON became STRICTER than Sens OFF, the exact
         *       inverse of the feature's purpose.
         * Stack: ~8 bytes (32-bit division result). Flash: ~40 bytes.
         */
        [[nodiscard]] uint8_t similarity_pct() const noexcept {
            // MASK FIRST, COUNT SECOND. Both fields go through SHAPE_SIM_MASK
            // so a stray non-similarity bit written by a future refactor is
            // ignored in BOTH numerator and denominator — the score can be
            // neither inflated nor deflated by one. Early return on the
            // common (no-spoke) path before any arithmetic.
            const uint16_t armed_set =
                static_cast<uint16_t>(sim_armed & SHAPE_SIM_MASK);
            const uint32_t armed_count = __builtin_popcount(armed_set);
            if (armed_count == 0u) return 100u;
            // sim_pass is a subset of sim_armed BY CONSTRUCTION (every setter
            // sits inside its own arming guard), so pass_set <= armed_set and
            // the quotient cannot exceed 100 — the clamp is defense-in-depth.
            const uint16_t pass_set =
                static_cast<uint16_t>(sim_pass & armed_set);
            const uint32_t pct =
                (__builtin_popcount(pass_set) * 100u) / armed_count;
            return static_cast<uint8_t>((pct > 100u) ? 100u : pct);
        }

        /**
         * @brief Sens-mode acceptance test: enough similarity steps agreed.
         * @param min_pct User-tunable threshold (ScanConfig::
         *        shape_sim_threshold_pct, 50..100). DEFAULT 100 = STRICT
         *        AND (audit D-FULL-PASS): every ARMED similarity gate must
         *        agree — a detection can never be registered after passing
         *        only part of the configured gates. Lowering toward 50 is
         *        an explicit dissent opt-in ("majority or tie"), which can
         *        never be STRICTER than the legacy ladder it replaces.
         * @return true when similarity_pct() >= min_pct.
         * @note Implemented THROUGH similarity_pct() so the two can never
         *       drift (floor(p*100/n) >= t  <=>  p*100 >= n*t for n > 0,
         *       n = popcount(armed)).
         */
        [[nodiscard]] bool similarity_ok(uint8_t min_pct) const noexcept {
            return similarity_pct() >= min_pct;
        }
    };

    /**
     * @brief Shared spectrum shape analysis with configurable edge skip.
     * @note Called by process_spectrum_sweep() (the DB multi-peak path calls
     *       apply_shape_filters() directly) to keep ONE implementation of the
     *       filter chain for the sweep loop.
     * @param spectrum 256-bin FFT data
     * @param out_rssi Output: RSSI in dBm if signal detected
     * @param noise_floor Frame's p25 shelf (select_shape_floors) — margin gate
     *        and shape margins.
     * @param width_floor Frame's width-anchor shelf (select_shape_floors):
     *        noise_floor on a clean spectrum, the p10 fallback when the band
     *        is occupied (audit fix W1 — see WIDTH_FLOOR_CONTAM_DELTA_UNITS).
     *        Anchors only the Step-4 walk and the emission extent.
     * @param edge_skip Number of edge bins to skip (FFT_EDGE_SKIP=10 for normal, FFT_EDGE_SKIP_NARROW=6 for sweep)
     * @param out_extent Optional. When non-null and the call returns true,
     *        receives the dedup extent: the UNION of the Step-4 fragment
     *        and the Step-6b emission extent (⊇ both, so every bin Step 4
     *        measured for this emission is covered). Callers use it for
     *        emission dedup (sweep + DB multi-peak).
     * @param reject_edge_clipped When true, Step 6c applies the BOTH-EDGES
     *        rule: an emission is rejected only when it spans the ENTIRE
     *        usable window (>= ~17.8 MHz) — walls on both window boundaries
     *        at the half-power level. Because the walks are DC-gap bounded
     *        (has_dc_gap=true), a single extent can touch only ONE window
     *        wall; the rule therefore BRIDGES the DC gap: the emission must
     *        reach its far wall and its DC-adjacent bin, the opposite
     *        DC-adjacent bin must hold the half-power level, and the whole
     *        opposite sideband must hold it up to its own wall (one
     *        continuous wall-to-wall emission). A single-edge touch (fat FPV
     *        at an unlucky fixed slice phase) never satisfies the bridge and
     *        passes — the documented FPV relaxation; WiFi/BT 20-40+ MHz
     *        satisfies it at EVERY sweep position. DB scan passes false
     *        (VTX drift may sit at the DB window edge BY DESIGN — see
     *        SWEEP_SLICE_BW notes).
     * @param out_verdict Optional. When non-null and the function returns true,
     *        receives the similarity-score bookkeeping (see ShapeVerdict).
     *        Sweep leaves it null: it has no Step-13 arming and no
     *        ShapeDetection to attach the score to, so a local instance
     *        would be state with no reader.
     * @param shape_data Optional. When non-null, the shape chain reads THIS
     *        buffer instead of spectrum.db (the opt-in spatial envelope,
     *        config_.spectrum_envelope_enabled). Must be a 256-bin buffer
     *        whose indices align with spectrum.db. nullptr = legacy raw path
     *        (byte-for-byte). RSSI / raw_peak / frequency still derive from
     *        the RAW peak the caller measured.
     * @return true if drone-like signal detected
     */
    [[nodiscard]] bool analyze_spectrum_shape_impl(
        const ChannelSpectrum& spectrum,
        size_t peak_index,
        uint8_t raw_peak,
        uint8_t noise_floor,
        uint8_t width_floor,
        int32_t& out_rssi,
        size_t edge_skip,
        int32_t total_gain,
        SignalExtent* out_extent = nullptr,
        bool reject_edge_clipped = false,
        ShapeVerdict* out_verdict = nullptr,
        const uint8_t* shape_data = nullptr
    ) noexcept;

    // ------------------------------------------------------------------------
    // EMISSION EXTENT — hysteresis segmentation (where the signal STARTS and
    // ENDS). Diamond fix for MaxW fragmentation: a wideband emission with a
    // peak-dip-peak ripple (WiFi/BT OFDM, overlapping channels) is ONE
    // emission, not N narrow signals.
    // ------------------------------------------------------------------------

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
     * @param noise_floor  Width-anchor shelf the levels are computed from:
     *                     the frame's p25 on a clean spectrum, the p10
     *                     fallback in an occupied band (audit fix W1 —
     *                     apply_shape_filters passes width_floor).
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
     *      peak_margin >= shape_gate_margin() when called from
     *      apply_shape_filters (Step 3 guarantees this). The floor parameter
     *      may be the DEMOTED width-anchor shelf (audit fix W1: p10 in an
     *      occupied band), i.e. <= the p25 shelf the margin was measured
     *      from — every derived level then sits lower, the walk widens and
     *      the trim loosens, which is the intended contaminated-frame
     *      behavior. The trim loops are bounded by peak_idx and never extend
     *      the extent past the peak, and the peak stays >= start_level
     *      because start_level is computed from the same (lower or equal)
     *      floor.
     * @note Stack: ~24 bytes. Flash: ~140 bytes. No allocation, no float, O(n).
     */
    template <typename BinFn>
    [[nodiscard]] SignalExtent emission_extent(
        BinFn&& bin_value,
        size_t peak_idx,
        size_t data_size,
        uint8_t noise_floor,
        uint8_t peak_margin,
        size_t edge_skip,
        bool has_dc_gap
    ) const noexcept {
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

        const uint8_t gate = shape_gate_margin();
        // Trim level: the emission must reach max(gate, −6 dB) = the
        // HALF-POWER start of the hysteresis pair (cont_level <= start_level
        // always: gate > gate/3). For weak peaks (peak_margin ≈ gate)
        // half_power < gate, so this is the Step 3 gate — unchanged legacy
        // behavior; for strong peaks the −6 dB band IS the emission.
        // uint16 arithmetic: noise_floor (<=255) + max(peak_margin/2, gate)
        // (<=200) cannot wrap.
        const uint8_t half_power = static_cast<uint8_t>(peak_margin / 2);
        const uint16_t start_level = static_cast<uint16_t>(noise_floor)
            + ((half_power > gate) ? half_power : gate);
        // Continuation anchor floor: gate/3 keeps weak peaks (peak_margin ≈
        // gate) out of the noise fluctuation band (clamps guarantee gate >= 3,
        // so gate/3 >= 1). The anchor VALUE itself is quarter-power — see the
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
     * @brief Shared 11-step spectrum shape filter chain (Steps 3-11).
     * @param data         Power data buffer (spectrum.db.data())
     * @param peak_idx     Index of detected peak
     * @param raw_peak     Raw power value at peak
     * @param noise_floor  Frame's p25 shelf (select_shape_floors) — drives the
     *                     Step-3 margin, valley/symmetry/flatness margins and
     *                     the Step 6c wall levels.
     * @param width_floor  Frame's width-anchor shelf (select_shape_floors):
     *                     == noise_floor on a clean spectrum, the p10
     *                     fallback when p25 - p10 reaches
     *                     WIDTH_FLOOR_CONTAM_DELTA_UNITS (audit fix W1).
     *                     Anchors ONLY the Step-4 fragment bar and the
     *                     Step-6b emission extent — the two gates whose
     *                     "floor + margin/divisor" elevation collapses onto
     *                     the crest when p25 is the signal.
     * @param out_rssi     Output: RSSI in dBm if signal passes all filters
     * @param edge_skip    Number of edge bins to skip
     * @param has_dc_gap   true = skip FFT DC spike bins (120-135). All current
     *                     callers pass true (raw FFT space); the flag is
     *                     retained so the generic chain may measure any raw
     *                     buffer with or without a DC region.
     * @param total_gain   Current hardware gain for RSSI conversion
     * @param out_extent   Optional. When non-null and the function returns true,
     *                     receives the dedup extent: the UNION of the Step-4
     *                     fragment and the Step-6b emission extent (⊇ both —
     *                     the half-power trim can otherwise cut inside the
     *                     fragment and let a shoulder crest escape dedup).
     *                     Callers use it for emission dedup: multiple crests
     *                     of one wideband emitter must yield ONE detection,
     *                     not N. When the extreme-signal bypass skips
     *                     Step 6/6b, a degenerate peak-only extent is written
     *                     instead (dedup must not over-suppress bypassed signals).
     * @return true if signal passes all shape filters
     * @param out_verdict Optional. When non-null and the function returns true,
     *                     receives the similarity-score bookkeeping (see
     *                     ShapeVerdict). Sens ON evaluates the similarity
     *                     steps in ONE fused pass and combines them by
      *                     shape_sim_threshold_pct; Sens OFF keeps the legacy
     *                     fail-fast ladder and reports 100 by construction
     *                     (sim_pass == sim_armed on any legacy success).
     *                     Written ONLY on a true return (invariant F3).
     * @note Stack: ~0 bytes (all state via parameters).
     * @note Shared by analyze_spectrum_shape_multi() (DB scan, direct calls)
     *       and process_spectrum_sweep() via analyze_spectrum_shape_impl()
     *       (sweep) — ALL MaxW semantics, including the Step 6b
     *       emission-extent check and the Step 6c BOTH-EDGES guard
     *       (sweep-only), are therefore identical in both modes by
     *       construction.
     */
    [[nodiscard]] bool apply_shape_filters(
        const uint8_t* data,
        size_t peak_idx,
        uint8_t raw_peak,
        uint8_t noise_floor,
        uint8_t width_floor,
        int32_t& out_rssi,
        size_t edge_skip,
        bool has_dc_gap,
        int32_t total_gain,
        SignalExtent* out_extent = nullptr,
        bool reject_edge_clipped = false,
        ShapeVerdict* out_verdict = nullptr
    ) const noexcept;

    /**
     * @brief MaxW guard for Track-Before-Detect (TBD) confirmation.
     * @param peak_bin    TBD-confirmed FFT bin (raw 256-bin space)
     * @param data_size   Bin space length (FFT_BIN_COUNT)
     * @param noise_floor Noise floor of the CURRENT frame (25th percentile)
     * @param edge_skip   Edge bins to skip (FFT_EDGE_SKIP normal / NARROW sweep)
     * @return true only if the contiguous elevated width of the emission
     *         around the peak is inside the user band: >= spectrum_min_width
     *         AND <= spectrum_max_width
     * @note TBD integrates power only and never runs apply_shape_filters(),
     *       so a persistent WiFi/BT flat-top rejected by MaxW single-frame was
     *       re-confirmed 3 frames later and tracked as a drone — silently
     *       ignoring the user's MaxW setting with bypass OFF. This guard
     *       re-applies the MaxW width semantics so every detection honors MaxW.
     * @note ENVELOPE width (OR over the whole WaterfallHistory integration
     *       window), NOT current-frame width: a bursty wideband emitter
     *       (WiFi beacons/packets) occupies a wide union of bins across frames
     *       even when each individual frame catches a narrow slice. The old
     *       current-frame check let such emitters through on "narrow-looking"
     *       frames — TBD never looked at where the signal started and where
     *       subsequent peaks re-appeared across the window. Measuring the
     *       envelope closes that escape hatch: narrow stable targets keep a
     *       narrow envelope, wideband emitters do not. Envelope values are a
     *       max over frames, so noise inflation stays inside the same
     *       fluctuation band the MAR anchoring was tuned for (max over 8 frames
     *       of ~2-unit noise sigma stays below the gate/3 anchor elevation).
     * @note SCOPE (2026-12 MAR hard floor): every envelope that reaches this
     *       guard now sits AT or ABOVE the gate — sweep_tbd_effective_threshold
     *       floors the confirm threshold at shelf + max(TBD_MIN_ELEVATION_UNITS,
     *       gate), so the below-gate branches described below (gate/3 anchor
     *       floor, MinW exempt) are reachable only through the gate-0
     *       degenerate path (first-frame sentinel / _try contention). They
     *       stay as defense-in-depth so the guard remains TOTAL for every
     *       input, but the class they were tuned for (below-gate weak-signal
     *       confirmations) is closed by design.
     * @note MAR anchoring preserved (audit fix W2): elevation above the noise
     *       shelf is envelope_peak_margin/2 (Step 6b half-power parity),
     *       FLOORED at shape_gate_margin()/TBD_WIDTH_ANCHOR_GATE_DIV (gate/3)
     *       — TBD peaks sit below the gate, where bare peak_margin/2 (1-3
     *       units) sinks into the noise fluctuation band and MaxW falsely
     *       rejects weak targets. The old gate/2 floor sat ABOVE a weak
     *       flat-top's own plateau, so the walk measured width 1 by
     *       construction and MaxW=2 could never clip it; gate/3 stays above
     *       the fluctuation band (~3.3σ) while reaching the plateau. Peaks at
     *       or above the gate are unchanged (half power dominates).
     * @note MinW parity (FIX, permissive semantics): MinW is applied ONLY to
     *       in-frame targets (envelope peak margin >= shape_gate_margin()).
     *       The single-frame chain measures Step 5 widths only after Step 3
     *       cleared the gate, so applying MinW to below-gate TBD targets
     *       would compare a width walked at a gate-derived elevation anchor
     *       (half power floored at gate/3) against a frame defined at the
     *       gate —
     *       cutting exactly the weak targets TBD exists to find. Below-gate
     *       targets keep the MaxW guard only; persistence (TBD_MIN_FRAMES) +
     *       present-now + the noise-relative confirm floor
     *       (sweep_tbd_effective_threshold) own the noise rejection there.
     * @note TBD-OWNED WIDEBAND GUARD (Step 6c parity, NOT user-configurable):
     *       reject when the walk reached BOTH walls of the peak's OWN sideband
     *       (slice-edge wall + DC-gap wall), i.e. the half-power contour fills
     *       a whole half-window — the largest extent the DC-gap-bounded walk
     *       can ever measure. Step 6c's BOTH-EDGES rule cannot be reused
     *       verbatim: in the TBD domain the DC gap splits any straddling
     *       emission into sideband fragments, so "both slice edges" is
     *       unreachable for a peak confined to one sideband. Reaching a wall
     *       already proves the boundary bin stayed above the walk threshold
     *       (the walk only steps onto bins that passed it), so no extra level
     *       test is needed. A below-gate envelope whose peak sits under the
     *       gate/3 anchor still measures only its core and reaches neither
     *       wall (the weak-signal path stays untouched), while a weak
     *       flat-top with 10 <= margin < gate now walks its real plateau
     *       (audit fix W2).
     * @note Both TBD call sites (DB scan and process_spectrum_sweep) measure
     *       width in RAW BIN space: bin size is identical in both modes
     *       (DB_CAPTURE_RATE_HZ == SWEEP_SLICE_BW, static_assert in
     *       constants.hpp), so MaxW bins mean the same bandwidth everywhere.
     *       The former LG-pixel variant measured the same physical width in a
     *       different unit — unified here.
     * @note Stack: ~20 bytes. Flash: ~80 bytes.
     */
    [[nodiscard]] bool tbd_peak_is_narrowband(
        size_t peak_bin,
        size_t data_size,
        uint8_t noise_floor,
        size_t edge_skip
    ) const noexcept;

    /**
     * @brief Sweep-mode Track-Before-Detect pass (multi-frame weak-signal integrator).
     * @details Extracted from process_spectrum_sweep() so the sweep prefilter can
     *   still offer TBD-reachable frames to the integrator while skipping the
     *   heavy CFAR + 12-step shape chain (see sweep_sensitivity.hpp::
     *   sweep_tbd_frame_reachable). Contains the COMPLETE TBD decision —
     *   window warmth, noise-floored confirm threshold, present-now requirement,
     *   the D5 shape veto and the narrowband guard — so both call sites
     *   (prefilter-cut frame, normal frame with no shape pass) can never
     *   diverge in semantics.
     * @param win_idx            Active sweep window index (tracker/integrator key).
     * @param spectrum           Raw FFT frame (same buffer Step 1 measured).
     * @param center_freq        Tune frequency of THIS frame (bin → Hz mapping).
     * @param f_min, f_max       Sweep range bounds (tracking range gate).
     * @param noise_floor        25th-percentile shelf of THIS frame (Step 1).
     * @param gate               THIS frame's Step-3 gate (the caller's
     *        cfg_margin snapshot — the same value the collect gate and the
     *        shape chain consumed). Floors the confirm threshold at
     *        shelf + max(TBD_MIN_ELEVATION_UNITS, gate): the MAR hard floor
     *        (2026-12) that closes the below-gate admission class — TBD is
     *        an above-gate rescue path only.
     * @param frame_total_gain   Cached LNA+VGA(+RF amp) of THIS frame.
     * @param any_peak_passed_shape Single-frame detection SUCCEEDED in this
     *        frame: the shape chain passed AND the LIVE shape peak cleared
     *        the user RSSI threshold. Byte-equivalent to DB's
     *        signal_detected, which is the only condition under which DB
     *        suppresses TBD. A shape pass that FAILED the RSSI gate must
     *        not set it — that peak was neither tracked nor accepted, so
     *        the integrator keeps its weak-signal vote (parity fix).
     * @param shape_blocked_tbd  A peak cleared the Step-3 gate and failed the
     *        shape chain in this frame — the user's verdict is final.
     * @note Called on the UI thread with the scanner thread stopped (no mutex).
     * @note Stack: ~40 bytes (no recursion, no local buffers, no FP, no heap).
     */
    void sweep_tbd_pass(
        uint8_t win_idx,
        const ChannelSpectrum& spectrum,
        FreqHz center_freq,
        FreqHz f_min,
        FreqHz f_max,
        uint8_t noise_floor,
        uint8_t gate,
        int32_t frame_total_gain,
        bool any_peak_passed_shape,
        bool shape_blocked_tbd
    ) noexcept;

    /**
     * @brief Sweep-mode post-detection: range check, detection-window gate,
     *        Mahalanobis gate, and drone tracking.
     * @param win_idx         Active sweep window index (0-3)
     * @param peak_freq       Detected peak RF frequency (Hz)
     * @param peak_rssi       Value to RECORD (dBm) — the median-smoothed peak
     *                        (clamped to ±SWEEP_MEDIAN_CLAMP_DB around the
     *                        live measurement). Feeds statistics, threat
     *                        classification and the Mahalanobis model ONLY.
     * @param gate_rssi       Value to JUDGE (dBm) — the LIVE shape/TBD
     *                        measurement, never smoothed. The user RSSI
     *                        threshold is applied to THIS value and to
     *                        nothing else: a smoothed number must never be
     *                        able to drop a peak the live measurement
     *                        admitted (audit: the old internal gate on the
     *                        clamped value had a 6 dB dead band).
     * @param center_freq     FFT slice center frequency for Mahalanobis
     * @param f_min           Sweep range lower bound (0 = use config)
     * @param f_max           Sweep range upper bound (0 = use config)
     * @note Extracted from process_spectrum_sweep to eliminate code duplication
     *       between the raw-FFT and LG-buffer overloads.
     * @note Called from UI thread during sweep (scanner thread stopped, no mutex).
     */
    void apply_sweep_tracking(
        uint8_t win_idx,
        FreqHz peak_freq,
        int32_t peak_rssi,
        int32_t gate_rssi,
        FreqHz center_freq,
        FreqHz f_min,
        FreqHz f_max
    ) noexcept;

    /**
     * @brief Internal: Trigger alert callback if set
     * @param threat_level Threat level to report
     * @note Re-entrant safe via AtomicFlag guard
     * @note Fire ONLY with no lock held (sweep path) or from
     *       deliver_pending_alert() after the lock is released. DB-path
     *       producers must call raise_alert() instead of this function.
     *       The callback (baseband beep request) may busy-wait on a full
     *       queue — doing that under DATA_MUTEX would stall the UI frame.
     */
    void trigger_alert(ThreatLevel threat_level) noexcept;

    /**
     * @brief Stage a threat alert for later delivery (lock-safe path).
     * @param threat_level Threat level to report; strongest level wins
     * @note Called from update_tracked_drone_internal() on BOTH paths: DB
     *       (DATA_MUTEX held) and sweep (no lock). Staging is a plain byte
     *       write — all producers and the consumer run on the UI thread, so
     *       no atomics are required (single-core M4F, no SMP).
     * @note Drained by deliver_pending_alert(): DB after
     *       process_spectrum_message(), sweep at the end of
     *       apply_sweep_tracking(), update_tracked_drones() after unlock.
     * Stack: ~4 bytes (one compare + one store).
     */
    void raise_alert(ThreatLevel threat_level) noexcept;

    // References to dependencies
    DatabaseManager& database_;
    HardwareController& hardware_;

    // Scanner state
    ScannerState state_;

    // Scan configuration
    ScanConfig config_;

    // Fast scanner state (protected by mutex_)
    uint32_t freq_lock_count_{0};              // Frequency lock counter (0-10)
    FreqHz locked_frequency_{0};                // Locked frequency for tracking
    SystemTime track_start_time_{0};           // Tracking start time
    char current_drone_type_[5]{'\0', '\0', '\0', '\0', '\0'};  // All bytes initialized
    bool drone_type_valid_{false};              // Drone type valid flag

    // Scan statistics
    ScanStatistics statistics_;

    // Tracked drones (fixed-size array, no heap allocation)
    std::array<TrackedDrone, MAX_TRACKED_DRONES> tracked_drones_;

    // Number of tracked drones (uint8_t sufficient for MAX_TRACKED_DRONES=25)
    uint8_t tracked_count_;

    // Current scan frequency
    FreqHz current_frequency_;

    // Last sweep frequency for per-frequency median filter reset
    // In sweep mode, the median filter must NOT be reset every frame (useless —
    // never reaches warm state). Instead, only reset when the frequency changes,
    // allowing the filter to accumulate across sweep cycles for the same freq.
    FreqHz last_sweep_freq_{0};

    // Pending detection hysteresis (prevent noise from adding phantom drones)
    FreqHz pending_frequency_{0};
    uint8_t pending_count_{0};

    // SWEEP CONFIRM PENDINGS (audit C1): DB scan requires confirm_count
    // sightings before creating a track; sweep's apply_sweep_tracking
    // previously created drones from a SINGLE shape-passing frame — a
    // one-shot noise spike or transient wideband burst became a tracked
    // threat with an immediate alert. These slots mirror the DB primary
    // pending but are keyed per-frequency (sweep sees up to
    // CFAR_MAX_CONCURRENT_PEAKS peaks per frame at once) with a 4-bin
    // tolerance (~312 kHz — covers the documented 1-3 bin inter-cycle
    // peak drift, far below the 10 MHz tracker merge radius so two
    // distinct emitters count independently). Existing tracks are NEVER
    // gated (updates flow every revisit); only NEW-track creation counts
    // up, exactly like the DB path. Timeout restarts a lone stale
    // sighting instead of confirming it minutes later. A sighting is one
    // VISIT (arrival at a slice center), not one frame: the same-tick
    // drain burst and the first-slice dwell deliver up to 4+ frames at
    // the identical center, so each pending slot records the visit id of
    // its last count and repeat frames of the same visit never increment
    // (audit C1-fix — frame counting would confirm a transient burst
    // within a single tick). Ownership follows the sweep integrator
    // pattern: written lockless from the sweep path (scanner thread
    // stopped), reset under DATA_MUTEX.
    // SRAM: slots 8x8 + 8x4 + 8x1 + 8x4 = 136 B + visit key 8 + 4 = 148 B
    // (FreqHz is 8 bytes — an earlier note said 104 B).
    static constexpr size_t SWEEP_CONFIRM_SLOTS = CFAR_MAX_CONCURRENT_PEAKS;
    static constexpr FreqHz SWEEP_CONFIRM_TOL_HZ =
        static_cast<FreqHz>(4) * SWEEP_BIN_SIZE;  // 312_500 Hz
    FreqHz sweep_pending_freq_[SWEEP_CONFIRM_SLOTS]{};
    SystemTime sweep_pending_time_[SWEEP_CONFIRM_SLOTS]{};
    uint8_t sweep_pending_count_[SWEEP_CONFIRM_SLOTS]{};
    uint32_t sweep_pending_visit_[SWEEP_CONFIRM_SLOTS]{};
    // Visit-debounce key: the id bumps whenever the sweep arrives at a
    // different slice center; each slot remembers the id that produced
    // its last count. 0 = no visit seen yet (any center differs).
    FreqHz sweep_confirm_visit_freq_{0};
    uint32_t sweep_confirm_visit_id_{0};

    // Secondary-detection confirm slots (FIX B6: secondaries must confirm
    // stability like the primary path instead of creating tracks instantly;
    // ripples of one frame otherwise become tracks without confirm/TBD/lock).
    // Slots are keyed by bin-quantized DETECTION frequency (2-bin tolerance,
    // ~= 156 kHz at 20 MHz / 256 bins), NOT by CFAR rank position: rank order
    // flips by +-1 dB between frames and would thrash position-keyed pendings
    // forever. The tolerance is deliberately NOT the 10 MHz tracker merge
    // radius — peaks inside one frame must confirm independently. Each slot
    // carries its own arm timestamp: a stale single sighting must not confirm
    // minutes later (mirrors the primary CONFIRM_TIMEOUT_MS window).
    // SRAM: 5 x (8 + 4 + 1) = 65 bytes (FreqHz=uint64_t, SystemTime=uint32_t).
    static constexpr size_t SECONDARY_SLOTS = MAX_SHAPE_DETECTIONS - 1;
    static_assert(SECONDARY_SLOTS > 0, "B6 needs at least one secondary slot");
    FreqHz secondary_pending_freq_[SECONDARY_SLOTS]{};
    SystemTime secondary_pending_time_[SECONDARY_SLOTS]{};
    uint8_t secondary_pending_count_[SECONDARY_SLOTS]{};

    // Valley dual-peak guard (FIX B5 narrow skip: at most one narrow extra
    // ridge with a dip between ridges still counts as "dual peak").
    // Flash: 1 byte. A WiFi flat-top (dozens of hot bins, no dip) no longer
    // skips the valley check; FPV video+audio subcarrier (two narrow ridges
    // with a dip) still does.
    static constexpr uint8_t DUAL_PEAK_MAX_RUN_BINS = 6;

    // Valley flank probe window (audit D-VALLEY-PROBE): Step 9 reads up to
    // this many usable bins OUTSIDE the Step-4 fragment on each side and
    // takes the maximum margin (the old probe read ONE bin, so a 1-bin dip
    // at the fragment edge masked an elevated continuation one bin further
    // out — valley passed signals with no valley at all). Window (6) is
    // smaller than CFAR_MIN_PEAK_SEPARATION (10): with the window anchored
    // at the fragment EDGE (not at the peak), a distinct neighbour's PEAK
    // stays outside only while the fragment reaches < 4 bins past its own
    // peak (edge + 6 < peak + 10) — the exact bound and the accepted residue
    // are stated on the audit-M1 assert below. Smooth monotone flanks measure
    // IDENTICALLY to the 1-bin probe (the edge bin is the walk's maximum).
    static constexpr uint8_t VALLEY_PROBE_MAX_BINS = 6;

    // INVARIANT LOCK (audit D-VALLEY-PROBE; claim corrected by audit M1):
    // keeping the probe window strictly shorter than the NMS separation is
    // NECESSARY but NOT sufficient to keep a distinct neighbour's PEAK out of
    // the window — the window is anchored at the fragment EDGE, so a
    // neighbour at >= peak + CFAR_MIN_PEAK_SEPARATION lands inside it whenever
    // the fragment reaches >= (SEPARATION - VALLEY_PROBE_MAX_BINS) = 4 bins
    // past its own peak. That residue is bounded and accepted: the neighbour
    // keeps its own candidate slot (NMS admitted it independently), only
    // flank-height terrain within 6 bins of the edge can vote on THIS
    // emission, Valley defaults to 0 (off), and the worst case is losing one
    // emission of a very close pair — never a silent wideband pass (MaxW/
    // Step 6c still own width). The assert locks the NECESSARY half so a
    // future window/separation tweak cannot widen the probe past NMS at all.
    // Stack: 0. SRAM: 0. Flash: 0.
    static_assert(VALLEY_PROBE_MAX_BINS < CFAR_MIN_PEAK_SEPARATION,
        "VALLEY_PROBE_MAX_BINS must stay below CFAR_MIN_PEAK_SEPARATION: the "
        "probe window must be shorter than the NMS separation (necessary "
        "condition; exact containment bound also needs fragment edge - peak "
        "< SEPARATION - PROBE — see comment above)");

    // RSSI hysteresis state (Schmitt trigger: 2 dB to turn ON, 2 dB easier to stay ON)
    // NORMAL-mode keys — owned by process_spectrum_message(). Sweep mode has
    // its own per-window keys below and MUST NOT touch these (see C2 block).
    bool signal_present_{false};
    FreqHz last_hysteresis_freq_{0};
    static constexpr int32_t RSSI_HYSTERESIS_DB = 2;

    // Sweep-mode per-window integrator state (C2 FIX): the UI round-robin
    // visits up to 4 sweep windows alternately, so a SINGLE shared state
    // (last_sweep_freq_/median/waterfall/hysteresis) is reset on EVERY step
    // whenever >1 window is enabled — median never warms (warm=4), waterfall
    // never accumulates >1 frame, and TBD (needs TBD_MIN_FRAMES frames at the
    // same tuned frequency) NEVER fires in multi-window sweep. Identical
    // center frequencies arriving consecutively from the SAME window therefore
    // no longer reset each other: frequency tolerance is tracked per window.
    //
    // Sensitivity is UNCHANGED in single-window sweep: per-window state for
    // the active window behaves bit-for-bit like the old shared state
    // (same tolerance, same reset policy, same push/accumulate order).
    //
    // Sweep-mode integrator keys — OWNED by process_spectrum_sweep(). The
    // normal-mode keys above (signal_present_/last_hysteresis_freq_) MUST NOT
    // be touched from the sweep path (see C2 block).
    FreqHz last_sweep_freq_per_win_[MAX_SWEEP_WINDOWS]{};
    FreqHz last_hyst_freq_per_win_[MAX_SWEEP_WINDOWS]{};
    // C3 window barrier sentinel: which window last FEED the shared sweep
    // integrators (rssi_median_filter_ / waterfall_history_ /
    // sweep_signal_present_). MAX_SWEEP_WINDOWS = invalid ⇒ "never fed", so the
    // first sweep frame after a mode switch is evaluated with window_changed
    // true (harmless: freq_diff is then huge and the ordinary reset fires).
    // Fires on the FIRST frame after a window switch when that frame's center
    // is within SWEEP_FREQ_TOLERANCE_HZ of this window's OWN key — i.e. the
    // per-window key claims "unchanged" while the shared buffer still holds
    // ANOTHER window's frame. It can NEVER fire mid-pass (this member is
    // updated on that same first frame, so window_changed is false for every
    // later frame of the pass) — the C2 per-window accumulation (drain bursts,
    // first-slice dwell, single-window cross-pass history) is untouched.
    // Equivalent full condition: reset iff (window_changed || freq_diff >
    // tolerance). See the C3 WINDOW BARRIER block in process_spectrum_sweep()
    // for the derivation.
    // Owned by process_spectrum_sweep() only; reset by reset_sweep_integrators()
    // and clear_lock_state(). SRAM: 1 B.
    uint8_t last_sweep_win_idx_{MAX_SWEEP_WINDOWS};
    // Sweep-mode Schmitt presence bit, keyed by (window, slice-step) via the
    // per-window key above. SEPARATE from normal-mode signal_present_: the
    // sweep detection path in this file is RSSI-threshold + tracking (it has
    // no signal_present_-driven gate), so no behavior changes if this bit is
    // ignored by future logic — but the per-window KEY must never collapse
    // back to the shared normal-mode key (see C2 block).
    bool sweep_signal_present_{false};

    // Consecutive missed detections on locked frequency (prevents premature lock-break)
    uint8_t missed_lock_count_{0};

    // Noise blacklist: track force-resume count per frequency
    // If we force-resume from a freq 3+ times without threat upgrade → skip it
    static constexpr size_t MAX_NOISE_ENTRIES = 8;
    struct NoiseEntry { FreqHz freq; uint8_t count; };
    NoiseEntry noise_blacklist_[MAX_NOISE_ENTRIES]{};

    // Last scan time
    SystemTime last_scan_time_;

    // Scanning active flag
    AtomicFlag scanning_active_;

    // Alert callback
    ThreatAlertCallback alert_callback_;

    // Staged threat alert (audit D-ALERT-LOCK): raise_alert() records the
    // strongest level here while DATA_MUTEX may be held; deliver_pending_alert()
    // fires it after unlock. UI-thread-only read/write — plain byte, no atomics.
    // SRAM: 1 byte.
    ThreatLevel pending_alert_{ThreatLevel::NONE};

    // Noise-adaptive Step-3 gate cache (SENS mode, SHAPE_ADAPT_*): written
    // once per frame by update_auto_gate() (UI drain thread), read by
    // shape_gate_margin()/shape_gate_margin_try() on the SAME thread.
    // 0 = no measurement yet (first frame / mode off) → user-base fallback.
    // SRAM: 1 byte.
    uint8_t auto_gate_{0};

    // Mutex for thread safety (LockOrder::DATA_MUTEX)
    mutable Mutex mutex_;

    // State transition control flag
    AtomicFlag state_transition_allowed_;

    // Force-resume flag (set by scanner thread, cleared inside mutex-protected scan cycle)
    AtomicFlag force_resume_flag_;

    // Dwell request flag (set by UI thread on signal detection, consumed by scanner thread)
    AtomicFlag dwell_request_;

    // Dwell cycle counter (persistent across scan cycles, managed by scanner class)
    uint8_t dwell_cycles_{0};

    // Lock timeout tracking (prevents infinite lock on noisy frequencies)
    SystemTime lock_start_time_{0};
    // Reduced from 5000ms to 3000ms — prevents prolonged lock on single frequency
    // when multiple FPV transmitters are present. Scanner returns to scanning
    // after 3s, allowing detection of other peaks in the band.
    static constexpr uint32_t MAX_LOCK_DURATION_MS = 3000;

    // Confirm timeout tracking (prevents waiting forever for confirmations)
    SystemTime confirm_start_time_{0};
    static constexpr uint32_t CONFIRM_TIMEOUT_MS = 5000;  // 5 seconds to gather confirmations

    // Sweep confirm timeout (audit C1): a sweep pass over a wide window
    // (200+ MHz at the gapless pitch) revisits a given slice every ~5-12 s,
    // longer than the DB CONFIRM_TIMEOUT_MS — reusing 5 s would let a lone
    // sighting expire before its own revisit and a real emitter could NEVER
    // confirm on wide sweeps. 30 s tolerates ~3 slow revisit periods while
    // still bounding stale single-sighting memory.
    static constexpr uint32_t SWEEP_CONFIRM_TIMEOUT_MS = 30000;

    // Sort buffer (mutable: used as scratch pad in const methods)
    // Used by analyze_spectrum_shape_multi() for the noise floor and
    // apply_shape_filters() Step 12 for kurtosis — plus the DB TBD block's
    // noise-floor computation (process_spectrum_message), strictly AFTER
    // the shape chain has finished reading it (same thread, sequential).
    static constexpr size_t SPECTRUM_SORT_BUF_SIZE = 256;
    mutable uint8_t spectrum_sort_buf_[SPECTRUM_SORT_BUF_SIZE];

    // SPATIAL ENVELOPE scratch (config_.spectrum_envelope_enabled, default ON).
    // Holds the 3-tap max-of-neighbours envelope of the current frame's 256
    // bins. Written once per frame at the top of process_spectrum_message /
    // process_spectrum_sweep; read by the crest test and apply_shape_filters
    // ONLY when the flag is ON. When OFF this buffer is never touched and the
    // legacy raw path runs byte-for-byte. Same sequential same-thread scratch
    // contract as spectrum_sort_buf_ (no cross-thread sharing).
    // SRAM: 256 bytes (class member, not stack). Flash: 0.
    uint8_t envelope_buf_[256];

    // OS-CFAR sliding-histogram scratch (CFARDetector::find_peaks, OS mode).
    // Zeroed once per frame by CFARDetector::frame_begin(), then maintained
    // incrementally per cut — replaces the legacy per-cut cells[128] buffer
    // + insertion sort with O(1) histogram updates + a cumulative scan.
    // Written/read ONLY on the UI drain thread — the only thread that calls
    // find_peaks (same sequential same-thread contract as envelope_buf_).
    // SRAM: CFAR_HIST_BINS bytes (class member, not stack). Flash: 0.
    uint8_t cfar_hist_buf_[CFAR_HIST_BINS];

    // Lock timeout violation counter (for monitoring and debugging)
    uint32_t lock_timeout_count_{0};

    // Usable bins buffer for process_spectrum_sweep (class member to avoid static in method)
    // (FFT_DC_SPIKE_START - FFT_EDGE_SKIP_NARROW) + (FFT_BIN_COUNT - FFT_EDGE_SKIP_NARROW - FFT_DC_SPIKE_END)
    // = (120 - 6) + (256 - 6 - 136) = 114 + 114 = 228
    static constexpr size_t SWEEP_USABLE_BINS = 228;
    uint8_t sweep_usable_buf_[SWEEP_USABLE_BINS];

    // Alert callback in progress flag (prevents re-entrant calls)
    AtomicFlag alert_callback_in_progress_;

    // MRG merge flag: set by match_and_consolidate_drone_internal() ONLY when
    // at least one entry was actually absorbed into the anchor (the anchor
    // radius set held more than one entry). Cleared by the caller immediately
    // after the call — so the RSSI-variance early return (which happens before
    // the update path completes) cannot leak a stale "merge happened" into the
    // next detection and spuriously block a legitimate threat downgrade.
    bool last_merge_absorbed_{false};

    // EVICT flag: set by add_tracked_drone_internal() when a tracked drone is
    // displaced by a stronger/fresher detection. Consumed (read-and-cleared)
    // by the UI slow tick via get_and_clear_eviction_pending(). SRAM: 1 byte.
    bool eviction_pending_{false};

    // RSSI detector for signal analysis and threat classification
    RSSIDetector rssi_detector_;

    // Peak power from most recent spectrum frame (for timeline display)
    uint8_t last_peak_power_{0};

    // Median filter for RSSI spike rejection (window=7 samples)
    MedianFilter<int32_t, 7> rssi_median_filter_;
    bool median_filter_enabled_{false};

    /**
     * @brief Max deviation (dB) between the sweep median and this frame's
     *        validated shape RSSI before the median is clamped (audit M1).
     * @note 6 dB covers normal per-revisit fading (multipath, AGC) while
     *       bounding the stale-history inflation of a vanished emitter to
     *       one threat-threshold step in most configurations.
     */
    static constexpr int32_t SWEEP_MEDIAN_CLAMP_DB = 6;

    // Neighbor margin checker for anti-false-positive detection
    NeighborMarginChecker neighbor_margin_checker_;

    // Mahalanobis detector for statistical outlier detection (Sweep mode only)
    MahalanobisDetector mahalanobis_detector_;

    /**
     * @brief Consecutive-escalation counters per tracked-drone slot (audit
     *        fix for the staged one-shot escalation bypass).
     * @note A rejected sample that classifies to a HIGHER threat than the
     *       track's current level is accepted only after
     *       MAHALANOBIS_ESCALATION_MIN_CONSECUTIVE such rejections in a
     *       row; on acceptance the model is RE-SEEDed from the sample
     *       (reset + fold — never blended into the stale mean, so an
     *       outlier cannot poison the model). The confirm gate does NOT
     *       gate existing tracks, so without the K-consecutive rule a
     *       one-shot interferer spike could escalate threat in a single
     *       frame; a genuine approach (persistently stronger revisits)
     *       still escalates, keeping the frozen-escalation bug fixed.
     * @note Slot-indexed like tracked_drones_; add_tracked_drone_internal()
     *       resets the counter of a (re)used slot at creation.
     * SRAM: MAX_TRACKED_DRONES x 1 = 25 bytes.
     */
    static constexpr uint8_t MAHALANOBIS_ESCALATION_MIN_CONSECUTIVE = 2;
    std::array<uint8_t, MAX_TRACKED_DRONES> mahalanobis_escalation_count_{};

    // ========================================================================
    // Phase 1: Foundation Detection Enhancements
    // ========================================================================

    /**
     * @brief Temporal spectrum history for multi-frame analysis.
     * @note SRAM: 2,048 bytes (8 frames × 256 bins).
     *       Enables Track-Before-Detect, FHSS detection, Doppler estimation.
     *       Fed by process_spectrum_message() on every detection frame.
     */
    WaterfallHistory waterfall_history_;

    /**
     * @brief Persistent shape-reject veto for Track-Before-Detect (D5 fix).
     * @note 256-bit bitmap (32 B SRAM), one bit per FFT bin. Set wherever a
     *       candidate cleared the margin gate but failed the shape chain
     *       (alongside shape_blocked_tbd / shape_rejected_after_margin);
     *       cleared at EVERY waterfall_history_.reset() site so the veto
     *       lifetime exactly matches the integration window that carries the
     *       rejection evidence. Closes the cross-frame flicker hole: a peak
     *       rejected while above the gate could dip below it in later frames
     *       (per-frame guards then stay false) and TBD would re-confirm it
     *       with width-only validation — silently voiding the user's
     *       Valley/Sharpness/Flatness/Symmetry verdicts.
     * @note O(1) bit ops — zero measurable hot-path cost.
     */
    std::array<uint32_t, FFT_BIN_COUNT / 32> shape_veto_mask_{};

    /**
     * @brief Spectral dither applied by note_shape_veto (bins each side).
     * @note Audit M3: a rejected emission's crest migrates 2-3 bins between
     *       frames (AGC ripple, envelope apex shift); the old ±1 dither
     *       missed the migrating apex and TBD resurrected the same emission
     *       at the un-vetoed bin. ±3 keeps the vetoed span (7 bins) strictly
     *       below the NMS separation, so a distinct neighbour's apex can
     *       never be swallowed by one emission's veto.
     */
    static constexpr uint8_t SHAPE_VETO_DITHER_BINS = 3;
    static_assert((2u * SHAPE_VETO_DITHER_BINS + 1u) < CFAR_MIN_PEAK_SEPARATION,
        "shape-veto dither must stay narrower than CFAR_MIN_PEAK_SEPARATION: "
        "the veto of one emission must never cover a distinct neighbour's apex");

    /**
     * @brief Veto `bin` and its ±SHAPE_VETO_DITHER_BINS neighbours.
     * @note Call ONLY from shape-rejection sites that already passed the
     *       margin gate (same condition as the per-frame guards).
     * @param bin FFT bin (0..FFT_BIN_COUNT-1); out-of-range bits skipped.
     * Stack: ~16 bytes. SRAM: 0. Flash: ~40 bytes (inlined).
     */
    void note_shape_veto(size_t bin) noexcept {
        for (int32_t d = -static_cast<int32_t>(SHAPE_VETO_DITHER_BINS);
             d <= static_cast<int32_t>(SHAPE_VETO_DITHER_BINS); ++d) {
            const int32_t b = static_cast<int32_t>(bin) + d;
            if (b >= 0 && b < static_cast<int32_t>(FFT_BIN_COUNT)) {
                const size_t ub = static_cast<size_t>(b);
                shape_veto_mask_[ub >> 5] |= (1u << (ub & 31u));
            }
        }
    }

    /**
     * @returns true if `bin` carries a shape veto inside the current
     *          waterfall window (see shape_veto_mask_).
     * @param bin FFT bin index; >= FFT_BIN_COUNT yields false (fail-open on
     *            programmer error — the narrowband guard still applies).
     */
    [[nodiscard]] bool shape_vetoed(size_t bin) const noexcept {
        if (bin >= FFT_BIN_COUNT) return false;
        return (shape_veto_mask_[bin >> 5] & (1u << (bin & 31u))) != 0;
    }

    /// @brief Drop all vetoes — MUST be called at every waterfall_history_.reset().
    void clear_shape_veto() noexcept { shape_veto_mask_.fill(0); }

    /**
     * @brief Higher-order statistical analysis (kurtosis + skewness).
     * @note Header-only, no static state. Used in apply_shape_filters() Step 12.
     *       Distinguishes Gaussian noise (kurtosis ≈ 0) from drone signals
     *       (kurtosis > 3) and WiFi flat-top (kurtosis < 0).
     */
    // SpectralKurtosis is stateless — used via static SpectralKurtosis::compute()

    /**
     * @brief Adaptive CFAR threshold based on observed false alarm rate.
     * @note SRAM: ~40 bytes. Auto-tunes threshold to maintain ≤5% false alarm rate.
     *       Prevents threshold from being too high (missed detections) or too low
     *       (false positives) in varying noise environments.
     */
    AdaptiveThreshold adaptive_threshold_;

    /**
     * @brief Track-Before-Detect multi-frame confirmation window (frames).
     * @note Normal (DB) scan: counts frames at the same center frequency.
     *       Sweep mode: counts frames of the same sweep-step dwell (the drain
     *       loop feeds up to 4 frames per tick at one tuned frequency, so the
     *       window warms within a single tick).
     */
    static constexpr uint8_t TBD_MIN_FRAMES = 3;
    // TBD confirm threshold = max(RSSI threshold (Sens), noise_floor +
    // max(TBD_MIN_ELEVATION_UNITS, Step-3 gate)) — the MAR hard floor
    // (2026-12): the vote bar IS the frame's admission bar, so a below-gate
    // target never confirms. ONE derivation, in
    // sweep_sensitivity.hpp::sweep_tbd_effective_threshold(), consumed by the
    // DB confirm gate, the sweep confirm gate and BOTH frame-reachability
    // gates (sweep_tbd_frame_reachable). The historical TBD_THRESHOLD_MARGIN
    // (= 10, "half of spectrum margin") was dead code; that gap is closed by
    // the noise-relative floor in constants.hpp. The narrowband guard's width
    // elevation stays anchored to shape_gate_margin() inside
    // tbd_peak_is_narrowband().

    // P0-2 note: sweep path caches one frame_total_gain per
    // process_spectrum_sweep() call; DB-scan helpers below intentionally keep
    // per-call get_current_total_gain() reads (single peak each, no loop).
    // No cross-frame gain cache — use get_current_total_gain() directly to avoid stale values.
};

} // namespace drone_analyzer

#endif // SCANNER_HPP
