#ifndef DRONE_SCANNER_UI_HPP
#define DRONE_SCANNER_UI_HPP

#include <cstdint>
#include <cstddef>
#include <array>

#include "ui.hpp"
#include "ui_widget.hpp"
#include "ui_receiver.hpp"
#include "ui_rssi.hpp"
#include "message.hpp"
#include "portapack.hpp"
#include "radio_state.hpp"
#include "app_settings.hpp"

#include "drone_types.hpp"
#include "constants.hpp"
#include "gate_line_math.hpp"
#include "shape_gate_logic.hpp"  // ShapeRejectList (detector reject publication)
#include "static_labels.hpp"
#include "slot_counter.hpp"
#include "scanner.hpp"
#include "scanner_thread.hpp"
#include "drone_display.hpp"
#include "sweep_processor.hpp"
#include "settings_manager.hpp"
#include "auto_gain_control.hpp"

namespace drone_analyzer {

enum class BigDisplayColor : int8_t {
    GREY = -2,
    YELLOW = -1,
    GREEN = 0,
    RED = 1
};

class DroneScanner;
class DatabaseManager;
class HardwareController;
struct ScanConfig;

class DroneScannerUI : public ui::View {
public:
    explicit DroneScannerUI(NavigationView& nav) noexcept;
    ~DroneScannerUI() noexcept override;

    DroneScannerUI(const DroneScannerUI&) = delete;
    DroneScannerUI& operator=(const DroneScannerUI&) = delete;

    [[nodiscard]] std::string title() const override {
        // Zero-allocation: function-local static, initialized once on first call.
        // "RSA" = 3 chars fits libstdc++ SSO buffer (15 bytes) — no heap, no per-call copy cost.
        // Base class ui::View declares virtual std::string title() const — return type must match.
        static const std::string t = "RSA";
        return t;
    }
    void paint(Painter& painter) override;
    void focus() override;
    void on_show() override;
    void on_hide() override;

    void show_alert(const char* message, uint32_t duration_ms) noexcept;
    void show_error(ErrorCode error, uint32_t duration_ms) noexcept;

private:

    static constexpr uint16_t BIG_FREQUENCY_X = 4;
    static constexpr uint16_t BIG_FREQUENCY_Y = 1 * 16;
    static constexpr uint16_t BIG_FREQUENCY_WIDTH = 28 * 8;
    // COMPACT frequency readout: 26 px instead of the legacy 52 px (half).
    // BigFrequency derives its glyph scale from the RECT HEIGHT
    // (>= 52 -> full 32x52 slots, else half 16x26), so this single literal
    // halves the widget for THIS app only — ui_search / ui_freqman /
    // ui_scanner all still pass 52 and keep byte-identical rendering.
    // The 26 px band it vacates (rows 42..67) is handed to drone_display_
    // below, i.e. to the scan-window panels (spectrum + per-window
    // waterfalls), NOT to the drone list.
    static constexpr uint16_t BIG_FREQUENCY_H = 26;
    // FLANKING SLOT COUNTERS (rows 16..41, tiling the row around the
    // readout block). BigFrequency paints its 7-slot block centred on
    // screen_width: block_w = 7 * 16 + 4 = 116 px at the compact scale-1
    // band -> the block owns x in [62, 178] of the row (BigFrequency::
    // slot_x in ui_widget.cpp; its full-block erase is bounded to the
    // same band). Everything OUTSIDE that band in the row is free, and
    // the two SlotCounter instances tile it EXACTLY — left [0, 62), right
    // [178, 240) on the 240 px screen — so no pixel of rows 16..41 is
    // ever left unpainted: DroneScannerUI::paint() fills no background
    // and no other widget owns these rows (the disjoint tiling is also
    // what makes paint ORDER between the counters and the readout
    // irrelevant). Assumes screen_width == DISPLAY_WIDTH, the app-wide
    // 240 px contract every DISPLAY_WIDTH rect here already makes.
    static constexpr uint16_t FREQ_BLOCK_W = 7 * 16 + 4;                // 116
    static constexpr uint16_t FREQ_BLOCK_X = (DISPLAY_WIDTH - FREQ_BLOCK_W) / 2;  // 62
    static constexpr uint16_t SLOT_COUNTER_LEFT_W = FREQ_BLOCK_X;       // 62
    static constexpr uint16_t SLOT_COUNTER_RIGHT_X = FREQ_BLOCK_X + FREQ_BLOCK_W; // 178
    static constexpr uint16_t SLOT_COUNTER_RIGHT_W = DISPLAY_WIDTH - SLOT_COUNTER_RIGHT_X;  // 62
    // Display panel: directly under the readout (16 + 26 = 42) and still
    // ending at row 274, the alert strip's top edge — so the alert strip
    // (274..283) and the button row (284..311) do not move.
    static constexpr uint16_t DISPLAY_Y = BIG_FREQUENCY_Y + BIG_FREQUENCY_H;
    static constexpr uint16_t DISPLAY_BOTTOM = 274;
    static constexpr uint16_t DISPLAY_H = DISPLAY_BOTTOM - DISPLAY_Y;
    static constexpr uint16_t DRONE_TYPE_SPACING = 5;
    static constexpr uint16_t DRONE_TYPE_Y_OFFSET = 20;

    static constexpr uint32_t ERROR_DURATION_MS = 3000;

    void construct_objects() noexcept;
    void destruct_objects() noexcept;

    NavigationView& nav_;

    RxRadioState radio_state_{ReceiverModel::Mode::SpectrumAnalysis};

    ui::BigFrequency big_display_;

    // SLOT COUNTERS flanking the readout (rows 16..41, geometry constants
    // above). Green LEFT = tracker slots still free (MAX_TRACKED_DRONES -
    // tracked), red RIGHT = slots occupied by live detections (the
    // scanner's tracked_count_). Theme fg_green / fg_red are the same
    // styles bigdisplay_update() picks for the readout's green/red
    // states, so the row reads as one instrument.
    SlotCounter slot_counter_avail_{
        {0, BIG_FREQUENCY_Y, SLOT_COUNTER_LEFT_W, BIG_FREQUENCY_H},
        Theme::getInstance()->fg_green->foreground,
        static_cast<uint8_t>(MAX_TRACKED_DRONES)};  // all slots free until proven otherwise
    SlotCounter slot_counter_seen_{
        {SLOT_COUNTER_RIGHT_X, BIG_FREQUENCY_Y, SLOT_COUNTER_RIGHT_W, BIG_FREQUENCY_H},
        Theme::getInstance()->fg_red->foreground};  // initial 0: nothing observed yet

    HardwareController* hardware_ptr_{nullptr};
    DatabaseManager* database_ptr_{nullptr};
    DroneScanner* scanner_ptr_{nullptr};
    ScannerThread* scanner_thread_{nullptr};

    // MEM: the gain caption is StaticLabels (Flash), not ui::Labels.
    // ui::Labels would own a std::vector<Label> payload of 1 × 32 B + an 8 B
    // header = 40 B of HEAP grown inside DroneScannerUI's constructor — the
    // 7,888 B block the app's own push has to fund. The caption never changes
    // after construction, so the entry lives in .rodata. Reclaims 40 B of heap
    // and 4 B of sizeof(DroneScannerUI) (pointer+count vs. vector header).
    static constexpr StaticLabels::Entry LABELS_GAINS[] = {
        // 15 chars — exactly the SSO limit the old std::string payload used.
        {{UI_POS_X(0), UI_POS_Y(0)}, "LNA   VGA   AMP", Color::white()},
    };
    StaticLabels labels_{LABELS_GAINS, 1};

    ui::LNAGainField field_lna_{{UI_POS_X(4), 0}};
    ui::VGAGainField field_vga_{{UI_POS_X(11), 0}};
    ui::RFAmpField field_rf_amp_{{UI_POS_X(18), 0}};
    ui::AudioVolumeField field_volume_{{UI_POS_X_RIGHT(2), UI_POS_Y(0)}};
    // "cy" = rssi_decrease_cycles (1..50): seconds without RSSI growth before a
    // tracked drone's threat decays (normal mode); missed full sweep passes
    // before decay in sweep mode (HIGH/CRITICAL get 2xCYC) — see apply_rssi_decay.
    // on_change writes through to the scanner config (get→mutate→set); initial
    // value is pushed from the config at the end of the constructor.
    ui::NumberField field_rssi_dec_cyc_{{UI_POS_X_RIGHT(6), UI_POS_Y(0)}, 2, {1, 50}, 1, ' '};
    // "cy" caption stays ui::Labels: its column is UI_POS_X_RIGHT(9), which
    // reads the RUNTIME extern ui::screen_width (display-width agnostic), so
    // the entry is not a constant expression and cannot live in a constexpr
    // Flash table. Cost: one 1-entry vector = 40 B of heap.
    ui::Labels labels_cyc_{
        {{UI_POS_X_RIGHT(9), UI_POS_Y(0)}, "cy", Color::white()},
    };

    // PRIMARY action button: starts/stops SWEEP scanning (the main mode).
    // When idle, pressing it ALWAYS launches sweep (enter_sweep_mode);
    // when paused mid-sweep it resumes streaming.
    ui::Button button_start_stop_{{UI_POS_X(0), 284, UI_POS_WIDTH(6), 28}, "Start"};
    // DB action button (was "Mode"): starts/stops normal database scan.
    // Pressing it from sweep mode exits sweep and resumes the DB position
    // saved at sweep entry.
    ui::Button button_mode_{{UI_POS_X(7), 284, UI_POS_WIDTH(5), 28}, "DB"};
    ui::Button button_load_{{UI_POS_X(13), 284, UI_POS_WIDTH(4), 28}, "Load"};
    ui::Button button_settings_{{UI_POS_X(18), 284, UI_POS_WIDTH(4), 28}, "Set"};
    ui::Button button_swp_{{UI_POS_X(23), 284, UI_POS_WIDTH(5), 28}, "SWP"};
    // Sweep shelf offset dial (-9..+9 units, default 0) — 2-char NumberField
    // in the 16 px free right of SWP (SWP ends at x=223, field = 224..239),
    // vertically centred in the 28 px button row (y=290..305). Encoder
    // adjusts when focused; "−9".." 9". Biases BOTH the display composite
    // floor and the detector's per-frame p25 shelf
    // (ScanConfig::sweep_shelf_offset) so revealed peaks are also admitted
    // by the relative detection gates. Persisted with the sweep settings.
    ui::NumberField field_shelf_offset_{{UI_POS_X(28), 290}, 2,
        {SWEEP_SHELF_OFFSET_MIN, SWEEP_SHELF_OFFSET_MAX}, 1, ' '};

    FreqHz current_frequency_{0};
    void set_current_frequency_safe(FreqHz freq) noexcept;
    [[nodiscard]] FreqHz get_current_frequency_safe() const noexcept;
    int32_t current_rssi_{RSSI_NOISE_FLOOR_DBM};
    ScannerState current_scanner_state_{ScannerState::IDLE};

    char displayed_drone_type_[MAX_DRONE_TYPE_DISPLAY + 1]{};
    uint32_t drone_type_display_timer_{0};

    // Cache for bigdisplay_update() — skip big_display_.set() when frequency unchanged.
    FreqHz bigdisplay_last_freq_{0};
    BigDisplayColor bigdisplay_last_color_{BigDisplayColor::GREY};

    bool scanning_{false};
    ScanningMode scanning_mode_{DEFAULT_SCANNING_MODE};

    bool alert_active_{false};
    char alert_message_[MAX_TEXT_LENGTH]{};
    uint32_t alert_start_time_{0};
    uint32_t alert_duration_ms_{0};
    // True while the alert/error STRIP (rows 274..283) holds pixels this view
    // painted — paint() erases exactly then, so a repaint for any OTHER
    // reason never costs a fill and a stale message can never outlive its
    // timer (the erase runs on the expiry repaint refresh_ui() raises).
    bool alert_strip_visible_{false};

    bool error_active_{false};
    ErrorCode last_error_{ErrorCode::SUCCESS};
    uint32_t error_start_time_{0};
    uint32_t error_duration_ms_{0};

    ChannelSpectrumFIFO* spectrum_fifo_{nullptr};
    bool initialization_failed_{false};
    bool db_loaded_{false};
    size_t db_entry_count_{0};
    FreqHz last_tuned_freq_{0};  // exact freq radio was tuned to when FFT was captured
    bool skip_next_fft_{false};  // skip first FFT after sweep entry (may be stale)
    // PASS-BOUNDARY COHERENCE (audit F-2): armed at pair_complete right
    // AFTER push_gate_verdicts() hands this pass's verdicts to the display;
    // consumed at the TOP of the next on_sweep_spectrum() (first frame of
    // the NEXT pass, incl. entry-skip ticks) via
    // DroneDisplay::set_gate_overlay_pass_boundary(), so the paint after
    // that frame suppresses the previous pass's markers/lines — while the
    // pass-end paint still shows the final image WITH its own markers.
    // Consumed before every branch: the flag can never be stranded (a
    // leftover after mode exit becomes a redundant no-op on re-entry, where
    // enter_sweep_mode() arms the boundary directly). SRAM: 1 B.
    bool gate_boundary_pending_{false};
    // Contention fallback cache for the EFFECTIVE Step-3 gate: the last non-0
    // value shape_gate_display_try() returned (build_gate_overlay). Used only
    // while the DATA_MUTEX is contended — the raw config value must NOT be the
    // fallback (in Sens mode the detector gates at max(3σ, raw Mar) >= raw
    // Mar, so raw Mar judges LOOSER — never stricter — than the real
    // admission bar). Cold cache (0) → margin_gate 0 → the
    // mirror's Step-3 is SKIPPED (a bar cannot be enforced from data we do
    // not have; the remaining gates still judge) — the documented residual,
    // never a silently-loosened number.
    // ROUND-4: this cache now feeds ONLY the Step-3 judgement in
    // evaluate_candidate_gates. The drawn gate line is anchored per slice
    // (SweepWindow::gate_line), so a contended read at push time can no
    // longer move it — the epoch/staleness defect is gone from the line.
    // SRAM: 1 B.
    uint8_t last_effective_gate_{0};

    // Reusable buffer to prevent stack overflow in message handler
    // ChannelSpectrum is 256 bytes - moved from local stack to BSS
    ChannelSpectrum spectrum_buffer_{};
    // C1 drain scratch: sweep-mode drain-to-newest pops up to 3 stale frames
    // per tick into this BSS buffer (NOT the stack — ~272 bytes). Never read
    // except for the empty-FIFO fallback copy in the frame-sync handler.
    ChannelSpectrum spectrum_discard_{};

    DroneDisplay drone_display_{{0, DISPLAY_Y, DISPLAY_WIDTH, DISPLAY_H}};

    void bigdisplay_update(BigDisplayColor color) noexcept;
    // Slot counters: one shared tracked-count snapshot -> the (available,
    // observed) display pair. The count is a PARAMETER so the 10 Hz slow
    // tick reads the scanner exactly once and the counters and the
    // TRACKING status text can never disagree within a tick.
    void update_slot_counters(size_t tracked_count) noexcept;
    void refresh_ui() noexcept;
    void apply_agc(const uint8_t* spectrum_data) noexcept;
    void on_channel_spectrum(const ChannelSpectrum& spectrum) noexcept;
    void on_retune(FreqHz freq, uint32_t range) noexcept;

    // Band sweep — Looking Glass pattern: stop → process → retune → start
    // COMPOSITE_SIZE, SWEEP_SLICE_BW, MAX_SWEEP_WINDOWS defined in constants.hpp
    // DB frames before the auto-cycle switches to sweep mode. The DB FFT frame
    // is ~16.5 ms (DB_FFT_TRIGGER @ DB_CAPTURE_RATE_HZ), so 200 frames ≈ 3.3 s
    // of DB airtime per cycle — the same rhythm the legacy 2 MHz capture gave
    // (50 × 65.5 ms). Sweep runs one full cycle, then auto-returns to DB scan.
    static constexpr uint8_t DB_SCANS_PER_SWEEP = 200;
    // EACH_BIN_SIZE removed — use SWEEP_BIN_SIZE from constants.hpp instead

    /**
     * @brief Encapsulates all state for a single sweep window (Meyers: replace duplication with data)
     * @note SRAM: composite 240 B + gate verdicts 64 B + 96 B metadata
     *       = 400 B per window (sizeof — probed, see the guard below)
     *       → 1,600 B for MAX_SWEEP_WINDOWS (4).
     * @note Stored in `sweep_[]`, a member of this view — and the view itself is
     *       heap-allocated (view_factory.hpp `new T`), so these bytes are heap,
     *       NOT .bss. .bss and the heap share one arena (__heap_base__ = _end),
     *       which is exactly why the composite_env removal (see below) buys the
     *       Settings push its headroom.
     * @see static_assert(SWEEP_ARRAY_BUDGET_BYTES <= ...) below — the enforced
     *      guard against buffer growth here.
     */
    struct SweepWindow {
        uint8_t composite[COMPOSITE_SIZE]{};  // pixel buffer
        // GATE ACTIVITY — this pass's top-K shape-chain verdicts (top-K by
        // margin, deduplicated by chart column). Produced by
        // DroneScannerUI::evaluate_gate_verdicts() on exactly the slices the
        // detector is charged for, handed to DroneDisplay once per pass
        // (push_gate_verdicts) and cleared by reset() at the next pass start.
        // NOTE (RAM audit): the former `composite_env[COMPOSITE_SIZE]` here
        // (960 B across the four windows) is GONE — see the note at the top
        // of drone_scanner_ui.cpp.
        // SRAM: GATE_VERDICTS_PER_WINDOW * sizeof(GateVerdict) + 1 = 65 B
        // per window (260 B total), replacing a 960 B envelope buffer.
        std::array<GateVerdict, GATE_VERDICTS_PER_WINDOW> gate_verdicts{};
        uint8_t gate_verdict_count{0};
        // GATE-LINE ANCHOR — this window's pass-MINIMUM ADMISSION BAR
        // (GateLineAnchor: min over the pass of slice p25 + sweep_shelf_offset
        // + THAT FRAME's effective Step-3 gate, plus the gate that produced
        // it), handed to DroneDisplay with the verdicts (push_gate_verdicts →
        // GateOverlay::line_bar/line_gate). The gate line is drawn AT this
        // bar, i.e. at the lowest detector bar of the pass: min() over the
        // pass makes the line a LOWER bound of every frame's bar, so a peak
        // under the line can never have been admitted.
        // ROUND-4 FIX: the previous anchor was min(shelf) + the gate read at
        // PASS END — two different frames. The gate is noise-adaptive, so a
        // noise rise mid-pass pushed the line above earlier frames' bars and
        // a peak its own Step 3 admitted was painted under the line. Anchoring
        // the SUM before the min removes the epoch mismatch by construction.
        // valid = false until the first evaluated slice of the pass with a
        // KNOWN gate (a contended/unknown gate is dropped, never folded in);
        // the renderer draws NO line while invalid (never guess an anchor).
        // SRAM: 3 B per window (12 B total), inside the 256 B metadata budget.
        GateLineAnchor gate_line{};
        // RAW-MAR THRESHOLD ANCHOR (round-5 B3, a REAL threshold since
        // round-6) — the SAME accumulator
        // with the raw config spectrum_margin standing in for the per-frame
        // gate: min over the pass of (slice p25 + offset + Mar). It feeds
        // GateOverlay::line_bar_raw/line_gate_raw/line_valid_raw, i.e. the
        // cyan THRESHOLD line — the bar nothing is ever admitted under,
        // since the detector's gate is floored at this Mar (it sits at or
        // BELOW gate_line's bar; the gap when drawn shows how much stricter
        // the noise-adaptive gate is than your floor).
        // Observed from the same slices (and the same drained frames) as
        // gate_line, so the two lines are comparable row-for-row; gate == 0
        // (Mar unset) is dropped by the helper exactly as for gate_line.
        // SRAM: 3 B per window (12 B total), inside the 256 B metadata budget.
        GateLineAnchor gate_line_raw{};
        FreqHz f_min{0};
        FreqHz f_max{0};
        FreqHz f_center{0};
        FreqHz f_center_ini{0};
        FreqHz pixel_step_hz{0};
        FreqHz step_hz{0};
        // Cached Hz-per-usable-bin for the progress accumulator
        // (step_hz / FFT_SWEEP_USABLE_BINS, computed once in init(); the
        // per-frame UDIV in process_bins() is the P0-3 hot-path saving).
        FreqHz effective_bin_size{0};
        FreqHz bins_hz_acc{0};
        uint16_t pixel_index{0};
        uint8_t pixel_max{0};

        // ---- RETUNE FRAME BUDGET (replaces the obsolete settle counter) ----
        // Snapshot of `spectrum_fifo_->len()` taken atomically with the retune
        // in retune_sweep_window(), PLUS one for the frame in flight inside the
        // M0 at that instant (the retune straddler). Every frame already queued
        // at the retune instant COMPLETED before it (FIFO pop order == capture
        // completion order), so all of them — and only them — are stale.
        //
        // This replaces the age predicate (sweep_post_retune_action /
        // SWEEP_CLEAN_FRAME_MS) plus the "oldest queued frame is the straddler"
        // assumption. That assumption is FALSE whenever the UI handler spends
        // more than one FFT frame period between its FIFO drain and the retune:
        // every frame completing in that interval lands in the FIFO IN FRONT of
        // the true straddler, so the old code dropped a fully-stale frame and
        // then PROCESSED the mixed-frequency straddler as live. At a round-robin
        // window switch (hundreds of MHz jump) that wrote the previous band's
        // spectrum into the first pixels of the new window and fed it to the
        // detector under the new window's f_min/f_max — the false spike and the
        // false detection at the beginning of the window.
        // SRAM: 1 byte/window.
        uint8_t retune_pending_frames_{0};

        // ---- DETECTOR LOOK BUDGET (window, center, per pass) ----
        // Uniform false-alarm rate across the window: no (window, slice center)
        // may receive more than SWEEP_MAX_DETECTOR_LOOKS_PER_SLICE calls to
        // process_spectrum_sweep() per pass, regardless of FIFO drain depth,
        // handler overrun, or the first-slice double dwell. Composite max-hold
        // is NOT capped — display-only integration stays free.
        // SRAM: 6 bytes/window (uint8 + FreqHz + uint8).
        uint8_t detector_looks_{0};
        FreqHz detector_look_center_{0};
        uint8_t detector_look_win_{0};

        bool enabled{false};
        // First-slice double-dwell latch (bottom-band DISPLAY sensitivity).
        // The window's lowest ~10.6 MHz is covered by ONLY slice 0's upper
        // sideband (no neighbour slice exists below f_min), while every
        // interior frequency is probed by TWO overlapping sidebands per pass.
        // Armed in on_sweep_spectrum(): the first live tick on f_center_ini
        // runs with progress credit as usual, then RETURNS without retuning;
        // the next tick re-visits the same frequency with credit_progress=false
        // (pacing unchanged) and reinforces the composite max-hold.
        // DETECTOR EFFECT: BOUNDED, not doubled — spend_detector_look() charges
        // the SAME per-pass budget as every other slice, so the revisit is
        // refused as soon as SWEEP_MAX_DETECTOR_LOOKS_PER_SLICE looks have
        // accumulated at f_center_ini (the counter does not reset between the
        // two ticks: same window, same center). Consequences, both directions:
        //   - the bottom edge can never run ABOVE the uniform cap, so the dwell
        //     cannot re-create a higher false-alarm rate there (WaterfallHistory
        //     order statistics and TBD_MIN_FRAMES votes are monotone in the
        //     per-pass frame count);
        //   - it can never run BELOW an interior slice either: slice 0 receives
        //     min(tick1 + tick2, cap) while an interior slice receives
        //     min(tick1, cap) under identical FIFO conditions, so slice 0 is
        //     always >= the interior — the dwell keeps its full DISPLAY benefit
        //     (double composite max-hold at the only single-sideband edge)
        //     at zero detector cost.
        // Cleared by reset(). SRAM: 1 bit/window.
        bool first_slice_dwell_done_{false};

        /**
         * @brief Charge one detector integration against this (window, center)
         *        slice's per-pass budget.
         * @param win_idx Sweep window the frame belongs to (active_sweep_idx_).
         * @param center Slice center the frame was captured at (`fft_freq`).
         * @return true  — the caller MAY run process_spectrum_sweep();
         *         false — budget exhausted for this center; composite-only.
         * @note  The key resets on every (window, center) change, so mid-pass
         *        slices and window switches always get a fresh budget; only
         *        REPEATED looks at the same center of the same window are
         *        bounded. Chronological order is preserved: the drain loop
         *        charges before on_sweep_spectrum() for the same tick.
         * @note  Window index is part of the key so two windows whose slice
         *        centers happen to coincide (overlapping ranges) can never
         *        inherit each other's remaining budget.
         * @pre   Called on the UI thread only.
         * Stack: ~4 B. Flash: ~32 B. SRAM: 0. No heap, no FP, no locks.
         */
        [[nodiscard]] bool spend_detector_look(uint8_t win_idx, FreqHz center) noexcept {
            if (center != detector_look_center_ || win_idx != detector_look_win_) {
                detector_look_center_ = center;
                detector_look_win_ = win_idx;
                detector_looks_ = 0;
            }
            if (detector_looks_ >= SWEEP_MAX_DETECTOR_LOOKS_PER_SLICE) {
                return false;
            }
            ++detector_looks_;
            return true;
        }

        /**
         * @brief Derive the gapless sweep pitch and reset the window.
         * @note Contract: step_hz == 0 after init() ⇔ the range is degenerate
         *       (unsweepable after hardware clamps — f_min at the ceiling).
         *       Callers MUST gate enabled via init_sweep_window(), and
         *       on_sweep_spectrum() short-circuits such windows to the normal
         *       pass-completion path (no retune loop, no detection).
         */
        void init(FreqHz start, FreqHz end, FreqHz step = 0) noexcept;
        void reset() noexcept;
        /**
         * @brief Integrate one FFT frame into this window's composite buffer.
         * @param spectrum        256-bin FFT frame from baseband
         * @param credit_progress true  — full path: progress accumulator is
         *                        advanced (freshest frame per tick, via
         *                        on_sweep_spectrum);
         *                        false — display-only integration for the
         *                        extra drained live frames (frame-sync
         *                        handler): composite max-hold is reinforced
         *                        at true RF positions, while pixel_index /
         *                        bins_hz_acc pacing stays one step per retune
         *                        (line_full/freq_covered logic unchanged).
         * @note  Stale (pre-retune) frames never reach this function — the
         *        frame-sync handler drops exactly `retune_pending_frames_` of
         *        them at the TOP of its drain loop, before any live frame is
         *        integrated. There is therefore no discard path left here; the
         *        historical settle counter that used to make this return false
         *        is gone (it could never expire once a retune re-armed it from
         *        inside on_sweep_spectrum — the "never-expires" loop).
         * @note Stack: ~16 bytes (dummy accumulators in the display-only path).
         */
        void process_bins(const ChannelSpectrum& spectrum, bool credit_progress = true) noexcept;
        // NOTE: rendering is never masked — the sweep window is always drawn
        // fully. Detection-window gating is applied in the scanner only
        // (DroneScanner::is_detection_window_allowed()).
    };

    SweepWindow sweep_[MAX_SWEEP_WINDOWS]{};

    bool composite_active_{false};
    bool sweep_auto_mode_{false};
    uint8_t active_sweep_idx_{0};         // 0-3, round-robin index
    uint8_t first_enabled_sweep_idx_{0};  // First enabled window (cycle boundary for decay)
    uint8_t current_pair_{0};             // Current displayed pair index (0 or 2)
    uint8_t db_scan_count_{0};
    FreqHz last_db_frame_freq_{0};        // Capture freq of last processed DB frame (retune-straddle guard)
    AtomicFlag sweep_transition_guard_;   // Prevents concurrent enter/exit
    uint32_t sweep_guard_timestamp_{0};   // Tick when guard was last set (timeout safety)
    AtomicFlag button_debounce_guard_;     // Debounces button_mode_/start_stop rapid taps
    FreqHz last_db_frequency_{0};         // Last DB frequency before sweep
    size_t last_db_index_{0};             // Last DB index before sweep (for exact restore)

    // Cached display state for dirty-checking in update_sweep_pair_display().
    // Avoids calling set_dual_sweep_mode(), set_sweep_range(), set_sweep2_range()
    // every frame when values haven't changed — each call forced DIRTY_ALL/DIRTY_SPEC
    // and triggered full composite+waterfall+drone list repaints at 60 Hz.
    FreqHz last_sweep_range_start_{0};
    FreqHz last_sweep_range_end_{0};
    FreqHz last_sweep2_range_start_{0};
    FreqHz last_sweep2_range_end_{0};
    bool last_dual_sweep_mode_{false};

    void enter_sweep_mode() noexcept;
    void exit_sweep_mode(bool suppress_auto_restart = false) noexcept;
    // display_only=true: integrate into composite WITHOUT detector/AGC/
    // retune (EMPTY-FIFO fallback duplicate fix — the frame was already fed
    // to process_spectrum_sweep in the drain loop; re-feeding doubles TBD
    // votes and median weight). Live path uses display_only=false.
    void on_sweep_spectrum(const ChannelSpectrum& spectrum, bool display_only = false) noexcept;
    void retune_sweep_window(SweepWindow& win, const char* prefix = nullptr) noexcept;
    void update_sweep_pair_display() noexcept;

    /**
     * @brief GATE ACTIVITY producer — mirror the detector's in-frame chain
     *        (Steps 3-11) for this slice's strongest local maxima.
     * @param win        Window the slice belongs to (verdicts are stored here).
     * @param bins       256-bin RAW FFT of the slice (the detector's own
     *                   envelope smoothing is applied inside
     *                   process_spectrum_sweep — that divergence is documented
     *                   with evaluate_candidate_gates).
     * @param slice_freq Slice center the frame was captured at (`fft_freq`).
     * @param detector_rejects THIS frame's mirror-silent detector rejects
     *        (PHASE 3.1 publication from process_spectrum_sweep() — score
     *        combine / Step 12 kurtosis, see shape_gate_logic.hpp): any
     *        stored verdict whose bin matches a record within
     *        SHAPE_REJECT_MATCH_TOL is folded through merge_detector_reject
     *        — one-directional: the publication can only FAIL a candidate
     *        the mirror passed, never clear one the mirror failed.
     * @pre   Called on the UI thread, on exactly the frames for which
     *        spend_detector_look() returned true — same cadence, same budget
     *        as process_spectrum_sweep(), so the list describes exactly the
     *        detector run this call mirrors.
     * @note  Zero-overhead: shape detection OFF (or no candidate above the
     *        frame shelf) ⇒ no chain runs at all.
     * @note  Stack: ~60 B (rank arrays + one GateVerdict). No heap, no FP.
     */
    void evaluate_gate_verdicts(SweepWindow& win, const uint8_t* bins, FreqHz slice_freq,
                                const ShapeRejectList& detector_rejects) noexcept;

    /**
     * @brief Snapshot the shape-chain gate limits the detector is using.
     * @return GateOverlay built from g_workspace_cfg + the scanner's
     *         EFFECTIVE Step-3 margin (shape_gate_display_try — UNCAPPED)
     *         plus the gate_mode that says which law produced it, plus the
     *         per-band line anchor (line_bar/line_gate/line_valid: each
     *         displayed band's pass-MINIMUM admission bar and the gate that
     *         produced it — the altitude the gate line is drawn AT) plus the
     *         round-5 raw-Mar THRESHOLD pair (line_bar_raw/line_gate_raw/
     *         line_valid_raw: the same anchor computed with the raw config
     *         spectrum_margin instead of the per-frame gate — the cyan
     *         "no admission bar sits under this" line; the gate is floored
     *         at this Mar since round-6). 0 in
     *         every field the snapshot cannot determine = that gate is off,
     *         per GateOverlay contract; on margin-gate mutex contention the
     *         CACHED last effective gate is used for the Step-3 judgement
     *         (never the raw config value — at Sens defaults Mar is a CAP,
     *         so raw Mar would judge looser than the detector), while the
     *         LINE itself comes from the per-slice anchor and is therefore
     *         unaffected by contention. A cold cache (no effective gate ever
     *         read) yields 0 = no Step-3, and a pass with no known-gate
     *         slice yields no anchor = no line.
     * @note  Single source of truth for BOTH consumers: the verdict chain
     *        (evaluate_gate_verdicts) and the renderer (set_gate_overlay →
     *        the Step-3 floor line), so a limit can never be enforced by one
     *        and drawn by the other with different numbers.
     * @note  Cost: one mutex try-lock + 8 byte moves. Stack: ~16 B.
     * @note  Non-const: refreshes last_effective_gate_ (the contention
     *        fallback cache) on every successful read.
     */
    [[nodiscard]] GateOverlay build_gate_overlay() noexcept;

    /**
     * @brief Push the displayed pair's accumulated gate verdicts to DroneDisplay.
     * @note  Call at the pair-completion point, BEFORE reset() clears them.
     *        set_gate_verdicts() repaints only on an actual change, so an
     *        unchanged pass costs a memcmp.
     * @note  Stack: ~0 B — no output array; the two per-window segments are
     *        passed straight to DroneDisplay::set_gate_verdicts(), which
     *        appends band 1 after band 0 in its own member storage. (The
     *        former 128 B std::array<GateVerdict, MAX> merge buffer here
     *        existed only to concatenate them.) No heap.
     */
    void push_gate_verdicts() noexcept;

    [[nodiscard]] uint8_t pair_first(uint8_t idx) const noexcept;

    /**
     * @brief Initialize one sweep window from config and gate its enabled flag.
     * @param idx          Window index (0..MAX_SWEEP_WINDOWS-1, guarded)
     * @param start        Configured range start (Hz)
     * @param end          Configured range end (Hz)
     * @param step         User pitch (ignored — gapless auto-derivation)
     * @param want_enabled Desired enabled state from the workspace config
     * @note DEGENERATE-WINDOW GUARD: SweepWindow::init() leaves step_hz == 0
     *       for unsweepable ranges (f_min clamped to the hardware ceiling).
     *       Enabling such a window would hang the pass (process_frame() is a
     *       no-op, the pass never completes) — it is kept disabled instead so
     *       the pair/round-robin logic skips it. Used by enter_sweep_mode()
     *       and on_show() — the only two init() call sites.
     */
    void init_sweep_window(uint8_t idx, FreqHz start, FreqHz end, FreqHz step, bool want_enabled) noexcept;

    // Latest ChannelStatistics.max_db from baseband (full-bandwidth RSSI)
    int32_t latest_max_db_{RSSI_NOISE_FLOOR_DBM};

    // Reusable buffers for refresh_ui() (class members instead of static locals)
    DisplayData refresh_display_data_{};
    // Drone-list snapshot is built DIRECTLY in refresh_display_data_ via
    // get_display_entries() (compact 48 B entries, filtered during
    // conversion) — the former TrackedDrone refresh_drones_[12] scratch
    // round-trip (~1.9 KB heap) was removed; tracking itself is unaffected.
    char refresh_status_buf_[MAX_TEXT_LENGTH]{};

    /**
     * @brief RF frontend automatic gain controller.
     * @note Analyzes each spectrum frame for saturation/dead bins and adjusts
     *       LNA/VGA/RF amplifiers via hardware_controller. Rate-limited to
     *       prevent gain oscillation. Default OFF — opt-in via ScanConfig.
     */
    AutoGainControl auto_gain_control_{};

    /**
     * @brief Storage layout for message handlers.
     * @note No constructor — members are placement-new'd manually.
     */
    struct HandlerStorage {
        MessageHandlerRegistration spectrum_config;
        MessageHandlerRegistration frame_sync;
        MessageHandlerRegistration retune;
        MessageHandlerRegistration channel_stats;
    };
    // handler_storage_ is explicitly sized to sizeof(HandlerStorage) — guaranteed safe.
    // Prevents DBLREG hard fault via placement new at runtime.
    static_assert(sizeof(HandlerStorage) <= 256, "HandlerStorage unexpectedly large (>256 bytes)");
    // MEMORY BUDGET (RAM-audit guard). The per-window buffers are the largest
    // contiguous RAM block in this view, and this view is heap-allocated
    // (view_factory `new T`) while .bss and the heap share one arena
    // (__heap_base__ = _end) — a buffer grown here is heap the Settings push
    // cannot use. The removed envelope overlay spanned three locations
    // totalling 2,176 B: s_env_scratch[256] (BSS), 4x240 B display
    // persist/render (BSS) and composite_env[240] x 4 right here — this
    // aggregate alone was 1,920 B of it — and it all came straight out of
    // `new DroneSettingsView` (guru meditation "Out of Memory"). Fail the
    // build instead of the Settings tab.
    static constexpr size_t SWEEP_ARRAY_BUDGET_BYTES =
        MAX_SWEEP_WINDOWS * (COMPOSITE_SIZE + GATE_VERDICTS_PER_WINDOW * sizeof(GateVerdict));
    static_assert(SWEEP_ARRAY_BUDGET_BYTES <= 1408,
        "SweepWindow buffers exceed the 1408 B budget — reclaim heap headroom or justify the raise");
    // Whole-struct guard: buffers AND per-window scalars together. The budget
    // above only counts the two intentional arrays, so a future per-frame
    // scratch (the classic regression here: a 240-256 B envelope/lookaside
    // buffer inside SweepWindow) would sail past it. sizeof(SweepWindow) today
    // is 400 B (240 composite + 64 verdicts + 96 metadata) — PROBED, not
    // guessed: an incomplete-type sizeof probe measured 400 B both at HEAD
    // and after round-4/round-5. The eight u64 FreqHz fields drive the
    // alignment, and the two 3-byte GateLineAnchors round-4 added and round-5
    // duplicated (gate_line + gate_line_raw, bar/gate/valid each) landed
    // inside the padding before the first FreqHz, so the total did not move:
    // 400 B before, 400 B after. The
    // 256 B of metadata headroom below is enough for real fields and small
    // enough that re-adding one scratch buffer fails the build.
    static_assert(sizeof(SweepWindow) <=
            COMPOSITE_SIZE + GATE_VERDICTS_PER_WINDOW * sizeof(GateVerdict) + 256,
        "SweepWindow grew >256 B of metadata — likely a scratch buffer crept back in");
    // Coupling pin: the drain cap and the retune-budget clamp are derived from
    // SWEEP_CHANNEL_FIFO_DEPTH in constants.hpp — if the M0 FIFO ever changes
    // size (fifo_k), fail the build here instead of silently under-dropping
    // stale frames (mixed-frequency leak) or over-dropping live ones.
    static_assert(SWEEP_CHANNEL_FIFO_DEPTH == (1u << ChannelSpectrumConfigMessage::fifo_k),
        "SWEEP_CHANNEL_FIFO_DEPTH out of sync with ChannelSpectrumConfigMessage::fifo_k");
    alignas(alignof(HandlerStorage)) uint8_t handler_storage_[sizeof(HandlerStorage)];
    bool handlers_active_{false};

    void register_handlers() noexcept;
    void unregister_handlers() noexcept;

    bool on_touch(const ui::TouchEvent event) override;
    bool baseband_needs_restore_{false};
    bool scanning_needs_restore_{false};
};

[[nodiscard]] DroneScanner& get_scanner_instance() noexcept;
[[nodiscard]] DroneScanner* get_scanner_ptr() noexcept;

// ============================================================================
// Shared workspace buffers (UI-thread only, no concurrency)
// Replaces 5 separate file-level statics (~1,824 B) with 2 shared ones (~728 B)
// Used by DroneSweepView, DroneSettingsView, and DroneScannerUI
// ============================================================================
extern ScanConfig g_workspace_cfg;
extern SettingsStruct g_workspace_settings;

// ============================================================================
// g_workspace_cfg ownership invariant:
//   - UI thread ONLY (message handlers, widget callbacks, keypad lambdas).
//   - The scanner thread NEVER reads g_workspace_cfg: DroneScanner uses its
//     internal config_ guarded by DATA_MUTEX (get_config/set_config).
//   - No locking is therefore needed. Any FUTURE cross-thread access must
//     protect ALL readers AND writers with one consistent lock scheme.
// ============================================================================
} // namespace drone_analyzer

#endif // DRONE_SCANNER_UI_HPP
