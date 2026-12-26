#include "scanner_thread.hpp"
#include "portapack.hpp"
// IWYU: EventDispatcher (run()'s RetuneMessage dispatch) lives here — needed
// by THIS TU only, not by the scanner_thread.hpp interface. Keeping it in
// the header dragged ui_widget/ui_painter/portapack transitively into every
// TU that includes scanner_thread.hpp (drone_scanner_ui and its clients).
#include "event_m0.hpp"

namespace drone_analyzer {

// C4 idle poll period: while scanning is off (the whole sweep pass, view
// transitions) the thread does nothing — a 10 ms poll replaces the old 1 ms
// poll, removing ~1 kHz of scheduler churn at NORMALPRIO+10 with a worst-case
// start latency of 10 ms (invisible for button-press UX) and stop() latency
// (chThdWait) bounded by one poll period.
constexpr uint32_t IDLE_POLL_PERIOD_MS = 10;

ScannerThread::ScannerThread(DroneScanner& scanner) noexcept
    : scanner_(scanner), thread_(nullptr) {
}

ScannerThread::~ScannerThread() noexcept {
    stop();
}

msg_t ScannerThread::static_fn(void* arg) {
    static_cast<ScannerThread*>(arg)->run();
    return 0;
}

void ScannerThread::run() noexcept {
    static RetuneMessage message{};

    while (!chThdShouldTerminate()) {
        if (__atomic_load_n(&scanning_, __ATOMIC_ACQUIRE)) {
            const uint32_t interval_ms = scanner_.get_scan_interval_ms();
            const bool has_interval = (interval_ms > 0);

            ErrorCode err = scanner_.perform_scan_cycle();
            // FREQUENCY LABEL (audit C1, dependency-verified): on_retune()
            // installs this value as the UI's frame label
            // (drone_scanner_ui.cpp on_channel_spectrum), so it MUST be the
            // frequency the hardware is tuned to AFTER this cycle. The old
            // pre-cycle read lagged exactly one hop: get_next_frequency()
            // advances current_frequency_ BEFORE the tune (scanner.cpp:723
            // -> :757), so during dwell N the radio sat on F_N while every
            // frame was labelled F_{N-1} — detections mis-attributed to the
            // previous DB entry, the straddle guard firing on a stale label
            // and a wrong sweep-resume point (drone_scanner_ui.cpp:1792).
            // Non-hop cycles (dwell / PAUSED / force-resume) return the same
            // value as before; a tune failure still sends nothing (err !=
            // SUCCESS). Sole consumer of RetuneMessage: on_retune() —
            // verified by grep; no deadlock (DATA is taken only after
            // perform_scan_cycle released it, same thread, same pattern as
            // the old pre-cycle read).
            ErrorResult<FreqHz> freq_after = scanner_.get_current_frequency();
            if (err == ErrorCode::SUCCESS && freq_after.has_value()) {
                message.freq = static_cast<int64_t>(freq_after.value());
                message.range = 0;
                EventDispatcher::send_message(message);
            }

            // Hop cadence aligned with the M0 spectrum-frame pipeline: every
            // cycle (dwell or not) holds scan_interval_ms (default 50ms -> ~3
            // clean FFT frames per visit at 60fps). Previously, non-dwell hops
            // spun at ~1ms — far faster than M0 produced FFT frames — so frames
            // were blended across two frequencies, pending_count_/freq_lock_count_
            // never accumulated, and RetuneMessages flooded EventDispatcher.
            if (has_interval) {
                chThdSleepMilliseconds(interval_ms);
            } else {
                chThdSleepMilliseconds(1);  // Guard: never busy-loop on interval 0
            }
        } else {
            // Yield to RTOS when not scanning (see IDLE_POLL_PERIOD_MS above)
            chThdSleepMilliseconds(IDLE_POLL_PERIOD_MS);
        }
    }
}

void ScannerThread::start() noexcept {
    if (thread_ == nullptr) {
        thread_ = chThdCreateStatic(
            wa_, sizeof(wa_), NORMALPRIO + 10,
            ScannerThread::static_fn, this);
    }
}

void ScannerThread::stop() noexcept {
    if (thread_ != nullptr) {
        __atomic_store_n(&scanning_, false, __ATOMIC_RELEASE);
        chThdTerminate(thread_);
        chThdWait(thread_);
        thread_ = nullptr;
    }
}

void ScannerThread::set_scanning(bool scanning) noexcept {
    __atomic_store_n(&scanning_, scanning, __ATOMIC_RELEASE);
}

bool ScannerThread::is_scanning() const noexcept {
    return __atomic_load_n(&scanning_, __ATOMIC_ACQUIRE);
}

bool ScannerThread::is_active() const noexcept {
    return thread_ != nullptr;
}

}  // namespace drone_analyzer
