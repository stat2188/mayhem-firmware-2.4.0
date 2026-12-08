#ifndef DRONE_ANALYZER_PUSH_GUARD_HPP_
#define DRONE_ANALYZER_PUSH_GUARD_HPP_

// ============================================================================
// push_guard.hpp — shared, state-preserving feasibility probe for nav.push<T>()
// ============================================================================
//
// WHY THIS EXISTS (RAM audit, see EDA README §18):
//
// Every `nav.push<ViewT>()` bottoms out in `operator new`
// (firmware/common/chibios_cpp.cpp:28) → `chHeapAlloc(0x0, size)` → on
// failure `chDbgPanic("Out of Memory")` → `draw_guru_meditation()`
// (application/debug.cpp). On this target there is NO recovery: the whole
// application is one 64 KB AHB-SRAM arena (LPC43xx_M0.ld, `ram` =
// LD_RAM_SIZE = 64k), `.stacks + .data + .bss` end at `_end`, and
// `_core_init()` (chmemcore.c:65) takes `__heap_base__ = _end` ..
// `__heap_end__ = __ram_end__` as the core bump arena. Static memory and
// heap are therefore the SAME bytes: **every new .bss byte removes one byte
// of heap, and every heap-resident view grows against the same ceiling.**
//
// A view whose `sizeof(T)` no longer fits the largest contiguous block is a
// GUARANTEED hardfault, not a degraded UX. This header converts that
// guarantee into a reportable verdict, and it is the ONE place that is
// allowed to touch the ChibiOS heap on the UI layer (HAL-facing helper; the
// views only ever consume the verdict).
//
// THE TWO STAGES (they fail for OPPOSITE reasons and need opposite fixes):
//
//  STAGE 1 — the view object itself. `new T` needs ONE contiguous block of
//      `sizeof(T)`. Tested with exactly the first-fit walk + `chCoreAlloc`
//      fallback the real `operator new` will run (chheap.c:132), by
//      allocating it and immediately freeing it. NULL ⇒ the push is
//      GUARANTEED to panic.
//  STAGE 2 — the constructor's small pieces. Measured WHILE the view block
//      is held, i.e. in exactly the state the ctor will see, and taken as
//      `chHeapStatus() free-list sum + chCoreStatus()` because small pieces
//      may come from ANY fragment. `chHeapStatus()` alone never sees the
//      core bump region (chheap.c:76 `h_provider`), and it sums fragments, so
//      it must not be used alone for either stage.
//
// The probe is STATE-PRESERVING: the stage-1 block is returned before the
// verdict is used, so the real `new` re-takes it by first fit.
//
// Zero-overhead: `push_budget_for<T>()` is constexpr (a pure `sizeof`), the
// verdict is a 1-byte enum, and nothing is allocated unless a caller runs
// `probe_push_feasible()`.
//
// Stack: ≤ 4 B (two size_t locals) + whatever `snprintf` needs inside
//        `push_verdict_detail()` (caller-owned buffer, ~150 B of newlib-nano
//        frames) — far below the 512 B per-function budget.
// Heap:  0 B of the caller's own; the transient probe block is returned.
// Flash: ~220 B.
//

#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "ch.h"

namespace drone_analyzer {

/**
 * @brief Why a `nav.push<T>()` may not be executed.
 * @note Stored in a uint8_t so a verdict can be passed on the stack for free.
 */
enum class PushVerdict : uint8_t {
    Feasible = 0,        ///< both stages passed
    NoContiguousBlock,   ///< stage 1: sizeof(T) has no free block ⇒ guaranteed panic
    ReserveExhausted,    ///< stage 2: ctor smalls budget not covered
};

/**
 * @brief The two numbers a feasibility decision needs.
 * @note Plain aggregates so the struct can be built in constexpr context and
 *       passed by value without touching the heap.
 */
struct PushBudget {
    uint32_t view_bytes;     ///< sizeof(T): the contiguous block `new` needs
    uint32_t reserve_bytes;   ///< ctor small-pieces budget (children_ growth,
                              ///< transient std::string, label vectors)
};

// ----------------------------------------------------------------------------
// Per-push constructor budgets. These fund the SMALL pieces only — the view
// object itself is stage 1. All values are sums of measured live allocations
// (see the @note on each call site), never guesses.
// ----------------------------------------------------------------------------

/// DroneSettingsView ctor: `View::children_` = one exact 192 B insert of 48
/// pointers (ui_widget.cpp:275) + the transient 52 B path std::string from
/// SettingsFileManager::load() + 8 B block headers ≈ 244 B, rounded to 384 B.
/// STAGE 1 already covers the 4,468 B view block (gdb sizeof, RAM audit: the
/// 400 B original_config_ snapshot and the 384 B settings_ copy were removed).
constexpr uint32_t SETTINGS_PUSH_CTOR_BUDGET_BYTES = 384;

/// DroneSweepView ctor: two `children_` vectors (DroneSweepView ≈ 8 children
/// and SweepWindowView ≈ 19) ≈ 2 × 136 B live, plus the ui::OptionsField
/// option vector of `field_label_slot_` (5 × 32 B + 8 B) = 168 B, plus the
/// remaining caption vectors ≈ 440 B live. 512 B covers it with one
/// growth-step of headroom.
constexpr uint32_t SWEEP_PUSH_CTOR_BUDGET_BYTES = 512;

/// SweepKeypadView ctor (drone_analyzer::SweepKeypadView, sweep_keypad.hpp):
/// v2 embeds 15 SweepKeyCell children, so the ctor heap is the view's
/// `children_` vector: 15 × 4 B, libstdc++ doubles capacity ⇒ 16 × 4 = 64 B
/// payload + 8 B heap header = 72 B. On top of that the push itself grows
/// `NavigationView::view_stack` (emplace_back of a ViewState, gdb sizeof
/// 20 B: unique_ptr 4 + std::function 16): depth 3 → capacity 4 → 8 ⇒
/// 8 × 20 = 160 B + 8 B header = 168 B worst step. 72 + 168 = 240 B; 256 B
/// covers both with headroom. (This budget used to be 256 B for
/// ui::FrequencyKeypadView — 20 child widgets + captions; the replacement
/// keypad is a 612 B view block (gdb sizeof) instead of 2,864 B, so the
/// guard now lets it through in states where the old block was refused.)
constexpr uint32_t KEYPAD_PUSH_CTOR_BUDGET_BYTES = 256;

/// FileLoadView ctor: `file_types` is a `const std::vector<file_assoc_t>`
/// initialized inline in the class (ui_fileman.hpp:78) — one payload block
/// (~5 × 16 B + 8 B header) plus the by-value `std::string filter` (4 chars →
/// SSO, 0 B) and an empty `saved_index_stack`. The directory LISTING itself is
/// built later, in on_show()/push_dir(), from SD I/O — that is a separate,
/// post-push allocation this probe intentionally does NOT cover (it cannot be
/// bounded without knowing the directory size). 512 B covers the ctor.
constexpr uint32_t FILELOAD_PUSH_CTOR_BUDGET_BYTES = 512;

/**
 * @brief Build the budget for pushing @p ViewT — compile-time, zero RAM.
 * @tparam ViewT the view type that `nav.push<ViewT>()` would allocate
 * @param reserve_bytes the ctor small-pieces budget for that view
 * @return aggregate with `sizeof(ViewT)` and the reserve
 * @note Stack: 0 B. Heap: 0 B. Flash: inlined to a constant pool entry.
 */
template <typename ViewT>
constexpr PushBudget push_budget_for(const uint32_t reserve_bytes) noexcept {
    return PushBudget{static_cast<uint32_t>(sizeof(ViewT)), reserve_bytes};
}

/**
 * @brief Run the two-stage probe and return the verdict.
 * @param budget view block + ctor reserve to test
 * @param[out] free_bytes optional: total free bytes (fragments + core bump)
 *             — stage-2 value measured with the view block held, or the
 *             stage-1 value measured with nothing held when the contiguous
 *             block was missing (0 is written only if the query itself
 *             fails) so the caller can print real numbers in BOTH refusal
 *             branches
 * @return Feasible ⇒ `nav.push<>()` can be executed; anything else ⇒ the push
 *         would reach `operator new` and panic, so the caller MUST refuse.
 * @note State-preserving: the stage-1 block is freed before returning, so the
 *       real `new` re-acquires it by first fit (the probe changes no heap
 *       state the push itself would not).
 * @note Stack: ≤ 8 B (`size_t frag_free`, `size_t remaining`). Heap: only the
 *       transient `view_bytes` block, always returned. NO `std::string`,
 *       NO STL container, NO recursion.
 */
inline PushVerdict probe_push_feasible(const PushBudget& budget,
                                       uint32_t* const free_bytes = nullptr) noexcept {
    if (free_bytes != nullptr) {
        *free_bytes = 0;
    }

    // ---- STAGE 1: exactly what operator new will do (chheap.c:132) ----
    void* const probe_block = chHeapAlloc(nullptr, budget.view_bytes);
    if (probe_block == nullptr) {
        // Report the arena's TOTAL free even on a stage-1 refusal: the alert
        // then distinguishes "arena drained" (free ≈ 0) from "arena
        // fragmented" (free ≫ view_bytes but no single block of that size) —
        // those two MEM! causes need opposite fixes. Measured WITHOUT any
        // block held, i.e. in exactly the state the failed `new` saw.
        size_t frag_free = 0;
        (void)chHeapStatus(nullptr, &frag_free);
        if (free_bytes != nullptr) {
            *free_bytes = static_cast<uint32_t>(frag_free + chCoreStatus());
        }
        return PushVerdict::NoContiguousBlock;
    }

    // ---- STAGE 2: measured with the view block held ----
    size_t frag_free = 0;
    (void)chHeapStatus(nullptr, &frag_free);
    const size_t remaining = frag_free + chCoreStatus();

    chHeapFree(probe_block);  // restore the heap to its pre-probe state

    if (free_bytes != nullptr) {
        *free_bytes = static_cast<uint32_t>(remaining);
    }
    // Direction matters: raising a budget refuses MORE often and never makes an
    // infeasible push work. A stage-1 NULL is a GUARANTEED failure, so refusing
    // converts a certain hardfault into a message; a pass is a strong but not
    // absolute promise (another thread could allocate in the window before the
    // push).
    return (remaining >= budget.reserve_bytes) ? PushVerdict::Feasible
                                                : PushVerdict::ReserveExhausted;
}

/**
 * @brief ≤15-char caption for widgets whose text must stay inside SSO.
 * @param v verdict that was returned
 * @return "MEM! no blk" / "MEM! tight" — 11 and 10 chars, both inside the
 *         15-char libstdc++ SSO buffer, so storing them in an existing
 *         `std::string` member allocates NOTHING
 * @note Stack: 0 B. Heap: 0 B. Flash: two string literals.
 */
inline const char* push_verdict_short(const PushVerdict v) noexcept {
    return (v == PushVerdict::NoContiguousBlock) ? "MEM! no blk" : "MEM! tight";
}

/**
 * @brief Full diagnostic line, for the alert strip (`char[40]`, ≤31 chars used).
 * @param buf caller-owned destination (never allocated here)
 * @param cap capacity of @p buf
 * @param v verdict from probe_push_feasible()
 * @param budget budget that was probed
 * @param free_bytes value written by probe_push_feasible(); for
 *        NoContiguousBlock pass the TOTAL free (fragments + core bump) so the
 *        stage-1 refusal also says how much room there actually is — a
 *        "no 4468B block" line alone cannot distinguish "arena empty" from
 *        "arena full of 500B holes" (the two need opposite fixes).
 * @return length that was written (snprintf convention, may exceed @p cap)
 * @note Stack: only `snprintf`'s own frame (~150 B newlib-nano) — no VLA, no
 *       local array: the buffer belongs to the caller so the 512 B budget is
 *       spent exactly once, at the call site that already owns a `char[40]`.
 * @note Heap: 0 B.
 * @note The uint32_t args are cast to `unsigned`: on this toolchain
 *       uint32_t is `unsigned long`, and `-Wformat` flags `%u` against it
 *       (the format warnings this replaced).
 */
inline size_t push_verdict_detail(char* const buf, const size_t cap,
                                  const PushVerdict v, const PushBudget& budget,
                                  const uint32_t free_bytes) noexcept {
    const unsigned need = static_cast<unsigned>(budget.view_bytes);
    const unsigned have = static_cast<unsigned>(free_bytes);
    const unsigned reserve = static_cast<unsigned>(budget.reserve_bytes);
    const int written = (v == PushVerdict::NoContiguousBlock)
        ? std::snprintf(buf, cap, "MEM! no %uB blk, free=%u", need, have)
        : std::snprintf(buf, cap, "MEM! free=%u need=%u", have, reserve);
    return (written < 0) ? 0U : static_cast<size_t>(written);
}

}  // namespace drone_analyzer

#endif  // DRONE_ANALYZER_PUSH_GUARD_HPP_
