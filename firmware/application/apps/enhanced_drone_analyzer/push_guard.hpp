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
/// STAGE 1 already covers the 5,248 B view block.
constexpr uint32_t SETTINGS_PUSH_CTOR_BUDGET_BYTES = 384;

/// DroneSweepView ctor: two `children_` vectors (DroneSweepView ≈ 8 children
/// and SweepWindowView ≈ 19) ≈ 2 × 136 B live, plus the ui::OptionsField
/// option vector of `field_label_slot_` (5 × 32 B + 8 B) = 168 B, plus the
/// remaining caption vectors ≈ 440 B live. 512 B covers it with one
/// growth-step of headroom.
constexpr uint32_t SWEEP_PUSH_CTOR_BUDGET_BYTES = 512;

/// FrequencyKeypadView ctor: one `children_` vector (~20 widgets ≈ 136 B) plus
/// the digit-button std::string captions that miss SSO. 256 B.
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
 * @brief Total heap that is NOT held: free-list sum + untouched core bump.
 * @note `chHeapStatus()` alone only sees blocks already returned by
 *       `chHeapFree()` (chheap.c:250) and never the provider's bump region
 *       (`h_provider = chCoreAlloc`, chheap.c:76), so it reports ~0 whenever
 *       nothing has been freed yet — which is NOT the same as "no memory".
 * @return bytes, 0 on any doubt
 * @note Stack: 8 B. Heap: 0 B (pure read).
 */
inline uint32_t heap_total_free() noexcept {
    size_t frag_free = 0;
    (void)chHeapStatus(nullptr, &frag_free);
    return static_cast<uint32_t>(frag_free + chCoreStatus());
}

// ----------------------------------------------------------------------------
// The pinned push slot — one reservation that serves EVERY guarded push.
// ----------------------------------------------------------------------------
// WHY: STAGE 1 needs ONE contiguous sizeof(T) block. After the UI has been
// running, first fit no longer finds one: the core bump has walked past the
// arena (chCoreAlloc never moves back) and chHeapFree only coalesces blocks
// that are free on BOTH sides, so the leftover is a pile of small fragments.
// The remedy is to take a largest-view-sized block while the heap is still
// virgin (the EDA root view ctor, right after `new DroneScannerUI` carved its
// own block off the same core bump) and HOLD it:
//
//   release  → immediately before a push (after the sub-view teardown, so the
//              block coalesces with its neighbours and becomes the biggest
//              free one) → probe → `new T` first-fits exactly that block
//   acquire  → from the parent's on_show(), right after the child was
//              destroyed and its block returned to the heap
//   acquire  → on a refusal, so the reservation is never silently lost
//   release  → from the root view destructor, giving the bytes back to
//              whoever runs next
//
// One slot covers all four views because their sizes are ordered:
// DroneSettingsView (5,248) >= FrequencyKeypadView (2,864) >= DroneSweepView
// (2,704) >= FileLoadView, so a released 5,248 B block always fits the child
// that is about to be pushed; `bytes` remembers the largest request ever made.
//
// C++17 inline variables: exactly ONE instance program-wide, no guard
// variable, no definition in any .cpp — both TUs that push views see the same
// slot.
namespace push_slot {
inline void* block = nullptr;  ///< pinned heap block, nullptr when released
inline size_t bytes = 0;       ///< size of the block, max ever requested

/**
 * @brief Take the reservation (idempotent) while EDA is the active app.
 * @param need contiguous bytes the next push may require; 0 = "remembered
 *        size", used by the re-acquire paths where the size is not the point
 * @return true if a slot is held (now or already before this call)
 * @note Stack: 0 B. Heap: only the FIRST successful call allocates — every
 *       later call is a null check. The allocation is held, not consumed.
 */
inline bool acquire(const size_t need = 0) noexcept {
    if (need > bytes) {
        bytes = need;
    }
    if (block == nullptr && bytes != 0) {
        block = chHeapAlloc(nullptr, bytes);
    }
    return block != nullptr;
}

/** @brief Hand the reservation back so `new` can take it. Stack/heap: 0 B. */
inline void release() noexcept {
    if (block != nullptr) {
        chHeapFree(block);
        block = nullptr;
    }
}
}  // namespace push_slot

/**
 * @brief Largest single contiguous block allocatable, bounded by @p cap_hint.
 * @param cap_hint upper bound of the search (normally `budget.view_bytes`)
 * @return 0 .. @p cap_hint - 1 — a value < @p cap_hint is exactly the reason
 *         STAGE 1 refused, i.e. the heap is FRAGMENTED rather than exhausted
 * @note Bisection over the REAL allocator: ≤ log2(cap_hint) ≈ 13 alloc+free
 *       pairs, run only inside a failure path (a button press), never in
 *       paint()/ISR.
 * @note State-preserving: every block is returned immediately and
 *       `chHeapFree` coalesces it back with its free neighbours, so the heap
 *       ends byte-identical to where it started. Nothing else allocates in
 *       between: the caller runs on the UI thread with the scanner stopped.
 * @note Stack: 16 B (lo/hi/void*). Heap: one transient block, always returned.
 *       NO recursion (the loop is the iteration), NO STL.
 */
inline uint32_t largest_free_block(const uint32_t cap_hint) noexcept {
    uint32_t lo = 0;
    uint32_t hi = cap_hint;
    while (hi > lo + 1U) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        void* const p = chHeapAlloc(nullptr, mid);
        if (p != nullptr) {
            chHeapFree(p);
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return lo;
}

/**
 * @brief Run the two-stage probe and return the verdict.
 * @param budget view block + ctor reserve to test
 * @param[out] free_bytes optional: stage-2 remaining bytes when STAGE 1
 *             passed, or the TOTAL free bytes when STAGE 1 failed — either
 *             way the caller can print real numbers instead of a guess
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
        // Report what IS there, so the caller can tell "exhausted" (total <
        // view_bytes) from "fragmented" (total >= view_bytes, no single
        // block) — they need opposite fixes and were indistinguishable
        // before ("MEM! no 5248B block" alone never said which).
        if (free_bytes != nullptr) {
            *free_bytes = heap_total_free();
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
 * @brief Full diagnostic line, for the alert strip (`char[40]`, ≤26 chars used).
 *
 * Three forms, because they demand three different fixes:
 *   "MEM! free=%lu need=%lu"  exhausted (total free < sizeof(T)), or STAGE 2
 *   "MEM! blk=%lu need=%lu"   fragmented: total free is there, the largest
 *                             single block (bisection) is not
 * @param buf caller-owned destination (never allocated here)
 * @param cap capacity of @p buf
 * @param v verdict from probe_push_feasible()
 * @param budget budget that was probed
 * @param free_bytes value written by probe_push_feasible()
 * @return length that was written (snprintf convention, may exceed @p cap)
 * @note Stack: only `snprintf`'s own frame (~150 B newlib-nano) — no VLA, no
 *       local array: the buffer belongs to the caller so the 512 B budget is
 *       spent exactly once, at the call site that already owns a `char[40]`.
 * @note Heap: 0 B.
 */
inline size_t push_verdict_detail(char* const buf, const size_t cap,
                                  const PushVerdict v, const PushBudget& budget,
                                  const uint32_t free_bytes) noexcept {
    // %lu + unsigned long, NOT %u: on some toolchains uint32_t is a
    // `long unsigned int` (e.g. the /havoc CI target), where %u is a
    // -Wformat mismatch. unsigned long is >= 32 bits on every C target, so
    // this form is correct everywhere without relying on <inttypes.h>.
    // Worst case "MEM! free=28224 need=5248" = 26 chars <= 31 used, so it
    // always fits both the alert strip (MAX_TEXT_LENGTH 32) and char[40].
    if (v == PushVerdict::NoContiguousBlock) {
        // STAGE 1 failed. Two DIFFERENT causes, two different fixes, so say
        // which one it was instead of only what was missing:
        //   exhausted : total free < sizeof(T) → something really holds it
        //   fragmented: total free >= sizeof(T) but no single block big
        //              enough → find the actual largest block by bisection
        const uint32_t total = (free_bytes != 0U) ? free_bytes : heap_total_free();
        if (total < budget.view_bytes) {
            return static_cast<size_t>(
                std::snprintf(buf, cap, "MEM! free=%lu need=%lu",
                              static_cast<unsigned long>(total),
                              static_cast<unsigned long>(budget.view_bytes)));
        }
        const uint32_t largest = largest_free_block(budget.view_bytes);
        return static_cast<size_t>(
            std::snprintf(buf, cap, "MEM! blk=%lu need=%lu",
                          static_cast<unsigned long>(largest),
                          static_cast<unsigned long>(budget.view_bytes)));
    }
    if (v == PushVerdict::ReserveExhausted) {
        return static_cast<size_t>(
            std::snprintf(buf, cap, "MEM! free=%lu need=%lu",
                          static_cast<unsigned long>(free_bytes),
                          static_cast<unsigned long>(budget.reserve_bytes)));
    }
    return 0U;  // Feasible: callers only format a refusal
}

}  // namespace drone_analyzer

#endif  // DRONE_ANALYZER_PUSH_GUARD_HPP_
