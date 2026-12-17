#ifndef DRONE_ANALYZER_SLOT_COUNTER_HPP_
#define DRONE_ANALYZER_SLOT_COUNTER_HPP_

// ============================================================================
// slot_counter.hpp — framed two-digit 7-segment counter (EDA readout row)
// ============================================================================
//
// WHAT IT IS: the two counters that flank BigFrequency in rows 16..41 of
// DroneScannerUI — green "available detection slots" on the LEFT, red
// "observed detections" on the RIGHT. Same glyph font as the frequency
// readout (ui::seg::FONT / ui::seg::UNIT — ONE shared table, so the two
// displays can never drift apart), same 16x26 scale-1 slot box, but drawn
// strictly INSIDE its own rect: fill background -> 1 px frame in the
// counter colour -> right-aligned digit pair (tens slot blanked below 10,
// BigFrequency's leading-blank convention), no dot, no screen-centred
// block.
//
// WHY NOT A SECOND BigFrequency: BigFrequency is hard-wired to the
// "GMMM.KKK" frequency format and centres its block on screen_width,
// ignoring its rect x — it cannot be placed, and its full-block erase
// would war with any widget sharing the row. A count is a plain integer;
// this widget is rect-anchored and dot-free, and paints ONLY within its
// rect (fill + frame + <= 2 slots), so the two instances can tile the row
// flanks beside the readout with disjoint pixel ownership.
//
// RENDERING / COST CONTRACT:
//  - No render cache: set() raises dirty only when the value CHANGES, and
//    paint() then redraws the whole 62 x 26 rect. A stable counter costs
//    one uint8 compare per refresh and ZERO SPI transfers.
//  - on_show() forces one repaint when the widget re-enters the paint
//    traversal (covering view popped) — the value may be unchanged but
//    the pixels underneath cannot be trusted (same contract as
//    BigFrequency::on_show()).
//  - Stack in paint(): ~48 B of locals. SRAM: 1 B value + 2 B Color +
//    the base Widget. Flash: ~200 B. No heap, no FP, no locks; UI thread
//    only (fed from DroneScannerUI::update_slot_counters()).
//
// VALUE RANGE: 0..99, clamped in set() (two slots); the scanner feeds
// 0..MAX_TRACKED_DRONES (25), see constants.hpp.
// ============================================================================

#include "ui_widget.hpp"

namespace drone_analyzer {

class SlotCounter : public ui::Widget {
   public:
    /**
     * @param parent_rect Placement rect; the widget paints ONLY inside it.
     * @param foreground Digit + frame colour (green = available, red = seen).
     * @param initial    Initial count (clamped to 0..99) — lets the counter
     *                   start correct even when the ctor's scanner sync is
     *                   skipped by an early return.
     */
    SlotCounter(ui::Rect parent_rect, ui::Color foreground, uint8_t initial = 0) noexcept;

    /**
     * @brief Set the displayed count (clamped to 0..99).
     * @note No-op when unchanged — safe from a 60 Hz loop; dirty is raised
     *       only on a real change (paint is a full self-contained redraw).
     */
    void set(uint8_t value) noexcept;

    void paint(ui::Painter& painter) override;
    void on_show() override;

   private:
    uint8_t value_{0};
    ui::Color foreground_;
};

}  // namespace drone_analyzer

#endif  // DRONE_ANALYZER_SLOT_COUNTER_HPP_
