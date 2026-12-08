#ifndef DRONE_ANALYZER_SWEEP_KEYPAD_HPP_
#define DRONE_ANALYZER_SWEEP_KEYPAD_HPP_

// ============================================================================
// sweep_keypad.hpp — compact modal frequency keypad for the SWP-tab fields
// ============================================================================
//
// WHY THIS EXISTS (RAM audit, EDA README §18):
//
// The push site in drone_sweep_view.cpp used `nav.push<ui::FrequencyKeypadView>()`
// — a 2,864 B view (gdb sizeof) that embeds 20 × ui::Button (120 B each).
// It is the largest transient EDA push and the allocation that first hits the
// arena ceiling ("клавиатура во вкладке SWP не вызывается" → MEM!).
//
// v2 (input correctness + repaint cost):
//
// The first compact revision (72 B, childless, self-drawn) opened but did not
// react on device: its input depended entirely on
// `FocusManager::set_focus_widget(the view itself)`, a path with NO proven
// successful modal in this firmware — every working modal (the original
// FrequencyKeypadView, MenuView) instead focuses a focusable CHILD and lets
// key/encoder/keyboard events bubble child → parent view. A lost focus there
// means encoder + Select are silently swallowed elsewhere ("клавиатура как
// декорация"), and with zero focusable children a direction key let
// FocusManager::update() walk focus out to the status-bar buttons.
//
// This revision adopts the proven mechanism exactly:
//   * 15 embedded SweepKeyCell widgets (14 input keys + 1 value line), the
//     moral equivalent of the original `std::array<Button, 12>` + action row;
//   * `focus()` overrides to `cells_[DONE_KEY].focus()` — same as the
//     original `FrequencyKeypadView::focus() → button_done_mhz.focus()`;
//   * every event bubbles cell → view (cells return false for keys/encoder);
//   * direction keys are consumed by the view (grid cursor moves), so
//     FocusManager::update() never runs and focus cannot escape the keypad;
//   * cells paint THEMSELVES when dirty: one encoder tick repaints 2 cells
//     (~8 kpx) instead of the whole view (~127 kpx) — the old revision's
//     visible input lag;
//   * a 6×6 red marker at the top-right is drawn while focus has NOT landed
//     in this subtree (diagnostic: marker visible ⇒ focus refusal elsewhere).
//
// @note SRAM: one heap block = sizeof(SweepKeypadView) = **612 B** (gdb-measured
//       after build) + 72 B ctor heap (children_ vector, 15 × 4 B + header)
//       = 684 B vs the 2,864 B original ⇒ −2,252 B stage-1 per push; the
//       cells are EMBEDDED members (36 B each), no extra allocation.
// @note Value math ports FieldString<4> semantics 1:1: mhz × 1e6 + sub × 100 Hz.
// @note Dropped vs original: Save/Load (sweep bounds never used them).
// @note Stack: ≤ 64 B per call — well under the 512 B per-function budget.
// @note UI-thread only (paint / input handlers), same contract as every other
//       view pushed by NavigationView.
// ============================================================================

#include <cstdint>
#include <functional>

#include "rf_path.hpp"
#include "ui.hpp"
#include "ui_navigation.hpp"
#include "ui_painter.hpp"
#include "ui_widget.hpp"

namespace drone_analyzer {

class SweepKeypadView;

/**
 * @brief One keypad cell: focus target, touch target and paint unit.
 *
 * Embedded in SweepKeypadView (15 instances, no heap for the objects) —
 * the compact equivalent of the original's ui::Button children. Focusable
 * input cells give FocusManager a grid to walk (direction keys), and their
 * per-widget dirty flags scope repaints to ~8 kpx per encoder tick.
 */
class SweepKeyCell : public ui::Widget {
   public:
    SweepKeyCell() = default;
    // Embedded in a fixed array, never copied — deleting the copy members
    // keeps -Weffc++ quiet about the back-pointer (and documents intent).
    SweepKeyCell(const SweepKeyCell&) = delete;
    SweepKeyCell& operator=(const SweepKeyCell&) = delete;

    /**
     * @param view owning keypad (backs the callbacks)
     * @param cell_id 0..11 digits, 12 Clr, 13 Done, 14 value line
     * @note Sets rect/focusability; the view add_child()s the cell.
     *       Stack: ≤ 8 B. Heap: 0 B.
     */
    void bind(SweepKeypadView& view, uint8_t cell_id) noexcept;

    void paint(ui::Painter& painter) override;
    void on_focus() override;
    bool on_touch(const ui::TouchEvent event) override;

   private:
    SweepKeypadView* view_ = nullptr;
    uint8_t cell_id_ = 0xFF;
};

/**
 * @brief Modal frequency keypad: enter a value, Done fires on_changed + pop.
 *
 * Drop-in replacement for `ui::FrequencyKeypadView` at the EDA SWP push site
 * (same ctor shape, same `on_changed(rf::Frequency)` callback, same value
 * semantics as the original default "Done MHz" button).
 */
class SweepKeypadView : public ui::View {
   public:
    /**
     * @brief Fired with the entered value (100 Hz resolution) on Done,
     *        immediately before `nav.pop()`.
     * @note The EDA closure captures {SweepFieldID, SweepWindowView&} = 8 B,
     *       inside libstdc++'s 8 B inline std::function storage ⇒ zero heap.
     */
    std::function<void(rf::Frequency)> on_changed{};

    /**
     * @param nav   navigation stack the Done button pops back from
     * @param value initial frequency (Hz); rendered as mhz + "." + sub fields
     * @note Heap: 72 B (children_ vector only). Stack: ≤ 16 B.
     */
    SweepKeypadView(NavigationView& nav, rf::Frequency value) noexcept;

    void paint(ui::Painter& painter) override;

    /** @brief Focus the Done cell — mirrors the original `focus()` target. */
    void focus() override;

    /** @brief Records that focus landed in this subtree (diagnostic). */
    void on_focus() override;

    bool on_encoder(const ui::EncoderEvent delta) override;
    bool on_key(const ui::KeyEvent key) override;
    bool on_keyboard(const ui::KeyboardEvent key) override;

    /**
     * @brief Replace the displayed value (used by the ctor).
     * @note Heap: 0 B. Fires NO callback (commit is Done-only).
     */
    void set_value(rf::Frequency new_value) noexcept;

    /** @return current value: mhz × 1e6 + sub × 100 Hz. Stack: 0 B. */
    [[nodiscard]] rf::Frequency value() const noexcept;

   private:
    friend class SweepKeyCell;

    static constexpr uint8_t DIGIT_KEYS = 12;  ///< grid "123456789<0."
    static constexpr uint8_t CLR_KEY = 12;
    static constexpr uint8_t DONE_KEY = 13;
    static constexpr uint8_t VALUE_CELL = 14;  ///< value line + underlines
    static constexpr uint8_t CELL_COUNT = 15;
    static constexpr uint8_t CURSOR_LIMIT = 14;  ///< input keys only (0..13)

    void set_cursor(uint8_t next) noexcept;
    void move_cursor_from_key(ui::KeyEvent key) noexcept;
    void cell_focused(uint8_t cell_id) noexcept;
    void cell_touch_start(uint8_t cell_id) noexcept;
    void cell_touch_end(uint8_t cell_id) noexcept;
    void value_dirty() noexcept;

    void paint_cell(uint8_t cell_id, ui::Painter& painter);
    void draw_key(ui::Painter& painter, const ui::Rect& r, const char* label,
                  bool hot) const;

    void press(uint8_t idx) noexcept;
    void type_digit(char c) noexcept;
    void delete_digit() noexcept;
    void toggle_field() noexcept;
    void clear_fields() noexcept;
    void commit_and_pop() noexcept;

    NavigationView& nav_;

    // FieldString<4> ports (ui_receiver.hpp): 4-char space-padded digit
    // fields. mhz_ = right-justified integer MHz; sub_ = left-entered
    // fractional digits in 100 Hz quanta. field_as_int() reads ' ' as 0.
    char mhz_[4];
    char sub_[4];

    uint8_t cursor_{DONE_KEY};  ///< keyboard/encoder cursor (0..13)
    bool sub_field_{false};      ///< "." toggles MHz <-> fractional field
    bool clear_mhz_on_digit_{true};
    bool focus_landed_{false};   ///< false ⇒ draw the red diagnostic marker

    SweepKeyCell cells_[CELL_COUNT];
};

}  // namespace drone_analyzer

#endif  // DRONE_ANALYZER_SWEEP_KEYPAD_HPP_
