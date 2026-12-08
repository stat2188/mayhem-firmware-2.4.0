#ifndef DRONE_ANALYZER_SWEEP_KEYPAD_HPP_
#define DRONE_ANALYZER_SWEEP_KEYPAD_HPP_

// ============================================================================
// sweep_keypad.hpp — compact modal frequency keypad for the SWP-tab fields
// ============================================================================
//
// WHY THIS EXISTS (RAM audit, EDA README §18):
//
// The push site in drone_sweep_view.cpp used `nav.push<ui::FrequencyKeypadView>()`
// — a 2,864 B view (gdb sizeof) that embeds **20 × ui::Button (120 B each) = 2,400 B**
// (12 digit keys + 8 Save/Load/Clear/unit keys), each Button carrying 4 ×
// std::function + a std::string. It is the largest transient EDA push and the
// allocation that first hits the arena ceiling ("клавиатура во вкладке SWP
// не вызывается" → MEM! / chDbgPanic).
//
// This view owns NO widget children: it draws the same key grid itself in
// paint() and ports the FieldString<4> digit semantics from ui_receiver.hpp
// 1:1, so the value math is bit-identical to the original default "Done MHz"
// button (mhz × 1e6 + sub × 100 Hz, 100 Hz resolution).
//
// @note SRAM: sizeof(SweepKeypadView) = 72 B (gdb-verified after build) vs
//       2,864 B ⇒ **−2,792 B per push**; no children_ growth, no std::string
//       members, no per-key std::function ⇒ ctor heap: 0 B.
// @note Flash: ~700 B (one .cpp).
// @note Dropped from the original: Save/Load (freqman preset round-trips —
//       sweep bounds never used them). Kept: digit grid, ".", "<", Clr, Done,
//       encoder cursor, USB keyboard, touch.
// @note Stack: ≤ 64 B per call (paint builds a 16 B text buffer + Style
//       temporaries) — well under the 512 B per-function budget.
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
     * @note Heap: 0 B (no children_, no std::string). Stack: ≤ 16 B.
     */
    SweepKeypadView(NavigationView& nav, rf::Frequency value) noexcept;

    void paint(ui::Painter& painter) override;

    bool on_encoder(const ui::EncoderEvent delta) override;
    bool on_key(const ui::KeyEvent key) override;
    bool on_keyboard(const ui::KeyboardEvent key) override;
    bool on_touch(const ui::TouchEvent event) override;

    /**
     * @brief Replace the displayed value (used by the ctor).
     * @note Heap: 0 B. Fires NO callback (commit is Done-only).
     */
    void set_value(rf::Frequency new_value) noexcept;

    /** @return current value: mhz × 1e6 + sub × 100 Hz. Stack: 0 B. */
    [[nodiscard]] rf::Frequency value() const noexcept;

   private:
    static constexpr uint8_t DIGIT_KEYS = 12;  ///< grid "123456789<0."
    static constexpr uint8_t CLR_KEY = 12;
    static constexpr uint8_t DONE_KEY = 13;
    static constexpr uint8_t CURSOR_LIMIT = 14;
    static constexpr uint8_t NO_PRESS = 0xFF;

    NavigationView& nav_;

    // FieldString<4> ports (ui_receiver.hpp): 4-char space-padded digit
    // fields. mhz_ = right-justified integer MHz; sub_ = left-entered
    // fractional digits in 100 Hz quanta. field_as_int() reads ' ' as 0.
    char mhz_[4];
    char sub_[4];

    uint8_t cursor_{DONE_KEY};  ///< encoder/keyboard cursor (0..13)
    uint8_t pressed_{NO_PRESS};  ///< key captured on touch Start
    bool sub_field_{false};      ///< "." toggles MHz <-> fractional field
    bool clear_mhz_on_digit_{true};

    [[nodiscard]] int hit_key(int x, int y) const noexcept;
    void press(uint8_t idx) noexcept;
    void type_digit(char c) noexcept;
    void delete_digit() noexcept;
    void toggle_field() noexcept;
    void clear_fields() noexcept;
    void commit_and_pop() noexcept;
    void draw_key(ui::Painter& painter, const ui::Rect& r, const char* label,
                  bool hot) const;
};

}  // namespace drone_analyzer

#endif  // DRONE_ANALYZER_SWEEP_KEYPAD_HPP_
