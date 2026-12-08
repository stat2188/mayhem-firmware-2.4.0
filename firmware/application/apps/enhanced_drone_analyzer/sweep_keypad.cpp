#include "sweep_keypad.hpp"

#include <cstring>

#include "theme.hpp"

namespace drone_analyzer {

namespace {

// Key captions — Flash-resident C strings; no std::string anywhere in this
// view (the original spent 12 + 8 ui::Button objects with std::string text_
// members to display these). Sized to SweepKeypadView::DIGIT_KEYS (12).
const char* const kLabels[12] = {
    "1", "2", "3", "4", "5", "6", "7", "8", "9", "<", "0", "."};

// Layout in VIEW-LOCAL coordinates (the view screen origin sits below the
// 16 px status bar, so cell screen_rect() = view screen_pos + these):
//   value line  y 0..40     text y 4, field underlines y 20
//   key grid    y 44..236   3 cols × 4 rows, 48 px high
//   action row  y 244..288  Clr (80 px) | Done (160 px)
constexpr int kGridY = 44;
constexpr int kKeyH = 48;
constexpr int kActionY = 244;
constexpr int kActionH = 44;

/// @return parent-rect of cell `id` (0..11 grid, 12 Clr, 13 Done, 14 value).
ui::Rect cell_rect(const uint8_t id) {
    const int key_w = screen_width / 3;  // 80 px on the 240 px panel
    if (id < 12) {
        return {(id % 3) * key_w, kGridY + (id / 3) * kKeyH, key_w, kKeyH};
    }
    if (id == 12) {
        return {0, kActionY, key_w, kActionH};
    }
    if (id == 13) {
        return {key_w, kActionY, screen_width - key_w, kActionH};
    }
    return {0, 0, screen_width, 40};  // value line + underlines
}

const char* label_for(const uint8_t id) {
    if (id < 12) {
        return kLabels[id];
    }
    return (id == 12) ? "Clr" : "Done";
}

/// Port of FieldString<N>::as_int() (ui_receiver.hpp): positional parse,
/// ' ' reads as 0 — this is what makes "5   " == 5000 for the sub field.
uint32_t field_as_int(const char (&s)[4]) noexcept {
    uint32_t v = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        v = v * 10u + static_cast<uint32_t>(s[i] == ' ' ? 0 : (s[i] - '0'));
    }
    return v;
}

/// Port of FieldString::set(): digits right-justified into the 4 slots.
void field_fill_right(char (&s)[4], uint32_t value) noexcept {
    for (int i = 3; i >= 0; --i) {
        s[i] = static_cast<char>('0' + (value % 10u));
        value /= 10u;
    }
}

/// Port of remove_zeros() forward (remove_leading_zeros).
void strip_leading_zeros(char (&s)[4]) noexcept {
    for (uint8_t i = 0; i < 4 && s[i] == '0'; ++i) {
        s[i] = ' ';
    }
}

/// Port of remove_zeros() reverse (remove_trailing_zeros).
void strip_trailing_zeros(char (&s)[4]) noexcept {
    for (int i = 3; i >= 0 && s[i] == '0'; --i) {
        s[i] = ' ';
    }
}

/// Port of insert_right() for the right-justified (MHz) field.
void insert_mhz_digit(char (&s)[4], const char c) noexcept {
    if (s[3] != ' ') {
        for (uint8_t i = 0; i < 3; ++i) {
            s[i] = s[i + 1];
        }
    }
    s[3] = c;
}

/// Port of insert_right() for the left-entered (sub) field. The original
/// dereferences end() when all 4 slots are full (latent OOB); this port
/// shifts the oldest digit out instead — same visible behavior, no OOB.
void insert_sub_digit(char (&s)[4], const char c) noexcept {
    uint8_t pos = 0;
    while (pos < 4 && s[pos] != ' ') {
        ++pos;
    }
    if (pos == 4) {
        for (uint8_t i = 0; i < 3; ++i) {
            s[i] = s[i + 1];
        }
        pos = 3;
    }
    s[pos] = c;
}

/// Port of delete_digit() for the MHz field: drop the rightmost digit.
void delete_mhz_digit(char (&s)[4]) noexcept {
    for (int i = 3; i > 0; --i) {
        s[i] = s[i - 1];
    }
    s[0] = ' ';
}

/// Port of delete_digit() for the sub field: drop the last entered digit.
void delete_sub_digit(char (&s)[4]) noexcept {
    for (int i = 3; i >= 0; --i) {
        if (s[i] != ' ') {
            s[i] = ' ';
            return;
        }
    }
}

void fill_blank(char (&s)[4]) noexcept {
    for (uint8_t i = 0; i < 4; ++i) {
        s[i] = ' ';
    }
}

}  // namespace

// ---------------------------------------------------------------------------
// SweepKeyCell
// ---------------------------------------------------------------------------

void SweepKeyCell::bind(SweepKeypadView& view, const uint8_t cell_id) noexcept {
    view_ = &view;
    cell_id_ = cell_id;
    // FocusManager's back-gesture collector looks for id == -1; giving each
    // cell its index keeps the keypad cells out of that path (the status-bar
    // back button owns it) and matches the original `button.id = n`.
    id = static_cast<int>(cell_id);
    // The value line is display-only: not focusable, not touchable.
    set_focusable(cell_id != SweepKeypadView::VALUE_CELL);
    set_parent_rect(cell_rect(cell_id));
}

void SweepKeyCell::paint(ui::Painter& painter) {
    if (view_ != nullptr) {
        view_->paint_cell(cell_id_, painter);
    }
}

void SweepKeyCell::on_focus() {
    if (view_ != nullptr) {
        view_->cell_focused(cell_id_);
    }
}

bool SweepKeyCell::on_touch(const ui::TouchEvent event) {
    if (cell_id_ == SweepKeypadView::VALUE_CELL || view_ == nullptr) {
        return false;  // let the event fall through to the view / dispatcher
    }
    switch (event.type) {
        case ui::TouchEvent::Type::Start:
            view_->cell_touch_start(cell_id_);
            return true;  // capture: End always commits this cell (Button parity)
        case ui::TouchEvent::Type::End:
            view_->cell_touch_end(cell_id_);
            return true;
        default:
            return true;  // Move: keep the capture
    }
}

// ---------------------------------------------------------------------------
// SweepKeypadView — construction
// ---------------------------------------------------------------------------

SweepKeypadView::SweepKeypadView(NavigationView& nav,
                                 const rf::Frequency value) noexcept
    : ui::View(),
      nav_(nav) {
    // Focus has two entry points and BOTH are exercised:
    //  * focus() (below) focuses the Done cell — the proven original path
    //    (FrequencyKeypadView::focus → button_done_mhz.focus());
    //  * the view itself is focusable as a recovery target, so a
    //    FocusManager walk can re-enter the keypad instead of sticking on
    //    the status-bar buttons.
    set_focusable(true);

    for (uint8_t i = 0; i < CELL_COUNT; ++i) {
        cells_[i].bind(*this, i);
        add_child(&cells_[i]);
    }

    fill_blank(mhz_);
    fill_blank(sub_);
    set_value(value);
}

void SweepKeypadView::focus() {
    cells_[DONE_KEY].focus();
}

void SweepKeypadView::on_focus() {
    if (!focus_landed_) {
        focus_landed_ = true;
        set_dirty();  // clear the diagnostic marker on the next paint
    }
}

rf::Frequency SweepKeypadView::value() const noexcept {
    return static_cast<rf::Frequency>(field_as_int(mhz_)) * 1000000LL +
           static_cast<rf::Frequency>(field_as_int(sub_)) * 100LL;
}

void SweepKeypadView::set_value(const rf::Frequency new_value) noexcept {
    field_fill_right(mhz_, static_cast<uint32_t>(new_value / 1000000));
    strip_leading_zeros(mhz_);
    field_fill_right(sub_, static_cast<uint32_t>((new_value % 1000000) / 100));
    strip_trailing_zeros(sub_);
    value_dirty();
}

// ---------------------------------------------------------------------------
// Focus / cursor bookkeeping
// ---------------------------------------------------------------------------

void SweepKeypadView::set_cursor(const uint8_t next) noexcept {
    if (next >= CURSOR_LIMIT || next == cursor_) {
        return;
    }
    const uint8_t old = cursor_;
    cursor_ = next;
    // Scoped repaint: only the two affected keys (~8 kpx), not the whole
    // 240×304 view — this is what keeps dial ticks cheap (v1 redrew
    // ~127 kpx per tick and felt dead under the finger).
    cells_[old].set_dirty();
    cells_[next].set_dirty();
}

void SweepKeypadView::cell_focused(const uint8_t cell_id) noexcept {
    if (!focus_landed_) {
        focus_landed_ = true;
        set_dirty();  // clear the diagnostic marker on the next paint
    }
    set_cursor(cell_id);
}

void SweepKeypadView::cell_touch_start(const uint8_t cell_id) noexcept {
    // Touch moves the visual/keyboard cursor only; FocusManager keeps the
    // real focus where it was (same as the original Button touch behavior).
    set_cursor(cell_id);
}

void SweepKeypadView::cell_touch_end(const uint8_t cell_id) noexcept {
    press(cell_id);
}

void SweepKeypadView::value_dirty() noexcept {
    cells_[VALUE_CELL].set_dirty();
}

void SweepKeypadView::move_cursor_from_key(const ui::KeyEvent key) noexcept {
    uint8_t c = cursor_;
    if (c < DIGIT_KEYS) {
        const uint8_t col = c % 3;
        const uint8_t row = c / 3;
        switch (key) {
            case ui::KeyEvent::Left:
                if (col > 0) --c;
                break;
            case ui::KeyEvent::Right:
                if (col < 2) ++c;
                break;
            case ui::KeyEvent::Up:
                if (row > 0) c = static_cast<uint8_t>(c - 3);
                break;
            case ui::KeyEvent::Down:
                if (row < 3) {
                    c = static_cast<uint8_t>(c + 3);
                } else {
                    c = (col == 0) ? CLR_KEY : DONE_KEY;
                }
                break;
            default:
                break;
        }
    } else {
        // Action row: Clr (col 0) | Done (col 1..2).
        switch (key) {
            case ui::KeyEvent::Left:
                if (c == DONE_KEY) c = CLR_KEY;
                break;
            case ui::KeyEvent::Right:
                if (c == CLR_KEY) c = DONE_KEY;
                break;
            case ui::KeyEvent::Up:
                c = (c == CLR_KEY) ? static_cast<uint8_t>(DIGIT_KEYS - 3)
                                   : static_cast<uint8_t>(DIGIT_KEYS - 1);
                break;
            default:
                break;
        }
    }
    set_cursor(c);
    cells_[cursor_].focus();
}

// ---------------------------------------------------------------------------
// Input — cells return false for key/encoder events, so everything bubbles
// up to this view exactly like the original keypad's Button children did.
// ---------------------------------------------------------------------------

bool SweepKeypadView::on_encoder(const ui::EncoderEvent delta) {
    int next = static_cast<int>(cursor_) + static_cast<int>(delta);
    next %= static_cast<int>(CURSOR_LIMIT);
    if (next < 0) {
        next += CURSOR_LIMIT;
    }
    if (static_cast<uint8_t>(next) != cursor_) {
        set_cursor(static_cast<uint8_t>(next));
        cells_[cursor_].focus();
    }
    return true;
}

bool SweepKeypadView::on_key(const ui::KeyEvent key) {
    if (key == ui::KeyEvent::Select) {
        press(cursor_);
        return true;
    }
    if (key == ui::KeyEvent::Left || key == ui::KeyEvent::Right ||
        key == ui::KeyEvent::Up || key == ui::KeyEvent::Down) {
        // Consumed ON PURPOSE: returning false would let
        // EventDispatcher::handle_switches() run FocusManager::update(),
        // whose distance walk has no candidates inside a keypad without
        // focusable children and parked focus on the status-bar buttons —
        // the "клавиатура как декорация" failure of v1.
        move_cursor_from_key(key);
        return true;
    }
    // Back / Dfu bubble to NavigationView (same as the original).
    return false;
}

bool SweepKeypadView::on_keyboard(const ui::KeyboardEvent key) {
    if (key >= '0' && key <= '9') {
        type_digit(static_cast<char>(key));
        return true;
    }
    if (key == '.') {
        toggle_field();
        return true;
    }
    if (key == 8) {  // backspace — same code the original compared against
        delete_digit();
        return true;
    }
    if (key == 10 || key == 32) {  // Enter/Space = press the cursor key
        press(cursor_);
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// Editing
// ---------------------------------------------------------------------------

void SweepKeypadView::press(const uint8_t idx) noexcept {
    if (idx < DIGIT_KEYS) {
        const char c = kLabels[idx][0];
        if (c == '<') {
            delete_digit();
        } else if (c == '.') {
            toggle_field();
        } else {
            type_digit(c);
        }
        return;
    }
    if (idx == CLR_KEY) {
        clear_fields();
        return;
    }
    commit_and_pop();
}

void SweepKeypadView::type_digit(const char c) noexcept {
    if (sub_field_) {
        insert_sub_digit(sub_, c);
        clear_mhz_on_digit_ = false;
        value_dirty();
        return;
    }
    if (clear_mhz_on_digit_) {
        fill_blank(mhz_);
        clear_mhz_on_digit_ = false;
    }
    insert_mhz_digit(mhz_, c);
    value_dirty();
}

void SweepKeypadView::delete_digit() noexcept {
    if (sub_field_) {
        delete_sub_digit(sub_);
    } else {
        delete_mhz_digit(mhz_);
    }
    value_dirty();
}

void SweepKeypadView::toggle_field() noexcept {
    if (!sub_field_) {
        sub_field_ = true;
        fill_blank(sub_);
    } else {
        sub_field_ = false;
        clear_mhz_on_digit_ = true;
    }
    value_dirty();
}

void SweepKeypadView::clear_fields() noexcept {
    fill_blank(mhz_);
    fill_blank(sub_);
    sub_field_ = false;
    clear_mhz_on_digit_ = true;
    value_dirty();
}

void SweepKeypadView::commit_and_pop() noexcept {
    if (on_changed) {
        on_changed(value());
    }
    nav_.pop();
}

// ---------------------------------------------------------------------------
// Paint — the view fills the background once; each cell repaints only its
// own rect when IT is dirty (framework-confirmed: paint_widget() walks
// children selectively while the parent is clean).
// ---------------------------------------------------------------------------

void SweepKeypadView::paint(ui::Painter& painter) {
    ui::View::paint(painter);  // background only — cells draw on top

    if (!focus_landed_) {
        // Diagnostic marker: visible ⇒ focus never reached this subtree
        // (input refusal lives outside this view; report this marker).
        const ui::Rect r = screen_rect();
        painter.fill_rectangle({r.right() - 8, r.top() + 2, 6, 6},
                               ui::Color::red());
    }
}

void SweepKeypadView::paint_cell(const uint8_t cell_id,
                                 ui::Painter& painter) {
    if (cell_id == VALUE_CELL) {
        // Value line — the same 9-char "mmm.sss" rendering as the original
        // Text widget (spaces render as blanks, no trimming needed).
        char text[10];
        std::memcpy(text, mhz_, 4);
        text[4] = '.';
        std::memcpy(text + 5, sub_, 4);
        text[9] = '\0';

        const ui::Point base = cells_[VALUE_CELL].screen_rect().location();
        painter.draw_string({base.x(), base.y() + 4}, style(), text);

        // Active-field underlines (same geometry as FrequencyKeypadView).
        const bool mhz_hot = !sub_field_;
        painter.draw_hline({base.x(), base.y() + 20}, 32,
                           mhz_hot ? ui::Color::white() : ui::Color::black());
        painter.draw_hline({base.x() + 40, base.y() + 20}, 32,
                           mhz_hot ? ui::Color::black() : ui::Color::white());
        return;
    }
    draw_key(painter, cells_[cell_id].screen_rect(), label_for(cell_id),
             cell_id == cursor_);
}

void SweepKeypadView::draw_key(ui::Painter& painter, const ui::Rect& r,
                               const char* const label, const bool hot) const {
    // Mirrors Button::paint (ui_widget.cpp) so the self-drawn keys look
    // identical to the widget buttons they replaced.
    ui::Color bg;
    ui::Color fg;
    if (hot) {
        bg = style().foreground;
        fg = ui::Theme::getInstance()->bg_darkest->background;
    } else {
        bg = ui::Theme::getInstance()->bg_medium->background;
        fg = style().foreground;
    }
    const ui::Style key_style{style().font, bg, fg};

    const ui::Point loc = r.location();
    const ui::Size size = r.size();
    painter.draw_rectangle({loc, {size.width(), 1}},
                           ui::Theme::getInstance()->bg_light->background);
    painter.draw_rectangle(
        {loc.x(), loc.y() + size.height() - 1, size.width(), 1},
        ui::Theme::getInstance()->bg_dark->background);
    painter.draw_rectangle(
        {loc.x() + size.width() - 1, loc.y(), 1, size.height()},
        ui::Theme::getInstance()->bg_dark->background);
    painter.fill_rectangle({loc.x(), loc.y() + 1, size.width() - 1,
                            size.height() - 2},
                           key_style.background);

    // size_of() takes std::string by value — labels are ≤ 4 chars ⇒ SSO, 0 B.
    const auto label_size = key_style.font.size_of(label);
    painter.draw_string(
        {loc.x() + (size.width() - label_size.width()) / 2,
         loc.y() + (size.height() - label_size.height()) / 2},
        key_style, label);
}

}  // namespace drone_analyzer
