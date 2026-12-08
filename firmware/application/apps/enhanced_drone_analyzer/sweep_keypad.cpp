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

// Layout (top-view area is 240 × 304: 320 − 16 for the info bar):
//   value line  y 4..20     field underline y 36 (32 px per 4-digit field)
//   key grid    y 44..236   3 cols × 4 rows, 48 px high
//   action row  y 244..288  Clr (80 px) | Done (160 px)
constexpr int kGridY = 44;
constexpr int kKeyH = 48;
constexpr int kActionY = 244;
constexpr int kActionH = 44;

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

SweepKeypadView::SweepKeypadView(NavigationView& nav,
                                 const rf::Frequency value) noexcept
    : ui::View(),
      nav_(nav) {
    // Encoder/key events bubble from FocusManager::focus_widget(); without
    // focusable the base Widget::focus() would be a no-op and the view would
    // receive no input at all (FocusManager::set_focus_widget drops
    // non-focusable targets).
    set_focusable(true);
    fill_blank(mhz_);
    fill_blank(sub_);
    set_value(value);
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
    set_dirty();
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

bool SweepKeypadView::on_encoder(const ui::EncoderEvent delta) {
    int next = static_cast<int>(cursor_) + static_cast<int>(delta);
    next %= static_cast<int>(CURSOR_LIMIT);
    if (next < 0) {
        next += CURSOR_LIMIT;
    }
    if (static_cast<uint8_t>(next) != cursor_) {
        cursor_ = static_cast<uint8_t>(next);
        set_dirty();
    }
    return true;
}

bool SweepKeypadView::on_key(const ui::KeyEvent key) {
    if (key == ui::KeyEvent::Select) {
        press(cursor_);
        return true;
    }
    // Back / directions bubble to NavigationView (same as the original).
    return false;
}

bool SweepKeypadView::on_keyboard(const ui::KeyboardEvent key) {
    if (key >= '0' && key <= '9') {
        type_digit(static_cast<char>(key));
        set_dirty();
        return true;
    }
    if (key == '.') {
        toggle_field();
        set_dirty();
        return true;
    }
    if (key == 8) {  // backspace — same code the original compared against
        delete_digit();
        set_dirty();
        return true;
    }
    if (key == 10 || key == 32) {  // Enter/Space = press the cursor key
        press(cursor_);
        return true;
    }
    return false;
}

bool SweepKeypadView::on_touch(const ui::TouchEvent event) {
    if (event.type == ui::TouchEvent::Type::Start) {
        const int idx = hit_key(event.point.x(), event.point.y());
        if (idx < 0) {
            return false;  // outside the grid: no capture, no action
        }
        pressed_ = static_cast<uint8_t>(idx);
        cursor_ = static_cast<uint8_t>(idx);
        set_dirty();
        return true;
    }
    if (event.type == ui::TouchEvent::Type::End) {
        if (pressed_ != NO_PRESS) {
            press(pressed_);  // press the key captured on Start (Button parity)
        }
        pressed_ = NO_PRESS;
        return true;
    }
    return pressed_ != NO_PRESS;  // Move: keep capture while pressed on a key
}

int SweepKeypadView::hit_key(const int x, const int y) const noexcept {
    const int key_w = screen_width / 3;  // 80 px on the 240 px panel
    if (y >= kGridY && y < kGridY + 4 * kKeyH && x >= 0 && x < screen_width) {
        const int col = x / key_w;
        if (col < 3) {
            return ((y - kGridY) / kKeyH) * 3 + col;
        }
        return -1;
    }
    if (y >= kActionY && y < kActionY + kActionH && x >= 0 &&
        x < screen_width) {
        return (x < key_w) ? CLR_KEY : DONE_KEY;
    }
    return -1;
}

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
        set_dirty();
        return;
    }
    if (idx == CLR_KEY) {
        clear_fields();
        set_dirty();
        return;
    }
    commit_and_pop();
}

void SweepKeypadView::type_digit(const char c) noexcept {
    if (sub_field_) {
        insert_sub_digit(sub_, c);
        clear_mhz_on_digit_ = false;
        return;
    }
    if (clear_mhz_on_digit_) {
        fill_blank(mhz_);
        clear_mhz_on_digit_ = false;
    }
    insert_mhz_digit(mhz_, c);
}

void SweepKeypadView::delete_digit() noexcept {
    if (sub_field_) {
        delete_sub_digit(sub_);
    } else {
        delete_mhz_digit(mhz_);
    }
}

void SweepKeypadView::toggle_field() noexcept {
    if (!sub_field_) {
        sub_field_ = true;
        fill_blank(sub_);
    } else {
        sub_field_ = false;
        clear_mhz_on_digit_ = true;
    }
}

void SweepKeypadView::clear_fields() noexcept {
    fill_blank(mhz_);
    fill_blank(sub_);
    sub_field_ = false;
    clear_mhz_on_digit_ = true;
}

void SweepKeypadView::commit_and_pop() noexcept {
    if (on_changed) {
        on_changed(value());
    }
    nav_.pop();
}

// ---------------------------------------------------------------------------
// Paint — draws the whole keypad; zero children, zero heap
// ---------------------------------------------------------------------------

void SweepKeypadView::draw_key(ui::Painter& painter, const ui::Rect& r,
                               const char* const label, const bool hot) const {
    // Mirrors Button::paint (ui_widget.cpp:996) so the self-drawn keys look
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

void SweepKeypadView::paint(ui::Painter& painter) {
    ui::View::paint(painter);  // fill background

    // Value line — the same9-char "mmm.sss" rendering as the original
    // Text widget (spaces render as blanks, no trimming needed).
    char text[10];
    std::memcpy(text, mhz_, 4);
    text[4] = '.';
    std::memcpy(text + 5, sub_, 4);
    text[9] = '\0';
    painter.draw_string({0, 4}, style(), text);

    // Active-field underlines (same geometry as FrequencyKeypadView::paint).
    const bool mhz_hot = !sub_field_;
    painter.draw_hline({0, 36}, 32,
                       mhz_hot ? ui::Color::white() : ui::Color::black());
    painter.draw_hline({40, 36}, 32,
                       mhz_hot ? ui::Color::black() : ui::Color::white());

    // Key grid.
    const int key_w = screen_width / 3;
    for (uint8_t i = 0; i < DIGIT_KEYS; ++i) {
        const ui::Rect r{(i % 3) * key_w, kGridY + (i / 3) * kKeyH, key_w,
                         kKeyH};
        draw_key(painter, r, kLabels[i], i == cursor_);
    }

    // Action row: Clr | Done.
    draw_key(painter, {0, kActionY, key_w, kActionH}, "Clr",
             cursor_ == CLR_KEY);
    draw_key(painter, {key_w, kActionY, screen_width - key_w, kActionH},
             "Done", cursor_ == DONE_KEY);
}

}  // namespace drone_analyzer
