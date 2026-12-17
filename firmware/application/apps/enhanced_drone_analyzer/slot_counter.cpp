#include "slot_counter.hpp"

// Everything else (Painter, Theme, ui::seg) arrives via ui_widget.hpp ->
// ui_painter.hpp / portapack.hpp -> theme.hpp, the same chain
// BigFrequency itself relies on.

namespace drone_analyzer {

namespace {

constexpr uint8_t GLYPH_BLANK = 0xFF;  // tens slot suppressed below 10

// Draw ONE 7-segment glyph from the shared ui::seg tables at (x, y).
// Any code outside 0..9 (i.e. the blank marker) draws nothing.
void draw_glyph(ui::Painter& painter, ui::Coord x, ui::Coord y,
                uint8_t glyph, uint8_t scale, ui::Color foreground) noexcept {
    if (glyph > 9) return;
    uint8_t segment_def = ui::seg::FONT[glyph];
    for (uint8_t s = 0; s < 7; ++s, segment_def >>= 1) {
        if ((segment_def & 1U) == 0) continue;
        const ui::Rect& u = ui::seg::UNIT[s];
        painter.fill_rectangle(
            {{static_cast<ui::Coord>(x + u.location().x() * scale),
              static_cast<ui::Coord>(y + u.location().y() * scale)},
             {static_cast<ui::Dim>(u.size().width() * scale),
              static_cast<ui::Dim>(u.size().height() * scale)}},
            foreground);
    }
}

}  // namespace

SlotCounter::SlotCounter(ui::Rect parent_rect, ui::Color foreground,
                         uint8_t initial) noexcept
    : Widget{parent_rect},
      value_{0},
      foreground_{foreground} {
    set(initial);  // clamps to 0..99; the pre-attach dirty flag is harmless
}

void SlotCounter::set(uint8_t value) noexcept {
    const uint8_t clamped = (value > 99) ? uint8_t{99} : value;
    if (clamped == value_) return;
    value_ = clamped;
    set_dirty();
}

void SlotCounter::paint(ui::Painter& painter) {
    const ui::Rect r = screen_rect();
    const ui::Color background =
        ui::Theme::getInstance()->bg_darkest->background;

    // Full self-contained redraw of OUR rect only (header contract): the
    // row is tiled by disjoint owners — this widget fills [0,62) or
    // [178,240), BigFrequency fills its centred block [62,178] — so no
    // paint order between them matters and no neighbour can be erased.
    painter.fill_rectangle(r, background);
    painter.draw_rectangle(r, foreground_);

    // Same scale rule as BigFrequency: rect height >= 2 * SLOT_H -> 2.
    const uint8_t scale =
        (r.size().height() >= 2 * ui::seg::SLOT_H) ? uint8_t{2} : uint8_t{1};
    const ui::Dim slot_w = static_cast<ui::Dim>(ui::seg::SLOT_W * scale);

    // Right-aligned digit pair centred in the rect; tens blanked below 10.
    const uint8_t tens =
        (value_ >= 10) ? static_cast<uint8_t>(value_ / 10) : GLYPH_BLANK;
    const uint8_t units = static_cast<uint8_t>(value_ % 10);
    const ui::Coord y = r.location().y();
    ui::Coord x = static_cast<ui::Coord>(
        r.location().x() + (r.size().width() - 2 * slot_w) / 2);

    draw_glyph(painter, x, y, tens, scale, foreground_);
    x = static_cast<ui::Coord>(x + slot_w);
    draw_glyph(painter, x, y, units, scale, foreground_);
}

void SlotCounter::on_show() {
    // Pixels below us may have been overwritten while another view covered
    // the screen; set() cannot detect that (value unchanged) — force one
    // full repaint, same contract as BigFrequency::on_show().
    set_dirty();
}

}  // namespace drone_analyzer
