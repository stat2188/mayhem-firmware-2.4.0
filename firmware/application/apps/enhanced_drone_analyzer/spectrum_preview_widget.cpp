#include <cstdint>
#include <algorithm>

#include "spectrum_preview_widget.hpp"
#include "constants.hpp"
#include "theme.hpp"

namespace drone_analyzer {

// True bin scale: the preview spans the 240-pixel sweep composite
// (COMPOSITE_SIZE = the full FFT window, ~20 MHz / 236 signal bins).
// Width settings are BINS — they map 1:1 onto the same fraction of the
// preview width, so the drawn shape and the mn/mx markers move in real MHz
// (1 bin = 78.125 kHz; e.g. MaxW=200 -> ~83% of the preview width).
constexpr int PREVIEW_BIN_SPAN = 240;

// Color gradient segments for amplitude_color(): green->yellow->red across 768 steps.
constexpr uint32_t COLOR_SEGMENTS = 3u;
constexpr uint32_t COLOR_SEGMENT_SIZE = 256u;

// Valley slope decay distance in pixels beyond signal half-width edge.
constexpr int VALLEY_DECAY_PX = 10;

// Dashed line parameters for margin threshold visualization.
constexpr int DASH_SEGMENT_PX = 3;
constexpr int DASH_PERIOD_PX = 5;

// Marker line heights (pixels).
constexpr int MARKER_HEIGHT = 5;

// Ratio threshold line dash pattern.
constexpr int RATIO_DASH_PX = 2;
constexpr int RATIO_DASH_PERIOD_PX = 4;

SpectrumPreviewWidget::SpectrumPreviewWidget(ui::Rect parent_rect) noexcept
    : Widget{parent_rect} {
}

void SpectrumPreviewWidget::set_params(
    uint8_t margin,
    uint8_t min_width,
    uint8_t max_width,
    uint8_t sharpness,
    uint8_t peak_ratio,
    uint8_t valley_depth,
    uint8_t flatness,
    uint8_t symmetry) noexcept {
    margin_ = margin;
    min_width_ = min_width;
    max_width_ = max_width;
    sharpness_ = sharpness;
    peak_ratio_ = peak_ratio;
    valley_depth_ = valley_depth;
    flatness_ = flatness;
    symmetry_ = symmetry;
    set_dirty();
}

// Three-segment color gradient: green (0-33%) -> yellow (33-67%) -> red (67-100%).
// Maps normalized height h/max_h to a heat-map color for the spectrum peak waveform.
ui::Color SpectrumPreviewWidget::amplitude_color(int32_t h, int32_t max_h) noexcept {
    if (max_h <= 0) return ui::Color::green();
    const uint32_t scaled = static_cast<uint32_t>(h) * (COLOR_SEGMENTS * COLOR_SEGMENT_SIZE) / static_cast<uint32_t>(max_h);
    if (scaled < COLOR_SEGMENT_SIZE) {
        return ui::Color(0, static_cast<uint8_t>(scaled & 0xFFu), 0);
    } else if (scaled < COLOR_SEGMENT_SIZE * 2u) {
        return ui::Color(static_cast<uint8_t>(scaled - COLOR_SEGMENT_SIZE), 255u, 0);
    } else {
        const uint32_t clamped = std::min<uint32_t>(scaled, COLOR_SEGMENTS * COLOR_SEGMENT_SIZE - 1u);
        const uint32_t g = COLOR_SEGMENT_SIZE - 1u - (clamped - COLOR_SEGMENT_SIZE * 2u);
        return ui::Color(255u, static_cast<uint8_t>(g & 0xFFu), 0);
    }
}

void SpectrumPreviewWidget::paint(ui::Painter& painter) {
    const auto r = screen_rect();
    const int x0 = r.location().x();
    const int y0 = r.location().y();
    const int w = r.size().width();
    const int h = r.size().height();

    painter.fill_rectangle(r, ui::Color::black());

    // Layout: 2px bottom margin for noise floor, 4px top margin for labels.
    const int floor_y = y0 + h - 2;
    const int peak_h = h - 6;

    // --- Noise floor line (always visible) ---
    painter.draw_hline({x0, floor_y}, w, ui::Color::darker_grey());

    // --- Peak shape: controlled by MaxW (base width), Sharpness, Flatness, Valley, Symmetry ---
    // MaxW sets the base half-width at TRUE BIN SCALE: the preview spans the
    // 240-bin composite window, so MaxW bins occupy MaxW/240 of the preview
    // width (half on each side of the carrier). Rat does NOT affect the peak.
    int half_px = static_cast<int>(max_width_) * w / (2 * PREVIEW_BIN_SPAN);
    half_px = std::max(2, std::min(w / 2 - 2, half_px));

    // Valley floor height (pixels above baseline) = the tallest flank the
    // VLY setting still tolerates. VLY is an ABSOLUTE flank-margin threshold
    // in raw dB units (Step 9: pass iff max flank margin < VLY), so a HIGHER
    // VLY is MORE permissive and the preview draws a HIGHER pedestal — the
    // direction is deliberate (see constants.hpp DEFAULT_SPECTRUM_VALLEY_DEPTH).
    //
    // SCALE FIX (observability): the old VLY*peak_h/400 mapping made the
    // first encoder step (0 -> 5) round to ZERO pixels and saturated at
    // peak_h/3 for VLY >= 134, leaving the top third of the 0..200 range
    // visually inert. On a smooth flank the filter itself is inert above
    // SPECTRUM_VALLEY_SMOOTH_REACH (84), so normalize THAT useful band onto
    // the pedestal and round UP: every non-zero step is now visible and the
    // saturating tail honestly means "beyond smooth-flank reach".
    const int valley_cap_px = peak_h / 3;
    int valley_px = 0;
    if (valley_depth_ > 0 && valley_cap_px > 0) {
        constexpr int reach = static_cast<int>(SPECTRUM_VALLEY_SMOOTH_REACH);
        const int v = std::min(static_cast<int>(valley_depth_), reach);
        valley_px = (v * valley_cap_px + reach - 1) / reach;  // ceil, never 0
        valley_px = std::max(1, std::min(valley_px, valley_cap_px));
    }

    // Flat top width (pixels). Maps flatness 0-100 to 0-50% of half_px.
    // SEMANTICS: the drawn peak is the FLATTEST signal that still passes
    // the filter. Raising Flat WIDENS the template's flat top — "flatter
    // signals still pass" — i.e. the filter becomes MORE permissive.
    // Lowering Flat narrows it — the filter cuts more flat tops.
    int flat_px = 0;
    if (flatness_ > 0) {
        flat_px = half_px * static_cast<int>(flatness_) / 200;
    }

    // Symmetry offset: shows maximum allowed asymmetry.
    // symmetry_=100 -> centered (0 offset), symmetry_=0 -> max offset.
    int sym_off = (100 - static_cast<int>(symmetry_)) * half_px / 400;
    const int center = w / 2 + sym_off;

    // Sharpness factor (0-250, matches scanner range).
    const int sharp_factor = std::min(static_cast<int>(sharpness_), 250);

    // Peak height: fixed at peak_h (Rat no longer affects width or height).
    const int peak_height = peak_h;

    const int peak_above = peak_height - valley_px;
    const int max_slope = std::max(1, half_px - flat_px);

    // Render peak at pixel resolution (one column per pixel).
    for (int col = 0; col < w; col++) {
        int dx = col - center;
        if (dx < 0) dx = -dx;

        int col_h;
        if (flat_px > 0 && dx <= flat_px) {
            col_h = peak_height;
        } else if (dx <= half_px) {
            const int slope_dx = dx - flat_px;
            const int drop = slope_dx * sharp_factor * peak_above / (200 * max_slope);
            col_h = peak_height - std::min(drop, peak_above);
        } else {
            const int v_dist = dx - half_px;
            if (v_dist < VALLEY_DECAY_PX) {
                col_h = valley_px * (VALLEY_DECAY_PX - v_dist) / VALLEY_DECAY_PX;
            } else {
                col_h = 0;
            }
        }

        col_h = std::max(0, std::min(peak_height, col_h));
        if (col_h > 0) {
            painter.draw_vline({x0 + col, floor_y - col_h}, col_h,
                               amplitude_color(col_h, peak_height));
        }
    }

    // --- Margin threshold: orange dashed horizontal line, keyed "M" --------
    // SCALE FIX (same defect class as the VLY fix above): the old
    // `Mar * peak_h / 255` mapped the 5..200 field onto 0..42 px, which put
    // the SHIPPED DEFAULT (Mar 10) at 1 px — below the `> 2` draw guard and
    // far below the `> 4` label guard, so the one widget whose whole job is
    // to preview this setting showed NO line and NO letter until Mar 19/31.
    // Normalise the useful band 0..PREVIEW_MARGIN_MAX onto the plot instead,
    // round UP so every non-zero step moves, and never draw below 3 px so a
    // dash row always exists. Mar >= PREVIEW_MARGIN_MAX saturates at the top
    // — an honest "beyond the plotted band", exactly like the VLY tail.
    constexpr int PREVIEW_MARGIN_MAX = 60;  // 12 dB — the plot's ceiling
    int margin_px = 0;
    if (margin_ > 0) {
        margin_px = (static_cast<int>(margin_) * peak_h + PREVIEW_MARGIN_MAX - 1)
                    / PREVIEW_MARGIN_MAX;   // ceil, never 0 for Mar > 0
        if (margin_px < 3) margin_px = 3;
        if (margin_px > peak_h) margin_px = peak_h;
    }
    const int margin_y = floor_y - margin_px;
    if (margin_px > 2) {
        for (int x = x0; x < x0 + w; x += DASH_PERIOD_PX) {
            painter.draw_hline({x, margin_y}, DASH_SEGMENT_PX, ui::Color::orange());
        }
    }

    // --- Width markers: red = min_width, grey = max_width ---
    // TRUE BIN SCALE half-widths (bins/240 of the preview span): the markers
    // move in real MHz — 1 bin = 78.125 kHz. MaxW markers do NOT respond to
    // Rat — they only move when MaxW changes.
    const int min_px = static_cast<int>(min_width_) * w / (2 * PREVIEW_BIN_SPAN);
    const int max_px = std::max(2, std::min(w / 2 - 2,
        static_cast<int>(max_width_) * w / (2 * PREVIEW_BIN_SPAN)));

    for (int side = -1; side <= 1; side += 2) {
        const int ml = center + side * min_px;
        if (ml >= 0 && ml < w && min_px > 0) {
            painter.draw_vline({x0 + ml, y0 + 1}, h - 3, ui::Color::red());
        }
        const int mr = center + side * max_px;
        if (mr >= 0 && mr < w) {
            painter.draw_vline({x0 + mr, y0 + 1}, h - 3, ui::Color::grey());
        }
    }

    // --- Valley threshold: yellow dashed line at the tolerated flank level ---
    // Makes the pedestal level explicit: a flank that rises above this line
    // is rejected by Step 9; a flank below it passes. Drawn full-width like
    // the margin line so the two levels are directly comparable; the "V"
    // label below disambiguates it from "M".
    //
    // DASH PHASE: this line is drawn AFTER the orange margin line, so where
    // valley_px == margin_px a same-phase yellow dash would fully MASK the
    // margin line and one threshold would vanish. Collisions are possible
    // whenever the two levels coincide: the margin line is now drawn for
    // every Mar > 0 (min 3 px — see the SCALE FIX above), while
    // valley_px <= peak_h/3 = 14, so only Mar <= 20 (margin_px =
    // ceil(Mar*42/60) <= 14) can collide — e.g. VLY=35 (valley_px =
    // ceil(35/6) = 6) meets Mar=8 (margin_px = ceil(8*42/60) = 6). Each
    // level holds 60/42 ≈ 1.43 encoder units, so 1-2 of the 41 steps
    // collide at any such setting. On that collision only, the segment is
    // shrunk to DASH_SEGMENT_PX-1 (2 px) and phase-shifted by
    // DASH_SEGMENT_PX (3 px) so it fills exactly the 2-px gaps of the
    // orange pattern: period 5 = orange [0,3) + yellow [3,5) + orange
    // [5,8) + ...
    // Both thresholds stay visible, alternating, precisely when they coincide.
    // Otherwise the line keeps the normal 3-px/5-px pattern from x0, so it
    // never differs from the margin line for no reason.
    if (valley_px > 0) {
        const int vy = floor_y - valley_px;
        const bool interleave = (margin_px > 2) && (valley_px == margin_px);
        const int start = interleave ? DASH_SEGMENT_PX : 0;
        const int seg = interleave ? std::max(1, DASH_SEGMENT_PX - 1) : DASH_SEGMENT_PX;
        for (int x = x0 + start; x < x0 + w; x += DASH_PERIOD_PX) {
            painter.draw_hline({x, vy}, std::min(seg, x0 + w - x), ui::Color::yellow());
        }
    }

    // --- Valley indicators: small filled bars at the signal edge ---
    // Red bar = filter armed, height = tolerated flank level (valley_px).
    // Green 1-px stub = VLY 0 (OFF). The old `valley_px > 0` guard made the
    // green branch UNREACHABLE (valley_px is 0 exactly when VLY is 0), so the
    // disabled state was never shown; the guard now gates the bar height, not
    // the branch.
    {
        const bool valley_on = (valley_depth_ > 0);
        const int vh = valley_on ? std::max(1, std::min(valley_px, h - 4)) : 1;
        const ui::Color vc = valley_on ? ui::Color::red() : ui::Color::green();
        for (int side = -1; side <= 1; side += 2) {
            const int vx = center + side * (half_px + 1);
            // The bar is 3 px wide CENTERED on vx, so the guard must reserve
            // one column on each side. The old `vx >= 0 && vx < w` let
            // vx == w-1 through and painted x0+w (one column past the widget).
            // ILI9341::fill_rectangle clips to screen_rect(), so it was never
            // memory-unsafe — but on a widget that is not flush against the
            // screen edge it would bleed into the neighbouring widget.
            if (vx >= 1 && vx <= w - 2) {
                painter.fill_rectangle({x0 + vx - 1, floor_y - vh, 3, vh}, vc);
            }
        }
    }

    // --- Ratio threshold: cyan diagonal line from bottom-left to peak ---
    // Shows the height/width ratio boundary. Higher Rat = steeper line = harder to pass.
    // ratio = peak_margin * 10 / signal_width. Line slope = peak_ratio / 10.
    if (peak_ratio_ > 0) {
        const int ratio_slope = static_cast<int>(peak_ratio_) * peak_h / (255 * 10);
        // Draw from left edge toward center, stopping at the peak.
        for (int x = x0; x < x0 + center && x < x0 + w; x += RATIO_DASH_PERIOD_PX) {
            const int dist_from_center = center - (x - x0);
            const int line_y = floor_y - (dist_from_center * ratio_slope / std::max(1, half_px));
            if (line_y >= y0 && line_y <= floor_y) {
                painter.draw_hline({x, line_y}, RATIO_DASH_PX, ui::Color::cyan());
            }
        }
        // Mirror on right side.
        for (int x = x0 + w - 1; x > x0 + center && x >= x0; x -= RATIO_DASH_PERIOD_PX) {
            const int dist_from_center = x - (x0 + center);
            const int line_y = floor_y - (dist_from_center * ratio_slope / std::max(1, half_px));
            if (line_y >= y0 && line_y <= floor_y) {
                painter.draw_hline({x - RATIO_DASH_PX + 1, line_y}, RATIO_DASH_PX, ui::Color::cyan());
            }
        }
    }

    // --- Inline parameter labels ---
    // Each label is drawn at the visual element it describes.
    // Font: 8x16 default font, positioned to avoid overlap.
    const auto& font = ui::Theme::getInstance()->fg_light->font;

    // "M" near margin dashed line (orange) — identifies the margin
    // threshold. Drawn whenever the line is (margin_px >= 3 by
    // construction); the y is clamped into the widget so a tall setting
    // cannot push the 16-px glyph above the preview rect (at saturation
    // margin_y - 14 would sit 10 px off-widget).
    if (margin_px > 2) {
        const int m_y = std::max(y0, margin_y - 14);
        painter.draw_string({x0 + 1, m_y}, font,
                            ui::Color::orange(), ui::Color::black(), "M");
    }

    // "V" near the valley threshold line (yellow) — identifies the VLY
    // setting (tolerated flank level). Right edge so it cannot collide with
    // the orange "M"; clamped into the widget so a tall pedestal cannot push
    // the glyph off-screen.
    if (valley_px > 0) {
        const int vy = std::max(y0 + 1, floor_y - valley_px - 14);
        painter.draw_string({x0 + w - 9, vy}, font,
                            ui::Color::yellow(), ui::Color::black(), "V");
    }

    // "mn" near left red marker — identifies minimum width boundary.
    if (min_px > 8 && min_px < w - 24) {
        painter.draw_string({x0 + center - min_px - 9, y0 + 1}, font,
                            ui::Color::red(), ui::Color::black(), "mn");
    }

    // "mx" near left grey marker — identifies maximum width boundary.
    if (max_px > 16 && max_px < w - 24) {
        painter.draw_string({x0 + center - max_px - 9, y0 + 1}, font,
                            ui::Color::grey(), ui::Color::black(), "mx");
    }

    // "R" at top-right when peak_ratio > 0 — identifies ratio threshold line.
    if (peak_ratio_ > 0) {
        painter.draw_string({x0 + w - 9, y0 + 1}, font,
                            ui::Color::cyan(), ui::Color::black(), "R");
    }

    // "F" above the flat top — identifies the flatness boundary of the
    // template. The flat top IS the acceptance boundary: wider "F" span =
    // flatter signals still allowed (filter softer); narrower = stricter.
    if (flat_px > 3) {
        painter.draw_string({x0 + center - 4, y0 + 1}, font,
                            ui::Color::yellow(), ui::Color::black(), "F");
    }
}

} // namespace drone_analyzer
