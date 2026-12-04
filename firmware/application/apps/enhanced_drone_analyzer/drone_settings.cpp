#include <cstdint>
#include <cstring>
#include <cstdio>

#include "drone_settings.hpp"
#include "settings_manager.hpp"
#include "constants.hpp"
#include "scanner.hpp"
#include "audio_alerts.hpp"
#include "drone_display.hpp"
#include "ui_receiver.hpp"
#include "file.hpp"
#include "file_path.hpp"
#include "receiver_model.hpp"
#include "drone_scanner_ui.hpp"

namespace drone_analyzer {

namespace {

// ============================================================================
// CfarModeSelector — zero-heap replacement for the 7-entry ui::OptionsField
// ============================================================================
// ui::OptionsField stores its options as
// std::vector<std::pair<std::string, int32_t>> (~196 B of heap for 7 entries,
// plus transient reallocations inside set_options()). The CFAR option table
// is compile-time Flash data, so the selector keeps a single index and
// resolves the label string at paint time. Heap: 0 B.

struct CfarOption {
    const char* name;
    int32_t value;
};

// Order MUST match the CFARMode enum sequence (constants.hpp): value == index.
constexpr CfarOption CFAR_OPTIONS[] = {
    {"OFF", static_cast<int32_t>(CFARMode::OFF)},
    {"CA", static_cast<int32_t>(CFARMode::CA)},
    {"GO", static_cast<int32_t>(CFARMode::GO)},
    {"SO", static_cast<int32_t>(CFARMode::SO)},
    {"HYBRID", static_cast<int32_t>(CFARMode::HYBRID)},
    {"OS", static_cast<int32_t>(CFARMode::OS)},
    {"VI", static_cast<int32_t>(CFARMode::VI)},
};
constexpr size_t CFAR_OPTION_COUNT = sizeof(CFAR_OPTIONS) / sizeof(CFAR_OPTIONS[0]);

constexpr size_t cfar_option_max_len() noexcept {
    size_t max_len = 0;
    for (size_t i = 0; i < CFAR_OPTION_COUNT; ++i) {
        size_t len = 0;
        while (CFAR_OPTIONS[i].name[len] != '\0') ++len;
        if (len > max_len) max_len = len;
    }
    return max_len;
}

// The selector paints inside a length*8 px box; a longer label would overflow
// into the neighbouring "Ref:" field (kept in sync with the widget length 7).
static_assert(cfar_option_max_len() <= 7,
    "CFAR option name no longer fits the CfarModeSelector box");

}  // namespace

// CfarModeSelector — OptionsField-compatible API, zero heap ------------------

void CfarModeSelector::set_selected_index(
    const size_t new_index, const bool trigger_change) noexcept {
    if (new_index >= CFAR_OPTION_COUNT) return;
    if (new_index != selected_index_ || trigger_change) {
        selected_index_ = new_index;
        if (on_change != nullptr) {
            on_change(on_change_ctx, selected_index_, CFAR_OPTIONS[selected_index_].value);
        }
        set_dirty();
    }
}

void CfarModeSelector::set_by_value(const value_t v) noexcept {
    // Linear scan over a 7-entry Flash table — value space is tiny.
    for (size_t i = 0; i < CFAR_OPTION_COUNT; ++i) {
        if (CFAR_OPTIONS[i].value == v) {
            set_selected_index(i);
            return;
        }
    }
    set_selected_index(0);  // unknown value → OFF (CFARMode::OFF == 0)
}

bool CfarModeSelector::on_encoder(const ui::EncoderEvent delta) {
    // Wrap in both directions (parity with ui::OptionsField::on_encoder).
    int32_t new_value = static_cast<int32_t>(selected_index_) + delta;
    if (new_value < 0) {
        new_value = static_cast<int32_t>(CFAR_OPTION_COUNT) - 1;
    } else if (static_cast<size_t>(new_value) >= CFAR_OPTION_COUNT) {
        new_value = 0;
    }
    set_selected_index(static_cast<size_t>(new_value));
    return true;
}

bool CfarModeSelector::on_keyboard(const ui::KeyboardEvent key) {
    // Parity with ui::OptionsField::on_keyboard.
    if (key == '+' || key == ' ' || key == 10) return on_encoder(1);
    if (key == '-' || key == 8) return on_encoder(-1);
    return false;
}

bool CfarModeSelector::on_touch(const ui::TouchEvent event) {
    // Parity with ui::OptionsField::on_touch: tap = focus only, the value is
    // edited with the encoder.
    if (event.type == ui::TouchEvent::Type::Start) {
        focus();
    }
    return true;
}

void CfarModeSelector::on_focus() {
    set_dirty();  // repaint with the focused (inverted) style
}

void CfarModeSelector::on_blur() {
    set_dirty();  // repaint without the focused style
}

void CfarModeSelector::paint(ui::Painter& painter) {
    const auto paint_style = has_focus() ? style().invert() : style();

    // Dark background box erases the previous (possibly longer) label —
    // mirrors ui::OptionsField::paint().
    painter.fill_rectangle(
        {screen_rect().location(), {static_cast<ui::Dim>(length_ * 8), 16}},
        Theme::getInstance()->bg_darkest->background);

    // Option name lives in Flash (CFAR_OPTIONS) — zero heap, zero copy.
    painter.draw_string(
        screen_pos(), paint_style, CFAR_OPTIONS[selected_index_].name);
}

// ============================================================================
// StaticLabels — Flash-backed captions (see drone_settings.hpp)
// ============================================================================

void StaticLabels::paint(ui::Painter& painter) {
    // Byte-for-byte the ui::Labels::paint() loop (ui_widget.cpp:426): the
    // captions are positioned from screen_pos() because this widget's own
    // rect stays empty, exactly like ui::Labels.
    const ui::Point origin = screen_pos();
    for (size_t i = 0; i < count_; ++i) {
        const Entry& entry = entries_[i];
        painter.draw_string(
            entry.pos + origin,
            style().font,
            entry.color,
            style().background,
            entry.text);
    }
}

void StaticLabels::getAccessibilityText(std::string& result) {
    result = "";
    for (size_t i = 0; i < count_; ++i) {
        result += entries_[i].text;
        result += ", ";
    }
}

void StaticLabels::getWidgetName(std::string& result) {
    result = "StaticLabels";
}

// Caption tables, constexpr so they land in .rodata (Flash) and cost zero
// RAM — see the StaticLabels doc. UI_POS_X/UI_POS_Y are constant
// expressions ((int)(n * 8) / (int)(n * 16)), so a non-constant entry here
// fails the build instead of silently growing a .bss initializer.
constexpr StaticLabels::Entry SETTINGS_LABELS[] = {
    // Row 2 — scan interval / volume
    {{UI_POS_X(0), UI_POS_Y(2)}, "Int(ms):", Color::white()},
    {{UI_POS_X(13), UI_POS_Y(2)}, "Vol:", Color::white()},
    // Row 3 — rssi sensitivity / decrease cycles
    {{UI_POS_X(0), UI_POS_Y(3)}, "Sens:", Color::white()},
    {{UI_POS_X(13), UI_POS_Y(3)}, "Cyc:", Color::white()},
    // Row 8 — frequency match radius
    {{UI_POS_X(0), UI_POS_Y(8)}, "Mrg:", Color::white()},
    // Row 15 — miss tolerance
    {{UI_POS_X(11), UI_POS_Y(15)}, "Miss:", Color::white()},
    // Row 17 — threat ladder thresholds
    {{UI_POS_X(0), UI_POS_Y(17)}, "Lo:", Color::white()},
    {{UI_POS_X(8), UI_POS_Y(17)}, "Md:", Color::white()},
    {{UI_POS_X(16), UI_POS_Y(17)}, "Hi:", Color::white()},
    {{UI_POS_X(23), UI_POS_Y(17)}, "Cr:", Color::white()},
};

constexpr StaticLabels::Entry SETTINGS_SHAPE_LABELS[] = {
    // Row 0 — CFAR block
    {{UI_POS_X(0), UI_POS_Y(0)}, "CFAR:", Color::white()},
    {{UI_POS_X(12), UI_POS_Y(0)}, "Ref:", Color::white()},
    {{UI_POS_X(18), UI_POS_Y(0)}, "Grd:", Color::white()},
    {{UI_POS_X(23), UI_POS_Y(0)}, "Thr:", Color::white()},
    // Row 5 — shape filter: width / ratio / margin
    {{UI_POS_X(0), UI_POS_Y(5)}, "MaxW:", Color::white()},
    {{UI_POS_X(8), UI_POS_Y(5)}, "Rat:", Color::white()},
    {{UI_POS_X(15), UI_POS_Y(5)}, "Mar:", Color::white()},
    // Row 6 — shape filter: sharpness / valley / min width
    {{UI_POS_X(0), UI_POS_Y(6)}, "Shrp:", Color::white()},
    {{UI_POS_X(8), UI_POS_Y(6)}, "Vly:", Color::white()},
    {{UI_POS_X(15), UI_POS_Y(6)}, "MinW:", Color::white()},
    // Row 7 — shape filter: flatness / symmetry
    {{UI_POS_X(0), UI_POS_Y(7)}, "Flat:", Color::white()},
    {{UI_POS_X(8), UI_POS_Y(7)}, "Sym:", Color::white()},
    // Row 9 — envelope width (radius of the "Env" envelope above)
    {{UI_POS_X(0), UI_POS_Y(9)}, "Smt:", Color::white()},
};

// ============================================================================
// DroneSettingsView Constructor / Destructor
// ============================================================================

DroneSettingsView::DroneSettingsView(NavigationView& nav, const ScanConfig& config, DroneScanner* scanner_ptr, DroneDisplay* display) noexcept
    : ui::View()
    // Captions come from the Flash tables above — see StaticLabels. The
    // previous in-list ui::Labels initializers made the constructor allocate
    // 752 B of vector payload from the same arena this view is carved out of.
    , labels_{SETTINGS_LABELS, sizeof(SETTINGS_LABELS) / sizeof(SETTINGS_LABELS[0])}
    , labels_shape_{SETTINGS_SHAPE_LABELS, sizeof(SETTINGS_SHAPE_LABELS) / sizeof(SETTINGS_SHAPE_LABELS[0])}
    // NOTE ON THE LAYOUT
    // ------------------
    // The view is 240x304 (the 16 px status bar is subtracted by
    // NavigationView::update_view), i.e. exactly 19 rows of UI_POS_DEFAULT
    // HEIGHT. ui::FocusManager picks the next widget by GEOMETRY only
    // (firmware/common/ui_focus.cpp: rect_distances): a widget is reachable
    // downward only if its top edge is at or below the current bottom edge,
    // and upward only if its bottom edge is at or above the current top
    // edge; distance is the squared axis gap plus a penalty for lateral
    // offset. Two widgets whose rects OVERLAP on an axis are therefore
    // mutually invisible on that axis, which is what made the previous
    // 24 px checkboxes (on a 16 px grid) jump focus erratically.
    // Consequences honoured below:
    //   * every focusable widget is exactly 16 px tall;
    //   * no two widgets of a row overlap horizontally, and no widget
    //     crosses a row boundary;
    //   * adjacent focusable rows are at most 16 px apart, so Up/Down walks
    //     the grid in reading order.
    // Checkbox width in the compact (16 px) form is 8*L+16 with the label
    // drawn at x+18, so L must be len(text)+1 to fit the caption.
    , field_scan_interval_({UI_POS_X(8), UI_POS_Y(2)}, 4, {10, 1000}, 10, ' ')
    , field_rssi_threshold_({UI_POS_X(5), UI_POS_Y(3)}, 3, {0, 100}, 1, ' ')
    , field_volume_({UI_POS_X(17), UI_POS_Y(2)}, 2, {0, 99}, 1, ' ')
    , field_rssi_dec_cyc_({UI_POS_X(17), UI_POS_Y(3)}, 2, {1, 50}, 1, ' ')
    , field_freq_match_radius_({UI_POS_X(4), UI_POS_Y(8)}, 3, {0, 100}, 1, ' ')
    , check_audio_alerts_({UI_POS_X(0), UI_POS_Y(13)}, 6, "Audio", true)
    , check_spectrum_visible_({UI_POS_X(9), UI_POS_Y(13)}, 6, "SpVis", true)
    , check_timeline_visible_({UI_POS_X(18), UI_POS_Y(13)}, 3, "WF", true)

    , check_dwell_enabled_({UI_POS_X(14), UI_POS_Y(14)}, 6, "Dwell", true)
    , check_confirm_count_({UI_POS_X(0), UI_POS_Y(14)}, 8, "Confirm", true)
    , field_confirm_count_({UI_POS_X(11), UI_POS_Y(14)}, 2, {1, 10}, 1, ' ')
    , field_miss_tolerance_({UI_POS_X(16), UI_POS_Y(15)}, 2, {1, 20}, 1, ' ')
    , check_spectrum_detection_({UI_POS_X(22), UI_POS_Y(8)}, 6, "SpDet", true)
    , field_neighbor_margin_({UI_POS_X(25), UI_POS_Y(15)}, 2, {0, 15}, 1, ' ')
    , check_neighbor_margin_({UI_POS_X(19), UI_POS_Y(15)}, 3, "NB", true)
    , check_noise_blacklist_({UI_POS_X(0), UI_POS_Y(15)}, 8, "Blklist", true)
    , check_rssi_variance_({UI_POS_X(20), UI_POS_Y(3)}, 5, "RVar", true)
    // Preview occupies rows 10-12 (y 160..208) — a free band between the
    // shape-filter block (ends at y 144) and the display toggles (y 208).
    // Nothing overlaps it, so its black background fill can no longer race
    // with neighbouring checkbox repaints.
    , preview_({0, 160, 240, 48})
    , check_mahalanobis_({UI_POS_X(20), UI_POS_Y(2)}, 3, "MG", true)
    // AUDIT D1 sibling (pre-existing, fixed): the 4th positional is STEP.
    // Passing DEFAULT_MAHALOBIS_THRESHOLD_X10 (40) here made the encoder
    // step by 4.0 over 1.0..10.0, so only 1.0/5.0/9.0 (then clipped to
    // 10.0) were reachable and the documented 0.1-granularity tuning was
    // dead. Saved values are unaffected — set_value still applies them
    // verbatim; only the encoder detent changes.
    , field_mahalanobis_threshold_({UI_POS_X(25), UI_POS_Y(2)}, 3,
                               {MAHALANOBIS_THRESHOLD_MIN_X10, MAHALANOBIS_THRESHOLD_MAX_X10},
                               MAHALANOBIS_THRESHOLD_STEP_X10, ' ')
    // Sens-mode block on row 4 (previously empty): "Shape score" needs
    // L = len("Shape score")+1 = 12 columns (8*L+16 = 112 px), which the
    // packed row 7 could not hold, so the checkbox moved up one row —
    // directly above the MaxW/Rat/Mar shape-filter block it governs. The
    // threshold field sits beside it: 3 columns for values up to "100".
    //
    // WHAT THIS CHECKBOX REALLY TOGGLES (audit D2 — do not "simplify" the
    // label back to "Sens"): it drives config_.sensitive_mode, the MASTER
    // sensitivity switch, of which the score is only the newest of five
    // effects —
    //   (1) auto_gate_: per-frame 3σ noise-adaptive Step-3 gate,
    //   (2) SHAPE_ADAPT_* w² easing of Steps 5/6/7/9/10/11/12,
    //   (3) CFAR threshold −10 (analyze_spectrum_shape_multi),
    //   (4) MinW relaxation toward the spike floor,
    //   (5) the similarity SCORE combination (this field's consumer).
    // The bare word "Sens" is ALSO unusable here: labels_ already owns
    // "Sens:" at row 3 for the RSSI-sensitivity field, so reusing it would
    // create a second, worse ambiguity. "Shape score" is the README's name
    // for the feature; the master-switch scope lives in this comment and in
    // the constants.hpp SENS = PARALLEL SHAPE EVALUATION block.
    // NOTE: unlike the shape-filter fields below, this pair is NOT gated by
    // set_spectrum_detection_visible() — sensitive_mode also shapes the
    // RSSI/CFAR paths that stay live with SpDet off.
    , check_sensitive_mode_({UI_POS_X(0), UI_POS_Y(4)}, 12, "Shape score", true)
    // AUDIT D1 (CRITICAL, fixed): ui::NumberField's 4th positional is STEP,
    // not a default value — the widget has no default-value parameter
    // (value_ starts at 0, is clipped into range, then overwritten by
    // apply_settings_to_ui's set_value). This line used to pass
    // DEFAULT_SHAPE_SIM_THRESHOLD_PCT (then 50) as step over the range
    // {50,100}, so the encoder/keyboard could only ever produce 50 and 100
    // and the 55..95 "adaptive middle" was unreachable — while the README
    // promised "шаг 5". Now the named SHAPE_SIM_THRESHOLD_STEP_PCT (5,
    // static_asserted to tile MIN..MAX exactly).
    , field_shape_sim_pct_({UI_POS_X(15), UI_POS_Y(4)}, 3,
          {SHAPE_SIM_THRESHOLD_MIN_PCT, SHAPE_SIM_THRESHOLD_MAX_PCT},
          SHAPE_SIM_THRESHOLD_STEP_PCT, ' ')
    , field_spectrum_margin_({UI_POS_X(19), UI_POS_Y(5)}, 3, {5, 200}, 5, ' ')
    , field_spectrum_min_width_({UI_POS_X(20), UI_POS_Y(6)}, 3, {1, 100}, 1, ' ')
    , field_spectrum_max_width_({UI_POS_X(5), UI_POS_Y(5)}, 3, {2, 255}, 1, ' ')
    , field_spectrum_peak_sharpness_({UI_POS_X(5), UI_POS_Y(6)}, 3, {50, 250}, 5, ' ')
    , field_spectrum_peak_ratio_({UI_POS_X(12), UI_POS_Y(5)}, 3, {0, 255}, 5, ' ')
    // VLY (Step 9 valley): ABSOLUTE flank-margin threshold in raw dB units.
    // 0 = OFF (the whole block, including the O(width) dual-peak ridge scan,
    // is skipped outright). RAISING it LOOSENS the filter — the Step-9 pass
    // rule is "max flank margin < VLY". Range 0..200, step 5.
    // DEPENDENCY: the settings preview does NOT scale 0..200 linearly — it
    // normalizes the useful smooth-flank band 0..SPECTRUM_VALLEY_SMOOTH_REACH
    // (constants.hpp = 84) onto its pedestal and saturates above it, because
    // on a smooth monotone skirt the filter itself is inert above 84
    // (margin >= 3*(D+1)). Values > 84 still bite plateau / second-lobe
    // terrain inside the 6-bin probe window — that is why the UI range stays
    // 200 instead of being clamped to 84.
    , field_spectrum_valley_depth_({UI_POS_X(12), UI_POS_Y(6)}, 3, {0, 200}, 5, ' ')
    // AUDIT FIX W3 (step 5 -> 1): flatness_pct = floor(high_count * 100 /
    // width) with high_count >= 1 always, so its PASS region collapses as
    // floor(100/width) <= F — F=5 needs width >= 17 even with a single
    // >=90%-of-margin bin and unconditionally rejects every width <= 16;
    // F=10/15 are the same cliff one step lower (reject <= 9 / <= 6).
    // The useful band is ~30..60 (README):
    // with step 5 the encoder grid from a saved 0 could only land on the
    // kill-zone values 5/10/15/20, and ui::NumberField has no digit entry
    // (on_keyboard handles +/-/select only), so 43/47 were unreachable.
    // Step 1 makes the cliff and the useful band both traversable.
    , field_spectrum_flatness_({UI_POS_X(5), UI_POS_Y(7)}, 3, {0, 100}, 1, ' ')
    , field_spectrum_symmetry_({UI_POS_X(12), UI_POS_Y(7)}, 3, {0, 100}, 5, ' ')
    // Row 18 — 16 px tall so the row ends exactly on the view bottom (304).
    // UI_POS_Y_BOTTOM(2) + 20 px used to spill 4 px past the screen edge.
    , button_defaults_({UI_POS_X(0), UI_POS_Y(18), UI_POS_WIDTH(13), 16}, "DEFAULT")
    , button_about_({UI_POS_X(13), UI_POS_Y(18), UI_POS_WIDTH(2), 16}, "!")
    , button_save_({UI_POS_X(15), UI_POS_Y(18), UI_POS_WIDTH(14), 16}, "SAVE")
    , check_shape_bypass_({UI_POS_X(8), UI_POS_Y(8)}, 4, "Byp", true)
    // Robust width-anchor floor (audit fix W1 kill switch, DEFAULT ON).
    // AUDIT FIX (CRITICAL, fixed): ui::Checkbox width is 8*L+16 px (small
    // variant), NOT 8*L — the old X(19),Y(8) slot overlapped Md+ ([120,168)
    // vs [152,200) = 16 px) and SpDet ([176,240) vs [152,200) = 24 px); both
    // are paint AND focus rects, so the overlap corrupted D-pad traversal
    // as well as painting. Row 8 is packed to the 240 px edge (SpDet ends at
    // X(22)+64 = 240) and has no free slot for a 48 px checkbox. Row 7 right
    // of the Sym field (X(12)+24 px = 120) is free: X(16) = 128..176 with
    // the layout's usual 8 px gutter, disjoint from every other rect on the
    // row (focus geometry rule: same row, disjoint columns). Same
    // visibility block: set_shape_filter_visibility() already gates RbF
    // with the rest of the shape section (spectrum_detection_enabled).
    , check_robust_width_floor_({UI_POS_X(16), UI_POS_Y(7)}, 4, "RbF", true)
    // Spatial envelope toggle (staircase fix, DEFAULT ON — "Env"). Row 7
    // right of RbF: RbF ends at X(16)+48 = 176, Env at X(23) = 184..232
    // with the layout's usual 8 px gutter, within the 240 px edge —
    // disjoint from every other rect on the row (focus geometry rule).
    // Same visibility block: set_shape_filter_visibility() gates Env with
    // the rest of the shape section (spectrum_detection_enabled).
    // small=true (16x16): the row geometry above assumes the small glyph;
    // the former small=false (24x24) painted past the 240 px screen edge.
    , check_spectrum_envelope_({UI_POS_X(23), UI_POS_Y(7)}, 4, "Env", true)
    // Envelope WIDTH ("Smt:", radius 1..4 → 3/5/7/9-tap). FREE row 9
    // (verified: no widget at UI_POS_Y(9); preview starts at row 10, y 160).
    // Label X(0)..X(40), field X(6) = 48..56 px — disjoint rects on the row,
    // both 16 px tall, focus order preserved (row 8 → 9 → 10).
    , field_spectrum_smooth_({UI_POS_X(6), UI_POS_Y(9)}, 1,
                             {SPECTRUM_SMOOTH_RADIUS_MIN, SPECTRUM_SMOOTH_RADIUS_MAX},
                             1, ' ')
    , check_median_enabled_({UI_POS_X(15), UI_POS_Y(8)}, 4, "Md+", true)
    // Threat shelf fields: length 4 — the range includes 4-glyph values
    // ("-120"); a 3-char field would paint outside its rect and leave stale
    // digits ("990" ghosts) when a 4-glyph value is replaced by a 3-glyph one.
    // Row 17: the previous row 16 sat underneath the row-15 checkboxes, so
    // the ladder could not be reached by pressing Down.
    , field_threat_low_({UI_POS_X(3), UI_POS_Y(17)}, 4, {RSSI_MIN_DBM, RSSI_MAX_DBM}, 1, ' ')
    , field_threat_medium_({UI_POS_X(11), UI_POS_Y(17)}, 4, {RSSI_MIN_DBM, RSSI_MAX_DBM}, 1, ' ')
    , field_threat_high_({UI_POS_X(19), UI_POS_Y(17)}, 4, {RSSI_MIN_DBM, RSSI_MAX_DBM}, 1, ' ')
    , field_threat_critical_({UI_POS_X(26), UI_POS_Y(17)}, 4, {RSSI_MIN_DBM, RSSI_MAX_DBM}, 1, ' ')
    // Zero-heap selector over the Flash CFAR_OPTIONS table (was an
    // ui::OptionsField with 7 options ≈ 196 B of heap + transient reallocs).
    , field_cfar_mode_({UI_POS_X(5), UI_POS_Y(0)}, 7)
    , field_cfar_ref_cells_({UI_POS_X(16), UI_POS_Y(0)}, 2, {4, 64}, 4, ' ')
    , field_cfar_guard_cells_({UI_POS_X(22), UI_POS_Y(0)}, 1, {0, 8}, 1, ' ')
    , field_cfar_threshold_({UI_POS_X(27), UI_POS_Y(0)}, 3, {10, 100}, 5, ' ')
    , nav_(nav)
    , scanner_ptr_(scanner_ptr)
    , display_ptr_(display)
    , original_config_(config)
    , settings_()
    , settings_dirty_(false) {

    // Extract current scanner config into settings struct
    SettingsFileManager::extract_from_config(config, settings_);

    add_children({
        &preview_,
        &labels_,
        &labels_shape_,
        &field_scan_interval_,
        &field_rssi_threshold_,
        &field_volume_,
        &field_rssi_dec_cyc_,
        &field_freq_match_radius_,
        &check_audio_alerts_,
        &check_spectrum_visible_,
        &check_timeline_visible_,

        &check_dwell_enabled_,
        &check_confirm_count_,
        &field_confirm_count_,
        &field_miss_tolerance_,
        &check_spectrum_detection_,
        &field_neighbor_margin_,
        &check_neighbor_margin_,
        &check_noise_blacklist_,
        &check_rssi_variance_,
        &check_mahalanobis_,
        &field_mahalanobis_threshold_,
        &check_sensitive_mode_,
        &field_shape_sim_pct_,
        &field_spectrum_margin_,
        &field_spectrum_min_width_,
        &field_spectrum_max_width_,
        &field_spectrum_peak_sharpness_,
        &field_spectrum_peak_ratio_,
        &field_spectrum_valley_depth_,
        &field_spectrum_flatness_,
        &field_spectrum_symmetry_,
        &button_defaults_,
        &button_about_,
        &button_save_,
        &check_shape_bypass_,
        &check_robust_width_floor_,
        &check_spectrum_envelope_,
        &field_spectrum_smooth_,
        &check_median_enabled_,
        &field_cfar_mode_,
        &field_cfar_ref_cells_,
        &field_cfar_guard_cells_,
        &field_cfar_threshold_,
        &field_threat_low_,
        &field_threat_medium_,
        &field_threat_high_,
        &field_threat_critical_,
    });

    // Load persisted settings from SD card (overrides config-based defaults)
    // If load fails, settings_ retains constructor defaults
    (void)SettingsFileManager::load(settings_);

    // Populate UI fields from loaded settings
    apply_settings_to_ui();

    // --- Callbacks ---

    field_scan_interval_.on_change = [this](int32_t v) {
        settings_.scan_interval_ms = static_cast<uint32_t>(v);
        settings_dirty_ = true;
    };

    field_rssi_threshold_.on_change = [this](int32_t v) {
        settings_.alert_rssi_threshold_dbm = -20 - v;
        settings_.scan_sensitivity = static_cast<uint8_t>(v);
        // Detection threshold must stay below the medium threat threshold,
        // otherwise the LOW band collapses (LOW becomes unreachable).
        normalize_threat_ladder(4);
        settings_dirty_ = true;
    };

    field_volume_.on_change = [this](int32_t v) {
        settings_.volume = static_cast<uint8_t>(v);
        portapack::receiver_model.set_normalized_headphone_volume(static_cast<uint8_t>(v));
        settings_dirty_ = true;
    };

    field_rssi_dec_cyc_.on_change = [this](int32_t v) {
        settings_.rssi_decrease_cycles = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    field_freq_match_radius_.on_change = [this](int32_t v) {
        settings_.freq_match_radius_mhz = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    check_audio_alerts_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.audio_alerts_enabled = v;
        AudioAlertManager::set_enabled(v);
        settings_dirty_ = true;
    };

    check_spectrum_visible_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.spectrum_visible = v;
        if (display_ptr_ != nullptr) {
            display_ptr_->set_spectrum_visible(v);
        }
        settings_dirty_ = true;
    };

    check_timeline_visible_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.timeline_visible = v;
        if (display_ptr_ != nullptr) {
            display_ptr_->set_timeline_visible(v);
        }
        settings_dirty_ = true;
    };



    check_dwell_enabled_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.dwell_enabled = v;
        settings_dirty_ = true;
    };

    check_confirm_count_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.confirm_count_enabled = v;
        // NOTE: use hidden(), not visible(). Widget::visible() only tracks a
        // UI-automation flag — ui::Painter::paint_widget() overwrites it to
        // true unconditionally for any non-hidden widget, so the old
        // visible(false) call never hid anything and never removed the field
        // from ui::FocusManager::update (which only consults hidden()).
        field_confirm_count_.hidden(!v);
        set_dirty();
        settings_dirty_ = true;
    };

    field_confirm_count_.on_change = [this](int32_t v) {
        settings_.confirm_count = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    field_miss_tolerance_.on_change = [this](int32_t v) {
        settings_.miss_tolerance = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    check_noise_blacklist_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.noise_blacklist_enabled = v;
        settings_dirty_ = true;
    };

    check_spectrum_detection_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.spectrum_detection_enabled = v;
        set_shape_filter_visibility(v);
        settings_dirty_ = true;
    };

    check_neighbor_margin_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.neighbor_margin_db = v ? DEFAULT_NEIGHBOR_MARGIN_DB : 0;
        settings_dirty_ = true;
    };

    field_neighbor_margin_.on_change = [this](int32_t v) {
        settings_.neighbor_margin_db = v;
        settings_dirty_ = true;
    };

    check_rssi_variance_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.rssi_variance_enabled = v;
        settings_dirty_ = true;
    };

    // "Mar" is the BASE of the Step-3 gate (README §14). The scanner applies
    // shape_gate_margin(): normal mode + Sens>75 → Mar + (Sens-75)/2
    // (fresh default Sens 85 → effective gate = Mar+5, so Mar=10 gates at 15);
    // Sensitive ("Sens") mode → Mar is the CAP on the NOISE-ADAPTIVE gate
    // clamp(3σ_IQR, 8, Mar) (A-5: raw Mar — the old Mar−2 cap collapsed
    // the clamp to [8,8] at the default Mar 10) — in clean noise the gate
    // opens below Mar, so
    // ±5..10 here cannot cliff-kill a target the measured noise justifies
    // (constants.hpp SHAPE_ADAPT_*). Single source of truth:
    // DroneScanner::shape_gate_margin().
    field_spectrum_margin_.on_change = [this](int32_t v) {
        settings_.spectrum_margin = static_cast<uint8_t>(v);
        update_preview();
        settings_dirty_ = true;
    };

    field_spectrum_min_width_.on_change = [this](int32_t v) {
        settings_.spectrum_min_width = static_cast<uint8_t>(v);
        if (settings_.spectrum_min_width > settings_.spectrum_max_width) {
            settings_.spectrum_max_width = settings_.spectrum_min_width;
            field_spectrum_max_width_.set_value(settings_.spectrum_max_width);
        }
        update_preview();
        settings_dirty_ = true;
    };

    field_spectrum_max_width_.on_change = [this](int32_t v) {
        settings_.spectrum_max_width = static_cast<uint8_t>(v);
        if (settings_.spectrum_max_width < settings_.spectrum_min_width) {
            settings_.spectrum_min_width = settings_.spectrum_max_width;
            field_spectrum_min_width_.set_value(settings_.spectrum_min_width);
        }
        update_preview();
        settings_dirty_ = true;
    };

    field_spectrum_peak_sharpness_.on_change = [this](int32_t v) {
        settings_.spectrum_peak_sharpness = static_cast<uint8_t>(v);
        update_preview();
        settings_dirty_ = true;
    };

    field_spectrum_peak_ratio_.on_change = [this](int32_t v) {
        settings_.spectrum_peak_ratio = static_cast<uint8_t>(v);
        update_preview();
        settings_dirty_ = true;
    };

    field_spectrum_valley_depth_.on_change = [this](int32_t v) {
        settings_.spectrum_valley_depth = static_cast<uint8_t>(v);
        update_preview();
        settings_dirty_ = true;
    };

    field_spectrum_flatness_.on_change = [this](int32_t v) {
        settings_.spectrum_flatness = static_cast<uint8_t>(v);
        update_preview();
        settings_dirty_ = true;
    };

    field_spectrum_symmetry_.on_change = [this](int32_t v) {
        settings_.spectrum_symmetry = static_cast<uint8_t>(v);
        update_preview();
        settings_dirty_ = true;
    };

    // SAVE button: apply to scanner + save to SD card
    // FIX: Eliminated 160-byte exc[4][5] stack array by writing sweep fields
    // directly to settings_ BEFORE apply_to_config() overwrites them.
    // Stack budget: ~150 bytes (was ~310 bytes).
    button_save_.on_select = [this](ui::Button&) {
        // Commit logic lives in commit_to_scanner() — shared with the
        // destructor (apply-on-exit): the field callbacks only STAGE values
        // into settings_, so both exit paths must push them to the scanner.
        if (!commit_to_scanner()) {
            // Lazy static: ONE heap allocation on first open instead of a
            // fresh temporary per open. Framework ModalMessageView copies
            // the message anyway (title_/message_ are std::string), so a
            // temporary literal here would double the per-open cost.
            static const std::string k_invalid_settings_msg{
                "Invalid settings.\nCheck min<=max\nand valid ranges."};
            nav_.display_modal("Error", k_invalid_settings_msg);
            return;
        }
        settings_dirty_ = false;  // committed — destructor re-commit skipped
        save_settings_to_sd();
        nav_.pop();
    };

    button_defaults_.on_select = [this](ui::Button&) {
        settings_ = SettingsStruct();
        portapack::receiver_model.set_normalized_headphone_volume(settings_.volume);
        settings_dirty_ = true;
        apply_settings_to_ui();
    };

    button_about_.on_select = [this](ui::Button&) {
        // Lazy static (~190 B): one heap allocation on first open instead of
        // two per open (source temporary + ModalMessageView copy). Content is
        // intentionally NOT shortened to <=15-char lines — the per-paint
        // split_string() vector cost is framework-side and unaffected.
        static const std::string k_about_msg{
            "Author: Kuznetsov Maxim\n"
            "Orenburg\n"
            "Card: 2202 20202 5787 1695\n"
            "YooMoney: 41001810704697\n"
            "TON: UQCdtMxQB5zbQBOICkY90l\n"
            "TQQqcs8V-V28Bf2AGvl8xOc5HR\n"
            "Telegram: @max_ai_master\n"
            "TM PowerHamster2188"};
        nav_.display_modal("About", k_about_msg);
    };

    // Median filter toggle (spike rejection on RSSI samples)
    check_median_enabled_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.median_enabled = v;
        settings_dirty_ = true;
    };

    // Very-strong shape-filter bypass toggle (default OFF)
    check_shape_bypass_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.shape_bypass_enabled = v;
        settings_dirty_ = true;
    };

    // Robust width-anchor floor toggle (audit fix W1, default ON). Uncheck
    // = field kill switch: the width gates fall back to the legacy p25
    // anchor (byte-identical) — A/B against the bridging cost documented in
    // ScanConfig::robust_width_floor_enabled.
    check_robust_width_floor_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.robust_width_floor_enabled = v;
        settings_dirty_ = true;
    };

    // Spatial envelope toggle (staircase fix, default ON). Check = the
    // 3-tap max-of-neighbours envelope feeds the crest topology test and the
    // shape chain (fills one-bin notches on jagged slopes); uncheck = the
    // legacy raw path, byte-for-byte.
    check_spectrum_envelope_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.spectrum_envelope_enabled = v;
        settings_dirty_ = true;
    };

    // Smoothing radius — the width knob for BOTH consumers of one number: the
    // detector envelope the "Env" checkbox gates (max-of-neighbours, BINS)
    // and the chart's white smoothing line (Savitzky-Golay fit, COLUMNS —
    // savitzky_golay.hpp). Range already enforces 1..4; clamp defensively
    // against out-of-range pushes. 0 is deliberately unreachable (that is
    // what the Env checkbox's OFF state means — the chart then traces the
    // raw vertex series).
    field_spectrum_smooth_.on_change = [this](int32_t v) {
        if (v < SPECTRUM_SMOOTH_RADIUS_MIN) v = SPECTRUM_SMOOTH_RADIUS_MIN;
        if (v > SPECTRUM_SMOOTH_RADIUS_MAX) v = SPECTRUM_SMOOTH_RADIUS_MAX;
        settings_.spectrum_smooth_radius = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    // CFAR callbacks
    field_cfar_mode_.on_change_ctx = this;
    field_cfar_mode_.on_change = [](void* ctx, size_t, int32_t v) {
        auto* self = static_cast<DroneSettingsView*>(ctx);
        self->settings_.cfar_mode = static_cast<CFARMode>(v);
        self->settings_dirty_ = true;
    };

    field_cfar_ref_cells_.on_change = [this](int32_t v) {
        settings_.cfar_ref_cells = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    field_cfar_guard_cells_.on_change = [this](int32_t v) {
        settings_.cfar_guard_cells = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    field_cfar_threshold_.on_change = [this](int32_t v) {
        settings_.cfar_threshold_x10 = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    // Mahalanobis gate callbacks
    check_mahalanobis_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.mahalanobis_enabled = v;
        settings_dirty_ = true;
    };

    // Sensitive mode toggle
    check_sensitive_mode_.on_select = [this](ui::Checkbox&, bool v) {
        settings_.sensitive_mode = v;
        settings_dirty_ = true;
    };

    // "Shape score" — minimum share of agreeing similarity steps. Only read
    // by the scanner while sensitive_mode is ON; always editable so the
    // threshold can be pre-tuned before enabling Sens.
    field_shape_sim_pct_.on_change = [this](int32_t v) {
        settings_.shape_sim_threshold_pct = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    field_mahalanobis_threshold_.on_change = [this](int32_t v) {
        settings_.mahalanobis_threshold_x10 = static_cast<uint8_t>(v);
        settings_dirty_ = true;
    };

    // Threat threshold callbacks — enforce ordering: low <= medium <= high <= critical
    // AND keep medium above the detection threshold (guarantees a non-empty LOW band).
    // trigger_change=false prevents re-entrant callback chains when auto-adjusting neighbors.
    field_threat_low_.on_change = [this](int32_t v) {
        settings_.threat_low_dbm = v;
        normalize_threat_ladder(0);
        settings_dirty_ = true;
    };

    field_threat_medium_.on_change = [this](int32_t v) {
        settings_.threat_medium_dbm = v;
        normalize_threat_ladder(1);
        settings_dirty_ = true;
    };

    field_threat_high_.on_change = [this](int32_t v) {
        settings_.threat_high_dbm = v;
        normalize_threat_ladder(2);
        settings_dirty_ = true;
    };

    field_threat_critical_.on_change = [this](int32_t v) {
        settings_.threat_critical_dbm = v;
        normalize_threat_ladder(3);
        settings_dirty_ = true;
    };

}

bool DroneSettingsView::commit_to_scanner() noexcept {
    if (scanner_ptr_ == nullptr) return false;

    // Step 1: stash LIVE sweep fields from the scanner (SWP view may have
    // changed them after this view's ctor snapshot) into settings_ — the
    // struct BOTH consumers (SD save, apply below) read from.
    scanner_ptr_->get_config(g_workspace_cfg);
    settings_.sweep_start_freq = g_workspace_cfg.sweep_start_freq;
    settings_.sweep_end_freq = g_workspace_cfg.sweep_end_freq;
    settings_.sweep_step_freq = g_workspace_cfg.sweep_step_freq;
    settings_.sweep2_start_freq = g_workspace_cfg.sweep2_start_freq;
    settings_.sweep2_end_freq = g_workspace_cfg.sweep2_end_freq;
    settings_.sweep2_step_freq = g_workspace_cfg.sweep2_step_freq;
    settings_.sweep2_enabled = g_workspace_cfg.sweep2_enabled;
    settings_.sweep3_start_freq = g_workspace_cfg.sweep3_start_freq;
    settings_.sweep3_end_freq = g_workspace_cfg.sweep3_end_freq;
    settings_.sweep3_step_freq = g_workspace_cfg.sweep3_step_freq;
    settings_.sweep3_enabled = g_workspace_cfg.sweep3_enabled;
    settings_.sweep4_start_freq = g_workspace_cfg.sweep4_start_freq;
    settings_.sweep4_end_freq = g_workspace_cfg.sweep4_end_freq;
    settings_.sweep4_step_freq = g_workspace_cfg.sweep4_step_freq;
    settings_.sweep4_enabled = g_workspace_cfg.sweep4_enabled;
    // Shelf offset is LIVE (edited from the main screen dial): stash it so a
    // Settings-view commit/save cannot clobber the user's value with the
    // ctor-snapshot default (apply_to_config below re-pushes it too).
    settings_.sweep_shelf_offset = g_workspace_cfg.sweep_shelf_offset;
    for (uint8_t w = 0; w < MAX_SWEEP_WINDOWS; ++w) {
        for (uint8_t i = 0; i < DETECTION_WINDOWS_PER_WINDOW; ++i) {
            // Both sides store the MHz mirror — direct POD copy.
            settings_.sweep_det_win_start_mhz[w][i] =
                g_workspace_cfg.sweep_det_win_start_mhz[w][i];
            settings_.sweep_det_win_end_mhz[w][i] =
                g_workspace_cfg.sweep_det_win_end_mhz[w][i];
            settings_.sweep_det_win_name_idx[w][i] =
                g_workspace_cfg.sweep_det_win_name_idx[w][i];
        }
    }

    // Step 2: rebuild from the ctor snapshot + user edits, then push.
    // apply_to_config() copies the (now-fresh) sweep fields from settings_
    // into g_workspace_cfg, so the scanner receives the correct sweep
    // config via set_config(). Validation failure keeps the old config.
    g_workspace_cfg = original_config_;
    SettingsFileManager::apply_to_config(settings_, g_workspace_cfg);
    return scanner_ptr_->set_config(g_workspace_cfg) == ErrorCode::SUCCESS;
}

DroneSettingsView::~DroneSettingsView() noexcept {
    // APPLY-ON-EXIT (D2 fix): every field callback only staged settings_ +
    // settings_dirty_ — before this fix the scanner received edits ONLY via
    // the SAVE button, so tweaks made and verified with the Back button were
    // silently discarded ("I turn the knobs, the filters do nothing").
    // Contract: Back = apply to the live scanner (session-only), SAVE =
    // apply + persist to SD. While this view is open the parent has stopped
    // the scanner thread and spectrum streaming (button_settings_ in
    // drone_scanner_ui.cpp), so DATA_MUTEX is uncontended here.
    // Validation failure inside set_config keeps the previous config —
    // fail-safe; no modal is possible mid-destruction.
    if (!settings_dirty_) return;
    (void)commit_to_scanner();
}

void DroneSettingsView::paint(ui::Painter& painter) {
    // A full repaint must start from a clean slate. Hiding a widget
    // (set_shape_filter_visibility / confirm-count toggle) leaves its old
    // glyphs on screen because ui::Painter::paint_widget only SKIPS a hidden
    // widget — it never erases it. Filling the background here is what
    // actually removes them; this runs whenever the view is marked dirty,
    // which set_shape_filter_visibility() does explicitly.
    painter.fill_rectangle(screen_rect(), style().background);
}

void DroneSettingsView::focus() {
    field_scan_interval_.focus();
}

// ============================================================================
// UI Population
// ============================================================================

void DroneSettingsView::apply_settings_to_ui() noexcept {
    // Sync the gate tracker BEFORE any set_value() can fire the Sens on_change
    // callback (e.g. the DEFAULTS button path, where callbacks are already
    // attached): this makes the ladder-translation delta zero for a pure
    // reload, so loaded/default shelf values are never spuriously shifted.
    prev_gate_dbm_ = settings_.alert_rssi_threshold_dbm;

    field_scan_interval_.set_value(settings_.scan_interval_ms);
    {
        const int32_t sens = -(settings_.alert_rssi_threshold_dbm + 20);
        field_rssi_threshold_.set_value(sens < 0 ? 0 : (sens > 100 ? 100 : sens));
    }
    field_volume_.set_value(static_cast<int32_t>(settings_.volume));
    field_rssi_dec_cyc_.set_value(static_cast<int32_t>(settings_.rssi_decrease_cycles));
    field_freq_match_radius_.set_value(static_cast<int32_t>(settings_.freq_match_radius_mhz));
    check_audio_alerts_.set_value(settings_.audio_alerts_enabled);
    check_spectrum_visible_.set_value(settings_.spectrum_visible);
    check_timeline_visible_.set_value(settings_.timeline_visible);

    check_dwell_enabled_.set_value(settings_.dwell_enabled);
    check_confirm_count_.set_value(settings_.confirm_count_enabled);
    field_confirm_count_.set_value(static_cast<int32_t>(settings_.confirm_count));
    field_confirm_count_.hidden(!settings_.confirm_count_enabled);
    field_miss_tolerance_.set_value(static_cast<int32_t>(settings_.miss_tolerance));
    check_noise_blacklist_.set_value(settings_.noise_blacklist_enabled);
    check_spectrum_detection_.set_value(settings_.spectrum_detection_enabled);
    field_spectrum_margin_.set_value(static_cast<int32_t>(settings_.spectrum_margin));
    field_spectrum_min_width_.set_value(static_cast<int32_t>(settings_.spectrum_min_width));
    field_spectrum_max_width_.set_value(static_cast<int32_t>(settings_.spectrum_max_width));
    field_spectrum_peak_sharpness_.set_value(static_cast<int32_t>(settings_.spectrum_peak_sharpness));
    field_spectrum_peak_ratio_.set_value(static_cast<int32_t>(settings_.spectrum_peak_ratio));
    field_spectrum_valley_depth_.set_value(static_cast<int32_t>(settings_.spectrum_valley_depth));
    field_spectrum_flatness_.set_value(static_cast<int32_t>(settings_.spectrum_flatness));
    field_spectrum_symmetry_.set_value(static_cast<int32_t>(settings_.spectrum_symmetry));
    check_neighbor_margin_.set_value(settings_.neighbor_margin_db > 0);
    field_neighbor_margin_.set_value(static_cast<int32_t>(settings_.neighbor_margin_db));
    check_rssi_variance_.set_value(settings_.rssi_variance_enabled);
    check_shape_bypass_.set_value(settings_.shape_bypass_enabled);
    check_robust_width_floor_.set_value(settings_.robust_width_floor_enabled);
    check_spectrum_envelope_.set_value(settings_.spectrum_envelope_enabled);
    // trigger_change=false: the init pass must not mark the view "already
    // modified" (same rationale as field_shape_sim_pct_).
    field_spectrum_smooth_.set_value(
        static_cast<int32_t>(settings_.spectrum_smooth_radius), false);
    check_median_enabled_.set_value(settings_.median_enabled);
    check_mahalanobis_.set_value(settings_.mahalanobis_enabled);
    field_mahalanobis_threshold_.set_value(static_cast<int32_t>(settings_.mahalanobis_threshold_x10));
    check_sensitive_mode_.set_value(settings_.sensitive_mode);
    // trigger_change=false: a fired on_change would set settings_dirty_ on
    // the very first paint, making the view open "already modified".
    field_shape_sim_pct_.set_value(
        static_cast<int32_t>(settings_.shape_sim_threshold_pct), false);
    field_cfar_mode_.set_by_value(static_cast<int32_t>(settings_.cfar_mode));
    field_cfar_ref_cells_.set_value(static_cast<int32_t>(settings_.cfar_ref_cells));
    field_cfar_guard_cells_.set_value(static_cast<int32_t>(settings_.cfar_guard_cells));
    field_cfar_threshold_.set_value(static_cast<int32_t>(settings_.cfar_threshold_x10));

    // Threat thresholds (trigger_change=false: suppress cascading callbacks during init)
    field_threat_low_.set_value(settings_.threat_low_dbm, false);
    field_threat_medium_.set_value(settings_.threat_medium_dbm, false);
    field_threat_high_.set_value(settings_.threat_high_dbm, false);
    field_threat_critical_.set_value(settings_.threat_critical_dbm, false);

    // Safety net: enforce the LOW-reachability invariant on any loaded/old config,
    // without disturbing the user's ordering choices (edited_field=4; the gate
    // tracker was synced above, so the translation delta is zero here).
    normalize_threat_ladder(4);

    // Set initial visibility based on spectrum detection state
    set_shape_filter_visibility(settings_.spectrum_detection_enabled);

    update_preview();
}

// ============================================================================
// Preview Update Helper
// ============================================================================

void DroneSettingsView::update_preview() noexcept {
    preview_.set_params(
        settings_.spectrum_margin,
        settings_.spectrum_min_width,
        settings_.spectrum_max_width,
        settings_.spectrum_peak_sharpness,
        settings_.spectrum_peak_ratio,
        settings_.spectrum_valley_depth,
        settings_.spectrum_flatness,
        settings_.spectrum_symmetry);
}

void DroneSettingsView::set_shape_filter_visibility(bool visible) noexcept {
    // NOTE ON hidden() vs visible(): Widget::visible() is NOT a hide switch.
    // ui::Painter::paint_widget() (firmware/common/ui_painter.cpp) sets
    // visible(true) for every non-hidden widget before painting it, so a
    // visible(false) here was silently undone on the next paint pass and the
    // fields never disappeared. ui::FocusManager::add_children() also filters
    // on hidden() only, so the old calls left all of these widgets in the
    // D-pad graph. hidden() is the flag that both the painter and the focus
    // manager honour.
    field_spectrum_margin_.hidden(!visible);
    field_spectrum_min_width_.hidden(!visible);
    field_spectrum_max_width_.hidden(!visible);
    field_spectrum_peak_sharpness_.hidden(!visible);
    field_spectrum_peak_ratio_.hidden(!visible);
    field_spectrum_valley_depth_.hidden(!visible);
    field_spectrum_flatness_.hidden(!visible);
    field_spectrum_symmetry_.hidden(!visible);
    check_shape_bypass_.hidden(!visible);
    check_robust_width_floor_.hidden(!visible);
    check_spectrum_envelope_.hidden(!visible);
    field_spectrum_smooth_.hidden(!visible);
    check_median_enabled_.hidden(!visible);
    // CFAR fields are also gated by spectrum detection
    field_cfar_mode_.hidden(!visible);
    field_cfar_ref_cells_.hidden(!visible);
    field_cfar_guard_cells_.hidden(!visible);
    field_cfar_threshold_.hidden(!visible);
    // Captions belong to the gated block — without this they would float
    // with no fields next to them.
    labels_shape_.hidden(!visible);
    // The preview renders the shape filter; it is meaningless while the
    // filter is disabled.
    preview_.hidden(!visible);

    // A hidden widget is only SKIPPED by the painter, never erased, so the
    // view has to repaint from a clean background to actually clear the
    // vacated rows (and to redraw them when re-enabled).
    set_dirty();
}

// ============================================================================
// Threat Ladder Normalization
// ============================================================================
//
// Enforces ordering plus the LOW-reachability invariants after any threat-field
// or sensitivity edit:
//   (1) low <= medium <= high <= critical
//   (2) medium > detection_threshold + RSSI_MIN_MEDIUM_ABOVE_DETECTION_DB
//   (3) On a Sens change, the WHOLE ladder is translated by the gate delta
//       (prev_gate_dbm_ -> settings_.alert_rssi_threshold_dbm)
//
// Invariant (2) is the LOW-reachability guarantee: a signal that just passes
// the detection gate (threshold + 2 dB hysteresis) must still have room to
// classify as LOW. If detection is raised up to/beyond medium, every detected
// signal would classify MEDIUM+ and LOW would never appear on screen.
//
// Invariant (3) makes all four threat shelves ("полки") move COHERENTLY when
// the user changes Sensitivity: every shelf shifts by the same delta, so the
// user-tuned gaps between shelves are preserved. (The previous design dragged
// only LOW along the gate via a stored offset — with factory defaults that
// offset was zero, so visibly only Lo moved, and it tracked the raw gate.)
//
// @param edited_field 0=low, 1=medium, 2=high, 3=critical, 4=detection (Sens).
//                     Used to prioritize the field the user just touched, while
//                     neighboring thresholds are auto-adjusted to keep order.
//                     On Sens edits (4), translation is anchored to the gate
//                     delta recorded in prev_gate_dbm_; prev_gate_dbm_ is
//                     refreshed at the end of the call.
void DroneSettingsView::normalize_threat_ladder(uint8_t edited_field) noexcept {
    // Priority order: the edited field's value wins; neighbors are pushed up
    // or down only to satisfy ordering relative to it.
    int32_t low = settings_.threat_low_dbm;
    int32_t medium = settings_.threat_medium_dbm;
    int32_t high = settings_.threat_high_dbm;
    int32_t critical = settings_.threat_critical_dbm;

    // When the detection gate (Sens) changes, translate the ENTIRE ladder by
    // the gate delta so all shelves move together. clip() is monotone, so a
    // uniform shift + clamp can never invert the low<=medium<=high<=critical
    // ordering. Stack: ~48 bytes total for this function.
    if (edited_field == 4) {
        const int32_t gate_delta =
            settings_.alert_rssi_threshold_dbm - prev_gate_dbm_;
        if (gate_delta != 0) {
            low = clip(low + gate_delta, RSSI_MIN_DBM, RSSI_MAX_DBM);
            medium = clip(medium + gate_delta, RSSI_MIN_DBM, RSSI_MAX_DBM);
            high = clip(high + gate_delta, RSSI_MIN_DBM, RSSI_MAX_DBM);
            critical = clip(critical + gate_delta, RSSI_MIN_DBM, RSSI_MAX_DBM);
        }
    }

    // Median-clamp: restore ordering, preserving the edited value.
    switch (edited_field) {
        case 4:  // Detection (Sens) edited: the whole ladder was translated
                 // above; uniform shift + monotone clamp preserves order, but
                 // cap LOW at medium as a belt-and-braces guard (the
                 // LOW-reachability invariant below still guards the gap).
            if (low > medium) low = medium;
            break;
        case 0:  // LOW edited
            if (low > medium) medium = low;
            if (high < medium) high = medium;
            if (critical < high) critical = high;
            break;
        case 1:  // MEDIUM edited
            if (low > medium) low = medium;
            if (high < medium) high = medium;
            if (critical < high) critical = high;
            break;
        case 2:  // HIGH edited
            if (medium > high) medium = high;
            if (low > medium) low = medium;
            if (critical < high) critical = high;
            break;
        case 3:  // CRITICAL edited
            if (high > critical) high = critical;
            if (medium > high) medium = high;
            if (low > medium) low = medium;
            break;
        default:
            break;
    }

    // LOW-reachability invariant: keep medium strictly above the detection gate,
    // leaving at least a small LOW band. Only raises medium upward; lowering it
    // below the gate would otherwise silence LOW entirely.
    const int32_t min_medium = settings_.alert_rssi_threshold_dbm
        + RSSI_MIN_MEDIUM_ABOVE_DETECTION_DB;
    if (medium < min_medium) {
        medium = min_medium;
        if (high < medium) high = medium;
        if (critical < high) critical = high;
    }

    // Final clamp to valid RSSI range (NumberField clips anyway on set_value).
    low = clip(low, RSSI_MIN_DBM, RSSI_MAX_DBM);
    medium = clip(medium, RSSI_MIN_DBM, RSSI_MAX_DBM);
    high = clip(high, RSSI_MIN_DBM, RSSI_MAX_DBM);
    critical = clip(critical, RSSI_MIN_DBM, RSSI_MAX_DBM);

    // Track the gate so the next Sens edit translates the ladder by the true
    // delta (encoder steps fire one on_change per click).
    if (edited_field == 4) {
        prev_gate_dbm_ = settings_.alert_rssi_threshold_dbm;
    }

    settings_.threat_low_dbm = low;
    settings_.threat_medium_dbm = medium;
    settings_.threat_high_dbm = high;
    settings_.threat_critical_dbm = critical;

    // Reflect any auto-adjustment back onto the widgets without re-entrancy.
    field_threat_low_.set_value(low, false);
    field_threat_medium_.set_value(medium, false);
    field_threat_high_.set_value(high, false);
    field_threat_critical_.set_value(critical, false);
}

// ============================================================================
// SD Card Save (via centralized SettingsFileManager)
// ============================================================================

void DroneSettingsView::save_settings_to_sd() noexcept {
    (void)SettingsFileManager::save(scanner_ptr_, settings_);
}

} // namespace drone_analyzer