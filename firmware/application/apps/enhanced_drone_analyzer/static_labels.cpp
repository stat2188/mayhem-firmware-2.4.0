#include "static_labels.hpp"

namespace drone_analyzer {

// ============================================================================
// StaticLabels — Flash-backed captions (see static_labels.hpp)
// ============================================================================

void StaticLabels::paint(ui::Painter& painter) {
    // Byte-for-byte the ui::Labels::paint() loop (ui_widget.cpp:426): the
    // captions are positioned from screen_pos() because this widget's own
    // rect stays empty, exactly like ui::Labels.
    // Stack: one ui::Point (8 B). Heap: 0 B (entries_ points into .rodata).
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
    // May build a transient string; every caller here is the accessibility
    // path, which is not on the scan/paint hot path. Heap: only if the
    // concatenated text exceeds the 15-char SSO buffer (rare, transient).
    result = "";
    for (size_t i = 0; i < count_; ++i) {
        result += entries_[i].text;
        result += ", ";
    }
}

void StaticLabels::getWidgetName(std::string& result) {
    result = "StaticLabels";  // 13 chars → SSO, no heap
}

}  // namespace drone_analyzer
