#ifndef DRONE_ANALYZER_STATIC_LABELS_HPP_
#define DRONE_ANALYZER_STATIC_LABELS_HPP_

// ============================================================================
// static_labels.hpp — caption set drawn from a compile-time table in Flash
// ============================================================================
//
// A drop-in replacement for ui::Labels wherever NO caption ever changes after
// construction. Same motivation that makes CfarModeSelector replace
// ui::OptionsField: the payload belongs in .rodata, not on the heap.
//
// WHY ui::Labels COSTS REAL MEMORY HERE:
//   ui::Labels owns a std::vector<Label> where
//   Label = Point(4) + std::string(24) + Color(2) = 32 B after padding
//   (196 B / 7 entries = 28 B = 24 + 4 confirms std::string is 24 B).
//   N captions therefore cost N × 32 B of payload + one 8 B block header,
//   and that heap block is taken from the SAME arena that `new SomeView`
//   allocates from — on this target `.bss`, the stacks and the heap are one
//   64 KB region (LPC43xx_M0.ld: __heap_base__ = _end), so a caption vector
//   inside a view object eats exactly the bytes that would have funded that
//   view's own push (see push_guard.hpp). The vector is also grown inside the
//   very constructor the two-stage heap probe is trying to fund.
//
// WHY IT IS SAFE: every caption here is a string literal with a constant
// colour that is never re-set after construction, so the entries live in Flash
// and the widget keeps only a pointer plus a count (8 B, inside the view
// object — 4 B LESS per instance than the ui::Labels vector header).
//
// LAYERING: this is a pure presentation widget (ui::Widget subclass) with no
// knowledge of any view — it is used by drone_settings, drone_scanner_ui and
// drone_sweep_view alike, which is why it lives in its own header instead of
// being owned by the Settings view.
//
// SRAM: 8 B per instance (pointer + count), plus the inherited ui::Widget base.
// Heap: 0 B. Flash: 12 B per entry + the paint/getAccessibilityText bodies.
//
// NOTE: deliberately NO set_labels(). A caption that must change at runtime
// belongs in ui::Labels (see SweepWindowView::labels_, the window title).
// A runtime message that fits the SSO limit goes through ui::Labels with a
// capacity-1 vector, which never reallocates after the first set_labels() call.
//

#include <cstddef>
#include <string>

#include "ui_painter.hpp"
#include "ui_widget.hpp"

namespace drone_analyzer {

class StaticLabels : public ui::Widget {
public:
    struct Entry {
        ui::Point pos;
        const char* text;
        ui::Color color;
    };

    StaticLabels(const Entry* entries, size_t count) noexcept
        : ui::Widget(),
          entries_{entries},
          count_{count} {
    }

    StaticLabels(const StaticLabels&) = delete;
    StaticLabels(StaticLabels&&) = delete;
    StaticLabels& operator=(const StaticLabels&) = delete;
    StaticLabels& operator=(StaticLabels&&) = delete;

    void paint(ui::Painter& painter) override;
    void getAccessibilityText(std::string& result) override;
    void getWidgetName(std::string& result) override;

private:
    const Entry* entries_;
    size_t count_;
};

}  // namespace drone_analyzer

#endif  // DRONE_ANALYZER_STATIC_LABELS_HPP_
