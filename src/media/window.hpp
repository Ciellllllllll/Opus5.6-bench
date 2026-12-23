#pragma once
#include <cstdint>
#include <memory>

#include "media/encoder.hpp"

namespace vy {

/// A bare window with sound: the picture fills it, nothing else is drawn.
/// Esc closes, F11 or double click toggles full screen, Space pauses, the arrow keys seek.
class Screen {
public:
    Screen(int w, int h, bool fullscreen, const Track& sound);
    ~Screen();
    /// Handles input. False once the viewer has closed the window.
    bool pump();
    /// Film time in seconds, driven by the sound card.
    double clock();
    /// Shows a w*h RGB picture, scaled to the window with its proportions kept.
    void show(const std::uint8_t* rgb, int w, int h);

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace vy
