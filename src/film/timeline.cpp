#include "film/timeline.hpp"

#include "acts/paths.hpp"
#include "acts/shore_world.hpp"

namespace vy {

Shot shotAt(float t) {
    Shot s;
    auto add = [&](Act a, float w) { s.layers[s.count++] = {a, w}; };
    // Inside the crystal the shore dissolves into the last act.
    float back = smooth(T_RETURN, T_CRYSTAL, t);
    float hall = smooth(114.f, T_WINDOW, t) * (1.f - smooth(160.f, 166.f, t));
    if (t < T_HYPER) add(Act::Kerr, 1.f);
    else if (t < T_WINDOW) add(Act::Hypersphere, 1.f);
    else {
        // both layers are graded together, so exposure differences are folded into the weights
        if (back < 1.f) add(Act::Shore, 1.f - back);
        if (back > 0.f) add(Act::Kerr, back);
        s.grade.exposure = lerpf(lerpf(1.25f, 0.55f, smooth(150.f, 164.f, t)), 1.f, back);
    }
    s.effort = 1.f + 0.7f * hall;
    s.grade.denoise = lerpf(s.grade.denoise, 0.9f, hall);
    return s;
}

}  // namespace vy
