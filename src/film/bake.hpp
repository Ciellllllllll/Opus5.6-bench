#pragma once
#include "core/math.hpp"

namespace vy {
/// Fills six n*n cube faces with the diffuse light of the galaxy.
void bakeGalaxy(vec4* out, int n);
}  // namespace vy
