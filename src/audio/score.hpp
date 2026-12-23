#pragma once
#include "media/encoder.hpp"

namespace vy {
/// Composes and synthesises the soundtrack of the film from nothing but sines and noise.
Track composeScore();
bool writeWav(const std::string& path, const Track& t);
}  // namespace vy
