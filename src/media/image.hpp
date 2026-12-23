#pragma once
#include <cstdint>
#include <string>

namespace vy {
/// Writes 8-bit RGB as a PNG file.
bool writePng(const std::string& path, int w, int h, const std::uint8_t* rgb);
}  // namespace vy
