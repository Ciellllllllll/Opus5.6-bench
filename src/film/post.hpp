// The virtual camera's lens, film stock and lab.
#pragma once
#include <cstdint>

#include "core/parallel.hpp"

namespace vy {

struct Grade {
    float exposure = 1.f;
    float bloom = 0.06f;        // fraction of light scattered in the lens
    float halation = 0.f;       // extra warm scatter
    float saturation = 1.15f;
    float contrast = 1.12f;
    float vignette = 0.25f;
    float grain = 0.012f;
    float aberration = 0.0006f;
    float white = 0.f;          // 0..1 fade to white (applied in scene light)
    float black = 0.f;          // 0..1 fade to black
    vec3 tint = vec3(1.f);
    float denoise = 0.7f;
};

class Lab {
public:
    void resize(int w, int h);
    /// Develops the accumulated light into 8-bit RGB (w*h*3) or NV12 (w*h*3/2, BT.709 limited).
    void develop(const vec4* accum, const float* variance, const Grade& g, uint seed, bool nv12, std::uint8_t* hostOut);

private:
    static constexpr int LEVELS = 9;
    int w_ = 0, h_ = 0;
    int lw_[LEVELS]{}, lh_[LEVELS]{};
    Buffer<vec4> down_[LEVELS], up_[LEVELS];
    Buffer<vec4> clean_;
    Buffer<float> var_;
    Buffer<std::uint8_t> out_;
};

}  // namespace vy
