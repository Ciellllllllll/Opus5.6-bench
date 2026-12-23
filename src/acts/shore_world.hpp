// Builds what the shore needs for one frame: the five-dimensional tiling, the sky, the state.
#pragma once
#include <vector>

#include "scene/causeway.hpp"

namespace vy {

constexpr float T_WINDOW = 124.f;     // the camera leaves the cathedral through its open window
constexpr float T_CRYSTAL = 210.f;    // ... and is lost in the four-dimensional crystal

ShoreState shoreState(float t);

class ShoreWorld {
public:
    static ShoreWorld& get();
    /// Prepares scene and states for the shutter interval [t, t + shutter].
    void prepare(float t, float shutter, int width);
    /// A frozen moment, for looking at the shore from another act.
    void prepareAt(float t, int width) { prepare(t, 0.f, width); }
    ShoreScene scene;
    ShoreState s0, s1;

private:
    void buildTiles(float t, float shutter);
    void buildSky(float t, int width);
    void findEntry();
    float entry_ = -1.f;
    vec3 portFace_;
    Buffer<Tile> tiles_;
    Buffer<int> start_, index_;
    Buffer<vec2> bound_;
    Buffer<vec4> pano_, haze_;
    std::vector<Tile> ht_;
    std::vector<int> hs_, hi_;
    std::vector<vec2> hb_;
};

}  // namespace vy
