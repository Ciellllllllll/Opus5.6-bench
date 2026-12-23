// The edit: which act is on screen when, and how it is graded.
#pragma once
#include "acts/act.hpp"
#include "film/post.hpp"

namespace vy {

constexpr float FILM_SECONDS = 240.f;

enum class Act { Kerr, Hypersphere, Shore };

struct Layer {
    Act act;
    float weight;
};

struct Shot {
    Layer layers[2];
    int count = 0;
    Grade grade;
    float effort = 1.f;     // scales the sample limit: dim halls are harder to light than suns
};

Shot shotAt(float t);

}  // namespace vy
