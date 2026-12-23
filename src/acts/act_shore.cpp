// ACT IV & V - the five-dimensional causeway and the ocean it runs into.
#include "acts/shore_world.hpp"

namespace vy {
namespace {

struct ShoreAct {
    using State = ShoreState;
    ShoreScene scene;
    ShoreState s0, s1;
    float t0;
    HD State state(float t) const { return t <= t0 ? s0 : s1; }
    HD vec3 radiance(const State& st, vec3 pos, vec3 d, Rng& rng) const {
        return scene.radiance(st, pos, d, rng, rng.next());
    }
};

}  // namespace

void renderShore(const FrameJob& job) {
    ShoreWorld& w = ShoreWorld::get();
    w.prepare(job.t, job.shutter, job.w);
    ShoreAct k{w.scene, w.s0, w.s1, job.t};
    renderWith(job, k, 256);
}

}  // namespace vy
