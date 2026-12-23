// ACT III - inside the three-sphere: linked circles of light, then the 120-cell cathedral.
#include "acts/paths.hpp"
#include "acts/shore_world.hpp"

namespace vy {
namespace {

/// The open window at the end of the cathedral. Behind it lies the five-dimensional causeway.
struct Window {
    bool on = false;
    vec4 cell;
    ShoreScene scene;
    ShoreState st;
    Camera here;
    HD bool open(vec4 c) const { return on && dot(c, cell) > 0.999f; }
    HD vec3 look(vec3 p, vec3 d, Rng& rng) const {
        const Camera& there = st.cam;
        vec3 q = (p - here.pos) * 3.f;
        vec3 o = there.pos + there.right * dot(q, here.right) + there.up * dot(q, here.up) + there.fwd * dot(q, here.fwd);
        vec3 v = there.right * dot(d, here.right) + there.up * dot(d, here.up) + there.fwd * dot(d, here.fwd);
        return scene.radiance(st, o, normalize(v), rng, 0.5f) * 1.25f;
    }
};

struct HyperAct {
    using State = HyperState;
    HyperScene scene;
    Window window;
    float pix;
    HD State state(float t) const { return hyperState(scene.g, t); }
    HD vec3 radiance(const State& st, vec3 pos, vec3 d, Rng& rng) const {
        return scene.radiance(st, pos, d, rng, pix, window);
    }
};

}  // namespace

void renderHypersphere(const FrameJob& job) {
    HyperAct k;
    k.scene.g = makeH4();
    k.pix = 2.f * 0.8f / job.w;
    if (job.t > 97.f) {
        ShoreWorld& w = ShoreWorld::get();
        w.prepare(job.t, job.shutter, job.w);
        const float arc = 1.88496f;    // centre of the cell behind the window
        k.window.on = true;
        k.window.cell = k.scene.g.P[3] * cosf(arc) + k.scene.g.along * sinf(arc);
        k.window.scene = w.scene;
        k.window.st = w.s0;
        k.window.here = k.state(job.t).cam;
    }
    renderWith(job, k, 256);
}

}  // namespace vy
