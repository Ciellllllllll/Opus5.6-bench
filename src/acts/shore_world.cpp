#include "acts/shore_world.hpp"

#include <algorithm>

namespace vy {
namespace {

constexpr Key CAM_X[] = {{112, -10.f}, {124, 0.f}, {132, 13.f}, {146, 40.f}, {158, 66.f}, {170, 98.f}, {184, 146.f}, {198, 200.f}, {206, 238.f}, {211, 249.f}};
constexpr Key CAM_Z[] = {{112, 2.2f}, {124, 1.9f}, {128, 1.15f}, {135, 7.6f}, {139, 7.4f}, {146, 9.3f}, {150, 6.0f}, {155, 2.3f}, {162, 5.5f}, {172, 13.f}, {182, 6.0f}, {190, 2.6f}, {198, 6.5f}, {207, 17.f}, {212, 17.f}};
constexpr Key PITCH[] = {{112, 0.f}, {124, 0.f}, {129, 0.05f}, {135, -0.62f}, {138, -0.58f}, {145, 0.02f}, {150, -0.04f}, {156, 0.12f}, {164, 0.05f}, {172, -0.07f}, {184, 0.02f}, {192, 0.09f}, {200, 0.12f}, {208, 0.f}};
constexpr Key ROLL[] = {{112, 0.f}, {125, 0.f}, {131, -0.12f}, {137, 0.25f}, {145, PI}, {146.5f, PI + 0.05f}, {155, TAU}, {162, TAU - 0.03f}, {174, TAU + 0.09f}, {188, TAU - 0.04f}, {200, TAU}};
constexpr Key FOV[] = {{112, 0.78f}, {124, 0.78f}, {134, 0.92f}, {160, 0.86f}, {180, 0.80f}, {200, 0.74f}, {208, 0.9f}};

const vec3 GEM_POS(250.f, 3.0f, 17.f);

float camY(float t) { return 1.4f * sinf((t - 124.f) * 0.16f) * smooth(124.f, 132.f, t) * (1.f - smooth(186.f, 204.f, t)) + 3.0f * smooth(186.f, 205.f, t); }

float sunElevation(float t) { constexpr Key E[] = {{110, 5.6f}, {150, 6.4f}, {166, 5.6f}, {186, 3.0f}, {200, 1.5f}, {212, 1.1f}};
    return track(E, t) * PI / 180.f; }

struct Pose { vec2 c; float h, g; };

/// Everything about one rhombus at one moment. (j,k): the two lattice directions it spans.
Pose tilePose(int j, int k, int nj, int nk, float t, const vec2* e, const vec2* ep, float seed, float flood) {
    // Position of the slice in the five-dimensional lattice: a drift through the two
    // perpendicular dimensions plus one along the body diagonal.
    float dt = t - 124.f;
    vec2 w(0.31f + 0.030f * dt, 0.17f + 0.021f * dt);
    float diag = 0.11f + 0.004f * dt, gam[5];
    for (int l = 0; l < 5; l++) gam[l] = dot(w, ep[l]) + diag;
    float a = nj - gam[j], b = nk - gam[k], det = cross2(e[j], e[k]);
    vec2 x((a * e[k].y - b * e[j].y) / det, (b * e[j].x - a * e[k].x) / det);
    vec2 c = e[j] * (nj + 0.5f) + e[k] * (nk + 0.5f);
    vec2 perp = ep[j] * (nj + 0.5f) + ep[k] * (nk + 0.5f);
    float sum = nj + nk + 1.f, sink = 0.f;
    for (int l = 0; l < 5; l++) {
        if (l == j || l == k) continue;
        float s = dot(x, e[l]) + gam[l];
        float m = floorf(s + 0.5f), d = s - m;
        float K = m + smooth(-0.022f, 0.022f, d);
        c = c + e[l] * K;
        perp = perp + ep[l] * K;
        sum += K;
        sink = maxf(sink, 1.f - smooth(0.018f, 0.075f, fabsf(d)));
    }
    Pose p;
    p.c = c;
    vec2 q = perp + w * 2.5f;
    float wave = cosf(q.x * 2.3f + 0.42f * dt) + cosf(q.y * 2.3f - 0.33f * dt) + 0.7f * sinf(sum * 1.7f + 0.5f * dt);
    float wave2 = cosf(q.x * 2.9f - 0.30f * dt + 1.f) + cosf(q.y * 1.9f + 0.37f * dt + 2.f) + 0.8f * cosf(sum * 2.1f - 0.4f * dt);
    float side = fabsf(c.y - 0.6f);
    float hall = 1.f - smooth(86.f, 128.f, c.x);
    float amp = lerpf(0.10f, 2.1f, smooth(2.2f, 13.f, side));
    float walls = 9.0f * smooth(5.f, 30.f, side) * hall;
    float base = -7.5f * smooth(84.f, 175.f, c.x);
    float isles = 2.6f * smooth(0.55f, 0.95f, noise3(vec3(c.x * 0.045f, c.y * 0.045f, 2.7f)) * 1.9f) * (1.f - hall) * smooth(9.f, 20.f, side) * 3.4f;
    p.h = base + walls + amp * wave * 0.62f + isles - 7.f * sink * (1.f - 0.6f * flood);
    // The hanging columns withdraw one after the other.
    float delay = 5.5f * seed + 0.045f * maxf(c.x - 40.f, 0.f);
    float up = smoother(148.f, 157.f, t - delay * 0.8f);
    p.g = 13.5f - 3.5f * smooth(10.f, 36.f, side) + (0.5f + amp) * wave2 * 0.8f + 5.f * sink + 130.f * up * up + 500.f * sq(smoother(164.f, 166.f, t));
    return p;
}

struct SkyBake {
    vec4* out;
    int w, h;
    SkyParams sp;
    vec3 sunHigh, zenith, horizon;
    uint seed;
    HD void operator()(int x, int y) const {
        vec3 d = panoDir((x + 0.5f) / w, (y + 0.5f) / h);
        vec3 c = airlight(d, sp.sun);
        // faint stars and high cirrus
        if (sp.night > 0.f) c += starLayer(d, 150, 0.35f, 0.05f, 1.6f, 0.0011f, 91u) * (sp.night * smooth(0.12f, 0.6f, d.z));
        float cz = maxf(d.z, 0.02f);
        vec3 q(d.x / cz * 0.55f + sp.time * 0.0016f, d.y / cz * 0.55f, 0.f);
        float ci = fbm3(vec3(q.x * 0.9f + 0.9f * noise3(q * 0.7f), q.y * 1.7f + 0.5f * noise3(q * 1.1f + vec3(5.f)), 1.f), 6, 0.6f);
        ci = smooth(0.02f, 0.62f, ci + 0.10f) * smooth(0.05f, 0.30f, d.z) * sp.cirrus;
        float mu = dot(d, sp.sun);
        c = c * (1.f - 0.35f * ci) + sunHigh * (SUN_E * ci * (0.045f + 0.32f * phaseHG(mu, 0.75f)));
        float j = u01(hash3u(x, y, (int)seed));
        vec4 cl = clouds(d, sp, sunHigh, zenith, horizon, j);
        c = c * cl.w + cl.xyz();
        out[(size_t)y * w + x] = vec4(c, 1.f);
    }
};

/// The same air without clouds: what distance fades into.
struct HazeBake {
    vec4* out;
    int w, h;
    vec3 sun, sunHigh;
    HD void operator()(int x, int y) const {
        vec3 d = panoDir((x + 0.5f) / w, (y + 0.5f) / h);
        vec3 c = airlight(d, sun);
        out[(size_t)y * w + x] = vec4(c * 0.8f + vec3(lum(c)) * vec3(0.10f, 0.13f, 0.18f), 1.f);
    }
};

}  // namespace

ShoreState shoreState(float t) {
    ShoreState s{};
    s.cam.pos = vec3(track(CAM_X, t), camY(t), track(CAM_Z, t));
    float yaw = 0.10f * sinf((t - 124.f) * 0.21f) * smooth(126.f, 136.f, t) * (1.f - smooth(176.f, 196.f, t));
    vec3 f(cosf(yaw), sinf(yaw), track(PITCH, t));
    float toGem = smooth(172.f, 196.f, t);
    f = lerp(normalize(f), normalize(GEM_POS - vec3(6.f * (1.f - smooth(200.f, 207.f, t)) - 40.f * smooth(203.f, 207.f, t), 0, 0) - s.cam.pos), toGem * 0.85f);
    aim(s.cam, f, vec3(0, 0, 1), track(ROLL, t));
    s.cam.tanHalf = track(FOV, t);
    s.time = t;
    s.water = -14.f + 13.72f * smooth(146.f, 163.f, t);
    s.waterOn = smooth(144.2f, 147.f, t);
    s.ceiling = 1.f - smooth(164.f, 166.f, t);
    s.glow = 1.f - smooth(148.f, 160.f, t);
    s.haze = lerpf(0.0034f, 0.0020f, smooth(140.f, 172.f, t));
    s.gemPos = GEM_POS;
    s.gemScale = lerpf(6.5f, 10.5f, smooth(150.f, 200.f, t));
    float g = t - 124.f;
    s.gemW = 0.42f * sinf(g * 0.23f + 0.4f);
    s.gemL = normalize(vec4(sinf(g * 0.11f) * vec3(0.36f, 0.48f, 0.8f), cosf(g * 0.11f)));
    s.gemR = normalize(vec4(sinf(g * 0.083f + 0.6f) * vec3(-0.6f, 0.64f, 0.48f), cosf(g * 0.083f + 0.6f)));
    s.gemGlow = 0.05f;
    s.choppy = lerpf(0.35f, 1.f, smooth(160.f, 180.f, t));
    return s;
}

/// When and through which face the camera enters the crystal.
void ShoreWorld::findEntry() {
    auto look = [&](float t, float& tn, vec3& face) {
        ShoreState s = shoreState(t);
        float tf; vec3 back;
        return scene.gemPlanes((s.cam.pos - s.gemPos) / s.gemScale, s.cam.fwd, s, tn, tf, face, back) && tf > 0.f;
    };
    float lo = 200.f, hi = T_CRYSTAL, tn;
    vec3 face;
    for (int i = 0; i < 24; i++) {
        float m = 0.5f * (lo + hi);
        if (look(m, tn, face) && tn < 0.f) hi = m; else lo = m;
    }
    look(lo, tn, portFace_);
    entry_ = hi;
}

ShoreWorld& ShoreWorld::get() {
    static ShoreWorld* w = new ShoreWorld;
    return *w;
}

void ShoreWorld::buildTiles(float t, float shutter) {
    vec2 e[5], ep[5];
    for (int l = 0; l < 5; l++) {
        e[l] = vec2(cosf(TAU * l / 5.f), sinf(TAU * l / 5.f));
        ep[l] = vec2(cosf(2.f * TAU * l / 5.f), sinf(2.f * TAU * l / 5.f));
    }
    constexpr float R = 104.f, INSET = 0.955f;
    vec3 cam = shoreState(t).cam.pos;
    vec2 ctr(cam.x + 62.f, cam.y);
    float flood = smooth(146.f, 163.f, t);
    ht_.clear();
    const int N = (int)(R * 0.4f) + 3;
    for (int j = 0; j < 5; j++)
        for (int k = j + 1; k < 5; k++) {
            int cj = (int)floorf(dot(ctr, e[j]) * 0.4f), ck = (int)floorf(dot(ctr, e[k]) * 0.4f);
            int gap = k - j;
            bool fat = gap == 1 || gap == 4;
            for (int nj = cj - N; nj <= cj + N; nj++)
                for (int nk = ck - N; nk <= ck + N; nk++) {
                    // cheap rejection before the full evaluation
                    float det = cross2(e[j], e[k]);
                    vec2 x((nj * e[k].y - nk * e[j].y) / det, (nk * e[j].x - nj * e[k].x) / det);
                    vec2 rough = x * 2.5f - ctr;
                    if (fabsf(rough.x) > R + 4.f || fabsf(rough.y) > R + 4.f) continue;
                    float seed = u01(hash3u(nj, nk, j * 5 + k));
                    Pose p0 = tilePose(j, k, nj, nk, t, e, ep, seed, flood);
                    Pose p1 = tilePose(j, k, nj, nk, t + shutter, e, ep, seed, flood);
                    ht_.push_back({p0.c, p1.c, e[j] * (0.5f * INSET), e[k] * (0.5f * INSET), p0.h, p1.h, p0.g, p1.g, fat ? 1.f : 0.f, seed});
                }
        }

    TileGrid g;
    g.n = (int)(2 * R);
    g.cell = 1.f;
    g.ox = floorf(ctr.x - R);
    g.oy = floorf(ctr.y - R);
    const int n = g.n;
    hs_.assign((size_t)n * n + 1, 0);
    hb_.assign((size_t)n * n, vec2(-1e9f, 1e9f));
    auto range = [&](const Tile& T, int& x0, int& x1, int& y0, int& y1) {
        float rx = fabsf(T.a.x) + fabsf(T.b.x), ry = fabsf(T.a.y) + fabsf(T.b.y);
        x0 = std::max(0, (int)floorf(minf(T.c0.x, T.c1.x) - rx - g.ox));
        x1 = std::min(n - 1, (int)floorf(maxf(T.c0.x, T.c1.x) + rx - g.ox));
        y0 = std::max(0, (int)floorf(minf(T.c0.y, T.c1.y) - ry - g.oy));
        y1 = std::min(n - 1, (int)floorf(maxf(T.c0.y, T.c1.y) + ry - g.oy));
    };
    int x0, x1, y0, y1;
    for (const Tile& T : ht_) {
        range(T, x0, x1, y0, y1);
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++) {
                hs_[(size_t)y * n + x + 1]++;
                vec2& b = hb_[(size_t)y * n + x];
                b.x = maxf(b.x, maxf(T.h0, T.h1));
                b.y = minf(b.y, minf(T.g0, T.g1));
            }
    }
    for (size_t i = 1; i < hs_.size(); i++) hs_[i] += hs_[i - 1];
    hi_.resize(hs_.back());
    std::vector<int> cursor(hs_.begin(), hs_.end() - 1);
    for (int i = 0; i < (int)ht_.size(); i++) {
        range(ht_[i], x0, x1, y0, y1);
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++) hi_[cursor[(size_t)y * n + x]++] = i;
    }
    if (tiles_.n < ht_.size()) tiles_.resize(ht_.size() + 4096);
    if (index_.n < hi_.size()) index_.resize(hi_.size() + 16384);
    start_.resize(hs_.size());
    bound_.resize(hb_.size());
    devUpload(tiles_.p, ht_.data(), ht_.size() * sizeof(Tile));
    devUpload(index_.p, hi_.data(), hi_.size() * sizeof(int));
    devUpload(start_.p, hs_.data(), hs_.size() * sizeof(int));
    devUpload(bound_.p, hb_.data(), hb_.size() * sizeof(vec2));
    g.tiles = tiles_.p; g.index = index_.p; g.start = start_.p; g.bound = bound_.p;
    scene.grid = g;
}

void ShoreWorld::buildSky(float t, int width) {
    SkyParams sp;
    float el = sunElevation(t), az = 0.30f;
    sp.sun = normalize(vec3(cosf(el) * cosf(az), cosf(el) * sinf(az), sinf(el)));
    sp.cover = 0.50f;
    sp.time = t;
    sp.cirrus = 0.8f;
    sp.night = 0.5f;
    int w = width >= 2500 ? 12288 : 6144, h = w / 5;
    pano_.resize((size_t)w * h);
    vec3 high = vexp(-opticalDepth(vec3(0, 0, R_GROUND + 2.2f), sp.sun, 24));
    SkyBake b{pano_.p, w, h, sp, high, airlight(vec3(0, 0, 1), sp.sun),
              airlight(normalize(vec3(-sp.sun.x, -sp.sun.y, 0.12f)), sp.sun) * 0.5f + airlight(normalize(vec3(sp.sun.x, sp.sun.y, 0.25f)), sp.sun) * 0.5f, 7u};
    parallelFor(w, h, b, 1024);
    scene.sky = {pano_.p, w, h};
    haze_.resize(2048 * 512);
    parallelFor(2048, 512, HazeBake{haze_.p, 2048, 512, sp.sun, high});
    scene.haze = {haze_.p, 2048, 512};
    scene.sp = sp;
    scene.sunC = sunColour(sp.sun);
}

void ShoreWorld::prepare(float t, float shutter, int width) {
    buildTiles(t, shutter);
    buildSky(t, width);
    H4 g = makeH4();
    for (int i = 0; i < GEM_CELLS; i++) scene.cells[i] = g.cells[i];
    scene.pix = 2.f * 0.85f / width;
    s0 = shoreState(t);
    s1 = shoreState(t + shutter);
    if (entry_ < 0.f) findEntry();
    for (ShoreState* s : {&s0, &s1}) {
        s->portFace = portFace_;
        s->port = 1.f - smoother(entry_, entry_ + 2.8f, s->time);
    }
}

}  // namespace vy
