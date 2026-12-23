#include "film/post.hpp"

#include "acts/act.hpp"

namespace vy {
namespace {

struct Img {
    const vec4* p;
    int w, h;
    HD vec3 at(int x, int y) const {
        x = maxi(0, mini(w - 1, x));
        y = maxi(0, mini(h - 1, y));
        return p[(size_t)y * w + x].xyz();
    }
    HD vec3 bilinear(float u, float v) const {   // u,v in [0,1]
        float x = u * w - 0.5f, y = v * h - 0.5f;
        float fx = floorf(x), fy = floorf(y);
        int xi = (int)fx, yi = (int)fy;
        fx = x - fx; fy = y - fy;
        return lerp(lerp(at(xi, yi), at(xi + 1, yi), fx), lerp(at(xi, yi + 1), at(xi + 1, yi + 1), fx), fy);
    }
};

struct Normalise {
    const vec4* in;
    vec4* out;
    int w;
    HD void operator()(int x, int y) const {
        vec4 a = in[(size_t)y * w + x];
        out[(size_t)y * w + x] = vec4(a.xyz() * (1.f / maxf(a.w, 1e-6f)), 1.f);
    }
};

/// Non-local means driven by the measured variance of every pixel (after Rousselle et al. 2012):
/// two patches are averaged only when their difference can be explained by sampling noise.
struct SmoothVariance {
    const float* in;
    float* out;
    int w, h;
    HD void operator()(int x, int y) const {
        float s = 0.f;
        // A few samples can miss a rare light altogether and claim to be certain; ask the neighbours.
        for (int j = -3; j <= 3; j++)
            for (int i = -3; i <= 3; i++)
                s += in[(size_t)maxi(0, mini(h - 1, y + j)) * w + maxi(0, mini(w - 1, x + i))];
        out[(size_t)y * w + x] = maxf(s / 49.f, 0.5f * in[(size_t)y * w + x]);
    }
};
struct Denoise {
    Img src;
    const float* var;
    vec4* out;
    int w, h;
    float exposure, k;
    HD vec3 tone(int x, int y) const {
        vec3 c = src.at(x, y) * exposure;
        return vec3(displayish(c.x), displayish(c.y), displayish(c.z));
    }
    HD float v(int x, int y) const { return var[(size_t)maxi(0, mini(h - 1, y)) * w + maxi(0, mini(w - 1, x))]; }
    HD void operator()(int x, int y) const {
        vec3 c0 = src.at(x, y);
        if (v(x, y) < 4e-6f) { out[(size_t)y * w + x] = vec4(c0, 1.f); return; }
        vec3 p0[9];
        float v0[9];
        for (int i = 0; i < 9; i++) { p0[i] = tone(x + i % 3 - 1, y + i / 3 - 1); v0[i] = v(x + i % 3 - 1, y + i / 3 - 1); }
        vec3 sum(0.f);
        float ws = 0.f;
        constexpr int R = 4;
        for (int j = -R; j <= R; j++)
            for (int i = -R; i <= R; i++) {
                float d2 = 0.f;
                for (int q = 0; q < 9; q++) {
                    int xx = x + i + q % 3 - 1, yy = y + j + q / 3 - 1;
                    vec3 d = tone(xx, yy) - p0[q];
                    float vq = v(xx, yy);
                    d2 += (dot(d, d) / 3.f - (v0[q] + minf(v0[q], vq))) / (1e-6f + k * k * (v0[q] + vq));
                }
                float wt = expf(-maxf(d2 / 9.f, 0.f) * 2.f);
                sum += src.at(x + i, y + j) * wt;
                ws += wt;
            }
        out[(size_t)y * w + x] = vec4(sum * (1.f / ws), 1.f);
    }
};

struct Down {   // 13-tap filter (Jimenez 2014), free of pulsating artefacts
    Img src;
    vec4* out;
    int w, h;
    bool karis;
    HD vec3 box(vec3 a, vec3 b, vec3 c, vec3 d) const {
        if (!karis) return (a + b + c + d) * 0.25f;
        float wa = 1.f / (1.f + 0.05f * maxc(a)), wb = 1.f / (1.f + 0.05f * maxc(b));
        float wc = 1.f / (1.f + 0.05f * maxc(c)), wd = 1.f / (1.f + 0.05f * maxc(d));
        return (a * wa + b * wb + c * wc + d * wd) * (1.f / (wa + wb + wc + wd));
    }
    HD void operator()(int x, int y) const {
        float u = (x + 0.5f) / w, v = (y + 0.5f) / h, dx = 1.f / src.w, dy = 1.f / src.h;
        vec3 t[13];
        const float ox[13] = {-2, 0, 2, -1, 1, -2, 0, 2, -1, 1, -2, 0, 2};
        const float oy[13] = {-2, -2, -2, -1, -1, 0, 0, 0, 1, 1, 2, 2, 2};
        for (int i = 0; i < 13; i++) t[i] = src.bilinear(u + ox[i] * dx, v + oy[i] * dy);
        vec3 c = box(t[3], t[4], t[8], t[9]) * 0.5f;
        c += (box(t[0], t[1], t[5], t[6]) + box(t[1], t[2], t[6], t[7]) + box(t[5], t[6], t[10], t[11]) +
              box(t[6], t[7], t[11], t[12])) * 0.125f;
        out[(size_t)y * w + x] = vec4(c, 1.f);
    }
};

struct Up {
    Img lower, same;
    vec4* out;
    int w, h;
    float spread;
    HD void operator()(int x, int y) const {
        float u = (x + 0.5f) / w, v = (y + 0.5f) / h, dx = 1.f / lower.w, dy = 1.f / lower.h;
        vec3 s(0.f);
        for (int j = -1; j <= 1; j++)
            for (int i = -1; i <= 1; i++)
                s += lower.bilinear(u + i * dx, v + j * dy) * ((2 - (i < 0 ? -i : i)) * (2 - (j < 0 ? -j : j)) / 16.f);
        out[(size_t)y * w + x] = vec4(same.at(x, y) * (1.f - spread) + s * spread, 1.f);
    }
};

/// AgX display transform (Troy Sobotka); polynomial contrast after B. Wrensch.
HD vec3 agx(vec3 v, float contrast, float saturation) {
    vec3 c(0.842479062253094f * v.x + 0.0784335999999992f * v.y + 0.0792237451477643f * v.z,
           0.0423282422610123f * v.x + 0.878468636469772f * v.y + 0.0791661274605434f * v.z,
           0.0423756549057051f * v.x + 0.0784336f * v.y + 0.879142973793104f * v.z);
    for (int i = 0; i < 3; i++) {
        float e = clampf((log2f(maxf(c[i], 1e-10f)) + 12.47393f) / (4.026069f + 12.47393f), 0.f, 1.f);
        float e2 = e * e, e4 = e2 * e2;
        c[i] = 15.5f * e4 * e2 - 40.14f * e4 * e + 31.96f * e4 - 6.868f * e2 * e + 0.4298f * e2 + 0.1191f * e - 0.00232f;
    }
    c = vpow(vmax(c, vec3(0.f)), contrast);
    float l = lum(c);
    c = vec3(l) + (c - vec3(l)) * saturation;
    vec3 o(1.19687900512017f * c.x - 0.0980208811401368f * c.y - 0.0990297440797205f * c.z,
           -0.0528968517574562f * c.x + 1.15190312990417f * c.y - 0.0989611768448433f * c.z,
           -0.0529716355144438f * c.x - 0.0980434501171241f * c.y + 1.15107367264116f * c.z);
    return vmin(vmax(o, vec3(0.f)), vec3(1.f));
}

struct Develop {
    Img sharp, glow;
    Grade g;
    uint seed;
    int w, h;
    HD vec3 pixel(int x, int y) const {
        float u = (x + 0.5f) / w, v = (y + 0.5f) / h;
        float cx = u - 0.5f, cy = (v - 0.5f) * h / w;
        float r2 = cx * cx + cy * cy;
        vec3 c = sharp.at(x, y);
        if (g.aberration > 0.f) {
            float k = g.aberration * r2 * 4.f;
            c.x = sharp.bilinear(u + (u - 0.5f) * k, v + (v - 0.5f) * k).x;
            c.z = sharp.bilinear(u - (u - 0.5f) * k, v - (v - 0.5f) * k).z;
        }
        vec3 b = glow.bilinear(u, v);
        c = c * (1.f - g.bloom) + b * g.bloom + b * vec3(1.f, 0.32f, 0.08f) * g.halation;
        float vig = 1.f - g.vignette * smooth(0.05f, 0.36f, r2);
        c = c * g.tint * (g.exposure * vig * (1.f - g.black));
        if (g.white > 0.f) c = lerp(c, vec3(11.f, 11.2f, 11.6f), g.white * g.white);
        c = agx(c, g.contrast, g.saturation);
        // Film grain, strongest in the mid tones, then triangular dither against banding.
        uint hs = hash3u(x, y, (int)seed);
        float n1 = u01(hs) + u01(hashu(hs + 1u)) - 1.f;
        float n2 = u01(hashu(hs + 2u)) + u01(hashu(hs + 3u)) - 1.f;
        float l = lum(c);
        float amp = g.grain * (0.25f + 1.6f * sqrt0(l) * (1.f - 0.75f * l)) * (1.f - g.black);
        c += vec3(n1 * amp) + vec3(n2 / 255.f);
        return vmin(vmax(c, vec3(0.f)), vec3(1.f));
    }
};

struct ToRgb {
    Develop d;
    std::uint8_t* out;
    HD void operator()(int x, int y) const {
        vec3 c = d.pixel(x, y);
        std::uint8_t* o = out + ((size_t)y * d.w + x) * 3;
        for (int i = 0; i < 3; i++) o[i] = (std::uint8_t)(c[i] * 255.f + 0.5f);
    }
};

struct ToNv12 {
    Develop d;
    std::uint8_t* out;
    HD void operator()(int bx, int by) const {
        float cb = 0.f, cr = 0.f;
        for (int j = 0; j < 2; j++)
            for (int i = 0; i < 2; i++) {
                int x = bx * 2 + i, y = by * 2 + j;
                vec3 c = d.pixel(x, y);
                float Y = lum(c);
                out[(size_t)y * d.w + x] = (std::uint8_t)(16.f + 219.f * Y + 0.5f);
                cb += (c.z - Y) / 1.8556f;
                cr += (c.x - Y) / 1.5748f;
            }
        std::uint8_t* uv = out + (size_t)d.w * d.h + (size_t)by * d.w + bx * 2;
        uv[0] = (std::uint8_t)clampf(128.f + 224.f * cb * 0.25f + 0.5f, 16.f, 240.f);
        uv[1] = (std::uint8_t)clampf(128.f + 224.f * cr * 0.25f + 0.5f, 16.f, 240.f);
    }
};

}  // namespace

void Lab::resize(int w, int h) {
    if (w == w_ && h == h_) return;
    w_ = w; h_ = h;
    for (int i = 0; i < LEVELS; i++) {
        lw_[i] = maxi(1, w >> i);
        lh_[i] = maxi(1, h >> i);
        down_[i].resize((size_t)lw_[i] * lh_[i]);
        up_[i].resize((size_t)lw_[i] * lh_[i]);
    }
    clean_.resize((size_t)w * h);
    var_.resize((size_t)w * h);
    out_.resize((size_t)w * h * 3);
}

void Lab::develop(const vec4* accum, const float* variance, const Grade& g, uint seed, bool nv12, std::uint8_t* hostOut) {
    if (g.denoise > 0.f) {
        parallelFor(w_, h_, Normalise{accum, clean_.p, w_});
        parallelFor(w_, h_, SmoothVariance{variance, var_.p, w_, h_});
        parallelFor(w_, h_, Denoise{{clean_.p, w_, h_}, var_.p, down_[0].p, w_, h_, g.exposure, g.denoise}, 512);
    } else {
        parallelFor(w_, h_, Normalise{accum, down_[0].p, w_});
    }
    for (int i = 1; i < LEVELS; i++)
        parallelFor(lw_[i], lh_[i], Down{{down_[i - 1].p, lw_[i - 1], lh_[i - 1]}, down_[i].p, lw_[i], lh_[i], i == 1});
    const vec4* low = down_[LEVELS - 1].p;
    for (int i = LEVELS - 2; i >= 1; i--) {
        float spread = 0.62f;
        parallelFor(lw_[i], lh_[i], Up{{low, lw_[i + 1], lh_[i + 1]}, {down_[i].p, lw_[i], lh_[i]}, up_[i].p, lw_[i], lh_[i], spread});
        low = up_[i].p;
    }
    Develop d{{down_[0].p, w_, h_}, {up_[1].p, lw_[1], lh_[1]}, g, seed, w_, h_};
    size_t bytes = (size_t)w_ * h_ * 3;
    if (nv12) {
        parallelFor(w_ / 2, h_ / 2, ToNv12{d, out_.p});
        bytes = (size_t)w_ * h_ * 3 / 2;
    } else {
        parallelFor(w_, h_, ToRgb{d, out_.p});
    }
    devDownload(hostOut, out_.p, bytes);
}

}  // namespace vy
