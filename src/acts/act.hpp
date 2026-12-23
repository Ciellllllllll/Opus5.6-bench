// What every act of the film has in common: the camera, the frame job, and pixel sampling.
#pragma once
#include "core/math.hpp"
#include "core/parallel.hpp"

namespace vy {

struct CubeMap {            // six n*n faces of linear radiance
    const vec4* px = nullptr;
    int n = 0;
};

struct Camera {
    vec3 pos, right, up, fwd;
    float tanHalf = 0.6f;   // tangent of half the horizontal field of view
    float focus = 10.f;
    float aperture = 0.f;
};

struct FrameJob {
    int w = 0, h = 0, spp = 1;
    uint seed = 0;
    float t = 0.f;          // film time in seconds, start of the shutter
    float shutter = 0.f;    // seconds
    float weight = 1.f;     // cross-dissolve weight
    float clampLum = 60.f;
    int maxSpp = 0;         // noisy pixels may take up to this many samples
    float tolerance = 0.012f;
    float exposure = 1.f;   // what the grade will do; steers the adaptive sampler
    vec4* accum = nullptr;
    float* variance = nullptr;   // squared standard error of each pixel, display-referred
    vec4* work = nullptr;        // scratch: light so far
    vec4* moments = nullptr;     // scratch: sum of colours and of their squares, first samples only
    CubeMap galaxy;         // sky of our universe
};

// Implemented by the act_*.cpp kernels.
void renderKerr(const FrameJob& job);
void renderHypersphere(const FrameJob& job);
void renderShore(const FrameJob& job);

template <class S>
HD S lerpState(const S& a, const S& b, float t) {
    S r = a;
    const float* pa = reinterpret_cast<const float*>(&a);
    const float* pb = reinterpret_cast<const float*>(&b);
    float* pr = reinterpret_cast<float*>(&r);
    for (int i = 0; i < (int)(sizeof(S) / sizeof(float)); i++) pr[i] = lerpf(pa[i], pb[i], t);
    return r;
}

/// Looks from `pos` along `fwd`, rolled by `roll` radians.
HD void aim(Camera& c, vec3 fwd, vec3 worldUp, float roll) {
    c.fwd = normalize(fwd);
    c.right = normalize(cross(c.fwd, worldUp));
    c.up = cross(c.right, c.fwd);
    if (roll != 0.f) {
        vec3 r = c.right * cosf(roll) + c.up * sinf(roll);
        c.up = c.up * cosf(roll) - c.right * sinf(roll);
        c.right = r;
    }
}

struct PixelSample {
    float sx, sy;       // screen position, x in [-1,1], y scaled by the aspect ratio
    float shutter;      // [0,1)
    float lx, ly;       // lens
};

/// The pixel filter is a Gaussian, applied by importance sampling.
HD PixelSample pixelSample(const FrameJob& j, int x, int y, Rng& rng) {
    PixelSample o;
    float u = rng.next(), v = rng.next();
    float r = 0.48f * sqrtf(-2.f * logf(maxf(1e-4f, u)));
    r = minf(r, 1.4f);
    float px = x + 0.5f + r * cosf(TAU * v), py = y + 0.5f + r * sinf(TAU * v);
    o.sx = (2.f * px - j.w) / j.w;
    o.sy = -(2.f * py - j.h) / j.w;
    o.shutter = rng.next();
    (void)rng.next();
    o.lx = rng.next();
    o.ly = rng.next();
    return o;
}

/// Rough stand-in for the display transform: noise is judged as the eye will see it.
HD float displayish(float x) {
    x = sqrt0(x);
    return x / (1.f + 0.6f * x);
}

/// Turns the variance of linear light into the variance the eye sees at that brightness.
HD float displayVariance(float linear, float mean) {
    float r = sqrtf(maxf(mean, 0.003f)), k = 1.f + 0.6f * r, slope = 0.5f / (r * k * k);
    return linear * slope * slope;
}

/// Generic pixel loop. K provides  State state(float t)  and  vec3 radiance(State, dir, pos, Rng&).
/// Pass 0 gives every pixel the same few samples; pass 1 adds more where the picture is still
/// uncertain, judged over a neighbourhood, because a pixel that missed a rare light cannot know it.
template <class K>
struct PixelKernel {
    FrameJob job;
    K k;
    typename K::State s0, s1;
    int pass = 0;

    /// Variance per sample, averaged over the three colours: inside the crystal every ray carries only one.
    HD static float spread(vec3 m1, float m2, int n) {
        vec3 mean = m1 * (1.f / n);
        return maxf(m2 / n - dot(mean, mean), 0.f) / 3.f;
    }
    HD int wanted(int x, int y) const {
        float v = 0.f, avg = 0.f;
        int n = 0;
        for (int j = -3; j <= 3; j++)
            for (int i = -3; i <= 3; i++) {
                int xx = x + i, yy = y + j;
                if (xx < 0 || yy < 0 || xx >= job.w || yy >= job.h) continue;
                vec4 m = job.moments[yy * job.w + xx];
                v += spread(m.xyz(), m.w, job.spp);
                avg += maxc(m.xyz()) / job.spp;
                n++;
            }
        return (int)minf(displayVariance(v / n, avg / n) / (job.tolerance * job.tolerance), (float)job.maxSpp);
    }
    HD void operator()(int x, int y) const {
        const uint pixelSeed = hash3u(x, y, (int)job.seed);
        const size_t at = (size_t)y * job.w + x;
        vec3 sum(0.f), m1(0.f);
        float m2 = 0.f;
        int s = 0, end = job.spp;
        if (pass == 1) {
            sum = job.work[at].xyz();
            s = job.spp;
            end = maxi(s, wanted(x, y));
            m1 = job.moments[at].xyz();   // moments[] stays untouched while neighbours read it
            m2 = job.moments[at].w;
        }
        for (; s < end; s++) {
            Rng rng(pixelSeed, (uint)s);
            PixelSample ps = pixelSample(job, x, y, rng);
            typename K::State st = lerpState(s0, s1, ps.shutter);
            const Camera& c = st.cam;
            vec3 d = c.fwd + c.right * (ps.sx * c.tanHalf) + c.up * (ps.sy * c.tanHalf);
            vec3 pos = c.pos;
            if (c.aperture > 0.f) {
                vec2 l = uniformDisk(ps.lx, ps.ly) * c.aperture;
                vec3 off = c.right * l.x + c.up * l.y;
                pos += off;
                d = d * c.focus - off;
            }
            vec3 col = k.radiance(st, pos, normalize(d), rng);
            if (!finite3(col)) col = vec3(0.f);
            float m = maxc(col);
            if (m > job.clampLum) col *= job.clampLum / m;
            sum += vmax(col, vec3(0.f));
            vec3 l = vmin(vmax(col, vec3(0.f)) * job.exposure, vec3(12.f));
            m1 += l;
            m2 += dot(l, l);
        }
        if (pass == 0) {
            job.work[at] = vec4(sum, 0.f);
            job.moments[at] = vec4(m1, m2);
            return;
        }
        job.accum[at] = job.accum[at] + vec4(sum * (job.weight / s), job.weight);
        job.variance[at] += job.weight * job.weight * displayVariance(spread(m1, m2, s) / s, maxc(m1) / s);
    }
};

template <class K>
void renderWith(const FrameJob& job, const K& k, int tile = 384) {
    PixelKernel<K> pk{job, k, k.state(job.t), k.state(job.t + job.shutter)};
    parallelFor(job.w, job.h, pk, tile);
    pk.pass = 1;
    parallelFor(job.w, job.h, pk, tile);
}
// ------------------------------------------------------------------ keyframes
struct Key { float t, v; };
/// Monotone-safe Catmull-Rom interpolation of (time,value) keys.
template <int N>
HD float track(const Key (&k)[N], float t) {
    if (t <= k[0].t) return k[0].v;
    if (t >= k[N - 1].t) return k[N - 1].v;
    int i = 0;
    while (i < N - 2 && t > k[i + 1].t) i++;
    float dt = k[i + 1].t - k[i].t, u = (t - k[i].t) / dt;
    float d = (k[i + 1].v - k[i].v) / dt;
    float d0 = i > 0 ? (k[i].v - k[i - 1].v) / (k[i].t - k[i - 1].t) : 0.f;
    float d1 = i < N - 2 ? (k[i + 2].v - k[i + 1].v) / (k[i + 2].t - k[i + 1].t) : 0.f;
    // Fritsch-Carlson style harmonic tangents: smooth, and never overshooting.
    float m0 = (i == 0 || d0 * d <= 0.f) ? 0.f : 2.f * d0 * d / (d0 + d);
    float m1 = (i == N - 2 || d1 * d <= 0.f) ? 0.f : 2.f * d1 * d / (d1 + d);
    float u2 = u * u, u3 = u2 * u;
    return (2 * u3 - 3 * u2 + 1) * k[i].v + (u3 - 2 * u2 + u) * dt * m0 + (-2 * u3 + 3 * u2) * k[i + 1].v +
           (u3 - u2) * dt * m1;
}

}  // namespace vy
