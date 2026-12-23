// Air and clouds of the shore world. The whole dome is integrated once per frame into a
// panorama (single scattering + ray-marched clouds) which every ray then looks up.
#pragma once
#include "acts/act.hpp"

namespace vy {

struct SkyParams {
    vec3 sun;             // direction towards the sun
    float cover;          // cloud coverage 0..1
    float time;
    float cirrus;
    float night;          // how much of the starry sky shines through
};

struct Panorama {
    vec4* px = nullptr;
    int w = 0, h = 0;
};

constexpr float R_GROUND = 6360.f, R_TOP = 6460.f;      // km
HD vec3 betaR() { return vec3(5.8e-3f, 13.5e-3f, 33.1e-3f); }
constexpr float BETA_M = 5.0e-3f;
HD vec3 betaO() { return vec3(0.65e-3f, 1.88e-3f, 0.085e-3f); }

HD float raySphere(vec3 o, vec3 d, float r) {   // far intersection, origin inside
    float b = dot(o, d), c = dot(o, o) - r * r;
    return -b + sqrt0(b * b - c);
}
HD vec3 opticalDepth(vec3 p, vec3 l, int n) {
    float b = dot(p, l), c = dot(p, p) - sq(R_GROUND - 0.5f);
    if (b < 0.f && b * b - c > 0.f) return vec3(1e3f);
    float T = raySphere(p, l, R_TOP), ds = T / n;
    float dr = 0.f, dm = 0.f, dz = 0.f;
    for (int i = 0; i < n; i++) {
        float h = maxf(length(p + l * ((i + 0.5f) * ds)) - R_GROUND, 0.f);
        dr += expf(-h / 8.f) * ds;
        dm += expf(-h / 1.2f) * ds;
        dz += maxf(0.f, 1.f - fabsf(h - 25.f) / 15.f) * ds;
    }
    return betaR() * dr + vec3(BETA_M * 1.1f * dm) + betaO() * dz;
}
HD vec3 sunColour(vec3 sun) { return vexp(-opticalDepth(vec3(0, 0, R_GROUND + 0.02f), sun, 24)); }

constexpr float SUN_E = 22.f;

HD vec3 airlight(vec3 d, vec3 sun) {
    vec3 o(0, 0, R_GROUND + 0.02f);
    float T = raySphere(o, d, R_TOP);
    constexpr int N = 28;
    vec3 sumR(0.f), sumM(0.f), od(0.f);
    float prev = 0.f;
    for (int i = 0; i < N; i++) {
        float u = (i + 1.f) / N, t = T * u * u;
        float ds = t - prev, tm = 0.5f * (t + prev);
        prev = t;
        vec3 p = o + d * tm;
        float h = maxf(length(p) - R_GROUND, 0.f);
        float hr = expf(-h / 8.f) * ds, hm = expf(-h / 1.2f) * ds, hz = maxf(0.f, 1.f - fabsf(h - 25.f) / 15.f) * ds;
        vec3 seg = betaR() * hr + vec3(BETA_M * 1.1f * hm) + betaO() * hz;
        vec3 tr = vexp(-(od + seg * 0.5f + opticalDepth(p, sun, 8)));
        od += seg;
        sumR += tr * hr;
        sumM += tr * hm;
    }
    float c = dot(d, sun);
    float pr = 3.f / (16.f * PI) * (1.f + c * c);
    float pm = 0.75f * phaseHG(c, 0.76f) + 0.25f * phaseHG(c, 0.93f);
    // The last term stands in for multiple scattering, which keeps twilight from going grey.
    vec3 ms = (vexp(-od * 0.5f) * -1.f + vec3(1.f)) * vec3(0.0032f, 0.0052f, 0.0095f) * smooth(-0.20f, 0.22f, sun.z);
    return (betaR() * sumR * pr + sumM * (BETA_M * pm)) * SUN_E + ms * 2.2f;
}

// ------------------------------------------------------------------ clouds
HD float cloudDensity(vec3 p, const SkyParams& s, int oct) {
    // p in km, z is altitude
    float hz = (p.z - 1.3f) / 2.3f;
    if (hz < 0.f || hz > 1.f) return 0.f;
    vec3 q = p * 0.34f + vec3(s.time * 0.0035f, s.time * 0.0012f, 0.f);
    float base = fbm3(q * vec3(1.f, 1.f, 1.35f) + vec3(3.7f, 1.2f, 0.f), 3) * 0.95f;
    float big = noise3(vec3(p.x * 0.055f + 7.3f, p.y * 0.055f, 1.5f)) * 0.75f;
    float shape = smooth(0.f, 0.10f, hz) * (1.f - smooth(0.30f, 1.f, hz) * 0.95f);
    float d = base + big + (s.cover - 0.72f) + 0.30f * shape - 0.42f * hz;
    if (d <= 0.f) return 0.f;
    // billows: inverted ridges carve cauliflower edges
    float er = 0.f, a = 0.42f;
    vec3 e = q * 4.6f + vec3(0.f, 0.f, -s.time * 0.006f);
    for (int i = 0; i < oct; i++) {
        er += a * fabsf(noise3(e));
        e = e * 2.13f + vec3(4.1f, -2.7f, 1.9f);
        a *= 0.55f;
    }
    d = d * shape - er * (0.75f - 0.35f * hz) * (1.f - sat(d * 1.2f));
    return maxf(d, 0.f) * 5.5f;
}

/// Premultiplied cloud light in rgb, transmittance in w.
HD vec4 clouds(vec3 d, const SkyParams& s, vec3 sunC, vec3 zenith, vec3 horizon, float jitter) {
    if (d.z < 0.012f) return vec4(0, 0, 0, 1);
    // intersect the shell with a gentle planetary curvature
    vec3 o(0, 0, R_GROUND);
    float t0 = raySphere(o, d, R_GROUND + 1.3f), t1 = raySphere(o, d, R_GROUND + 3.6f);
    if (t0 > 130.f) return vec4(0, 0, 0, 1);
    t1 = minf(t1, t0 + 26.f);
    constexpr int N = 72;
    float ds = (t1 - t0) / N;
    float T = 1.f;
    vec3 L(0.f);
    float c = dot(d, s.sun);
    float ph = 0.55f * phaseHG(c, 0.80f) + 0.30f * phaseHG(c, -0.15f) + 0.15f * phaseHG(c, 0.30f);
    float tMean = 0.f, wMean = 0.f;
    for (int i = 0; i < N; i++) {
        float t = t0 + (i + jitter) * ds;
        vec3 p = o + d * t;
        float alt = length(p) - R_GROUND;
        vec3 q(p.x, p.y, alt);
        float den = cloudDensity(q, s, 5);
        if (den <= 0.001f) continue;
        float od = 0.f, ls = 0.10f;
        vec3 lp = q;
        for (int k = 0; k < 6; k++) {
            lp += s.sun * ls;
            od += cloudDensity(lp, s, 2) * ls;
            ls *= 1.75f;
        }
        // Beer law with a multiple-scattering tail
        float beer = expf(-od * 1.9f) + 0.28f * expf(-od * 0.42f) + 0.07f * expf(-od * 0.1f);
        float powder = 1.f - 0.65f * expf(-den * 1.6f);
        float hz = (alt - 1.3f) / 2.3f;
        vec3 amb = lerp(horizon * 0.60f, zenith * 1.5f, sat(hz * 1.1f + 0.1f)) * (0.45f + 0.55f * hz);
        vec3 S = sunC * (SUN_E * ph * beer * powder * 1.45f) + amb * 0.85f;
        float dt = expf(-den * ds * 2.1f);
        L += S * (T * (1.f - dt));
        wMean += T * (1.f - dt);
        tMean += T * (1.f - dt) * t;
        T *= dt;
        if (T < 0.01f) { T = 0.f; break; }
    }
    if (wMean > 0.f) {
        // aerial perspective: far clouds sink into the haze
        float f = expf(-(tMean / wMean) * 0.013f);
        L = L * f;
        T = lerpf(1.f, T, f);
    }
    return vec4(L, T);
}

HD vec3 panoDir(float u, float v) {
    float az = (u - 0.5f) * TAU, e = v * v * (PI * 0.5f);
    return vec3(cosf(e) * cosf(az), cosf(e) * sinf(az), sinf(e));
}
HD vec3 samplePano(const Panorama& p, vec3 d) {
    float e = asinf(clampf(d.z, 0.f, 1.f)), az = atan2f(d.y, d.x);
    float x = (az / TAU + 0.5f) * p.w - 0.5f, y = sqrtf(e / (PI * 0.5f)) * p.h - 0.5f;
    y = clampf(y, 0.f, p.h - 1.001f);
    float fx = floorf(x);
    int xi = (int)fx, yi = (int)y;
    fx = x - fx;
    float fy = y - yi;
    int x0 = ((xi % p.w) + p.w) % p.w, x1 = (x0 + 1) % p.w;
    const vec4 *a = p.px + (size_t)yi * p.w, *b = a + p.w;
    return lerp(lerp(a[x0], a[x1], fx), lerp(b[x0], b[x1], fx), fy).xyz();
}

}  // namespace vy
