// The last image: the accretion disk is made of worlds. Each one is a sphere of glass with a
// whole sky and sea inside, orbiting the black hole on its own Keplerian ring.
#pragma once
#include "scene/disk.hpp"

namespace vy {

constexpr float ORB_R0 = 5.2f, ORB_STEP = 1.15f;
constexpr int ORB_RINGS = 16;

HD float orbOmega(int ring) {
    float r = ORB_R0 + ORB_STEP * ring;
    return 0.55f / (r * sqrtf(r) + KERR_A);
}

struct Orb { vec3 c; float r; uint id; };

HD Orb orbCell(int ring, int j, float time, float size) {
    float rr = ORB_R0 + ORB_STEP * ring;
    int n = (int)(TAU * rr / ORB_STEP);
    j = ((j % n) + n) % n;
    uint h = hash3u(ring, j, 4711);
    float a = (j + 0.5f) * TAU / n + orbOmega(ring) * time;
    float jr = (u01(hashu(h + 1u)) - 0.5f) * 0.34f, jz = (u01(hashu(h + 2u)) - 0.5f) * 0.9f;
    float s = 0.17f + 0.19f * sq(u01(hashu(h + 3u)));
    // the world we come from is a large one, exactly on its ring
    if (ring == 10 && j == 0) { jr = 0.f; jz = 0.f; s = 0.40f; }
    return {vec3((rr + jr) * cosf(a), (rr + jr) * sinf(a), jz), s * size, h};
}
HD int orbIndex(int ring, vec3 p, float time) {
    float rr = ORB_R0 + ORB_STEP * ring;
    int n = (int)(TAU * rr / ORB_STEP);
    float a = atan2f(p.y, p.x) - orbOmega(ring) * time;
    return (int)floorf(modf1(a, TAU) / TAU * n);
}

HD bool isHome(const Orb& o) { return o.id == hash3u(10, 0, 4711); }

/// What can be seen inside one of the worlds, in direction d (its own up is z).
HD vec3 orbWorld(vec3 d, uint id, float time) {
    float h1 = u01(hashu(id + 11u)), h2 = u01(hashu(id + 12u)), h3 = u01(hashu(id + 13u));
    int kind = (int)(h1 * 7.f);
    if (kind == 6) {          // a world of pure light: threads around a young star
        float a = atan2f(d.y, d.x), tw = ridged3(vec3(cosf(a) * 1.6f, sinf(a) * 1.6f, d.z * 3.f + h2 * 30.f + time * 0.02f), 5, 0.6f);
        vec3 hue = palette(h3, vec3(0.6f, 0.45f, 0.45f), vec3(0.4f, 0.35f, 0.4f), vec3(1.f, 1.f, 1.f), vec3(0.f, 0.15f, 0.4f));
        return hue * (0.05f + 5.f * powf(tw, 9.f)) + vec3(1.f, 0.85f, 0.65f) * (3.0f * powf(sat(0.5f + 0.5f * d.x), 14.f));
    }
    vec3 sun = normalize(vec3(cosf(TAU * h2), sinf(TAU * h2), 0.05f + 0.35f * h3 * h3));
    const vec3 zen[6] = {vec3(0.035f, 0.10f, 0.30f), vec3(0.01f, 0.06f, 0.14f), vec3(0.13f, 0.035f, 0.09f), vec3(0.008f, 0.010f, 0.045f), vec3(0.04f, 0.17f, 0.24f), vec3(0.10f, 0.06f, 0.20f)};
    const vec3 hor[6] = {vec3(1.25f, 0.62f, 0.24f), vec3(0.22f, 0.60f, 0.75f), vec3(1.3f, 0.34f, 0.13f), vec3(0.14f, 0.09f, 0.38f), vec3(0.95f, 0.80f, 0.45f), vec3(0.95f, 0.36f, 0.50f)};
    const vec3 sea[6] = {vec3(0.004f, 0.035f, 0.05f), vec3(0.06f, 0.10f, 0.14f), vec3(0.14f, 0.04f, 0.018f), vec3(0.003f, 0.006f, 0.02f), vec3(0.02f, 0.06f, 0.02f), vec3(0.02f, 0.02f, 0.05f)};
    bool water = d.z < 0.f, solid = kind == 2 || kind == 4;
    vec3 v = d, rel = vec3(d.x, d.y, 0.f) * (1.f / maxf(fabsf(d.z), 0.04f));
    if (water) v = normalize(vec3(d.x, d.y, -d.z + 0.10f * fabsf(noise3(vec3(rel.x * 5.f, rel.y * 5.f, time * 0.5f)))));
    float mu = dot(v, sun), e = powf(1.f - sat(v.z), 5.5f);
    vec3 c = lerp(zen[kind], hor[kind] * (0.35f + 0.65f * powf(0.5f + 0.5f * mu, 2.f)), e);
    vec3 cp(v.x / (v.z + 0.16f), v.y / (v.z + 0.16f), h2 * 40.f);
    float n0 = fbm3(cp * 1.7f, 6, 0.55f), n1 = fbm3((cp + sun * 0.18f) * 1.7f, 4, 0.55f);
    float cl = smooth(-0.02f, 0.34f, n0);
    float lit = sat(0.45f + 2.2f * (n0 - n1));
    c = lerp(c, hor[kind] * (0.10f + 1.5f * lit * (0.35f + 0.65f * sat(mu))) + zen[kind] * 0.8f, cl * 0.8f);
    c += hor[kind] * (0.7f * powf(sat(mu), 14.f) + 60.f * powf(sat(mu), 1800.f));
    if (kind == 3) {     // a night world with aurora
        float au = ridged3(vec3(v.x * 2.f, v.y * 2.f, h2 * 9.f + time * 0.05f), 4);
        c += lerp(vec3(0.05f, 0.95f, 0.45f), vec3(0.45f, 0.15f, 0.9f), sat(v.z * 1.4f)) * (powf(au, 7.f) * sat(v.z * 3.f) * 2.6f);
    }
    if (water) {
        float F = 0.03f + 0.97f * powf(1.f - sat(-d.z), 5.f);
        float g = fbm3(vec3(rel.x * 1.3f, rel.y * 1.3f, h3 * 50.f), 6, 0.55f), g2 = fbm3(vec3(rel.x * 1.3f + sun.x * 0.1f, rel.y * 1.3f + sun.y * 0.1f, h3 * 50.f), 5, 0.55f);
        vec3 land = sea[kind] * (0.5f + 1.2f * sat(0.5f + g)) + (solid ? hor[kind] * (0.45f * sat(2.5f * (g - g2))) : vec3(0.f));
        c = lerp(land, c, solid ? F * 0.35f : F);
    }
    return c;
}

/// Refraction into the glass; also returns how much of the light gets through.
HD vec3 orbEnter(vec3 d, vec3 n, float& T) {
    vec3 in;
    float ci = sat(-dot(n, d));
    if (!refract(d, n, 1.f / 1.45f, in)) in = d;
    T = (1.f - fresnelDielectric(ci, 1.f / 1.45f)) * smooth(0.f, 0.55f, ci);
    // A crystal ball shows everything upside down; these are windows, so turn the image back.
    return normalize(d * (2.f * dot(in, d)) - in);
}

/// Light leaving the sphere towards the viewer: the world inside, and the disk mirrored in the glass.
HD vec3 orbLight(vec3 p, vec3 d, const Orb& o, float time, vec3 inside, bool haveInside) {
    vec3 n = (p - o.c) * (1.f / o.r);
    float ci = sat(-dot(n, d)), T;
    vec3 in = orbEnter(d, n, T);
    if (!haveInside) {
        float a = TAU * u01(hashu(o.id + 21u));
        in = rotAxis(in, normalize(vec3(cosf(a), sinf(a), 0.4f)), 0.5f * (u01(hashu(o.id + 22u)) - 0.5f));
        inside = orbWorld(in, o.id, time);
    }
    vec3 r = reflect(d, n), toHole = normalize(-o.c);
    float F = fresnelDielectric(ci, 1.f / 1.45f), k = sat(dot(r, toHole));
    // reflection of the blazing inner disk: a thin horizontal streak
    float streak = expf(-sq((r.z - toHole.z) / 0.055f)) * powf(k, 6.f);
    vec3 env = vec3(0.010f, 0.014f, 0.026f) + vec3(1.f, 0.60f, 0.27f) * (16.f * streak + 0.35f * powf(k, 5.f));
    float edge = powf(1.f - ci, 5.f);
    float side = 0.15f + 0.85f * sat(0.4f + dot(n, toHole));
    return inside * T + env * F + vec3(0.75f, 0.55f, 0.42f) * (edge * side * 0.8f);
}

}  // namespace vy