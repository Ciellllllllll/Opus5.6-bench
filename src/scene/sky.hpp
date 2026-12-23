// The sky of our own universe: a procedural Milky Way (baked once into a cube map)
// and analytically evaluated stars that stay pin sharp under gravitational lensing.
#pragma once
#include "acts/act.hpp"

namespace vy {

HD void cubeFace(vec3 d, int& face, float& u, float& v) {
    vec3 a = vabs(d);
    if (a.x >= a.y && a.x >= a.z) { face = d.x > 0 ? 0 : 1; u = d.y / a.x; v = d.z / a.x; }
    else if (a.y >= a.z)          { face = d.y > 0 ? 2 : 3; u = d.x / a.y; v = d.z / a.y; }
    else                          { face = d.z > 0 ? 4 : 5; u = d.x / a.z; v = d.y / a.z; }
}
HD vec3 cubeDir(int face, float u, float v) {
    float s = (face & 1) ? -1.f : 1.f;
    if (face < 2) return normalize(vec3(s, u, v));
    if (face < 4) return normalize(vec3(u, s, v));
    return normalize(vec3(u, v, s));
}
HD vec3 sampleCube(const CubeMap& m, vec3 d) {
    if (!m.px) return vec3(0.f);
    int f; float u, v;
    cubeFace(d, f, u, v);
    float x = clampf((u * 0.5f + 0.5f) * m.n - 0.5f, 0.f, m.n - 1.001f);
    float y = clampf((v * 0.5f + 0.5f) * m.n - 0.5f, 0.f, m.n - 1.001f);
    int xi = (int)x, yi = (int)y;
    float fx = x - xi, fy = y - yi;
    const vec4* p = m.px + (size_t)f * m.n * m.n + (size_t)yi * m.n + xi;
    vec4 c = lerp(lerp(p[0], p[1], fx), lerp(p[m.n], p[m.n + 1], fx), fy);
    return c.xyz();
}

// Orientation of the galactic plane relative to the black hole's spin axis (z).
HD vec3 galaxyPole() { return normalize(vec3(0.06f, -0.55f, 0.80f)); }

/// Diffuse galactic light. Expensive, therefore evaluated once per texel.
HD vec3 milkyWay(vec3 d) {
    vec3 N = galaxyPole(), X, Y;
    X = vec3(-0.42f, 0.80f, 0.55f);          // the galactic centre rises to the right of the black hole
    X = normalize(X - N * dot(X, N));
    Y = cross(N, X);
    float sb = dot(d, N);
    vec3 q = d * 2.2f;
    vec3 warp = noiseVec(q * 1.3f) * 0.35f;
    float b = sb + 0.05f * noise3(d * 1.7f + vec3(4.f));
    float l = atan2f(dot(d, Y), dot(d, X));             // galactic centre at l = 0
    float bulge = expf(-sq(l / 0.55f)) * expf(-sq(b / 0.24f));
    float arm = 0.55f + 0.45f * cosf(l);
    float w = 0.085f + 0.07f * expf(-sq(l / 0.9f));
    float band = expf(-fabsf(b) / w) * arm;
    float cloud = fbm3(q * 2.2f + warp * 2.f, 8, 0.55f);
    float fine = fbm3(q * 9.f + warp * 5.f, 7, 0.6f);
    float light = (band * 0.55f + bulge * 1.3f) * (0.75f + 0.9f * cloud + 0.35f * fine);
    light = maxf(light, 0.f);
    // Dust: dark filaments hugging the plane, reddening what shines through.
    vec3 dq = vec3(dot(d, X), dot(d, Y), sb * 2.6f);
    float du = ridged3(dq * 3.1f + warp * 1.6f, 8, 0.58f);
    float du2 = ridged3(dq * 8.f + warp * 3.f + vec3(8.f), 6, 0.6f);
    float lane = expf(-sq((b + 0.012f * noise3(d * 6.f)) / (0.055f + 0.05f * arm)));
    float tau = lane * maxf(0.f, (du * 0.72f + du2 * 0.28f - 0.52f)) * 11.f;
    tau += expf(-sq(b / 0.2f)) * maxf(0.f, du - 0.72f) * 5.f;
    vec3 ext = vexp(vec3(0.62f, 0.95f, 1.45f) * -tau);
    vec3 warm(1.0f, 0.78f, 0.55f), cool(0.62f, 0.76f, 1.0f);
    vec3 tint = lerp(cool, warm, sat(0.25f + 1.1f * bulge + 0.3f * cosf(l)));
    vec3 c = saturate3(tint * ext, 1.5f) * (light * (0.25f + light) * 0.21f);
    // Emission nebulae scattered along the plane.
    float h = smooth(0.24f, 0.62f, fbm3(d * 5.5f + vec3(9.1f, 2.2f, 7.f), 6, 0.55f)) * expf(-sq(b / 0.13f));
    c += vec3(1.f, 0.22f, 0.26f) * (h * 0.10f * (0.6f + du2)) * vexp(vec3(0.3f, 0.5f, 0.8f) * -tau);
    float o3 = smooth(0.3f, 0.7f, fbm3(d * 3.f + vec3(-3.f, 5.f, 1.f), 6, 0.55f)) * expf(-sq(b / 0.35f));
    c += vec3(0.16f, 0.42f, 0.55f) * (o3 * 0.022f);
    // faint, uneven airglow of unresolved galaxies
    c += vec3(0.0009f, 0.0012f, 0.0019f) * (1.f + 0.6f * cloud);
    return c;
}

/// One layer of point stars on a cube-face grid. sigma: angular radius of the point image.
HD vec3 starLayer(vec3 d, int cells, float prob, float fluxMin, float fluxMax, float sigma, uint seed) {
    int f; float u, v;
    cubeFace(d, f, u, v);
    float gx = (u * 0.5f + 0.5f) * cells, gy = (v * 0.5f + 0.5f) * cells;
    int ix = (int)floorf(gx), iy = (int)floorf(gy);
    uint h = hash3u(ix, iy, f * 7919 + (int)seed);
    if (u01(h) > prob) return vec3(0.f);
    float r1 = u01(hashu(h + 1u)), r2 = u01(hashu(h + 2u)), r3 = u01(hashu(h + 3u)), r4 = u01(hashu(h + 4u));
    float cell = 2.f / cells;
    float m = minf(0.45f, 3.f * sigma / cell);
    float su = ((ix + lerpf(m, 1.f - m, r1)) / cells) * 2.f - 1.f;
    float sv = ((iy + lerpf(m, 1.f - m, r2)) / cells) * 2.f - 1.f;
    vec3 sd = cubeDir(f, su, sv);
    vec3 dd = d - sd;
    float a2 = dot(dd, dd);
    float e = a2 / (2.f * sigma * sigma);
    if (e > 12.f) return vec3(0.f);
    float flux = minf(fluxMin * powf(maxf(r3, 1e-5f), -0.75f), fluxMax);
    float T = r4 < 0.35f ? lerpf(3200.f, 5200.f, r4 / 0.35f) : (r4 < 0.8f ? lerpf(5200.f, 9000.f, (r4 - 0.35f) / 0.45f)
                                                                        : lerpf(9000.f, 24000.f, (r4 - 0.8f) / 0.2f));
    return saturate3(blackbodyChroma(T), 1.25f) * (flux * expf(-e));
}

HD vec3 galaxySky(const CubeMap& m, vec3 d, float sigma) {
    vec3 mw = sampleCube(m, d);
    float dens = sat(lum(mw) * 7.f);
    vec3 c = mw;
    c += starLayer(d, 22, 0.35f, 0.9f, 90.f, sigma * 1.2f, 11u);
    c += starLayer(d, 70, 0.22f + 0.3f * dens, 0.16f, 5.f, sigma, 23u);
    c += starLayer(d, 210, 0.10f + 0.6f * dens, 0.05f, 0.9f, sigma, 37u);
    c += starLayer(d, 460, 0.04f + 0.9f * dens, 0.022f, 0.30f, sigma * 0.85f, 51u);
    return c;
}

}  // namespace vy
