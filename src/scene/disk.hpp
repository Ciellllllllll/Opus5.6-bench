// The accretion disk: a thin, turbulent, self-absorbing volume of plasma in Keplerian shear.
#pragma once
#include "scene/kerr.hpp"

namespace vy {

constexpr float DISK_IN = 2.05f;
constexpr float DISK_OUT = 24.f;

HD float diskHeight(float r) { return 0.020f * r + 0.0011f * r * r + 0.012f; }

struct DiskSample {
    float density;   // extinction per unit length
    float heat;      // emissivity multiplier (hot filaments)
};

/// Turbulence seen in a frame that co-rotates with the gas at radius r.
/// lod: size of the ray footprint, used to drop octaves that could only alias.
HD float diskTurbulence(float lr, float phi, float zn, float seed, float lod, int oct) {
    float s = 0.f, a = 1.f, n = 0.f;
    float fu = 5.5f;
    int fv = 11;
    for (int i = 0; i < oct; i++) {
        float keep = sat(1.6f - lod * fu * 1.3f);
        n += a;
        if (keep <= 0.f) break;
        s += a * keep * noise3py(vec3(lr * fu + seed + 7.1f * i, phi * (fv / TAU),
                                      zn * (0.6f + 0.35f * i) + seed * 1.7f), fv);
        a *= 0.66f;
        fu *= 2.07f;
        fv = fv * 2 - (i & 1);
    }
    return s / n;
}

struct DiskFlow { float turb, wisps; };

/// Two copies of the flow, re-seeded alternately, so shear never winds up without bound.
HD DiskFlow diskFlow(float rr, float phi, float zn, float time, float lod, int oct) {
    DiskFlow o{0.f, 0.f};
    float lr = logf(rr);
    float om = 1.f / (rr * sqrtf(rr) + KERR_A);
    constexpr float period = 46.f;
    for (int k = 0; k < 2; k++) {
        float ph = time / period + 0.5f * k;
        float cyc = floorf(ph), fr = ph - cyc;
        float w = 1.f - fabsf(2.f * fr - 1.f);
        w = w * w * (3.f - 2.f * w);
        if (w < 0.002f) continue;
        float tau = (fr + 0.45f) * period;                    // already sheared at birth
        float seed = 13.7f * cyc + 57.f * k;
        float ang = modf1(phi - om * tau + 2.4f * lr, TAU);   // trailing spiral
        float gain = 1.f / sqrtf(w * w + (1.f - w) * (1.f - w));   // cross-fading loses contrast; give it back
        o.turb += w * gain * diskTurbulence(lr, ang, zn * 0.5f, seed, lod / rr, oct);
        o.wisps += w * gain * noise3py(vec3(lr * 2.1f + seed, ang * (2.f / TAU), 0.2f * zn + seed), 2);
    }
    o.turb *= 2.3f;
    o.wisps *= 1.7f;
    return o;
}

HD DiskSample diskAt(vec3 x, float time, float lod) {
    DiskSample o{0.f, 0.f};
    float rr = sqrtf(x.x * x.x + x.y * x.y);
    if (rr < DISK_IN * 0.72f || rr > DISK_OUT) return o;
    float H = diskHeight(rr);
    float zn = x.z / H;
    if (fabsf(zn) > 4.2f) return o;
    float phi = atan2f(x.y, x.x);
    float lr = logf(rr);
    DiskFlow F = diskFlow(rr, phi, zn, time, lod, 9);
    float turb = F.turb, wisps = F.wisps;

    // concentric density waves, some of them nearly empty gaps
    float ring = noise3(vec3(lr * 13.f, 3.3f, 0.f)) + 0.6f * noise3(vec3(lr * 37.f, 8.3f, 0.f));
    float gap = smooth(-0.62f, -0.12f, ring + 0.25f * wisps);
    float edgeIn = smooth(DISK_IN * 0.78f, DISK_IN * 1.12f, rr);
    float edgeOut = 1.f - smooth(DISK_OUT * 0.42f, DISK_OUT * 0.96f, rr + 5.f * wisps + 4.f * turb);
    float body = smooth(-0.75f, 0.75f, turb + 0.55f * wisps);

    // Each filament has its own height: the surface is torn, not a slab.
    float h = 0.45f + 1.75f * body * body;
    float vert = expf(-1.1f * sq(sq(zn / h)));
    float d = (0.05f + 1.1f * body * body) * (0.30f + 0.70f * gap) * vert * edgeIn * edgeOut;
    if (d < 0.0012f) return o;
    o.density = d * 2.4f / H;

    // Light arrives from the inner disk: compare with the gas a little further in.
    DiskFlow G = diskFlow(rr * 0.965f, phi, zn, time, maxf(lod, 0.012f * rr), 5);
    float shade = clampf(0.5f + 1.25f * (turb - G.turb), 0.f, 1.6f);
    float hot = smooth(-0.15f, 1.15f, turb + 0.25f * wisps);
    o.heat = 0.10f + 0.42f * shade * body + 3.4f * hot * hot * hot + 0.12f * gap;
    o.heat *= 0.55f + 0.45f * smooth(0.f, 1.6f, fabsf(zn));   // the mid-plane is dusty
    return o;
}

/// Rest-frame temperature profile, Kelvin.
HD float diskTemperature(float r) {
    float x = DISK_IN * 0.92f / r;
    float t = powf(x, 0.72f) * powf(maxf(1.f - 0.82f * sqrtf(minf(x, 1.f)), 0.02f), 0.25f) * 1.45f;
    return 6300.f * t;
}

}  // namespace vy
