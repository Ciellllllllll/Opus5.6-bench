// General relativity of a rotating black hole.
//
// Light rays are integrated in ingoing Kerr-Schild coordinates (G = c = M = 1),
//     g = eta + f k k,      f = 2 r^3 / (r^4 + a^2 z^2),
// which are regular on both horizons. The camera can therefore fall through the event
// horizon, through the inner horizon and - because r is allowed to become negative -
// through the ring singularity into the second sheet of the Kerr manifold.
#pragma once
#include "core/math.hpp"

namespace vy {

constexpr float KERR_A = 0.94f;
constexpr float KERR_RP = 1.3411745f;   // outer horizon  1 + sqrt(1 - a^2)
constexpr float KERR_ISCO = 2.024f;     // innermost stable circular orbit

struct KerrPoint {
    float r;          // signed oblate radius
    float c;          // cos(theta) = z / r
    float S;          // Sigma = r^2 + a^2 c^2
    float f;
    vec3 k;           // spatial part of the null congruence
    vec3 dr;          // gradient of r
};

HD KerrPoint kerrAt(vec3 x, float sgn) {
    constexpr float a = KERR_A, a2 = a * a;
    KerrPoint P;
    float rho2 = x.x * x.x + x.y * x.y;
    float b = rho2 + x.z * x.z - a2;
    float S = sqrtf(b * b + 4.f * a2 * x.z * x.z);
    // numerically stable root of r^4 - b r^2 - a^2 z^2 = 0
    float r2 = b > 0.f ? 0.5f * (b + S) : 2.f * a2 * x.z * x.z / maxf(S - b, 1e-12f);
    float r = sqrtf(maxf(r2, 1e-12f)) * sgn;
    float D = r2 + a2;
    float c;
    if (r2 > 0.05f) c = x.z / r;
    else c = (x.z * sgn < 0.f ? -1.f : 1.f) * sqrt0(1.f - rho2 / D);
    P.r = r;
    P.c = c;
    P.S = maxf(S, 1e-6f);
    P.f = 2.f * r / P.S;
    P.k = vec3((r * x.x + a * x.y) / D, (r * x.y - a * x.x) / D, c);
    P.dr = vec3(r * x.x, r * x.y, r * x.z + a2 * c) * (1.f / P.S);
    return P;
}

struct Ray4 {
    vec3 x, p;        // position, covariant spatial momentum
};

/// Hamilton's equations for H = g^{mn} p_m p_n / 2.
HD void kerrDeriv(const Ray4& y, float pt, float sgn, vec3& dx, vec3& dp) {
    constexpr float a = KERR_A, a2 = a * a;
    KerrPoint P = kerrAt(y.x, sgn);
    float r = P.r, D = r * r + a2;
    vec3 x = y.x, p = y.p;
    float K = -pt + dot(P.k, p);
    dx = p - P.k * (P.f * K);
    float rho2 = x.x * x.x + x.y * x.y;
    float b = rho2 + x.z * x.z - a2;
    vec3 dS = vec3(2.f * b * x.x, 2.f * b * x.y, (2.f * b + 4.f * a2) * x.z) * (1.f / P.S);
    vec3 df = P.dr * (2.f / P.S) - dS * (2.f * r / (P.S * P.S));
    vec3 dc;
    if (r * r > P.c * P.c) dc = (vec3(0, 0, 1) - P.dr * P.c) * (1.f / r);
    else dc = (vec3(-x.x, -x.y, 0.f) * (1.f / D) + P.dr * (rho2 * r / (D * D))) *
              (1.f / (fabsf(P.c) > 1e-4f ? P.c : (P.c < 0.f ? -1e-4f : 1e-4f)));
    float q = (x.x * p.x + x.y * p.y - 2.f * r * (P.k.x * p.x + P.k.y * p.y)) / D;
    vec3 G = P.dr * q + vec3((r * p.x - a * p.y) / D, (r * p.y + a * p.x) / D, 0.f) + dc * p.z;
    dp = df * (0.5f * K * K) + G * (P.f * K);
}

struct Vec4t { float t; vec3 s; };   // four-vector (time, space)

HD Vec4t lower(const KerrPoint& P, Vec4t v) {
    float k = v.t + dot(P.k, v.s);
    return {-v.t + P.f * k, v.s + P.k * (P.f * k)};
}
HD Vec4t raise(const KerrPoint& P, Vec4t w) {
    float k = -w.t + dot(P.k, w.s);
    return {-w.t + P.f * k, w.s - P.k * (P.f * k)};
}
HD float contract(Vec4t cov, Vec4t con) { return cov.t * con.t + dot(cov.s, con.s); }

/// Orthonormal frame of the falling camera. `fall` = 1 is free fall from rest at infinity.
struct Tetrad {
    Vec4t u, right, up, fwd;     // contravariant
};
HD Tetrad cameraTetrad(vec3 x, float sgn, float fall, vec3 right, vec3 up, vec3 fwd) {
    KerrPoint P = kerrAt(x, sgn);
    float r = P.r, D = r * r + KERR_A * KERR_A;
    float h;
    if (r >= 0.f) {
        float s2 = sqrtf(2.f * r);
        h = -fall * s2 / (s2 + sqrtf(D));
    } else {
        h = 2.f * r / (D - 2.f * r);           // locally non-rotating observer
    }
    Vec4t uc{-1.f, P.dr * h};
    Vec4t u = raise(P, uc);
    float n = 1.f / sqrtf(maxf(-contract(uc, u), 1e-4f));
    u.t *= n; u.s *= n; uc.t *= n; uc.s *= n;
    Vec4t e[3] = {{0.f, fwd}, {0.f, right}, {0.f, up}};
    Vec4t el[3];
    for (int i = 0; i < 3; i++) {
        float pu = contract(uc, e[i]);
        e[i].t += pu * u.t; e[i].s += u.s * pu;
        for (int j = 0; j < i; j++) {
            float pj = contract(el[j], e[i]);
            e[i].t -= pj * e[j].t; e[i].s = e[i].s - e[j].s * pj;
        }
        Vec4t l = lower(P, e[i]);
        float m = 1.f / sqrtf(maxf(contract(l, e[i]), 1e-6f));
        e[i].t *= m; e[i].s *= m;
        el[i] = lower(P, e[i]);
    }
    return {u, e[1], e[2], e[0]};
}

}  // namespace vy
