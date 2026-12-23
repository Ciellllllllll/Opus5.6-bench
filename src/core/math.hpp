// Small vector math shared by host and GPU. Everything here is plain C++.
#pragma once
#include <cmath>
#include <cstdint>

#if defined(__CUDACC__)
#define HD __host__ __device__ __forceinline__
#define HDN __host__ __device__ __noinline__
#else
#define HD inline
#define HDN inline
#endif

namespace vy {

using uint = std::uint32_t;

constexpr float PI = 3.14159265358979f;
constexpr float TAU = 6.28318530717959f;
constexpr float PHI = 1.61803398874989f;

HD float minf(float a, float b) { return a < b ? a : b; }
HD float maxf(float a, float b) { return a > b ? a : b; }
HD int mini(int a, int b) { return a < b ? a : b; }
HD int maxi(int a, int b) { return a > b ? a : b; }
HD float clampf(float x, float a, float b) { return minf(maxf(x, a), b); }
HD float sat(float x) { return clampf(x, 0.f, 1.f); }
HD float lerpf(float a, float b, float t) { return a + (b - a) * t; }
HD float sq(float x) { return x * x; }
HD float cube(float x) { return x * x * x; }
HD float fractf(float x) { return x - floorf(x); }
HD float smooth(float a, float b, float x) {
    float t = sat((x - a) / (b - a));
    return t * t * (3.f - 2.f * t);
}
HD float smoother(float a, float b, float x) {
    float t = sat((x - a) / (b - a));
    return t * t * t * (t * (t * 6.f - 15.f) + 10.f);
}
HD float signf(float x) { return x < 0.f ? -1.f : 1.f; }
HD float sqrt0(float x) { return sqrtf(maxf(x, 0.f)); }
HD float gauss(float x, float s) { return expf(-0.5f * sq(x / s)); }
HD float sminf(float a, float b, float k) {
    float h = maxf(k - fabsf(a - b), 0.f) / k;
    return minf(a, b) - h * h * k * 0.25f;
}
HD float modf1(float x, float m) { return x - m * floorf(x / m); }

// ------------------------------------------------------------------ vec2/3/4/5
struct vec2 {
    float x, y;
    HD vec2() : x(0), y(0) {}
    HD vec2(float a, float b) : x(a), y(b) {}
    HD explicit vec2(float a) : x(a), y(a) {}
};
HD vec2 operator+(vec2 a, vec2 b) { return {a.x + b.x, a.y + b.y}; }
HD vec2 operator-(vec2 a, vec2 b) { return {a.x - b.x, a.y - b.y}; }
HD vec2 operator*(vec2 a, float s) { return {a.x * s, a.y * s}; }
HD vec2 operator*(float s, vec2 a) { return {a.x * s, a.y * s}; }
HD float dot(vec2 a, vec2 b) { return a.x * b.x + a.y * b.y; }
HD float cross2(vec2 a, vec2 b) { return a.x * b.y - a.y * b.x; }
HD float length(vec2 a) { return sqrtf(dot(a, a)); }
HD vec2 normalize(vec2 a) { return a * (1.f / length(a)); }
HD vec2 rot(vec2 p, float a) {
    float c = cosf(a), s = sinf(a);
    return {c * p.x - s * p.y, s * p.x + c * p.y};
}

struct vec3 {
    float x, y, z;
    HD vec3() : x(0), y(0), z(0) {}
    HD vec3(float a, float b, float c) : x(a), y(b), z(c) {}
    HD explicit vec3(float a) : x(a), y(a), z(a) {}
    HD float operator[](int i) const { return (&x)[i]; }
    HD float& operator[](int i) { return (&x)[i]; }
};
HD vec3 operator+(vec3 a, vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
HD vec3 operator-(vec3 a, vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
HD vec3 operator-(vec3 a) { return {-a.x, -a.y, -a.z}; }
HD vec3 operator*(vec3 a, vec3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
HD vec3 operator*(vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
HD vec3 operator*(float s, vec3 a) { return {a.x * s, a.y * s, a.z * s}; }
HD vec3 operator/(vec3 a, float s) { return a * (1.f / s); }
HD vec3 operator/(vec3 a, vec3 b) { return {a.x / b.x, a.y / b.y, a.z / b.z}; }
HD vec3& operator+=(vec3& a, vec3 b) { a = a + b; return a; }
HD vec3& operator*=(vec3& a, vec3 b) { a = a * b; return a; }
HD vec3& operator*=(vec3& a, float b) { a = a * b; return a; }
HD float dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
HD vec3 cross(vec3 a, vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
HD float length(vec3 a) { return sqrtf(dot(a, a)); }
HD vec3 normalize(vec3 a) { return a * (1.f / sqrtf(maxf(dot(a, a), 1e-30f))); }
HD vec3 lerp(vec3 a, vec3 b, float t) { return a + (b - a) * t; }
HD vec3 reflect(vec3 d, vec3 n) { return d - n * (2.f * dot(d, n)); }
HD vec3 vexp(vec3 a) { return {expf(a.x), expf(a.y), expf(a.z)}; }
HD vec3 vmax(vec3 a, vec3 b) { return {maxf(a.x, b.x), maxf(a.y, b.y), maxf(a.z, b.z)}; }
HD vec3 vmin(vec3 a, vec3 b) { return {minf(a.x, b.x), minf(a.y, b.y), minf(a.z, b.z)}; }
HD vec3 vabs(vec3 a) { return {fabsf(a.x), fabsf(a.y), fabsf(a.z)}; }
HD vec3 vpow(vec3 a, float p) {
    return {powf(maxf(a.x, 0.f), p), powf(maxf(a.y, 0.f), p), powf(maxf(a.z, 0.f), p)};
}
HD float maxc(vec3 a) { return maxf(a.x, maxf(a.y, a.z)); }
HD float lum(vec3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }
HD bool finite3(vec3 a) {
    float s = a.x + a.y + a.z;
    return s > -1e30f && s < 1e30f;  // false for NaN as well
}
HD vec3 rotAxis(vec3 v, vec3 k, float a) {
    float c = cosf(a), s = sinf(a);
    return v * c + cross(k, v) * s + k * (dot(k, v) * (1.f - c));
}
HD void basis(vec3 n, vec3& t, vec3& b) {
    float s = n.z >= 0.f ? 1.f : -1.f;
    float a = -1.f / (s + n.z);
    float c = n.x * n.y * a;
    t = vec3(1.f + s * n.x * n.x * a, s * c, -s * n.x);
    b = vec3(c, s + n.y * n.y * a, -n.y);
}
/// Returns false on total internal reflection.
HD bool refract(vec3 d, vec3 n, float eta, vec3& out) {
    float c = -dot(d, n);
    float k = 1.f - eta * eta * (1.f - c * c);
    if (k < 0.f) return false;
    out = normalize(d * eta + n * (eta * c - sqrtf(k)));
    return true;
}
HD float fresnelDielectric(float ci, float eta /* n_from / n_to */) {
    ci = clampf(ci, 0.f, 1.f);
    float s2 = eta * eta * (1.f - ci * ci);
    if (s2 >= 1.f) return 1.f;
    float ct = sqrtf(1.f - s2);
    float rs = (eta * ci - ct) / (eta * ci + ct);
    float rp = (ci - eta * ct) / (ci + eta * ct);
    return 0.5f * (rs * rs + rp * rp);
}

struct vec4 {
    float x, y, z, w;
    HD vec4() : x(0), y(0), z(0), w(0) {}
    HD vec4(float a, float b, float c, float d) : x(a), y(b), z(c), w(d) {}
    HD vec4(vec3 v, float d) : x(v.x), y(v.y), z(v.z), w(d) {}
    HD vec3 xyz() const { return {x, y, z}; }
};
HD vec4 operator+(vec4 a, vec4 b) { return {a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w}; }
HD vec4 operator-(vec4 a, vec4 b) { return {a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w}; }
HD vec4 operator-(vec4 a) { return {-a.x, -a.y, -a.z, -a.w}; }
HD vec4 operator*(vec4 a, float s) { return {a.x * s, a.y * s, a.z * s, a.w * s}; }
HD vec4 operator*(float s, vec4 a) { return a * s; }
HD float dot(vec4 a, vec4 b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
HD float length(vec4 a) { return sqrtf(dot(a, a)); }
HD vec4 normalize(vec4 a) { return a * (1.f / sqrtf(maxf(dot(a, a), 1e-30f))); }
HD vec4 lerp(vec4 a, vec4 b, float t) { return a + (b - a) * t; }
/// Quaternion product, (x,y,z) imaginary, w real.
HD vec4 qmul(vec4 a, vec4 b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

// ------------------------------------------------------------------ randomness
HD uint hashu(uint x) {
    x ^= x >> 16; x *= 0x7feb352du;
    x ^= x >> 15; x *= 0x846ca68bu;
    x ^= x >> 16;
    return x;
}
HD uint hash3u(int x, int y, int z) {
    uint h = (uint)x * 0x8da6b343u ^ (uint)y * 0xd8163841u ^ (uint)z * 0xcb1ab31fu;
    return hashu(h);
}
HD float u01(uint h) { return (float)(h >> 8) * (1.f / 16777216.f); }

HD uint reverseBits(uint x) {
    x = (x << 16) | (x >> 16);
    x = ((x & 0x00ff00ffu) << 8) | ((x & 0xff00ff00u) >> 8);
    x = ((x & 0x0f0f0f0fu) << 4) | ((x & 0xf0f0f0f0u) >> 4);
    x = ((x & 0x33333333u) << 2) | ((x & 0xccccccccu) >> 2);
    return ((x & 0x55555555u) << 1) | ((x & 0xaaaaaaaau) >> 1);
}
/// Nested uniform (Owen) scrambling by hashing, after Laine-Karras / Burley 2020.
HD uint owen(uint x, uint seed) {
    x = reverseBits(x);
    x += seed;
    x ^= x * 0x6c50b47cu;
    x ^= x * 0xb82f1e52u;
    x ^= x * 0xc7afe638u;
    x ^= x * 0x8d22f6e6u;
    return reverseBits(x);
}
/// Scrambled Sobol sequence, padded in pairs of dimensions. One object per light path.
struct Rng {
    uint seed, index, dim, hold;
    HD Rng(uint pixelSeed, uint sample) : seed(hashu(pixelSeed + 0x9e3779b9u)), index(sample), dim(0), hold(0) {}
    HD float next() {
        if (dim++ & 1u) return (float)(hold >> 8) * (1.f / 16777216.f);
        uint sd = hashu(seed + dim * 0x9e3779b9u);
        uint i = owen(index, sd);
        uint a = reverseBits(i), b = 0u, v = 1u << 31;
        for (uint k = i; k; k >>= 1, v ^= v >> 1)
            if (k & 1u) b ^= v;
        hold = owen(b, hashu(sd ^ 0x5bd1e995u));
        return (float)(owen(a, hashu(sd ^ 0x1b873593u)) >> 8) * (1.f / 16777216.f);
    }
};

// ------------------------------------------------------------------ noise
HD float grad3(uint h, float x, float y, float z) {
    // 12 edge gradients (Perlin 2002) encoded without tables.
    h &= 15u;
    float u = h < 8u ? x : y;
    float v = h < 4u ? y : (h == 12u || h == 14u ? x : z);
    return ((h & 1u) ? -u : u) + ((h & 2u) ? -v : v);
}
HD float fade(float t) { return t * t * t * (t * (t * 6.f - 15.f) + 10.f); }

/// Gradient noise in roughly [-1,1].
HD float noise3(vec3 p) {
    float fx = floorf(p.x), fy = floorf(p.y), fz = floorf(p.z);
    int X = (int)fx, Y = (int)fy, Z = (int)fz;
    float x = p.x - fx, y = p.y - fy, z = p.z - fz;
    float u = fade(x), v = fade(y), w = fade(z);
    float a = lerpf(grad3(hash3u(X, Y, Z), x, y, z), grad3(hash3u(X + 1, Y, Z), x - 1, y, z), u);
    float b = lerpf(grad3(hash3u(X, Y + 1, Z), x, y - 1, z), grad3(hash3u(X + 1, Y + 1, Z), x - 1, y - 1, z), u);
    float c = lerpf(grad3(hash3u(X, Y, Z + 1), x, y, z - 1), grad3(hash3u(X + 1, Y, Z + 1), x - 1, y, z - 1), u);
    float d = lerpf(grad3(hash3u(X, Y + 1, Z + 1), x, y - 1, z - 1), grad3(hash3u(X + 1, Y + 1, Z + 1), x - 1, y - 1, z - 1), u);
    return lerpf(lerpf(a, b, v), lerpf(c, d, v), w);
}
/// Same, but periodic along y with an integer period (for angular coordinates).
HD float noise3py(vec3 p, int period) {
    float fx = floorf(p.x), fy = floorf(p.y), fz = floorf(p.z);
    int X = (int)fx, Y = (int)fy, Z = (int)fz;
    float x = p.x - fx, y = p.y - fy, z = p.z - fz;
    int Y0 = ((Y % period) + period) % period;
    int Y1 = (Y0 + 1) % period;
    float u = fade(x), v = fade(y), w = fade(z);
    float a = lerpf(grad3(hash3u(X, Y0, Z), x, y, z), grad3(hash3u(X + 1, Y0, Z), x - 1, y, z), u);
    float b = lerpf(grad3(hash3u(X, Y1, Z), x, y - 1, z), grad3(hash3u(X + 1, Y1, Z), x - 1, y - 1, z), u);
    float c = lerpf(grad3(hash3u(X, Y0, Z + 1), x, y, z - 1), grad3(hash3u(X + 1, Y0, Z + 1), x - 1, y, z - 1), u);
    float d = lerpf(grad3(hash3u(X, Y1, Z + 1), x, y - 1, z - 1), grad3(hash3u(X + 1, Y1, Z + 1), x - 1, y - 1, z - 1), u);
    return lerpf(lerpf(a, b, v), lerpf(c, d, v), w);
}
HD float fbm3(vec3 p, int oct, float gain = 0.5f, float lac = 2.03f) {
    float s = 0.f, a = 1.f, n = 0.f;
    for (int i = 0; i < oct; i++) {
        s += a * noise3(p);
        n += a;
        a *= gain;
        p = vec3(p.x * 0.8f + p.z * 0.6f, p.y, -p.x * 0.6f + p.z * 0.8f) * lac + vec3(17.3f, -9.1f, 5.7f);
    }
    return s / n;
}
HD float ridged3(vec3 p, int oct, float gain = 0.5f, float lac = 2.03f) {
    float s = 0.f, a = 1.f, n = 0.f;
    for (int i = 0; i < oct; i++) {
        float v = 1.f - fabsf(noise3(p));
        s += a * v * v;
        n += a;
        a *= gain;
        p = vec3(p.x * 0.8f + p.z * 0.6f, p.y, -p.x * 0.6f + p.z * 0.8f) * lac + vec3(3.3f, 11.1f, -7.7f);
    }
    return s / n;
}
HD vec3 noiseVec(vec3 p) {
    return {noise3(p), noise3(p + vec3(31.4f, 7.2f, -12.9f)), noise3(p + vec3(-5.1f, 41.3f, 23.8f))};
}

HD vec3 uniformSphere(float u, float v) {
    float z = 1.f - 2.f * u, r = sqrt0(1.f - z * z), a = TAU * v;
    return {r * cosf(a), r * sinf(a), z};
}
HD vec2 uniformDisk(float u, float v) {
    float r = sqrtf(u), a = TAU * v;
    return {r * cosf(a), r * sinf(a)};
}
HD float phaseHG(float c, float g) {
    float d = 1.f + g * g - 2.f * g * c;
    return (1.f - g * g) / (4.f * PI * d * sqrtf(d));
}

// ------------------------------------------------------------------ colour
/// Planck locus in linear sRGB, normalised to luminance ~1. CIE fit by Kim et al., T in Kelvin.
HD vec3 blackbodyChroma(float T) {
    T = clampf(T, 1000.f, 40000.f);
    float t = 1000.f / T, x, y;
    if (T < 4000.f) x = ((-0.2661239f * t - 0.2343589f) * t + 0.8776956f) * t + 0.179910f;
    else            x = ((-3.0258469f * t + 2.1070379f) * t + 0.2226347f) * t + 0.240390f;
    if (T < 2222.f)      y = ((-1.1063814f * x - 1.34811020f) * x + 2.18555832f) * x - 0.20219683f;
    else if (T < 4000.f) y = ((-0.9549476f * x - 1.37418593f) * x + 2.09137015f) * x - 0.16748867f;
    else                 y = ((3.0817580f * x - 5.87338670f) * x + 3.75112997f) * x - 0.37001483f;
    float X = x / y, Z = (1.f - x - y) / y;
    vec3 c(3.2406f * X - 1.5372f - 0.4986f * Z,
           -0.9689f * X + 1.8758f + 0.0415f * Z,
           0.0557f * X - 0.2040f + 1.0570f * Z);
    return vmax(c, vec3(0.f));
}
/// Smooth cosine palette.
HD vec3 palette(float t, vec3 a, vec3 b, vec3 c, vec3 d) {
    return a + b * vec3(cosf(TAU * (c.x * t + d.x)), cosf(TAU * (c.y * t + d.y)), cosf(TAU * (c.z * t + d.z)));
}
HD vec3 saturate3(vec3 c, float s) { return vmax(lerp(vec3(lum(c)), c, s), vec3(0.f)); }

/// Reflectance tint of a thin film (thickness in nm) for the three primaries.
HD vec3 thinFilm(float cosT, float nm, float n = 1.38f) {
    float ct = sqrt0(1.f - (1.f - cosT * cosT) / (n * n));
    float opd = 2.f * n * nm * ct;
    return vec3(0.5f - 0.5f * cosf(TAU * opd / 640.f),
                0.5f - 0.5f * cosf(TAU * opd / 540.f),
                0.5f - 0.5f * cosf(TAU * opd / 450.f));
}

}  // namespace vy
