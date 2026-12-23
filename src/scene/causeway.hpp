// The fifth dimension, and the shore where it ends.
//
// A Penrose tiling is a two-dimensional slice through the cubic lattice of five-dimensional
// space. Here every rhombus carries a stone column. When the slice moves along the
// dimensions we cannot see, the pattern rearranges itself: columns sink, slide to their
// new place and rise again. Further out the causeway descends into an ocean, above which a
// four-dimensional crystal (120-cell cut with a 24-cell) turns and is seen in cross-section.
#pragma once
#include "scene/atmosphere.hpp"
#include "scene/hypersphere.hpp"
#include "scene/sky.hpp"

namespace vy {

struct Tile {
    vec2 c0, c1;        // centre at shutter open / close
    vec2 a, b;          // half edges, after inset
    float h0, h1;       // top of the column
    float g0, g1;       // lower end of the hanging column above
    float kind;         // 0 thin, 1 fat
    float seed;
};

struct TileGrid {
    const Tile* tiles = nullptr;
    const int* start = nullptr;     // n*n+1 offsets
    const int* index = nullptr;
    const vec2* bound = nullptr;    // per cell: highest top, lowest ceiling
    int n = 0;
    float ox = 0, oy = 0, cell = 1;
};

struct ShoreState {
    Camera cam;
    float time;
    float water;        // sea level
    float waterOn;
    float ceiling;      // 1 while the hanging columns shade the air, 0 when they are gone
    float glow;         // light in the joints between the stones
    float haze;
    float gemScale;
    vec3 gemPos;
    float gemW;         // fourth coordinate of the slice through the crystal
    vec4 gemL, gemR;    // its rotation in R^4
    float gemGlow;
    float choppy;
    vec3 portFace;      // the face through which the camera entered the crystal
    float port;         // 1: still sees as through that face, 0: its eye has adapted
};

constexpr int GEM_CELLS = 60;

struct ShoreScene {
    TileGrid grid;
    Panorama sky, haze;
    SkyParams sp;
    vec3 sunC;          // sunlight at ground level
    float pix;
    vec4 cells[GEM_CELLS];

    // ---------------------------------------------------------------- sky
    HD vec3 skyLight(vec3 d, bool disc) const {
        vec3 c = samplePano(sky, d);
        if (disc) {
            float a = acosf(clampf(dot(d, sp.sun), -1.f, 1.f));
            float s = 1.f - smooth(0.0062f, 0.0078f, a);
            if (s > 0.f && d.z > -0.01f) c += sunC * (s * 900.f);
        }
        return c;
    }
    /// Air between us and a surface. Below the horizon, look up the horizon point that is
    /// equally far from the sun, so the glow stays round.
    HD vec3 hazeColour(vec3 d) const {
        if (d.z < 0.03f) {
            float a = acosf(clampf(dot(d, sp.sun), -1.f, 1.f)), az = atan2f(sp.sun.y, sp.sun.x) + a;
            d = vec3(cosf(az), sinf(az), 0.03f);
        }
        return samplePano(haze, d);
    }

    // ---------------------------------------------------------------- columns
    struct Hit { float t; vec3 n; const Tile* tile; float u, v; int part; };   // part: 0 side, 1 top, 2 underside

    HD bool columns(vec3 o, vec3 d, float tmax, float sh, float ceilOn, Hit& hit, bool any) const {
        float gx = (o.x - grid.ox) / grid.cell, gy = (o.y - grid.oy) / grid.cell;
        float dx = d.x / grid.cell, dy = d.y / grid.cell;
        const float N = (float)grid.n;
        float t = 0.f;
        // clip to the grid
        float ix = 1.f / (fabsf(dx) > 1e-9f ? dx : 1e-9f), iy = 1.f / (fabsf(dy) > 1e-9f ? dy : 1e-9f);
        float ax = (0.f - gx) * ix, bx = (N - gx) * ix, ay = (0.f - gy) * iy, by = (N - gy) * iy;
        float t0 = maxf(maxf(minf(ax, bx), minf(ay, by)), 0.f), t1 = minf(minf(maxf(ax, bx), maxf(ay, by)), tmax);
        if (t0 >= t1) return false;
        t = t0 + 1e-4f;
        int cx = (int)floorf(gx + dx * t), cy = (int)floorf(gy + dy * t);
        int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
        float nx = ((cx + (sx > 0)) - gx) * ix, ny = ((cy + (sy > 0)) - gy) * iy;
        hit.t = tmax;
        hit.tile = nullptr;
        float enter = t0;
        for (int guard = 0; guard < 420; guard++) {
            if (cx < 0 || cy < 0 || cx >= grid.n || cy >= grid.n || enter > hit.t || enter > t1) break;
            float exit = minf(nx, ny);
            int ci = cy * grid.n + cx;
            vec2 bd = grid.bound[ci];
            float z0 = o.z + d.z * enter, z1 = o.z + d.z * minf(exit, 1e4f);
            bool low = minf(z0, z1) < bd.x, high = ceilOn > 0.f && maxf(z0, z1) > bd.y;
            if (low || high) {
                for (int k = grid.start[ci]; k < grid.start[ci + 1]; k++) {
                    const Tile& T = grid.tiles[grid.index[k]];
                    vec2 c = T.c0 + (T.c1 - T.c0) * sh;
                    float area = cross2(T.a, T.b), ia = 1.f / area;
                    vec2 q(o.x - c.x, o.y - c.y), r(d.x, d.y);
                    float u0 = cross2(q, T.b) * ia, du = cross2(r, T.b) * ia;
                    float v0 = cross2(T.a, q) * ia, dv = cross2(T.a, r) * ia;
                    float iu = 1.f / (fabsf(du) > 1e-9f ? du : 1e-9f), iv = 1.f / (fabsf(dv) > 1e-9f ? dv : 1e-9f);
                    float ua = (-1.f - u0) * iu, ub = (1.f - u0) * iu, va = (-1.f - v0) * iv, vb = (1.f - v0) * iv;
                    float tu = minf(ua, ub), tv = minf(va, vb);
                    float tn = maxf(tu, tv), tf = minf(maxf(ua, ub), maxf(va, vb));
                    if (tn >= tf || tf < 0.f) continue;
                    for (int part = 0; part < (ceilOn > 0.f ? 2 : 1); part++) {
                        float h = part == 0 ? lerpf(T.h0, T.h1, sh) : lerpf(T.g0, T.g1, sh);
                        float a = maxf(tn, 0.f), zn = o.z + d.z * a;
                        bool inside = part == 0 ? zn < h : zn > h;
                        float th; int pt;
                        if (inside) { if (tn < 0.f) continue; th = tn; pt = 0; }
                        else {
                            bool toward = part == 0 ? d.z < 0.f : d.z > 0.f;
                            if (!toward) continue;
                            th = (h - o.z) / d.z;
                            if (th < a || th > tf) continue;
                            pt = part == 0 ? 1 : 2;
                        }
                        if (th > 1e-4f && th < hit.t) {
                            hit.t = th; hit.tile = &T; hit.part = pt;
                            hit.u = u0 + du * th; hit.v = v0 + dv * th;
                            if (pt == 1) hit.n = vec3(0, 0, 1);
                            else if (pt == 2) hit.n = vec3(0, 0, -1);
                            else {
                                vec2 e = tu > tv ? T.b : T.a;
                                vec2 n(e.y, -e.x);
                                if (dot(n, r) > 0.f) n = n * -1.f;
                                float l = 1.f / length(n);
                                hit.n = vec3(n.x * l, n.y * l, 0.f);
                            }
                            if (any) return true;
                        }
                    }
                }
            }
            enter = exit;
            if (nx < ny) { cx += sx; nx += fabsf(ix); } else { cy += sy; ny += fabsf(iy); }
        }
        return hit.tile != nullptr;
    }

    // ---------------------------------------------------------------- sea
    /// Height and slope of the sea. foot: footprint of the ray, filters waves that cannot be resolved.
    HD float sea(vec2 p, const ShoreState& st, float foot, vec2& slope, float& lostVar, float* fold = nullptr) const {
        float h = 0.f;
        slope = vec2(0.f, 0.f);
        lostVar = 0.f;
        float k = 0.19f, amp = 0.30f * st.choppy, dir = 0.35f;
        vec2 warp(0.f, 0.f);
        for (int i = 0; i < 26; i++) {
            float a = dir + 2.1f * sinf(i * 2.399f + 0.4f) * (0.35f + 0.030f * i);
            vec2 d(-cosf(a), sinf(a));
            float w = sqrtf(9.8f * k * 0.5f);
            float ph = k * (dot(d, p) + dot(d, warp)) + w * st.time * 0.85f + i * 5.13f;
            float s = sinf(ph), c = cosf(ph);
            float e = expf(1.25f * (s - 1.f));               // sharp crests, flat troughs
            float keep = expf(-sq(k * foot * 0.55f));
            float dh = amp * e * 1.25f * c * k;
            h += amp * (e - 0.45f) * keep;
            slope = slope + d * (dh * keep);
            if (fold) *fold += amp * k * e * keep;
            lostVar += 0.22f * sq(amp * k) * (1.f - keep * keep);
            warp = warp + d * (-amp * e * c * 0.9f);
            k *= 1.31f;
            amp *= 0.745f;
        }
        return h;
    }
    HD bool seaHit(vec3 o, vec3 d, const ShoreState& st, float tmax, bool under, float& t) const {
        float top = st.water + 1.0f * st.choppy, bot = st.water - 0.9f * st.choppy;
        const bool above = !under;
        if (above && d.z >= -1e-5f && o.z > top) return false;
        float a = 0.f;
        if (above && o.z > top) a = (top - o.z) / d.z;
        if (under && o.z < bot && d.z > 1e-5f) a = (bot - o.z) / d.z;
        if (under && o.z < bot && d.z <= 1e-5f) return false;
        if (a > tmax) return false;
        t = a;
        float sgn = above ? 1.f : -1.f;
        float prevT = a, prevD = 1e9f;
        for (int i = 0; i < 40; i++) {
            vec3 p = o + d * t;
            if (above && d.z > 0.f && p.z > top) return false;
            vec2 s; float lv;
            float g = (p.z - st.water - sea(vec2(p.x, p.y), st, pix * t * 1.5f + 0.01f, s, lv)) * sgn;
            if (g < 0.0006f * (1.f + 0.2f * t)) {
                if (i > 0 && prevD < 1e8f && g < 0.f) {
                    // The step went through the wave. Close in on the surface from the outside: a point left
                    // even a little below it would mirror the wave itself instead of the sky.
                    float lo = prevT, hi = t, gl = prevD, gh = g;
                    for (int k = 0; k < 10 && gl > 0.0004f; k++) {
                        float m = k & 1 ? 0.5f * (lo + hi) : lerpf(lo, hi, clampf(gl / (gl - gh), 0.05f, 0.95f));
                        vec3 q = o + d * m;
                        float gm = (q.z - st.water - sea(vec2(q.x, q.y), st, pix * m * 1.5f + 0.01f, s, lv)) * sgn;
                        if (gm > 0.f) { lo = m; gl = gm; } else { hi = m; gh = gm; }
                    }
                    t = lo;
                }
                return t < tmax;
            }
            prevT = t; prevD = g;
            t += maxf(g * 0.75f / maxf(-d.z * sgn, 0.22f), 0.003f);
            if (t > tmax) return false;
            if (p.z < bot && above) { t = (st.water - o.z) / d.z; return t > 0.f && t < tmax; }
        }
        if (d.z * sgn < -1e-4f) { t = maxf(t, 0.f); return t < tmax; }
        return false;
    }

    // ---------------------------------------------------------------- crystal
    /// The slice of the rotating 4D polytope is a convex polyhedron: clip against its half spaces.
    HD bool gemPlanes(vec3 o, vec3 d, const ShoreState& st, float& tn, float& tf, vec3& nn, vec3& nf) const {
        tn = -1e9f; tf = 1e9f;
        auto clip = [&](vec4 N, float lim) {
            vec4 m = qmul(qmul(st.gemL, N), st.gemR);
            vec3 n = m.xyz();
            float off = lim - m.w * st.gemW, dn = dot(n, d), on = dot(n, o);
            if (fabsf(dn) < 1e-7f) { if (on > off) tf = -1e9f; return; }
            float t = (off - on) / dn;
            if (dn < 0.f) { if (t > tn) { tn = t; nn = n; } }
            else if (t < tf) { tf = t; nf = n; }
        };
        // 24-cell: permutations of (+-1,+-1,0,0)
        for (int i = 0; i < 4; i++)
            for (int j = i + 1; j < 4; j++)
                for (int s = 0; s < 4; s++) {
                    float v[4] = {0, 0, 0, 0};
                    v[i] = (s & 1) ? 0.70710678f : -0.70710678f;
                    v[j] = (s & 2) ? 0.70710678f : -0.70710678f;
                    clip(vec4(v[0], v[1], v[2], v[3]), 0.82f);
                    if (tn > tf) return false;
                }
        for (int i = 0; i < GEM_CELLS; i++) {
            clip(cells[i], 0.985f);
            clip(-cells[i], 0.985f);
            if (tn > tf) return false;
        }
        nn = normalize(nn); nf = normalize(nf);
        return tn < tf;
    }

    // ---------------------------------------------------------------- light transport
    HD float shadow(vec3 p, const ShoreState& st, float sh) const {
        Hit h;
        return columns(p, sp.sun, 260.f, sh, st.ceiling, h, true) ? 0.f : 1.f;
    }
    HD static float ggx(float nh, float a) {
        float a2 = a * a, d = nh * nh * (a2 - 1.f) + 1.f;
        return a2 / (PI * d * d);
    }

    HD vec3 radiance(const ShoreState& st, vec3 o, vec3 d, Rng& rng, float sh) const {
        vec3 col(0.f), thr(1.f);
        // while the sea fades in, only some of the paths know about it
        const bool flooded = st.waterOn >= 1.f || (st.waterOn > 0.f && rng.next() < st.waterOn);
        bool under = flooded && o.z < st.water - 1.f;
        bool sunDisc = true, inGem = false;
        vec3 direct(0.f);           // light gathered before the first diffuse bounce
        bool diffuse = false;
        float path = 0.f;
        // each path carries one wavelength once it has entered the crystal
        int channel = -1;
        float ior = 1.f;
        bool mirrored = false;      // seen in the water: too blurred for the sun's disc or for rainbows
        auto pickWavelength = [&] {
            if (channel >= 0) return;
            if (mirrored) { ior = 1.655f; return; }
            channel = (int)(rng.next() * 2.9999f);
            vec3 m(0.f);
            m[channel] = 3.f;
            thr *= m;
            ior = channel == 0 ? 1.62f : (channel == 1 ? 1.655f : 1.70f);
        };
        if (length(o - st.gemPos) < st.gemScale * 1.3f) {      // the camera itself may be inside the crystal
            float tn, tf; vec3 nn, nf;
            if (gemPlanes((o - st.gemPos) / st.gemScale, d, st, tn, tf, nn, nf) && tn < 0.f && tf > 0.f) {
                inGem = true;
                pickWavelength();
                // Crossing the face would snap the whole view to another angle. Like a diver behind a flat
                // window, the eye keeps the bent view (and the reflection) of the last moment outside at first.
                float ci = -dot(d, st.portFace);
                vec3 bent;
                if (st.port > 0.f && ci > 0.f && refract(d, st.portFace, 1.f / ior, bent)) {
                    if (rng.next() < st.port * fresnelDielectric(ci, 1.f / ior)) {
                        gemPlanes((o - st.gemPos) / st.gemScale, st.portFace, st, tn, tf, nn, nf);
                        o = o + st.portFace * ((tf + 2e-4f) * st.gemScale);
                        d = reflect(d, st.portFace);
                        inGem = false;
                    } else {
                        d = normalize(lerp(d, bent, st.port));
                    }
                }
            }
        }
        // The first stone or wave splits the path in two instead of rolling dice: the second
        // half waits here until the first one has been followed to its end.
        struct Fork { bool on; vec3 o, d, thr; float path, ior; int channel, bounce; bool under; } fork{};
        bool split = false;
        int stones = 0;             // how many this path has already touched
        float limit = 1.1f;
        int bounce = 0;
        for (;;) {
        for (; bounce < 14; bounce++) {
            if (inGem) {
                vec3 go = (o - st.gemPos) / st.gemScale;
                float tn, tf; vec3 nn, nf;
                if (!gemPlanes(go, d, st, tn, tf, nn, nf) || tf < 0.f) { inGem = false; continue; }
                vec3 p = go + d * tf;
                thr *= vexp(vec3(0.10f, 0.045f, 0.030f) * -tf);
                col += thr * vec3(0.55f, 0.75f, 1.f) * (st.gemGlow * tf * 0.35f);
                float ci = dot(d, nf), F = fresnelDielectric(ci, ior);
                vec3 out;
                bool refr = refract(d, -nf, ior, out);
                if (!refr || rng.next() < F) d = normalize(d - nf * (2.f * ci));
                else { d = out; inGem = false; }
                o = st.gemPos + (p + nf * (inGem ? -2e-4f : 2e-4f)) * st.gemScale;
                sunDisc = stones == 0 && !mirrored;
                continue;
            }
            Hit h;
            float tmax = 900.f;
            bool hc = columns(o, d, tmax, sh, st.ceiling, h, false);
            if (hc) tmax = h.t;
            int what = hc ? 1 : 0;
            float tw = 0.f;
            if (flooded && seaHit(o, d, st, tmax, under, tw)) { tmax = tw; what = 2; }
            float tg = 0.f; vec3 ng;
            if (!under && st.gemScale > 0.001f) {
                vec3 go = (o - st.gemPos) / st.gemScale;
                float b = dot(go, d), c = dot(go, go) - 1.75f;
                if (b * b - c > 0.f && (b < 0.f || c < 0.f)) {
                    float tn, tf; vec3 nn, nf;
                    if (gemPlanes(go, d, st, tn, tf, nn, nf) && tn > 0.f && tn * st.gemScale < tmax) {
                        tg = tn * st.gemScale; ng = nn; tmax = tg; what = 3;
                    }
                }
            }
            // the glowing deep below the stones
            const float deep = -15.f;
            float td = d.z < 0.f ? (deep - o.z) / d.z : 1e9f;
            if (td < tmax && td > 0.f) { tmax = td; what = 4; }

            if (under) {
                thr *= vexp(vec3(0.42f, 0.085f, 0.060f) * (-minf(tmax, 60.f) * 0.55f));
                vec3 body = vec3(0.004f, 0.050f, 0.062f) * lum(sunC) * 1.6f + hazeColour(vec3(sp.sun.x, sp.sun.y, 0.6f)) * vec3(0.01f, 0.06f, 0.07f);
                col += thr * body * (1.f - expf(-minf(tmax, 60.f) * 0.10f));
            } else if (what != 0) {
                float f = 1.f - expf(-tmax * st.haze * (0.6f + 0.4f * expf(-maxf(o.z, 0.f) * 0.1f)));
                f = minf(f, 1.f);
                float lit = 1.f;
                if (st.ceiling > 0.f && f > 0.002f) {
                    // shafts of sunlight between the columns
                    float u = rng.next();
                    float ts = -logf(1.f - u * (1.f - expf(-tmax * 0.02f))) / 0.02f;
                    lit = lerpf(1.f, 0.22f + 1.25f * shadow(o + d * ts, st, sh), st.ceiling);
                }
                col += thr * hazeColour(d) * (f * lit);
                thr *= 1.f - f;
            }
            if (what == 0) {
                if (under) break;
                col += thr * skyLight(d.z < 0.f ? normalize(vec3(d.x, d.y, 0.002f)) : d, sunDisc);
                break;
            }
            path += tmax;
            vec3 p = o + d * tmax;

            if (what == 4) {
                if (!under) {
                    float n = 0.6f + 0.6f * noise3(vec3(p.x * 0.12f, p.y * 0.12f, st.time * 0.15f));
                    col += thr * lerp(vec3(1.f, 0.42f, 0.10f), vec3(0.15f, 0.55f, 1.f), smooth(-0.1f, 0.4f, noise3(vec3(p.x * 0.05f, p.y * 0.05f, 4.f)))) * (n * st.glow * (stones > 0 ? 1.2f : 26.f));     // its light on the stones is already part of their glow
                }
                break;
            }
            if (what == 3) {     // crystal, from outside
                pickWavelength();
                float F = fresnelDielectric(-dot(d, ng), 1.f / ior);
                vec3 out;
                if (rng.next() < F || !refract(d, ng, 1.f / ior, out)) {
                    d = reflect(d, ng);
                    o = p + ng * 2e-4f * st.gemScale;
                } else {
                    d = out; inGem = true;
                    o = p - ng * 2e-4f * st.gemScale;
                }
                sunDisc = stones == 0 && !mirrored;
                continue;
            }
            if (what == 2) {     // sea surface
                mirrored = true;
                vec2 sl; float lost, fold = 0.f;
                sea(vec2(p.x, p.y), st, pix * path * 1.5f + 0.01f, sl, lost, &fold);
                vec3 n = normalize(vec3(-sl.x, -sl.y, 1.f));
                // waves too small to see still spread the light
                float rough = sqrtf(minf(lost * 2.f, 0.06f) + 0.00012f);
                vec2 g = uniformDisk(rng.next(), rng.next()) * (rough * 1.1f);
                vec3 m = normalize(n + vec3(g.x, g.y, 0.f));
                if (under) m = -m;
                // a slope that faces away is hidden behind its own crest: what we see leans towards us
                float away = dot(d, m);
                m = normalize(m - d * (away + sqrtf(away * away + 0.0049f)));
                float ci = sat(-dot(d, m));
                float eta = under ? 1.333f : 1.f / 1.333f;
                float F = fresnelDielectric(maxf(ci, 0.02f), eta);
                if (!under) {
                    float vis = shadow(p + vec3(0, 0, 0.02f), st, sh);
                    vec3 H = normalize(sp.sun - d);
                    float a = maxf(rough, 0.018f);
                    float D = minf(ggx(sat(dot(n, H)), a), 900.f);
                    float Fs = 0.02f + 0.98f * powf(1.f - sat(dot(H, sp.sun)), 5.f);
                    float V = 0.25f / maxf(sat(dot(n, sp.sun)) + sat(ci), 0.12f);
                    col += thr * sunC * (SUN_E * D * Fs * V * sat(dot(n, sp.sun) * 3.f) * vis);
                    // light glowing through thin crests
                    float crest = sat((p.z - st.water) * 1.3f + 0.15f);
                    float back = powf(sat(dot(d, vec3(sp.sun.x, sp.sun.y, 0.f))), 3.f);
                    col += thr * vec3(0.02f, 0.26f, 0.22f) * sunC * (crest * crest * (0.25f + back) * 1.3f * vis);
                    // foam
                    float cr = smooth(0.66f, 0.88f, fold);
                    float fo = cr * smooth(0.02f, 0.38f, ridged3(vec3(p.x * 0.9f, p.y * 1.7f, st.time * 0.22f), 6) - 0.62f + 0.25f * cr);
                    if (fo > 0.01f) {
                        col += thr * (sunC * (SUN_E * 0.18f * maxf(sp.sun.z, 0.12f) * vis) + hazeColour(vec3(0, 0, 1)) * 0.8f) * (0.75f * fo);
                        thr *= 1.f - 0.75f * fo;
                    }
                }
                vec3 out;
                bool refr = refract(d, m, eta, out), mirror = rng.next() < F || !refr;
                if (refr && !split) {
                    split = mirror = true;
                    fork = {true, p - m * 0.004f, out, thr * (1.f - F), path, ior, channel, bounce + 1, !under};
                    thr *= F;
                }
                if (mirror) {
                    d = reflect(d, m);
                    // light that seems to come from below the horizon has met a second wave
                    if (!under) d = normalize(vec3(d.x, d.y, sqrtf(d.z * d.z + 0.015f * 0.015f)));
                    o = p + m * (0.003f + 0.0005f * minf(path, 60.f));     // clear of ripples too fine for the first look
                    sunDisc = false;
                } else {
                    d = out;
                    under = !under;
                    o = p - m * 0.004f;
                }
                continue;
            }

            // ---- stone
            const Tile& T = *h.tile;
            float len = 2.f * length(T.a);
            float eu = (1.f - fabsf(h.u)) * 0.5f * len, ev = (1.f - fabsf(h.v)) * 0.5f * len;
            float s2 = fabsf(cross2(T.a, T.b)) / (length(T.a) * length(T.b));
            eu *= s2; ev *= s2;
            vec3 n = h.n;
            float edge = minf(eu, ev);
            float hTop = lerpf(T.h0, T.h1, sh), hCeil = lerpf(T.g0, T.g1, sh);
            float zr = d.z > 0.f && p.z > hCeil - 1e-3f ? p.z - hCeil : hTop - p.z;     // distance from the rim
            vec3 tp(p.x * 1.3f, p.y * 1.3f, p.z * 1.3f);
            float lod = sat(1.f - pix * path * 9.f);
            float veins = ridged3(tp * 0.8f + noiseVec(tp * 0.6f) * 0.9f + vec3(T.seed * 9.f), 6, 0.55f);
            float speck = fbm3(tp * 9.f + vec3(T.seed * 31.f), 4) * lod;
            if (h.part != 0) {
                // rounded rim
                float bev = 0.045f;
                if (edge < bev) {
                    vec2 e = eu < ev ? T.b : T.a;
                    vec2 on(e.y, -e.x);
                    on = on * (1.f / length(on));
                    vec2 q(p.x - T.c0.x, p.y - T.c0.y);
                    if (dot(on, q) < 0.f) on = on * -1.f;
                    float k = 1.f - edge / bev;
                    n = normalize(n + vec3(on.x, on.y, 0.f) * (k * k * 0.9f));
                }
            } else if (zr < 0.045f && zr >= 0.f) {
                float k = 1.f - zr / 0.045f;
                n = normalize(n + vec3(0, 0, hTop > p.z ? 1.f : -1.f) * (k * k * 0.9f));
            }
            vec3 bump = noiseVec(tp * 5.f) * (0.012f * lod) + noiseVec(tp * 1.1f) * 0.006f;
            n = normalize(n + bump * (h.part == 0 ? 3.0f : 1.f));

            // obsidian and pale marble; a thread of gold is set into every top
            bool pale = T.kind < 0.5f;
            vec3 dark = lerp(vec3(0.016f, 0.018f, 0.024f), vec3(0.10f, 0.085f, 0.075f), sq(sat(veins * 1.5f - 0.75f)));
            vec3 light = lerp(vec3(0.60f, 0.55f, 0.49f), vec3(0.20f, 0.18f, 0.19f), sq(sat(veins * 1.7f - 0.85f)));
            vec3 alb = (pale ? light : dark) * (1.f + 0.14f * speck) * (0.8f + 0.4f * T.seed);
            vec3 F0(0.045f);
            float rough = 0.05f + 0.05f * sat(0.5f + speck);
            float line = fabsf(edge - 0.115f);
            if (h.part != 0 && line < 0.0125f) { alb = vec3(0.10f, 0.06f, 0.02f); F0 = vec3(0.95f, 0.62f, 0.26f); rough = 0.16f; }
            if (h.part == 0) {
                float band = fabsf(zr - 0.42f);
                if (band < 0.016f) { alb = vec3(0.10f, 0.06f, 0.02f); F0 = vec3(0.95f, 0.62f, 0.26f); rough = 0.16f; }
                else { rough = 0.22f; alb = alb * (0.65f + 0.35f * veins); }
            }
            // stones near the water line are wet and dark
            if (flooded) {
                float wet = 1.f - smooth(0.0f, 0.55f, p.z - st.water - 0.1f - 0.25f * noise3(vec3(p.x, p.y, st.time * 0.2f)));
                alb = alb * lerpf(1.f, 0.45f, wet);
                rough = lerpf(rough, 0.04f, wet * (h.part == 0 ? 0.6f : 1.f));
            }

            vec3 off = p + h.n * 0.002f;
            float vis = dot(h.n, sp.sun) > 0.f ? shadow(off, st, sh) : 0.f;
            float nl = sat(dot(n, sp.sun));
            vec3 sunE = sunC * (SUN_E * nl * vis);
            if (under) {
                float dep = maxf(st.water - p.z, 0.f);
                float ca = 1.f - fabsf(noise3(vec3(p.x * 1.4f, p.y * 1.4f, st.time * 0.55f)));
                ca = powf(ca, 7.f) * 2.4f + 0.35f;
                sunE = sunE * vexp(vec3(0.42f, 0.085f, 0.06f) * -dep) * ca;
            }
            vec3 H = normalize(sp.sun - d);
            float nv = maxf(-dot(n, d), 0.03f);
            // glints are only sharp to the eye; once light has bounced they are spread out
            float a = maxf(maxf(rough * rough, 0.004f) + 0.004f, stones > 0 ? 0.18f : 0.f);
            stones++;
            float D = minf(ggx(sat(dot(n, H)), a), 300.f);
            vec3 Fh = F0 + (vec3(1.f) - F0) * powf(1.f - sat(dot(H, sp.sun)), 5.f);
            col += thr * sunE * (alb * (1.f / PI) + Fh * (D * 0.25f / maxf(maxf(nl, nv), 0.1f)));
            // joints glow from below
            if (st.glow > 0.f && h.part == 0) {
                float g = expf(-maxf(zr, 0.f) * 0.55f);
                float gl = (1.f - g) * st.glow;
                vec3 gc = lerp(vec3(1.f, 0.42f, 0.10f), vec3(0.15f, 0.55f, 1.f), smooth(-0.1f, 0.4f, noise3(vec3(p.x * 0.05f, p.y * 0.05f, 4.f))));
                if (p.z < 0.6f) col += thr * gc * (gl * 3.2f * (pale ? 1.f : 0.35f) * expf(-maxf(p.z + 6.f, 0.f) * 0.25f));
            }
            if (bounce > 5) break;
            // choose between the mirror image and the diffuse sky
            vec3 F = F0 + (vec3(1.f) - F0) * (powf(1.f - nv, 5.f) * (1.f - rough));
            float pf = clampf(lum(F) / (lum(F) + lum(alb) + 1e-4f), 0.15f, 0.9f);
            // Diffuse light: half of the rays are aimed at the bright opening above the sea.
            auto scatter = [&](vec3& dir, vec3& w) {
                constexpr float HALF = 0.55f, LOW = -0.02f, HIGH = 0.14f;     // azimuth and height of the opening
                const vec2 s = normalize(vec2(sp.sun.x, sp.sun.y));
                float pg = st.ceiling > 0.f && n.x * s.x + n.y * s.y > -0.55f ? 0.5f : 0.f;
                float a1 = rng.next(), a2 = rng.next();
                if (rng.next() < pg) {
                    float z = lerpf(LOW, HIGH, a1), r = sqrtf(1.f - z * z), f = HALF * (2.f * a2 - 1.f);
                    dir = vec3((s.x * cosf(f) - s.y * sinf(f)) * r, (s.y * cosf(f) + s.x * sinf(f)) * r, z);
                } else {
                    dir = normalize(n + uniformSphere(a1, a2) * 0.999f);
                }
                bool aimed = dir.z > LOW && dir.z < HIGH &&
                             dir.x * s.x + dir.y * s.y > cosf(HALF) * sqrtf(dir.x * dir.x + dir.y * dir.y);                float cn = dot(dir, n);
                if (cn <= 0.f || dot(dir, h.n) <= 0.f) return false;
                float pc = cn / PI, pdf = (1.f - pg) * pc + (aimed ? pg / (2.f * HALF * (HIGH - LOW)) : 0.f);
                w *= alb * (pc / pdf);
                return true;
            };
            bool mirror = rng.next() < pf;
            if (!split) {
                split = mirror = true;
                vec3 dd, w = thr;
                if (scatter(dd, w)) fork = {true, off, dd, w, path, ior, channel, bounce + 1, under};
                pf = 1.f;
                if (!diffuse) { diffuse = true; direct = col; limit = 4.f; }
            }
            if (mirror) {
                thr *= F * (1.f / pf);
                vec3 rn = normalize(n + uniformSphere(rng.next(), rng.next()) * (rough * 0.35f));
                d = reflect(d, rn);
                if (dot(d, h.n) < 0.01f) d = normalize(d + h.n * (0.02f - dot(d, h.n)));
            } else {
                if (!diffuse) { diffuse = true; direct = col; }
                thr *= 1.f / (1.f - pf);
                if (!scatter(d, thr)) break;
            }
            sunDisc = false;
            o = off;
            if (maxc(thr) < 0.01f) break;
        }
        if (diffuse) {              // tame rare, very bright indirect paths
            vec3 ind = col - direct;
            float m = maxc(ind);
            if (m > limit) col = direct + ind * ((limit + 0.15f * (m - limit) / (1.f + 0.15f * (m - limit))) / m);
        }
        if (!fork.on) return col;
        fork.on = false;
        o = fork.o; d = fork.d; thr = fork.thr; path = fork.path; ior = fork.ior;
        channel = fork.channel; bounce = fork.bounce; under = fork.under;
        inGem = sunDisc = false;
        diffuse = true; direct = col; limit = 1.1f;
        }
    }
};

}  // namespace vy
