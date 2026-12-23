// The space behind the ring: the unit sphere S^3 of four-dimensional space, seen through
// stereographic projection while it turns in two orthogonal planes at once.
//
//   * Hopf fibration : S^3 is filled by mutually linked circles, one for each point of S^2.
//   * 120-cell       : S^3 tiled by 120 regular dodecahedra, built here as a cathedral.
//                      Points are folded into one chamber of the reflection group H4, so
//                      600 vertices, 1200 vaults and 720 rose windows cost one evaluation.
#pragma once
#include "acts/act.hpp"

namespace vy {

struct HyperState {
    Camera cam;
    vec4 ql, qr;        // 4D rotation  X -> ql X qr
    float time;
    float hopf;         // 0..1 thickness of the fibres
    float cell;         // 0..1 thickness of the vaults
    float glass;        // 0..1 presence of the stained glass
    float lamp;         // light carried in every cell
    float fog;
    float exposure;
    float hue;
    float gate;         // how far the window at the end of the flight has opened
    float dawn;         // brightness of the far side of the hypersphere
};

struct H4 {
    vec4 n[4];          // mirrors
    vec4 P[4];          // chamber corners: vertex, edge middle, face centre, cell centre
    vec4 e1, e2;        // orthonormal basis normal to the edge
    vec4 fu, fv;        // in-face axes at P[2]
    vec4 along;         // direction of flight at P[3]
    vec4 cells[60];     // cell centres, one of each antipodal pair
};

inline vec4 cross4(vec4 a, vec4 b, vec4 c) {
    auto det = [](float a1, float a2, float a3, float b1, float b2, float b3, float c1, float c2, float c3) {
        return a1 * (b2 * c3 - b3 * c2) - a2 * (b1 * c3 - b3 * c1) + a3 * (b1 * c2 - b2 * c1);
    };
    return {det(a.y, a.z, a.w, b.y, b.z, b.w, c.y, c.z, c.w), -det(a.x, a.z, a.w, b.x, b.z, b.w, c.x, c.z, c.w),
            det(a.x, a.y, a.w, b.x, b.y, b.w, c.x, c.y, c.w), -det(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z)};
}
inline H4 makeH4() {
    H4 g;
    float c5 = cosf(PI / 5.f), s5 = sqrtf(1.f - c5 * c5);
    g.n[0] = {1, 0, 0, 0};
    g.n[1] = {-c5, s5, 0, 0};
    float y = -0.5f / s5, z = sqrtf(1.f - y * y);
    g.n[2] = {0, y, z, 0};
    float zz = -0.5f / z;
    g.n[3] = {0, 0, zz, sqrtf(1.f - zz * zz)};
    for (int i = 0; i < 4; i++) {
        vec4 v = normalize(cross4(g.n[(i + 1) & 3], g.n[(i + 2) & 3], g.n[(i + 3) & 3]));
        g.P[i] = dot(v, g.n[i]) < 0.f ? -v : v;
    }
    g.e1 = g.n[3];
    g.e2 = normalize(g.n[2] - g.n[3] * dot(g.n[2], g.n[3]));
    vec4 c = g.P[2];
    g.fu = normalize(g.P[1] - c * dot(g.P[1], c));
    vec4 v = g.P[0] - c * dot(g.P[0], c);
    g.fv = normalize(v - g.fu * dot(v, g.fu));
    g.along = normalize(g.P[2] - g.P[3] * dot(g.P[2], g.P[3]));
    // Orbit of the cell centre under the reflection group.
    vec4 all[120];
    int n = 1;
    all[0] = g.P[3];
    for (int i = 0; i < n; i++)
        for (int k = 0; k < 4; k++) {
            vec4 r = all[i] - g.n[k] * (2.f * dot(all[i], g.n[k]));
            bool known = false;
            for (int j = 0; j < n && !known; j++) known = dot(r, all[j]) > 0.999f;
            if (!known && n < 120) all[n++] = r;
        }
    int m = 0;
    for (int i = 0; i < n; i++) {
        bool paired = false;
        for (int j = 0; j < m && !paired; j++) paired = dot(all[i], g.cells[j]) < -0.999f;
        if (!paired && m < 60) g.cells[m++] = all[i];
    }
    return g;
}

HD vec4 stereoInv(vec3 p) {
    float r2 = dot(p, p), k = 1.f / (1.f + r2);
    return {2.f * p.x * k, 2.f * p.y * k, 2.f * p.z * k, (1.f - r2) * k};
}
HD vec3 stereo(vec4 x) { return x.xyz() * (1.f / maxf(1.f + x.w, 1e-5f)); }
HD vec4 conj(vec4 q) { return {-q.x, -q.y, -q.z, q.w}; }

/// What lies in the last cell of the flight. By default: nothing special.
struct NoPortal {
    HD bool open(vec4) const { return false; }
    HD vec3 look(vec3, vec3, Rng&) const { return vec3(0.f); }
};

struct HyperScene {
    H4 g;

    // ---------------------------------------------------------------- Hopf fibres
    static constexpr int RINGS = 8;
    struct Fibre { float d; float hue; float phase; float id; };

    HD Fibre fibres(vec4 Y, const HyperState& st, float clear) const {
        float r1 = Y.x * Y.x + Y.y * Y.y;
        float theta = 2.f * atan2f(sqrt0(1.f - r1), sqrtf(maxf(r1, 1e-12f)));   // polar angle on the base sphere
        float a1 = atan2f(Y.y, Y.x), a2 = atan2f(Y.w, Y.z);
        float phi = a1 - a2;
        const float t0 = 0.30f, dt = (PI - 0.60f) / (RINGS - 1);
        int kc = (int)floorf((theta - t0) / dt + 0.5f);
        Fibre best{1e9f, 0.f, 0.f, 0.f};
        for (int k = kc - 1; k <= kc + 1; k++) {
            if (k < 0 || k >= RINGS) continue;
            float th = t0 + dt * k, s = sinf(th);
            int n = 3 + (int)(s * 8.f);
            float off = st.time * (0.10f + 0.05f * k) * ((k & 1) ? 1.f : -1.f) * 0.6f + 0.7f * k;
            float cell = TAU / n;
            float q = (phi - off) / cell;
            float qi = floorf(q + 0.5f);
            float dp = (q - qi) * cell;
            float dist = sqrtf(sq(theta - th) + sq(2.f * sinf(0.5f * dp)) * s * sinf(maxf(theta, 0.02f)));
            int id = (((int)qi) % n + n) % n + 100 * k;
            float thick = (0.0045f + 0.0075f * u01(hashu(id + 7u))) * st.hopf * clear;
            float d = 0.5f * dist - thick;
            if (d < best.d) best = {d, (float)k / RINGS + 0.13f * u01(hashu(id + 91u)), a1, (float)id};
        }
        return best;
    }
    HD vec3 fibreColour(float hue) const {
        return palette(hue, vec3(0.54f, 0.34f, 0.44f), vec3(0.46f, 0.34f, 0.46f), vec3(1.f, 1.f, 1.f), vec3(0.02f, 0.18f, 0.42f));
    }
    /// Light travelling along the fibre.
    HD float pulse(const Fibre& f, const HyperState& st) const {
        float r = u01(hashu((uint)f.id + 5u)), m = 1.f + floorf(2.99f * u01(hashu((uint)f.id + 17u)));
        float w = 0.5f + 0.5f * cosf(m * f.phase - st.time * (1.1f + 1.4f * r) + TAU * r);
        float w4 = w * w * w * w;
        return 0.035f + 3.2f * w4 * w4 * w4 * w4;
    }

    // ---------------------------------------------------------------- 120-cell
    HD vec4 fold(vec4 x) const {
        for (int i = 0; i < 24; i++) {
            bool moved = false;
            for (int k = 0; k < 4; k++) {
                float d = dot(x, g.n[k]);
                if (d < 0.f) { x = x - g.n[k] * (2.f * d); moved = true; }
            }
            if (!moved) break;
        }
        return x;
    }
    /// The cell that contains x (nearest centre) and its neighbour behind the nearest window.
    struct Where { vec4 cell, far, face; uint cellId, farId, faceId; };
    HD Where locate(vec4 x) const {
        float d1 = -1.f, d2 = -1.f;
        int i1 = 0, i2 = 0;
        for (int i = 0; i < 60; i++) {
            float d = dot(x, g.cells[i]), a = fabsf(d);
            int id = d < 0.f ? i + 60 : i;
            if (a > d1) { d2 = d1; i2 = i1; d1 = a; i1 = id; }
            else if (a > d2) { d2 = a; i2 = id; }
        }
        Where w;
        w.cell = i1 < 60 ? g.cells[i1] : -g.cells[i1 - 60];
        w.far = i2 < 60 ? g.cells[i2] : -g.cells[i2 - 60];
        w.face = normalize(w.cell + w.far);
        w.cellId = hashu(i1 * 977 + 13);
        w.farId = hashu(i2 * 977 + 13);
        w.faceId = hashu(mini(i1, i2) * 1009 + maxi(i1, i2) * 31 + 7);
        return w;
    }
    struct Vault { float beam; float pane; float lead; float rad; float lampD; float u, q; };
    /// Rose window tracery in the face plane: distance to the nearest lead line.
    HD static float tracery(float u, float q) {
        float rad = sqrtf(u * u + q * q);
        float line = fabsf(rad - 0.062f);
        line = minf(line, fabsf(rad - 0.024f));
        line = minf(line, fabsf(sqrtf(sq(u - 0.118f) + q * q) - 0.040f));               // outer roundels
        line = minf(line, fabsf(sqrtf(sq(u - 0.098f) + sq(q - 0.0712f)) - 0.034f));     // between them
        line = minf(line, maxf(fabsf(q), maxf(0.024f - rad, rad - 0.062f)));            // spokes
        line = minf(line, fabsf(u - 0.176f));
        return line;
    }
    /// Some cells blaze, most are dim: the cathedral has day and night at once.
    HD static vec3 lampOf(uint h) {
        float r = u01(h), k = u01(hashu(h + 3u));
        float I = r < 0.42f ? 2.2f + 2.4f * k : 0.10f + 0.25f * k;
        return lerp(vec3(1.f, 0.70f, 0.40f), vec3(0.75f, 0.87f, 1.f), smooth(0.35f, 0.9f, u01(hashu(h + 9u)))) * I;
    }
    HD Vault vault(vec4 x, const HyperState& st) const {
        Vault v;
        float a = dot(x, g.e1), b = dot(x, g.e2);
        // Moulded rib: three slender shafts bundled around each edge.
        float r = sqrtf(a * a + b * b);
        float core = r - 0.0125f;
        float shaft = sqrtf(sq(a - 0.000f) + sq(b - 0.0185f)) - 0.0062f;
        float shaft2 = sqrtf(sq(a - 0.0165f) + sq(b - 0.0095f)) - 0.0050f;
        float rib = sminf(sminf(core, shaft, 0.004f), shaft2, 0.004f);
        // Bosses where the ribs meet, collars on the way.
        float vd = acosf(clampf(dot(x, g.P[0]), -1.f, 1.f));
        float boss = maxf(vd - 0.040f, -(vd - 0.028f)) ;
        boss = sminf(vd - 0.031f, fabsf(vd - 0.0365f) * 0.8f + maxf(r - 0.026f, 0.f), 0.006f);
        float ed = acosf(clampf(dot(x, g.P[1]), -1.f, 1.f));
        float collar = maxf(fabsf(ed) - 0.0045f, r - 0.0205f);
        collar = minf(collar, maxf(fabsf(ed - 0.012f) - 0.0018f, r - 0.0178f));
        float s = minf(sminf(rib, boss, 0.012f), collar);
        s += (1.f - st.cell) * 0.045f;
        v.beam = s;

        // Rose window tracery, drawn in the face plane of the chamber.
        float dz = asinf(clampf(dot(x, g.n[3]), -1.f, 1.f));
        float w = maxf(dot(x, g.P[2]), 1e-3f);
        float u = dot(x, g.fu) / w, q = dot(x, g.fv) / w;
        float rad = sqrtf(u * u + q * q);
        float line = tracery(u, q);
        float lead = maxf(line - 0.0026f, dz - 0.0045f);
        float frame = maxf(fabsf(u - 0.183f) - 0.004f, dz - 0.007f);
        lead = minf(lead, frame);
        lead += (1.f - st.glass) * 0.03f;
        v.lead = lead;
        v.pane = dz;
        v.rad = rad; v.u = u; v.q = q;
        v.lampD = acosf(clampf(dot(x, g.P[3]), -1.f, 1.f));
        return v;
    }

    /// Windows along our path, and a few others, never received their glass.
    HD bool isOpen(const Where& w) const {
        float a = dot(w.face, g.P[3]), b = dot(w.face, g.along);
        return a * a + b * b > 0.98f || u01(hashu(w.faceId + 77u)) < 0.22f;
    }

    // ---------------------------------------------------------------- scene
    struct Eval { float d; int mat; Fibre f; Vault v; vec4 Y, x; Where w; bool open; };
    HD Eval eval(vec3 p, const HyperState& st) const {
        Eval e;
        e.Y = qmul(qmul(st.ql, stereoInv(p)), st.qr);
        e.d = 1e9f; e.mat = 0;
        e.f = {1e9f, 0, 0, 0};
        e.v = {1e9f, 1e9f, 1e9f, 0.f, 1.f, 0.f, 0.f};
        if (st.hopf > 0.003f) {
            float near = length(p - st.cam.pos) / (0.5f * (1.f + dot(p, p)));
            e.f = fibres(e.Y, st, smooth(0.015f, 0.30f, near));
            e.d = e.f.d; e.mat = 1;
        }
        if (st.cell > 0.003f) {
            e.x = fold(e.Y);
            e.v = vault(e.x, st);
            e.w = locate(e.Y);
            e.open = isOpen(e.w);
            if (e.open) e.v.lead = 1e9f;
            if (e.v.beam < e.d) { e.d = e.v.beam; e.mat = 2; }
            if (st.glass > 0.003f && e.v.lead < e.d) { e.d = e.v.lead; e.mat = 3; }
        }
        return e;
    }
    HD float dist(vec3 p, const HyperState& st) const { return eval(p, st).d * 0.5f * (1.f + dot(p, p)); }
    HD vec3 normal(vec3 p, float h, const HyperState& st) const {
        const vec3 k0(1, -1, -1), k1(-1, -1, 1), k2(-1, 1, -1), k3(1, 1, 1);
        return normalize(k0 * dist(p + k0 * h, st) + k1 * dist(p + k1 * h, st) + k2 * dist(p + k2 * h, st) +
                         k3 * dist(p + k3 * h, st));
    }

    /// Light of the far side of the hypersphere (rays that run towards the antipode).
    HD vec3 beyond(vec3 d, const HyperState& st) const {
        vec3 q = d * 1.6f + vec3(0.f, 0.f, st.time * 0.01f);
        float n = fbm3(q + noiseVec(q * 1.3f) * 0.7f, 5);
        float m = fbm3(q * 2.7f + vec3(5.f), 5);
        vec3 deep(0.010f, 0.016f, 0.045f), teal(0.02f, 0.16f, 0.20f), rose(0.34f, 0.10f, 0.16f), gold(1.0f, 0.62f, 0.28f);
        vec3 c = deep + teal * smooth(-0.1f, 0.6f, n) + rose * smooth(0.0f, 0.55f, m) * 0.7f;
        float s = sat(dot(d, normalize(vec3(0.25f, 0.1f, -1.f))));
        c += gold * (0.10f * powf(s, 6.f) + 0.7f * powf(s, 60.f)) ;
        c += starLight(d) * 0.6f;
        return c * (0.35f + 1.4f * st.dawn);
    }
    HD static vec3 starLight(vec3 d) {
        // sparse dust motes instead of stars: a different sky from the one we left
        vec3 q = d * 60.f;
        vec3 i(floorf(q.x), floorf(q.y), floorf(q.z));
        uint h = hash3u((int)i.x, (int)i.y, (int)i.z);
        if (u01(h) > 0.035f) return vec3(0.f);
        vec3 c = i + vec3(0.3f + 0.4f * u01(hashu(h + 1u)), 0.3f + 0.4f * u01(hashu(h + 2u)), 0.3f + 0.4f * u01(hashu(h + 3u)));
        vec3 cd = normalize(c);
        float a2 = dot(d - cd, d - cd);
        return vec3(0.8f, 0.9f, 1.f) * (2.5f * u01(hashu(h + 4u)) * expf(-a2 / (2.f * sq(0.0011f))));
    }

    HD vec3 unproject(vec4 Y, const HyperState& st) const {
        return stereo(qmul(qmul(conj(st.ql), Y), conj(st.qr)));
    }

    /// Irradiance that reaches the folded point through the nearest rose window.
    HD vec3 shaft(const Eval& e, const HyperState& st) const {
        if (st.glass <= 0.003f) return vec3(0.f);
        if (e.open) return vec3(0.f);
        vec4 L = g.P[3] - g.n[3] * (2.f * dot(g.P[3], g.n[3]));
        float a = dot(e.x, g.n[3]), b = -dot(L, g.n[3]);
        vec4 h = e.x * b + L * a;                       // where the light ray pierces the face
        float w = maxf(dot(h, g.P[2]), 1e-5f);
        float u = dot(h, g.fu) / w, q = fabsf(dot(h, g.fv)) / w;
        if (u > 0.176f || u < 0.f) return vec3(0.f);
        float open = smooth(0.0026f, 0.0060f, tracery(u, q));
        if (open <= 0.f) return vec3(0.f);
        float cut = smooth(0.f, 0.035f, dot(e.x, g.n[2]));   // hand over between faces
        vec4 dv = e.x - L;
        float fall = 0.10f / dot(dv, dv);
        return lampOf(e.w.farId) * glassColour(e.w.faceId, sqrtf(u * u + q * q), u, q) * (open * cut * fall * st.lamp * st.glass * expf(-a * 5.f));
    }

    HD vec3 glassColour(uint h, float rad, float u, float q) const {
        int zone = rad < 0.024f ? 0 : (rad < 0.062f ? 1 : 3);
        if (zone == 3) {
            if (sq(u - 0.118f) + q * q < sq(0.040f)) zone = 2;
            else if (sq(u - 0.098f) + sq(q - 0.0712f) < sq(0.034f)) zone = 4;
        }
        int k = (int)(u01(h) * 6.f) + zone * (1 + (int)(h & 1u));
        const vec3 pal[6] = {vec3(0.02f, 0.10f, 0.80f), vec3(0.85f, 0.03f, 0.045f), vec3(1.f, 0.48f, 0.05f),
                             vec3(0.02f, 0.30f, 0.62f), vec3(0.50f, 0.05f, 0.55f), vec3(0.03f, 0.48f, 0.26f)};
        vec3 c = pal[k % 6];
        if (zone == 0) c = vec3(1.f, 0.82f, 0.45f);
        // hand-cut pieces, each a little different
        uint t = hash3u((int)floorf(u * 130.f), (int)floorf(q * 130.f), (int)(h & 1023u));
        return c * (0.65f + 0.7f * u01(t));
    }
    template <class Portal>
    HD vec3 radiance(const HyperState& st, vec3 ro, vec3 rd, Rng& rng, float pix, const Portal& portal) const {
        vec3 col(0.f), thr(1.f);
        float t = 0.004f + 0.01f * rng.next();
        float travelled = 0.f;       // true distance on S^3
        int bounce = 0, panes = 0;
        const bool gate = rng.next() < st.gate;
        for (int i = 0; i < 420; i++) {
            vec3 p = ro + rd * t;
            float r2 = dot(p, p);
            if (r2 > 3600.f) { col += thr * beyond(rd, st) * expf(-0.12f * travelled * st.fog); break; }
            float conf = 0.5f * (1.f + r2);
            Eval e = eval(p, st);
            if (gate && st.cell > 0.003f && portal.open(e.w.cell)) { col += thr * portal.look(p, rd, rng); break; }
            float eps = maxf(0.00012f, 0.7f * pix * (t + 0.02f * bounce) / conf);

            // Neon haze around the fibres.
            float dS = maxf(e.d, 0.0005f);
            float stepS = dS * 0.86f;
            if (st.glass > 0.003f && !e.open) stepS = minf(stepS, maxf(e.v.pane * 0.95f, 0.0022f));
            if (st.lamp > 0.f) stepS = minf(stepS, 0.30f * e.v.lampD + 0.0025f);
            if (i > 0) stepS *= 0.8f + 0.2f * rng.next();
            if (st.hopf > 0.003f) {
                float gl = pulse(e.f, st);
                float fd = maxf(e.f.d, 0.f);
                float dens = expf(-fd * 110.f) * 2.0f + 0.045f * expf(-fd * 16.f);
                col += thr * fibreColour(e.f.hue) * (gl * dens * stepS * st.hopf * 1.5f);
            }
            if (st.cell > 0.003f && st.lamp > 0.f) {
                // the lamp itself, a small star hanging in every cell
                float ld = e.v.lampD, ld2 = ld * ld;
                float pa = dot(e.w.cell, g.P[3]), pb = dot(e.w.cell, g.along);
                vec3 own = lampOf(e.w.cellId) * (pa * pa + pb * pb > 0.98f ? 0.10f : 1.f);   // do not blind the traveller
                col += thr * own * (st.lamp * stepS * (0.00022f / (ld2 + 0.002f) + 0.000022f / (ld2 * ld2 + 0.0000012f)));
                // shafts of coloured light: the neighbour's lamp projects its window into the dust
                col += thr * shaft(e, st) * (stepS * 1.15f);
            }            float f = expf(-0.55f * st.fog * stepS);
            vec3 amb = lerp(vec3(0.004f, 0.008f, 0.020f), vec3(0.010f, 0.012f, 0.022f), st.cell);
            col += thr * amb * (1.f - f);
            thr *= f;

            if (e.d < eps) {
                if (maxc(thr) < 0.004f) break;
                float hR = maxf(eps * conf * 0.8f, 0.00025f * conf);
                vec3 n = normal(p, hR, st);
                if (dot(n, rd) > 0.f) n = -n;
                float nv = sat(-dot(n, rd));
                vec3 F0, emit(0.f), diff(0.f);
                float rough;
                if (e.mat == 1) {
                    vec3 hc = fibreColour(e.f.hue);
                    // a glass light guide: hot core, coloured skin
                    float pu = pulse(e.f, st), nv2 = nv * nv;
                    emit = hc * (pu * (0.25f + 2.2f * nv2)) + lerp(hc, vec3(1.f), 0.40f) * (pu * 5.f * nv2 * nv2 * nv2 * nv2);
                    F0 = lerp(vec3(0.10f), hc, 0.45f);
                    diff = hc * 0.03f;
                    rough = 0.02f;
                } else {
                    // Lit by the cell's own lamp, and through the window by the neighbour's.
                    vec3 L = normalize(unproject(e.w.cell, st) - p), L2 = normalize(unproject(e.w.far, st) - p);
                    float ld = maxf(e.v.lampD, 0.03f);
                    vec3 E1 = lampOf(e.w.cellId) * (st.lamp * 0.050f / (ld * ld));
                    vec3 E2 = shaft(e, st) * 5.0f + lampOf(e.w.farId) * (st.lamp * 0.05f);
                    vec3 grainP = vec3(e.Y.x, e.Y.y, e.Y.z) * 90.f + vec3(e.Y.w * 71.f);
                    float grain = 0.8f + 0.35f * fbm3(grainP, 4);
                    bool lead = e.mat == 3;
                    vec3 alb = lead ? vec3(0.55f, 0.36f, 0.16f) : vec3(0.86f, 0.74f, 0.58f);
                    F0 = lead ? vec3(0.95f, 0.62f, 0.28f) : vec3(0.50f, 0.38f, 0.22f);
                    float a2 = lead ? 0.02f : 0.045f;
                    float ao = sat(dist(p + n * (0.02f * conf), st) / (0.02f * conf));
                    ao *= 0.4f + 0.6f * sat(dist(p + n * (0.06f * conf), st) / (0.06f * conf));
                    for (int l = 0; l < 2; l++) {
                        vec3 Ld = l ? L2 : L, Ec = l ? E2 : E1;
                        float nl = l ? sat(0.15f + 0.85f * fabsf(dot(n, Ld))) : sat(dot(n, Ld));
                        vec3 H = normalize(Ld - rd);
                        float nh = sat(dot(n, H));
                        float D = a2 / (PI * sq(nh * nh * (a2 - 1.f) + 1.f));
                        emit += Ec * (alb * (nl * 0.42f * grain * ao) + F0 * (minf(D, 12.f) * nl * 0.28f * ao));
                    }
                    emit += alb * vec3(0.010f, 0.015f, 0.028f) * ao;
                    rough = lead ? 0.10f : 0.20f;                    diff = vec3(0.f);
                    F0 = F0 * (ao * grain * 0.75f);
                }
                col += thr * (emit + diff);
                if (bounce >= 2) break;
                float fr = powf(1.f - nv, 5.f);
                thr *= F0 + (vec3(1.f) - F0) * (fr * 0.85f);
                if (maxc(thr) < 0.02f) break;
                vec3 rn = n;
                if (rough > 0.f) rn = normalize(n + uniformSphere(rng.next(), rng.next()) * (rough * 0.6f));
                rd = reflect(rd, rn);
                if (dot(rd, n) < 0.02f) rd = normalize(rd + n * (0.05f - dot(rd, n)));
                ro = p + n * (eps * conf * 2.5f);
                t = eps * conf;
                bounce++;
                continue;
            }
            // Passing through a pane of stained glass.
            if (st.glass > 0.003f && !e.open && e.v.pane < 0.0024f && panes < 24) {
                vec3 tint = glassColour(e.w.faceId, e.v.rad, e.v.u, e.v.q);
                vec3 fc = unproject(e.w.face, st), cc = unproject(e.w.cell, st);
                vec3 n = normalize(fc - cc);
                float ld = maxf(e.v.lampD, 0.05f);
                float swirl = 0.55f + 0.9f * sat(0.5f + fbm3(vec3(e.Y.x, e.Y.y, e.Y.z) * 46.f + vec3(e.Y.w * 37.f), 5));
                // slightly frosted: the lamp behind the window makes it glow, brightest in line with it
                vec3 toLamp = normalize(unproject(e.w.far, st) - p);
                float fwdS = powf(sat(dot(rd, toLamp)), 7.f);
                vec3 E = lampOf(e.w.farId) * ((0.13f + 0.75f * fwdS) * st.lamp) + lampOf(e.w.cellId) * (st.lamp * 0.022f);
                col += thr * tint * E * (swirl * st.glass * 0.10f / (ld * ld + 0.02f) * 0.55f);                float fr = 0.04f + 0.5f * powf(1.f - sat(fabsf(dot(n, rd))), 5.f);
                vec3 T = lerp(vec3(1.f), tint * 0.92f + vec3(0.03f), 0.86f * st.glass) * (1.f - fr * st.glass);
                thr *= T;
                panes++;
                t += maxf(0.0060f / maxf(fabsf(dot(n, rd)), 0.08f), 0.f) * conf;
                travelled += 0.006f;
                if (maxc(thr) < 0.004f) break;
                continue;
            }
            // Conformal factor grows outward; keep the step inside the empty ball.
            float ds = stepS * conf / (1.f + 0.5f * sqrtf(r2) * stepS);
            t += ds;
            travelled += stepS;
        }
        return col * st.exposure;
    }
};

}  // namespace vy
