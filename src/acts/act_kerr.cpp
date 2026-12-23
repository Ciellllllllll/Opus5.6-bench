// ACT I & II - the approach, the fall, and the passage through the ring singularity.
#include "acts/paths.hpp"
#include "acts/shore_world.hpp"
#include "scene/disk.hpp"
#include "scene/kerr.hpp"
#include "scene/sky.hpp"
#include "scene/worlds.hpp"

namespace vy {
namespace {

struct KerrState {
    Camera cam;
    float fall;        // 0: hovering frame, 1: free fall
    float time;        // disk time
    float diskGain;
    float skyGain;
    float ringGlow;
    float star;
    float shift;       // how strongly the Doppler shift colours the gas
    float warm;
    float gas;         // density of the gas disk
    float orbs;        // size of the worlds in the disk
    float filmT;
};

struct KerrAct {
    using State = KerrState;
    CubeMap galaxy;
    HyperScene hyper;
    ShoreScene shore;       // the world we have just left, seen from outside
    ShoreState shoreSt;
    bool haveShore = false;
    float pix;

    HD State state(float t) const {
        State s;
        const bool ret = t > 0.5f * T_LOOP;
        s.time = ret ? DISK_T0 - DISK_RATE * (T_LOOP - t) : DISK_T0 + DISK_RATE * t;
        FallPose p = ret ? returnPose(t, s.time) : fallPose(t);
        s.cam = p.cam;
        // Free fall would come to a dead stop in the ring (v ~ sqrt r); ease out of it just before.
        s.fall = ret ? 0.f : smooth(38.f, 58.f, t) * (1.f - smooth(72.2f, 74.9f, t));
        s.gas = ret ? lerpf(0.03f, 1.f, smoother(217.f, 232.f, t)) : 1.f;
        s.shift = ret ? 0.9f : lerpf(0.9f, 0.45f, smooth(36.f, 50.f, t)) + 0.65f * smooth(60.f, 69.f, t);
        constexpr Key WM[] = {{0, 1.f}, {34, 0.95f}, {48, 0.60f}, {58, 0.62f}, {66, 1.0f}, {72, 1.3f}};
        s.warm = ret ? 1.f : track(WM, t);
        s.orbs = ret ? 1.f - smooth(224.f, 236.f, t) : 0.f;
        constexpr Key DG[] = {{0, 1.15f}, {36, 1.f}, {42, 0.62f}, {48, 0.33f}, {54, 0.19f}, {60, 0.10f}, {65, 0.062f}, {70, 0.040f}, {74, 0.030f}, {76, 0.03f}};
        s.diskGain = ret ? 1.15f : track(DG, t);
        s.skyGain = 1.f;
        s.ringGlow = ret ? 0.f : smooth(62.f, 68.f, t);
        s.star = ret ? 0.f : 0.10f * smooth(58.f, 67.f, t);
        s.filmT = t;
        return s;
    }

    /// Behind the ring there is no galaxy, but the hypersphere of act III.
    HD vec3 skyBeyond(vec3 d, const State& st, Rng& rng) const {
        HyperState h = hyperState(hyper.g, st.filmT);
        return hyper.radiance(h, h.cam.pos, d, rng, pix, NoPortal{});
    }

    /// Rays that trace back onto the horizon meet the last light of the star whose collapse made
    /// the hole: forever frozen, almost infinitely redshifted.
    HD vec3 frozenStar(vec3 x, const State& st) const {
        if (st.star <= 0.f) return vec3(0.f);
        vec3 n = normalize(x);
        vec3 q = rotAxis(n, vec3(0, 0, 1), st.time * 0.05f);
        float cells = ridged3(q * 7.f + noiseVec(q * 3.f + vec3(st.time * 0.04f)) * 0.6f, 6, 0.55f);
        float big = 0.5f + 0.5f * fbm3(q * 2.3f, 4);
        float v = cube(sat(cells * 1.25f - 0.25f)) * (0.3f + big);
        return (vec3(0.55f, 0.07f, 0.05f) * v + vec3(0.20f, 0.05f, 0.42f) * (v * v * 1.3f)) * st.star;
    }

    HD static float sheetAt(vec3 from, vec3 to, float sheet) {
        if (from.z * to.z < 0.f) {
            float u = from.z / (from.z - to.z);
            float x = lerpf(from.x, to.x, u), y = lerpf(from.y, to.y, u);
            if (x * x + y * y < KERR_A * KERR_A) return -sheet;
        }
        return sheet;
    }

    HD vec3 radiance(const State& st, vec3 pos, vec3 d, Rng& rng) const {
        const Camera& c = st.cam;
        // +1: our universe, -1: behind the ring. The camera passes through it from above, so its height tells,
        // even for a shutter that opens on one side and closes on the other.
        float sheet = pos.z < 0.f ? -1.f : 1.f;
        Tetrad T = cameraTetrad(pos, sheet, st.fall, c.right, c.up, c.fwd);
        float a = dot(d, c.right), b = dot(d, c.up), e = dot(d, c.fwd);
        Vec4t q{-T.u.t + T.right.t * a + T.up.t * b + T.fwd.t * e,
                T.right.s * a + T.up.s * b + T.fwd.s * e - T.u.s};
        KerrPoint P0 = kerrAt(pos, sheet);
        Vec4t qc = lower(P0, q);
        Ray4 y{pos, qc.s};
        float pt = qc.t;
        constexpr float R_STOP = KERR_RP * 1.004f;
        const bool outside = sheet > 0.f && P0.r > R_STOP;      // the last step above the horizon belongs to the inside
        const float rmax = maxf(42.f, length(pos) * 1.25f);

        vec3 col(0.f);
        float trans = 1.f;
        float jitter = 0.7f + 0.6f * rng.next();
        for (int i = 0; i < 1400; i++) {
            vec3 k1x, k1p;
            kerrDeriv(y, pt, sheet, k1x, k1p);
            float rho = sqrtf(y.x.x * y.x.x + y.x.y * y.x.y);
            float R = length(y.x);
            float speed = maxf(length(k1x), 1e-9f);
            if (R > rmax && dot(y.x, k1x) > 0.f) {
                vec3 dir = k1x / speed;
                if (sheet > 0.f) {
                    float g = 1.f / maxf(pt, 1e-3f);
                    vec3 s = galaxySky(galaxy, dir, 0.00055f);
                    float gain = minf(powf(g, 2.5f), 14.f);
                    float hot = clampf(g, 0.4f, 2.5f);
                    s = s * vec3(powf(hot, -0.55f), 1.f, powf(hot, 0.65f));
                    col += s * (trans * gain * st.skyGain);
                } else {
                    col += skyBeyond(dir, st, rng) * trans;
                }
                break;
            }
            float r = kerrAt(y.x, sheet).r;
            if (outside && sheet > 0.f && r < R_STOP) { col += frozenStar(y.x, st) * trans; break; }
            float pm = length(y.p);
            if (pm > 600.f * (fabsf(pt) + 0.02f) && sheet > 0.f) { col += frozenStar(y.x, st) * trans; break; }

            float dRing = sqrtf(sq(rho - KERR_A) + sq(y.x.z));
            if (dRing < 0.004f) break;
            float ds = R < 12.f ? 0.055f * maxf(R, 0.35f) : 0.055f * R + 0.004f * (R - 12.f) * R;
            ds = minf(ds, 0.22f * dRing + 0.002f);
            if (sheet > 0.f && pm > 12.f * fabsf(pt)) ds = minf(ds, 0.35f * fabsf(r - KERR_RP) + 0.004f);
            bool inDisk = false;
            float H = 1.f;
            if (sheet > 0.f && rho > DISK_IN * 0.7f && rho < DISK_OUT + 6.f) {
                H = diskHeight(minf(rho, DISK_OUT));
                float gap = fabsf(y.x.z) - 4.2f * H;
                if (gap < 0.f) {
                    inDisk = rho < DISK_OUT;
                    ds = minf(ds, H * (0.34f + 0.16f * fabsf(y.x.z) / H));
                } else {
                    // do not jump across the slab
                    float vz = fabsf(k1x.z) / speed;
                    if (y.x.z * k1x.z < 0.f) ds = minf(ds, gap / maxf(vz, 0.02f) + 0.3f * H);
                }
            }
            const bool orbZone = st.orbs > 0.001f && sheet > 0.f && rho > ORB_R0 - 1.f && rho < ORB_R0 + ORB_STEP * ORB_RINGS;
            if (orbZone) {
                float gap = fabsf(y.x.z) - 0.86f;
                if (gap < 0.f) ds = minf(ds, 0.30f);
                else if (y.x.z * k1x.z < 0.f) ds = minf(ds, gap / maxf(fabsf(k1x.z) / speed, 0.02f) + 0.1f);
            }
            if (i == 0) ds *= jitter;
            float h = ds / speed;

            vec3 k2x, k2p, k3x, k3p, k4x, k4p;
            Ray4 q2{y.x + k1x * (0.5f * h), y.p + k1p * (0.5f * h)};
            kerrDeriv(q2, pt, sheetAt(y.x, q2.x, sheet), k2x, k2p);
            Ray4 q3{y.x + k2x * (0.5f * h), y.p + k2p * (0.5f * h)};
            kerrDeriv(q3, pt, sheetAt(y.x, q3.x, sheet), k3x, k3p);
            Ray4 q4{y.x + k3x * h, y.p + k3p * h};
            kerrDeriv(q4, pt, sheetAt(y.x, q4.x, sheet), k4x, k4p);
            Ray4 n{y.x + (k1x + (k2x + k3x) * 2.f + k4x) * (h / 6.f),
                   y.p + (k1p + (k2p + k3p) * 2.f + k4p) * (h / 6.f)};

            if (inDisk) {
                vec3 m = lerp(y.x, n.x, rng.next());
                vec3 pm3 = (y.p + n.p) * 0.5f;
                float rm = sqrtf(m.x * m.x + m.y * m.y);
                DiskSample D = diskAt(m, st.time, 0.0009f * length(m - pos) + 0.002f);
                D.density *= st.gas;
                if (D.density > 0.f) {
                    KerrPoint P = kerrAt(m, sheet);
                    float om = 1.f / (powf(maxf(rm, KERR_ISCO), 1.5f) + KERR_A);
                    vec3 v(-om * m.y, om * m.x, 0.f);
                    float N = 1.f - dot(v, v) - P.f * sq(1.f + dot(P.k, v));
                    float ut = 1.f / sqrtf(maxf(N, 0.03f));
                    float E = maxf(ut * (pt + dot(pm3, v)), 0.02f);
                    float g = 1.f / E;
                    float tau = D.density * E * h;
                    float tr = expf(-tau);
                    float Tk = diskTemperature(rm);
                    vec3 S = saturate3(blackbodyChroma(Tk * st.warm * powf(g, st.shift)), 1.45f) *
                             (D.heat * powf(Tk / 5000.f, 3.2f) * powf(g, 2.6f) * 1.35f * st.diskGain);
                    col += S * (trans * (1.f - tr));
                    trans *= tr;
                    if (trans < 0.003f) break;
                }
            }
            if (orbZone && fabsf(y.x.z) < 1.3f) {
                vec3 seg = n.x - y.x;
                float L = length(seg);
                vec3 dir = seg / L;
                Orb best{}; float tb = L;
                bool found = false;
                for (int e = 0; e < 2; e++) {
                    vec3 q = e ? n.x : y.x;
                    float rq = sqrtf(q.x * q.x + q.y * q.y);
                    int ring = (int)floorf((rq - ORB_R0) / ORB_STEP + 0.5f);
                    if (ring < 0 || ring >= ORB_RINGS) continue;
                    Orb o = orbCell(ring, orbIndex(ring, q, st.time), st.time, st.orbs);
                    vec3 oc = y.x - o.c;
                    float b = dot(oc, dir), cc = dot(oc, oc) - o.r * o.r, disc = b * b - cc;
                    if (disc <= 0.f || cc < 0.f) continue;
                    float th = -b - sqrtf(disc);
                    if (th >= 0.f && th < tb) { tb = th; best = o; found = true; }
                }
                if (found) {
                    vec3 hp = y.x + dir * tb;
                    KerrPoint P = kerrAt(hp, sheet);
                    float rm = sqrtf(hp.x * hp.x + hp.y * hp.y);
                    float om = 1.f / (rm * sqrtf(rm) + KERR_A);
                    vec3 v(-om * hp.y, om * hp.x, 0.f);
                    float ut = 1.f / sqrtf(maxf(1.f - dot(v, v) - P.f * sq(1.f + dot(P.k, v)), 0.03f));
                    float g = 1.f / maxf(ut * (pt + dot(y.p, v)), 0.05f);
                    vec3 inside(0.f);
                    const bool home = haveShore && isHome(best);
                    if (home) {
                        float T;
                        vec3 in = orbEnter(dir, (hp - best.c) * (1.f / best.r), T);
                        vec3 X = normalize(vec3(-best.c.x, -best.c.y, 0.f)), Y(-X.y, X.x, 0.f);
                        inside = shore.radiance(shoreSt, shoreSt.cam.pos, normalize(vec3(dot(in, X), dot(in, Y), in.z + 0.16f)), rng, 0.f) * 0.30f;
                    }
                    vec3 w = orbLight(hp, dir, best, st.time, inside, home);
                    // far away, the worlds melt into the ember colours of the disk
                    float melt = smooth(12.f, 60.f, length(hp - pos));
                    vec3 ember = saturate3(blackbodyChroma(diskTemperature(rm) * g), 1.3f) * (powf(diskTemperature(rm) / 5000.f, 3.2f) * 2.6f);
                    col += lerp(w, ember, melt) * (trans * powf(g, 2.6f));
                    break;
                }
            }
            if (st.ringGlow > 0.f) {
                float dm = 0.5f * (dRing + sqrtf(sq(sqrtf(n.x.x * n.x.x + n.x.y * n.x.y) - KERR_A) + sq(n.x.z)));
                float gl = 0.00045f / (dm * dm + 0.0006f) * expf(-dm * 3.f);
                col += vec3(0.62f, 0.72f, 1.f) * (gl * ds * st.ringGlow * trans * 14.f);
            }
            sheet = sheetAt(y.x, n.x, sheet);
            y = n;
        }
        return col;
    }
};

}  // namespace

void renderKerr(const FrameJob& job) {
    KerrAct k;
    k.galaxy = job.galaxy;
    k.hyper.g = makeH4();
    k.pix = 2.f * 0.85f / job.w;
    if (job.t > T_RETURN && job.t < 226.f) {
        ShoreWorld& w = ShoreWorld::get();
        w.prepareAt(206.f + 0.2f * (job.t - 206.f), job.w);
        k.shore = w.scene;
        k.shoreSt = w.s0;
        k.shoreSt.cam.pos = vec3(150.f, -14.f, 7.f);
        k.haveShore = true;
    }
    renderWith(job, k, 320);
}

}  // namespace vy
