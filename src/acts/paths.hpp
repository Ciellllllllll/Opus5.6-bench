// Camera choreography that is shared between acts, so that one act can be seen through another.
#pragma once
#include "acts/act.hpp"
#include "scene/hypersphere.hpp"
#include "scene/kerr.hpp"

namespace vy {

// ---------------------------------------------------------------- the fall (t in seconds)
constexpr float T_RING = 75.f;          // the ring singularity is crossed
constexpr float T_HYPER = 87.f;         // the black hole is left behind for good

struct FallPose { Camera cam; float r; };

HD FallPose fallPose(float t) {
    constexpr Key R[] = {{0, 150}, {12, 88}, {24, 34}, {33, 15.5f}, {41, 10.5f}, {48, 8.4f}, {54, 5.8f}, {60, 3.1f},
                         {64, 1.95f}, {67, 1.30f}, {70, 0.74f}, {73, 0.27f}, {T_RING, 0.f}, {77, -0.75f}, {81, -7.f}, {87, -60.f}};
    constexpr Key TH[] = {{0, 79}, {12, 81}, {24, 83.5f}, {33, 84}, {41, 76}, {48, 58}, {54, 44}, {60, 30},
                          {66, 15}, {71, 4}, {T_RING, 1.5f}, {200, 1.5f}};
    constexpr Key AZ[] = {{0, 0}, {12, 9}, {24, 30}, {33, 74}, {41, 128}, {48, 172}, {54, 204}, {60, 226}, {70, 250}, {T_RING, 256}, {90, 262}};
    constexpr Key LAT[] = {{0, 16}, {12, 6}, {24, 0}, {33, -2}, {41, -1}, {48, 0}, {90, 0}};
    constexpr Key FOV[] = {{0, 0.36f}, {24, 0.52f}, {33, 0.72f}, {48, 0.74f}, {60, 0.86f}, {70, 1.0f}, {80, 0.85f}, {100, 0.78f}};
    constexpr Key ROLL[] = {{0, 0.16f}, {24, 0.10f}, {33, -0.12f}, {41, -0.2f}, {48, 0.05f}, {58, 0.35f}, {72, 0.9f}, {90, 1.25f}, {126, 1.7f}};
    FallPose o;
    // The last stretch races away, until nothing of the hole's lensing is left when act III takes over.
    float r = track(R, t) * (1.f + 30.f * smoother(84.f, T_HYPER, t));
    float th = track(TH, t) * PI / 180.f, az = track(AZ, t) * PI / 180.f;
    o.r = r;
    vec3 dir(sinf(th) * cosf(az), sinf(th) * sinf(az), cosf(th));
    vec3 pos = dir * r;                     // below the ring plane once r < 0
    vec3 side = normalize(cross(vec3(0, 0, 1), dir));
    vec3 fwd = r > 2.f ? normalize(side * track(LAT, t) - pos) : -dir;
    // "Up" bends from the spin axis to the polar direction, so nothing flips above the pole.
    vec3 upRef(-cosf(az) * cosf(th), -sinf(az) * cosf(th), sinf(th));
    o.cam.pos = pos;
    aim(o.cam, fwd, upRef, track(ROLL, t));
    o.cam.tanHalf = track(FOV, t);
    return o;
}

// ---------------------------------------------------------------- the return
constexpr float T_RETURN = 208.f;      // first moment at which the last act may be seen
constexpr float T_LOOP = 240.f;         // identical to t = 0
constexpr float DISK_RATE = 1.6f, DISK_T0 = 100.f;

/// Pulls back from one world among thousands until the frame matches the very first one.
HD FallPose returnPose(float t, float diskTime) {
    constexpr Key D[] = {{205, 0.50f}, {208, 0.52f}, {211, 0.95f}, {215, 3.2f}, {220, 9.5f}, {226, 31.f}, {233, 88.f}, {T_LOOP, 150.f - 16.7f}};
    constexpr Key TH[] = {{205, 88.f}, {211, 86.f}, {216, 80.f}, {221, 72.f}, {228, 73.5f}, {T_LOOP, 79.f}};
    constexpr Key LAT[] = {{205, 0}, {224, 0}, {T_LOOP, 16}};
    constexpr Key FOV[] = {{205, 0.80f}, {216, 0.80f}, {226, 0.52f}, {T_LOOP, 0.36f}};
    constexpr Key ROLL[] = {{205, 0.f}, {214, 0.06f}, {224, -0.08f}, {T_LOOP, 0.16f}};
    constexpr float RING = 16.7f;
    FallPose o;
    float th = track(TH, t) * PI / 180.f;
    // Start on the orbit of our own world, let go of it, and arrive at azimuth 0 (mod 2 pi).
    float om = 0.55f / (RING * sqrtf(RING) + KERR_A), n = floorf(TAU * RING / 1.15f);
    float follow = 0.5f * TAU / n + om * diskTime;
    float goal = TAU * floorf(follow / TAU + 0.5f);
    float az = lerpf(follow, goal, smoother(212.f, T_LOOP, t));
    vec3 dir(sinf(th) * cosf(az), sinf(th) * sinf(az), cosf(th));
    vec3 world(RING * cosf(follow), RING * sinf(follow), 0.f);
    vec3 anchor = lerp(world, dir * RING, smooth(210.f, 222.f, t));
    o.cam.pos = anchor + dir * track(D, t);
    vec3 side = normalize(cross(vec3(0, 0, 1), dir));
    vec3 target = lerp(world, side * track(LAT, t), smoother(209.f, 224.f, t));
    vec3 upRef(-cosf(az) * cosf(th), -sinf(az) * cosf(th), sinf(th));
    aim(o.cam, target - o.cam.pos, upRef, track(ROLL, t));
    o.cam.tanHalf = track(FOV, t);
    o.r = length(o.cam.pos);
    return o;
}

// ---------------------------------------------------------------- the hypersphere
HD vec4 qexp(vec3 u, float a) { return vec4(u * sinf(a), cosf(a)); }
HD vec4 qFromTo(vec3 a, vec3 b) {
    vec3 c = cross(a, b);
    return normalize(vec4(c, 1.f + dot(a, b)));
}

HD HyperState hyperState(const H4& g, float t) {
    HyperState s;
    s.cam = fallPose(t).cam;
    constexpr Key Z[] = {{66, 4.6f}, {80, 3.3f}, {92, 1.25f}, {100, 0.20f}, {106, 0.f}};
    float z = track(Z, t);
    s.cam.pos = s.cam.fwd * -z + s.cam.right * 0.050f + s.cam.up * 0.032f;
    // Flight along the great circle that threads ten dodecahedra, face to face.
    constexpr Key S[] = {{60, -2.6f}, {80, -1.75f}, {96, -0.95f}, {104, -0.42f}, {114, 0.60f}, {124, 1.571f}, {130, 2.0f}};
    float arc = track(S, t);
    vec4 u4 = qmul(conj(g.P[3]), g.along);
    vec3 u = normalize(u4.xyz());
    vec4 r = qFromTo(s.cam.fwd, u);
    float twist = 0.5f + 0.20f * smooth(74.f, 90.f, t);
    s.ql = qmul(qmul(g.P[3], qexp(u, arc * twist)), r);
    s.qr = qmul(conj(r), qexp(u, arc * (1.f - twist)));
    s.time = t;
    s.hopf = smooth(60.f, 78.f, t) * (1.f - 0.999f * smoother(97.f, 106.f, t));
    s.cell = smoother(94.f, 105.f, t);
    s.glass = smooth(102.f, 109.f, t);
    s.lamp = smooth(96.f, 106.f, t);
    s.fog = 1.f;
    s.exposure = 1.f;
    s.hue = 0.f;
    s.gate = smoother(97.f, 107.f, t);
    s.dawn = 1.f;
    return s;
}

}  // namespace vy
