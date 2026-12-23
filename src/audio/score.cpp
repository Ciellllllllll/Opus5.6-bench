// The soundtrack. Every sound is synthesised here: additive organs, choirs, bells and piano,
// a Shepard-Risset glissando for the endless fall, filtered noise for plasma and sea,
// and one large feedback-delay-network reverb that holds them together.
#include "audio/score.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <mutex>
#include <thread>

namespace vy {
namespace {

constexpr int SR = 48000;
constexpr double LEN = 240.0;
constexpr double TAIL = 12.0;               // rings on past the end and is folded onto the start
constexpr double PI2 = 6.283185307179586;
const size_t N = (size_t)((LEN + TAIL) * SR);

double hz(double midi) { return 440.0 * std::pow(2.0, (midi - 69.0) / 12.0); }
double clamp01(double x) { return x < 0 ? 0 : x > 1 ? 1 : x; }
double sstep(double a, double b, double x) { x = clamp01((x - a) / (b - a)); return x * x * (3 - 2 * x); }

struct Noise {
    std::uint32_t s;
    explicit Noise(std::uint32_t seed) : s(seed * 2654435761u + 1u) {}
    float operator()() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (float)((std::int32_t)s) * (1.f / 2147483648.f); }
    float u() { return 0.5f + 0.5f * (*this)(); }
};

const float* sineTable() {
    static const std::vector<float> t = [] {
        std::vector<float> v(65537);
        for (int i = 0; i <= 65536; i++) v[i] = (float)std::sin(PI2 * i / 65536.0);
        return v;
    }();
    return t.data();
}
/// Table oscillator, phase in turns.
struct Osc {
    double ph;
    explicit Osc(double p = 0) : ph(p) {}
    float operator()(double f) {
        ph += f / SR;
        ph -= std::floor(ph);
        double x = ph * 65536.0;
        int i = (int)x;
        const float* t = sineTable();
        return t[i] + (t[i + 1] - t[i]) * (float)(x - i);
    }
};

struct Svf {       // state variable filter (Simper)
    float a = 0, b = 0;
    float low = 0, band = 0, high = 0;
    void run(float x, double f, double q) {
        float g = (float)std::tan(PI2 * 0.5 * std::min(f, 20000.0) / SR), k = (float)(1.0 / q);
        float a1 = 1.f / (1.f + g * (g + k)), a2 = g * a1, a3 = g * a2;
        float v3 = x - b, v1 = a1 * a + a2 * v3, v2 = b + a2 * a + a3 * v3;
        a = 2 * v1 - a; b = 2 * v2 - b;
        low = v2; band = v1; high = x - k * v1 - v2;
    }
};

struct Mix {
    std::vector<float> dry[2], wet[2];
    std::mutex m;
    Mix() { for (int c = 0; c < 2; c++) { dry[c].assign(N, 0.f); wet[c].assign(N, 0.f); } }
    void add(double t0, const std::vector<float>& l, const std::vector<float>& r, float d, float w) {
        long long o = (long long)(t0 * SR);
        std::lock_guard<std::mutex> g(m);
        for (size_t i = 0; i < l.size(); i++) {
            long long j = o + (long long)i;
            if (j < 0 || j >= (long long)N) continue;
            dry[0][j] += l[i] * d; dry[1][j] += r[i] * d;
            wet[0][j] += l[i] * w; wet[1][j] += r[i] * w;
        }
    }
};

struct Band {
    Mix mix;
    std::vector<std::function<void()>> jobs;
    std::uint32_t seed = 1;

    static double env(double t, double dur, double at, double rel) {
        return std::sin(0.25 * PI2 * clamp01(t / at)) * (t > dur ? std::exp(-(t - dur) / rel * 4.0) : 1.0);
    }

    enum Timbre { ORGAN, STRINGS, CHOIR, GLASS };
    /// Sustained chord. Each note is a small ensemble of slowly beating partials.
    void pad(double t0, double dur, std::initializer_list<double> notes, double amp, Timbre timbre, double at = 3, double rel = 4, double bright = 1, double wet = 0.8) {
        int idx = 0;
        for (double note : notes) {
            std::uint32_t sd = seed++ * 7919u;
            double pan = notes.size() > 1 ? 0.8 * (idx / double(notes.size() - 1) - 0.5) : 0.0;
            if (idx & 1) pan = -pan;
            idx++;
            jobs.push_back([=, this] {
                size_t n = (size_t)((dur + rel * 1.6) * SR);
                std::vector<float> L(n), R(n);
                Noise rnd(sd + 11);
                double f0 = hz(note);
                int voices = timbre == ORGAN ? 2 : timbre == GLASS ? 2 : 4;
                int parts = timbre == GLASS ? 4 : (int)std::min(timbre == ORGAN ? 14.0 : 22.0, 9000.0 / f0);
                for (int v = 0; v < voices; v++) {
                    double det = (v - 0.5 * (voices - 1)) * (timbre == ORGAN ? 0.0011 : timbre == GLASS ? 0.0016 : 0.0030);
                    double vp = pan + (v - 0.5 * (voices - 1)) * 0.38;
                    float gl = (float)std::sqrt(0.5 * (1 - std::max(-1.0, std::min(1.0, vp)))), gr = (float)std::sqrt(0.5 * (1 + std::max(-1.0, std::min(1.0, vp))));
                    double vibR = 4.6 + 0.9 * rnd.u(), vibD = timbre == CHOIR ? 0.0042 : timbre == STRINGS ? 0.0022 : 0.0;
                    double vibP = rnd.u();
                    for (int k = 1; k <= parts; k++) {
                        double fk = f0 * k * (timbre == GLASS ? (k == 1 ? 1.0 : k == 2 ? 1.0015 : k == 3 ? 1.334 : 1.75) : 1.0);
                        double a = 0;
                        if (timbre == ORGAN) {
                            static const double draw[14] = {1.0, 0.72, 0.42, 0.50, 0.10, 0.26, 0.05, 0.22, 0.03, 0.06, 0.02, 0.07, 0.01, 0.03};
                            a = draw[k - 1] * std::pow(bright, 0.35 * (k - 1)) * (k > 1 ? std::min(1.0, bright) : 1.0);
                        } else if (timbre == STRINGS) {
                            a = std::pow(k, -1.45) * std::exp(-fk / (2100.0 * bright));
                        } else if (timbre == CHOIR) {
                            auto fm = [&](double c, double w, double g) { return g * std::exp(-0.5 * (fk - c) * (fk - c) / (w * w)); };
                            a = std::pow(k, -0.7) * (0.12 + fm(680, 150, 1.0) + fm(1120, 160, 0.55) + fm(2650, 300, 0.22) + fm(3300, 350, 0.12)) * std::exp(-fk / (4200.0 * bright));
                        } else {
                            a = std::pow(k, -1.6);
                        }
                        if (a < 0.0006 || fk > 15000) continue;
                        a *= amp / voices * 0.5;
                        Osc o(rnd.u());
                        double lfo = 0.05 + 0.13 * rnd.u(), lp = rnd.u() * PI2, dep = timbre == ORGAN ? 0.18 : 0.42;
                        double f = fk * (1 + det);
                        float e = 0, m = 0, fv = 1;
                        for (size_t i = 0; i < n; i++) {
                            if ((i & 63) == 0) {
                                double t = i / double(SR);
                                // higher partials speak later and leave earlier
                                e = (float)env(t, dur, at * (1 + 0.04 * k), rel / (1 + 0.05 * k));
                                m = (float)(a * (1 - dep + dep * std::sin(PI2 * lfo * t + lp)));
                                fv = (float)(1 + vibD * sstep(0.4, 2.5, t) * std::sin(PI2 * (vibR * t + vibP)));
                            }
                            float s = o(f * fv) * m * e;
                            L[i] += s * gl; R[i] += s * gr;
                        }
                    }
                }
                mix.add(t0, L, R, (float)(1 - 0.55 * wet), (float)wet);
            });
        }
    }

    /// Struck bell / glass: inharmonic partials, each with its own decay.
    void bell(double t0, double note, double amp, double decay, double pan, double wet = 0.7, double hard = 1.0) {
        std::uint32_t sd = seed++ * 104729u;
        jobs.push_back([=, this] {
            size_t n = (size_t)((decay * 1.6 + 0.2) * SR);
            std::vector<float> L(n), R(n);
            Noise rnd(sd);
            static const double ratio[7] = {0.5, 1.0, 2.0, 2.76, 4.07, 5.43, 8.12};
            static const double gain[7] = {0.18, 1.0, 0.42, 0.30, 0.20, 0.12, 0.06};
            for (int k = 0; k < 7; k++) {
                double f = hz(note) * ratio[k] * (1 + 0.0012 * rnd());
                if (f > 16000) continue;
                double a = amp * gain[k] * std::pow(hard, k - 1), d = decay / (0.6 + 0.55 * ratio[k]);
                double p = std::max(-1.0, std::min(1.0, pan + 0.25 * rnd()));
                float gl = (float)std::sqrt(0.5 * (1 - p)), gr = (float)std::sqrt(0.5 * (1 + p));
                Osc o(rnd.u()), o2(rnd.u());
                float g = 0;
                for (size_t i = 0; i < n; i++) {
                    if ((i & 31) == 0) { double t = i / double(SR); g = (float)(a * std::exp(-t / d) * clamp01(t / 0.004)); }
                    float s = (o(f) + 0.5f * o2(f * 1.0021)) * g;
                    L[i] += s * gl; R[i] += s * gr;
                }
            }
            mix.add(t0, L, R, (float)(1 - 0.5 * wet), (float)wet);
        });
    }

    /// Felt piano.
    void piano(double t0, double note, double amp, double pan = 0, double len = 7) {
        std::uint32_t sd = seed++ * 15485863u;
        jobs.push_back([=, this] {
            size_t n = (size_t)(len * SR);
            std::vector<float> L(n), R(n);
            Noise rnd(sd);
            double f0 = hz(note), B = 0.00035 * std::pow(2.0, (note - 60) / 18.0);
            int parts = (int)std::min(16.0, 7500.0 / f0);
            double base = 5.2 * std::pow(2.0, (60 - note) / 24.0);
            float gl = (float)std::sqrt(0.5 * (1 - pan * 0.7)), gr = (float)std::sqrt(0.5 * (1 + pan * 0.7));
            for (int k = 1; k <= parts; k++) {
                double f = f0 * k * std::sqrt(1 + B * k * k);
                double a = amp * std::pow(k, -1.15) * std::exp(-(f / 1900.0)) * (0.8 + 0.4 * rnd.u());
                double d = base / (1 + 0.42 * (k - 1));
                Osc o(rnd.u()), o2(rnd.u());
                float g = 0;
                for (size_t i = 0; i < n; i++) {
                    if ((i & 31) == 0) {
                        double t = i / double(SR);
                        g = (float)(a * (0.65 * std::exp(-t / (d * 0.28)) + 0.35 * std::exp(-t / d)) * clamp01(t / 0.006) * (1 - sstep(len - 0.6, len, t)));
                    }
                    float s = o(f) * g, s2 = o2(f * 1.0007) * g;
                    L[i] += (s + 0.6f * s2) * gl; R[i] += (0.6f * s + s2) * gr;
                }
            }
            Svf th;
            for (size_t i = 0; i < std::min<size_t>(n, SR / 8); i++) {      // the hammer
                th.run(rnd(), 420, 0.8);
                float s = th.band * (float)(amp * 0.35 * std::exp(-(double)i / (0.014 * SR)));
                L[i] += s * gl; R[i] += s * gr;
            }
            mix.add(t0, L, R, 0.62f, 0.55f);
        });
    }

    /// Deep impact: a falling sine under a burst of dark noise.
    void boom(double t0, double f, double amp, double decay, double wet = 0.6) {
        std::uint32_t sd = seed++ * 31337u;
        jobs.push_back([=, this] {
            size_t n = (size_t)(decay * 2 * SR);
            std::vector<float> L(n), R(n);
            Noise a(sd), b(sd + 5);
            Osc o, o2, o3;
            Svf fl, fr;
            for (size_t i = 0; i < n; i++) {
                double t = i / double(SR), e = std::exp(-t / (decay * 0.33)) * clamp01(t / 0.008);
                double fi = f * (1 + 1.6 * std::exp(-t / 0.09));
                // the overtones carry the weight of the blow to small loudspeakers
                float s = (0.52f * o(fi) + 0.24f * o2(fi * 2.003) + 0.10f * o3(fi * 3.01)) * (float)(e * amp);
                double cut = 90 + 1500 * std::exp(-t / 0.12);
                fl.run(a(), cut, 0.7); fr.run(b(), cut, 0.7);
                float ne = (float)(amp * 0.7 * std::exp(-t / (decay * 0.22)) * clamp01(t / 0.004));
                L[i] = s + fl.low * ne; R[i] = s + fr.low * ne;
            }
            mix.add(t0, L, R, 0.9f, (float)wet);
        });
    }

    /// Band-passed noise whose colour and strength follow functions of film time.
    void wind(double t0, double t1, double q, double wet, std::function<double(double)> freq, std::function<double(double)> amp) {
        std::uint32_t sd = seed++ * 65537u;
        jobs.push_back([=, this] {
            size_t n = (size_t)((t1 - t0) * SR);
            std::vector<float> L(n), R(n);
            Noise a(sd), b(sd + 77);
            Svf fl, fr, gl2, gr2;
            double f = 0, g = 0;
            for (size_t i = 0; i < n; i++) {
                if ((i & 63) == 0) { double t = t0 + i / double(SR); f = freq(t); g = amp(t); }
                fl.run(a(), f, q); fr.run(b(), f * 1.06, q);
                gl2.run(fl.band, f * 1.4, 0.7); gr2.run(fr.band, f * 1.4, 0.7);
                L[i] = gl2.low * (float)g; R[i] = gr2.low * (float)g;
            }
            mix.add(t0, L, R, (float)(1 - 0.5 * wet), (float)wet);
        });
    }

    /// The endless fall: octaves of the same tone sink forever without ever getting lower.
    void shepard(double t0, double t1, double amp, double rate0, double rate1) {
        jobs.push_back([=, this] {
            size_t n = (size_t)((t1 - t0) * SR);
            std::vector<float> L(n), R(n);
            constexpr int V = 9;
            for (int c = 0; c < 3; c++) {          // root, fifth and ninth, slightly apart
                double shift = c == 0 ? 0 : c == 1 ? 7.0 / 12 : 14.0 / 12, g = c == 0 ? 1.0 : c == 1 ? 0.55 : 0.35;
                Osc o[V], o2[V];
                double pos = shift;
                float a[V] = {};
                double f[V] = {};
                for (size_t i = 0; i < n; i++) {
                    double u = i / double(n);
                    pos -= (rate0 + (rate1 - rate0) * u * u) / SR;
                    if ((i & 31) == 0)
                        for (int k = 0; k < V; k++) {
                            double x = std::fmod(pos + k + 9.0 * V, V);
                            f[k] = 23.0 * std::pow(2.0, x);
                            double e = std::sin(PI2 * 0.5 * x / V);
                            a[k] = (float)(e * e * e * g * amp * std::pow(2.0, -x * 0.42) * sstep(0, 0.35, u) * (1 - sstep(0.985, 1.0, u)));
                        }
                    float l = 0, r = 0;
                    for (int k = 0; k < V; k++) { l += o[k](f[k]) * a[k]; r += o2[k](f[k] * 1.0025) * a[k]; }
                    L[i] += l; R[i] += r;
                }
            }
            mix.add(t0, L, R, 0.7f, 0.5f);
        });
    }

    void perform() {
        std::atomic<size_t> next{0};
        std::vector<std::thread> pool;
        unsigned n = std::max(2u, std::thread::hardware_concurrency());
        for (unsigned i = 0; i < n; i++)
            pool.emplace_back([&] { for (size_t j; (j = next++) < jobs.size();) jobs[j](); });
        for (auto& t : pool) t.join();
    }
};

/// Sixteen delay lines mixed by a Hadamard matrix: a space larger than any cathedral.
void reverb(std::vector<float> (&wet)[2], double rt60) {
    constexpr int K = 16;
    static const int len[K] = {1433, 1601, 1867, 2053, 2251, 2399, 2617, 2797, 3089, 3323, 3571, 3911, 4177, 4513, 4801, 5167};
    std::vector<float> line[K];
    int pos[K]{};
    float lp[K]{}, hp[K]{}, g[K];
    double lfo[K];
    for (int k = 0; k < K; k++) {
        int L = len[k] * 2;
        line[k].assign(L + 64, 0.f);
        g[k] = (float)std::pow(10.0, -3.0 * L / (rt60 * SR));
        lfo[k] = 0.05 + 0.021 * k;
    }
    // input diffusion
    struct Allpass { std::vector<float> b; int p = 0; float run(float x) { float d = b[p], y = d - 0.62f * x; b[p] = x + 0.62f * y; p = (p + 1) % (int)b.size(); return y; } };
    Allpass ap[2][4];
    static const int al[2][4] = {{347, 613, 1009, 1553}, {389, 587, 1061, 1493}};
    for (int c = 0; c < 2; c++) for (int i = 0; i < 4; i++) ap[c][i].b.assign(al[c][i], 0.f);
    float mod[K]{};
    for (size_t i = 0; i < wet[0].size(); i++) {
        float in[2] = {wet[0][i], wet[1][i]}, out[K];
        for (int c = 0; c < 2; c++) for (auto& a : ap[c]) in[c] = a.run(in[c]);
        if ((i & 63) == 0)
            for (int k = 0; k < K; k++) mod[k] = (float)(14.0 + 13.0 * std::sin(PI2 * lfo[k] * i / SR + k));
        for (int k = 0; k < K; k++) {
            int L = (int)line[k].size();
            float d = mod[k];
            int di = (int)d;
            float fr = d - di;
            int a = (pos[k] + di) % L, b = (a + 1) % L;
            float v = line[k][a] * (1 - fr) + line[k][b] * fr;
            lp[k] += 0.42f * (v - lp[k]);                // air absorbs the highs
            hp[k] += 0.0016f * (lp[k] - hp[k]);
            out[k] = (lp[k] - hp[k]) * g[k];
        }
        float h[K];
        std::copy(out, out + K, h);
        for (int s = 1; s < K; s *= 2)
            for (int a = 0; a < K; a += 2 * s)
                for (int b = a; b < a + s; b++) { float x = h[b], y = h[b + s]; h[b] = x + y; h[b + s] = x - y; }
        float l = 0, r = 0;
        for (int k = 0; k < K; k++) {
            line[k][pos[k]] = h[k] * 0.25f + in[k & 1] * 0.5f;
            pos[k] = (pos[k] + 1) % (int)line[k].size();
            (k & 1 ? r : l) += out[k] * ((k & 2) ? -1.f : 1.f);
        }
        wet[0][i] = l * 0.40f;
        wet[1][i] = r * 0.40f;
    }
}

void compose(Band& b) {
    using B = Band;
    // MIDI: D1=26 A1=33 D2=38 A2=45 D3=50 E3=52 F3=53 A3=57 D4=62

    // ---------------------------------------------------------------- I. approach (0-60)
    b.pad(-9.0, 249.0 - 225.0, {26, 38}, 0.20, B::ORGAN, 9, 9, 0.5);            // the drone that opens the film ...
    b.pad(228.0, 12.0, {26, 38}, 0.20, B::ORGAN, 8, 9, 0.5);                    // ... and closes it
    b.pad(1.0, 13, {45, 52, 57}, 0.085, B::STRINGS, 6, 7, 0.8);
    b.pad(13.5, 11.5, {34, 46, 53, 57, 62}, 0.10, B::STRINGS, 4, 6, 0.9);
    b.pad(25.0, 11.0, {31, 43, 50, 53, 58, 65}, 0.115, B::STRINGS, 4, 6, 1.0);
    b.pad(25.0, 11.0, {31, 43}, 0.13, B::ORGAN, 3, 5, 0.7);
    b.pad(36.0, 10.5, {33, 45, 52, 57, 62, 64}, 0.12, B::STRINGS, 3, 5, 1.2);
    b.pad(36.0, 10.5, {33, 45, 57}, 0.14, B::ORGAN, 3, 5, 0.9);
    b.pad(46.5, 14.0, {26, 38, 45, 50, 53, 57}, 0.17, B::ORGAN, 3, 5, 1.1);
    b.pad(46.5, 15.0, {50, 57, 62, 65, 69}, 0.085, B::CHOIR, 5, 5, 0.9);
    const double motif[][3] = {{6, 81, .06}, {9.2, 76, .05}, {12, 74, .05}, {17, 77, .06}, {20.4, 74, .05}, {23.2, 69, .05},
                               {28, 82, .06}, {31, 81, .055}, {33.8, 77, .05}, {38.5, 76, .06}, {41.5, 81, .06}, {44.2, 88, .045}};
    for (auto& m : motif) b.bell(m[0], m[1], m[2], 6, 0.5 * std::sin(m[0]), 0.9, 0.7);
    // breath of the disk: louder and lower the closer we get
    b.wind(0, 74, 1.1, 0.35, [](double t) { return 160 + 210 * std::exp(-std::pow((t - 38) / 16.0, 2)) + 40 * std::sin(t * 0.7); },
           [](double t) { return 0.012 + 0.10 * std::exp(-std::pow((t - 40) / 15.0, 2)) * (0.8 + 0.2 * std::sin(t * 1.9)) + 0.10 * sstep(52, 72, t) * (1 - sstep(73, 74, t)); });

    // ---------------------------------------------------------------- II. the fall (60-75)
    b.shepard(47, 75.2, 0.26, 0.05, 0.62);
    b.boom(60.0, 36, 0.50, 5);
    b.boom(66.3, 33, 0.62, 5);                       // the horizon
    for (int i = 0; i < 26; i++) {                   // a pulse that quickens like an inspiral
        double u = i / 25.0, t = 61.0 + 13.6 * (1 - std::pow(1 - u, 1.75));
        b.boom(t, 41 + 22 * u, 0.13 + 0.16 * u, 0.9, 0.35);
    }
    b.pad(61, 13.4, {38, 39, 45, 51}, 0.060, B::CHOIR, 9, 0.5, 1.2);
    b.pad(67, 7.4, {74, 75, 81, 86}, 0.028, B::STRINGS, 6, 0.4, 2.2);
    b.wind(66, 75.1, 2.5, 0.5, [](double t) { return 300 * std::pow(2.0, (t - 66) * 0.52); }, [](double t) { return 0.13 * std::pow(clamp01((t - 66) / 9.0), 2.5); });

    // ---------------------------------------------------------------- III. the hypersphere (75-124)
    b.boom(75.15, 29, 0.85, 9, 0.9);
    b.pad(75.3, 8.2, {26, 38, 45, 54, 61, 64}, 0.13, B::STRINGS, 0.8, 5, 1.4);
    b.pad(75.5, 8.0, {74, 78, 81, 85}, 0.040, B::GLASS, 1.2, 5);
    b.pad(83.3, 7.2, {28, 40, 47, 56, 62, 66}, 0.13, B::STRINGS, 2.5, 5, 1.4);
    b.pad(90.3, 7.0, {35, 47, 54, 57, 62, 64}, 0.13, B::STRINGS, 2.5, 5, 1.4);
    // Three linked rings of bells, turning against each other in 5 : 4 : 3.
    const double lyd[4][6] = {{62, 69, 73, 76, 78, 81}, {64, 68, 71, 76, 78, 83}, {62, 66, 69, 73, 78, 81}, {67, 71, 74, 78, 81, 86}};
    for (int ring = 0; ring < 3; ring++) {
        double step = ring == 0 ? 0.30 : ring == 1 ? 0.375 : 0.50;
        int i = 0;
        for (double t = 76.6 + 0.1 * ring; t < 101; t += step, i++) {
            int c = t < 83.3 ? 0 : t < 90.3 ? 1 : t < 97 ? 2 : 3;
            double e = sstep(76, 81, t) * (1 - sstep(96, 101, t));
            int k = (i * (ring == 1 ? 5 : 1) + ring * 2) % 6;
            b.bell(t, lyd[c][k] + 12 * (ring == 2 ? 1 : 0), (0.030 + 0.012 * ((i % (5 - ring)) == 0)) * e, 2.6, 0.85 * std::sin(PI2 * i / (15.0 - 3 * ring) + ring * 2.1), 0.7, 0.8);
        }
    }
    // the cathedral
    b.boom(97.2, 49, 0.35, 5);
    struct Ch { double t, d; std::initializer_list<double> org, cho; };
    const Ch cath[] = {{97.0, 6.4, {31, 43, 50, 55, 59, 62}, {62, 67, 71, 74}},
                       {103.4, 5.4, {33, 45, 52, 57, 61, 64}, {61, 69, 73, 76}},
                       {108.8, 5.2, {30, 42, 49, 57, 61, 66}, {61, 66, 69, 78}},
                       {114.0, 5.0, {35, 47, 54, 59, 62, 66}, {62, 66, 74, 78}},
                       {119.0, 5.4, {28, 40, 52, 55, 59, 62}, {59, 67, 71, 74}}};
    int ci = 0;
    for (auto& c : cath) {
        double g = 1 + 0.10 * ci++;
        b.pad(c.t, c.d, c.org, 0.150 * g, B::ORGAN, 0.9, 3.5, 1.25, 0.9);
        b.pad(c.t + 0.1, c.d, c.cho, 0.125 * g, B::CHOIR, 1.6, 4, 1.1, 0.95);
        for (double n : c.cho) b.bell(c.t + 0.05 * (n - 58), n + 12, 0.022, 5, std::sin(n), 0.9, 0.7);
    }

    // ---------------------------------------------------------------- IV. five dimensions (124-163)
    b.boom(124.2, 36.7, 0.55, 6);
    const std::initializer_list<double> hall[] = {{26, 38, 45, 53, 57, 64}, {34, 46, 53, 57, 60, 64}, {31, 43, 50, 57, 58, 65}, {33, 45, 52, 55, 62, 64}};
    const double hallBass[4] = {38, 34, 43, 45};
    for (int k = 0; k < 4; k++) {
        double t = 124.4 + 8.2 * k;
        b.pad(t, 8.2, hall[k], 0.060 + 0.018 * k, B::STRINGS, 3, 4, 0.8 + 0.2 * k);
        b.pad(t, 8.2, {hallBass[k] - 12, hallBass[k]}, 0.10 + 0.02 * k, B::ORGAN, 2, 3, 0.6);
    }
    // stone marimba in groups of five over two, and the columns that fall into place
    const double five[4][5] = {{50, 57, 60, 64, 65}, {50, 53, 57, 60, 64}, {50, 55, 58, 62, 65}, {49, 52, 57, 62, 64}};
    int st = 0;
    for (double t = 126.0; t < 159.5; t += 0.205, st++) {
        int c = std::min(3, (int)((t - 124.4) / 8.2));
        double e = sstep(126, 134, t) * (0.7 + 0.5 * sstep(146, 159, t)) * (1 - sstep(158.6, 159.6, t));
        int k = (st * 2) % 5;
        bool acc = st % 5 == 0;
        b.bell(t, five[c][k] + ((st / 5) % 2 ? 12 : 0), (acc ? 0.115 : 0.058) * e, 0.55, 0.7 * std::sin(st * 1.257), 0.45, 0.42);
        if (acc && t > 132) b.boom(t, 55, 0.12 * e, 0.8, 0.5);
        if (st % 25 == 7) b.boom(t + 0.05, 30, 0.22 * e, 2.4, 0.9);
    }
    b.wind(124, 164, 0.9, 0.8, [](double t) { return 90 + 40 * std::sin(t * 0.5); }, [](double t) { return 0.16 * sstep(124, 130, t) * (1 - sstep(158, 164, t)); });
    // the ceiling lifts
    b.wind(150, 163.6, 1.4, 0.7, [](double t) { return 180 * std::pow(2.0, (t - 150) * 0.33); }, [](double t) { return 0.15 * std::pow(clamp01((t - 150) / 13.0), 2.2); });
    b.pad(157.0, 3.2, {34, 46, 53, 58, 62, 65}, 0.135, B::ORGAN, 1.0, 2, 1.2);
    b.pad(160.2, 2.8, {36, 48, 55, 60, 64, 67}, 0.150, B::ORGAN, 0.7, 2, 1.3);
    b.pad(157.0, 6.0, {65, 70, 74, 77}, 0.10, B::CHOIR, 2.5, 2, 1.2);

    // ---------------------------------------------------------------- V. the shore (163-210)
    b.boom(163.0, 36.7, 0.75, 8, 0.9);
    b.pad(163.0, 7.0, {26, 38, 45, 50, 54, 57, 64}, 0.140, B::ORGAN, 0.5, 5, 1.1);
    b.pad(163.0, 7.0, {62, 66, 69, 74, 78}, 0.115, B::CHOIR, 0.8, 5, 1.2);
    const std::initializer_list<double> sea[] = {{38, 45, 54, 57, 61, 64}, {31, 43, 50, 54, 59, 62}, {35, 47, 54, 57, 62}, {33, 45, 52, 57, 59, 64},
                                                 {30, 42, 50, 57, 62, 64}, {31, 43, 50, 57, 59, 66}, {28, 40, 50, 55, 59, 62}, {33, 45, 50, 55, 59, 64}};
    for (int k = 0; k < 8; k++) b.pad(169.0 + 4.9 * k, 4.9, sea[k], 0.088, B::STRINGS, 2.2, 4, 1.0 + 0.05 * k);
    for (int k = 0; k < 8; k++) {      // slow left hand
        double t = 169.0 + 4.9 * k;
        const double* p = sea[k].begin();
        b.piano(t, p[1], 0.15, -0.4); b.piano(t + 1.225, p[2], 0.09, -0.2); b.piano(t + 2.45, p[3], 0.09, 0.0); b.piano(t + 3.675, p[4], 0.08, 0.2);
    }
    const double tune[][3] = {{170.2, 78, .17}, {171.45, 81, .16}, {172.65, 85, .17}, {173.9, 83, .19}, {176.35, 81, .15}, {177.6, 78, .15}, {178.8, 81, .19},
                              {181.25, 78, .14}, {182.45, 76, .15}, {183.7, 76, .18}, {186.1, 73, .14}, {187.35, 74, .14}, {188.6, 78, .18}, {189.8, 81, .17},
                              {191.0, 85, .16}, {192.25, 86, .20}, {193.5, 90, .18}, {195.9, 88, .16}, {197.2, 86, .15}, {198.4, 83, .18}, {200.8, 81, .15}, {202.0, 83, .14}, {203.3, 88, .18}};
    for (auto& m : tune) b.piano(m[0], m[1], m[2], 0.25 * std::sin(m[0] * 1.3), 8);
    for (int side = 0; side < 3; side++) {   // surf: three wave trains out of step
        double per = 7.3 + 2.1 * side, ph = 2.4 * side;
        b.wind(152, 212, 0.55, 0.25, [=](double t) { double w = 0.5 + 0.5 * std::sin(PI2 * t / per + ph); return 420 + 900 * w * w + 260 * side; },
               [=](double t) { double w = 0.5 + 0.5 * std::sin(PI2 * t / per + ph - 0.5); return (0.012 + 0.052 * w * w * w) * sstep(153, 165, t) * (1 - sstep(205, 211, t)); });
    }
    // inside the crystal
    for (int i = 0; i < 40; i++) {
        double t = 203.6 + 6.6 * std::pow(i / 39.0, 0.85);
        const double sc[7] = {74, 78, 81, 83, 85, 88, 90};
        b.bell(t, sc[(i * 3) % 7] + 12 * ((i / 7) % 2), 0.020 + 0.012 * std::sin(i * 0.9), 3.2, std::sin(i * 2.4), 0.9, 0.9);
    }
    b.pad(203.5, 6.5, {69, 74, 78, 81, 85}, 0.050, B::GLASS, 3, 4);

    // ---------------------------------------------------------------- VI. all the worlds (210-240)
    b.boom(210.2, 29.1, 0.62, 8, 0.9);
    b.pad(210.0, 6.4, {34, 46, 53, 58, 62, 69}, 0.150, B::ORGAN, 1.2, 4, 1.15);
    b.pad(210.2, 6.4, {62, 65, 69, 74, 77}, 0.115, B::CHOIR, 1.8, 4, 1.1);
    b.pad(216.4, 5.8, {29, 41, 48, 57, 60, 65}, 0.150, B::ORGAN, 1.2, 4, 1.15);
    b.pad(216.4, 5.8, {60, 65, 69, 72, 77}, 0.115, B::CHOIR, 1.6, 4, 1.1);
    b.pad(222.2, 6.0, {31, 43, 50, 55, 58, 65}, 0.125, B::ORGAN, 1.5, 5, 0.95);
    b.pad(222.2, 6.4, {58, 62, 67, 70, 74}, 0.090, B::CHOIR, 2.0, 5, 1.0);
    b.pad(228.2, 9.0, {45, 52, 57, 62}, 0.080, B::STRINGS, 3.0, 7, 0.9);
    for (int i = 0; i < 90; i++) {        // every world has its own small bell
        double t = 211 + 19 * std::pow(i / 89.0, 0.8);
        const double sc[8] = {74, 77, 79, 81, 84, 86, 89, 93};
        double e = 1 - sstep(222, 231, t);
        b.bell(t, sc[(i * 5) % 8] + 12 * ((i / 3) % 2), 0.022 * e, 2.8, std::sin(i * 1.7), 0.85, 0.85);
    }
    b.bell(231, 81, 0.05, 6, 0.2, 0.9, 0.7); b.bell(234.2, 76, 0.045, 6, -0.2, 0.9, 0.7); b.bell(237, 74, 0.04, 6, 0.1, 0.9, 0.7);
    b.wind(210, 240, 1.1, 0.35, [](double t) { return 150 + 20 * std::sin(t); }, [](double t) { return 0.012 + 0.05 * sstep(210, 216, t) * (1 - sstep(222, 236, t)); });
}

}  // namespace

Track composeScore() {
    Band b;
    compose(b);
    b.perform();
    reverb(b.mix.wet, 7.5);
    const size_t M = (size_t)(LEN * SR);
    std::vector<float> o[2];
    for (int c = 0; c < 2; c++) {
        o[c].resize(M);
        for (size_t i = 0; i < M; i++) o[c][i] = b.mix.dry[c][i] + 0.95f * b.mix.wet[c][i];
        // What still rings after the last frame belongs to the first one: the film is a loop.
        for (size_t i = M; i < N; i++) o[c][i - M] += b.mix.dry[c][i] + 0.95f * b.mix.wet[c][i];
    }
    // gentle bus compression, then normalise and soft-clip
    double e = 0;
    float peak = 1e-6f;
    for (int pass = 0; pass < 2; pass++)
        for (size_t i = 0; i < M; i++) {
            float m = std::max(std::fabs(o[0][i]), std::fabs(o[1][i]));
            double k = m > e ? 1 - std::exp(-1.0 / (0.030 * SR)) : 1 - std::exp(-1.0 / (0.60 * SR));
            e += (m - e) * k;
            if (pass == 1) {
                float g = (float)std::pow(1.0 + std::pow(e / 0.32, 2.0), -0.22);
                o[0][i] *= g; o[1][i] *= g;
                peak = std::max(peak, std::max(std::fabs(o[0][i]), std::fabs(o[1][i])));
            }
        }
    Track t;
    t.rate = SR;
    t.pcm.resize(M * 2);
    float g = 1.75f / peak;
    Noise d(99);
    for (size_t i = 0; i < M; i++)
        for (int c = 0; c < 2; c++) {
            float x = std::tanh(o[c][i] * g) * 0.90f;
            t.pcm[i * 2 + c] = (std::int16_t)std::lround(std::max(-1.f, std::min(1.f, x + (d() + d()) * 0.5f / 32768.f)) * 32767.f);
        }
    return t;
}

bool writeWav(const std::string& path, const Track& t) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    std::uint32_t bytes = (std::uint32_t)(t.pcm.size() * 2), riff = 36 + bytes, fmt = 16, rate = t.rate, bps = rate * 4;
    std::uint16_t pcm = 1, ch = 2, align = 4, bits = 16;
    std::fwrite("RIFF", 1, 4, f); std::fwrite(&riff, 4, 1, f); std::fwrite("WAVEfmt ", 1, 8, f); std::fwrite(&fmt, 4, 1, f);
    std::fwrite(&pcm, 2, 1, f); std::fwrite(&ch, 2, 1, f); std::fwrite(&rate, 4, 1, f); std::fwrite(&bps, 4, 1, f);
    std::fwrite(&align, 2, 1, f); std::fwrite(&bits, 2, 1, f); std::fwrite("data", 1, 4, f); std::fwrite(&bytes, 4, 1, f);
    std::fwrite(t.pcm.data(), 2, t.pcm.size(), f);
    std::fclose(f);
    return true;
}

}  // namespace vy
