// VOYAGE - command line front end.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "audio/score.hpp"
#include "film/bake.hpp"
#include "film/post.hpp"
#include "film/timeline.hpp"
#include "media/encoder.hpp"
#include "media/image.hpp"
#include "media/window.hpp"

using namespace vy;

namespace {

struct Args {
    std::string cmd;
    std::map<std::string, std::string> kv;
    Args(int argc, char** argv) {
        const bool named = argc > 1 && argv[1][0] != '-';      // "play" may be left out
        if (named) cmd = argv[1];
        for (int i = named ? 2 : 1; i + 1 < argc; i += 2) kv[argv[i]] = argv[i + 1];
    }
    double num(const char* k, double d) const { auto i = kv.find(k); return i == kv.end() ? d : std::atof(i->second.c_str()); }
    std::string str(const char* k, const char* d) const { auto i = kv.find(k); return i == kv.end() ? d : i->second; }
};

class Projector {
public:
    Projector(int w, int h, int galaxyRes) {
        resize(w, h);
        galaxy_.resize((size_t)galaxyRes * galaxyRes * 6);
        bakeGalaxy(galaxy_.p, galaxyRes);
        cube_ = {galaxy_.p, galaxyRes};
    }
    void resize(int w, int h) {
        w_ = w; h_ = h;
        accum_.resize((size_t)w * h);
        variance_.resize((size_t)w * h);
        work_.resize((size_t)w * h);
        moments_.resize((size_t)w * h);
        lab_.resize(w, h);
    }
    void adaptive(int maxSpp, float tolerance) { maxSpp_ = maxSpp; tolerance_ = tolerance; }
    void denoise(float k) { denoise_ = k; }
    void frame(float t, float shutter, int spp, uint seed, bool nv12, std::uint8_t* out) {
        Shot shot = shotAt(t);
        accum_.clear();
        variance_.clear();
        for (int i = 0; i < shot.count; i++) {
            FrameJob j;
            j.w = w_; j.h = h_; j.spp = spp; j.seed = seed * 2u + (uint)i;
            j.maxSpp = (int)((maxSpp_ > 0 ? maxSpp_ : spp) * shot.effort); j.exposure = shot.grade.exposure;
            j.t = t; j.shutter = shutter; j.weight = shot.layers[i].weight;
            j.accum = accum_.p; j.variance = variance_.p; j.tolerance = tolerance_; j.galaxy = cube_;
            j.work = work_.p; j.moments = moments_.p;
            switch (shot.layers[i].act) {
                case Act::Kerr: renderKerr(j); break;
                case Act::Hypersphere: renderHypersphere(j); break;
                case Act::Shore: renderShore(j); break;
            }
        }
        if (denoise_ >= 0.f) shot.grade.denoise = denoise_;
        lab_.develop(accum_.p, variance_.p, shot.grade, seed, nv12, out);
    }

private:
    int w_, h_;
    float tolerance_ = 0.03f, denoise_ = -1.f;
    Buffer<vec4> accum_, galaxy_, work_;
    Buffer<vec4> moments_;
    Buffer<float> variance_;
    int maxSpp_ = 0;
    CubeMap cube_;
    Lab lab_;
};

double seconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

/// Renders stills at t = from, from+step, ... <= to.
int stills(const Args& a) {
    int w = (int)a.num("--w", 1280), h = (int)a.num("--h", 720), spp = (int)a.num("--spp", 8);
    double from = a.num("--t", 0), to = a.num("--to", from), step = a.num("--step", 1);
    std::string out = a.str("--out", "still");
    Projector p(w, h, (int)a.num("--galaxy", 1024));
    p.adaptive((int)a.num("--max", spp * 6), (float)a.num("--tol", 0.03));
    p.denoise((float)a.num("--denoise", -1));
    std::vector<std::uint8_t> px((size_t)w * h * 3);
    for (double t = from; t <= to + 1e-6; t += step) {
        double t0 = seconds();
        p.frame((float)t, (float)a.num("--shutter", 1.0 / 120), spp, (uint)(t * 60 + 0.5), false, px.data());
        char name[512];
        std::snprintf(name, sizeof name, "%s_%06.2f.png", out.c_str(), t);
        writePng(name, w, h, px.data());
        std::printf("%s  %.2fs\n", name, seconds() - t0);
        std::fflush(stdout);
    }
    return 0;
}

/// Renders the film in short segments. An interrupted render picks up where it stopped.
int render(const Args& a) {
    namespace fs = std::filesystem;
    int w = (int)a.num("--w", 3840), h = (int)a.num("--h", 2160), fps = (int)a.num("--fps", 60);
    int spp = (int)a.num("--spp", 6), mbit = (int)a.num("--mbit", 110);
    double from = a.num("--from", 0), to = a.num("--to", FILM_SECONDS), seg = a.num("--segment", 4);
    fs::path out = a.str("--out", "out/voyage.mp4"), dir = a.str("--parts", "out/parts");
    if (out.has_parent_path()) fs::create_directories(out.parent_path());
    fs::create_directories(dir);

    std::unique_ptr<Projector> p;
    std::vector<std::uint8_t> px((size_t)w * h * 3 / 2);
    std::vector<std::string> parts;
    const int first = (int)std::lround(from * fps), last = (int)std::lround(to * fps), len = std::max(1, (int)std::lround(seg * fps));
    double begin = seconds();
    int done = 0;
    for (int f = first; f < last; f += len) {
        int end = std::min(f + len, last);
        char name[96];
        std::snprintf(name, sizeof name, "%dp%d_%05d-%05d", h, fps, f, end);
        fs::path part = dir / (std::string(name) + ".mp4"), tmp = dir / (std::string(name) + ".tmp.mp4");
        parts.push_back(part.string());
        if (fs::exists(part)) continue;
        if (!p) {
            p = std::make_unique<Projector>(w, h, (int)a.num("--galaxy", 2048));
            p->adaptive((int)a.num("--max", spp * 6), (float)a.num("--tol", 0.03));
        }
        {
            VideoWriter v(tmp.string(), w, h, fps, mbit);
            for (int i = f; i < end; i++) {
                p->frame((float)(i / (double)fps), (float)(0.5 / fps), spp, (uint)i, true, px.data());
                if (!v.frame(px.data())) return 2;
                done++;
            }
            if (!v.finish()) return 2;
        }
        fs::rename(tmp, part);
        double per = (seconds() - begin) / done;
        std::printf("%s  %.2f s/frame  %.0f min left\n", name, per, per * (last - end) / 60);
        std::fflush(stdout);
    }
    Track sound = composeScore();
    if (from > 0 || to < FILM_SECONDS) {
        auto at = [&](double s) { return sound.pcm.begin() + (std::ptrdiff_t)(s * sound.rate) * 2; };
        sound.pcm = std::vector<std::int16_t>(at(from), at(std::min<double>(to, FILM_SECONDS)));
    }
    if (!assemble(parts, &sound, out.string())) return 2;
    std::printf("%s\n", out.string().c_str());
    return 0;
}

/// Live projection: every frame is computed for the moment it is shown, as finely as the machine allows.
int play(const Args& a) {
    int W = (int)a.num("--w", 1920), H = (int)a.num("--h", 1080), spp = (int)a.num("--spp", 2);
    double target = 1.0 / a.num("--fps", 30), limit = a.num("--seconds", 1e9);
    std::printf("composing...\n");
    Track sound = composeScore();
    Projector p(W, H, 1024);
    p.adaptive(spp, 1.f);
    Screen screen(W, H, a.num("--full", 1) != 0, sound);
    std::vector<std::uint8_t> px((size_t)W * H * 3);
    int step = 5;                                   // of 12: picture size relative to W x H
    double smoothed = target, total = 0, start = seconds();
    int frames = 0;
    uint n = 0;
    while (screen.pump() && seconds() - start < limit) {
        int w = W * step / 12 & ~1, h = H * step / 12 & ~1;
        p.resize(w, h);
        double t0 = seconds();
        p.frame((float)screen.clock(), (float)(target * 0.5), spp, n++, false, px.data());
        screen.show(px.data(), w, h);
        double dt = seconds() - t0;
        total += dt;
        frames++;
        smoothed += (dt - smoothed) * 0.15;
        if (n % 12 == 0) {
            if (smoothed > target * 1.15 && step > 3) step--;
            else if (smoothed < target * 0.70 && step < 12) step++;
        }
    }
    std::printf("%.1f fps, last size %d/12\n", frames / std::max(total, 1e-6), step);
    return 0;
}

int audio(const Args& a) { return writeWav(a.str("--out", "voyage.wav"), composeScore()) ? 0 : 2; }

}  // namespace

int main(int argc, char** argv) {
    Args a(argc, argv);
    if (a.cmd.empty() || a.cmd == "play") return play(a);
    if (a.cmd == "render") return render(a);
    if (a.cmd == "still") return stills(a);
    if (a.cmd == "audio") return audio(a);
    std::printf(
        "voyage [play]  [--w W --h H --spp N --fps N --full 0|1]\n"
        "voyage render  [--w W --h H --fps N --spp N --max N --tol X --mbit N --from S --to S --out FILE]\n"
        "voyage still   --t S [--to S --step S --w W --h H --spp N --out PREFIX]\n"
        "voyage audio   [--out FILE.wav]\n");
    return 1;
}
