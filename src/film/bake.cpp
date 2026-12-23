// Kernel-visible memory and the one-time bake of the galaxy.
#include "film/bake.hpp"

#include "scene/sky.hpp"

namespace vy {

#if defined(VOYAGE_CUDA) && defined(__CUDACC__)
void* devAlloc(size_t b) {
    void* p = nullptr;
    cudaCheck(cudaMalloc(&p, b), "alloc");
    cudaCheck(cudaMemset(p, 0, b), "clear");
    return p;
}
void devFree(void* p) { cudaFree(p); }
void devUpload(void* d, const void* s, size_t b) { cudaCheck(cudaMemcpy(d, s, b, cudaMemcpyHostToDevice), "upload"); }
void devDownload(void* d, const void* s, size_t b) { cudaCheck(cudaMemcpy(d, s, b, cudaMemcpyDeviceToHost), "download"); }
void devClear(void* d, size_t b) { cudaCheck(cudaMemset(d, 0, b), "clear"); }
#else
void* devAlloc(size_t b) { return std::calloc(1, b); }
void devFree(void* p) { std::free(p); }
void devUpload(void* d, const void* s, size_t b) { std::memcpy(d, s, b); }
void devDownload(void* d, const void* s, size_t b) { std::memcpy(d, s, b); }
void devClear(void* d, size_t b) { std::memset(d, 0, b); }
#endif

namespace {
struct GalaxyBake {
    vec4* out;
    int n;
    HD void operator()(int x, int y) const {
        int f = y / n, yy = y % n;
        vec3 c(0.f);
        for (int s = 0; s < 4; s++) {
            float u = (x + 0.25f + 0.5f * (s & 1)) / n * 2.f - 1.f;
            float v = (yy + 0.25f + 0.5f * (s >> 1)) / n * 2.f - 1.f;
            c += milkyWay(cubeDir(f, u, v));
        }
        out[(size_t)y * n + x] = vec4(c * 0.25f, 1.f);
    }
};
}  // namespace

void bakeGalaxy(vec4* out, int n) { parallelFor(n, n * 6, GalaxyBake{out, n}, 512); }

}  // namespace vy
