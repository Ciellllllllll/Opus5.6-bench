// One loop, two machines: parallelFor runs a plain C++ functor either on the GPU
// (when this file is compiled by nvcc) or across all CPU threads.
#pragma once
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "core/math.hpp"

#if defined(VOYAGE_CUDA) && defined(__CUDACC__)
#include <cuda_runtime.h>
#else
#include <atomic>
#include <thread>
#include <vector>
#endif

namespace vy {

// Memory that the kernels can see. Implemented in film/bake.cpp.
void* devAlloc(size_t bytes);
void devFree(void* p);
void devUpload(void* dst, const void* hostSrc, size_t bytes);
void devDownload(void* hostDst, const void* src, size_t bytes);
void devClear(void* dst, size_t bytes);

template <class T>
struct Buffer {
    T* p = nullptr;
    size_t n = 0;
    Buffer() = default;
    Buffer(const Buffer&) = delete;
    Buffer& operator=(const Buffer&) = delete;
    ~Buffer() { if (p) devFree(p); }
    void resize(size_t m) {
        if (m == n) return;
        if (p) devFree(p);
        n = m;
        p = m ? (T*)devAlloc(m * sizeof(T)) : nullptr;
    }
    void clear() { devClear(p, n * sizeof(T)); }
};

#if defined(VOYAGE_CUDA) && defined(__CUDACC__)

inline void cudaCheck(cudaError_t e, const char* what) {
    if (e != cudaSuccess) {
        std::fprintf(stderr, "CUDA error in %s: %s\n", what, cudaGetErrorString(e));
        std::exit(3);
    }
}

template <class F>
__global__ void kernel2D(F f, int x0, int y0, int w, int h) {
    int x = (int)(blockIdx.x * blockDim.x + threadIdx.x);
    int y = (int)(blockIdx.y * blockDim.y + threadIdx.y);
    if (x < w && y < h) f(x0 + x, y0 + y);
}

/// Runs f(x,y) for every pixel. Work is cut into tiles so that the desktop stays responsive.
template <class F>
void parallelFor(int w, int h, const F& f, int tile = 0) {
    if (tile <= 0) tile = 1 << 20;
    for (int y = 0; y < h; y += tile)
        for (int x = 0; x < w; x += tile) {
            int tw = mini(tile, w - x), th = mini(tile, h - y);
            dim3 grid((tw + 7) / 8, (th + 7) / 8), block(8, 8);
            kernel2D<<<grid, block>>>(f, x, y, tw, th);
            if (tile < (1 << 20)) cudaCheck(cudaDeviceSynchronize(), "tile");
        }
    cudaCheck(cudaDeviceSynchronize(), "parallelFor");
}

#else

template <class F>
void parallelFor(int w, int h, const F& f, int = 0) {
    std::atomic<int> row{0};
    unsigned n = std::thread::hardware_concurrency();
    if (n == 0) n = 4;
    std::vector<std::thread> pool;
    for (unsigned i = 0; i < n; i++)
        pool.emplace_back([&] {
            for (int y; (y = row.fetch_add(1)) < h;)
                for (int x = 0; x < w; x++) f(x, y);
        });
    for (auto& t : pool) t.join();
}

#endif

}  // namespace vy
