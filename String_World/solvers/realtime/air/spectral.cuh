#pragma once
#include "axis.h"
#include <cuda_runtime.h>
#include <cublas_v2.h>
#include <string>
#define MAC_DEV __device__ __forceinline__
namespace mac {
inline void check(cudaError_t q, int line) {
    if (q) throw std::runtime_error("CUDA " + std::to_string(line) + " " + cudaGetErrorString(q));
}
inline void check(cublasStatus_t q, int line) {
    if (q) throw std::runtime_error("cuBLAS " + std::to_string(line) + " " + std::to_string(int(q)));
}
#define MAC_CK(x) ::mac::check((x), __LINE__)
template <typename T> struct Buffer {
    size_t n;
    T *data = nullptr;
    Buffer(size_t n) : n(n) { MAC_CK(cudaMalloc(&data, sizeof(T) * n)); }
    Buffer(const Buffer &) = delete;
    Buffer &operator=(const Buffer &) = delete;
    ~Buffer() { cudaFree(data); }
    void put(const T *v, size_t len = 0, size_t offset = 0) {
        MAC_CK(cudaMemcpy(data + offset, v, sizeof(T) * (len ? len : n), cudaMemcpyHostToDevice));
    }
    void get(T *v, size_t len = 0) {
        MAC_CK(cudaMemcpy(v, data, sizeof(T) * (len ? len : n), cudaMemcpyDeviceToHost));
    }
    void zero(cudaStream_t s = nullptr) { MAC_CK(cudaMemsetAsync(data, 0, n * sizeof(T), s)); }
};
struct Grid {
    const Axis *x, *y, *z;
    MAC_DEV const Axis &axis(int a) const { return *(a == 0 ? x : a == 1 ? y : z); }
};
struct Location {
    const Axis *a[3];
    Grid g;
};
struct Bank {
    int n, k;
    std::vector<Axis> host;
    Buffer<Axis> gpu;
    Buffer<double> fm;
    explicit Bank(int dim)
        : n(dim == 0   ? X
            : dim == 1 ? Y
                       : Z),
          k((dim == 0   ? 448
             : dim == 1 ? 256
                        : 128) /
                S +
            1),
          host(k), gpu(k), fm(2 * n * n * k) {
        for (int v = 0; v < k; v++) {
            HostAxis p(dim, v * S);
            Axis &a = host[v];
            a = p.a;
            int j = 2 * v * n * n;
            a.fw = fm.data + j;
            a.bw = fm.data + j + n * n;
            fm.put(p.fw.data(), n * n, j);
            fm.put(p.bw.data(), n * n, j + n * n);
        }
        gpu.put(host.data());
    }
    int index(double u) const { return std::clamp(int(std::lround(u * D / S)), 0, k - 1); }
};
MAC_DEV static int idx(int x, int y, int z) {
    return x + X * (y + Y * z);
}
MAC_DEV static int id() {
    return int(blockIdx.x * blockDim.x + threadIdx.x);
}
MAC_DEV static int3 xyz(int k) {
    return make_int3(k % X, k / X % Y, k / (X * Y));
}
inline int nb(int n, int b = 256) {
    return (n + b - 1) / b;
}
static __global__ void divide(Grid g, double *a) {
    int j = id();
    if (j >= N) return;
    int3 r = xyz(j);
    a[j] /= g.x->lambda[r.x] + g.y->lambda[r.y] + g.z->lambda[r.z];
}
struct Spectral {
    Bank x{0}, y{1}, z{2};
    Buffer<double> b{N};
    cublasHandle_t h{};
    Spectral() { MAC_CK(cublasCreate(&h)); }
    ~Spectral() { cublasDestroy(h); }
    Location choose(double x0, double y0, double z0) const {
        int i = x.index(x0), j = y.index(y0), k = z.index(z0);
        return {{&x.host[i], &y.host[j], &z.host[k]}, {x.gpu.data + i, y.gpu.data + j, z.gpu.data + k}};
    }
    // p=M^(-1/2) U diag(1 / sum lambda) U^T M^(1/2) rhs.
    // A^T B rotates the transformed axis into the slow dimension.
    void solve(const Location &grid, double *p, cudaStream_t s = nullptr) {
        MAC_CK(cublasSetStream(h, s));
        double *v = p, *w = b.data;
        double one = 1., zero = 0.;
        for (int t = 0; t < 2; t++) {
            for (auto a : grid.a) {
                int n = a->n, m = N / n;
                MAC_CK(cublasDgemm(h, CUBLAS_OP_T, CUBLAS_OP_N, m, n, n, &one, v, n, t ? a->bw : a->fw, n, &zero,
                                   w, m));
                std::swap(v, w);
            }
            if (!t) divide<<<nb(N), 256, 0, s>>>(grid.g, v);
        }
    }
};
} // namespace mac
