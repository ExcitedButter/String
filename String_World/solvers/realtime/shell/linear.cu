#include "common.cuh"
#include <cooperative_groups.h>
#ifdef COUPLED_SHELL
#include "block.cuh"
#endif
namespace rt {
namespace cg = cooperative_groups;
__global__ void clear_matrix(Matrix m, State st) {
    int b = blockIdx.x, i = threadIdx.x;
#ifdef COUPLED_SHELL
    if (i == 0) m.links[b] = (1ull << m.nb) - 1;
#else
    if (i == 0) m.links[b] = 1ull << b;
#endif
    if (i < WIDTH) {
        int v = b * m.group + i / 3;
        bool valid = (i < 3 * m.group && v < m.n);
        double a = (valid && !st.held[v]) ? st.mass[v] : 1.;

        if (valid && i % 3 == 0) m.g[v] = a * (st.x[v] - st.pred[v]);
    }
}
__global__ void scatter(Matrix m, State st) {
    int b = blockIdx.x / m.nb, k = blockIdx.x % m.nb;
    if (!(m.links[b] & (1ull << k))) return;
    int start = blockIdx.x * TILE;
    for (int i = threadIdx.x; i < TILE; i += blockDim.x) {
        Wide &a = m.hess[start + i];
        double x = a.extract();
        a = Wide{};
        if (b == k && i % 33 == 0) {
            int j = i / 33;
            int v = b * m.group + j / 3;
            bool valid = j < 3 * m.group && v < m.n;
            x += valid && !st.held[v] ? st.mass[v] : 1.;
            if (valid) {
                auto &g = m.grad[3 * v + j % 3];
                reinterpret_cast<double *>(m.g)[3 * v + j % 3] += g.extract();
                g = Wide{};
            }
        }
#ifdef COUPLED_SHELL
        int row = 3 * b * m.group + i / 32, col = 3 * k * m.group + i % 32;
        if (i / 32 < 3 * m.group && i % 32 < 3 * m.group && st.free(row / 3) && st.free(col / 3))
            x += m.added[row + 3 * m.n * col];
#endif
        m.a[start + i] = x;
    }
}
#ifndef COUPLED_SHELL
// One warp per row. Eliminate the independent padded diagonal tiles
// in parallel to form the block Jacobi preconditioner for this iterate.
__global__ void inverse(Matrix m, State st) {
    int b = blockIdx.x, i = threadIdx.x / 32, j = threadIdx.x % 32;
    double a = m.a[(b * m.nb + b) * TILE + 32 * i + j];
    __shared__ double u[32];
    for (int k = 0; k < 3 * m.group; ++k) {
        double s = __shfl_sync(0xffffffff, a, k);
        if (i == k) {
            if (j == k && (!(s > 0.) || !isfinite(s))) atomicExch(&st.out->failed, 1);
            a = (j == k ? 1. : a) / s;
            u[j] = a;
        }
        __syncthreads();
        if (i != k) a = (j == k ? 0. : a) - s * u[j];
        __syncthreads();
    }
    m.inv[b * TILE + i * 32 + j] = a;
}
DEV double global_dot(double x, double *p, cg::grid_group grid) {
    if (!threadIdx.x) p[blockIdx.x] = x;
    grid.sync();
    int j = threadIdx.x % 32;
    double s = j < gridDim.x ? p[j] : 0.;
    if (j + 32 < gridDim.x) s += p[j + 32];
    return warp_sum(s);
}

// Block Jacobi preconditioner and Chronopoulos–Gear CG, with one parallel
// reduction over both scalars. Each row holds a strip of each adjacent tile.
template <int L> struct Slice {
    static constexpr int K = 32 / L;
    double a[K];
    DEV void read(const double *v) {
#pragma unroll
        for (int k = 0; k < K; k++)
            a[k] = v[k * L];
    }
    DEV double dot(const double *v) const {
        double acc = 0.;
#pragma unroll
        for (int k = 0; k < K; k++)
            acc += v[k * L] * a[k];
        return acc;
    }
    DEV static double sum(double x) {
#pragma unroll
        for (int j = L / 2; j; j >>= 1)
            x += __shfl_xor_sync(0xffffffff, x, j);
        return x;
    }
};
template <int L> DEV double2 inner(double x, double y, double2 *tmp) {
#pragma unroll
    for (int j = L; j < 32; j *= 2) {
        x += __shfl_xor_sync(0xffffffff, x, j);
        y += __shfl_xor_sync(0xffffffff, y, j);
    }
    if (!(threadIdx.x % 32)) tmp[threadIdx.x / 32] = make_double2(x, y);
    __syncthreads();
    double2 g = tmp[threadIdx.x % L];
#pragma unroll
    for (int j = L / 2; j; j >>= 1) {
        g.x += __shfl_xor_sync(0xffffffff, g.x, j);
        g.y += __shfl_xor_sync(0xffffffff, g.y, j);
    }
    __syncthreads();
    return g;
}
template <int L> __global__ void __launch_bounds__(L * 32, 1) card_pcg(Matrix m, State st) {
    auto grid = cg::this_grid();
    int b = blockIdx.x, i = threadIdx.x / L, j = threadIdx.x % L;
    int v = b * m.group + i / 3;
    bool valid = (i < 3 * m.group && v < m.n);
    double g = valid && !st.held[v] ? -at(m.g[v], i % 3) : 0.;
    Slice<L> inv, d, a1, a2;
    int at0 = 32 * i + j;
    inv.read(m.inv + b * TILE + at0);
    d.read(m.a + (b * m.nb + b) * TILE + at0);
    Bits others = m.links[b] & ~(1ull << b);
    int l1 = __ffsll(others) - 1;
    others &= others - 1;
    int l2 = __ffsll(others) - 1;
    others &= others - 1;
    if (l1 >= 0) a1.read(m.a + (b * m.nb + l1) * TILE + at0);
    if (l2 >= 0) a2.read(m.a + (b * m.nb + l2) * TILE + at0);
    __shared__ double buf[32];
    __shared__ double2 tmp[L];
    double *pp = m.p;

    double r = g, x = 0., dir = 0., ad = 0., initial = 0., prev = 1., alpha = 1., ratio = 0.;
    int k = 0;
    for (;;) {
        if (!j) buf[i] = r;
        __syncthreads();
        double z = Slice<L>::sum(inv.dot(buf + j));
        if (!j) pp[32 * b + i] = z;
        grid.sync();
        double y = d.dot(pp + 32 * b + j);
        if (l1 >= 0) y += a1.dot(pp + 32 * l1 + j);
        if (l2 >= 0) y += a2.dot(pp + 32 * l2 + j);
        for (Bits links = others; links; links &= links - 1) {
            int l = __ffsll(links) - 1;
            Slice<L> a;
            a.read(m.a + (b * m.nb + l) * TILE + at0);
            y += a.dot(pp + 32 * l + j);
        }
        y = Slice<L>::sum(y);
        double2 local = inner<L>(r * z, y * z, tmp);
        double2 t = make_double2(0., 0.);
        {
            double2 *sum = reinterpret_cast<double2 *>(m.partial);
            if (!threadIdx.x) sum[b] = local;
            grid.sync();
            for (int f = threadIdx.x % 32; f < m.nb; f += 32) {
                double2 a = sum[f];
                t.x += a.x;
                t.y += a.y;
            }
        }
        double gamma = warp_sum(t.x), delta = warp_sum(t.y);
        if (!k) initial = gamma;
        ratio = initial > 0. ? gamma / initial : 0.;
        if (gamma <= st.rtol * initial || k >= st.pcg_max || !isfinite(gamma)) break;
        double beta = gamma / prev;
        alpha = gamma / (k == 0 ? delta : delta - gamma * beta / alpha);
        dir = z + beta * dir;
        ad = y + beta * ad;
        x += alpha * dir;
        r -= alpha * ad;
        prev = gamma;
        ++k;
    }
    if (!j && valid) reinterpret_cast<double *>(m.step)[3 * v + i % 3] = x;
    // Recompute b - A x to audit the recursive stopping test.
    if (!j) pp[32 * b + i] = x;
    grid.sync();
    double ax = 0.;
    for (Bits bits = m.links[b]; bits; bits &= bits - 1) {
        int l = __ffsll(bits) - 1;
        Slice<L> a;
        a.read(m.a + (b * m.nb + l) * TILE + at0);
        ax += a.dot(pp + 32 * l + j);
    }
    double residual = g - Slice<L>::sum(ax);
    if (!j) buf[i] = residual;
    __syncthreads();
    const double q = Slice<L>::sum(inv.dot(buf + j));
    double2 audit = inner<L>(residual * q, x * x, tmp);
    double actual = global_dot(audit.x, m.partial + 128, grid);
    double p2 = global_dot(audit.y, m.partial + 192, grid);
    if (initial > 0.) ratio = actual / initial;
    if (!b && !threadIdx.x) {
        Report &o = *st.out;
        o.p2 = p2;
        o.its += k;
        o.inner++;
        if (!isfinite(p2) || !isfinite(ratio) || !isfinite(initial) || initial < 0. || ratio < 0.) o.failed = 2;
        if (ratio > st.rtol) o.unconverged++;
        o.maxResidual = fmax(o.maxResidual, ratio);
    }
}

#endif
void LinSys::init(int n, int group, int *mask) {
    int nb = (n + group - 1) / group;
    if (nb > MAX_NB || 3 * group > WIDTH) throw std::runtime_error("outside block layout");
    int slots = 0;
#ifdef COUPLED_SHELL
    if (n != 168 || nb >= 64) throw std::runtime_error("expected the 168-vertex dart");
    CHECK(cudaOccupancyMaxActiveBlocksPerMultiprocessor(&slots, direct::eliminate<8>, 256, 0));
    dense.resize(512 * 512);
    rhs.resize(512);
    left.resize(512 * 512);
    right.resize(512 * 544);
    constexpr int required = 16 * 17;
#else
    CHECK(cudaOccupancyMaxActiveBlocksPerMultiprocessor(&slots, card_pcg<8>, 256, 0));
    int required = nb;
#endif
    int sm = 0;
    CHECK(cudaDeviceGetAttribute(&sm, cudaDevAttrMultiProcessorCount, 0));
    if (slots * sm < required) throw std::runtime_error("insufficient cooperative grid capacity");
    a.resize(nb * nb * TILE);
    a.zero();
    inv.resize(nb * TILE);
    p.resize(nb * WIDTH);
    partial.resize(256);
    links.resize(nb);
    links.zero();
    g.resize(n);
    step.resize(n);
    step.zero();
    hess.resize(nb * nb * TILE);
    hess.zero();
    grad.resize(n * 3);
    grad.zero();
    m = Matrix{nb,           group, n,        a.data(),    inv.data(),  p.data(),    partial.data(),
               links.data(), mask,  g.data(), step.data(), hess.data(), grad.data(), nullptr};
}
void LinSys::start(State st, cudaStream_t stream) {
    m.error = &st.out->failed;
    clear_matrix<<<m.nb, 256, 0, stream>>>(m, st);
}
void LinSys::solve(State st, cudaStream_t stream) {
    scatter<<<m.nb * m.nb, 128, 0, stream>>>(m, st);
#ifdef COUPLED_SHELL
    double *A = dense.data(), *b = rhs.data(), *l = left.data(), *r = right.data();
    prepare_factor<<<1024, 256, 0, stream>>>(m, 512, A, b);
    void *args[] = {&A, &b, &l, &r};
    CHECK(cudaLaunchCooperativeKernel((void *)direct::eliminate<8>, dim3(16, 17), dim3(256), args, 0, stream));
    residual_factor<<<blocks(3 * m.n * 32), 128, 0, stream>>>(m, st, b);
    factor_step<<<1, 1024, 0, stream>>>(m, st, b);
#else
    inverse<<<m.nb, 1024, 0, stream>>>(m, st);
    void *args[] = {&m, &st};

    CHECK(cudaLaunchCooperativeKernel((void *)card_pcg<8>, dim3(m.nb), dim3(256), args, 0, stream));
#endif
}
} // namespace rt
