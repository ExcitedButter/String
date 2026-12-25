// M0 test: distance gradients of distance_gradient.cuh (math spec 4.2) and the plane TOI of
// plane_ccd.cuh (math spec 10.1).
//   PT in every closest-point region (interior, 3 edges, 3 vertices) and EE in every region
//   (3 x 3 endpoint/interior combinations) and parallel edges: analytic gradient vs central
//   finite differences (h = 1e-6, relative tolerance 1e-5), zero momentum (sum of the four
//   blocks), unit normal, device == host evaluation; the degenerate flag triggers at d ~ 0 with
//   a unit fallback normal. Parallel edges: FD along rigid edge translations (smooth
//   directions) and the frozen-weight upper-bound property for random perturbations.
#include <ccd/distance_gradient.cuh>
#include <ccd/plane_ccd.cuh>
#include <ccd/distance.cuh>
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

using cs::real;
using cs::real3;

namespace {

int g_failures = 0;
void check(bool ok, const char* what) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) ++g_failures;
}

struct Quad { real3 x[4]; };
struct GradOut { real d; real3 g[4]; real3 n; int degenerate; };

__global__ void k_pt_grad(const Quad* in, GradOut* out, int n) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    GradOut o;
    bool deg = false;
    cs::pt_distance_gradient(in[i].x[0], in[i].x[1], in[i].x[2], in[i].x[3], o.d, o.g, o.n, deg);
    o.degenerate = deg ? 1 : 0;
    out[i] = o;
}

__global__ void k_ee_grad(const Quad* in, GradOut* out, int n) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    GradOut o;
    bool deg = false;
    cs::ee_distance_gradient(in[i].x[0], in[i].x[1], in[i].x[2], in[i].x[3], o.d, o.g, o.n, deg);
    o.degenerate = deg ? 1 : 0;
    out[i] = o;
}

GradOut host_pt(const Quad& q) {
    GradOut o; bool deg = false;
    cs::pt_distance_gradient(q.x[0], q.x[1], q.x[2], q.x[3], o.d, o.g, o.n, deg);
    o.degenerate = deg ? 1 : 0;
    return o;
}
GradOut host_ee(const Quad& q) {
    GradOut o; bool deg = false;
    cs::ee_distance_gradient(q.x[0], q.x[1], q.x[2], q.x[3], o.d, o.g, o.n, deg);
    o.degenerate = deg ? 1 : 0;
    return o;
}

real dist_pt(const Quad& q) { return std::sqrt(cs::vertex_triangle_distance_square(q.x[0], q.x[1], q.x[2], q.x[3])); }
real dist_ee(const Quad& q) { return std::sqrt(cs::edge_edge_distance_square(q.x[0], q.x[1], q.x[2], q.x[3])); }

real& comp(real3& v, int axis) { return axis == 0 ? v.x : (axis == 1 ? v.y : v.z); }
real compc(const real3& v, int axis) { return axis == 0 ? v.x : (axis == 1 ? v.y : v.z); }

struct Rng {
    std::mt19937_64 g;
    std::uniform_real_distribution<double> u{0.0, 1.0};
    std::normal_distribution<double> nrm{0.0, 1.0};
    explicit Rng(uint64_t seed) : g(seed) {}
    real uni(real a, real b) { return a + (b - a) * static_cast<real>(u(g)); }
    real3 dir() {
        real3 v;
        do { v = cs::make_real3(static_cast<real>(nrm(g)), static_cast<real>(nrm(g)), static_cast<real>(nrm(g))); } while (length(v) < static_cast<real>(1e-3));
        return v / length(v);
    }
    real3 box(real h) { return cs::make_real3(uni(-h, h), uni(-h, h), uni(-h, h)); }
};

constexpr real kH = static_cast<real>(1e-6);
constexpr real kRelTol = static_cast<real>(1e-5);

// central finite differences of dist() w.r.t. every coordinate vs the analytic gradient
template<typename Dist>
bool fd_matches(const Quad& q, const GradOut& o, Dist dist, real* worst = nullptr) {
    real max_err = 0, max_g = 0;
    for (int v = 0; v < 4; ++v) {
        for (int axis = 0; axis < 3; ++axis) {
            Quad qp = q, qm = q;
            comp(qp.x[v], axis) += kH;
            comp(qm.x[v], axis) -= kH;
            const real fd = (dist(qp) - dist(qm)) / (2 * kH);
            const real an = compc(o.g[v], axis);
            max_err = std::max(max_err, std::fabs(fd - an));
            max_g = std::max(max_g, std::fabs(an));
        }
    }
    if (worst) *worst = max_err;
    return max_err <= kRelTol * std::max(static_cast<real>(1), max_g);
}

bool momentum_zero(const GradOut& o) {
    const real3 s = o.g[0] + o.g[1] + o.g[2] + o.g[3];
    return length(s) <= static_cast<real>(1e-12);
}

bool unit_normal(const GradOut& o) { return std::fabs(length(o.n) - 1) <= static_cast<real>(1e-12); }

bool same_result(const GradOut& a, const GradOut& b) {
    if (a.degenerate != b.degenerate) return false;
    if (std::fabs(a.d - b.d) > static_cast<real>(1e-12)) return false;
    if (length(a.n - b.n) > static_cast<real>(1e-12)) return false;
    for (int v = 0; v < 4; ++v)
        if (length(a.g[v] - b.g[v]) > static_cast<real>(1e-12)) return false;
    return true;
}

// ------------------------------------------------------------------ PT region constructors
// region: 0 interior, 1..3 edge (01, 12, 20), 4..6 vertex 0..2
const char* kPtRegion[7] = {"interior", "edge 01", "edge 12", "edge 20", "vertex 0", "vertex 1", "vertex 2"};

void random_triangle(Rng& r, real3* t) {
    do {
        t[0] = r.box(static_cast<real>(0.5));
        t[1] = t[0] + r.dir() * r.uni(static_cast<real>(0.5), static_cast<real>(1.5));
        t[2] = t[0] + r.dir() * r.uni(static_cast<real>(0.5), static_cast<real>(1.5));
    } while (length(cross(t[1] - t[0], t[2] - t[0])) < static_cast<real>(0.2));
}

real nonzero_height(Rng& r) {
    const real h = r.uni(static_cast<real>(0.05), static_cast<real>(1));
    return (r.u(r.g) < 0.5) ? -h : h;
}

Quad pt_case(Rng& r, int region) {
    Quad q;
    real3 t[3];
    random_triangle(r, t);
    const real3 N = normalize(cross(t[1] - t[0], t[2] - t[0]));
    real3 p;
    if (region == 0) {
        const real a = r.uni(static_cast<real>(0.15), static_cast<real>(0.7));
        const real b = r.uni(static_cast<real>(0.15), static_cast<real>(0.85) - a);
        p = t[0] + a * (t[1] - t[0]) + b * (t[2] - t[0]) + N * nonzero_height(r);
    } else if (region <= 3) {
        const int i = region - 1, j = (i + 1) % 3, k = (i + 2) % 3;
        const real3 e = t[j] - t[i];
        real3 m = normalize(cross(e, N));
        if (dot(m, t[k] - t[i]) > 0) m = -m;   // outward, away from the third vertex
        p = t[i] + r.uni(static_cast<real>(0.15), static_cast<real>(0.85)) * e + m * r.uni(static_cast<real>(0.05), static_cast<real>(1)) + N * nonzero_height(r);
    } else {
        const int i = region - 4, j = (i + 1) % 3, k = (i + 2) % 3;
        const real3 w = -normalize(normalize(t[j] - t[i]) + normalize(t[k] - t[i]));
        p = t[i] + w * r.uni(static_cast<real>(0.05), static_cast<real>(1)) + N * nonzero_height(r);
    }
    q.x[0] = p; q.x[1] = t[0]; q.x[2] = t[1]; q.x[3] = t[2];
    return q;
}

// classify the closest-point region from the barycentric weights of the query
int pt_region_of(const Quad& q) {
    real u0, u1; real3 n;
    cs::vertex_triangle_distance_square(q.x[0], q.x[1], q.x[2], q.x[3], u0, u1, n);
    const real u2 = 1 - u0 - u1;
    const real w[3] = {u0, u1, u2};
    int zeros = 0, nz[3] = {0, 0, 0};
    for (int m = 0; m < 3; ++m) if (w[m] <= static_cast<real>(1e-9)) { ++zeros; nz[m] = 1; }
    if (zeros == 0) return 0;
    if (zeros == 1) { if (nz[2]) return 1; if (nz[0]) return 2; return 3; }   // edge 01 has w2 = 0, edge 12 has w0 = 0, edge 20 has w1 = 0
    if (!nz[0]) return 4;
    if (!nz[1]) return 5;
    return 6;
}

// ------------------------------------------------------------------ EE region constructors
// ra, rb in {0: endpoint 0, 1: interior, 2: endpoint 1}
Quad ee_case(Rng& r, int ra, int rb) {
    Quad q;
    for (;;) {
        const real3 a0 = r.box(static_cast<real>(0.5));
        const real3 ea = r.dir();
        const real La = r.uni(static_cast<real>(0.5), static_cast<real>(1.5));
        const real3 a1 = a0 + La * ea;
        const real sa = (ra == 0) ? 0 : (ra == 1 ? r.uni(static_cast<real>(0.15), static_cast<real>(0.85)) : 1);
        const real3 qa = a0 + sa * La * ea;
        real3 n;
        if (ra == 1) {
            n = normalize(cross(ea, r.dir()));
        } else {
            do { n = r.dir(); } while ((ra == 0) ? dot(n, ea) < static_cast<real>(0.2) : dot(n, ea) > static_cast<real>(-0.2));
        }
        const real d = r.uni(static_cast<real>(0.05), static_cast<real>(1));
        const real3 qb = qa - d * n;   // n points from b toward a
        real3 eb;
        const real Lb = r.uni(static_cast<real>(0.5), static_cast<real>(1.5));
        const real sb = (rb == 0) ? 0 : (rb == 1 ? r.uni(static_cast<real>(0.15), static_cast<real>(0.85)) : 1);
        int tries = 0;
        bool ok = false;
        do {
            if (rb == 1) eb = normalize(cross(n, r.dir()));
            else eb = r.dir();
            const real dn = dot(n, eb);
            const bool voronoi_ok = (rb == 1) || (rb == 0 ? dn < static_cast<real>(-0.2) : dn > static_cast<real>(0.2));
            ok = voronoi_ok && std::fabs(dot(ea, eb)) < static_cast<real>(0.9);
        } while (!ok && ++tries < 100);
        if (!ok) continue;
        const real3 b0 = qb - sb * Lb * eb;
        const real3 b1 = b0 + Lb * eb;
        q.x[0] = a0; q.x[1] = a1; q.x[2] = b0; q.x[3] = b1;
        return q;
    }
}

// classify from the query parameters: returns (ra, rb)
void ee_region_of(const Quad& q, int& ra, int& rb) {
    real u0, v0; real3 n;
    cs::edge_edge_distance_square(q.x[0], q.x[1], q.x[2], q.x[3], u0, v0, n);
    // u0 = weight of a0: 1 -> endpoint a0, 0 -> endpoint a1
    const auto cls = [](real w) { return w >= 1 - static_cast<real>(1e-9) ? 0 : (w <= static_cast<real>(1e-9) ? 2 : 1); };
    ra = cls(u0);
    rb = cls(v0);
}

struct ParallelCase { Quad q; real d; };

ParallelCase parallel_ee_case(Rng& r) {
    Quad q;
    const real3 a0 = r.box(static_cast<real>(0.5));
    const real3 ea = r.dir();
    const real La = r.uni(static_cast<real>(0.5), static_cast<real>(1.5));
    const real Lb = r.uni(static_cast<real>(0.5), static_cast<real>(1.5));
    const real3 n = normalize(cross(ea, r.dir()));
    const real d = r.uni(static_cast<real>(0.1), static_cast<real>(1));
    const real shift = r.uni(-static_cast<real>(0.4) * Lb, static_cast<real>(0.4) * La);   // partial overlap
    q.x[0] = a0; q.x[1] = a0 + La * ea;
    q.x[2] = a0 + shift * ea - d * n; q.x[3] = q.x[2] + Lb * ea;
    return ParallelCase{q, d};
}

// FD along a rigid translation of the vertex set `which` (bitmask) in direction e
template<typename Dist>
real translation_fd(const Quad& q, int which, const real3& e, Dist dist) {
    Quad qp = q, qm = q;
    for (int v = 0; v < 4; ++v) if (which & (1 << v)) { qp.x[v] += kH * e; qm.x[v] -= kH * e; }
    return (dist(qp) - dist(qm)) / (2 * kH);
}

} // namespace

int main() {
    Rng rng(4242ull);
    const int per_region = 25;

    // ---------------------------------------------------------------- PT: build cases, run on device
    std::vector<Quad> pt_cases;
    std::vector<int> pt_expected;
    for (int region = 0; region < 7; ++region)
        for (int k = 0; k < per_region; ++k) { pt_cases.push_back(pt_case(rng, region)); pt_expected.push_back(region); }
    // degenerate and near-degenerate PT configurations
    {
        real3 t[3];
        random_triangle(rng, t);
        const real3 N = normalize(cross(t[1] - t[0], t[2] - t[0]));
        const real3 c = t[0] + static_cast<real>(0.3) * (t[1] - t[0]) + static_cast<real>(0.4) * (t[2] - t[0]);
        Quad on_plane{{c, t[0], t[1], t[2]}};
        Quad above{{c + N * static_cast<real>(1e-13), t[0], t[1], t[2]}};
        Quad below{{c - N * static_cast<real>(1e-13), t[0], t[1], t[2]}};
        Quad tiny{{c + N * static_cast<real>(1e-9), t[0], t[1], t[2]}};
        Quad on_vertex{{t[1], t[0], t[1], t[2]}};
        pt_cases.push_back(on_plane); pt_expected.push_back(-1);
        pt_cases.push_back(above); pt_expected.push_back(-2);
        pt_cases.push_back(below); pt_expected.push_back(-3);
        pt_cases.push_back(tiny); pt_expected.push_back(-4);
        pt_cases.push_back(on_vertex); pt_expected.push_back(-5);
    }
    const int n_pt = int(pt_cases.size());
    std::vector<GradOut> pt_dev(n_pt);
    {
        Quad* d_in = nullptr; GradOut* d_out = nullptr;
        cudaMalloc(&d_in, n_pt * sizeof(Quad)); cudaMalloc(&d_out, n_pt * sizeof(GradOut));
        cudaMemcpy(d_in, pt_cases.data(), n_pt * sizeof(Quad), cudaMemcpyHostToDevice);
        k_pt_grad<<<(n_pt + 127) / 128, 128>>>(d_in, d_out, n_pt);
        check(cudaDeviceSynchronize() == cudaSuccess, "PT gradient kernel ran");
        cudaMemcpy(pt_dev.data(), d_out, n_pt * sizeof(GradOut), cudaMemcpyDeviceToHost);
        cudaFree(d_in); cudaFree(d_out);
    }

    {
        int region_ok = 0, fd_ok = 0, mom_ok = 0, unit_ok = 0, dev_ok = 0, nondeg = 0, d_ok = 0, smooth = 0;
        real worst = 0;
        for (int i = 0; i < n_pt; ++i) {
            if (pt_expected[i] < 0) continue;
            ++smooth;
            const GradOut& o = pt_dev[i];
            if (pt_region_of(pt_cases[i]) == pt_expected[i]) ++region_ok;
            real w = 0;
            if (fd_matches(pt_cases[i], o, dist_pt, &w)) ++fd_ok;
            worst = std::max(worst, w);
            if (momentum_zero(o)) ++mom_ok;
            if (unit_normal(o)) ++unit_ok;
            if (same_result(o, host_pt(pt_cases[i]))) ++dev_ok;
            if (!o.degenerate) ++nondeg;
            if (std::fabs(o.d - dist_pt(pt_cases[i])) <= static_cast<real>(1e-12)) ++d_ok;
        }
        std::printf("  PT: %d smooth cases over 7 regions, worst FD error %.3e\n", smooth, double(worst));
        check(region_ok == smooth, "PT cases land in the intended closest-point region (interior, 3 edges, 3 vertices)");
        check(fd_ok == smooth, "PT analytic gradient == central finite differences (rel 1e-5)");
        check(mom_ok == smooth, "PT gradient blocks sum to zero");
        check(unit_ok == smooth, "PT normal is unit");
        check(nondeg == smooth, "PT separated cases are not flagged degenerate");
        check(d_ok == smooth, "PT distance equals sqrt of the query's squared distance");
        check(dev_ok == smooth, "PT device evaluation == host evaluation");
        // degenerate configurations
        const GradOut& on_plane = pt_dev[n_pt - 5];
        const GradOut& above = pt_dev[n_pt - 4];
        const GradOut& below = pt_dev[n_pt - 3];
        const GradOut& tiny = pt_dev[n_pt - 2];
        const GradOut& on_vertex = pt_dev[n_pt - 1];
        const Quad& q0 = pt_cases[n_pt - 5];
        const real3 N = normalize(cross(q0.x[2] - q0.x[1], q0.x[3] - q0.x[1]));
        std::printf("  PT on-plane: degenerate=%d d=%.3e |n|=%.15f n.N=%.15f |sum g|=%.3e\n", on_plane.degenerate, double(on_plane.d), double(length(on_plane.n)), double(dot(on_plane.n, N)),
                    double(length(on_plane.g[0] + on_plane.g[1] + on_plane.g[2] + on_plane.g[3])));
        check(on_plane.degenerate && unit_normal(on_plane) && std::fabs(std::fabs(dot(on_plane.n, N)) - 1) < static_cast<real>(1e-12) && momentum_zero(on_plane),
              "PT degenerate: p on the triangle -> flag set, n = +-triangle normal, momentum zero");
        check(above.degenerate && dot(above.n, N) > static_cast<real>(0.999999), "PT degenerate: p 1e-13 above -> normal oriented toward p");
        check(below.degenerate && dot(below.n, N) < -static_cast<real>(0.999999), "PT degenerate: p 1e-13 below -> normal oriented toward p");
        check(!tiny.degenerate && dot(tiny.n, N) > static_cast<real>(0.999999) && std::fabs(tiny.d - static_cast<real>(1e-9)) < static_cast<real>(1e-15),
              "PT d = 1e-9 is not degenerate and keeps the closest-point normal");
        check(on_vertex.degenerate && unit_normal(on_vertex) && momentum_zero(on_vertex) && length(on_vertex.g[0] + on_vertex.g[2]) < static_cast<real>(1e-12),
              "PT degenerate: p on a vertex -> flag set, weights put the whole reaction on that vertex");
    }

    // ---------------------------------------------------------------- EE
    std::vector<Quad> ee_cases;
    std::vector<int> ee_ra, ee_rb;
    for (int ra = 0; ra < 3; ++ra)
        for (int rb = 0; rb < 3; ++rb)
            for (int k = 0; k < per_region; ++k) { ee_cases.push_back(ee_case(rng, ra, rb)); ee_ra.push_back(ra); ee_rb.push_back(rb); }
    const int n_ee_smooth = int(ee_cases.size());
    std::vector<ParallelCase> par_cases;
    for (int k = 0; k < per_region; ++k) par_cases.push_back(parallel_ee_case(rng));
    for (const ParallelCase& pc : par_cases) { ee_cases.push_back(pc.q); ee_ra.push_back(-1); ee_rb.push_back(-1); }
    // degenerate EE
    const Quad crossing{{cs::make_real3(-1, 0, 0), cs::make_real3(1, 0, 0), cs::make_real3(0, -1, 0), cs::make_real3(0, 1, 0)}};
    const Quad collinear{{cs::make_real3(0, 0, 0), cs::make_real3(1, 0, 0), cs::make_real3(static_cast<real>(0.5), 0, 0), cs::make_real3(static_cast<real>(1.5), 0, 0)}};
    const Quad touching{{cs::make_real3(0, 0, 0), cs::make_real3(1, 0, 0), cs::make_real3(1, 0, 0), cs::make_real3(1, 1, 0)}};
    ee_cases.push_back(crossing); ee_ra.push_back(-2); ee_rb.push_back(-2);
    ee_cases.push_back(collinear); ee_ra.push_back(-3); ee_rb.push_back(-3);
    ee_cases.push_back(touching); ee_ra.push_back(-4); ee_rb.push_back(-4);
    const int n_ee = int(ee_cases.size());
    std::vector<GradOut> ee_dev(n_ee);
    {
        Quad* d_in = nullptr; GradOut* d_out = nullptr;
        cudaMalloc(&d_in, n_ee * sizeof(Quad)); cudaMalloc(&d_out, n_ee * sizeof(GradOut));
        cudaMemcpy(d_in, ee_cases.data(), n_ee * sizeof(Quad), cudaMemcpyHostToDevice);
        k_ee_grad<<<(n_ee + 127) / 128, 128>>>(d_in, d_out, n_ee);
        check(cudaDeviceSynchronize() == cudaSuccess, "EE gradient kernel ran");
        cudaMemcpy(ee_dev.data(), d_out, n_ee * sizeof(GradOut), cudaMemcpyDeviceToHost);
        cudaFree(d_in); cudaFree(d_out);
    }
    {
        int region_ok = 0, fd_ok = 0, mom_ok = 0, unit_ok = 0, dev_ok = 0, nondeg = 0, d_ok = 0;
        int covered[3][3] = {{0}};
        real worst = 0;
        for (int i = 0; i < n_ee_smooth; ++i) {
            const GradOut& o = ee_dev[i];
            int ra, rb;
            ee_region_of(ee_cases[i], ra, rb);
            if (ra == ee_ra[i] && rb == ee_rb[i]) { ++region_ok; covered[ra][rb] = 1; }
            real w = 0;
            if (fd_matches(ee_cases[i], o, dist_ee, &w)) ++fd_ok;
            worst = std::max(worst, w);
            if (momentum_zero(o)) ++mom_ok;
            if (unit_normal(o)) ++unit_ok;
            if (same_result(o, host_ee(ee_cases[i]))) ++dev_ok;
            if (!o.degenerate) ++nondeg;
            if (std::fabs(o.d - dist_ee(ee_cases[i])) <= static_cast<real>(1e-12)) ++d_ok;
        }
        int ncov = 0;
        for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) ncov += covered[a][b];
        std::printf("  EE: %d smooth cases over 9 regions (%d covered), worst FD error %.3e\n", n_ee_smooth, ncov, double(worst));
        check(region_ok == n_ee_smooth && ncov == 9, "EE cases land in the intended closest-point region (all 9 endpoint/interior combinations)");
        check(fd_ok == n_ee_smooth, "EE analytic gradient == central finite differences (rel 1e-5)");
        check(mom_ok == n_ee_smooth, "EE gradient blocks sum to zero");
        check(unit_ok == n_ee_smooth, "EE normal is unit");
        check(nondeg == n_ee_smooth, "EE separated cases are not flagged degenerate");
        check(d_ok == n_ee_smooth, "EE distance equals sqrt of the query's squared distance");
        check(dev_ok == n_ee_smooth, "EE device evaluation == host evaluation");

        // parallel edges: smooth directions (rigid translations) and the upper-bound property
        int par_ok = 0, par_fd_ok = 0, par_ub_ok = 0;
        for (int k = 0; k < int(par_cases.size()); ++k) {
            const Quad& q = par_cases[k].q;
            const GradOut& o = ee_dev[n_ee_smooth + k];
            const GradOut h = host_ee(q);
            const real3 ea = normalize(q.x[1] - q.x[0]);
            // the closest pair is not unique for parallel edges, so only d, n (and the momentum)
            // are compared between device and host; the weights may legitimately differ.
            const bool basic = !o.degenerate && unit_normal(o) && momentum_zero(o) && std::fabs(dot(o.n, ea)) < static_cast<real>(1e-9)
                               && std::fabs(o.d - par_cases[k].d) <= static_cast<real>(1e-12)
                               && std::fabs(o.d - h.d) <= static_cast<real>(1e-12) && length(o.n - h.n) <= static_cast<real>(1e-12);
            if (basic) ++par_ok;
            else
                std::printf("  parallel case %d: degenerate=%d |n|=%.12f mom=%.3e n.ea=%.3e d=%.12f constructed=%.12f host d=%.12f |n_dev-n_host|=%.3e\n", k, o.degenerate,
                            double(length(o.n)), double(length(o.g[0] + o.g[1] + o.g[2] + o.g[3])), double(dot(o.n, ea)), double(o.d),
                            double(par_cases[k].d), double(h.d), double(length(o.n - h.n)));
            bool fd_all = true;
            for (int axis = 0; axis < 3; ++axis) {
                real3 e = cs::make_real3(0, 0, 0);
                comp(e, axis) = 1;
                const real fd_b = translation_fd(q, (1 << 2) | (1 << 3), e, dist_ee);
                const real fd_a = translation_fd(q, (1 << 0) | (1 << 1), e, dist_ee);
                if (std::fabs(fd_b - dot(o.g[2] + o.g[3], e)) > kRelTol) fd_all = false;
                if (std::fabs(fd_a - dot(o.g[0] + o.g[1], e)) > kRelTol) fd_all = false;
            }
            if (fd_all) ++par_fd_ok;
            bool ub_all = true;
            for (int trial = 0; trial < 20; ++trial) {
                Quad qp = q;
                real lin = 0;
                for (int v = 0; v < 4; ++v) {
                    const real3 dv = rng.dir() * static_cast<real>(1e-4);
                    qp.x[v] += dv;
                    lin += dot(o.g[v], dv);
                }
                // frozen-weight distance is an upper bound of the true distance, tangent at q
                if (dist_ee(qp) > o.d + lin + static_cast<real>(1e-6)) ub_all = false;
            }
            if (ub_all) ++par_ub_ok;
        }
        check(par_ok == int(par_cases.size()), "EE parallel edges: exact separation, unit normal orthogonal to the edges, momentum zero, device == host (d, n)");
        check(par_fd_ok == int(par_cases.size()), "EE parallel edges: gradient == FD along rigid edge translations");
        check(par_ub_ok == int(par_cases.size()), "EE parallel edges: frozen-weight linearization bounds the true distance from above");

        const GradOut& cr = ee_dev[n_ee - 3];
        const GradOut& col = ee_dev[n_ee - 2];
        const GradOut& tch = ee_dev[n_ee - 1];
        check(cr.degenerate && unit_normal(cr) && std::fabs(std::fabs(cr.n.z) - 1) < static_cast<real>(1e-12) && momentum_zero(cr),
              "EE degenerate: crossing edges -> flag set, n = +-normalize(ea x eb), momentum zero");
        check(col.degenerate && unit_normal(col) && std::fabs(col.n.x) < static_cast<real>(1e-12) && momentum_zero(col),
              "EE degenerate: collinear overlapping edges -> flag set, unit n orthogonal to the edges");
        check(tch.degenerate && unit_normal(tch) && momentum_zero(tch),
              "EE degenerate: edges touching at an endpoint -> flag set, unit n");
    }

    // ---------------------------------------------------------------- planes: gradient and TOI
    {
        int grad_ok = 0, toi_ok = 0;
        const int n_planes = 30;
        const real s = static_cast<real>(0.1);
        for (int k = 0; k < n_planes; ++k) {
            const real3 o = rng.box(1);
            const real3 n = rng.dir();
            const real3 p = rng.box(2);
            real d = 0;
            const real3 g = cs::plane_distance_gradient(p, o, n, d);
            bool ok = std::fabs(d - dot(n, p - o)) <= static_cast<real>(1e-12);
            for (int axis = 0; axis < 3; ++axis) {
                real3 pp = p, pm = p;
                comp(pp, axis) += kH; comp(pm, axis) -= kH;
                real dp, dm;
                cs::plane_distance_gradient(pp, o, n, dp);
                cs::plane_distance_gradient(pm, o, n, dm);
                if (std::fabs((dp - dm) / (2 * kH) - compc(g, axis)) > kRelTol) ok = false;
            }
            if (ok) ++grad_ok;

            // TOI: point at height h above the plane, moving down by v (plus a tangential part)
            const real h = rng.uni(static_cast<real>(0.2), static_cast<real>(2));
            const real v = rng.uni(static_cast<real>(0.1), static_cast<real>(5));
            const real xi = rng.uni(0, static_cast<real>(0.1) * h);
            const real3 tang = normalize(cross(n, rng.dir())) * rng.uni(0, 3);
            const real3 q = o + h * n;
            real toi = -1;
            const bool hit = cs::plane_toi(q, -v * n + tang, o, n, xi, s, toi);
            const real expected = std::min(static_cast<real>(1), (1 - s) * (h - xi) / v);
            bool tok = (hit == (expected < 1)) && std::fabs(toi - expected) <= static_cast<real>(1e-12);
            if (hit) {
                const real gap_at_toi = dot(n, q + toi * (-v * n + tang) - o) - xi;
                if (std::fabs(gap_at_toi - s * (h - xi)) > static_cast<real>(1e-12)) tok = false;
            }
            // moving away / tangential: no hit, toi = 1
            real t2 = -1, t3 = -1;
            if (cs::plane_toi(q, v * n + tang, o, n, xi, s, t2) || t2 != 1) tok = false;
            if (cs::plane_toi(q, tang, o, n, xi, s, t3) || t3 != 1) tok = false;
            // already inside the separation and approaching: toi = 0
            real t4 = -1;
            if (!cs::plane_toi(o + static_cast<real>(0.5) * xi * n, -v * n, o, n, xi, s, t4) || t4 != 0) {
                if (xi > 0) tok = false;
            }
            if (tok) ++toi_ok;
            else std::printf("  plane case %d: h=%.4f v=%.4f xi=%.4f hit=%d toi=%.12f expected=%.12f t2=%.3f t3=%.3f t4=%.3f\n", k, double(h), double(v), double(xi), hit, double(toi), double(expected), double(t2), double(t3), double(t4));
        }
        check(grad_ok == n_planes, "plane gradient == FD and d = n.(p - o)");
        check(toi_ok == n_planes, "plane_toi: closed form (1-s) g / (-n.dp), gap s*g at toi, no hit when separating/tangential, toi = 0 inside");
    }

    std::printf("test_distance_gradient: %s (%d failures)\n", g_failures ? "FAILED" : "OK", g_failures);
    return g_failures ? 1 : 0;
}
