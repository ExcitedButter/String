// S7 phase 2 Task 6 (spec 7.2's host factorization; P3 for the upload). Scenes: the V4 sheet's shell (v4_sigma_55_k8.json's bodies, no
// air) and the plane (launch_e4.json's bodies, no air), each with the wall term enabled on all its cloth triangles (K_t = m_t I over the
// slots, n_t the triangle's normal at x0, targets 0) and h = 1.28205e-4 s (set_step, set_time_based).
// (a) the P pattern: symmetric; every BSR pair and every hinge's 16 pairs present; "P pattern: N vertices, M pairs (B membrane, H hinge
//     only)"; the plane's hinges equal BendingSystem's n_hinges.
// (b) the assembly: after one solve, debug_factor_sources(), a sample, a swap: debug_assembled equals the test's own assembly of the same
//     downloads (the BSR blocks, the extra diagonal, h2 c_h g_a g_b^T for a != b, (K_t)_jl n n^T for j != l, the held rows' off-diagonal
//     blocks dropped; summed in another order) entry by entry to 1e-13 of the largest |entry|, and covers the same (i, j) set.
// (c) the factor as a solve: 5 random r (fixed seed): debug_host_solve's z against Eigen's SimplicialLLT<Lower, AMDOrdering> on (b)'s
//     entries (an independent ordering): max |dz| / max |z| <= 1e-10; max |A_P z - r| / max |r| <= 1e-12.
// (d) the upload stream does not block (P3): a kernel on the upload stream spins until a device flag is set or 0.5 s pass (clock64;
//     well under Windows' 2 s TDR limit), recording which; a kernel on the legacy stream launched after it sets the flag, its launch
//     flushed at once by cudaStreamQuery(0) so that WDDM's batching cannot hold the setter back; the spin saw the flag (a blocking
//     stream would have ordered the setter behind the spinner and timed out).
// (e) the ordering of the upload: debug_pad_upload(64 MB) queued before the upload; after swap(), a checksum kernel on the PCG's stream
//     (a blocking stream, as Pcg::stream()) over U's and L's values in use equals the host's checksum of the worker's L; debug_download
//     equals the worker's values bit for bit.
// (f) the worker's lifetime and errors: (i) debug_hold_worker(true), a sample, the ShellFactor destroyed: returns within 2 s; (ii)
//     debug_fail_next(2): swap() throws std::runtime_error naming the step and "bad allocation", the next sample swaps; (iii)
//     debug_fail_next(1): swap() returns false, serial() unchanged, stats().failures 1, the previous factor in use.
// (g) the plane's numbers: symbolic_text printed; nnz(chosen) <= 8 M asserted; 5 samples at 5 successive steps swapped: the worker's
//     assemble, factorize and upload ms (min, median, max) and the waits printed. (The record for the measurements' section 3.)
// How the cases are run, beyond the plan's lines (the implementer's choices, named in the report): (a)-(c) on both scenes; (d)-(f) on
// the V4 sheet (the cheaper scene), (g) on the plane. On the V4 sheet (b) also exercises what K_t = m_t I and a scene without held
// vertices leave untested: its walls' K_t carry off-diagonals m_t / 4 (the j != l blocks non-zero) and the job's held mask marks every
// tenth free vertex (the held rows' dropped blocks); the plane runs the plan's K_t = m_t I and its own held mask. (a) also checks both
// orderings are permutations, the dissection tree's postorder, and AMD's fill against Eigen's own SimplicialLLT<AMDOrdering> on the same
// scalar pattern (the direction of AMDOrdering's permutation). (d) bounds the spin by %globaltimer (nanoseconds) instead of clock64: an
// SM's clock may idle far below the attribute's rate, and 0.5 s of cycles at such a clock could pass the 2 s TDR limit; both kernels are
// loaded before it (cudaFuncGetAttributes: under CUDA's lazy module loading a kernel's first launch waited for the running spinner on
// this machine, whatever its stream); beside the case a control (the spin on a blocking stream: the setter ordered behind it, timed out)
// and a baseline (two non-blocking streams) are asserted. (e) fills both value buffers first (two jobs) and pads the third, whose buffer
// held the first job's (different) values; its checksum must differ from them. The checksums are wrapping sums of the values' bit
// patterns (order-free: L's buffer holds U's values transposed). (f) adds (iv): a wall triangle pairing vertices outside the P pattern
// is refused at the swap with a std::logic_error naming the triangle (the contract's build_p_pattern), the factor in use kept.
// S7 phase 2 Task 7 (folds-t7.md F2, R1-R5; the plan's Step 1):
// (c) the residual max |A_P z - r| / max |r| with each row's sum compensated (Neumaier's sum in long double of exact products, TwoProduct
//     by fma; R4: a plain-double row sum of up to 15 entries with cancellation sat at 0.93 of the bound on the plane). The controller's
//     ruling of 2026-10-27 (the plan's 1e-12 a guess two correct solves straddle: AMD 0.93e-12, ND 1.44e-12 on the plane): the factor's
//     residual <= 3 x the same residual of the reference solve (Eigen's SimplicialLLT<Lower, AMDOrdering> on (b)'s entries), with the
//     ceiling 1e-10; both printed with their ratio.
// (e) three orderings of the upload, each shown failing its mutation in Task 7's report: the swap's cudaStreamWaitEvent(stream, ready)
//     by a 200 ms spin queued on the upload stream before the upload (debug_spin_upload: a reader on the PCG's stream without the wait
//     reads the buffer's previous factor); the upload's cudaStreamWaitEvent(upload, retired) by a 40 ms reader of the buffer in use on
//     the PCG's stream before the swap that retires it, the next job sampled on a non-blocking stream so that its upload into that
//     buffer is queued while the reader runs (the reader must see the old values); the gather map by L's CSR values compared entry by
//     entry with U's transpose computed here (Task 6 compared them as a multiset).
// (f) (v) a sample and the ShellFactor destroyed at once (the destructor waits for the snapshot's D2H before freeing it: R2): no crash,
//     within 2 s; (vi) over the cap (Config::nnz_cap below the V4 sheet's fill): usable() false, the report's text "over the cap", no
//     worker started, sample() a std::logic_error (R5).
// (a) nested_dissection twice on the same pattern: the same permutation and tree (R5).
// (h) the triangular solves' times on the plane (the plan's Step 1, Q2 and F3): A_P factorized with each ordering in turn
//     (Config::ordering), the device solve's z checked against debug_host_solve, then the medians of 200 interleaved rounds (after 20
//     warm-up rounds) timed by events of the L solve, the U solve, the transposed SpSV on U in L's place, the pair (solve_permuted) and
//     the pair with the transposed solve; printed with the etree heights and written to s7_shell_factor_times.json (output/test/, or
//     $CS_TEST_OUTPUT_DIR when set). The ordering the rule chose (the controller's ruling of 2026-10-27 on Q2: by height among the
//     fills within 25 %) is asserted: ND on the plane and on the V4 sheet (fill 1.2497x, within 25 %), the faster pair on the plane.
// S7 phase 2 Task 11 (T9-M3, T9-M4 (i), Task 9's review folded): (i) on the V4 sheet, from the symbolic report's fields and the logged
//     warnings: (1) an AMD override with Config::trsv -1 resolves to (b1) on AMD; (2) Config::trsv 1 with AMD is refused
//     (std::invalid_argument naming P2-RA22); (3) ND over the cap with AMD under it (nnz_cap = AMD's nnz(L)): (b1) on the rule's choice,
//     AMD, warned; (4) SupernodalUnsupported at the device's construction (SupernodalDevice::debug_fail_next(1)): (b1) on ND, warned;
//     (5) a cuda_error there (debug_fail_next(2)) propagates out of the constructor; (6) the control: (b2) built, no warning.
#undef NDEBUG
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <fem/bending.cuh>
#include <fem/wall_term.cuh>
#include <linsys/bsr.cuh>
#include <linsys/shell_factor.h>   // first: the header this test is written against (Step 2 fails to compile on it)
#include <linsys/factor_device.h>
#include <linsys/supernodal_solve.cuh>   // S7 phase 2 Task 11 (T9-M3): SupernodalDevice::debug_fail_next
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/OrderingMethods>
#include <Eigen/Geometry>   // cross()
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/ostream_sink.h>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

using cs::real;
using cs::real3;
static_assert(std::is_same_v<real, double>, "the factor path needs the double build (P2-RA15)");
using SpMat = Eigen::SparseMatrix<double, Eigen::ColMajor, int>;
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t0) { return std::chrono::duration<double, std::milli>(Clock::now() - t0).count(); }

constexpr double kH = 1.28205e-4;

template <class T>
std::vector<T> down(const T* d, size_t n) {
    std::vector<T> h(n);
    if (n) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(T) * n, cudaMemcpyDeviceToHost));
    return h;
}
unsigned long long host_checksum(const std::vector<double>& v) {
    unsigned long long s = 0;
    for (double x : v) {
        unsigned long long b = 0;
        std::memcpy(&b, &x, sizeof b);
        s += b;
    }
    return s;
}

__global__ void k_checksum(long long n, const double* __restrict__ v, unsigned long long* out) {
    unsigned long long acc = 0;
    for (long long i = blockIdx.x * (long long)blockDim.x + threadIdx.x; i < n; i += (long long)gridDim.x * blockDim.x)
        acc += (unsigned long long)__double_as_longlong(v[i]);
    atomicAdd(out, acc);
}
// (d): spins until *flag or limit_ns of %globaltimer pass; *result 1 (the flag seen) or 2 (timed out)
__global__ void k_spin(volatile int* flag, int* result, unsigned long long limit_ns) {
    unsigned long long t0 = 0, t = 0;
    asm volatile("mov.u64 %0, %%globaltimer;" : "=l"(t0));
    for (;;) {
        if (*flag) {
            *result = 1;
            return;
        }
        asm volatile("mov.u64 %0, %%globaltimer;" : "=l"(t));
        if (t - t0 > limit_ns) {
            *result = 2;
            return;
        }
    }
}
__global__ void k_set_flag(volatile int* flag) {
    *flag = 1;
    __threadfence_system();
}
// (e), R1: spins `ns` of %globaltimer, then a wrapping checksum of v's bit patterns into *out (one thread: the reads come after the spin)
__global__ void k_spin_then_checksum(unsigned long long ns, long long n, const double* v, unsigned long long* out) {
    unsigned long long t0 = 0, t = 0;
    asm volatile("mov.u64 %0, %%globaltimer;" : "=l"(t0));
    do {
        asm volatile("mov.u64 %0, %%globaltimer;" : "=l"(t));
    } while (t - t0 < ns);
    unsigned long long acc = 0;
    for (long long i = 0; i < n; ++i) acc += (unsigned long long)__double_as_longlong(((volatile const double*)v)[i]);
    *out = acc;
}

// the output directory: $CS_TEST_OUTPUT_DIR when set (a task's own runs, the ledger's rule of 2026-10-27), else the build's output/test/
std::string out_dir() {
    const char* e = std::getenv("CS_TEST_OUTPUT_DIR");
    if (e != nullptr && *e != '\0') return std::string(e) + "/";
    return std::string(CS_TEST_OUTPUT_DIR);
}

// Neumaier's compensated sum (R4)
struct CompensatedSum {
    long double s = 0, c = 0;
    void add(long double x) {
        const long double t = s + x;
        if (std::fabs(s) >= std::fabs(x)) c += (s - t) + x;
        else c += (x - t) + s;
        s = t;
    }
    long double value() const { return s + c; }
    // a product added exactly (Ogita-Rump-Oishi's TwoProduct by a fused multiply-add: a b = p + e exactly), so that the residual's own
    // rounding stays far below the factor's (MSVC's long double is double: the products' rounding is what a plain sum keeps)
    void add_product(double a, double b) {
        const double prod = a * b;
        add(prod);
        add(std::fma(a, b, -prod));
    }
};

// A scene's shell with the wall term on all its cloth triangles
struct Shell {
    const char* name;
    cs::Scene scene;
    std::unique_ptr<cs::Stepper> st;
    std::unique_ptr<cs::BsrPattern> P;
    std::vector<int> hinges;
    int n_tri = 0;
    cs::DeviceArray<int3> ids;
    cs::DeviceArray<real3> normals;
    cs::DeviceArray<real> K, g;
};
std::unique_ptr<Shell> make_shell(const char* config, const char* name, bool k_offdiag) {
    auto S = std::make_unique<Shell>();
    S->name = name;
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + config);
    desc.air.reset();   // the shell alone (a coupled config's bodies)
    S->scene = cs::build_scene(desc);
    const cs::Scene& sc = S->scene;
    S->st = std::make_unique<cs::Stepper>(sc);
    S->st->set_time_based(true);
    S->st->set_step(kH);
    S->st->enable_wall_term();
    S->P = std::make_unique<cs::BsrPattern>(cs::BsrPattern::build(sc));
    S->hinges = S->st->debug_hinge_vertices();
    // the walls: every triangle of a cloth body, K_t = m_t I (m_t the mean of its vertices' lumped masses), n_t at x0, targets 0
    const std::vector<real> mass = down(S->st->device_mass(), size_t(sc.n_vertices));
    std::vector<int3> h_ids;
    std::vector<real3> h_n;
    std::vector<real> h_K;
    for (size_t f = 0; f < sc.surf_tris.size(); ++f) {
        const cs::BodyInfo& bi = sc.bodies[size_t(sc.surf_tri_body[f])];
        if (bi.kind != cs::BodyKind::Deformable || bi.material_id < 0) continue;
        if (!cs::is_cloth_model(sc.materials[size_t(bi.material_id)].model)) continue;
        const auto& t = sc.surf_tris[f];
        const Eigen::Vector3d a = sc.x0.col(t[0]), b = sc.x0.col(t[1]), c = sc.x0.col(t[2]);
        const Eigen::Vector3d n = (b - a).cross(c - a).normalized();
        const double m = (mass[size_t(t[0])] + mass[size_t(t[1])] + mass[size_t(t[2])]) / 3.0;
        const double o = k_offdiag ? 0.25 * m : 0.0;
        h_ids.push_back(make_int3(t[0], t[1], t[2]));
        h_n.push_back(real3{n.x(), n.y(), n.z()});
        for (double v : {m, o, o, m, o, m}) h_K.push_back(v);
    }
    S->n_tri = int(h_ids.size());
    S->ids.upload(h_ids);
    S->normals.upload(h_n);
    S->K.upload(h_K);
    S->g.resize(size_t(3) * S->n_tri);
    S->g.zero();
    cs::WallTerm* w = S->st->wall_term();
    w->set_walls(S->n_tri, S->ids.data(), S->normals.data(), S->K.data());
    w->throw_if_bad();
    w->set_targets(S->g.data());
    assert(w->enabled());
    return S;
}

std::vector<int> held_mask(const Shell& S, bool synthetic) {
    const int n = S.scene.n_free;
    std::vector<int> held(size_t(n), 0);
    if (synthetic) {
        for (int v = 0; v < n; v += 10) held[size_t(v)] = 1;
    } else {
        const std::vector<int>& h = S.st->held_host();
        for (size_t v = 0; v < h.size() && v < held.size(); ++v) held[v] = h[v] ? 1 : 0;
    }
    return held;
}

// (a)
void check_pattern(const Shell& S, const cs::VertexPattern& vp) {
    const int n = S.scene.n_free;
    const cs::BsrPattern& P = *S.P;
    assert(vp.n == n && int(vp.ptr.size()) == n + 1);
    std::set<std::pair<int, int>> pairs;
    for (int r = 0; r < n; ++r) {
        bool diag = false;
        for (int k = vp.ptr[size_t(r)]; k < vp.ptr[size_t(r) + 1]; ++k) {
            if (k > vp.ptr[size_t(r)]) assert(vp.col[size_t(k)] > vp.col[size_t(k) - 1]);   // sorted, unique
            const int c = vp.col[size_t(k)];
            assert(c >= 0 && c < n);
            diag = diag || c == r;
            pairs.insert({r, c});
        }
        assert(diag);
    }
    for (const auto& [r, c] : pairs) assert(pairs.count({c, r}));   // symmetric
    long long membrane = 0;
    std::set<std::pair<int, int>> bsr;
    for (int r = 0; r < P.n_rows; ++r)
        for (int s = P.h_row_ptr[size_t(r)]; s < P.h_row_ptr[size_t(r) + 1]; ++s) {
            const int c = P.h_col_idx[size_t(s)];
            assert(pairs.count({r, c}));
            bsr.insert({r, c});
            if (r < c) ++membrane;
        }
    const int nh = int(S.hinges.size() / 4);
    for (int h = 0; h < nh; ++h)
        for (int k = 0; k < 4; ++k)
            for (int l = 0; l < 4; ++l) {
                const int u = S.hinges[size_t(4 * h + k)], v = S.hinges[size_t(4 * h + l)];
                if (u < n && v < n) assert(pairs.count({u, v}));
            }
    long long all = 0, hinge_only = 0;
    for (const auto& [r, c] : pairs)
        if (r < c) {
            ++all;
            if (!bsr.count({r, c})) ++hinge_only;
        }
    std::printf("(a) %s: P pattern: %d vertices, %lld pairs (%lld membrane, %lld hinge only); %d hinges; symmetric, sorted, every BSR "
                "pair and every hinge's 16 pairs present\n", S.name, n, all, membrane, hinge_only, nh);
    assert(all == membrane + hinge_only);
    // the orderings are permutations; the dissection tree in postorder
    const std::vector<int> amd = cs::amd_ordering(vp);
    cs::DissectionTree tree;
    const std::vector<int> nd = cs::nested_dissection(vp, 16, &tree);
    for (const std::vector<int>* perm : {&amd, &nd}) {
        assert(int(perm->size()) == 3 * n);
        std::vector<char> seen(size_t(3) * n, 0);
        for (int v : *perm) {
            assert(v >= 0 && v < 3 * n && !seen[size_t(v)]);
            seen[size_t(v)] = 1;
        }
    }
    for (int k = 0; k < n; ++k)   // ND expands vertices: 3v, 3v+1, 3v+2 together
        assert(nd[size_t(3 * k)] % 3 == 0 && nd[size_t(3 * k) + 1] == nd[size_t(3 * k)] + 1 && nd[size_t(3 * k) + 2] == nd[size_t(3 * k)] + 2);
    long long covered = 0;
    int roots = 0;
    const int nodes = int(tree.first.size());
    assert(int(tree.count.size()) == nodes && int(tree.parent.size()) == nodes);
    for (int i = 0; i < nodes; ++i) {
        covered += tree.count[size_t(i)];
        assert(tree.parent[size_t(i)] == -1 || tree.parent[size_t(i)] > i);   // postorder: a parent after its children
        if (tree.parent[size_t(i)] == -1) ++roots;
        if (i > 0) assert(tree.first[size_t(i)] == tree.first[size_t(i) - 1] + tree.count[size_t(i) - 1]);
    }
    assert(covered == n && tree.first[0] == 0);
    std::printf("(a) %s: the orderings are permutations; the dissection tree: %d nodes in postorder, %d roots, covering %lld vertices\n",
                S.name, nodes, roots, covered);
    // R5 (Task 6's review M9): the contract's determinism, nested_dissection twice on the same pattern
    cs::DissectionTree tree2;
    const std::vector<int> nd2 = cs::nested_dissection(vp, 16, &tree2);
    const bool same = nd2 == nd && tree2.first == tree.first && tree2.count == tree.count && tree2.parent == tree.parent;
    std::printf("(a) %s: nested_dissection called twice: %s\n", S.name, same ? "the same permutation and tree" : "DIFFERENT");
    assert(same);
}

// AMD's fill against Eigen's own SimplicialLLT<Upper, AMDOrdering> on the same scalar pattern
long long eigen_amd_nnz(const cs::VertexPattern& vp) {
    std::vector<Eigen::Triplet<double>> t;
    for (int u = 0; u < vp.n; ++u)
        for (int k = vp.ptr[size_t(u)]; k < vp.ptr[size_t(u) + 1]; ++k) {
            const int v = vp.col[size_t(k)];
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) t.emplace_back(3 * u + a, 3 * v + b, 1.0);
        }
    SpMat C(3 * vp.n, 3 * vp.n);
    C.setFromTriplets(t.begin(), t.end());
    struct L : Eigen::SimplicialLLT<SpMat, Eigen::Upper, Eigen::AMDOrdering<int>> {
        long long nnz() const { return this->m_matrix.outerIndexPtr()[this->m_matrix.cols()]; }
    } llt;
    llt.analyzePattern(C);
    return llt.nnz();
}

// the sources' downloads
struct Downloads {
    std::vector<real> blocks, extra, grad, coeff, normal, K;
    std::vector<int> ids;
    double h2 = 0;
    int n_hinges = 0, n_wall = 0;
};
Downloads download_sources(const Shell& S, const cs::FactorSources& src) {
    Downloads d;
    d.blocks = down(src.bsr_blocks, size_t(9) * S.P->n_blocks);
    if (src.extra_diag) d.extra = down(src.extra_diag, size_t(9) * S.scene.n_free);
    d.n_hinges = src.n_hinges;
    d.grad = down(src.hinge_grad, size_t(12) * src.n_hinges);
    d.coeff = down(src.hinge_coeff, size_t(src.n_hinges));
    d.h2 = src.h2;
    d.n_wall = src.n_wall;
    d.ids = down(src.wall_ids, size_t(3) * src.n_wall);
    d.normal = down(src.wall_normal, size_t(3) * src.n_wall);
    d.K = down(src.wall_K, size_t(6) * src.n_wall);
    return d;
}

// (b): the test's own assembly of A_P's upper triangle (original indices), in another order than the worker's: walls, hinges, the
// extra diagonal, then the BSR blocks; every entry of the scalar P pattern present (0 where nothing adds)
std::map<std::pair<int, int>, double> own_assembly(const Shell& S, const cs::VertexPattern& vp, const Downloads& d,
                                                   const std::vector<int>& held) {
    const int n = S.scene.n_free;
    std::map<std::pair<int, int>, double> A;
    for (int u = 0; u < n; ++u)
        for (int k = vp.ptr[size_t(u)]; k < vp.ptr[size_t(u) + 1]; ++k) {
            const int v = vp.col[size_t(k)];
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b)
                    if (3 * u + a <= 3 * v + b) A[{3 * u + a, 3 * v + b}] = 0.0;
        }
    const auto add = [&](int i, int j, double v) {
        if (i > j) return;
        const auto it = A.find({i, j});
        if (it == A.end()) throw std::logic_error("own assembly: an entry outside the P pattern");
        it->second += v;
    };
    const auto off = [&](int u) { return u >= n || held[size_t(u)] != 0; };
    for (int t = 0; t < d.n_wall; ++t) {
        const int id[3] = {d.ids[size_t(3 * t)], d.ids[size_t(3 * t + 1)], d.ids[size_t(3 * t + 2)]};
        const double* K = &d.K[size_t(6 * t)];
        const double Km[3][3] = {{K[0], K[1], K[2]}, {K[1], K[3], K[4]}, {K[2], K[4], K[5]}};
        const double* nn = &d.normal[size_t(3 * t)];
        for (int j = 2; j >= 0; --j)
            for (int l = 2; l >= 0; --l) {
                if (j == l || off(id[j]) || off(id[l])) continue;
                for (int a = 0; a < 3; ++a)
                    for (int b = 0; b < 3; ++b) add(3 * id[j] + a, 3 * id[l] + b, Km[j][l] * nn[a] * nn[b]);
            }
    }
    for (int h = d.n_hinges - 1; h >= 0; --h) {
        const double c = d.h2 * d.coeff[size_t(h)];
        for (int k = 0; k < 4; ++k)
            for (int l = 0; l < 4; ++l) {
                const int u = S.hinges[size_t(4 * h + k)], v = S.hinges[size_t(4 * h + l)];
                if (k == l || off(u) || off(v)) continue;
                for (int a = 0; a < 3; ++a)
                    for (int b = 0; b < 3; ++b)
                        add(3 * u + a, 3 * v + b, c * d.grad[size_t(12 * h + 3 * k + a)] * d.grad[size_t(12 * h + 3 * l + b)]);
            }
    }
    if (!d.extra.empty())
        for (int v = 0; v < n; ++v)
            for (int a = 0; a < 3; ++a)
                for (int b = a; b < 3; ++b) add(3 * v + a, 3 * v + b, d.extra[size_t(9 * v + 3 * a + b)]);
    const cs::BsrPattern& P = *S.P;
    for (int r = P.n_rows - 1; r >= 0; --r)
        for (int s = P.h_row_ptr[size_t(r) + 1] - 1; s >= P.h_row_ptr[size_t(r)]; --s) {
            const int c = P.h_col_idx[size_t(s)];
            if (r != c && (held[size_t(r)] || held[size_t(c)])) continue;
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) add(3 * r + a, 3 * c + b, d.blocks[size_t(9 * s + 3 * a + b)]);
        }
    return A;
}

void check_assembly(const Shell& S, const cs::VertexPattern& vp, const cs::ShellFactor& F, const Downloads& d,
                    const std::vector<int>& held, std::vector<std::tuple<int, int, double>>& upper) {
    F.debug_assembled(upper);
    const std::map<std::pair<int, int>, double> own = own_assembly(S, vp, d, held);
    double amax = 0;
    for (const auto& [ij, v] : own) amax = std::max(amax, std::abs(v));
    std::set<std::pair<int, int>> seen;
    double dmax = 0;
    for (const auto& [i, j, v] : upper) {
        assert(i <= j);
        const auto it = own.find({i, j});
        assert(it != own.end());
        assert(seen.insert({i, j}).second);
        dmax = std::max(dmax, std::abs(v - it->second));
    }
    assert(seen.size() == own.size());
    int held_count = 0;
    for (int h : held) held_count += h != 0;
    std::printf("(b) %s: A_P's %zu upper entries equal the test's assembly within %.3e (bound 1e-13 x max|entry| = %.3e) and cover the "
                "same set; %d held, %d hinges, %d walls, the extra diagonal %s\n", S.name, upper.size(), dmax, 1e-13 * amax, held_count,
                d.n_hinges, d.n_wall, d.extra.empty() ? "absent" : "present");
    assert(dmax <= 1e-13 * amax);
}

// (c)
void check_solve(const Shell& S, const cs::ShellFactor& F, const std::vector<std::tuple<int, int, double>>& upper) {
    const int N = 3 * S.scene.n_free;
    std::vector<Eigen::Triplet<double>> t;
    for (const auto& [i, j, v] : upper) t.emplace_back(j, i, v);   // the lower triangle
    SpMat Al(N, N);
    Al.setFromTriplets(t.begin(), t.end());
    Eigen::SimplicialLLT<SpMat, Eigen::Lower, Eigen::AMDOrdering<int>> ref;
    ref.compute(Al);
    assert(ref.info() == Eigen::Success);
    std::mt19937_64 rng(0x5EEDu);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    double worst_dz = 0, worst_res = 0, worst_ref = 0;
    for (int k = 0; k < 5; ++k) {
        std::vector<double> r(static_cast<size_t>(N)), z;
        for (double& x : r) x = u(rng);
        F.debug_host_solve(r, z);
        assert(int(z.size()) == N);
        const Eigen::VectorXd zr = ref.solve(Eigen::Map<const Eigen::VectorXd>(r.data(), N));
        double dz = 0, zm = 0;
        for (int i = 0; i < N; ++i) {
            dz = std::max(dz, std::abs(z[size_t(i)] - zr[i]));
            zm = std::max(zm, std::abs(zr[i]));
        }
        // R4: each row's A_P z - r as one compensated sum in long double, every product exact (TwoProduct), r subtracted in the sum;
        // the same residual of the reference solve (the controller's ruling of 2026-10-27 on Task 7's (c): the factor path's solve as
        // accurate as a host Cholesky in double)
        const auto residual = [&](const double* zz) {
            std::vector<CompensatedSum> Az(static_cast<size_t>(N));
            for (const auto& [i, j, v] : upper) {
                Az[size_t(i)].add_product(v, zz[size_t(j)]);
                if (i != j) Az[size_t(j)].add_product(v, zz[size_t(i)]);
            }
            double res = 0, rm = 0;
            for (int i = 0; i < N; ++i) {
                Az[size_t(i)].add(-(long double)r[size_t(i)]);
                res = std::max(res, double(std::fabs(Az[size_t(i)].value())));
                rm = std::max(rm, std::abs(r[size_t(i)]));
            }
            return res / rm;
        };
        worst_dz = std::max(worst_dz, dz / zm);
        worst_res = std::max(worst_res, residual(z.data()));
        worst_ref = std::max(worst_ref, residual(zr.data()));
    }
    std::printf("(c) %s: 5 solves: max|dz|/max|z| %.3e against Eigen's SimplicialLLT<Lower, AMDOrdering> (bound 1e-10); max|A_P z - r|/max|r| "
                "%.3e on the factor's solve (the %s ordering), %.3e on the reference's: the ratio %.3f (bound 3; the ceiling 1e-10; each row "
                "a compensated sum of exact products, R4)\n", S.name, worst_dz, worst_res, int(F.report().used) ? "ND" : "AMD", worst_ref,
                worst_res / worst_ref);
    // the controller's amended criterion: the factor's residual within 3 x the reference solve's, and the gross-error ceiling 1e-10
    assert(worst_dz <= 1e-10 && worst_res <= 3.0 * worst_ref && worst_res <= 1e-10);
}

// one shell step's sample and swap: solve, the sources, the sample, the swap (on `pcg`), the commit
bool sample_and_swap(Shell& S, cs::ShellFactor& F, long long step, const std::vector<int>& held, cudaStream_t pcg, bool commit = true,
                     Downloads* d = nullptr) {
    S.st->solve();
    const cs::FactorSources src = S.st->debug_factor_sources();
    if (d) *d = download_sources(S, src);
    cs::FactorJob job;
    job.step = step;
    job.h = kH;
    job.held = held;
    F.sample(src, 0, job);
    assert(F.job_in_flight() && F.job_step() == step);
    const bool ok = F.swap(pcg);
    assert(!F.job_in_flight() && F.job_step() == -1);
    if (commit) S.st->commit();
    return ok;
}

void run_v4(cudaStream_t pcg) {
    auto S = make_shell("aero/v4_sigma_55_k8.json", "the V4 sheet", /*k_offdiag=*/true);
    const int n = S->scene.n_free;
    const cs::VertexPattern vp = cs::build_p_pattern(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges);
    check_pattern(*S, vp);
    cs::ShellFactor::Config cfg;
    cfg.max_wall_triangles = S->n_tri;
    cfg.trsv = 0;   // S7 phase 2 Task 9: (b1), whose storage, upload and gather these cases test ((b2)'s: test_supernodal_solve)
    auto F = std::make_unique<cs::ShellFactor>(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges, cfg);
    std::printf("%s: %s\n", S->name, cs::symbolic_text(F->report()).c_str());
    assert(F->usable());
    const long long eigen_nnz = eigen_amd_nnz(vp);
    std::printf("(a) %s: AMD nnz(L) %lld, Eigen's own SimplicialLLT<AMDOrdering> on the same pattern %lld\n", S->name,
                F->report().nnz[0], eigen_nnz);
    assert(F->report().nnz[0] == eigen_nnz);
    assert(F->serial() == 0 && !F->has_factor() && F->factor_step() == -1 && F->debug_factor_buffer() == -1);
    {   // Task 7: the controller's ordering rule of 2026-10-27 (Q2): ND's fill 117,621 / 94,122 = 1.2497x, within 25 %: ND by height
        const cs::SymbolicReport& R = F->report();
        const double fill = double(R.nnz[1]) / double(R.nnz[0]);
        std::printf("(a) %s: the ordering rule: ND's fill %.4fx AMD's (%s 25 %%), heights %d (AMD) and %d (ND): chosen %s\n", S->name, fill,
                    4 * R.nnz[1] <= 5 * R.nnz[0] ? "within" : "over", R.height[0], R.height[1], int(R.chosen) ? "ND" : "AMD");
        assert(4 * R.nnz[1] <= 5 * R.nnz[0] && R.height[1] < R.height[0] && R.chosen == cs::FactorOrdering::NestedDissection);
    }

    // (b), (c) at step 0 with the synthetic held mask
    const std::vector<int> held = held_mask(*S, /*synthetic=*/true);
    Downloads d;
    const bool ok = sample_and_swap(*S, *F, 0, held, pcg, /*commit=*/false, &d);
    assert(ok && F->serial() == 1 && F->has_factor() && F->factor_step() == 0 && F->factor_h() == kH && F->factor_held() == held);
    std::vector<std::tuple<int, int, double>> upper;
    check_assembly(*S, vp, *F, d, held, upper);
    check_solve(*S, *F, upper);
    S->st->commit();
    std::vector<double> first_values;
    F->debug_factor_values(first_values);
    const int first_buffer = F->debug_factor_buffer();

    // (d) the upload stream does not block
    {
        int* d_flag = nullptr;
        int* d_result = nullptr;
        CS_CUDA_CHECK(cudaMalloc(&d_flag, sizeof(int)));
        CS_CUDA_CHECK(cudaMalloc(&d_result, sizeof(int)));
        // one spin case: the spinner on `spin`, the setter on `set` launched after it; 1 the flag seen, 2 timed out
        const auto spin_case = [&](cudaStream_t spin, cudaStream_t set, double& ms) {
            CS_CUDA_CHECK(cudaMemset(d_flag, 0, sizeof(int)));
            CS_CUDA_CHECK(cudaMemset(d_result, 0, sizeof(int)));
            CS_CUDA_CHECK(cudaDeviceSynchronize());
            const auto t0 = Clock::now();
            k_spin<<<1, 1, 0, spin>>>(d_flag, d_result, 500000000ull);
            CS_CUDA_CHECK(cudaGetLastError());
            (void)cudaStreamQuery(spin);   // flushed
            k_set_flag<<<1, 1, 0, set>>>(d_flag);
            CS_CUDA_CHECK(cudaGetLastError());
            (void)cudaStreamQuery(set);
            CS_CUDA_CHECK(cudaDeviceSynchronize());
            ms = ms_since(t0);
            return down(d_result, 1)[0];
        };
        unsigned int flags = 0;
        CS_CUDA_CHECK(cudaStreamGetFlags(F->debug_upload_stream(), &flags));
        cudaStream_t blocking = nullptr, nb1 = nullptr, nb2 = nullptr;
        CS_CUDA_CHECK(cudaStreamCreateWithFlags(&blocking, cudaStreamDefault));
        CS_CUDA_CHECK(cudaStreamCreateWithFlags(&nb1, cudaStreamNonBlocking));
        CS_CUDA_CHECK(cudaStreamCreateWithFlags(&nb2, cudaStreamNonBlocking));
        // CUDA's lazy module loading (the default since 12.2): a kernel's first launch waits for the kernels running (measured here:
        // without this the first setter, on any stream, waited for the spinner and every later one ran beside it); both kernels are
        // loaded before the cases (cudaFuncGetAttributes loads a function)
        cudaFuncAttributes fa{};
        CS_CUDA_CHECK(cudaFuncGetAttributes(&fa, k_spin));
        CS_CUDA_CHECK(cudaFuncGetAttributes(&fa, k_set_flag));
        double ms_up = 0, ms_block = 0, ms_nb = 0;
        const int up = spin_case(F->debug_upload_stream(), 0, ms_up);   // the case: the setter on the legacy stream
        const int block = spin_case(blocking, 0, ms_block);             // the control: a blocking stream orders the setter behind
        const int nb = spin_case(nb1, nb2, ms_nb);                      // the baseline: two non-blocking streams
        const auto word = [](int r) { return r == 1 ? "saw the flag" : r == 2 ? "TIMED OUT (0.5 s)" : "did not run"; };
        std::printf("(d) the upload stream (flags %u, cudaStreamNonBlocking %u): the spin on it, the setter on the legacy stream: %s "
                    "(%.2f ms); the control, the spin on a blocking stream: %s (%.2f ms); the baseline, two non-blocking streams: %s "
                    "(%.2f ms)\n", flags, unsigned(cudaStreamNonBlocking), word(up), ms_up, word(block), ms_block, word(nb), ms_nb);
        for (cudaStream_t q : {blocking, nb1, nb2}) CS_CUDA_CHECK(cudaStreamDestroy(q));
        assert(up == 1 && block == 2 && nb == 1 && (flags & cudaStreamNonBlocking));
        CS_CUDA_CHECK(cudaFree(d_flag));
        CS_CUDA_CHECK(cudaFree(d_result));
    }

    // (e) the ordering of the upload (Task 6's case with Task 7's folds F2 and R1): three jobs after step 0's, the first two sampled on a
    // non-blocking stream behind a reader of the buffer in use, the third behind a spin on the upload stream
    {
        const cs::FactorDevice& D = F->device();
        const long long nnz = D.nnz();
        unsigned long long* d_sum = nullptr;
        CS_CUDA_CHECK(cudaMalloc(&d_sum, 3 * sizeof(unsigned long long)));
        CS_CUDA_CHECK(cudaMemset(d_sum, 0, 3 * sizeof(unsigned long long)));
        cudaStream_t nb = nullptr;
        CS_CUDA_CHECK(cudaStreamCreateWithFlags(&nb, cudaStreamNonBlocking));
        cudaFuncAttributes fa{};   // loaded before the cases (CUDA's lazy module loading, (d))
        CS_CUDA_CHECK(cudaFuncGetAttributes(&fa, k_spin_then_checksum));
        CS_CUDA_CHECK(cudaFuncGetAttributes(&fa, k_checksum));
        // (e1) R1, the upload's cudaStreamWaitEvent(upload, retired): buffer X (step 0's factor, in use) read by a 100 ms reader on the
        // PCG's stream; job 1 swapped in behind it (X retired after the reader); job 2, sampled on a non-blocking stream, uploads into X
        // while the reader runs: without the wait its values would land before the reader reads (the host's chain well within 100 ms)
        const int X = F->debug_factor_buffer();
        assert(X == first_buffer);
        S->st->solve();
        const cs::FactorSources src1 = S->st->debug_factor_sources();
        CS_CUDA_CHECK(cudaDeviceSynchronize());   // the sources complete before the reader starts
        cs::FactorJob j1;
        j1.step = 1;
        j1.h = kH;
        j1.held = held;
        k_spin_then_checksum<<<1, 1, 0, pcg>>>(100000000ull, nnz, D.debug_u_values(X), d_sum + 2);
        CS_CUDA_CHECK(cudaGetLastError());
        (void)cudaStreamQuery(pcg);   // flushed
        const auto t0 = Clock::now();
        F->sample(src1, nb, j1);
        const bool ok1 = F->swap(pcg);   // X retired behind the reader
        const int Y = F->debug_factor_buffer();
        cs::FactorJob j2 = j1;
        j2.step = 2;
        F->sample(src1, nb, j2);         // into X: its upload waits for the retired event, behind the reader
        const bool ok2 = F->swap(pcg);
        const double chain_ms = ms_since(t0);
        assert(ok1 && ok2 && Y != X && F->debug_factor_buffer() == X);
        CS_CUDA_CHECK(cudaStreamSynchronize(pcg));
        unsigned long long reader = 0;
        CS_CUDA_CHECK(cudaMemcpy(&reader, d_sum + 2, sizeof reader, cudaMemcpyDeviceToHost));
        std::vector<double> job12;
        F->debug_factor_values(job12);   // jobs 1 and 2: the same sources, the same values
        const unsigned long long old_sum = host_checksum(first_values), new_sum = host_checksum(job12);
        std::printf("(e) the upload's wait on the retired event (R1): a 100 ms reader of buffer %d on the PCG's stream, two jobs swapped "
                    "behind it (the host's chain %.1f ms), the second's upload into that buffer: the reader saw %016llx (the old factor "
                    "%016llx, the new %016llx): %s\n", X, chain_ms, reader, old_sum, new_sum,
                    reader == old_sum ? "the old values" : "NOT THE OLD VALUES");
        assert(chain_ms < 100.0 && old_sum != new_sum && reader == old_sum);
        S->st->commit();
        CS_CUDA_CHECK(cudaStreamDestroy(nb));

        // (e2) F2, the swap's cudaStreamWaitEvent(stream, ready): job 3 into Y (job 1's factor) behind a 200 ms spin and Task 6's 64 MB
        // pad on the upload stream; right after swap() (the step's commit after the checksums: nothing between the swap and the readers),
        // checksums on the PCG's stream over U's and L's values in use; the host's chain from the sample to the checksums' launch printed
        // (well within the spin: without the wait the readers would run beside the spin and read the buffer's previous factor)
        S->st->solve();
        const cs::FactorSources src3 = S->st->debug_factor_sources();
        cs::FactorJob j3 = j1;
        j3.step = 3;
        F->debug_spin_upload(200.0);
        F->debug_pad_upload(std::size_t(64) << 20);
        const auto t3 = Clock::now();
        F->sample(src3, 0, j3);
        const bool ok3 = F->swap(pcg);
        CS_CUDA_CHECK(cudaMemsetAsync(d_sum, 0, 2 * sizeof(unsigned long long), pcg));
        k_checksum<<<128, 256, 0, pcg>>>(nnz, D.debug_u_values(Y), d_sum);
        k_checksum<<<128, 256, 0, pcg>>>(nnz, D.debug_l_values(Y), d_sum + 1);
        CS_CUDA_CHECK(cudaGetLastError());
        (void)cudaStreamQuery(pcg);   // flushed
        const double chain3_ms = ms_since(t3);
        F->debug_spin_upload(0.0);
        F->debug_pad_upload(0);
        assert(ok3 && F->debug_factor_buffer() == Y);
        unsigned long long sums[2] = {0, 0};
        CS_CUDA_CHECK(cudaMemcpyAsync(sums, d_sum, sizeof sums, cudaMemcpyDeviceToHost, pcg));
        CS_CUDA_CHECK(cudaStreamSynchronize(pcg));
        CS_CUDA_CHECK(cudaFree(d_sum));
        S->st->commit();
        std::vector<double> worker;
        F->debug_factor_values(worker);
        const unsigned long long host = host_checksum(worker), before = host_checksum(job12);
        std::printf("(e) the swap's wait on the ready event (F2): the upload behind a 200 ms spin and a 64 MB pad (the host's chain from the "
                    "sample to the readers' launch %.1f ms): the checksum on the PCG's stream after swap(): U %016llx, L %016llx, the worker's "
                    "%016llx (the buffer's previous factor %016llx)\n", chain3_ms, sums[0], sums[1], host, before);
        assert(chain3_ms < 200.0 && sums[0] == host && sums[1] == host && host != before);

        // (e3) R1, the gather map: debug_download's U the worker's values bit for bit, L's CSR values entry by entry U's transpose as
        // this test computes it from U's pattern (Task 6 compared them as a multiset)
        std::vector<double> u, l;
        D.debug_download(Y, u, l);
        const bool u_same = u.size() == worker.size() && std::memcmp(u.data(), worker.data(), sizeof(double) * u.size()) == 0;
        std::vector<int> uptr, ucol;
        D.debug_u_pattern(uptr, ucol);
        const int nr = D.rows();
        std::vector<int> lptr(size_t(nr) + 1, 0);
        for (long long k = 0; k < nnz; ++k) ++lptr[size_t(ucol[size_t(k)]) + 1];
        for (int i = 0; i < nr; ++i) lptr[size_t(i) + 1] += lptr[size_t(i)];
        std::vector<int> cursor(lptr.begin(), lptr.end() - 1);
        std::vector<double> lexp(static_cast<size_t>(nnz));
        for (int r = 0; r < nr; ++r)   // U's rows ascending: each L row's columns ascending
            for (int k = uptr[size_t(r)]; k < uptr[size_t(r) + 1]; ++k) lexp[size_t(cursor[size_t(ucol[size_t(k)])]++)] = worker[size_t(k)];
        const bool l_same = l.size() == lexp.size() && std::memcmp(l.data(), lexp.data(), sizeof(double) * l.size()) == 0;
        std::printf("(e) debug_download: U %s; L %s\n", u_same ? "the worker's values bit for bit" : "DIFFERS",
                    l_same ? "U's transpose entry by entry, bit for bit (R1)" : "DIFFERS from U's transpose");
        assert(u_same && l_same);
    }

    // (f) the worker's lifetime and errors, at step 3's solve (its sources valid until the next solve)
    S->st->solve();
    const cs::FactorSources src = S->st->debug_factor_sources();
    cs::FactorJob job;
    job.h = kH;
    job.held = held;
    {   // (i) destroyed mid-job: the worker held before its factorization
        auto G = std::make_unique<cs::ShellFactor>(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges, cfg);
        G->debug_hold_worker(true);
        job.step = 3;
        G->sample(src, 0, job);
        bool refused = false;   // a second sample while the job is in flight (P2-RA9)
        try {
            G->sample(src, 0, job);
        } catch (const std::logic_error&) {
            refused = true;
        }
        const auto t0 = Clock::now();
        G.reset();
        const double ms = ms_since(t0);
        std::printf("(f)(i) a ShellFactor destroyed with its worker held mid-job: returned in %.2f ms (bound 2 s); a second sample in "
                    "flight %s\n", ms, refused ? "refused (std::logic_error)" : "ACCEPTED");
        assert(ms < 2000.0 && refused);
    }
    {   // (ii) std::bad_alloc in the worker: rethrown at the swap naming the step; the next sample swaps
        bool no_job = false;
        try {
            (void)F->swap(pcg);
        } catch (const std::logic_error&) {
            no_job = true;   // a swap without a job in flight
        }
        assert(no_job);
        const int serial = F->serial();
        F->debug_fail_next(2);
        job.step = 3;
        F->sample(src, 0, job);
        std::string what;
        try {
            (void)F->swap(pcg);
        } catch (const std::runtime_error& e) {
            what = e.what();
        }
        assert(!F->job_in_flight() && F->serial() == serial);
        job.step = 4;
        F->sample(src, 0, job);
        const bool next = F->swap(pcg);
        std::printf("(f)(ii) debug_fail_next(2): swap() threw \"%s\"; the next sample swapped: %s (serial %d -> %d)\n", what.c_str(),
                    next ? "yes" : "NO", serial, F->serial());
        assert(what.find("step 3") != std::string::npos && what.find("bad allocation") != std::string::npos);
        assert(next && F->serial() == serial + 1 && F->factor_step() == 4);
    }
    {   // (iii) a NaN on A_P's first diagonal entry: not positive definite, the previous factor kept
        const int serial = F->serial(), buffer = F->debug_factor_buffer();
        const long long failures = F->stats().failures;
        F->debug_fail_next(1);
        job.step = 5;
        F->sample(src, 0, job);
        const bool swapped = F->swap(pcg);
        const cs::ShellFactor::Stats st = F->stats();
        std::printf("(f)(iii) debug_fail_next(1): swap() returned %s; serial %d -> %d, failures %lld -> %lld; the factor in use sampled at "
                    "step %lld in buffer %d (before: buffer %d)\n", swapped ? "true" : "false", serial, F->serial(), failures,
                    st.failures, F->factor_step(), F->debug_factor_buffer(), buffer);
        assert(!swapped && F->serial() == serial && failures == 0 && st.failures == 1);
        assert(F->has_factor() && F->factor_step() == 4 && F->debug_factor_buffer() == buffer);
    }
    {   // (iv) beyond the plan's list (the contract's build_p_pattern): a wall triangle pairing vertices outside the P pattern is a
        // std::logic_error at the swap, naming the triangle; the factor in use kept
        int u = 0, v = -1, w = -1;
        const auto adjacent = [&](int a, int b) {
            return std::binary_search(vp.col.begin() + vp.ptr[size_t(a)], vp.col.begin() + vp.ptr[size_t(a) + 1], b);
        };
        for (int x = 1; x < n && w < 0; ++x)
            if (!adjacent(u, x)) {
                if (v < 0) v = x;
                else if (!adjacent(v, x)) w = x;
            }
        assert(v > 0 && w > 0);
        cs::DeviceArray<int3> bad_ids(std::vector<int3>{make_int3(u, v, w)});
        cs::DeviceArray<real3> bad_n(std::vector<real3>{real3{0, 0, 1}});
        cs::DeviceArray<real> bad_K(std::vector<real>{1, 0.25, 0.25, 1, 0.25, 1});
        cs::FactorSources bad = src;
        bad.n_wall = 1, bad.wall_ids = reinterpret_cast<const int*>(bad_ids.data());
        bad.wall_normal = reinterpret_cast<const double*>(bad_n.data()), bad.wall_K = bad_K.data();
        const int serial = F->serial();
        job.step = 6;
        F->sample(bad, 0, job);
        std::string what;
        try {
            (void)F->swap(pcg);
        } catch (const std::logic_error& e) {
            what = e.what();
        }
        std::printf("(f)(iv) a wall triangle (%d, %d, %d) outside the P pattern: swap() threw std::logic_error \"%s\"; serial %d -> %d\n",
                    u, v, w, what.c_str(), serial, F->serial());
        assert(what.find("step 6") != std::string::npos && what.find("wall triangle 0") != std::string::npos &&
               what.find("outside the P pattern") != std::string::npos);
        assert(F->serial() == serial && F->factor_step() == 4 && !F->job_in_flight());
    }
    {   // (v) Task 7, R2 (Task 6's review M3): a sample and the ShellFactor destroyed at once: the destructor waits for the snapshot's D2H
        // before it frees the pinned block (a worker that wakes with `stop` set returns at its top)
        auto G = std::make_unique<cs::ShellFactor>(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges, cfg);
        job.step = 7;
        G->sample(src, 0, job);
        const auto t0 = Clock::now();
        G.reset();
        const double ms = ms_since(t0);
        CS_CUDA_CHECK(cudaDeviceSynchronize());   // no fault left behind
        std::printf("(f)(v) a sample and the ShellFactor destroyed at once: returned in %.2f ms (bound 2 s), no fault\n", ms);
        assert(ms < 2000.0);
    }
    {   // (vi) Task 7, R5 (Task 6's review M9): over the cap, the report only
        cs::ShellFactor::Config over = cfg;
        over.nnz_cap = std::min(F->report().nnz[0], F->report().nnz[1]) - 1;   // below both orderings' fill on the V4 sheet
        auto G = std::make_unique<cs::ShellFactor>(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges, over);
        const std::string text = cs::symbolic_text(G->report());
        bool refused = false;
        try {
            G->sample(src, 0, job);
        } catch (const std::logic_error&) {
            refused = true;
        }
        std::printf("(f)(vi) nnz_cap %lld below the fill: usable %s, \"%s\", the worker %s, sample() %s\n", over.nnz_cap,
                    G->usable() ? "true" : "false", text.c_str(), G->debug_worker_started() ? "STARTED" : "not started",
                    refused ? "refused (std::logic_error)" : "ACCEPTED");
        assert(!G->usable() && G->report().over_cap && text.find("over the cap") != std::string::npos && !G->debug_worker_started() &&
               refused);
    }
    {   // (i) T9-M3, T9-M4 (i) (Task 9's review, folded into S7 phase 2 Task 11): (b2)'s fallbacks, read from the symbolic report's fields
        // and the warnings the construction logs (the default logger's sinks replaced by a string meanwhile)
        const auto build_logged = [&](const cs::ShellFactor::Config& c, std::string& warnings) {
            std::ostringstream os;
            auto& sinks = spdlog::default_logger()->sinks();
            const auto saved = sinks;
            const auto level = spdlog::default_logger()->level();
            sinks.assign(1, std::make_shared<spdlog::sinks::ostream_sink_mt>(os));
            spdlog::default_logger()->set_level(spdlog::level::warn);
            std::unique_ptr<cs::ShellFactor> G;
            try {
                G = std::make_unique<cs::ShellFactor>(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges, c);
            } catch (...) {
                sinks = saved;
                spdlog::default_logger()->set_level(level);
                warnings = os.str();
                throw;
            }
            sinks = saved;
            spdlog::default_logger()->set_level(level);
            warnings = os.str();
            return G;
        };
        const cs::SymbolicReport& R0 = F->report();
        std::string w;
        // (1) an AMD override with the run's solve (Config::trsv -1): (b1) on AMD, no layout
        cs::ShellFactor::Config amd = cfg;
        amd.trsv = -1, amd.ordering = int(cs::FactorOrdering::Amd);
        {
            auto G = build_logged(amd, w);
            const cs::SymbolicReport& R = G->report();
            std::printf("(i)(1) Config::ordering AMD, trsv -1: supernodal %d, used %s, usable %d, the device (b%d)\n", int(R.supernodal),
                        int(R.used) ? "ND" : "AMD", int(G->usable()), G->device().supernodal() ? 2 : 1);
            assert(G->usable() && !R.supernodal && R.used == cs::FactorOrdering::Amd && G->supernodal_layout() == nullptr &&
                   !G->device().supernodal());
        }
        // (2) (b2) asked on AMD (Config::trsv 1): refused, P2-RA22
        {
            cs::ShellFactor::Config c = amd;
            c.trsv = 1;
            std::string what;
            try {
                (void)build_logged(c, w);
            } catch (const std::invalid_argument& e) {
                what = e.what();
            }
            std::printf("(i)(2) Config::ordering AMD, trsv 1: refused: %s\n", what.c_str());
            assert(what.find("P2-RA22") != std::string::npos);
        }
        // (3) ND over the cap with AMD under it (the cap at AMD's nnz(L)): (b1) on the rule's choice (AMD), warned
        {
            cs::ShellFactor::Config c = cfg;
            c.trsv = -1, c.ordering = -1, c.nnz_cap = R0.nnz[0];
            assert(R0.nnz[1] > R0.nnz[0]);   // ND's fill above AMD's on the V4 sheet (117,621 against 94,122)
            auto G = build_logged(c, w);
            const cs::SymbolicReport& R = G->report();
            std::printf("(i)(3) nnz_cap %lld (AMD's nnz(L); ND's %lld over it): supernodal %d, used %s, over_cap %d, usable %d, the device "
                        "(b%d); warned: %s", c.nnz_cap, R0.nnz[1], int(R.supernodal), int(R.used) ? "ND" : "AMD", int(R.over_cap),
                        int(G->usable()), G->device().supernodal() ? 2 : 1, w.c_str());
            assert(G->usable() && !R.supernodal && R.used == cs::FactorOrdering::Amd && !R.over_cap && G->supernodal_layout() == nullptr &&
                   !G->device().supernodal() && w.find("over the cap") != std::string::npos && w.find("(b2) not built") != std::string::npos);
        }
        cs::ShellFactor::Config b2 = cfg;
        b2.trsv = 1;   // (b2), ND forced
        // (4) T9-M3: the device refusing the layout (SupernodalUnsupported, by the test hook): (b1) on ND, warned
        {
            cs::SupernodalDevice::debug_fail_next(1);
            auto G = build_logged(b2, w);
            const cs::SymbolicReport& R = G->report();
            std::printf("(i)(4) SupernodalUnsupported at the device's construction: supernodal %d, used %s, usable %d, the device (b%d); "
                        "warned: %s", int(R.supernodal), int(R.used) ? "ND" : "AMD", int(G->usable()), G->device().supernodal() ? 2 : 1,
                        w.c_str());
            assert(G->usable() && !R.supernodal && R.used == cs::FactorOrdering::NestedDissection && G->supernodal_layout() == nullptr &&
                   !G->device().supernodal() && w.find("(b2) not built") != std::string::npos &&
                   w.find("refused by the test hook") != std::string::npos);
        }
        // (5) T9-M3: a CUDA failure of the construction (a cuda_error, by the test hook) propagates out of the constructor
        {
            cs::SupernodalDevice::debug_fail_next(2);
            std::string what;
            try {
                (void)build_logged(b2, w);
            } catch (const cs::cuda_error& e) {
                what = e.what();
            }
            std::printf("(i)(5) a cuda_error at the device's construction: propagated: %s\n", what.c_str());
            assert(what.find("cudaErrorMemoryAllocation") != std::string::npos && w.find("(b2) not built") == std::string::npos);
        }
        // (6) the control: the same Config without the hook builds (b2)
        {
            auto G = build_logged(b2, w);
            std::printf("(i)(6) the control: supernodal %d, the device (b%d)\n", int(G->report().supernodal), G->device().supernodal() ? 2 : 1);
            assert(G->usable() && G->report().supernodal && G->supernodal_layout() != nullptr && G->device().supernodal() && w.empty());
        }
    }
    S->st->commit();
    const cs::ShellFactor::Stats st = F->stats();
    std::printf("%s: %lld jobs, %lld failures, %lld waits (%.1f ms), the worker %.1f ms in all (assemble %.1f, factorize %.1f, upload "
                "%.1f)\n", S->name, st.jobs, st.failures, st.waits, st.wait_ms, st.worker_ms_sum, st.assemble_ms_sum,
                st.factorize_ms_sum, st.upload_ms_sum);
}

// (a)-(c) and (g) on the plane
void run_plane(cudaStream_t pcg) {
    auto S = make_shell("aero/launch_e4.json", "the plane", /*k_offdiag=*/false);
    const int n = S->scene.n_free;
    const cs::VertexPattern vp = cs::build_p_pattern(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges);
    check_pattern(*S, vp);
    {
        const cs::BendingSystem bending(S->scene);
        std::printf("(a) %s: debug_hinge_vertices gives %zu hinges, BendingSystem's n_hinges %d\n", S->name, S->hinges.size() / 4,
                    bending.n_hinges());
        assert(int(S->hinges.size() / 4) == bending.n_hinges() && bending.n_hinges() > 0);
    }
    cs::ShellFactor::Config cfg;
    cfg.max_wall_triangles = S->n_tri;
    cfg.trsv = 0;   // S7 phase 2 Task 9: (b1) ((h) times its SpSV on both orderings; (b2)'s solve: test_supernodal_solve)
    const auto t0 = Clock::now();
    auto F = std::make_unique<cs::ShellFactor>(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges, cfg);
    const double construct_ms = ms_since(t0);
    const cs::SymbolicReport& R = F->report();
    std::printf("(g) %s: %s\n", S->name, cs::symbolic_text(R).c_str());
    const int c = int(R.chosen);
    std::printf("(g) %s: the constructor %.1f ms (the placeholder factorization %.1f ms); nnz(L) chosen %lld <= cap %lld\n", S->name,
                construct_ms, R.first_factor_ms, R.nnz[c], R.cap);
    assert(F->usable() && !R.over_cap && R.nnz[c] <= 8000000);
    // Task 7: the controller's ordering rule (Q2): ND's fill 1.15x AMD's, within 25 %, its tree shorter (999 against 1,353): ND
    assert(R.chosen == cs::FactorOrdering::NestedDissection && 4 * R.nnz[1] <= 5 * R.nnz[0] && R.height[1] < R.height[0]);
    const long long eigen_nnz = eigen_amd_nnz(vp);
    std::printf("(a) %s: AMD nnz(L) %lld, Eigen's own SimplicialLLT<AMDOrdering> on the same pattern %lld\n", S->name, R.nnz[0], eigen_nnz);
    assert(R.nnz[0] == eigen_nnz);

    // (b), (c) at step 0 with the stepper's own held mask
    const std::vector<int> held = held_mask(*S, /*synthetic=*/false);
    Downloads d;
    const bool ok = sample_and_swap(*S, *F, 0, held, pcg, /*commit=*/false, &d);
    assert(ok && F->serial() == 1);
    std::vector<std::tuple<int, int, double>> upper;
    check_assembly(*S, vp, *F, d, held, upper);
    check_solve(*S, *F, upper);
    S->st->commit();
    const std::size_t snapshot = 72 * std::size_t(S->P->n_blocks) + (d.extra.empty() ? 0 : 72 * std::size_t(n)) +
                                 104 * std::size_t(d.n_hinges) + 84 * std::size_t(d.n_wall);

    // (g) 5 samples at 5 successive steps, each swapped at once: the worker's times per job from the stats' sums
    std::vector<double> as, fa, up, wk;
    cs::ShellFactor::Stats before = F->stats();
    for (int k = 1; k <= 5; ++k) {
        const bool swapped = sample_and_swap(*S, *F, k, held_mask(*S, false), pcg);
        assert(swapped && F->serial() == 1 + k && F->factor_step() == k);
        const cs::ShellFactor::Stats now = F->stats();
        as.push_back(now.assemble_ms_sum - before.assemble_ms_sum);
        fa.push_back(now.factorize_ms_sum - before.factorize_ms_sum);
        up.push_back(now.upload_ms_sum - before.upload_ms_sum);
        wk.push_back(now.worker_ms_sum - before.worker_ms_sum);
        before = now;
    }
    const auto mmm = [](std::vector<double> v) {
        std::sort(v.begin(), v.end());
        char buf[96];
        std::snprintf(buf, sizeof buf, "%.2f / %.2f / %.2f", v.front(), v[v.size() / 2], v.back());
        return std::string(buf);
    };
    const cs::ShellFactor::Stats st = F->stats();
    std::printf("(g) %s: 5 samples at steps 1-5 (min / median / max ms): assemble %s, factorize %s, upload %s, the worker %s; waits %lld "
                "(%.1f ms; each swap right after its sample); the D2H snapshot %zu bytes (%d BSR blocks, %d hinges, %d walls)\n",
                S->name, mmm(as).c_str(), mmm(fa).c_str(), mmm(up).c_str(), mmm(wk).c_str(), st.waits, st.wait_ms, snapshot,
                S->P->n_blocks, d.n_hinges, d.n_wall);

    // (h) Task 7's Step 1 (P2-RA10, Q2, F3): the triangular solves' times on the plane, A_P factorized with each ordering in turn
    nlohmann::json out;
    out["scene"] = "launch_e4.json's bodies, the wall term on all cloth triangles, h = 1.28205e-4 s";
    out["reps"] = 200;
    out["chosen"] = int(R.chosen) == 0 ? "AMD" : "ND";   // the controller's rule of 2026-10-27 (by height among the fills within 25 %)
    out["by_fill"] = R.nnz[1] < R.nnz[0] ? "ND" : "AMD";
    static const char* const names[2] = {"AMD", "ND"};
    double pair[2] = {0, 0}, pair_ut[2] = {0, 0};
    for (int o = 0; o < 2; ++o) {
        cs::ShellFactor::Config c2 = cfg;
        c2.ordering = o;
        auto G = std::make_unique<cs::ShellFactor>(n, S->P->h_row_ptr, S->P->h_col_idx, S->hinges, c2);
        assert(G->usable() && int(G->report().used) == o);
        const bool swapped = sample_and_swap(*S, *G, 6 + o, held_mask(*S, false), pcg);
        assert(swapped && G->has_factor());
        const cs::FactorDevice& D = G->device();
        const int N = D.rows();
        // the device solve against the host's: y_in = P r (y_in[iperm[i]] = r_i), z_i = y_out[iperm[i]]
        const std::vector<int> iperm = down(D.d_iperm(), size_t(N));
        std::mt19937_64 rng(0x7A5Cu + unsigned(o));
        std::uniform_real_distribution<double> ud(-1.0, 1.0);
        std::vector<double> r(static_cast<size_t>(N)), y(static_cast<size_t>(N)), zh;
        for (int i = 0; i < N; ++i) {
            r[size_t(i)] = ud(rng);
            y[size_t(iperm[size_t(i)])] = r[size_t(i)];
        }
        CS_CUDA_CHECK(cudaMemcpy(D.y_in(), y.data(), sizeof(double) * size_t(N), cudaMemcpyHostToDevice));
        D.solve_permuted(pcg);
        CS_CUDA_CHECK(cudaStreamSynchronize(pcg));
        const std::vector<double> yo = down(D.y_out(), size_t(N));
        G->debug_host_solve(r, zh);
        double dz = 0, zm = 0;
        for (int i = 0; i < N; ++i) {
            dz = std::max(dz, std::abs(yo[size_t(iperm[size_t(i)])] - zh[size_t(i)]));
            zm = std::max(zm, std::abs(zh[size_t(i)]));
        }
        const cs::FactorDevice::SolveTimes t = D.debug_solve_times(pcg, 200);
        pair[o] = t.pair;
        pair_ut[o] = t.pair_ut;
        std::printf("(h) %s: the ordering %s: nnz(L) %lld, the elimination tree's height %d: L %.4f ms, U %.4f ms, the transposed SpSV "
                    "on U in L's place %.4f ms; the pair (solve_permuted: L, U) %.4f ms, the pair with the transposed solve (U^T, U) "
                    "%.4f ms (the medians of 200 interleaved rounds); the device solve against debug_host_solve: max|dz|/max|z| %.3e "
                    "(bound 1e-10)\n", S->name, names[o], R.nnz[o], R.height[o], t.l, t.u, t.ut, t.pair, t.pair_ut, dz / zm);
        assert(dz <= 1e-10 * zm);
        out[names[o]] = {{"nnz_L", R.nnz[o]}, {"height", R.height[o]}, {"flops", R.flops[o]}, {"ms_L", t.l}, {"ms_U", t.u},
                         {"ms_Ut", t.ut}, {"ms_pair", t.pair}, {"ms_pair_Ut", t.pair_ut}, {"device_vs_host", dz / zm}};
    }
    // P2-RA10: the transposed SpSV on U replaces the explicit L only if it is faster (reported here, decided by the controller)
    std::printf("(h) P2-RA10: the pair with the transposed solve in L's place against the explicit L's: AMD %.3f, ND %.3f\n",
                pair_ut[0] / pair[0], pair_ut[1] / pair[1]);
    out["ra10_pair_Ut_over_pair"] = {{"AMD", pair_ut[0] / pair[0]}, {"ND", pair_ut[1] / pair[1]}};
    const int ch = int(R.chosen);
    const double ratio = pair[1 - ch] / pair[ch];
    const bool q2 = ratio <= 0.9;   // the ordering not chosen >= 10 % faster for the pair (Q2: decided for ND by the controller's rule)
    const double budget = 0.67 * 5.72;   // F3: the paired gate's absolute reading, 0.67 x E4's 5.72 ms a Newton step
    out["q2_other_over_chosen"] = ratio;
    out["q2_other_10pct_faster"] = q2;
    out["f3_budget_ms"] = budget;
    out["f3_chosen_pair_over_budget"] = pair[ch] > budget;
    std::printf("(h) Q2: the pair on the ordering the rule chose (%s) %.4f ms, on the other (%s) %.4f ms: the other / the chosen %.3f (the "
                "other %s 10 %% faster); F3: the chosen pair %.4f ms against the gate's budget of %.2f ms a Newton step (%s)\n", names[ch],
                pair[ch], names[1 - ch], pair[1 - ch], ratio, q2 ? "IS" : "is not", pair[ch], budget, pair[ch] > budget ? "OVER" : "within");
    assert(!q2);   // the rule's choice is the faster pair on the plane
    const std::string path = out_dir() + "s7_shell_factor_times.json";
    std::ofstream(path) << out.dump(1) << "\n";
    std::printf("(h) written to %s\n", path.c_str());
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    cudaStream_t pcg = nullptr;
    CS_CUDA_CHECK(cudaStreamCreateWithFlags(&pcg, cudaStreamDefault));   // a blocking stream, as Pcg::stream()
    run_v4(pcg);
    run_plane(pcg);
    CS_CUDA_CHECK(cudaStreamDestroy(pcg));
    std::printf("test_shell_factor: OK\n");
    return 0;
}
