// S7 phase 2 Task 9 (spec 7.2's (b2); P2-RA22): the supernodal triangular solve over the nested dissection's tree.
// (a) the probe (Step 1): a cooperative kernel - the forward solve (and the backward) on a synthetic layout (a 40 x 30 grid of vertices
//     with the 9-point stencil's pairs, 3 unknowns each; A = I3 (x) (4 I + the graph Laplacian) + a symmetric perturbation of 1e-3, fixed
//     seed; its ND by cs::nested_dissection with the tree; L by Eigen's SimplicialLLT on the permuted matrix) - launched directly,
//     captured in a plain graph, and captured inside a conditional WHILE node's body (Task 6's probe form: test_spsv_capture (c), the
//     body captured after the main capture into the node's graph, 5 passes): each bit for bit the direct launch, or the refusal recorded
//     (not thrown); the per-level form (one ordinary launch a level) beside it, the same three ways. The answers into
//     s7_supernodal_capture.json ($CS_TEST_OUTPUT_DIR when set, else output/test/). The direct solves against Eigen's L^-1 b and
//     L^-T y: max |d| / max |ref| <= 1e-12.
// The plane (launch_e4.json's bodies, no air; the wall term on all its cloth triangles, K_t = m_t I, n_t at x0, targets 0: test_shell_factor's
// walls; h = 1.28205e-4 s), A_P sampled after one solve at step 0 (the stepper's own held mask) into three ShellFactors: (b2) twice
// (Config::trsv 1: ND forced), (b1) once on ND (Config::trsv 0, Config::ordering ND), each swapped on a blocking stream.
// (b) the layout of the plane's A_P with ND: its line printed (nodes, levels, the largest node, the most rows, panel_values against
//     nnz(L): the padding ratio); every L entry scattered once (the scatter's positions distinct and inside the panels) and the device's
//     panels after the upload equal the worker's L scattered on the host, bit for bit, zero elsewhere; R_s ascending and in the
//     ancestors' columns, a parent's level above its children's, every row of every R_d gathered once by the node owning its column;
//     the levels' multiply-adds printed (the record of where a solve's work lies).
// (c) (b2)'s z against (b1)'s on the same L (the two factors' Eigen values bit for bit) over 20 random r: max |dz| / max |z| <= 1e-11
//     (P2-RA22), and against Eigen's host solve (debug_host_solve) <= 1e-10.
// (d) the bits: 100 repeats of solve_permuted bit for bit; the second, independently built (b2) device the same bits; solve_permuted in a
//     captured graph and inside a WHILE node's body (5 passes) bit for bit the direct; the per-level form (a SupernodalDevice of the same
//     layout, the same panels) bit for bit the cooperative form; the per-level form's launches timed one by one (the record).
// (e) the PCG on the plane's systems with (b2) and with (b1): two steppers on the factor path (Stepper::debug_factor_trsv), 12 steps under
//     the crosscheck (sampled at step 0, swapped at step 3): the same Newton steps, the iterations a Newton step within +-1 row by row,
//     every solve converged on the criterion (rd / rd0 <= rel_tol (1 + 1e-12)) on both; the us a triangular solve by events (the median of
//     1,000 interleaved rounds, FactorDevice::debug_solve_times) printed for both and written to s7_supernodal_times.json.
// (f) T9-M4 (ii), S7 phase 2 Task 11: (a)'s synthetic layout with the cooperative grid capped below the widest level
//     (SupernodalDevice::debug_cap_grid: 1, 2, 3, 7 and widest - 1 blocks): the block-strided loop's forward and backward bit for bit
//     the per-level form's, twice.
#undef NDEBUG
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <fem/wall_term.cuh>
#include <linsys/bsr.cuh>
#include <linsys/factor_device.h>
#include <linsys/shell_factor.h>
#include <linsys/supernodal_solve.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Geometry>   // cross()
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {

using SpMat = Eigen::SparseMatrix<double, Eigen::ColMajor, int>;

template <class T>
std::vector<T> down(const T* d, size_t n) {
    std::vector<T> h(n);
    if (n) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(T) * n, cudaMemcpyDeviceToHost));
    return h;
}
bool same_bits(const std::vector<double>& a, const std::vector<double>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), sizeof(double) * a.size()) == 0;
}
double rel_inf(const std::vector<double>& a, const std::vector<double>& ref) {
    double d = 0, m = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        d = std::max(d, std::abs(a[i] - ref[i]));
        m = std::max(m, std::abs(ref[i]));
    }
    return m > 0 ? d / m : d;
}
std::string out_dir() {   // $CS_TEST_OUTPUT_DIR when set (a task's own runs), else the build's output/test/
    const char* e = std::getenv("CS_TEST_OUTPUT_DIR");
    if (e != nullptr && *e != '\0') return std::string(e) + "/";
    return std::string(CS_TEST_OUTPUT_DIR);
}

// Eigen's L as it lies (column-major, each column's diagonal first, its rows ascending), through a derived class
struct Llt : Eigen::SimplicialLLT<SpMat, Eigen::Upper, Eigen::NaturalOrdering<int>> {
    const SpMat& factor() const { return this->m_matrix; }
};

// ---- the synthetic system (a) ----
constexpr int kNx = 40, kNy = 30, kNv = kNx * kNy, kN = 3 * kNv;

cs::VertexPattern grid_pattern() {
    cs::VertexPattern p;
    p.n = kNv;
    p.ptr.assign(size_t(kNv) + 1, 0);
    for (int v = 0; v < kNv; ++v) {
        const int iv = v % kNx, jv = v / kNx;
        for (int dj = -1; dj <= 1; ++dj)
            for (int di = -1; di <= 1; ++di) {
                const int i = iv + di, j = jv + dj;
                if (i >= 0 && i < kNx && j >= 0 && j < kNy) p.col.push_back(i + kNx * j);
            }
        std::sort(p.col.begin() + p.ptr[size_t(v)], p.col.end());
        p.ptr[size_t(v) + 1] = int(p.col.size());
    }
    return p;
}

// A's permuted upper triangle (P A P^T, the order perm) for the pattern: I3 (x) (4 I + L_graph) + 1e-3 symmetric noise
SpMat permuted_system(const cs::VertexPattern& p, const std::vector<int>& perm, unsigned seed) {
    std::vector<int> pos(perm.size());
    for (size_t k = 0; k < perm.size(); ++k) pos[size_t(perm[k])] = int(k);
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u(-1e-3, 1e-3);
    std::vector<Eigen::Triplet<double>> t;
    for (int v = 0; v < p.n; ++v)
        for (int k = p.ptr[size_t(v)]; k < p.ptr[size_t(v) + 1]; ++k) {
            const int w = p.col[size_t(k)];
            if (w < v) continue;   // each vertex pair once (the upper pairs and the diagonal)
            const int deg = p.ptr[size_t(v) + 1] - p.ptr[size_t(v)] - 1;
            const double base = w == v ? 4.0 + double(deg) : -1.0;
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) {
                    const int r = 3 * v + a, c = 3 * w + b;
                    if (w == v && r > c) continue;   // the diagonal block's lower half: its mirror
                    const double val = (a == b ? base : 0.0) + u(rng);
                    const int pr = pos[size_t(r)], pc = pos[size_t(c)];
                    t.emplace_back(std::min(pr, pc), std::max(pr, pc), val);
                }
        }
    SpMat A(3 * p.n, 3 * p.n);
    A.setFromTriplets(t.begin(), t.end());
    A.makeCompressed();
    return A;
}

__global__ void k_while_start(int* counter, cudaGraphConditionalHandle h) {
    *counter = 0;
    cudaGraphSetConditional(h, 1u);
}
__global__ void k_while_count(int* counter, int passes, cudaGraphConditionalHandle h) {
    const int c = ++*counter;
    cudaGraphSetConditional(h, c < passes ? 1u : 0u);
}

// the stream's capture left (a refusal), the error cleared; the partial graph destroyed
void abandon_capture(cudaStream_t s, cudaGraph_t& g) {
    cudaStreamCaptureStatus st = cudaStreamCaptureStatusNone;
    if (cudaStreamIsCapturing(s, &st) == cudaSuccess && st != cudaStreamCaptureStatusNone) {
        cudaGraph_t partial = nullptr;
        (void)cudaStreamEndCapture(s, &partial);
        if (partial) (void)cudaGraphDestroy(partial);
    }
    if (g) (void)cudaGraphDestroy(g);
    g = nullptr;
    (void)cudaGetLastError();
}

// f captured in a plain graph: the exec, or null and the error
template <class F>
cudaGraphExec_t capture_plain(cudaStream_t s, F&& f, std::string& error) {
    cudaGraph_t g = nullptr;
    cudaGraphExec_t e = nullptr;
    cudaError_t r = cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal);
    if (r != cudaSuccess) {
        error = std::string("begin capture: ") + cudaGetErrorName(r);
        abandon_capture(s, g);
        return nullptr;
    }
    try {
        f(s);
    } catch (const std::exception& ex) {
        error = std::string("the launch in the capture: ") + ex.what();
        abandon_capture(s, g);
        return nullptr;
    }
    r = cudaStreamEndCapture(s, &g);
    if (r != cudaSuccess) {
        error = std::string("end capture: ") + cudaGetErrorName(r);
        abandon_capture(s, g);
        return nullptr;
    }
    r = cudaGraphInstantiate(&e, g, 0);
    if (r != cudaSuccess) {
        error = std::string("instantiate: ") + cudaGetErrorName(r);
        abandon_capture(s, g);
        return nullptr;
    }
    (void)cudaGraphDestroy(g);
    return e;
}

// f captured inside a conditional WHILE node's body (test_spsv_capture (c)'s form: the handle created in the capturing graph with
// default 0, a start kernel setting it, the node added with the capture's dependencies, the body captured into the node's graph after
// the main capture), `passes` passes; the exec, or null and the error
template <class F>
cudaGraphExec_t capture_while(cudaStream_t s, int* counter, int passes, F&& f, std::string& error) {
    cudaGraph_t g = nullptr;
    cudaGraphExec_t e = nullptr;
    const auto fail = [&](const std::string& what) {
        abandon_capture(s, g);
        error = what;
        return (cudaGraphExec_t) nullptr;
    };
    cudaError_t r = cudaStreamBeginCapture(s, cudaStreamCaptureModeThreadLocal);
    if (r != cudaSuccess) return fail(std::string("begin capture: ") + cudaGetErrorName(r));
    cudaStreamCaptureStatus status = cudaStreamCaptureStatusNone;
    cudaGraph_t capturing = nullptr;
    const cudaGraphNode_t* deps = nullptr;
    size_t n_deps = 0;
#if CUDART_VERSION >= 13000
    r = cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, nullptr, &n_deps);
#else
    r = cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, &n_deps);
#endif
    if (r != cudaSuccess) return fail(std::string("capture info: ") + cudaGetErrorName(r));
    cudaGraphConditionalHandle handle{};
    r = cudaGraphConditionalHandleCreate(&handle, capturing, 0, cudaGraphCondAssignDefault);
    if (r != cudaSuccess) return fail(std::string("handle: ") + cudaGetErrorName(r));
    k_while_start<<<1, 1, 0, s>>>(counter, handle);
#if CUDART_VERSION >= 13000
    r = cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, nullptr, &n_deps);
#else
    r = cudaStreamGetCaptureInfo(s, &status, nullptr, &capturing, &deps, &n_deps);
#endif
    if (r != cudaSuccess || status != cudaStreamCaptureStatusActive) return fail("capture info after the start kernel");
    cudaGraphNodeParams p = {};
    p.type = cudaGraphNodeTypeConditional;
    p.conditional.handle = handle;
    p.conditional.type = cudaGraphCondTypeWhile;
    p.conditional.size = 1;
    cudaGraphNode_t node = nullptr;
#if CUDART_VERSION >= 13000
    r = cudaGraphAddNode(&node, capturing, deps, nullptr, n_deps, &p);
    if (r == cudaSuccess) r = cudaStreamUpdateCaptureDependencies(s, &node, nullptr, 1, cudaStreamSetCaptureDependencies);
#else
    r = cudaGraphAddNode(&node, capturing, deps, n_deps, &p);
    if (r == cudaSuccess) r = cudaStreamUpdateCaptureDependencies(s, &node, 1, cudaStreamSetCaptureDependencies);
#endif
    if (r != cudaSuccess) return fail(std::string("the conditional node: ") + cudaGetErrorName(r));
    cudaGraph_t body = p.conditional.phGraph_out[0];
    r = cudaStreamEndCapture(s, &g);
    if (r != cudaSuccess) return fail(std::string("end capture: ") + cudaGetErrorName(r));
    r = cudaStreamBeginCaptureToGraph(s, body, nullptr, nullptr, 0, cudaStreamCaptureModeThreadLocal);
    if (r != cudaSuccess) return fail(std::string("begin the body's capture: ") + cudaGetErrorName(r));
    std::string launch_error;
    try {
        f(s);
    } catch (const std::exception& ex) {
        launch_error = ex.what();
    }
    k_while_count<<<1, 1, 0, s>>>(counter, passes, handle);
    cudaGraph_t same = nullptr;
    const cudaError_t ended = cudaStreamEndCapture(s, &same);
    if (!launch_error.empty()) return fail("the body's launch: " + launch_error);
    if (ended != cudaSuccess) return fail(std::string("end the body's capture: ") + cudaGetErrorName(ended));
    r = cudaGraphInstantiate(&e, g, 0);
    if (r != cudaSuccess) return fail(std::string("instantiate: ") + cudaGetErrorName(r));
    (void)cudaGraphDestroy(g);
    return e;
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (a) the probe
void case_a() {
    const cs::VertexPattern vp = grid_pattern();
    cs::DissectionTree tree;
    const std::vector<int> perm = cs::nested_dissection(vp, 16, &tree);
    const SpMat A = permuted_system(vp, perm, 0x5B2u);
    Llt llt;
    llt.compute(A);
    assert(llt.info() == Eigen::Success);
    const SpMat& L = llt.factor();
    const std::vector<int> lp(L.outerIndexPtr(), L.outerIndexPtr() + kN + 1), li(L.innerIndexPtr(), L.innerIndexPtr() + lp[size_t(kN)]);
    const cs::SupernodalLayout lay = cs::build_supernodal_layout(tree, lp, li);
    std::printf("(a) the synthetic system: a %d x %d grid, %d rows, nnz(L) %lld; %s\n", kNx, kNy, kN, (long long)li.size(),
                cs::supernodal_text(lay, (long long)li.size()).c_str());
    std::vector<double> panels(static_cast<size_t>(lay.panel_values), 0.0);
    cs::scatter_panels(lay, L.valuePtr(), panels.data());
    // b random; Eigen's references: y = L^-1 b, x = L^-T y
    std::mt19937_64 rng(0xA11u);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::vector<double> hb(static_cast<size_t>(kN));
    for (double& v : hb) v = u(rng);
    Eigen::VectorXd eb = Eigen::Map<const Eigen::VectorXd>(hb.data(), kN);
    const Eigen::VectorXd ey = llt.matrixL().solve(eb);
    const Eigen::VectorXd ex = llt.matrixU().solve(ey);
    const std::vector<double> ref_y(ey.data(), ey.data() + kN), ref_x(ex.data(), ex.data() + kN);
    cudaStream_t s = nullptr;
    CS_CUDA_CHECK(cudaStreamCreateWithFlags(&s, cudaStreamDefault));   // a blocking stream, as Pcg::stream()
    cs::DeviceArray<double> b, y, x, y2, x2;
    b.upload(hb);
    for (cs::DeviceArray<double>* v : {&y, &x, &y2, &x2}) {
        v->resize(size_t(kN));
        v->zero();
    }
    cs::DeviceArray<int> counter;
    counter.resize(1);
    nlohmann::json out;
    int driver = 0, runtime = 0;
    CS_CUDA_CHECK(cudaDriverGetVersion(&driver));
    CS_CUDA_CHECK(cudaRuntimeGetVersion(&runtime));
    out["driver"] = driver;
    out["runtime"] = runtime;
    out["system"] = "a 40 x 30 grid, the 9-point stencil, 3 unknowns a vertex (3,600 rows), ND (leaf 16), Eigen's SimplicialLLT";
    out["layout"] = cs::supernodal_text(lay, (long long)li.size());
    static const char* const form_names[2] = {"cooperative", "per_level"};
    for (int f = 0; f < 2; ++f) {
        const auto form = f == 0 ? cs::SupernodalDevice::Form::Cooperative : cs::SupernodalDevice::Form::PerLevel;
        cs::SupernodalDevice dev(lay, form);
        CS_CUDA_CHECK(cudaMemcpy(dev.values(0), panels.data(), sizeof(double) * panels.size(), cudaMemcpyHostToDevice));
        dev.use_values(0, s);   // buffer 0 in use: its diagonal tiles inverted
        // the direct launches
        cs::supernodal_forward(dev, b.data(), y.data(), s);
        cs::supernodal_backward(dev, y.data(), x.data(), s);
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        const std::vector<double> dy = down(y.data(), size_t(kN)), dx = down(x.data(), size_t(kN));
        const double ey_rel = rel_inf(dy, ref_y), ex_rel = rel_inf(dx, ref_x);
        std::printf("(a) %s: the grid %d blocks (%d co-resident), %d levels; the direct forward against Eigen's L^-1 b %.3e, the backward "
                    "against L^-T y %.3e (bound 1e-12)\n", form_names[f], dev.grid(), dev.co_resident(), dev.levels(), ey_rel, ex_rel);
        assert(ey_rel <= 1e-12 && ex_rel <= 1e-12);
        nlohmann::json& J = out[form_names[f]];
        J["grid"] = dev.grid();
        J["co_resident"] = dev.co_resident();
        J["levels"] = dev.levels();
        J["direct_vs_eigen"] = {{"forward", ey_rel}, {"backward", ex_rel}};
        // a plain graph: the forward, then the backward
        const auto pair = [&](cudaStream_t q) {
            cs::supernodal_forward(dev, b.data(), y2.data(), q);
            cs::supernodal_backward(dev, y2.data(), x2.data(), q);
        };
        std::string err;
        y2.zero(), x2.zero();
        cudaGraphExec_t ge = capture_plain(s, pair, err);
        bool plain_ok = false;
        if (ge) {
            for (int k = 0; k < 3; ++k) CS_CUDA_CHECK(cudaGraphLaunch(ge, s));
            CS_CUDA_CHECK(cudaStreamSynchronize(s));
            plain_ok = same_bits(down(y2.data(), size_t(kN)), dy) && same_bits(down(x2.data(), size_t(kN)), dx);
            CS_CUDA_CHECK(cudaGraphExecDestroy(ge));
        }
        std::printf("(a) %s in a plain graph: %s\n", form_names[f],
                    ge ? (plain_ok ? "captured, 3 launches bit for bit the direct" : "captured, DIFFERS from the direct")
                       : ("refused: " + err).c_str());
        J["plain_graph"] = ge != nullptr;
        J["plain_graph_bits"] = plain_ok;
        if (!ge) J["plain_graph_error"] = err;
        // a WHILE node's body: the pair, then the counter, 5 passes (each pass the same input, the same output)
        y2.zero(), x2.zero();
        err.clear();
        cudaGraphExec_t we = capture_while(s, counter.data(), 5, pair, err);
        bool while_ok = false;
        int passes = 0;
        if (we) {
            CS_CUDA_CHECK(cudaGraphLaunch(we, s));
            CS_CUDA_CHECK(cudaStreamSynchronize(s));
            passes = down(counter.data(), 1)[0];
            while_ok = passes == 5 && same_bits(down(y2.data(), size_t(kN)), dy) && same_bits(down(x2.data(), size_t(kN)), dx);
            CS_CUDA_CHECK(cudaGraphExecDestroy(we));
        }
        std::printf("(a) %s inside a conditional WHILE node's body: %s\n", form_names[f],
                    we ? (while_ok ? "captured, 5 passes, bit for bit the direct" : "captured, DIFFERS from the direct (or the passes)")
                       : ("refused: " + err).c_str());
        J["while_body"] = we != nullptr;
        J["while_body_bits"] = while_ok;
        J["while_passes"] = passes;
        if (!we) J["while_body_error"] = err;
        // a capture or replay must not differ from the direct launch where it is accepted
        assert(!ge || plain_ok);
        assert(!we || while_ok);
        if (f == 1) assert(ge && we);   // ordinary kernels: the refused form itself is always capturable
    }
    // the answer for kSupernodalCoopInWhileBody (the constant stays as recorded in section 3)
    const bool coop_while = out["cooperative"]["while_body"].get<bool>() && out["cooperative"]["while_body_bits"].get<bool>();
    out["answer_coop_in_while_body"] = coop_while;
    std::printf("(a) the answer: the cooperative kernel %s inside a WHILE body (kSupernodalCoopInWhileBody %s)\n",
                coop_while ? "IS captured and bit for bit" : "is REFUSED", cs::kSupernodalCoopInWhileBody ? "true" : "false");
    const std::string path = out_dir() + "s7_supernodal_capture.json";
    std::ofstream(path) << out.dump(1) << "\n";
    std::printf("(a) written to %s\n", path.c_str());
    assert(coop_while == cs::kSupernodalCoopInWhileBody);   // the constant is the recorded answer
    CS_CUDA_CHECK(cudaStreamDestroy(s));
}

// ---------------------------------------------------------------------------------------------------------------------------------
// The plane: launch_e4.json's bodies with the wall term on all its cloth triangles (test_shell_factor's make_shell)
using cs::real;
using cs::real3;
constexpr double kH = 1.28205e-4;

struct Walls {
    cs::DeviceArray<int3> ids;
    cs::DeviceArray<real3> normals;
    cs::DeviceArray<real> K, g;
    int n = 0;
};
std::unique_ptr<Walls> add_walls(cs::Stepper& st, const cs::Scene& sc) {
    auto W = std::make_unique<Walls>();
    st.enable_wall_term();
    const std::vector<real> mass = down(st.device_mass(), size_t(sc.n_vertices));
    std::vector<int3> h_ids;
    std::vector<real3> h_n;
    std::vector<real> h_K;
    for (size_t f = 0; f < sc.surf_tris.size(); ++f) {
        const cs::BodyInfo& bi = sc.bodies[size_t(sc.surf_tri_body[f])];
        if (bi.kind != cs::BodyKind::Deformable || bi.material_id < 0) continue;
        if (!cs::is_cloth_model(sc.materials[size_t(bi.material_id)].model)) continue;
        const auto& t = sc.surf_tris[f];
        const Eigen::Vector3d a = sc.x0.col(t[0]), b = sc.x0.col(t[1]), c = sc.x0.col(t[2]);
        const Eigen::Vector3d nn = (b - a).cross(c - a).normalized();
        const double m = (mass[size_t(t[0])] + mass[size_t(t[1])] + mass[size_t(t[2])]) / 3.0;
        h_ids.push_back(make_int3(t[0], t[1], t[2]));
        h_n.push_back(real3{nn.x(), nn.y(), nn.z()});
        for (double v : {m, 0.0, 0.0, m, 0.0, m}) h_K.push_back(v);
    }
    W->n = int(h_ids.size());
    W->ids.upload(h_ids);
    W->normals.upload(h_n);
    W->K.upload(h_K);
    W->g.resize(size_t(3) * size_t(std::max(W->n, 1)));
    W->g.zero();
    cs::WallTerm* w = st.wall_term();
    w->set_walls(W->n, W->ids.data(), W->normals.data(), W->K.data());
    w->throw_if_bad();
    w->set_targets(W->g.data());
    assert(w->enabled());
    return W;
}
cs::SceneDesc plane_desc() {
    cs::SceneDesc d = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "aero/launch_e4.json");
    d.air.reset();   // the shell alone (a coupled config's bodies)
    d.simulation.save_bgeo = false;
    return d;
}

// The three factors of (b)-(d), sampled from the same step-0 sources
struct PlaneFactors {
    cs::Scene scene;
    std::unique_ptr<cs::Stepper> st;
    std::unique_ptr<Walls> walls;
    std::unique_ptr<cs::BsrPattern> P;
    std::unique_ptr<cs::ShellFactor> b2, b2_again, b1;
    cudaStream_t pcg = nullptr;
};
std::unique_ptr<PlaneFactors> g_plane;

PlaneFactors& plane() {
    if (g_plane) return *g_plane;
    g_plane = std::make_unique<PlaneFactors>();
    PlaneFactors& F = *g_plane;
    F.scene = cs::build_scene(plane_desc());
    F.st = std::make_unique<cs::Stepper>(F.scene);
    F.st->set_time_based(true);
    F.st->set_step(kH);
    F.walls = add_walls(*F.st, F.scene);
    F.P = std::make_unique<cs::BsrPattern>(cs::BsrPattern::build(F.scene));
    CS_CUDA_CHECK(cudaStreamCreateWithFlags(&F.pcg, cudaStreamDefault));   // a blocking stream, as Pcg::stream()
    const int n = F.scene.n_free;
    const std::vector<int> hinges = F.st->debug_hinge_vertices();
    cs::ShellFactor::Config c2;
    c2.max_wall_triangles = F.walls->n;
    c2.trsv = 1;   // (b2): ND forced
    cs::ShellFactor::Config c1 = c2;
    c1.trsv = 0;   // (b1) on the same ordering
    c1.ordering = int(cs::FactorOrdering::NestedDissection);
    F.b2 = std::make_unique<cs::ShellFactor>(n, F.P->h_row_ptr, F.P->h_col_idx, hinges, c2);
    F.b2_again = std::make_unique<cs::ShellFactor>(n, F.P->h_row_ptr, F.P->h_col_idx, hinges, c2);
    F.b1 = std::make_unique<cs::ShellFactor>(n, F.P->h_row_ptr, F.P->h_col_idx, hinges, c1);
    std::printf("the plane: %s\n", cs::symbolic_text(F.b2->report()).c_str());
    assert(F.b2->usable() && F.b1->usable() && F.b2->report().supernodal && !F.b1->report().supernodal);
    assert(F.b2->report().used == cs::FactorOrdering::NestedDissection && F.b1->report().used == cs::FactorOrdering::NestedDissection);
    assert(F.b2->device().supernodal() && !F.b1->device().supernodal() && F.b2->supernodal_layout() && !F.b1->supernodal_layout());
    F.st->solve();
    const cs::FactorSources src = F.st->debug_factor_sources();
    cs::FactorJob job;
    job.step = 0;
    job.h = kH;
    {
        const std::vector<int>& h = F.st->held_host();
        job.held.assign(size_t(n), 0);
        for (size_t v = 0; v < h.size() && v < size_t(n); ++v) job.held[v] = h[v] ? 1 : 0;
    }
    for (cs::ShellFactor* f : {F.b2.get(), F.b2_again.get(), F.b1.get()}) {
        f->sample(src, 0, job);
        assert(f->swap(F.pcg) && f->has_factor() && f->serial() == 1);
    }
    F.st->commit();
    CS_CUDA_CHECK(cudaStreamSynchronize(F.pcg));
    return F;
}

// y_in = P r (y_in[iperm[i]] = r_i), the solve, z_i = y_out[iperm[i]]
std::vector<double> device_solve(const cs::FactorDevice& D, const std::vector<double>& r, cudaStream_t s) {
    const int N = D.rows();
    const std::vector<int> iperm = down(D.d_iperm(), size_t(N));
    std::vector<double> y(static_cast<size_t>(N)), z(static_cast<size_t>(N));
    for (int i = 0; i < N; ++i) y[size_t(iperm[size_t(i)])] = r[size_t(i)];
    CS_CUDA_CHECK(cudaMemcpy(D.y_in(), y.data(), sizeof(double) * size_t(N), cudaMemcpyHostToDevice));
    D.solve_permuted(s);
    CS_CUDA_CHECK(cudaStreamSynchronize(s));
    const std::vector<double> yo = down(D.y_out(), size_t(N));
    for (int i = 0; i < N; ++i) z[size_t(i)] = yo[size_t(iperm[size_t(i)])];
    return z;
}

// (b) the layout
void case_b() {
    PlaneFactors& F = plane();
    const cs::SupernodalLayout& L = *F.b2->supernodal_layout();
    const cs::FactorDevice& D = F.b2->device();
    const long long nnz = D.nnz();
    const int N = D.rows();
    std::printf("(b) the plane's A_P with ND: %s\n", cs::supernodal_text(L, nnz).c_str());
    assert(L.panel_values >= nnz && (long long)L.scatter.size() == nnz && D.upload_count() == L.panel_values);
    assert(nnz == F.b2->report().nnz[int(cs::FactorOrdering::NestedDissection)]);
    // every L entry scattered once, inside the panels
    std::vector<long long> pos = L.scatter;
    std::sort(pos.begin(), pos.end());
    assert(pos.front() >= 0 && pos.back() < L.panel_values);
    assert(std::adjacent_find(pos.begin(), pos.end()) == pos.end());
    // the device's panels after the upload: the worker's L scattered here, bit for bit; zero elsewhere
    std::vector<double> lx, panels, none;
    F.b2->debug_factor_values(lx);
    D.debug_download(F.b2->debug_factor_buffer(), panels, none);
    std::vector<double> expect(static_cast<size_t>(L.panel_values), 0.0);
    cs::scatter_panels(L, lx.data(), expect.data());
    assert((long long)panels.size() == L.panel_values && same_bits(panels, expect) && none.empty());
    long long zeros = 0;
    for (double v : panels) zeros += v == 0.0;
    // the layout's structure: the columns contiguous; R_s ascending, below the node, in its ancestors' columns; the levels; the gathers
    std::vector<int> owner(static_cast<size_t>(N), -1);
    for (int s = 0; s < L.n_nodes; ++s)
        for (int k = L.col0[size_t(s)]; k < L.col0[size_t(s)] + L.ncols[size_t(s)]; ++k) owner[size_t(k)] = s;
    const auto is_ancestor = [&](int a, int s) {
        for (int p = L.parent[size_t(s)]; p >= 0; p = L.parent[size_t(p)])
            if (p == a) return true;
        return false;
    };
    long long rows_total = 0, gathered = 0;
    for (int s = 0; s < L.n_nodes; ++s) {
        assert(owner[size_t(L.col0[size_t(s)])] == s);
        const int p = L.parent[size_t(s)];
        if (p >= 0) assert(L.level[size_t(p)] > L.level[size_t(s)]);
        for (int r = L.rows_ptr[size_t(s)]; r < L.rows_ptr[size_t(s) + 1]; ++r) {
            const int i = L.rows[size_t(r)];
            assert(i >= L.col0[size_t(s)] + L.ncols[size_t(s)] && is_ancestor(owner[size_t(i)], s));
            if (r > L.rows_ptr[size_t(s)]) assert(i > L.rows[size_t(r) - 1]);
        }
        rows_total += L.rows_ptr[size_t(s) + 1] - L.rows_ptr[size_t(s)];
        int prev_d = -1;
        for (int g = L.gather_ptr[size_t(s)]; g < L.gather_ptr[size_t(s) + 1]; ++g) {
            const int d = L.gather_d[size_t(g)];
            assert(d >= prev_d && is_ancestor(s, d));   // the descendants in postorder
            prev_d = d;
            for (int t = 0; t < L.gather_count[size_t(g)]; ++t)
                assert(L.rows[size_t(L.rows_ptr[size_t(d)] + L.gather_rpos[size_t(g)] + t)] == L.col0[size_t(s)] + L.gather_col[size_t(g)] + t);
            gathered += L.gather_count[size_t(g)];
        }
    }
    int roots = 0;
    for (int s = 0; s < L.n_nodes; ++s) roots += L.parent[size_t(s)] < 0;
    std::printf("(b) every L entry scattered once (%lld distinct positions in %lld panel values; %lld panel zeros, %lld of them off L's "
                "pattern); the uploaded panels the worker's L bit for bit; %d roots; sum |R_s| %lld, every row gathered once (%lld); "
                "padding %.4f\n", nnz, L.panel_values, zeros, L.panel_values - nnz, roots, rows_total, gathered,
                double(L.panel_values) / double(nnz));
    assert(gathered == rows_total);
    // the levels' work (the forward's multiply-adds: a node's triangle n (n + 1) / 2 and rectangle n |R_s|), for the record
    for (int l = 0; l < L.n_levels; ++l) {
        long long sum = 0, mx = 0, tri_mx = 0;
        int nmax = 0, mmax = 0;
        for (int k = L.level_ptr[size_t(l)]; k < L.level_ptr[size_t(l) + 1]; ++k) {
            const int s = L.level_nodes[size_t(k)];
            const long long n = L.ncols[size_t(s)], m = L.rows_ptr[size_t(s) + 1] - L.rows_ptr[size_t(s)];
            const long long w = n * (n + 1) / 2 + n * m;
            sum += w, mx = std::max(mx, w), tri_mx = std::max(tri_mx, n * (n + 1) / 2);
            nmax = std::max(nmax, int(n)), mmax = std::max(mmax, int(m));
        }
        std::printf("(b) level %d: %d nodes, the largest %d columns, the most rows %d; multiply-adds %lld (the largest node %lld, its "
                    "triangle at most %lld)\n", l, L.level_ptr[size_t(l) + 1] - L.level_ptr[size_t(l)], nmax, mmax, sum, mx, tri_mx);
    }
}

// (c) (b2) against (b1) and Eigen
void case_c() {
    PlaneFactors& F = plane();
    std::vector<double> l2, l1;
    F.b2->debug_factor_values(l2);
    F.b1->debug_factor_values(l1);
    assert(same_bits(l2, l1));   // the same L
    const int N = F.b2->device().rows();
    std::mt19937_64 rng(0xC0DEu);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    double worst_b1 = 0, worst_eigen = 0;
    for (int k = 0; k < 20; ++k) {
        std::vector<double> r(static_cast<size_t>(N)), zh;
        for (double& v : r) v = u(rng);
        const std::vector<double> z2 = device_solve(F.b2->device(), r, F.pcg);
        const std::vector<double> z1 = device_solve(F.b1->device(), r, F.pcg);
        F.b2->debug_host_solve(r, zh);
        worst_b1 = std::max(worst_b1, rel_inf(z2, z1));
        worst_eigen = std::max(worst_eigen, rel_inf(z2, zh));
    }
    std::printf("(c) 20 random r on the same L: (b2)'s z against (b1)'s max |dz| / max |z| %.3e (bound 1e-11, P2-RA22), against Eigen's "
                "host solve %.3e (bound 1e-10)\n", worst_b1, worst_eigen);
    assert(worst_b1 <= 1e-11 && worst_eigen <= 1e-10);
}

// (d) the bits
void case_d() {
    PlaneFactors& F = plane();
    const cs::FactorDevice& D = F.b2->device();
    const int N = D.rows();
    std::mt19937_64 rng(0xD1Du);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::vector<double> y(static_cast<size_t>(N));
    for (double& v : y) v = u(rng);
    const auto load = [&](const cs::FactorDevice& d) {
        CS_CUDA_CHECK(cudaMemcpy(d.y_in(), y.data(), sizeof(double) * size_t(N), cudaMemcpyHostToDevice));
        CS_CUDA_CHECK(cudaMemset(const_cast<double*>(d.y_out()), 0, sizeof(double) * size_t(N)));
    };
    load(D);
    D.solve_permuted(F.pcg);
    CS_CUDA_CHECK(cudaStreamSynchronize(F.pcg));
    const std::vector<double> ref = down(D.y_out(), size_t(N));
    int same = 0;
    for (int k = 0; k < 100; ++k) {
        D.solve_permuted(F.pcg);
        CS_CUDA_CHECK(cudaStreamSynchronize(F.pcg));
        same += same_bits(down(D.y_out(), size_t(N)), ref);
    }
    const cs::FactorDevice& D2 = F.b2_again->device();
    load(D2);
    D2.solve_permuted(F.pcg);
    CS_CUDA_CHECK(cudaStreamSynchronize(F.pcg));
    const bool twin = same_bits(down(D2.y_out(), size_t(N)), ref);
    // a captured graph, a WHILE body (5 passes of the same solve)
    std::string err;
    load(D);
    cudaGraphExec_t ge = capture_plain(F.pcg, [&](cudaStream_t q) { D.solve_permuted(q); }, err);
    assert(ge != nullptr);
    CS_CUDA_CHECK(cudaGraphLaunch(ge, F.pcg));
    CS_CUDA_CHECK(cudaStreamSynchronize(F.pcg));
    const bool graph = same_bits(down(D.y_out(), size_t(N)), ref);
    CS_CUDA_CHECK(cudaGraphExecDestroy(ge));
    cs::DeviceArray<int> counter;
    counter.resize(1);
    load(D);
    cudaGraphExec_t we = capture_while(F.pcg, counter.data(), 5, [&](cudaStream_t q) { D.solve_permuted(q); }, err);
    assert(we != nullptr);
    CS_CUDA_CHECK(cudaGraphLaunch(we, F.pcg));
    CS_CUDA_CHECK(cudaStreamSynchronize(F.pcg));
    const bool body = same_bits(down(D.y_out(), size_t(N)), ref) && down(counter.data(), 1)[0] == 5;
    CS_CUDA_CHECK(cudaGraphExecDestroy(we));
    // the per-level form on the same layout and panels against the cooperative form (the factor's own)
    const cs::SupernodalLayout& L = *F.b2->supernodal_layout();
    std::vector<double> panels, none;
    D.debug_download(F.b2->debug_factor_buffer(), panels, none);
    cs::SupernodalDevice per(L, cs::SupernodalDevice::Form::PerLevel);
    CS_CUDA_CHECK(cudaMemcpy(per.values(0), panels.data(), sizeof(double) * panels.size(), cudaMemcpyHostToDevice));
    per.use_values(0, F.pcg);
    cs::DeviceArray<double> yi, ym, yo;
    yi.upload(y);
    ym.resize(size_t(N));
    yo.resize(size_t(N));
    cs::supernodal_forward(per, yi.data(), ym.data(), F.pcg);
    cs::supernodal_backward(per, ym.data(), yo.data(), F.pcg);
    CS_CUDA_CHECK(cudaStreamSynchronize(F.pcg));
    const bool forms = same_bits(down(yo.data(), size_t(N)), ref);
    const cs::SupernodalDevice& coop = *D.supernodal_device();
    std::printf("(d) the plane's (b2) solve (the %s form, grid %d blocks of %d co-resident, %d levels): 100 repeats %d bit for bit; a second, "
                "independently built device %s; in a captured graph %s; inside a WHILE body (5 passes) %s; the per-level form %s\n",
                coop.form() == cs::SupernodalDevice::Form::Cooperative ? "cooperative" : "per-level", coop.grid(), coop.co_resident(),
                coop.levels(), same, twin ? "bit for bit" : "DIFFERS", graph ? "bit for bit" : "DIFFERS", body ? "bit for bit" : "DIFFERS",
                forms ? "bit for bit" : "DIFFERS");
    assert(same == 100 && twin && graph && body && forms);
    // the record: the per-level form's launches timed one by one (the medians of 200 rounds), where a solve's time goes
    double fsum = 0, bsum = 0;
    for (const auto& [what, ms] : coop.debug_level_times(yi.data(), ym.data(), yo.data(), F.pcg, 200)) {
        std::printf("(d) %s: %.1f us\n", what.c_str(), 1e3 * ms);
        (what.rfind("forward", 0) == 0 ? fsum : bsum) += ms;
    }
    std::printf("(d) the per-level launches' sums: the forward %.1f us, the backward %.1f us\n", 1e3 * fsum, 1e3 * bsum);
}

// (e) the PCG on the plane's systems with (b2) and (b1)
void case_e() {
    const cs::Scene scene = cs::build_scene(plane_desc());
    const double rel = scene.desc.linear_solver.rel_tol;
    cs::Stepper s2(scene), s1(scene);
    std::unique_ptr<Walls> w2, w1;
    for (cs::Stepper* st : {&s2, &s1}) {
        st->set_time_based(true);
        st->set_step(kH);
    }
    w2 = add_walls(s2, scene);
    w1 = add_walls(s1, scene);
    s2.debug_factor_trsv(1);
    s1.debug_factor_trsv(0);
    for (cs::Stepper* st : {&s2, &s1}) {
        st->set_shell_preconditioner(cs::ShellPreconditioner::Factor);
        st->debug_factor_crosscheck(true);
    }
    assert(s2.shell_factor()->device().supernodal() && !s1.shell_factor()->device().supernodal());
    int rows = 0, on_factor = 0, off_by_one = 0, worse = 0;
    long long it2 = 0, it1 = 0;
    double worst2 = 0, worst1 = 0;
    for (int k = 0; k < 12; ++k) {
        s2.step();
        s1.step();
        const std::vector<cs::Stepper::FactorCrosscheckRow> r2 = s2.take_factor_crosscheck_rows(), r1 = s1.take_factor_crosscheck_rows();
        if (r2.size() != r1.size())
            std::printf("(e) step %d: %zu Newton steps with (b2), %zu with (b1)\n", k, r2.size(), r1.size());
        assert(r2.size() == r1.size());
        for (size_t i = 0; i < r2.size(); ++i) {
            const cs::Stepper::FactorCrosscheckRow &a = r2[i], &b = r1[i];
            ++rows;
            assert(a.on_factor == b.on_factor && a.conv_run && b.conv_run);
            assert(a.rd_ratio_run <= rel * (1 + 1e-12) && b.rd_ratio_run <= rel * (1 + 1e-12));
            worst2 = std::max(worst2, a.rd_ratio_run / rel), worst1 = std::max(worst1, b.rd_ratio_run / rel);
            if (!a.on_factor) continue;
            ++on_factor;
            it2 += a.iters_run, it1 += b.iters_run;
            const int d = a.iters_run - b.iters_run;
            if (d != 0) ++off_by_one;
            if (std::abs(d) > 1) {
                ++worse;
                std::printf("(e) step %d solve %d Newton step %d: (b2) %d iterations, (b1) %d\n", k, a.solve, a.newton, a.iters_run, b.iters_run);
            }
        }
    }
    std::printf("(e) the plane, 12 steps under the crosscheck: %d Newton steps each (%d on the factor, from step 3): the iterations "
                "(b2) %lld, (b1) %lld; %d rows differing by one, %d by more (bound +-1); every solve converged on the criterion (the "
                "largest rd/rd0 over rel_tol %.6f with (b2), %.6f with (b1))\n", rows, on_factor, it2, it1, off_by_one, worse, worst2, worst1);
    assert(on_factor > 0 && worse == 0);
    // the us a triangular solve: the medians of 1,000 interleaved rounds by events
    cudaStream_t s = nullptr;
    CS_CUDA_CHECK(cudaStreamCreateWithFlags(&s, cudaStreamDefault));
    const cs::FactorDevice::SolveTimes t2 = s2.shell_factor()->device().debug_solve_times(s, 1000);
    const cs::FactorDevice::SolveTimes t1 = s1.shell_factor()->device().debug_solve_times(s, 1000);
    CS_CUDA_CHECK(cudaStreamDestroy(s));
    std::printf("(e) the us a triangular solve (events, the median of 1,000): (b2) the forward %.1f us, the backward %.1f us, the pair %.1f "
                "us; (b1) L %.1f us, U %.1f us, the pair %.1f us; the pair (b1) / (b2) %.1f\n", 1e3 * t2.l, 1e3 * t2.u, 1e3 * t2.pair,
                1e3 * t1.l, 1e3 * t1.u, 1e3 * t1.pair, t1.pair / t2.pair);
    nlohmann::json out;
    out["scene"] = "launch_e4.json's bodies, the wall term on all cloth triangles, h = 1.28205e-4 s; the factor sampled at step 0";
    out["reps"] = 1000;
    out["b2_us"] = {{"forward", 1e3 * t2.l}, {"backward", 1e3 * t2.u}, {"pair", 1e3 * t2.pair}};
    out["b1_us"] = {{"L", 1e3 * t1.l}, {"U", 1e3 * t1.u}, {"pair", 1e3 * t1.pair}};
    out["pcg_iterations"] = {{"b2", it2}, {"b1", it1}, {"rows_on_factor", on_factor}, {"rows_differing", off_by_one}};
    out["layout"] = cs::symbolic_text(s2.shell_factor()->report());
    const std::string path = out_dir() + "s7_supernodal_times.json";
    std::ofstream(path) << out.dump(1) << "\n";
    std::printf("(e) written to %s\n", path.c_str());
}

// ---------------------------------------------------------------------------------------------------------------------------------
// (f) T9-M4 (ii) (Task 9's review, folded into S7 phase 2 Task 11): the block-strided loop of the cooperative kernels (k += gridDim.x: a
// block taking several nodes of one level, its shared memory reused and its pipeline waited across the nodes; the split levels' items
// strided over fewer warps) on (a)'s synthetic layout, the cooperative grid capped below the widest level (debug_cap_grid: the
// occupancy cap lowered) at 1, 2, 3, 7 and widest - 1 blocks: the forward's y and the backward's x bit for bit the per-level form's
// (one block a node), and twice the same bits
void case_f() {
    const cs::VertexPattern vp = grid_pattern();
    cs::DissectionTree tree;
    const std::vector<int> perm = cs::nested_dissection(vp, 16, &tree);
    const SpMat A = permuted_system(vp, perm, 0x5B2u);
    Llt llt;
    llt.compute(A);
    assert(llt.info() == Eigen::Success);
    const SpMat& L = llt.factor();
    const std::vector<int> lp(L.outerIndexPtr(), L.outerIndexPtr() + kN + 1), li(L.innerIndexPtr(), L.innerIndexPtr() + lp[size_t(kN)]);
    const cs::SupernodalLayout lay = cs::build_supernodal_layout(tree, lp, li);
    std::vector<double> panels(static_cast<size_t>(lay.panel_values), 0.0);
    cs::scatter_panels(lay, L.valuePtr(), panels.data());
    int widest = 0, wide_levels = 0;
    for (int l = 0; l < lay.n_levels; ++l) widest = std::max(widest, lay.level_ptr[size_t(l) + 1] - lay.level_ptr[size_t(l)]);
    std::mt19937_64 rng(0xF11u);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    std::vector<double> hb(static_cast<size_t>(kN));
    for (double& v : hb) v = u(rng);
    cudaStream_t s = nullptr;
    CS_CUDA_CHECK(cudaStreamCreateWithFlags(&s, cudaStreamDefault));
    cs::DeviceArray<double> b, y, x;
    b.upload(hb);
    y.resize(size_t(kN));
    x.resize(size_t(kN));
    const auto solve = [&](const cs::SupernodalDevice& dev, std::vector<double>& hy, std::vector<double>& hx) {
        y.zero(), x.zero();
        cs::supernodal_forward(dev, b.data(), y.data(), s);
        cs::supernodal_backward(dev, y.data(), x.data(), s);
        CS_CUDA_CHECK(cudaStreamSynchronize(s));
        hy = down(y.data(), size_t(kN)), hx = down(x.data(), size_t(kN));
    };
    std::vector<double> ref_y, ref_x;
    {
        cs::SupernodalDevice per(lay, cs::SupernodalDevice::Form::PerLevel);
        CS_CUDA_CHECK(cudaMemcpy(per.values(0), panels.data(), sizeof(double) * panels.size(), cudaMemcpyHostToDevice));
        per.use_values(0, s);
        solve(per, ref_y, ref_x);
    }
    std::string caps;
    for (const int cap : {1, 2, 3, 7, widest - 1}) {
        cs::SupernodalDevice coop(lay, cs::SupernodalDevice::Form::Cooperative);
        const int full = coop.grid();
        coop.debug_cap_grid(cap);
        assert(coop.grid() == std::min(full, cap) && coop.grid() < widest);   // the widest level wider than the grid
        CS_CUDA_CHECK(cudaMemcpy(coop.values(0), panels.data(), sizeof(double) * panels.size(), cudaMemcpyHostToDevice));
        coop.use_values(0, s);
        std::vector<double> y1, x1, y2, x2;
        solve(coop, y1, x1);
        solve(coop, y2, x2);
        const bool ok = same_bits(y1, ref_y) && same_bits(x1, ref_x) && same_bits(y2, y1) && same_bits(x2, x1);
        int wider = 0;
        for (int l = 0; l < lay.n_levels; ++l) wider += lay.level_ptr[size_t(l) + 1] - lay.level_ptr[size_t(l)] > coop.grid() ? 1 : 0;
        wide_levels = std::max(wide_levels, wider);
        std::printf("(f) the cooperative grid capped at %d blocks (of %d): %d of %d levels wider than the grid; the forward and the "
                    "backward %s the per-level form's, twice\n", coop.grid(), full, wider, lay.n_levels,
                    ok ? "bit for bit" : "DIFFER from");
        assert(ok && wider > 0);
        caps += (caps.empty() ? "" : ", ") + std::to_string(coop.grid());
    }
    std::printf("(f) the block-strided loop: the widest level %d nodes; the grid capped at %s blocks: bit for bit the per-level form\n",
                widest, caps.c_str());
    CS_CUDA_CHECK(cudaStreamDestroy(s));
}

}  // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    const std::string only = argc > 1 ? argv[1] : "";   // a case's letter to run that case alone
    const auto run = [&](const char* letter, void (*f)()) {
        if (only.empty() || only == letter) f();
    };
    run("a", case_a);
    run("b", case_b);
    run("c", case_c);
    run("d", case_d);
    run("e", case_e);
    run("f", case_f);
    if (g_plane) CS_CUDA_CHECK(cudaStreamDestroy(g_plane->pcg));
    g_plane.reset();
    std::printf("test_supernodal_solve: OK\n");
    return 0;
}
