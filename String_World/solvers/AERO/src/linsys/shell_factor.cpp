// src/linsys/shell_factor.cpp - S7 phase 2 Task 6 (spec 7.2; P2-RA5 to P2-RA11): the shell factor's host side. C++20, host only (Eigen
// 3.4's AMD and SimplicialLLT; the CUDA runtime API for the pinned memory, the upload stream and its events; no contact_solver device
// header, no Cirrus header), compiled into cs_device through its linsys/*.cpp glob.
#include "linsys/shell_factor.h"

#include "core/cuda_check.h"
#include "core/log.h"
#include "linsys/factor_device.h"
#include "linsys/supernodal_solve.cuh"   // Task 9: (b2)'s layout (declarations only: no kernel syntax)

#include <Eigen/OrderingMethods>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
#include <mutex>
#include <new>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>

namespace cs {

namespace {

using SpMat = Eigen::SparseMatrix<double, Eigen::ColMajor, int>;
using Clock = std::chrono::steady_clock;
double ms(Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); }

// Eigen's SimplicialLLT on a matrix already ordered (NaturalOrdering, the upper triangle), its protected members read through a
// derived class (Eigen 3.4.0's SimplicialCholeskyBase: m_matrix, the factor L column-major; m_parent, the elimination tree).
template <class M>
struct SymbolicLLT : Eigen::SimplicialLLT<M, Eigen::Upper, Eigen::NaturalOrdering<int>> {
    long long nnz_L() const { return this->m_matrix.outerIndexPtr()[this->m_matrix.cols()]; }   // after analyzePattern
    const auto& parent() const { return this->m_parent; }                                         // the elimination tree
    const auto& matrix() const { return this->m_matrix; }                                         // L, column-major, after factorize
    // factorize() as SimplicialCholeskyBase::factorize takes it for NaturalOrdering and Upper (the input as it is, no copy:
    // SimplicialCholesky.h's m_P.size() == 0 && Upper branch), without the (n + 1)-int temporary header it constructs first: the
    // worker allocates nothing (factorize_preordered's three n-sized scratch arrays are on the stack below Eigen's 128 KB limit for
    // n <= 16,384 rows, the heap above it; host memory either way, never device memory)
    void factorize_in_place(const M& a) { this->template factorize_preordered<false>(a); }
};
using Llt = SymbolicLLT<SpMat>;

// the scalar pattern of A_P (both triangles, the vertex pattern's 3 x 3 blocks dense), ones, columns' rows ascending
SpMat scalar_pattern(const VertexPattern& p) {
    const int N = 3 * p.n;
    SpMat C(N, N);
    C.resizeNonZeros(Eigen::Index(9) * Eigen::Index(p.col.size()));
    int* outer = C.outerIndexPtr();
    int* inner = C.innerIndexPtr();
    double* val = C.valuePtr();
    int at = 0;
    outer[0] = 0;
    for (int v = 0; v < p.n; ++v)   // column 3v + b holds rows 3u + a over row v's columns u (the pattern is symmetric)
        for (int b = 0; b < 3; ++b) {
            for (int k = p.ptr[size_t(v)]; k < p.ptr[size_t(v) + 1]; ++k)
                for (int a = 0; a < 3; ++a) {
                    inner[at] = 3 * p.col[size_t(k)] + a;
                    val[at] = 1.0;
                    ++at;
                }
            outer[3 * v + b + 1] = at;
        }
    return C;
}

// The permuted upper triangle of A_P's scalar pattern: entry (i, j) of the original at (min(p_i, p_j), max(p_i, p_j)) (iperm = p), each
// unordered pair once, CSC with every column's rows ascending, values 0
SpMat permuted_upper(const VertexPattern& vp, const std::vector<int>& iperm) {
    const int N = 3 * vp.n;
    std::vector<int> outer(size_t(N) + 1, 0);
    for (int u = 0; u < vp.n; ++u)
        for (int k = vp.ptr[size_t(u)]; k < vp.ptr[size_t(u) + 1]; ++k) {
            const int v = vp.col[size_t(k)];
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) {
                    const int pi = iperm[size_t(3 * u + a)], pj = iperm[size_t(3 * v + b)];
                    if (pi <= pj) ++outer[size_t(pj) + 1];
                }
        }
    for (int c = 0; c < N; ++c) outer[size_t(c) + 1] += outer[size_t(c)];
    SpMat A(N, N);
    A.resizeNonZeros(outer[size_t(N)]);
    std::copy(outer.begin(), outer.end(), A.outerIndexPtr());
    int* inner = A.innerIndexPtr();
    std::vector<int> cursor(outer.begin(), outer.end() - 1);
    for (int u = 0; u < vp.n; ++u)
        for (int k = vp.ptr[size_t(u)]; k < vp.ptr[size_t(u) + 1]; ++k) {
            const int v = vp.col[size_t(k)];
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) {
                    const int pi = iperm[size_t(3 * u + a)], pj = iperm[size_t(3 * v + b)];
                    if (pi <= pj) inner[cursor[size_t(pj)]++] = pi;
                }
        }
    for (int c = 0; c < N; ++c) std::sort(inner + outer[size_t(c)], inner + outer[size_t(c) + 1]);
    std::fill(A.valuePtr(), A.valuePtr() + outer[size_t(N)], 0.0);
    return A;
}

std::vector<int> inverse(const std::vector<int>& perm) {
    std::vector<int> inv(perm.size(), -1);
    for (size_t k = 0; k < perm.size(); ++k) {
        const int i = perm[k];
        if (i < 0 || size_t(i) >= perm.size() || inv[size_t(i)] >= 0) throw std::logic_error("ShellFactor: an ordering is not a permutation");
        inv[size_t(i)] = int(k);
    }
    return inv;
}

std::string grouped(long long v) {
    const bool neg = v < 0;
    std::string d = std::to_string(neg ? -v : v), s;
    for (size_t i = 0; i < d.size(); ++i) {
        if (i && (d.size() - i) % 3 == 0) s += ',';
        s += d[i];
    }
    return neg ? "-" + s : s;
}

// ---- George-Liu nested dissection (spec 7.2: "recursive bisection by BFS level sets") ----
struct Dissector {
    const VertexPattern& p;
    int leaf;
    std::vector<int> order;
    std::vector<int> mark, vis;   // stamps: membership of the part being split, and a BFS's visits
    int stamp = 0;
    DissectionTree tree;

    Dissector(const VertexPattern& pp, int lf) : p(pp), leaf(std::max(lf, 1)), mark(size_t(pp.n), 0), vis(size_t(pp.n), 0) {
        order.reserve(size_t(pp.n));
    }
    int add_node(const std::vector<int>& sorted_vertices) {   // the vertices ordered next, as one dissection node
        const int node = int(tree.first.size());
        tree.first.push_back(int(order.size()));
        tree.count.push_back(int(sorted_vertices.size()));
        tree.parent.push_back(-1);
        order.insert(order.end(), sorted_vertices.begin(), sorted_vertices.end());
        return node;
    }
    // the BFS level structure from root over the vertices stamped `in`, each level in discovery order (neighbours ascending)
    void levels_from(int root, int in, std::vector<std::vector<int>>& levels) {
        levels.clear();
        const int seen = ++stamp;
        vis[size_t(root)] = seen;
        std::vector<int> cur{root}, next;
        while (!cur.empty()) {
            next.clear();
            for (int v : cur)
                for (int k = p.ptr[size_t(v)]; k < p.ptr[size_t(v) + 1]; ++k) {
                    const int w = p.col[size_t(k)];
                    if (mark[size_t(w)] == in && vis[size_t(w)] != seen) {
                        vis[size_t(w)] = seen;
                        next.push_back(w);
                    }
                }
            levels.push_back(cur);
            cur.swap(next);
        }
    }
    // orders the part (its vertices in any order) and returns its dissection roots (one per connected component, or one leaf)
    std::vector<int> dissect(std::vector<int> verts) {
        if (verts.empty()) return {};
        std::sort(verts.begin(), verts.end());
        if (int(verts.size()) <= leaf) return {add_node(verts)};
        const int in = ++stamp;
        for (int v : verts) mark[size_t(v)] = in;
        std::vector<std::vector<int>> comps, levels;
        for (int v : verts) {   // the connected components, in the order of their lowest ids
            if (mark[size_t(v)] != in) continue;   // already in a component (re-stamped below)
            levels_from(v, in, levels);
            std::vector<int> comp;
            for (const auto& l : levels) comp.insert(comp.end(), l.begin(), l.end());
            for (int w : comp) mark[size_t(w)] = -1;   // taken
            std::sort(comp.begin(), comp.end());
            comps.push_back(std::move(comp));
        }
        std::vector<int> roots;
        for (std::vector<int>& comp : comps) {
            if (int(comp.size()) <= leaf) {
                roots.push_back(add_node(comp));
                continue;
            }
            const int cin = ++stamp;
            for (int w : comp) mark[size_t(w)] = cin;
            // the pseudo-peripheral start: from the lowest id, then from the last level's lowest id while the eccentricity grows,
            // at most 5 BFS in all
            std::vector<std::vector<int>> trial;
            levels_from(comp.front(), cin, levels);
            for (int round = 1; round < 5; ++round) {
                const std::vector<int>& last = levels.back();
                const int cand = *std::min_element(last.begin(), last.end());
                levels_from(cand, cin, trial);
                if (trial.size() <= levels.size()) break;
                levels.swap(trial);
            }
            // the separator: the first level at which the cumulative count reaches half the component
            const long long size = (long long)comp.size();
            long long cum = 0;
            size_t m = 0;
            for (; m < levels.size(); ++m) {
                cum += (long long)levels[m].size();
                if (2 * cum >= size) break;
            }
            if (m >= levels.size()) m = levels.size() - 1;
            std::vector<int> below, above, sep = levels[m];
            for (size_t i = 0; i < m; ++i) below.insert(below.end(), levels[i].begin(), levels[i].end());
            for (size_t i = m + 1; i < levels.size(); ++i) above.insert(above.end(), levels[i].begin(), levels[i].end());
            const std::vector<int> rb = dissect(std::move(below));
            const std::vector<int> ra = dissect(std::move(above));
            std::sort(sep.begin(), sep.end());
            const int node = add_node(sep);
            for (int c : rb) tree.parent[size_t(c)] = node;
            for (int c : ra) tree.parent[size_t(c)] = node;
            roots.push_back(node);
        }
        return roots;
    }
};

}  // namespace

// ---------------------------------------------------------------------------------------------------------------------------------
VertexPattern build_p_pattern(int n_free, const std::vector<int>& bsr_row_ptr, const std::vector<int>& bsr_col_idx,
                              const std::vector<int>& hinge_vertices) {
    if (n_free < 0 || int(bsr_row_ptr.size()) != n_free + 1)
        throw std::invalid_argument("build_p_pattern: bsr_row_ptr needs n_free + 1 entries");
    if (hinge_vertices.size() % 4 != 0) throw std::invalid_argument("build_p_pattern: 4 vertices a hinge");
    std::vector<std::vector<int>> rows(static_cast<size_t>(n_free));
    for (int r = 0; r < n_free; ++r) {
        rows[size_t(r)].push_back(r);
        for (int k = bsr_row_ptr[size_t(r)]; k < bsr_row_ptr[size_t(r) + 1]; ++k) {
            const int c = bsr_col_idx[size_t(k)];
            if (c < 0 || c >= n_free) throw std::invalid_argument("build_p_pattern: a BSR column outside [0, n_free)");
            rows[size_t(r)].push_back(c);
        }
    }
    for (size_t h = 0; h < hinge_vertices.size() / 4; ++h)
        for (int k = 0; k < 4; ++k) {
            const int u = hinge_vertices[4 * h + size_t(k)];
            if (u < 0) throw std::invalid_argument("build_p_pattern: a negative hinge vertex");
            if (u >= n_free) continue;
            for (int l = 0; l < 4; ++l) {
                const int v = hinge_vertices[4 * h + size_t(l)];
                if (v >= 0 && v < n_free) rows[size_t(u)].push_back(v);
            }
        }
    VertexPattern p;
    p.n = n_free;
    p.ptr.assign(size_t(n_free) + 1, 0);
    for (int r = 0; r < n_free; ++r) {
        std::vector<int>& row = rows[size_t(r)];
        std::sort(row.begin(), row.end());
        row.erase(std::unique(row.begin(), row.end()), row.end());
        p.col.insert(p.col.end(), row.begin(), row.end());
        p.ptr[size_t(r) + 1] = int(p.col.size());
        std::vector<int>().swap(row);
    }
    return p;
}

std::vector<int> amd_ordering(const VertexPattern& p) {
    const SpMat C = scalar_pattern(p);
    Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> P;
    Eigen::AMDOrdering<int>()(C.selfadjointView<Eigen::Upper>(), P);
    // Eigen's orderings compute the inverse permutation (SimplicialCholesky.h ordering(): stored as m_Pinv): P.indices()[k] is the
    // original index at position k (CSparse's convention), which is this function's perm; test_shell_factor (a) checks the fill
    // against Eigen's own SimplicialLLT<AMDOrdering>
    return std::vector<int>(P.indices().data(), P.indices().data() + P.indices().size());
}

std::vector<int> nested_dissection(const VertexPattern& p, int leaf, DissectionTree* tree) {
    Dissector D(p, leaf);
    std::vector<int> all(static_cast<size_t>(p.n));
    for (int v = 0; v < p.n; ++v) all[size_t(v)] = v;
    (void)D.dissect(std::move(all));
    if (int(D.order.size()) != p.n) throw std::logic_error("nested_dissection: the order does not cover the vertices");
    std::vector<int> perm;
    perm.reserve(size_t(3) * D.order.size());
    for (int v : D.order)
        for (int a = 0; a < 3; ++a) perm.push_back(3 * v + a);
    if (tree) *tree = std::move(D.tree);
    return perm;
}

// The ordering rule (the controller's ruling of 2026-10-27 on Task 7's Step 1, Q2; spec 7.2 amended): among the orderings whose nnz(L)
// is under the cap, those within 25 % of the smallest such fill are eligible; among the eligible the shorter elimination tree wins (the
// level-scheduled triangular solve, on the critical path, follows the tree's height; the factorization and the upload are off it), ties
// by the smaller fill, then AMD. Neither under the cap: the smaller fill (over the cap: no factor for the run).
FactorOrdering choose_ordering(const SymbolicReport& r, int* why) {
    bool under[2], elig[2];
    long long mn = -1;
    for (int o = 0; o < 2; ++o) {
        under[o] = r.nnz[o] <= r.cap;
        if (under[o] && (mn < 0 || r.nnz[o] < mn)) mn = r.nnz[o];
    }
    const int by_fill = r.nnz[1] < r.nnz[0] ? 1 : 0;   // ties AMD
    int c = by_fill, w = 0;   // why: 0 by fill (the other's fill over 25 %), 1 by height, 2 neither under the cap, 3 the other over the
                              // cap, 4 by fill (both eligible, equal heights)
    if (mn < 0) {
        w = 2;
    } else {
        for (int o = 0; o < 2; ++o) elig[o] = under[o] && 4 * r.nnz[o] <= 5 * mn;   // nnz <= 1.25 x the smallest, exactly in integers
        if (elig[0] && elig[1]) {
            if (r.height[0] != r.height[1]) c = r.height[1] < r.height[0] ? 1 : 0, w = 1;
            else w = 4;
        } else {
            c = elig[1] ? 1 : 0;
            w = under[1 - c] ? 0 : 3;
        }
    }
    if (why) *why = w;
    return FactorOrdering(c);
}

std::string symbolic_text(const SymbolicReport& r) {
    static const char* const names[2] = {"AMD", "ND"};
    std::string s = "shell factor: symbolic: ";
    for (int o = 0; o < 2; ++o) {
        char buf[200];
        std::snprintf(buf, sizeof buf, "%s nnz(L) %s (%.1e flops, height %s; %.1f + %.1f ms); ", names[o], grouped(r.nnz[o]).c_str(),
                      r.flops[o], grouped(r.height[o]).c_str(), r.order_ms[o], r.analyze_ms[o]);
        s += buf;
    }
    // the rule's reading: "chosen ND by height 999 against 1,353 (fill 1.15x, within 25 %)"
    int why = 0;
    (void)choose_ordering(r, &why);
    const int c = int(r.chosen), o = 1 - c;
    const double fill = r.nnz[o] > 0 ? double(r.nnz[c]) / double(r.nnz[o]) : 0.0;
    char rb[200];
    if (why == 1)
        std::snprintf(rb, sizeof rb, "chosen %s by height %s against %s (fill %.2fx, within 25 %%)", names[c], grouped(r.height[c]).c_str(),
                      grouped(r.height[o]).c_str(), fill);
    else if (why == 3)
        std::snprintf(rb, sizeof rb, "chosen %s (%s over the cap)", names[c], names[o]);
    else if (why == 2)
        std::snprintf(rb, sizeof rb, "chosen %s by fill (both over the cap)", names[c]);
    else if (why == 4)
        std::snprintf(rb, sizeof rb, "chosen %s by fill (equal heights)", names[c]);
    else
        std::snprintf(rb, sizeof rb, "chosen %s by fill (%s's fill %.2fx, over 25 %%)", names[c], names[o],
                      r.nnz[c] > 0 ? double(r.nnz[o]) / double(r.nnz[c]) : 0.0);
    s += rb;
    if (r.used != r.chosen)   // Task 7's override; Task 9: (b2) forces ND (P2-RA22)
        s += std::string("; used ") + names[int(r.used)] + (r.supernodal ? " ((b2) forces ND, P2-RA22)" : " (Config::ordering)");
    s += "; cap " + grouped(r.cap);
    if (r.over_cap) {
        s += "; over the cap: block-Jacobi for the run";
        return s;
    }
    if (r.supernodal) {
        char sb[300];
        std::snprintf(sb, sizeof sb, "; the triangular solve (b2) supernodal: %d nodes, %d levels (the widest %d), the largest node %d "
                      "columns, the most rows %d; panels %s values (padding %.3f)", r.sn_nodes, r.sn_levels, r.sn_widest, r.sn_max_cols,
                      r.sn_max_rows, grouped(r.sn_panel_values).c_str(),
                      r.nnz[int(r.used)] > 0 ? double(r.sn_panel_values) / double(r.nnz[int(r.used)]) : 0.0);
        s += sb;
    } else {
        s += "; the triangular solve (b1) SpSV";
    }
    return s;
}

// ---------------------------------------------------------------------------------------------------------------------------------
struct ShellFactor::Impl {
    // ---- immutable after init() (read by the worker without the mutex) ----
    int n_free = 0, N = 0, n_blocks = 0, n_hinges = 0;
    Config cfg;
    SymbolicReport rep;
    bool usable = false;
    VertexPattern pattern;
    std::vector<int> perm, iperm;
    std::vector<int> bsr_row_ptr, bsr_col_idx;
    std::vector<int> hinge_vertices;     // 4 a hinge
    std::vector<int> bsr_pos;            // 9 a BSR slot: the CSC position of entry (a, b), -1 for the dropped half
    std::vector<int> pair_pos;           // 9 a vertex pattern entry
    std::vector<int> diag_pos;           // 9 a free vertex: its (v, v) block
    std::vector<int> hinge_pos;          // 16 x 9 a hinge: the ordered slot pair (k, l)'s block, -1 on k == l or a prescribed vertex
    long long nnz_A = 0, nnz = 0;        // A_P's upper triangle; L's
    int device = 0;
    // ---- the worker's own (the main thread never touches them after init()) ----
    std::unique_ptr<SpMat> A;            // A_P's permuted upper triangle: its fixed pattern, the values assembled in place
    std::unique_ptr<Llt> llt;            // its analysis and factor
    double* staging = nullptr;           // pinned, nnz doubles; Task 9 (b2): the panels' values (zero off L's pattern, set once)
    std::unique_ptr<SupernodalLayout> layout;   // Task 9: (b2)'s (immutable after init(); the worker reads its scatter)
    cudaEvent_t last_upload = nullptr;
    // ---- the device side and the snapshot (allocated by init()) ----
    std::unique_ptr<FactorDevice> dev;
    void* pinned = nullptr;
    double *snap_bsr = nullptr, *snap_extra = nullptr, *snap_grad = nullptr, *snap_coeff = nullptr, *snap_wn = nullptr,
           *snap_wK = nullptr;
    int* snap_wids = nullptr;
    cudaStream_t upload = nullptr;
    cudaEvent_t ev_snapshot = nullptr, ev_ready[2] = {nullptr, nullptr}, ev_retired[2] = {nullptr, nullptr};
    void *pad_src = nullptr, *pad_dst = nullptr;
    std::size_t pad_cap = 0;
    // ---- shared, under m ----
    enum class State { Idle, Sampled, Working, Done };
    struct Job {
        long long step = -1;
        double h = 0, h2 = 0;
        std::vector<int> held;   // n_free or empty (none held)
        int n_hinges = 0, n_wall = 0;
        bool extra = false;
        int buffer = 0;          // the value buffer not in use
        int fail = 0;            // debug_fail_next
        std::size_t pad = 0;     // debug_pad_upload
        double spin_ms = 0;      // debug_spin_upload (Task 7)
    };
    struct Result {
        bool numerical = false;
        const char* why = "";
        int buffer = -1;
        double assemble_ms = 0, factorize_ms = 0, upload_ms = 0;
        std::exception_ptr error;
    };
    mutable std::mutex m;
    std::condition_variable cv;
    State state = State::Idle;
    bool stop = false, hold = false;
    int fail_next = 0;
    std::size_t pad_bytes = 0;
    double spin_ms = 0;          // debug_spin_upload (Task 7)
    Job job;
    Result result;
    // ---- the main thread's ----
    int in_use = -1;
    long long factor_step = -1;
    double factor_h = 0;
    std::vector<int> factor_held;
    int serial = 0;
    Stats stats;
    std::thread worker;

    ~Impl();
    void init(int n_free_, const std::vector<int>& row_ptr, const std::vector<int>& col_idx, const std::vector<int>& hinges, Config c);
    int csc_pos(int row, int col) const {
        const int* inner = A->innerIndexPtr();
        const int* b = inner + A->outerIndexPtr()[col];
        const int* e = inner + A->outerIndexPtr()[col + 1];
        const int* it = std::lower_bound(b, e, row);
        return (it != e && *it == row) ? int(it - inner) : -1;
    }
    // the position of original entry (i, j) when it is the kept half (p_i <= p_j), else -1
    int kept_pos(int i, int j) const {
        const int pi = iperm[size_t(i)], pj = iperm[size_t(j)];
        if (pi > pj) return -1;
        const int pos = csc_pos(pi, pj);
        if (pos < 0) throw std::logic_error("ShellFactor: an entry of the P pattern missing from A_P's pattern");
        return pos;
    }
    int pair_index(int u, int v) const {   // the vertex pattern's entry (u, v), -1 outside it
        const int* b = pattern.col.data() + pattern.ptr[size_t(u)];
        const int* e = pattern.col.data() + pattern.ptr[size_t(u) + 1];
        const int* it = std::lower_bound(b, e, v);
        return (it != e && *it == v) ? int(it - pattern.col.data()) : -1;
    }
    void assemble(const Job& j, double* val) const;
    bool hold_point();
    void worker_loop();
};

void ShellFactor::Impl::init(int n_free_, const std::vector<int>& row_ptr, const std::vector<int>& col_idx,
                             const std::vector<int>& hinges, Config c) {
    n_free = n_free_;
    N = 3 * n_free;
    cfg = c;
    rep.cap = c.nnz_cap;
    bsr_row_ptr = row_ptr;
    bsr_col_idx = col_idx;
    hinge_vertices = hinges;
    n_blocks = n_free > 0 ? row_ptr[size_t(n_free)] : 0;
    n_hinges = int(hinges.size() / 4);
    if (cfg.max_wall_triangles < 0) throw std::invalid_argument("ShellFactor: max_wall_triangles < 0");
    pattern = build_p_pattern(n_free, row_ptr, col_idx, hinges);

    // both orderings and both symbolic analyses (spec 7.2: "whichever the symbolic phase measures with the smaller fill")
    std::vector<int> perms[2];
    std::unique_ptr<SpMat> mats[2];
    std::unique_ptr<Llt> llts[2];
    DissectionTree tree;   // Task 9: ND's tree, (b2)'s supernodes
    for (int o = 0; o < 2; ++o) {
        const auto t0 = Clock::now();
        perms[o] = o == 0 ? amd_ordering(pattern) : nested_dissection(pattern, 16, &tree);
        const auto t1 = Clock::now();
        const std::vector<int> ip = inverse(perms[o]);
        mats[o] = std::make_unique<SpMat>(permuted_upper(pattern, ip));
        llts[o] = std::make_unique<Llt>();
        llts[o]->analyzePattern(*mats[o]);
        const auto t2 = Clock::now();
        rep.order_ms[o] = ms(t0, t1);
        rep.analyze_ms[o] = ms(t1, t2);
        rep.nnz[o] = llts[o]->nnz_L();
        const int* Lp = llts[o]->matrix().outerIndexPtr();
        double f = 0;
        for (int k = 0; k < N; ++k) f += double(Lp[k + 1] - Lp[k]) * double(Lp[k + 1] - Lp[k]);
        rep.flops[o] = f;
        const auto& par = llts[o]->parent();   // parent[k] > k, -1 at a root: the depths from the top down
        std::vector<int> depth(size_t(N), 1);
        int height = 0;
        for (int k = N - 1; k >= 0; --k) {
            if (par[k] >= 0) depth[size_t(k)] = depth[size_t(par[k])] + 1;
            height = std::max(height, depth[size_t(k)]);
        }
        rep.height[o] = height;
    }
    rep.chosen = choose_ordering(rep, nullptr);   // the controller's rule of 2026-10-27 (Q2): by height among the fills within 25 %
    if (cfg.ordering < -1 || cfg.ordering > 1) throw std::invalid_argument("ShellFactor: Config::ordering -1 (by fill), 0 (AMD) or 1 (ND)");
    // Task 9 (spec 7.2's (b2)): the triangular solve, chosen here; (b2) forces ND (P2-RA22)
    if (cfg.trsv < -1 || cfg.trsv > 1) throw std::invalid_argument("ShellFactor: Config::trsv -1 (the run's), 0 ((b1) SpSV) or 1 ((b2))");
    static const bool env_spsv = [] {   // CS_FACTOR_TRSV=spsv, read once: (b1) kept for comparisons
        const char* e = std::getenv("CS_FACTOR_TRSV");
        return e != nullptr && std::strcmp(e, "spsv") == 0;
    }();
    int trsv = cfg.trsv;
    if (trsv == -1) trsv = (env_spsv || cfg.ordering == int(FactorOrdering::Amd)) ? 0 : 1;
    if (trsv == 1 && cfg.ordering == int(FactorOrdering::Amd))
        throw std::invalid_argument("ShellFactor: (b2) runs on the nested dissection (P2-RA22): Config::ordering AMD with Config::trsv 1");
    rep.supernodal = trsv == 1;
    if (rep.supernodal && cfg.trsv == -1 && cfg.ordering < 0 && rep.nnz[1] > rep.cap && rep.nnz[0] <= rep.cap) {
        rep.supernodal = false;   // ND over the cap, AMD under it: (b1) on the rule's choice rather than no factor
        log().warn("shell factor: ND's nnz(L) {} over the cap {}: (b2) not built, (b1) on the rule's choice", rep.nnz[1], rep.cap);
    }
    rep.used = rep.supernodal ? FactorOrdering::NestedDissection
               : cfg.ordering >= 0 ? FactorOrdering(cfg.ordering) : rep.chosen;   // Task 7: the test's (or the sweep-0 factor's) override
    const int ch = int(rep.used);
    rep.over_cap = rep.nnz[ch] > rep.cap;
    if (rep.over_cap) {
        log().info("{}", symbolic_text(rep));
        return;   // the report only: block-Jacobi for the run (spec 7.2's fallback)
    }
    perm = std::move(perms[ch]);
    iperm = inverse(perm);
    A = std::move(mats[ch]);
    llt = std::move(llts[ch]);
    mats[1 - ch].reset();
    llts[1 - ch].reset();
    nnz_A = A->outerIndexPtr()[N];
    nnz = llt->nnz_L();

    // the static index maps
    bsr_pos.assign(size_t(9) * size_t(n_blocks), -1);
    for (int r = 0; r < n_free; ++r)
        for (int s = row_ptr[size_t(r)]; s < row_ptr[size_t(r) + 1]; ++s) {
            const int cc = col_idx[size_t(s)];
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) bsr_pos[size_t(9 * s + 3 * a + b)] = kept_pos(3 * r + a, 3 * cc + b);
        }
    pair_pos.assign(size_t(9) * pattern.col.size(), -1);
    for (int u = 0; u < n_free; ++u)
        for (int k = pattern.ptr[size_t(u)]; k < pattern.ptr[size_t(u) + 1]; ++k) {
            const int v = pattern.col[size_t(k)];
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) pair_pos[size_t(9 * k + 3 * a + b)] = kept_pos(3 * u + a, 3 * v + b);
        }
    diag_pos.assign(size_t(9) * size_t(n_free), -1);
    for (int v = 0; v < n_free; ++v) {
        const int k = pair_index(v, v);
        for (int e = 0; e < 9; ++e) diag_pos[size_t(9 * v + e)] = pair_pos[size_t(9 * k + e)];
    }
    hinge_pos.assign(size_t(144) * size_t(n_hinges), -1);
    for (int h = 0; h < n_hinges; ++h)
        for (int k = 0; k < 4; ++k)
            for (int l = 0; l < 4; ++l) {
                const int u = hinges[size_t(4 * h + k)], v = hinges[size_t(4 * h + l)];
                if (k == l || u >= n_free || v >= n_free) continue;
                for (int a = 0; a < 3; ++a)
                    for (int b = 0; b < 3; ++b)
                        hinge_pos[size_t((16 * h + 4 * k + l) * 9 + 3 * a + b)] = kept_pos(3 * u + a, 3 * v + b);
            }

    // the placeholder factorization: A_P's pattern, the diagonal 1 + the row's entry count, the off-diagonal entries -1e-3 (SPD by
    // diagonal dominance); L's pattern (Eigen fills its row indices in factorize, not in analyzePattern), the first wall time
    {
        double* val = A->valuePtr();
        const int* outer = A->outerIndexPtr();
        const int* inner = A->innerIndexPtr();
        for (int col = 0; col < N; ++col)
            for (int k = outer[col]; k < outer[col + 1]; ++k) {
                if (inner[k] != col) {
                    val[k] = -1e-3;
                    continue;
                }
                const int u = perm[size_t(col)] / 3;
                val[k] = 1.0 + 3.0 * double(pattern.ptr[size_t(u) + 1] - pattern.ptr[size_t(u)]);
            }
        const auto t0 = Clock::now();
        llt->factorize_in_place(*A);
        rep.first_factor_ms = ms(t0, Clock::now());
        if (llt->info() != Eigen::Success) throw std::logic_error("ShellFactor: the placeholder factorization failed");
    }
    // U = L^T in CSR as Eigen's column-major L lies: each column's diagonal first, its rows ascending (checked); the transpose map
    const SpMat& L = llt->matrix();
    const int* Lp = L.outerIndexPtr();
    const int* Li = L.innerIndexPtr();
    if (Lp[N] != nnz) throw std::logic_error("ShellFactor: L's size changed between the analysis and the factorization");
    for (int k = 0; k < N; ++k) {
        if (Lp[k + 1] <= Lp[k] || Li[Lp[k]] != k) throw std::logic_error("ShellFactor: L's column does not start at its diagonal");
        for (int q = Lp[k] + 1; q < Lp[k + 1]; ++q)
            if (Li[q] <= Li[q - 1]) throw std::logic_error("ShellFactor: L's rows are not ascending");
    }
    std::vector<int> u_ptr(Lp, Lp + N + 1), u_col(Li, Li + nnz), tmap(static_cast<size_t>(nnz));
    {
        std::vector<int> l_ptr(size_t(N) + 1, 0);
        for (long long q = 0; q < nnz; ++q) ++l_ptr[size_t(Li[q]) + 1];
        for (int i = 0; i < N; ++i) l_ptr[size_t(i) + 1] += l_ptr[size_t(i)];
        std::vector<int> cursor(l_ptr.begin(), l_ptr.end() - 1);
        for (int r = 0; r < N; ++r)
            for (int q = Lp[r]; q < Lp[r + 1]; ++q) tmap[size_t(cursor[size_t(Li[q])]++)] = q;
    }

    // every allocation of the run; Task 7: the device factor's SpSV analyses on the placeholder factor's values (P2-RA10); Task 9, (b2):
    // the supernodal layout from ND's tree and L's pattern, its device form with the placeholder's panels
    CS_CUDA_CHECK(cudaGetDevice(&device));
    if (rep.supernodal) {
        try {
            layout = std::make_unique<SupernodalLayout>(build_supernodal_layout(tree, u_ptr, u_col));
            dev = std::make_unique<FactorDevice>(N, perm, *layout, std::vector<double>(L.valuePtr(), L.valuePtr() + nnz));
        } catch (const SupernodalUnsupported& e) {   // the device cannot run the layout (its shared memory a block, the cooperative
            // launch's support, the co-residency): (b1) on ND, warned. T9-M3 (S7 phase 2 Task 11): only this type; any other failure of
            // the construction (a cuda_error: the memory exhausted, a fault in the first solve) propagates
            log().warn("shell factor: (b2) not built ({}): (b1) SpSV on ND", e.what());
            (void)cudaGetLastError();
            layout.reset();
            dev.reset();
            rep.supernodal = false;
        }
        if (layout) {
            int widest = 0, max_n = 0, max_m = 0;
            for (int l = 0; l < layout->n_levels; ++l)
                widest = std::max(widest, layout->level_ptr[size_t(l) + 1] - layout->level_ptr[size_t(l)]);
            for (int s = 0; s < layout->n_nodes; ++s) {
                max_n = std::max(max_n, layout->ncols[size_t(s)]);
                max_m = std::max(max_m, layout->rows_ptr[size_t(s) + 1] - layout->rows_ptr[size_t(s)]);
            }
            rep.sn_nodes = layout->n_nodes, rep.sn_levels = layout->n_levels, rep.sn_widest = widest, rep.sn_max_cols = max_n;
            rep.sn_max_rows = max_m, rep.sn_panel_values = layout->panel_values;
        }
    }
    if (!dev) dev = std::make_unique<FactorDevice>(N, perm, u_ptr, u_col, tmap, std::vector<double>(L.valuePtr(), L.valuePtr() + nnz));
    const std::size_t maxw = std::size_t(cfg.max_wall_triangles);
    const std::size_t n_doubles = 9 * std::size_t(n_blocks) + 9 * std::size_t(n_free) + 13 * std::size_t(n_hinges) + 9 * maxw;
    const std::size_t bytes = n_doubles * sizeof(double) + 3 * maxw * sizeof(int);
    CS_CUDA_CHECK(cudaMallocHost(&pinned, bytes ? bytes : 1));
    double* d = static_cast<double*>(pinned);
    snap_bsr = d, d += 9 * std::size_t(n_blocks);
    snap_extra = d, d += 9 * std::size_t(n_free);
    snap_grad = d, d += 12 * std::size_t(n_hinges);
    snap_coeff = d, d += std::size_t(n_hinges);
    snap_wn = d, d += 3 * maxw;
    snap_wK = d, d += 6 * maxw;
    snap_wids = reinterpret_cast<int*>(d);
    void* st = nullptr;
    const std::size_t staged = std::size_t(std::max<long long>(dev->upload_count(), 1));   // nnz (b1), the panels' values (b2)
    CS_CUDA_CHECK(cudaMallocHost(&st, sizeof(double) * staged));
    staging = static_cast<double*>(st);
    std::memset(staging, 0, sizeof(double) * staged);   // (b2): the panels' positions off L's pattern stay 0 (the scatter writes the rest)
    CS_CUDA_CHECK(cudaStreamCreateWithFlags(&upload, cudaStreamNonBlocking));   // P3: never the legacy stream's blocking semantics
    CS_CUDA_CHECK(cudaEventCreateWithFlags(&ev_snapshot, cudaEventDisableTiming));
    for (int b = 0; b < 2; ++b) {
        CS_CUDA_CHECK(cudaEventCreateWithFlags(&ev_ready[b], cudaEventDisableTiming));
        CS_CUDA_CHECK(cudaEventCreateWithFlags(&ev_retired[b], cudaEventDisableTiming));
    }
    job.held.reserve(size_t(n_free));
    usable = true;
    log().info("{}", symbolic_text(rep));
    log().info("shell factor: P pattern {} vertices, {} entries; A_P {} upper entries; nnz(L) {}; the placeholder factorization {:.1f} ms",
               n_free, pattern.col.size(), nnz_A, nnz, rep.first_factor_ms);
    worker = std::thread([this] { worker_loop(); });
}

ShellFactor::Impl::~Impl() {
    {
        std::lock_guard<std::mutex> lock(m);
        stop = true;
    }
    cv.notify_all();
    try {
        if (worker.joinable()) worker.join();
    } catch (...) {
    }
    if (upload) (void)cudaStreamSynchronize(upload);   // its error ignored: a destructor never throws
    // Task 6's review M3 (folds-t7.md R2): a destroy right after sample() with `stop` set when the worker wakes returns the worker at
    // its top without waiting for the snapshot's D2H, still queued on the caller's stream: it lands before the pinned block is freed
    // (an event never recorded synchronises at once; the error ignored)
    if (ev_snapshot) (void)cudaEventSynchronize(ev_snapshot);
    if (ev_snapshot) (void)cudaEventDestroy(ev_snapshot);
    for (int b = 0; b < 2; ++b) {
        if (ev_ready[b]) (void)cudaEventDestroy(ev_ready[b]);
        if (ev_retired[b]) (void)cudaEventDestroy(ev_retired[b]);
    }
    if (upload) (void)cudaStreamDestroy(upload);
    if (pinned) (void)cudaFreeHost(pinned);
    if (staging) (void)cudaFreeHost(staging);
    if (pad_src) (void)cudaFree(pad_src);
    if (pad_dst) (void)cudaFree(pad_dst);
    (void)cudaGetLastError();
}

// A_P's values in the fixed order (P2-RA5): every BSR entry (a held vertex's off-diagonal blocks skipped), every free vertex's extra
// diagonal block, every hinge's pairs k != l of free, not held vertices (h2 c_h g_k g_l^T), every wall triangle's slot pairs j != l of
// free, not held vertices (K_t[j][l] n n^T, through the vertex-pair table); the held rows decoupled (P2-RA6)
void ShellFactor::Impl::assemble(const Job& j, double* val) const {
    std::fill(val, val + nnz_A, 0.0);
    const int* held = j.held.empty() ? nullptr : j.held.data();
    const auto is_held = [held](int v) { return held != nullptr && held[v] != 0; };
    for (int r = 0; r < n_free; ++r)
        for (int s = bsr_row_ptr[size_t(r)]; s < bsr_row_ptr[size_t(r) + 1]; ++s) {
            const int c = bsr_col_idx[size_t(s)];
            if (r != c && (is_held(r) || is_held(c))) continue;
            const double* blk = snap_bsr + 9 * std::size_t(s);
            const int* pos = bsr_pos.data() + 9 * std::size_t(s);
            for (int e = 0; e < 9; ++e)
                if (pos[e] >= 0) val[pos[e]] += blk[e];
        }
    if (j.extra)
        for (int v = 0; v < n_free; ++v) {
            const double* blk = snap_extra + 9 * std::size_t(v);
            const int* pos = diag_pos.data() + 9 * std::size_t(v);
            for (int e = 0; e < 9; ++e)
                if (pos[e] >= 0) val[pos[e]] += blk[e];
        }
    for (int h = 0; h < j.n_hinges; ++h) {
        const double c = j.h2 * snap_coeff[h];
        const double* g = snap_grad + 12 * std::size_t(h);
        for (int k = 0; k < 4; ++k)
            for (int l = 0; l < 4; ++l) {
                const int u = hinge_vertices[size_t(4 * h + k)], v = hinge_vertices[size_t(4 * h + l)];
                if (k == l || u >= n_free || v >= n_free || is_held(u) || is_held(v)) continue;
                const int* pos = hinge_pos.data() + std::size_t(16 * h + 4 * k + l) * 9;
                for (int a = 0; a < 3; ++a)
                    for (int b = 0; b < 3; ++b)
                        if (pos[3 * a + b] >= 0) val[pos[3 * a + b]] += c * g[3 * k + a] * g[3 * l + b];
            }
    }
    for (int t = 0; t < j.n_wall; ++t) {
        const int* id = snap_wids + 3 * std::size_t(t);
        const double* nn = snap_wn + 3 * std::size_t(t);
        const double* K = snap_wK + 6 * std::size_t(t);
        const double Km[3][3] = {{K[0], K[1], K[2]}, {K[1], K[3], K[4]}, {K[2], K[4], K[5]}};
        for (int a0 = 0; a0 < 3; ++a0)
            for (int l0 = 0; l0 < 3; ++l0) {
                const int u = id[a0], v = id[l0];
                if (a0 == l0 || u < 0 || v < 0 || u >= n_free || v >= n_free || u == v || is_held(u) || is_held(v)) continue;
                const int e = pair_index(u, v);
                if (e < 0)
                    throw std::logic_error("ShellFactor: wall triangle " + std::to_string(t) + " pairs vertices " + std::to_string(u) +
                                           ", " + std::to_string(v) + " outside the P pattern");
                const int* pos = pair_pos.data() + 9 * std::size_t(e);
                const double k = Km[a0][l0];
                for (int a = 0; a < 3; ++a)
                    for (int b = 0; b < 3; ++b)
                        if (pos[3 * a + b] >= 0) val[pos[3 * a + b]] += k * nn[a] * nn[b];
            }
    }
}

bool ShellFactor::Impl::hold_point() {   // debug_hold_worker: false when the destructor stops a held worker
    std::unique_lock<std::mutex> lock(m);
    cv.wait(lock, [&] { return stop || !hold; });
    return !stop;
}

void ShellFactor::Impl::worker_loop() {
    // CUDA's runtime is thread-safe; the worker uses only: cudaEventSynchronize on its events, cudaMemcpyAsync and a kernel launch on the
    // upload stream (FactorDevice::upload), cudaEventRecord there. It allocates nothing (every buffer exists since the constructor: a
    // DeviceArray growth on this thread would move the Newton graph's allocation epoch); its job's held mask is copied into a vector
    // whose capacity the constructor reserved.
    // Task 6's review M4 (folds-t7.md R3): a failure of cudaSetDevice is stored into the first job's result, so that swap() rethrows it
    // naming that job's step
    std::exception_ptr start_error;
    try {
        CS_CUDA_CHECK(cudaSetDevice(device));
    } catch (...) {
        start_error = std::current_exception();
    }
    Job jb;
    jb.held.reserve(size_t(n_free));
    for (;;) {
        {
            std::unique_lock<std::mutex> lock(m);
            cv.wait(lock, [&] { return stop || state == State::Sampled; });
            if (stop) return;
            jb = job;                    // copied: the main thread may read job for job_step()
            state = State::Working;
        }
        Result res;
        try {
            if (start_error) {   // R3: the worker's start failed; this job reports it
                const std::exception_ptr e = start_error;
                start_error = nullptr;
                std::rethrow_exception(e);
            }
            const auto t0 = Clock::now();
            CS_CUDA_CHECK(cudaEventSynchronize(ev_snapshot));   // the D2H landed
            if (!hold_point()) return;                          // debug_hold_worker: the destructor stopped a held worker
            if (jb.fail == 2) throw std::bad_alloc();           // debug_fail_next(2)
            assemble(jb, A->valuePtr());                        // fixed order: BSR, extra, hinges, walls (P2-RA5, P2-RA6)
            if (jb.fail == 1) A->valuePtr()[A->outerIndexPtr()[1] - 1] = std::numeric_limits<double>::quiet_NaN();   // (0, 0)
            const auto t1 = Clock::now();
            llt->factorize_in_place(*A);
            const auto t2 = Clock::now();
            // Eigen refuses a pivot d <= 0 (NumericalIssue); a NaN pivot passes that test, so a non-finite diagonal of L (where any
            // non-finite entry of A_P arrives) is a numerical failure too
            const double* Lx = llt->matrix().valuePtr();
            const int* Lp = llt->matrix().outerIndexPtr();
            if (llt->info() != Eigen::Success) {
                res.numerical = true;
                res.why = "Eigen NumericalIssue";
            } else {
                for (int k = 0; k < N && !res.numerical; ++k)
                    if (!std::isfinite(Lx[Lp[k]])) {
                        res.numerical = true;
                        res.why = "a non-finite pivot";
                    }
            }
            if (!res.numerical) {
                const int b = jb.buffer;                          // set by sample() under the mutex: the buffer not in use
                if (last_upload) CS_CUDA_CHECK(cudaEventSynchronize(last_upload));   // the staging's previous H2D finished
                if (layout) scatter_panels(*layout, Lx, staging);   // Task 9, (b2): the panels (zero off L's pattern since init)
                else std::memcpy(staging, Lx, sizeof(double) * std::size_t(nnz));
                if (jb.pad) CS_CUDA_CHECK(cudaMemcpyAsync(pad_dst, pad_src, jb.pad, cudaMemcpyDeviceToDevice, upload));   // debug_pad_upload
                if (jb.spin_ms > 0) FactorDevice::debug_spin(upload, jb.spin_ms);   // debug_spin_upload (Task 7, F2)
                dev->upload(b, staging, upload, ev_retired[b], ev_ready[b]);
                last_upload = ev_ready[b];                        // the worker's own state: read and written by the worker only
                res.buffer = b;
            }
            res.assemble_ms = ms(t0, t1), res.factorize_ms = ms(t1, t2), res.upload_ms = ms(t2, Clock::now());
        } catch (...) {
            res.error = std::current_exception();
        }
        {
            std::lock_guard<std::mutex> lock(m);
            result = std::move(res);
            state = State::Done;
        }
        cv.notify_all();
    }
}

// ---------------------------------------------------------------------------------------------------------------------------------
ShellFactor::ShellFactor(int n_free, const std::vector<int>& bsr_row_ptr, const std::vector<int>& bsr_col_idx,
                         const std::vector<int>& hinge_vertices, Config cfg)
    : impl_(std::make_unique<Impl>()) {
    impl_->init(n_free, bsr_row_ptr, bsr_col_idx, hinge_vertices, cfg);   // a throw destroys impl_: ~Impl frees what was made
}

ShellFactor::~ShellFactor() = default;

bool ShellFactor::usable() const { return impl_->usable; }
const SymbolicReport& ShellFactor::report() const { return impl_->rep; }

void ShellFactor::sample(const FactorSources& src, cudaStream_t stream, FactorJob fj) {
    Impl& I = *impl_;
    if (!I.usable) throw std::logic_error("ShellFactor::sample: no factor for this run (over the cap)");
    {
        std::lock_guard<std::mutex> lock(I.m);
        if (I.state != Impl::State::Idle)
            throw std::logic_error("ShellFactor::sample: a job is in flight (sampled at step " + std::to_string(I.job.step) + ")");
    }
    if (!fj.held.empty() && int(fj.held.size()) != I.n_free)
        throw std::invalid_argument("ShellFactor::sample: the held mask needs n_free entries (or none)");
    if (src.bsr_blocks == nullptr && I.n_blocks > 0) throw std::invalid_argument("ShellFactor::sample: no BSR blocks");
    if (src.n_hinges != I.n_hinges || (I.n_hinges > 0 && (src.hinge_grad == nullptr || src.hinge_coeff == nullptr)))
        throw std::invalid_argument("ShellFactor::sample: " + std::to_string(src.n_hinges) + " hinges given, " +
                                    std::to_string(I.n_hinges) + " at construction");
    if (src.n_wall < 0 || src.n_wall > I.cfg.max_wall_triangles)
        throw std::logic_error("ShellFactor::sample: " + std::to_string(src.n_wall) + " wall triangles, the snapshot holds " +
                               std::to_string(I.cfg.max_wall_triangles));
    if (src.n_wall > 0 && (src.wall_ids == nullptr || src.wall_normal == nullptr || src.wall_K == nullptr))
        throw std::invalid_argument("ShellFactor::sample: null wall arrays");
    cudaStreamCaptureStatus capturing = cudaStreamCaptureStatusNone;
    CS_CUDA_CHECK(cudaStreamIsCapturing(stream, &capturing));
    if (capturing != cudaStreamCaptureStatusNone) throw std::logic_error("ShellFactor::sample: the stream is capturing (P2-RA7)");
    const auto d2h = [&](void* dst, const void* from, std::size_t bytes) {
        if (bytes) CS_CUDA_CHECK(cudaMemcpyAsync(dst, from, bytes, cudaMemcpyDeviceToHost, stream));
    };
    d2h(I.snap_bsr, src.bsr_blocks, sizeof(double) * 9 * std::size_t(I.n_blocks));
    if (src.extra_diag) d2h(I.snap_extra, src.extra_diag, sizeof(double) * 9 * std::size_t(I.n_free));
    d2h(I.snap_grad, src.hinge_grad, sizeof(double) * 12 * std::size_t(src.n_hinges));
    d2h(I.snap_coeff, src.hinge_coeff, sizeof(double) * std::size_t(src.n_hinges));
    d2h(I.snap_wids, src.wall_ids, sizeof(int) * 3 * std::size_t(src.n_wall));
    d2h(I.snap_wn, src.wall_normal, sizeof(double) * 3 * std::size_t(src.n_wall));
    d2h(I.snap_wK, src.wall_K, sizeof(double) * 6 * std::size_t(src.n_wall));
    CS_CUDA_CHECK(cudaEventRecord(I.ev_snapshot, stream));
    {
        std::lock_guard<std::mutex> lock(I.m);
        I.job.step = fj.step;
        I.job.h = fj.h;
        I.job.h2 = src.h2;
        I.job.held.assign(fj.held.begin(), fj.held.end());
        I.job.n_hinges = src.n_hinges;
        I.job.n_wall = src.n_wall;
        I.job.extra = src.extra_diag != nullptr;
        I.job.buffer = I.in_use == 0 ? 1 : 0;   // the one not in use
        I.job.fail = I.fail_next;
        I.fail_next = 0;
        I.job.pad = I.pad_bytes;
        I.job.spin_ms = I.spin_ms;
        I.state = Impl::State::Sampled;
        ++I.stats.jobs;
    }
    I.cv.notify_all();
}

bool ShellFactor::job_in_flight() const {
    std::lock_guard<std::mutex> lock(impl_->m);
    return impl_->state != Impl::State::Idle;
}

long long ShellFactor::job_step() const {
    std::lock_guard<std::mutex> lock(impl_->m);
    return impl_->state != Impl::State::Idle ? impl_->job.step : -1;
}

bool ShellFactor::swap(cudaStream_t stream) {
    Impl& I = *impl_;
    Impl::Result res;
    long long step = -1;
    double h = 0;
    {
        std::unique_lock<std::mutex> lock(I.m);
        if (I.state == Impl::State::Idle) throw std::logic_error("ShellFactor::swap: no job in flight");
        if (I.state != Impl::State::Done) {   // the host waits for a late worker (P2-RA8), counted and timed
            const auto t0 = Clock::now();
            I.cv.wait(lock, [&] { return I.state == Impl::State::Done; });
            ++I.stats.waits;
            I.stats.wait_ms += ms(t0, Clock::now());
        }
        res = std::move(I.result);
        I.result = Impl::Result{};
        step = I.job.step;
        h = I.job.h;
        if (!res.error && !res.numerical) I.factor_held.assign(I.job.held.begin(), I.job.held.end());
        I.state = Impl::State::Idle;
    }
    if (res.error) {
        std::string what = "unknown exception";
        bool logic = false;
        try {
            std::rethrow_exception(res.error);
        } catch (const std::logic_error& e) {
            what = e.what();
            logic = true;
        } catch (const std::exception& e) {
            what = e.what();
        } catch (...) {
        }
        const std::string msg = "ShellFactor: the factorization sampled at step " + std::to_string(step) + " failed: " + what;
        if (logic) throw std::logic_error(msg);   // the assembly's refusal (a wall pair outside the P pattern) keeps its type
        throw std::runtime_error(msg);
    }
    const double worker_ms = res.assemble_ms + res.factorize_ms + res.upload_ms;
    I.stats.worker_ms_sum += worker_ms;
    I.stats.worker_ms_max = std::max(I.stats.worker_ms_max, worker_ms);
    I.stats.assemble_ms_sum += res.assemble_ms;
    I.stats.factorize_ms_sum += res.factorize_ms;
    I.stats.factorize_ms_each.push_back(res.factorize_ms);   // Task 7: the min / median / max of the run's log (the main thread)
    I.stats.upload_ms_sum += res.upload_ms;
    if (res.numerical) {
        ++I.stats.failures;
        log().warn("shell factor: the factorization sampled at step {} is not positive definite ({}): the previous factor stays", step,
                   res.why);
        return false;
    }
    const int b = res.buffer;
    CS_CUDA_CHECK(cudaStreamWaitEvent(stream, I.ev_ready[b], 0));
    I.dev->swap_in(b, stream);   // Task 7: the two SpSV descriptors on buffer b's values, on `stream` after the ready event
    if (I.in_use >= 0) CS_CUDA_CHECK(cudaEventRecord(I.ev_retired[I.in_use], stream));   // behind the left buffer's last reader
    I.in_use = b;
    I.factor_step = step;
    I.factor_h = h;
    ++I.serial;
    return true;
}

double ShellFactor::job_h() const {
    std::lock_guard<std::mutex> lock(impl_->m);
    return impl_->state != Impl::State::Idle ? impl_->job.h : 0.0;
}

const std::vector<int>& ShellFactor::job_held() const {
    static const std::vector<int> none;
    std::lock_guard<std::mutex> lock(impl_->m);
    return impl_->state != Impl::State::Idle ? impl_->job.held : none;   // written only by sample(), on this (the main) thread
}

bool ShellFactor::has_factor() const { return impl_->in_use >= 0; }
long long ShellFactor::factor_step() const { return impl_->factor_step; }
double ShellFactor::factor_h() const { return impl_->factor_h; }
const std::vector<int>& ShellFactor::factor_held() const { return impl_->factor_held; }
int ShellFactor::serial() const { return impl_->serial; }

const FactorDevice& ShellFactor::device() const {
    if (!impl_->dev) throw std::logic_error("ShellFactor::device: no device factor (over the cap)");
    return *impl_->dev;
}

const SupernodalLayout* ShellFactor::supernodal_layout() const { return impl_->layout.get(); }

ShellFactor::Stats ShellFactor::stats() const {
    std::lock_guard<std::mutex> lock(impl_->m);
    return impl_->stats;
}

void ShellFactor::debug_assembled(std::vector<std::tuple<int, int, double>>& upper) const {
    const Impl& I = *impl_;
    upper.clear();
    if (!I.usable) return;
    const int* outer = I.A->outerIndexPtr();
    const int* inner = I.A->innerIndexPtr();
    const double* val = I.A->valuePtr();
    upper.reserve(size_t(I.nnz_A));
    for (int c = 0; c < I.N; ++c)
        for (int k = outer[c]; k < outer[c + 1]; ++k) {
            const int i = I.perm[size_t(inner[k])], j = I.perm[size_t(c)];
            upper.emplace_back(std::min(i, j), std::max(i, j), val[k]);
        }
}

void ShellFactor::debug_host_solve(const std::vector<double>& r, std::vector<double>& z) const {
    const Impl& I = *impl_;
    if (!I.usable || int(r.size()) != I.N) throw std::invalid_argument("ShellFactor::debug_host_solve: 3 n_free entries");
    Eigen::VectorXd rp(I.N);
    for (int k = 0; k < I.N; ++k) rp[k] = r[size_t(I.perm[size_t(k)])];
    const Eigen::VectorXd zp = I.llt->solve(rp);
    z.assign(size_t(I.N), 0.0);
    for (int k = 0; k < I.N; ++k) z[size_t(I.perm[size_t(k)])] = zp[k];
}

void ShellFactor::debug_fail_next(int kind) {
    std::lock_guard<std::mutex> lock(impl_->m);
    impl_->fail_next = kind;
}

void ShellFactor::debug_hold_worker(bool hold) {
    {
        std::lock_guard<std::mutex> lock(impl_->m);
        impl_->hold = hold;
    }
    impl_->cv.notify_all();
}

void ShellFactor::debug_pad_upload(std::size_t bytes) {
    Impl& I = *impl_;
    std::lock_guard<std::mutex> lock(I.m);
    if (I.state != Impl::State::Idle) throw std::logic_error("ShellFactor::debug_pad_upload: a job is in flight");
    if (bytes > I.pad_cap) {   // the main thread's allocation, never the worker's
        if (I.pad_src) CS_CUDA_CHECK(cudaFree(I.pad_src));
        if (I.pad_dst) CS_CUDA_CHECK(cudaFree(I.pad_dst));
        I.pad_src = I.pad_dst = nullptr;
        I.pad_cap = 0;
        CS_CUDA_CHECK(cudaMalloc(&I.pad_src, bytes));
        CS_CUDA_CHECK(cudaMalloc(&I.pad_dst, bytes));
        I.pad_cap = bytes;
    }
    I.pad_bytes = bytes;
}

void ShellFactor::debug_spin_upload(double ms) {
    std::lock_guard<std::mutex> lock(impl_->m);
    impl_->spin_ms = ms;
}

bool ShellFactor::debug_worker_started() const { return impl_->worker.joinable(); }

cudaStream_t ShellFactor::debug_upload_stream() const { return impl_->upload; }
int ShellFactor::debug_factor_buffer() const { return impl_->in_use; }

void ShellFactor::debug_factor_values(std::vector<double>& u) const {
    const Impl& I = *impl_;
    u.clear();
    if (!I.usable) return;
    const double* Lx = I.llt->matrix().valuePtr();
    u.assign(Lx, Lx + I.nnz);
}

// ---------------------------------------------------------------------------------------------------------------------------------
// RefactorRule (Task 7): spec 7.2's refactor rule, deterministic (see shell_factor.h)
RefactorRule::RefactorRule(Config c) : c_(c) {
    if (c_.lag < 0 || c_.max_age < 1 || c_.window < 1 || !(c_.h_rel >= 0.0) || !(c_.t_factor > 0.0))
        throw std::invalid_argument("RefactorRule: lag >= 0, max_age >= 1, window >= 1, h_rel >= 0 and t_factor > 0");
}

void RefactorRule::request(Reason r, long long step) {
    if (r == None) return;
    ++triggers_[size_t(r)];
    if (pending_ == None) {
        pending_ = r;
        request_step_ = step;
    }
}

RefactorRule::Plan RefactorRule::begin_solve(long long step, bool first_solve_of_step, bool wall_on, double h, bool held_changed,
                                             bool job_in_flight, long long job_step, bool has_factor, long long factor_step,
                                             double factor_h) {
    Plan p;
    last_step_ = step;
    if (!started_) {   // rule (1): the first step
        started_ = true;
        request(First, step);
    }
    if (held_changed && !held_open_) {   // rule (1): the held mask changed (one request until a sample takes the new mask)
        held_open_ = true;
        request(HeldChanged, step);
    }
    // the swap (P2-RA8): at a step's first solve, the job `lag` steps old; never inside a solve (the plan is made at its start)
    p.swap = job_in_flight && first_solve_of_step && step >= job_step + c_.lag;
    const bool factor_now = has_factor || p.swap;
    const long long f_step = p.swap ? job_step : factor_step;
    const double f_h = p.swap ? job_h_ : factor_h;
    if (factor_now && !age_open_ && step - f_step >= c_.max_age) {   // rule (3): the factor `max_age` steps old, once per factor
        age_open_ = true;
        request(Age, step);
    }
    // rule (4), P2-RA18: the factor serves a solve at its own h only (a frame's landing moves h by round-off; a redo's h / 2 does not)
    p.use_factor = factor_now && f_h > 0.0 && std::abs(h / f_h - 1.0) <= c_.h_rel;
    // a request held while a job was in flight becomes eligible at the swap (P2-RA9): the wall test below counts from this step
    if (p.swap && pending_ != None) request_step_ = step;
    const bool in_flight = job_in_flight && !p.swap;
    p.sample = pending_ != None && !in_flight && (wall_on || step > request_step_);   // P2-RA7: the wall term on, or a step old
    p.reason = pending_;
    if (p.sample) plan_h_ = h;
    return p;
}

void RefactorRule::sampled(long long) {
    pending_ = None;
    request_step_ = -1;
    held_open_ = false;   // the sample took the current mask
    job_h_ = plan_h_;
}

void RefactorRule::swapped(long long) {   // rule (2)'s window restarts on the new factor; its age request is new
    window_.clear();
    t_valid_ = false;
    t_ = 0.0;
    above_ = 0;
    age_open_ = false;
}

void RefactorRule::newton_step(int pcg_iters, bool on_factor) {
    if (!on_factor) return;
    if (!t_valid_) {   // the first `window` Newton steps on this factor: T = max(t_min, t_factor x their median)
        window_.push_back(pcg_iters);
        if (int(window_.size()) >= c_.window) {
            std::vector<int> w = window_;
            std::sort(w.begin(), w.end());
            const size_t m = w.size();
            const double med = (m % 2) ? double(w[m / 2]) : 0.5 * (double(w[m / 2 - 1]) + double(w[m / 2]));
            t_ = std::max(c_.t_min, c_.t_factor * med);
            t_valid_ = true;
        }
        return;
    }
    if (double(pcg_iters) > t_) {   // rule (2): two consecutive Newton steps above T
        if (++above_ >= 2) {
            above_ = 0;
            request(Iterations, last_step_);
        }
    } else {
        above_ = 0;
    }
}

long long RefactorRule::triggers(Reason r) const { return (r >= None && r <= Age) ? triggers_[size_t(r)] : 0; }

}  // namespace cs
