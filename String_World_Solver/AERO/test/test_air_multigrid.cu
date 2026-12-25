// S7 phase 2 Task 4 (spec 7.3 (iii); P-RB10, P-RB11): the multigrid's cycle variants (nu, cycle, c) - nu the level smoothing's red-black
// pairs (acceleration.mg_level_iters), the cycle V or W (mg_cycle; W the two-pass recursion of P-RB11: two coarse corrections a level, every
// level below re-initialised before the second, no smoothing between them, the post-smoothing reversed), c the coarsest level's sweeps
// (mg_coarsest_iters) - on the open plate box after a step (PlateScene) and on v6b's air with its folded A4 moving after 2 steps
// (V6bAirMoving); the five variants (1, V, 10) (83a5db6's), (2, V, 10), (1, V, 20), (1, W, 10), (2, W, 20):
// (a) the shape: a walls solve's CG graph body (CgBodyNodeCount) at each variant less (1, V, 10)'s equals the launch formulae's difference,
//     V(nu, c) = 1 + M (4 nu + 2) + 2 c and W(nu, c) = 1 + (2^M - 1)(4 nu + 5) + 2^(M + 1) c, M the scene's finest level with tiles;
// (b) the symmetry: z = M r (ApplyPreconditioner, the solver's walls) for 8 pairs of random r1, r2 (uniform in [-1, 1] on the INTERIOR leaf
//     cells, 0 elsewhere; seed 11), a = (r2, M r1), b = (r1, M r2) in double, s = |a - b| / (|a| + |b|) against max(10 s_V, 1e-5), s_V
//     (1, V, 10)'s largest on the same scene, printed (within or MISSED) for every variant and not asserted: the plan sets it for the W
//     variants, and its Step 6 lists a W variant that misses it and does not adopt it; asserted for every variant: (r, M r) > 0 for the 16
//     vectors, M deterministic (z(r1) again bit for bit after z(r2)) and linear (z(r1 + r2) = z(r1) + z(r2) to 1e-4 of its largest value):
//     a miss is the cycle's, not a stale state;
// (c) the solves: a datum's b (DatumDivergence of the step's N v) solved by the solver's GMGSolver (SolveCg, the walls, 1e-6) at each
//     variant (set_multigrid), by the loop and by the graph: converged, the graph's x and iterations the loop's bit for bit;
// (d) the settings: set_multigrid refuses level_iters < 1, a cycle not 0 or 1, coarsest_iters odd or < 2, naming the setting; a switch of
//     the cycle rebuilds the graph (CgGraphStats' builds + 1) and switching back gives (1, V, 10)'s x bit for bit;
// (e) the screen's ms an iteration (Annex B's open question 5): on V6bAirMoving, per variant set_multigrid then CgSolvePeriod (the graph
//     path, 20 and 60 iterations, 5 repeats): the microseconds an iteration printed, not asserted (Step 6's screen reads them).
// (f) S7 phase 2 Task 6 (Task 4's review, M2): the settings reach the solver's own Robin solve and probe: on a fresh V6bAirMoving after 2
//     steps, set_multigrid(1, 0, 10) then (2, 0, 10), each on the same step (a snapshot, begin_prescribed, discard) with robin_solve_device
//     and probe_device; the step record's iterations fewer under (2, V, 10) for the Robin solve and for the probe's three summed.
// Lines that tool/aero_s7.py mg-table reads: "(a) <scene> M <M> variant <v>: body <n> nodes", "(e) <scene> variant <v>: <us> us an
// iteration", "(b) <scene> variant <v>: s max <s> ... : within|MISSED".
#undef NDEBUG
#include "Common.h"
#include "air_solver.h"
#include "air_test_hooks.h"
#include "air_test_scenes.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr uint8_t kInterior = 0x2;   // PoissonTile.h

struct Variant {
    int nu, cycle, c;
    const char* name;
};
const Variant kVariants[] = {{1, 0, 10, "1V10"}, {2, 0, 10, "2V10"}, {1, 0, 20, "1V20"}, {1, 1, 10, "1W10"}, {2, 1, 20, "2W20"}};

// the plan's launch formulae: the cycle's launches (the initialisation, the levels' smoothing, restrictions, prolongations and, for W, the
// second pass's re-initialisations, the coarsest level's sweeps)
long long CycleLaunches(const Variant& v, int M) {
    if (v.cycle == 0) return 1 + (long long)M * (4 * v.nu + 2) + 2LL * v.c;
    return 1 + ((1LL << M) - 1) * (4 * v.nu + 5) + (1LL << (M + 1)) * v.c;
}

// the finest level that holds tiles (the grid's mMaxLevel, which the cycles descend from)
int FinestLevel(air::AirSolver& s) {
    const std::vector<int> counts = air::TileCountsPerLevel(s);
    int M = -1;
    for (int l = 0; l < int(counts.size()); ++l)
        if (counts[l] > 0) M = l;
    std::printf("   tiles per level:");
    for (int c : counts) std::printf(" %d", c);
    std::printf(" (%zu layers; the finest with tiles %d)\n", counts.size(), M);
    return M;
}

bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0);
}

struct Lcg {   // test_air_robin's generator: uniform in [-1, 1)
    uint64_t s;
    explicit Lcg(uint64_t seed) : s(seed) {}
    double next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return double(s >> 11) / double(1ull << 53) * 2.0 - 1.0;
    }
};

double Dot(const std::vector<float>& a, const std::vector<float>& b) {
    double d = 0;
    for (size_t i = 0; i < a.size(); ++i) d += double(a[i]) * double(b[i]);
    return d;
}

// (a): the body's node count at each variant against the formula's difference from (1, V, 10)
void TestShape(air::AirSolver& s, const char* scene) {
    const int M = FinestLevel(s);
    assert(M >= 1);
    const int base = air::CgBodyNodeCount(s, 1, 0, 10);
    const long long base_launches = CycleLaunches(kVariants[0], M);
    std::printf("(a) %s M %d variant 1V10: body %d nodes (the cycle's %lld launches, the rest %lld)\n", scene, M, base, base_launches,
                base - base_launches);
    for (int k = 1; k < 5; ++k) {
        const Variant& v = kVariants[k];
        const int n = air::CgBodyNodeCount(s, v.nu, v.cycle, v.c);
        const long long formula = CycleLaunches(v, M) - base_launches;
        std::printf("(a) %s M %d variant %s: body %d nodes, 1V10's %d, the difference %d, the formula's %lld (the cycle's %lld launches)\n", scene,
                    M, v.name, n, base, n - base, formula, CycleLaunches(v, M));
        assert(n - base == formula);
    }
}

// (b): the symmetry and the positivity of M per variant, and (that a miss is the cycle's and not stale state) M deterministic and linear:
// z(r1) again after z(r2) bit for bit, |z(r1 + r2) - z(r1) - z(r2)|_inf <= 1e-4 |z(r1 + r2)|_inf, on the first pair. Asserted: (r, M r) > 0,
// determinism and linearity for every variant; the bound max(10 s_V, 1e-5), which the plan sets for the W variants, is printed for every
// variant (within or MISSED) and not asserted - the plan's Step 6 lists a W variant that misses it and does not adopt it (its value goes to
// the controller) - but asserted with assert_bound (UniformBox: no coarse-fine interface, where the W-cycle is the textbook one)
void TestSymmetry(air::AirSolver& s, const char* scene, bool assert_bound = false) {
    const std::vector<air::LeafCell> cells = air::LeafCells(s);
    Lcg rng(11);
    std::vector<std::vector<float>> r1(8), r2(8);
    for (int p = 0; p < 8; ++p) {
        for (std::vector<float>* r : {&r1[p], &r2[p]}) {
            r->assign(cells.size(), 0.f);
            for (size_t i = 0; i < cells.size(); ++i)
                if (cells[i].type & kInterior) (*r)[i] = float(rng.next());
        }
    }
    std::vector<float> r12(cells.size());
    for (size_t i = 0; i < cells.size(); ++i) r12[i] = r1[0][i] + r2[0][i];
    double s_V = -1;
    bool all_ok = true;
    std::string missed;
    for (const Variant& v : kVariants) {
        double s_max = 0, rmr_min = HUGE_VAL, lin = 0, q_max = 0;
        bool same = true;
        for (int p = 0; p < 8; ++p) {
            const std::vector<float> z1 = air::ApplyPreconditioner(s, r1[p], v.nu, v.cycle, v.c);
            const std::vector<float> z2 = air::ApplyPreconditioner(s, r2[p], v.nu, v.cycle, v.c);
            const double a = Dot(r2[p], z1), b = Dot(r1[p], z2), m1 = Dot(r1[p], z1), m2 = Dot(r2[p], z2);
            const double sym = std::abs(a - b) / (std::abs(a) + std::abs(b));
            s_max = std::max(s_max, sym);
            // beside s (the plan's measure, whose denominator is a cross term of two near-orthogonal random vectors): |a - b| on M's own
            // scale, sqrt((r1, M r1)(r2, M r2)), printed for the record (not a criterion)
            q_max = std::max(q_max, std::abs(a - b) / std::sqrt(std::abs(m1 * m2)));
            rmr_min = std::min({rmr_min, m1, m2});
            if (p == 0) {
                same = same_bits(z1, air::ApplyPreconditioner(s, r1[p], v.nu, v.cycle, v.c));   // after z2: no state carried over
                const std::vector<float> z12 = air::ApplyPreconditioner(s, r12, v.nu, v.cycle, v.c);
                double dev = 0, big = 0;
                for (size_t i = 0; i < z12.size(); ++i)
                    dev = std::max(dev, std::abs(double(z12[i]) - double(z1[i]) - double(z2[i]))), big = std::max(big, std::abs(double(z12[i])));
                lin = dev / big;
            }
        }
        if (v.cycle == 0 && v.nu == 1 && v.c == 10) s_V = s_max;
        const double bound = std::max(10 * s_V, 1e-5);
        const bool within = s_max <= bound, positive = rmr_min > 0, linear = lin <= 1e-4;
        std::printf("(b) %s variant %s: s max %.4e over 8 pairs (|a - b| / sqrt((r1, M r1)(r2, M r2)) max %.3e), (r, M r) min %.6e over 16 "
                    "vectors, z(r1) again %s, linearity %.3e; the bound max(10 s_V, 1e-5) = %.4e: %s\n",
                    scene, v.name, s_max, q_max, rmr_min, same ? "bit for bit" : "DIFFERS", lin, bound, within ? "within" : "MISSED");
        all_ok = all_ok && positive && same && linear && (within || !assert_bound);
        if (!within) {
            char buf[64];
            std::snprintf(buf, sizeof buf, "%s%s (s %.3g)", missed.empty() ? "" : ", ", v.name, s_max);
            missed += buf;
        }
    }
    std::printf("(b) %s: the bound %s: %s\n", scene,
                assert_bound ? "asserted (no coarse-fine interface)"
                             : "reported, not asserted (the plan's Step 6 lists a W variant that misses it, not adopted; it binds the W variants)",
                missed.empty() ? "none missed" : ("missed by " + missed).c_str());
    assert(s_V >= 0);
    assert(all_ok);
}

// (c): a datum's b solved at each variant, the loop against the graph; returns the (1, V, 10) graph's x for (d)
std::vector<float> TestSolves(air::AirSolver& s, const char* scene, const std::vector<float>& b) {
    std::vector<float> x_1v10;
    for (const Variant& v : kVariants) {
        s.set_multigrid(v.nu, v.cycle, v.c);
        const air::CgOutcome loop = air::SolveCg(s, b, false, 1e-6, 1000, true, false);
        const air::CgOutcome graph = air::SolveCg(s, b, true, 1e-6, 1000, true, false);
        const bool same = loop.iters == graph.iters && loop.converged == graph.converged && loop.residual == graph.residual &&
                          same_bits(loop.x, graph.x);
        std::printf("(c) %s variant %s: the loop %d iterations (residual %.3e, %s), the graph %d; x %s\n", scene, v.name, loop.iters,
                    loop.residual, loop.converged ? "converged" : "NOT CONVERGED", graph.iters, same ? "bit for bit" : "DIFFERS");
        // the graph is the loop bit for bit for every variant; converged asserted for the V variants: the W variants' preconditioner is not
        // symmetric on a composite grid ((b)), and CG need not converge with it (printed, reported to the controller)
        assert(same && loop.iters > 0 && (v.cycle == 1 || loop.converged));
        if (v.cycle == 0 && v.nu == 1 && v.c == 10) x_1v10 = graph.x;
    }
    s.set_multigrid(1, 0, 10);
    return x_1v10;
}

// (d): the refusals, and the rebuild on a cycle switch with (1, V, 10)'s x back bit for bit
void TestSettings(air::AirSolver& s, const char* scene, const std::vector<float>& b, const std::vector<float>& x_1v10) {
    const auto refused = [&](int nu, int cycle, int c, const char* name) {
        try {
            s.set_multigrid(nu, cycle, c);
        } catch (const std::invalid_argument& e) {
            std::printf("(d) set_multigrid(%d, %d, %d) refused: %s\n", nu, cycle, c, e.what());
            assert(std::string(e.what()).find(name) != std::string::npos);
            return;
        }
        std::printf("(d) set_multigrid(%d, %d, %d) NOT REFUSED\n", nu, cycle, c);
        assert(false);
    };
    refused(0, 0, 10, "level_iters");
    refused(1, 2, 10, "cycle");
    refused(1, -1, 10, "cycle");
    refused(1, 0, 9, "coarsest_iters");
    refused(1, 0, 0, "coarsest_iters");
    s.set_multigrid(1, 0, 10);
    const air::CgOutcome v0 = air::SolveCg(s, b, true, 1e-6, 1000, true, false);   // the (1, V, 10) graph after (c)'s last variant
    const int builds0 = air::CgGraphStats(s).builds;
    s.set_multigrid(1, 1, 10);
    const air::CgOutcome w = air::SolveCg(s, b, true, 1e-6, 1000, true, false);
    const int builds_w = air::CgGraphStats(s).builds;
    s.set_multigrid(1, 0, 10);
    const air::CgOutcome v1 = air::SolveCg(s, b, true, 1e-6, 1000, true, false);
    const air::CgGraphCounts g = air::CgGraphStats(s);
    std::printf("(d) %s: V -> W -> V: the graph's builds %d -> %d -> %d (%d instantiations, %d updates); (1, V, 10)'s x after the switch "
                "back %s (%d iterations, W %d)\n",
                scene, builds0, builds_w, g.builds, g.instantiations, g.updates,
                same_bits(v1.x, x_1v10) && same_bits(v0.x, x_1v10) ? "bit for bit" : "DIFFERS", v1.iters, w.iters);
    assert(builds_w == builds0 + 1 && g.builds == builds_w + 1);
    assert(same_bits(v0.x, x_1v10) && same_bits(v1.x, x_1v10) && v1.iters == v0.iters && w.iters > 0);
}

// (e): the screen's microseconds an iteration per variant, the graph path
void TestPeriods(air::AirSolver& s, const char* scene) {
    for (const Variant& v : kVariants) {
        s.set_multigrid(v.nu, v.cycle, v.c);
        const air::CgPeriod p = air::CgSolvePeriod(s, true, 20, 60, 5);
        std::printf("(e) %s variant %s: %.2f us an iteration (%d iterations at the second count)\n", scene, v.name, p.period_us, p.iters);
        assert(std::isfinite(p.period_us) && p.period_us > 0);
    }
    s.set_multigrid(1, 0, 10);
}

// test_air_probe's DefaultBeta (copied, P-R11): sigma_s A |tau|, closed (infinite) for a wall of tau 0; V6bAirMoving's sheet has sigma_s 0.08
std::vector<double> DefaultBeta(const air::WallList& walls) {
    constexpr double kSigma = 0.08;
    std::vector<double> beta(size_t(walls.n));
    for (int w = 0; w < walls.n; ++w)
        beta[size_t(w)] = walls.host_walls[w].tau == 0 ? std::numeric_limits<double>::infinity()
                                                       : kSigma * walls.host_walls[w].area * std::abs(walls.host_walls[w].tau);
    return beta;
}
template <class T>
T* ToDevice(const std::vector<T>& h) {
    T* d = nullptr;
    if (cudaMalloc(&d, std::max<size_t>(h.size(), 1) * sizeof(T)) != cudaSuccess) throw std::runtime_error("cudaMalloc");
    if (!h.empty() && cudaMemcpy(d, h.data(), h.size() * sizeof(T), cudaMemcpyHostToDevice) != cudaSuccess)
        throw std::runtime_error("cudaMemcpy");
    return d;
}

// (f) S7 phase 2 Task 6, folded from Task 4's review (M2): the settings through the solver's own calls. Per setting (1, V, 10), then
// (2, V, 10): set_multigrid, the same step from a snapshot (begin_prescribed; restored by discard), a Robin solve by robin_solve_device
// (cold, 1e-6, the walls' N v and default beta) and a probe by probe_device; the step record's robin[0].iters and probe[0..2].iters (the
// slots the device wrote, as test_air_probe reads them). Asserted: both converged, and fewer iterations under (2, V, 10) for the Robin
// solve and for the probe's three solves summed (the screen's ledgers: the probe's mean 77.75 -> 42.00 on E4)
void TestSolverSettings(air::AirSolver& s, const char* scene, double t, double h) {
    s.snapshot();
    int robin_iters[2] = {0, 0}, probe_iters[2][3] = {{0, 0, 0}, {0, 0, 0}};
    const Variant* const settings[2] = {&kVariants[0], &kVariants[1]};   // 1V10, 2V10
    for (int k = 0; k < 2; ++k) {
        const Variant& v = *settings[k];
        s.set_multigrid(v.nu, v.cycle, v.c);
        (void)s.begin_prescribed(t, h);
        const air::WallList walls = s.walls();
        assert(walls.n > 0);
        double* ds = ToDevice(air::PrescribedNormalSpeeds(s));
        double* db = ToDevice(DefaultBeta(walls));
        double* dJ = ToDevice(std::vector<double>(size_t(walls.n), 0.0));
        double* dnu = ToDevice(std::vector<double>(size_t(walls.n), 0.0));
        double* dm = ToDevice(std::vector<double>(size_t(walls.n), 0.0));
        s.robin_solve_device(ds, db, dJ, dnu, 1e-6, 0);
        s.probe_device(dm);
        s.join_probe_device();
        air::StepRecord rec;
        assert(s.step_record_bytes() == sizeof(air::StepRecord));
        if (cudaMemcpy(&rec, s.step_record_device(), sizeof(rec), cudaMemcpyDeviceToHost) != cudaSuccess)
            throw std::runtime_error("the step record's cudaMemcpy");
        for (double* p : {ds, db, dJ, dnu, dm}) (void)cudaFree(p);
        robin_iters[k] = rec.robin[0].iters;
        for (int d = 0; d < 3; ++d) probe_iters[k][d] = rec.probe[d].iters;
        const bool converged = rec.robin[0].converged && rec.probe[0].converged && rec.probe[1].converged && rec.probe[2].converged;
        std::printf("(f) %s variant %s through the solver's calls: the Robin solve %d iterations (residual %.3e), the probe %d / %d / %d (%s)\n",
                    scene, v.name, robin_iters[k], rec.robin[0].residual, probe_iters[k][0], probe_iters[k][1], probe_iters[k][2],
                    converged ? "all converged" : "NOT ALL CONVERGED");
        assert(converged);
        s.discard();   // back to the snapshot: the same step under the next setting
    }
    s.set_multigrid(1, 0, 10);
    const int p0 = probe_iters[0][0] + probe_iters[0][1] + probe_iters[0][2], p1 = probe_iters[1][0] + probe_iters[1][1] + probe_iters[1][2];
    std::printf("(f) %s: the Robin solve %d -> %d iterations, the probe %d -> %d (its three solves summed) from (1, V, 10) to (2, V, 10): %s\n",
                scene, robin_iters[0], robin_iters[1], p0, p1, robin_iters[1] < robin_iters[0] && p1 < p0 ? "fewer, both" : "NOT FEWER");
    assert(robin_iters[1] < robin_iters[0] && p1 < p0);
}

// the step's datum: the walls' N v of a begun step, its divergence the right-hand side (the step's u* is lost: the solver serves the test)
std::vector<float> DatumB(air::AirSolver& s, double t, double h) {
    (void)s.begin_prescribed(t, h);
    const std::vector<float> b = air::DatumDivergence(s, air::PrescribedNormalSpeeds(s));
    double bmax = 0;
    for (float v : b) bmax = std::max(bmax, double(std::abs(v)));
    assert(bmax > 0);
    return b;
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // every line out before an assert's abort
    {   // (a), (b) without a coarse-fine interface: pocket_landing's box without its sheet, coarse_level = fine_level = 3, z+ open: every
        // leaf at level 3, no GHOST tile, so the W-cycle is the textbook one (two coarse corrections from the levels' restricted residuals)
        // and must be as symmetric as the V-cycle: the bound asserted there pins WLevel's recursion
        const char* const scene = "UniformBox";
        json sc = air_test::ClosedBoxScene();
        sc["scene"]["coarse_level"] = 3;
        sc["scene"]["fine_level"] = 3;
        sc["scene"]["box"]["boundary"]["z+"] = "open";
        sc["driver"]["output_base_dir"] = air_test::OutputDir("multigrid_uniform");
        air::AirSolver s(sc);
        (void)s.step_prescribed(0.0, 1e-3);
        std::vector<long long> per_level(16, 0);
        for (const air::LeafCell& c : air::LeafCells(s)) ++per_level[c.level];
        int levels = 0;
        std::printf("   leaf cells per level:");
        for (int l = 0; l < 16; ++l)
            if (per_level[l]) std::printf(" level %d %lld", l, per_level[l]), ++levels;
        std::printf("\n");
        TestShape(s, scene);
        TestSymmetry(s, scene, levels == 1);
    }
    {
        const char* const scene = "PlateScene";
        air::AirSolver s(air_test::PlateScene());
        s.set_cg_graph(true);
        (void)s.step_prescribed(0.0, 1e-3);
        TestShape(s, scene);
        TestSymmetry(s, scene);
        const std::vector<float> b = DatumB(s, 1e-3, 1e-3);
        const std::vector<float> x = TestSolves(s, scene, b);
        TestSettings(s, scene, b, x);
    }
    {
        const char* const scene = "V6bAirMoving";
        air::AirSolver s(air_test::V6bAirMoving());
        s.set_cg_graph(true);
        const double h = 2.5e-4;
        for (int k = 0; k < 2; ++k) (void)s.step_prescribed(k * h, h);
        TestShape(s, scene);
        TestSymmetry(s, scene);
        TestPeriods(s, scene);
        const std::vector<float> b = DatumB(s, 2 * h, h);
        (void)TestSolves(s, scene, b);
    }
    {   // (f) on a fresh V6bAirMoving after 2 steps (the ring full: the snapshot's condition)
        const char* const scene = "V6bAirMoving";
        air::AirSolver s(air_test::V6bAirMoving());
        s.set_cg_graph(true);
        const double h = 2.5e-4;
        for (int k = 0; k < 2; ++k) (void)s.step_prescribed(k * h, h);
        TestSolverSettings(s, scene, 2 * h, h);
    }
    std::printf("test_air_multigrid: OK\n");
    return 0;
}
