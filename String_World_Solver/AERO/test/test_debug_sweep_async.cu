// S7 S5, S6 (the plan's Task 13): (a) 40 steps of two_cubes_momentum.json (the debug sweep on): after every commit the asynchronous
// sweep's minimum distance and violation count, read with the step-end readback, equal the synchronous reference sweep's at the same
// x (ContactSystem::debug_min_distance), bit for bit, and stats.max_penetration is minus that distance; the CCD's hits, candidates and
// prescribed hits equal those of a second stepper whose CCD reads its passes' counts back per pass (CS_CCD_PASS_READBACK=1 when it is
// built: 83a5db6's path, kept for this comparison), and the two steppers' states bit for bit; (b) an injected violation (the sweep's
// device words raised at the 41st step by a test hook): the step-end readback logs it with its step, the 0-based index 40 of the
// committed step (the ledger's `step`, stats.csv's `frame`; Task 13's review M-7: the plan's text expected the 1-based 41), and
// max_penetration carries the injected distance; (c) before any CCD the sweep refuses (std::logic_error "no CCD pass yet").
// Beyond the plan's list: in (a) the asynchronous sweep read at once (Stepper::debug_sweep_now) equals the reference too, the two
// steppers' max_penetration are equal, at least one step compared a real (finite) distance, and each stepper took its own CCD path
// (ContactSystem::debug_ccd_paths: the status path only, the per-pass path only); (d) the overflow's redo (S5's rare path): with the
// raw buffer cut to 40 entries (ContactSystem::debug_set_raw_capacity) on both CCD paths, 20 steps: the chunk decisions equal on the
// two paths and both passes' chunks halved below a third stepper's at the default capacity, the status path's rare path counted;
// the states bit for bit, the candidates, the kept and removed pairs and max_penetration equal on all three (`hits` is not compared
// with the third: an overflowed range's partial narrow phase reports some hits twice, which the merge drops); (e) a single query
// object over the capacity (debug_set_raw_capacity(1)) throws "contact: a single query object produced more than 1 broad-phase
// candidates" on both paths. S7 phase 2 Task 11: (f) ccd_and_update's rider: a device double read with the status (3.25), and the
// default null rider's 0 before and after that call.
#undef NDEBUG
#include <contact/contact_system.cuh>
#include <core/cuda_check.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void set_env(const char* k, const char* v) {
#ifdef _WIN32
    _putenv_s(k, v);
#else
    setenv(k, v, 1);
#endif
}
std::vector<cs::real3> download(const cs::real3* d, int n) {
    std::vector<cs::real3> h(static_cast<size_t>(n));   // (the plan's h(size_t(n)) declares a function: the most vexing parse)
    CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(cs::real3) * size_t(n), cudaMemcpyDeviceToHost));
    return h;
}
}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // the lines reach a redirected log before a failed assert aborts
    const std::string cfg = std::string(CS_TEST_CONFIG_DIR) + "two_cubes_momentum.json";
    cs::SceneDesc desc = cs::load_scene_desc(cfg);
    assert(desc.logging.debug_check_penetration);
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper stepper(scene);
    {   // (c)
        std::string what;
        double d = 0;
        try {
            (void)stepper.debug_sweep_now(stepper.device_x_prev(), d);
        } catch (const std::logic_error& e) {
            what = e.what();
        }
        assert(what.find("no CCD pass yet") != std::string::npos);
        std::printf("(c) before any CCD: %s\n", what.c_str());
    }
    set_env("CS_CCD_PASS_READBACK", "1");   // read by ContactSystem's constructor: this stepper's CCD reads each pass back (83a5db6)
    cs::Stepper per_pass(scene);
    set_env("CS_CCD_PASS_READBACK", "0");
    int compared = 0, finite = 0;
    double closest = -1e30;
    for (int k = 0; k < 40; ++k) {   // (a)
        stepper.step();
        per_pass.step();
        const cs::StepStats& s = stepper.last_stats();
        const cs::StepStats& q = per_pass.last_stats();
        int ref_violations = 0;
        const double ref = stepper.contact_system()->debug_min_distance(stepper.device_x_prev(), ref_violations);
        assert(s.max_penetration == -ref);   // the reference sweep at the same x: bit for bit (neither is 0 or NaN here)
        assert(ref_violations == 0 && stepper.last_violation_step() == -1);   // the scene keeps its separation
        double now = 0;   // the asynchronous sweep again, read at once: the same words
        assert(stepper.debug_sweep_now(stepper.device_x_prev(), now) == ref_violations && now == ref);
        assert(s.candidates == q.candidates && s.hits == q.hits && s.kept == q.kept && s.removed == q.removed &&
               s.ccd_filtered == q.ccd_filtered && s.prescribed_hits == q.prescribed_hits && s.outer_iters == q.outer_iters);
        assert(s.max_penetration == q.max_penetration);
        if (s.max_penetration > -1e29) ++finite, closest = std::max(closest, s.max_penetration);   // a real distance compared
        const std::vector<cs::real3> xa = download(stepper.device_x_prev(), stepper.n_vertices()),
                                     xb = download(per_pass.device_x_prev(), per_pass.n_vertices());
        assert(std::memcmp(xa.data(), xb.data(), sizeof(cs::real3) * xa.size()) == 0);
        if (k == 0 || k == 39)
            std::printf("(a) step %d: max_penetration %.17g (the reference's %.17g), candidates %lld, hits %d, kept %d\n", k + 1,
                        s.max_penetration, -ref, s.candidates, s.hits, s.kept);
        ++compared;
    }
    {   // (b) the readback's path for a violation: the injected words logged with the step
        stepper.debug_inject_violation(3, -1e-4);   // test-only: the next commit's sweep words get 3 violations and a distance of -0.1 mm
        stepper.step();
        const cs::StepStats& s = stepper.last_stats();
        std::printf("(b) injected: step %lld logged, max_penetration %.6e\n", stepper.last_violation_step(), s.max_penetration);
        assert(stepper.last_violation_step() == 40 && std::abs(s.max_penetration - 1e-4) < 1e-12);
    }
    {   // (a) each stepper took its own CCD path
        long long sp = 0, pp = 0, ov = 0, sq = 0, pq = 0, oq = 0;
        stepper.contact_system()->debug_ccd_paths(sp, pp, ov);
        per_pass.contact_system()->debug_ccd_paths(sq, pq, oq);
        std::printf("(a) CCD calls: %lld on the status path (S5) and %lld per pass for the first stepper, %lld and %lld for the "
                    "CS_CCD_PASS_READBACK=1 one\n", sp, pp, sq, pq);
        assert(sp > 0 && pp == 0 && ov == 0 && sq == 0 && pq > 0);
    }
    std::printf("(a) %d steps compared (%d with a real distance, the closest %.6e m), the CCD's counts and the states equal the "
                "per-pass readback's\n", compared, finite, -closest);
    assert(finite > 0);
    {   // (d) the overflow's redo: both CCD paths with the raw buffer cut to kCap entries (debug_set_raw_capacity), so that a pass's
        // ranges overflow and are halved and redone, against a stepper at the default capacity
        constexpr int kCap = 40;   // the scene has 18 vertices: about 130 candidates a pass, at most a few dozen a query object
        cs::Stepper a(scene);
        set_env("CS_CCD_PASS_READBACK", "1");
        cs::Stepper b(scene);
        set_env("CS_CCD_PASS_READBACK", "0");
        cs::Stepper full(scene);
        a.contact_system()->debug_set_raw_capacity(kCap);
        b.contact_system()->debug_set_raw_capacity(kCap);
        int min_pt = 1 << 30, min_ee = 1 << 30, full_pt = 0, full_ee = 0;
        for (int k = 0; k < 20; ++k) {
            a.step();
            b.step();
            full.step();
            const cs::StepStats &sa = a.last_stats(), &sb = b.last_stats(), &sf = full.last_stats();
            // the candidates, the kept and removed pairs: chunking-independent (an overflowed range's partial narrow phase reports
            // some hits twice, which the merge's unique drops: `hits` counts them and is not compared with the full stepper's)
            assert(sa.candidates == sb.candidates && sa.candidates == sf.candidates);
            assert(sa.kept == sb.kept && sa.kept == sf.kept && sa.removed == sb.removed && sa.removed == sf.removed);
            assert(sa.prescribed_hits == sb.prescribed_hits && sa.outer_iters == sb.outer_iters && sa.outer_iters == sf.outer_iters);
            assert(sa.max_penetration == sb.max_penetration && sa.max_penetration == sf.max_penetration);
            int pt = 0, ee = 0, pt_b = 0, ee_b = 0;
            a.contact_system()->debug_chunk_lengths(pt, ee);
            b.contact_system()->debug_chunk_lengths(pt_b, ee_b);
            assert(pt == pt_b && ee == ee_b);   // the same chunk decisions on the two paths
            min_pt = std::min(min_pt, pt);
            min_ee = std::min(min_ee, ee);
            full.contact_system()->debug_chunk_lengths(full_pt, full_ee);
            const std::vector<cs::real3> xa = download(a.device_x_prev(), a.n_vertices()), xb = download(b.device_x_prev(), b.n_vertices()),
                                         xf = download(full.device_x_prev(), full.n_vertices());
            assert(std::memcmp(xa.data(), xb.data(), sizeof(cs::real3) * xa.size()) == 0);
            assert(std::memcmp(xa.data(), xf.data(), sizeof(cs::real3) * xa.size()) == 0);
        }
        std::printf("(d) raw capacity %d: chunks down to %d (pt) and %d (ee) query objects against %d and %d at the default "
                    "capacity; 20 steps: the states, candidates, kept, removed and max_penetration equal on both paths and at the "
                    "default capacity, the chunk decisions equal\n", kCap, min_pt, min_ee, full_pt, full_ee);
        assert(min_pt < full_pt || min_ee < full_ee);   // the overflow's path was taken (the line above says by which pass)
        long long sp = 0, pp = 0, ov = 0;
        a.contact_system()->debug_ccd_paths(sp, pp, ov);
        std::printf("(d) the status path: %lld CCD calls, %lld passes overflowed and redone; the per-pass stepper: ", sp, ov);
        assert(sp > 0 && pp == 0 && ov > 0);
        b.contact_system()->debug_ccd_paths(sp, pp, ov);
        std::printf("%lld CCD calls per pass\n", pp);
        assert(sp == 0 && pp > 0);
    }
    for (const char* readback : {"0", "1"}) {   // (e) a single query object over the capacity, on both paths
        set_env("CS_CCD_PASS_READBACK", readback);
        cs::Stepper one(scene);
        set_env("CS_CCD_PASS_READBACK", "0");
        one.contact_system()->debug_set_raw_capacity(1);
        std::string what;
        try {
            one.step();
        } catch (const std::runtime_error& e) {
            what = e.what();
        }
        std::printf("(e) CS_CCD_PASS_READBACK=%s, raw capacity 1: %s\n", readback, what.c_str());
        assert(what.find("contact: a single query object produced more than 1 broad-phase candidates") != std::string::npos);
    }
    {   // (f) S7 phase 2 Task 11: the CCD's status carries the caller's double (the outer loop's RMS sum rides it); the default null
        // rider gives 0, before a call with a rider and after it (the review of Task 11, Minor 2: (a)-(e) hold no CcdResult, so the
        // default's 0 is asserted here)
        const cs::CcdResult r0 = stepper.contact_system()->ccd_and_update(stepper.device_x_prev(), stepper.device_x_prev(), 1.0);
        assert(r0.rider == 0.0 && r0.alpha == 1.0);
        double* d = nullptr;
        CS_CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&d), sizeof(double)));
        const double v = 3.25;
        CS_CUDA_CHECK(cudaMemcpy(d, &v, sizeof(double), cudaMemcpyHostToDevice));
        const cs::CcdResult r = stepper.contact_system()->ccd_and_update(stepper.device_x_prev(), stepper.device_x_prev(), 1.0, d);
        assert(r.rider == 3.25 && r.alpha == 1.0);
        const cs::CcdResult r1 = stepper.contact_system()->ccd_and_update(stepper.device_x_prev(), stepper.device_x_prev(), 1.0);
        assert(r1.rider == 0.0 && r1.alpha == 1.0);
        CS_CUDA_CHECK(cudaFree(d));
        std::printf("(f) the CCD's status rider: %.17g; the default null rider %.17g before it and %.17g after it\n", r.rider, r0.rider,
                    r1.rider);
    }
    std::printf("test_debug_sweep_async: OK\n");
    return 0;
}
