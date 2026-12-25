// S7 S2 (the plan's Task 14): two steppers on one scene in one process, the host decisions (newton_on_device false, 83a5db6's) and the
// device decisions with the Newton step's graph (true): after every step the states (x, v of every vertex) bit for bit, the steps'
// inner_newton, pcg_iters_total, line_search_halvings equal, the energy bit for bit (both NaN in (c)); the RMS velocity of every
// accepted increment within one ulp; every Newton step's PCG counted on the fused path on both (F3: the counters count under s7).
// (a) twisting_cloth_easy.json, 60 steps (self-contact; a graph captured, updated and launched at every outer iteration); (b) the V4
// sheet's shell (v4_sigma_55_k8.json's bodies, no air), 40 steps; (c) section 11.2 mode 2, the halving cap: a NaN in every
// positional energy (debug_poison_energy) on both steppers: no trial accepted, both run max_halvings halvings (the device's inside the
// graph's WHILE node, and on the host for a generation's direct first step), keep the same r and log "line search exhausted"; (d) the
// refused branches forced (two graphs around the PCG's launch, the fallback driven by the host), twisting_cloth_easy.json, 20 steps.
// Beyond the plan's lines: (a) requires an update (Task 4's review M-7 (i): a graph that holds both the cooperative PCG node and the
// conditional WHILE node, refreshed by cudaGraphExecUpdate at a new generation).
// S7 S3 (the plan's Task 15, beyond its lines): (e), (f) both steppers on the pipelined fused kernel (set_cg_pipelined), (a)'s and
// (b)'s scenes: the host path's direct launch and the device path's captured cooperative node of k_pcg_fused_pipelined bit for bit,
// and every solve counted on its intended path on both (the path word is the kernel's own, k_newton_pcg_outcome).
// Task 14's review, folded into Task 15:
//   I-1: the halving fallback's host-driven trials are counted (NewtonSequence::host_fallback_trials, ..._after_graph): (c) runs with
//        inner_max_iters 2, so that every outer iteration's second Newton step replays the graph its first captured, and asserts that
//        the host drove no trial after a graph launch (every graph launch's fallback ran in its WHILE node: its halvings equal the
//        host's), and that replays outnumber captures; (d2) the refused branches poisoned: the host drives the fallback after each
//        graph launch (> 0).
//   M-1: what the cases cover and what they do not. (a) and (e) have inner_max_iters 1: each graph launch follows its capture or
//        update directly, never a replay of an earlier capture; the replays of an unchanged generation are (b), (f) and (c) (and the
//        coupled runs). (g), the V4 sheet's shell with a DeviceArray growth between two Newton steps of one outer iteration
//        (Stepper::debug_grow_between_replays: the PCG's partial array reallocated where the graph would replay): the growth
//        re-captures (1 capture where a replay would have run; the allocation epoch in the generation) and the states stay bit for
//        bit. Not covered here: a pair-count change within an outer iteration (none can happen: nothing between two Newton steps of
//        one outer iteration moves the counts), and the friction pairs' presence is not asserted (twisting_cloth_easy.json has
//        friction 0; the V4 sheet's 0.3 acts only on pairs that form).
//   M-5: a scene whose keyframe files are absent (twisting_cloth_easy.json's grip_easy_{left,right}.npy are gitignored) skips its
//        cases with a line naming the files and the generator, and the V4 cases still run.
//   M-6: (h) the device's capture refused after step 3 (NewtonSequence::debug_refuse_capture): one refusal counted, the graph off,
//        the Newton steps run directly from there, the states bit for bit; every other case asserts no refusal.
// twisting_cloth_easy.json reads asset/twisting_cloth/grip_easy_{left,right}.npy, gitignored: `python tool/gen_twisting_cloth.py`
// makes them (and rewrites sheet_50x50.obj byte for byte).
// Task 15's review M-3 (folded into Task 16): a fresh checkout does not skip the keyframe cases silently any more: when the files are
// absent the test runs the generator once (`python tool/gen_twisting_cloth.py`, the bare `python` the other C++ tests call) and checks
// that the committed sheet_50x50.obj it rewrites is byte for byte the one before; only if the generator cannot run are the cases
// skipped, and then the test exits 77, which ctest reports as skipped (SKIP_RETURN_CODE), not as a pass.
#undef NDEBUG
#include <core/cuda_check.h>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/newton_device.cuh>
#include <solver/stepper.h>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <stdexcept>
#include <vector>

namespace {
std::vector<cs::real3> download(const cs::real3* d, int n) {
    std::vector<cs::real3> h(static_cast<size_t>(n));
    CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(cs::real3) * size_t(n), cudaMemcpyDeviceToHost));
    return h;
}
bool same_bits(const std::vector<cs::real3>& a, const std::vector<cs::real3>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), sizeof(cs::real3) * a.size()) == 0;
}
bool same_double(double a, double b) { return (std::isnan(a) && std::isnan(b)) || std::memcmp(&a, &b, sizeof(double)) == 0; }
bool within_ulp(double a, double b) {
    return (std::isnan(a) && std::isnan(b)) || a == b || b == std::nextafter(a, INFINITY) || b == std::nextafter(a, -INFINITY);
}
// one case: the scene, its steps, and what it switches and asserts beyond the per-step comparison
struct Case {
    const char* config;
    int steps;
    const char* what;
    bool poison = false, refused = false, expect_replays = false, expect_updates = false;
    bool pipelined = false;               // S7 S3: both steppers on the pipelined fused kernel
    int inner_max_iters = 0;              // > 0: newton.inner_max_iters overridden (Task 14's review I-1)
    int host_trials_after_graph = -1;     // I-1: -1 not checked, 0 must be 0, 1 must be > 0
    int grow_after_step = -1;             // M-1: >= 0: debug_grow_between_replays armed after that step on both steppers
    int refuse_after_step = -1;           // M-6: >= 0: the device's next capture after that step refused (debug_refuse_capture)
};
// M-5: the keyframe files a scene reads that are absent
std::vector<std::string> missing_keyframes(const cs::SceneDesc& d) {
    std::vector<std::string> m;
    for (const cs::BodyDesc& b : d.bodies)
        for (const cs::DirichletDesc& dc : b.dirichlet)
            if (!dc.motion.keyframe_file.empty() && !std::filesystem::exists(dc.motion.keyframe_file)) m.push_back(dc.motion.keyframe_file);
    return m;
}
int g_skipped = 0;
std::string file_bytes(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}
// Task 15's review M-3: the generator, once, when a scene's keyframes are absent; the committed OBJ it rewrites must not change
bool generate_keyframes() {
    static int done = -1;
    if (done >= 0) return done == 1;
    const std::string asset = CS_TEST_ASSET_DIR, obj = asset + "twisting_cloth/sheet_50x50.obj";
    const std::string before = file_bytes(obj);
    const std::string cmd = "python \"" + asset + "../tool/gen_twisting_cloth.py\"";
    std::printf("the twisting cloth's keyframes are absent: %s\n", cmd.c_str());
    std::fflush(stdout);
    const int rc = std::system(cmd.c_str());
    const std::string after = file_bytes(obj);
    if (rc == 0 && !before.empty() && after != before) {
        std::fprintf(stderr, "test_stepper_device_newton: the generator rewrote %s with other bytes than the committed file's\n", obj.c_str());
        std::exit(1);
    }
    done = rc == 0 ? 1 : 0;
    if (rc != 0) std::printf("the generator exited with %d: the keyframe cases are skipped\n", rc);
    return done == 1;
}
void compare(const Case& c) {
    const std::string config = c.config;
    const int steps = c.steps;
    const bool poison = c.poison, refused = c.refused;
    const char* what = c.what;
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + config);
    desc.air.reset();   // the shell alone (a coupled config's bodies)
    if (!missing_keyframes(desc).empty()) (void)generate_keyframes();   // Task 15's review M-3
    if (const std::vector<std::string> missing = missing_keyframes(desc); !missing.empty()) {   // M-5
        std::printf("%s: SKIPPED: %s absent (gitignored; `uv run --frozen --project tool/plane python tool/gen_twisting_cloth.py` "
                    "generates the twisting cloth's keyframes)\n", what, missing.front().c_str());
        ++g_skipped;
        return;
    }
    if (c.inner_max_iters > 0) desc.newton.inner_max_iters = c.inner_max_iters;   // I-1
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper host(scene), dev(scene);
    dev.set_newton_on_device(true);
    if (c.pipelined) host.set_cg_pipelined(true), dev.set_cg_pipelined(true);   // S7 S3: (e), (f)
    if (refused) dev.newton_sequence().cooperative_in_graph = false, dev.newton_sequence().while_in_graph = false;
    if (poison) host.debug_poison_energy(true), dev.debug_poison_energy(true);
    long long newton = 0, halvings = 0;
    int rms_evaluated = 0;
    for (int k = 0; k < steps; ++k) {
        if (c.grow_after_step >= 0 && k == c.grow_after_step + 1)   // M-1
            host.debug_grow_between_replays(), dev.debug_grow_between_replays();
        if (c.refuse_after_step >= 0 && k == c.refuse_after_step + 1) dev.newton_sequence().debug_refuse_capture = true;   // M-6
        host.step();
        dev.step();
        const cs::StepStats &a = host.last_stats(), &b = dev.last_stats();
        assert(a.inner_newton == b.inner_newton && a.pcg_iters_total == b.pcg_iters_total && a.line_search_halvings == b.line_search_halvings);
        assert(same_double(a.energy, b.energy));
        assert(a.pcg_fused_solves == a.inner_newton && b.pcg_fused_solves == b.inner_newton && b.pcg_unfused_solves == 0);
        assert(within_ulp(host.last_rms_v(), dev.last_rms_v()));   // the velocity test's RMS: one ulp (spec section 3.4, S2)
        assert(same_bits(download(host.device_x_prev(), host.n_vertices()), download(dev.device_x_prev(), dev.n_vertices())));
        assert(same_bits(download(host.device_v(), host.n_vertices()), download(dev.device_v(), dev.n_vertices())));
        newton += a.inner_newton, halvings += a.line_search_halvings;
        if (!std::isnan(host.last_rms_v())) ++rms_evaluated;
    }
    const cs::NewtonSequence& q = dev.newton_sequence();
    std::printf("%s: %d steps, %lld Newton steps, %lld halvings, bit for bit; %d direct, %d captured, %d updated, %d replayed "
                "(captures %.1f ms in all; the velocity test's RMS evaluated on %d steps, the last %.17g host, %.17g device); "
                "host-driven fallback trials %d (%d after a graph launch); refused captures %d\n",
                what, steps, newton, halvings, q.direct_runs(), q.captures(), q.updates(), q.replays(), q.capture_ms(),
                rms_evaluated, host.last_rms_v(), dev.last_rms_v(), q.host_fallback_trials(), q.host_fallback_trials_after_graph(),
                q.capture_refusals());
    if (c.expect_replays) assert(q.replays() > 0);   // the graph path ran (a scene whose outer iterations take one Newton step each does not)
    if (c.expect_updates) assert(q.updates() > 0);   // M-7 (i): the cooperative node and the WHILE node in one graph, updated
    if (poison) assert(halvings >= (long long)steps * desc.newton.line_search.max_halvings);
    if (c.refuse_after_step < 0) {
        assert(q.capture_refusals() == 0);   // Task 14's review M-6: no capture degraded to the direct path
    } else {   // M-6: the forced refusal degraded to direct runs, once, the states bit for bit (above); the graph off from there
        assert(q.capture_refusals() == 1 && !q.enabled && q.direct_runs() > 1);
    }
    if (c.host_trials_after_graph == 0) {   // I-1: every graph launch's fallback ran in the WHILE node, replays among them
        assert(q.host_fallback_trials_after_graph() == 0);
        assert(q.replays() > q.captures());
    }
    if (c.host_trials_after_graph == 1) assert(q.host_fallback_trials_after_graph() > 0);   // I-1: the host drove it after a launch
    if (c.grow_after_step >= 0) {   // M-1: the growth between two replays re-captured; the states stayed bit for bit (above)
        std::printf("%s: %d growth between two Newton steps of an outer iteration, %d re-capture on the device path\n", what,
                    dev.debug_grows(), dev.debug_grow_recaptures());
        assert(dev.debug_grows() == 1 && host.debug_grows() == 1);
        assert(dev.debug_grow_recaptures() == 1 && host.debug_grow_recaptures() == 0);
    }
}
Case make(const char* config, int steps, const char* what) {
    Case c;
    c.config = config, c.steps = steps, c.what = what;
    return c;
}
}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // every line out before a failure
    try {
        Case a = make("twisting_cloth_easy.json", 60, "(a) twisting cloth");
        a.expect_replays = a.expect_updates = true;
        compare(a);
        compare(make("aero/v4_sigma_55_k8.json", 40, "(b) the V4 sheet's shell"));
        Case cc = make("twisting_cloth_easy.json", 2, "(c) NaN energies, the halving cap (inner_max_iters 2)");
        cc.poison = cc.expect_replays = true;
        cc.inner_max_iters = 2;          // Task 14's review I-1: the WHILE node in replayed graphs
        cc.host_trials_after_graph = 0;
        compare(cc);
        Case d = make("twisting_cloth_easy.json", 20, "(d) the refused branches");
        d.refused = d.expect_replays = true;
        compare(d);
        Case d2 = make("twisting_cloth_easy.json", 2, "(d2) the refused branches, NaN energies");
        d2.refused = d2.expect_replays = d2.poison = true;
        d2.host_trials_after_graph = 1;  // Task 14's review I-1: the host drives the fallback after the graph launches
        compare(d2);
        Case e = make("twisting_cloth_easy.json", 30, "(e) the pipelined kernel (S7 S3), twisting cloth");
        e.expect_replays = e.expect_updates = e.pipelined = true;
        compare(e);
        Case f = make("aero/v4_sigma_55_k8.json", 40, "(f) the pipelined kernel (S7 S3), the V4 sheet's shell");
        f.pipelined = true;
        compare(f);
        Case g = make("aero/v4_sigma_55_k8.json", 20, "(g) a growth between two replays, the V4 sheet's shell");
        g.grow_after_step = 4;           // Task 14's review M-1
        compare(g);
        Case h = make("aero/v4_sigma_55_k8.json", 12, "(h) a refused capture degraded to direct runs, the V4 sheet's shell");
        h.refuse_after_step = 3;         // Task 14's review M-6
        compare(h);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "test_stepper_device_newton: FAILED with an exception: %s\n", e.what());
        return 1;
    }
    if (g_skipped) {   // Task 15's review M-3: a skip ctest reports as one (SKIP_RETURN_CODE 77), not a pass
        std::printf("test_stepper_device_newton: SKIPPED %d case(s): their keyframe files are absent and the generator did not run\n", g_skipped);
        return 77;
    }
    std::printf("test_stepper_device_newton: OK\n");
    return 0;
}
