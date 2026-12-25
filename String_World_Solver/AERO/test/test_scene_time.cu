// S3 Task 4 (P1; S3 §3.4, §7 test 5): time in the scene and in the stepper, for the coupled runner. Scene::evaluate_targets_at(t_end)
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// and held_mask_at(t_end) evaluate the prescribed motions, keyframes and held regions at the end t_end (s) of a step of any length;
// a motion or a release given in frames is converted at load with simulation.dt: the window [start_frame·dt, (end_frame + 1)·dt],
// the release time release_frame·dt, keyframes dt·substeps apart. A scene given in seconds is time-based (Scene::time_based()):
// its stepper's solve() and step() evaluate at t + h; one given in frames keeps the frame-indexed path (evaluate_targets(frame),
// held_mask(frame)), the old one bit for bit: the baseline scenes prove that (output/s3/task4/), not this test.
// Stepper::set_step(h) sets the step size, set_time_based overrides the scene's mode.
// (a) app/config/card_shuffle.json: evaluate_targets_at((frame + 1)·dt) equals evaluate_targets(frame) to 1e-12 for frames 0, 10,
//     49 (end_frame, the clamp boundary) and 60 (past it) on the first body's two regions (translations over frames 0..49), and at
//     every frame of the run on every prescribed vertex (the keyframed plates, substeps 1, move from frame 149 to 250);
//     held_mask_at((frame + 1)·dt) equals held_mask(frame) at every frame;
// (b) a keyframed region (3 keyframes from a .npy written here with cnpy, substeps 10, dt_kf = 0.1 s): at t = 1.5 dt_kf the
//     targets are the mean of keyframes 1 and 2 (1e-12), at other fractional times the linear blend, from 2 dt_kf on the last
//     keyframe; at (frame + 1)·dt the frame-indexed targets for frames 0..29; at load, a frame window on a keyframe motion and
//     too few keyframes for the run (ceil(frames/substeps) + 1 of them) are warned about, enough keyframes are not;
// (c) card_shuffle's first body (release_frame 51, released at 51·dt): held at t_end = 50·dt, 50.5·dt, 51·dt and within the
//     relative 1e-9 after it, free from 51·dt·(1 + 1e-8) on (51.5·dt, 52·dt); and on a clock that sums its steps: the quad
//     given in seconds at dt = 0.02 s, released at 51·dt = 1.02 s, run by step() (its own time-based mode at h = dt), ends step 51
//     at 1.0200000000000005 s, past 1.02 s by round-off, and must still hold the vertex there, then free it at step 52;
// (d) set_step and set_time_based throw std::logic_error while a step is open (set_step std::invalid_argument for h <= 0); the
//     frame-indexed quad (keyframed and held regions) refuses a step size other than simulation.dt: solve() and step() throw
//     std::logic_error naming set_time_based before the step opens; set_step(h); solve(); commit(); advances time() by h;
//     time-based (set_time_based(true)) with h = 1.6 dt on that quad: the solved prescribed and held vertices are
//     evaluate_targets_at(t + h) (1e-12; the frame-indexed targets
//     differ by more than 1e-3), the device held mask is held_mask_at(t + h) (the second step releases the held vertex, which the
//     frame-indexed mask would still hold), the committed velocity of a prescribed vertex is (x*(t + h) - x^n)/h; and nothing
//     derived from the step size stays behind: a stepper built at dt = 0.01 s and set_step(0.016) is bitwise a stepper built at
//     dt = 0.016 s over 5 steps of app/config/sphere_drop_plane.json brought into sliding contact with friction (as in
//     test_stepper_solve_commit), where h, h^2, mu and the friction's eps_v·dt all enter, and time() is the sum of the steps;
// (e) release_frame and release_time on one dirichlet entry are refused naming both keys, a frame key and a time key on one
//     motion too; the time keys parse, round-trip through the resolved config and evaluate as given (a translation over
//     [start_time, end_time], held while t_end <= release_time); the scene is time-based; the frame-indexed path refuses a
//     region given in seconds (std::logic_error, step() included when the stepper is forced onto it) and the scene's own mode
//     runs it under step(); a region that build_scene did not resolve (no keyframe spacing, a release_frame without
//     release_time) is refused by the time-based path;
// (f) the scene decides its mode: the quad written in seconds and the same quad written in frames, 5 x step() each (the first on
//     the time-based path at h = dt, the second on the frame-indexed path), agree to 1e-12 in positions and exactly in the held
//     masks; their clocks differ by the sum's round-off only.
#ifdef _MSC_VER
// cnpy::npy_save sums the shape into an int (std::accumulate with the initial value 1, ext/cnpy/cnpy.h:124), which the STL
// reports as C4244 inside <numeric>. Its templates take the warning state in force where <numeric> is first included, so the
// push/pop spans the include block.
#pragma warning(push)
#pragma warning(disable : 4244)
#endif
#include <contact/contact_system.cuh>
#include <core/cuda_check.h>
#include <core/log.h>
#include <core/typedef.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include "../ext/cnpy/cnpy.h"   // the project's .npy writer (cnpy exports no include directory of its own)
#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <memory>
#include <spdlog/sinks/ostream_sink.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#ifdef _MSC_VER
#pragma warning(pop)
#endif

namespace {

using cs::real;
using cs::real3;
using json = nlohmann::json;

constexpr double kTol = 1e-12;   // m

// max over the listed columns of |a - b|_inf
double max_diff(const Eigen::Matrix3Xd& a, const Eigen::Matrix3Xd& b, const std::vector<int>& cols) {
    double m = 0.0;
    for (int c : cols) m = std::max(m, (a.col(c) - b.col(c)).cwiseAbs().maxCoeff());
    return m;
}

// the global vertices of the regions of one body (of every region for body < 0)
std::vector<int> region_vertices(const cs::Scene& s, int body) {
    std::vector<int> v;
    for (const cs::PrescribedRegion& r : s.prescribed)
        if (body < 0 || r.body == body) v.insert(v.end(), r.global_vertices.begin(), r.global_vertices.end());
    return v;
}

std::vector<real3> to_host(const real3* d, int n) {
    std::vector<real3> h(static_cast<size_t>(n));
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(real3) * h.size(), cudaMemcpyDeviceToHost));
    return h;
}

double dist_inf(const real3& a, const Eigen::Vector3d& b) {
    return std::max({std::fabs(double(a.x) - b.x()), std::fabs(double(a.y) - b.y()), std::fabs(double(a.z) - b.z())});
}

// 0: nothing thrown, 1: std::invalid_argument, 2: another std::logic_error
template <class F>
int thrown(F f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return 1;
    } catch (const std::logic_error&) {
        return 2;
    }
    return 0;
}

cs::Scene build(const json& j) { return cs::build_scene(cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR)); }

// what build_scene logs at warn level for the scene j (the log goes to a string meanwhile)
std::string load_warnings(const json& j) {
    std::ostringstream os;
    auto& sinks = spdlog::default_logger()->sinks();
    const auto saved = sinks;
    sinks.assign(1, std::make_shared<spdlog::sinks::ostream_sink_mt>(os));
    cs::set_log_level("warn");
    try {
        (void)build(j);
    } catch (...) {
        sinks = saved;
        cs::set_log_level("error");
        throw;
    }
    sinks = saved;
    cs::set_log_level("error");
    return os.str();
}

// ---- the keyframed quad: a unit square of cloth in z = 0; vertices 0 and 1 follow 3 keyframes (substeps 10), vertex 2 is held
// (a translation at 0.5 m/s in z) until release_frame 2, vertex 3 is free ----
std::string write_quad_obj() {
    std::filesystem::create_directories(CS_TEST_OUTPUT_DIR);
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + "scene_time_quad.obj";
    std::ofstream f(path);
    f << "# test_scene_time: a unit square in z = 0\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3\nf 3 4 1\n";
    f.close();
    assert(f.good());
    return path;
}

std::string write_keyframes() {
    // [keyframe][vertex][xyz], C order; keyframe 0 is the rest state of vertices 0 = (0, 0, 0) and 1 = (1, 0, 0)
    const double k[3][2][3] = {{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}},
                               {{0.01, 0.02, 0.1}, {1.03, -0.01, 0.12}},
                               {{0.05, -0.04, 0.3}, {1.07, 0.02, 0.26}}};
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + "scene_time_keyframes.npy";
    cnpy::npy_save<double>(path, &k[0][0][0], {3, 2, 3});
    return path;
}

json quad_json(const std::string& obj, const std::string& npy) {
    const json keyframed = {{"select", json::array({0, 1})},
                            {"motion", {{"type", "keyframes"}, {"file", npy}, {"substeps", 10}}}};
    const json held = {{"select", json::array({2})},
                       {"motion", {{"type", "translation"}, {"velocity", json::array({0.0, 0.0, 0.5})}}},
                       {"release_frame", 2}};
    const json body = {{"name", "quad"}, {"type", "cloth"}, {"file", obj}, {"material", "sheet"},
                       {"dirichlet", json::array({keyframed, held})}};
    return {
        {"simulation", {{"dt", 0.01}, {"frames", 30}, {"gravity", json::array({0.0, 0.0, 0.0})}, {"save_bgeo", false}}},
        {"contact", {{"enable", false}}},
        {"materials",
         {{"sheet",
           {{"model", "cloth_stvk"}, {"mu_mem", 1e-3}, {"nu", 0.3}, {"density", 200.0}, {"thickness", 1e-3}, {"k_bend", 0.0}}}}},
        {"bodies", json::array({body})},
    };
}

// (a)
void test_frame_equivalence(const cs::Scene& scene) {
    const double dt = scene.desc.simulation.dt;
    const std::vector<int> first = region_vertices(scene, 0), all = region_vertices(scene, -1);
    assert(first.size() == 14);
    // the conversion at load: the first body's frames 0..49 are [0, 50 dt], its release_frame 51 is 51 dt; the plates' keyframes
    // (substeps 1) play from 0, dt apart
    for (const cs::PrescribedRegion& r : scene.prescribed) {
        if (r.body == 0) {
            assert(r.motion.start_frame == 0 && r.motion.end_frame == 49 && r.release_frame == 51);
            assert(r.start_time == 0.0 && r.end_time == 50.0 * dt && r.release_time == 51.0 * dt);
        }
        if (r.motion.type == cs::MotionDesc::Type::Keyframes)
            assert(r.start_time == 0.0 && std::isinf(r.end_time) && r.keyframe_dt == dt && r.release_time < 0.0);
    }
    Eigen::Matrix3Xd I, T;
    for (int frame : {0, 10, 49, 60}) {
        scene.evaluate_targets(frame, I);
        scene.evaluate_targets_at(double(frame + 1) * dt, T);
        const double d_first = max_diff(I, T, first), d_all = max_diff(I, T, all), moved = max_diff(T, scene.x0, first);
        std::printf("(a) frame %2d, t_end = %.2f s: the first body's regions moved %.4e m; |time - frame| %.3e on them, %.3e on "
                    "all %zu prescribed vertices\n",
                    frame, double(frame + 1) * dt, moved, d_first, d_all, all.size());
        assert(moved > 0.0);
        assert(d_first <= kTol && d_all <= kTol);
    }
    {   // past end_frame the motion is frozen: the time path at 61 dt is bitwise its value at 50 dt (= end_time)
        Eigen::Matrix3Xd A, B;
        scene.evaluate_targets_at(50.0 * dt, A);
        scene.evaluate_targets_at(61.0 * dt, B);
        assert(max_diff(A, B, first) == 0.0);
    }
    const int frames = scene.desc.simulation.frames;
    {   // every frame of the run, every prescribed vertex: the plates' keyframes are static up to frame 148 and move from 149 to 250
        std::vector<int> plates;
        for (const cs::PrescribedRegion& r : scene.prescribed)
            if (r.motion.type == cs::MotionDesc::Type::Keyframes)
                plates.insert(plates.end(), r.global_vertices.begin(), r.global_vertices.end());
        double d = 0.0, plates_moved = 0.0;
        for (int frame = 0; frame < frames; ++frame) {
            scene.evaluate_targets(frame, I);
            scene.evaluate_targets_at(double(frame + 1) * dt, T);
            d = std::max(d, max_diff(I, T, all));
            plates_moved = std::max(plates_moved, max_diff(T, scene.x0, plates));
        }
        std::printf("(a) every frame 0..%d: |time - frame| <= %.3e on all prescribed vertices (the keyframed plates move up to %.4e m)\n",
                    frames - 1, d, plates_moved);
        assert(d <= kTol && plates_moved > 0.0);
    }
    int differ = 0, with_held = 0;
    std::vector<int> hi, ht;
    for (int frame = 0; frame < frames; ++frame) {
        const bool ai = scene.held_mask(frame, hi);
        const bool at = scene.held_mask_at(double(frame + 1) * dt, ht);
        differ += (ai != at || hi != ht) ? 1 : 0;
        with_held += ai ? 1 : 0;
    }
    std::printf("(a) held_mask_at((frame + 1) dt) == held_mask(frame) at %d of %d frames (%d of them hold vertices)\n",
                frames - differ, frames, with_held);
    assert(differ == 0 && with_held > 0 && with_held < frames);
}

// (b)
void test_keyframes(const cs::Scene& scene, const json& quad) {
    const cs::PrescribedRegion& kr = scene.prescribed[0];
    assert(kr.motion.type == cs::MotionDesc::Type::Keyframes && kr.keyframes.size() == 3 && kr.motion.substeps == 10);
    const double dt = scene.desc.simulation.dt, dt_kf = dt * 10;
    assert(kr.keyframe_dt == dt_kf && kr.start_time == 0.0 && std::isinf(kr.end_time));
    const std::vector<int>& g = kr.global_vertices;
    auto at = [&](double t) {
        Eigen::Matrix3Xd X;
        scene.evaluate_targets_at(t, X);
        Eigen::Matrix3Xd R(3, Eigen::Index(g.size()));
        for (size_t i = 0; i < g.size(); ++i) R.col(Eigen::Index(i)) = X.col(g[i]);
        return R;
    };
    const std::vector<Eigen::Matrix3Xd>& K = kr.keyframes;
    const double e = (at(1.5 * dt_kf) - 0.5 * (K[1] + K[2])).cwiseAbs().maxCoeff();
    std::printf("(b) t = 1.5 dt_kf = %.3f s: |x* - (keyframe 1 + keyframe 2)/2| = %.3e (the two keyframes are %.3e m apart)\n",
                1.5 * dt_kf, e, (K[2] - K[1]).cwiseAbs().maxCoeff());
    assert(e <= kTol);
    double worst = 0.0;
    for (double u : {0.0, 0.25, 0.5, 1.0, 1.234, 1.75, 1.99}) {
        const int k = int(std::floor(u));
        const Eigen::Matrix3Xd want = K[size_t(k)] + (K[size_t(k) + 1] - K[size_t(k)]) * (u - double(k));
        worst = std::max(worst, (at(u * dt_kf) - want).cwiseAbs().maxCoeff());
    }
    for (double u : {2.0, 2.5, 3.7, 50.0}) worst = std::max(worst, (at(u * dt_kf) - K[2]).cwiseAbs().maxCoeff());
    std::printf("(b) the blend at t/dt_kf in {0, 0.25, 0.5, 1, 1.234, 1.75, 1.99} and the last keyframe at {2, 2.5, 3.7, 50}: "
                "|x* - expected| <= %.3e\n",
                worst);
    assert(worst <= kTol);
    double d = 0.0;
    Eigen::Matrix3Xd I, T;
    for (int frame = 0; frame < 30; ++frame) {
        scene.evaluate_targets(frame, I);
        scene.evaluate_targets_at(double(frame + 1) * dt, T);
        d = std::max(d, max_diff(I, T, g));
    }
    std::printf("(b) at the step ends (frame + 1) dt of frames 0..29 (t/dt_kf = 0.1 .. 3): |time - frame| <= %.3e\n", d);
    assert(d <= kTol);

    // the load warnings: 3 keyframes, 10 steps apart, serve ceil(frames/10) + 1 = 3 keyframes' worth for 20 frames (no warning)
    // and not the 4 that 30 frames read (a warning); a frame window on a keyframe motion is not read (a warning)
    json j20 = quad, jw = quad;
    j20["simulation"]["frames"] = 20;
    jw["simulation"]["frames"] = 20;
    jw["bodies"][0]["dirichlet"][0]["motion"]["start_frame"] = 5;
    assert(quad["simulation"]["frames"] == 30);
    const std::string w20 = load_warnings(j20), w30 = load_warnings(quad), ww = load_warnings(jw);
    const bool cov20 = w20.find("steps per keyframe") != std::string::npos;
    const bool cov30 = w30.find("are 3, and 30 frames at 10 steps per keyframe read 4") != std::string::npos;
    const bool win = ww.find("start_frame 5 and end_frame -1 are not read") != std::string::npos;
    const bool win20 = (w20 + w30).find("are not read") != std::string::npos;
    std::printf("(b) load warnings with 3 keyframes at substeps 10: 20 frames %s, 30 frames %s; start_frame 5 on the keyframe motion "
                "%s\n",
                cov20 ? "WARNED" : "none", cov30 ? "warned (4 read)" : "NOT WARNED", win ? "warned" : "NOT WARNED");
    assert(!cov20 && cov30 && win && !win20);
}

// (c)
void test_release(const cs::Scene& scene) {
    const double dt = scene.desc.simulation.dt;
    const std::vector<int> first = region_vertices(scene, 0);
    auto n_held = [&](double t) {
        std::vector<int> h;
        scene.held_mask_at(t, h);
        int n = 0;
        for (int v : first) n += h[size_t(v)];
        return n;
    };
    const double t_rel = 51.0 * dt;
    const int a = n_held(50.0 * dt), b = n_held(50.5 * dt), c = n_held(t_rel);
    const int c1 = n_held(std::nextafter(t_rel, std::numeric_limits<double>::infinity())), c2 = n_held(t_rel * (1.0 + 1e-10));
    const int d = n_held(t_rel * (1.0 + 1e-8)), e = n_held(51.5 * dt), f = n_held(52.0 * dt);
    std::printf("(c) release_frame 51 -> %.17g s: held vertices of the first body (of %zu) at t_end = 50 dt: %d, 50.5 dt: %d, "
                "51 dt: %d, the next double: %d, 51 dt (1 + 1e-10): %d, 51 dt (1 + 1e-8): %d, 51.5 dt: %d, 52 dt: %d\n",
                t_rel, first.size(), a, b, c, c1, c2, d, e, f);
    assert(a == 14 && b == 14 && c == 14 && c1 == 14 && c2 == 14);
    assert(d == 0 && e == 0 && f == 0);
}

// (c) the release on a clock that sums its steps: the quad given in seconds at dt = 0.02 s, the held vertex released at
// 51·dt = 1.02 s (exactly the double release_frame 51 converts to), run by step(): the scene is time-based, so the stepper takes
// the time path at h = dt. Its 51st step ends at 1.0200000000000005 s, past 1.02 s by round-off; without the tolerance the vertex
// would be freed a step early.
void test_release_on_the_clock(const json& quad) {
    json j = quad;
    const double dt = 0.02, t_rel = 51.0 * dt;
    j["simulation"]["dt"] = dt;
    json& held = j["bodies"][0]["dirichlet"][1];
    held.erase("release_frame");
    held["release_time"] = t_rel;
    const cs::Scene s = build(j);
    assert(s.time_based() && s.prescribed[1].release_time == t_rel);
    const int g = s.prescribed[1].global_vertices[0];
    cs::Stepper S(s);
    std::vector<int> mask(static_cast<size_t>(S.n_free()));
    int last_held = 0, first_free = 0;
    double t51 = 0.0;
    for (int k = 1; k <= 52; ++k) {
        S.step();
        CS_CUDA_CHECK(cudaMemcpy(mask.data(), S.device_held(), sizeof(int) * mask.size(), cudaMemcpyDeviceToHost));
        if (mask[size_t(g)]) last_held = k;
        else if (!first_free) first_free = k;
        if (k == 51) t51 = S.time();
    }
    std::printf("(c) on the clock: release_time %.17g s, step 51 ends at %.17g s; the vertex is held through step %d and free from "
                "step %d\n",
                t_rel, t51, last_held, first_free);
    assert(t51 > t_rel);   // the case the tolerance is for
    assert(last_held == 51 && first_free == 52);
}

// (d)
void test_stepper(const cs::Scene& scene) {
    const double dt = scene.desc.simulation.dt;
    const cs::PrescribedRegion& kr = scene.prescribed[0];   // keyframed, prescribed
    const cs::PrescribedRegion& hr = scene.prescribed[1];   // held until release_frame 2 (0.02 s)
    assert(hr.release_frame == 2 && hr.global_vertices.size() == 1);
    const int gh = hr.global_vertices[0];
    assert(gh < scene.n_free);
    for (int v : kr.global_vertices) assert(v >= scene.n_free);
    {
        cs::Stepper S(scene);
        assert(thrown([&] { S.set_step(0.0); }) == 1 && thrown([&] { S.set_step(-dt); }) == 1);
        S.solve();
        assert(S.step_open());
        const int a = thrown([&] { S.set_step(0.5 * dt); }), b = thrown([&] { S.set_time_based(true); });
        S.discard();
        std::printf("(d) while a step is open: set_step %s, set_time_based %s\n", a == 2 ? "throws std::logic_error" : "DID NOT THROW",
                    b == 2 ? "throws std::logic_error" : "DID NOT THROW");
        assert(a == 2 && b == 2);
        // the scene is given in frames: the frame-indexed path, which refuses a step size other than simulation.dt here (the
        // keyframed and held regions are evaluated at frames of dt), before the step opens
        assert(!scene.time_based());
        S.set_step(0.5 * dt);
        std::string msg;
        try {
            S.solve();
        } catch (const std::logic_error& e) {
            msg = e.what();
        }
        const int st = thrown([&] { S.step(); });
        std::printf("(d) frame-indexed with set_step(%g): solve() -> %s; step() %s; step open: %s\n", 0.5 * dt,
                    msg.empty() ? "DID NOT THROW" : msg.c_str(), st == 2 ? "throws std::logic_error" : "DID NOT THROW",
                    S.step_open() ? "YES" : "no");
        assert(msg.find("set_time_based") != std::string::npos && st == 2);
        assert(!S.step_open() && S.frame() == 0 && S.time() == 0.0);
        S.set_step(dt);   // simulation.dt again: allowed
        S.solve();
        S.commit();
        assert(S.time() == double(real(dt)) && S.frame() == 1);
    }
    cs::Stepper T(scene);
    const double h = 1.6 * dt, hh = double(real(h));
    T.set_step(h);
    T.set_time_based(true);
    for (int step = 0; step < 2; ++step) {
        const double t = T.time(), t_end = t + hh;
        T.solve();
        const std::vector<real3> xs = to_host(T.device_x_solved(), T.n_vertices());
        const std::vector<real3> xp = to_host(T.device_x_prev(), T.n_vertices());
        Eigen::Matrix3Xd want, by_frame;
        scene.evaluate_targets_at(t_end, want);
        scene.evaluate_targets(step, by_frame);
        std::vector<int> mask_want, mask_frame;
        const bool held = scene.held_mask_at(t_end, mask_want);
        scene.held_mask(step, mask_frame);
        std::vector<int> cols = kr.global_vertices;
        if (held) cols.push_back(gh);
        double e = 0.0, sep = 0.0;
        for (int c : cols) {
            e = std::max(e, dist_inf(xs[size_t(c)], want.col(c)));
            sep = std::max(sep, (by_frame.col(c) - want.col(c)).cwiseAbs().maxCoeff());
        }
        std::vector<int> mask(static_cast<size_t>(T.n_free()));
        assert(T.device_held() != nullptr);
        CS_CUDA_CHECK(cudaMemcpy(mask.data(), T.device_held(), sizeof(int) * mask.size(), cudaMemcpyDeviceToHost));
        T.commit();
        Eigen::Matrix3Xd V;
        T.velocities(V);
        double ev = 0.0;
        for (int c : kr.global_vertices) {
            const Eigen::Vector3d xn(double(xp[size_t(c)].x), double(xp[size_t(c)].y), double(xp[size_t(c)].z));
            ev = std::max(ev, (V.col(c) - (want.col(c) - xn) / hh).cwiseAbs().maxCoeff());
        }
        std::printf("(d) time-based step %d, h = 1.6 dt, t_end = %.17g: |x_solved - evaluate_targets_at(t + h)| %.3e on %zu "
                    "prescribed/held vertices (the frame-indexed targets are %.3e away); device held mask %s held_mask_at, "
                    "vertex %d %s (frame-indexed: %s); |v - (x* - x^n)/h| %.3e; time() = %.17g\n",
                    step, t_end, e, cols.size(), sep, mask == mask_want ? "==" : "!=", gh, mask_want[size_t(gh)] ? "held" : "free",
                    mask_frame[size_t(gh)] ? "held" : "free", ev, T.time());
        assert(e <= kTol && sep > 1e-3);
        assert(mask == mask_want);
        assert(mask_want[size_t(gh)] == (step == 0 ? 1 : 0) && mask_frame[size_t(gh)] == 1);
        assert(ev <= 1e-9);
        assert(T.time() == t + hh && T.frame() == step + 1);
    }
}

// (d) set_step(h) leaves nothing of the old step size behind: a stepper built at dt and set to h steps bit for bit as one built
// at h. The scene: sphere_drop_plane.json brought into contact as in test_stepper_solve_commit (the lowest vertex 0.5 mm above the
// plane, the velocity (0.5, -0.2, 0) m/s, friction 0.5 on both): the elasticity enters with h^2, mu with h^2, the plane pairs from
// the first step, the friction with eps_v·dt from the second. No prescribed region and no sphere: nothing else reads the step.
void test_set_step_as_built() {
    cs::SceneDesc d = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "sphere_drop_plane.json");
    d.simulation.save_bgeo = false;
    const cs::Scene probe = cs::build_scene(d);
    double y_min = 1e30;
    for (int v = 0; v < probe.n_body_vertices; ++v) y_min = std::min(y_min, probe.x0(1, v));
    d.bodies[0].placement.translation.y() -= y_min - 0.5e-3;
    d.bodies[0].initial_velocity = cs::Vec3(0.5, -0.2, 0.0);
    d.bodies[0].friction = 0.5;
    d.planes[0].friction = 0.5;
    d.contact.friction.enable = true;
    const double h = 0.016;
    cs::SceneDesc dh = d;
    dh.simulation.dt = h;
    assert(d.simulation.dt == 0.01 && probe.prescribed.empty() && probe.spheres.empty());
    const cs::Scene sa = cs::build_scene(d), sh = cs::build_scene(dh);
    assert(!sa.time_based() && !sh.time_based());   // the frame-indexed path, with nothing indexed by frame: set_step is allowed
    cs::Stepper A(sa), B(sh);
    A.set_step(h);
    Eigen::Matrix3Xd XA, XB, VA, VB;
    int max_pairs = 0, max_fr = 0;
    double t = 0.0;
    for (int k = 0; k < 5; ++k) {
        A.step();
        B.step();
        t += double(real(h));
        assert(A.time() == t);
        A.positions(XA);
        B.positions(XB);
        A.velocities(VA);
        B.velocities(VB);
        assert(XA.allFinite());
        assert(XA.cols() == XB.cols() && std::memcmp(XA.data(), XB.data(), sizeof(double) * size_t(XA.size())) == 0);
        assert(std::memcmp(VA.data(), VB.data(), sizeof(double) * size_t(VA.size())) == 0);
        assert(A.last_stats().mu == B.last_stats().mu && A.time() == B.time() && A.frame() == B.frame());
        max_pairs = std::max(max_pairs, A.contact_system()->n_pairs());
        max_fr = std::max(max_fr, A.contact_system()->friction_snapshot_view().n_fr);
    }
    std::printf("(d) built at dt = 0.01 s with set_step(%g) vs built at dt = %g s: 5 steps bitwise equal (positions, velocities, "
                "mu %.6e), |C| up to %d, friction pairs up to %d, time() = %.17g\n",
                h, h, A.last_stats().mu, max_pairs, max_fr, A.time());
    assert(max_pairs > 0 && max_fr > 0);   // the contact and the friction (eps_v·dt) took part
}

// expects parse_scene_desc to throw std::runtime_error with every fragment in its message
void expect_refused(const json& j, std::initializer_list<const char*> fragments, const char* label) {
    std::string msg;
    try {
        (void)cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR);
    } catch (const std::runtime_error& e) {
        msg = e.what();
    }
    std::printf("(e) %s -> %s\n", label, msg.empty() ? "ACCEPTED" : msg.c_str());
    assert(!msg.empty());
    for (const char* f : fragments) assert(msg.find(f) != std::string::npos);
}

// (e)
void test_keys(const json& quad) {
    {
        json j = quad;
        j["bodies"][0]["dirichlet"][1]["release_time"] = 0.15;   // beside its release_frame
        expect_refused(j, {"bodies[0].dirichlet[1]", "release_frame", "release_time"}, "release_frame and release_time");
    }
    {
        json j = quad;
        j["bodies"][0]["dirichlet"][1]["motion"]["start_frame"] = 1;
        j["bodies"][0]["dirichlet"][1]["motion"]["end_time"] = 0.2;
        expect_refused(j, {"bodies[0].dirichlet[1].motion", "start_frame", "end_time"}, "start_frame and end_time");
    }
    // the held vertex given in seconds: released at 0.15 s, its translation over [0.05, 0.12] s
    json j = quad;
    json& d = j["bodies"][0]["dirichlet"][1];
    d.erase("release_frame");
    d["release_time"] = 0.15;
    d["motion"]["start_time"] = 0.05;
    d["motion"]["end_time"] = 0.12;
    const cs::SceneDesc desc = cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR);
    const json r1 = cs::scene_desc_to_json(desc);
    const json r2 = cs::scene_desc_to_json(cs::parse_scene_desc(r1, CS_TEST_OUTPUT_DIR));
    const json& rd = r1["bodies"][0]["dirichlet"][1];
    const json& rk = r1["bodies"][0]["dirichlet"][0];
    assert(r1 == r2);
    assert(rd.contains("release_time") && !rd.contains("release_frame"));
    assert(rd["motion"].contains("start_time") && rd["motion"].contains("end_time"));
    assert(!rd["motion"].contains("start_frame") && !rd["motion"].contains("end_frame"));
    assert(rk.contains("release_frame") && !rk.contains("release_time"));
    assert(rk["motion"].contains("start_frame") && !rk["motion"].contains("start_time"));
    std::printf("(e) time keys: parsed; the resolved config keeps each object's form (release_time and start_time/end_time on the "
                "held entry, release_frame and start_frame/end_frame on the keyframed one) and round-trips\n");

    const cs::Scene s = cs::build_scene(desc);
    const cs::PrescribedRegion& hr = s.prescribed[1];
    assert(hr.motion_in_seconds && hr.release_in_seconds);
    assert(hr.start_time == 0.05 && hr.end_time == 0.12 && hr.release_time == 0.15);
    const int g = hr.global_vertices[0];
    assert(g < s.n_free);   // a region released at a time is a held free region too
    double worst = 0.0;
    for (const auto& [t, tau] : std::initializer_list<std::pair<double, double>>{
             {0.03, 0.0}, {0.05, 0.0}, {0.1, 0.05}, {0.12, 0.07}, {0.5, 0.07}}) {
        Eigen::Matrix3Xd X;
        s.evaluate_targets_at(t, X);
        worst = std::max(worst, std::fabs(X(2, g) - (s.x0(2, g) + 0.5 * tau)));
        worst = std::max(worst, std::max(std::fabs(X(0, g) - s.x0(0, g)), std::fabs(X(1, g) - s.x0(1, g))));
    }
    std::vector<int> m;
    const bool h1 = s.held_mask_at(0.1, m) && m[size_t(g)] == 1;
    const bool h2 = s.held_mask_at(0.15, m) && m[size_t(g)] == 1 && s.held_mask_at(std::nextafter(0.15, 1.0), m);
    const bool h3 = !s.held_mask_at(0.15 * (1.0 + 1e-8), m) && m[size_t(g)] == 0;
    const int frame_targets = thrown([&] {
        Eigen::Matrix3Xd X;
        s.evaluate_targets(0, X);
    });
    const int frame_mask = thrown([&] {
        std::vector<int> mm;
        s.held_mask(0, mm);
    });
    std::printf("(e) the translation at 0.5 m/s over [0.05, 0.12] s at t_end = 0.03, 0.05, 0.1, 0.12, 0.5: |x* - (x0 + v tau)| <= "
                "%.3e; held at 0.1 s, 0.15 s and the next double: %s, free at 0.15 s (1 + 1e-8): %s; the frame-indexed path: "
                "targets %s, mask %s\n",
                worst, h1 && h2 ? "yes" : "NO", h3 ? "yes" : "NO", frame_targets == 2 ? "refused" : "NOT REFUSED",
                frame_mask == 2 ? "refused" : "NOT REFUSED");
    assert(worst <= kTol && h1 && h2 && h3);
    assert(frame_targets == 2 && frame_mask == 2);

    // a region build_scene did not resolve is refused by the time-based path: no keyframe spacing, a release_frame without
    // release_time
    {
        cs::Scene u = s;
        u.prescribed[0].keyframe_dt = std::numeric_limits<double>::quiet_NaN();
        cs::Scene v = s;
        v.prescribed[1].release_in_seconds = false;
        v.prescribed[1].release_frame = 2;
        v.prescribed[1].release_time = -1.0;
        const int a = thrown([&] {
            Eigen::Matrix3Xd X;
            u.evaluate_targets_at(0.1, X);
        });
        const int b = thrown([&] {
            std::vector<int> mm;
            v.held_mask_at(0.1, mm);
        });
        std::printf("(e) unresolved regions on the time-based path: keyframe_dt NaN %s, release_frame without release_time %s\n",
                    a == 2 ? "refused" : "NOT REFUSED", b == 2 ? "refused" : "NOT REFUSED");
        assert(a == 2 && b == 2);
    }

    // the stepper: the scene is time-based, so step() runs it on the time-based path; forced onto the frame-indexed path,
    // step() refuses it (before the step opens)
    assert(s.time_based());
    cs::Stepper S(s);
    S.set_time_based(false);
    const int st = thrown([&] { S.step(); });
    assert(st == 2 && !S.step_open() && S.frame() == 0);
    S.set_time_based(true);
    const double t_end = S.time() + double(real(s.desc.simulation.dt));
    S.step();
    Eigen::Matrix3Xd X, want;
    S.positions(X);
    s.evaluate_targets_at(t_end, want);
    std::vector<int> cols = s.prescribed[0].global_vertices;
    cols.push_back(g);
    const double e = max_diff(X, want, cols);
    std::printf("(e) the stepper: forced onto the frame-indexed path, step() %s; on the scene's time-based path step(): "
                "|x - evaluate_targets_at(%g)| %.3e, time() = %.17g\n",
                st == 2 ? "throws std::logic_error" : "DID NOT THROW", t_end, e, S.time());
    assert(e <= kTol && S.time() == t_end && S.frame() == 1);
}

// (f) the scene decides its mode: the quad written in seconds (the held translation over [0.01, 0.04] s, released at 0.04 s; the
// keyframes' window [0, inf) given in seconds too) and the same quad written in frames (start_frame 1, end_frame 3, release_frame 4),
// 5 x step() each, the first on its time-based path at h = dt, the second on the frame-indexed path
void test_scene_mode(const json& quad) {
    json jf = quad, js = quad;
    json& hf = jf["bodies"][0]["dirichlet"][1];
    hf["motion"]["start_frame"] = 1;
    hf["motion"]["end_frame"] = 3;
    hf["release_frame"] = 4;
    json& hs = js["bodies"][0]["dirichlet"][1];
    hs.erase("release_frame");
    hs["release_time"] = 0.04;
    hs["motion"]["start_time"] = 0.01;
    hs["motion"]["end_time"] = 0.04;
    js["bodies"][0]["dirichlet"][0]["motion"]["start_time"] = 0.0;
    const cs::Scene sf = build(jf), ss = build(js);
    assert(!sf.time_based() && ss.time_based());
    const int gh = sf.prescribed[1].global_vertices[0];
    assert(ss.prescribed[1].global_vertices[0] == gh);
    cs::Stepper F(sf), S(ss);
    Eigen::Matrix3Xd XF, XS;
    std::vector<int> mf(static_cast<size_t>(F.n_free())), ms(mf.size());
    double worst = 0.0, moved = 0.0;
    int masks_equal = 0, held_steps = 0;
    for (int k = 0; k < 5; ++k) {
        F.step();
        S.step();
        F.positions(XF);
        S.positions(XS);
        worst = std::max(worst, (XF - XS).cwiseAbs().maxCoeff());
        moved = std::max(moved, (XF - sf.x0).cwiseAbs().maxCoeff());
        CS_CUDA_CHECK(cudaMemcpy(mf.data(), F.device_held(), sizeof(int) * mf.size(), cudaMemcpyDeviceToHost));
        CS_CUDA_CHECK(cudaMemcpy(ms.data(), S.device_held(), sizeof(int) * ms.size(), cudaMemcpyDeviceToHost));
        masks_equal += mf == ms ? 1 : 0;
        held_steps += mf[size_t(gh)];
    }
    std::printf("(f) the quad in seconds (time-based by default) vs in frames (frame-indexed), 5 x step(): |x_seconds - x_frames| "
                "<= %.3e (the vertices moved up to %.3e m), held masks equal at %d of 5 steps (the vertex held for %d), "
                "time() %.17g vs %.17g\n",
                worst, moved, masks_equal, held_steps, S.time(), F.time());
    assert(worst <= kTol && moved > 1e-3 && masks_equal == 5 && held_steps == 4);
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // the lines before a failing assert reach the log
    cs::set_log_level("error");   // build_scene warns that 3 keyframes are fewer than the quad's 30 frames read
    try {
        const cs::Scene shuffle = cs::build_scene(cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "card_shuffle.json"));
        const json qj = quad_json(write_quad_obj(), write_keyframes());
        const cs::Scene quad = build(qj);
        assert(!shuffle.time_based() && !quad.time_based());
        test_frame_equivalence(shuffle);
        test_keyframes(quad, qj);
        test_release_on_the_clock(qj);   // first of the (c) checks: the case the release tolerance is for
        test_release(shuffle);
        test_stepper(quad);
        test_set_step_as_built();
        test_keys(qj);
        test_scene_mode(qj);
    } catch (const std::exception& e) {
        // a solver error or an unexpected refusal is a failure with its message, not a silent abort
        std::printf("test_scene_time: FAILED: %s\n", e.what());
        return 1;
    }
    std::printf("test_scene_time: OK\n");
    return 0;
}
