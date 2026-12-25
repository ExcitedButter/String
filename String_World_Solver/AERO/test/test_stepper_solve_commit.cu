// S3 Task 1 (P2, P5; S3 §3.3, §3.5): Stepper::solve / commit / discard with the friction snapshot, mu and d_hat frozen per step,
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// and the device accessors. Two scenes: app/config/cloth_hang.json as it is (a sheet hanging from two prescribed corners, no
// contact pair in these steps), and app/config/sphere_drop_plane.json brought into contact: the sphere placed 0.5 mm above the
// plane with the velocity (0.5, -0.2, 0) m/s and friction on (0.5 for the sphere and for the plane), so that the first step's
// solve adds plane pairs and the later steps start with pairs and a non-empty friction snapshot.
// (a) 20 x step() on one stepper and 20 x solve(); commit(); on a second built from the same scene: positions() and velocities()
//     bitwise equal after every step, frame() and time() equal; S7 S1's step-end readback (Task 12's review M-1): last_stats()'s
//     energy NaN and time_ms 0 after a solve(), the energy finite after the commit() and bitwise step()'s, step_time_ms() and
//     time_ms > 0;
// (b) solve(); discard(); solve(); from the same state (a step that starts with pairs): with resolve_warm false the second solve's
//     anchor (device_x_solved() copied to host) bitwise equal to the first's, with resolve_warm true within 1e-10 relative (the
//     summary says whether bitwise); within one step, a later solve with resolve_warm false bitwise equal to the first solve (the
//     saved set, d_hat, the stall count and mu restored, the snapshot kept); a later solve with resolve_warm true and one with
//     resolve_from_iterate run and stay finite (their difference to the first solve is printed);
// (c) after discard(): positions() equal to x^n bitwise, velocities(), frame() and time() unchanged, step_open() false, the
//     contact set's counts (n_pairs, by type) and its vertices those before the solve: at the first step, whose solve adds the
//     plane pairs, and at a step that starts with pairs;
// (d) the friction snapshot (friction_snapshot_view(): n_fr, idx, weight, basis, force) byte-identical between the first solve of
//     a step, the later solves (cold, warm, from the iterate) and the first solve after a discard; different at the next step;
// (e) commit() before any solve() throws std::logic_error, discard() with no open step throws std::logic_error; step() while a
//     step is open and a second commit() throw it too;
// (f) the accessors: n_free(), n_vertices(); device_mass() the scene's masses with 0 for prescribed vertices; device_x_prev() x^n;
//     device_x_solved() the solved anchor after a solve, x^n between steps; device_v() v^n = (x^{n+1} - x^n)/h after the commit;
//     time() the sum of the steps; device_held() null without held regions, the scene's mask of the step with one (cloth_hang's
//     corners held until frame 3); Scene::cloth_triangles() the cloth faces in body order (empty for the tet sphere);
//     active_pair_vertices() sorted, each vertex once, one per plane pair;
// (g) S7 S7's targets key (Task 12's review M-1): the targets re-evaluated after set_step, kept for the same (t, h), cleared by
//     the commit (the function's comment).
#include <contact/contact_system.cuh>
#include <core/cuda_check.h>
#include <core/log.h>
#include <core/typedef.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Core>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using cs::real;
using cs::real3;

std::vector<real3> to_host(const real3* d, int n) {
    std::vector<real3> h(static_cast<size_t>(n));
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(real3) * h.size(), cudaMemcpyDeviceToHost));
    return h;
}

template <class T>
void append_bytes(std::vector<unsigned char>& out, const T* d, size_t n) {
    const size_t at = out.size();
    out.resize(at + sizeof(T) * n);
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(out.data() + at, d, sizeof(T) * n, cudaMemcpyDeviceToHost));
}

bool same_bits(const std::vector<real3>& a, const std::vector<real3>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), sizeof(real3) * a.size()) == 0);
}
bool same_double(double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; }
bool same_bits(const Eigen::Matrix3Xd& a, const Eigen::Matrix3Xd& b) {
    return a.cols() == b.cols() && (a.size() == 0 || std::memcmp(a.data(), b.data(), sizeof(double) * size_t(a.size())) == 0);
}
// a device-array copy against a positions()/velocities() matrix (real is double here: the conversion is exact)
bool same_bits(const std::vector<real3>& a, const Eigen::Matrix3Xd& b) {
    if (Eigen::Index(a.size()) != b.cols()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        const double v[3] = {double(a[i].x), double(a[i].y), double(a[i].z)};
        if (std::memcmp(v, b.col(Eigen::Index(i)).data(), sizeof(v)) != 0) return false;
    }
    return true;
}

// max_i |a_i - b_i|_inf / max_i |a_i|_inf
double rel_diff(const std::vector<real3>& a, const std::vector<real3>& b) {
    assert(a.size() == b.size());
    double num = 0.0, den = 0.0;
    for (size_t i = 0; i < a.size(); ++i) {
        num = std::max({num, std::fabs(double(a[i].x - b[i].x)), std::fabs(double(a[i].y - b[i].y)),
                        std::fabs(double(a[i].z - b[i].z))});
        den = std::max({den, std::fabs(double(a[i].x)), std::fabs(double(a[i].y)), std::fabs(double(a[i].z))});
    }
    return num / std::max(den, 1e-300);
}

bool all_finite(const std::vector<real3>& a) {
    for (const real3& p : a)
        if (!std::isfinite(double(p.x)) || !std::isfinite(double(p.y)) || !std::isfinite(double(p.z))) return false;
    return true;
}

bool throws_logic_error(const std::function<void()>& f) {
    try {
        f();
    } catch (const std::logic_error&) {
        return true;
    }
    return false;
}

// The friction snapshot as bytes: idx, weight, basis, force of its n_fr pairs.
struct Friction {
    int n = 0;
    std::vector<unsigned char> bytes;
    bool operator==(const Friction& o) const { return n == o.n && bytes == o.bytes; }
};
Friction friction_of(const cs::ContactSystem& c) {
    const cs::ContactSystem::FrictionSnapshotView v = c.friction_snapshot_view();
    Friction f;
    f.n = v.n_fr;
    const size_t n = size_t(std::max(v.n_fr, 0));
    append_bytes(f.bytes, v.idx, n);
    append_bytes(f.bytes, v.weight, n);
    append_bytes(f.bytes, v.basis, 2 * n);
    append_bytes(f.bytes, v.force, n);
    return f;
}

// The contact set as the class shows it: its counts and the vertices of its pairs.
struct SetState {
    int n_pairs = 0, n_pt = 0, n_ee = 0, n_ph = 0;
    std::vector<int> vertices;
    bool operator==(const SetState& o) const {
        return n_pairs == o.n_pairs && n_pt == o.n_pt && n_ee == o.n_ee && n_ph == o.n_ph && vertices == o.vertices;
    }
};
SetState set_of(const cs::ContactSystem& c) {
    SetState s;
    s.n_pairs = c.n_pairs();
    c.pair_counts(s.n_pt, s.n_ee, s.n_ph);
    c.active_pair_vertices(s.vertices);
    return s;
}

cs::SceneDesc cloth_hang() {
    cs::SceneDesc d = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "cloth_hang.json");
    d.simulation.save_bgeo = false;
    return d;
}

// sphere_drop_plane.json brought into contact with friction (header)
cs::SceneDesc sphere_on_plane() {
    cs::SceneDesc d = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "sphere_drop_plane.json");
    d.simulation.save_bgeo = false;
    const cs::Scene probe = cs::build_scene(d);
    double y_min = 1e30;
    for (int v = 0; v < probe.n_body_vertices; ++v) y_min = std::min(y_min, probe.x0(1, v));
    d.bodies[0].placement.translation.y() -= y_min - 0.5e-3;   // the lowest vertex 0.5 mm above the plane y = 0
    d.bodies[0].initial_velocity = cs::Vec3(0.5, -0.2, 0.0);
    d.bodies[0].friction = 0.5;
    d.planes[0].friction = 0.5;
    d.contact.friction.enable = true;
    return d;
}

// (a)
void test_step_equals_solve_commit(const char* name, const cs::SceneDesc& desc, bool expect_contact) {
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper A(scene), B(scene);
    Eigen::Matrix3Xd XA, XB, VA, VB;
    int max_pairs = 0, max_fr = 0;
    double t = 0.0;
    for (int k = 0; k < 20; ++k) {
        A.step();
        B.solve();
        assert(B.step_open());
        // S7 S1 (Task 12's review M-1): energy and time_ms are the step-end readback's, filled by the commit
        assert(std::isnan(B.last_stats().energy) && B.last_stats().time_ms == 0.0);
        B.commit();
        assert(!A.step_open() && !B.step_open());
        assert(std::isfinite(B.last_stats().energy) && same_double(A.last_stats().energy, B.last_stats().energy));
        assert(A.step_time_ms() > 0.0 && B.step_time_ms() > 0.0 && B.last_stats().time_ms > 0.0);
        A.positions(XA);
        B.positions(XB);
        A.velocities(VA);
        B.velocities(VB);
        assert(XA.allFinite());
        assert(same_bits(XA, XB));
        assert(same_bits(VA, VB));
        t += double(real(desc.simulation.dt));
        assert(A.frame() == k + 1 && B.frame() == k + 1);
        assert(A.time() == t && B.time() == t);
        if (A.contact_system()) {
            max_pairs = std::max(max_pairs, A.contact_system()->n_pairs());
            max_fr = std::max(max_fr, A.contact_system()->friction_snapshot_view().n_fr);
        }
    }
    if (expect_contact) assert(max_pairs > 0 && max_fr > 0);
    std::printf("(a) %s: 20 x step() and 20 x solve(); commit(): positions and velocities bitwise equal after every step "
                "(|C| up to %d, n_fr up to %d), t = %.17g; the energy NaN after each solve(), finite after its commit() and "
                "bitwise step()'s (%.17g at the last), step_time_ms() > 0 (%.3f ms)\n", name, max_pairs, max_fr, t,
                B.last_stats().energy, B.step_time_ms());
}

// (b), (c), (d) on the sphere on the plane
void test_resolve_discard(const cs::SceneDesc& desc) {
    const cs::Scene scene = cs::build_scene(desc);
    {
        double y_min = 1e30;
        for (int v = 0; v < scene.n_body_vertices; ++v) y_min = std::min(y_min, scene.x0(1, v));
        assert(std::fabs(y_min - 0.5e-3) < 1e-12);
    }
    cs::Stepper S(scene);
    cs::ContactSystem* C = S.contact_system();
    assert(C != nullptr);
    const int n = S.n_vertices();
    Eigen::Matrix3Xd X0, V0, X1, V1;

    // (c) at the first step: its solve adds the plane pairs, the discard takes them back
    S.positions(X0);
    S.velocities(V0);
    const SetState start0 = set_of(*C);
    S.solve();
    const SetState solved0 = set_of(*C);
    assert(start0.n_pairs == 0 && solved0.n_pairs > 0);   // the solve changed the set
    S.discard();
    S.positions(X1);
    S.velocities(V1);
    assert(same_bits(X0, X1) && same_bits(V0, V1));
    assert(set_of(*C) == start0);
    assert(!S.step_open() && S.frame() == 0 && S.time() == 0.0);
    assert(same_bits(to_host(S.device_x_solved(), n), X0));
    std::printf("(c) first step: |C| %d before the solve, %d after it, %d after the discard; positions x^n bitwise\n",
                start0.n_pairs, solved0.n_pairs, C->n_pairs());

    // three steps: from here on the steps start with pairs and a friction snapshot
    for (int k = 0; k < 3; ++k) S.step();
    const int frame = S.frame();
    const double time = S.time();
    S.positions(X0);
    S.velocities(V0);
    const SetState start = set_of(*C);
    assert(start.n_pairs > 0);
    {   // active_pair_vertices: sorted, each vertex once, one per plane pair (PH only: the sphere has no self contact)
        const std::vector<int>& v = start.vertices;
        for (size_t i = 1; i < v.size(); ++i) assert(v[i - 1] < v[i]);
        assert(int(v.size()) == start.n_pairs && start.n_ph == start.n_pairs);
        assert(v.front() >= 0 && v.back() < S.n_free());
    }

    // (b) cold: solve(); discard(); solve();
    S.set_resolve_warm(false);
    S.solve();
    const std::vector<real3> x1 = to_host(S.device_x_solved(), n);
    assert(all_finite(x1));
    const Friction f1 = friction_of(*C);
    assert(f1.n > 0);   // the step starts with a friction snapshot
    const SetState solved = set_of(*C);
    S.discard();
    // (c) at a step that starts with pairs
    S.positions(X1);
    S.velocities(V1);
    assert(same_bits(X0, X1) && same_bits(V0, V1));
    assert(set_of(*C) == start);
    assert(!S.step_open() && S.frame() == frame && S.time() == time);
    std::printf("(c) step %d: |C| %d (PH %d) before the solve, %d after it, %d after the discard; positions x^n bitwise, "
                "velocities, frame and time unchanged\n", frame, start.n_pairs, start.n_ph, solved.n_pairs, C->n_pairs());
    S.solve();
    const std::vector<real3> x2 = to_host(S.device_x_solved(), n);
    assert(same_bits(x1, x2));
    assert(friction_of(*C) == f1);   // (d) retaken after the discard: the same snapshot
    // a later solve of the same step from the saved set (resolve_warm false)
    S.solve();
    const std::vector<real3> x2b = to_host(S.device_x_solved(), n);
    assert(same_bits(x1, x2b));
    assert(friction_of(*C) == f1);   // (d) kept
    S.discard();
    std::printf("(b) resolve_warm false: solve(); discard(); solve(); anchors bitwise equal; a later solve of the step "
                "bitwise equal to the first\n");

    // (b) warm: solve(); discard(); solve();
    S.set_resolve_warm(true);
    S.solve();
    const std::vector<real3> x3 = to_host(S.device_x_solved(), n);
    S.discard();
    S.solve();
    const std::vector<real3> x4 = to_host(S.device_x_solved(), n);
    const double r34 = rel_diff(x3, x4);
    assert(r34 <= 1e-10);
    assert(friction_of(*C) == f1);   // (d)
    // a later solve of the same step from the set the previous solve left (resolve_warm true)
    S.solve();
    const std::vector<real3> x5 = to_host(S.device_x_solved(), n);
    assert(all_finite(x5));
    assert(friction_of(*C) == f1);   // (d) kept
    const double r35 = rel_diff(x3, x5);
    // and one that starts x̂ at the previous solve's anchor
    S.set_resolve_from_iterate(true);
    S.solve();
    const std::vector<real3> x6 = to_host(S.device_x_solved(), n);
    S.set_resolve_from_iterate(false);
    assert(all_finite(x6));
    assert(friction_of(*C) == f1);   // (d) kept
    const double r36 = rel_diff(x3, x6);
    std::printf("(b) resolve_warm true: solve(); discard(); solve(); anchors %s (relative difference %.3e <= 1e-10); "
                "the first solve %s the cold one's\n", same_bits(x3, x4) ? "bitwise equal" : "not bitwise equal", r34,
                same_bits(x1, x3) ? "bitwise equal to" : "differs from");
    std::printf("    later solves of the step against its first solve: warm %.3e, from the iterate %.3e (relative, informative)\n",
                r35, r36);

    // (d) the next step takes its own snapshot
    S.commit();
    S.solve();
    const Friction f_next = friction_of(*C);
    assert(f_next.n > 0);
    assert(!(f_next == f1));
    S.commit();
    std::printf("(d) friction snapshot (n_fr %d, %zu bytes) byte-identical over the step's first solves after the discards "
                "and its later solves (cold, warm, from the iterate); the next step's (n_fr %d) differs\n", f1.n,
                f1.bytes.size(), f_next.n);

    // no cloth in this scene
    assert(scene.cloth_triangles().empty());
}

// (e)
void test_misuse() {
    const cs::Scene scene = cs::build_scene(cloth_hang());
    cs::Stepper S(scene);
    assert(throws_logic_error([&] { S.commit(); }));    // before any solve
    assert(throws_logic_error([&] { S.discard(); }));   // no open step
    S.solve();
    assert(throws_logic_error([&] { S.step(); }));      // a step is open
    S.commit();
    assert(throws_logic_error([&] { S.commit(); }));    // the solve is committed
    assert(throws_logic_error([&] { S.discard(); }));   // no open step
    assert(S.frame() == 1 && !S.step_open());
    std::printf("(e) commit() before a solve, discard() without an open step, step() in an open step and a second commit() "
                "throw std::logic_error\n");
}

// (f) the accessors on the cloth
void test_accessors() {
    const cs::SceneDesc desc = cloth_hang();
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper S(scene);
    const int n = S.n_vertices();
    assert(S.n_free() == scene.n_free && n == scene.n_vertices && scene.n_free < n);
    {
        std::vector<real> m(static_cast<size_t>(n));
        CS_CUDA_CHECK(cudaMemcpy(m.data(), S.device_mass(), sizeof(real) * m.size(), cudaMemcpyDeviceToHost));
        for (int i = 0; i < n; ++i)
            assert(m[size_t(i)] == (scene.is_prescribed[size_t(i)] ? real(0) : real(scene.mass[size_t(i)])));
    }
    assert(S.device_held() == nullptr);
    Eigen::Matrix3Xd X0, X1, V;
    S.positions(X0);
    assert(same_bits(to_host(S.device_x_prev(), n), X0));
    assert(S.device_x_solved() == S.device_x_prev());   // no open step: x^n
    S.solve();
    assert(S.device_held() == nullptr);
    S.positions(X1);
    assert(same_bits(to_host(S.device_x_solved(), n), X1));   // the solved anchor
    assert(same_bits(to_host(S.device_x_prev(), n), X0));     // x^n unchanged by a solve
    assert(!same_bits(X0, X1));
    S.commit();
    assert(same_bits(to_host(S.device_x_prev(), n), X1));
    assert(same_bits(to_host(S.device_x_solved(), n), X1));
    {   // v^n = (x^{n+1} - x^n)/h, as k_finish computes it
        const std::vector<real3> v = to_host(S.device_v(), n);
        const real inv_h = real(1) / real(desc.simulation.dt);
        for (int i = 0; i < n; ++i) {
            const real dx = (real(X1(0, i)) - real(X0(0, i))) * inv_h, dy = (real(X1(1, i)) - real(X0(1, i))) * inv_h,
                       dz = (real(X1(2, i)) - real(X0(2, i))) * inv_h;
            assert(v[size_t(i)].x == dx && v[size_t(i)].y == dy && v[size_t(i)].z == dz);
        }
        S.velocities(V);
        assert(same_bits(v, V));
    }
    assert(S.time() == double(real(desc.simulation.dt)));
    // cloth_triangles: one cloth body and no collider, so all of surf_tris in order
    const std::vector<int3> tris = scene.cloth_triangles();
    assert(!tris.empty() && tris.size() == scene.surf_tris.size());
    for (size_t f = 0; f < tris.size(); ++f)
        assert(tris[f].x == scene.surf_tris[f][0] && tris[f].y == scene.surf_tris[f][1] && tris[f].z == scene.surf_tris[f][2]);

    // device_held with a held region: the corners held until frame 3
    cs::SceneDesc held_desc = desc;
    for (cs::DirichletDesc& d : held_desc.bodies[0].dirichlet) d.release_frame = 3;
    const cs::Scene held_scene = cs::build_scene(held_desc);
    cs::Stepper H(held_scene);
    assert(H.device_held() == nullptr);   // nothing uploaded before the first solve
    std::vector<int> want, got(static_cast<size_t>(held_scene.n_free));
    int n_held = 0;
    for (int k = 0; k < 4; ++k) {
        H.solve();
        assert(H.device_held() != nullptr);
        CS_CUDA_CHECK(cudaMemcpy(got.data(), H.device_held(), sizeof(int) * got.size(), cudaMemcpyDeviceToHost));
        const bool any = held_scene.held_mask(k, want);
        assert(got == want && any == (k < 3));
        if (k == 0)
            for (int h : want) n_held += h;
        H.commit();
    }
    assert(n_held > 0);
    std::printf("(f) accessors: n_free %d, n_vertices %d; masses (0 for the %d prescribed); x_prev, x_solved, v, time; "
                "%zu cloth triangles; held mask of %d vertices for frames 0-2, none at 3\n", S.n_free(), n,
                n - scene.n_free, tris.size(), n_held);
}

// (g) S7 S7 (Task 12's review M-1): the targets' key. cloth_hang with its two corner regions translating at 0.5 m/s along y, on
// the time-based path: prepare_targets() evaluates the targets at t + h; set_step(h/2) clears the key, so the next call evaluates
// them at t + h/2 (a stale key would keep those of t + h); a solve() after a prepare_targets() of the same (t, h) uses them; the
// commit clears the key (the next call is at the next t + h).
void test_targets_key() {
    cs::SceneDesc desc = cloth_hang();
    for (cs::DirichletDesc& r : desc.bodies[0].dirichlet) {
        r.motion.type = cs::MotionDesc::Type::Translation;
        r.motion.velocity = cs::Vec3(0.0, 0.5, 0.0);
    }
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper S(scene);
    S.set_time_based(true);
    const int n = S.n_vertices();
    const double h = desc.simulation.dt;
    const auto expected = [&](double t_end) {   // the targets the stepper uploads: x0 with the driven columns at t_end
        Eigen::Matrix3Xd T = scene.x0;
        scene.evaluate_targets_at(t_end, T);
        std::vector<real3> r(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) r[size_t(i)] = cs::make_real3(real(T(0, i)), real(T(1, i)), real(T(2, i)));
        return r;
    };
    const auto targets = [&] { return to_host(S.device_targets(), n); };
    S.prepare_targets();
    const std::vector<real3> at_h = targets();
    assert(same_bits(at_h, expected(h)));
    S.prepare_targets();   // the same (t, h): the key holds, the same targets
    assert(same_bits(targets(), at_h));
    S.set_step(0.5 * h);
    S.prepare_targets();
    const std::vector<real3> at_half = targets();
    assert(same_bits(at_half, expected(0.5 * h)) && !same_bits(at_half, at_h));
    S.set_step(h);
    S.prepare_targets();   // the driver's order: its call, then the solve's, which finds the key
    S.solve();
    assert(same_bits(targets(), at_h));
    S.commit();
    S.prepare_targets();
    const std::vector<real3> next = targets();
    assert(same_bits(next, expected(S.time() + h)) && !same_bits(next, at_h));
    std::printf("(g) the targets' key: at t + h, again at t + h/2 after set_step(h/2) (not the stale ones), at t + h after "
                "set_step(h) and through the solve, at the next t + h after the commit\n");
}

}  // namespace

int main() {
    cs::set_log_level("warn");
    const cs::SceneDesc cloth = cloth_hang();
    const cs::SceneDesc sphere = sphere_on_plane();
    test_step_equals_solve_commit("cloth_hang", cloth, /*expect_contact=*/false);
    test_step_equals_solve_commit("sphere_drop_plane in contact", sphere, /*expect_contact=*/true);
    test_resolve_discard(sphere);
    test_misuse();
    test_accessors();
    test_targets_key();
    std::printf("test_stepper_solve_commit: OK\n");
    return 0;
}
