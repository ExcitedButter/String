// S3 Task 2 (P3; S3 §3.2; CM §5.1 sweep 0, §6.2): the carried impulse in the inertia target, x̃_i += h I_i / m_i for the free, not
#undef NDEBUG   // the Release preset defines NDEBUG; without this every assert below is compiled out
// held vertices with m_i > 0 (Stepper::set_impulse; nullptr clears). The scene: a unit square of cloth in the plane z = 0, two
// triangles (output/test/stepper_impulse_quad.obj, written here; the first edge of each triangle, which fixes its rest frame, is
// axis-aligned, so the rest shapes are exact, F is exactly the identity at rest and the membrane gradient there exactly 0),
// gravity 0, cloth_stvk with mu_mem 1e-3 N/m, k_bend 0, no contact, h = 0.01 s. The impulses are normal to the sheet: the 1 cm a
// vertex moves stretches the membrane at second order only, and the soft membrane then moves the vertices in the plane at about
// 2e-8 m/s, far below the tolerance.
// (a) set_impulse(I) with I_0 = (0, 0, m_0 · 1 m/s) (m_0 read from device_mass()) and 0 elsewhere, one solve(); commit():
//     vertex 0's velocity (0, 0, 1) within 1e-6 m/s, the others' within 1e-6 m/s of 0; the impulse holds for every solve of the
//     step: on a second stepper, a later solve of the step bitwise equal to the first;
// (b) set_impulse(I); set_impulse(nullptr); solve(); commit(): nothing moves, positions bitwise the initial ones, velocities 0;
// (c) vertex 0 held (a dirichlet region without motion whose release_frame is beyond the run; it stays free and keeps its mass)
//     with I_0 set, and the same impulse m_2 · 1 m/s on the free vertex 2: vertex 0 stays bitwise where it was, vertex 2 moves at
//     (0, 0, 1) within 1e-6 m/s;
// (d) a fifth vertex in no triangle (free, m = 0) with an impulse set gets none (h / m would be infinite there): the step is
//     finite, that vertex stays bitwise where it was, vertex 0 with I_0 moves at (0, 0, 1) within 1e-6 m/s.
// That step() without any set_impulse() call is the old prediction bit for bit is proven by the baseline scenes
// (output/s3/task2/), not here.
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <core/log.h>
#include <core/typedef.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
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
#include <string>
#include <vector>

namespace {

using cs::real;
using cs::real3;
using json = nlohmann::json;

constexpr double kTol = 1e-6;   // m/s

// The unit square, and the same with a fifth vertex that no triangle uses (case d).
std::string write_obj(const char* name, bool isolated_vertex) {
    std::filesystem::create_directories(CS_TEST_OUTPUT_DIR);
    const std::string path = std::string(CS_TEST_OUTPUT_DIR) + name;
    std::ofstream f(path);
    f << "# test_stepper_impulse: a unit square in z = 0; the first edge of each triangle is axis-aligned (exact rest frame)\n"
         "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n";
    if (isolated_vertex) f << "v 2 0 0\n";
    f << "f 1 2 3\nf 3 4 1\n";
    f.close();
    assert(f.good());
    return path;
}

cs::Scene make_scene(const std::string& obj, bool hold_vertex0) {
    json body = {{"name", "quad"}, {"type", "cloth"}, {"file", obj}, {"material", "sheet"}};
    if (hold_vertex0) body["dirichlet"] = json::array({json{{"select", json::array({0})}, {"release_frame", 1000}}});
    const json j = {
        {"simulation", {{"dt", 0.01}, {"gravity", json::array({0.0, 0.0, 0.0})}, {"save_bgeo", false}}},
        {"contact", {{"enable", false}}},
        {"materials",
         {{"sheet",
           {{"model", "cloth_stvk"}, {"mu_mem", 1e-3}, {"nu", 0.3}, {"density", 200.0}, {"thickness", 1e-3}, {"k_bend", 0.0}}}}},
        {"bodies", json::array({body})},
    };
    cs::Scene s = cs::build_scene(cs::parse_scene_desc(j, CS_TEST_OUTPUT_DIR));
    // no prescribed vertex, so the numbering keeps the order of the file: local vertex k is global vertex k
    for (int k = 0; k < s.n_vertices; ++k) assert(s.bodies[0].local_to_global[size_t(k)] == k);
    return s;
}

std::vector<real> masses(const cs::Stepper& S) {
    std::vector<real> m(static_cast<size_t>(S.n_vertices()));
    CS_CUDA_CHECK(cudaMemcpy(m.data(), S.device_mass(), sizeof(real) * m.size(), cudaMemcpyDeviceToHost));
    return m;
}

std::vector<real3> to_host(const real3* d, int n) {
    std::vector<real3> h(static_cast<size_t>(n));
    if (n > 0) CS_CUDA_CHECK(cudaMemcpy(h.data(), d, sizeof(real3) * h.size(), cudaMemcpyDeviceToHost));
    return h;
}

bool same_bits(const std::vector<real3>& a, const std::vector<real3>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), sizeof(real3) * a.size()) == 0);
}
bool same_bits(const Eigen::Matrix3Xd& a, const Eigen::Matrix3Xd& b) {
    return a.cols() == b.cols() && (a.size() == 0 || std::memcmp(a.data(), b.data(), sizeof(double) * size_t(a.size())) == 0);
}
bool same_column_bits(const Eigen::Matrix3Xd& a, const Eigen::Matrix3Xd& b, int i) {
    return std::memcmp(a.col(i).data(), b.col(i).data(), 3 * sizeof(double)) == 0;
}

// |V_i - (0, 0, 1)|_inf
double dev_unit_z(const Eigen::Matrix3Xd& V, int i) {
    return std::max({std::fabs(V(0, i)), std::fabs(V(1, i)), std::fabs(V(2, i) - 1.0)});
}
// max of |V_i|_inf over the columns i not in `skip`
double max_rest(const Eigen::Matrix3Xd& V, std::initializer_list<int> skip) {
    double r = 0.0;
    for (int i = 0; i < int(V.cols()); ++i)
        if (std::find(skip.begin(), skip.end(), i) == skip.end()) r = std::max(r, V.col(i).cwiseAbs().maxCoeff());
    return r;
}

// I_k = (0, 0, m_k · 1 m/s) for k in `at`, 0 elsewhere (n_free entries), on the device
cs::DeviceArray<real3> impulse(const cs::Stepper& S, std::initializer_list<int> at) {
    const std::vector<real> m = masses(S);
    std::vector<real3> h(static_cast<size_t>(S.n_free()), cs::make_real3(real(0), real(0), real(0)));
    for (int k : at) h[size_t(k)] = cs::make_real3(real(0), real(0), m[size_t(k)] * real(1));
    cs::DeviceArray<real3> d;
    d.upload(h);
    return d;
}

// (a)
void test_impulse(const cs::Scene& scene) {
    cs::Stepper S(scene);
    assert(S.n_free() == 4 && S.n_vertices() == 4);
    const std::vector<real> m = masses(S);
    assert(m[0] > real(0));
    const cs::DeviceArray<real3> dI = impulse(S, {0});
    S.set_impulse(dI.data());
    S.solve();
    const std::vector<real3> solved = to_host(S.device_x_solved(), S.n_vertices());
    S.commit();
    Eigen::Matrix3Xd V;
    S.velocities(V);
    assert(V.allFinite());
    const double d0 = dev_unit_z(V, 0), rest = max_rest(V, {0});
    std::printf("(a) m_0 = %.6g kg, I_0 = (0, 0, m_0 * 1 m/s): v_0 = (%.3e, %.3e, %.17g), |v_0 - (0, 0, 1)| %.3e, others up to "
                "%.3e m/s (tolerance %.0e)\n", double(m[0]), V(0, 0), V(1, 0), V(2, 0), d0, rest, kTol);
    assert(d0 <= kTol);
    assert(rest <= kTol);

    // the impulse holds for every solve of the step
    cs::Stepper T(scene);
    T.set_impulse(dI.data());
    T.solve();
    const std::vector<real3> x1 = to_host(T.device_x_solved(), T.n_vertices());
    T.solve();
    const std::vector<real3> x2 = to_host(T.device_x_solved(), T.n_vertices());
    assert(same_bits(x1, solved) && same_bits(x2, x1));
    T.discard();
    std::printf("(a) a later solve of the step with the impulse set: bitwise the first solve\n");
}

// (b)
void test_cleared(const cs::Scene& scene) {
    cs::Stepper S(scene);
    Eigen::Matrix3Xd X0, X1, V;
    S.positions(X0);
    const cs::DeviceArray<real3> dI = impulse(S, {0});
    S.set_impulse(dI.data());
    S.set_impulse(nullptr);
    S.solve();
    S.commit();
    S.positions(X1);
    S.velocities(V);
    assert(same_bits(X0, X1));
    for (int i = 0; i < int(V.cols()); ++i) assert(V(0, i) == 0.0 && V(1, i) == 0.0 && V(2, i) == 0.0);
    std::printf("(b) set_impulse(I); set_impulse(nullptr); one step: positions bitwise the initial ones, velocities 0\n");
}

// (c)
void test_held(const cs::Scene& scene) {
    assert(scene.n_free == 4 && scene.prescribed.size() == 1 && scene.prescribed[0].release_frame == 1000);
    assert(scene.prescribed[0].global_vertices == std::vector<int>{0});
    cs::Stepper S(scene);
    const std::vector<real> m = masses(S);
    assert(m[0] > real(0) && m[2] > real(0));   // the held vertex keeps its mass
    Eigen::Matrix3Xd X0, X1, V;
    S.positions(X0);
    const cs::DeviceArray<real3> dI = impulse(S, {0, 2});
    S.set_impulse(dI.data());
    S.solve();
    {
        std::vector<int> held(static_cast<size_t>(S.n_free()));
        assert(S.device_held() != nullptr);
        CS_CUDA_CHECK(cudaMemcpy(held.data(), S.device_held(), sizeof(int) * held.size(), cudaMemcpyDeviceToHost));
        assert((held == std::vector<int>{1, 0, 0, 0}));
    }
    S.commit();
    S.positions(X1);
    S.velocities(V);
    assert(X1.allFinite() && V.allFinite());
    const double d2 = dev_unit_z(V, 2), rest = max_rest(V, {0, 2});
    std::printf("(c) vertex 0 held with I_0 = (0, 0, m_0 * 1 m/s): %s, v_0 = (%g, %g, %g); vertex 2 free with I_2: "
                "|v_2 - (0, 0, 1)| %.3e; vertices 1 and 3 up to %.3e m/s\n",
                same_column_bits(X0, X1, 0) ? "position bitwise unchanged" : "MOVED", V(0, 0), V(1, 0), V(2, 0), d2, rest);
    assert(same_column_bits(X0, X1, 0));
    assert(V(0, 0) == 0.0 && V(1, 0) == 0.0 && V(2, 0) == 0.0);
    assert(d2 <= kTol);
    assert(rest <= kTol);
}

// (d)
void test_massless(const cs::Scene& scene) {
    cs::Stepper S(scene);
    assert(S.n_free() == 5 && S.n_vertices() == 5);
    const std::vector<real> m = masses(S);
    assert(m[4] == real(0) && m[0] > real(0));
    Eigen::Matrix3Xd X0, X1, V;
    S.positions(X0);
    std::vector<real3> h(5, cs::make_real3(real(0), real(0), real(0)));
    h[0] = cs::make_real3(real(0), real(0), m[0]);
    h[4] = cs::make_real3(real(0), real(0), real(1));   // any non-zero impulse on the vertex without mass
    cs::DeviceArray<real3> dI;
    dI.upload(h);
    S.set_impulse(dI.data());
    S.solve();
    S.commit();
    S.positions(X1);
    S.velocities(V);
    assert(X1.allFinite() && V.allFinite());
    const double d0 = dev_unit_z(V, 0);
    std::printf("(d) a vertex in no triangle (m = 0) with an impulse: %s, v_4 = (%g, %g, %g); |v_0 - (0, 0, 1)| %.3e\n",
                same_column_bits(X0, X1, 4) ? "position bitwise unchanged" : "MOVED", V(0, 4), V(1, 4), V(2, 4), d0);
    assert(same_column_bits(X0, X1, 4));
    assert(V(0, 4) == 0.0 && V(1, 4) == 0.0 && V(2, 4) == 0.0);
    assert(d0 <= kTol);
}

}  // namespace

int main() {
    cs::set_log_level("warn");
    try {
        const std::string quad = write_obj("stepper_impulse_quad.obj", /*isolated_vertex=*/false);
        const std::string quad5 = write_obj("stepper_impulse_quad_isolated.obj", /*isolated_vertex=*/true);
        const cs::Scene scene = make_scene(quad, /*hold_vertex0=*/false);
        test_impulse(scene);
        test_cleared(scene);
        test_held(make_scene(quad, /*hold_vertex0=*/true));
        test_massless(make_scene(quad5, /*hold_vertex0=*/false));
    } catch (const std::exception& e) {
        // a solver error (a CUDA error, a PCG without an iterate) is a failure with its message, not a silent abort
        std::printf("test_stepper_impulse: FAILED: %s\n", e.what());
        return 1;
    }
    std::printf("test_stepper_impulse: OK\n");
    return 0;
}
