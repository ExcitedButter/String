// S7 D6 (the plan's Task 17): the sheet record on the device against coupled_run's host record (sheet_record, a sequential sum) on the
// same states: the V4 sheet's shell (v4_sigma_55_k8.json's bodies, the air removed), its first 20 steps; every step the centre and
// velocity within 1e-12 of the mass-weighted mean of |x_c| and |v_c| (a device sum of another order), speed_max and finite exact; a
// state with a NaN velocity gives finite 0. Task 17's fix round (its review's M-4, the reviewer's scratch test trimmed): synthetic arrays
// at n_free 0, 1, 255, 256, 257, 513, 8,401 and 20,011 with 37 vertices of NaN and inf past n_free (which must not enter): the record
// against sheet_record within 1e-12 of the centre's (velocity's) largest component, speed_max and finite exact, a second launch bit for
// bit; the empty record (m_sum 0, finite 1, zeros); NaN and -inf in x and in v at the first, middle and last free vertex (finite 0, the
// speed_max of the finite speeds exact); a speed that overflows with finite components (left out of speed_max by both, finite 1).
#undef NDEBUG
#include <core/cuda_check.h>
#include <core/device_buffer.cuh>
#include <couple/coupled_run.h>
#include <couple/sheet_record_device.cuh>
#include <scene/scene.h>
#include <scene/scene_desc.h>
#include <solver/stepper.h>
#include <Eigen/Core>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

struct Arrays {   // a synthetic state: n_free free vertices and a tail past them
    std::vector<cs::real3> x, v;
    std::vector<cs::real> m;
    int n_free = 0;
};

Arrays make(int n_free, int tail, unsigned seed) {   // the free vertices finite, the tail NaN and inf (it must not enter the record)
    const double NaN = std::numeric_limits<double>::quiet_NaN(), Inf = std::numeric_limits<double>::infinity();
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    Arrays a;
    a.n_free = n_free;
    const int n = n_free + tail;
    a.x.resize(size_t(n)), a.v.resize(size_t(n)), a.m.resize(size_t(n));
    for (int i = 0; i < n; ++i) {
        a.x[size_t(i)] = i < n_free ? make_double3(3.0 * u(rng) + 100.0, u(rng), 1e-3 * u(rng)) : make_double3(NaN, Inf, 1e300);
        a.v[size_t(i)] = i < n_free ? make_double3(u(rng), u(rng), 20.0 * u(rng)) : make_double3(Inf, NaN, 1e300);
        a.m[size_t(i)] = i < n_free ? 1e-3 * (1.0 + 0.5 * u(rng)) : 0.0;
    }
    return a;
}

couple::SheetRecord host_record(const Arrays& a) {
    std::vector<double> x(3 * a.x.size()), v(3 * a.v.size()), m(a.m.begin(), a.m.end());
    for (size_t i = 0; i < a.x.size(); ++i) {
        x[3 * i] = a.x[i].x, x[3 * i + 1] = a.x[i].y, x[3 * i + 2] = a.x[i].z;
        v[3 * i] = a.v[i].x, v[3 * i + 1] = a.v[i].y, v[3 * i + 2] = a.v[i].z;
    }
    return couple::sheet_record(x.data(), v.data(), m.data(), a.n_free);
}

// the device record of a, launched twice (bit for bit), against the host's; the largest relative difference
double compare(const Arrays& a, bool finite, couple::SheetRecordDevice* raw = nullptr) {
    cs::DeviceArray<cs::real3> dx(a.x), dv(a.v);
    cs::DeviceArray<cs::real> dm(a.m);
    cs::DeviceArray<couple::SheetRecordDevice> rec(1);
    couple::SheetRecordDevice d[2] = {};
    for (couple::SheetRecordDevice& out : d) {
        couple::sheet_record_device(dx.data(), dv.data(), dm.data(), a.n_free, rec.data());
        CS_CUDA_CHECK(cudaMemcpy(&out, rec.data(), sizeof(out), cudaMemcpyDeviceToHost));
    }
    assert(std::memcmp(&d[0], &d[1], sizeof(d[0])) == 0);
    if (raw) *raw = d[0];
    const couple::SheetRecord h = host_record(a), r = couple::to_sheet_record(d[0]);
    assert(h.finite == finite && r.finite == h.finite && r.speed_max == h.speed_max);
    double worst = 0.0;
    if (finite) {
        double sx = 1e-300, sv = 1e-300;
        for (int c = 0; c < 3; ++c) sx = std::max(sx, std::fabs(h.x[c])), sv = std::max(sv, std::fabs(h.v[c]));
        for (int c = 0; c < 3; ++c) {
            assert(std::fabs(r.x[c] - h.x[c]) <= 1e-12 * sx && std::fabs(r.v[c] - h.v[c]) <= 1e-12 * sv);
            worst = std::max({worst, std::fabs(r.x[c] - h.x[c]) / sx, std::fabs(r.v[c] - h.v[c]) / sv});
        }
    }
    return worst;
}

double edge_cases() {
    const double NaN = std::numeric_limits<double>::quiet_NaN(), Inf = std::numeric_limits<double>::infinity();
    double worst = 0.0;
    for (const int n : {0, 1, 255, 256, 257, 513, 8401, 20011}) {
        const unsigned seed = unsigned(n) + 5u;
        couple::SheetRecordDevice raw{};
        worst = std::max(worst, compare(make(n, 37, seed), true, &raw));
        if (n == 0) {   // the empty record
            assert(raw.m_sum == 0.0 && raw.finite == 1 && raw.speed_max == 0.0);
            const couple::SheetRecord r = couple::to_sheet_record(raw);
            assert(r.x[0] == 0.0 && r.v[2] == 0.0 && r.finite);
            continue;
        }
        for (const int i : {0, n / 2, n - 1})   // a non-finite component at the first, middle and last free vertex
            for (int kind = 0; kind < 4; ++kind) {
                Arrays b = make(n, 37, seed);
                const double bad = (kind % 2) ? NaN : -Inf;
                if (kind < 2) b.x[size_t(i)].y = bad;
                else b.v[size_t(i)].z = bad;
                (void)compare(b, false);
            }
        Arrays b = make(n, 37, seed);   // a speed that overflows with finite components: left out of speed_max, finite 1
        b.v[size_t(n - 1)] = make_double3(1e200, 1e200, 1e200);
        assert(host_record(b).finite && host_record(b).speed_max < 1e10);
        worst = std::max(worst, compare(b, true));
    }
    return worst;
}

}  // namespace

int main() {
    cs::SceneDesc desc = cs::load_scene_desc(std::string(CS_TEST_CONFIG_DIR) + "aero/v4_sigma_55_k8.json");
    desc.air.reset();
    const cs::Scene scene = cs::build_scene(desc);
    cs::Stepper stepper(scene);
    cs::DeviceArray<couple::SheetRecordDevice> d_rec(1);
    Eigen::Matrix3Xd X, V;
    double worst = 0;
    for (int k = 0; k < 20; ++k) {
        stepper.step();
        stepper.positions(X);
        stepper.velocities(V);
        const couple::SheetRecord host = couple::sheet_record(X.data(), V.data(), scene.mass.data(), stepper.n_free());
        couple::sheet_record_device(stepper.device_x_prev(), stepper.device_v(), stepper.device_mass(), stepper.n_free(), d_rec.data());
        couple::SheetRecordDevice h{};
        CS_CUDA_CHECK(cudaMemcpy(&h, d_rec.data(), sizeof(h), cudaMemcpyDeviceToHost));
        const couple::SheetRecord dev = couple::to_sheet_record(h);
        double ax[3] = {0, 0, 0}, av[3] = {0, 0, 0}, m_sum = 0;   // the scales: the mass-weighted means of |x_c| and |v_c|
        for (int i = 0; i < stepper.n_free(); ++i) {
            m_sum += scene.mass[i];
            for (int c = 0; c < 3; ++c) ax[c] += scene.mass[i] * std::fabs(X(c, i)), av[c] += scene.mass[i] * std::fabs(V(c, i));
        }
        for (int c = 0; c < 3; ++c) {   // relative to the scale, so that a component near 0 (a cancelling sum) is held to the same bound
            const double sx = std::max(ax[c] / m_sum, 1e-300), sv = std::max(av[c] / m_sum, 1e-300);
            worst = std::max({worst, std::fabs(dev.x[c] - host.x[c]) / sx, std::fabs(dev.v[c] - host.v[c]) / sv});
            assert(std::fabs(dev.x[c] - host.x[c]) <= 1e-12 * sx && std::fabs(dev.v[c] - host.v[c]) <= 1e-12 * sv);
        }
        assert(dev.speed_max == host.speed_max && dev.finite == host.finite && host.finite);
    }
    {   // a NaN velocity
        std::vector<cs::real3> v(size_t(stepper.n_vertices()));
        CS_CUDA_CHECK(cudaMemcpy(v.data(), stepper.device_v(), sizeof(cs::real3) * v.size(), cudaMemcpyDeviceToHost));
        v[0].x = std::numeric_limits<double>::quiet_NaN();
        cs::DeviceArray<cs::real3> dv(v);
        couple::sheet_record_device(stepper.device_x_prev(), dv.data(), stepper.device_mass(), stepper.n_free(), d_rec.data());
        couple::SheetRecordDevice h{};
        CS_CUDA_CHECK(cudaMemcpy(&h, d_rec.data(), sizeof(h), cudaMemcpyDeviceToHost));
        assert(h.finite == 0);
    }
    const double edge = edge_cases();
    std::printf("the edge cases (n_free 0 to 20,011, NaN and -inf in x and v, a speed overflow, NaN and inf past n_free, two launches): "
                "the largest relative difference %.3e\n", edge);
    std::printf("test_couple_sheet_record: 20 steps, the largest relative difference %.3e: OK\n", worst);
    return 0;
}
