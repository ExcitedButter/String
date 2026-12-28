#pragma once
#include "grid.cuh"
namespace mac {
struct GasAudit {
    double reference, defect, rounded, jet_max_err, flux, probe, dye;
    float speed, sub_cfl;
    unsigned bad, particles;
};
struct Defect {
    double rhs, projected, stored;
    float speed;
};
struct Particle {
    float3 x, u;
    double stamp;
};
constexpr int MP = 131072;
struct Flow {
    Buffer<double> rhs{N}, p{N}, exact{3 * P};
    Buffer<unsigned char> previous{3 * P};
    Buffer<float> u{P * 3}, star{P * 3}, next{P * 3};
    Buffer<float> dye{P}, color{P};
    Buffer<GasAudit> counters{1};
    Buffer<Defect> partial{N / 32};
    Buffer<unsigned> cfl{4096};
    Buffer<Particle> tracers{MP}, out{MP};
    Buffer<int> occupied{N};
    Buffer<longlong2> blend{3 * P};
    Buffer<int> seed{56 * 32 * 16};
    int count = 0;
    GasAudit last{};
    Location source{};
    bool started = false;
    double stamp{};
    Flow() {
        u.zero();
        dye.zero();
        previous.zero();
    }
    void advect(Location dst, FaceSet &wall, const double3 *x, double t, double h);
    void open(Location dst);
    void project(Location dst, FaceSet &faces, const double *target, const double *q);
    void commit(Location dst, FaceSet &faces);
};
} // namespace mac
