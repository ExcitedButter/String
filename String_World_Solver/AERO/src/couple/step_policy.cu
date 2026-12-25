// step_policy.cu - S7 section 5: one h per run from the CFL condition. See step_policy.h.
#include "couple/step_policy.h"
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace couple {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

int frame_steps(double dt, double h_raw, int n_sub) {
    const double x = dt / (double(n_sub) * h_raw);
    return std::max(1, int(std::ceil(x * (1.0 - 1e-12))));   // an exact multiple (5e-3 / 1e-4 = 50.000000000000007) is not rounded up
}

StepPolicyResult fixed_h0_step(double dt, double h0) {
    if (!(h0 > 0.0) || !std::isfinite(h0)) throw std::invalid_argument("step policy h0: coupling.h0 must be > 0 and finite");
    if (!(dt > 0.0)) throw std::invalid_argument("step policy h0: simulation.dt must be > 0");
    StepPolicyResult r;
    r.h_raw = h0;
    r.steps_per_frame = frame_steps(dt, h0, 1);
    r.h = dt / double(r.steps_per_frame);
    return r;
}

StepPolicyResult cfl_step(const StepPolicyInputs& in) {
    if (!(in.dx_b > 0.0) || !(in.dt > 0.0) || !(in.C > 0.0) || !(in.f_o > 0.0) || in.n_sub < 1)
        throw std::invalid_argument("step policy: dx_b, dt, C and f_o must be > 0 and N_sub >= 1");
    StepPolicyResult r;
    r.u_s = std::sqrt(in.v0 * in.v0 + 2.0 * in.g * std::max(in.dz, 0.0));
    r.u_ref = in.f_o * std::max(in.u_bc, r.u_s);
    if (!(in.u_bc > 0.0) && !(r.u_s > 0.0)) {   // section 5.1's degenerate scene: no CFL scale, h from coupling.h0
        StepPolicyResult d = fixed_h0_step(in.dt, in.h0);
        d.degenerate = true;
        return d;
    }
    r.h_cfl = in.C * in.dx_b / r.u_ref;
    r.h_sheet = r.u_s > 0.0 ? in.dx_b / (in.c_s * r.u_s) : std::numeric_limits<double>::infinity();
    r.sheet_binds = r.h_sheet < r.h_cfl;
    r.h_raw = std::min(r.h_cfl, r.h_sheet);
    const int n = frame_steps(in.dt, r.h_raw, in.n_sub);
    r.steps_per_frame = n * in.n_sub;
    r.h = in.dt / (double(in.n_sub) * double(n));
    return r;
}

void sheet_speed_inputs(const cs::Scene& scene, const std::vector<int3>& sheet_tris, double floor_z, double& v0, double& dz) {
    std::vector<uint8_t> on(size_t(std::max(scene.n_vertices, 0)), 0);
    for (const int3& t : sheet_tris) on[size_t(t.x)] = on[size_t(t.y)] = on[size_t(t.z)] = 1;
    std::vector<uint8_t> body_on(scene.bodies.size(), 0);
    v0 = 0.0;
    double z_max = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < scene.n_vertices; ++i) {
        if (!on[size_t(i)]) continue;
        const int b = scene.body_id[size_t(i)];
        if (b >= 0 && size_t(b) < body_on.size()) body_on[size_t(b)] = 1;
        v0 = std::max(v0, scene.v0.col(i).norm());
        z_max = std::max(z_max, scene.x0(2, i));
    }
    for (const cs::PrescribedRegion& r : scene.prescribed) {   // the scripted (prescribed or held) vertices of the coupled bodies
        if (r.body < 0 || size_t(r.body) >= body_on.size() || !body_on[size_t(r.body)]) continue;
        const cs::MotionDesc& m = r.motion;
        if (m.type == cs::MotionDesc::Type::Keyframes) {
            for (size_t k = 0; k < r.keyframes.size(); ++k) {
                for (int c = 0; c < r.keyframes[k].cols(); ++c) z_max = std::max(z_max, r.keyframes[k](2, c));
                if (k + 1 < r.keyframes.size() && r.keyframe_dt > 0.0)
                    for (int c = 0; c < r.keyframes[k].cols(); ++c)
                        v0 = std::max(v0, (r.keyframes[k + 1].col(c) - r.keyframes[k].col(c)).norm() / r.keyframe_dt);
            }
        } else if (m.type == cs::MotionDesc::Type::Translation) {
            v0 = std::max(v0, m.velocity.norm());
        } else if (m.type == cs::MotionDesc::Type::Rotation || m.type == cs::MotionDesc::Type::Scale) {
            double reach = 0.0;   // the farthest captured vertex from the centre (from the axis for a rotation)
            const Eigen::Vector3d a = m.axis.normalized();
            for (int c = 0; c < r.captured.cols(); ++c) {
                const Eigen::Vector3d d = r.captured.col(c) - r.center;
                reach = std::max(reach, m.type == cs::MotionDesc::Type::Rotation ? (d - a * a.dot(d)).norm() : d.norm());
            }
            v0 = std::max(v0, m.type == cs::MotionDesc::Type::Rotation ? std::fabs(m.deg_per_second) * kPi / 180.0 * reach
                                                                       : std::fabs(m.rate) * reach);
        }
    }
    dz = std::isfinite(z_max) && std::isfinite(floor_z) ? std::max(0.0, z_max - floor_z) : 0.0;
}

StepPolicyInputs policy_inputs(const cs::SceneDesc& desc, const cs::Scene& scene, const AirModel& air, const cs::AccelerationSettings& acc) {
    StepPolicyInputs in;
    const cs::CouplingDesc c = desc.coupling ? *desc.coupling : cs::CouplingDesc{};
    in.dt = desc.simulation.dt;
    in.dx_b = air.dx_band();
    in.u_bc = air.max_boundary_speed();
    in.g = desc.simulation.gravity.norm();
    in.c_s = c.c_s;
    in.h0 = c.h0;
    in.C = acc.cfl;
    in.f_o = acc.overshoot;
    in.n_sub = acc.substeps;
    const std::vector<int3> tris = scene.cloth_triangles();
    const std::vector<uint8_t> mask = scene.cloth_triangle_air_mask();
    std::vector<int3> sheet;
    for (size_t t = 0; t < tris.size() && t < mask.size(); ++t)
        if (mask[t]) sheet.push_back(tris[t]);
    sheet_speed_inputs(scene, sheet, air.floor_z(), in.v0, in.dz);
    return in;
}

std::string step_banner(const StepPolicyInputs& in, const StepPolicyResult& r, double air_driver_cfl) {
    char buf[512];
    if (r.degenerate)
        std::snprintf(buf, sizeof buf,
                      "no CFL scale (U_bc = U_s = 0): h = %.3e s from coupling.h0 = %.3g s, %d steps a frame; "
                      "air.driver.cfl = %g superseded",
                      r.h, in.h0, r.steps_per_frame, air_driver_cfl);
    else
        std::snprintf(buf, sizeof buf,
                      "coupling.h0 = %.3g s and air.driver.cfl = %g superseded by the CFL step %.1e s (C %.2g, U_bc %.3g m/s, U_s %.3g m/s, "
                      "u_ref %.3g m/s%s); %d steps a frame",
                      in.h0, air_driver_cfl, r.h, in.C, in.u_bc, r.u_s, r.u_ref, r.sheet_binds ? "; the sheet bound dx_b / (c_s U_s) binds" : "",
                      r.steps_per_frame);
    return buf;
}

}  // namespace couple
