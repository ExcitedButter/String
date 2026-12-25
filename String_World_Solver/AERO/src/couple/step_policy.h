#pragma once
// The coupled step's size under S7 (doc/aero-s7-performance-spec.md section 5; R1, R2): one h per run, computed once at the start
// by AeroSimulator's constructor (after the air facade and the stepper are built) and never changed by the step's own measurements.
//
//   U_bc  = the air's prescribed boundary speeds' largest (AirModel::max_boundary_speed(): |inflow|, the solids' |velocity|, the
//           dryers' outlet speed U after its ramp and intake speed U x intake_ratio)
//   U_s   = sqrt(V_0^2 + 2 |g| dz), V_0 the coupled bodies' initial speeds and their scripted vertices' speeds (the keyframes'
//           finite differences at their spacing, a motion's own speed), dz the coupled sheet's highest vertex over the scripted span
//           (the initial pose and every keyframe) above the air's floor (AirModel::floor_z())
//   u_ref = f_o max(U_bc, U_s)
//   h_raw = min(C dx_b / u_ref, dx_b / (c_s U_s))          (the flow map's one cell a step at u_ref; CM section 9.1's sheet bound at U_s)
//   h     = dt / (N_sub ceil(dt / (N_sub h_raw)))          (snapped so that a frame of simulation.dt is a whole number of equal steps)
//
// A scene without a CFL scale (U_bc = U_s = 0, section 5.1's degenerate case; no committed config) takes h = dt / ceil(dt / h0),
// h0 = coupling.h0 (section 5.7), which is also the "h0" policy's step (section 5.6: the splitting runs at a forced step). The legacy
// policy (S3's per-step rule) is AeroSimulator's own and has no function here. Host code only; it includes no Cirrus header.
#include "couple/air_model.h"
#include "scene/acceleration.h"
#include "scene/scene.h"
#include "scene/scene_desc.h"
#include <string>
#include <vector>

namespace couple {

struct StepPolicyInputs {
    double dt = 0;        // simulation.dt, the frame length (s)
    double dx_b = 0;      // the band's cell size (AirModel::dx_band(), m)
    double u_bc = 0;      // the air's prescribed boundary speeds' largest (AirModel::max_boundary_speed(), m/s)
    double v0 = 0;        // the coupled bodies' initial speeds and their scripted vertices' speeds, the largest (m/s)
    double dz = 0;        // the coupled sheet's highest vertex over the scripted span above the air's floor (m, >= 0)
    double g = 0;         // |gravity| (m/s^2)
    double c_s = 2.0;     // coupling.c_s
    double h0 = 0;        // coupling.h0 (the degenerate scene's step, s)
    double C = 0.5;       // acceleration.cfl: policy_inputs sets it from the resolved settings, the profile's being the source of truth
                          // (cs::resolve_acceleration, 0.5 under both); the initializer is the s7 default, read by no construction
    double f_o = 1.25;    // acceleration.overshoot
    int n_sub = 1;        // acceleration.substeps (1 in phase 1)
};

struct StepPolicyResult {
    double h = 0, h_raw = 0, h_cfl = 0, h_sheet = 0, u_s = 0, u_ref = 0;   // s, s, s, s (+inf when U_s = 0), m/s, m/s
    int steps_per_frame = 0;
    bool degenerate = false;   // no CFL scale (U_bc = U_s = 0): h = dt / ceil(dt / h0)
    bool sheet_binds = false;  // dx_b / (c_s U_s) < C dx_b / u_ref
};

// section 5.1's rule; throws std::invalid_argument for dx_b, dt, C or f_o not > 0, N_sub < 1, or (the degenerate case) h0 not > 0
StepPolicyResult cfl_step(const StepPolicyInputs& in);
// section 5.6's "h0": h = dt / ceil(dt / h0) (S3M's 100, 50, 25 us divide 5 ms and are kept bit for bit); throws for h0 not > 0
StepPolicyResult fixed_h0_step(double dt, double h0);
// ceil(dt / (n_sub h_raw)), at least 1, with a relative 1e-12 under the ceiling so that an exact multiple (5e-3 / 1e-4 =
// 50.000000000000007 in double) is not rounded up
int frame_steps(double dt, double h_raw, int n_sub = 1);
// V_0 and dz of section 5.1 over the coupled sheet (sheet_tris, the shell's global vertex numbers) and the prescribed and held regions
// of the bodies it belongs to; floor_z the air's floor (dz = 0 when the sheet's highest point is below it)
void sheet_speed_inputs(const cs::Scene& scene, const std::vector<int3>& sheet_tris, double floor_z, double& v0, double& dz);
// the inputs of a run: the scene's dt, g, c_s, h0 and its coupled sheet (Scene::cloth_triangles of air mask 1), the air's U_bc, dx_b
// and floor, the settings' C, f_o and N_sub
StepPolicyInputs policy_inputs(const cs::SceneDesc& desc, const cs::Scene& scene, const AirModel& air, const cs::AccelerationSettings& acc);
// section 5.7's line for the run's banner: "coupling.h0 = 9.8e-05 s and air.driver.cfl = 0.5 superseded by the CFL step 2.5e-04 s
// (C 1, U_bc 12 m/s, U_s 5.65 m/s, u_ref 15 m/s); 20 steps a frame", or the degenerate scene's
std::string step_banner(const StepPolicyInputs& in, const StepPolicyResult& r, double air_driver_cfl);

}  // namespace couple
