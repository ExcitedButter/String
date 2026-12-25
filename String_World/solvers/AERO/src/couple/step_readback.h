#pragma once
// S7 D1-D5, P2 (the plan's Task 16): the coupled driver's packed readbacks. One pinned copy of SweepReadback a regular sweep (the
// stop test's inputs, the wall check's measure, the Robin solve's words), and one of StepReadback a step (the ledger's sums, the next
// step's speed, the operators' counts, the deferred refusals), the same synchronisation completing the shell's step-end copy
// (cs::Stepper::commit_enqueue) and the air's record (AirModel::step_record_device into the driver's pinned buffer). C++20; the
// standard types and air_model.h's RobinSweepWords only (no translation unit includes both a contact_solver and a Cirrus header).
#include "couple/air_model.h"

namespace couple {

constexpr int kNoWall = 0x7FFFFFFF;   // the error words' atomicMin identity (no refusal), and RobinSweepWords::nu_bad_wall's "none"

struct SweepReadback {            // one pinned copy a regular sweep (D1), and sweep 0's when no regular sweep follows (k_max 0, no walls)
    double r_p, r_d, dv;          // the stop test's inputs, bit for bit the host's (r_p, r_d: the maxima's bits, atomicMax)
    double move;                  // |x^K - x^n|_inf over the interface after this sweep's solve: the wall check's measure (P-R23)
    // this sweep's Robin solve (its SolveInfo values) and the step's first failing nu check so far (P-R22). The host reads only the nu
    // check's words: the iterations and residuals come from the air's record at the step's end (record_solves); robin.solve is copied
    // with them because the struct is air_model.h's mirror of the air's own words, copied whole (Task 16's review M-4, kept in Task 17)
    RobinSweepWords robin;
    // S7 phase 2 Task 3 (spec 7.3 (ii), P-RB1, P-RB3): this sweep's Robin tolerance under the per-sweep rule (launch_robin_tol), S_sigma =
    // max_f |sigma~_f| and the stop guard's verdict tol_ok; the calibration's (AERO_ROBIN_CALIBRATE) max_f |nu - nu_ref| and the reference
    // solve's iterations
    double tol, S_sigma, calib_dnu;
    int tol_ok, calib_ref_iters;
};

struct LedgerSums {               // D5: the ledger's sums on the device (fixed-order trees), and D4's speed
    double m_a_trace, bound_mass, J_norm, tan[3], mom_err2, J_c_norm2;   // mom_err2, J_c_norm2: |N^T (J_felt - J_c)|^2, |N^T J_c|^2
    double v_max_next;            // D4: the next step's a-priori speed, k_speed over this step's interface set at v^{n+1}
    int n_interface, n_wall_triangles;   // D2: the counts the host reads once a step (WallOps::d_counts()[1], [0])
    // the deferred refusals (A2's rule), thrown at the step's end with 83a5db6's messages, which the host forms from walls(): the first
    // wall that WallOps::build_device found outside the sheet's triangles (d_counts()[2]) and the first whose m_f wall_sheet_mass_device
    // refused (kNoWall: none)
    int build_error_wall, sheet_mass_error_wall;
    // S7 7.4 (phase 2 Task 2): the step's regular sweeps whose next iterate was Anderson's mixed one (AndersonDevice::step counts
    // them; zeroed by k_step_reset with the struct)
    int anderson_accepted, pad_aa;
};

// D6's record (S7 Task 17): the sums of m x and m v, m_sum, the largest finite speed and the finite flag over the free vertices,
// written by sheet_record_device (sheet_record_device.cuh) after the shell's commit; to_sheet_record divides on the host
struct SheetRecordDevice { double x[3], v[3], m_sum, speed_max; int finite; int pad; };

struct StepReadback {             // the step's one readback (P2): the driver's words in one pinned struct; the same synchronisation
    LedgerSums sums;              // also completes the shell's StepEnd copy (Stepper::commit_enqueue, into the stepper's own pinned
    SheetRecordDevice sheet;      // buffer) and the air's record (step_record_bytes() bytes into the driver's pinned air_record_);
};                                // sheet: x^{n+1}, v^{n+1}'s record (D6), AeroSimulator::last_sheet_record() after the copy

}  // namespace couple
