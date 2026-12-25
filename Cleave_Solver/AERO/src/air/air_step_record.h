// S7 P2, A2, A12, A15 (the plan's Task 5): the air's per-step device record, reset at begin_step and read once at the step's end
// (AirSolver::read_step_record, one packed copy and one synchronisation, until Task 16 moves the read into the driver's packed
// readback): the error words of the kernels whose checks used to be read synchronously after each launch (per kind the smallest
// wall or leaf serial at which it failed, an integer atomicMin; kNoStepError when none; the step's end throws the first by kind
// order with the message the synchronous check gave, air_solver.cu's ThrowStepError), the leaf tiles whose lock is set (the ledger's
// n_locked_tiles), the largest |u| on the faces of u^{n+1} (A12: the commit's dt_cfl and the ledger's max_speed from one reduction)
// and A15's counters (Task 11; 0 until then). S7 A10 (the plan's Task 9): the component labelling's passes, and the cap's error word
// (the passes when the labelling stopped at its cap with a key still changing, section 11.2 mode 2). S7 A11, A13 (the plan's Task 10):
// the step's Robin solves' and the probe's SolveInfo values (a slot each, in call order), the deferred input and nu checks of the Robin
// solves on the device (two error words and the failing walls' values for their messages), the probe's sums, and the last Robin
// solve's words (RobinSweepWords, the driver's per-sweep copy from Task 16). S7 phase 2 Task 10 (the hand-off's addition, P-RB14, P-RB15):
// the device commit's words, a step without a pocket's (AirSolver::commit_device): its solve's slot, the air ledger's J_norm and mom_tan's
// three sums in the walls' order, the deferred input check's word and value, the mom_tan triangle check's word, and whether the step's
// commit took the device path. S7 phase 2 Task 3: each Robin solve's tolerance and the step's warm-started solves (appended; every
// translation unit that holds a record is rebuilt, --clean-first). Standard library only (air_types.h): the C++20 driver copies the record by size from Task 16 on; the
// members are appended in the tasks' order, never reordered (error[] grew by two words in phase 2's Task 10: every translation unit that
// holds a record is rebuilt, --clean-first).
#pragma once
#include "air_types.h"   // air::SolveSlot, air::RobinSweepWords (the standard library only)
#include <cstdlib>

namespace air {

constexpr int kNoStepError = 0x7FFFFFFF;   // INT_MAX, the kernels' atomicMin identity (robin.cu's and components.cu's kNoError)
// S7 A11 (the plan's Task 10): a step's Robin solves (1 + k_max <= 64 in a coupled step: the 65th call throws std::logic_error)
constexpr int kMaxRobinSolves = 64;
enum StepErrorKind : int {
    kErrDatumWall = 0,        // the datum write: a wall whose face has no wall bit or whose tile no block (robin.cu, WriteDatumKernel)
    kErrSidesNotLeaf = 1,     // the walls' sides: a wall whose lower cell is not a leaf cell of the walls' level (WallSidesKernel)
    kErrProbeRhs = 2,         // the probe's right-hand side: the same of WallTermKernel
    kErrGaugeNotLeaf = 3,     // the walls' gauge: the same of GaugeWallKernel
    kErrLinkGhostParent = 4,  // the labelling's links: a leaf tile with a ghost neighbour whose parent is not a leaf (components.cu)
    kErrLinkFineChild = 5,    // the labelling's links: a non-leaf neighbour whose children on the tile's side are not all leaves (2:1)
    kErrLabellingCap = 6,     // the labelling's passes reached the cap with a key still changing: the passes (components.cu, S7 A10)
    kErrRobinInput = 7,       // a device Robin solve's input: a wall whose beta is not above 0 or whose sigma~ is not finite (S7 A11)
    kErrNuCheck = 8,          // a device Robin solve's nu = sigma~ + J / beta that is not the solve's sigma_air + J_x / beta (S7 A11)
    kErrCommitInput = 9,      // S7 phase 2 Task 10, the device commit: a wall whose w_c is not finite (commit(w_c, J_c)'s check, deferred)
    kErrCommitTriangle = 10,  // the device commit's mom_tan: a wall without a triangle of the sheet (MomTan's check, deferred)
    kNumStepErrors = 11
};

struct StepRecord {                 // device; reset at begin_step, read once at the step's end
    int error[kNumStepErrors];      // the smallest id per kind (integer atomicMin), kNoStepError when none
    int n_locked_tiles;             // the leaf tiles whose lock is set (the ledger's n_locked_tiles)
    int labelling_passes;           // S7 A10: the step's component labelling's passes (the ledger's labelling_passes; 0 without one)
    double max_speed;               // A12: max |u| on the faces of u^{n+1}
    long long particles_erased_level, particles_erased_outside, nfm_samples, nfm_samples_unresolved, nfm_samples_coarser;   // Task 11
    // S7 A11, A13 (the plan's Task 10)
    SolveSlot robin[kMaxRobinSolves];   // the step's Robin solves in call order (AirSolver's host count says how many)
    SolveSlot probe[3];                 // the probe's three solves (x, y, z)
    double robin_bad[2];                // the beta and sigma~ of error[kErrRobinInput]'s wall (its message)
    double nu_bad[2];                   // the nu and nu_air of error[kErrNuCheck]'s wall (its message)
    double probe_M[3], probe_m_a_sum;   // the probe's M_dd = -sum_f nu^(d)_f (C^T q^(d))_f and sum_f m_a,f, in the walls' order
    RobinSweepWords last_robin;         // the last Robin solve's words: reset at each Robin solve's start, written by its slot and readout
    // S7 phase 2 Task 10: the device commit (a step without a pocket; AirSolver::commit_device), all 0 at begin_step
    SolveSlot commit;          // its solve (the slot from the CG graph's record, or the loop's values)
    double commit_J_norm;      // sum_f |J_c,f| in the walls' order from 0.0 (commit(w_c, J_c)'s loop, bit for bit)
    double commit_mom[3];      // sum_f rho A_f D_f (tau_f n_f,a - [a == axis_f]) in the walls' order (MomTan's m[3], bit for bit)
    double commit_bad;         // the w_c of error[kErrCommitInput]'s wall (its message)
    int commit_on_device;      // 1 when the step's commit took the device path (CommitSumsKernel writes it)
    int commit_pad;            // 0: the record's tail padded to 8 bytes explicitly
    // S7 phase 2 Task 3 (spec 7.3 (i), (ii); P-RB2, P-RB19): each Robin solve's relative tolerance as its start read it (its slot's: the
    // per-solve warning's), and the step's warm-started solves (its Robin solves and its commit; the coupled ledger's poisson_warm)
    double robin_tol[kMaxRobinSolves];
    int warm_solves;
    int warm_pad;              // 0: the tail padded to 8 bytes explicitly
};

// CS_SYNC_KERNELS set in the environment: every launch check synchronises the device too, so that an asynchronous fault is
// reported at the launch that caused it (the contact solver's rule, src/core/cuda_check.h)
inline bool SyncKernels() {
    static const bool v = std::getenv("CS_SYNC_KERNELS") != nullptr;
    return v;
}

}  // namespace air
