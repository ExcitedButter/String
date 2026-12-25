// The plain structs of the air's step interface (doc/aero-s2-spec.md section 8): air::AirSolver (air_solver.h)
// returns them, and the facade that S3 includes (air_facade.h, S2 P15) passes them on. Standard library only, no Cirrus header:
// the facade includes this file and may include no Cirrus header (design spec section 7). SI units. Every field
// defaults to zero; a field that a later S2 task computes (the band, the walls, the components, the leak) stays zero
// until then (src/air/README.md, "The step in two halves").
#pragma once
#include <cstddef>   // std::size_t (S7 section 9.2: the facade's step_record_bytes)
#include <cstdint>

namespace air {

// the sheet's topology (S3's shell mesh), set once
struct SheetMesh {
    int n_vertices = 0;
    int n_triangles = 0;
    const int* triangles = nullptr;   // host, 3 vertex indices per triangle
};

// the sheet at the start of a step
struct SheetState {
    const double* d_x = nullptr;       // device, 3 per vertex
    const double* d_v = nullptr;       // device, 3 per vertex
    const uint8_t* d_known = nullptr;  // device, 1 per vertex: 1 = held or prescribed
};

// a wall (S2 section 4.1): the lower face along `axis` of cell `cell` of tile `tile`, crossed by triangle `triangle`
// at the barycentric weights `b`; `tau` and `area` are the face's tau_f and A_f; pocket_side 1 when a side of the face lies
// in a pocket (a component without a DIRICHLET cell, S2 section 4.4), else 0: the probe masks m_a there and the caller
// carries the wall's previous value (CM section 7.6; S2 section 8). A host copy, for N and N^T in S3
struct Wall {
    int tile = 0, cell = 0, axis = 0, triangle = 0;
    double b[3] = {0, 0, 0};
    double tau = 0, area = 0;
    int pocket_side = 0;
};

// the step's walls; the per-wall arrays of the step interface follow this order
struct WallList {
    int n = 0;
    const Wall* host_walls = nullptr;
};

// S7 section 9.2 (the plan's Task 10): the step's walls on the device, in walls()'s order and with its bytes (one Wall a wall: the
// triangle, b[3] in double, tau, area, axis, tile, cell, pocket_side), their count on the host; valid as walls() is (until the next
// begin_step, discard or restore). Mirrored field for field in src/couple/air_model.h (facade_air.cu's static_asserts)
struct DeviceWallList {
    int n = 0;
    const Wall* d_walls = nullptr;
};

// a connected component of fluid cells (S2 section 4.4): `open` = 1 when it has a DIRICHLET cell; its wall area A_W, the
// sum of A_f over the walls with exactly one side in it (CM section 5.5's diagonal G_PP: s_{P,f} = 0 for a wall with both
// sides in P); area_internal, the sum of A_f over the walls with both sides in it (a readout); its flux Q and the mean
// of x (S2 section 4.3)
struct Component {
    int cells = 0, open = 0;
    double area_W = 0, area_internal = 0, Q = 0, mean_x = 0;
};

// one Poisson solve: iterations, |r|/|b| at the end, 1 when that is within the tolerance
struct SolveInfo {
    int iters = 0;
    double residual = 0;
    int converged = 0;
};

// S7 (the plan's Task 10): a solve's SolveInfo values as the device writes them into the step's record (air_step_record.h): the
// iterations, 1 when converged, |r|/|b| at the end
struct SolveSlot {
    int iters = 0, converged = 0;
    double residual = 0;
};

// S7 D1, P-R22 (the plan's Task 10, the air's side): the last Robin solve's outcome in the step's record, reset at each Robin solve's
// start, for the driver's per-sweep packed copy (Task 16): its iterations, residual and convergence, the nu check's first failing wall
// of this solve (0x7FFFFFFF: none) and that wall's nu and nu_air (air::Air::robin_sweep_words_device)
struct RobinSweepWords {
    SolveSlot solve;
    int nu_bad_wall = 0x7FFFFFFF;
    int pad = 0;
    double nu_bad[2] = {0, 0};
};

// what begin_step built: the band's cell size, the new grid's leaf cells, the particles, and the band tiles, walls,
// components and pockets; n_solid_faces, the faces whose velocity a solid prescribes next to the fluid: the scene's
// solids' faces next to an INTERIOR cell (src/air/boundaries.h) and the sheet's solid faces (crossings of a triangle whose
// vertices are all known, S2 section 4.1). The advection at walls (S2 section 4.7), with a sheet (0 without):
// particles_removed_at_walls, the particles whose RK4 step on the previous grid crossed a triangle of the sheet at x^n;
// faces_replaced_sl, the band faces whose back-march crossed a wall of a chain grid and that took the semi-Lagrangian value;
// scatter_skips, the P2G contributions (a particle, a velocity component, a target face) dropped because the walk from the
// particle's cell to the target crossed a wall of the new grid. snapshot_ms and restore_ms (S2 section 4.9, for the ledger):
// what the snapshots and the restores (restore or discard) since the previous begin_step took, in ms (cudaEvents around
// each call); 0 when there was none
struct StepInfo {
    double dx_band = 0;
    int n_leaf_cells = 0;
    long long n_particles = 0;
    int n_band_tiles = 0, n_walls = 0, n_components = 0, n_pockets = 0;
    int n_solid_faces = 0;
    long long particles_removed_at_walls = 0, faces_replaced_sl = 0, scatter_skips = 0;
    double snapshot_ms = 0, restore_ms = 0;
    int trace_no_predecessor = 0, trace_shared_face = 0;   // the gauge's clamp and shared-face samples of the step (S7 5.4; S2 4.3 v0.5)
    int labelling_graph = 0;   // S7 A10 (Task 9): 1 when the step labelled its grid with the passes as a graph (the ledger's graphs bit 2)
};

// what commit did: the solve, the CFL step size for the next step (from u^{n+1}), the pockets' leaked volume
struct CommitInfo {
    SolveInfo solve;
    double dt_cfl = 0;
    double leak_sum_m3 = 0, leak_max_m3 = 0;
};

// what probe did (S2 section 4.8, CM section 7.6): per direction d = x, y, z its solve L q^(d) = -C nu^(d), nu^(d)_f = n_f . e_d,
// on the open components with the walls closed, and M_dd = nu^(d)^T A nu^(d) = -sum_f nu^(d)_f (C^T q^(d))_f (kg), the diagonal of
// the rigid-translation added-mass tensor (M[2], the heave's for a sheet of normal e_z, V2's); trace = M[0] + M[1] + M[2] =
// sum_f (-sum_d nu^(d)_f (C^T q^(d))_f), tr M_a; m_a_sum = sum_f m_a,f, the per-wall added masses after the clamp at 0 (equal to
// trace when no wall's term is negative); probed = 1 when the probe ran (a step with walls)
struct ProbeInfo {
    SolveInfo solve[3];
    double M[3] = {0, 0, 0};
    double trace = 0, m_a_sum = 0;
    int probed = 0;
};

// S7 A15 (the plan's Task 11; spec section 5.4): the step limit's counts of the last committed step, 0 before the first: the particles
// the advection erased at a level mismatch (their quadratic stencil reached a missing tile of their level), those erased outside the
// fluid region (MarkParticlesOutsideFluidRegionAsInvalid), those removed at walls (StepInfo's particles_removed_at_walls), and the NFM
// pass's velocity samples, those no level resolved (a zero velocity, taken silently) and those resolved at a level coarser than their
// face's tile: the air ledger's five columns and StepInfo's one, which the coupled run's summary sums (AeroSimulator::StepMonitors)
struct StepLimitCounts {
    long long particles_erased_level = 0, particles_erased_outside = 0, particles_removed_at_walls = 0, nfm_samples = 0,
              nfm_samples_unresolved = 0, nfm_samples_coarser = 0;
};

}  // namespace air
