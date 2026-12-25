#pragma once
// src/linsys/factor_device.h - the device factor (S7 phase 2 Tasks 6-7, spec 7.2 and P2-RA10): plain C++ (no kernel syntax; cuSPARSE
// behind a pimpl), so that shell_factor.cpp, a host translation unit, includes it. U = L^T in CSR is Eigen's column-major L as it lies
// (one H2D of nnz doubles a factorization); L in CSR is gathered on the device by a fixed transpose map. Two value buffers for each of U
// and L, double-buffered: the worker uploads into the buffer not in use, after the retired event the swap recorded behind its last
// reader. Every array is allocated by the constructor; upload, swap_in and solve_permuted allocate nothing.
// Task 7 (spec 7.2's (b1)): the two triangular solves by cuSPARSE's generic SpSV on L and U in CSR (lower and upper, non-unit), one
// analysis per pattern made by the constructor on the placeholder factor's values (the analyses' buffers allocated there), a new
// factor's values given to the descriptors by cusparseSpSV_updateMatrix (swap_in) on the caller's stream after the upload's ready event.
// P3's no-stall property (the upload never waits for the Newton step's work, and the step's launches never wait for the upload) holds
// once each kernel is loaded: under CUDA's lazy module loading a kernel's first launch waits for the kernels running on any stream
// (test_shell_factor (d), Task 6's finding). The constructor therefore loads the gather (cudaFuncGetAttributes) and runs one pair of
// SpSV solves on zeros after the analyses, so that cuSPARSE's solve kernels are loaded before any capture and before the first Newton
// step that uses them; the factor PCG's own kernels are loaded by Pcg::preload_factor_kernels (pcg.cuh), which the stepper calls when
// it builds the factor (Stepper::set_shell_preconditioner).
// Task 9 (spec 7.2's (b2), P2-RA22): the triangular solve's kind is chosen at construction. The second constructor builds (b2), the
// supernodal solve over the nested dissection's tree (supernodal_solve.cuh): no cuSPARSE handle and no CSR arrays; the two value
// buffers hold the supernodes' dense panels (the layout's panel_values doubles each), the upload sends the panels (the worker scatters
// L's values into its staging, zero elsewhere) and gathers nothing, swap_in points the solves at the buffer (a stream-ordered cell:
// a captured graph needs no re-capture, as with updateMatrix) and inverts its diagonal tiles on the same stream
// (SupernodalDevice::use_values), and solve_permuted runs supernodal_forward and supernodal_backward on the same y_in, y_mid, y_out.
// (T9-M5, S7 phase 2 Task 11: the tiles' inverses are one buffer for both panel buffers, so swap_in and every solve_permuted of (b2)
// must run on one stream - a solve on another stream during the swap would read half-written inverses.)
#include <cuda_runtime_api.h>
#include <cstddef>
#include <memory>
#include <vector>

namespace cs {

struct SupernodalLayout;    // supernodal_solve.cuh
class SupernodalDevice;     // supernodal_solve.cuh

class FactorDevice {
public:
    // n scalar rows; perm and its inverse uploaded; U = L^T in CSR from L's column-major arrays as Eigen keeps them (each column's
    // diagonal first, its rows ascending: Eigen's factorize_preordered); L in CSR through tmap (L's CSR entry j = U's entry tmap[j]); two
    // value buffers for each of U and L. Task 7: placeholder_u (nnz values: the placeholder factorization's L, column-major) into
    // buffer 0 (L gathered), the cuSPARSE handle, the descriptors over buffer 0 and the three permuted vectors, the two SpSV analyses,
    // one solve pair on zeros (the solve kernels loaded); the descriptors stay on buffer 0 until the first swap_in
    FactorDevice(int n, const std::vector<int>& perm, const std::vector<int>& u_row_ptr, const std::vector<int>& u_col_idx,
                 const std::vector<int>& tmap, const std::vector<double>& placeholder_u);
    // Task 9, (b2): the layout's device form (SupernodalDevice: the cooperative form when kSupernodalCoopInWhileBody, else the per-level
    // form), the placeholder factor's values (Eigen's column-major L, nnz = layout.scatter's size) scattered into buffer 0's panels, one
    // solve pair on zeros (the kernels loaded by SupernodalDevice's constructor, run once here as (b1)'s are)
    FactorDevice(int n, const std::vector<int>& perm, const SupernodalLayout& layout, const std::vector<double>& placeholder_l);
    bool supernodal() const;                              // (b2)
    long long upload_count() const;                       // the doubles an upload sends: nnz (b1), the panels' values (b2)
    const SupernodalDevice* supernodal_device() const;    // null under (b1)
    ~FactorDevice();
    FactorDevice(const FactorDevice&) = delete;
    FactorDevice& operator=(const FactorDevice&) = delete;
    // Called by the worker: on `upload` (non-blocking), cudaStreamWaitEvent(upload, retired), the H2D of nnz values from pinned memory
    // into U's buffer b, the L gather (k_gather_l: l[j] = u[tmap[j]]) into L's buffer b, cudaEventRecord(ready, upload). (b2): the H2D
    // of upload_count() panel values into buffer b, no gather.
    void upload(int b, const double* pinned_u_values, cudaStream_t upload, cudaEvent_t retired, cudaEvent_t ready);
    void debug_download(int b, std::vector<double>& u, std::vector<double>& l) const;   // test-only (a synchronisation); (b2): u the panels, l empty
    long long nnz() const;
    int rows() const;
    // test-only, beyond the contract's list (test_shell_factor (e)): the device values of buffer b, for a kernel on another stream;
    // (b2): u the panels, l null
    const double* debug_u_values(int b) const;
    const double* debug_l_values(int b) const;

    // ---- Task 7 ----
    // After cudaStreamWaitEvent(s, ready) (ShellFactor::swap's): the L and U descriptors moved to buffer b's values with
    // cusparseSpSV_updateMatrix (CUSPARSE_SPSV_UPDATE_GENERAL) on s; b in use from here. Not inside a capture.
    void swap_in(int b, cudaStream_t s);
    int buffer() const;   // the buffer the descriptors point at (0 before the first swap_in: the placeholder's)
    // The two triangular solves in the permuted order, on s (the handle's stream set to s): y_mid = L^-1 y_in, y_out = U^-1 y_mid. The
    // three permuted vectors (n doubles each) and their cusparseDnVec descriptors are the device factor's, fixed for the run, so a
    // captured graph holds valid pointers; the SpSV analyses were made once, on the placeholder factor (one analysis per pattern,
    // spec 7.2). No allocation, no synchronisation: legal inside a capture (the probe's answers, doc/aero-s7-measurements.md 3.1.4).
    void solve_permuted(cudaStream_t s) const;
    double* y_in() const;
    const double* y_out() const;
    const int* d_iperm() const;   // the position of each original scalar index
    // Test-only (test_shell_factor (h), Task 7's Step 1): the medians of `reps` timings by CUDA events on s of the L solve, the U solve,
    // the transposed SpSV on U in L's place (U^T y = y_in: its descriptor, buffer and analysis made at the first call, beside the
    // run's), the pair (solve_permuted) and the pair with the transposed solve in L's place, each between two events, the five forms
    // interleaved round by round after 20 warm-up rounds; ms. y_in is left as the caller set it.
    // (b2), Task 9: l the forward solve, u the backward solve, pair the two (solve_permuted), interleaved round by round alike; ut and
    // pair_ut 0
    struct SolveTimes { double l = 0, u = 0, ut = 0, pair = 0, pair_ut = 0; };
    SolveTimes debug_solve_times(cudaStream_t s, int reps) const;
    // Test-only (folds-t7.md F2, R1): a one-thread kernel on s spinning `ms` milliseconds of %globaltimer (the kernel loaded by the
    // constructor); U's CSR pattern downloaded (L's expected values are U's transposed, computed by the test)
    static void debug_spin(cudaStream_t s, double ms);
    void debug_u_pattern(std::vector<int>& ptr, std::vector<int>& col) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace cs
