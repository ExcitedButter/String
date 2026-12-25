#pragma once
// src/linsys/supernodal_solve.cuh - S7 phase 2 Task 9: spec 7.2's (b2), the supernodal triangular solve over the nested dissection's
// tree (P2-RA22). Plain C++ (the declarations only, no kernel syntax; the kernels in supernodal_solve.cu), so that shell_factor.cpp (a
// host translation unit), factor_device.cu and the tests include it.
// The plan's contract (Task 9's interfaces): the dissection tree's nodes (Task 6's DissectionTree, P2-RA22) as supernodes of the scalar
// factor: node s owns the contiguous columns [c_s, c_s + n_s) (n_s = 3 x its vertices; ND numbers each subtree's vertices
// together, its own last) and the rows R_s = the union of its columns' rows below c_s + n_s in L's pattern (all in ancestors' columns).
// Its dense panel, column-major: the lower triangle of L[c_s.., c_s..] (n_s x n_s) above the rectangle L[R_s, c_s..] (|R_s| x n_s); entries
// of L's pattern written, the panel's others zero. Levels: a leaf 0, a node one above its highest child. Built on the host once a run.
// The panel's storage (the implementer's reading of "column-major, the lower triangle above the rectangle"): column j of node s holds
// its n_s - j triangle entries (rows j .. n_s - 1 of the node, the diagonal first) followed by its |R_s| rectangle entries, the columns one
// after another from panel_off[s]: column j starts at panel_off[s] + j (n_s + |R_s|) - j (j - 1) / 2 (sn_column_start below).
#include <cuda_runtime_api.h>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>

namespace cs {

struct DissectionTree;   // shell_factor.h

// T9-M3 (Task 9's review, folded into S7 phase 2 Task 11): the device cannot run the layout - its shared memory a block above the
// device's opt-in, no block of the cooperative kernels co-resident, or no cooperative launch (cudaDevAttrCooperativeLaunch 0). ShellFactor
// falls back to (b1) on ND on this type alone; any other failure of the construction (a cuda_error: the memory exhausted, a fault in
// the first solve) propagates.
struct SupernodalUnsupported : std::runtime_error {
    using std::runtime_error::runtime_error;
};

struct SupernodalLayout {
    int n_nodes = 0, n_levels = 0;
    std::vector<int> col0, ncols, level, parent;             // per node
    std::vector<long long> panel_off;                         // per node: its panel's first value
    std::vector<int> rows_ptr, rows;                          // per node: R_s (scalar indices, ascending)
    std::vector<int> level_ptr, level_nodes;                  // per level: its nodes, ascending
    // per node s: the contributions it gathers, in a fixed order (descendants d ascending in postorder): (d, the first position in R_d
    // of s's columns, the count, the first column of s they land on)
    std::vector<int> gather_ptr, gather_d, gather_rpos, gather_count, gather_col;
    long long panel_values = 0;                               // the panels' total (>= nnz(L)); printed with the padding ratio
    std::vector<long long> scatter;                           // per entry of Eigen's L (column-major order): its panel position
};
// The layout from the dissection tree (Task 6's: per node in postorder its first ordered vertex, its vertex count, its parent) and L's
// column-major pattern (Eigen's: l_col_ptr N + 1 entries, each column's rows ascending with its diagonal first; N = 3 x the vertices).
// gather_col is the column of s counted from c_s (0 <= gather_col < n_s), a run being rows of R_d that are consecutive columns of s.
// Throws std::logic_error when the pattern is not the tree's (a node's columns not contiguous in the tree's order, a parent before its
// child, a row of a node's columns outside the node and its ancestors).
SupernodalLayout build_supernodal_layout(const DissectionTree& tree, const std::vector<int>& l_col_ptr, const std::vector<int>& l_row_idx);
// Column j's first value within node s's panel (n columns, m = |R_s| rectangle rows): j (n + m) - j (j - 1) / 2
inline long long sn_column_start(int j, int n, int m) { return (long long)j * (n + m) - (long long)j * (j - 1) / 2; }
// "supernodal (b2): N nodes, L levels (the widest W nodes), the largest node n_s C columns, the most rows |R_s| M; panels P values for
// nnz(L) Z (padding x.xxx)"
std::string supernodal_text(const SupernodalLayout& lay, long long nnz_l);
// The panels' values from L's values (Eigen's column-major order) by the layout's scatter: panels[scatter[q]] = l_values[q]; the panel's
// other positions untouched (the caller's buffer holds zeros there: the staging is zeroed once at construction)
void scatter_panels(const SupernodalLayout& lay, const double* l_values, double* panels);

// The layout on the device, two value buffers of panel_values doubles (the factor's double buffering, P2-RA10), the ancestors' update
// buffer (sum |R_s| doubles), the split levels' item tables and partials, the diagonal tiles' inverses, and the cell holding the
// buffer the solves read (use_values: stream-ordered, so that a captured graph reads the new factor's panels without a re-capture, as
// cusparseSpSV_updateMatrix gives (b1)). Every array allocated by the constructor; the kernels loaded there (cudaFuncGetAttributes:
// Task 6's lazy-loading finding) and the cooperative grid's co-residency checked (cudaOccupancyMaxActiveBlocksPerMultiprocessor at the
// kernels' block and shared memory): the grid is the largest level's node count (at least one block an SM, for the split levels'
// items), at most the co-resident blocks (a level wider than the grid taken by the block-strided loop).
class SupernodalDevice {
public:
    // Cooperative: each solve one cooperative kernel with grid barriers between the levels (and the split levels' phases); PerLevel:
    // ordinary launches in the same order (the refused form, Step 1: the kernel boundaries order them). The two give the same bits.
    enum class Form { Cooperative = 0, PerLevel = 1 };
    SupernodalDevice(const SupernodalLayout& lay, Form form);
    ~SupernodalDevice();
    SupernodalDevice(const SupernodalDevice&) = delete;
    SupernodalDevice& operator=(const SupernodalDevice&) = delete;
    int rows() const;                 // N scalar rows
    int nodes() const;
    int levels() const;
    long long panel_values() const;
    int grid() const;                 // the cooperative grid (blocks)
    int co_resident() const;          // the blocks that can be co-resident (the occupancy test's)
    Form form() const;
    double* values(int b) const;      // buffer b's panels (0 or 1): the upload's destination
    // Stream-ordered on s (a one-thread kernel writing the cell, then k_sn_invert_tiles: buffer b's diagonal tiles inverted, a warp a
    // tile, in a fixed order): the solves launched on s after it read buffer b. Not inside a capture. Panels written into values(b) are
    // read by the solves only after a use_values(b, ...) (the inverses are made from them). T9-M5 (S7 phase 2 Task 11): the tiles'
    // inverses are one buffer for both panel buffers, so use_values and every solve must be ordered on one stream - a solve on another
    // stream while use_values runs would read half-written inverses.
    void use_values(int b, cudaStream_t s);
    int buffer() const;               // the buffer the last use_values named (0 at construction)
    // test-only (the record of Task 9's Step 3): the per-level form's launches of a forward (b -> y) and a backward (y -> x), each timed
    // by events on s: the medians over `reps` rounds, ms, in launch order (forward: per level phase A then, split, phase B; backward:
    // per level from the top, split, phase B' then phase A'), with each launch's label
    std::vector<std::pair<std::string, double>> debug_level_times(const double* b, double* y, double* x, cudaStream_t s, int reps) const;
    // test-only (T9-M4, S7 phase 2 Task 11; test_supernodal_solve (f)): the cooperative grid lowered to min(grid(), blocks), blocks >= 1 -
    // the occupancy cap lowered, so that a level wider than the grid runs the kernels' block-strided loop (k += gridDim.x)
    void debug_cap_grid(int blocks);
    // test-only (T9-M3, S7 phase 2 Task 11; test_shell_factor (i)): the next construction (any thread) throws before any allocation -
    // kind 1 SupernodalUnsupported (the device refusing the layout), kind 2 a cuda_error (a CUDA failure of the construction); 0 none
    static void debug_fail_next(int kind);
    struct Impl;
    const Impl& impl() const { return *impl_; }

private:
    std::unique_ptr<Impl> impl_;
};

// The forward solve (L y = b) and the backward solve (L^T x = y), each one cooperative kernel (grid: the largest level's node count, at
// most the co-resident blocks; a block takes nodes b, b + grid, ... of a level), a grid barrier between levels; per node: gather the
// descendants' updates in the layout's order and subtract, the dense triangular solve by 32-column tiles of the panel's triangle, each
// tile by its inverse (made at use_values: the swap) staged in shared memory, the rows below the tile (above it, backward) updated from
// global memory for every n_s (T9-M2, S7 phase 2 Task 11: the as-built form; the plan's contract had the triangle in shared memory when
// n_s <= 96), the update u_s = L[R_s, s] y_s into the node's own update buffer (forward) — and backward, x_s = L_ss^-T (y_s -
// L[R_s, s]^T x_{R_s}) reading the ancestors' solved values. Every sum in a fixed order: bit for bit run to run.
// As built (Task 9's Step 3, the profile in supernodal_solve.cu's header): a level of fewer than 64 nodes in two phases with a grid
// barrier between them, its rectangles' products spread over every block's warps.
// The vectors are in the factor's (permuted) order, N doubles each, distinct; nothing is allocated or synchronised: legal in a capture.
void supernodal_forward(const SupernodalDevice& d, const double* b, double* y, cudaStream_t s);
void supernodal_backward(const SupernodalDevice& d, const double* y, double* x, cudaStream_t s);
// FactorDevice::solve_permuted runs these two in place of the two SpSV when (b2) is in use (the same y_in, y_mid, y_out).

// Step 1's probe's answer (test_supernodal_solve (a); doc/aero-s7-measurements.md section 3.1.4, Task 9's record): the cooperative
// kernel captured inside a conditional WHILE node's body, bit for bit its direct launch. FactorDevice builds the cooperative form when
// true, the per-level form when false (a WHILE body refusing the cooperative launch).
inline constexpr bool kSupernodalCoopInWhileBody = true;

}  // namespace cs
