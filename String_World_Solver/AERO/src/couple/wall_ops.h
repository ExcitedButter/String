#pragma once
// The wall operators of the coupled step (S3 §4.2 step 4, P7; CM §1.2, §3.4, §6.1), built once per step from the air's wall list:
//
//     (N v)_f    = n_f . sum_j b_{f,j} v_{i_j}                     one thread per wall (known vertices contribute their
//                                                                  velocity in v, a constant of the step)
//     (N^T J)_i  = sum over the walls f of i: b_{f,j} J_f n_f       one thread per free vertex of the interface set, over a
//                                                                  vertex -> (wall, slot) CSR; 0 elsewhere
//     K_t        = sum_{f in t} beta_f b_f b_f^T                    one thread per wall triangle, over a triangle -> wall CSR
//     g_t        = sum_{f in t} beta_f nu_hat_f b_f                 (the same rows)
//
// with n_f = n_{t_f}, the unit normal (B - A) x (C - A) / |.| of the wall's triangle at x^n (the air's convention), frozen for
// the step. The interface set I is the free vertices that are not known (held) and belong to a wall's triangle; the CSR rows
// cover exactly those. The wall triangles are the sheet's triangles with at least one wall, in sheet order: the list
// WallTerm::set_walls takes (ids, normals, K) and set_targets (g).
//
// Deterministic: both CSRs are built as ContactSystem::build_incidence builds the contact incidence (count, scan, fill with
// integer atomics, then every row sorted, so the gather order is canonical); every sum is a gather in row order with double
// accumulators; no float atomics.
#include "core/typedef.cuh"
#include "couple/air_model.h"
#include <cstdint>
#include <vector>

namespace cs {
class DeviceArena;   // core/device_arena.cuh
}

namespace couple {

class WallOps {
public:
    // The sheet: vertices [0, n_vertices) in the shell's global numbering, the free ones [0, n_free), and its triangles
    // (global ids; the driver's sheet: Scene::cloth_triangles of air mask 1 in their order (S4 Task 7), the walls' triangle
    // numbering).
    WallOps(int n_vertices, int n_free, const std::vector<int3>& triangles);
    ~WallOps();
    WallOps(const WallOps&) = delete;
    WallOps& operator=(const WallOps&) = delete;

    // Once per step: the walls (host, walls() order), x^n (device, n_vertices) and the known flags (device, n_vertices,
    // 1 = held or prescribed). Builds the CSRs, the wall triangles with their normals at x^n and the interface set.
    // Throws std::invalid_argument for a wall whose triangle is not a sheet triangle (the operators then have no walls).
    void build(const Wall* walls, int n_walls, const cs::real3* d_x, const uint8_t* d_known);

    int n_walls() const;
    int n_wall_triangles() const;
    int n_interface() const;

    // (N v)_f for every wall, v on the device (n_vertices), the result to the host (n_walls doubles).
    void apply_N(const double3* d_v, double* h_Nv) const;
    // (N^T J)_i for every free vertex (0 off the interface set), J on the host (n_walls), the result on the device (n_free).
    void apply_NT(const double* h_J, double3* d_out) const;
    // K_t of every wall triangle from beta (host, n_walls); keeps beta on the device for assemble_g.
    void assemble_K(const double* h_beta);
    // g_t of every wall triangle from nu_hat (host, n_walls) and assemble_K's beta.
    void assemble_g(const double* h_nu_hat);

    // ---- S7 D2 (the plan's Task 16): the same operators on device inputs, nothing synchronising ----
    // build's kernels fed from the device wall list (walls_device(): walls()'s bytes, n on the host): the per-wall host loop and its
    // uploads become one gather kernel; the counts stay on the device (d_counts()), every kernel over the wall triangles launches over
    // its bound (min(n_walls, sheet triangles)) and returns past the device count, and the normals stay on the device (d_wall_normals()).
    // A wall whose triangle is not a sheet triangle is skipped by every kernel and its index (the first such) goes to d_counts()[2]:
    // the driver throws build's message at the step's end. The scans' temporaries come from arena (a cs::DeviceArena, nullptr: thrust's
    // own, which allocate and synchronise). The counts are copied to a pinned mirror on the legacy stream with an event behind them
    // (counts_host).
    void build_device(const DeviceWallList& walls, const cs::real3* d_x, const uint8_t* d_known, cs::DeviceArena* arena);
    // (N v)_f into d_Nv (n_walls doubles, device); (N^T J)_i from d_J (n_walls, device) into d_out (n_free); K_t from d_beta (kept by
    // pointer for assemble_g_device: valid until the step's last sweep); g_t from d_nu_hat. The four calls without their copies.
    void apply_N_device(const double3* d_v, double* d_Nv) const;
    void apply_NT_device(const double* d_J, double3* d_out) const;
    void assemble_K_device(const double* d_beta);
    void assemble_g_device(const double* d_nu_hat);
    // [0] the wall triangles, [1] the interface vertices, [2] the first wall outside the sheet's triangles (0x7FFFFFFF: none) of the
    // last build_device (device; read with the step's readback)
    const int* d_counts() const;
    // d_counts()[k] from its pinned mirror: waits for build_device's copy (an event query, a cudaEventSynchronize only when the stream
    // has not passed it yet, which a shell solve between the build and this call makes the exception)
    int counts_host(int k) const;
    // n_f per wall on the device (n_walls double3): the ledger's kernels (S7 Task 17, Task 16's review M-4: the CSR's bound and the
    // walls' triangle accessors, which nothing called, removed)
    const double3* d_wall_normals() const;

    // The wall triangles, device: global vertex ids, unit normals at x^n, K_t (6 reals each: K00 K01 K02 K11 K12 K22 over
    // the vertex slots), g_t (3 reals each), and each one's index in the sheet's triangle list.
    const int3* d_wall_triangle_ids() const;
    const cs::real3* d_wall_triangle_normals() const;
    const cs::real* d_K() const;
    const cs::real* d_g() const;
    const int* d_wall_triangle_sheet_index() const;
    // 1 for the free vertices of the interface set (device, n_free).
    const uint8_t* d_interface() const;
    // n_f per wall on the host, 3 doubles per wall (the ledger's mom_tan).
    const std::vector<double>& wall_normals() const;

    // The CSRs on the device, for tests: rows + 1 pointers; the vertex rows (the free vertices) hold (wall, slot) pairs, the
    // triangle rows (the sheet's triangles) walls (slot null); every row sorted by wall, the canonical gather order.
    struct Csr {
        int rows = 0;
        const int* ptr = nullptr;
        const int* wall = nullptr;
        const unsigned char* slot = nullptr;
    };
    Csr vertex_csr() const;
    Csr triangle_csr() const;

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace couple
