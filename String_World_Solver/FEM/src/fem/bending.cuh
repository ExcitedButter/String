#pragma once
// Discrete-shell bending of cloth bodies (math spec §3.7, implementation spec §6.4b), in the
// Gauss-Newton form: E_h = k_b (|e|/h) (theta - theta_ref)^2 per interior edge, gradient
// c_h (theta - theta_ref) grad theta and Hessian c_h grad theta grad theta^T with
// c_h = 2 k_b |e| / h, which is PSD and rank one. It therefore never touches the BSR matrix:
// like a contact pair (§6.5) it is applied matrix-free through a per-hinge scalar and a
// per-vertex gather over a static vertex->hinge incidence, and only its 3x3 diagonal blocks
// enter the block-Jacobi preconditioner. Everything the solver sees is scaled by h^2 like the
// rest of the elastic energy. Deterministic: fixed gather order, no atomics.
//
// Plastic bending (MS §3.7b): the reference angle of a hinge is theta_ref = theta_rest + theta_p,
// where theta_p is the fold the hinge keeps permanently. It is frozen during a step; after the
// step closes, plastic_update() applies the return map once on the committed positions (scalar
// representation: per hinge; tensor representation: per face, through a curvature tensor) and
// rewrites theta_ref. Without a plastic material theta_ref == theta_rest and nothing changes.
#include "core/typedef.cuh"
#include "fem/bending_spmv_view.cuh"
#include "core/device_buffer.cuh"
#include "scene/scene.h"
#include <vector>

namespace cs {

class BendingSystem {
public:
    // Extracts every interior edge of every cloth body whose material has k_bend > 0.
    explicit BendingSystem(const Scene& scene);
    ~BendingSystem();

    int n_hinges() const;
    bool empty() const { return n_hinges() == 0; }

    // Per-hinge theta and grad theta at x (once per Newton step, MS §3.7: the Gauss-Newton
    // Hessian is frozen at the linearization point like the contact slack).
    void cache(const real3* x);
    // sum_h h2 k_b (|e|/h) (theta(x) - theta_ref)^2, recomputing theta at x (line search).
    double energy(const real3* x, real h2);
    // The raw hinge sum (not scaled by h2) written to the device double at d_out, no host sync.
    void energy_to(const real3* x, double* d_out);
    // G_v += h2 c_h (theta_h - theta_ref) grad theta_{h,v} over free vertices, from the cache.
    void add_gradient(real h2, real3* G);
    // y_v += h2 sum_h c_h grad theta_{h,v} (sum_w grad theta_{h,w} . p_w), free vertices only.
    void spmv_add(real h2, const real3* p, real3* y, cudaStream_t stream = 0, const int* skip = nullptr) const;
    // POD view of the SpMV data for the fused CG kernel (IS §12.3 item 14).
    struct BendingSpmvView spmv_view(real h2) const;
    // diag_v (9 per free vertex, row-major) += h2 sum_h c_h grad theta_{h,v} grad theta_{h,v}^T.
    void add_diagonal_blocks(real h2, real* diag9) const;

    // ---- plasticity (MS §3.7b) ------------------------------------------------------------
    // True when at least one hinge belongs to a material with a "plastic" object.
    bool plastic() const;
    // The return map on the committed positions x of the step that just closed: updates the
    // plastic state (theta_p, alpha per hinge, or kappa_p, alpha per face) and theta_ref. One
    // call per step; the state is frozen in between.
    void plastic_update(const real3* x);
    // Hinges (scalar) or faces (tensor) that yielded in the last plastic_update().
    int last_yielded() const;
    // The plastic state as a flat row-major [rows, cols] array: scalar representation
    // rows = n_hinges (every hinge; elastic hinges hold zeros), cols = 2 (theta_p, alpha); tensor
    // representation rows = plastic faces, cols = 4 (kappa_11, kappa_12, kappa_22, alpha) in each
    // face's rest frame (IS §4.2). cols = 0 without plasticity.
    int plastic_state_rows() const;
    int plastic_state_cols() const;
    void plastic_state(std::vector<double>& flat) const;
    // Overwrites the plastic state (checkpoint restart); the array must be [rows, cols].
    void set_plastic_state(const std::vector<double>& flat, int rows, int cols);
    // Index files for tools: hinge (a, b, c, d) quadruples, 4 per hinge in hinge order, and the
    // plastic faces' vertex triples (global ids, 3 per face; empty for the scalar representation).
    const std::vector<int>& hinge_vertices() const;
    const std::vector<int>& plastic_face_vertices() const;

private:
    struct Impl;
    Impl* impl_;
};

}  // namespace cs
