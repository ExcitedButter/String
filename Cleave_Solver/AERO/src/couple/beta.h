#pragma once
// The penalty beta of the coupled step (S3 §4.4, P8; CM §8), per wall, fixed within a step:
//
//     m_f = sigma_s(t_f) A_f max(|tau_f|, tau_min)          the sheet mass the wall stands for (CM §8.1), sigma_s = density x
//                                                          thickness of the wall triangle's material, times the triangle's
//                                                          mass_scale factor if its body has one (S5 Task 2)
//     R0 sheet_mass     beta_f = m_f                        (the default)
//     R1 scaled         beta_f = alpha m_f
//     R2 sum            beta_f = m_f + m_a,f
//     R3 geometric      beta_f = sqrt(m_f m_a,f), not below tau_min m_f (beta divides: a probe can give m_a,f = 0)
//     R4 contact_aware  beta_f = m_f + m_a,f on a wall whose triangle has an active contact pair or a known vertex, else m_f
//
// A wall without an added-mass estimate (before the first probe, new since the last one, or on a triangle whose walls were all
// on a pocket side at it) takes m_a,f = m_f in R2-R4, the sheet's own mass: R2 and R4 give it 2 m_f, R3 m_f.
//
// |tau_f| is clamped below at tau_min wherever tau or beta divides (CM §8.1): in m_f, so beta > 0 for a wall of area > 0, and in
// J_c / tau (the ledger's mom_tan). The added mass m_a,f comes from the air's probe and is carried per triangle between probes
// (S3 §4.4): at a probe m_a,t = sum_{f in t} m_a,f; at the other steps m_a,f = m_a,t m_f / sum_{f' in t} m_f', so that the
// rebuilt wall list of every step has a value. A triangle has an estimate when it had walls at the last probe and one of them
// had a value (the probe's, or a pocket_side wall's carried one).
#include "couple/air_model.h"
#include <cstdint>
#include <string>
#include <vector>

namespace couple {

enum class BetaRule : int { SheetMass = 0, Scaled = 1, Sum = 2, Geometric = 3, ContactAware = 4 };   // the ledger's beta_rule code

// "sheet_mass" | "scaled" | "sum" | "geometric" | "contact_aware"; throws std::invalid_argument otherwise
BetaRule beta_rule_from_name(const std::string& name);
const char* beta_rule_name(BetaRule rule);

// max(|tau|, tau_min), and the same with the sign of tau (+ for tau = 0)
double clamped_abs_tau(double tau, double tau_min);
double clamped_tau(double tau, double tau_min);

// m_f for every wall; sigma_tri: sigma_s per sheet triangle (kg/m^2). Throws std::invalid_argument for a wall whose m_f is not
// finite and > 0 (an area <= 0, a triangle outside sigma_tri).
void wall_sheet_mass(const Wall* walls, int n, const std::vector<double>& sigma_tri, double tau_min, double* m_f);

// beta_f for every wall by the rule. m_a may be null for R0 and R1; has_m_a (1 where the wall has an estimate; null: every wall)
// makes R2-R4 take m_f where it is 0; contact_tri (per sheet triangle, 1 = an active contact pair or a known vertex) is read by
// R4 only.
void wall_beta(BetaRule rule, double alpha, double tau_min, const Wall* walls, int n, const double* m_f, const double* m_a,
               const uint8_t* has_m_a, const std::vector<uint8_t>& contact_tri, double* beta);

// The added mass carried per sheet triangle between probes (S3 §4.4).
class AddedMassCarry {
public:
    explicit AddedMassCarry(int n_triangles);
    // m_a,f = m_a,t m_f / sum_{f' in t} m_f' and has_m_a[f] = 1 on the walls of a triangle with an estimate; m_a,f = 0 and
    // has_m_a[f] = 0 on the others.
    void spread(const Wall* walls, int n, const double* m_f, double* m_a, uint8_t* has_m_a) const;
    // At a probe: m_a,f is the probe's (an estimate), except on a pocket_side wall (the air masks it there), which keeps what
    // spread() gives it; then m_a,t = sum_{f in t} m_a,f for every triangle, which has an estimate when one of its walls has
    // (a triangle without walls has none). m_a and has_m_a hold the values in force.
    void fold(const Wall* walls, int n, const double* m_f, const double* m_a_probe, double* m_a, uint8_t* has_m_a);
    const std::vector<double>& per_triangle() const { return m_a_tri_; }
    const std::vector<uint8_t>& has_estimate() const { return has_tri_; }

private:
    std::vector<double> m_a_tri_;
    std::vector<uint8_t> has_tri_;
};

// ---- S7 D1 (the plan's Task 16): the same on device arrays, kernels on the legacy default stream, nothing synchronising ----
// Each kernel is the host loop's statement on one wall (or one triangle), in the host's operand order: std::max(a, b) written
// (a < b) ? b : a, the products and quotients with __dmul_rn / __ddiv_rn, so that the values are the host's bit for bit.

// wall_sheet_mass on the device wall list: d_m_f per wall from d_sigma_tri (n_tri, the sheet's sigma_s); a wall whose triangle is not
// in [0, n_tri) or whose m_f is not finite and > 0 is refused by its index into *d_error_wall (atomicMin: the first such wall; the
// caller sets it to 0x7FFFFFFF before), and the driver throws wall_sheet_mass's message at the step's end (A2's rule)
void wall_sheet_mass_device(const Wall* d_walls, int n, const double* d_sigma_tri, int n_tri, double tau_min, double* d_m_f,
                            int* d_error_wall);
// wall_beta on device arrays; d_contact_tri (n_tri flags, R4 only; nullptr: none flagged)
void wall_beta_device(BetaRule rule, double alpha, double tau_min, const Wall* d_walls, int n, const double* d_m_f, const double* d_m_a,
                      const uint8_t* d_has_m_a, const uint8_t* d_contact_tri, int n_tri, double* d_beta);
// The added-mass carry's state on the device (the driver's arrays: per sheet triangle m_a,t and its has-estimate flag) and the walls
// of each triangle: WallOps' triangle -> wall CSR (WallOps::triangle_csr(), rows sorted by wall index: the host loops' order)
struct CarryDevice {
    int n_tri = 0;
    double* m_a_tri = nullptr;
    uint8_t* has_tri = nullptr;
};
struct TriangleWalls {
    int n_tri = 0;
    const int* ptr = nullptr;    // n_tri + 1
    const int* wall = nullptr;
};
// AddedMassCarry::spread and fold on the device: the per-triangle sums sum_t += m_f[f] and m_a,t += m_a[f] in wall order, one
// thread a triangle over its row, as the host's loops (a wall outside every row, a refused one, keeps m_a = 0 and has_m_a = 0)
void carry_spread_device(const CarryDevice& carry, const TriangleWalls& rows, int n, const double* d_m_f, double* d_m_a,
                         uint8_t* d_has_m_a);
void carry_fold_device(CarryDevice& carry, const TriangleWalls& rows, const Wall* d_walls, int n, const double* d_m_f,
                       const double* d_m_a_probe, double* d_m_a, uint8_t* d_has_m_a);

}  // namespace couple
