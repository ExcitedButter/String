// beta.cu - the penalty beta of the coupled step and the per-triangle added-mass carry; see beta.h.
#include "couple/beta.h"
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace couple {

BetaRule beta_rule_from_name(const std::string& name) {
    if (name == "sheet_mass") return BetaRule::SheetMass;
    if (name == "scaled") return BetaRule::Scaled;
    if (name == "sum") return BetaRule::Sum;
    if (name == "geometric") return BetaRule::Geometric;
    if (name == "contact_aware") return BetaRule::ContactAware;
    throw std::invalid_argument("unknown beta rule '" + name + "' (sheet_mass, scaled, sum, geometric, contact_aware)");
}

const char* beta_rule_name(BetaRule rule) {
    switch (rule) {
        case BetaRule::SheetMass: return "sheet_mass";
        case BetaRule::Scaled: return "scaled";
        case BetaRule::Sum: return "sum";
        case BetaRule::Geometric: return "geometric";
        case BetaRule::ContactAware: return "contact_aware";
    }
    return "?";
}

double clamped_abs_tau(double tau, double tau_min) { return std::max(std::fabs(tau), tau_min); }

double clamped_tau(double tau, double tau_min) { return tau < 0.0 ? -clamped_abs_tau(tau, tau_min) : clamped_abs_tau(tau, tau_min); }

void wall_sheet_mass(const Wall* walls, int n, const std::vector<double>& sigma_tri, double tau_min, double* m_f) {
    for (int f = 0; f < n; ++f) {
        const Wall& w = walls[f];
        if (w.triangle < 0 || size_t(w.triangle) >= sigma_tri.size())
            throw std::invalid_argument("wall_sheet_mass: wall " + std::to_string(f) + " has no sheet triangle");
        const double m = sigma_tri[size_t(w.triangle)] * w.area * clamped_abs_tau(w.tau, tau_min);
        if (!(m > 0.0) || !std::isfinite(m))
            throw std::invalid_argument("wall_sheet_mass: wall " + std::to_string(f) + " has m_f = " + std::to_string(m) +
                                        " (area " + std::to_string(w.area) + ", tau " + std::to_string(w.tau) + ")");
        m_f[f] = m;
    }
}

void wall_beta(BetaRule rule, double alpha, double tau_min, const Wall* walls, int n, const double* m_f, const double* m_a,
               const uint8_t* has_m_a, const std::vector<uint8_t>& contact_tri, double* beta) {
    const bool needs_m_a = rule == BetaRule::Sum || rule == BetaRule::Geometric || rule == BetaRule::ContactAware;
    if (needs_m_a && n > 0 && m_a == nullptr) throw std::invalid_argument("wall_beta: the rule needs the added mass m_a");
    for (int f = 0; f < n; ++f) {
        // the added mass the rule uses: the estimate, or the sheet's own mass where the wall has none
        const double ma = !needs_m_a ? 0.0 : ((has_m_a == nullptr || has_m_a[f]) ? m_a[f] : m_f[f]);
        double b = m_f[f];
        switch (rule) {
            case BetaRule::SheetMass: break;
            case BetaRule::Scaled: b = alpha * m_f[f]; break;
            case BetaRule::Sum: b = m_f[f] + ma; break;
            case BetaRule::Geometric: b = std::max(std::sqrt(m_f[f] * ma), tau_min * m_f[f]); break;
            case BetaRule::ContactAware: {
                const int t = walls[f].triangle;
                const bool flagged = t >= 0 && size_t(t) < contact_tri.size() && contact_tri[size_t(t)] != 0;
                if (flagged) b = m_f[f] + ma;
                break;
            }
        }
        beta[f] = b;
    }
}

AddedMassCarry::AddedMassCarry(int n_triangles)
    : m_a_tri_(size_t(std::max(n_triangles, 0)), 0.0), has_tri_(size_t(std::max(n_triangles, 0)), 0) {}

void AddedMassCarry::spread(const Wall* walls, int n, const double* m_f, double* m_a, uint8_t* has_m_a) const {
    std::vector<double> sum(m_a_tri_.size(), 0.0);
    for (int f = 0; f < n; ++f) sum[size_t(walls[f].triangle)] += m_f[f];
    for (int f = 0; f < n; ++f) {
        const size_t t = size_t(walls[f].triangle);
        const bool has = has_tri_[t] != 0 && sum[t] > 0.0;
        m_a[f] = has ? m_a_tri_[t] * m_f[f] / sum[t] : 0.0;
        has_m_a[f] = has ? 1 : 0;
    }
}

void AddedMassCarry::fold(const Wall* walls, int n, const double* m_f, const double* m_a_probe, double* m_a, uint8_t* has_m_a) {
    spread(walls, n, m_f, m_a, has_m_a);   // the carried values and flags, which the pocket walls keep
    for (int f = 0; f < n; ++f)
        if (walls[f].pocket_side == 0) {
            m_a[f] = m_a_probe[f];
            has_m_a[f] = 1;
        }
    std::fill(m_a_tri_.begin(), m_a_tri_.end(), 0.0);
    std::fill(has_tri_.begin(), has_tri_.end(), uint8_t(0));
    for (int f = 0; f < n; ++f) {
        const size_t t = size_t(walls[f].triangle);
        m_a_tri_[t] += m_a[f];
        if (has_m_a[f]) has_tri_[t] = 1;
    }
}

}  // namespace couple

// ---- S7 D1 (the plan's Task 16): the device versions (beta.h) ----
namespace couple {

namespace {

constexpr int kBetaBlock = 256;
inline unsigned beta_grid(int n) { return unsigned(std::max(1, (n + kBetaBlock - 1) / kBetaBlock)); }

void check_launch(const char* what) {
    const cudaError_t e = cudaGetLastError();
    if (e != cudaSuccess) throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(e));
}

// wall_sheet_mass's statement: m = sigma_s(t) A max(|tau|, tau_min), refused where not finite and > 0 or without a sheet triangle
__global__ void k_wall_sheet_mass(int n, const Wall* __restrict__ walls, const double* __restrict__ sigma_tri, int n_tri, double tau_min,
                                  double* __restrict__ m_f, int* __restrict__ error_wall) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= n) return;
    const Wall& w = walls[f];
    if (w.triangle < 0 || w.triangle >= n_tri) {
        m_f[f] = 0.0;
        atomicMin(error_wall, f);
        return;
    }
    const double a = fabs(w.tau);
    const double cat = (a < tau_min) ? tau_min : a;   // clamped_abs_tau: std::max(|tau|, tau_min)
    const double m = __dmul_rn(__dmul_rn(sigma_tri[w.triangle], w.area), cat);
    m_f[f] = m;
    if (!(m > 0.0) || !isfinite(m)) atomicMin(error_wall, f);
}

// wall_beta's switch per wall
__global__ void k_wall_beta(int n, int rule, double alpha, double tau_min, const Wall* __restrict__ walls, const double* __restrict__ m_f,
                            const double* __restrict__ m_a, const uint8_t* __restrict__ has_m_a, const uint8_t* __restrict__ contact_tri,
                            int n_tri, double* __restrict__ beta) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= n) return;
    const bool needs_m_a = rule == int(BetaRule::Sum) || rule == int(BetaRule::Geometric) || rule == int(BetaRule::ContactAware);
    const double mf = m_f[f];
    const double ma = !needs_m_a ? 0.0 : ((has_m_a == nullptr || has_m_a[f]) ? m_a[f] : mf);
    double b = mf;
    switch (rule) {
        case int(BetaRule::SheetMass): break;
        case int(BetaRule::Scaled): b = __dmul_rn(alpha, mf); break;
        case int(BetaRule::Sum): b = __dadd_rn(mf, ma); break;
        case int(BetaRule::Geometric): {
            const double g = sqrt(__dmul_rn(mf, ma)), floor_ = __dmul_rn(tau_min, mf);
            b = (g < floor_) ? floor_ : g;   // std::max(sqrt(m_f m_a), tau_min m_f)
            break;
        }
        case int(BetaRule::ContactAware): {
            const int t = walls[f].triangle;
            const bool flagged = contact_tri != nullptr && t >= 0 && t < n_tri && contact_tri[t] != 0;
            if (flagged) b = __dadd_rn(mf, ma);
            break;
        }
        default: break;
    }
    beta[f] = b;
}

// AddedMassCarry::spread on one triangle's row: sum_t = sum of m_f in wall order, then each wall's m_a,t m_f / sum_t
__global__ void k_carry_spread(int n_tri, const int* __restrict__ ptr, const int* __restrict__ wall, const double* __restrict__ m_f,
                               const double* __restrict__ m_a_tri, const uint8_t* __restrict__ has_tri, double* __restrict__ m_a,
                               uint8_t* __restrict__ has_m_a) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n_tri) return;
    const int b = ptr[t], e = ptr[t + 1];
    if (b == e) return;
    double sum = 0.0;
    for (int k = b; k < e; ++k) sum = __dadd_rn(sum, m_f[wall[k]]);
    const bool has = has_tri[t] != 0 && sum > 0.0;
    for (int k = b; k < e; ++k) {
        const int f = wall[k];
        m_a[f] = has ? __ddiv_rn(__dmul_rn(m_a_tri[t], m_f[f]), sum) : 0.0;
        has_m_a[f] = has ? 1 : 0;
    }
}

// AddedMassCarry::fold's second statement: the probe's value on every wall not on a pocket side
__global__ void k_carry_take_probe(int n, const Wall* __restrict__ walls, const double* __restrict__ m_a_probe, double* __restrict__ m_a,
                                   uint8_t* __restrict__ has_m_a) {
    const int f = blockIdx.x * blockDim.x + threadIdx.x;
    if (f >= n || walls[f].pocket_side != 0) return;
    m_a[f] = m_a_probe[f];
    has_m_a[f] = 1;
}

// AddedMassCarry::fold's per-triangle sums: m_a,t = sum of m_a in wall order, an estimate when one wall has one (0 and none without walls)
__global__ void k_carry_fold(int n_tri, const int* __restrict__ ptr, const int* __restrict__ wall, const double* __restrict__ m_a,
                             const uint8_t* __restrict__ has_m_a, double* __restrict__ m_a_tri, uint8_t* __restrict__ has_tri) {
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n_tri) return;
    double sum = 0.0;
    uint8_t has = 0;
    for (int k = ptr[t]; k < ptr[t + 1]; ++k) {
        const int f = wall[k];
        sum = __dadd_rn(sum, m_a[f]);
        if (has_m_a[f]) has = 1;
    }
    m_a_tri[t] = sum;
    has_tri[t] = has;
}

}  // namespace

void wall_sheet_mass_device(const Wall* d_walls, int n, const double* d_sigma_tri, int n_tri, double tau_min, double* d_m_f,
                            int* d_error_wall) {
    if (n <= 0) return;
    k_wall_sheet_mass<<<beta_grid(n), kBetaBlock>>>(n, d_walls, d_sigma_tri, n_tri, tau_min, d_m_f, d_error_wall);
    check_launch("wall_sheet_mass_device");
}

void wall_beta_device(BetaRule rule, double alpha, double tau_min, const Wall* d_walls, int n, const double* d_m_f, const double* d_m_a,
                      const uint8_t* d_has_m_a, const uint8_t* d_contact_tri, int n_tri, double* d_beta) {
    const bool needs_m_a = rule == BetaRule::Sum || rule == BetaRule::Geometric || rule == BetaRule::ContactAware;
    if (needs_m_a && n > 0 && d_m_a == nullptr) throw std::invalid_argument("wall_beta: the rule needs the added mass m_a");
    if (n <= 0) return;
    k_wall_beta<<<beta_grid(n), kBetaBlock>>>(n, int(rule), alpha, tau_min, d_walls, d_m_f, d_m_a, d_has_m_a, d_contact_tri, n_tri, d_beta);
    check_launch("wall_beta_device");
}

void carry_spread_device(const CarryDevice& carry, const TriangleWalls& rows, int n, const double* d_m_f, double* d_m_a,
                         uint8_t* d_has_m_a) {
    if (n <= 0) return;
    // a wall in no row (refused by WallOps::build_device) keeps 0 and no estimate
    if (cudaMemsetAsync(d_m_a, 0, sizeof(double) * size_t(n), 0) != cudaSuccess ||
        cudaMemsetAsync(d_has_m_a, 0, size_t(n), 0) != cudaSuccess)
        check_launch("carry_spread_device: the memsets");
    k_carry_spread<<<beta_grid(rows.n_tri), kBetaBlock>>>(rows.n_tri, rows.ptr, rows.wall, d_m_f, carry.m_a_tri, carry.has_tri, d_m_a,
                                                         d_has_m_a);
    check_launch("carry_spread_device");
}

void carry_fold_device(CarryDevice& carry, const TriangleWalls& rows, const Wall* d_walls, int n, const double* d_m_f,
                       const double* d_m_a_probe, double* d_m_a, uint8_t* d_has_m_a) {
    carry_spread_device(carry, rows, n, d_m_f, d_m_a, d_has_m_a);   // the carried values and flags, which the pocket walls keep
    if (n > 0) {
        k_carry_take_probe<<<beta_grid(n), kBetaBlock>>>(n, d_walls, d_m_a_probe, d_m_a, d_has_m_a);
        check_launch("carry_fold_device: the probe's values");
    }
    k_carry_fold<<<beta_grid(rows.n_tri), kBetaBlock>>>(rows.n_tri, rows.ptr, rows.wall, d_m_a, d_has_m_a, carry.m_a_tri, carry.has_tri);
    check_launch("carry_fold_device");
}

}  // namespace couple
