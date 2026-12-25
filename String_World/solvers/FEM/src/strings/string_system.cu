// Vibrating strings: see string_system.cuh and doc/strings.md.
#include "strings/string_system.cuh"
#include "core/cuda_check.h"
#include "core/log.h"
#include "gpu/scene_buffers.cuh"   // to_real3
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <stdexcept>
#include <vector>

namespace cs {

namespace {

constexpr int kBlock = 256;   // one thread per node; a string has at most kBlock nodes

struct StringParams {
    int first, n;              // node range
    int group_first;           // first broad-phase group of this string
    int K, m_audio;            // fine steps per solver step, fine steps per audio sample
    real dt;                   // fine step
    real h0, hs;               // unstretched and stretched (tuned) segment length
    real EA, EI, m;            // axial stiffness, bending stiffness, node mass
    real sigma0, sigma1;       // loss coefficients (Bilbao: 2 sigma0 u_t, 2 sigma1 u_txx)
    real r_eff;                // contact radius (string radius + offset)
    real c_damp;               // contact normal damping (N s/m)
    real3 p0, u;               // soundboard end, unit direction toward the neck (the rest line)
    real3 pick, pick2;         // unit pickup directions of the bridge force: the soundboard normal, and u x pick (out of the string plane)
};

struct ContactParams {
    real k;        // penalty stiffness (N/m)
    real mu;       // Coulomb coefficient
    real eps_v;    // friction regularisation velocity (m/s)
    int every;     // fine steps between contact evaluations (the force is held in between)
};

struct Group {
    int first, count;   // node range
};

struct Box {
    real3 lo, hi;
};

__device__ __forceinline__ real3 lerp3(const real3& a, const real3& b, real s) { return a + s * (b - a); }

// Ericson, Real-Time Collision Detection 5.1.5: the point of triangle abc closest to p.
__device__ real3 closest_point_triangle(const real3& p, const real3& a, const real3& b, const real3& c)
{
    const real3 ab = b - a, ac = c - a, ap = p - a;
    const real d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) return a;
    const real3 bp = p - b;
    const real d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0 && d4 <= d3) return b;
    const real vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + (d1 / (d1 - d3)) * ab;
    const real3 cp = p - c;
    const real d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) return c;
    const real vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + (d2 / (d2 - d6)) * ac;
    const real va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
    const real denom = real(1) / (va + vb + vc);
    return a + (vb * denom) * ab + (vc * denom) * ac;
}

// Bounding box of every group's nodes, grown by the margin (the nodes' and the colliders' motion within the step).
__global__ void k_group_boxes(int n_groups, const Group* __restrict__ groups, const real3* __restrict__ x, real margin,
                              Box* __restrict__ boxes)
{
    const int g = blockIdx.x * blockDim.x + threadIdx.x;
    if (g >= n_groups) return;
    const Group G = groups[g];
    real3 lo = x[G.first], hi = lo;
    for (int i = 1; i < G.count; ++i) {
        const real3 p = x[G.first + i];
        lo = make_real3(fmin(lo.x, p.x), fmin(lo.y, p.y), fmin(lo.z, p.z));
        hi = make_real3(fmax(hi.x, p.x), fmax(hi.y, p.y), fmax(hi.z, p.z));
    }
    const real3 m = make_real3(margin, margin, margin);
    boxes[g] = Box{lo - m, hi + m};
}

// Broad phase: one thread per collider triangle; its box swept from the start to the end of the step is tested
// against every group's box and appended to the overlapping groups' candidate lists (the order of a list is
// arbitrary; the narrow phase takes the nearest triangle with the smallest index as tie-break, so the result
// does not depend on it).
__global__ void k_broadphase(int n_tris, const int3* __restrict__ tris, const real3* __restrict__ xc0,
                             const real3* __restrict__ xc1, int n_groups, const Box* __restrict__ boxes, int cap,
                             int* __restrict__ cand, float4* __restrict__ cand_sphere, int* __restrict__ count)
{
    const int t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= n_tris) return;
    const int3 T = tris[t];
    real3 lo = xc0[T.x], hi = lo;
    const real3 pts[5] = {xc0[T.y], xc0[T.z], xc1[T.x], xc1[T.y], xc1[T.z]};
    for (int k = 0; k < 5; ++k) {
        lo = make_real3(fmin(lo.x, pts[k].x), fmin(lo.y, pts[k].y), fmin(lo.z, pts[k].z));
        hi = make_real3(fmax(hi.x, pts[k].x), fmax(hi.y, pts[k].y), fmax(hi.z, pts[k].z));
    }
    // the swept triangle's bounding sphere: the narrow phase rejects a (node, triangle) pair by it before any load
    const real3 c = real(0.5) * (lo + hi);
    const float4 sph = make_float4(float(c.x), float(c.y), float(c.z), float(real(0.5) * length(hi - lo)));
    for (int g = 0; g < n_groups; ++g) {
        const Box B = boxes[g];
        if (hi.x < B.lo.x || lo.x > B.hi.x || hi.y < B.lo.y || lo.y > B.hi.y || hi.z < B.lo.z || lo.z > B.hi.z) continue;
        const int j = atomicAdd(&count[g], 1);
        if (j < cap) {
            cand[g * cap + j] = t;
            cand_sphere[g * cap + j] = sph;
        }
    }
}

// The fine-stepped integrator: one block per string, one thread per node, the nodes in shared memory.
// Symplectic Euler: v += dt a(x, v), x += dt v, the ends fixed. Per fine step: stretching, bending (simply
// supported ends: the ghost node mirrors the end), the two loss terms, gravity, and the contact force
// against the candidate triangles of the node's group, interpolated to the fine step's time.
// Ordered key of a candidate: the (non-negative) float distance's bits above the triangle index, so the smallest key
// is the nearest triangle with the smallest index as tie-break.
__device__ __forceinline__ unsigned long long pair_key(real d2, int t)
{
    return (static_cast<unsigned long long>(__float_as_uint(float(d2))) << 32) | static_cast<unsigned int>(t);
}

__global__ void __launch_bounds__(kBlock) k_string_step(const StringParams* __restrict__ P, real3* __restrict__ gx,
                                                        real3* __restrict__ gv, const int3* __restrict__ tris,
                                                        const real3* __restrict__ xc0, const real3* __restrict__ xc1,
                                                        real inv_h, const int* __restrict__ cand,
                                                        const float4* __restrict__ cand_sphere,
                                                        const int* __restrict__ count, int cap, int group_nodes,
                                                        ContactParams cp, real3 grav, float* __restrict__ audio,
                                                        int n_strings, real* __restrict__ amp_out,
                                                        int* __restrict__ contact_out)
{
    __shared__ real3 sx[kBlock], sv[kBlock], sfc[kBlock];
    __shared__ real s_red[kBlock];
    __shared__ int s_off[kBlock + 1];              // exclusive prefix of the nodes' candidate counts (pair ranges)
    __shared__ unsigned long long s_best[kBlock];  // per node: the nearest candidate of the current contact pass
    __shared__ int s_flag;
    const StringParams S = P[blockIdx.x];
    const int i = threadIdx.x;
    const bool mine = i < S.n;
    if (mine) {
        sx[i] = gx[S.first + i];
        sv[i] = gv[S.first + i];
        sfc[i] = make_real3(real(0), real(0), real(0));
    }
    if (i == 0) s_flag = 0;
    const bool interior = mine && i > 0 && i < S.n - 1;
    const int g = S.group_first + (mine ? i / group_nodes : 0);
    const int nc = (interior && cap > 0) ? min(count[g], cap) : 0;
    // the (node, candidate) pairs of this string, numbered consecutively: pair p belongs to the node whose range holds it
    s_off[i] = nc;
    __syncthreads();
    for (int stride = 1; stride < kBlock; stride <<= 1) {   // inclusive scan (Hillis-Steele)
        const int add = (i >= stride) ? s_off[i - stride] : 0;
        __syncthreads();
        s_off[i] += add;
        __syncthreads();
    }
    const int pair_end = s_off[i];
    const int pair_begin = pair_end - nc;
    if (i == kBlock - 1) s_off[kBlock] = s_off[kBlock - 1];
    __syncthreads();
    const int n_pairs = s_off[kBlock - 1];
    const real inv_h0 = real(1) / S.h0;
    const real inv_hs2 = real(1) / (S.hs * S.hs);
    const real inv_hs3 = inv_hs2 / S.hs;
    const real inv_m = real(1) / S.m;
    const real dt = S.dt;
    const int last = S.n - 1;
    real my_amp2 = real(0);
    bool touched = false;
    real acc = real(0), acc2 = real(0);
    int sample = 0;
    __syncthreads();
    for (int k = 0; k < S.K; ++k) {
        const real s = real(k + 1) / real(S.K);
        real3 a = make_real3(real(0), real(0), real(0));
        if (interior) {
            const real3 xm = sx[i - 1], x0 = sx[i], xp = sx[i + 1];
            // stretching: the exact axial force of both segments (T0 = EA (hs / h0 - 1) on the straight string)
            real3 d = xp - x0;
            real l = length(d);
            a = a + (S.EA * (l * inv_h0 - real(1)) / l) * d;
            d = x0 - xm;
            l = length(d);
            a = a - (S.EA * (l * inv_h0 - real(1)) / l) * d;
            // bending: -EI u_xxxx per unit length, times the segment length; simply supported ends
            const real3 xmm = (i >= 2) ? sx[i - 2] : (real(2) * sx[0] - sx[1]);
            const real3 xpp = (i + 2 <= last) ? sx[i + 2] : (real(2) * sx[last] - sx[last - 1]);
            a = a - (S.EI * inv_hs3) * (xmm - real(4) * xm + real(6) * x0 - real(4) * xp + xpp);
            // losses: 2 sigma0 u_t (constant Q with frequency), 2 sigma1 u_txx (growing with frequency squared)
            a = a + (real(-2) * S.sigma0 * S.m) * sv[i] +
                (real(2) * S.sigma1 * S.m * inv_hs2) * (sv[i - 1] - real(2) * sv[i] + sv[i + 1]);
            a = a + S.m * grav;
        }
        // contact (held between evaluations when every > 1): the (node, candidate) pairs are spread over the whole
        // block, the nearest candidate of every node found by an atomic min on an ordered key, then the node's own
        // thread evaluates the penalty and friction force against that triangle.
        if (n_pairs > 0 && (k % cp.every) == 0) {
            s_best[i] = ~0ull;
            __syncthreads();
            for (int p = i; p < n_pairs; p += kBlock) {
                int lo = 0, hi = kBlock - 1;   // the node whose [pair_begin, pair_end) holds p: first node with s_off > p
                while (lo < hi) {
                    const int mid = (lo + hi) >> 1;
                    if (s_off[mid] > p) hi = mid; else lo = mid + 1;
                }
                const int node = lo;
                const int gg = S.group_first + node / group_nodes;
                const int j = p - (s_off[node] - min(count[gg], cap));
                const real3 xn = sx[node];
                // the sphere test first: nearly every candidate of a group is nowhere near this node
                const float4 sph = cand_sphere[gg * cap + j];
                const real dxs = xn.x - real(sph.x), dys = xn.y - real(sph.y), dzs = xn.z - real(sph.z);
                const real reach = real(sph.w) + S.r_eff + real(1e-4);
                if (dxs * dxs + dys * dys + dzs * dzs > reach * reach) continue;
                const int t = cand[gg * cap + j];
                const int3 T = tris[t];
                const real3 pa = lerp3(xc0[T.x], xc1[T.x], s), pb = lerp3(xc0[T.y], xc1[T.y], s), pc = lerp3(xc0[T.z], xc1[T.z], s);
                const real3 dq = xn - closest_point_triangle(xn, pa, pb, pc);
                atomicMin(&s_best[node], pair_key(dot(dq, dq), t));
            }
            __syncthreads();
            if (nc > 0) {
                real3 fc = make_real3(real(0), real(0), real(0));
                const unsigned long long key = s_best[i];
                if (key != ~0ull) {
                    const int t = int(key & 0xffffffffull);
                    const int3 T = tris[t];
                    const real3 pa0 = xc0[T.x], pb0 = xc0[T.y], pc0 = xc0[T.z];
                    const real3 pa1 = xc1[T.x], pb1 = xc1[T.y], pc1 = xc1[T.z];
                    const real3 pa = lerp3(pa0, pa1, s), pb = lerp3(pb0, pb1, s), pc = lerp3(pc0, pc1, s);
                    const real3 x0 = sx[i];
                    const real3 q = closest_point_triangle(x0, pa, pb, pc);
                    const real dist = length(x0 - q);
                    // the penalty acts within the contact radius of the surface, away from the surface point: the colliders
                    // (hands) are unions of overlapping link meshes whose inner faces are not an inside/outside oracle, so
                    // no face normal decides a side; a node that tunnelled deeper than the contact radius feels nothing
                    // until the collider has passed (the penalty within the radius, 16 N at full depth, is several times
                    // any force the string can put on a node, so it does not happen)
                    const real gap = dist - S.r_eff;
                    if (gap < real(0)) {
                        real3 nrm;
                        if (dist > real(1e-12)) nrm = (x0 - q) / dist;
                        else {
                            const real3 n_face = cross(pb - pa, pc - pa);
                            const real ln = length(n_face);
                            nrm = ln > real(0) ? n_face / ln : make_real3(real(0), real(0), real(1));
                        }
                        const real3 vcol = ((pa1 - pa0) + (pb1 - pb0) + (pc1 - pc0)) * (inv_h / real(3));
                        const real3 vrel = sv[i] - vcol;
                        const real vn = dot(vrel, nrm);
                        real fn = cp.k * (-gap) - S.c_damp * vn;
                        if (fn < real(0)) fn = real(0);
                        const real3 vt = vrel - vn * nrm;
                        const real3 ft = (-cp.mu * fn / sqrt(dot(vt, vt) + cp.eps_v * cp.eps_v)) * vt;
                        fc = fn * nrm + ft;
                        touched = true;
                    }
                }
                sfc[i] = fc;
            }
        }
        if (interior) a = (a + sfc[i]) * inv_m;
        // the bridge force: what the first segment pulls its soundboard anchor with, along the two pickup directions
        if (i == 0 && S.m_audio > 0) {
            const real3 d = sx[1] - sx[0];
            const real l = length(d);
            const real3 F = (S.EA * (l * inv_h0 - real(1)) / l) * d;
            acc += dot(F, S.pick);
            acc2 += dot(F, S.pick2);
            if ((k + 1) % S.m_audio == 0) {
                audio[2 * (sample * n_strings + blockIdx.x)] = float(acc / real(S.m_audio));
                audio[2 * (sample * n_strings + blockIdx.x) + 1] = float(acc2 / real(S.m_audio));
                acc = acc2 = real(0);
                ++sample;
            }
        }
        __syncthreads();
        if (interior) {
            const real3 v = sv[i] + dt * a;
            const real3 x = sx[i] + dt * v;
            sv[i] = v;
            sx[i] = x;
            const real3 r = x - S.p0;
            const real3 perp = r - dot(r, S.u) * S.u;
            my_amp2 = fmax(my_amp2, dot(perp, perp));
        }
        __syncthreads();
    }
    if (mine) {
        gx[S.first + i] = sx[i];
        gv[S.first + i] = sv[i];
    }
    s_red[i] = mine ? my_amp2 : real(0);
    if (touched) s_flag = 1;
    __syncthreads();
    for (int stride = kBlock / 2; stride > 0; stride >>= 1) {
        if (i < stride) s_red[i] = fmax(s_red[i], s_red[i + stride]);
        __syncthreads();
    }
    if (i == 0) {
        amp_out[blockIdx.x] = sqrt(s_red[0]);
        contact_out[blockIdx.x] = s_flag;
    }
}

inline unsigned grid_for(int n, int block = 256) { return unsigned(std::max(1, (n + block - 1) / block)); }

}  // namespace

struct StringSystem::Impl {
    StringsDesc desc;
    double h = 0.0;
    std::vector<StringInfo> info;
    std::vector<StringParams> params_h;
    std::vector<Group> groups_h;
    int n_nodes = 0, n_groups = 0, n_tris = 0;
    int samples_per_step = 1;
    int cap = 0;   // candidate triangles per group (grows when a list overflows)

    DeviceArray<StringParams> params;
    DeviceArray<Group> groups;
    DeviceArray<Box> boxes;
    DeviceArray<real3> x, v;
    DeviceArray<int3> tris;
    DeviceArray<int> cand, count;
    DeviceArray<float4> cand_sphere;
    DeviceArray<float> audio;
    DeviceArray<real> amp;
    DeviceArray<int> contact;

    std::vector<float> audio_h;
    std::vector<int> count_h, contact_h;
    std::vector<real> amp_h;
    int last_contact = 0, last_overflow = 0;
    double last_amp = 0.0;
    ContactParams cp{};
    real3 gravity{};
};

StringSystem::StringSystem(const Scene& scene, const StringsDesc& desc, double h) : impl_(new Impl)
{
    Impl& m = *impl_;
    m.desc = desc;
    m.h = h;
    using json = nlohmann::json;
    json j;
    {
        std::ifstream in(desc.file);
        if (!in) throw std::runtime_error("strings.file: cannot open '" + desc.file + "'");
        try {
            j = json::parse(in, nullptr, true, true);
        } catch (const json::parse_error& e) {
            throw std::runtime_error("strings.file: " + desc.file + ": " + e.what());
        }
    }
    if (!j.is_object() || !j.contains("strings") || !j["strings"].is_array() || j["strings"].empty())
        throw std::runtime_error("strings.file: " + desc.file + " must hold a non-empty array 'strings'");

    // ---- audio sampling: the fine steps of a string are a multiple of the samples per solver step ----
    m.samples_per_step = desc.audio.rate > 0 ? std::max(1, int(std::lround(h * desc.audio.rate))) : 1;
    if (desc.audio.rate > 0 && std::fabs(h * desc.audio.rate - m.samples_per_step) > 1e-6)
        throw std::runtime_error("strings.audio.rate: dt * rate must be an integer (" + std::to_string(h * desc.audio.rate) + ")");

    // ---- the strings ----
    const double g_abs = scene.desc.simulation.gravity.norm();
    m.gravity = to_real3(scene.desc.simulation.gravity);
    m.cp.k = real(desc.contact.stiffness);
    m.cp.mu = real(desc.contact.friction);
    m.cp.eps_v = real(desc.contact.eps_v);
    m.cp.every = desc.contact.every;
    std::vector<real3> x0, v0;
    double dt_min = 1e30, dt_max_all = 0.0;
    long long fine_steps_total = 0;
    int idx = 0;
    for (const json& sj : j["strings"]) {
        const std::string where = "strings.file[" + std::to_string(idx) + "]";
        auto num = [&](const char* k, double def, bool required) {
            if (!sj.contains(k) || sj[k].is_null()) {
                if (required) throw std::runtime_error(where + ": missing '" + std::string(k) + "'");
                return def;
            }
            if (!sj[k].is_number()) throw std::runtime_error(where + "." + k + ": expected a number");
            return sj[k].get<double>();
        };
        auto vec = [&](const char* k, bool required, Vec3 def = Vec3::Zero()) {
            if (!sj.contains(k) || sj[k].is_null()) {
                if (required) throw std::runtime_error(where + ": missing '" + std::string(k) + "'");
                return def;
            }
            const json& a = sj[k];
            if (!a.is_array() || a.size() != 3) throw std::runtime_error(where + "." + k + ": expected 3 numbers");
            return Vec3(a[0].get<double>(), a[1].get<double>(), a[2].get<double>());
        };
        StringInfo s;
        s.name = sj.value("name", "string" + std::to_string(idx));
        s.p0 = vec("p0", true);
        s.p1 = vec("p1", true);
        s.f0 = num("f0", 0.0, false);
        s.tension = num("tension", 0.0, true);
        s.mu = num("mu", 0.0, true);
        s.EA = num("EA", 0.0, true);
        s.EI = num("EI", 0.0, false);
        s.radius = num("radius", 0.0, true);
        s.sigma0 = num("sigma0", 0.0, false);
        s.sigma1 = num("sigma1", 0.0, false);
        s.length = (s.p1 - s.p0).norm();
        if (s.length <= 0) throw std::runtime_error(where + ": p0 and p1 coincide");
        if (s.tension <= 0 || s.mu <= 0 || s.EA <= 0 || s.radius <= 0 || s.EI < 0 || s.sigma0 < 0 || s.sigma1 < 0)
            throw std::runtime_error(where + ": tension, mu, EA, radius must be > 0 and EI, sigma0, sigma1 >= 0");
        if (s.tension >= s.EA) throw std::runtime_error(where + ": tension must be below EA (the prestrain T0 / EA must be < 1)");
        Vec3 pick = vec("pickup", false, Vec3(0, 0, 1));
        if (pick.norm() <= 0) throw std::runtime_error(where + ".pickup: zero vector");
        s.pick = pick.normalized();
        // nodes: by count, by spacing, or by the global spacing
        double spacing = num("spacing", desc.node_spacing, false);
        int n = sj.contains("n") && !sj["n"].is_null() ? sj["n"].get<int>() : int(std::lround(s.length / spacing)) + 1;
        n = std::max(n, 4);
        if (n > kBlock)
            throw std::runtime_error(where + ": " + std::to_string(n) + " nodes; at most " + std::to_string(kBlock) +
                                     " per string (raise strings.node_spacing or give 'n')");
        s.n = n;
        s.first = m.n_nodes;
        m.n_nodes += n;

        StringParams P{};
        P.first = s.first;
        P.n = n;
        P.hs = real(s.length / (n - 1));
        P.h0 = real((s.length / (n - 1)) / (1.0 + s.tension / s.EA));   // the straight string carries T0
        P.EA = real(s.EA);
        P.EI = real(s.EI);
        P.m = real(s.mu * s.length / (n - 1));
        P.sigma0 = real(s.sigma0);
        P.sigma1 = real(s.sigma1);
        P.r_eff = real(s.radius + desc.contact.offset);
        P.c_damp = real(2.0 * desc.contact.damping_ratio * std::sqrt(desc.contact.stiffness * double(P.m)));
        P.p0 = to_real3(s.p0);
        P.u = to_real3((s.p1 - s.p0).normalized());
        P.pick = to_real3(s.pick);
        {
            Vec3 p2 = (s.p1 - s.p0).normalized().cross(s.pick);
            if (p2.norm() < 1e-9) p2 = Vec3(1, 0, 0);
            P.pick2 = to_real3(p2.normalized());
        }
        // the fine step: the Courant fraction of the smallest stable step of the explicit scheme
        const double hs = double(P.hs);
        const double c_long = std::sqrt(s.EA / s.mu);
        double dt_stable = hs / c_long;                                         // longitudinal wave
        if (s.EI > 0) dt_stable = std::min(dt_stable, hs * hs / (2.0 * std::sqrt(s.EI / s.mu)));   // bending
        if (s.sigma1 > 0) dt_stable = std::min(dt_stable, hs * hs / (4.0 * s.sigma1));           // u_txx diffusion
        // the penalty spring on a node, held over `every` fine steps: the hold must stay below its stable step
        if (desc.contact.stiffness > 0)
            dt_stable = std::min(dt_stable, 2.0 * std::sqrt(double(P.m) / desc.contact.stiffness) / std::max(1, desc.contact.every));
        const double dt_want = desc.courant * dt_stable;
        int K;
        if (desc.substeps > 0) {
            K = desc.substeps;
            K = ((K + m.samples_per_step - 1) / m.samples_per_step) * m.samples_per_step;
            if (h / K > dt_want)
                log().warn("strings[{}] '{}': {} substeps give a fine step of {:.3e} s, above the stable {:.3e} s", idx, s.name, K, h / K, dt_want);
        } else {
            const int mult = std::max(1, int(std::ceil(h / (m.samples_per_step * dt_want))));
            K = m.samples_per_step * mult;
        }
        P.K = K;
        P.m_audio = desc.audio.rate > 0 ? K / m.samples_per_step : 0;
        P.dt = real(h / K);
        s.dt = double(P.dt);
        s.substeps = K;
        dt_min = std::min(dt_min, s.dt);
        dt_max_all = std::max(dt_max_all, s.dt);
        fine_steps_total += K;
        // groups
        P.group_first = m.n_groups;
        for (int a = 0; a < n; a += desc.group_nodes) {
            m.groups_h.push_back(Group{s.first + a, std::min(desc.group_nodes, n - a)});
            ++m.n_groups;
        }
        // initial state: the straight tuned string at rest
        for (int i = 0; i < n; ++i) {
            const double t = double(i) / (n - 1);
            x0.push_back(to_real3(s.p0 + t * (s.p1 - s.p0)));
            v0.push_back(make_real3(real(0), real(0), real(0)));
        }
        m.params_h.push_back(P);
        m.info.push_back(s);
        ++idx;
    }
    (void)g_abs;

    // ---- the colliders' triangles the strings feel ----
    {
        std::vector<int> want_body;
        const int nb = int(scene.desc.bodies.size());
        if (desc.all_colliders) {
            for (size_t b = 0; b < scene.bodies.size(); ++b)
                if (scene.bodies[b].kind == BodyKind::Collider) want_body.push_back(int(b));
        } else {
            for (const std::string& name : desc.colliders) {
                int found = -1;
                for (size_t b = size_t(nb); b < scene.bodies.size(); ++b)
                    if (scene.bodies[b].name == name) found = int(b);
                if (found < 0) throw std::runtime_error("strings.colliders: no collider named '" + name + "'");
                want_body.push_back(found);
            }
        }
        std::vector<int3> tris_h;
        for (size_t t = 0; t < scene.surf_tris.size(); ++t) {
            const int b = scene.surf_tri_body[t];
            if (std::find(want_body.begin(), want_body.end(), b) == want_body.end()) continue;
            tris_h.push_back(make_int3(scene.surf_tris[t][0], scene.surf_tris[t][1], scene.surf_tris[t][2]));
        }
        m.n_tris = int(tris_h.size());
        m.tris.upload(tris_h);
    }

    m.params.upload(m.params_h);
    m.groups.upload(m.groups_h);
    m.boxes.resize(size_t(std::max(m.n_groups, 1)));
    m.x.upload(x0);
    m.v.upload(v0);
    m.cap = std::max(desc.candidate_cap, 1);
    m.cand.resize(size_t(std::max(m.n_groups, 1)) * size_t(m.cap));
    m.cand_sphere.resize(size_t(std::max(m.n_groups, 1)) * size_t(m.cap));
    m.count.resize(size_t(std::max(m.n_groups, 1)));
    m.audio.resize(size_t(2) * size_t(m.samples_per_step) * size_t(m.info.size()));
    m.audio.zero();
    m.amp.resize(m.info.size());
    m.contact.resize(m.info.size());
    log().info("Strings: {} strings, {} nodes, {} collider triangles, fine steps {:.2e}..{:.2e} s ({} per solver step in all), "
               "audio {} Hz ({} samples per step)",
               m.info.size(), m.n_nodes, m.n_tris, dt_min, dt_max_all, fine_steps_total, desc.audio.rate, m.samples_per_step);
    // the strings start straight; under gravity they sag (micrometres for gut, 0.3 mm for the bass wires) and would start
    // ringing from that release: settle them first, with the losses scaled up and no colliders, so step 0 begins at rest
    if (desc.settle > 0) {
        std::vector<StringParams> damped = m.params_h;
        for (size_t k = 0; k < damped.size(); ++k) {
            // the scaled losses must stay inside the explicit scheme's limits (sigma1's diffusion limit hs^2 / (4 sigma1), the
            // velocity term's 2 sigma0 dt < 1/2): the factor is reduced per string where they would not
            const StringInfo& s = m.info[k]; const double hs = s.length / (s.n - 1);
            double f = desc.settle_damping;
            if (s.sigma1 > 0) f = std::min(f, hs * hs / (4.0 * s.sigma1 * s.dt));
            if (s.sigma0 > 0) f = std::min(f, 0.25 / (s.sigma0 * s.dt));
            damped[k].sigma0 *= real(f); damped[k].sigma1 *= real(f);
        }
        m.params.upload(damped);
        m.count.zero();
        const int n_settle = int(std::ceil(desc.settle / h));
        for (int k = 0; k < n_settle; ++k) {
            k_string_step<<<int(m.info.size()), kBlock>>>(m.params.data(), m.x.data(), m.v.data(), m.tris.data(), m.x.data(), m.x.data(), real(1.0 / m.h),
                                                            m.cand.data(), m.cand_sphere.data(), m.count.data(), 0, m.desc.group_nodes, m.cp, m.gravity,
                                                            m.audio.data(), int(m.info.size()), m.amp.data(), m.contact.data());
            CS_CUDA_KERNEL_CHECK();
        }
        m.params.upload(m.params_h);
        std::vector<real3> vh; m.v.download(vh);
        double vmax = 0.0;
        for (const real3& v : vh) vmax = std::max(vmax, std::sqrt(double(v.x * v.x + v.y * v.y + v.z * v.z)));
        log().info("Strings: settled {:.2f} s under gravity before step 0 (losses x{:g}): largest residual node speed {:.2e} m/s", desc.settle, desc.settle_damping, vmax);
    }
    for (const StringInfo& s : m.info)
        log().debug("  string '{}': L {:.4f} m, f0 {:.1f} Hz, T0 {:.1f} N, mu {:.3e} kg/m, EA {:.0f} N, EI {:.3e} N m^2, r {:.2e} m, "
                    "sigma0 {:.3f} sigma1 {:.3e}, {} nodes, {} fine steps of {:.3e} s",
                    s.name, s.length, s.f0, s.tension, s.mu, s.EA, s.EI, s.radius, s.sigma0, s.sigma1, s.n, s.substeps, s.dt);
}

StringSystem::~StringSystem() { delete impl_; }

int StringSystem::n_strings() const { return int(impl_->info.size()); }
int StringSystem::n_nodes() const { return impl_->n_nodes; }
const std::vector<StringInfo>& StringSystem::strings() const { return impl_->info; }
int StringSystem::audio_rate() const { return impl_->desc.audio.rate; }
int StringSystem::audio_samples_per_step() const { return impl_->desc.audio.rate > 0 ? impl_->samples_per_step : 0; }
const std::vector<float>& StringSystem::audio_last_step() const { return impl_->audio_h; }
int StringSystem::last_in_contact() const { return impl_->last_contact; }
double StringSystem::last_max_amp() const { return impl_->last_amp; }
int StringSystem::last_overflow() const { return impl_->last_overflow; }

void StringSystem::step(const real3* xc0, const real3* xc1)
{
    Impl& m = *impl_;
    const int ns = int(m.info.size());
    if (ns == 0) return;
    int cap = m.n_tris > 0 ? m.cap : 0;
    m.last_overflow = 0;
    if (m.n_tris > 0) {
        k_group_boxes<<<grid_for(m.n_groups), 256>>>(m.n_groups, m.groups.data(), m.x.data(), real(m.desc.margin), m.boxes.data());
        CS_CUDA_KERNEL_CHECK();
        // the candidate lists must be complete (the narrow phase trusts the nearest candidate): a list that overflows
        // grows the cap to the largest count and the broad phase runs again
        for (int attempt = 0; attempt < 8; ++attempt) {
            m.count.zero();
            k_broadphase<<<grid_for(m.n_tris), 256>>>(m.n_tris, m.tris.data(), xc0, xc1, m.n_groups, m.boxes.data(), cap,
                                                      m.cand.data(), m.cand_sphere.data(), m.count.data());
            CS_CUDA_KERNEL_CHECK();
            m.count.download(m.count_h);
            int worst = 0;
            for (int g = 0; g < m.n_groups; ++g) worst = std::max(worst, m.count_h[size_t(g)]);
            if (worst <= cap) break;
            int grown = cap;
            while (grown < worst) grown *= 2;
            log().info("strings: a broad-phase group holds {} candidate triangles, above the cap {}; the lists grow to {}", worst, cap, grown);
            cap = m.cap = grown;
            m.cand.resize(size_t(m.n_groups) * size_t(cap));
            m.cand_sphere.resize(size_t(m.n_groups) * size_t(cap));
            ++m.last_overflow;
        }
    }
    k_string_step<<<ns, kBlock>>>(m.params.data(), m.x.data(), m.v.data(), m.tris.data(), xc0, xc1, real(1.0 / m.h),
                                  m.cand.data(), m.cand_sphere.data(), m.count.data(), cap, m.desc.group_nodes, m.cp, m.gravity, m.audio.data(),
                                  ns, m.amp.data(), m.contact.data());
    CS_CUDA_KERNEL_CHECK();
    m.amp.download(m.amp_h);
    m.contact.download(m.contact_h);
    if (m.desc.audio.rate > 0) m.audio.download(m.audio_h);
    m.last_contact = 0;
    m.last_amp = 0.0;
    for (int s = 0; s < ns; ++s) {
        m.last_contact += m.contact_h[size_t(s)] ? 1 : 0;
        m.last_amp = std::max(m.last_amp, double(m.amp_h[size_t(s)]));
    }
    for (int s = 0; s < ns; ++s) {
        const double a = double(m.amp_h[size_t(s)]);
        if (!(a == a) || a > 10.0 * m.info[size_t(s)].length)
            throw std::runtime_error("strings: string '" + m.info[size_t(s)].name + "' diverged (amplitude " + std::to_string(a) +
                                     " m); the fine step is unstable (lower strings.courant) or the contact stiffness too high");
    }
}

void StringSystem::positions(std::vector<double>& x) const
{
    std::vector<real3> d;
    impl_->x.download(d);
    x.resize(3 * d.size());
    for (size_t i = 0; i < d.size(); ++i) {
        x[3 * i] = double(d[i].x);
        x[3 * i + 1] = double(d[i].y);
        x[3 * i + 2] = double(d[i].z);
    }
}

void StringSystem::velocities(std::vector<double>& v) const
{
    std::vector<real3> d;
    impl_->v.download(d);
    v.resize(3 * d.size());
    for (size_t i = 0; i < d.size(); ++i) {
        v[3 * i] = double(d[i].x);
        v[3 * i + 1] = double(d[i].y);
        v[3 * i + 2] = double(d[i].z);
    }
}

void StringSystem::set_state(const std::vector<double>& x, const std::vector<double>& v)
{
    const size_t n = size_t(impl_->n_nodes);
    if (x.size() != 3 * n || v.size() != 3 * n)
        throw std::runtime_error("StringSystem::set_state: expected " + std::to_string(n) + " nodes");
    std::vector<real3> hx(n), hv(n);
    for (size_t i = 0; i < n; ++i) {
        hx[i] = make_real3(real(x[3 * i]), real(x[3 * i + 1]), real(x[3 * i + 2]));
        hv[i] = make_real3(real(v[3 * i]), real(v[3 * i + 1]), real(v[3 * i + 2]));
    }
    impl_->x.upload(hx);
    impl_->v.upload(hv);
}

nlohmann::json StringSystem::meta() const
{
    using json = nlohmann::json;
    const Impl& m = *impl_;
    json j;
    j["n_strings"] = m.info.size();
    j["n_nodes"] = m.n_nodes;
    j["dt_solver"] = m.h;
    j["audio"] = {{"rate", m.desc.audio.rate},
                  {"samples_per_step", m.desc.audio.rate > 0 ? m.samples_per_step : 0},
                  {"file", m.desc.audio.file},
                  {"channels", 2},
                  {"layout", "raw float32 [sample][string][2]: the bridge force (N) of every string along its pickup direction (the soundboard normal) and along u x pickup (out of the string plane)"}};
    j["contact"] = {{"stiffness", m.desc.contact.stiffness}, {"damping_ratio", m.desc.contact.damping_ratio},
                    {"friction", m.desc.contact.friction}, {"offset", m.desc.contact.offset}, {"eps_v", m.desc.contact.eps_v},
                    {"every", m.desc.contact.every}, {"triangles", m.n_tris}};
    json arr = json::array();
    for (const StringInfo& s : m.info) {
        arr.push_back({{"name", s.name}, {"first", s.first}, {"n", s.n}, {"length", s.length}, {"f0", s.f0},
                       {"tension", s.tension}, {"mu", s.mu}, {"EA", s.EA}, {"EI", s.EI}, {"radius", s.radius},
                       {"sigma0", s.sigma0}, {"sigma1", s.sigma1}, {"dt", s.dt}, {"substeps", s.substeps},
                       {"p0", {s.p0.x(), s.p0.y(), s.p0.z()}}, {"p1", {s.p1.x(), s.p1.y(), s.p1.z()}},
                       {"pickup", {s.pick.x(), s.pick.y(), s.pick.z()}}});
    }
    j["strings"] = std::move(arr);
    return j;
}

}  // namespace cs
