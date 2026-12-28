#include "air.h"
#include "capacity.cuh"
#include "flow.h"
#include "couple/beta.h"
#include <nlohmann/json.hpp>
namespace mac {
using rt::Kinematics;
using rt::State;
using rt::V;
using namespace cs;
// Dg maps volume faces to divergence. K = I - Dg^T L^-1 Dg
// restricted to the wall columns. The all-open solve provides b.
// A lift lambda enforces w = b + K lambda at the MAC boundaries.
// B = diag(tau) N maps shell velocities to w, so the positive added
// inertia is rho dx^3 B^T (K^-1 - I) B. K0 below approximates K for
// Newton directions. A full-box Robin solve and a separate prescribed
// projection check its actual impulse before either side can commit.
DEV void add(V &x, V y) {
    atomicAdd(&x.x, y.x);
    atomicAdd(&x.y, y.y);
    atomicAdd(&x.z, y.z);
}
struct Audit {
    double error, predictor, primal, dual, dv, weight, jn, mom2, scale2, move;
    int ni, bad;
    V sheet{}, air{};
};
struct Vars {
    double bias, b0, star, nv, old, lambda, initial, felt, datum, nu, w;
};
struct Faces {
    const Boundary *f;
    const Link *a;
    const couple::Wall *wall;
    int n, ns, ld;
    const double *beta;
    Vars *y;
    double *residual;
    double *target;
    DEV double apply(int i, const V *v, const V *base, double h) const {
        double r = 0.;
        for (int k = 0; k < 3; k++) {
            int t = a[i].vertex(k);
            r += wall[i].b[k] * dot(a[i].normal, v[t] - base[t]);
        }
        return r / h;
    }
};
DEV double reduction(double x) {
    for (int i = 16; i; i >>= 1)
        x += __shfl_down_sync(0xffffffff, x, i);
    return x;
}
DEV void maxval(double *p, double x) {
    atomicMax(reinterpret_cast<unsigned long long *>(p), __double_as_longlong(x));
}
DEV static double mv(int t, const double *a, int ld, int n, const double *x) {
    double r = 0;
    for (int k = threadIdx.x % 32; k < n; k += 32)
        r += a[t * ld + k] * x[k];
    return reduction(r);
}
static __global__ void center(Kinematics *result, State s, bool initial) {
    __shared__ V pos[256], vel[256];
    __shared__ double speed[256], move[256], mass[256];
    __shared__ V mid[256];
    __shared__ double toi[256];
    int i = threadIdx.x;
    bool ok = i < s.n;
    V x = ok ? (initial ? s.prev[i] : s.anchor[i]) : rt::zero();
    V v = ok ? (initial ? s.v[i] : (1. / s.h) * (x - s.prev[i])) : rt::zero();
    mass[i] = ok ? s.mass[i] : 0.;
    pos[i] = mass[i] * x;
    vel[i] = mass[i] * v;
    mid[i] = x;
    toi[i] = ok && v.z < 0. ? fmax(0., x.z - .0625 - s.thick[i] + .5 * dx) / (-v.z) : 1.e30;
    speed[i] = dot(v, v);
    move[i] = fmax(fabs(v.x), fmax(fabs(v.y), fabs(v.z)));
    for (int m = 128; m; m >>= 1) {
        __syncthreads();
        if (i < m) {
            pos[i] = pos[i] + pos[i + m];
            vel[i] = vel[i] + vel[i + m];
            mass[i] += mass[i + m];
            mid[i] = mid[i] + mid[i + m];
            toi[i] = fmin(toi[i], toi[i + m]);
            speed[i] = fmax(speed[i], speed[i + m]);
            move[i] = fmax(move[i], move[i + m]);
        }
    }
    if (!i)
        *result = {(1. / mass[0]) * pos[0],
                   (1. / mass[0]) * vel[0],
                   (1. / s.n) * mid[0],
                   sqrt(speed[0]),
                   s.h * D * move[0],
                   toi[0],
                   move[0]};
}
static __global__ void initialize(Faces a, const float *v, const double *p, double *b, double *rhs, int *flags) {
    int i = id();
    if (i >= a.n) return;
    const auto f = a.f[i];
    Vars y{};
    y.star = v[f.face];
    y.b0 = y.star + p[f.l] - p[f.r];
    rhs[i] = y.b0 - f.speed;
    if (i < a.ns) {
        const Link l = a.a[i];
        auto w = a.wall[i];
        for (int j = 0; j < 3; j++) {
            int k = l.vertex(j);
            for (int t = 0; t < 3; t++)
                b[i + a.ld * (3 * k + t)] = w.b[j] * w.tau * l.component(t);
            atomicExch(&flags[k], 1);
        }
    }
    a.y[i] = y;
}
static __global__ void proj_bias(Faces a, const double *H, const double *x) {
    int i = id() / 32;
    if (i >= a.n) return;
    double val = mv(i, H, a.ld, a.n, x);
    if (!(threadIdx.x % 32)) a.y[i].bias = val;
}
static __global__ void forcing(Faces a, const double *b, int n, double *f) {
    int i = id() / 32;
    if (i >= n) return;
    double val = 0.;
    for (int j = threadIdx.x % 32; j < a.ns; j += 32)
        val += b[j + a.ld * i] * (a.y[j].bias - a.y[j].star);
    val = reduction(val);
    if (!(threadIdx.x % 32)) f[i] = val * mf;
}
static __global__ void difference(double *x, const double *b, int n) {
    int i = id();
    if (i < n) x[i] -= b[i];
}
static __global__ void trial(Faces a, State s, const int *flag, Audit *z) {
    int i = id();
    if (i < s.n) {
        V d = s.anchor[i] - s.prev[i];
        maxval(&z->move, fmax(fabs(d.x), fmax(fabs(d.y), fabs(d.z))) * D);
        if (flag[i] && s.free(i)) {
            atomicAdd(&z->ni, 1);
            auto dv = (1. / s.h) * d - s.v[i];
            maxval(&z->dv, sqrt(dot(dv, dv)));
        }
    }
    if (i >= a.n) return;
    auto &y = a.y[i];
    y.w = a.f[i].speed;
    if (i < a.ns) {
        y.nv = a.apply(i, s.anchor, s.prev, s.h);
        y.w = a.wall[i].tau * y.nv;
        atomicAdd(&z->weight, a.beta[i]);
    }
    a.target[i] = y.w;
}
static __global__ void estimates(Faces a, const double *H) {
    int i = id() / 32;
    if (i >= a.n) return;
    double r = mv(i, H, a.ld, a.ns, a.target);
    if (threadIdx.x % 32) return;
    auto &y = a.y[i];
    y.initial = y.lambda = r - y.bias;
    if (i < a.ns) {
        y.datum = y.felt = mf * a.wall[i].tau * (y.w - y.star - y.lambda);
    }
}
// Use the Schur solution as the initial shell velocity and impulse. Take
// two full-box Robin projections at this velocity. The second uses the
// first projection's impulse. The dual residual compares their velocities.
static __global__ void advance_robin(Faces a, const double *p, Audit *z) {
    int i = id();
    if (i >= a.ns) return;
    auto &y = a.y[i];
    auto f = a.f[i];
    maxval(&z->predictor, fabs(y.nv - y.nu));
    y.old = y.nu;
    y.datum = mf * a.wall[i].tau * (p[f.l] - p[f.r]);
}
// Gather all contributions to a shared cell in face order.
static __global__ void lift_rhs(Faces a, double *b) {
    int t = id() / 32, lane = id() % 32;
    if (t >= 2 * a.n) return;
    int i = t / 2, k = t % 2 ? a.f[i].r : a.f[i].l;
    double sum = 0.;
    for (int j = lane; j - lane < a.n; j += 32) {
        unsigned bits = __ballot_sync(0xffffffff, j < a.n && (a.f[j].l == k || a.f[j].r == k));
        while (bits) {
            int p = j - lane + __ffs(bits) - 1;
            if (p < i) return;
            if (!lane) sum += (a.f[p].l == k ? -1. : 1.) * a.y[p].lambda;
            bits &= bits - 1;
        }
    }
    if (!lane) b[k] += sum;
}
static __global__ void jump(Faces a, const double *p, bool robin, Audit *z) {
    int i = id();
    if (i >= a.n) return;
    auto f = a.f[i];
    auto &y = a.y[i];
    double j = p[f.l] - p[f.r];
    double err = y.star + y.lambda + j - y.w;
    if (robin && i < a.ns) {
        double tau = a.wall[i].tau;
        double corr = (mf * tau * j - y.datum) / a.beta[i];
        y.nu = y.nv + corr;
        err -= tau * corr;
    }
    if (!isfinite(err)) atomicExch(&z->bad, 1);
    a.residual[i] = err;
    maxval(&z->error, fabs(err));
}
static __global__ void correct(Faces a, const double *inv) {
    int i = id() / 32;
    if (i >= a.n) return;
    int lane = threadIdx.x % 32;
    double r = 0.;
    for (int k = lane; k < a.n; k += 32)
        r += inv[i + k * a.ld] * a.residual[k];
    r = reduction(r);
    if (!lane) a.y[i].lambda -= r;
}
static __global__ void balance(Faces a, const double *p, Audit *z, V *diff, V *applied) {
    int i = id();
    if (i >= a.n) return;
    auto f = a.f[i];
    auto &y = a.y[i];
    y.bias += y.initial - y.lambda;
    if (i >= a.ns) return;
    double j = p[f.l] - p[f.r], tau = a.wall[i].tau;
    double impulse = mf * tau * j;
    maxval(&z->primal, fabs(y.nv - y.nu));
    maxval(&z->dual, fabs(y.nu - y.old));
    atomicAdd(&z->jn, fabs(impulse));
    Link l = a.a[i];
    mac::add(z->sheet, impulse * l.normal);
    V e = rt::zero();
    (f.axis == 0 ? e.x : f.axis == 1 ? e.y : e.z) = mf * j;
    mac::add(z->air, e);
    for (int k = 0; k < 3; k++) {
        double b = a.wall[i].b[k];
        mac::add(diff[l.vertex(k)], (b * (y.felt - impulse)) * l.normal);
        mac::add(applied[l.vertex(k)], (b * impulse) * l.normal);
    }
}
static __global__ void norms(int n, Audit *z, const V *diff, const V *applied) {
    int i = id();
    if (i >= n) return;
    atomicAdd(&z->mom2, dot(diff[i], diff[i]));
    atomicAdd(&z->scale2, dot(applied[i], applied[i]));
}
} // namespace mac

namespace rt {
using namespace mac;
namespace {
Dryer nozzle(const Scene &s) {
    auto json = nlohmann::json::parse(s.desc.air.value().json_text);
    const auto &b = json.at("scene").at("box").at("solids").at(0);
    const auto &c = b.at("center");
    return {c.at(0),
            c.at(1),
            c.at(2),
            b.at("radius"),
            b.at("length"),
            b.at("outlet").at("speed"),
            b.at("outlet").at("ramp")};
}
std::vector<int3> triangles(const Scene &s) {
    auto mask = s.cloth_triangle_air_mask();
    auto tri = s.cloth_triangles();
    std::vector<int3> v;
    for (int i = 0; i < int(mask.size()); i++)
        if (mask[i]) v.push_back(tri[i]);
    return v;
}
} // namespace
struct Air::Impl {
    const CouplingDesc &cfg;
    int nv, d;
    Spectral op;
    Location grid;
    Green green;
    FaceSet fixed;
    Flow fluid;
    Capacity K, R;
    Faces a{};
    Buffer<V> diff, applied;
    Buffer<double> m{M}, beta{M}, sigma, B, bb, A, F;
    Buffer<Vars> y{M};
    Buffer<double> aux{M}, target{M}, r{M};
    Buffer<int> error{1}, flag;
    Buffer<Kinematics> center_d{1};
    Buffer<Audit> stat{1};
    void check_volume() {
        Location g = op.choose(1., 1., 1.);
        std::vector<double> b(N, 0.);
        int i = g.a[0]->cell[64], j = g.a[1]->cell[64], k = g.a[2]->cell[64];
        int at = i + X * (j + Y * k);
        b[at] = 6.;
        for (int s : {1, X, X * Y})
            b[at - s] = b[at + s] = -1.;
        fluid.p.put(b.data());
        op.solve(g, fluid.p.data);
        fluid.p.get(b.data());
        b[at] -= 1.;
        double e = 0;
        for (auto v : b)
            e = std::max(e, std::abs(v));
        if (!(e <= 1.e-11)) throw std::runtime_error("pressure inverse check failed");
        std::cerr << "box Poisson unit impulse error " << e << std::endl;
    }

    Impl(const Scene &s, Matrix &mtx, State st)
        : cfg(s.desc.coupling.value()), nv(s.n_free), d(nv * 3), fixed(triangles(s), nozzle(s)), diff(nv),
          applied(nv), sigma(fixed.nt), B(M * d), bb(M * d), A(d * d), F(d), flag(nv) {
        auto mask = s.cloth_triangle_air_mask();
        auto density = s.cloth_triangle_areal_density();
        std::vector<double> rho;
        for (int i = 0; i < int(mask.size()); i++)
            if (mask[i]) rho.push_back(density[i]);
        sigma.put(rho.data());
        mtx.added = A.data;
        mtx.forcing = F.data;
        if (nv > 256) throw std::runtime_error("small airborne shell expected");
        check_volume();
        center<<<1, 256>>>(center_d.data, st, true);
    }
    void matrix() {
        auto h = op.h;
        int n = a.ld;
        B.zero();
        aux.zero();
        flag.zero();
        initialize<<<nb(a.n), 256>>>(a, fluid.star.data, fluid.p.data, B.data, aux.data, flag.data);
        proj_bias<<<nb(a.n * 32), 256>>>(a, K.z.data, aux.data);
        double one = 1., zero = 0., mass = mf;
        MAC_CK(cublasDgemm(h, CUBLAS_OP_N, CUBLAS_OP_N, n, d, n, &one, K.z.data, n, B.data, n, &zero, bb.data, n));
        difference<<<nb(d * n), 256>>>(bb.data, B.data, n * d);
        MAC_CK(cublasDgemm(h, CUBLAS_OP_T, CUBLAS_OP_N, d, d, n, &mass, B.data, n, bb.data, n, &zero, A.data, d));
        symmetrize<<<nb(d * d), 256>>>(d, A.data);
        force();
    }
    void force() { forcing<<<nb(d * 32), 256>>>(a, B.data, d, F.data); }
    void lift(State st, V c, double t) {
        grid = op.choose(c.x, c.y, c.z);
        fixed.build(grid.g, st.prev, t);
        fluid.advect(grid, fixed, st.prev, t, st.h);
        int bad = INT_MAX;
        error.put(&bad);
        couple::wall_sheet_mass_device(fixed.wall.data, fixed.ns, sigma.data, fixed.nt, cfg.tau_min, m.data,
                                       error.data);
        couple::wall_beta_device(couple::BetaRule::SheetMass, 1., cfg.tau_min, fixed.wall.data, fixed.ns, m.data,
                                 nullptr, nullptr, nullptr, fixed.nt, beta.data);
        fluid.open(grid);
        CHECK(cudaMemcpyAsync(fluid.p.data, fluid.rhs.data, N * sizeof(double), cudaMemcpyDeviceToDevice));
        op.solve(grid, fluid.p.data);
        K.factor(op.h, green, fixed);
        R.factor(op.h, green, fixed, beta.data);
        a = {fixed.bc.data, fixed.link.data, fixed.wall.data, fixed.total(), fixed.ns,
             K.ld,          beta.data,       y.data,          r.data,        target.data};
        matrix();
        int closed = 0;
        fixed.pockets.get(&closed);
        if (closed) throw std::runtime_error("enclosed air pocket in open projection");
        error.get(&bad);
        if (bad != INT_MAX) throw std::runtime_error("wall mass failure");
    }
    int solve(bool robin, double &res) {
        const double *H = robin ? R.z.data : K.z.data;
        double lim = robin ? 5.e-8 : 1.e-8;
        for (int i = 0; i < 15; i++) {
            CHECK(cudaMemsetAsync(&stat.data->error, 0, sizeof(double)));
            CHECK(cudaMemcpyAsync(fluid.p.data, fluid.rhs.data, N * sizeof(double), cudaMemcpyDeviceToDevice));
            lift_rhs<<<nb(a.n * 64), 256>>>(a, fluid.p.data);
            op.solve(grid, fluid.p.data);
            jump<<<nb(a.n), 256>>>(a, fluid.p.data, robin, stat.data);
            CHECK(cudaMemcpy(&res, &stat.data->error, sizeof(double), cudaMemcpyDeviceToHost));

            if (res <= lim) return i + 1;
            correct<<<nb(a.n * 32), 256>>>(a, H);
        }
        throw std::runtime_error("nonconverged pressure lift: " + std::to_string(res));
    }
};
Air::Air(const Scene &scene, Matrix &m, State st) : p(new Impl(scene, m, st)) {
    p->center_d.get(&card);
    obs.nout = p->fixed.nout;
    std::cerr << "air " << p->fixed.nt << " triangles " << p->fixed.nout << " outlet " << p->fixed.nbc
              << " dryer faces\n";
}
Air::~Air() {
    delete p;
}
void Air::lift(State s, double t) {
    p->lift(s, card.mid, t);
}
bool Air::robin(State s, couple::LedgerRow &row) {
    auto &w = *p;
    w.stat.zero();
    trial<<<nb(std::max(s.n, w.a.n)), 256>>>(w.a, s, w.flag.data, w.stat.data);
    estimates<<<nb(w.a.n * 32), 256>>>(w.a, w.K.z.data);
    double r0, r1, r2;
    int k0 = w.solve(true, r0);
    advance_robin<<<nb(w.a.ns), 256>>>(w.a, w.fluid.p.data, w.stat.data);
    jump<<<nb(w.a.n), 256>>>(w.a, w.fluid.p.data, true, w.stat.data);
    correct<<<nb(w.a.n * 32), 256>>>(w.a, w.R.z.data);
    int k1 = w.solve(true, r1);
    auto t = Clock::now();
    // Reuse the last Robin pressure only as a warm start. Project
    // once more with the actual paper velocity imposed on every face.
    jump<<<nb(w.a.n), 256>>>(w.a, w.fluid.p.data, false, w.stat.data);
    correct<<<nb(w.a.n * 32), 256>>>(w.a, w.K.z.data);
    row.commit_iters = w.solve(false, r2);
    w.diff.zero();
    w.applied.zero();
    balance<<<nb(w.a.n), 256>>>(w.a, w.fluid.p.data, w.stat.data, w.diff.data, w.applied.data);
    norms<<<nb(s.n), 256>>>(s.n, w.stat.data, w.diff.data, w.applied.data);
    Audit rep;
    w.stat.get(&rep);
    if (rep.bad || !rep.ni ||
        !std::isfinite(rep.predictor + rep.primal + rep.dual + rep.weight + rep.jn + rep.mom2 + rep.scale2 +
                       rep.dv))
        throw std::runtime_error("invalid coupling");
    row.commit_ms += ms(t);
    row.poisson_iters_min = std::min({k0, k1, row.sweeps ? row.poisson_iters_min : k0});
    row.poisson_iters_max = std::max({k0, k1, row.poisson_iters_max});
    row.poisson_iters_mean = (row.poisson_iters_mean * row.sweeps + .5 * (k0 + k1)) / (row.sweeps + 1);
    row.sweeps++;
    row.n_interface = rep.ni;
    row.n_components = 1;
    row.n_walls = w.a.ns;
    row.wall_move_cells = rep.move;
    row.J_norm = rep.jn;
    row.mom_err = std::sqrt(rep.mom2);
    row.mom_err_rel = std::sqrt(rep.mom2 / std::max(rep.scale2, 1.e-36));
    auto dv = rep.sheet - rep.air;
    row.mom_tan = std::sqrt(dot(dv, dv));
    row.dv = std::max(rep.dv, s.h * 9.81);
    row.r_p = rep.primal;
    row.r_d = rep.dual;
    obs.bound = std::max({r0, r1, r2});
    obs.predictor = rep.predictor;
    obs.first_iters = k0;
    obs.second_iters = k1;
    row.poisson_resid_max = std::max(row.poisson_resid_max, obs.bound);
    // Test the independently projected normal velocities and the
    // actual impulse passed back to the shell before committing.
    double tol = w.cfg.eps_a + w.cfg.eps_r * row.dv;
    row.mom_err_bound = 2 * rep.weight * tol;

    bool ok = obs.predictor <= tol && row.r_p <= tol && row.r_d <= tol && row.mom_err <= row.mom_err_bound;
    if (!ok) w.force();
    return ok;
}
void Air::commit(State s, couple::LedgerRow &row) {
    auto &w = *p;
    center<<<1, 256>>>(w.center_d.data, s, false);
    w.fluid.project(w.grid, w.fixed, w.target.data, w.fluid.p.data);
    w.center_d.get(&card);
    if (!(std::abs(card.motion - row.wall_move_cells) <= 1.e-10))
        throw std::runtime_error("inconsistent wall displacement");
    auto &res = w.fluid.last;
    obs.n = N;
    obs.ns = w.a.ns;
    obs.solid = w.fixed.nbc;
    obs.speed = res.speed;
    obs.adv_cfl = res.sub_cfl;
    obs.particles = res.particles;
    obs.divergence = std::sqrt(res.defect);
    obs.pressure = obs.divergence / std::max(1.e-12, std::sqrt(res.reference));
    obs.rounded = std::sqrt(res.rounded) / std::max(1.e-12, std::sqrt(res.reference));
    obs.jeterr = res.jet_max_err;
    obs.flux = res.flux;
    obs.probe = res.probe;
    obs.dye = res.dye;
    row.poisson_resid_max = std::max(row.poisson_resid_max, obs.pressure);
    row.cfl = D * s.h * res.speed;
    w.fluid.commit(w.grid, w.fixed);
}
} // namespace rt
