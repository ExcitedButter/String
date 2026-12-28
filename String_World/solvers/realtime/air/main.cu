// Coupled driver for the reduced AERO dart, moving rig and dryer.
#include "step.cuh"
#include "air.h"
#include "io/mesh_io.h"
#include <filesystem>
#include <iomanip>
#include <nlohmann/json.hpp>

namespace fs = std::filesystem;
using namespace rt;
namespace {
using Json = nlohmann::json;
void validate(const cs::Scene &scene, const Json &cfg) {
    const auto &d = scene.desc;
    const auto &sim = d.simulation;
    const auto &c = d.contact;
    if (scene.n_free != 168 || d.bodies.size() != 1 || d.colliders.size() != 4 || sim.dt != .005 ||
        sim.frames != 480 || sim.save_every != 1 || !sim.save_bgeo || d.newton.inner_max_iters != 1 ||
        d.newton.early_accept_velocity_tol != 0 || d.newton.increment_velocity_tol != 3e-6 ||
        d.linear_solver.rel_tol != 1e-4 || c.K_min != 2 || c.epsilon != .001 || c.d_hat != .0001 ||
        c.inversion_free != "off" || c.drop_parallel_edge_pairs || c.friction.normal_force != "paper" ||
        c.stall.max_adaptations || !d.logging.debug_check_penetration || !c.enable || !c.friction.enable ||
        !d.coupling || !d.air)
        throw std::runtime_error("expected the optimized AERO rig scene");
    auto &coupling = *d.coupling;
    if (coupling.h0 != sim.dt || coupling.c_s != 1. || coupling.eps_a != 1e-6 || coupling.eps_r != .01 ||
        coupling.beta.rule != "sheet_mass" || coupling.tau_min != .001 || coupling.min_sweeps != 1 ||
        coupling.k_max != 24 || coupling.n_redo || coupling.snapshot != "never")
        throw std::runtime_error("unexpected coupled step settings");
    auto &body = cfg.at("bodies").at(0);
    auto &held = body.at("dirichlet");
    auto &plane = cfg.at("planes").at(0);
    if (body.at("type") != "cloth" || body.at("thickness") != .00005 || !body.at("self_collision").get<bool>() ||
        held.size() != 1 || held.at(0).at("select").size() != 8 || held.at(0).at("release_time") != 1.05 ||
        body.at("mass_scale").empty() || body.at("air_triangles").empty() || plane.at("point").at(2) != .0625 ||
        plane.at("normal") != Json::array({0, 0, 1}) ||
        cfg.at("simulation").at("gravity") != Json::array({0, 0, -9.81}))
        throw std::runtime_error("unexpected shell, grip or plane");
    auto &air = cfg.at("air");
    auto &grid = air.at("scene");
    auto &box = grid.at("box");
    Json boundaries = {{"x-", "open"}, {"x+", "open"},    {"y-", "open"},
                       {"y+", "open"}, {"z-", "neumann"}, {"z+", "open"}};
    if (air.at("simulator") != "euler" || air.at("driver").at("cfl") != .5 || grid.at("fine_level") != 3 ||
        grid.at("coarse_level") != 1 || grid.at("dump_stride") != 0 || grid.at("gravity") != 0 ||
        grid.at("particle_life") != .05 || grid.at("flowmap_stride") != 1 ||
        box.at("domain_tiles") != Json::array({7, 4, 2}) || box.at("boundary") != boundaries ||
        box.at("inflow_velocity") != Json::array({0, 0, 0}) || box.at("rho") != 1.2 || box.at("band_cells") != 2 ||
        box.at("particles_per_cell") != 1 || box.at("seed") != Json::array({"band", "nozzle"}) ||
        box.at("solids").size() != 1)
        throw std::runtime_error("unexpected air box or transport settings");
    auto &b = box.at("solids").at(0);
    if (!b.at("dye").get<bool>() || b.at("shape") != "cylinder" || b.at("axis") != Json::array({1, 0, 0}) ||
        b.at("center") != Json::array({.8, 1., 1.}) || b.at("radius") != .02 || b.at("length") != .15 ||
        b.at("outlet").at("speed") != 12 || b.at("outlet").at("ramp") != .1 || !b.at("intake").get<bool>())
        throw std::runtime_error("unexpected dryer");
}
__global__ void restart(rt::State st) {
    if (threadIdx.x == 0) {
        auto &a = *st.out;
        a.complete = a.continued = a.outer = 0;
        a.beta = 1.;
        a.amin = 1.;
        a.sum = 0.;
    }
}
} // namespace
int main(int argc, char **argv) try {
    if (argc != 3) throw std::invalid_argument("usage: paper_plane scene.json output_directory");
    int n = 0;
    CHECK(cudaGetDeviceCount(&n));
    if (n != 1) throw std::runtime_error("select a single free GPU with CUDA_VISIBLE_DEVICES");
    cudaDeviceProp device{};
    CHECK(cudaGetDeviceProperties(&device, 0));
    auto desc = cs::load_scene_desc(argv[1]);
    auto scene = cs::build_scene(desc);
    auto cfg = cs::scene_desc_to_json(desc);
    validate(scene, cfg);
    const auto &s = desc.simulation;
    ShellStep ss(scene);
    Air air(scene, ss.lin.m, ss.st);
    CHECK(cudaDeviceSynchronize());
    fs::path root(argv[2]);
    if (!fs::create_directory(root)) throw std::runtime_error("choose a new output directory");
    cfg["realtime"] = {{"backend", "AERO MAC"},
                       {"device", device.name},
                       {"grid_cells", {mac::X, mac::Y, mac::Z}},
                       {"preconditioner", "block elimination"},
                       {"pcg_criterion", "relative residual"},
                       {"velocity_predictor", ss.st.predictor},
                       {"anticipation", ss.st.anticipation},
                       {"ipc_hessian_weight", ss.st.radial_weight},
                       {"flip_fraction", mac::flip},
                       {"transport", "affine particle and semi-Lagrangian"},
                       {"step_policy", "one cell and half-cell floor predictor"},
                       {"robin_projections", 2},
                       {"pressure", "spectral box and wall Schur complement"}};
    std::ofstream(root / "resolved_config.json") << cfg.dump(2) << '\n';
    cs::CsvWriter csv;
    csv.open((root / "stats.csv").string(), cs::step_stats_columns());
    couple::Ledger ledger;
    ledger.open((root / "ledger.csv").string());
    cs::CsvWriter sheet;
    sheet.open((root / "sheet.csv").string(),
               {"step", "t", "h", "x_c", "y_c", "z_c", "vx_c", "vy_c", "vz_c", "speed_max", "finite"});
    auto record = [&](int i, double end, double h) {
        auto c = air.card;
        if (!std::isfinite(c.speed + c.x.x + c.x.y + c.x.z + c.v.x + c.v.y + c.v.z))
            throw std::runtime_error("invalid sheet");
        sheet.row({double(i), end, h, c.x.x, c.x.y, c.x.z, c.v.x, c.v.y, c.v.z, c.speed, 1.});
    };
    record(-1, 0., 0.);
    std::ofstream audit(root / "audit.csv"), gas(root / "air_ledger.csv");
    for (auto stream : {&audit, &gas}) {
        stream->exceptions(std::ios::failbit | std::ios::badbit);
        *stream << std::setprecision(17);
    }
    audit << "frame,begin_ns,end_ns,max_pcg_ratio\n";
    gas << "# floor_z 0.0625\n# fine_level 3\n# dx_band 0.015625\n# particles_per_cell 1\n"
           "step,t,h,n_leaf_cells,n_particles,n_walls,n_solid_faces,n_outlet,max_speed,boundary_error,poisson_l2,"
           "div_l2,sub_cfl,float_div_rel,jet_error,net_flux,downstream_m_s,dye,robin_predictor,first_iters,second_"
           "iters\n";
    Eigen::Matrix3Xi F(3, scene.surf_tris.size());
    for (int i = 0; i < F.cols(); ++i)
        for (int k = 0; k < 3; k++)
            F(k, i) = scene.surf_tris[i][k];
    auto save = [&](int f) {
        Eigen::Matrix3Xd X;
        ss.download(X);
        cs::write_bgeo_tris((root / ("surface_" + std::to_string(f) + ".bgeo")).string(), X, F);
    };
    save(0);
    int i = 0;
    const auto origin = Clock::now();
    auto ns = [&] { return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - origin).count(); };
    double physics_ms = 0., last_h = 0.;
    for (int j = 0; j < s.frames; j++) {
        auto begin_ns = ns();
        // Split an interval if the incoming speed already spans a cell,
        // or a linear trajectory would overshoot the plane by half a cell.
        int nsub = air.card.toi < s.dt || s.dt * air.card.maxaxis > mac::dx ? 2 : 1;
        for (int sj = 0; sj < nsub; sj++, i++) {
            if (sj) begin_ns = ns();
            auto t0 = Clock::now();
            double t = s.dt * (j + double(sj) / nsub), h = s.dt / nsub;
            couple::LedgerRow r{};
            r.t = t;
            r.h = h;
            r.step = i;
            r.K_min = ss.st.Kmin;
            r.increment_velocity_tol = ss.st.vtol;
            r.rel_tol = ss.st.rtol;
            r.h_prev = last_h;
            last_h = h;
            r.sheet_cells = h * mac::D * air.card.maxaxis;
            r.graphs = couple::kGraphNewton;
            r.robin_tol_max = 5.e-8;
            r.api_launches = r.api_graph_launches = r.api_syncs = r.api_allocs = -1;
            r.n_sub = nsub;
            r.window = s.dt;
            r.step_policy = 3;
            r.relax = 1;
            ss.begin(i, h, t + h);
            CHECK(cudaDeviceSynchronize());
            r.shell_ms = ms(t0);
            t0 = Clock::now();
            air.lift(ss.st, t);
            r.air_ms = ms(t0);
            for (;;) {
                t0 = Clock::now();
                if (r.sweeps) restart<<<1, 1>>>(ss.st);
                ss.launch();
                r.shell_solves++;
                r.shell_outer_iters += ss.report.outer;
                r.shell_ms += ms(t0);
                t0 = Clock::now();
                double before = r.commit_ms;
                bool ok = air.robin(ss.st, r);
                r.robin_ms += ms(t0) - (r.commit_ms - before);
                if (ok) break;
                if (r.sweeps >= desc.coupling->k_max) throw std::runtime_error("reached sweep cap");
            }
            if (!(r.wall_move_cells <= 1.))
                throw std::runtime_error("paper moved " + std::to_string(r.wall_move_cells) + " cells at " +
                                         std::to_string(t) + " s");
            t0 = Clock::now();
            air.commit(ss.st, r);
            r.commit_ms += ms(t0);
            t0 = Clock::now();
            ss.finish(t0);
            auto &a = ss.stats;
            r.shell_ms += ms(t0);
            a.time_ms = r.shell_ms;
            r.shell_newton = a.inner_newton;
            r.shell_pcg_iters = a.pcg_iters_total;

            auto &z = air.obs;
            if (!(z.pressure <= 1e-6 && z.adv_cfl <= .500001 && z.rounded <= 1.e-5 && z.jeterr <= 1e-6 &&
                  z.bound <= 5.e-8 && std::abs(z.flux) < 1e-10 && z.nout == 4 && z.particles > 0 && r.J_norm > 0 &&
                  std::isfinite(z.probe) && z.dye >= 0. && z.dye <= 1. &&
                  (t < .1 || (z.probe > 0. && z.dye > 0.))))
                throw std::runtime_error("failed fluid projection or transport check");
            auto end_ns = ns();
            r.total_ms = double(end_ns - begin_ns) * 1.e-6;
            physics_ms += r.total_ms;
            csv.row(cs::step_stats_row(a));
            csv.flush();
            ledger.append(r);
            ledger.flush();
            audit << i << "," << begin_ns << "," << end_ns << "," << ss.report.maxResidual << "\n";
            record(i, t + h, h);
            gas << i + 1 << "," << t << "," << h << "," << z.n << "," << z.particles << "," << z.ns << ","
                << z.solid << "," << z.nout << "," << z.speed << "," << z.bound << "," << z.pressure << ","
                << z.divergence << "," << z.adv_cfl << "," << z.rounded << "," << z.jeterr << "," << z.flux << ","
                << z.probe << "," << z.dye << "," << z.predictor << "," << z.first_iters << "," << z.second_iters
                << "\n";
        }
        save(j + 1);
    }
    gas.flush();
    audit.flush();
    sheet.flush();
    std::cout << i << " coupled steps, " << physics_ms << " ms of physics including the first step\n";
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
