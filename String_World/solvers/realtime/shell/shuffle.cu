// Dedicated real-time driver for the reduced hand_shuffle_phys configuration.
#include "step.cuh"
#include "io/mesh_io.h"
#include "cnpy/cnpy.h"
#include <filesystem>
#include <iomanip>
#include <nlohmann/json.hpp>

namespace fs = std::filesystem;
namespace {
void validate(const cs::Scene &scene) {
    const auto &d = scene.desc;
    const auto &sim = d.simulation;
    const auto &c = d.contact;
    if (scene.n_free != 540 || d.bodies.size() != 54 || d.colliders.size() != 4 || sim.dt != 0.004 ||
        sim.frames != 1815 || sim.save_every != 5 || !sim.save_npy || d.newton.inner_max_iters != 1 ||
        d.newton.early_accept_velocity_tol != 0 || d.newton.increment_velocity_tol != 0.0005 ||
        d.linear_solver.rel_tol != 1e-4 || c.K_min != 2 || c.epsilon != 0.001 || c.d_hat != 0.0002 ||
        c.inversion_free != "off" || c.drop_parallel_edge_pairs || c.friction.normal_force != "paper" ||
        c.stall.max_adaptations != 0 || !d.logging.debug_check_penetration || !c.enable || !c.friction.enable)
        throw std::runtime_error("expected the 4 ms realtime shuffle input");
    for (int i = 0; i < 54; ++i) {
        const auto &card = d.bodies[i];
        if (card.type != "cloth" || card.thickness != 0.00005 || scene.bodies[i].local_to_global.size() != 10 ||
            card.dirichlet.size() != 2 || card.dirichlet[0].release_frame != 275 ||
            card.dirichlet[1].release_frame != 225)
            throw std::runtime_error("unexpected deck geometry or release");
    }
}
} // namespace
int main(int argc, char **argv) try {
    if (argc != 3) throw std::invalid_argument("usage: shuffle scene.json output_directory");
    int n = 0;
    CHECK(cudaGetDeviceCount(&n));
    if (n != 1) throw std::runtime_error("select a single free GPU with CUDA_VISIBLE_DEVICES");
    cudaDeviceProp device{};
    CHECK(cudaGetDeviceProperties(&device, 0));
    auto desc = cs::load_scene_desc(argv[1]);
    auto scene = cs::build_scene(desc);
    validate(scene);
    const auto &sim = desc.simulation;
    rt::ShellStep shell(scene);
    fs::path root(argv[2]);
    if (!fs::create_directory(root)) throw std::runtime_error("choose a new output directory");
    auto cfg = cs::scene_desc_to_json(desc);
    cfg["realtime"] = {{"backend", "FEM shell"},
                       {"preconditioner", "per-card block Jacobi"},
                       {"pcg_criterion", "relative preconditioned residual squared"},
                       {"device", device.name},
                       {"velocity_predictor", shell.st.predictor},
                       {"ipc_hessian_weight", shell.st.radial_weight}};
    std::ofstream(root / "resolved_config.json") << cfg.dump(2) << '\n';
    cs::CsvWriter csv;
    csv.open((root / "stats.csv").string(), cs::step_stats_columns());
    std::ofstream audit(root / "audit.csv");
    audit.exceptions(std::ios::failbit | std::ios::badbit);
    audit << "frame,begin_ns,end_ns,max_pcg_ratio\n" << std::setprecision(17);
    Eigen::Matrix3Xi faces(3, scene.surf_tris.size());
    for (int i = 0; i < faces.cols(); ++i)
        for (int j = 0; j < 3; j++)
            faces(j, i) = scene.surf_tris[i][j];
    cnpy::npy_save((root / "surface_faces.npy").string(), faces.data(), {size_t(faces.cols()), size_t(3)});
    const auto save = [&](int frame) {
        Eigen::Matrix3Xd x;
        shell.download(x);
        Eigen::Matrix<float, 3, Eigen::Dynamic> xf = x.cast<float>();
        cnpy::npy_save((root / ("x_" + std::to_string(frame) + ".npy")).string(), xf.data(),
                       {size_t(xf.cols()), size_t(3)});
        if (sim.save_bgeo)
            cs::write_bgeo_tris((root / ("surface_" + std::to_string(frame) + ".bgeo")).string(), x, faces);
    };
    save(0);
    auto origin = rt::Clock::now();
    auto ns = [&] {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(rt::Clock::now() - origin).count();
    };
    double total = 0.;
    for (int i = 0; i < sim.frames; i++) {
        auto start = ns();
        shell.step(i);
        auto end = ns();
        shell.stats.time_ms = double(end - start) * 1.e-6;
        total += shell.stats.time_ms;
        csv.row(cs::step_stats_row(shell.stats));
        csv.flush();
        audit << i << ',' << start << ',' << end << ',' << shell.report.maxResidual << '\n';
        if ((i + 1) % sim.save_every == 0) save(i + 1);
    }
    audit.close();
    std::cout << device.name << " " << sim.frames << " steps, " << total << " ms of physics\n";
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
