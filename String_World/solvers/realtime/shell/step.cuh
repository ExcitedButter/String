#pragma once
#include "elastic.cuh"
#include "graph.cuh"
namespace rt {
#ifdef COUPLED_SHELL
// The reduced air energy lives in displacement coordinates. Include its
// quadratic form in both sides of every backtracking comparison.

__global__ void added_mass(State st, Matrix m, const V *pos, double *e, bool force) {
    int i = (blockIdx.x * blockDim.x + threadIdx.x) / 32, lane = threadIdx.x % 32, n = m.n * 3;
    if (i >= n) return;
    const double *x = reinterpret_cast<const double *>(pos), *prev = reinterpret_cast<const double *>(st.prev);
    double y = 0;
    for (int k = lane; k < n; k += 32)
        y += m.added[k + n * i] * (x[k] - prev[k]);
    y = warp_sum(y);
    if (!lane) {
        double b = st.h * m.forcing[i];
        if (force) {
            if (st.free(i / 3)) reinterpret_cast<double *>(m.g)[i] += y - b;
        }
        atomicAdd(e, (.5 * y - b) * (x[i] - prev[i]));
    }
}

#endif
struct ShellStep {
    const Scene &scene;
    SceneBuffers sb;
    ElementCache cache;
    BendingSystem bend;
    LinSys lin;
    Detector detector;
    Array<double> energy, scratch, angle;
    Array<Report> result;
    State st{};
    Report report{};
    Eigen::Matrix3Xd targets;
    std::vector<int> mask;
    std::vector<V> host;
    StepStats stats;
    double decay;
    explicit ShellStep(const Scene &s) : scene(s), bend(s) {
        sb.upload(scene);
        cache.resize(s.n_tets);
        rest_angles(s, bend.spmv_view(1.), angle);
        targets = s.x0;
        host.resize(s.n_vertices);
        mask.resize(s.n_free);
        sb.upload_held(mask);
        int group = std::min(10, (int)s.bodies[0].local_to_global.size());
        lin.init(s.n_free, group, sb.held.data());
        detector.init(scene, sb);
        int size = std::max(s.n_free, s.n_tets);
        energy.resize(8);
        scratch.resize(2 * size + 2048);
        result.resize(1);
        auto &cd = s.desc.contact;
        auto &n = s.desc.newton;
        decay = cd.decay_factor;
        st = {sb.x_prev.data(),
              sb.v.data(),
              sb.x_anchor.data(),
              sb.x_hat.data(),
              sb.x_target.data(),
              sb.x_tilde.data(),
              sb.held.data(),
              sb.mass.data(),
              sb.thickness.data(),
              s.n_free,
              s.n_vertices,
              sb.dt,
              0.,
              cd.friction.eps_v,
              cd.d_hat,
              n.line_search.energy_tolerance,
              n.increment_velocity_tol,
              s.desc.linear_solver.rel_tol,
              cd.epsilon,
              cd.alpha_lower_bound,
              n.inner_max_iters,
              cd.max_outer_iters,
              cd.K_min,
              s.desc.linear_solver.max_iters,
              result.data()};
#ifdef COUPLED_SHELL
        st.predictor = 1.;
        st.anticipation = .14;
        st.refine_toi = 1;
#else
        st.radial_weight = .75;
        st.anticipation = -1.;
#endif
        if (scene.n_body_vertices != scene.n_free || scene.planes.size() != 1 || !scene.spheres.empty() ||
            !cd.enable || !cd.friction.enable ||
#ifndef COUPLED_SHELL
            bend.plastic() ||
#endif
            bend.empty())
            throw std::runtime_error("expected frictional shells with held regions and one plane");
        for (auto &m : s.materials)
            if (m.model != MaterialModel::ClothStVK) throw std::runtime_error("StVK shell only");
        CHECK(cudaDeviceSynchronize());
    }
    void read() {
        CHECK(cudaMemcpy(&report, st.out, sizeof(Report), cudaMemcpyDeviceToHost));
        if (report.failed || report.unconverged)
            throw std::runtime_error("invalid solve code " + std::to_string(report.failed) + " / " +
                                     std::to_string(report.unconverged) + " unconverged PCG solves at " +
                                     std::to_string(stats.frame));
    }
    void begin(int frame, double h, double t_end = 0.) {
        auto &cd = scene.desc.contact;
        stats = StepStats{};
        stats.frame = frame;
        st.h = h;
#ifdef COUPLED_SHELL
        scene.evaluate_targets_at(t_end, targets);
        scene.held_mask_at(t_end, mask);
#else
        scene.evaluate_targets(frame, targets);
        scene.held_mask(frame, mask);
#endif

        for (int i = 0; i < st.nv; i++)
            host[i] = to_real3(targets.col(i));
        sb.upload_targets(host);
        sb.upload_held(mask);
        if (cd.mu_mode == "fixed")
            st.mu = *cd.mu_fixed;
        else {
            fem_element_cache(sb, st.prev, cache, true);
            st.mu = cd.mu_scale * fem_max_diagonal(sb, cache, h * h, scratch);

#ifndef COUPLED_SHELL
            if (cd.mu_max) st.mu = std::min(st.mu, *cd.mu_max);
#endif
        }
        initialize<<<blocks(st.nv), 128>>>(st, sb.gravity, st.predictor);
        detector.begin(st);
    }
    // The two graphs bind the alternating active-set buffers. No
    // state is replayed. Launches consume this step's live GPU arrays.
    Recorded graphs[2][2];
    void record(Recorded &g) {
        g.reset();
        g.pairs = detector.c.c;
        g.h = st.h;
        Stream q;
        cudaGraph_t graph = nullptr;
        CHECK(cudaStreamCreateWithFlags(&q, cudaStreamNonBlocking));
        CHECK(cudaGraphCreate(&graph, 0));
        Conditional repeat, retry;
        CHECK(cudaGraphConditionalHandleCreate(&repeat, graph, 1, cudaGraphCondAssignDefault));
        CHECK(cudaStreamBeginCaptureToGraph(q, graph, nullptr, nullptr, 0, cudaStreamCaptureModeThreadLocal));
        cudaGraph_t loop = loop_body(graph, repeat, q);
        cudaGraph_t same = nullptr;
        CHECK(cudaStreamEndCapture(q, &same));
        CHECK(cudaGraphConditionalHandleCreate(&retry, loop, 0, cudaGraphCondAssignDefault));
        CHECK(cudaStreamBeginCaptureToGraph(q, loop, nullptr, nullptr, 0, cudaStreamCaptureModeThreadLocal));
        auto &m = lin.m;
        V *tmp = sb.x_ls0.data();
        double *e = energy.data();
        Sheet sheet(sb, bend.spmv_view(st.h * st.h), angle.data());
        detector.linearize(st, m, q);
        lin.start(st, q);
        CHECK(cudaMemsetAsync(e, 0, 6 * sizeof(double), q));
        stvk_blocks<<<blocks(9 * sheet.nt, 64), 64, 0, q>>>(st, m, sheet, e + 1);
        hinge_blocks<<<blocks(16 * sheet.nb, 64), 64, 0, q>>>(st, m, sheet, e + 2);
        contact_blocks<<<256, 128, 0, q>>>(st, detector.c, m, decay, e);
        mass_energy<<<blocks(st.n), 128, 0, q>>>(st, e);
#ifdef COUPLED_SHELL
        added_mass<<<blocks(96 * st.n), 128, 0, q>>>(st, m, st.x, e, true);
#endif
        lin.solve(st, q);
        auto trial = [&](bool first) {
            if (first)
                pack_trial<<<blocks(st.nv), 128, 0, q>>>(st, st.x, m.step, tmp, 1.);
            else {
                CHECK(cudaMemsetAsync(e + 3, 0, 3 * sizeof(double), q));
                smaller_step<<<blocks(st.n), 128, 0, q>>>(st, m.step, tmp);
            }
            potential<<<blocks(CAP), 128, 0, q>>>(st, detector.c, tmp, decay, e + 3);
            elastic_cost<<<blocks(sheet.nt + sheet.nb, 32), 32, 0, q>>>(sheet, tmp, e + 4);
#ifdef COUPLED_SHELL
            added_mass<<<blocks(96 * st.n), 128, 0, q>>>(st, m, tmp, e + 3, false);
#endif
            assess<<<1, 1, 0, q>>>(st, e, retry, scene.desc.newton.line_search.max_halvings, first);
        };
        trial(true);
        cudaGraph_t halving = loop_body(loop, retry, q);
        CHECK(cudaMemcpyAsync(st.x, tmp, st.n * sizeof(V), cudaMemcpyDeviceToDevice, q));
        detector.update(st, q);
        reset_alpha<<<1, 1, 0, q>>>(st);
        detector.sweep(st, 0, q);
        advance<<<blocks(st.nv), 128, 0, q>>>(st);
        decide_loop<<<1, 1, 0, q>>>(st, repeat);
        CHECK(cudaStreamEndCapture(q, &same));
        CHECK(cudaStreamBeginCaptureToGraph(q, halving, nullptr, nullptr, 0, cudaStreamCaptureModeThreadLocal));
        trial(false);
        CHECK(cudaStreamEndCapture(q, &same));
        CHECK(cudaGraphInstantiate(&g.exec, graph, 0));
        CHECK(cudaGraphUpload(g.exec, q));
        CHECK(cudaStreamSynchronize(q));
        CHECK(cudaStreamDestroy(q));
        CHECK(cudaGraphDestroy(graph));
    }
    void launch() {
        auto &pair = graphs[st.h != scene.desc.simulation.dt];
        Recorded &g = pair[pair[0].pairs && pair[0].pairs != detector.c.c];
        if (!g.exec || st.h != g.h) record(g);
        CHECK(cudaGraphLaunch(g.exec, 0));
        read();
        if (!report.complete) throw std::runtime_error("incomplete recorded solve");
    }

    void finish(Tick t) {
        detector.finish(st);
        if (scene.desc.logging.debug_check_penetration) detector.sweep(st, 2);
        finish_step<<<blocks(st.nv), 128>>>(st);
        read();
        stats.outer_iters = report.outer;
        stats.inner_newton = report.inner;
        stats.pcg_iters_total = report.its;
        stats.pcg_iters_avg = double(report.its) / std::max(1, report.inner);
        stats.line_search_halvings = report.halves;
        stats.alpha_min = report.amin;
        stats.alpha_mean = report.sum / report.outer;
        stats.beta_final = report.beta;
        stats.outer_continued = report.continued;
        stats.mu = report.mu;
        stats.candidates = report.candidates;
        stats.hits = report.hits;
        stats.kept = report.kept;
        stats.removed = report.removed;
        stats.pairs_pt = report.pt;
        stats.pairs_ee = report.ee;
        stats.pairs_ph = report.ph;
        stats.energy = report.lastE;
        stats.time_ms = ms(t);
    }
    // Include target evaluation, transfers, graph work, CCD and the synchronous final read.
    void step(int frame) {
        auto t = Clock::now();
        begin(frame, scene.desc.simulation.dt);
        launch();
        finish(t);
    }
    void download(Eigen::Matrix3Xd &pos) {
        pos.resize(3, st.nv);
        CHECK(cudaMemcpy(pos.data(), st.anchor, st.nv * sizeof(V), cudaMemcpyDeviceToHost));
    }
};
} // namespace rt
