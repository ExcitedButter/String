#pragma once
// The canary of S7 section 4.1 item 2: three short measurements of the GPU's state. Their idle values (the median of 5 runs on the
// idle machine, output/s7/canary_idle.json) let a timed run count as idle only if the canary before and after it is within 5 %
// on all three (tool/aero_v7.py canary_within). Whatever else shares the GPU, under whatever name, moves them. Each measure is a
// median over repeats after a warm-up, and the longest runs first so that the GPU has left its idle clocks: single short
// measurements spread 7-9 % between runs on the idle machine (S7 phase 1 Task 0), more than the 5 % they serve.
//   air_ms_per_step  (iii) app/config/air/v2_plate_impulsive_l5.json's box through the air facade, its plate passed as the facade's
//                          sheet and prescribed at 0.2 m/s along +z (the Poisson solve's bandwidth): 6 steps untimed (the scene's
//                          flow-map ring, flowmap_stride 5, filled), then the median of 7 steps (begin_step + commit, ms)
//   pcg_us_per_iter  (ii)  the fused PCG on a fixed synthetic 2,963-row block system, 200 iterations a solve (the barrier latency):
//                          one solve untimed, then the median of 7 solves' time an iteration (us)
//   launch_us        (i)   launches of an empty kernel, each followed by cudaStreamSynchronize: 200 untimed, then the median round
//                          trip of 2,000 (us)
#include <string>

namespace canary {

struct Result {
    double launch_us = 0, pcg_us_per_iter = 0, air_ms_per_step = 0;
};

// root: the repository root (the scene and the plate are read below it). Throws std::runtime_error on a CUDA or an air error.
Result run(const std::string& root);
// one line: {"launch_us": .., "pcg_us_per_iter": .., "air_ms_per_step": ..}
std::string to_json(const Result& r);

}  // namespace canary
