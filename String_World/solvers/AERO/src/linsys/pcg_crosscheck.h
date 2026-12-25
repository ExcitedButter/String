#pragma once
// pcg_crosscheck.h - S7 S3's in-process crosscheck of the two fused CG kernels (doc/aero-s7-performance-spec.md section 3.4 row
// S3; the S7 phase-1 plan's P-R10 and Task 15). With CS_PCG_CROSSCHECK=1 in the environment (read once), every fused solve on the
// host path (Pcg::solve_fused) also runs the other kernel on the same system into a scratch iterate and logs both iteration
// counts and the relative difference of the two iterates ("pcg crosscheck: classic N pipelined M iterations, |dx|/|x| R", with
// each kernel's GPU time from CUDA events around its launch); the run's own x and statistics are the chosen kernel's. The device
// Newton path (Pcg::solve_async) is never crosschecked.
// Plain C++ (no CUDA header), for the runners.
#include <string>

namespace cs {

// "pcg crosscheck summary: N solves, the largest iteration difference D, the largest relative difference R (...); the kernels in
// all: classic I iterations in T ms, pipelined ..." over the process's crosschecked solves so far; "" when no solve was
// crosschecked (pcg_fused.cu)
std::string pcg_crosscheck_summary();

}  // namespace cs
