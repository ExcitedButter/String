// A FluidEuler built and driven inside air, for code outside air (the test_air_* tests) that cannot include FluidEuler.h:
// a translation unit that includes it compiles FluidEuler's kernels, whose device code calls __device__ functions
// defined in air's sources, and air.lib (device-linked by CUDA_RESOLVE_DEVICE_SYMBOLS) does not resolve those for
// another device link; with /utf-8 it would also read the GBK comments of PoissonIOFunc.h (src/air/README.md).
#pragma once
#include "Common.h"      // json
#include "GMGSolver.h"   // SolveResult; HADeviceGrid and Tile through PoissonGrid.h
#include <memory>

class FluidEuler;

namespace air {

class EulerHandle {
public:
    // a FluidEuler initialised from a config's "scene" object (FluidEuler::init), with no driver loop
    explicit EulerHandle(json& scene);
    ~EulerHandle();
    EulerHandle(const EulerHandle&) = delete;
    EulerHandle& operator=(const EulerHandle&) = delete;

    // the current grid, FluidEuler::grid_ptrs.back()
    HADeviceGrid<Tile>& grid();
    // FluidEuler::project of the current grid's velocity at the given time
    void project(double time);
    // FluidEuler::mLastSolve, the result of the last project's solve
    const SolveResult& last_solve() const;

private:
    std::unique_ptr<FluidEuler> mFluid;
};

}  // namespace air
