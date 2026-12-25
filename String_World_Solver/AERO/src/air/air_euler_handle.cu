// air::EulerHandle (air_euler_handle.h): the only translation unit of this access that includes FluidEuler.h.
#include "air_euler_handle.h"
#include "FluidEuler.h"

namespace air {

EulerHandle::EulerHandle(json& scene) : mFluid(std::make_unique<FluidEuler>()) { mFluid->init(scene); }

EulerHandle::~EulerHandle() = default;

HADeviceGrid<Tile>& EulerHandle::grid() { return *mFluid->grid_ptrs.back(); }

void EulerHandle::project(double time) { mFluid->project(grid(), Tile::u_channel, time); }

const SolveResult& EulerHandle::last_solve() const { return mFluid->mLastSolve; }

}  // namespace air
