#pragma once

#include "PoissonGrid.h"
#include <Eigen/Dense>
#include <cooperative_groups.h>//aero_solver (S7 phase 1's final review, fix round B, src/cirrus/IMPORT.md): AddWarpCount's coalesced group
#include <cooperative_groups/reduce.h>


__hostdev__ T QuadraticKernelFast(const T x);
__hostdev__ T QuadraticKernel(const T x);
__hostdev__ T QuadraticKernelDerivativeFast(const T x);
__hostdev__ T QuadraticKernelDerivative(T x);

//__device__ void VelocityJacobian(HATileAccessor<Tile>& acc, HATileInfo<Tile>& info, const Coord& l_ijk, const Vec& pos, const int node_u_channel, const T h, Eigen::Matrix3<T>& jacobian);
__hostdev__ Vec MatrixTimesVec(const Eigen::Matrix3<T>& A, const Vec& b);

//calculate velocities on leaf nodes and interpolate velocities at face centers on GHOST and NONLEAF tiles
void InterpolateVelocitiesAtAllTiles(HADeviceGrid<Tile>& grid, const int u_channel, const int tmp_u_node_channel);

__device__ void KernelScatterVelocityComponentMAC2(const HATileAccessor<Tile>& acc, const int level, const int axis, const int u_channel, const int uw_channel, const Vec& pos, const Vec& vel, const Eigen::Matrix3<T>& gradu);
__device__ bool KernelIntpVelocityAndJacobianMAC2AtGivenLevel(const HATileAccessor<Tile>& acc, const int level, const Vec& pos, const int u_channel, Vec& vel, Eigen::Matrix3<T>& jacobian);
__device__ bool KernelIntpVelocityAndJacobianMAC2(const HATileAccessor<Tile>& acc, const int fine_level, const int coarse_level, const Vec& pos, const int u_channel, Vec& vel, Eigen::Matrix3<T>& jacobian);
//aero_solver (S7 A15, src/cirrus/IMPORT.md): the sampler above with the level that resolved the sample returned (-1: none, the zero
//velocity and Jacobian): a copy of its loop, the same velocity and Jacobian (the boolean sampler is left as upstream wrote it)
__device__ int KernelIntpVelocityAndJacobianMAC2Level(const HATileAccessor<Tile>& acc, const int fine_level, const int coarse_level, const Vec& pos, const int u_channel, Vec& vel, Eigen::Matrix3<T>& jacobian);

//aero_solver (S7 A15, the plan's Task 11, src/cirrus/IMPORT.md): the step limit's counters. StepLimitCounters: device counters of the
//air's step record, which air::AirSolver sets into FluidEuler::mStepLimit (nullptr, the default: nothing is counted, Cirrus's own runs):
//the particles the advection erased at a level mismatch (its block's level test and the two sampling failures where the quadratic
//stencil reads a missing tile of its level), the particles MarkParticlesOutsideFluidRegionAsInvalid erased, and the NFM pass's velocity
//samples, those that no level resolved and those resolved at a level coarser than their face's tile. trace (test-only,
//air::TraceStepLimit): every counted item's count also written into a slot of its kind (kStepLimitTraceHeader + kind * trace_capacity
//+ slot, slot from the kind's counter trace[kind]; an item past the capacity is counted there, not written), which the host sums
struct StepLimitCounters {
	unsigned long long* erased_level = nullptr;
	unsigned long long* erased_outside = nullptr;
	unsigned long long* nfm_samples = nullptr;
	unsigned long long* nfm_unresolved = nullptr;
	unsigned long long* nfm_coarser = nullptr;
	uint32_t* trace = nullptr;
	int trace_capacity = 0;
};
enum StepLimitTraceKind : int { kTraceErasedLevel = 0, kTraceErasedOutside = 1, kTraceNfmSamples = 2, kTraceNfmUnresolved = 3, kTraceNfmCoarser = 4, kNumStepLimitTraceKinds = 5 };
constexpr int kStepLimitTraceHeader = 8;//the kinds' slot counters, then the kinds' slots
//one face's samples (the NFM pass's cell: its three faces' marches), in registers: those taken, those resolved at no level, those
//resolved at a level coarser than face_level (below 2^32: 3 axes x 4 samples x flowmap_stride steps)
struct NfmTally { unsigned int samples = 0, unresolved = 0, coarser = 0; int face_level = 0; };

//the inline device functions of the counters (FlowMap.cu, FMParticles.cu and FluidEuler.h's NFM pass call them: defined here, inline)
__device__ __forceinline__ void TallySample(NfmTally* tally, const int level) {//a sample's level into the tally (none: nullptr)
	if (!tally) return;
	++tally->samples;
	if (level < 0) ++tally->unresolved;
	else if (level < tally->face_level) ++tally->coarser;
}

//aero_solver (S7 phase 1's final review, fix round B, src/cirrus/IMPORT.md): the sum over cooperative_groups::coalesced_threads(), the CUDA
//programming guide's supported idiom for a warp collective at a point reached after divergence (the callers count after a particle's or
//a face's branches). It was __reduce_add_sync(__activemask(), v), which is undefined there: under independent thread scheduling two
//lanes may read different masks, and a *_sync collective needs every lane of its mask to pass that same mask. cg::reduce of unsigned
//ints with cg::plus over a coalesced group is the group's __reduce_add_sync on sm_80 and later; the group's first thread adds the sum.
//The same counts (integer sums, in any order), one atomic a warp
__device__ __forceinline__ void AddWarpCount(unsigned long long* counter, const unsigned int v) {//one atomic a warp (the active threads' sum)
#if defined(__CUDA_ARCH__) && __CUDA_ARCH__ >= 800
	const cooperative_groups::coalesced_group g = cooperative_groups::coalesced_threads();
	const unsigned int sum = cooperative_groups::reduce(g, v, cooperative_groups::plus<unsigned int>());
	if (g.thread_rank() == 0 && sum != 0) atomicAdd(counter, (unsigned long long)sum);
#else
	if (v != 0) atomicAdd(counter, (unsigned long long)v);
#endif
}

__device__ __forceinline__ void TraceStepLimitItem(const StepLimitCounters& c, const int kind, const unsigned int value) {//test-only (trace)
	if (c.trace == nullptr || value == 0) return;
	const unsigned int slot = atomicAdd(&c.trace[kind], 1u);
	if (slot < unsigned(c.trace_capacity)) c.trace[kStepLimitTraceHeader + size_t(kind) * size_t(c.trace_capacity) + slot] = value;
}

__device__ __forceinline__ void TraceFace(const StepLimitCounters& c, const NfmTally& t) {//test-only: one face's three counts
	TraceStepLimitItem(c, kTraceNfmSamples, t.samples);
	TraceStepLimitItem(c, kTraceNfmUnresolved, t.unresolved);
	TraceStepLimitItem(c, kTraceNfmCoarser, t.coarser);
}

#ifdef AERO_NFM_TRACE
//aero_solver (S7 phase 2 Task 10b, src/cirrus/IMPORT.md): the silent-zero NFM samples' trace, compiled only with -DAERO_NFM_TRACE=ON
enum NfmTraceClass : int { kNfmOutside = 0, kNfmBoundary = 1, kNfmBelowCoarse = 2, kNfmLevelEdge = 3, kNfmOther = 4, kNfmClasses = 5 };
struct NfmTraceRecord { float x, y, z; signed char cls, stage, face_level, leaf_level; };//16 bytes
struct NfmTraceState {
	unsigned long long hist[kNfmClasses][4][8];//class x RK4 stage x face level (clamped to 0..7)
	unsigned long long overflow;//records past the capacity
	unsigned int n_records, capacity;
	NfmTraceRecord* records;
};
void NfmTraceSetState(NfmTraceState* d_state);//the device pointer the march reads (cudaMemcpyToSymbolAsync on the per-thread stream)
__device__ void NfmTraceUnresolved(const HATileAccessor<Tile>& acc, int coarse_level, const Vec& pos, int stage, int face_level);
#endif

__device__ void VelocityAndJacobian(const HATileAccessor<Tile>& acc, const Vec& pos, const int node_u_channel, Vec& vel, Eigen::Matrix3<T>& jacobian);
__device__ void RK2ForwardPositionAndF(const HATileAccessor<Tile>& acc, const int fine_level, const int coarse_level, const T dt, const int u_channel, const int node_u_channel, Vec& pos, Eigen::Matrix3<T>& F);
//aero_solver (S7 A15, src/cirrus/IMPORT.md): tally, when given, counts the four samples' levels (TallySample) after the step's last
//update; nullptr counts nothing
__device__ void RK4ForwardPositionAndF(const HATileAccessor<Tile>& acc, const int fine_level, const int coarse_level, const T dt, const int u_channel, const int node_u_channel, Vec& phi, Eigen::Matrix3<T>& F, NfmTally* tally = nullptr);
//__device__ bool RK4ForwardPositionAndFAtGivenLevel(const HATileAccessor<Tile>& acc, const int level, const T dt, const int u_channel, const int node_u_channel, Vec& phi, Eigen::Matrix3<T>& F, const T eps);
__device__ void RK2ForwardPositionAndT(const HATileAccessor<Tile>& acc, const int fine_level, const int coarse_level, const T dt, const int u_channel, const int node_u_channel, Vec& pos, Eigen::Matrix3<T>& matT);
__device__ void RK4ForwardPositionAndT(const HATileAccessor<Tile>& acc, const int fine_level, const int coarse_level, const T dt, const int u_channel, const int node_u_channel, Vec& phi, Eigen::Matrix3<T>& matT);
__device__ bool RK4ForwardPositionAndTAtGivenLevel(const HATileAccessor<Tile>& acc, const int level, const T dt, const int u_channel, const int node_u_channel, Vec& phi, Eigen::Matrix3<T>& matT);

//void AdvectGridImpulseRK4Forward(HADeviceGrid<Tile>& last_grid, const int last_u_channel, const int last_node_u_channel, const T dt, HADeviceGrid<Tile>& nxt_grid, const int nxt_u_channel);
//aero_solver (S7 A15, src/cirrus/IMPORT.md): tally passed to every stage's RK4ForwardPositionAndF (nullptr: nothing counted), here and in
//NFMBackMarchPsiAndTAtWalls below
__device__ void NFMBackMarchPsiAndT(const HATileAccessor<Tile>* accs_d_ptr, const int fine_level, const int coarse_level, const double* time_steps_d_ptr, const int u_channel, const int node_u_channel, const int start_step, const int end_step, Vec& psi, Eigen::Matrix3<T>& matT, NfmTally* tally = nullptr);
//aero_solver (S2 P9, section 4.7(b), src/cirrus/IMPORT.md): NFMBackMarchPsiAndT with each stage tested at walls: stage i (on grid i)
//is walked, from psi before it to psi after it, against grid i's wall bits at wall_level (FirstWallCrossing, src/air/wall_cross.cuh);
//a crossing stops the march. Returns the grid index of the stage that crossed, or -1 when none did (psi and matT are then those of
//NFMBackMarchPsiAndT's stages, the same in the same order). wall_level < 0 walks nothing. With a sheet every face on the NFM path
//marches through this function, a face off the band with wall_level -1: two functions of about 8,000 instructions each, run side by
//side by the warps of one pass, made the pass 15 % slower (the band faces' march alone 1.8 times as slow), one does not
__device__ int NFMBackMarchPsiAndTAtWalls(const HATileAccessor<Tile>* accs_d_ptr, const int fine_level, const int coarse_level, const double* time_steps_d_ptr, const int u_channel, const int node_u_channel, const int start_step, const int end_step, const int wall_level, Vec& psi, Eigen::Matrix3<T>& matT, NfmTally* tally = nullptr);
__device__ void NFMBackQueryImpulseAndT(const HATileAccessor<Tile>* accs_d_ptr, const int fine_level, const int coarse_level, const double* time_steps_d_ptr, const int u_channel, const int node_u_channel, const int start_step, const int end_step, Vec& psi, Vec& impulse, Eigen::Matrix3<T>& matT);

void CalculateVorticityMagnitudeOnLeafs(HADeviceGrid<Tile>& grid, const int fine_level, const int coarse_level, const int u_channel, const int tmp_u_node_channel, const int vor_channel);
//aero_solver: no cv_channel, the cell-centre velocity is no longer written (S2 P12, src/cirrus/IMPORT.md)
void CalculateVelocityAndVorticityMagnitudeOnLeafFaceCenters(HADeviceGrid<Tile>& grid, const int fine_level, const int coarse_level, const int u_channel, const int tmp_u_node_channel, const int vor_channel);