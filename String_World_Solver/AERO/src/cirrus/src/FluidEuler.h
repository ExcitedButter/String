//////////////////////////////////////////////////////////////////////////
// Fluid Euler
// Copyright (c) (2022-), Bo Zhu, Mengdi Wang
// This file is part of MESO, whose distribution is governed by the LICENSE file.
//////////////////////////////////////////////////////////////////////////
#pragma once

#include "Simulator.h"
#include "FluidParams.h"
#include "Random.h"//aero_solver: was commented out; the reseeding RNG is a member (src/cirrus/IMPORT.md)
#include "GPUTimer.h"
#include "PoissonSolver.h"

#include "PoissonIOFunc.h"
#include "air_dump.h"
#include "FMParticles.h"
#include "wall_block.cuh"//aero_solver: the wall bits of the cell-type byte and the side table (src/air/wall_block.cuh, S2 P3)
#include "wall_cross.cuh"//aero_solver: the advection at walls (src/air/wall_cross.cuh, S2 P9, section 4.7)
#include "air_nvtx.h"//aero_solver: S7's NVTX ranges (src/air/air_nvtx.h, src/cirrus/IMPORT.md)
#include "air_stage_events.h"//aero_solver: S7 P5's stage marks from cudaEvents (src/air/air_stage_events.h, src/cirrus/IMPORT.md)


#include <sys/types.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/sysinfo.h>
#endif

__device__ Vec NFMErodedAdvectionPoint(const int axis, const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const Coord& l_ijk);

//set all face velocities that has a neumann neighbor to 0
void ClearAllNeumannNeighborFaces(HADeviceGrid<Tile>& grid);

//void CalculateVorticityMagnitudeOnLeafs(HADeviceGrid<Tile>& grid, const int u_channel, const int tmp_u_node_channel, const int vor_channel);
void MarkOldParticlesAsInvalid(thrust::device_vector<Particle>& particles, const T current_time, const T particle_life);




//__device__ Vec RK4ForwardPosition(const HATileAccessor<Tile>& acc, const Vec& pos, const double dt, const int u_channel, const int node_u_channel);
__device__ Vec SemiLagrangianBackwardPosition(const HATileAccessor<Tile>& acc, const Vec& pos, const T dt, const int u_channel, const int node_u_channel);
//void AdvectParticlesRK2Forward(HADeviceGrid<Tile>& grid, const int u_channel, const int node_u_channel, const double dt, thrust::device_vector<Particle>& particles_d);

int LockedRefineWithNonBoundaryNeumannCellsOneStep(const T current_time, HADeviceGrid<Tile>& grid, const FluidParams params, const int tmp_channel, bool verbose);
//aero_solver: rng and global_particle_counter were function statics (src/cirrus/IMPORT.md). S7 A9: the cells to seed compacted on the
//device and read back in index order; check (air::kCheckReseed, test-only) compares the particles with the full readback's
void ReseedParticles(HADeviceGrid<Tile>& grid, const FluidParams& params, const int tmp_channel, const double current_time, const int num_particles_per_cell, thrust::device_vector<Particle>& particles, RandomGenerator& rng, uint64_t& global_particle_counter, air::Crosscheck* check = nullptr);

//aero_solver (S2 P2, sections 3.2, 4.1, 4.6, src/cirrus/IMPORT.md): what air::AirSolver adds to the adaptation of a step.
//mark_locked runs before every refine pass and every coarsen pass (RefineWithParticles, CoarsenWithParticles: the band
//marking, which sets the leaf tiles' mIsLockedRefine), after_adapt once, between the coarsen and the P2G (the per-step reset
//of the new grid's wall bits and block indices, the wall build, the tile-hash load check). An empty function does nothing;
//without hooks (the Driver's Advance) the step is upstream's.
//aero_solver (S2 P9, sections 3.2, 4.7, src/cirrus/IMPORT.md): walls, the sheet at x^n and its lists for the advection at walls
//(src/air/wall_cross.cuh): the particles' test on last, the band faces' back-march walk and the P2G's skip; nullptr (no sheet)
//leaves the advection upstream's
struct AdaptHooks {
	std::function<void(HADeviceGrid<Tile>&)> mark_locked;
	std::function<void(HADeviceGrid<Tile>&)> after_adapt;
	const AdvectionWalls* walls = nullptr;
};

class FluidEuler : public Simulator {
public:
	using Tile = PoissonTile<T>;
	using Coord = nanovdb::Coord;

	//aero_solver (S2 P13, section 4.12, src/cirrus/IMPORT.md): upstream's int mNumParticlesPerCell = 8 is the scene's particles_per_cell,
	//FluidParams::mParticlesPerCell (default 8)
	int time_step_counter = 0;

	//aero_solver (S7 A7, P-R13, src/cirrus/IMPORT.md): the ring's tile pool (src/air/air_tile_pool.h), made by init before the first grid and
	//shared by every grid of the ring (init's, deepCopy's); declared before the grids so that it is destroyed after them (a grid gives its
	//tiles back to it). mCrosscheck (air::AirSolver's, set before init; nullptr for the Driver) is handed to every grid: the device tables'
	//and the children's checks (kCheckAdaptUpload, kCheckChildren). mAdaptPasses: the step's refine and coarsen passes (S7 A8, the air
	//ledger's adapt_passes), zeroed at AdvanceBegin
	std::unique_ptr<air::TilePool<Tile>> mTilePool;
	air::Crosscheck* mCrosscheck = nullptr;
	int mAdaptPasses = 0;
	//aero_solver (S7 A15, the plan's Task 11, src/cirrus/IMPORT.md): the step limit's counters (FlowMap.h), the air's step record's (set by
	//air::AirSolver; nullptr, the default: nothing counted, the Driver's runs), passed to MarkParticlesOutsideFluidRegionAsInvalid, the
	//particles' advection and the NFM pass; mNfmChain, the last NFM pass's chain (the grids [start, end) of mAccsD it marched along, the test
	//hooks' marches)
	StepLimitCounters mStepLimit;
	int mNfmChain[2] = {-1, -1};

	std::shared_ptr<HADeviceGrid<Tile>> nfm_query_grid_ptr;
	std::vector<std::shared_ptr<HADeviceGrid<Tile>>> grid_ptrs;
	std::vector<double> time_steps;
	//std::shared_ptr<HADeviceGrid<Tile>> grid_ptr;
	//std::shared_ptr<HADeviceGrid<Tile>> last_grid_ptr;
	//thrust::device_vector<Particle> particles;
	//std::vector<thrust::device_vector<Particle>> level_particles;
	thrust::device_vector<Particle> particles;
	thrust::device_vector<ParticleRecord> records_d;
	thrust::device_vector<int> tile_prefix_sum_d;

	FluidParams mParams;

	//aero_solver (S2 P12, src/cirrus/IMPORT.md): the last projection's solve; the reseeding RNG and particle counter, which
	//were function statics of ReseedParticles, so that they belong to the solver object. Upstream's cell_center_vel_channel
	//(3) is gone: the cell-centre velocity is no longer written into channels 3-5
	SolveResult mLastSolve;
	//aero_solver (S7 A3, P1, src/cirrus/IMPORT.md): the solver's GMGSolver, one for every solve of the solver (the projection's, the Robin
	//solves', the probe's: robin.h's SolveWallsClosed takes it), whose device scalars are allocated once (was a GMGSolver per solve); the
	//NFM chain's accessors and time steps on the device, assigned in place at each step (the ring holds at most ringCapacity() grids);
	//the dryers' face counts (UpdateDryerAreas, src/air/boundaries.h), kept from call to call
	GMGSolver mSolver;
	//aero_solver (S7 phase 2 Task 4, spec 7.3 (iii), P-RB10, src/cirrus/IMPORT.md): every air solve's multigrid settings (the Robin solves', the
	//commit's, the probe's: air::AirSolver::set_multigrid), the level smoothing's red-black pairs, the cycle (0 V, 1 W) and the coarsest
	//level's sweeps; projectSolve and projectSolveAsync pass them where they passed 1, 10 (83a5db6's, the defaults)
	int mMgLevelIters = 1, mMgCycle = 0, mMgCoarsestIters = 10;
	thrust::device_vector<HATileAccessor<Tile>> mAccsD;
	thrust::device_vector<double> mTimeStepsD;
	thrust::device_vector<int> mDryerCounts;
	RandomGenerator mReseedRng;
	uint64_t mGlobalParticleCounter = 0;
	//aero_solver (S2 section 4.6, src/cirrus/IMPORT.md): the scene's sheets' sum over triangles of A_t (|n_x| + |n_y| + |n_z|) at
	//their initial positions (m^2), which air::AirSolver sets before init: the box scene's tile-hash estimate adds their band.
	//-1 when no one has loaded the sheets (Run_FluidEuler), which init refuses for a scene that has sheets
	double mSheetBandArea = -1;
	//aero_solver (S2 P8, section 4.5, src/cirrus/IMPORT.md): set by air::AirSolver before init, whose steps lock a box scene's solids
	//and check their mass balance (src/air/boundaries.h); init refuses a scene with solids without it (the Driver's Advance does
	//neither)
	bool mSteppedByAirSolver = false;

	double advance_time = 0;
	double projection_time = 0;
	double reseeding_time = 0;
	double particle_advection_time = 0;
	double adaptive_time = 0;
	double p2g_time = 0;
	double nfm_advection_time = 0;

	//aero_solver (S7 A1, P5, src/cirrus/IMPORT.md): the step's stage marks, cudaEvents recorded on the air's stream where the CPU timers
	//stopped after a device synchronisation (adaptAndAdvect's stages, the solve, the whole step); the seven times above are read from
	//them after the step's final synchronisation (readStageTimes: air::AirSolver's record read, or Advance's own synchronisation)
	air::StageEvents mStageEvents;
	//aero_solver (S7 P5, src/cirrus/IMPORT.md): the phase times from the stage events, after the step's final synchronisation
	void readStageTimes() {
		reseeding_time = mStageEvents.ms(air::kStageStart, air::kStageReseed);
		particle_advection_time = mStageEvents.ms(air::kStageImpulse, air::kStageParticles);
		adaptive_time = mStageEvents.ms(air::kStageParticles, air::kStageAdapt);
		p2g_time = mStageEvents.ms(air::kStageAdapt, air::kStageP2G);
		nfm_advection_time = mStageEvents.ms(air::kStageP2G, air::kStageNfm);
		projection_time = mStageEvents.ms(air::kStageSolveStart, air::kStageSolveEnd);
		advance_time = mStageEvents.ms(air::kStageAdvanceStart, air::kStageAdvanceEnd);
	}
	//aero_solver (S7 P6, src/cirrus/IMPORT.md): the frame whose memory report was printed (PrintMemoryInfo once a frame, at the debug level)
	int mMemoryInfoFrame = -1;

	void applyVelocityBC(HADeviceGrid<Tile>& grid, const double time) {
		//if (mParams.mTestCase == TVORTEX || mParams.mTestCase==FORCE_) 
		{
			ClearAllNeumannNeighborFaces(grid);
			//aero_solver (S2 P8, section 4.5, src/cirrus/IMPORT.md): the dryers' discrete outlet and intake areas on this grid
			//(src/air/boundaries.h), whose ratio sets the intake velocity that setBoundaryCondition writes
			if (mParams.mTestCase == BOX && mParams.boxHasDryer()) UpdateDryerAreas(grid, mParams, time, mDryerCounts);//aero_solver (S7 A3, P1): the counts' device vector kept (mDryerCounts)
			auto params = mParams;
			grid.launchVoxelFuncOnAllTiles(
				[params, time] __device__(HATileAccessor<Tile>&acc, HATileInfo<Tile>&info, const Coord & l_ijk) {
				auto& tile = info.tile();
				//if (!tile.isInterior(l_ijk)) {
					params.setBoundaryCondition(acc, info, l_ijk, time);
				//}
			}, LEAF
			);
			//aero_solver (S2 P7, section 4.5, src/cirrus/IMPORT.md): the open sides' layers take the zero-gradient velocity of the
			//cells inward of them (src/air/boundaries.h); box scenes only, so the smoke sphere is unchanged
			if (mParams.mTestCase == BOX && mParams.boxHasOpenSide()) ApplyOpenSides(grid, mParams, Tile::u_channel);
		}
	}

	// aero_solver: log2 of each level's tile-hash size, the list init() creates the grid with; the box scene's
	// capacity checks read the same list (src/cirrus/IMPORT.md)
	static constexpr uint32_t kLevelsLog2Hash[] = { 16, 16, 16, 16, 16, 16, 18, 16, 16, 16 };
	static constexpr int kNumLevels = int(sizeof(kLevelsLog2Hash) / sizeof(kLevelsLog2Hash[0]));

	// aero_solver: box scene, the grid's actual tile count of each level (ghost tiles included) against its hash,
	// at most half full: a full linear-probing hash fails on its first lookup of a missing tile (HAAccessor.h,
	// tileIdx returns -1 and the caller indexes with it) (src/cirrus/IMPORT.md)
	static void BoxCheckTileLoad(const HADeviceGrid<Tile>& grid, const char* when) {
		for (int level = 0; level < int(grid.mNumLayers); level++) {
			const int64_t count = grid.hNumTiles[level], cap = int64_t(1) << grid.hLog2Hashes[level];
			if (2 * count >= cap) Error("box scene: level {} holds {} tiles {}, at least half of the {} its hash holds", level, count, when, cap);
		}
	}

	void init(json &j) {
		//Info("before init"); PrintMemoryInfo();

		float sdf_isovalue = Json::Value<float>(j, "sdf_isovalue", 0.025);

		
		
		float reserve_particles_m = Json::Value<float>(j, "reserve_particles_m", 1.0);
		particles.reserve((size_t)(reserve_particles_m * 1024 * 1024));
		mParams = FluidParams(j);
		mParams.mPureSDFGenerationThreshold = sdf_isovalue;
		if (mParams.mTestCase == BOX) {
			// box scene: refuse a refinement the tile hash cannot hold (src/cirrus/IMPORT.md). An estimate, made
			// before the grid exists so that it fails before any tile is allocated: the tiles the domain covers at
			// coarse_level and the tiles the refine regions' bounding boxes cover at fine_level, each against half
			// of the level's hash (1 << kLevelsLog2Hash[L] entries). It counts neither ghost tiles nor the levels in
			// between; BoxCheckTileLoad checks the actual counts once the grid is refined. A level-L tile is
			// 8 * h0 / 2^L m wide (h0 = 1/8 m, as below).
			const FluidParams& P = mParams;
			for (int level : {P.mCoarseLevel, P.mFineLevel})
				if (level < 0 || level >= kNumLevels) Error("box scene: level {} outside the grid's levels 0..{}", level, kNumLevels - 1);
			auto check = [&](int64_t need, int level) {
				const int64_t cap = int64_t(1) << kLevelsLog2Hash[level];
				if (need >= cap / 2) Error("box scene: refinement asks for about {} tiles at level {}, at least half of the {} its hash holds", need, level, cap);
			};
			// the whole domain at coarse_level
			check((int64_t(P.mBoxTiles[0]) * P.mBoxTiles[1] * P.mBoxTiles[2]) << (3 * P.mCoarseLevel), P.mCoarseLevel);
			// the refine regions at fine_level: ceil(extent / tile size) per axis, a sphere by its bounding box,
			// clipped to the domain [0, mBoxTiles] m (no tile exists outside it)
			const double h0 = 1.0 / 8, tile_size = 8 * h0 / double(1 << P.mFineLevel);
			auto tiles_in = [&](const Vec& lo, const Vec& hi) {
				int64_t n = 1;
				for (int a = 0; a < 3; a++) {
					const double lo_a = lo[a] > 0 ? double(lo[a]) : 0.0;
					const double hi_a = hi[a] < P.mBoxTiles[a] ? double(hi[a]) : double(P.mBoxTiles[a]);
					n *= hi_a > lo_a ? int64_t(std::ceil((hi_a - lo_a) / tile_size)) : 0;
				}
				return n;
			};
			int64_t need = 0;
			for (int i = 0; i < P.mBoxNumRefineBoxes; i++) need += tiles_in(P.mBoxRefineMin[i], P.mBoxRefineMax[i]);
			for (int i = 0; i < P.mBoxNumSeedBoxes; i++) need += tiles_in(P.mBoxSeedMin[i], P.mBoxSeedMax[i]);//aero_solver: the seed boxes start at fine_level (S2 section 4.12)
			for (int i = 0; i < P.mBoxNumRefineSpheres; i++) {
				const Vec r(P.mBoxRefineRadius[i], P.mBoxRefineRadius[i], P.mBoxRefineRadius[i]);
				need += tiles_in(P.mBoxRefineCenter[i] - r, P.mBoxRefineCenter[i] + r);
			}
			// aero_solver (S2 section 4.6, src/cirrus/IMPORT.md): the sheets' band at fine_level,
			// N_band = A (|n_x| + |n_y| + |n_z|) (ceil((2K + 1) / 8) + 1) / T^2 tiles from the sheets' initial positions, with
			// K = band_cells + 1 (one cell of motion per step, the CFL bound): the band is a slab 2K + 1 cells thick, which meets
			// up to ceil((2K + 1) / 8) + 1 layers of tiles (2 at the default band_cells 2). Only air::AirSolver loads the
			// sheets, so a scene with sheets is refused without it
			if (P.mBoxNumSheets > 0 && mSheetBandArea < 0) Error("box scene: the scene has {} sheets, which only air::AirSolver steps: Run_FluidEuler (the Driver) refuses it, and air_run runs such a scene through air::AirSolver", P.mBoxNumSheets);
			//aero_solver (S2 P8, section 4.5, src/cirrus/IMPORT.md): the solids' lock and their mass balance run in air::AirSolver's steps
			if (P.mBoxNumSolids > 0 && !mSteppedByAirSolver) Error("box scene: the scene has {} solids, which only air::AirSolver steps (their lock and mass balance run in its steps): Run_FluidEuler (the Driver) refuses it, and air_run runs such a scene through air::AirSolver", P.mBoxNumSolids);
			//aero_solver (S2 section 4.10, 4.12, src/cirrus/IMPORT.md): the ledger and AIRDUMP2 (with the committed x_c) come from air::AirSolver's
			//steps, which air_run uses for a scene with sheets or solids; the Driver's run of any other box scene writes neither
			if (P.mLedger && !mSteppedByAirSolver) Error("box scene: ledger true needs air::AirSolver's steps (air_run's loop for a scene with sheets or solids); this scene runs through the Driver");
			if (P.mDumpFormat == 2 && !mSteppedByAirSolver) Error("box scene: dump_format 2 needs air::AirSolver's steps (air_run's loop for a scene with sheets or solids); this scene runs through the Driver, which writes AIRDUMP1");
			if (mSheetBandArea > 0) {
				const int K = P.mBandCells + 1, layers = (2 * K + 1 + 7) / 8 + 1;
				need += int64_t(std::ceil(mSheetBandArea * layers / (tile_size * tile_size)));
			}
			check(need, P.mFineLevel);
		}

		//aero_solver (S7 A7, P-R13, src/cirrus/IMPORT.md): the ring's tile pool, before the first grid (any grid of an earlier init released
		//first): a first slab of 4,096 tiles, which holds the first grid (about 1,200 tiles on v6b's air and on E4; a larger one grows it
		//inside init, logged), the reserve after the first grid (below) sizing the pool; the test hook's capacity when one is set
		//(air::NextTilePoolCapacity, taken). A pass that finds it empty grows it by a slab (logged; P4: that grid's next synchronisation is
		//a full upload). S7 Task 9 (folded from Task 8's review, M-3): the box scene's estimate that sized the first slab (1.5 x the ring x
		//1.25 x the coarse and fine levels' tiles) is gone: the reserve, 12 first grids, was 9 to 12 times it on v6b's air and E4
		nfm_query_grid_ptr.reset();
		grid_ptrs.clear();
		bool pool_from_hook = false;
		{
			long long pool_tiles = 4096;
			if (air::NextTilePoolCapacity() > 0) pool_tiles = air::NextTilePoolCapacity(), air::NextTilePoolCapacity() = 0, pool_from_hook = true;
			mTilePool = std::make_unique<air::TilePool<Tile>>(size_t(pool_tiles));
			mTilePool->hold_log();//aero_solver (S7 Task 10, Task 9's review M-6, src/cirrus/IMPORT.md): the first grid's growths, one line (release_log below)
			Debug("the tile pool: {} tiles ({:.1f} MB)", pool_tiles, double(pool_tiles) * double(sizeof(Tile)) / 1048576.0);
		}

		//level-resolution:
		//0:8, 1:16, 2:32, 3:64, 4:128, 5:256, 6:512, 7:1024
		double h = 1.0 / 8;
		auto grid_ptr = std::make_shared<HADeviceGrid<Tile> >(h, thrust::host_vector<uint32_t>(std::begin(kLevelsLog2Hash), std::end(kLevelsLog2Hash)));//aero_solver: was the literal { 16, 16, 16, 16, 16, 16, 18, 16, 16, 16 } (src/cirrus/IMPORT.md)
		grid_ptr->mPool = mTilePool.get();//aero_solver (S7 A7): the grid's tiles from the pool (deepCopy hands it on)
		grid_ptr->mCrosscheck = mCrosscheck;//aero_solver (S7 A6, A7, P-R11): the checks of its synchronisations and created tiles
		grid_ptrs.clear();
		grid_ptrs.push_back(grid_ptr);
		auto& grid = *grid_ptr;

		if (mParams.mTestCase == BOX) {
			for (int i = 0; i < mParams.mBoxTiles[0]; i++)
				for (int j = 0; j < mParams.mBoxTiles[1]; j++)
					for (int k = 0; k < mParams.mBoxTiles[2]; k++)
						grid.setTileHost(0, nanovdb::Coord(i, j, k), Tile(), LEAF);
		}
		else {
			//1*1*1
			grid.setTileHost(0, nanovdb::Coord(0, 0, 0), Tile(), LEAF);
		}
		grid.compressHost();
		grid.syncHostAndDevice();
		SpawnGhostTiles(grid);

		{

			auto params = mParams;
			auto levelTarget = [=]__device__(const HATileAccessor<Tile> &acc, HATileInfo<Tile> &info) ->int {
				return params.initialLevelTarget(acc, info);

				//auto bbox = acc.tileBBox(info);
				//int desired_level = 0;
				//if (bbox.min()[0] <= 0.25) return 4;//slow converging, if 0.25 not converging
				//else return 3;

				//return params.mCoarseLevel;
				//return 3;//64^3 for fast estimation
				//return 5;//256^3 tentative
			};
			IterativeRefine(grid, levelTarget);
			if (mParams.mTestCase == BOX) BoxCheckTileLoad(grid, "after the initial refinement");//aero_solver (src/cirrus/IMPORT.md)

			//{
			//	grid.launchVoxelFuncOnAllTiles(
			//		[params] __device__(HATileAccessor<Tile>& acc, HATileInfo<Tile>& info, const Coord& l_ijk) {
			//		params.setInitialCondition(acc, info, l_ijk);
			//	}, -1, LEAF
			//	);
			//}

			while (true) {
				grid.launchVoxelFuncOnAllTiles(
					[params] __device__(HATileAccessor<Tile>&acc, HATileInfo<Tile>&info, const Coord & l_ijk) {
					params.setInitialCondition(acc, info, l_ijk);
				}, -1, LEAF
				);
				int cnt = RefineWithValuesOneStep(grid, Tile::dye_channel, params.mRefineThreshold, params.mCoarseLevel, params.mFineLevel, false);
				int cnt1 = LockedRefineWithNonBoundaryNeumannCellsOneStep(0.0, grid, params, 0, false);
				if (cnt + cnt1 == 0) break;
			}
			if (mParams.mTestCase == BOX) BoxCheckTileLoad(grid, "after refining around the obstacles");//aero_solver (src/cirrus/IMPORT.md)

			applyVelocityBC(grid, 0.0);
			CalcCellTypesFromLeafs(grid);

			//std::swap(grid_ptr, last_grid_ptr);
			auto holder_ptr = grid.getHostTileHolderForLeafs();
			GenerateParticlesWithDyeDensity(holder_ptr, Tile::dye_channel, mParams.mRefineThreshold, mParams.mParticlesPerCell, particles);//aero_solver: was mNumParticlesPerCell (S2 section 4.12)
		}
		CalculateVorticityMagnitudeOnLeafs(*grid_ptr, mParams.mFineLevel, mParams.mCoarseLevel, Tile::u_channel, 0, Tile::vor_channel);
		//aero_solver (S7 A7, src/cirrus/IMPORT.md): the pool reserved, once the first grid is built, to 4 x ringCapacity() x its tiles: one
		//slab before the first step, so that the ring's later grids (deepCopy) and the adaptation's growth find their tiles; not with the
		//test hook's capacity. S7 Task 9 (folded from Task 8's review, M-3), why 4 x the ring: the ring's grids reach 2.5 times the first
		//one's tiles once the jet developed (v6b's air: 9,192 tiles in its ring of 3 at the steady state against 13.9 k reserved, 1.5 x;
		//3 x the ring would leave 1.14 x), and each growth costs the grid that grew it a full upload; the cost is device memory, 12 first
		//grids of 33 KB tiles: 461 MB on v6b's air, 502 MB on E4, about 0.4 MB per first-grid tile (6 GB for a first grid of 15,000 tiles).
		//S7 phase 1's final review (fix round B): bounded by the free device memory, min(4 x ring x tiles, max(ring x tiles, half the free
		//memory)) (air::TilePool::reserve_within_free, air::kReserveFreeFraction): the open-sides heavy scene's 4 x was 21.5 GiB, the whole
		//card before its particles; a scene above the bound keeps the ring's own first grids and grows at its high water (logged)
		if (!pool_from_hook) {
			const size_t ring_tiles = size_t(ringCapacity()) * size_t(grid_ptr->numTotalTiles());
			mTilePool->reserve_within_free(size_t(4) * ring_tiles, ring_tiles);
		}
		mTilePool->release_log();//aero_solver (S7 Task 10, Task 9's review M-6): the first grid's growths in one line, at most


		//{
		//	polyscope::init();
		//	IOFunc::AddPoissonGridCellCentersToPolyscopePointCloud(grid.getHostTileHolderForLeafs(), { { -1,"type" }, {Tile::vor_channel, "vorticity density"} }, { {Tile::u_channel,"vel"} });
		//	polyscope::show();
		//}
		//_sleep(200);

		//Info("end init"); PrintMemoryInfo();
	}

	virtual double CFL_Time(const double cfl) {
		auto& grid = *grid_ptrs.back();
		//return FLT_MAX;
		HATileAccessor<Tile> acc = grid.deviceAccessor();
		double dx = acc.voxelSize(acc.mMaxLevel);
		double max_vel = VelocityLinfSync(grid, Tile::u_channel, LEAF);
		return dx * cfl / max_vel;
	}
	virtual void Output(DriverMetaData& metadata) {
		//return;
		auto& grid = *grid_ptrs.back();
		//if (metadata.current_frame == 0) {
		//	//IOFunc::OutputCellAsPoints(grid, metadata.base_path / "boundary.vtu", true);
		//	//IOFunc::OutputCellAsPoints(grid, metadata.base_path / "grid.vtu", false);
		//	IOFunc::OutputTilesAsVTU(grid, metadata.base_path / "tiles.vtu");
		//}
		
		//{
		//	polyscope::init();
		//	auto holder = grid.getHostTileHolderForLeafs();
		//	IOFunc::AddParticleSystemToPolyscope(particles, "particles");
		//	//IOFunc::AddPoissonGridCellCentersToPolyscopePointCloud(holder, { { -1,"type" }, {Tile::dye_channel, "dye density"} }, { {Tile::u_channel,"vel"} });
		//	//IOFunc::AddPoissonGridFaceCentersToPolyscopePointCloud(holder, { {Tile::u_channel, "vel"} });
		//	polyscope::show();
		//}

#ifdef AIR_WITH_VTK // never defined in aero_solver: VTK dropped (src/cirrus/IMPORT.md)
		{

			auto holder = grid.getHostTileHolderForLeafs();

			//metadata.Append_Output_Thread(std::make_shared<std::thread>(IOFunc::OutputTilesAsVTU, holder, metadata.base_path / fmt::format("tiles{:04d}.vtu", metadata.current_frame)));
			//IOFunc::OutputTilesAsVTU(holder, metadata.base_path / fmt::format("tiles{:04d}.vtu", metadata.current_frame));

			metadata.Append_Output_Thread(std::make_shared<std::thread>(IOFunc::OutputPoissonGridAsStructuredVTI, holder,
				std::vector<std::pair<int, std::string>>{ {-1,"type"}, { -2, "level" }, {Tile::vor_channel, "vorticity"}},
				//std::vector<std::pair<int, std::string>>{ },
				std::vector<std::pair<int, std::string>>{ },//aero_solver: was { {cell_center_vel_channel, "velocity"} }, no longer written (S2 P12)
				//std::vector<std::pair<int, std::string>>{ { -1, "type" }, { Tile::vor_channel, "vorticity" }, { Tile::dye_channel, "dye_density" } },
				//std::vector<std::pair<int, std::string>>{ {Tile::u_channel, "velocity"} },
				metadata.base_path / fmt::format("fluid{:04d}.vti", metadata.current_frame)));

		}
#endif // AIR_WITH_VTK

		// aero_solver: the AIRDUMP1 frame dump (src/air/air_dump.h; src/cirrus/IMPORT.md); a failed write is
		// reported on stderr and the run goes on (an exception leaving the thread would end the process)
		if (mParams.mDumpStride > 0 && metadata.current_frame % mParams.mDumpStride == 0) {
			auto holder = grid.getHostTileHolderForLeafs();
			metadata.Append_Output_Thread(std::make_shared<std::thread>(air::WriteDumpNoThrow, holder,
				metadata.base_path / fmt::format("fluid{:04d}.airdump", metadata.current_frame)));
		}

		{
			WriteStatToFile(metadata);
		}

		//{
		//	auto change_drive_to_d = [](const fs::path& original_path) -> fs::path {
		//		if (original_path.has_root_name()) {
		//			return fs::path("D:") / original_path.relative_path();
		//		}
		//		else {
		//			return original_path;
		//		}
		//		};
		//	auto base_path_d = change_drive_to_d(metadata.base_path);
		//	//auto base_path_d = metadata.base_path;
		//	//make directory
		//	fs::create_directories(base_path_d);

		//	auto particles_h_ptr = std::make_shared<thrust::host_vector<Particle>>(particles);
		//	metadata.Append_Output_Thread(std::make_shared<std::thread>(IOFunc::OutputParticleSystemAsVTU,
		//		particles_h_ptr, base_path_d / fmt::format("particles{:04d}.vtu", metadata.current_frame)
		//	));
		//}

		//{
		//	if (metadata.current_frame == 200) {
		//		auto all_holder = grid.getHostTileHolder(LEAF | NONLEAF | GHOST, -1);
		//		IOFunc::WriteHAHostTileHolderToFile(*all_holder, metadata.base_path / "fluid_end.bin");
		//	}
		//}
	}


	//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): wall_blocks, the side table's blocks of the grid's walls, goes to the solve and
	//the gradient, which read it through the face rule; nullptr (the Driver's Advance) for a grid without walls. components (S2 P6,
	//section 4.4), the grid's components (src/air/components.h), makes the solve recentre per component; nullptr (the Driver's
	//Advance, a step without a sheet) keeps the global pure-Neumann recentring.
	//aero_solver (S2 section 4.3, src/cirrus/IMPORT.md): project is its three parts below, called in turn, every statement as before
	//and in its order. air::AirSolver (src/air/robin.h) calls them one by one: its Robin solve runs the divergence and the solve
	//without the gradient, its commit shifts the pockets' levels between the solve and the gradient
	void project(HADeviceGrid<Tile>& grid, int u_channel, double current_time, const WallBlock* wall_blocks = nullptr, const ComponentIndex* components = nullptr) {
		projectDivergence(grid, u_channel);
		projectSolve(grid, wall_blocks, components);
		projectGradient(grid, u_channel, current_time, wall_blocks);
	}

	//aero_solver (S2 section 4.3, src/cirrus/IMPORT.md): project's first part, the ghost cells' face velocities from their parents and
	//b := the volume divergence of the face velocities, in Tile::b_channel
	void projectDivergence(HADeviceGrid<Tile>& grid, int u_channel) {

		for (int axis : {0, 1, 2}) {
			PropagateToChildren(grid, u_channel + axis, u_channel + axis, -1, GHOST, LAUNCH_SUBTREE, INTERIOR | DIRICHLET | NEUMANN);
		}
		VelocityVolumeDivergenceOnLeafs(grid, u_channel, Tile::b_channel);
	}

	//aero_solver (S2 section 4.3, src/cirrus/IMPORT.md): project's second part, the solve of b (x in Tile::x_channel from x := 0, b
	//consumed), its result in mLastSolve. S7 phase 2 Task 3 (spec 7.3 (i), src/cirrus/IMPORT.md): warm, x0 from Tile::x_channel
	//(GMGSolver::warm_start, put back to false after the solve, as rel_device stays nullptr)
	void projectSolve(HADeviceGrid<Tile>& grid, const WallBlock* wall_blocks = nullptr, const ComponentIndex* components = nullptr, bool warm = false) {

		//GMGSolver solver;

		if (grid.mNeighborGeneration != grid.mGeneration) {//aero_solver (S7 A4, src/cirrus/IMPORT.md): once per generation (the
			CalculateNeighborTiles(grid);                    //neighbour pointers depend on the topology alone, unchanged between syncs)
			grid.mNeighborGeneration = grid.mGeneration;
		}
		//aero_solver (S7 A3, P1, src/cirrus/IMPORT.md): the solver's mSolver (GMGSolver(1., 1.), its device scalars allocated once), was a
		//local GMGSolver solver(1., 1.) per solve
		mSolver.wall_blocks = wall_blocks;//aero_solver (S2 section 4.2)
		mSolver.components = components;//aero_solver (S2 P6, section 4.4)

		mStageEvents.record(air::kStageSolveStart);//aero_solver (S7 A1, P5, src/cirrus/IMPORT.md): the solve's marks in place of the CPU timer and its synchronisation
		//auto [iters, err] = ConjugateGradientSync(grid, false, 1000, 2, 10, 1e-6, false);
		const double relative_tolerance = 1e-6;
		mSolver.warm_start = warm;//aero_solver (S7 phase 2 Task 3, src/cirrus/IMPORT.md)
		mSolver.rel_device = nullptr;
		mSolver.cycle = mMgCycle;//aero_solver (S7 phase 2 Task 4, src/cirrus/IMPORT.md): the settings below, mMgLevelIters and mMgCoarsestIters were 1, 10
		mLastSolve = mSolver.solve(grid, false, 1000, relative_tolerance, mMgLevelIters, mMgCoarsestIters, 1, mParams.mIsPureNeumann);//aero_solver: was auto [iters, err] = ..., err unused (src/cirrus/IMPORT.md); S7 A3: mSolver
		mSolver.warm_start = false;//aero_solver (S7 phase 2 Task 3): every other caller of mSolver solves cold
		const int iters = mLastSolve.iters;
		//auto [iters, err] = solver.dampedJacobiSolve(grid, false, 10, 1e-6, 1.0);
		mStageEvents.record(air::kStageSolveEnd);
		if (DebugLogOn()) {//aero_solver (S7 P6): the per-solve line at the debug level; its speed waits for the mark (a synchronisation in debug mode only)
			const double elapsed = mStageEvents.wait_ms(air::kStageSolveStart, air::kStageSolveEnd);
			double total_cells = grid.numTotalTiles() * Tile::SIZE;
			double cells_per_second = (total_cells + 0.0) / (elapsed / 1000.0);
			Debug("Total {:.5}M cells, MGPCG speed {:.5} M cells /s at {} iters", total_cells / (1024.0 * 1024), cells_per_second / (1024.0 * 1024), iters);
		}
		if (!mLastSolve.converged) Warn("MGPCG did not converge: relative residual {:e} after {} iterations, tolerance {:e}", mLastSolve.residual, mLastSolve.iters, relative_tolerance);//aero_solver (src/cirrus/IMPORT.md)
		//projection_time: from the two marks at the step's end (readStageTimes)
	}

	//aero_solver (S7 A11, the plan's Task 10, src/cirrus/IMPORT.md): projectSolve for the air's Robin solves on the device, at the relative
	//tolerance rel, without the host's readback: with the CG graph (mSolver.graphAsync(): use_graph, not under the CG graph's crosscheck;
	//not under the debug log, whose line reads the result) the solve is launched and its result stays in the solver's device record
	//(GMGSolver::record_device()): returns true; otherwise the synchronous solve, its result in mLastSolve: returns false. Its
	//statements are projectSolve's but the warning, which the air gives for a solve that did not converge (at a host call's readback,
	//or at the step's end from the record). S7 phase 2 Task 3 (spec 7.3 (i), (ii), P-RB1, P-RB2, src/cirrus/IMPORT.md): rel_device, the
	//tolerance as a device double, which the graph's start reads (rel unused then); the loop path downloads it (one synchronisation: the
	//loop synchronises at every iteration anyway). warm, x0 from Tile::x_channel. Both put back (nullptr, false) after the solve
	bool projectSolveAsync(HADeviceGrid<Tile>& grid, const WallBlock* wall_blocks, const ComponentIndex* components, double rel,
	                       const double* rel_device = nullptr, bool warm = false) {
		if (grid.mNeighborGeneration != grid.mGeneration) {
			CalculateNeighborTiles(grid);
			grid.mNeighborGeneration = grid.mGeneration;
		}
		mSolver.wall_blocks = wall_blocks;
		mSolver.components = components;
		mSolver.warm_start = warm;
		mSolver.rel_device = rel_device;
		mSolver.cycle = mMgCycle;   // S7 phase 2 Task 4 (src/cirrus/IMPORT.md): the settings, mMgLevelIters and mMgCoarsestIters were 1, 10
		mStageEvents.record(air::kStageSolveStart);
		const bool on_device = mSolver.graphAsync() && !DebugLogOn();
		if (on_device) mSolver.solvePcgGraphAsync(grid, 1000, rel, mMgLevelIters, mMgCoarsestIters, mParams.mIsPureNeumann);
		else {
			if (rel_device && cudaMemcpy(&rel, rel_device, sizeof rel, cudaMemcpyDeviceToHost) != cudaSuccess)
				throw std::runtime_error("FluidEuler::projectSolveAsync: the device tolerance's download (cudaMemcpy)");
			mLastSolve = mSolver.solve(grid, false, 1000, rel, mMgLevelIters, mMgCoarsestIters, 1, mParams.mIsPureNeumann);
		}
		mSolver.warm_start = false;
		mSolver.rel_device = nullptr;
		mStageEvents.record(air::kStageSolveEnd);
		if (!on_device && DebugLogOn()) {
			const double elapsed = mStageEvents.wait_ms(air::kStageSolveStart, air::kStageSolveEnd);
			double total_cells = grid.numTotalTiles() * Tile::SIZE;
			double cells_per_second = (total_cells + 0.0) / (elapsed / 1000.0);
			Debug("Total {:.5}M cells, MGPCG speed {:.5} M cells /s at {} iters", total_cells / (1024.0 * 1024), cells_per_second / (1024.0 * 1024), mLastSolve.iters);
		}
		return on_device;
	}

	//aero_solver (S2 section 4.3, src/cirrus/IMPORT.md): project's third part, the gradient of x added to the face velocities and the
	//velocity boundary conditions
	void projectGradient(HADeviceGrid<Tile>& grid, int u_channel, double current_time, const WallBlock* wall_blocks = nullptr) {
		AddGradientToFaceCenters(grid, Tile::x_channel, u_channel, wall_blocks);//aero_solver: the walls (S2 section 4.2)
		applyVelocityBC(grid, current_time);

		//VelocityVolumeDivergenceOnLeafs(grid, u_channel, Tile::b_channel);
		//Info("After velocity fix div linf {}", VolumeWeightedNorm(grid, -1, Tile::b_channel));
	}

	//aero_solver (S2 section 3.2, src/cirrus/IMPORT.md): hooks, air::AirSolver's additions to the adaptation (AdaptHooks above)
	void adaptAndAdvect(DriverMetaData& metadata, std::vector<std::shared_ptr<HADeviceGrid<Tile>>> grid_ptrs, const AdaptHooks* hooks = nullptr) {
		const double dt = metadata.dt;
		const double current_time = metadata.current_time;


		mStageEvents.record(air::kStageStart);//aero_solver (S7 A1, P5, src/cirrus/IMPORT.md): the stage marks in place of the CPU timer

		//1. advect particles with last_grid
		//2. refine grid with particles
		//3. calculate type, advect dye_density and velocity on grid

		//012: temporary node velocity
		//3: temporary node dye density

		//shared by two grids
		int u_channel = Tile::u_channel;//6
		int dye_channel = Tile::dye_channel;//10

		//last_grid:
		//012: node u
		//345: u copy
		//678: face u
		//9: node dye
		//10: voxel dye
		int last_tmp_channel = 3;
		int last_u_node_channel = 0;//on last_grid
		int last_dye_node_channel = Tile::vor_channel;//on last_grid
		
		//next grid:
		//012: uw
		//3: particle counter
		//678: face u
		//10: voxel dye
		int next_uw_channel = 0;//on grid
		int next_counter_channel = 4;//on grid
		
		//saved intermediate velocities
		int n = grid_ptrs.size() - 1;
		//we only need to prepare the last grid at this time
		auto& last_grid = *grid_ptrs[n - 1];
		InterpolateVelocitiesAtAllTiles(last_grid, u_channel, last_u_node_channel);

		
		//cudaDeviceSynchronize(); timer.stop("Prepare last grid"); timer.start();
		CheckCudaError("prepare last grid");

		thrust::host_vector<HATileAccessor<Tile>> accs_h;
		for (int i = 0; i < n; i++) {
			accs_h.push_back(grid_ptrs[i]->deviceAccessor());
		}
		//aero_solver (S7 A3, P1, src/cirrus/IMPORT.md): the members mAccsD and mTimeStepsD assigned in place (their capacity kept: no
		//allocation once the ring is full), were the locals accs_d and time_steps_d built per step
		mAccsD = accs_h;
		auto accs_d_ptr = thrust::raw_pointer_cast(mAccsD.data());
		mTimeStepsD = time_steps;
		auto time_steps_d_ptr = thrust::raw_pointer_cast(mTimeStepsD.data());

		{ AIR_NVTX_RANGE("reseed");//aero_solver: S7's NVTX range (src/air/air_nvtx.h, src/cirrus/IMPORT.md)
		MarkParticlesOutsideFluidRegionAsInvalid(particles, last_grid, &mStepLimit);//aero_solver (S7 A15): counted
		MarkOldParticlesAsInvalid(particles, current_time, mParams.mParticleLife);
		EraseInvalidParticles(particles);

		ReseedParticles(last_grid, mParams, last_tmp_channel, current_time, mParams.mParticlesPerCell, particles, mReseedRng, mGlobalParticleCounter, mCrosscheck);//aero_solver: the RNG and counter are members; particles_per_cell was mNumParticlesPerCell; S7 A9: the crosscheck (src/cirrus/IMPORT.md)
		//cudaDeviceSynchronize(); timer.stop("Reseeding particles"); timer.start();
		



		mStageEvents.record(air::kStageReseed);//aero_solver (S7 A1, P5): was cudaDeviceSynchronize(); reseeding_time = timer.stop(...); timer.start();
		}//aero_solver: S7's NVTX range (src/air/air_nvtx.h, src/cirrus/IMPORT.md): "reseed" ends
		Debug("total {:.5f}M particles, time step counter {}", particles.size() / (1024 * 1024 + 0.f), time_step_counter);//aero_solver (S7 P6): was Info

		//{
		//	polyscope::init();
		//	IOFunc::AddTilesToPolyscopeVolumetricMesh(last_grid, LEAF, "leaf tiles");
		//	IOFunc::AddParticleSystemToPolyscope(particles, "particles");
		//	polyscope::show();
		//}


		//reset impulse for all particles
		if (time_step_counter % mParams.mFlowMapStride == 0) {
			//auto holder_ptr = last_grid.getHostTileHolderForLeafs();
			//GenerateParticlesUniformlyOnFinestLevel(holder_ptr, 2, particles);

			//with midpoint velocity on, we have to create a copy
			//nfm_query_grid_ptr = grid_ptrs[n - 1]->deepCopy();
			 
			//without midpoint velocity, we can directly use the last grid
			nfm_query_grid_ptr = grid_ptrs[n - 1];
			ResetParticleImpulse(last_grid, u_channel, last_u_node_channel, particles);

			mStageEvents.record(air::kStageImpulse);//aero_solver (S7 A1, P5): was cudaDeviceSynchronize(); timer.stop(...); timer.start();
		}
		else {
			int fine_level = mParams.mFineLevel;
			int coarse_level = mParams.mCoarseLevel;

			int back_traced_steps = time_step_counter % mParams.mFlowMapStride;
			int nfm_start_idx = n - back_traced_steps - 1;
			//aero_solver (S2 §4.9, src/cirrus/IMPORT.md): the chain reads grids nfm_start_idx .. n - 1. Once the ring is full,
			//its grid 0 is the spare that the next step recycles, which the chain must not read; upstream's ring of
			//flowmap_stride + 1 grids would read it at the cycle's last phase, where nfm_start_idx is 0
			Assert(int(grid_ptrs.size()) < ringCapacity() || nfm_start_idx >= 1,
				"flow-map ring: the NFM chain reads grid {} of a full ring of {} grids, the grid the next step recycles", nfm_start_idx, grid_ptrs.size());
			auto particles_d_ptr = thrust::raw_pointer_cast(particles.data());
			LaunchIndexFunc([=] __device__(int idx) {
				auto& particle = particles_d_ptr[idx];

				if (particle.start_time == current_time) {

					Vec psi = particle.pos;
					Vec m0; Eigen::Matrix3<T> matT;
					NFMBackQueryImpulseAndT(accs_d_ptr, fine_level, coarse_level, time_steps_d_ptr, u_channel, last_u_node_channel, nfm_start_idx, n - 1, psi, m0, matT);
					particle.impulse = m0;
					particle.matT = matT;
				}
			}, particles.size(), 128);

			mStageEvents.record(air::kStageImpulse);//aero_solver (S7 A1, P5): was cudaDeviceSynchronize(); timer.stop(...); timer.start();
		}
		//cudaDeviceSynchronize(); timer.stop("Reset particle impulse"); timer.start();

		//ResetParticlesGradM(last_grid, u_channel, last_u_node_channel, particles);
		//cudaDeviceSynchronize(); timer.stop("Reset particle gradm"); timer.start();
		//CheckCudaError("reinit");




		////midpoint velocity
		//{
		//	//012: node u
		//	//345: u copy
		//	//678: face u
		//	//9: node dye
		//	//10: voxel dye
		//	int last_u_copy_channel = 3;
		//	for (int axis : {0, 1, 2}) {
		//		Copy(last_grid, u_channel + axis, last_u_copy_channel + axis, -1, LEAF, LAUNCH_SUBTREE, INTERIOR | DIRICHLET | NEUMANN);
		//	}
		//	auto last_acc = last_grid.deviceAccessor();
		//	int fine_level = mParams.mFineLevel;
		//	int coarse_level = mParams.mCoarseLevel;
		//	last_grid.launchVoxelFuncOnAllTiles(
		//		[=] __device__(HATileAccessor<Tile>&acc, HATileInfo<Tile>&info, const Coord & l_ijk) {
		//		auto& tile = info.tile();
		//		for (int axis : {0, 1, 2}) {
		//			//Vec psi = last_acc.faceCenter(axis, info, l_ijk);
		//			Vec psi = NFMErodedAdvectionPoint(axis, acc, info, l_ijk);
		//			Eigen::Matrix3<T> matT = Eigen::Matrix3<T>::Identity();

		//			//we want forward T to calculate matT.T@m0
		//			//and forward T equals to backward F
		//			RK4ForwardPositionAndF(last_acc, fine_level, coarse_level, -0.5 * dt, last_u_copy_channel, last_u_node_channel, psi, matT);
		//			Vec m0 = InterpolateFaceValue(last_acc, psi, last_u_copy_channel, last_u_node_channel);

		//			Vec m1 = MatrixTimesVec(matT.transpose(), m0);

		//			tile(u_channel + axis, l_ijk) = m1[axis];
		//		}
		//	}, LEAF, 4
		//	);

		//	//AdvectGridImpulseRK4Forward(last_grid, last_u_copy_channel, last_u_node_channel, 0.5 * dt, last_grid, u_channel);
		//	applyVelocityBC(last_grid, current_time);

		//	project(last_grid, u_channel, current_time);
		//	//CalcLeafNodeValuesFromFaceCenters(last_grid, u_channel, last_u_node_channel);
		//	InterpolateVelocitiesAtAllTiles(last_grid, u_channel, last_u_node_channel);

		//	//CheckCudaError("project");
		//	cudaDeviceSynchronize(); timer.stop("Midpoint"); timer.start();
		//}

		

		//RemoveParticlesInNeumannCells(particles, last_grid);

		//if (metadata.current_frame == 7 && time_step_counter >= 253) {
		//	auto holder = last_grid.getHostTileHolder(LEAF | NONLEAF | GHOST);
		//	IOFunc::WriteHAHostTileHolderToFile(*holder, fs::path(metadata.output_base_dir) / fmt::format("grid_{:03d}_{:03d}.bin", metadata.current_frame, time_step_counter));
		//	IOFunc::WriteHostVectorToBinary<Particle>(particles, fs::path(metadata.output_base_dir) / fmt::format("particles_{:03d}_{:03d}.bin", metadata.current_frame, time_step_counter));
		//}
		

		//AdvectParticlesRK4Forward(last_grid, u_channel, last_u_node_channel, dt, particles);
		//AdvectParticlesAndSingleStepGradMRK4Forward(last_grid, u_channel, last_u_node_channel, dt, particles);
		//AdvectParticlesAndSingleStepGradMRK4ForwardAtGivenLevel(last_grid, mParams.mFineLevel, u_channel, last_u_node_channel, dt, particles, 1e-4);
		std::optional<air::NvtxRange> nvtx_particles(std::in_place, "particles");//aero_solver: S7's NVTX range (src/air/air_nvtx.h, src/cirrus/IMPORT.md): ends below (walls outlives it)
		HistogramSortParticlesAtGivenLevel(last_grid, mParams.mFineLevel, last_tmp_channel, particles, tile_prefix_sum_d, records_d);
		//Info("HistogramSortParticles done");
		//cudaDeviceSynchronize(); CheckCudaError("HistogramSortParticles");
		//aero_solver (S2 P9, section 4.7(a), src/cirrus/IMPORT.md): with a sheet, a particle whose step crosses its triangles at x^n is
		//removed (eps 1e-4, the default, unused by the kernel)
		const AdvectionWalls* walls = hooks ? hooks->walls : nullptr;
		OptimizedAdvectParticlesAndSingleStepGradMRK4ForwardAtGivenLevel(last_grid, mParams.mFineLevel, u_channel, last_u_node_channel, dt, tile_prefix_sum_d, records_d, T(1e-4), walls, &mStepLimit);//aero_solver (S7 A15): counted
		//cudaDeviceSynchronize(); CheckCudaError("OptimizedAdvectParticlesAndSingleStepGradMRK4ForwardAtGivenLevel");
		//Info("OptimizedAdvectParticlesAndSingleStepGradMRK4ForwardAtGivenLevel done");
		//Info("after pfm advection max gradm {}", LinfNormOfGradMForbenius(particles));
		//Info("optimized advect {} particles", particles.size());
		EraseInvalidParticles(particles);
		//Info("after erasing max gradm {}", LinfNormOfGradMForbenius(particles));
		//Info("after erasing {} particles", particles.size());

		mStageEvents.record(air::kStageParticles);//aero_solver (S7 A1, P5): was cudaDeviceSynchronize(); adv_elapsed = timer.stop(...); timer.start(); particle_advection_time = adv_elapsed;
		nvtx_particles.reset();//aero_solver: S7's NVTX range (src/air/air_nvtx.h, src/cirrus/IMPORT.md): "particles" ends
		if (DebugLogOn()) {//aero_solver (S7 P6): the line at the debug level; its time waits for the mark (a synchronisation in debug mode only)
			const double adv_elapsed = mStageEvents.wait_ms(air::kStageImpulse, air::kStageParticles);
			double num_particles_M = particles.size() / (1024. * 1024.);
			Debug("Particle advection time: {} ms, {}M particles, throughput {}M particles/s", adv_elapsed, num_particles_M, num_particles_M / adv_elapsed * 1000);
		}
		CheckCudaError("adv particle");

		//Info("end here");
		//exit(-1);

		//{
		//	polyscope::init();
		//	auto holder = last_grid.getHostTileHolderForLeafs();
		//	IOFunc::AddParticleSystemToPolyscope(particles, "particles");
		//	//IOFunc::AddPoissonGridCellCentersToPolyscopePointCloud(holder, { { -1,"type" } }, { {Tile::u_channel,"vel"} });
		//	//IOFunc::AddPoissonGridFaceCentersToPolyscopePointCloud(holder, { {Tile::u_channel, "vel"} });
		//	polyscope::show();
		//}

		auto& grid = *grid_ptrs[n];

		//aero_solver (S2 P2, section 4.6, src/cirrus/IMPORT.md): the band marking before every refine and coarsen pass
		const std::function<void(HADeviceGrid<Tile>&)> no_marker;
		const auto& mark_locked = hooks ? hooks->mark_locked : no_marker;
		RefineWithParticles(grid, particles, mParams.mCoarseLevel, mParams.mFineLevel, next_counter_channel, false, mark_locked, &mAdaptPasses);//aero_solver (S7 A8): the passes counted

		//cudaDeviceSynchronize(); timer.stop("Refine with particles"); timer.start();


		CoarsenWithParticles(grid, particles, mParams.mCoarseLevel, mParams.mFineLevel, next_counter_channel, false, mark_locked, &mAdaptPasses);//aero_solver (S7 A8): the passes counted
		CheckCudaError("adapt with particles");
		//aero_solver (S2 sections 3.2, 4.1, src/cirrus/IMPORT.md): the walls on the adapted grid, before the P2G; timed with the
		//adaptation
		if (hooks && hooks->after_adapt) hooks->after_adapt(grid);


		mStageEvents.record(air::kStageAdapt);//aero_solver (S7 A1, P5): was cudaDeviceSynchronize(); adaptive_time = timer.stop(...); timer.start();


		//ParticleImpulseToGridMACIntp(grid, particles, u_channel, next_uw_channel);
		{ AIR_NVTX_RANGE("p2g");//aero_solver: S7's NVTX range (src/air/air_nvtx.h, src/cirrus/IMPORT.md)
		HistogramSortParticlesAtGivenLevel(grid, mParams.mFineLevel, next_counter_channel, particles, tile_prefix_sum_d, records_d);
		OptimizedP2GTransferAtGivenLevel(grid, mParams.mFineLevel, u_channel, next_uw_channel, tile_prefix_sum_d, records_d, walls);//aero_solver: the scatter stops at walls (S2 section 4.7(c))
		EraseInvalidParticles(particles);

		CheckCudaError("pfm p2g");
		//Info("max impulse after pfm: {}", VelocityLinf(grid, u_channel, -1, LEAF, LAUNCH_SUBTREE));


		mStageEvents.record(air::kStageP2G);//aero_solver (S7 A1, P5): was cudaDeviceSynchronize(); p2g_time = timer.stop(...); timer.start();
		}//aero_solver: S7's NVTX range (src/air/air_nvtx.h, src/cirrus/IMPORT.md): "p2g" ends
		if (DebugLogOn()) {//aero_solver (S7 P6): the line at the debug level; its time waits for the mark (a synchronisation in debug mode only)
			const double p2g_elapsed = mStageEvents.wait_ms(air::kStageAdapt, air::kStageP2G);
			double num_particles_M = particles.size() / (1024. * 1024.);
			Debug("P2G time: {} ms, {}M particles, throughput {}M particles/s", p2g_elapsed, num_particles_M, num_particles_M / p2g_elapsed * 1000);
		}

		//advect dye and NFM
		{ AIR_NVTX_RANGE("nfm");//aero_solver: S7's NVTX range (src/air/air_nvtx.h, src/cirrus/IMPORT.md)
		{
			CalcLeafNodeValuesFromCellCenters(last_grid, dye_channel, last_dye_node_channel);



			auto last_acc = last_grid.deviceAccessor();
			auto nfm_query_acc = nfm_query_grid_ptr->deviceAccessor();
			auto params = mParams;
			
			int fine_level = mParams.mFineLevel;
			int coarse_level = mParams.mCoarseLevel;

			int back_traced_steps = time_step_counter % mParams.mFlowMapStride;
			int nfm_start_idx = n - back_traced_steps - 1;
			//aero_solver (S2 §4.9, src/cirrus/IMPORT.md): as above; and the grid the impulse is sampled from is the cycle's first
			//grid, where the chain starts, so it is not the spare either
			Assert(int(grid_ptrs.size()) < ringCapacity() || nfm_start_idx >= 1,
				"flow-map ring: the NFM chain reads grid {} of a full ring of {} grids, the grid the next step recycles", nfm_start_idx, grid_ptrs.size());
			Assert(nfm_query_grid_ptr == grid_ptrs[nfm_start_idx], "flow-map ring: the NFM query grid is not grid {}, where the chain starts", nfm_start_idx);
			//aero_solver (S2 P9, section 4.7(b), src/cirrus/IMPORT.md): with a sheet, the band faces' back-march is walked stage by stage
			const bool walls_on = walls != nullptr;
			const AdvectionWalls walls_view = walls_on ? *walls : AdvectionWalls();
			//aero_solver (S7 A15, src/cirrus/IMPORT.md): the step limit's counters, a copy the lambda captures (nullptr: none counted), and
			//the chain the pass marches along (the test hooks')
			const StepLimitCounters counters = mStepLimit;
			mNfmChain[0] = nfm_start_idx, mNfmChain[1] = n;
			
			grid.launchVoxelFuncOnAllTiles(
				[=] __device__(HATileAccessor<Tile>&acc, HATileInfo<Tile>&info, const Coord & l_ijk) {
				auto& tile = info.tile();
				//if (!tile.isInterior(l_ijk)) return;

				//type
				int boundary_axis, boundary_off;
				//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): the wall bits (bits 4-6, src/air/wall_block.cuh) are kept, so that walls
				//set before this pass survive it; upstream assigned the whole byte
				tile.type(l_ijk) = uint8_t((tile.type(l_ijk) & kWallBits) | params.cellType(current_time, acc, info, l_ijk, boundary_axis, boundary_off));

				//{
				//	auto g_ijk = acc.localToGlobalCoord(info, l_ijk);
				//	Coord diff = g_ijk - Coord(128, 128, 130);
				//	if (abs(diff[0]) + abs(diff[1]) + abs(diff[2]) <= 1) {
				//		printf("g_ijk %d %d %d type %d\n", g_ijk[0], g_ijk[1], g_ijk[2], tile.type(l_ijk));
				//	}
				//}

				//dye density
				{
					auto pos = acc.cellCenter(info, l_ijk);
					auto pos2 = SemiLagrangianBackwardPosition(last_acc, pos, dt, u_channel, last_u_node_channel);
					auto dye2 = InterpolateCellValue(last_acc, pos2, Tile::dye_channel, last_dye_node_channel);
					tile(Tile::dye_channel, l_ijk) = dye2;

					////SL velocity advection
					//for (int axis : {0, 1, 2}) {
					//	auto fpos = acc.faceCenter(axis, info, l_ijk); //face center position for advection
					//	Vec fpos2 = SemiLagrangianBackwardPosition(last_acc, fpos, dt, u_channel, last_u_node_channel);
					//	tile(Tile::u_channel + axis, l_ijk) = InterpolateFaceValue(last_acc, fpos2, u_channel, last_u_node_channel)[axis];
					//}
				}

				{
					//grid velocity advection
					//aero_solver (S2 P9, section 4.7(b), src/cirrus/IMPORT.md): with a sheet, a band face (its tile locked: a list at x^n or a
					//solid's lock) that is not a wall of this grid has each stage i of its march walked against chain grid i's wall bits; a
					//crossing stops the march, and the face takes the semi-Lagrangian value from last instead of the flow map's. Every other
					//face of the step marches through the same function without the walk (one march function per pass, FlowMap.h)
					const bool band = walls_on && tile.mIsLockedRefine;
					//aero_solver (S7 A15, src/cirrus/IMPORT.md): the cell's faces' samples by level (TallySample, FlowMap.h), counted once a
					//cell at the end; nullptr when the counters are off
					NfmTally tally;
					tally.face_level = info.mLevel;
					NfmTally* const tp = counters.nfm_samples ? &tally : nullptr;
					for (int axis : {0, 1, 2}) {
						if (tile(next_uw_channel + axis, l_ijk) < 1 - 1e-3)
						{
							//Vec psi = acc.faceCenter(axis, info, l_ijk);
							Vec psi = NFMErodedAdvectionPoint(axis, acc, info, l_ijk);
							Vec m0; Eigen::Matrix3<T> matT;

							//NFMBackQueryImpulseAndT(accs_d_ptr, info.mLevel, coarse_level, time_steps_d_ptr, u_channel, last_u_node_channel, nfm_start_idx, n, psi, m0, matT);
							//NFMBackQueryImpulseAndT(accs_d_ptr, fine_level, coarse_level, time_steps_d_ptr, u_channel, last_u_node_channel, nfm_start_idx, n, psi, m0, matT);

							if (walls_on) {//aero_solver (S2 section 4.7(b))
								const int wall_level = band && !isWallFace(tile.type(l_ijk), axis) ? fine_level : -1;
								const int crossed = NFMBackMarchPsiAndTAtWalls(accs_d_ptr, fine_level, coarse_level, time_steps_d_ptr, u_channel, last_u_node_channel, nfm_start_idx, n, wall_level, psi, matT, tp);//aero_solver (S7 A15): tp
								if (crossed >= 0) {
									const Vec x_f = acc.faceCenter(axis, info, l_ijk);
									tile(Tile::u_channel + axis, l_ijk) = SemiLagrangianAtWalls(last_acc, fine_level, x_f, T(dt), u_channel, last_u_node_channel)[axis];
									const unsigned long long slot = atomicAdd(&walls_view.counters[kFacesReplacedSL], 1ull);
									if (slot < (unsigned long long)walls_view.replaced_capacity) walls_view.replaced[slot] = make_float4(x_f[0], x_f[1], x_f[2], float(axis));
									continue;
								}
							}
							else {//aero_solver: without a sheet, upstream's march
								NFMBackMarchPsiAndT(accs_d_ptr, fine_level, coarse_level, time_steps_d_ptr, u_channel, last_u_node_channel, nfm_start_idx, n, psi, matT, tp);//aero_solver (S7 A15): tp
							}
							//m0 = InterpolateFaceValue(accs_d_ptr[nfm_start_idx], psi, u_channel, last_u_node_channel);
							m0 = InterpolateFaceValue(nfm_query_acc, psi, u_channel, last_u_node_channel);

							Vec m1 = MatrixTimesVec(matT.transpose(), m0);

							tile(Tile::u_channel + axis, l_ijk) = m1[axis];

							//if (m1[axis] > 1e5) {
							//	auto g_ijk = acc.localToGlobalCoord(info, l_ijk);
							//	printf("g_ijk %d %d %d axis %d m1 %f\n", g_ijk[0], g_ijk[1], g_ijk[2], axis, m1[axis]);
							//}
						}
					}
					//aero_solver (S7 A15, src/cirrus/IMPORT.md): the cell's samples, one atomic a warp per counter (a face that took the
					//semi-Lagrangian value keeps the samples its march took before the crossing)
					if (tp) {
						AddWarpCount(counters.nfm_samples, tally.samples);
						AddWarpCount(counters.nfm_unresolved, tally.unresolved);
						AddWarpCount(counters.nfm_coarser, tally.coarser);
						if (counters.trace) TraceFace(counters, tally);//test-only: the per-face counts (the recount)
					}
				}
			}, LEAF, 4
			);
		}


		CalcCellTypesFromLeafs(grid);

		mStageEvents.record(air::kStageNfm);//aero_solver (S7 A1, P5): was cudaDeviceSynchronize(); nfm_advection_time = timer.stop(...); timer.start();
		}//aero_solver: S7's NVTX range (src/air/air_nvtx.h, src/cirrus/IMPORT.md): "nfm" ends
		CheckCudaError("nfm advection");

		//Info("max impulse after nfm: {}", VelocityLinf(grid, u_channel, -1, LEAF, LAUNCH_SUBTREE));
	}

	void applyExternalForce(HADeviceGrid<Tile>& grid, const double dt) {

		//int tmp_ta_node = 0;
		//CalcLeafNodeValuesFromCellCenters(grid, Tile::Ta_channel, tmp_ta_node);


		const nanovdb::Vec3R gravity = mParams.mGravity;
		auto params = mParams;
		grid.launchVoxelFunc(
			[dt, gravity, params] __device__(HATileAccessor<Tile>&acc, HATileInfo<Tile>&info, const Coord & l_ijk) {
			auto& tile = info.tile();
			//if (!tile.isInterior(l_ijk)) return;
			for (int axis : {0, 1, 2}) {
				auto pos = acc.faceCenter(axis, info, l_ijk);

				//auto Ta = InterpolateCellValue(acc, pos, Tile::Ta_channel, tmp_ta_node);
				//auto buoyancy = params.mBuoyancy * (Ta - params.T_ambient);

				nanovdb::Vec3R a = gravity;
				//a[1] += buoyancy;
				tile(Tile::u_channel + axis, l_ijk) += a[axis] * dt;
			}
		}, -1, LEAF, LAUNCH_SUBTREE
		);
	}





	//aero_solver (S2 §3.2, src/cirrus/IMPORT.md): one step in two halves. AdvanceBegin is everything before the projection
	//(the ring, adaptAndAdvect, the external force, the boundary conditions: u* on the new grid), AdvanceCommit the rest
	//(the projection, the vorticity, the step counter). Advance, which the Driver calls, runs them in turn; air::AirSolver
	//calls them separately. The step's timer, a local of Advance before the split and then the member CPUTimer<> advance_timer
	//spanning both halves, is the pair of marks kStageAdvanceStart and kStageAdvanceEnd of mStageEvents (S7 A1, P5)

	//aero_solver (S2 §4.9, src/cirrus/IMPORT.md): the capacity of the flow-map ring, flowmap_stride + 2 grids (upstream's
	//is + 1). Once the ring is full, its grid 0 is the spare that the next step recycles into the new grid; adaptAndAdvect
	//checks at every step that the NFM chain does not read it (Assert, which throws, in every build)
	int ringCapacity() const { return mParams.mFlowMapStride + 2; }

	//aero_solver (S2 P10, §4.9, src/cirrus/IMPORT.md): the rotation of a full ring, AdvanceBegin's (its statements as they were
	//there): the oldest grid, the spare, goes to the back and becomes the new grid, and dt, the step's, replaces the oldest
	//time step
	void rotateRing(const double dt) {
		auto nxt_ptr = grid_ptrs[0];
		grid_ptrs.erase(grid_ptrs.begin());
		grid_ptrs.push_back(nxt_ptr);
		time_steps.erase(time_steps.begin());
		time_steps.push_back(dt);
	}

	//aero_solver (S2 P10, §4.9, src/cirrus/IMPORT.md): rotateRing's reverse, for air::AirSolver's restore: the newest grid goes back
	//to the front, the spare again (its content is not restored: the next step re-adapts it), and oldest_dt, the time step
	//the rotation dropped, is the oldest again
	void rotateRingBack(const double oldest_dt) {
		auto spare_ptr = grid_ptrs.back();
		grid_ptrs.pop_back();
		grid_ptrs.insert(grid_ptrs.begin(), spare_ptr);
		time_steps.pop_back();
		time_steps.insert(time_steps.begin(), oldest_dt);
	}

	//aero_solver (S2 P10, §4.9, src/cirrus/IMPORT.md): the position in the ring of the NFM query grid (nfm_query_grid_ptr, which
	//a step sets at its flow-map phase 0), -1 when it is none of them (before the first step)
	int nfmQueryGridIndex() const {
		for (int i = 0; i < int(grid_ptrs.size()); i++)
			if (grid_ptrs[i] == nfm_query_grid_ptr) return i;
		return -1;
	}

	virtual void Advance(DriverMetaData& metadata) {
		mStageEvents.clear();//aero_solver (S7 P5, src/cirrus/IMPORT.md): the Driver's step (air::AirSolver clears at its begin_step)
		AdvanceBegin(metadata);
		AdvanceCommit(metadata);
		//aero_solver (S7 A1, P5, src/cirrus/IMPORT.md): the Driver's Output reads the stage times after this call: one synchronisation a
		//step (the stages' nine are gone), then the times from the marks
		cudaStreamSynchronize(cudaStreamPerThread);
		readStageTimes();
	}

	//aero_solver (S2 section 3.2, src/cirrus/IMPORT.md): hooks, air::AirSolver's additions to the adaptation (AdaptHooks); none for the
	//Driver's Advance
	void AdvanceBegin(DriverMetaData& metadata, const AdaptHooks* hooks = nullptr) {
		mStageEvents.record(air::kStageAdvanceStart);//aero_solver (S7 A1, P5, src/cirrus/IMPORT.md): was advance_timer.start();
		mAdaptPasses = 0;//aero_solver (S7 A8, src/cirrus/IMPORT.md): the step's adaptation passes, counted by adaptAndAdvect's two loops

		//Info("before advance"); PrintMemoryInfo();

		//aero_solver (S2 §4.9, src/cirrus/IMPORT.md): the ring holds ringCapacity() = flowmap_stride + 2 grids, was + 1. The
		//NFM chain of a step starts at grid 1 or later of a full ring (adaptAndAdvect checks it), so the oldest grid, which
		//the rotation below recycles into the new one, is a spare: the previous step did not read it
		if (grid_ptrs.size() < ringCapacity()) {
			//create a new grid
			auto nxt_ptr = grid_ptrs.back()->deepCopy();
			grid_ptrs.push_back(nxt_ptr);
			time_steps.push_back(metadata.dt);

			//polyscope::init();
			//IOFunc::AddTilesToPolyscopeVolumetricMesh(*nxt_ptr, LEAF, "next grid");
			//polyscope::show();
		}
		else {
			rotateRing(metadata.dt);//aero_solver (S2 P10, §4.9, src/cirrus/IMPORT.md): the statements that were here, which a restore reverses
		}

		auto& grid = *grid_ptrs.back();
		auto& last_grid = *grid_ptrs[grid_ptrs.size() - 2];

		//Info("grid ptrs size: {}", grid_ptrs.size());
		//Info("grid total leafs: {}", grid.numTotalLeafTiles());


		double dt = metadata.dt;


		Debug("frame {} dt {}", metadata.current_frame, dt);//aero_solver (S7 P6, src/cirrus/IMPORT.md): was Info

		adaptAndAdvect(metadata, grid_ptrs, hooks);

		//{

		//	polyscope::init();
		//	auto holder = grid.getHostTileHolderForLeafs();
		//	IOFunc::AddPoissonGridCellCentersToPolyscopePointCloud(holder, { { -1,"type" }, {Tile::vor_channel, "vorticity"} ,{Tile::b_channel, "div"} }
		//	, { {Tile::u_channel,"vel"} });
		//	//IOFunc::AddPoissonGridNodesToPolyscope(holder, { {0,"node_vel"} }, { });
		//	polyscope::show();
		//}

		//FixIsolatedInteriorCells(grid, Tile::b_channel);


		applyExternalForce(grid, dt);

		//aero_solver (S2 section 4.5, src/cirrus/IMPORT.md): the dryers' dye source (src/air/boundaries.h), after the advection, where
		//upstream's applyDyeDensityBC ran (deleted with TVORTEX, its only source)
		if (mParams.mTestCase == BOX && mParams.boxHasDyeSource()) ApplyDryerDye(grid, mParams, Tile::dye_channel);

		applyVelocityBC(grid, metadata.current_time);
	}

	//aero_solver (S2 section 4.2, P6, src/cirrus/IMPORT.md): wall_blocks and components are the projection's (project above); Advance
	//passes neither
	void AdvanceCommit(DriverMetaData& metadata, const WallBlock* wall_blocks = nullptr, const ComponentIndex* components = nullptr) {
		auto& grid = *grid_ptrs.back();

		//projection
		project(grid, Tile::u_channel, metadata.current_time, wall_blocks, components);

		AdvanceCommitEnd(metadata);
	}

	//aero_solver (S2 section 4.3, src/cirrus/IMPORT.md): the rest of AdvanceCommit after the projection, every statement as before and
	//in its order (the vorticity, which overwrites channels 0 to 2 with the node velocities, the step counter, the timer).
	//air::AirSolver's commit with a sheet runs its own projection from project's parts, then this
	void AdvanceCommitEnd(DriverMetaData& metadata) {
		auto& grid = *grid_ptrs.back();

		//CalculateVorticityMagnitudeOnLeafs(grid, mParams.mFineLevel, mParams.mCoarseLevel, Tile::u_channel, 0, Tile::vor_channel);
		CalculateVelocityAndVorticityMagnitudeOnLeafFaceCenters(grid, mParams.mFineLevel, mParams.mCoarseLevel, Tile::u_channel, 0, Tile::vor_channel);//aero_solver: no cell-centre velocity output (S2 P12, src/cirrus/IMPORT.md)

		//{

		//	polyscope::init();
		//	auto holder = grid.getHostTileHolderForLeafs();
		//	IOFunc::AddPoissonGridCellCentersToPolyscopePointCloud(holder, { { -1,"type" }, {Tile::vor_channel, "vorticity"} ,{Tile::b_channel, "div"} }
		//	, { {Tile::u_channel,"vel"} });
		//	//IOFunc::AddPoissonGridNodesToPolyscope(holder, { {0,"node_vel"} }, { });
		//	polyscope::show();
		//}

		CheckCudaError("Advance");
		time_step_counter++;

		//system("pause");

		//aero_solver (S7 P6, src/cirrus/IMPORT.md): the memory report once a frame, at the debug level (was every step)
		if (DebugLogOn() && mMemoryInfoFrame != metadata.current_frame) {
			PrintMemoryInfo();
			mMemoryInfoFrame = metadata.current_frame;
		}
		//system("pause");

		mStageEvents.record(air::kStageAdvanceEnd);//aero_solver (S7 A1, P5, src/cirrus/IMPORT.md): was cudaDeviceSynchronize(); advance_time = advance_timer.stop();

		//writeIterVelocityField(metadata);
	}

	void WriteStatToFile(DriverMetaData& metadata) {
		fs::path output_path = metadata.base_path / "logs";
		fs::create_directories(output_path);
		fs::path output_file = output_path / fmt::format("simulator_stat_{:04d}.txt", metadata.current_frame);
		std::ofstream out(output_file);
		fmt::print(out,
			"frame {}\n"
			"total particles {}\n"
			"total leaf cells {}\n"
			"reseeding time {} ms\n"
			"particle_advection_time {} ms\n"
			"adaptive_time {} ms\n"
			"p2g_time {} ms\n"
			"projection_time {} ms\n"
			"nfm_advection_time {} ms\n"
			"advance_time {} ms\n",
			metadata.current_frame,
			particles.size(),
			grid_ptrs.back()->numTotalLeafTiles() * Tile::SIZE,
			reseeding_time,
			particle_advection_time,
			adaptive_time,
			p2g_time,
			projection_time,
			nfm_advection_time,
			advance_time);
		out.close();
	}

	void PrintMemoryInfo(void) {
		double M = 1024 * 1024, G = 1024 * 1024 * 1024;
		double particle_num = particles.size();
		double particle_capacity = particles.capacity();
		double total_tile_num = 0;
		for (auto grid_ptr : grid_ptrs) {
			auto& grid = *grid_ptr;
			total_tile_num += grid.numTotalTiles();
		}
		double total_num_voxels = total_tile_num * Tile::SIZE;
		double memory_size_gb = (particle_num * sizeof(Particle) + total_tile_num * sizeof(Tile)) / G;
		double capacity_size_gb = (particle_capacity * sizeof(Particle) + total_tile_num * sizeof(Tile)) / G;
		
		Info("total {:.3f}({:.3f})M particles, {:.3f}M tiles and {:.3f}M voxels, memory size {:.3f}({:.3f})G", particle_num / M, particle_capacity / M, total_tile_num / M, total_num_voxels / M, memory_size_gb, capacity_size_gb);

		size_t free_mem, total_mem;

		// 查询设备的内存信息
		cudaError_t err = cudaMemGetInfo(&free_mem, &total_mem);
		if (err != cudaSuccess) {
			std::cerr << "Failed to get CUDA memory info: " << cudaGetErrorString(err) << std::endl;
			return;
		}

		// 转换为GB
		double free_mem_gb = static_cast<double>(free_mem) / (1024 * 1024 * 1024);
		double total_mem_gb = static_cast<double>(total_mem) / (1024 * 1024 * 1024);
		double used_mem_gb = total_mem_gb - free_mem_gb;
		Info("Using CUDA Memory: total {:.3f}G, free {:.3f}G, used {:.3f}G, background {:.3f}({:.3f})G", total_mem_gb, free_mem_gb, used_mem_gb, used_mem_gb - memory_size_gb, used_mem_gb - capacity_size_gb);

		// 查询 CPU 内存信息
#ifdef _WIN32
		MEMORYSTATUSEX memInfo;
		memInfo.dwLength = sizeof(MEMORYSTATUSEX);
		if (GlobalMemoryStatusEx(&memInfo)) {
			double total_physical_gb = static_cast<double>(memInfo.ullTotalPhys) / G;
			double free_physical_gb = static_cast<double>(memInfo.ullAvailPhys) / G;
			double used_physical_gb = total_physical_gb - free_physical_gb;
			Info("Using CPU Memory: total {:.3f}G, free {:.3f}G, used {:.3f}G",
				total_physical_gb, free_physical_gb, used_physical_gb);
		}
		else {
			std::cerr << "Failed to get CPU memory info on Windows." << std::endl;
		}
#else
		struct sysinfo memInfo;
		if (sysinfo(&memInfo) == 0) {
			double total_physical_gb = static_cast<double>(memInfo.totalram) * memInfo.mem_unit / G;
			double free_physical_gb = static_cast<double>(memInfo.freeram) * memInfo.mem_unit / G;
			double used_physical_gb = total_physical_gb - free_physical_gb;
			Info("Using CPU Memory: total {:.3f}G, free {:.3f}G, used {:.3f}G",
				total_physical_gb, free_physical_gb, used_physical_gb);
		}
		else {
			std::cerr << "Failed to get CPU memory info on Linux." << std::endl;
		}
#endif
	}
};