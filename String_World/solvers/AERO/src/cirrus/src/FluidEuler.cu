#include "FluidEuler.h"
#include "Random.h"
#include "air_scratch.cuh"//aero_solver (S7 P1): the air's growths noted (src/air/air_scratch.cuh, src/cirrus/IMPORT.md)

#include <cub/cub.cuh>
#include <cub/block/block_reduce.cuh>
#include <thrust/execution_policy.h>
#include <thrust/iterator/counting_iterator.h>//aero_solver (S7 A9, src/cirrus/IMPORT.md): the reseeding's compacted readback
#include <algorithm>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>

__device__ Vec NFMErodedAdvectionPoint(const int axis, const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, const Coord& l_ijk) {
	auto g_ijk = acc.localToGlobalCoord(info, l_ijk);
	auto ng_ijk = g_ijk; ng_ijk[axis]--;
	HATileInfo<Tile> ninfo; Coord nl_ijk;
	acc.findVoxel(info.mLevel, ng_ijk, ninfo, nl_ijk);

	int effect_level = info.mLevel;
	Coord effect_g_ijk = g_ijk;

	if (!ninfo.empty() && (ninfo.mType & GHOST)) {
		effect_level = info.mLevel - 1;
		effect_g_ijk = acc.parentCoord(g_ijk);
	}
	return acc.faceCenterGlobal(axis, effect_level, effect_g_ijk);
}

//aero_solver: when the insert would exceed the capacity, the capacity grows geometrically, by half (or to the size
//needed if that is more), with one Warn line; upstream reserved the size needed plus the shortfall again, so a run that
//outgrows its reserve by a few particles per step reallocated, and copied every particle, at every step (S2 P12,
//src/cirrus/IMPORT.md). Returns the shortfall, as upstream
size_t SmartResizeParticlesForInsert(thrust::device_vector<Particle>& particles, const size_t insert_num) {
	const size_t old_capacity = particles.capacity();
	const size_t needed = particles.size() + insert_num;
	if (needed <= old_capacity) return 0;

	const size_t grown = old_capacity + old_capacity / 2;
	particles.reserve(needed > grown ? needed : grown);
	air::NoteGrowth("the particles", particles.capacity() * sizeof(Particle), old_capacity > 0 ? 2 : 1);//aero_solver (S7 P1): a noted high-water growth
	Warn("particles: {} needed, capacity {} grown to {}", needed, old_capacity, particles.capacity());
	return needed - old_capacity;
}

void ClearAllNeumannNeighborFaces(HADeviceGrid<Tile>& grid)
{
	grid.launchVoxelFunc(
		[=] __device__(HATileAccessor<Tile>&acc, HATileInfo<Tile>&info, const Coord & l_ijk) {
		for (int axis : {0, 1, 2}) {
			//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): a wall face (its owner's wall bit, src/air/wall_block.cuh) is not
			//cleared: it keeps its velocity, which the wall's datum write sets
			if (isWallFace(info.tile().type(l_ijk), axis)) continue;
			bool to_set = false;
			IterateFaceNeighborCellTypes(acc, info, l_ijk, axis, [&](const uint8_t type0, const uint8_t type1) {
				if ((type0 & NEUMANN) || (type1 & NEUMANN) || ((type0 & DIRICHLET) && (type1 & DIRICHLET))) {
					to_set = true;
				}
				});
			if (to_set) {
				info.tile()(Tile::u_channel + axis, l_ijk) = 0;
			}
		}
	}, -1, LEAF, LAUNCH_SUBTREE
	);
}

//must calcualte node velocities first
__device__ Vec RK4ForwardPosition(const HATileAccessor<Tile>& acc, const Vec& pos, const double dt, const int u_channel, const int node_u_channel) {
	double c1 = 1.0 / 6.0 * dt, c2 = 1.0 / 3.0 * dt, c3 = 1.0 / 3.0 * dt, c4 = 1.0 / 6.0 * dt;
	Vec vel1 = InterpolateFaceValue(acc, pos, u_channel, node_u_channel);
	Vec pos1 = pos + vel1 * 0.5 * dt;
	Vec vel2 = InterpolateFaceValue(acc, pos1, u_channel, node_u_channel);
	Vec pos2 = pos + vel2 * 0.5 * dt;
	Vec vel3 = InterpolateFaceValue(acc, pos2, u_channel, node_u_channel);
	Vec pos3 = pos + vel3 * dt;
	Vec vel4 = InterpolateFaceValue(acc, pos3, u_channel, node_u_channel);
	return pos + c1 * vel1 + c2 * vel2 + c3 * vel3 + c4 * vel4;
}

__device__ Vec SemiLagrangianBackwardPosition(const HATileAccessor<Tile>& acc, const Vec& pos, const T dt, const int u_channel, const int node_u_channel) {
	auto v0 = InterpolateFaceValue(acc, pos, u_channel, node_u_channel);
	auto pos1 = pos - 0.5 * dt * v0;
	auto v1 = InterpolateFaceValue(acc, pos1, u_channel, node_u_channel);
	auto pos2 = pos - dt * v1;
	return pos2;
}


void MarkOldParticlesAsInvalid(thrust::device_vector<Particle>& particles, const T current_time, const T particle_life) {
	auto particles_ptr = thrust::raw_pointer_cast(particles.data());
	LaunchIndexFunc([=] __device__(int idx) {
		auto& p = particles_ptr[idx];

		if (current_time - p.start_time > particle_life) {
			p.pos = Vec(NODATA, NODATA, NODATA);
		}

	}, particles.size(), 128);
}

//void AdvectParticlesRK2Forward(HADeviceGrid<Tile>& grid, const int u_channel, const int node_u_channel, const double dt, thrust::device_vector<Particle>& particles_d) {
//	//advect particles
//	auto particles_ptr = thrust::raw_pointer_cast(particles_d.data());
//	auto acc = grid.deviceAccessor();
//	LaunchIndexFunc([=] __device__(int idx) {
//		auto& p = particles_ptr[idx];
//
//		RK2ForwardPositionAndT(acc, dt, u_channel, node_u_channel, p.pos, p.matT);
//
//		//p.pos = phi;
//		//p.pos = RK4ForwardPosition(acc, p.pos, dt, Tile::u_channel, node_u_channel);
//	}, particles_d.size(), 128);
//}
//
//


__global__ void CalculateReseedingNumbersOnLeafTiles128Kernel(const T current_time, HATileAccessor<Tile> acc, HATileInfo<Tile>* tile_infos, FluidParams params, const int tmp_channel, const int num_particles_per_cell, int* reseed_number_per_cell) {
	int bidx = blockIdx.x;
	auto& info = tile_infos[bidx];
	auto& tile = info.tile();

	if (!(info.mType & LEAF)) return;

	//int reseed_threshold = num_particles_per_cell / 2;
	int reseed_threshold = 1;

	for (int i = threadIdx.x; i < Tile::SIZE; i += blockDim.x) {
		auto l_ijk = acc.localOffsetToCoord(i);
		int reseed_num = 0;

		//bool has_neumann_neighbor = false;
		//HATileInfo<Tile> ninfo; Coord nl_ijk;
		//if (tile.type(l_ijk) == INTERIOR) {
		//	acc.iterateSameLevelNeighborVoxels(info, l_ijk, [&]__device__(const HATileInfo<Tile>&_ninfo, const Coord & _nl_ijk, const int axis, const int sgn) {
		//		if (!_ninfo.empty()) {
		//			auto& ntile = _ninfo.tile();
		//			if (ntile.type(_nl_ijk) & NEUMANN) {
		//				has_neumann_neighbor = true;
		//				ninfo = _ninfo;
		//				nl_ijk = _nl_ijk;
		//			}
		//		}
		//	});
		//}

		//bool inside_reseeding_region = false;
		//if (has_neumann_neighbor) {
		//	int boundary_axis, boundary_off;
		//	if (!FluidParams::queryBoundaryDirection(acc, ninfo, nl_ijk, boundary_axis, boundary_off)) {
		//		inside_reseeding_region = true;
		//	}
		//}

		
		//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): the type without the wall bits (src/air/wall_block.cuh); upstream compared
		//the whole byte, which a cell with a wall face would fail
		if ((tile.type(l_ijk) & kCellTypeBits) == INTERIOR && params.isInParticleGenerationRegion(current_time, acc, info, l_ijk)) {
		//if (inside_reseeding_region) {
			int num_particles = tile(tmp_channel, l_ijk);
			if (num_particles < reseed_threshold) {
				reseed_num = num_particles_per_cell - num_particles;
				//int total_idx = bidx * Tile::SIZE + i;
			}
		}
		reseed_number_per_cell[bidx * Tile::SIZE + i] = reseed_num;
	}
}

//aero_solver (S7 A9, src/cirrus/IMPORT.md): the reseeding's compacted readback. SeedReadback: the pinned host copies of the selected
//cells (head: [0] their count, then idx: up to `cap` cell indices) and of their counts, grown to the high water (x 1.5 + 1024), noted
struct SeedReadback {
	int* head = nullptr;
	int* idx = nullptr;
	int* cnt = nullptr;
	int cap = 0;
	//aero_solver (S7 Task 10, folded from Task 9's review M-2, src/cirrus/IMPORT.md): the first copy's entries, which follow the selection
	//(1.5 x the last count + 1024, at most cap) instead of the pinned buffers' high water: one spike of the selection no longer makes
	//every later step copy its size; a count above the window takes a second copy, as a count above cap did
	int window = 0;
};
//a cell to seed: its count positive (the full loop's test)
struct SeedCellPositive {
	const int* cnt;
	__host__ __device__ bool operator()(int i) const { return cnt[i] > 0; }
};
static __global__ void GatherSeedCountsKernel(const int* sel, const int* cnt, int* out) {
	const int n = sel[0];   // the selection's count, on the device
	for (int s = blockIdx.x * blockDim.x + threadIdx.x; s < n; s += gridDim.x * blockDim.x) out[s] = cnt[sel[1 + s]];
}
static void GatherSeedCounts(const int* sel, const int* cnt, int* out, int n_cells) {
	if (n_cells > 0) GatherSeedCountsKernel << <(std::min)((n_cells + 255) / 256, 4096), 256, 0, cudaStreamPerThread >> > (sel, cnt, out);
	const cudaError_t err = cudaGetLastError();
	if (err != cudaSuccess) throw std::runtime_error(std::string("ReseedParticles: the selected cells' counts: ") + cudaGetErrorString(err));
}
static void Regrow(SeedReadback& rb, int cap) {
	const int calls = rb.head ? 4 : 2;
	if (rb.head) cudaFreeHost(rb.head), cudaFreeHost(rb.cnt);
	rb.head = rb.idx = rb.cnt = nullptr;
	rb.cap = 0;
	if (cudaMallocHost(&rb.head, sizeof(int) * (size_t(cap) + 1)) != cudaSuccess || cudaMallocHost(&rb.cnt, sizeof(int) * size_t((std::max)(cap, 1))) != cudaSuccess)
		throw std::runtime_error("ReseedParticles: the selected cells' pinned copies (cudaMallocHost)");
	rb.idx = rb.head + 1;
	rb.cap = cap;
	air::NoteGrowth("the reseeding's pinned selection", sizeof(int) * (2 * size_t(cap) + 1), calls);//a high-water growth (S7 P1)
}
//one packed readback (two copies and one synchronisation) of the count and up to `cap` indices and counts (at most the n_cells the
//arrays hold); when the count exceeds the bound, the bound grows and the rest is copied: a second readback, the high water's only
static int ReadSeedCells(const int* sel, const int* counts, int n_cells, SeedReadback& rb) {
	if (rb.cap == 0) Regrow(rb, 1024);
	auto read = [&](int m) {
		if (cudaMemcpyAsync(rb.head, sel, sizeof(int) * (size_t(m) + 1), cudaMemcpyDeviceToHost, cudaStreamPerThread) != cudaSuccess ||
			(m > 0 && cudaMemcpyAsync(rb.cnt, counts, sizeof(int) * size_t(m), cudaMemcpyDeviceToHost, cudaStreamPerThread) != cudaSuccess))
			throw std::runtime_error("ReseedParticles: the selected cells' readback (cudaMemcpyAsync)");
		const cudaError_t err = cudaStreamSynchronize(cudaStreamPerThread);
		if (err != cudaSuccess) throw std::runtime_error(std::string("ReseedParticles: the selected cells' readback: ") + cudaGetErrorString(err));
	};
	if (rb.window <= 0) rb.window = rb.cap;
	const int first = (std::min)((std::min)(rb.window, rb.cap), n_cells);//aero_solver (S7 Task 10, Task 9's review M-2): the window
	read(first);
	const int n = rb.head[0];
	if (n > first) {
		if (n > rb.cap) Regrow(rb, n * 3 / 2 + 1024);
		read(n);
	}
	rb.window = (std::min)(n + n / 2 + 1024, rb.cap);//aero_solver (S7 Task 10, Task 9's review M-2): the next first copy follows this count
	return n;
}
//the particles of the cells to seed, in their order: per cell (tile_idx, l_idx) and count, `count` particles drawn uniformly in the
//cell's box, the counter numbering them (the full loop's body, :200-224 at f01b348)
static void SeedCell(HADeviceGrid<Tile>& grid, const HATileAccessor<Tile>& acc, int idx, int count, double current_time, RandomGenerator& rng,
	uint64_t& global_particle_counter, thrust::host_vector<Particle>& out) {
	int tile_idx = idx / Tile::SIZE;
	int l_idx = idx % Tile::SIZE;
	auto& info = grid.hAllTiles[tile_idx];
	auto l_ijk = acc.localOffsetToCoord(l_idx);

	//sample random particles
	auto bbox = acc.voxelBBox(info, l_ijk);
	auto minPoint = bbox.min();
	auto maxPoint = bbox.max();

	for (int i = 0; i < count; i++) {
		auto x = rng.uniform(minPoint[0], maxPoint[0]);
		auto y = rng.uniform(minPoint[1], maxPoint[1]);
		auto z = rng.uniform(minPoint[2], maxPoint[2]);

		Particle p;
		p.global_idx = global_particle_counter++;
		p.pos = Vec(x, y, z);
		p.impulse = Vec(0., 0., 0.);
		p.matT = Eigen::Matrix3<T>::Identity();
		p.start_time = current_time;
		out.push_back(p);
	}
}
//kCheckReseed (test-only, P-R11): the full readback and the loop over every cell (f01b348's :192-225) on copies of the generator and
//the counter, compared with the compacted path's particles field by field (pos, global_idx, impulse, matT, start_time, bit for bit):
//one comparison a reseeding, the first mismatch described
static void CheckReseed(const thrust::device_vector<int>& cell_counts_d, HADeviceGrid<Tile>& grid, double current_time, RandomGenerator rng,
	uint64_t counter, const thrust::host_vector<Particle>& got, air::Crosscheck& check) {
	const thrust::host_vector<int> cell_particle_num_h = cell_counts_d;
	auto acc = grid.hostAccessor();
	thrust::host_vector<Particle> want;
	for (int idx = 0; idx < int(cell_particle_num_h.size()); idx++)
		if (cell_particle_num_h[idx] > 0) SeedCell(grid, acc, idx, cell_particle_num_h[idx], current_time, rng, counter, want);
	auto same = [](const Particle& a, const Particle& b) {
		return std::memcmp(&a.pos, &b.pos, sizeof(a.pos)) == 0 && a.global_idx == b.global_idx && std::memcmp(&a.impulse, &b.impulse, sizeof(a.impulse)) == 0 &&
			std::memcmp(&a.matT, &b.matT, sizeof(a.matT)) == 0 && std::memcmp(&a.start_time, &b.start_time, sizeof(a.start_time)) == 0;
	};
	long long first = -1;
	const size_t n = (std::min)(want.size(), got.size());
	for (size_t i = 0; i < n && first < 0; i++)
		if (!same(want[i], got[i])) first = (long long)i;
	++check.checks;
	if (first < 0 && want.size() == got.size()) return;
	++check.mismatches;
	if (check.first.empty())
		check.first = fmt::format("the reseeding at t = {}: {} particles compacted, {} by the full loop{}", current_time, got.size(), want.size(),
			first >= 0 ? fmt::format("; the first that differs: {}", first) : std::string());
}

void ReseedParticles(HADeviceGrid<Tile>& grid, const FluidParams& params, const int tmp_channel, const double current_time, const int num_particles_per_cell, thrust::device_vector<Particle>& particles, RandomGenerator& rng, uint64_t& global_particle_counter, air::Crosscheck* check) {
	//CPUTimer timer; timer.start();
	//aero_solver: global_particle_counter and rng are FluidEuler's members, passed in; they were function statics here
	//(S2 P12, src/cirrus/IMPORT.md)
	CountParticleNumberInLeafCells(grid, particles, tmp_channel);

	//cudaDeviceSynchronize(); timer.stop("count particles"); timer.start();

	//int reseed_threshold = num_particles_per_cell / 2;
	//int reseed_threshold = 

	static thrust::device_vector<int> cell_particle_num_d;
	if (cell_particle_num_d.size() < grid.dAllTiles.size() * Tile::SIZE) {
		air::ResizeGrown(cell_particle_num_d, grid.dAllTiles.size() * Tile::SIZE, "the reseeding's counts per cell");//aero_solver (S7 P1): noted, with headroom
	}
	//Assert(cell_particle_num_d.size() == grid.dAllTiles.size() * Tile::SIZE,"");

	thrust::fill(cell_particle_num_d.begin(), cell_particle_num_d.end(), 0);
	auto cell_particle_num_d_ptr = thrust::raw_pointer_cast(cell_particle_num_d.data());
	
	auto info_ptr = thrust::raw_pointer_cast(grid.dAllTiles.data());
	auto acc_d = grid.deviceAccessor();
	CalculateReseedingNumbersOnLeafTiles128Kernel << <grid.dAllTiles.size(), 128 >> > (current_time, acc_d, info_ptr, params, tmp_channel, num_particles_per_cell, cell_particle_num_d_ptr);

	//cudaDeviceSynchronize(); timer.stop("calc reseeding number of each voxel"); timer.start();

	//aero_solver (S7 A9, src/cirrus/IMPORT.md): the cells to seed selected on the device in index order (cub::DeviceSelect::If is
	//stable), their indices and counts read back in one packed copy (a second only when they exceed the previous high water): the host
	//loop below visits the same cells in the same order and draws the same numbers as the loop over every cell did (the full readback
	//of every cell's count, about 10 MB a step on E4, kept as kCheckReseed's reference, CheckReseed)
	const bool checking = check && (check->flags & air::kCheckReseed);
	std::optional<RandomGenerator> rng_before;   //kCheckReseed: the generator and the counter before the draws, for the full loop
	if (checking) rng_before = rng;
	const uint64_t counter_before = global_particle_counter;
	const int n_cells = int(grid.dAllTiles.size() * Tile::SIZE);
	static thrust::device_vector<int> sel, sel_counts;   //sel: [0] the count, then the selected cell indices; sel_counts: their counts
	static SeedReadback rb;
	if (int(sel.size()) < n_cells + 1) air::ResizeGrown(sel, size_t(n_cells) + 1, "the reseeding's selected cells");//noted (S7 P1)
	if (int(sel_counts.size()) < n_cells) air::ResizeGrown(sel_counts, size_t(n_cells), "the reseeding's selected counts");
	int n_sel = 0;
	if (n_cells > 0) {
		const SeedCellPositive positive{ cell_particle_num_d_ptr };
		size_t bytes = 0;
		if (cub::DeviceSelect::If(nullptr, bytes, thrust::counting_iterator<int>(0), sel.data().get() + 1, sel.data().get(), n_cells, positive,
			cudaStreamPerThread) != cudaSuccess ||
			cub::DeviceSelect::If(air::Arena().raw(bytes, 4), bytes, thrust::counting_iterator<int>(0), sel.data().get() + 1, sel.data().get(), n_cells,
				positive, cudaStreamPerThread) != cudaSuccess)//its temporary storage: the arena's slot 4 (S7 A3, P1)
			throw std::runtime_error("ReseedParticles: the cells to seed (cub::DeviceSelect::If)");
		GatherSeedCounts(sel.data().get(), cell_particle_num_d_ptr, sel_counts.data().get(), n_cells);
		n_sel = ReadSeedCells(sel.data().get(), sel_counts.data().get(), n_cells, rb);
	}

	auto acc = grid.hostAccessor();
	thrust::host_vector<Particle> reseed_particles_h;
	for (int s = 0; s < n_sel; s++) SeedCell(grid, acc, rb.idx[s], rb.cnt[s], current_time, rng, global_particle_counter, reseed_particles_h);
	if (checking) CheckReseed(cell_particle_num_d, grid, current_time, *rng_before, counter_before, reseed_particles_h, *check);

	//cudaDeviceSynchronize(); timer.stop(fmt::format("generating host reseeding list {}", reseed_particles_h.size())); timer.start();

	int diff = SmartResizeParticlesForInsert(particles, reseed_particles_h.size());

	//cudaDeviceSynchronize(); timer.stop(fmt::format("resize particles {} more", diff)); timer.start();

	particles.insert(particles.end(), reseed_particles_h.begin(), reseed_particles_h.end());

	//cudaDeviceSynchronize(); timer.stop("insert particles to device"); timer.start();

	// auto holder_ptr = grid.getHostTileHolderForLeafs();
	

	// thrust::host_vector<Particle> reseed_particles_h;

	// auto acc = grid.hostAccessor();
	// holder_ptr->iterateLeafCells([&](const HATileInfo<Tile>& info, const Coord& l_ijk) {
	// 	auto& tile = info.tile();
	// 	Vec pos = acc.cellCenter(info, l_ijk);
	// 	if (tile.type(l_ijk) == INTERIOR && params.isInParticleGenerationRegion(acc, info, l_ijk)) {

	// 		int num_particles = tile(tmp_channel, l_ijk);
	// 		if (num_particles < reseed_threshold) {
	// 			//sample random particles
	// 			auto bbox = acc.voxelBBox(info, l_ijk);
	// 			auto minPoint = bbox.min();
	// 			auto maxPoint = bbox.max();

	// 			for (int i = 0; i < num_particles_per_cell - num_particles; i++) {
	// 				auto x = rng.uniform(minPoint[0], maxPoint[0]);
	// 				auto y = rng.uniform(minPoint[1], maxPoint[1]);
	// 				auto z = rng.uniform(minPoint[2], maxPoint[2]);

	// 				Particle p;
	// 				p.pos = Vec(x, y, z);
	// 				p.impulse = Vec(0., 0., 0.);
	// 				p.matT = Eigen::Matrix3<T>::Identity();
	// 				p.start_time = current_time;
	// 				reseed_particles_h.push_back(p);
	// 			}
	// 		}
	// 	}
	// 	});
	
	//particles.insert(particles.end(), reseed_particles_h.begin(), reseed_particles_h.end());
}


////mark interested area (to refine) is min of a tile is 0 and max of a tile is greater than 0
//__global__ void LockedMarkInterestAreaKernelMinAndMax(HATileAccessor<PoissonTile<T>> acc, HATileInfo<PoissonTile<T>>* infos, const uint8_t tmp_channel, int subtree_level, uint8_t launch_types) {
//	const HATileInfo<PoissonTile<T>>& info = infos[blockIdx.x];
//	Coord l_ijk = Coord(threadIdx.x, threadIdx.y, threadIdx.z);
//
//	if (!(info.subtreeType(subtree_level) & launch_types)) {
//		if (l_ijk == Coord(0, 0, 0)) {
//			auto& tile = info.tile();
//			tile.mIsInterestArea = false;
//		}
//		return;
//	}
//
//	auto& tile = info.tile();
//	T value = tile(tmp_channel, l_ijk);
//
//	typedef cub::BlockReduce<T, Tile::DIM, cub::BLOCK_REDUCE_WARP_REDUCTIONS, Tile::DIM, Tile::DIM> BlockReduce;
//	__shared__ typename BlockReduce::TempStorage temp_storage_min;
//	__shared__ typename BlockReduce::TempStorage temp_storage_max;
//
//	T minValue = BlockReduce(temp_storage_min).Reduce(value, thrust::minimum<T>());
//	T maxValue = BlockReduce(temp_storage_max).Reduce(value, thrust::maximum<T>());
//
//	if (l_ijk == Coord(0, 0, 0)) {
//		auto& tile = info.tile();
//		//if (maxValue > 0) {
//		//	tile.mIsInterestArea = true;
//		//}
//		//else {
//		//	tile.mIsInterestArea = false;
//		//}
//		printf("minValue: %f, maxValue: %f\n", minValue, maxValue);
//
//		if (minValue == 0 && maxValue > 0) {
//			tile.mIsInterestArea = true;
//			tile.mIsLockedRefine = true;
//		}
//		else {
//			tile.mIsInterestArea = false;
//			tile.mIsLockedRefine = false;
//		}
//	}
//}

// Kernel to mark the interested area based on min and max values in a tile
__global__ void LockedMarkInterestAreaMinAndMax128Kernel(HATileAccessor<PoissonTile<T>> acc, HATileInfo<PoissonTile<T>>* infos, const uint8_t tmp_channel, int subtree_level, uint8_t launch_types) {
	int bi = blockIdx.x;  // Block index
	int ti = threadIdx.x; // Thread index within the block

	const HATileInfo<PoissonTile<T>>& info = infos[bi];

	// Early exit if the subtree type does not match the launch type
	if (!(info.subtreeType(subtree_level) & launch_types)) {
		if (ti == 0) {
			auto& tile = info.tile();
			tile.mIsInterestArea = false;
			tile.mIsLockedRefine = false;
		}
		return;
	}

	auto& tile = info.tile();
	auto dataAsFloat4 = reinterpret_cast<float4*>(tile.mData[tmp_channel]);
	float4 value = dataAsFloat4[ti];

	// Calculate thread-local min and max
	T thread_min = min(min(value.x, value.y), min(value.z, value.w));
	T thread_max = max(max(value.x, value.y), max(value.z, value.w));

	// Use CUB to perform block-wide reduction
	typedef cub::BlockReduce<T, 128> BlockReduce;
	__shared__ typename BlockReduce::TempStorage temp_storage_min;
	__shared__ typename BlockReduce::TempStorage temp_storage_max;

	T block_min = BlockReduce(temp_storage_min).Reduce(thread_min, thrust::minimum<T>());
	T block_max = BlockReduce(temp_storage_max).Reduce(thread_max, thrust::maximum<T>());

	// The first thread writes the results to the tile metadata
	if (ti == 0) {
		if (block_min == 0 && block_max > 0) {
			tile.mIsInterestArea = true;
			//tile.mIsLockedRefine = true;
		}
		else {
			tile.mIsInterestArea = false;
			//tile.mIsLockedRefine = false;
		}

		// Debugging output
		//printf("Block %d: minValue = %f, maxValue = %f\n", bi, block_min, block_max);
	}
}

int LockedRefineWithNonBoundaryNeumannCellsOneStep(const T current_time, HADeviceGrid<Tile>& grid, const FluidParams params, const int tmp_channel, bool verbose) {
	int coarse_level = params.mCoarseLevel;
	int fine_level = params.mFineLevel;
	auto levelTarget = [coarse_level, fine_level]__device__(const HATileAccessor<Tile> &acc, const HATileInfo<Tile> &info) ->int {
		auto& tile = info.tile();
		if (tile.mIsInterestArea > 0) return fine_level;
		return coarse_level;
	};
	//mark non-boundary neumann cells
	grid.launchVoxelFuncOnAllTiles(
		[=] __device__(HATileAccessor<Tile>& acc, HATileInfo<Tile>& info, const Coord& l_ijk) {
		auto& tile = info.tile();
		tile(tmp_channel, l_ijk) = 0;
		if (tile.type(l_ijk) & NEUMANN) {
			int boundary_axis, boundary_off;
			if (params.cellType(current_time, acc, info, l_ijk, boundary_axis, boundary_off) == NEUMANN) {
				if (boundary_axis == -1) {
					tile(tmp_channel, l_ijk) = 1;
				}
			}
			//int boundary_axis, boundary_off;
			//if (!FluidParams::queryBoundaryDirection(acc, info, l_ijk, boundary_axis, boundary_off)) {
			//	tile(tmp_channel, l_ijk) = 1;
			//}
		}
	}, LEAF, 4
	);

	{
		//Info("all {} tiles", grid.dAllTiles.size());
		auto info_ptr = thrust::raw_pointer_cast(grid.dAllTiles.data());
		LockedMarkInterestAreaMinAndMax128Kernel << <grid.dAllTiles.size(), 128 >> > (grid.deviceAccessor(), info_ptr, tmp_channel, -1, LEAF);
	}

	auto refine_cnts = RefineLeafsOneStep(grid, levelTarget, verbose);
	SpawnGhostTiles(grid, verbose);
	if (verbose) Info("Refine {} tiles on each layer", refine_cnts);
	auto cnt = std::accumulate(refine_cnts.begin(), refine_cnts.end(), 0);

	//Info("locked refine with non-boundary neumann cells one step: {}", cnt);

	return cnt;
}