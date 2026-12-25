#pragma once

#include "HAAccessor.h"

#include <vector>
//to print std::vector
#include <fmt/ranges.h>

#include <thrust/device_vector.h>
#include <thrust/host_vector.h>
#include <thrust/copy.h>

#include <atomic>//aero_solver (S7 P4): NextGridGeneration
#include <cstdint>
#include <algorithm>//aero_solver (S7 A6): the dirty slots sorted
#include <cstring>//aero_solver (S7 A6): the staged and compared bytes
#include <string>
#include "air_tile_pool.h"//aero_solver (S7 A7, src/air/air_tile_pool.h: C++17, the CUDA runtime only): the ring's tile pool
#include "air_crosscheck.h"//aero_solver (S7 A6, P-R11, src/air/air_crosscheck.h: the standard library only): kCheckAdaptUpload

void CheckCudaError(const std::string& message);

//aero_solver (S7 A6, src/cirrus/IMPORT.md): the dirty upload's scatter (HADeviceGrid::uploadDirty): entry i of values, a table entry's
//bytes as the host holds them, into slot slots[i] of table, copied as 8-byte words so that every byte, the padding included, is the
//host's (an assignment of the struct need not copy its padding)
template<class Info>
__global__ void ScatterSlotsKernel(const uint32_t* slots, const Info* values, int n, Info* table) {
	static_assert(sizeof(Info) % sizeof(uint2) == 0 && alignof(Info) >= alignof(uint2), "ScatterSlotsKernel: a table entry of 8-byte words");
	const int i = blockIdx.x * blockDim.x + threadIdx.x;
	if (i >= n) return;
	const uint2* src = reinterpret_cast<const uint2*>(values + i);
	uint2* dst = reinterpret_cast<uint2*>(table + slots[i]);
	for (int w = 0; w < int(sizeof(Info) / sizeof(uint2)); w++) dst[w] = src[w];
}

//aero_solver (S7 P4, A4, src/cirrus/IMPORT.md): the process's generation counter. Every syncHostAndDevice of every grid takes the next
//value as the grid's generation (HADeviceGrid::mGeneration), and the air's component index takes its own from it (src/air/components.h),
//so that no two grids - nor a grid allocated where a freed one lived - share a generation: a graph captured on a grid replays only at
//the generation it was captured at
inline uint64_t NextGridGeneration() {
	static std::atomic<uint64_t> counter{0};
	return ++counter;
}

template <typename T>
class DeviceReducer {
public:
	thrust::device_vector<T> d_data;         // 使用 device_vector 来存储数据
	thrust::device_vector<char> d_temp_sum;  // 使用 device_vector 来存储临时存储区
	thrust::device_vector<char> d_temp_max;  // 使用 device_vector 来存储最大值的临时存储区
	size_t n;                                // 数据长度
	size_t temp_bytes_sum;                   // 临时存储空间字节数
	size_t temp_bytes_max;                   // 最大值临时存储空间字节数

	DeviceReducer() : n(0), temp_bytes_sum(0), temp_bytes_max(0) {}

	T* data(void) {
		return thrust::raw_pointer_cast(d_data.data());
	}

	//aero_solver (S7 A3, P1, src/cirrus/IMPORT.md): d_data and the two temporaries reserved for cap entries (the grid's hash
	//capacity, syncHostAndDevice), so that resize allocates nothing in a step: cub's temporary storage for n items grows with n up to
	//a bound, never past its size at cap
	void reserve(size_t cap) {
		if (cap == 0 || cap <= d_data.capacity()) return;
		d_data.reserve(cap);
		size_t bytes_sum = 0, bytes_max = 0;
		cub::DeviceReduce::Sum(nullptr, bytes_sum, data(), data(), cap);
		cub::DeviceReduce::Max(nullptr, bytes_max, data(), data(), cap);
		d_temp_sum.reserve(bytes_sum);
		d_temp_max.reserve(bytes_max);
	}

	//aero_solver (S7 A6, src/cirrus/IMPORT.md): d_data and the two temporaries grow only (a smaller n keeps their size), so that a later
	//growth within their high water constructs no entry (thrust's resize launches a kernel and synchronises for that); n is the count
	//the reductions take, temp_bytes_* their temporaries' sizes for n. S7 Task 9 (folded from Task 8's review, M-1): a growth of their
	//size is thrust::no_init (their element types are trivially constructible; every reader writes before it reads): within the
	//reserved capacity it launches nothing and does not synchronise (a value-initialising resize did both, at each new high water)
	void resize(size_t len) {
		n = len;

		if (n > 0) {
			if (d_data.size() < n) d_data.resize(n, thrust::no_init);

			// Allocate temp storage for sum
			cub::DeviceReduce::Sum(nullptr, temp_bytes_sum, data(), data(), n);
			if (d_temp_sum.size() < temp_bytes_sum) d_temp_sum.resize(temp_bytes_sum, thrust::no_init);

			// Allocate temp storage for max
			cub::DeviceReduce::Max(nullptr, temp_bytes_max, data(), data(), n);
			if (d_temp_max.size() < temp_bytes_max) d_temp_max.resize(temp_bytes_max, thrust::no_init);
		}
	}

	void sumAsyncTo(T* d_result) {
		if (n > 0) {
			cub::DeviceReduce::Sum(thrust::raw_pointer_cast(d_temp_sum.data()), temp_bytes_sum, data(), d_result, n);
			CheckCudaError("DeviceReducer: cub::DeviceReduce::Sum");
		}
	}

	void maxAsyncTo(T* d_result) {
		if (n > 0) {
			cub::DeviceReduce::Max(thrust::raw_pointer_cast(d_temp_max.data()), temp_bytes_max, data(), d_result, n);
			CheckCudaError("DeviceReducer: cub::DeviceReduce::Max");
		}
	}

	void printData() const {
		if (n > 0) {
			std::vector<T> h_data(n);

			cudaMemcpy(&h_data[0], thrust::raw_pointer_cast(d_data.data()), n * sizeof(T), cudaMemcpyDeviceToHost);
			CheckCudaError("DeviceReducer: cudaMemcpy for d_data");

			fmt::print("Device data: {}\n", h_data);
		}
	}
};


template<class Tile>
class HAHostTileHolder {
public:
	using Coord = typename Tile::CoordType;
	using T = typename Tile::T;

	T mH0;
	int mNumLayers;
	int mMaxLevel;

	std::vector<Tile> mHostTiles;
	std::vector<std::vector<HATileInfo<Tile>>> mHostLevels;

	HAHostTileHolder() {}
	HAHostTileHolder(const T h0, const int num_layers, const int max_level) :
		mH0(h0), mNumLayers(num_layers), mMaxLevel(max_level)
	{
		mHostLevels.resize(num_layers);
	}

	HACoordAccessor<Tile> coordAccessor(void) const {
		return HACoordAccessor<Tile>(mH0);
	}

	int numberOfLeafTiles(void)const {
		int cnt = 0;
		for (int i = 0; i <= mMaxLevel; i++) {
			for (auto& info : mHostLevels[i]) {
				if (info.isLeaf()) cnt++;
			}
		}
		return cnt;
	}

	void iterateLeafTiles(std::function<void(HATileInfo<Tile>&)> f) {
		for (int i = 0; i <= mMaxLevel; i++) {
			for (auto& info : mHostLevels[i]) {
				if (info.isLeaf()) f(info);
			}
		}
	}

	//f(info, l_ijk)
	template<class FuncBC>
	void iterateLeafCells(FuncBC f) {
		for (int level = 0; level <= mMaxLevel; level++) {
			for (auto& info : mHostLevels[level]) {
				if (info.isLeaf()) {

					for (int i = 0; i < Tile::DIM; i++) {
						for (int j = 0; j < Tile::DIM; j++) {
							for (int k = 0; k < Tile::DIM; k++) {
								f(info, Coord(i, j, k));
							}
						}
					}
				}
			}
		}
	}


	template<class FuncBC>
	void iterateLevelCells(const int level, FuncBC f) {
		for (auto& info : mHostLevels[level]) {
			for (int i = 0; i < Tile::DIM; i++) {
				for (int j = 0; j < Tile::DIM; j++) {
					for (int k = 0; k < Tile::DIM; k++) {
						f(info, Coord(i, j, k));
					}
				}
			}
		}
	}
};

//A=accessor, B=block(tile), C=coord
//FuncABC means f(acc, tile_info, ijk)

template<class Tile, class FuncABC>
__global__ void LaunchVoxelsOnAllTilesHelperKernel(HATileAccessor<Tile> acc, FuncABC f, HATileInfo<Tile>* tiles, uint8_t launch_types, int num_groups) {
	using Coord = typename Tile::Coord;
	HATileInfo<Tile> info = tiles[blockIdx.x];
	int ti = threadIdx.x;
	if (info.mType & launch_types) {
		for (int i = 0; i < num_groups; i++) {
			int vi = i * blockDim.x + ti;
			Coord l_ijk = acc.localOffsetToCoord(vi);
			f(acc, info, l_ijk);
		}

		//Coord l_ijk = Coord(threadIdx.x + i_offset, threadIdx.y, threadIdx.z);
		//f(acc, info, l_ijk);
	}
}

//A=accessor, B=block(tile), C=coord
//FuncABC means f(acc, tile_info, ijk)
template<class Tile, class FuncABC>
__global__ void LaunchVoxelsHelperKernel(HATileAccessor<Tile> acc, FuncABC f, HATileInfo<Tile>* tiles, const int subtree_level, uint8_t launch_types, int i_offset) {
	using Coord = typename Tile::Coord;
	HATileInfo<Tile> tile_info = tiles[blockIdx.x];
	Coord l_ijk = Coord(threadIdx.x + i_offset, threadIdx.y, threadIdx.z);
	//if (l_ijk == Coord(4, 5, 4)) {
	//	printf("LaunchVoxelsHelperKernel l_ijk %d %d %d\n", l_ijk[0], l_ijk[1], l_ijk[2]);
	//}
	if (tile_info.subtreeType(subtree_level) & launch_types) f(acc, tile_info, l_ijk);
}

template<class Tile, class FuncABC>
__global__ void LaunchNodesHelperKernel(HATileAccessor<Tile> acc, FuncABC f, HATileInfo<Tile>* tiles, const int subtree_level, uint8_t launch_types) {
	using Coord = typename Tile::Coord;
	//auto idx = threadIdx.x;
	for (auto idx : { threadIdx.x * 2, threadIdx.x * 2 + 1 }) {
		if (idx < (Tile::DIM + 1) * (Tile::DIM + 1) * (Tile::DIM + 1)) {
			Coord r_ijk = acc.localNodeOffsetToCoord(idx);
			HATileInfo<Tile> tile_info = tiles[blockIdx.x];
			if (tile_info.subtreeType(subtree_level) & launch_types) f(acc, tile_info, r_ijk);
		}
	}
}

template<class Tile, class FuncAIB>
__global__ void LaunchTilesHelperKernel(HATileAccessor<Tile> acc, FuncAIB f, HATileInfo<Tile>* tiles, int num_tiles, const int subtree_level, uint8_t launch_types) {
	auto idx = blockIdx.x * blockDim.x + threadIdx.x;
	if (idx < num_tiles) {
		HATileInfo<Tile> tile_info = tiles[idx];
		if (tile_info.subtreeType(subtree_level) & launch_types) f(acc, idx, tile_info);
	}
}

template<class Tile>
class HADeviceGrid {
	static constexpr DataHolder AllocSide = DEVICE;
public:
	using Coord = typename Tile::Coord;
	using T = typename Tile::T;

	cudaStream_t mStream;
	T mH0;
	uint32_t mNumLayers = 0;
	int mMaxLevel;

	bool mCompressedFlag = true;

	//all tiles are allocated on the device
	//but tile info may be sotred on host or device
	//technically, the metadata can reside on HOST/DEVICE
	//and data (tiles) can reside on HOST/DEVICE
	//the combination of DEVICE-HOST is meaningless
	//here we have HOST-DEVICE and DEVICE-DEVICE combinations
	//note that we DO NOT have HOST-HOST combination
	//therefore, all modifications to the grid are done with allocating and freeing DEVICE memory


	thrust::host_vector<uint32_t> hNumTiles;
	thrust::host_vector<uint32_t> hLog2Hashes;
	std::vector<thrust::host_vector<HATileInfo<Tile>>> hHashTables;
	std::vector<thrust::host_vector<HATileInfo<Tile>>> hTileArrays;
	//pointers to host data, helping building accessors
	//these pointers are calculated when initializing the grid
	std::vector<HATileInfo<Tile>* > hHashTablePtrs;

	bool mDeviceSyncFlag;//if device layers are synchronized with host layers

	//aero_solver (S7 P4, A4, src/cirrus/IMPORT.md): the grid's generation, a new value (NextGridGeneration) at every syncHostAndDevice,
	//which may move a device array (the hash tables, the tile arrays, the all-tiles list, the reducer) or change a level's tile count that
	//a captured launch holds: a graph captured on the grid replays only at its generation (GMGSolver's CG graph). mNeighborGeneration is
	//the generation CalculateNeighborTiles last ran at (the tiles' neighbour pointers depend on the topology alone, unchanged between syncs)
	uint64_t mGeneration = 0;
	uint64_t mNeighborGeneration = ~0ull;


	//device data structure
	thrust::device_vector<uint32_t> dNumTiles;
	thrust::device_vector<uint32_t> dLog2Hashes;
	std::vector<thrust::device_vector<HATileInfo<Tile>>> dHashTables;
	std::vector<thrust::device_vector<HATileInfo<Tile>>> dTileArrays;
	//pointers to device data, helping building accessors
	//these pointers are calculated when synchronizing the device
	thrust::device_vector<HATileInfo<Tile>*> dHashTablePtrs;


	//auxillary
	//thrust::device_vector<HATileInfo<Tile>> dLeafTiles;
	//thrust::device_vector<HATileInfo<Tile>> dGhostTiles;
	thrust::host_vector<HATileInfo<Tile>> hAllTiles;
	thrust::device_vector<HATileInfo<Tile>> dAllTiles;
	DeviceReducer<double> dAllTilesReducer;// for dot etc

	//aero_solver (S7 A3, P1, src/cirrus/IMPORT.md): the per-level flags of RefineLeafsOneStep and CoarsenStep (PoissonGrid.h), kept by the
	//grid where those two built a host and a device vector per level and pass: dFlagScratch sized once at the sum of the levels' hash
	//sizes (S7 A8: a pass writes every level's flags into it at once, and no level holds more tiles than its hash), hFlagScratch its
	//host copy
	thrust::device_vector<int> dFlagScratch;
	thrust::host_vector<int> hFlagScratch;
	//the first n flags zeroed on the air's stream (the zeros the host vector's upload wrote), as a device pointer
	int* flagScratch(size_t n) {
		if (dFlagScratch.size() < totalHashEntries()) dFlagScratch.resize(totalHashEntries());
		int* p = thrust::raw_pointer_cast(dFlagScratch.data());
		if (n > 0) cudaMemsetAsync(p, 0, n * sizeof(int), cudaStreamPerThread);
		return p;
	}
	//the first n flags on the host (hFlagScratch, n entries), after the air's stream: the device vector's download it replaces
	thrust::host_vector<int>& flagsToHost(size_t n) {
		hFlagScratch.resize(n);
		if (n > 0) {
			cudaMemcpyAsync(thrust::raw_pointer_cast(hFlagScratch.data()), thrust::raw_pointer_cast(dFlagScratch.data()), n * sizeof(int), cudaMemcpyDeviceToHost, cudaStreamPerThread);
			cudaStreamSynchronize(cudaStreamPerThread);
		}
		return hFlagScratch;
	}
	//the sum and the largest of the levels' hash sizes
	size_t totalHashEntries(void) const {
		size_t total = 0;
		for (uint32_t i = 0; i < mNumLayers; i++) total += size_t(1) << hLog2Hashes[i];
		return total;
	}
	size_t maxHashEntries(void) const {
		size_t largest = 0;
		for (uint32_t i = 0; i < mNumLayers; i++) largest = std::max(largest, size_t(1) << hLog2Hashes[i]);
		return largest;
	}

	//aero_solver (S7 A6, A7, P4, src/cirrus/IMPORT.md): the tiles from the solver's pool (FluidEuler's, shared by the ring's grids;
	//nullptr: a cudaMalloc and a cudaFree per tile, as upstream); the dirty record, every host write of a hash-table slot since the last
	//syncHostAndDevice (the slots per level and the levels touched), which the dirty upload sends instead of every table; the full
	//upload's triggers (the grid's first synchronisation, a growth of the pool since the grid's last one: P4); the crosscheck that
	//compares the device's tables with the host's after every synchronisation (kCheckAdaptUpload, P-R11); the upload's staging, a pinned
	//and a device buffer of the same size (grown, a noted high-water growth), and the event of the staged copy's end
	air::TilePool<Tile>* mPool = nullptr;
	std::vector<std::vector<uint32_t>> mDirty;
	std::vector<char> mLevelDirty;
	bool mFullUploadPending = true;
	int mPoolGrowthsSeen = 0;
	air::Crosscheck* mCrosscheck = nullptr;
	char* mStaging = nullptr;
	char* dStaging = nullptr;
	size_t mStagingBytes = 0;
	cudaEvent_t mStagingDone = nullptr;
	long long mFullUploads = 0, mDirtyUploads = 0;//the synchronisations of each kind (diagnostics)
	//aero_solver (S7 Task 9, folded from Task 8's review, M-1, M-2): the dirty uploads that grew the all-tiles list (each synchronises
	//once more: thrust value-initialises the new entries of HATileInfo, a type with a user-provided constructor, which no_init cannot
	//skip), and whether the last synchronisation was a dirty upload (diagnostics; air_test_hooks' RingUploadCounts, DirtyUploadEqualsFull)
	long long mAllTilesGrowths = 0;
	bool mLastUploadDirty = false;
	//the occupied-slot gather (compressHost, gatherLevel): per level the slots of its tile array's entries (ascending, the order of the
	//array), valid once the level was gathered by a full scan; a scratch for the merge
	std::vector<std::vector<uint32_t>> mTileSlots;
	std::vector<char> mSlotsValid;
	std::vector<uint32_t> mSlotsScratch;

	//a host write of slot of level's hash table, recorded for the dirty upload
	void markDirty(int level, uint32_t slot) {
		ensureDirtyRecord();
		mDirty[level].push_back(slot);
		mLevelDirty[level] = 1;
	}
	void ensureDirtyRecord(void) {
		if (mDirty.size() < mNumLayers) mDirty.resize(mNumLayers);
		if (mLevelDirty.size() < mNumLayers) mLevelDirty.resize(mNumLayers, 0);
		if (mTileSlots.size() < mNumLayers) mTileSlots.resize(mNumLayers);
		if (mSlotsValid.size() < mNumLayers) mSlotsValid.resize(mNumLayers, 0);
	}
	//aero_solver (S7 A6, src/cirrus/IMPORT.md): level l's tile array from its hash table, the occupied slots in slot order, as upstream's
	//copy_if over the whole table gave it; returns their count. The first time a full scan (recording the slots); after it a merge of the
	//slots the array held, none of them written since (every host write is in the dirty record), with the dirty slots that are occupied
	//now: O(tiles + dirty slots) instead of O(hash entries). The dirty record of the level is left sorted and unique
	uint32_t gatherLevel(uint32_t l) {
		std::vector<uint32_t>& d = mDirty[l];
		std::sort(d.begin(), d.end());
		d.erase(std::unique(d.begin(), d.end()), d.end());
		const HATileInfo<Tile>* table = thrust::raw_pointer_cast(hHashTables[l].data());
		HATileInfo<Tile>* out = thrust::raw_pointer_cast(hTileArrays[l].data());
		std::vector<uint32_t>& slots = mTileSlots[l];
		uint32_t n = 0;
		if (!mSlotsValid[l]) {
			slots.clear();
			const uint32_t entries = uint32_t(hHashTables[l].size());
			for (uint32_t s = 0; s < entries; s++) {
				if (table[s].mTilePtr != nullptr) out[n++] = table[s], slots.push_back(s);
			}
			mSlotsValid[l] = 1;
			return n;
		}
		mSlotsScratch.clear();
		size_t a = 0, b = 0;
		while (a < slots.size() || b < d.size()) {
			uint32_t s;
			if (b == d.size() || (a < slots.size() && slots[a] < d[b])) s = slots[a++];//occupied, and not written since
			else {//written since: kept when occupied now
				s = d[b++];
				if (a < slots.size() && slots[a] == s) a++;
				if (table[s].mTilePtr == nullptr) continue;
			}
			out[n++] = table[s];
			mSlotsScratch.push_back(s);
		}
		slots.swap(mSlotsScratch);
		return n;
	}
	//a new tile: the pool's (or cudaMalloc's, without a pool); a deleted tile back to the pool (or cudaFree)
	Tile* newTile(void) {
		if (mPool) return mPool->acquire();
		Tile* ptr = nullptr;
		if (AllocSide == DEVICE) cudaMalloc((void**)&ptr, sizeof(Tile));
		else ptr = (Tile*)std::malloc(sizeof(Tile));
		return ptr;
	}
	void freeTile(Tile* ptr) {
		if (mPool) mPool->release(ptr);
		else if (AllocSide == DEVICE) cudaFree(ptr);
		else std::free(ptr);
	}

	HADeviceGrid() :
		mH0(0),
		mNumLayers(0),
		mMaxLevel(-1),
		mCompressedFlag(true)
	{
		cudaStreamCreate(&mStream);
		cudaEventCreateWithFlags(&mStagingDone, cudaEventDisableTiming);//aero_solver (S7 A6)
	}
	HADeviceGrid(const T h0, const thrust::host_vector<uint32_t>& levels_log2_hash) :
		mH0(h0),
		mMaxLevel(-1),
		mCompressedFlag(true),//it's empty
		mDeviceSyncFlag(true)//empty
	{
		cudaStreamCreate(&mStream);
		cudaEventCreateWithFlags(&mStagingDone, cudaEventDisableTiming);//aero_solver (S7 A6)

		mNumLayers = levels_log2_hash.size();

		hNumTiles.resize(mNumLayers);
		hLog2Hashes.resize(mNumLayers);
		hHashTables.resize(mNumLayers);
		hTileArrays.resize(mNumLayers);
		hHashTablePtrs.resize(mNumLayers);
		//hTileArrayPtrs.resize(mNumLayers);

		//hLog2Hashes = std::vector<uint32_t>(levels_log2_hash);
		hLog2Hashes = levels_log2_hash;

		for (int i = 0; i < mNumLayers; i++) {
			hNumTiles[i] = 0;
			hHashTables[i].resize(1u << hLog2Hashes[i]);
			hTileArrays[i].resize(1u << hLog2Hashes[i]);

			hHashTablePtrs[i] = thrust::raw_pointer_cast(hHashTables[i].data());
			//hTileArrayPtrs[i] = thrust::raw_pointer_cast(hTileArrays[i].data());
		}
	}
	HADeviceGrid(const T h0, const std::initializer_list<uint32_t>& levels_log2_hash) :
		HADeviceGrid(h0, thrust::host_vector<uint32_t>(levels_log2_hash))
	{
	}

	HADeviceGrid(const HADeviceGrid<Tile>&) = delete;
	HADeviceGrid& operator=(const HADeviceGrid<Tile>&) = delete;

	~HADeviceGrid() {
		Assert(mCompressedFlag, "Grid must be compressed before destruction");
		for (int i = 0; i < mNumLayers; i++) {
			for (int j = 0; j < hNumTiles[i]; j++) {
				auto info = hTileArrays[i][j];
				if (!info.empty()) {
					freeTile(info.mTilePtr);//aero_solver (S7 A7): back to the pool (cudaFree without one)
				}
			}
		}
		//aero_solver (S7 A6): the upload's staging and its event
		if (mStagingDone) {
			if (cudaEventQuery(mStagingDone) == cudaErrorNotReady) cudaEventSynchronize(mStagingDone);
			cudaEventDestroy(mStagingDone);
		}
		if (mStaging) cudaFreeHost(mStaging);
		if (dStaging) cudaFree(dStaging);
		cudaStreamDestroy(mStream);
	}

	void setTilesFromHolder(const HAHostTileHolder<Tile>& holder) {
		Assert(mCompressedFlag, "setTilesFromHolder requires compressed grid");
		Assert(holder.mNumLayers == mNumLayers, "setTilesFromHolder: num layers mismatch");
		mH0 = holder.mH0;
		mNumLayers = holder.mNumLayers;
		mMaxLevel = holder.mMaxLevel;
		mCompressedFlag = false;
		for (int i = 0; i < mNumLayers; i++) {
			hNumTiles[i] = holder.mHostLevels[i].size();
			for (int j = 0; j < hNumTiles[i]; j++) {
				auto& info = holder.mHostLevels[i][j];
				auto& tile = info.tile();
				auto type = info.mType;
				auto coord = info.mTileCoord;
				setTileHost(i, coord, tile, type);
			}
		}
	}

	std::shared_ptr<HADeviceGrid<Tile>> deepCopy(void){
		Assert(mCompressedFlag, "deepCopy requires compressed grid");
		auto ptr = std::make_shared<HADeviceGrid<Tile>>(mH0, hLog2Hashes);
		auto& grid1 = *ptr;
		//aero_solver (S7 A7, src/cirrus/IMPORT.md): the copy's tiles from the same pool, its synchronisations checked by the same crosscheck
		grid1.mPool = mPool;
		grid1.mCrosscheck = mCrosscheck;
		for (int i = 0; i <= mMaxLevel; i++) {
			for (int j = 0; j < hNumTiles[i]; j++) {
				auto info = hTileArrays[i][j];
				//aero_solver (S7 A7, src/cirrus/IMPORT.md): the tile's bytes copied on the device, on the air's stream (was
				//grid1.setTileHost(i, info.mTileCoord, info.getTile(DEVICE), info.mType): a D2H and an H2D of the same bytes)
				Tile* dst = grid1.setTileHostNoData(i, info.mTileCoord, info.mType);
				cudaMemcpyAsync(dst, info.mTilePtr, sizeof(Tile), cudaMemcpyDeviceToDevice, cudaStreamPerThread);
				//grid1.setTileHost(i, info.mTileCoord, Tile(), info.mType);
				//Info("copyStructure: level={} coord={} type={}", i, info.mTileCoord, info.mType);
			}
		}
		grid1.compressHost();
		grid1.syncHostAndDevice();
		SpawnGhostTiles(grid1);
		return ptr;


		//double h = 1.0 / 8;
		//auto grid_ptr = std::make_shared<HADeviceGrid<Tile> >(h, std::initializer_list<uint32_t>({ 16, 16, 16, 16, 16, 16, 18, 16, 16, 16 }));
		//auto& grid = *grid_ptr;

		//	grid.setTileHost(0, nanovdb::Coord(0, 0, 0), Tile(), LEAF);
		//	grid.setTileHost(0, nanovdb::Coord(1, 0, 0), Tile(), LEAF);
		//grid.compressHost();
		//grid.syncHostAndDevice();
		//SpawnGhostTiles(grid);
		//return grid_ptr;
	}

	int numTotalTiles(void) const {
		Assert(mCompressedFlag, "numTotalTiles requires compressed grid");
		int num = 0;
		for (int i = 0; i < mNumLayers; i++) {
			num += hNumTiles[i];
		}
		return num;
	}
	int numTotalLeafTiles(void) const {
		Assert(mCompressedFlag, "numTotalLeafs requires compressed grid");
		int num = 0;
		for (int i = 0; i < mNumLayers; i++) {
			for (int j = 0; j < hNumTiles[i]; j++) {
				if (hTileArrays[i][j].isLeaf()) num++;
			}
		}
		return num;
	}

	//b_ijk for block coord, which is the beginning voxel coord / 8
	//this operation only changes the host data structure
	//need to sync
	void setTileHost(const int level, const Coord& b_ijk, const Tile& data, uint8_t type) {
		//aero_solver (S7 A6, A7, src/cirrus/IMPORT.md): setTileHostNoData's slot, tile and dirty mark, then the H2D of data as before
		Tile* ptr = setTileHostNoData(level, b_ijk, type);

		//modify the existing tile
		if (AllocSide == DEVICE) cudaMemcpy(ptr, &data, sizeof(Tile), cudaMemcpyHostToDevice);
		else std::memcpy(ptr, &data, sizeof(Tile));
	}

	//aero_solver (S7 A6, A7, src/cirrus/IMPORT.md): setTileHost without the H2D: the slot's entry (a new tile from the pool when the slot
	//is empty, the existing one otherwise) with the type, the slot marked dirty; returns the tile, whose bytes the caller writes on the
	//device (MakeTiles, PoissonGrid.cu, or deepCopy's copy)
	Tile* setTileHostNoData(const int level, const Coord& b_ijk, uint8_t type) {
		auto h_acc = hostAccessor();
		const uint32_t slot = h_acc.tileIdx(level, b_ijk);
		auto& info = hHashTables[level][slot];

		mCompressedFlag = false;
		mDeviceSyncFlag = false;

		Tile* ptr = info.empty() ? newTile() : info.mTilePtr;//create a new tile, or modify the existing one
		info = HATileInfo<Tile>(type, level, ptr, b_ijk);
		markDirty(level, slot);
		return ptr;
	}

	void removeTileHost(const int level, const Coord& b_ijk) {
		auto h_acc = hostAccessor();
		auto i = h_acc.tileIdx(level, b_ijk);
		if (hHashTables[level][i].empty()) return;
		auto j = i;
		uint32_t HASH_MASK = (1u << hLog2Hashes[level]) - 1u;
		while (true) {
			j = (j + 1) & HASH_MASK;
			if (hHashTables[level][j].empty()) break;
			auto k = h_acc.hash(hHashTables[level][j].mTileCoord, hLog2Hashes[level]);
			if ((j > i && (k <= i || k > j)) || (j < i && (k <= i && k > j))) {
				//mHostHashTable[i] = mHostHashTable[j];
				std::swap(hHashTables[level][i], hHashTables[level][j]);//we need to deconstruct j later
				markDirty(level, i), markDirty(level, j);//aero_solver (S7 A6): both slots of the backward shift's swap
				i = j;
			}
		}
		freeTile(hHashTables[level][i].mTilePtr);//aero_solver (S7 A7): back to the pool (cudaFree without one)
		hHashTables[level][i] = HATileInfo<Tile>();//set to empty
		markDirty(level, i);//aero_solver (S7 A6): the emptied slot
		//mHostHashTable[i].mTilePtr = nullptr;
		mCompressedFlag = false;
		mDeviceSyncFlag = false;
	}

	std::shared_ptr<HAHostTileHolder<Tile>> getHostTileHolder(const uint8_t tile_types, int max_level = -1) {
		if (max_level == -1) max_level = mMaxLevel;
		auto holder = std::make_shared<HAHostTileHolder<Tile>>(mH0, mNumLayers, mMaxLevel);
		holder->mHostTiles.clear();
		int num_leafs = 0;
		for (int i = 0; i <= max_level; i++) {
			holder->mHostLevels[i].clear();
			int level_leafs = 0;
			for (int j = 0; j < hNumTiles[i]; j++) {
				HATileInfo<Tile> info = hTileArrays[i][j];
				if (info.mType & tile_types) {
					level_leafs++;
					num_leafs++;
				}
			}
			holder->mHostLevels[i].reserve(level_leafs);
		}
		holder->mHostTiles.reserve(num_leafs);
		for (int i = 0; i <= max_level; i++) {
			for (int j = 0; j < hNumTiles[i]; j++) {
				HATileInfo<Tile> info = hTileArrays[i][j];
				if (info.mType & tile_types) {
					holder->mHostTiles.push_back(info.getTile(DEVICE));
					info.mTilePtr = &(holder->mHostTiles.back());
					holder->mHostLevels[i].push_back(info);
				}
			}
		}
		return holder;
	}

	std::shared_ptr<HAHostTileHolder<Tile>> getHostTileHolderForLeafs(void) {
		return getHostTileHolder(LEAF);
	}

	int maxProbeLength(void) {
		auto h_acc = hostAccessor();
		int max_len = 0;
		for (int i = 0; i < mNumLayers; i++) {
			for (int j = 0; j < hNumTiles[i]; j++) {
				auto info = hTileArrays[i][j];
				auto hash_idx = h_acc.hash(info.mTileCoord, hLog2Hashes[i]);
				auto tile_idx = h_acc.tileIdx(i, info.mTileCoord);
				int len = tile_idx - hash_idx;
				max_len = std::max(max_len, len);
			}
		}
		return max_len;
	}

	int hashTableDeviceBytes(void) {
		int total_bytes = 0;
		for (int i = 0; i < mNumLayers; i++) {
			total_bytes += dHashTables[i].size() * sizeof(HATileInfo<Tile>);
		}
		return total_bytes;
	}

	void compressHost(bool verbose = true) {
		ensureDirtyRecord();//aero_solver (S7 A6)
		std::vector<int> load_rate;
		mMaxLevel = -1;
		for (int i = 0; i < mNumLayers; i++) {
			//aero_solver (S7 A6, src/cirrus/IMPORT.md): only a level whose hash table a host write touched since the last synchronisation is
			//gathered again, its occupied slots in slot order (gatherLevel: the copy_if below's result, from the slots that changed); another
			//level's tile array and count are what the last gather gave them
			if (mLevelDirty[i]) hNumTiles[i] = gatherLevel(i);
			//hNumTiles[i] = thrust::copy_if(
			//	hHashTables[i].begin(), hHashTables[i].end(),
			//	hTileArrays[i].begin(),
			//	[&](const HATileInfo<Tile>& info) ->bool {return info.mTilePtr != nullptr; }//pred
			//) - hTileArrays[i].begin();
			uint32_t HASH_SIZE = (1u << hLog2Hashes[i]);
			load_rate.push_back((hNumTiles[i] + 0.0) / HASH_SIZE * 100);
			if (hNumTiles[i] != 0) mMaxLevel = i;
		}
		mCompressedFlag = true;
		if (verbose) {
			Info("Grid compressed {} layers, with each {} tiles and load rate {}/%", mNumLayers, hNumTiles, load_rate);
			Info("Max probe length: {}", maxProbeLength());
		}
	}
	//aero_solver (S7 A6, A7, P4, src/cirrus/IMPORT.md): the device's tables brought to the host's. The full upload (syncHostAndDeviceFull,
	//the statements as they were) at the grid's first synchronisation and after a growth of the pool since its last one (P4: the grid
	//whose pass grew it, and each other grid of the ring at its next synchronisation); the dirty upload (uploadDirty) otherwise. Every
	//synchronisation takes a new generation (Task 7) and clears the dirty record; with kCheckAdaptUpload the device's tables are then
	//compared with the host's, byte for byte (checkDeviceTables)
	void syncHostAndDevice(void) {
		Assert(mCompressedFlag, "syncHostAndDevice requires compressed grid");
		mGeneration = NextGridGeneration();//aero_solver (S7 P4, src/cirrus/IMPORT.md): every upload may move a device array or change a count
		ensureDirtyRecord();
		const bool grew = mPool && mPool->growths() != mPoolGrowthsSeen;
		if (mFullUploadPending || grew || dHashTables.size() != mNumLayers) {
			syncHostAndDeviceFull();
			mFullUploadPending = false;
			if (mPool) mPoolGrowthsSeen = mPool->growths();
			++mFullUploads;
			mLastUploadDirty = false;//aero_solver (S7 Task 9, Task 8's review M-2)
		}
		else {
			uploadDirty();
			++mDirtyUploads;
			mLastUploadDirty = true;
		}
		for (uint32_t l = 0; l < mNumLayers; l++) mDirty[l].clear(), mLevelDirty[l] = 0;
		if (mCrosscheck && (mCrosscheck->flags & air::kCheckAdaptUpload)) checkDeviceTables(*mCrosscheck);
		mDeviceSyncFlag = true;
	}

	//aero_solver (S7 A6, src/cirrus/IMPORT.md): upstream's syncHostAndDevice, every table uploaded (the statements as they were)
	void syncHostAndDeviceFull(void) {
		dNumTiles = hNumTiles;
		dLog2Hashes = hLog2Hashes;
		dHashTables.resize(mNumLayers);
		dTileArrays.resize(mNumLayers);
		for (int i = 0; i < mNumLayers; i++) {
			dHashTables[i] = hHashTables[i];
			dTileArrays[i] = hTileArrays[i];
		}

		thrust::host_vector<HATileInfo<Tile>*> host_layer_hash_table_ptrs;
		//thrust::host_vector<HATileInfo<Tile>*> host_layer_tile_array_ptrs;
		for (int i = 0; i < mNumLayers; i++) {
			host_layer_hash_table_ptrs.push_back(thrust::raw_pointer_cast(dHashTables[i].data()));
			//host_layer_tile_array_ptrs.push_back(thrust::raw_pointer_cast(dTileArrays[i].data()));
		}
		dHashTablePtrs = host_layer_hash_table_ptrs;
		//dTileArrayPtrs = host_layer_tile_array_ptrs;


		//create leaf and ghost tiles list for launching

		//thrust::host_vector<HATileInfo<Tile>> hostLeafTiles;
		//thrust::host_vector<HATileInfo<Tile>> hostGhostTiles;
		//thrust::host_vector<HATileInfo<Tile>> hAllTiles;

		hAllTiles.clear();
		for (int layer = 0; layer < mNumLayers; layer++) {
			for (int j = 0; j < hNumTiles[layer]; j++) {
				const HATileInfo<Tile>& info = hTileArrays[layer][j];
				//push leaf tiles
				//if (info.isLeaf()) {
				//	hostLeafTiles.push_back(info);
				//}
				////push ghost tiles
				//else if (info.isGhost()) {
				//	hostGhostTiles.push_back(info);
				//}
				hAllTiles.push_back(info);
			}
		}

		//dLeafTiles = hostLeafTiles;
		//dGhostTiles = hostGhostTiles;
		//aero_solver (S7 A3, P1, src/cirrus/IMPORT.md): the all-tiles list and the reducer reserved at the hash capacity (the sum of the
		//levels' hash sizes, which no tile count exceeds) at the first sync, so that a grown grid moves neither in a later step
		const size_t total_hash_entries = totalHashEntries();
		dAllTiles.reserve(total_hash_entries);
		dAllTilesReducer.reserve(total_hash_entries);
		dAllTiles = hAllTiles;

		dAllTilesReducer.resize(dAllTiles.size());
	}

	//aero_solver (S7 A6, src/cirrus/IMPORT.md): the dirty upload. For each level a host write touched (mLevelDirty), its dirty slots
	//(deduplicated, in increasing order) with their entries, and its tile array [0, hNumTiles), then every level's count, are staged in
	//the pinned buffer, copied by one cudaMemcpyAsync into the device buffer, and from there scattered into the level's hash table
	//(ScatterSlotsKernel) and copied into its tile array and dNumTiles (device to device); the all-tiles list is the levels' tile arrays
	//in level order, rebuilt on the host (their bytes) and on the device (a device-to-device copy per level), its capacity reserved at the
	//full upload (no reallocation); the reducer resized to it (its storage reserved likewise). Everything on the air's stream: no
	//synchronisation, but thrust's construction of the new entries when the all-tiles list grows. The other levels' tables and tile
	//arrays, which no host write touched, are the device's already
	void uploadDirty(void) {
		using Info = HATileInfo<Tile>;
		auto aligned = [](size_t b) { return (b + 255) / 256 * 256; };//each part 256-byte aligned
		//the first level a host write touched: none, and the device's tables, counts and all-tiles list are the host's already; the
		//all-tiles list's entries of the levels before it (their tile arrays and counts unchanged) are in place on both sides
		uint32_t first_dirty = mNumLayers;
		for (uint32_t l = 0; l < mNumLayers && first_dirty == mNumLayers; l++) if (mLevelDirty[l]) first_dirty = l;
		if (first_dirty == mNumLayers) return;
		size_t total = 0;
		for (uint32_t l = 0; l < mNumLayers; l++) total += hNumTiles[l];
		//the all-tiles list's new size first: when it grows, thrust constructs the new entries and synchronises before anything below is queued
		//aero_solver (S7 Task 10, folded from Task 9's review M-4, src/cirrus/IMPORT.md): the bound of Task 9's M-1, derived from the code
		//(not measured per pass; the counting runs' api_syncs agree with it): a dirty upload synchronises only here, once, when the list
		//grows (the reducer's arrays grow with thrust::no_init, no fill and no synchronisation; the staging's copies are asynchronous). A
		//refine pass (FMParticles.cu RefineWithParticles) makes one readback (PoissonGrid.h RefineLeafsOneStep: flagsToHost, one
		//synchronisation) and two uploads (RefineLeafsOneStep's syncHostAndDevice and SpawnGhostTiles'), a coarsen pass one readback
		//(CoarsenStep's flagsToHost) and one upload (CoarsenStep's), the coarsen loop's SpawnGhostTiles once after it: with dirty uploads a
		//pass's readback and uploads synchronise at most 1 + 2 = 3 times (its interest flags and the lock's hook launch kernels only). A
		//full upload (a grid's first synchronisation, or after a growth of the tile pool) is upstream's statements, a synchronising copy
		//per table, outside this bound
		if (dAllTiles.size() != total) {
			if (total > dAllTiles.size()) ++mAllTilesGrowths;//aero_solver (S7 Task 9, Task 8's review M-1): the growth's synchronisation, counted
			dAllTiles.resize(total);
		}
		struct Part { size_t slots = 0, values = 0, tiles = 0; uint32_t n_slots = 0, n_tiles = 0; };
		std::vector<Part> parts(mNumLayers);
		size_t bytes = 0;
		for (uint32_t l = 0; l < mNumLayers; l++) {
			if (!mLevelDirty[l]) continue;
			std::vector<uint32_t>& d = mDirty[l];
			std::sort(d.begin(), d.end());
			d.erase(std::unique(d.begin(), d.end()), d.end());
			Part& p = parts[l];
			p.n_slots = uint32_t(d.size()), p.n_tiles = hNumTiles[l];
			p.slots = bytes, bytes = aligned(bytes + d.size() * sizeof(uint32_t));
			p.values = bytes, bytes = aligned(bytes + d.size() * sizeof(Info));
			p.tiles = bytes, bytes = aligned(bytes + size_t(p.n_tiles) * sizeof(Info));
		}
		const size_t counts = bytes;
		bytes = aligned(bytes + mNumLayers * sizeof(uint32_t));
		//the pinned buffer's last copy done before the host writes it again (in practice long done: a pass's readback lies between)
		if (cudaEventQuery(mStagingDone) == cudaErrorNotReady) cudaEventSynchronize(mStagingDone);
		reserveStaging(bytes);
		for (uint32_t l = 0; l < mNumLayers; l++) {
			if (!mLevelDirty[l]) continue;
			const Part& p = parts[l];
			const std::vector<uint32_t>& d = mDirty[l];
			std::memcpy(mStaging + p.slots, d.data(), d.size() * sizeof(uint32_t));
			for (size_t k = 0; k < d.size(); k++) std::memcpy(mStaging + p.values + k * sizeof(Info), &hHashTables[l][d[k]], sizeof(Info));
			if (p.n_tiles) std::memcpy(mStaging + p.tiles, thrust::raw_pointer_cast(hTileArrays[l].data()), size_t(p.n_tiles) * sizeof(Info));
		}
		std::memcpy(mStaging + counts, thrust::raw_pointer_cast(hNumTiles.data()), mNumLayers * sizeof(uint32_t));
		cudaMemcpyAsync(dStaging, mStaging, bytes, cudaMemcpyHostToDevice, cudaStreamPerThread);
		cudaEventRecord(mStagingDone, cudaStreamPerThread);
		for (uint32_t l = 0; l < mNumLayers; l++) {
			if (!mLevelDirty[l]) continue;
			const Part& p = parts[l];
			if (p.n_slots) ScatterSlotsKernel<Info> << <int((p.n_slots + 255) / 256), 256, 0, cudaStreamPerThread >> > (
				reinterpret_cast<const uint32_t*>(dStaging + p.slots), reinterpret_cast<const Info*>(dStaging + p.values), int(p.n_slots),
				thrust::raw_pointer_cast(dHashTables[l].data()));
			if (p.n_tiles) cudaMemcpyAsync(thrust::raw_pointer_cast(dTileArrays[l].data()), dStaging + p.tiles, size_t(p.n_tiles) * sizeof(Info),
				cudaMemcpyDeviceToDevice, cudaStreamPerThread);
		}
		cudaMemcpyAsync(thrust::raw_pointer_cast(dNumTiles.data()), dStaging + counts, mNumLayers * sizeof(uint32_t), cudaMemcpyDeviceToDevice,
			cudaStreamPerThread);
		hAllTiles.resize(total);
		size_t offset = 0;
		for (uint32_t l = 0; l < mNumLayers; l++) {
			const size_t n = hNumTiles[l];
			if (l < first_dirty) { offset += n; continue; }//in place
			if (n == 0) continue;
			std::memcpy(thrust::raw_pointer_cast(hAllTiles.data()) + offset, thrust::raw_pointer_cast(hTileArrays[l].data()), n * sizeof(Info));
			cudaMemcpyAsync(thrust::raw_pointer_cast(dAllTiles.data()) + offset, thrust::raw_pointer_cast(dTileArrays[l].data()), n * sizeof(Info),
				cudaMemcpyDeviceToDevice, cudaStreamPerThread);
			offset += n;
		}
		if (dAllTilesReducer.n != total) dAllTilesReducer.resize(total);
		CheckCudaError("HADeviceGrid::uploadDirty");
	}

	//aero_solver (S7 A6, src/cirrus/IMPORT.md): the staging buffers at least bytes, grown to twice that and 256 KB more (a high-water
	//growth, noted: air::NoteGrowth, air_arena.h); a cudaFreeHost and a cudaFree of the old ones first (both wait for the device)
	void reserveStaging(size_t bytes) {
		if (bytes <= mStagingBytes) return;
		const size_t grown = 2 * bytes + (size_t(1) << 18);
		const bool had = mStaging != nullptr;
		if (mStaging) cudaFreeHost(mStaging);
		if (dStaging) cudaFree(dStaging);
		mStaging = nullptr, dStaging = nullptr, mStagingBytes = 0;
		if (cudaMallocHost((void**)&mStaging, grown) != cudaSuccess || cudaMalloc((void**)&dStaging, grown) != cudaSuccess) {
			(void)cudaGetLastError();
			throw air::CudaBadAlloc("HADeviceGrid: the upload's staging of " + std::to_string(grown) + " bytes (cudaMallocHost, cudaMalloc)");
		}
		mStagingBytes = grown;
		//aero_solver (S7 Task 9, folded from Task 8's review, M-5): the site names the grid (each grid of the ring has its staging, and two
		//grids may reach one size), so that a gate's "no site noted twice at one size" is per grid
		air::NoteGrowth(fmt::format("a grid's upload staging, pinned (grid {})", (const void*)this).c_str(), grown, had ? 2 : 1);
		air::NoteGrowth(fmt::format("a grid's upload staging, device (grid {})", (const void*)this).c_str(), grown, had ? 2 : 1);
	}

	//aero_solver (S7 A6, P-R11, src/cirrus/IMPORT.md): test-only (kCheckAdaptUpload), after a synchronisation: every level's whole hash
	//table, each level's tile array [0, hNumTiles), the level counts and the all-tiles list downloaded and compared with the host's,
	//byte for byte (the padding included: the device's bytes are the host's bytes copied); each array compared is a check, each that
	//differs a mismatch, the first described. S7 Task 9 (Task 8's review, I-1): each level's device tile array also against a full scan
	//of the host's hash table (the compress checked on its own)
	void checkDeviceTables(air::Crosscheck& c) {
		using Info = HATileInfo<Tile>;
		std::vector<char> buffer;
		auto describe = [](const Info& e) {
			return fmt::format("(type {}, level {}, coord [{},{},{}], tile {})", int(e.mType), e.mLevel, e.mTileCoord[0], e.mTileCoord[1], e.mTileCoord[2],
				(const void*)e.mTilePtr);
		};
		//n entries of elem bytes at device and host; what names the array
		auto compare = [&](const std::string& what, const void* device, size_t device_n, const void* host, size_t host_n, size_t elem, bool infos) {
			++c.checks;
			std::string why;
			if (device_n != host_n) why = fmt::format("{} entries on the device, {} on the host", device_n, host_n);
			else if (host_n > 0) {
				buffer.resize(host_n * elem);
				const cudaError_t err = cudaMemcpy(buffer.data(), device, host_n * elem, cudaMemcpyDeviceToHost);
				if (err != cudaSuccess) why = std::string("the download: ") + cudaGetErrorString(err);
				else if (std::memcmp(buffer.data(), host, host_n * elem) != 0) {
					size_t k = 0;
					while (std::memcmp(buffer.data() + k * elem, static_cast<const char*>(host) + k * elem, elem) == 0) k++;
					why = fmt::format("entry {} differs", k);
					if (infos) {
						Info d, h;
						std::memcpy(&d, buffer.data() + k * elem, elem), std::memcpy(&h, static_cast<const char*>(host) + k * elem, elem);
						why += fmt::format(": the device's {}, the host's {}", describe(d), describe(h));
					}
				}
			}
			if (why.empty()) return;
			++c.mismatches;
			if (c.first.empty()) c.first = fmt::format("the grid's synchronisation (generation {}, {} full and {} dirty uploads so far): {}: {}",
				mGeneration, mFullUploads, mDirtyUploads, what, why);
		};
		for (uint32_t l = 0; l < mNumLayers; l++) {
			compare(fmt::format("level {}'s hash table", l), thrust::raw_pointer_cast(dHashTables[l].data()), dHashTables[l].size(),
				thrust::raw_pointer_cast(hHashTables[l].data()), hHashTables[l].size(), sizeof(Info), true);
			compare(fmt::format("level {}'s tile array", l), thrust::raw_pointer_cast(dTileArrays[l].data()),
				std::min<size_t>(dTileArrays[l].size(), hNumTiles[l]), thrust::raw_pointer_cast(hTileArrays[l].data()), hNumTiles[l], sizeof(Info), true);
			//aero_solver (S7 Task 9, folded from Task 8's review, I-1): the compress itself, independently of gatherLevel's merge (whose
			//output both sides of the comparison above hold): upstream's full scan of the host's hash table (its occupied slots in slot
			//order, the copy_if compressHost replaced) against the device's tile array of the level, field by field; a check
			{
				++c.checks;
				const Info* table = thrust::raw_pointer_cast(hHashTables[l].data());
				std::vector<Info> scan, dev(std::min<size_t>(dTileArrays[l].size(), hNumTiles[l]));
				for (size_t s = 0; s < hHashTables[l].size(); s++) if (table[s].mTilePtr != nullptr) scan.push_back(table[s]);
				std::string why;
				if (dev.size() != scan.size()) why = fmt::format("{} entries on the device, {} occupied slots in the host's hash table", dev.size(), scan.size());
				else if (!dev.empty() && cudaMemcpy(dev.data(), thrust::raw_pointer_cast(dTileArrays[l].data()), dev.size() * sizeof(Info),
					cudaMemcpyDeviceToHost) != cudaSuccess) why = "the download failed";
				for (size_t k = 0; why.empty() && k < dev.size(); k++)
					if (dev[k].mTilePtr != scan[k].mTilePtr || dev[k].mLevel != scan[k].mLevel || dev[k].mType != scan[k].mType || !(dev[k].mTileCoord == scan[k].mTileCoord))
						why = fmt::format("entry {}: the device's {}, the scan's {}", k, describe(dev[k]), describe(scan[k]));
				if (!why.empty()) {
					++c.mismatches;
					if (c.first.empty()) c.first = fmt::format("the grid's synchronisation (generation {}): level {}'s tile array against a full scan of its hash table: {}",
						mGeneration, l, why);
				}
			}
		}
		compare("the level counts", thrust::raw_pointer_cast(dNumTiles.data()), dNumTiles.size(), thrust::raw_pointer_cast(hNumTiles.data()),
			hNumTiles.size(), sizeof(uint32_t), false);
		compare("the all-tiles list", thrust::raw_pointer_cast(dAllTiles.data()), dAllTiles.size(), thrust::raw_pointer_cast(hAllTiles.data()),
			hAllTiles.size(), sizeof(Info), true);
	}

	//template<class FuncB>
	//void iterateLeafTiles(FuncB f) {
	//	Assert(mCompressedFlag, "iterateLeafTiles requires compressed grid");
	//	for (int level = 0; level <= mMaxLevel; level++) {
	//		for (int i = 0; i < hNumTiles[level]; i++) {
	//			HATileInfo<Tile>& info = hTileArrays[level][i];
	//			if (info.mType & LEAF) {
	//				f(info);
	//			}
	//		}
	//	}
	//}

	template<class FuncABC>
	void launchVoxelFunc(FuncABC f, int level, const uint8_t launch_types, LaunchMode mode = LAUNCH_LEVEL, const LaunchOrder order = COARSE_FIRST, const int num_groups = 1) {
		//launch a voxel function f(Accessor, TileInfo, l_ijk) on specified tiles

		//launch_types is a bit mask containing all tile types we want to launch
		//if mode is LAUNCH_LEVEL, we will authentically launch specified types
		//otherwise, all non-leafs on that level will be considered as leafs when launching

		//if mode is set to LAUNCH_LEVEL, then only the specified level will be launched
		//otherwise, we will launch on levels [0,level], which is a sub-tree with specified finest level
		//and all tiles at this finest level are regarded as leafs
		//if level is set to -1, LAUNCH_SUBTREE is forced, and all levels will be launched

		//if order is set to COARSE_FIRST, then we will launch from coarse to fine
		//otherwise, we will launch from fine to coarse

		//if num_groups=1, all 512 voxels are launched in the same block
		//if num_groups=2, 256 voxels are launched in the same block
		//...4,8

		Assert(num_groups == 1 || num_groups == 2 || num_groups == 4 || num_groups == 8, "launchVoxelFunc invalid num groups: {}", num_groups);

		if (level == -1) {
			if (mode == LAUNCH_LEVEL) {
				Info("launchVoxelFunc level=-1, overwrite mode=LAUNCH_SUBTREE");
			}
			mode = LAUNCH_SUBTREE;
			level = mNumLayers - 1;
		}
		int start, end, step;
		if (mode == LAUNCH_LEVEL) start = level, end = level + 1, step = 1;
		else {
			if (order == COARSE_FIRST) start = 0, end = level + 1, step = 1;
			else start = level, end = -1, step = -1;
		}

		int subtree_level = (mode == LAUNCH_LEVEL) ? -1 : level;
		for (int i = start; i != end; i += step) {
			for (int gi = 0; gi < num_groups; gi++) {
				int offset = gi * Tile::DIM / num_groups;
				if (hNumTiles[i] == 0) continue;
				LaunchVoxelsHelperKernel << <hNumTiles[i], dim3(Tile::DIM / num_groups, Tile::DIM, Tile::DIM) >> > (
					deviceAccessor(),
					f,
					thrust::raw_pointer_cast(dTileArrays[i].data()),
					subtree_level,
					launch_types,
					offset
					);

				CheckCudaError(fmt::format("launchVoxelFunc level={} gi={} num tiles {} num_groups={}", i, gi, hNumTiles[i], num_groups));
			}
		}
	}

	template<class FuncABC>
	void launchVoxelFuncOnTiles(FuncABC f, thrust::device_vector<HATileInfo<Tile>> &tiles, const int num_launched_tiles, const uint8_t launch_types, const int num_groups = 1) {
		//for (int gi = 0; gi < num_groups; gi++) {
			//int offset = gi * Tile::DIM / num_groups;
			if (num_launched_tiles == 0) return;
			LaunchVoxelsOnAllTilesHelperKernel << <num_launched_tiles, Tile::SIZE / num_groups >> > (
				deviceAccessor(),
				f,
				thrust::raw_pointer_cast(tiles.data()),
				launch_types,
				num_groups
				);
		//}
	}

	template<class FuncABC>
	void launchVoxelFuncOnAllTiles(FuncABC f, const uint8_t launch_types, const int num_groups = 1) {
		launchVoxelFuncOnTiles(f, dAllTiles, dAllTiles.size(), launch_types, num_groups);
	}

	template<class FuncABC>
	void launchNodeFunc(FuncABC f, int level, const uint8_t launch_types, LaunchMode mode = LAUNCH_LEVEL, const LaunchOrder order = COARSE_FIRST) {
		//same as launchVoxelFunc but we apply functions on nodes instead of voxels(cells)

		if (level == -1) {
			if (mode == LAUNCH_LEVEL) {
				Info("launchVoxelFunc level=-1, overwrite mode=LAUNCH_SUBTREE");
			}
			mode = LAUNCH_SUBTREE;
			level = mNumLayers - 1;
		}
		int start, end, step;
		if (mode == LAUNCH_LEVEL) start = level, end = level + 1, step = 1;
		else {
			if (order == COARSE_FIRST) start = 0, end = level + 1, step = 1;
			else start = level, end = -1, step = -1;
		}

		int subtree_level = (mode == LAUNCH_LEVEL) ? -1 : level;
		for (int i = start; i != end; i += step) {
			if (hNumTiles[i] == 0) continue;
			LaunchNodesHelperKernel << <hNumTiles[i], Tile::SIZE >> > (
				deviceAccessor(),
				f,
				thrust::raw_pointer_cast(dTileArrays[i].data()),
				subtree_level,
				launch_types
				);
		}
	}

	template<class FuncAIB>
	void launchTileFunc(FuncAIB f, int level, const uint8_t launch_types, LaunchMode mode = LAUNCH_LEVEL, const LaunchOrder order = COARSE_FIRST, int blockSize = 512) {
		//launch a voxel function f(Accessor, TileInfo, l_ijk) on specified tiles

		//launch_types is a bit mask containing all tile types we want to launch

		//if mode is set to LAUNCH_LEVEL, then only the specified level will be launched
		//otherwise, we will launch on levels [0,level], which is a sub-tree with specified finest level
		//and all tiles at this finest level are regarded as leafs
		//if level is set to -1, LAUNCH_SUBTREE is forced, and all levels will be launched

		//if order is set to COARSE_FIRST, then we will launch from coarse to fine
		//otherwise, we will launch from fine to coarse

		if (level == -1) {
			mode = LAUNCH_SUBTREE;
			level = mNumLayers - 1;
		}
		int start, end, step;
		if (mode == LAUNCH_LEVEL) start = level, end = level + 1, step = 1;
		else {
			if (order == COARSE_FIRST) start = 0, end = level + 1, step = 1;
			else start = level, end = -1, step = -1;
		}

		int subtree_level = (mode == LAUNCH_LEVEL) ? -1 : level;
		for (int i = start; i != end; i += step) {
			if (hNumTiles[i] == 0) continue;
			LaunchTilesHelperKernel << <(hNumTiles[i] + blockSize - 1) / blockSize, blockSize >> > (
				deviceAccessor(),
				f,
				thrust::raw_pointer_cast(dTileArrays[i].data()),
				hNumTiles[i],
				subtree_level,
				launch_types
				);
		}
	}

	HATileAccessor<Tile> hostAccessor(void) {
		return HATileAccessor<Tile>(
			mH0,
			mNumLayers,
			mMaxLevel,
			thrust::raw_pointer_cast(hNumTiles.data()),
			thrust::raw_pointer_cast(hLog2Hashes.data()),
			thrust::raw_pointer_cast(hHashTablePtrs.data())//,
			//thrust::raw_pointer_cast(hTileArrayPtrs.data())
		);
	}

	//this can't be a const member function because that requires the pointers to be const
	HATileAccessor<Tile> deviceAccessor(void) {
		return HATileAccessor<Tile>(
			mH0,
			mNumLayers,
			mMaxLevel,
			thrust::raw_pointer_cast(dNumTiles.data()),
			thrust::raw_pointer_cast(dLog2Hashes.data()),
			thrust::raw_pointer_cast(dHashTablePtrs.data())//,
			//thrust::raw_pointer_cast(dTileArrayPtrs.data())
		);
	}
};


