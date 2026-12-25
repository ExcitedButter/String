// The side table's storage (wall_block.cuh): the growth of the block array and the reset of the tiles' block indices.
#include "wall_block.cuh"
#include "air_scratch.cuh"   // air::GrowthWatch: the growth noted (S7 P1)

void WallBlockArray::reserve(size_t n) {
    const size_t old_capacity = capacity();
    if (n <= old_capacity) return;
    const size_t grown = old_capacity + old_capacity / 2;
    {
        air::GrowthWatch<thrust::device_vector<WallSlot>> watch(slots, site);   // S7 P1: a noted high-water growth (the array's site, Task 8)
        slots.resize((n > grown ? n : grown) * (3 * 512));   // copies the slots held; the new ones are zero
    }
    Warn("wall blocks: {} needed, capacity {} grown to {} ({:.1f} MB)", n, old_capacity, capacity(),
         double(capacity()) * sizeof(WallBlock) / (1024.0 * 1024.0));
}

WallBlock* WallBlockArray::data() {
    return slots.empty() ? nullptr : reinterpret_cast<WallBlock*>(thrust::raw_pointer_cast(slots.data()));
}

void ResetWallBlocks(HADeviceGrid<Tile>& grid) {
    grid.launchTileFunc(
        [=] __device__(HATileAccessor<Tile> acc, const int _, HATileInfo<Tile>& info) { info.tile().mWallBlock = -1; },
        -1, LEAF | NONLEAF | GHOST, LAUNCH_SUBTREE);
}
