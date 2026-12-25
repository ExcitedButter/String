// The walls of a sheet in the grid (doc/aero-s2-spec.md section 4.1 and P3): three bits of a cell's type byte and a
// sparse per-tile side table of wall slots. A device header of air: the Cirrus kernels that apply the face rule
// (src/air/face_rule.cuh) and air's own .cu files include it; a test_air_* test does not (src/air/README.md).
//
// The bits. Bits 0-3 of PoissonTile::mCellType are Cirrus's CellType (DIRICHLET, INTERIOR, NEUMANN; SURFACE is
// unused); bit 4 + axis says that the cell's lower face along axis (x, y, z) is a wall. A test of a cell's type
// masks them off (kCellTypeBits), and the per-step type assignment keeps them (kWallBits), FluidEuler.h.
//
// The side table. A tile with at least one wall face has a block of 3 x 512 slots, one per lower face of its cells,
// axis-major (slot[axis * 512 + cellOffset], cellOffset = i*64 + j*8 + k); PoissonTile::mWallBlock is the index of
// its block in the device array of blocks (WallBlockArray, owned by air::AirSolver), -1 for a tile without one.
// A slot is read only where the face's wall bit is set.
#pragma once
#include "PoissonGrid.h"   // HADeviceGrid<Tile>, Tile; Common.h's Warn
#include <cstddef>
#include <cstdint>
#include <thrust/device_vector.h>

constexpr uint8_t kWallBits = 0x70;       // bits 4-6: the cell's lower x, y, z faces are walls
constexpr uint8_t kCellTypeBits = 0x0F;   // bits 0-3: Cirrus's CellType

// the wall of one face: the triangle that crosses it, the barycentric weights of the crossing, tau_f = e_axis . n_t,
// the face's conductance factor gamma_f (src/air/face_rule.cuh; 0 for a closed wall or a solid face) and the datum,
// the face velocity the wall prescribes. Its fields are 28 bytes; aligned to 16, a slot is 32 bytes, as the plan
// sizes it, and every slot of a block starts on a 16-byte boundary
struct alignas(16) WallSlot { int triangle; float b[3]; float tau; float gamma; float datum; };   // 32 B
// the lower faces of one tile, axis-major: slot[axis*512 + cellOffset]
struct WallBlock { WallSlot slot[3 * 512]; };
static_assert(sizeof(WallSlot) == 32, "WallSlot: 32 bytes (S2 section 4.1)");
static_assert(sizeof(WallBlock) == 3 * 512 * sizeof(WallSlot), "WallBlock: one slot per lower face of a tile's 512 cells");

// the lower face along axis of the cell whose type byte is ctype_c is a wall
__device__ __forceinline__ bool isWallFace(uint8_t ctype_c, int axis) { return ctype_c & (0x10 << axis); }

// the slot of the lower face along axis of the cell at cellOffset of the tile whose block is block (>= 0)
__device__ __forceinline__ const WallSlot& wallSlot(const WallBlock* blocks, int block, int axis, int cellOffset) {
    return blocks[block].slot[axis * 512 + cellOffset];
}

// the device array of blocks (S2 section 4.1); air::AirSolver owns one. Block i holds the slots of the tiles whose
// mWallBlock is i. It is stored as the blocks' slots, 3 x 512 per block: a thrust::device_vector<WallBlock> cannot
// grow, since its fill kernel takes the 48 KB block as a parameter (CUDA allows 32 KB)
struct WallBlockArray {
    thrust::device_vector<WallSlot> slots;
    // S7 P1 (Task 8): the growth's site in the air's tally (air::NoteGrowth); air::AirSolver names its two arrays apart (S2 section 4.3
    // v0.5: the newest grid's and the previous one's, swapped each step), so that each one's growth is its own site
    const char* site = "the wall blocks' side table";
    // room for at least n blocks, the blocks held kept and the new ones zero: the array grows by half, or to n blocks
    // if that is more, with one Warn line; it never shrinks
    void reserve(size_t n);
    // the blocks it has room for
    size_t capacity() const { return slots.size() / (3 * 512); }
    // the device array of blocks, nullptr while it holds none
    WallBlock* data();
};

// PoissonTile::mWallBlock = -1 on every tile of the grid (leaf, non-leaf and ghost): no tile has a block
void ResetWallBlocks(HADeviceGrid<Tile>& grid);
