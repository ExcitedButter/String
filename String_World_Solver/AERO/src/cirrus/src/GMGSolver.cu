#include "GMGSolver.h"
#include "PoissonSolver.h"
#include "face_rule.cuh"//aero_solver: S2's face rule (src/air/face_rule.cuh, src/cirrus/IMPORT.md)
#include "air_arena.h"//aero_solver (S7 A3): LeafAbsMaxAsync's temporary storage (src/air/air_arena.h, src/cirrus/IMPORT.md)
#include "components.h"//aero_solver (S7 A4, A5): ComponentIndex's any_flagged and generation, ReserveRecentring (src/air/components.h)
#include <cfloat>//aero_solver (S7 A3): DBL_MAX in ScaleExponentKernel
#include <cmath>//aero_solver: the right-hand side's scaling (solve, src/cirrus/IMPORT.md)
#include <cstring>//aero_solver (S7 A4): the crosscheck's comparison
#include <stdexcept>
#include <string>
#include <cub/device/device_reduce.cuh>//aero_solver (S7 A3): LeafAbsMaxAsync
#include <limits>
#include <thrust/execution_policy.h>
#include <thrust/functional.h>
#include <thrust/iterator/counting_iterator.h>
#include <thrust/iterator/transform_iterator.h>//aero_solver (S7 A3): LeafAbsMaxAsync
#include <thrust/transform_reduce.h>

int laplacian_total_tile_counts = 0;


//__hostdev__ __forceinline__ int3 localIdxToInt3(int _idx)
//{
//    return { _idx / 64  , (_idx / 8) % 8, _idx % 8 };
//}

//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): the face's geometric coefficient only, 1/(delta h) with delta = h (two leaves) or
//1.5 h (a leaf and a ghost) and 0 for any other pair of tiles, which the caller's h^3 turns into A_f/delta_f. Whether the face is open,
//closed or a wall is the face rule's (faceFactor, src/air/face_rule.cuh), whose factor the caller multiplies it by. Upstream also took
//the two cell types (ctype0, ctype1) and returned 0 when either was NEUMANN, which the rule now does
__forceinline__ __device__ T NegativeLaplacianCoeff(T one_over_h, uint8_t ttype0, uint8_t ttype1) {
    ////tile types check
    ////we only calculate LEAF-GHOST and LEAF-LEAF terms
    ////and we set delta_h correspondingly
    //T delta_h = h;
    //if (ttype & LEAF && nttype & LEAF) delta_h = h;
    //else if (ttype & LEAF && nttype & GHOST) delta_h = 1.5 * h;
    //else if (ttype & GHOST && nttype & LEAF) delta_h = 1.5 * h;
    //else continue;

    ////if one of them are NEUMANN we will not count this flux
    //if (ctype & NEUMANN || nctype & NEUMANN) continue;
    //sum += (x0 - x1) / (delta_h * h);

    int both_leafs = int((ttype0 & LEAF) && (ttype1 & LEAF));
    int one_leaf_one_ghost = int((ttype0 & LEAF && ttype1 & GHOST) || (ttype0 & GHOST && ttype1 & LEAF));
    //dh=h if 2 LEAFS
    //dh=1.5h if 1 LEAF 1 GHOST
    //ignore for all others
    //1.5f is important because FP64 operations will slow down the kernel
	//1/(1.5h)=1/h*1/(3/2)=1/h*2/3=2/3*one_over_h

    T one_over_delta_h = one_over_h * both_leafs + (2 * one_over_h / 3) * one_leaf_one_ghost;
    //T one_over_delta_h = ((1 / h) * (both_leafs)+(1.5f / h) * (1 - both_leafs)) * (1 - both_ghosts);
    return one_over_delta_h * one_over_h;
}

class GMGLaplacianTileData {
public:
    static constexpr int halo = 1;
    static constexpr int SN = 8 + halo * 2;
    T x[SN][SN][SN];               // x channel
    uint8_t ttype[SN][SN][SN];     // tile type
	uint8_t ctype[SN][SN][SN];     // cell types
    //aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): the blocks of wall slots (PoissonTile::mWallBlock, -1 for none) of this tile and
    //of its x+, y+, z+ neighbours: a cell's upper face is its upper neighbour's lower face, whose slot is in the neighbour's tile
    int wall_block;
    int wall_block_plus[3];
        
    //they will take actual tile local coords
    __device__ T& xValueT(Coord l_ijk) { return x[l_ijk[0] + halo][l_ijk[1] + halo][l_ijk[2] + halo]; }
    __device__ uint8_t& ttypeValue(Coord l_ijk) { return ttype[l_ijk[0] + halo][l_ijk[1] + halo][l_ijk[2] + halo]; }
	__device__ uint8_t& ctypeValue(Coord l_ijk) { return ctype[l_ijk[0] + halo][l_ijk[1] + halo][l_ijk[2] + halo]; }

    //for single-level usage, does not consider ttype
    //aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): a face's coefficient is the face rule's factor (src/air/face_rule.cuh) times the
    //geometric one. The rule reads the face's owner, the upper of the two cells along axis: this cell for its lower face (sgn -1), the
    //neighbour for its upper face (sgn +1), which for a cell of the tile's last layer is in the + neighbour tile (wall_block_plus).
    //Upstream's coefficient was the geometric one, or 0 if either cell was NEUMANN; without wall bits the two are equal bit for bit
    __device__ T negativeLap(const T h, Coord l_ijk, bool diag, const WallBlock* wall_blocks) {
        auto ttype0 = ttypeValue(l_ijk);
        auto ctype0 = ctypeValue(l_ijk);
        T x0 = xValueT(l_ijk);
        T sum = 0;

        for (int axis : {0, 1, 2}) {
            for (int sgn : {-1, 1}) {
                Coord nl_ijk = l_ijk;
                nl_ijk[axis] += sgn;
                
				auto ttype1 = ttypeValue(nl_ijk);
				auto ctype1 = ctypeValue(nl_ijk);
				T x1 = xValueT(nl_ijk);
				T factor;
				if (sgn == -1) factor = faceFactor(ctype0, ctype1, axis, int(Tile::CoordAcc::localCoordToOffset(l_ijk)), wall_blocks, wall_block);
				else if (nl_ijk[axis] < 8) factor = faceFactor(ctype1, ctype0, axis, int(Tile::CoordAcc::localCoordToOffset(nl_ijk)), wall_blocks, wall_block);
				else {
					Coord ol_ijk = nl_ijk; ol_ijk[axis] = 0;//the neighbour's coordinate in its own tile
					factor = faceFactor(ctype1, ctype0, axis, int(Tile::CoordAcc::localCoordToOffset(ol_ijk)), wall_blocks, wall_block_plus[axis]);
				}
				T coeff = __fmul_rn(factor, NegativeLaplacianCoeff(1/h, ttype0, ttype1));
				//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): the sum as upstream's kernels compiled it, the diagonal term added and the
				//off-diagonal one fused, fma(x0 - x1, coeff, sum); written with intrinsics, which the compiler never contracts, because the rule's
				//branches changed its choice in the Laplacian kernel (a mul and an add there, which rounds differently)
				sum = diag ? __fadd_rn(sum, coeff) : __fmaf_rn(x0 - x1, coeff, sum);
            }
        }

        return ctype0 & INTERIOR ? sum * h * h * h : 0;
    }
};

//vi in [0,64)
__device__ static Coord FaceNeighborLocalCoord(int axis, int sgn, const int vi) {
    int axk = (sgn == -1) ? -1 : 8;
    int i = vi / 8, j = vi % 8;
    return axis == 0 ? Coord(axk, i, j) : axis == 1 ? Coord(i, axk, j) : Coord(i, j, axk);
}

__device__ static Coord FastLocalOffsetToCoord(int vi) {
    return { vi / 64, (vi / 8) % 8, vi % 8 };
}

__device__ void LoadGMGLaplacianTileData(const HATileAccessor<Tile>& acc, const HATileInfo<Tile>& info, GMGLaplacianTileData& shared_data, const int subtree_level, const int x_channel, int ti) {
    auto& tile = info.tile();

    // Load 4 voxels into the shared memory region from the main tile
    for (int i = 0; i < 4; i++) {
        // Voxel index
        int vi = i * 128 + ti;
        Coord l_ijk = acc.localOffsetToCoord(vi);
        
        shared_data.xValueT(l_ijk) = info.tile()(x_channel, vi);
        shared_data.ttypeValue(l_ijk) = info.subtreeType(subtree_level);
		shared_data.ctypeValue(l_ijk) = tile.type(vi);
    }
    if (ti == 0) shared_data.wall_block = tile.mWallBlock;//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md)


    Coord b_ijk = info.mTileCoord;

    // Load boundaries for x-, y-, z- (negative) boundaries
    if (ti < 64) {
        int fi = ti;
        for (int axis : {0, 1, 2}) {
            Coord fl_ijk = FaceNeighborLocalCoord(axis, -1, fi);

            Coord nb_ijk = b_ijk; nb_ijk[axis]--;
            Coord nl_ijk = fl_ijk; nl_ijk[axis] = 7;

            //HATileInfo<Tile> ninfo = acc.tileInfo(info.mLevel, nb_ijk);
            HATileInfo<Tile> ninfo = tile.mNeighbors[axis];
            bool empty = ninfo.empty();

            shared_data.xValueT(fl_ijk) = empty ? 0 : ninfo.tile()(x_channel, nl_ijk);
            shared_data.ttypeValue(fl_ijk) = empty ? info.subtreeType(subtree_level) : ninfo.subtreeType(subtree_level);
			shared_data.ctypeValue(fl_ijk) = empty ? CellType::DIRICHLET : ninfo.tile().type(nl_ijk);
        }
    }
    else {
        // Load boundaries for x+, y+, z+ (positive) boundaries
        int fi = ti - 64;
        for (int axis : {0, 1, 2}) {
            Coord fl_ijk = FaceNeighborLocalCoord(axis, 1, fi);

            Coord nb_ijk = b_ijk; nb_ijk[axis]++;
            Coord nl_ijk = fl_ijk; nl_ijk[axis] = 0;

            //HATileInfo<Tile> ninfo = acc.tileInfo(info.mLevel, nb_ijk);
            HATileInfo<Tile> ninfo = tile.mNeighbors[axis + 3];
            bool empty = ninfo.empty();

            shared_data.xValueT(fl_ijk) = empty ? 0 : ninfo.tile()(x_channel, nl_ijk);
            shared_data.ttypeValue(fl_ijk) = empty ? info.subtreeType(subtree_level) : ninfo.subtreeType(subtree_level);
            shared_data.ctypeValue(fl_ijk) = empty ? CellType::DIRICHLET : ninfo.tile().type(nl_ijk);
            //aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): the + neighbour's block, which holds the slots of the upper faces of this
            //tile's last layer of cells along axis (-1 without a neighbour tile)
            if (fi == 0) shared_data.wall_block_plus[axis] = empty ? -1 : ninfo.tile().mWallBlock;
        }
    }
}

__global__ void NegativeLaplacianSameLevel128Kernel(HATileAccessor<Tile> acc, HATileInfo<Tile>* tiles, int subtree_level, uint8_t launch_tile_types, int x_channel, int Ax_channel, bool calc_diag = false, const WallBlock* wall_blocks = nullptr) {
    __shared__ GMGLaplacianTileData shared_data;
    //block idx (tile idx), distinguish from thread idx
    int bi = blockIdx.x;
    //thread idx
    int ti = threadIdx.x;

    auto& info = tiles[bi];


    if (!(info.subtreeType(subtree_level) & launch_tile_types)) return;
	auto h = acc.voxelSize(info);

    LoadGMGLaplacianTileData(acc, info, shared_data, subtree_level, x_channel, ti);
    __syncthreads();


    for (int i = 0; i < 4; i++) {
        //voxel idx
        int vi = i * 128 + ti;
        Coord l_ijk = acc.localOffsetToCoord(vi);
        //info.tile()(Ax_channel, vi) = info.tile().type(vi) == INTERIOR ? shared_data.negativeLap(h, l_ijk, false) : 0;
		info.tile()(Ax_channel, vi) = shared_data.negativeLap(h, l_ijk, calc_diag, wall_blocks);

        //{
        //    
        //    auto g_ijk = acc.localToGlobalCoord(info, l_ijk);
        //    //printf("D is zero!!!!!!!!!!!!!!! at g_ijk %d %d %d level %d\n", g_ijk[0], g_ijk[1], g_ijk[2], info.mLevel);
        //    
        //    if (info.mLevel == 5 && g_ijk == Coord(119, 123, 137)) {

        //        auto ttype0 = shared_data.ttypeValue(l_ijk);
        //        auto ctype0 = shared_data.ctypeValue(l_ijk);
        //        T x0 = shared_data.xValueT(l_ijk);
        //        for (int axis : {0, 1, 2}) {
        //            for (int sgn : {-1, 1}) {
        //                Coord nl_ijk = l_ijk;
        //                nl_ijk[axis] += sgn;

        //                auto ttype1 = shared_data.ttypeValue(nl_ijk);
        //                auto ctype1 = shared_data.ctypeValue(nl_ijk);
        //                T x1 = shared_data.xValueT(nl_ijk);
        //                T coeff = NegativeLaplacianCoeff(1 / h, ttype0, ttype1, ctype0, ctype1);
        //                printf("axis %d sgn %d ttype0 %d ttype1 %d ctype0 %d ctype1 %d x0 %f x1 %f coeff %f\n", axis, sgn, ttype0, ttype1, ctype0, ctype1, x0, x1, coeff);
        //            }
        //        }
        //    }
        //}
    }
}

//we need to calculate laplacian either on all leafs, or on a specific level
void NegativeLaplacianSameLevel128(HADeviceGrid<Tile>& grid, thrust::device_vector<HATileInfo<Tile>>& tiles, int launch_tile_num, int subtree_level, uint8_t launch_tile_types, int x_channel, int Ax_channel, bool calc_diag, const WallBlock* wall_blocks) {
    laplacian_total_tile_counts += launch_tile_num;
    NegativeLaplacianSameLevel128Kernel << <launch_tile_num, 128 >> > (grid.deviceAccessor(), thrust::raw_pointer_cast(tiles.data()), subtree_level, launch_tile_types, x_channel, Ax_channel, calc_diag, wall_blocks);
}

//on all leafs of the tree
void FullNegativeLaplacian(HADeviceGrid<Tile>& grid, const int x_channel, const int Ax_channel, bool calc_diag, const WallBlock* wall_blocks) {
    //PropagateValues(grid, x_channel, x_channel, -1, GHOST, LAUNCH_SUBTREE);
    PropagateValuesToGhostTiles(grid, x_channel, x_channel);

    NegativeLaplacianSameLevel128(grid, grid.dAllTiles, grid.dAllTiles.size(), -1, LEAF | GHOST, x_channel, Ax_channel, calc_diag, wall_blocks);
    //NegativeLaplacianSameLevel(grid, x_channel, Ax_channel, -1, LEAF | GHOST, LAUNCH_SUBTREE, false);
    //add fine terms stored in ghost cells to parents
    //AccumulateValues(grid, Ax_channel, Ax_channel, -1, LEAF, LAUNCH_SUBTREE, true);
    //AccumulateValuesToLeafTiles(grid, Ax_channel, Ax_channel, true);
    AccumulateToParents128(grid, Ax_channel, Ax_channel, GHOST, 1., true, INTERIOR | DIRICHLET | NEUMANN);
}


__global__ void NegativeLaplacianAndGaussSeidelSameLevel128Kernel(HATileAccessor<Tile> acc, HATileInfo<Tile>* tiles, int subtree_level, uint8_t launch_tile_types, int x_channel, int rhs_channel, int color, const WallBlock* wall_blocks) {
    __shared__ GMGLaplacianTileData shared_data;
    //block idx (tile idx), distinguish from thread idx
    int bi = blockIdx.x;
    //thread idx
    int ti = threadIdx.x;

    auto& info = tiles[bi];


    if (!(info.subtreeType(subtree_level) & launch_tile_types)) return;
    auto h = acc.voxelSize(info);

    LoadGMGLaplacianTileData(acc, info, shared_data, subtree_level, x_channel, ti);
    __syncthreads();


    for (int i = 0; i < 4; i++) {
        //voxel idx
        int vi = i * 128 + ti;
        Coord l_ijk = acc.localOffsetToCoord(vi);
        int li = l_ijk[0], lj = l_ijk[1], lk = l_ijk[2];
        if ((li + lj + lk) % 2 == color) {
			auto ctype = shared_data.ctypeValue(l_ijk);
			T b = info.tile()(rhs_channel, vi);
			T Ax = shared_data.negativeLap(h, l_ijk, false, wall_blocks);
			T D = shared_data.negativeLap(h, l_ijk, true, wall_blocks);//aero_solver: the diagonal through the same face rule (S2 section 4.2)

			//aero_solver: a zero diagonal (an INTERIOR cell without an open face) leaves the cell unchanged; upstream printed
			//"D is zero" here and divided by it, a NaN that the CG's dot products spread to every cell (S2 P12, src/cirrus/IMPORT.md)
			T delta_x = ((ctype & INTERIOR) && D != 0) ? (b - Ax) / D : 0;
			info.tile()(x_channel, vi) = shared_data.xValueT(l_ijk) + delta_x;
        }
    }
}

//we need to calculate laplacian either on all leafs, or on a specific level
void NegativeLaplacianAndGaussSeidelSameLevel128(HADeviceGrid<Tile>& grid, thrust::device_vector<HATileInfo<Tile>>& tiles, int launch_tile_num, int subtree_level, uint8_t launch_tile_types, int x_channel, int rhs_channel, int color, const WallBlock* wall_blocks) {
    NegativeLaplacianAndGaussSeidelSameLevel128Kernel << <launch_tile_num, 128 >> > (grid.deviceAccessor(), thrust::raw_pointer_cast(tiles.data()), subtree_level, launch_tile_types, x_channel, rhs_channel, color, wall_blocks);
}


void GaussSeidelGMG(int iters, int order, HADeviceGrid<Tile>& grid, int level, int x_channel, int rhs_channel, const WallBlock* wall_blocks) {
    for (int i = 0; i < iters; i++) {
		NegativeLaplacianAndGaussSeidelSameLevel128(grid, grid.dTileArrays[level], grid.hNumTiles[level], level, LEAF | NONLEAF, x_channel, rhs_channel, order, wall_blocks);
        NegativeLaplacianAndGaussSeidelSameLevel128(grid, grid.dTileArrays[level], grid.hNumTiles[level], level, LEAF | NONLEAF, x_channel, rhs_channel, 1 - order, wall_blocks);
	}
}

__global__ void ResidualAndRestrict128Kernel(HATileAccessor<Tile> acc, HATileInfo<Tile>* fine_tiles, int level, uint8_t launch_tile_types, int fine_x_channel, int fine_rhs_channel, int coarse_residual_channel, T one_over_alpha, const WallBlock* wall_blocks) {
    __shared__ GMGLaplacianTileData shared_data;
    __shared__ T residual[8 * 8 * 8];
    //block idx (tile idx), distinguish from thread idx
    int bi = blockIdx.x;
    //thread idx
    int ti = threadIdx.x;

    auto& finfo = fine_tiles[bi];


    if (!(finfo.subtreeType(level) & launch_tile_types)) return;
    auto h = acc.voxelSize(finfo);

    LoadGMGLaplacianTileData(acc, finfo, shared_data, level, fine_x_channel, ti);
    __syncthreads();

    //calculate residual
    for (int i = 0; i < 4; i++) {
        //voxel idx
        int vi = i * 128 + ti;
        Coord l_ijk = acc.localOffsetToCoord(vi);
        residual[vi] = finfo.tile()(fine_rhs_channel, vi) - shared_data.negativeLap(h, l_ijk, false, wall_blocks);
        //finfo.tile()(coarse_residual_channel, vi) = residual[vi];
    }

    __syncthreads();

    if (ti < 64) {
        Coord fl_ijk(ti / 16 * 2, (ti / 4) % 4 * 2, ti % 4 * 2);
        Coord fg_ijk = acc.localToGlobalCoord(finfo, fl_ijk);
        Coord cg_ijk = acc.parentCoord(fg_ijk);
        HATileInfo<Tile> cinfo; Coord cl_ijk;//coarse tile and local coord
        acc.findVoxel(level - 1, cg_ijk, cinfo, cl_ijk);
        if (!cinfo.empty()) {
            T sum = 0;
            for (int ii : {0, 1}) {
                for (int jj : {0, 1}) {
                    for (int kk : {0, 1}) {
                        Coord fl1_ijk = fl_ijk + Coord(ii, jj, kk);
                        int vi1 = acc.localCoordToOffset(fl1_ijk);
                        sum += residual[vi1];
                    }
                }
            }
            //ghost accumulate
            if (finfo.subtreeType(level) & GHOST) {
                cinfo.tile()(coarse_residual_channel, cl_ijk) += sum;
			}
			else {
				cinfo.tile()(coarse_residual_channel, cl_ijk) = sum * one_over_alpha;
			}
        }

    }
}

void ResidualAndRestrict(HADeviceGrid<Tile>& grid, int fine_x_channel, int fine_rhs_channel, int coarse_residual_channel, int level, uint8_t launch_tile_types, T one_over_alpha, const WallBlock* wall_blocks) {
    ResidualAndRestrict128Kernel << <grid.hNumTiles[level], 128 >> > (grid.deviceAccessor(), thrust::raw_pointer_cast(grid.dTileArrays[level].data()), level, launch_tile_types, fine_x_channel, fine_rhs_channel, coarse_residual_channel, one_over_alpha, wall_blocks);
}

__global__ void ProlongateAndUpdate128Kernel(HATileAccessor<Tile> acc, HATileInfo<Tile>* fine_tiles, int fine_level, uint8_t fine_tile_types, int coarse_x_channel, int fine_x_channel, T prolong_coeff) {
    //block idx (tile idx), distinguish from thread idx
    int bi = blockIdx.x;
    //thread idx
    int ti = threadIdx.x;

    auto& finfo = fine_tiles[bi];
	auto fttype = finfo.subtreeType(fine_level);
    if (!(fttype & fine_tile_types)) return;

    for (int i = 0; i < 4; i++) {
		int fvi = i * 128 + ti;
		Coord fl_ijk = acc.localOffsetToCoord(fvi);
		Coord fg_ijk = acc.localToGlobalCoord(finfo, fl_ijk);
		auto fctype = finfo.tile().type(fvi);
        
		Coord cg_ijk = acc.parentCoord(fg_ijk);
		HATileInfo<Tile> cinfo; Coord cl_ijk;//coarse tile and local coord
		acc.findVoxel(fine_level - 1, cg_ijk, cinfo, cl_ijk);
        
        T cx = (cinfo.empty()) ? 0 : cinfo.tile()(coarse_x_channel, cl_ijk);
		//T cx = (cinfo.empty()) ? 0 : cinfo.tile().interiorValue(coarse_x_channel, cl_ijk);
		T fx = finfo.tile()(fine_x_channel, fvi);

        if (fttype & GHOST) {
            finfo.tile()(fine_x_channel, fvi) = (fctype & INTERIOR) ? cx : 0;
		}
        else {
            finfo.tile()(fine_x_channel, fvi) = (fctype & INTERIOR) ? fx + prolong_coeff * cx : 0;
        }
    }
}

void ProlongateAndUpdate128(HADeviceGrid<Tile>& grid, int coarse_x_channel, int fine_x_channel, int fine_level, T prolong_coeff) {
    ProlongateAndUpdate128Kernel << <grid.hNumTiles[fine_level], 128 >> > (grid.deviceAccessor(), thrust::raw_pointer_cast(grid.dTileArrays[fine_level].data()), fine_level, LEAF | NONLEAF | GHOST, coarse_x_channel, fine_x_channel, prolong_coeff);
}

//must initialize to zero 
void GMGSolver::VCycle(HADeviceGrid<Tile>& grid, int x_channel, int f_channel, const int rhs_channel, int level_iters, int coarsest_iters) {
    //f channel remains unchanged during MG (it will be used in CG iterations)
    //rhs channel is b in SPGrid paper
	grid.launchVoxelFuncOnAllTiles(
		[=]__device__(HATileAccessor<Tile>&acc, HATileInfo<Tile>&info, const Coord & l_ijk) {
		auto& tile = info.tile();
		int vi = acc.localCoordToOffset(l_ijk);
		//initial guess is 0 for LEAF | NONLEAF | GHOST cells
		tile(x_channel, vi) = 0;

		if (info.mType & GHOST) {
			//rhs_channel is 0 for GHOST cells
			tile(rhs_channel, vi) = 0;
		}
		else {
			//rhs_channel is b for LEAF | NONLEAF cells
			tile(rhs_channel, vi) = tile(f_channel, vi);
		}
	},
		LEAF | NONLEAF | GHOST, 4
	);

    //timer.stop("init"); timer.start();

    //downstroke
    for (int i = grid.mMaxLevel; i > 0; i--) {
        //u^l=0
        //this is already done at the beginning
        //Fill(grid, x_channel, (Tile::T)0, i, LEAF | NONLEAF, LAUNCH_LEVEL);

        //smooth(u^l, b^l)
		GaussSeidelGMG(level_iters, 0, grid, i, x_channel, rhs_channel, wall_blocks);

        //calculate residual
        //r^l = b^l-Au^l
        //including ghost cells
        //NegativeLaplacianSameLevel128(grid, grid.dTileArrays[i], grid.hNumTiles[i], i, LEAF | NONLEAF | GHOST, x_channel, tmp_channel);
        //BinaryTransform(grid, rhs_channel, tmp_channel, tmp_channel, []__device__(Tile::T rhs, Tile::T tmp) { return rhs - tmp; }, i, LEAF | NONLEAF | GHOST, LAUNCH_LEVEL);
        ResidualAndRestrict(grid, x_channel, rhs_channel, rhs_channel, i, LEAF | NONLEAF | GHOST, one_over_alpha, wall_blocks);

        //restrict residual to the next level
        //that fills NONLEAF cells of the next level
        //this is done at the beginning
        //Copy(grid, f_channel, rhs_channel, i - 1, LEAF, LAUNCH_LEVEL, INTERIOR | DIRICHLET | NEUMANN);
        //this is done at the beginning
        //Fill(grid, rhs_channel, (Tile::T)0, i - 1, GHOST, LAUNCH_LEVEL, INTERIOR | DIRICHLET | NEUMANN);
    }

    //smooth bottom
	GaussSeidelGMG(coarsest_iters / 2, 0, grid, 0, x_channel, rhs_channel, wall_blocks);
	GaussSeidelGMG(coarsest_iters / 2, 1, grid, 0, x_channel, rhs_channel, wall_blocks);

    for (int i = 1; i <= grid.mMaxLevel; i++) {
		ProlongateAndUpdate128(grid, x_channel, x_channel, i, prolong_coeff);
        //PropagateValues(grid, x_channel, x_channel, i, GHOST, LAUNCH_LEVEL);
        ////prolongation: fine.r=prolongate(coarse.x)
        ////prolongate to all fine tiles, which are coarse non-leafs
        //Prolongate(grid, x_channel, tmp_channel, i, LEAF | NONLEAF);

        //Axpy(grid,  prolong_coeff, tmp_channel, x_channel, i, LEAF | NONLEAF, LAUNCH_LEVEL);

        //smoothing: fine.x = smooth(fine.b)
		GaussSeidelGMG(level_iters, 1, grid, i, x_channel, rhs_channel, wall_blocks);
    }
}

//aero_solver (S7 phase 2 Task 4, P-RB11, src/cirrus/IMPORT.md): the W-cycle's re-initialisation before a level's second coarse correction, a
//block per tile of the grid's dAllTiles: a tile of a level below `level` as VCycle's initialisation leaves it (x := 0 on every cell; rhs :=
//0 on a GHOST tile, rhs := f on a LEAF or NONLEAF one), and a GHOST tile of `level` x := 0 (the first correction's prolongation wrote it;
//the restriction reads it as VCycle's downstroke does, 0). ResidualAndRestrict128Kernel accumulates a GHOST tile's residual into its LEAF
//parent (+=): without the re-initialisation the second restriction would count the fine flux twice
static __global__ void WReinitKernel(const HATileInfo<Tile>* tiles, int level, int x_channel, int f_channel, int rhs_channel) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & (LEAF | NONLEAF | GHOST))) return;
    Tile& tile = info.tile();
    if (info.mLevel < level) {
        const bool ghost = (info.mType & GHOST) != 0;
        for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
            tile.mData[x_channel][c] = 0;
            tile.mData[rhs_channel][c] = ghost ? T(0) : tile.mData[f_channel][c];
        }
    } else if (info.mLevel == level && (info.mType & GHOST)) {
        for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) tile.mData[x_channel][c] = 0;
    }
}

//aero_solver (S7 phase 2 Task 4, spec 7.3 (iii), P-RB11, src/cirrus/IMPORT.md): see GMGSolver.h. Its first statement is VCycle's
//initialisation (the same lambda), then WLevel from the finest level (at mMaxLevel 0, VCycle's coarsest sweeps alone, as VCycle)
void GMGSolver::WCycle(HADeviceGrid<Tile>& grid, int x_channel, int f_channel, int rhs_channel, int level_iters, int coarsest_iters) {
	grid.launchVoxelFuncOnAllTiles(
		[=]__device__(HATileAccessor<Tile>&acc, HATileInfo<Tile>&info, const Coord & l_ijk) {
		auto& tile = info.tile();
		int vi = acc.localCoordToOffset(l_ijk);
		//initial guess is 0 for LEAF | NONLEAF | GHOST cells
		tile(x_channel, vi) = 0;

		if (info.mType & GHOST) {
			//rhs_channel is 0 for GHOST cells
			tile(rhs_channel, vi) = 0;
		}
		else {
			//rhs_channel is b for LEAF | NONLEAF cells
			tile(rhs_channel, vi) = tile(f_channel, vi);
		}
	},
		LEAF | NONLEAF | GHOST, 4
	);
    if (grid.mMaxLevel >= 1) {
        WLevel(grid, grid.mMaxLevel, x_channel, f_channel, rhs_channel, level_iters, coarsest_iters);
    } else {
        GaussSeidelGMG(coarsest_iters / 2, 0, grid, 0, x_channel, rhs_channel, wall_blocks);
        GaussSeidelGMG(coarsest_iters / 2, 1, grid, 0, x_channel, rhs_channel, wall_blocks);
    }
}

//aero_solver (S7 phase 2 Task 4, P-RB11, src/cirrus/IMPORT.md): the W-cycle's level l >= 1, VCycle's calls at l in their roles (P-RB11's
//contract): the pre-smoothing; two passes of the coarse correction - the second after WReinitKernel -, each the restriction of level l's
//residual, the level below's (WLevel(l - 1), or at l = 1 the coarsest's two sweeps) and the prolongation; no smoothing between the passes;
//the post-smoothing in the reversed order. The two passes are (I - P B R A)^2 between the smoothers: A-self-adjoint when the V-cycle's
//correction is (test_air_multigrid (b) measures the symmetry against the V-cycle's own)
void GMGSolver::WLevel(HADeviceGrid<Tile>& grid, int l, int x_channel, int f_channel, int rhs_channel, int level_iters, int coarsest_iters) {
    GaussSeidelGMG(level_iters, 0, grid, l, x_channel, rhs_channel, wall_blocks);
    for (int pass = 1; pass <= 2; ++pass) {
        if (pass == 2) {
            const int n = int(grid.dAllTiles.size());
            if (n > 0)
                WReinitKernel<<<n, 128, 0, cudaStreamPerThread>>>(thrust::raw_pointer_cast(grid.dAllTiles.data()), l, x_channel, f_channel,
                                                                   rhs_channel);
        }
        ResidualAndRestrict(grid, x_channel, rhs_channel, rhs_channel, l, LEAF | NONLEAF | GHOST, one_over_alpha, wall_blocks);
        if (l - 1 >= 1) {
            WLevel(grid, l - 1, x_channel, f_channel, rhs_channel, level_iters, coarsest_iters);
        } else {
            GaussSeidelGMG(coarsest_iters / 2, 0, grid, 0, x_channel, rhs_channel, wall_blocks);
            GaussSeidelGMG(coarsest_iters / 2, 1, grid, 0, x_channel, rhs_channel, wall_blocks);
        }
        ProlongateAndUpdate128(grid, x_channel, x_channel, l, prolong_coeff);
    }
    GaussSeidelGMG(level_iters, 1, grid, l, x_channel, rhs_channel, wall_blocks);
}

//aero_solver (S7 phase 2 Task 4, src/cirrus/IMPORT.md): the preconditioner the solve's three places call (solvePcg's z0, iterationTail's z,
//the graph's prologue): the member cycle's
void GMGSolver::Cycle(HADeviceGrid<Tile>& grid, int x_channel, int f_channel, int rhs_channel, int level_iters, int coarsest_iters) {
    if (cycle == 1) WCycle(grid, x_channel, f_channel, rhs_channel, level_iters, coarsest_iters);
    else VCycle(grid, x_channel, f_channel, rhs_channel, level_iters, coarsest_iters);
}

//aero_solver (S2 section 4.4, src/cirrus/IMPORT.md): |channel| at cell i of the grid's tiles (tile i / 512), 0 off the LEAF tiles
struct LeafAbsValue {
    const HATileInfo<Tile>* tiles;
    int channel;
    __host__ __device__ double operator()(int i) const {
        const HATileInfo<Tile>& info = tiles[i / int(Tile::SIZE)];
        if (!(info.mType & LEAF)) return 0;
        const double v = info.tile().mData[channel][i % int(Tile::SIZE)];
        return v < 0 ? -v : v;
    }
};

//aero_solver (S7 A3, src/cirrus/IMPORT.md): LeafAbsMax as a cub maximum into a device double (exact in any order, as thrust's
//transform_reduce was; its initial value is cub's lowest double where thrust's was 0, the same maximum of values that are |v| >= 0),
//its temporary storage the air's arena (slot 0); the exponent computed by one thread (ScaleExponentKernel) and read by the scaling
//kernels, so that neither the maximum nor the exponent reaches the host. Was `static double LeafAbsMax(grid, channel)`, a synchronous
//thrust::transform_reduce with its own temporaries
void LeafAbsMaxAsync(HADeviceGrid<Tile>& grid, int channel, double* d_out) {
    const int n = int(grid.dAllTiles.size()) * int(Tile::SIZE);
    if (n == 0) {
        cudaMemsetAsync(d_out, 0, sizeof(double), cudaStreamPerThread);
        return;
    }
    auto values = thrust::make_transform_iterator(thrust::counting_iterator<int>(0), LeafAbsValue{thrust::raw_pointer_cast(grid.dAllTiles.data()), channel});
    size_t bytes = 0;
    cub::DeviceReduce::Max(nullptr, bytes, values, d_out, n, cudaStreamPerThread);
    cub::DeviceReduce::Max(air::Arena().raw(bytes, 0), bytes, values, d_out, n, cudaStreamPerThread);
}

//aero_solver (S7 A3, src/cirrus/IMPORT.md): solve's exponent on the device, the host code it replaces: k = -e for b_max = m 2^e with m in
//[0.5, 1) when 0 < b_max <= DBL_MAX, else 0 (b = 0, an infinite or a NaN maximum: no scaling)
static __global__ void ScaleExponentKernel(const double* bmax, int* k) {
    const double b = *bmax;
    int e = 0;
    if (b > 0 && b <= DBL_MAX) {
        frexp(b, &e);   // b = m 2^e, m in [0.5, 1)
        *k = -e;
    } else {
        *k = 0;
    }
}

//aero_solver (S2 section 4.4, src/cirrus/IMPORT.md): a block per tile; on a LEAF tile, channel *= 2^k on every cell, exact (ldexpf
//changes the exponent only) while the result is a normal float. S7 A3: k = sign * (*kp), read from the device; k = 0 returns at once
//(the host skipped the launch then: the same bits)
static __global__ void ScaleLeafChannelKernel(const HATileInfo<Tile>* tiles, int channel, const int* kp, int sign) {
    const int k = sign * *kp;
    if (k == 0) return;
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) tile.mData[channel][c] = ldexpf(tile.mData[channel][c], k);
}

//aero_solver (S7 phase 2 Task 3, spec 7.3 (i), src/cirrus/IMPORT.md): the warm start's kernels, a block per tile.
//x0 on the LEAF tiles: INTERIOR cells x := 2^k x (k = *kp, b's exponent), or 0 when rhs2 == 0 (rhs2_d given) or the result is not finite;
//the other leaf cells 0 (Fill's effect on NEUMANN and DIRICHLET cells, solvePcg's x := 0). ldexpf is exact for a normal result
static __global__ void WarmScaleXKernel(const HATileInfo<Tile>* tiles, int channel, const int* kp, const double* rhs2_d) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    const bool zero = rhs2_d != nullptr && *rhs2_d == 0.0;
    const int k = *kp;
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
        const float v = (tile.type(c) & INTERIOR) && !zero ? ldexpf(tile.mData[channel][c], k) : 0.f;
        tile.mData[channel][c] = isfinite(v) ? v : 0.f;
    }
}

//r := r - Ap on the INTERIOR cells of the LEAF tiles (float, as iterationUpdate's r -= alpha Ap)
static __global__ void WarmResidualKernel(const HATileInfo<Tile>* tiles, int r_channel, int Ap_channel) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x)
        if (tile.type(c) & INTERIOR) tile.mData[r_channel][c] -= tile.mData[Ap_channel][c];
}

//one thread: the tolerance the graph's start reads (P-RB2), from the host's value or the caller's device double
static __global__ void SetScalarKernel(double* d, double v) { *d = v; }
static __global__ void CopyScalarKernel(double* d, const double* s) { *d = *s; }

void GMGSolver::warmStart(HADeviceGrid<Tile>& grid, bool recentre, const double* rhs2_d, double* rr0_d) {
    const int n = int(grid.dAllTiles.size());
    HATileInfo<Tile>* const tiles = thrust::raw_pointer_cast(grid.dAllTiles.data());
    if (n > 0) WarmScaleXKernel<<<n, 128, 0, cudaStreamPerThread>>>(tiles, Tile::x_channel, k_d, rhs2_d);
    //spec 7.3 (i): "a recentred group's mean is removed from x0 as the solve removes it from r"
    //Kept per spec 7.3 (i), unobservable in the converged solution, pinned by no test (Task 3's review M1): a recentred group's constant is a
    //null vector of A (r0 = b - A x0 unchanged), RecentrePerComponent(x) after the Robin solve restores the level; only x's level and rounding move
    if (recentre) ReCenterLeafVoxels(grid, Tile::x_channel, mean_d, count_d, components);
    FullNegativeLaplacian(grid, Tile::x_channel, Tile::Ap_channel, false, wall_blocks);
    if (n > 0) WarmResidualKernel<<<n, 128, 0, cudaStreamPerThread>>>(tiles, Tile::r_channel, Tile::Ap_channel);
    if (rr0_d) DotAsync(rr0_d, grid, Tile::r_channel, Tile::r_channel, LEAF);
}

//aero_solver (S2 section 4.4, src/cirrus/IMPORT.md): b is scaled by the power of two 2^k that brings max|b| over the leaf cells into
//[0.5, 1), the PCG (solvePcg, upstream's solve) runs on it, and x and the residual are scaled back by 2^-k. A power of two scales
//exactly, and the PCG is linear in b with ratios of its dot products as coefficients, so a solve whose values are normal floats
//gives the same bits as without the scaling. A b of 1e-22 per cell (the divergence of a datum of 1e-17 m/s) made the float products
//of the dot products subnormal: the residual's norm underflowed to 0 after 2 to 4 iterations, a false convergence. b = 0 is left
//to upstream's {0, 0, true}. S7 A3 (src/cirrus/IMPORT.md): the maximum and k on the device (bmax_d, k_d), the three scaling launches
//made whatever k is (a launch with k = 0 changes nothing). S7 A4: this is solve's loop path (solve dispatches, below)
SolveResult GMGSolver::solveLoop(HADeviceGrid<Tile>& grid, bool verbose, int max_iters, double relative_tolerance, int level_iters, int coarsest_iters, int sync_stride, bool is_pure_neumann)
{
    const int n = int(grid.dAllTiles.size());
    LeafAbsMaxAsync(grid, Tile::r_channel, bmax_d);
    ScaleExponentKernel<<<1, 1, 0, cudaStreamPerThread>>>(bmax_d, k_d);
    if (n > 0) ScaleLeafChannelKernel<<<n, 128, 0, cudaStreamPerThread>>>(thrust::raw_pointer_cast(grid.dAllTiles.data()), Tile::r_channel, k_d, 1);
    const SolveResult result = solvePcg(grid, verbose, max_iters, relative_tolerance, level_iters, coarsest_iters, sync_stride, is_pure_neumann);
    if (n > 0) {
        ScaleLeafChannelKernel<<<n, 128, 0, cudaStreamPerThread>>>(thrust::raw_pointer_cast(grid.dAllTiles.data()), Tile::x_channel, k_d, -1);
        ScaleLeafChannelKernel<<<n, 128, 0, cudaStreamPerThread>>>(thrust::raw_pointer_cast(grid.dAllTiles.data()), Tile::r_channel, k_d, -1);
    }
    return result;
}

//aero_solver (S7 A5, src/cirrus/IMPORT.md): whether a solve recentres the residual: with components, only when a group is flagged (an
//unflagged component's subtraction returns, components.cu SubtractMeansKernel: the same r without the launch); the global recentring of
//a pure-Neumann grid without components as before. Was `is_pure_neumann || components` at both of solvePcg's recentrings
bool GMGSolver::recentres(bool is_pure_neumann) const { return components ? components->any_flagged : is_pure_neumann; }

//aero_solver (S7, Task 7's review M-3, src/cirrus/IMPORT.md): RecentrePerComponent's tripwire at every solve with components, as every
//solve with components reached it before A5 (`is_pure_neumann || components` launched the recentring); A5 skips the recentring when no
//group is flagged, and the graph variant without the recentring never looks at the components
void GMGSolver::checkComponentsGrid(const HADeviceGrid<Tile>& grid) const {
    if (components && components->grid != &grid) throw std::logic_error("GMGSolver: the grid is not the one the components label");
}

//aero_solver (S2 section 4.4, src/cirrus/IMPORT.md): upstream's solve, renamed. S7 A5 (src/cirrus/IMPORT.md): the recentring of r launched
//only when recentres() (bitwise: the launch it skips changes nothing). S7 A4: the loop body's statements before the stop test and after
//the recentring moved, unchanged and in their order, into iterationUpdate and iterationTail, which the graph path runs too
SolveResult GMGSolver::solvePcg(HADeviceGrid<Tile>& grid, bool verbose, int max_iters, double relative_tolerance, int level_iters, int coarsest_iters, int sync_stride, bool is_pure_neumann)
{
    double rhs_norm2, threshold_norm2, last_residual_norm2;
    checkComponentsGrid(grid);//aero_solver (S7, Task 7's review M-3)

    //Use 0 as initial guess
    //x0=0
    if (!warm_start) Fill(grid, Tile::x_channel, (T)0, -1, LEAF, LAUNCH_SUBTREE, INTERIOR | NEUMANN | DIRICHLET);//fill all leafs with 0 (aero_solver, S7 phase 2 Task 3: a cold start only)
    //initial residual is b

    if (sync_stride > 0) {
        //rhs_norm2=r*r
        last_residual_norm2 = rhs_norm2 = Dot(grid, Tile::r_channel, Tile::r_channel, LEAF);
        if (verbose) Info("ConjugateGradient with initial norm of rhs: {}", sqrt(rhs_norm2));

        //if b is zero, just solve to zero
        if (rhs_norm2 == (double)0) {
            //d_x is zero
            //iters=0, relative_error=0
            //x0=0
            //aero_solver (S7 phase 2 Task 3, src/cirrus/IMPORT.md): a warm start's x0 is put to 0 here, as the cold start's Fill
            if (warm_start) Fill(grid, Tile::x_channel, (T)0, -1, LEAF, LAUNCH_SUBTREE, INTERIOR | NEUMANN | DIRICHLET);
            return SolveResult{ 0, 0.0, true };
        }
        //(epsilon*|b|)^2
        threshold_norm2 = relative_tolerance * relative_tolerance * rhs_norm2;
        threshold_norm2 = std::max(threshold_norm2, std::numeric_limits<double>::min());
    }
    const bool recentre = recentres(is_pure_neumann);//aero_solver (S7 A5): was is_pure_neumann || components, here and in the loop
    //aero_solver (S7 phase 2 Task 3, spec 7.3 (i), P-RB5, src/cirrus/IMPORT.md): the warm start, r0 = b - A x0 (x0 scaled by b's 2^k, its
    //groups' means removed); the threshold stays rel^2 |b|^2 (above: a warm start never loosens a solve), and a start already below it
    //runs no iteration (the loop's own test, rr < threshold, once more before the first iteration)
    if (warm_start) {
        warmStart(grid, recentre, nullptr, nullptr);
        if (sync_stride > 0) {
            const double rr0 = Dot(grid, Tile::r_channel, Tile::r_channel, LEAF);
            if (rr0 < threshold_norm2) return SolveResult{ 0, sqrt(rr0 / rhs_norm2), true };
        }
    }
    if (recentre) {
        ++mRecentrings;
        ReCenterLeafVoxels(grid, Tile::r_channel, mean_d, count_d, components);//aero_solver: per component with components (S2 P6)
    }

    ////z0=Minv*r0
    //r_channel->z_channel
    //VCycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, Tile::tmp_channel, Tile::D_channel, level_iters, coarsest_iters);
    Cycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, level_iters, coarsest_iters);//aero_solver (S7 phase 2 Task 4): was VCycle

    //p0=z0
    Copy(grid, Tile::z_channel, Tile::p_channel, -1, LEAF, LAUNCH_SUBTREE, INTERIOR | DIRICHLET | NEUMANN);


    //gamma = Dot(grid, Tile::z_channel, Tile::r_channel, -1, LEAF, LAUNCH_SUBTREE);
    DotAsync(gamma_d, grid, Tile::z_channel, Tile::r_channel, LEAF);
    //Info("initial dotzr: {}", Dot(grid, Tile::z_channel, Tile::r_channel, LEAF));


    int i = 0;
    for (i = 0; i < max_iters; i++) {
        iterationUpdate(grid);//aero_solver (S7 A4): Ap_k = A p_k, alpha_k, x_{k+1}, r_{k+1}, moved unchanged

        if (sync_stride > 0 && (i + 1) % sync_stride == 0) {
            double residual_norm2 = Dot(grid, Tile::r_channel, Tile::r_channel, LEAF);
            if (verbose) {
                Info("ConjugateGradient iter {} norm {:e}({:e}), convergence rate={:e}", i, sqrt(residual_norm2), sqrt(residual_norm2 / rhs_norm2), sqrt(residual_norm2 / last_residual_norm2));
                last_residual_norm2 = residual_norm2;
            }
            if (residual_norm2 < threshold_norm2) {
                return SolveResult{ i + 1, sqrt(residual_norm2 / rhs_norm2), true };
            }
        }
        if (recentre) ReCenterLeafVoxels(grid, Tile::r_channel, mean_d, count_d, components);//aero_solver: as above (S2 P6; S7 A5)

        iterationTail(grid, level_iters, coarsest_iters);//aero_solver (S7 A4): z_{k+1}, gamma, beta, p_{k+1}, moved unchanged
    }

    if (sync_stride > 0) {
        double residual_norm2 = Dot(grid, Tile::r_channel, Tile::r_channel, LEAF);
        if (verbose) {
            Info("ConjugateGradient iter {} norm {:e}({:e}), convergence rate={:e}", i, sqrt(residual_norm2), sqrt(residual_norm2 / rhs_norm2), sqrt(residual_norm2 / last_residual_norm2));
        }
        double relative_residual = sqrt(residual_norm2 / rhs_norm2);
        return SolveResult{ i, relative_residual, relative_residual <= relative_tolerance };
    }
    else {
        return SolveResult{ i, -1.0, false };
    }
}

//aero_solver (S7 A4, src/cirrus/IMPORT.md): solvePcg's loop body up to its stop test, its statements unchanged
void GMGSolver::iterationUpdate(HADeviceGrid<Tile>& grid)
{
    //Ap_k=A*p_k
    //here A=-lap
    FullNegativeLaplacian(grid, Tile::p_channel, Tile::Ap_channel, false, wall_blocks);//aero_solver: through the face rule (S2 section 4.2)

    //alpha_k=gamma_k/(p_k^T*A*p_k)
    //fp = Dot(grid, Tile::p_channel, Tile::Ap_channel, -1, LEAF, LAUNCH_SUBTREE);//fp_k=p_k^T*A*p_k
    DotAsync(fp_d, grid, Tile::p_channel, Tile::Ap_channel, LEAF);//fp_k=p_k^T*A*p_k
    //alpha = gamma / fp
    TernaryOnArray(alpha_d, gamma_d, fp_d, []__device__(double& alpha, double gamma, double fp) { alpha = gamma / fp; });

    //x_{k+1} = x_k + alpha_k * p_k
    //r_{k+1} = r_k - alpha_k * Ap_k
    auto alpha_ptr = alpha_d;
    grid.launchVoxelFuncOnAllTiles(
        [alpha_ptr]__device__(HATileAccessor<Tile>& acc, HATileInfo<Tile>& info, const Coord& l_ijk) {
        auto& tile = info.tile();
        int vi = acc.localCoordToOffset(l_ijk);
        if (tile.type(vi) & INTERIOR) {
            //double alpha = *alpha_ptr;
            auto alpha = float(*alpha_ptr);
            tile(Tile::x_channel, vi) += alpha * tile(Tile::p_channel, vi);
            //tile(Tile::r_channel, vi) -= alpha * tile(Tile::Ap_channel, vi);
        }

    }, LEAF, 4);
    grid.launchVoxelFuncOnAllTiles(
        [alpha_ptr]__device__(HATileAccessor<Tile>& acc, HATileInfo<Tile>& info, const Coord& l_ijk) {
        auto& tile = info.tile();
        int vi = acc.localCoordToOffset(l_ijk);
        if (tile.type(vi) & INTERIOR) {
            auto alpha = float(*alpha_ptr);
            //tile(Tile::x_channel, vi) += alpha * tile(Tile::p_channel, vi);
            tile(Tile::r_channel, vi) -= alpha * tile(Tile::Ap_channel, vi);
        }

    }, LEAF, 4);
}

//aero_solver (S7 A4, src/cirrus/IMPORT.md): solvePcg's loop body after its recentring, its statements unchanged
void GMGSolver::iterationTail(HADeviceGrid<Tile>& grid, int level_iters, int coarsest_iters)
{
    //z_{k+1} = Minv * r_{k+1}
    //r->z
    //VCycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, Tile::tmp_channel, Tile::D_channel, level_iters, coarsest_iters);
    Cycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, level_iters, coarsest_iters);//aero_solver (S7 phase 2 Task 4): was VCycle


    //gamma_old = gamma;
    TernaryOnArray(gamma_d, gamma_d, gamma_old_d, []__device__(double& gamma, double& _, double& gamma_old) { gamma_old = gamma; });

    //gamma_{k+1} = dot(r_{k+1}, z_{k+1})
    //gamma = Dot(grid, Tile::z_channel, Tile::r_channel, -1, LEAF, LAUNCH_SUBTREE);
    DotAsync(gamma_d, grid, Tile::r_channel, Tile::z_channel, LEAF);

    //beta_{k+1} = gamma_{k+1} / gamma_k
    //beta = gamma / gamma_old;
    TernaryOnArray(beta_d, gamma_d, gamma_old_d, []__device__(double& beta, double gamma, double gamma_old) { beta = gamma / gamma_old; });

    auto beta_ptr = beta_d;
    //p_{k+1} = z_{k+1} + beta_{k+1} * p_{k}
    grid.launchVoxelFuncOnAllTiles(
		[beta_ptr]__device__(HATileAccessor<Tile>& acc, HATileInfo<Tile>& info, const Coord& l_ijk) {
		auto& tile = info.tile();
		int vi = acc.localCoordToOffset(l_ijk);
		if (tile.type(vi) & INTERIOR) {
			//double beta = *beta_ptr;
            auto beta = float(*beta_ptr);
			tile(Tile::p_channel, vi) = tile(Tile::z_channel, vi) + beta * tile(Tile::p_channel, vi);
		}
	},
		LEAF, 1
	);
}

//aero_solver (S7 A4, src/cirrus/IMPORT.md): cub's size query of LeafAbsMaxAsync on the same iterator (no allocation, no launch)
size_t LeafAbsMaxTempBytes(HADeviceGrid<Tile>& grid, int channel) {
    const int n = int(grid.dAllTiles.size()) * int(Tile::SIZE);
    if (n == 0) return 0;
    auto values = thrust::make_transform_iterator(thrust::counting_iterator<int>(0), LeafAbsValue{thrust::raw_pointer_cast(grid.dAllTiles.data()), channel});
    size_t bytes = 0;
    cub::DeviceReduce::Max(nullptr, bytes, values, static_cast<double*>(nullptr), n, cudaStreamPerThread);
    return bytes;
}

//aero_solver (S7 A4, src/cirrus/IMPORT.md): the CG's stop on the device, the loop's test negated (the plan's P-R8). The start: the
//threshold max(rel^2 rhs2, DBL_MIN) as solvePcg computes it (NaN kept, as std::max keeps it), and go while b != 0 (solvePcg's own
//test: b = 0 solves to 0, a NaN b runs one iteration) and max_iters > 0 (solvePcg's loop runs none then). The stop after each
//iteration: go while rr is finite, not below the threshold (rr = thr continues, as in the loop) and the iterations below max_iters
//aero_solver (S7 phase 2 Task 3, P-RB2, P-RB5, src/cirrus/IMPORT.md): the tolerance read from rel_d (a device double: the solver's own,
//written before the launch), so that a solve at another tolerance replays the graph; rr0_d, a warm start's (r0, r0) (nullptr: cold, the
//start's residual is b's), and a warm start already below the threshold runs no iteration (the loop's own test before the first)
static __global__ void CgStartKernel(const double* rhs2_d, const double* rr0_d, CgRecord* rec, const double* rel_d, int max_iters,
                                     cudaGraphConditionalHandle h) {
    const double rhs2 = *rhs2_d, rel = *rel_d, t = rel * rel * rhs2;   // the threshold as solvePcg computes it (P-RB2: from memory)
    const int warm = rr0_d != nullptr;
    const double rr0 = warm ? *rr0_d : rhs2;
    rec->rhs2 = rhs2, rec->rel = rel, rec->warm = warm;
    rec->thr = (t < DBL_MIN) ? DBL_MIN : t;
    rec->it = 0;
    rec->rr_stop = rr0, rec->rr_final = rr0;
    cudaGraphSetConditional(h, (rhs2 != 0.0 && max_iters > 0 && !(warm && rr0 < rec->thr)) ? 1u : 0u);   // S7 Task 7b (M-4); P-RB5
}

static __global__ void CgStopKernel(const double* rr_d, CgRecord* rec, int max_iters, cudaGraphConditionalHandle h) {
    const double rr = *rr_d;
    rec->it += 1;
    rec->rr_stop = rr;
    cudaGraphSetConditional(h, (isfinite(rr) && !(rr < rec->thr) && rec->it < max_iters) ? 1u : 0u);   // S7 Task 7b (M-4): as the start's
}

static __global__ void CgEndKernel(const double* rr_d, CgRecord* rec) { rec->rr_final = *rr_d; }

SolveResult CgResult(const CgRecord& r, double rel) {
    if (r.rhs2 == 0.0) return SolveResult{0, 0.0, true};                                                // solvePcg's b = 0
    // its stop in the loop, or (S7 phase 2 Task 3, P-RB5) a warm start below the threshold: its return before the first iteration
    if ((r.it > 0 || r.warm) && r.rr_stop < r.thr) return SolveResult{r.it, std::sqrt(r.rr_stop / r.rhs2), true};
    const double rel_res = std::sqrt(r.rr_final / r.rhs2);                                                // after the last tail
    return SolveResult{r.it, rel_res, rel_res <= rel};
}

//aero_solver (S7 A4, src/cirrus/IMPORT.md): the generations a captured graph holds (P4): the grid's (syncHostAndDevice), the components'
//(LabelComponents, SetRecentreGroups, the recentring's arrays) and the arena's raw slots' (air::DeviceArena::epoch), each unique in the
//process; the WhileGraph's stale check takes their mix, the cache compares each one exactly
static uint64_t GraphGeneration(uint64_t grid, uint64_t components, uint64_t epoch) {
    return (grid * 0x9E3779B97F4A7C15ull) ^ (components * 0xC2B2AE3D27D4EB4Full) ^ (epoch * 0x165667B19E3779F9ull);
}

GMGSolver::~GMGSolver() {
    if (rec_d) cudaFree(rec_d);
    if (rec_h) cudaFreeHost(rec_h);
}

int GMGSolver::graph_builds() const { return builds_; }
long long GMGSolver::graph_launches() const { return launches_; }
int GMGSolver::graph_body_nodes() const { return last_variant_ < 0 ? 0 : cache_[last_variant_].graph.body_nodes(); }   // S7 phase 2 Task 4
int GMGSolver::graph_instantiations() const {
    int n = 0;
    for (const Variant& v : cache_) n += v.graph.instantiations();
    return n;
}
int GMGSolver::graph_updates() const {
    int n = 0;
    for (const Variant& v : cache_) n += v.graph.updates();
    return n;
}

//aero_solver (S7 Task 10, src/cirrus/IMPORT.md): solvePcgGraphAsync's launch, then the record's one readback (the solve's one synchronisation)
SolveResult GMGSolver::solvePcgGraph(HADeviceGrid<Tile>& grid, int max_iters, double rel, int level_iters, int coarsest_iters, bool is_pure_neumann) {
    solvePcgGraphAsync(grid, max_iters, rel, level_iters, coarsest_iters, is_pure_neumann);
    cudaMemcpyAsync(rec_h, rec_d, sizeof(CgRecord), cudaMemcpyDeviceToHost, cudaStreamPerThread);
    const cudaError_t err = cudaStreamSynchronize(cudaStreamPerThread);   // the solve's one synchronisation (the loop: one per iteration)
    if (err != cudaSuccess) throw std::runtime_error(std::string("GMGSolver: the CG graph: ") + cudaGetErrorString(err));
    return CgResult(*rec_h, rec_h->rel);   // S7 phase 2 Task 3: the tolerance the start read (rel, or *rel_device)
}

void GMGSolver::solvePcgGraphAsync(HADeviceGrid<Tile>& grid, int max_iters, double rel, int level_iters, int coarsest_iters, bool is_pure_neumann,
                                   cudaStream_t launch_stream) {
    checkComponentsGrid(grid);   // S7, Task 7's review M-3
    const bool recentre = recentres(is_pure_neumann);
    if (recentre) ++mRecentrings;
    const bool warm = warm_start;   // S7 phase 2 Task 3: the warm variants (warmStart in the prologue)
    const int variant = (wall_blocks ? 1 : 0) + 2 * (recentre ? (components ? 2 : 1) : 0) + 6 * (warm ? 1 : 0);
    if (!rec_d) {   // the record, allocated at the first graph solve (the legacy profile never allocates it)
        if (cudaMalloc(&rec_d, sizeof(CgRecord)) != cudaSuccess || cudaMallocHost(&rec_h, sizeof(CgRecord)) != cudaSuccess)
            throw std::runtime_error("GMGSolver: the CG graph's record: an allocation failed");
    }
    // P4: every raw slot and array the recorders touch is grown here, outside the capture; a growth moves it and a generation (the
    // arena's epoch, the components'), so that a graph holding the old address is rebuilt instead of replayed
    air::Arena().reserve(LeafAbsMaxTempBytes(grid, Tile::r_channel), 0);
    if (recentre && components) ReserveRecentring(*components);
    double* const rhs2 = air::Scratch().scalar(3);   // the solves' persistent scalars (allocated at their first use: here, not in a capture)
    double* const rr = air::Scratch().scalar(4);
    const uint64_t comp_gen = components ? components->generation : 0, epoch = air::Arena().epoch();
    const uint64_t gen = GraphGeneration(grid.mGeneration, comp_gen, epoch);
    // S7 phase 2 Task 3 (P-RB2): the start reads the tolerance from the solver's own scalar; rel_device (the driver's per-sweep tolerance)
    // is copied into it as a host tolerance is written, so that every solve of a variant replays one graph whatever its tolerance's source
    // (the commit's and sweep 0's host tolerance and the regular sweeps' device one share the warm variant of the walls)
    double* const rel_ptr = rel_own_d;
    Variant& v = cache_[variant];
    if (!v.graph.built() || v.grid != &grid || v.grid_generation != grid.mGeneration || v.components_generation != comp_gen || v.epoch != epoch ||
        v.wall_blocks != wall_blocks || v.components != components || v.rel_ptr != rel_ptr || v.warm != warm || v.max_iters != max_iters ||
        v.level_iters != level_iters || v.coarsest_iters != coarsest_iters || v.cycle != cycle) {   // S7 phase 2 Task 4: the cycle
        const int n = int(grid.dAllTiles.size());
        HATileInfo<Tile>* const tiles = thrust::raw_pointer_cast(grid.dAllTiles.data());
        CgRecord* const rec = rec_d;
        // the recorders launch on the air's default stream (the per-thread stream, P-R7), which the capture records; the explicit s of
        // the small kernels is the same stream
        v.graph.build(
            [&](cudaStream_t s, cudaGraphConditionalHandle h) {   // solve's scaling and solvePcg's set-up
                LeafAbsMaxAsync(grid, Tile::r_channel, bmax_d);
                ScaleExponentKernel<<<1, 1, 0, s>>>(bmax_d, k_d);
                if (n > 0) ScaleLeafChannelKernel<<<n, 128, 0, s>>>(tiles, Tile::r_channel, k_d, 1);
                if (!warm) {   // cold: the statements and their order as before (x := 0, then (b, b))
                    Fill(grid, Tile::x_channel, (T)0, -1, LEAF, LAUNCH_SUBTREE, INTERIOR | NEUMANN | DIRICHLET);
                    DotAsync(rhs2, grid, Tile::r_channel, Tile::r_channel, LEAF);
                    CgStartKernel<<<1, 1, 0, s>>>(rhs2, nullptr, rec, rel_ptr, max_iters, h);
                } else {       // S7 phase 2 Task 3: warm, (b, b), then x0 and r0 = b - A x0 (warmStart), then the start with (r0, r0)
                    DotAsync(rhs2, grid, Tile::r_channel, Tile::r_channel, LEAF);
                    warmStart(grid, recentre, rhs2, rr0_d);
                    CgStartKernel<<<1, 1, 0, s>>>(rhs2, rr0_d, rec, rel_ptr, max_iters, h);
                }
                if (recentre) ReCenterLeafVoxels(grid, Tile::r_channel, mean_d, count_d, components);
                Cycle(grid, Tile::z_channel, Tile::r_channel, Tile::Ap_channel, level_iters, coarsest_iters);   // S7 phase 2 Task 4: was VCycle
                Copy(grid, Tile::z_channel, Tile::p_channel, -1, LEAF, LAUNCH_SUBTREE, INTERIOR | DIRICHLET | NEUMANN);
                DotAsync(gamma_d, grid, Tile::z_channel, Tile::r_channel, LEAF);
            },
            [&](cudaStream_t s, cudaGraphConditionalHandle h) {   // one iteration of solvePcg's loop, the stop test in its place
                iterationUpdate(grid);
                DotAsync(rr, grid, Tile::r_channel, Tile::r_channel, LEAF);
                CgStopKernel<<<1, 1, 0, s>>>(rr, rec, max_iters, h);
                if (recentre) ReCenterLeafVoxels(grid, Tile::r_channel, mean_d, count_d, components);
                iterationTail(grid, level_iters, coarsest_iters);
            },
            [&](cudaStream_t s, cudaGraphConditionalHandle) {   // the residual after the last tail (solvePcg's last Dot), the scale back
                DotAsync(rr, grid, Tile::r_channel, Tile::r_channel, LEAF);
                CgEndKernel<<<1, 1, 0, s>>>(rr, rec);
                if (n > 0) {
                    ScaleLeafChannelKernel<<<n, 128, 0, s>>>(tiles, Tile::x_channel, k_d, -1);
                    ScaleLeafChannelKernel<<<n, 128, 0, s>>>(tiles, Tile::r_channel, k_d, -1);
                }
            },
            gen);
        v.grid = &grid, v.grid_generation = grid.mGeneration, v.components_generation = comp_gen, v.epoch = epoch;
        v.wall_blocks = wall_blocks, v.components = components, v.rel_ptr = rel_ptr, v.warm = warm;
        v.max_iters = max_iters, v.level_iters = level_iters, v.coarsest_iters = coarsest_iters, v.cycle = cycle;
        ++builds_;
    }
    last_variant_ = variant;
    // S7 phase 2 Task 3 (P-RB2): the tolerance the start reads, on launch_stream before the launch (Task 5b's stream)
    if (rel_device) CopyScalarKernel<<<1, 1, 0, launch_stream>>>(rel_own_d, rel_device);
    else SetScalarKernel<<<1, 1, 0, launch_stream>>>(rel_own_d, rel);
    v.graph.launch(gen, launch_stream);   // the stale check: the generation the graph was captured at; S7 phase 2 Task 5b: on launch_stream
    ++launches_;
}

bool GMGSolver::replay_stale_for_test(HADeviceGrid<Tile>& grid) {
    if (last_variant_ < 0) throw std::logic_error("GMGSolver::replay_stale_for_test: no graph built");
    Variant& v = cache_[last_variant_];
    const uint64_t gen = GraphGeneration(grid.mGeneration, components ? components->generation : 0, air::Arena().epoch());
    if (v.grid != &grid || gen == v.graph.generation()) return false;   // not stale: nothing replayed
    try {
        v.graph.launch(gen);   // the stale check throws before any launch
    } catch (const std::logic_error& e) {
        return std::string(e.what()).find("stale graph") != std::string::npos;
    }
    return false;
}

//aero_solver (S7 A4, src/cirrus/IMPORT.md): the crosscheck's channel copies (test-only, P-R11): a block per tile of the grid; on a LEAF
//tile the 512 values of channel to (to_buffer) or from buffer (tile t's at t * 512), the other tiles left alone
static __global__ void LeafChannelBufferKernel(const HATileInfo<Tile>* tiles, int channel, float* buffer, int to_buffer) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    Tile& tile = info.tile();
    float* b = buffer + size_t(blockIdx.x) * Tile::SIZE;
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
        if (to_buffer) b[c] = tile.mData[channel][c];
        else tile.mData[channel][c] = b[c];
    }
}

//the smallest index (tile t * 512 + cell) of a LEAF tile's cell whose channel differs bit for bit from the buffer's, into *first
static __global__ void FirstLeafDifferenceKernel(const HATileInfo<Tile>* tiles, int channel, const float* buffer, int* first) {
    const HATileInfo<Tile> info = tiles[blockIdx.x];
    if (!(info.mType & LEAF)) return;
    const Tile& tile = info.tile();
    for (int c = threadIdx.x; c < int(Tile::SIZE); c += blockDim.x) {
        const int i = int(blockIdx.x) * int(Tile::SIZE) + c;
        if (__float_as_uint(tile.mData[channel][c]) != __float_as_uint(buffer[i])) atomicMin(first, i);
    }
}

void GMGSolver::saveLeafChannel(HADeviceGrid<Tile>& grid, int channel, thrust::device_vector<float>& buffer) {
    const int n = int(grid.dAllTiles.size());
    buffer.resize(size_t(n) * Tile::SIZE);
    if (n > 0)
        LeafChannelBufferKernel<<<n, 128, 0, cudaStreamPerThread>>>(thrust::raw_pointer_cast(grid.dAllTiles.data()), channel,
                                                                   thrust::raw_pointer_cast(buffer.data()), 1);
}

void GMGSolver::restoreLeafChannel(HADeviceGrid<Tile>& grid, int channel, thrust::device_vector<float>& buffer) {
    const int n = int(grid.dAllTiles.size());
    if (n > 0)
        LeafChannelBufferKernel<<<n, 128, 0, cudaStreamPerThread>>>(thrust::raw_pointer_cast(grid.dAllTiles.data()), channel,
                                                                   thrust::raw_pointer_cast(buffer.data()), 0);
}

static bool SameBits(double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; }

void GMGSolver::compareWithLoop(HADeviceGrid<Tile>& grid, const SolveResult& loop, const SolveResult& g, air::Crosscheck& out) {
    const int n = int(grid.dAllTiles.size());
    int first = std::numeric_limits<int>::max();
    if (n > 0) {
        thrust::device_vector<int> d_first(1, first);
        FirstLeafDifferenceKernel<<<n, 128, 0, cudaStreamPerThread>>>(thrust::raw_pointer_cast(grid.dAllTiles.data()), Tile::x_channel,
                                                                     thrust::raw_pointer_cast(saved_x_.data()), thrust::raw_pointer_cast(d_first.data()));
        first = d_first[0];   // test-only: a download after the comparison (no run sets the crosscheck)
    }
    ++out.checks;
    std::string what;
    if (loop.iters != g.iters || loop.converged != g.converged || !SameBits(loop.residual, g.residual))
        what = fmt::format("the loop {} iterations, residual {:.17g}, converged {}; the graph {} iterations, residual {:.17g}, converged {}",
                           loop.iters, loop.residual, loop.converged, g.iters, g.residual, g.converged);
    else if (first != std::numeric_limits<int>::max()) {
        const int t = first / int(Tile::SIZE), c = first % int(Tile::SIZE);
        const HATileInfo<Tile> info = grid.hAllTiles[t];
        const float gx = info.getTile(DEVICE).mData[Tile::x_channel][c];
        const float lx = saved_x_[first];
        what = fmt::format("x differs first at tile {} (level {}), cell {}: the loop {:.9g}, the graph {:.9g}", t, info.mLevel, c, lx, gx);
    }
    if (what.empty()) return;
    ++out.mismatches;
    if (out.first.empty()) out.first = "air CG graph: " + what;
}

//aero_solver (S7 A4, src/cirrus/IMPORT.md): the dispatch. use_graph (acceleration.air_cg_graph) runs the graph path when the solve asks for
//the loop's stop test at every iteration (sync_stride 1) and no per-iteration log line, as every solve of the air does; else the loop.
//The crosscheck (test-only, P-R11) runs the loop and the graph on the same b (saved, the loop solved, restored, the graph solved),
//compares them and returns the graph's
SolveResult GMGSolver::solve(HADeviceGrid<Tile>& grid, bool verbose, int max_iters, double relative_tolerance, int level_iters, int coarsest_iters, int sync_stride, bool is_pure_neumann)
{
    const bool graph = use_graph && sync_stride == 1 && !verbose;
    if (graph && crosscheck && crosscheck_out && (crosscheck->flags & air::kCheckCgGraph)) {
        saveLeafChannel(grid, Tile::r_channel, saved_b_);
        if (warm_start) saveLeafChannel(grid, Tile::x_channel, saved_x0_);   // S7 phase 2 Task 3: the warm start's x0, beside b
        const SolveResult loop = solveLoop(grid, verbose, max_iters, relative_tolerance, level_iters, coarsest_iters, sync_stride, is_pure_neumann);
        saveLeafChannel(grid, Tile::x_channel, saved_x_);
        restoreLeafChannel(grid, Tile::r_channel, saved_b_);
        if (warm_start) restoreLeafChannel(grid, Tile::x_channel, saved_x0_);
        const SolveResult g = solvePcgGraph(grid, max_iters, relative_tolerance, level_iters, coarsest_iters, is_pure_neumann);
        compareWithLoop(grid, loop, g, *crosscheck_out);
        return g;
    }
    return graph ? solvePcgGraph(grid, max_iters, relative_tolerance, level_iters, coarsest_iters, is_pure_neumann)
                 : solveLoop(grid, verbose, max_iters, relative_tolerance, level_iters, coarsest_iters, sync_stride, is_pure_neumann);
}
