#pragma once

#include "PoissonGrid.h"
#include <Eigen/Dense>

struct WallBlock;//aero_solver: the side table's block of wall slots (src/air/wall_block.cuh, src/cirrus/IMPORT.md)
struct ComponentIndex;//aero_solver: the grid's components (src/air/components.h, src/cirrus/IMPORT.md)

//coarsening for Multigrid
//calculate NONLEAF and GHOST cell types from 
void CalcCellTypesFromLeafs(HADeviceGrid<Tile>& grid);


//it calculates divergence on all INTERIOR cells using all velocity nodes including INTERIOR, DIRICHLET and NEUMANN
//NOT propagate u_channel at the beginning (at some times ghost u values are valid)
//will propagate div_channel at the end (leaf-finer fluxes are gathered from ghost)
//exec on LEAF and GHOST tiles
//exec on INTERIOR cells only
void VelocityVolumeDivergenceOnLeafs(HADeviceGrid<Tile>& grid, const int u_channel, const int div_channel);

//it will write to all velocity nodes including INTERIOR, DIRICHLET and NEUMANN
//propagate p_channel at the beginning
//accumulate u_channel at the end (because leaf-finer faces must be gathered from ghost)
//exec on LEAF and GHOST tiles
//exec on all cells
//aero_solver (S2 section 4.2, src/cirrus/IMPORT.md): a face gets faceFactor x (p+ - p-)/delta (src/air/face_rule.cuh), with the wall
//slots of wall_blocks, nullptr for a grid without walls; a face whose factor is 0 (a NEUMANN side, a closed wall) is not updated
void AddGradientToFaceCenters(HADeviceGrid<Tile>& grid, const int p_channel, const int u_channel, const WallBlock* wall_blocks = nullptr);



//take alpha=2 to balance laplacian operator, *2 for updating (alpha /=2), resulting alpha=1
void Restrict(HADeviceGrid<Tile>& grid, const uint8_t fine_channel, const uint8_t coarse_channel, const int coarse_level, const uint8_t launch_types, const T one_over_alpha = 1);
void Prolongate(HADeviceGrid<Tile>& grid, const uint8_t coarse_channel, const uint8_t fine_channel, const int fine_level, const uint8_t launch_types);

//aero_solver (S2 P6, section 4.4, src/cirrus/IMPORT.md): with components (src/air/components.h), the mean of each component whose
//recentre flag is set is subtracted from its cells (RecentrePerComponent); without (nullptr), the global mean of the INTERIOR
//leaf cells, each counted once, from all of them, as upstream (whose count was 2 per cell, so it removed half of the mean)
void ReCenterLeafVoxels(HADeviceGrid<Tile>& grid, const int channel, double* mean_d, double* count_d, const ComponentIndex* components = nullptr);