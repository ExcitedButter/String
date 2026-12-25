// The face rule (doc/aero-s2-spec.md section 4.2 and P4): the one place that decides how open a face of the Poisson
// problem is. A device header of air, included by the Cirrus kernels that apply it (GMGSolver.cu: the Laplacian, the
// Gauss-Seidel diagonal, the residual-restriction; PoissonSolver.cu: the gradient) and by air's own .cu files.
#pragma once
#include "wall_block.cuh"

// The conductance factor c_f of the face between cell c, the owner of its lower face along axis, and its lower
// neighbour n, relative to the face's geometric conductance A_f / delta_f:
//   0      either cell NEUMANN; or a wall (the face's bit in c's type byte) whose slot has gamma == 0, a closed wall
//          (the commit) or a solid face; or a wall bit with no block to read (block_c < 0 or no array), as closed
//   gamma  a Robin wall: gamma_f = rho kappa_f delta_f / A_f, from the slot
//   1      an open face
// cellOffset_c is c's offset in its tile (i*64 + j*8 + k), block_c its tile's PoissonTile::mWallBlock. The operator's
// face coefficient is faceFactor x the geometric one (GMGSolver.cu, NegativeLaplacianCoeff, as upstream computes it), the gradient
// u_f += faceFactor x (x+ - x-) / delta_f with x+ the owner c's value; the divergence does not use the rule (it sums
// the stored face velocities, a wall's being its datum). Without a wall bit the factor is exactly 1 or 0, so a grid
// without walls gives upstream's coefficients bit for bit.
__device__ __forceinline__ float faceFactor(uint8_t ctype_c, uint8_t ctype_n, int axis, int cellOffset_c,
                                            const WallBlock* blocks, int block_c) {
    if ((ctype_c | ctype_n) & NEUMANN) return 0.f;
    if (!isWallFace(ctype_c, axis)) return 1.f;
    if (blocks == nullptr || block_c < 0) return 0.f;
    return wallSlot(blocks, block_c, axis, cellOffset_c).gamma;
}
