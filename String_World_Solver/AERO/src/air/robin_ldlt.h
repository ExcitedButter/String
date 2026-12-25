// The commit's pocket system G c = Q (src/air/robin.h, CorrectPockets) solved by Eigen's LDLT in double. It is a host
// translation unit of its own (robin_ldlt.cpp, compiled by the host compiler): in a .cu file nvcc warns about Eigen's
// triangular solve (#20014-D, a host function called from a __host__ __device__ one). Standard library only.
#pragma once
#include <vector>

// c := G^-1 q for the symmetric positive definite m x m matrix G (row-major, m >= 1); false when the factorization fails or
// c is not finite
bool SolveLDLT(int m, const std::vector<double>& G, const std::vector<double>& q, std::vector<double>& c);
