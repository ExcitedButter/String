#pragma once
#include <vector>
#include <algorithm>
#include <stdexcept>
#include <cmath>
namespace mac {
// World lengths below are in finest-cell units, with D cells per metre.
// Quantize the moving centre by S so all possible 1-D inverses fit on device.
constexpr int D = 64, S = 8;
constexpr double dx = 1. / D;
constexpr int X = 176, Y = 112, Z = 80, N = X * Y * Z;
constexpr float flip = .25f;
static_assert(X <= 192 && Y <= 192 && Z <= 192 && 7 * D <= 450);
struct Axis {
    int n, origin, extent;
    float edge[193], center[193], inv[193];
    int cell[450];
    double lambda[192];
    const double *fw, *bw;
};
struct HostAxis {
    Axis a{};
    std::vector<double> fw, bw;
    HostAxis(int dim, int at);
};
} // namespace mac
