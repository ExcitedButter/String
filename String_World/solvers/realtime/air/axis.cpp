#include "axis.h"
#include <Eigen/Eigenvalues>
namespace mac {
HostAxis::HostAxis(int dim, int c) {
    int n = a.n = dim == 0 ? X : (dim == 1 ? Y : Z);
    int b = a.origin = dim == 2 ? 4 : 0, end = a.extent = dim == 0 ? 448 : (dim == 1 ? 256 : 128);
    int lo = dim == 0 ? 42 : 59, hi = dim == 0 ? 66 : 69;
    int radius = dim == 2 ? 18 : 20;
    std::vector<int> x;
    // Edges in finest-grid units. Unit cells throughout both moving and fixed bands.
    for (int k = b; k < end;) {
        x.push_back(k);
        int h = (k >= lo && k < hi) || (k >= c - radius && k < c + radius) ? 1 : std::min(4, end - k);
        if (k < lo) h = std::min(h, lo - k);
        if (k < c - radius) h = std::min(h, c - radius - k);
        k += h;
    }
    if (int(x.size()) > n)
        throw std::logic_error("too few MAC cells on axis " + std::to_string(dim) + " need " +
                               std::to_string(x.size()));
    x.push_back(end);
    while (int(x.size()) <= n) {
        int where = -1;
        double score = 0;
        for (int i = 0; i < int(x.size()) - 1; i++) {
            double h = x[i + 1] - x[i], d = std::abs(.5 * (x[i + 1] + x[i]) - c);
            if (h >= 2 && h / (1 + d * .01) > score) {
                where = i;
                score = h / (1 + d * .01);
            }
        }
        if (where < 0) throw std::logic_error("axis too long");
        x.insert(x.begin() + where + 1, (x[where] + x[where + 1]) / 2);
    }
    Eigen::VectorXd W(n), R(n + 1);
    for (int i = 0; i <= n; i++) {
        a.edge[i] = x[i];
        if (i < n) {
            W[i] = x[i + 1] - x[i];
            a.center[i] = .5f * (x[i + 1] + x[i]);
            a.inv[i] = 1. / W[i];
            for (int j = x[i]; j < x[i + 1]; j++)
                a.cell[j] = i;
        } else
            a.center[i] = x.back() + .5f * W[i - 1];
        if (!i)
            R[i] = dim == 2 ? 0. : 2. / W[i];
        else if (i == n)
            R[i] = 2. / W[i - 1];
        else
            R[i] = 2. / (W[i] + W[i - 1]);
    }
    // The cell-width similarity transform makes the finite-volume
    // pressure operator symmetric. R[0] is zero only at the floor.
    Eigen::MatrixXd M = Eigen::MatrixXd::Zero(n, n);
    for (int i = 0; i < n; i++) {
        M(i, i) = (R[i] + R[i + 1]) / W[i];
        if (i) M(i, i - 1) = M(i - 1, i) = -R[i] / std::sqrt(W[i] * W[i - 1]);
    }
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> decomp(M);
    if (decomp.info() != Eigen::Success || decomp.eigenvalues().minCoeff() <= 0.)
        throw std::logic_error("nonpositive MAC operator");
    fw.resize(n * n);
    bw.resize(n * n);
    for (int i = 0; i < n; i++) {
        a.lambda[i] = decomp.eigenvalues()[i];
        for (int j = 0; j < n; j++) {
            double v = decomp.eigenvectors()(i, j);
            fw[i + j * n] = v * std::sqrt(W[i]);
            bw[j + i * n] = v / std::sqrt(W[i]);
        }
    }
}
} // namespace mac
