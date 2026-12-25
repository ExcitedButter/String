// robin_ldlt.h: the pocket system's solve, Eigen's LDLT in double on the host.
#include "robin_ldlt.h"
#include <Eigen/Dense>

bool SolveLDLT(int m, const std::vector<double>& G, const std::vector<double>& q, std::vector<double>& c) {
    if (m < 1 || G.size() != size_t(m) * size_t(m) || q.size() != size_t(m)) return false;
    Eigen::MatrixXd A(m, m);
    Eigen::VectorXd b(m);
    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < m; ++j) A(i, j) = G[size_t(i) * m + j];
        b(i) = q[i];
    }
    const Eigen::LDLT<Eigen::MatrixXd> ldlt(A);
    if (ldlt.info() != Eigen::Success) return false;
    const Eigen::VectorXd x = ldlt.solve(b);
    if (ldlt.info() != Eigen::Success || !x.allFinite()) return false;
    c.assign(x.data(), x.data() + m);
    return true;
}
