#include "solver/System.h"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>

namespace rc::solver {

int System::addUnknown(Unknown u) {
    unknowns.push_back(std::move(u));
    return int(unknowns.size()) - 1;
}

std::vector<double> System::values() const {
    std::vector<double> x(unknowns.size());
    for (size_t i = 0; i < unknowns.size(); ++i) x[i] = unknowns[i].value;
    return x;
}

void System::setValues(const std::vector<double>& x) {
    for (size_t i = 0; i < unknowns.size(); ++i) unknowns[i].value = x[i];
}

std::vector<int> System::allBlocks() const {
    std::vector<int> v(blocks.size());
    std::iota(v.begin(), v.end(), 0);
    return v;
}

void System::evaluate(const std::vector<double>& x, const std::vector<int>& blockIds, Eigen::VectorXd& r,
                      Eigen::MatrixXd* J) const {
    size_t m = 0;
    for (int b : blockIds) m += blocks[size_t(b)].rows.size();
    for (int b : blockIds) m += blocks[size_t(b)].merges.size();
    r.resize(Eigen::Index(m));
    if (J) J->setZero(Eigen::Index(m), Eigen::Index(unknowns.size()));
    std::vector<double> vals, scratch, row(unknowns.size());
    graph.evaluate(x, vals);
    Eigen::Index i = 0;
    for (int b : blockIds) {
        for (int node : blocks[size_t(b)].rows) {
            r[i] = vals[size_t(node)];
            if (J) {
                std::fill(row.begin(), row.end(), 0.0);
                graph.gradient(node, vals, scratch, row);
                for (size_t j = 0; j < row.size(); ++j) (*J)(i, Eigen::Index(j)) = row[j];
            }
            ++i;
        }
        for (auto [a, c] : blocks[size_t(b)].merges) {
            r[i] = x[size_t(a)] - x[size_t(c)];
            if (J) {
                (*J)(i, a) += 1.0;
                (*J)(i, c) -= 1.0;
            }
            ++i;
        }
    }
}

double System::rankTolerance(const Eigen::VectorXd& sv) {
    double maxSv = sv.size() ? sv.maxCoeff() : 0.0;
    return 1e-9 * std::max(1.0, maxSv);
}

namespace {
int rankOf(const Eigen::MatrixXd& J) {
    if (J.rows() == 0 || J.cols() == 0) return 0;
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
    auto sv = svd.singularValues();
    double tol = System::rankTolerance(sv);
    int r = 0;
    for (Eigen::Index i = 0; i < sv.size(); ++i)
        if (sv[i] > tol) ++r;
    return r;
}
} // namespace

int System::rankAt(const std::vector<double>& x, const std::vector<int>& blockIds) const {
    Eigen::VectorXd r;
    Eigen::MatrixXd J;
    evaluate(x, blockIds, r, &J);
    return rankOf(J);
}

std::vector<double> perturbed(const std::vector<double>& x, int seed, double scale) {
    // Deterministic pseudo-random offsets (scripts and replies must be reproducible).
    std::vector<double> y = x;
    std::uint64_t state = 0x9E3779B97F4A7C15ull * std::uint64_t(seed + 1);
    for (size_t i = 0; i < y.size(); ++i) {
        state ^= state << 13; state ^= state >> 7; state ^= state << 17;
        double u = double(state % 2000001) / 1000000.0 - 1.0;
        y[i] += scale * u * std::max(1.0, std::fabs(x[i]));
    }
    return y;
}

int System::genericRank(const std::vector<double>& x, const std::vector<int>& blockIds) const {
    int r = rankAt(x, blockIds);
    for (int s = 0; s < 2; ++s) r = std::max(r, rankAt(perturbed(x, s, 1e-3), blockIds));
    return r;
}

double System::conditioning(const std::vector<double>& x, const std::vector<int>& blockIds) const {
    Eigen::VectorXd r;
    Eigen::MatrixXd J;
    evaluate(x, blockIds, r, &J);
    if (J.rows() == 0 || J.cols() == 0) return 1.0;
    // Equilibrate first. Instance placements mix units: a rotation moves points by
    // their lever arm in mm (an instance 120 mm away turns 120 times faster than one
    // at the origin). Their columns are scaled to unit length, so that a far instance
    // does not look like near-dependence. Lengths (dimensions, sketch geometry) are
    // all mm and keep their scale: a tiny column there is the near-tangency we look for.
    for (Eigen::Index j = 0; j < J.cols(); ++j)
        if (unknowns[size_t(j)].role == UnknownRole::Placement) {
            double n = J.col(j).norm();
            if (n > 1e-300) J.col(j) /= n;
        }
    for (Eigen::Index i = 0; i < J.rows(); ++i) {
        double n = J.row(i).norm();
        if (n > 1e-300) J.row(i) /= n;
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
    auto sv = svd.singularValues();
    double tol = rankTolerance(sv);
    double smallest = 0;
    for (Eigen::Index i = 0; i < sv.size(); ++i)
        if (sv[i] > tol) smallest = sv[i];
    return smallest / std::max(1.0, sv.maxCoeff());
}

int System::dofAt(const std::vector<double>& x, const std::vector<int>& blockIds) const {
    return int(unknowns.size()) - rankAt(x, blockIds);
}

Eigen::MatrixXd System::nullspace(const std::vector<double>& x, const std::vector<int>& blockIds) const {
    Eigen::VectorXd r;
    Eigen::MatrixXd J;
    evaluate(x, blockIds, r, &J);
    Eigen::Index n = Eigen::Index(unknowns.size());
    if (J.rows() == 0) return Eigen::MatrixXd::Identity(n, n);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeFullV);
    auto sv = svd.singularValues();
    double tol = rankTolerance(sv);
    int rank = 0;
    for (Eigen::Index i = 0; i < sv.size(); ++i)
        if (sv[i] > tol) ++rank;
    return svd.matrixV().rightCols(n - rank);
}

int System::removedBy(const std::vector<double>& x, const std::vector<int>& base, int added) const {
    std::vector<int> with = base;
    with.push_back(added);
    // The added block's aux unknowns are columns too; they add freedom that its rows then remove.
    return rankAt(x, with) - rankAt(x, base) - blocks[size_t(added)].aux;
}

std::vector<int> System::redundancyOverlap(const std::vector<double>& x, const std::vector<int>& base,
                                           int added) const {
    int target = removedBy(x, base, added);
    std::vector<int> set = base;
    for (size_t k = 0; k < set.size();) {
        std::vector<int> without = set;
        without.erase(without.begin() + long(k));
        if (removedBy(x, without, added) == target) set = without;
        else ++k;
    }
    return set;
}

double System::blockResidual(const std::vector<double>& x, int block) const {
    Eigen::VectorXd r;
    evaluate(x, {block}, r, nullptr);
    return r.size() ? r.cwiseAbs().maxCoeff() : 0.0;
}

std::vector<int> System::mergeRepresentatives(const std::vector<int>& blockIds) const {
    std::vector<int> parent(unknowns.size());
    std::iota(parent.begin(), parent.end(), 0);
    std::function<int(int)> find = [&](int a) { return parent[size_t(a)] == a ? a : parent[size_t(a)] = find(parent[size_t(a)]); };
    for (int b : blockIds)
        for (auto [a, c] : blocks[size_t(b)].merges) {
            int ra = find(a), rc = find(c);
            if (ra == rc) continue;
            // Prefer a dimension as representative, then the lower index (deterministic).
            bool aDim = unknowns[size_t(ra)].role == UnknownRole::Dimension;
            bool cDim = unknowns[size_t(rc)].role == UnknownRole::Dimension;
            if (cDim && !aDim) std::swap(ra, rc);
            else if (aDim == cDim && rc < ra) std::swap(ra, rc);
            parent[size_t(rc)] = ra;
        }
    for (size_t i = 0; i < parent.size(); ++i) parent[i] = find(int(i));
    return parent;
}

namespace {
constexpr double kPlacementScale = 1000.0;
} // namespace

SolveResult System::solve(const std::vector<int>& blockIds, const SolveOptions& opt) {
    SolveResult res;
    const size_t n = unknowns.size();
    auto rep = mergeRepresentatives(blockIds);
    // Reduced columns.
    std::vector<int> cols;
    std::vector<int> colOf(n, -1);
    for (size_t i = 0; i < n; ++i)
        if (rep[i] == int(i)) { colOf[i] = int(cols.size()); cols.push_back(int(i)); }
    for (size_t i = 0; i < n; ++i) colOf[i] = colOf[size_t(rep[i])];

    std::vector<double> x = values();
    for (size_t i = 0; i < n; ++i) x[i] = x[size_t(rep[i])];   // equal unknowns start bit-identical

    // Rows without the merge rows (merges are exact through the representative).
    std::vector<int> rowNodes;
    for (int b : blockIds)
        for (int node : blocks[size_t(b)].rows) rowNodes.push_back(node);
    const Eigen::Index m = Eigen::Index(rowNodes.size());
    const Eigen::Index nc = Eigen::Index(cols.size());

    std::vector<double> vals, scratch, row(n);
    auto residual = [&](const std::vector<double>& xx, Eigen::VectorXd& r) {
        graph.evaluate(xx, vals);
        r.resize(m);
        for (Eigen::Index i = 0; i < m; ++i) r[i] = vals[size_t(rowNodes[size_t(i)])];
    };
    auto norm = [](const Eigen::VectorXd& r) { return r.size() ? r.cwiseAbs().maxCoeff() : 0.0; };

    Eigen::VectorXd r;
    residual(x, r);
    double rn = norm(r);
    for (int it = 0; it < opt.maxIterations; ++it) {
        res.iterations = it;
        if (!std::isfinite(rn)) break;
        if (rn <= opt.tolerance) {
            res.converged = true;
            break;
        }
        Eigen::MatrixXd J = Eigen::MatrixXd::Zero(m, nc);
        graph.evaluate(x, vals);
        for (Eigen::Index i = 0; i < m; ++i) {
            std::fill(row.begin(), row.end(), 0.0);
            graph.gradient(rowNodes[size_t(i)], vals, scratch, row);
            for (size_t j = 0; j < n; ++j)
                if (row[j] != 0.0) J(i, colOf[j]) += row[j];
        }
        // Minimum-norm Gauss-Newton step: free unknowns move as little as possible,
        // which is what makes the solver land on the nearest solution [START-1].
        // Placements are scaled so that moving an instance is far cheaper than
        // changing a dimension: a mate places its instance and leaves free
        // dimensions where they are, when it can (min-norm in a weighted metric).
        Eigen::VectorXd scale = Eigen::VectorXd::Ones(nc);
        for (Eigen::Index c = 0; c < nc; ++c)
        {
            auto role = unknowns[size_t(cols[size_t(c)])].role;
            if (role == UnknownRole::Placement) scale[c] = kPlacementScale;
            if (opt.freezeDimensions && role == UnknownRole::Dimension) scale[c] = 0.0;
            if (!opt.frozen.empty() && opt.frozen[size_t(cols[size_t(c)])]) scale[c] = 0.0;
        }
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod(J * scale.asDiagonal());
        cod.setThreshold(1e-12);
        Eigen::VectorXd dx = -(scale.asDiagonal() * cod.solve(r));
        if (!dx.allFinite()) break;
        // Backtracking line search.
        double alpha = 1.0;
        bool improved = false;
        std::vector<double> xn(n);
        Eigen::VectorXd rnew;
        for (int ls = 0; ls < 30; ++ls) {
            for (size_t i = 0; i < n; ++i) xn[i] = x[size_t(cols[size_t(colOf[i])])] + alpha * dx[colOf[i]];
            residual(xn, rnew);
            double nn = norm(rnew);
            if (std::isfinite(nn) && nn < rn) {
                improved = true;
                x = xn;
                r = rnew;
                rn = nn;
                break;
            }
            alpha *= 0.5;
        }
        if (!improved) break;
    }
    if (!res.converged && rn <= opt.tolerance) res.converged = true;
    res.residual = rn;
    setValues(x);
    return res;
}

} // namespace rc::solver
