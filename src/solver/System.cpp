#include "solver/System.h"
#include "solver/Profile.h"

#include <Eigen/OrderingMethods>
#include <Eigen/SVD>
#include <Eigen/SparseCore>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseQR>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>
#include <limits>
#include <memory>
#include <optional>
#include <string>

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
    std::optional<profile::Scope> ps;
    if (J) ps.emplace(profile::JacobianAssemblies);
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
// [PERF-1] Rank: a dense SVD costs n^3 and takes seconds once an assembly has a thousand unknowns,
// while its Jacobian is almost all zeros. Large systems use a sparse QR (Householder, COLAMD ordering):
// a column that depends on earlier ones leaves a residual below the tolerance. ROBOTCAD_RANK selects
// dense, sparse, check (both, abort on any difference: for the test suite) or auto (by size).
enum class RankMode { Auto, Dense, Sparse, Check };
RankMode rankMode() {
    static const RankMode m = [] {
        const char* e = std::getenv("ROBOTCAD_RANK");
        if (!e) return RankMode::Auto;
        if (!std::strcmp(e, "dense")) return RankMode::Dense;
        if (!std::strcmp(e, "sparse")) return RankMode::Sparse;
        if (!std::strcmp(e, "check")) return RankMode::Check;
        return RankMode::Auto;
    }();
    return m;
}
constexpr Eigen::Index kSparseFromColumns = 120;

int rankDense(const Eigen::MatrixXd& J) {
    profile::Scope ps(profile::RankDense);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
    auto sv = svd.singularValues();
    double tol = System::rankTolerance(sv);
    int r = 0;
    for (Eigen::Index i = 0; i < sv.size(); ++i)
        if (sv[i] > tol) ++r;
    return r;
}

// Deterministic start vector with a part along every direction (a symmetric one can miss the one sought).
Eigen::VectorXd startVector(Eigen::Index k) {
    Eigen::VectorXd v(k);
    std::uint64_t st = 0x9E3779B97F4A7C15ull;
    for (Eigen::Index i = 0; i < k; ++i) {
        st ^= st << 13; st ^= st >> 7; st ^= st << 17;
        v[i] = 0.5 + double(st % 1000003) / 1000003.0;
    }
    return v.normalized();
}

// Largest eigenvalue of a symmetric positive semidefinite operator, by power iteration. Only its
// order of magnitude matters to the callers (they keep a factor 10 margin), so it stops early.
template <class Apply>
double largestEigenvalue(Eigen::Index k, Apply apply) {
    Eigen::VectorXd v = startVector(k);
    double l = 0;
    for (int it = 0; it < 100; ++it) {
        Eigen::VectorXd w = apply(v);
        double nl = v.dot(w), n = w.norm();
        if (!std::isfinite(n)) return std::numeric_limits<double>::infinity();
        if (n == 0) return 0;
        v = w / n;
        if (std::fabs(nl - l) <= 1e-6 * std::fabs(nl)) return nl;
        l = nl;
    }
    return l;
}

bool allFinite(const Eigen::SparseMatrix<double>& A) {
    for (Eigen::Index i = 0; i < A.nonZeros(); ++i)
        if (!std::isfinite(A.valuePtr()[i])) return false;
    return true;
}

// Hager's estimate of ||U^-1||_1 for a sparse upper triangular U (Higham, Algorithm 15.2): a lower bound,
// usually within a factor 3. Infinite when a solve is not finite (U singular).
double inverseNorm1(const Eigen::SparseMatrix<double>& U) {
    const Eigen::Index k = U.rows();
    Eigen::VectorXd x = Eigen::VectorXd::Constant(k, 1.0 / double(k));
    double est = 0;
    for (int it = 0; it < 5; ++it) {
        Eigen::VectorXd y = U.triangularView<Eigen::Upper>().solve(x);
        if (!y.allFinite()) return std::numeric_limits<double>::infinity();
        est = y.lpNorm<1>();
        Eigen::VectorXd xi = y.unaryExpr([](double v) { return v >= 0 ? 1.0 : -1.0; });
        Eigen::VectorXd z = U.transpose().triangularView<Eigen::Lower>().solve(xi);
        if (!z.allFinite()) return std::numeric_limits<double>::infinity();
        Eigen::Index j;
        double zmax = z.cwiseAbs().maxCoeff(&j);
        if (zmax <= z.dot(x)) break;
        x.setZero();
        x[j] = 1.0;
    }
    return est;
}

// [PERF-1] A sparse QR of A (COLAMD column order), trusted only when its rank is the one the dense
// SVD would find with tolerance tol = relTol * max(floor, sigma_max(A)):
// - every column the QR discards has a residual below tau = tol / (10 sqrt(n)), so all of them
//   together move the singular values by at most tol / 10: sigma_{k+1}(A) <= tol / 10;
// - the kept triangle R11 must have sigma_min(R11) >= 10 tol (bounded from below with a 1-norm
//   estimate), and sigma_k(A) >= sigma_min(R11).
// With that gap on both sides the dense count is exactly k. Without it (a singular value near the
// tolerance, or a near dependence hidden inside R11, which a QR without size pivoting allows) the
// caller uses the dense method.
struct SparseFactor {
    Eigen::SparseQR<Eigen::SparseMatrix<double>, Eigen::COLAMDOrdering<int>> qr;
    Eigen::Index k = 0;
    double tol = 0;
    Eigen::SparseMatrix<double> R;     // R (all of it), column-major
    Eigen::SparseMatrix<double> R11;   // leading k x k, upper triangular
    double smaxA = 0;                  // sigma_max(A), estimated
    double sminBound = 0;              // a lower bound of sigma_min(R11), hence of A's smallest nonzero one
    bool trusted = false;
};

std::unique_ptr<SparseFactor> sparseFactor(const Eigen::SparseMatrix<double>& A, double relTol, double floor) {
    auto f = std::make_unique<SparseFactor>();
    if (!allFinite(A)) return f;
    const double smaxA = std::sqrt(largestEigenvalue(A.cols(), [&](const Eigen::VectorXd& v) {
        return Eigen::VectorXd(A.transpose() * (A * v));
    }));
    if (!std::isfinite(smaxA)) return f;
    f->smaxA = smaxA;
    f->tol = relTol * std::max(floor, smaxA);
    if (f->tol <= 0) return f;
    f->qr.setPivotThreshold(f->tol / (10.0 * std::sqrt(double(std::max<Eigen::Index>(1, A.cols())))));
    f->qr.compute(A);
    if (f->qr.info() != Eigen::Success) return f;
    f->k = f->qr.rank();
    f->R = f->qr.matrixR();
    if (f->k == 0) { f->trusted = true; return f; }
    f->R11 = f->R.topLeftCorner(f->k, f->k);
    // sigma_min(R11) = 1 / ||R11^-1||_2 >= 1 / (sqrt(k) ||R11^-1||_1). Hager's estimator gives
    // ||R11^-1||_1 from a few triangular solves; it can only underestimate, rarely by more than
    // a factor 3, so a factor 10 is allowed for it.
    const double invNorm1 = inverseNorm1(f->R11);
    if (!(invNorm1 > 0) || !std::isfinite(invNorm1)) return f;
    const double sminBound = 1.0 / (std::sqrt(double(f->k)) * 10.0 * invNorm1);
    f->sminBound = sminBound;
    f->trusted = sminBound >= 10.0 * f->tol;
    return f;
}

std::unique_ptr<SparseFactor> trustedOrNull(std::unique_ptr<SparseFactor> f) {
    if (f->trusted) return f;
    profile::add(profile::SparseUntrusted);
    return nullptr;
}

int rankSparse(const Eigen::MatrixXd& J) {
    if (!J.allFinite()) return rankDense(J);
    std::unique_ptr<SparseFactor> f;
    {
        profile::Scope ps(profile::RankSparse);
        Eigen::SparseMatrix<double> A = J.sparseView(0.0, 0.0);
        A.makeCompressed();
        f = trustedOrNull(sparseFactor(A, 1e-9, 1.0));   // System::rankTolerance
    }
    if (!f) return rankDense(J);
    return int(f->k);
}

int rankOf(const Eigen::MatrixXd& J) {
    if (J.rows() == 0 || J.cols() == 0) return 0;
    switch (rankMode()) {
    case RankMode::Dense: return rankDense(J);
    case RankMode::Sparse: return rankSparse(J);
    case RankMode::Check: {
        int d = rankDense(J), s = rankSparse(J);
        if (d != s) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: dense rank %d, sparse rank %d for a %ldx%ld Jacobian\n", d, s,
                         long(J.rows()), long(J.cols()));
            std::abort();
        }
        return d;
    }
    case RankMode::Auto: break;
    }
    return J.cols() >= kSparseFromColumns ? rankSparse(J) : rankDense(J);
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
    // [PERF-3] A rank that is already the largest possible cannot grow at nearby points.
    size_t rows = 0;
    for (int b : blockIds) rows += blocks[size_t(b)].rows.size() + blocks[size_t(b)].merges.size();
    const int full = int(std::min(rows, unknowns.size()));
    for (int s = 0; s < 2 && r < full; ++s) r = std::max(r, rankAt(perturbed(x, s, 1e-3), blockIds));
    return r;
}

bool System::nearSingular(const std::vector<double>& x, const std::vector<int>& blockIds, double threshold) const {
    const RankMode mode = rankMode();
    if (mode == RankMode::Dense) return conditioning(x, blockIds) < threshold;
    Eigen::VectorXd r;
    Eigen::MatrixXd J;
    evaluate(x, blockIds, r, &J);
    if (J.rows() == 0 || J.cols() == 0) return false;
    if (mode == RankMode::Auto && J.cols() < kSparseFromColumns) return conditioning(x, blockIds) < threshold;
    equilibrate(J);
    std::optional<bool> fast;
    if (J.allFinite()) {
        profile::Scope ps(profile::ConditioningSparse);
        Eigen::SparseMatrix<double> A = J.sparseView(0.0, 0.0);
        A.makeCompressed();
        auto f = sparseFactor(A, 1e-9, 1.0);
        // A lower bound of the smallest nonzero singular value already above the threshold settles it.
        if (f->trusted && (f->k == 0 || f->sminBound / std::max(1.0, f->smaxA) >= threshold)) fast = false;
    }
    if (mode == RankMode::Check) {
        double d = conditioning(x, blockIds);
        if (fast && *fast != (d < threshold) && std::fabs(std::log10(d / threshold)) > std::log10(2.0)) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: near-singular verdict differs (conditioning %.6g)\n", d);
            std::abort();
        }
        return d < threshold;
    }
    if (fast) return *fast;
    return conditioning(x, blockIds) < threshold;
}

double System::conditioning(const std::vector<double>& x, const std::vector<int>& blockIds) const {
    Eigen::VectorXd r;
    Eigen::MatrixXd J;
    evaluate(x, blockIds, r, &J);
    if (J.rows() == 0 || J.cols() == 0) return 1.0;
    equilibrate(J);
    return conditioningOf(J);
}

void System::equilibrate(Eigen::MatrixXd& J) const {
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
}

double System::conditioningOf(const Eigen::MatrixXd& J) const {
    auto dense = [&] {
        profile::Scope ps(profile::ConditioningDense);
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
        auto sv = svd.singularValues();
        double tol = rankTolerance(sv);
        double smallest = 0;
        for (Eigen::Index i = 0; i < sv.size(); ++i)
            if (sv[i] > tol) smallest = sv[i];
        return smallest / std::max(1.0, sv.maxCoeff());
    };
    // [PERF-1] Sparse: J = Q [R1; 0] P^T, so J's nonzero singular values are those of R1 (the rank
    // rows of R). Their extremes come from power iterations on R1 R1^T (sparse, positive definite).
    auto sparse = [&]() -> double {
        if (!J.allFinite()) return dense();
        std::optional<profile::Scope> ps(std::in_place, profile::ConditioningSparse);
        Eigen::SparseMatrix<double> A = J.sparseView(0.0, 0.0);
        A.makeCompressed();
        auto f = trustedOrNull(sparseFactor(A, 1e-9, 1.0));
        if (!f) { ps.reset(); return dense(); }
        if (f->k == 0) return 0.0;
        // J's nonzero singular values are those of R1 = [R11 R12] (the rank rows of R).
        Eigen::SparseMatrix<double> R1 = f->R.topRows(f->k);
        Eigen::SparseMatrix<double> G = R1 * R1.transpose();
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt(G);
        if (ldlt.info() != Eigen::Success) { ps.reset(); return dense(); }
        double big = largestEigenvalue(f->k, [&](const Eigen::VectorXd& v) { return Eigen::VectorXd(G * v); });
        double inv = largestEigenvalue(f->k, [&](const Eigen::VectorXd& v) { return Eigen::VectorXd(ldlt.solve(v)); });
        if (!std::isfinite(inv)) { ps.reset(); return dense(); }
        double smallest = inv > 0 ? std::sqrt(1.0 / inv) : 0.0;
        return smallest / std::max(1.0, std::sqrt(std::max(big, 0.0)));
    };
    switch (rankMode()) {
    case RankMode::Dense: return dense();
    case RankMode::Sparse: return sparse();
    case RankMode::Check: {
        double d = dense(), sp = sparse();
        // Same verdict against the near-singular threshold users see, and close values otherwise.
        bool far = d > 0 && sp > 0 && std::fabs(std::log10(d / sp)) > 0.05;
        if (far && std::max(d, sp) > 1e-12) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: conditioning dense %.6g, sparse %.6g (%ldx%ld)\n", d, sp,
                         long(J.rows()), long(J.cols()));
            std::abort();
        }
        return d;
    }
    case RankMode::Auto: break;
    }
    return J.cols() >= kSparseFromColumns ? sparse() : dense();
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
    auto dense = [&] {
        profile::Scope ps(profile::NullspaceDense);
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeFullV);
        auto sv = svd.singularValues();
        double tol = rankTolerance(sv);
        int rank = 0;
        for (Eigen::Index i = 0; i < sv.size(); ++i)
            if (sv[i] > tol) ++rank;
        return Eigen::MatrixXd(svd.matrixV().rightCols(n - rank));
    };
    // [PERF-3] Sparse: J P = Q [R11 R12; 0 0], so the columns of P [-R11^-1 R12; I] span the
    // nullspace; orthonormalised (n x d with d the DOF, small). Its span is the dense one when the
    // factor is trusted (same rank); callers use only the span (row-echelon groups, row norms).
    auto sparse = [&]() -> std::optional<Eigen::MatrixXd> {
        if (!J.allFinite()) return std::nullopt;
        profile::Scope ps(profile::NullspaceSparse);
        Eigen::SparseMatrix<double> A = J.sparseView(0.0, 0.0);
        A.makeCompressed();
        auto f = trustedOrNull(sparseFactor(A, 1e-9, 1.0));
        if (!f) return std::nullopt;
        const Eigen::Index k = f->k, d = n - k;
        if (d == 0) return Eigen::MatrixXd(n, 0);
        Eigen::MatrixXd B = Eigen::MatrixXd::Zero(n, d);   // in the permuted column order
        if (k > 0) {
            Eigen::MatrixXd R12 = Eigen::MatrixXd(f->R.topRows(k).rightCols(d));
            B.topRows(k) = -Eigen::MatrixXd(f->R11.triangularView<Eigen::Upper>().solve(R12));
        }
        B.bottomRows(d).setIdentity();
        Eigen::MatrixXd N = f->qr.colsPermutation() * B;
        if (!N.allFinite()) return std::nullopt;
        Eigen::HouseholderQR<Eigen::MatrixXd> qr(N);
        return Eigen::MatrixXd(qr.householderQ() * Eigen::MatrixXd::Identity(n, d));
    };
    const RankMode mode = rankMode();
    if (mode == RankMode::Dense || (mode == RankMode::Auto && J.cols() < kSparseFromColumns)) return dense();
    auto sp = sparse();
    if (mode == RankMode::Check) {
        Eigen::MatrixXd d = dense();
        // Same subspace: equal projectors.
        if (sp && (sp->cols() != d.cols() ||
                   (*sp * sp->transpose() - d * d.transpose()).norm() > 1e-6 * std::max<double>(1.0, double(d.cols())))) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: nullspace differs (dense %ld, sparse %ld columns)\n",
                         long(d.cols()), long(sp->cols()));
            std::abort();
        }
        return d;
    }
    return sp ? *sp : dense();
}

int System::removedBy(const std::vector<double>& x, const std::vector<int>& base, int added) const {
    std::vector<int> with = base;
    with.push_back(added);
    // The added block's aux unknowns are columns too; they add freedom that its rows then remove.
    return rankAt(x, with) - rankAt(x, base) - blocks[size_t(added)].aux;
}

std::vector<int> System::redundancyOverlap(const std::vector<double>& x, const std::vector<int>& base,
                                           int added) const {
    // The constraints the added one overlaps with: going through `base` in order, each block is
    // dropped when the added block still removes `target` without it. [PERF-3] Done by bisection:
    // removedBy can only fall as the base grows, so if dropping a whole chunk keeps `target`, the
    // one-by-one pass would have dropped each of its members; otherwise the chunk is split, left
    // half first, which replays that pass's order. Same result, O(kept * log n) rank pairs.
    int target = removedBy(x, base, added);
    std::vector<int> set = base;
    std::function<void(size_t, size_t)> visit = [&](size_t lo, size_t hi) {   // [lo, hi) of `set`
        if (lo >= hi) return;
        std::vector<int> without;
        without.reserve(set.size() - (hi - lo));
        for (size_t i = 0; i < set.size(); ++i)
            if (i < lo || i >= hi) without.push_back(set[i]);
        if (removedBy(x, without, added) == target) {
            set = without;   // the whole chunk goes
            return;
        }
        if (hi - lo == 1) return;   // this one stays
        const size_t mid = lo + (hi - lo) / 2;
        const size_t before = set.size();
        visit(lo, mid);
        const size_t removed = before - set.size();   // the left half shrank by this much
        visit(mid - removed, hi - removed);
    };
    visit(0, set.size());
    if (rankMode() == RankMode::Check) {
        std::vector<int> linear = base;
        for (size_t k = 0; k < linear.size();) {
            std::vector<int> without = linear;
            without.erase(without.begin() + long(k));
            if (removedBy(x, without, added) == target) linear = without;
            else ++k;
        }
        if (linear != set) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: redundancy overlap differs (bisection %zu, one by one %zu)\n",
                         set.size(), linear.size());
            std::abort();
        }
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

namespace {
// [PERF-1] The minimum-norm least-squares solution y of A y = r.
Eigen::VectorXd minNormDense(const Eigen::MatrixXd& A, const Eigen::VectorXd& r) {
    profile::Scope ps(profile::StepDense);
    Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod(A);
    cod.setThreshold(1e-12);
    return cod.solve(r);
}

// Sparse complete orthogonal decomposition, in two QRs.
// 1. A P1 = Q1 [R11 R12; 0 0] (rank k): the least-squares solutions z = P1^T x are those of R1 z = c,
//    with R1 = [R11 R12] (k x n, full row rank) and c the first k entries of Q1^T r.
// 2. R1^T P2 = Q2 R2: then R1 = P2 R2^T Q2^T, and with w = Q2^T z the minimum-norm z has
//    R2_11^T w1 = P2^T c, w2 = 0, z = Q2 w.
// nullopt when a factor is not trusted (the dense decomposition is used instead).
std::optional<Eigen::VectorXd> minNormSparse(const Eigen::MatrixXd& A, const Eigen::VectorXd& r) {
    if (!A.allFinite() || !r.allFinite()) return std::nullopt;
    profile::Scope ps(profile::StepSparse);
    Eigen::SparseMatrix<double> As = A.sparseView(0.0, 0.0);
    As.makeCompressed();
    // The dense decomposition's threshold: 1e-12 relative to the largest pivot.
    auto f1 = trustedOrNull(sparseFactor(As, 1e-12, 0.0));
    if (!f1) return std::nullopt;
    const Eigen::Index k = f1->k;
    if (k == 0) return Eigen::VectorXd(Eigen::VectorXd::Zero(A.cols()));
    Eigen::VectorXd qtr = f1->qr.matrixQ().transpose() * r;
    Eigen::VectorXd c = qtr.head(k);
    if (k == A.cols()) {
        // Full column rank: the least-squares solution is unique, R11 z = c.
        Eigen::VectorXd z = f1->R11.triangularView<Eigen::Upper>().solve(c);
        Eigen::VectorXd x = f1->qr.colsPermutation() * z;
        if (!x.allFinite()) return std::nullopt;
        return x;
    }
    Eigen::SparseMatrix<double> R1t = Eigen::SparseMatrix<double>(f1->R.topRows(k).transpose());
    R1t.makeCompressed();
    auto f2 = trustedOrNull(sparseFactor(R1t, 1e-12, 0.0));
    if (!f2 || f2->k != k) return std::nullopt;
    Eigen::VectorXd pc = f2->qr.colsPermutation().transpose() * c;
    Eigen::VectorXd w = Eigen::VectorXd::Zero(A.cols());
    w.head(k) = f2->R11.transpose().triangularView<Eigen::Lower>().solve(pc);
    Eigen::VectorXd z = f2->qr.matrixQ() * w;
    Eigen::VectorXd x = f1->qr.colsPermutation() * z;
    if (!x.allFinite()) return std::nullopt;
    return x;
}

Eigen::VectorXd minNormStepReduced(const Eigen::MatrixXd& A, const Eigen::VectorXd& r);

// Zero columns (frozen unknowns: scale 0) get 0 in the minimum-norm solution; they are left out of
// the factorisation, which also keeps it from being rank deficient for that reason alone. Exact.
Eigen::VectorXd minNormStep(const Eigen::MatrixXd& A, const Eigen::VectorXd& r) {
    std::vector<Eigen::Index> live;
    for (Eigen::Index j = 0; j < A.cols(); ++j)
        if (A.col(j).cwiseAbs().maxCoeff() != 0.0 || !A.col(j).allFinite()) live.push_back(j);
    Eigen::VectorXd y = Eigen::VectorXd::Zero(A.cols());
    if (live.empty()) return y;
    if (Eigen::Index(live.size()) == A.cols()) return minNormStepReduced(A, r);
    Eigen::MatrixXd Ar(A.rows(), Eigen::Index(live.size()));
    for (size_t c = 0; c < live.size(); ++c) Ar.col(Eigen::Index(c)) = A.col(live[c]);
    Eigen::VectorXd yr = minNormStepReduced(Ar, r);
    for (size_t c = 0; c < live.size(); ++c) y[live[c]] = yr[Eigen::Index(c)];
    return y;
}

Eigen::VectorXd minNormStepReduced(const Eigen::MatrixXd& A, const Eigen::VectorXd& r) {
    if (A.rows() == 0 || A.cols() == 0) return Eigen::VectorXd::Zero(A.cols());
    const RankMode mode = rankMode();
    if (mode == RankMode::Dense || (mode == RankMode::Auto && A.cols() < kSparseFromColumns)) return minNormDense(A, r);
    auto sp = minNormSparse(A, r);
    if (mode == RankMode::Check) {
        Eigen::VectorXd d = minNormDense(A, r);
        // The minimum-norm least-squares solution is unique. No sparse result means it was not
        // trusted: the dense step is used, which is the same answer (counted: ROBOTCAD_PROFILE).
        if (sp && (*sp - d).norm() > 1e-6 * std::max(1.0, d.norm())) {
            if (const char* dump = std::getenv("ROBOTCAD_RANK_DUMP")) {
                if (FILE* f = std::fopen(dump, "w")) {
                    std::fprintf(f, "%ld %ld\n", long(A.rows()), long(A.cols()));
                    for (Eigen::Index i = 0; i < A.rows(); ++i) {
                        for (Eigen::Index j = 0; j < A.cols(); ++j) std::fprintf(f, "%.17g ", A(i, j));
                        std::fprintf(f, "%.17g\n", r[i]);
                    }
                    std::fclose(f);
                }
            }
            std::fprintf(stderr, "ROBOTCAD_RANK=check: min-norm step differs: dense |y| %.6g, sparse %s (%ldx%ld)\n",
                         d.norm(), sp ? std::to_string((*sp - d).norm()).c_str() : "failed", long(A.rows()), long(A.cols()));
            std::abort();
        }
        return d;
    }
    return sp ? *sp : minNormDense(A, r);
}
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
        profile::add(profile::NewtonIterations);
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
        Eigen::VectorXd dx = -(scale.asDiagonal() * minNormStep(J * scale.asDiagonal(), r));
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
