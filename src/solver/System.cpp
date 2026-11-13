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
#include <map>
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
    std::vector<double> vals, scratch;
    std::vector<std::pair<int, double>> terms;
    graph.evaluate(x, vals);
    Eigen::Index i = 0;
    for (int b : blockIds) {
        for (int node : blocks[size_t(b)].rows) {
            r[i] = vals[size_t(node)];
            if (J) {
                // [PERF-7] Only the nodes this row depends on; same sums in the same order.
                graph.gradientTerms(node, vals, scratch, terms);
                for (auto [j, d] : terms) (*J)(i, Eigen::Index(j)) += d;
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

std::unique_ptr<SparseFactor> sparseFactor(const Eigen::SparseMatrix<double>& A, double relTol, double floor,
                                           double tolAbs = -1) {
    auto f = std::make_unique<SparseFactor>();
    if (!allFinite(A)) return f;
    const double smaxA = std::sqrt(largestEigenvalue(A.cols(), [&](const Eigen::VectorXd& v) {
        return Eigen::VectorXd(A.transpose() * (A * v));
    }));
    if (!std::isfinite(smaxA)) return f;
    f->smaxA = smaxA;
    f->tol = tolAbs >= 0 ? tolAbs : relTol * std::max(floor, smaxA);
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

// [PERF-5] Independent pieces. After permuting rows and columns, J is block diagonal with one block
// per connected component of its row/column graph (by its actual nonzeros): a sketch inside one
// instance, one leg of a robot. Rank, nullspace, singular values and the minimum-norm step all
// split exactly over the blocks, provided each block uses the tolerance of the whole matrix (its
// largest singular value, or largest column norm, over all blocks). Small blocks use the dense
// SVD / COD (exact); large ones the trusted sparse factor, falling back to dense for that block.
struct Piece {
    std::vector<Eigen::Index> rows, cols;   // ascending; a zero column is a piece without rows
};

std::vector<Piece> piecesOf(const Eigen::MatrixXd& J) {
    const Eigen::Index m = J.rows(), n = J.cols();
    std::vector<Eigen::Index> parent(size_t(m + n));
    std::iota(parent.begin(), parent.end(), Eigen::Index(0));
    std::function<Eigen::Index(Eigen::Index)> find = [&](Eigen::Index a) {
        while (parent[size_t(a)] != a) a = parent[size_t(a)] = parent[size_t(parent[size_t(a)])];
        return a;
    };
    std::vector<char> rowUsed(size_t(m), 0);
    for (Eigen::Index j = 0; j < n; ++j)
        for (Eigen::Index i = 0; i < m; ++i)
            if (J(i, j) != 0.0) {
                rowUsed[size_t(i)] = 1;
                Eigen::Index a = find(i), b = find(m + j);
                if (a != b) parent[size_t(std::max(a, b))] = std::min(a, b);
            }
    std::map<Eigen::Index, size_t> index;   // root -> piece, in order of first column
    std::vector<Piece> out;
    for (Eigen::Index j = 0; j < n; ++j) {
        auto [it, fresh] = index.emplace(find(m + j), out.size());
        if (fresh) out.emplace_back();
        out[it->second].cols.push_back(j);
    }
    for (Eigen::Index i = 0; i < m; ++i)
        if (rowUsed[size_t(i)]) out[index.at(find(i))].rows.push_back(i);
    return out;
}

// Pieces from this many columns on use the sparse factor (check mode: small, to exercise it).
Eigen::Index sparseFrom() {
    switch (rankMode()) {
    case RankMode::Sparse: return 0;
    case RankMode::Check: return 6;
    default: return kSparseFromColumns;
    }
}

double sigmaMaxEstimate(const Eigen::SparseMatrix<double>& A) {
    return std::sqrt(largestEigenvalue(A.cols(), [&](const Eigen::VectorXd& v) { return Eigen::VectorXd(A.transpose() * (A * v)); }));
}

Eigen::SparseMatrix<double> sparseOf(const Eigen::MatrixXd& B) {
    Eigen::SparseMatrix<double> A = B.sparseView(0.0, 0.0);
    A.makeCompressed();
    return A;
}

int rankDecomposed(const Eigen::MatrixXd& J) {
    auto pieces = piecesOf(J);
    std::vector<Eigen::VectorXd> sv(pieces.size());
    double smax = 0;
    for (size_t i = 0; i < pieces.size(); ++i) {
        const auto& p = pieces[i];
        if (p.rows.empty()) continue;
        Eigen::MatrixXd B = J(p.rows, p.cols);
        if (Eigen::Index(p.cols.size()) < sparseFrom()) {
            sv[i] = Eigen::JacobiSVD<Eigen::MatrixXd>(B).singularValues();
            if (sv[i].size()) smax = std::max(smax, sv[i][0]);
        } else {
            smax = std::max(smax, sigmaMaxEstimate(sparseOf(B)));
        }
    }
    const double tol = 1e-9 * std::max(1.0, smax);   // System::rankTolerance of the whole matrix
    int rank = 0;
    for (size_t i = 0; i < pieces.size(); ++i) {
        const auto& p = pieces[i];
        if (p.rows.empty()) continue;
        if (Eigen::Index(p.cols.size()) < sparseFrom()) {
            for (Eigen::Index k = 0; k < sv[i].size(); ++k) rank += sv[i][k] > tol ? 1 : 0;
            continue;
        }
        Eigen::MatrixXd B = J(p.rows, p.cols);
        auto f = B.allFinite() ? trustedOrNull(sparseFactor(sparseOf(B), 0, 0, tol)) : nullptr;
        if (f) { rank += int(f->k); continue; }
        Eigen::VectorXd s = Eigen::JacobiSVD<Eigen::MatrixXd>(B).singularValues();
        for (Eigen::Index k = 0; k < s.size(); ++k) rank += s[k] > tol ? 1 : 0;
    }
    return rank;
}

int rankOf(const Eigen::MatrixXd& J) {
    if (J.rows() == 0 || J.cols() == 0) return 0;
    if (rankMode() != RankMode::Dense && J.allFinite()) {
        int d = 0;
        {
            profile::Scope ps(profile::RankSparse);
            d = rankDecomposed(J);
        }
        if (rankMode() == RankMode::Check) {
            int dense = rankDense(J);
            if (dense != d) {
                std::fprintf(stderr, "ROBOTCAD_RANK=check: dense rank %d, by pieces %d for a %ldx%ld Jacobian\n", dense,
                             d, long(J.rows()), long(J.cols()));
                std::abort();
            }
        }
        return d;
    }
    return rankDense(J);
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
    return conditioning(x, blockIds) < threshold;   // by pieces: cheap and exact [PERF-5]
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
    (void)sparse;
    if (rankMode() == RankMode::Dense || !J.allFinite()) return dense();
    // [PERF-5] By pieces: the singular values of J are those of its pieces together.
    double byPieces;
    {
        profile::Scope ps(profile::ConditioningSparse);
        auto pieces = piecesOf(J);
        struct Info { Eigen::VectorXd sv; bool sparse = false; double smax = 0; };
        std::vector<Info> info(pieces.size());
        double smax = 0;
        for (size_t i = 0; i < pieces.size(); ++i) {
            const auto& p = pieces[i];
            if (p.rows.empty()) continue;
            Eigen::MatrixXd B = J(p.rows, p.cols);
            if (Eigen::Index(p.cols.size()) < sparseFrom()) {
                info[i].sv = Eigen::JacobiSVD<Eigen::MatrixXd>(B).singularValues();
                if (info[i].sv.size()) smax = std::max(smax, info[i].sv[0]);
            } else {
                info[i].sparse = true;
                info[i].smax = sigmaMaxEstimate(sparseOf(B));
                smax = std::max(smax, info[i].smax);
            }
        }
        const double tol = 1e-9 * std::max(1.0, smax);
        double smallest = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < pieces.size(); ++i) {
            const auto& p = pieces[i];
            if (p.rows.empty()) continue;
            Eigen::VectorXd sv = info[i].sv;
            if (info[i].sparse) {
                // Smallest nonzero singular value of a large piece: from its trusted factor's R1.
                Eigen::MatrixXd B = J(p.rows, p.cols);
                auto f = trustedOrNull(sparseFactor(sparseOf(B), 0, 0, tol));
                bool done = false;
                if (f && f->k > 0) {
                    Eigen::SparseMatrix<double> R1 = f->R.topRows(f->k);
                    Eigen::SparseMatrix<double> G = R1 * R1.transpose();
                    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt(G);
                    if (ldlt.info() == Eigen::Success) {
                        double inv = largestEigenvalue(f->k, [&](const Eigen::VectorXd& v) { return Eigen::VectorXd(ldlt.solve(v)); });
                        if (std::isfinite(inv) && inv > 0) { smallest = std::min(smallest, std::sqrt(1.0 / inv)); done = true; }
                    }
                } else if (f) {
                    done = true;   // rank 0: nothing above the tolerance
                }
                if (done) continue;
                sv = Eigen::JacobiSVD<Eigen::MatrixXd>(B).singularValues();
            }
            for (Eigen::Index k = 0; k < sv.size(); ++k)
                if (sv[k] > tol) smallest = std::min(smallest, sv[k]);
        }
        byPieces = std::isfinite(smallest) ? smallest / std::max(1.0, smax) : 0.0;
    }
    if (rankMode() == RankMode::Check) {
        double d = dense();
        bool far = d > 0 && byPieces > 0 && std::fabs(std::log10(d / byPieces)) > 0.05;
        if ((far && std::max(d, byPieces) > 1e-12) || ((d == 0) != (byPieces == 0))) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: conditioning dense %.6g, by pieces %.6g (%ldx%ld)\n", d, byPieces,
                         long(J.rows()), long(J.cols()));
            std::abort();
        }
        return d;
    }
    return byPieces;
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
    (void)sparse;
    if (rankMode() == RankMode::Dense || !J.allFinite()) return dense();
    // [PERF-5] By pieces: a basis of each piece's nullspace, placed in its columns; a column no
    // equation touches is free on its own. Pieces are orthogonal, so the whole basis is orthonormal.
    Eigen::MatrixXd byPieces;
    {
        profile::Scope ps(profile::NullspaceSparse);
        auto pieces = piecesOf(J);
        double smax = 0;
        std::vector<Eigen::VectorXd> sv(pieces.size());
        for (size_t i = 0; i < pieces.size(); ++i) {
            const auto& p = pieces[i];
            if (p.rows.empty()) continue;
            Eigen::MatrixXd B = J(p.rows, p.cols);
            if (Eigen::Index(p.cols.size()) < sparseFrom()) {
                sv[i] = Eigen::JacobiSVD<Eigen::MatrixXd>(B).singularValues();
                if (sv[i].size()) smax = std::max(smax, sv[i][0]);
            } else {
                smax = std::max(smax, sigmaMaxEstimate(sparseOf(B)));
            }
        }
        const double tol = 1e-9 * std::max(1.0, smax);
        std::vector<Eigen::MatrixXd> parts(pieces.size());
        Eigen::Index total = 0;
        for (size_t i = 0; i < pieces.size(); ++i) {
            const auto& p = pieces[i];
            const Eigen::Index c = Eigen::Index(p.cols.size());
            if (p.rows.empty()) { parts[i] = Eigen::MatrixXd::Identity(c, c); total += c; continue; }
            Eigen::MatrixXd B = J(p.rows, p.cols);
            bool done = false;
            if (c >= sparseFrom()) {
                if (auto f = trustedOrNull(sparseFactor(sparseOf(B), 0, 0, tol))) {
                    const Eigen::Index k = f->k, d = c - k;
                    Eigen::MatrixXd Bn = Eigen::MatrixXd::Zero(c, d);
                    if (d > 0) {
                        if (k > 0) {
                            Eigen::MatrixXd R12 = Eigen::MatrixXd(f->R.topRows(k).rightCols(d));
                            Bn.topRows(k) = -Eigen::MatrixXd(f->R11.triangularView<Eigen::Upper>().solve(R12));
                        }
                        Bn.bottomRows(d).setIdentity();
                        Eigen::MatrixXd N = f->qr.colsPermutation() * Bn;
                        if (N.allFinite()) {
                            Eigen::HouseholderQR<Eigen::MatrixXd> qr(N);
                            parts[i] = qr.householderQ() * Eigen::MatrixXd::Identity(c, d);
                            done = true;
                        }
                    } else {
                        parts[i] = Eigen::MatrixXd(c, 0);
                        done = true;
                    }
                }
            }
            if (!done) {
                Eigen::JacobiSVD<Eigen::MatrixXd> svd(B, Eigen::ComputeFullV);
                Eigen::Index k = 0;
                for (Eigen::Index q = 0; q < svd.singularValues().size(); ++q) k += svd.singularValues()[q] > tol ? 1 : 0;
                parts[i] = svd.matrixV().rightCols(c - k);
            }
            total += parts[i].cols();
        }
        byPieces = Eigen::MatrixXd::Zero(n, total);
        Eigen::Index col = 0;
        for (size_t i = 0; i < pieces.size(); ++i) {
            for (Eigen::Index q = 0; q < parts[i].cols(); ++q, ++col)
                for (size_t r = 0; r < pieces[i].cols.size(); ++r) byPieces(pieces[i].cols[r], col) = parts[i](Eigen::Index(r), q);
        }
    }
    if (rankMode() == RankMode::Check) {
        Eigen::MatrixXd d = dense();
        if (byPieces.cols() != d.cols() ||
            (byPieces * byPieces.transpose() - d * d.transpose()).norm() > 1e-6 * std::max<double>(1.0, double(d.cols()))) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: nullspace differs (dense %ld, by pieces %ld columns)\n",
                         long(d.cols()), long(byPieces.cols()));
            std::abort();
        }
        return d;
    }
    return byPieces;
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
std::optional<Eigen::VectorXd> minNormSparse(const Eigen::MatrixXd& A, const Eigen::VectorXd& r, double tolAbs = -1) {
    if (!A.allFinite() || !r.allFinite()) return std::nullopt;
    profile::Scope ps(profile::StepSparse);
    Eigen::SparseMatrix<double> As = A.sparseView(0.0, 0.0);
    As.makeCompressed();
    // The dense decomposition's threshold: 1e-12 relative to the largest pivot.
    auto f1 = trustedOrNull(sparseFactor(As, 1e-12, 0.0, tolAbs));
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
    auto f2 = trustedOrNull(sparseFactor(R1t, 1e-12, 0.0, tolAbs));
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

// [PERF-5] The dense decomposition's threshold, taken relative to `maxPivot` (the largest column
// norm of the whole matrix) rather than to this block's own.
Eigen::VectorXd minNormDenseAt(const Eigen::MatrixXd& B, const Eigen::VectorXd& r, double maxPivot) {
    profile::Scope ps(profile::StepDense);
    double own = 0;
    for (Eigen::Index j = 0; j < B.cols(); ++j) own = std::max(own, B.col(j).norm());
    Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod;
    cod.setThreshold(own > 0 ? 1e-12 * maxPivot / own : 1e-12);
    cod.compute(B);
    return cod.solve(r);
}

Eigen::VectorXd minNormStepReduced(const Eigen::MatrixXd& A, const Eigen::VectorXd& r) {
    if (A.rows() == 0 || A.cols() == 0) return Eigen::VectorXd::Zero(A.cols());
    if (rankMode() == RankMode::Dense || !A.allFinite() || !r.allFinite()) return minNormDense(A, r);
    // By pieces: the least-squares problem splits over the blocks (rows and columns disjoint), and
    // each block's minimum-norm solution is the corresponding part of the whole one.
    Eigen::VectorXd y = Eigen::VectorXd::Zero(A.cols());
    {
        profile::Scope ps(profile::StepSparse);
        double maxPivot = 0;
        for (Eigen::Index j = 0; j < A.cols(); ++j) maxPivot = std::max(maxPivot, A.col(j).norm());
        for (const auto& p : piecesOf(A)) {
            if (p.rows.empty()) continue;   // a column no equation touches stays 0
            Eigen::MatrixXd B = A(p.rows, p.cols);
            Eigen::VectorXd rb = r(p.rows);
            std::optional<Eigen::VectorXd> yb;
            if (Eigen::Index(p.cols.size()) >= sparseFrom()) yb = minNormSparse(B, rb, 1e-12 * maxPivot);
            if (!yb) yb = minNormDenseAt(B, rb, maxPivot);
            for (size_t c = 0; c < p.cols.size(); ++c) y[p.cols[c]] = (*yb)[Eigen::Index(c)];
        }
    }
    if (rankMode() == RankMode::Check) {
        Eigen::VectorXd d = minNormDense(A, r);
        if ((y - d).norm() > 1e-6 * std::max(1.0, d.norm())) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: min-norm step differs: dense |y| %.6g, by pieces |y| %.6g (%ldx%ld)\n",
                         d.norm(), y.norm(), long(A.rows()), long(A.cols()));
            std::abort();
        }
        return d;
    }
    return y;
}
} // namespace

namespace {
// [PERF-7] The minimum-norm least-squares step from a sparse matrix: pieces found from its nonzeros,
// each solved as in minNormStepReduced (same tolerance rule), without ever forming the dense matrix.
Eigen::VectorXd minNormStepSparse(const Eigen::SparseMatrix<double>& A, const Eigen::VectorXd& r) {
    const Eigen::Index m = A.rows(), n = A.cols();
    bool finite = r.allFinite();
    for (Eigen::Index k = 0; k < A.nonZeros() && finite; ++k) finite = std::isfinite(A.valuePtr()[k]);
    if (rankMode() == RankMode::Dense || !finite) return minNormStep(Eigen::MatrixXd(A), r);
    Eigen::VectorXd y = Eigen::VectorXd::Zero(n);
    {
        profile::Scope ps(profile::StepSparse);
        std::vector<Eigen::Index> parent(size_t(m + n));
        std::iota(parent.begin(), parent.end(), Eigen::Index(0));
        auto find = [&](Eigen::Index a) {
            while (parent[size_t(a)] != a) a = parent[size_t(a)] = parent[size_t(parent[size_t(a)])];
            return a;
        };
        double maxPivot = 0;
        for (Eigen::Index j = 0; j < n; ++j) {
            maxPivot = std::max(maxPivot, A.col(j).norm());
            for (Eigen::SparseMatrix<double>::InnerIterator it(A, j); it; ++it) {
                Eigen::Index a = find(it.row()), b = find(m + j);
                if (a != b) parent[size_t(std::max(a, b))] = std::min(a, b);
            }
        }
        std::map<Eigen::Index, size_t> index;
        std::vector<Piece> pieces;
        std::vector<char> rowUsed(size_t(m), 0);
        for (Eigen::Index j = 0; j < n; ++j) {
            if (A.col(j).nonZeros() == 0) continue;   // stays 0
            auto [it, fresh] = index.emplace(find(m + j), pieces.size());
            if (fresh) pieces.emplace_back();
            pieces[it->second].cols.push_back(j);
            for (Eigen::SparseMatrix<double>::InnerIterator e(A, j); e; ++e) rowUsed[size_t(e.row())] = 1;
        }
        for (Eigen::Index i = 0; i < m; ++i)
            if (rowUsed[size_t(i)]) pieces[index.at(find(i))].rows.push_back(i);
        std::vector<Eigen::Index> local(size_t(m), -1);
        for (const auto& p : pieces) {
            for (size_t k = 0; k < p.rows.size(); ++k) local[size_t(p.rows[k])] = Eigen::Index(k);
            Eigen::MatrixXd B = Eigen::MatrixXd::Zero(Eigen::Index(p.rows.size()), Eigen::Index(p.cols.size()));
            for (size_t c = 0; c < p.cols.size(); ++c)
                for (Eigen::SparseMatrix<double>::InnerIterator e(A, p.cols[c]); e; ++e) B(local[size_t(e.row())], Eigen::Index(c)) = e.value();
            Eigen::VectorXd rb = r(p.rows);
            std::optional<Eigen::VectorXd> yb;
            if (Eigen::Index(p.cols.size()) >= sparseFrom()) yb = minNormSparse(B, rb, 1e-12 * maxPivot);
            if (!yb) yb = minNormDenseAt(B, rb, maxPivot);
            for (size_t c = 0; c < p.cols.size(); ++c) y[p.cols[c]] = (*yb)[Eigen::Index(c)];
        }
    }
    if (rankMode() == RankMode::Check) {
        Eigen::VectorXd d = minNormDense(Eigen::MatrixXd(A), r);
        if ((y - d).norm() > 1e-6 * std::max(1.0, d.norm())) {
            std::fprintf(stderr, "ROBOTCAD_RANK=check: sparse-assembled step differs: dense |y| %.6g, here %.6g\n", d.norm(), y.norm());
            std::abort();
        }
        return d;
    }
    return y;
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
        std::optional<profile::Scope> jacScope(std::in_place, profile::SolveJacobian);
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
        // [PERF-7] The scaled Jacobian, assembled sparse: each row from its own cone, summed per
        // unknown in the full sweep's order, merged columns added in ascending unknown order, then
        // scaled; frozen (zero-scale) columns are left out (they get 0 in the step).
        graph.evaluate(x, vals);
        std::vector<Eigen::Triplet<double>> trip;
        std::vector<std::pair<int, double>> terms;
        std::vector<int> touched;
        std::vector<double> acc(size_t(nc), 0.0);
        std::vector<int> accCols;
        for (Eigen::Index i = 0; i < m; ++i) {
            graph.gradientTerms(rowNodes[size_t(i)], vals, scratch, terms);
            touched.clear();
            for (auto [j, d] : terms) {
                if (row[size_t(j)] == 0.0) touched.push_back(j);
                row[size_t(j)] += d;
            }
            std::sort(touched.begin(), touched.end());
            touched.erase(std::unique(touched.begin(), touched.end()), touched.end());
            accCols.clear();
            for (int j : touched) {
                if (row[size_t(j)] != 0.0) {
                    const int c = colOf[size_t(j)];
                    if (acc[size_t(c)] == 0.0) accCols.push_back(c);
                    acc[size_t(c)] += row[size_t(j)];
                }
                row[size_t(j)] = 0.0;
            }
            for (auto [j, d] : terms) row[size_t(j)] = 0.0;
            std::sort(accCols.begin(), accCols.end());
            accCols.erase(std::unique(accCols.begin(), accCols.end()), accCols.end());
            for (int c : accCols) {
                const double v = acc[size_t(c)] * scale[c];
                if (v != 0.0) trip.emplace_back(int(i), c, v);
                acc[size_t(c)] = 0.0;
            }
        }
        Eigen::SparseMatrix<double> As(m, nc);
        As.setFromTriplets(trip.begin(), trip.end());
        As.makeCompressed();
        Eigen::VectorXd dx = -(scale.asDiagonal() * minNormStepSparse(As, r));
        if (!dx.allFinite()) break;
        jacScope.reset();
        profile::Scope lsScope(profile::SolveLineSearch);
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
