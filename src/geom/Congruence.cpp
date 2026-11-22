#include "geom/Congruence.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace rc::geom {

SolidMesh solidMesh(const Mesh& m) {
    SolidMesh s;
    s.vertices.reserve(m.positions.size() / 3);
    for (size_t i = 0; i + 2 < m.positions.size(); i += 3) s.vertices.push_back({m.positions[i], m.positions[i + 1], m.positions[i + 2]});
    s.triangles.reserve(m.indices.size() / 3);
    for (size_t t = 0; t + 2 < m.indices.size(); t += 3) s.triangles.push_back({m.indices[t], m.indices[t + 1], m.indices[t + 2]});
    return s;
}

ShapeFrame shapeFrame(const SolidMesh& m) {
    ShapeFrame f;
    auto vert = [&](unsigned i) {
        const auto& v = m.vertices[i];
        return Eigen::Vector3d(v[0], v[1], v[2]);
    };
    double vol = 0;
    Eigen::Vector3d first = Eigen::Vector3d::Zero();
    Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
    // Tetrahedra from the origin over each triangle (signed): volume, first and second moments.
    for (auto& t : m.triangles) {
        if (t[0] >= m.vertices.size() || t[1] >= m.vertices.size() || t[2] >= m.vertices.size()) return f;
        const Eigen::Vector3d a = vert(t[0]), b = vert(t[1]), c = vert(t[2]);
        const double v = a.dot(b.cross(c)) / 6;
        const Eigen::Vector3d sum = a + b + c;
        vol += v;
        first += v * sum / 4;
        second += v / 20 * (a * a.transpose() + b * b.transpose() + c * c.transpose() + sum * sum.transpose());
    }
    if (std::abs(vol) < 1e-12) return f;
    f.volume = std::abs(vol);
    f.centre = first / vol;
    const Eigen::Matrix3d cov = second / vol - f.centre * f.centre.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    if (es.info() != Eigen::Success) return f;
    const Eigen::Vector3d ev = es.eigenvalues();   // ascending
    const double scale = std::max(std::abs(ev[2]), 1e-12);
    f.degenerate = (ev[1] - ev[0]) < 1e-4 * scale || (ev[2] - ev[1]) < 1e-4 * scale;
    f.axes = es.eigenvectors();
    if (f.axes.determinant() < 0) f.axes.col(2) = -f.axes.col(2);
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e300), hi = Eigen::Vector3d::Constant(-1e300);
    for (auto& v : m.vertices) {
        const Eigen::Vector3d p(v[0], v[1], v[2]);
        lo = lo.cwiseMin(p), hi = hi.cwiseMax(p);
    }
    f.size = (hi - lo).norm();
    f.ok = true;
    return f;
}

std::optional<bool> congruent(const SolidMesh& ma, const ShapeFrame& a, const SolidMesh& mb, const ShapeFrame& b) {
    if (!a.ok || !b.ok || a.degenerate || b.degenerate) return std::nullopt;
    if (ma.vertices.size() != mb.vertices.size()) return std::nullopt;
    const double tol = 1e-4 * std::max(a.size, b.size) + 1e-6;
    if (std::abs(a.volume - b.volume) > 1e-3 * std::max(a.volume, b.volume)) return false;
    // B's vertices in its principal frame, hashed on a grid of cells `tol` wide.
    using Cell = std::array<long long, 3>;
    auto cell = [&](const Eigen::Vector3d& p) {
        return Cell{(long long)std::floor(p.x() / tol), (long long)std::floor(p.y() / tol), (long long)std::floor(p.z() / tol)};
    };
    auto hash = [](const Cell& c) { return size_t(c[0] * 73856093LL ^ c[1] * 19349663LL ^ c[2] * 83492791LL); };
    std::unordered_multimap<size_t, Eigen::Vector3d> grid;
    grid.reserve(mb.vertices.size());
    for (auto& v : mb.vertices) {
        const Eigen::Vector3d q = b.axes.transpose() * (Eigen::Vector3d(v[0], v[1], v[2]) - b.centre);
        grid.emplace(hash(cell(q)), q);
    }
    std::vector<Eigen::Vector3d> pa;
    pa.reserve(ma.vertices.size());
    for (auto& v : ma.vertices) pa.push_back(a.axes.transpose() * (Eigen::Vector3d(v[0], v[1], v[2]) - a.centre));
    // The axes' signs: the four sign changes that keep the map a rotation.
    for (const auto& s : {Eigen::Vector3d(1, 1, 1), Eigen::Vector3d(1, -1, -1), Eigen::Vector3d(-1, 1, -1), Eigen::Vector3d(-1, -1, 1)}) {
        bool all = true;
        for (auto& p0 : pa) {
            const Eigen::Vector3d p = s.cwiseProduct(p0);
            const Cell c = cell(p);
            bool found = false;
            for (int dx = -1; dx <= 1 && !found; ++dx)
                for (int dy = -1; dy <= 1 && !found; ++dy)
                    for (int dz = -1; dz <= 1 && !found; ++dz) {
                        auto [lo, hi] = grid.equal_range(hash({c[0] + dx, c[1] + dy, c[2] + dz}));
                        for (auto it = lo; it != hi; ++it)
                            if ((it->second - p).squaredNorm() <= tol * tol) {
                                found = true;
                                break;
                            }
                    }
            if (!found) {
                all = false;
                break;
            }
        }
        if (all) return true;
    }
    return false;
}

} // namespace rc::geom
