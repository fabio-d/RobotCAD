// [BOM-10] Whether two solids' meshes are the same shape up to a rotation and a move (not a reflection): each is put
// in its principal frame (centroid, inertia axes) and one of the proper rotations between the frames must lay every
// vertex of one onto a vertex of the other. Meshes of one shape made the same way match exactly; a mirror image needs
// an improper map and does not. Used to tell a part from its mirror image (the BOM) and a printed part from a copy
// that has changed since it was sliced (As printed, the mass).
#pragma once

#include "geom/Build.h"

#include <Eigen/Dense>

#include <array>
#include <optional>
#include <vector>

namespace rc::geom {

struct SolidMesh {
    std::vector<std::array<float, 3>> vertices;
    std::vector<std::array<unsigned, 3>> triangles;
};
SolidMesh solidMesh(const Mesh& m);

struct ShapeFrame {
    bool ok = false;
    bool degenerate = false;                               // two principal moments (nearly) equal: axes not defined
    double volume = 0;
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();   // columns, right-handed
    double size = 0;                                       // box diagonal (for the tolerance)
};
ShapeFrame shapeFrame(const SolidMesh& m);

// true / false; nullopt when it cannot tell (no frame, axes not defined, different vertex counts).
std::optional<bool> congruent(const SolidMesh& a, const ShapeFrame& fa, const SolidMesh& b, const ShapeFrame& fb);

} // namespace rc::geom
