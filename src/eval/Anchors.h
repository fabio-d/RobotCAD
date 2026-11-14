// Analytic and derived anchors [ANC-2, ANC-3]: computed from dimensions and
// sketch entities without building any solid, so they survive fusing.
//
// Anchors are built as expressions in the solver graph (SymPlacement), so that
// mates between anchors are differentiable; Placement is the numeric value.
//
// Anchor vocabulary (definition text, parsed by the expression parser):
//   origin                          the Component's own frame
//   F.xy  F.xz  F.yz                planes of a frame F (normals +Z, -Y, +X)
//   F.x   F.y   F.z                 axes of a frame F
//   F.origin                        the point of a frame, axis or plane F
//   <anchor name>                   another anchor of this Component
//   <instance>.<exposed anchor>     an anchor a child instance exposes (in this frame)
//   <sketch>.<entity>.<point>       a sketch point, on its sketch plane
//   offset(P, d)                    plane P moved by d along its normal
//   translate(F, dx, dy, dz)        frame F moved along its own axes
//   rotate(F, x|y|z, angle)         frame F turned about one of its own axes
//   frame_at(point, F)              a frame at a point with the orientation of F
//   axis_through(point, A)          an axis through a point, parallel to axis A
//   midpoint(p, q)                  the point halfway between two points
//   cylinder(A, r)                  the cylindrical surface of radius r about axis A
//   sphere(p, r)                    the spherical surface of radius r about point p
//   mirror(A, P)                    the mirror image of anchor A about plane P [MIR-2c]; a mirrored
//                                   frame is left-handed (and mirroring it again makes it ordinary)
//
// [MIR-2] An anchor of a mirrored instance, seen from its parent, is the mirror image of the anchor
// in the child: its frames are left-handed ("mirrored frames"). Nothing flips an axis to repair them.
#pragma once

#include "eval/ComponentSystem.h"

#include <Eigen/Dense>
#include <map>
#include <set>
#include <string>

namespace rc::eval {

struct Placement {
    std::string type = "frame";      // point | axis | plane | frame | surface
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Vector3d x = Eigen::Vector3d::UnitX();
    Eigen::Vector3d y = Eigen::Vector3d::UnitY();
    Eigen::Vector3d z = Eigen::Vector3d::UnitZ(); // axis direction, plane normal
    std::string surface;             // surface: cylinder | sphere
    double radius = 0.0;             // surface radius
    bool mirrored = false;           // [MIR-2] a left-handed (mirrored) frame
    Eigen::Vector3d toWorld(double u, double v) const { return origin + u * x + v * y; }
};

// A 3-vector of graph values.
struct V3 {
    ad::Var x, y, z;
    ad::Var operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
};
V3 operator+(const V3& a, const V3& b);
V3 operator-(const V3& a, const V3& b);
V3 operator*(const V3& a, ad::Var s);
V3 operator*(const V3& a, double s);
ad::Var dot(const V3& a, const V3& b);
V3 cross(const V3& a, const V3& b);

struct SymPlacement {
    std::string type = "frame";
    bool mirrored = false;           // [MIR-2] a left-handed frame
    V3 o, x, y, z;
    std::string surface;
    ad::Var radius;
};

class AnchorEvaluator {
public:
    explicit AnchorEvaluator(ComponentSystem& cs);
    // Evaluates a definition or a name. Throws Rejection naming the anchor.
    Placement evaluate(const std::string& definition, const std::string& what);
    Placement anchor(const std::string& name);
    // The plane a sketch lies on [SK-1].
    Placement sketchPlane(const std::string& sketch);
    // All declared anchors of the Component (present ones).
    std::map<std::string, Placement> all();
    // An anchor this Component exposes, in its own frame [EXP-*].
    Placement exposed(const std::string& publicName);

    // Graph versions, in this Component's frame.
    SymPlacement symEvaluate(const std::string& definition, const std::string& what);
    SymPlacement symAnchor(const std::string& name);
    SymPlacement symSketchPlane(const std::string& sketch);
    // An exposed anchor in this Component's frame; nullopt with `why` if not usable.
    std::optional<SymPlacement> symExposed(const std::string& publicName, std::string* why);

    Placement numeric(const SymPlacement& p) const;
    ComponentSystem& system() { return cs_; }

private:
    SymPlacement eval(const expr::NodePtr& n, const std::string& what);
    SymPlacement nameRef(const std::string& path, const std::string& what);
    std::optional<SymPlacement> accessor(const SymPlacement& f, const std::string& tail);
    ad::Var scalar(const expr::NodePtr& n, expr::Dim dim, const std::string& what);
    SymPlacement constantFrame();
    ComponentSystem& cs_;
    std::map<std::string, SymPlacement> cache_;
    std::set<std::string> inProgress_;
};

// Transforms a placement by rotation R (given as graph quaternion, need not be
// unit) and translation t: the frame of a child instance seen from its parent.
SymPlacement transformed(const SymPlacement& p, const V3& t, const ad::Var q[4]);

// [MIR-1] The mirror image across the plane of the frame's own axes normal to `axis` (0 = x, 1 = y,
// 2 = z): that component of the point and of every direction changes sign; a frame becomes mirrored.
SymPlacement reflectedLocal(const SymPlacement& p, int axis);
// The normal axis (0, 1, 2) of a mirror plane "origin.yz" / "origin.xz" / "origin.xy"; -1 otherwise.
int mirrorAxis(const std::string& plane);

// Rotation matrix of a (not necessarily unit) quaternion w, x, y, z.
Eigen::Matrix3d quaternionMatrix(double w, double x, double y, double z);

} // namespace rc::eval
