// Analytic and derived anchors [ANC-2, ANC-3]: computed from dimensions and
// sketch entities without building any solid, so they survive fusing.
//
// Anchor vocabulary (definition text, parsed by the expression parser):
//   origin                          the Component's own frame
//   F.xy  F.xz  F.yz                planes of a frame F (normals +Z, -Y, +X)
//   F.x   F.y   F.z                 axes of a frame F
//   F.origin                        the point of a frame F
//   <anchor name>                   another anchor of this Component
//   <sketch>.<entity>.<point>       a sketch point, on its sketch plane
//   offset(P, d)                    plane P moved by d along its normal
//   translate(F, dx, dy, dz)        frame F moved along its own axes
//   rotate(F, x|y|z, angle)         frame F turned about one of its own axes
//   frame_at(point, F)              a frame at a point with the orientation of F
//   axis_through(point, A)          an axis through a point, parallel to axis A
//   midpoint(p, q)                  the point halfway between two points
#pragma once

#include "eval/ComponentSystem.h"

#include <Eigen/Dense>
#include <map>
#include <string>

namespace rc::eval {

struct Placement {
    std::string type = "frame";      // point | axis | plane | frame
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    Eigen::Vector3d x = Eigen::Vector3d::UnitX();
    Eigen::Vector3d y = Eigen::Vector3d::UnitY();
    Eigen::Vector3d z = Eigen::Vector3d::UnitZ(); // axis direction, plane normal
    Eigen::Vector3d toWorld(double u, double v) const { return origin + u * x + v * y; }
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

private:
    Placement eval(const expr::NodePtr& n, const std::string& what);
    double scalar(const expr::NodePtr& n, expr::Dim dim, const std::string& what);
    ComponentSystem& cs_;
    std::map<std::string, Placement> cache_;
    std::set<std::string> inProgress_;
};

} // namespace rc::eval
