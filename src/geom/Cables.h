// Cables [CAB-*]: a cable definition's section, a route's path through frames, and the swept wires.
//
// A route's path is computed in the frame of the Component that declares it, from its anchors at the
// current values, so it follows every pose: unlike a part, a cable is not moved rigidly with one
// instance (movedToPose recomputes it).
#pragma once

#include "core/Model.h"
#include "core/Problem.h"

#include <Eigen/Dense>
#include <optional>
#include <string>
#include <vector>

namespace rc::eval {
class ComponentSystem;
}

namespace rc::geom {

struct Body;

// [CAB-1] A cable's wires, in the cable frame: X along the cable, Y across the ribbon, Z = X x Y.
struct CableSection {
    struct Wire {
        std::string name;            // the circle's name in the section sketch
        std::string material, colour;
        double y = 0, z = 0, r = 0;  // centre offsets and radius, mm
    };
    std::vector<Wire> wires;
    double halfWidth() const;        // largest |y| + r
    double halfThickness() const;    // largest |z| + r
};
// The section of the cable a Component defines; nullopt with `why` if it has none or it is unusable.
std::optional<CableSection> cableSection(const Project& project, const std::string& cable, std::string& why);

// [CAB-3] One rounded corner of a route.
struct RouteBend {
    std::string via;                 // the via frame it rounds
    double radius = 0;               // mm, of the cable's centre line
    double angle = 0;                // rad, how much the direction turns
    double axisToRibbon = 0;         // rad between the bend's axis and the ribbon's Y: 0 flat, pi/2 edgewise
    double innermost = 0;            // mm, the smallest radius any wire's centre line takes in this bend
};
// [CAB-4] The twist between two consecutive frames of a route.
struct RouteTwist {
    std::string from, to;            // anchors (or vias)
    double angle = 0;                // rad, signed about the direction of travel
    double length = 0;               // mm of cable it is spread over
};
struct RoutePath {
    // Samples along the centre line: position, direction of travel, ribbon across (unit, normal to x).
    std::vector<Eigen::Vector3d> p, x, y;
    std::vector<double> s;           // arc length at each sample
    double length = 0;               // mm
    std::vector<RouteBend> bends;
    std::vector<RouteTwist> twists;
    double startAngle = 0;           // rad between the `from` frame's X and the first run
    double endAngle = 0;             // rad between the `to` frame's X and the last run
};

// The path of a route in `cs`'s frame. `section` (optional) checks that every wire fits each bend.
// nullopt with a problem appended (code route_invalid) when it cannot be laid.
std::optional<RoutePath> routePath(eval::ComponentSystem& cs, const Route& route, const CableSection* section,
                                   std::vector<Problem>& problems);

// The swept wires of every route `cs`'s Component declares (requires holding), one body per wire, in
// the frame given by A (rotation, possibly a reflection) and t from `cs`'s own frame. No meshes.
// `only`: just that route. `quick`: [CAB-5] display meshes made straight from the path (rings of the wires'
// circles), no solids: a fraction of a millisecond instead of a sweep, for the view's previews while a slider moves.
std::vector<Body> routeBodies(const Project& project, eval::ComponentSystem& cs, const Eigen::Matrix3d& A,
                              const Eigen::Vector3d& t, std::vector<Problem>& problems, const std::string* only = nullptr,
                              bool quick = false);

// [CAB-2] A hash of a route's path in `cs`'s frame (0 when it cannot be laid): the same key at a pose means the
// wires only move with the owner, and need no new sweep.
uint64_t routeKey(eval::ComponentSystem& cs, const Route& route);

} // namespace rc::geom
