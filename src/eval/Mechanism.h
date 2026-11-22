// [LNK-*, GM-*] The kinematic structure of a Component: links are computed from
// mates (everything mated rigidly is one link), joints connect links.
#pragma once

#include "core/Problem.h"
#include "eval/ComponentSystem.h"

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace rc::eval {

struct MechLink {
    std::string name;                  // L0, L1, ...
    bool fixed = false;                // mated to the Component's own origin [LNK-4]
    std::vector<std::string> nodes;    // instance paths ("" = the Component's own bodies)
};

struct MechJoint {
    const BuiltJoint* joint = nullptr;
    std::string path;                  // declaring instance path + "." + name ("pan_servo.shaft")
    std::string exposedAs;             // the root's exposed name, if any
    int link[2] = {-1, -1};
    std::vector<std::string> variables;     // canonical paths
    std::vector<double> values;             // current, internal units
    Eigen::Vector3d origin = Eigen::Vector3d::Zero(), axis = Eigen::Vector3d::UnitZ();   // world, at the current pose
    Eigen::Vector3d frameX = Eigen::Vector3d::UnitX(), frameY = Eigen::Vector3d::UnitY();   // anchor a's X and Y, world
    // [MIR-3] Seen from the root, a positive value turns clockwise about `axis` (a left-handed sense):
    // the joint is inside a mirrored instance, or relates mirrored frames.
    bool mirrored = false;
};

struct Mechanism {
    std::vector<MechLink> links;
    std::vector<MechJoint> joints;
    int mechanismDof = 0;
    std::vector<std::string> drivers;  // [GM-5] motor joint variables; all variables when no motors
    std::vector<std::string> flags;    // [GM-7] passive joints, ...
    std::vector<Problem> problems;     // [JNT-6] relations the open-chain rules reject
    int linkOf(const std::string& node) const;
    std::string summary() const;
};

Mechanism analyzeMechanism(ComponentSystem& root);

} // namespace rc::eval
