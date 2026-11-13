// Joint references and poses [JNT-8, JX-*, POSE-*].
//
// A joint variable is addressed in a Component's namespace by its own name
// ("shaft", "base.x"), by an exposed name ("pan"), or through a child instance's
// exposed name ("pan_servo.shaft"). Its canonical path is the solver path of
// its unknown: the instance path, a dot, and the variable ("head/pan_servo.shaft").
#pragma once

#include "core/Model.h"
#include "core/Problem.h"

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rc::eval {

struct JointRef {
    std::string instancePath;          // "" for the Component's own joints
    std::string variable;              // "shaft", "base.x"
    std::string path() const { return instancePath.empty() ? variable : instancePath + "." + variable; }
    const Joint* joint = nullptr;      // the declaring joint
    std::string declaredIn;            // qualified name of the Component that declares it
    bool angle = true;                 // radians (shown in degrees) or millimetres
    // unknown value = scale * value + offset, `value` in the namespace the key was resolved in
    double scale = 1.0, offset = 0.0;
    bool bounded = true;
    double lo = 0.0, hi = 0.0;         // range in the key's namespace, internal units
};

// Resolves `key` in `comp`. `publicOnly`: only exposed names (how a parent sees a child).
// nullopt with `why` set when the name does not resolve.
std::optional<JointRef> resolveJoint(const Project& project, const Component& comp, const std::string& key,
                                     bool publicOnly, std::string* why);

// The name a joint variable (canonical path) has in `comp`'s namespace, with its range and remap there:
// `comp`'s own exposure, else the exposure of the child instance that holds it ("head.pan"); nullopt
// when neither exposes it (it is then known by its canonical path, in its own terms).
std::optional<std::pair<std::string, JointRef>> outerJointName(const Project& project, const Component& comp,
                                                               const std::string& path);

// Every joint variable of `comp` and its instance tree, by canonical path.
std::vector<JointRef> allJoints(const Project& project, const Component& comp);

// [JX-2] "pan = shaft - 90deg": exposed = sign * inner + offset. Throws Rejection.
void parseRemap(const std::string& remap, const std::string& as, const std::string& inner, bool angle, double& sign,
                double& offset);

// [POSE-2..6] Joint values of a named pose (canonical path -> internal value). Joints the pose
// does not set keep their value from `home` (the Component's, then each child's own). An empty
// pose name gives `home`. Problems (unknown pose or joint, out of range) are appended.
std::map<std::string, double> poseValues(const Project& project, const Component& comp, const std::string& pose,
                                         std::vector<Problem>& problems);

// [POSE-9] Pose names usable in `comp`: its own, and each child instance's as "instance.pose"
// (recursively: "arm.gripper.open"). An instance pinned to a pose has no reachable poses.
std::vector<std::string> reachablePoses(const Project& project, const Component& comp);
bool poseExists(const Project& project, const Component& comp, const std::string& name);
// "`C` has no pose `x`", with where a pose of that name is reachable ("`head.x` is ...") or a suggestion.
std::string unknownPoseMessage(const Project& project, const Component& comp, const std::string& name);

// Applies explicit values ({key: value in internal units}) on top of `base`.
void applyJointValues(const Project& project, const Component& comp, const std::map<std::string, double>& values,
                      std::map<std::string, double>& base, std::vector<Problem>& problems);

// "60deg" / "12mm" for a value of a joint variable.
std::string formatJointValue(const JointRef& j, double internal);

} // namespace rc::eval
