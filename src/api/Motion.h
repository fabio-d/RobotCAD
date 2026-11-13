// Poses in function arguments: a pose name or { joint: value, instance: "pose" | {...} }.
#pragma once

#include "api/Common.h"
#include "eval/ComponentSystem.h"

#include <map>
#include <memory>
#include <string>

namespace rc::api {

// Pose entries from a { ... } value, keys in `comp`'s namespace. Joint values are numbers
// (degrees or millimetres) or expression text; a child instance takes a pose name or an object.
std::vector<PoseEntry> poseEntries(script::CallContext& ctx, const Component& comp, const QJSValue& values,
                                   const std::string& prefix = {});

// Joint values (canonical path -> internal) for a `pose` argument: undefined = home,
// a string = a named pose, an object = home with these values. Rejects bad names and ranges.
// `outOfRange`: when given, values outside their ranges are allowed and reported there instead.
std::map<std::string, double> targetPose(script::CallContext& ctx, const std::string& comp, const QJSValue& pose,
                                         std::vector<std::string>* outOfRange = nullptr);

// The Component solved at a pose (moved there from home in small steps). Rejects when the
// mechanism cannot be brought there.
std::unique_ptr<eval::ComponentSystem> systemAtPose(script::CallContext& ctx, const std::string& comp, const QJSValue& pose);
// The same without a script context (any thread): nullptr when the move fails (residual set).
std::unique_ptr<eval::ComponentSystem> systemAtTarget(const Project& project, const std::string& comp,
                                                      const std::map<std::string, double>& target, double* residual = nullptr);

// "pan" for an exposed joint, else the canonical path; values in degrees or mm.
QVariantMap jointValueMap(const Project& project, const Component& comp, const std::map<std::string, double>& values);

} // namespace rc::api
