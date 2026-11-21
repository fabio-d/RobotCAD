// Builds what a 3D view shows from a project revision.
#pragma once

#include <map>
#include <memory>

#include "app/View3D.h"
#include "core/Model.h"
#include "core/Problem.h"

namespace rc::app {

// Bodies (by layer), sketch curves and anchors of one Component, evaluated at
// the stored resolved values. Problems found while building are appended.
// At `pose` (canonical joint path -> value; null or empty = home), moved there from home.
// [UI-R2] `start`: solved values of the same system at a nearby pose (the one on screen) to move
// from instead of from home: short moves while a slider is dragged. `solved` receives the values.
// [UI-M3] `revision`: the shared revision `project` is (when it has one). The build at home is then kept for
// it, and a pose moves the home bodies and meshes instead of rebuilding [PERF-11].
Scene buildScene(const Project& project, const std::string& component, std::vector<Problem>& problems,
                 const std::map<std::string, double>* pose = nullptr, const std::vector<double>* start = nullptr,
                 std::vector<double>* solved = nullptr, const std::shared_ptr<const Project>& revision = nullptr,
                 bool quick = false);   // [CAB-5] a preview: cables laid again only as display meshes

} // namespace rc::app
