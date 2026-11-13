// Builds what a 3D view shows from a project revision.
#pragma once

#include <map>

#include "app/View3D.h"
#include "core/Model.h"
#include "core/Problem.h"

namespace rc::app {

// Bodies (by layer), sketch curves and anchors of one Component, evaluated at
// the stored resolved values. Problems found while building are appended.
// At `pose` (canonical joint path -> value; null or empty = home), moved there from home.
// [UI-R2] `start`: solved values of the same system at a nearby pose (the one on screen) to move
// from instead of from home: short moves while a slider is dragged. `solved` receives the values.
Scene buildScene(const Project& project, const std::string& component, std::vector<Problem>& problems,
                 const std::map<std::string, double>* pose = nullptr, const std::vector<double>* start = nullptr,
                 std::vector<double>* solved = nullptr);

} // namespace rc::app
