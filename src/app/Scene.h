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
Scene buildScene(const Project& project, const std::string& component, std::vector<Problem>& problems,
                 const std::map<std::string, double>* pose = nullptr);

} // namespace rc::app
