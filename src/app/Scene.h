// Builds what a 3D view shows from a project revision.
#pragma once

#include "app/View3D.h"
#include "core/Model.h"
#include "core/Problem.h"

namespace rc::app {

// Bodies (by layer), sketch curves and anchors of one Component, evaluated at
// the stored resolved values. Problems found while building are appended.
Scene buildScene(const Project& project, const std::string& component, std::vector<Problem>& problems);

} // namespace rc::app
