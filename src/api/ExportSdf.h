// [SDF-*] Export as a Gazebo model (SDF 1.9, for Gazebo Harmonic): a folder with model.config, model.sdf, the meshes
// (meshes/*.stl, metres) and _example/demo.world, a world that includes the model. A direct tool and a UI action, as the
// mesh export [EXM-1]: nothing here changes the project.
#pragma once

#include "api/Export.h"

#include <map>
#include <string>

namespace rc::bom { class Store; }

namespace rc::api {

struct SdfExportRequest {
    std::string component;
    std::string directory;                   // the model's folder (its basename is the model's name); relative to the project
    double tolerance = 0;                    // mm, as MeshExportRequest; 0 = each part's own
    std::map<std::string, double> pose;      // canonical path -> internal value; empty = home. Joint positions are 0 there.
    std::string poseLabel = "home";
    const bom::Store* bom = nullptr;         // the products' print plans: the masses of printed parts (sliced G-code)
};

// [SDF-1] Links are the mechanism's links (rigidly mated instances), joints its joints, parent towards the fixed link;
// every link floats (no joint to the world). [SDF-3] Joints with several variables become a chain of one-variable joints
// through small helper links; a free joint is no joint. [SDF-4] Every body's mass must be known (mass_properties):
// otherwise nothing is written. [SDF-5] Visuals and collisions are the full meshes.
MeshExportResult exportSdf(const Project& project, const SdfExportRequest& req);

} // namespace rc::api
