// Building solid geometry from a solved Component [PRI-7].
// The parametric description is the source of truth; solids are derived.
// Every kernel operation is validated and every failure is named and
// classified [KRN-6..9]. No kernel exception reaches the caller.
#pragma once

#include "core/Problem.h"
#include "eval/Anchors.h"
#include "eval/ComponentSystem.h"

#include <memory>
#include <string>
#include <vector>

class TopoDS_Shape;

namespace rc::geom {

// Tessellated geometry for display and images (world coordinates, mm).
struct Mesh {
    std::vector<float> positions;            // x y z per vertex
    std::vector<float> normals;              // per vertex
    std::vector<unsigned> indices;           // triangles
    std::vector<std::vector<float>> edges;   // polylines, x y z per point
    bool empty() const { return indices.empty(); }
};

struct Body {
    std::string instance;                    // instance path below the built Component ("" for its own bodies)
    bool reference = false;                  // [INS-4] from a reference instance: ghosted, not product
    std::string layer;
    std::string name;                        // "<layer>" or "<layer>#2" when a layer has several bodies
    std::string material;                    // qualified name; empty for construction
    std::string colour = "#B0B0B0";
    bool construction = false;
    std::vector<std::string> features;       // features that contributed
    Mesh mesh;
    double bboxMin[3] = {0, 0, 0}, bboxMax[3] = {0, 0, 0};
    std::shared_ptr<TopoDS_Shape> shape;
};

struct BuildResult {
    std::vector<Body> bodies;
    std::vector<Problem> problems;           // errors reject an edit
};

struct BuildOptions {
    double linearDeflection = 0.05;          // mm, tessellation
    double angularDeflection = 0.3;          // rad
    bool tessellate = true;
};

// Smallest feature the engine accepts [KRN-3, KRN-4].
inline constexpr double kMinFeatureSize = 0.01;   // mm

BuildResult build(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt = {});

} // namespace rc::geom
