// Building solid geometry from a solved Component [PRI-7].
// The parametric description is the source of truth; solids are derived.
// Every kernel operation is validated and every failure is named and
// classified [KRN-6..9]. No kernel exception reaches the caller.
#pragma once

#include "core/Problem.h"
#include "eval/Anchors.h"
#include "eval/ComponentSystem.h"

#include <cstdint>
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

// [MOD-4] A "through" operand: a profile and a direction, no length. The
// engine sizes it from the target when a modifier uses it.
struct Through {
    std::shared_ptr<TopoDS_Shape> faces;     // the profile faces, in the frame of the Component holding the body
    double dir[3] = {0, 0, 1};               // unit extrusion direction
    bool symmetric = false;                  // through in both directions
};

struct Body {
    std::shared_ptr<Through> through;        // set for a through operand not yet sized (no shape)
    std::string instance;                    // instance path below the built Component ("" for its own bodies)
    bool reference = false;                  // [INS-4] from a reference instance: ghosted, not product
    std::string layer;
    std::string name;                        // "<layer>" or "<layer>#2" when a layer has several bodies
    std::string material;                    // qualified name; empty for construction
    std::string colour = "#B0B0B0";
    bool construction = false;
    std::string role;                        // construction: operand | keep_out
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

// Builds the Component and every instance below it. Results are cached per
// Component [BLD-C1]; ROBOTCAD_BUILD_CACHE=off disables the cache, =verify
// rebuilds on every hit and aborts if the cached result differs (tests).
BuildResult build(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt = {});

struct BuildCacheStats {
    uint64_t hits = 0, misses = 0, evictions = 0;
    size_t entries = 0, bytes = 0;
};
BuildCacheStats buildCacheStats();
void clearBuildCache();

// [LAY-5] Keep-out volumes must stay empty: material parts from outside the instance
// that declares a keep-out must not enter it.
std::vector<Problem> checkKeepOuts(const std::string& component, const BuildResult& built);

// [CD-1] Material parts that share volume (touching is allowed). Construction
// layers and reference instances are excluded.
std::vector<Problem> checkInterference(const std::string& component, const BuildResult& built);

} // namespace rc::geom
