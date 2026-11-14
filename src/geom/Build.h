// Building solid geometry from a solved Component [PRI-7].
// The parametric description is the source of truth; solids are derived.
// Every kernel operation is validated and every failure is named and
// classified [KRN-6..9]. No kernel exception reaches the caller.
#pragma once

#include <functional>
#include "core/Problem.h"
#include "eval/Anchors.h"
#include "eval/ComponentSystem.h"
#include "geom/Labels.h"

#include <cstdint>
#include <map>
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
    std::vector<int> triangleFace;           // per triangle: 1-based face index in the body's labels (0 = unknown)
    bool empty() const { return indices.empty(); }
};

// [MOD-4] A "through" operand: a profile and a direction, no length. The
// engine sizes it from the target when a modifier uses it.
struct Through {
    std::shared_ptr<TopoDS_Shape> faces;     // the profile faces, in the frame of the Component holding the body
    double dir[3] = {0, 0, 1};               // unit extrusion direction
    bool symmetric = false;                  // through in both directions
    // Labels of the operand once sized [LBL-1]: each profile edge gives a side face.
    std::vector<std::pair<TopoDS_Edge, FaceLabel>> sideLabels;
    FaceLabel startLabel, endLabel;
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
    bool mirrored = false;                   // [MIR-1] from a mirrored instance: a different manufactured part
    std::string role;                        // construction: operand | keep_out
    std::vector<std::string> features;       // features that contributed
    Mesh mesh;
    double bboxMin[3] = {0, 0, 0}, bboxMax[3] = {0, 0, 0};
    std::shared_ptr<TopoDS_Shape> shape;
    FaceLabelsPtr labels;                    // provenance of every face of `shape` [LBL-*]
};

// [QRY-11] A query used by a fillet or chamfer, as found at that feature's step
// (the finished geometry has rounded those edges away).
struct StepQuery {
    std::string feature;                     // the fillet or chamfer
    std::vector<QueryBody> bodies;           // the layer as it stood at that step (one entry)
    std::vector<QueryMatch> matches;         // body indices refer to `bodies`
};

struct BuildResult {
    std::vector<Body> bodies;
    std::vector<Problem> problems;           // errors reject an edit
    std::map<std::string, StepQuery> stepQueries;   // by query name, the Component's own features only
};

struct BuildOptions {
    double linearDeflection = 0.05;          // mm, tessellation
    double angularDeflection = 0.3;          // rad
    bool tessellate = true;
};

// A shape's display mesh (faces numbered in exploration order, edges as polylines).
Mesh tessellateShape(const TopoDS_Shape& shape, const BuildOptions& opt = {});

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
std::vector<Problem> checkInterference(const std::string& component, const BuildResult& built,
                                      const std::function<bool(const Body&, const Body&)>& includePair = {});

// ---------------------------------------------------------------------------
// Query anchors on built geometry [ANC-4, QRY-*, REF-*]
// ---------------------------------------------------------------------------

// The bodies a query can match, in build order (keys as bodyKey: "layer", "inst/layer"):
// parts and reference instances; construction bodies (operands, keep-outs) only on request.
std::vector<QueryBody> queryBodies(const BuildResult& built, bool includeConstruction = false);

// A declared query anchor (an anchor of type faces or edges) of `comp`, parsed.
// Throws Rejection when there is no such query or its text is invalid.
QueryDef queryOf(const Component& comp, const std::string& name);
QueryLookup queryLookupFor(const Component& comp);

// Evaluates a declared query anchor on built bodies. Throws Rejection for an
// invalid reference inside the query.
// Matches of a query anchor where it is meaningful: at the step of the fillet or
// chamfer that uses it, else on the finished bodies. `bodies` receives the bodies
// the match indices refer to; `feature` the rounding feature, if any.
std::vector<QueryMatch> queryMatches(const Component& comp, const std::string& name, const BuildResult& built,
                                     std::vector<QueryBody>& bodies, std::string* feature = nullptr);
std::vector<QueryMatch> runQuery(const Component& comp, const std::string& name, const std::vector<QueryBody>& bodies);

// [REF-1, REF-2] Every declared query anchor finds its expected count on the
// final geometry (queries used by a fillet or chamfer are checked by that
// feature, on the geometry just before it).
std::vector<Problem> checkQueries(const Component& comp, const BuildResult& built);

// A count mismatch, worded for the caller: what was expected, what happened
// (vanished, split, ...) and what matches now, with labels and centres [QRY-4].
std::string queryMismatch(const std::string& name, const QueryDef& q, const std::vector<QueryMatch>& found);

} // namespace rc::geom
