// Building solid geometry from a solved Component.
// The parametric description is the source of truth; solids are derived.
// Every kernel operation is validated and every failure is named and
// classified. No kernel exception reaches the caller.
#pragma once

#include <optional>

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

// A "through" operand: a profile and a direction, no length. The
// engine sizes it from the target when a modifier uses it.
struct Through {
    std::shared_ptr<TopoDS_Shape> faces;     // the profile faces, in the frame of the Component holding the body
    double dir[3] = {0, 0, 1};               // unit extrusion direction
    bool symmetric = false;                  // through in both directions
    // Labels of the operand once sized: each profile edge gives a side face.
    std::vector<std::pair<TopoDS_Edge, FaceLabel>> sideLabels;
    FaceLabel startLabel, endLabel;
};

struct Body {
    std::shared_ptr<Through> through;        // set for a through operand not yet sized (no shape)
    std::string instance;                    // instance path below the built Component ("" for its own bodies)
    bool reference = false;                  // from a reference instance: ghosted, not product
    std::string layer;
    std::string name;                        // "<layer>" or "<layer>#2" when a layer has several bodies
    std::string material;                    // qualified name; empty for construction
    std::string colour = "#B0B0B0";
    bool construction = false;
    bool mirrored = false;                   // from a mirrored instance: a different manufactured part
    std::string role;                        // construction: operand | keep_out
    std::vector<std::string> features;       // features that contributed
    std::string route;                       // a wire of this route: not product, recomputed per pose; checked in check_design
    uint64_t routeKey = 0;                   // its path in the owner's frame: unchanged at a pose = moves rigidly
    Mesh mesh;
    double bboxMin[3] = {0, 0, 0}, bboxMax[3] = {0, 0, 0};
    double meshTolerance = 0;                // mm, from its layer or Component; 0 = the default
    std::shared_ptr<TopoDS_Shape> shape;
    std::shared_ptr<TopoDS_Shape> checkShape;   // a wire's solid, thinner by kCableTouch of its diameter: what interference tests
    FaceLabelsPtr labels;                    // provenance of every face of `shape`
    uint64_t seq = 0;                        // when it was put in the build's list: (step + 1) << 32 | n
};

// A query used by a fillet or chamfer, as found at that feature's step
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
    uint64_t nextSeq = 0;                    // the next Body::seq while the steps run
};

// The default mesh tolerance: right for small parts (a few cm to a few dm) only.
inline constexpr double kDefaultMeshTolerance = 0.05;   // mm
// A body with a curved face larger than this many times its tolerance is refused: its mesh
// would have millions of triangles (the car: 3 m panels at 0.05 mm, 1.1 million, minutes, gigabytes).
inline constexpr double kMaxMeshSizeRatio = 20000;

struct BuildOptions {
    double linearDeflection = kDefaultMeshTolerance;   // mm, for bodies without their own tolerance
    bool overrideTolerance = false;                    // linearDeflection for every body (export_mesh's argument)
    double angularDeflection = 0.3;                    // rad
    bool tessellate = true;
};

// A shape's display mesh (faces numbered in exploration order, edges as polylines).
Mesh tessellateShape(const TopoDS_Shape& shape, const BuildOptions& opt = {});
// A body's mesh tolerance (its own, unless the options override it) and its mesh.
double meshToleranceOf(const Body& b, const BuildOptions& opt = {});
Mesh tessellateBody(const Body& b, const BuildOptions& opt = {});
// The size (box diagonal, mm) of the largest curved face: what makes a mesh big. Flat faces
// mesh to a few triangles at any size.
double largestCurvedFaceSize(const TopoDS_Shape& shape);

// Smallest feature the engine accepts.
inline constexpr double kMinFeatureSize = 0.01;   // mm

// Builds the Component and every instance below it. Results are cached per
// Component; ROBOTCAD_BUILD_CACHE=off disables the cache, =verify
// rebuilds on every hit and aborts if the cached result differs (tests).
BuildResult build(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt = {});

struct BuildCacheStats {
    uint64_t hits = 0, misses = 0, evictions = 0;
    uint64_t stepHits = 0, stepStores = 0;   // step nodes restored and stored
    uint64_t waits = 0;                      // callers that waited for the same build in progress
    uint64_t cutRuns = 0;                    // runs of cuts applied as one boolean
    size_t entries = 0, bytes = 0;
};
BuildCacheStats buildCacheStats();
void clearBuildCache();
// Consecutive cuts of one target as one boolean (default on; ROBOTCAD_BATCH_CUTS=0). For comparisons
// and tests; the build cache does not know the setting, so clear it when switching.
void setBatchCuts(bool on);
// Independent steps of a build at once (default; ROBOTCAD_PARALLEL_STEPS=0 turns it off).
void setParallelSteps(bool on);

// Keep-out volumes must stay empty: material parts from outside the instance
// that declares a keep-out must not enter it.
std::vector<Problem> checkKeepOuts(const std::string& component, const BuildResult& built);

// The build at a pose, from the build at home: every body moved rigidly with its instance's
// frame (home -> pose). Valid because nothing but placements and joint values changes with the pose
// and a modifier's operand is in its target's link. Returns nothing when a dimension or
// sketch value differs between the two systems (then build at the pose). No meshes.
std::optional<BuildResult> movedToPose(const BuildResult& atHome, const eval::ComponentSystem& home,
                                       const eval::ComponentSystem& posed);
// What movedToPose needs of the home system, taken once (check_motion, the view's pose).
struct HomeFrames {
    struct Unknown {
        std::string path;
        int role = 0;
        double value = 0;
    };
    struct Frame {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d t = Eigen::Vector3d::Zero();
    };
    std::vector<Unknown> unknowns;
    std::map<std::string, Frame> frames;   // world transform of each body's instance, at home
};
HomeFrames homeFrames(const BuildResult& atHome, const eval::ComponentSystem& home);
struct MoveOptions {
    bool meshes = false;   // move the display meshes too (and keep face labels, by index)
    bool quickRoutes = false;   // cables that must be laid again: display meshes only, no sweep (previews)
};
std::optional<BuildResult> movedToPose(const BuildResult& atHome, const HomeFrames& home, const eval::ComponentSystem& posed,
                                       const MoveOptions& opt = {});
// Verify mode (ROBOTCAD_BUILD_CACHE=verify): whether a moved build matches a rebuild at the pose, body by
// body (volume, centre of mass, face count). Empty when it does, else the first difference.
bool buildVerifyMode();
std::string compareMovedBuild(const BuildResult& moved, const BuildResult& rebuilt);

// Display meshes reused by shape identity, since the start (tests).
std::uint64_t meshCacheHits();
// Pairs whose common volume came from the cache, since the start (tests).
std::uint64_t interferenceCacheHits();

// Material parts that share volume (touching is allowed); the pairs run in parallel. Construction
// layers and reference instances are excluded.
std::vector<Problem> checkInterference(const std::string& component, const BuildResult& built,
                                      const std::function<bool(const Body&, const Body&)>& includePair = {},
                                      int threads = 0,       // 0: all cores (ROBOTCAD_THREADS); 1: this thread
                                      bool useCache = true,  // pair results cached by shapes and relative placement
                                      bool routes = false);  // cables' wires too (check_design; not check_motion yet)

// ---------------------------------------------------------------------------
// Query anchors on built geometry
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

// Every declared query anchor finds its expected count on the
// final geometry (queries used by a fillet or chamfer are checked by that
// feature, on the geometry just before it).
std::vector<Problem> checkQueries(const Component& comp, const BuildResult& built);

// A count mismatch, worded for the caller: what was expected, what happened
// (vanished, split, ...) and what matches now, with labels and centres.
std::string queryMismatch(const std::string& name, const QueryDef& q, const std::vector<QueryMatch>& found);

} // namespace rc::geom
