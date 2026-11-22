#include "geom/Build.h"
#include "geom/Cables.h"
#include "solver/Profile.h"

#include "eval/Loops.h"

#include <cctype>
#include <chrono>
#include <array>
#include <atomic>
#include <thread>
#include <exception>
#include <functional>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRep_Builder.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS_Compound.hxx>
#include "expr/Ast.h"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <TopoDS_Vertex.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <gp_Pln.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <gp_Ax1.hxx>
#include <gp_Quaternion.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Poly_Triangulation.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_Wire.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>
#include <sstream>
#include <cstdio>
#include <map>
#include <set>
#include <mutex>
#include <condition_variable>
#include <optional>
#include <cstdint>
#include <cstdlib>
#include "io/ProjectIO.h"
#include <numbers>

namespace rc::geom {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

gp_Pnt P(const Eigen::Vector3d& v) { return gp_Pnt(v.x(), v.y(), v.z()); }
gp_Dir D(const Eigen::Vector3d& v) { return gp_Dir(v.x(), v.y(), v.z()); }

// [KRN-7, KRN-8] A named, classified kernel failure.
Problem kernelProblem(const std::string& component, const std::string& op, const std::string& detail,
                      bool designError, std::vector<std::string> members) {
    Problem p;
    p.code = designError ? "geometry_invalid" : "kernel_failure";
    p.component = component;
    p.message = op + " failed: " + detail + (designError ? " (likely a design error)" : " (likely a limitation of the geometry kernel)");
    // A frequent cause of both: surfaces that coincide exactly or touch tangentially.
    const std::string coincident = "; surfaces that coincide exactly or touch tangentially (two cylinders of the "
                                   "same radius on one axis, flush faces) are a common cause: make one about "
                                   "0.1 mm larger or smaller, or build both from one profile";
    p.hint = designError ? "check the profile and the values that size it" + coincident
                         : "try slightly different values or a different construction" + coincident +
                               "; report it if it persists";
    p.guide = "problems";
    p.members = std::move(members);
    return p;
}

TopoDS_Edge makeEdge(const eval::EntityGeometry& g, const eval::Placement& pl, bool& ok, std::string& err) {
    ok = true;
    auto W = [&](double u, double v) { return P(pl.toWorld(u, v)); };
    auto& v = g.v;
    try {
        switch (g.kind) {
        case EntityKind::Line: {
            if (std::hypot(v[2] - v[0], v[3] - v[1]) < 1e-6) {
                std::ostringstream o;
                o.precision(6);
                o << "zero_length:line " << "`" << g.name << "` has zero length: both ends are at (" << v[0] << ", "
                  << v[1] << ") in the sketch";
                err = o.str();
                ok = false;
                return {};
            }
            BRepBuilderAPI_MakeEdge me(W(v[0], v[1]), W(v[2], v[3]));
            if (!me.IsDone()) break;
            return me.Edge();
        }
        case EntityKind::Circle:
        case EntityKind::Arc: {
            gp_Ax2 ax(W(v[0], v[1]), D(pl.z), D(pl.x));
            gp_Circ c(ax, v[2]);
            if (g.kind == EntityKind::Circle) {
                BRepBuilderAPI_MakeEdge me(c);
                if (!me.IsDone()) break;
                return me.Edge();
            }
            double a0 = v[3], a1 = v[4];
            while (a1 <= a0) a1 += 2 * std::numbers::pi;
            BRepBuilderAPI_MakeEdge me(c, a0, a1);
            if (!me.IsDone()) break;
            return me.Edge();
        }
        case EntityKind::Bezier: {
            int n = int(v.size() / 2);
            TColgp_Array1OfPnt poles(1, n);
            for (int i = 0; i < n; ++i) poles.SetValue(i + 1, W(v[size_t(2 * i)], v[size_t(2 * i + 1)]));
            Handle(Geom_BezierCurve) curve = new Geom_BezierCurve(poles);
            BRepBuilderAPI_MakeEdge me(curve);
            if (!me.IsDone()) break;
            return me.Edge();
        }
        case EntityKind::ExpressionCurve: {
            int n = int(g.polyline.size() / 2);
            if (n < 2) break;
            TColgp_Array1OfPnt pts(1, n);
            for (int i = 0; i < n; ++i) pts.SetValue(i + 1, W(g.polyline[size_t(2 * i)], g.polyline[size_t(2 * i + 1)]));
            GeomAPI_PointsToBSpline approx(pts, 3, 8, GeomAbs_C2, 1e-4);
            if (!approx.IsDone()) break;
            BRepBuilderAPI_MakeEdge me(approx.Curve());
            if (!me.IsDone()) break;
            return me.Edge();
        }
        case EntityKind::Rectangle:   // a closed loop of four edges: built by makeWire
        case EntityKind::Point: break;
        }
    } catch (const Standard_Failure& e) {
        err = e.GetMessageString() ? e.GetMessageString() : "kernel exception";
    }
    ok = false;
    if (err.empty()) err = "the curve is degenerate (zero length or zero radius)";
    else if (err.rfind("zero_length:", 0) != 0 && err.find("::") != std::string::npos)
        err = "the kernel could not make a curve from it (" + err + "): its geometry is probably degenerate, "
              "e.g. zero length or zero radius";
    return {};
}

Mesh tessellate(const TopoDS_Shape& shape, const BuildOptions& opt, const FaceLabels* labels) {
    solver::profile::Scope ps(solver::profile::Tessellations);
    Mesh m;
    // A topology copy (curves and surfaces shared), meshed: the mesh then depends only on the shape and
    // the tolerance. The mesher keeps a triangulation already on a face when it is fine enough, and
    // cached shapes are shared: meshing them in place made the mesh depend on what was meshed before
    // (and wrote into shapes other threads may read).
    BRepBuilderAPI_Copy copier(shape, false, false);
    const TopoDS_Shape meshed = copier.Shape();
    BRepMesh_IncrementalMesh mesher(meshed, opt.linearDeflection, false, opt.angularDeflection, true);
    int explored = 0;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
        const TopoDS_Face& face = TopoDS::Face(ex.Current());
        ++explored;   // without labels, faces are numbered as explored (the view measures by face)
        const int faceIndex = labels ? labels->faces.FindIndex(face) : explored;
        const TopoDS_Shape copied = copier.ModifiedShape(face);
        if (copied.IsNull() || copied.ShapeType() != TopAbs_FACE) continue;
        TopLoc_Location loc;
        Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(copied), loc);
        if (tri.IsNull()) continue;
        if (!tri->HasNormals()) tri->ComputeNormals();
        gp_Trsf tr = loc.Transformation();
        unsigned base = unsigned(m.positions.size() / 3);
        bool reversed = face.Orientation() == TopAbs_REVERSED;
        for (int i = 1; i <= tri->NbNodes(); ++i) {
            gp_Pnt p = tri->Node(i).Transformed(tr);
            gp_Dir nd = tri->Normal(i);
            gp_Vec nv(nd);
            nv.Transform(tr);
            if (reversed) nv.Reverse();
            m.positions.insert(m.positions.end(), {float(p.X()), float(p.Y()), float(p.Z())});
            m.normals.insert(m.normals.end(), {float(nv.X()), float(nv.Y()), float(nv.Z())});
        }
        for (int i = 1; i <= tri->NbTriangles(); ++i) {
            int a, b, c;
            tri->Triangle(i).Get(a, b, c);
            if (reversed) std::swap(b, c);
            m.indices.insert(m.indices.end(), {base + unsigned(a - 1), base + unsigned(b - 1), base + unsigned(c - 1)});
            m.triangleFace.push_back(faceIndex);
        }
    }
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& e = TopoDS::Edge(edges(i));
        if (BRep_Tool::Degenerated(e)) continue;
        try {
            BRepAdaptor_Curve curve(e);
            GCPnts_QuasiUniformDeflection pts(curve, opt.linearDeflection);
            if (!pts.IsDone()) continue;
            std::vector<float> line;
            for (int k = 1; k <= pts.NbPoints(); ++k) {
                gp_Pnt p = pts.Value(k);
                line.insert(line.end(), {float(p.X()), float(p.Y()), float(p.Z())});
            }
            m.edges.push_back(std::move(line));
        } catch (const Standard_Failure&) {
        }
    }
    return m;
}

// [PERF-19] fn(0..n-1) on up to ROBOTCAD_THREADS (default: all cores) threads; the first exception is
// rethrown here after all have finished.
void forEachInParallel(size_t n, const std::function<void(size_t)>& fn) {
    int threads = int(std::max(1u, std::thread::hardware_concurrency()));
    if (const char* e = std::getenv("ROBOTCAD_THREADS")) threads = std::max(1, std::atoi(e));
    threads = int(std::min<size_t>(size_t(threads), n));
    if (threads <= 1) {
        for (size_t i = 0; i < n; ++i) fn(i);
        return;
    }
    std::atomic<size_t> next{0};
    std::exception_ptr first;
    std::mutex m;
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t)
        pool.emplace_back([&] {
            for (size_t i; (i = next.fetch_add(1)) < n;) {
                try {
                    fn(i);
                } catch (...) {
                    std::lock_guard<std::mutex> lock(m);
                    if (!first) first = std::current_exception();
                }
            }
        });
    for (auto& th : pool) th.join();
    if (first) std::rethrow_exception(first);
}

bool validSolidUncached(const TopoDS_Shape& s, std::string& why, double& volume) {
    solver::profile::Scope ps(solver::profile::SolidChecks);
    BRepCheck_Analyzer an(s);
    if (!an.IsValid()) { why = "the result is not a valid solid"; return false; }
    GProp_GProps props;
    BRepGProp::VolumeProperties(s, props);
    volume = props.Mass();
    if (!(volume > 1e-9)) { why = "the result has no volume (" + std::to_string(volume) + " mm^3)"; return false; }
    return true;
}

// [PERF-19] The check of a shape is a function of the shape alone, and a body is checked again by every
// modifier that takes it as a target (its volume before the cut): the answers of recent shapes are kept,
// by identity (TShape, location, orientation). An entry holds its shape, so its TShape is not reused by
// another while it is there; a bound keeps it small. ROBOTCAD_VERIFY recomputes and compares.
struct SolidCheck { TopoDS_Shape shape; bool ok; std::string why; double volume; };
struct SolidCheckCache {
    std::mutex mutex;
    std::multimap<const void*, SolidCheck> entries;
};
SolidCheckCache& solidCheckCache() {
    static SolidCheckCache c;
    return c;
}

bool validSolid(const TopoDS_Shape& s, std::string& why, double& volume) {
    if (s.IsNull()) return validSolidUncached(s, why, volume);
    SolidCheckCache& c = solidCheckCache();
    const void* key = s.TShape().get();
    {
        std::lock_guard<std::mutex> lock(c.mutex);
        auto [lo, hi] = c.entries.equal_range(key);
        for (auto it = lo; it != hi; ++it)
            if (it->second.shape.IsEqual(s)) {
                why = it->second.why;
                volume = it->second.volume;
                return it->second.ok;
            }
    }
    std::string w;
    double v = 0;
    const bool ok = validSolidUncached(s, w, v);
    std::lock_guard<std::mutex> lock(c.mutex);
    if (c.entries.size() >= 1024) c.entries.clear();
    c.entries.emplace(key, SolidCheck{s, ok, w, v});
    why = w;
    volume = v;
    return ok;
}

} // namespace

Mesh tessellateShape(const TopoDS_Shape& shape, const BuildOptions& opt) { return tessellate(shape, opt, nullptr); }

double largestCurvedFaceSize(const TopoDS_Shape& shape) {
    double largest = 0;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
        const TopoDS_Face& f = TopoDS::Face(ex.Current());
        if (BRepAdaptor_Surface(f, false).GetType() == GeomAbs_Plane) continue;   // flat: a few triangles at any size
        {   // flat in fact (an extruded straight spline, a planar B-spline face)
            TopLoc_Location loc;
            Handle(Geom_Surface) surf = BRep_Tool::Surface(f, loc);
            if (!surf.IsNull() && GeomLib_IsPlanarSurface(surf, 1e-6).IsPlanar()) continue;
        }
        Bnd_Box box;
        BRepBndLib::Add(f, box, false);
        if (box.IsVoid()) continue;
        double x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);
        largest = std::max(largest, std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0)));
    }
    return largest;
}

double meshToleranceOf(const Body& b, const BuildOptions& opt) {
    return opt.overrideTolerance || !(b.meshTolerance > 0) ? opt.linearDeflection : b.meshTolerance;
}

Mesh tessellateBody(const Body& b, const BuildOptions& opt) {
    BuildOptions o = opt;
    o.linearDeflection = meshToleranceOf(b, opt);
    Mesh m = tessellate(*b.shape, o, b.labels.get());
    // [CAB-2] A wire has no outline: its lofted sections would draw as rings all along it.
    if (!b.route.empty()) m.edges.clear();
    return m;
}

namespace {
// [PERF-13] Meshes by shape identity. A part whose shape an edit did not change keeps its TShape (build
// cache, step nodes), so its display mesh is reused even when a key above it changed (any edit of the
// Component that places it). Keyed by the shape (TShape, orientation, location), the tolerances, and
// whether face labels number the triangles. Entries hold their shape and are dropped once nothing else
// holds it. ROBOTCAD_MESH_CACHE=off; verify mode meshes again and compares.
struct MeshKey {
    const void* tshape = nullptr;
    int orientation = 0;
    std::array<double, 12> trsf{};
    double linear = 0, angular = 0;
    bool labelled = false;
    auto operator<=>(const MeshKey&) const = default;
};
struct MeshEntry {
    Mesh mesh;
    TopoDS_Shape shape;   // held, so that the address behind the key cannot be reused
    size_t bytes = 0;
};
struct MeshCache {
    std::mutex mutex;
    std::map<MeshKey, MeshEntry> entries;
    size_t bytes = 0;
};
MeshCache& meshCache() {
    static MeshCache c;
    return c;
}
bool meshCacheOn() {
    static const bool on = [] {
        const char* e = std::getenv("ROBOTCAD_MESH_CACHE");
        return !(e && std::string(e) == "off");
    }();
    return on;
}
size_t meshBytes(const Mesh& m) {
    size_t n = (m.positions.size() + m.normals.size()) * sizeof(float) + m.indices.size() * sizeof(unsigned) +
               m.triangleFace.size() * sizeof(int);
    for (auto& e : m.edges) n += e.size() * sizeof(float);
    return n;
}
bool verifyMode();
} // namespace

std::atomic<std::uint64_t> meshHits{0};
std::uint64_t meshCacheHits() { return meshHits.load(); }

// Drops the meshes of shapes that nothing but the mesh cache holds any more.
void sweepMeshCache() {
    if (!meshCacheOn()) return;
    MeshCache& c = meshCache();
    std::lock_guard<std::mutex> lock(c.mutex);
    std::map<const void*, int> held;
    for (auto& [k, e] : c.entries) ++held[e.shape.TShape().get()];
    for (auto it = c.entries.begin(); it != c.entries.end();) {
        const bool dead = it->second.shape.TShape()->GetRefCount() <= held[it->second.shape.TShape().get()];
        if (dead) {
            c.bytes -= it->second.bytes;
            it = c.entries.erase(it);
        } else {
            ++it;
        }
    }
}

Mesh meshOfBody(const Body& b, const BuildOptions& opt) {
    if (!meshCacheOn() || !b.shape) return tessellateBody(b, opt);
    MeshKey k;
    k.tshape = b.shape->TShape().get();
    k.orientation = int(b.shape->Orientation());
    const gp_Trsf t = b.shape->Location().Transformation();
    for (int r = 1; r <= 3; ++r)
        for (int col = 1; col <= 4; ++col) k.trsf[size_t((r - 1) * 4 + col - 1)] = t.Value(r, col);
    k.linear = meshToleranceOf(b, opt);
    k.angular = opt.angularDeflection;
    k.labelled = b.labels != nullptr;
    MeshCache& c = meshCache();
    std::optional<Mesh> hit;
    {
        std::lock_guard<std::mutex> lock(c.mutex);
        if (auto it = c.entries.find(k); it != c.entries.end()) hit = it->second.mesh;
    }
    if (hit) {
        solver::profile::add(solver::profile::MeshCacheHits);
        meshHits.fetch_add(1, std::memory_order_relaxed);
        if (verifyMode()) {
            const Mesh fresh = tessellateBody(b, opt);
            if (fresh.positions != hit->positions || fresh.indices != hit->indices || fresh.triangleFace != hit->triangleFace) {
                std::fprintf(stderr, "mesh cache mismatch for %s/%s: %zu triangles cached, %zu fresh\n", b.instance.c_str(), b.name.c_str(),
                             hit->indices.size() / 3, fresh.indices.size() / 3);
                std::abort();
            }
        }
        return std::move(*hit);
    }
    Mesh m = tessellateBody(b, opt);
    std::lock_guard<std::mutex> lock(c.mutex);
    constexpr size_t kMaxMeshCacheBytes = size_t(1) << 30;   // a bound only; the sweep keeps it to live shapes
    if (c.bytes > kMaxMeshCacheBytes) {
        c.entries.clear();
        c.bytes = 0;
    }
    MeshEntry e{m, *b.shape, meshBytes(m)};
    c.bytes += e.bytes;
    if (auto [it, fresh] = c.entries.emplace(k, std::move(e)); !fresh) c.bytes -= meshBytes(m);
    return m;
}

namespace {

constexpr double kFuzzy = 1e-5;   // [KRN-3] kernel fuzzy tolerance: far above the solver's, far below kMinFeatureSize

// OpenCASCADE's parallel mode for booleans (its guarantee: the same result as sequential).
// ROBOTCAD_PARALLEL_BOOLEANS=0 turns it off, to compare timings.
bool parallelBooleans() {
    static const bool on = [] {
        const char* e = std::getenv("ROBOTCAD_PARALLEL_BOOLEANS");
        return !(e && std::string(e) == "0");
    }();
    return on;
}
// [PERF-20] Evaluating anchors, expressions and conditions changes caches of the system (graph nodes) and
// of an anchor evaluator: steps that run at once take turns for it. Recursive: evaluations nest.
std::recursive_mutex& evalMutex() {
    static std::recursive_mutex m;
    return m;
}
bool holdsLocked(const std::string& requires_, const Component& comp, const eval::ParamValues& params) {
    std::lock_guard<std::recursive_mutex> lock(evalMutex());
    return eval::requiresHolds(requires_, comp, params);
}
// Arguments, tools, fuzzy value and parallel mode, set before the one Build() (the constructors
// that take shapes build at once, and a later Build() computed everything a second time).
void setUpBoolean(BRepAlgoAPI_BooleanOperation& op, const TopoDS_Shape& argument, const TopoDS_Shape& tool) {
    TopTools_ListOfShape args, tools;
    args.Append(argument);
    tools.Append(tool);
    op.SetArguments(args);
    op.SetTools(tools);
    op.SetFuzzyValue(kFuzzy);
    op.SetRunParallel(parallelBooleans());
    // [PERF-13] Children are placed by location, so their shapes are shared with the build cache (and
    // between instances of one Component): a boolean must never change its inputs.
    op.SetNonDestructive(true);
}

void setShape(Body& b, const TopoDS_Shape& s, FaceLabelsPtr labels) {
    b.shape = std::make_shared<TopoDS_Shape>(s);
    b.labels = std::move(labels);
    b.through.reset();
    b.mesh = Mesh{};   // re-tessellated at the end
    Bnd_Box box;
    BRepBndLib::AddOptimal(s, box, false, false);
    if (!box.IsVoid()) {
        double x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);
        b.bboxMin[0] = x0; b.bboxMin[1] = y0; b.bboxMin[2] = z0;
        b.bboxMax[0] = x1; b.bboxMax[1] = y1; b.bboxMax[2] = z1;
    }
}

std::string bodyKey(const Body& b) { return b.instance.empty() ? b.name : b.instance + "/" + b.name; }

// A layer path in this Component: own layer, or an instance's exposed layer, to
// (instance path, layer name) of the bodies it denotes.
std::optional<std::pair<std::string, std::string>> resolveLayer(const eval::ComponentSystem& cs, const std::string& path,
                                                                std::string& why) {
    std::lock_guard<std::recursive_mutex> lock(evalMutex());
    const Component& comp = cs.component();
    if (comp.layer(path)) return std::make_pair(std::string(), path);
    auto dot = path.find('.');
    if (dot == std::string::npos) {
        std::vector<std::string> names;
        for (auto& l : comp.layers) names.push_back(l.name);
        why = comp.qualifiedName + " has no layer `" + path + "`";
        auto sug = expr::suggestNames(path, names);
        if (!sug.empty()) why += "; did you mean `" + sug[0] + "`?";
        return std::nullopt;
    }
    std::string inst = path.substr(0, dot), rest = path.substr(dot + 1);
    const eval::ComponentSystem* child = cs.child(inst);
    if (!child) {
        why = comp.instance(inst) ? "instance `" + inst + "` does not exist here (its `requires` is false)"
                                  : comp.qualifiedName + " has no instance `" + inst + "`";
        return std::nullopt;
    }
    auto member = child->exposedMember("layer", rest, &why);
    if (!member) return std::nullopt;
    auto r = resolveLayer(*child, *member, why);
    if (!r) return std::nullopt;
    r->first = r->first.empty() ? inst : inst + "/" + r->first;
    return r;
}

bool bodyIn(const Body& b, const std::pair<std::string, std::string>& where) {
    return b.route.empty() && b.instance == where.first && b.layer == where.second;
}

double minDistance(const TopoDS_Shape& a, const TopoDS_Shape& b) {
    BRepExtrema_DistShapeShape d(a, b);
    return d.IsDone() ? d.Value() : -1.0;
}

std::vector<TopoDS_Shape> solidsOf(const TopoDS_Shape& s) {
    std::vector<TopoDS_Shape> out;
    for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) out.push_back(ex.Current());
    return out;
}

// Which sketch entity each edge of a profile face comes from [LBL-1]. Wire
// building and face fixing may copy or split edges, so edges are matched to the
// source curves by their midpoint.
std::vector<std::pair<TopoDS_Edge, std::string>> nameProfileEdges(const TopoDS_Shape& face,
                                                                  const std::vector<std::pair<TopoDS_Edge, std::string>>& sources) {
    std::vector<std::pair<TopoDS_Edge, std::string>> out;
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(face, TopAbs_EDGE, edges);
    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& e = TopoDS::Edge(edges(i));
        if (BRep_Tool::Degenerated(e)) continue;
        std::string name;
        for (auto& [src, n] : sources)
            if (src.IsSame(e)) name = n;
        if (name.empty()) {
            gp_Pnt mid;
            try {
                BRepAdaptor_Curve c(e);
                mid = c.Value((c.FirstParameter() + c.LastParameter()) / 2);
            } catch (const Standard_Failure&) {
                continue;
            }
            TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(mid);
            double best = 1e300;
            for (auto& [src, n] : sources) {
                BRepExtrema_DistShapeShape d(v, src);
                if (d.IsDone() && d.Value() < best) { best = d.Value(); name = n; }
            }
        }
        out.push_back({e, name});
    }
    return out;
}

// Labels of a prism or revolution: each profile edge generates a side face; the
// profile itself is the start face and its copy at the far end the end face.
template <class Maker>
FaceLabelsPtr labelSwept(Maker& mk, const TopoDS_Shape& result, const std::vector<std::pair<TopoDS_Edge, FaceLabel>>& sides,
                         const FaceLabel* start, const FaceLabel* end) {
    std::vector<std::pair<TopoDS_Shape, FaceLabel>> tagged;
    for (auto& [edge, label] : sides) {
        try {
            for (TopTools_ListOfShape::Iterator it(mk.Generated(edge)); it.More(); it.Next())
                if (it.Value().ShapeType() == TopAbs_FACE) tagged.push_back({it.Value(), label});
        } catch (const Standard_Failure&) {
        }
    }
    auto addAll = [&](const TopoDS_Shape& s, const FaceLabel& l) {
        for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) tagged.push_back({ex.Current(), l});
    };
    try {
        if (start && !mk.FirstShape().IsNull()) addAll(mk.FirstShape(), *start);
        if (end && !mk.LastShape().IsNull()) addAll(mk.LastShape(), *end);
    } catch (const Standard_Failure&) {
    }
    return labelFaces(result, [&](const TopoDS_Face& f) {
        LabelSet ls;
        for (auto& [face, l] : tagged)
            if (face.IsSame(f)) ls.push_back(l);
        return ls;
    });
}

double bboxMinExtent(const TopoDS_Shape& s) {
    Bnd_Box box;
    BRepBndLib::AddOptimal(s, box, false, false);
    if (box.IsVoid()) return 0;
    double x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    return std::min({x1 - x0, y1 - y0, z1 - z0});
}

} // namespace

// [MOD-4] A through operand sized to pass through `target` (beyond its far side, so
// that no face of the operand lies on a face of the target).
std::optional<LabelledShape> sizeThrough(const Through& t, const Bnd_Box& target) {
    if (target.IsVoid()) return std::nullopt;
    Bnd_Box fb;
    BRepBndLib::Add(*t.faces, fb);
    double fx0, fy0, fz0, fx1, fy1, fz1, x0, y0, z0, x1, y1, z1;
    fb.Get(fx0, fy0, fz0, fx1, fy1, fz1);
    target.Get(x0, y0, z0, x1, y1, z1);
    gp_Vec d(t.dir[0], t.dir[1], t.dir[2]);
    gp_Pnt p0((fx0 + fx1) / 2, (fy0 + fy1) / 2, (fz0 + fz1) / 2);
    double dmin = 1e300, dmax = -1e300;
    for (int i = 0; i < 8; ++i) {
        gp_Pnt c((i & 1) ? x1 : x0, (i & 2) ? y1 : y0, (i & 4) ? z1 : z0);
        double s = gp_Vec(p0, c).Dot(d);
        dmin = std::min(dmin, s);
        dmax = std::max(dmax, s);
    }
    // It ends 1 mm beyond the target's far side: far above the kernel's fuzzy
    // tolerance, so no face of the operand lies on a face of the target [KRN-3].
    const double margin = 1.0;
    double from = t.symmetric ? std::min(0.0, dmin) - margin : 0.0;
    double to = dmax + margin;
    if (to <= from + kMinFeatureSize) return std::nullopt;
    gp_Trsf shift;
    shift.SetTranslation(d * from);
    BRepBuilderAPI_Transform moved(*t.faces, shift, true);
    TopoDS_Shape base = moved.Shape();
    BRepPrimAPI_MakePrism prism(base, d * (to - from));
    if (!prism.IsDone()) return std::nullopt;
    std::vector<std::pair<TopoDS_Edge, FaceLabel>> sides;
    for (auto& [e, l] : t.sideLabels) {
        TopoDS_Shape m = moved.ModifiedShape(e);
        if (!m.IsNull() && m.ShapeType() == TopAbs_EDGE) sides.push_back({TopoDS::Edge(m), l});
    }
    return LabelledShape{prism.Shape(), labelSwept(prism, prism.Shape(), sides, &t.startLabel, &t.endLabel)};
}

namespace {

// Fuses shapes with the kernel's fuzzy tolerance; nullopt on failure.
std::optional<LabelledShape> fuseAll(const std::vector<LabelledShape>& shapes, std::string& err) {
    if (shapes.empty()) return std::nullopt;
    if (shapes.size() == 1) return shapes[0];
    TopTools_ListOfShape args, tools;
    args.Append(shapes[0].shape);
    for (size_t i = 1; i < shapes.size(); ++i) tools.Append(shapes[i].shape);
    BRepAlgoAPI_Fuse fuse;
    fuse.SetArguments(args);
    fuse.SetTools(tools);
    fuse.SetFuzzyValue(kFuzzy);
    fuse.SetRunParallel(parallelBooleans());
    fuse.SetNonDestructive(true);   // the inputs may be shared (children placed by location)
    fuse.Build();
    if (!fuse.IsDone() || fuse.HasErrors()) {
        err = "the boolean operation did not complete";
        return std::nullopt;
    }
    fuse.SimplifyResult();   // one face where the merged bodies met on a common plane or surface
    return LabelledShape{fuse.Shape(), carryLabels(fuse, shapes, fuse.Shape())};
}

} // namespace

// [LAY-6, KRN-2, KRN-4, KRN-5] Layers of this Component that collect child layers:
// the listed bodies are taken out of their instances and fused with the layer's own.
void applyMerges(const Project& project, eval::ComponentSystem& cs, BuildResult& res) {
    const Component& comp = cs.component();
    const std::string& qn = comp.qualifiedName;
    for (auto& layer : comp.layers) {
        if (layer.merge.empty() || !eval::requiresHolds(layer.requires_, comp, cs.params())) continue;
        std::string what = "layer `" + layer.name + "`";
        auto problem = [&](const std::string& code, const std::string& msg, const std::string& hint, bool design = true) {
            Problem p;
            p.code = code;
            p.component = qn;
            p.message = what + ": " + msg + (design ? "" : " (likely a limitation of the geometry kernel)");
            p.hint = hint;
            p.guide = "layers";
            p.members = {layer.name};
            res.problems.push_back(p);
        };
        std::vector<size_t> members;   // indices into res.bodies
        bool bad = false;
        for (size_t i = 0; i < res.bodies.size(); ++i)
            if (res.bodies[i].instance.empty() && res.bodies[i].layer == layer.name && !res.bodies[i].through) members.push_back(i);
        for (auto& path : layer.merge) {
            std::string why;
            auto where = resolveLayer(cs, path, why);
            if (!where) {
                problem("unknown_layer", "cannot merge `" + path + "`: " + why, "expose the layer in the child and name it as instance.layer");
                bad = true;
                continue;
            }
            const eval::ComponentSystem* owner = cs.systemAt(where->first);
            const Layer* src = owner ? owner->component().layer(where->second) : nullptr;
            if (src && (src->kind != layer.kind || src->material != layer.material)) {
                problem("merge_material", "cannot merge `" + path + "`: it is a " +
                                              (src->kind == "material" ? "material layer of " + src->material : "construction layer") +
                                              ", but this layer is " +
                                              (layer.kind == "material" ? "a material layer of " + layer.material : "a construction layer"),
                        "a body has exactly one material [LAY-4]; merge only layers of the same material");
                bad = true;
                continue;
            }
            bool any = false;
            for (size_t i = 0; i < res.bodies.size(); ++i)
                if (bodyIn(res.bodies[i], *where)) { members.push_back(i); any = true; }
            if (!any) problem("merge_empty", "`" + path + "` has no bodies to merge", "check that the child builds geometry in that layer");
        }
        if (bad || members.size() < 2) {
            // Only own bodies (or nothing): the layer stays as it is.
            if (!bad && members.size() == 1 && !res.bodies[members[0]].instance.empty()) {
                Body& b = res.bodies[members[0]];   // a single child body moves into this layer
                b.instance.clear();
                b.layer = b.name = layer.name;
            }
            continue;
        }
        // [KRN-4] Touching or clearly apart: a gap below the minimum feature size is ambiguous.
        std::vector<TopoDS_Shape> shapes;
        std::vector<LabelledShape> labelled;
        for (size_t i : members) {
            shapes.push_back(*res.bodies[i].shape);
            labelled.push_back({*res.bodies[i].shape, res.bodies[i].labels});
        }
        bool touching = false;
        for (size_t a = 0; a < shapes.size() && !bad; ++a)
            for (size_t b = a + 1; b < shapes.size(); ++b) {
                double d = minDistance(shapes[a], shapes[b]);
                if (d > kFuzzy && d < kMinFeatureSize) {
                    problem("ambiguous_gap", "`" + bodyKey(res.bodies[members[a]]) + "` and `" + bodyKey(res.bodies[members[b]]) +
                                                 "` are " + expr::formatNumber(d) + " mm apart, below the minimum feature size of " +
                                                 expr::formatNumber(kMinFeatureSize) + " mm",
                            "make them touch with a mate (coincidence), or move them clearly apart [KRN-4]");
                    bad = true;
                    break;
                }
                if (d >= 0 && d <= kFuzzy) touching = true;
            }
        if (bad) continue;
        std::string err;
        std::optional<LabelledShape> fused;
        try {
            fused = fuseAll(labelled, err);
        } catch (const Standard_Failure& e) {
            err = e.GetMessageString() ? e.GetMessageString() : "kernel exception";
        }
        if (!fused) {
            problem("kernel_failure", "fuse of the merged bodies failed: " + err, "try slightly different values", false);
            continue;
        }
        auto solids = solidsOf(fused->shape);
        // [KRN-5] Bodies that touch only along a line or at a point do not fuse into one solid.
        if (touching && solids.size() > 1) {
            size_t separate = 0;
            for (size_t a = 0; a < shapes.size(); ++a) {
                bool touchesAny = false;
                for (size_t b = 0; b < shapes.size(); ++b)
                    if (a != b && minDistance(shapes[a], shapes[b]) <= kFuzzy) touchesAny = true;
                separate += touchesAny ? 0 : 1;
            }
            if (solids.size() > separate + 1 || (solids.size() > 1 && separate == 0)) {
                problem("degenerate_contact", "some of the merged bodies touch only along a line or at a point, so they do not form one solid",
                        "make them overlap or share a face, or keep them in separate layers [KRN-5]");
                continue;
            }
        }
        // Replace the members by the fused result, in this layer.
        std::vector<std::string> features;
        Body proto = res.bodies[members[0]];
        for (size_t i : members)
            for (auto& f : res.bodies[i].features) features.push_back(res.bodies[i].instance.empty() ? f : res.bodies[i].instance + "/" + f);
        std::sort(members.rbegin(), members.rend());
        for (size_t i : members) res.bodies.erase(res.bodies.begin() + long(i));
        int index = 0;
        for (auto& solid : solids) {
            std::string why;
            double vol;
            ++index;
            Body b = proto;
            b.instance.clear();
            b.reference = false;
            b.layer = layer.name;
            b.name = solids.size() > 1 ? layer.name + "#" + std::to_string(index) : layer.name;
            b.construction = layer.kind == "construction";
            b.role = layer.role;
            b.material = layer.material;
            if (auto m = project.material(layer.material)) b.colour = m->colour;
            b.features = features;
            if (!validSolid(solid, why, vol)) {
                problem("geometry_invalid", "the merged body is not valid: " + why, "check the merged parts", false);
                continue;
            }
            setShape(b, solid, fused->labels ? restrictLabels(*fused->labels, solid) : nullptr);
            res.bodies.push_back(std::move(b));
        }
    }
}

// [MOD-*] Modifiers in file order: each cuts (or intersects) its target layers with
// its operand. Targets in instances change for this instance only [MOD-5].
void applyModifiers(const Project&, eval::ComponentSystem& cs, BuildResult& res, const std::string* only) {
    const Component& comp = cs.component();
    const std::string& qn = comp.qualifiedName;
    for (auto& m : comp.modifiers) {
        if (only && m.name != *only) continue;
        if (!holdsLocked(m.requires_, comp, cs.params())) continue;
        std::string what = "modifier `" + m.name + "` (" + m.op + " of `" + m.operand + "`)";
        auto problem = [&](const std::string& code, const std::string& msg, const std::string& hint,
                           Severity sev = Severity::Error, bool design = true) {
            Problem p;
            p.severity = sev;
            p.code = code;
            p.component = qn;
            p.message = what + ": " + msg + (design ? "" : " (likely a limitation of the geometry kernel)");
            p.hint = hint;
            p.guide = "layers";
            p.members = {m.name};
            res.problems.push_back(p);
        };
        // [BLD-1] A layer empty at this step whose own features come later in the build order: say so.
        auto laterFeatures = [&](const std::string& layer) -> std::string {
            std::string list;
            for (auto& f : comp.features)
                if (f.layer == layer && f.step > m.step) list += (list.empty() ? "`" : ", `") + f.name + "`";
            return list;
        };
        auto mergedAway = [&](const std::string& path) -> std::string {
            for (auto& l : comp.layers)
                for (auto& x : l.merge)
                    if (x == path) return l.name;
            return {};
        };
        std::string why;
        auto opWhere = resolveLayer(cs, m.operand, why);
        if (!opWhere) {
            problem("unknown_layer", "operand: " + why, "expose the layer in the child and name it as instance.layer");
            continue;
        }
        std::vector<size_t> operandBodies;
        for (size_t i = 0; i < res.bodies.size(); ++i)
            if (bodyIn(res.bodies[i], *opWhere)) operandBodies.push_back(i);
        if (operandBodies.empty()) {
            std::string into = mergedAway(m.operand), later = laterFeatures(m.operand);
            if (!into.empty())
                problem("empty_operand", "`" + m.operand + "` was merged into layer `" + into + "`; use that",
                        "check that the operand's features build geometry");
            else if (!later.empty())
                problem("empty_operand", "the operand layer has no bodies yet at this step: its features " + later +
                                             " come after the modifier in the build order (a feature added later goes "
                                             "after the modifiers already there)",
                        "add those features with {before: \"" + m.name + "\"}, or remove the modifier and add it again "
                        "after them");
            else problem("empty_operand", "the operand layer has no bodies", "check that the operand's features build geometry");
            continue;
        }
        for (auto& tpath : m.targets) {
            auto tWhere = resolveLayer(cs, tpath, why);
            if (!tWhere) {
                problem("unknown_layer", "target: " + why, "expose the layer in the child and name it as instance.layer");
                continue;
            }
            if (*tWhere == *opWhere) {
                problem("invalid_modifier", "the target `" + tpath + "` is the operand itself", "name another target layer");
                continue;
            }
            std::vector<size_t> targets;
            for (size_t i = 0; i < res.bodies.size(); ++i)
                if (bodyIn(res.bodies[i], *tWhere) && res.bodies[i].shape) targets.push_back(i);
            if (targets.empty()) {
                std::string into = mergedAway(tpath), later = laterFeatures(tpath);
                if (!into.empty())
                    problem("empty_target", "`" + tpath + "` was merged into layer `" + into + "`; target that layer",
                            "check the target's features");
                else if (!later.empty())
                    problem("empty_target", "the target `" + tpath + "` has no bodies yet at this step: its features " +
                                                later + " come after the modifier in the build order (a feature added "
                                                "later goes after the modifiers already there)",
                            "add those features with {before: \"" + m.name + "\"}, or remove the modifier and add it "
                            "again after them");
                else problem("empty_target", "the target `" + tpath + "` has no bodies", "check the target's features");
                continue;
            }
            // The operand, with through operands sized from these targets.
            Bnd_Box tbox;
            for (size_t i : targets) {   // the targets' stored boxes
                tbox.Update(res.bodies[i].bboxMin[0], res.bodies[i].bboxMin[1], res.bodies[i].bboxMin[2]);
                tbox.Update(res.bodies[i].bboxMax[0], res.bodies[i].bboxMax[1], res.bodies[i].bboxMax[2]);
            }
            BRep_Builder bb;
            TopoDS_Compound tool;
            bb.MakeCompound(tool);
            std::vector<LabelledShape> toolParts;
            bool ok = true;
            for (size_t i : operandBodies) {
                const Body& ob = res.bodies[i];
                if (ob.through) {
                    auto sized = sizeThrough(*ob.through, tbox);
                    if (!sized) {
                        problem("through_misses", "the through operand points away from `" + tpath + "`",
                                "reverse the operand's extrusion or move its sketch");
                        ok = false;
                        break;
                    }
                    bb.Add(tool, sized->shape);
                    toolParts.push_back(*sized);
                    // Shown (and measured) at the size it was used at; the recipe stays for other targets.
                    Body& keep = res.bodies[i];
                    keep.shape = std::make_shared<TopoDS_Shape>(sized->shape);
                    keep.labels = sized->labels;
                    keep.mesh = Mesh{};
                    Bnd_Box kb;
                    BRepBndLib::AddOptimal(sized->shape, kb, false, false);
                    if (!kb.IsVoid()) kb.Get(keep.bboxMin[0], keep.bboxMin[1], keep.bboxMin[2], keep.bboxMax[0], keep.bboxMax[1], keep.bboxMax[2]);
                } else if (ob.shape) {
                    bb.Add(tool, *ob.shape);
                    toolParts.push_back({*ob.shape, ob.labels});
                }
            }
            if (!ok) continue;
            // Every target body of the layer, in turn.
            std::vector<Body> produced;
            bool touchedAny = false;
            for (size_t i : targets) {
                Body& tb = res.bodies[i];
                std::string opName = m.op + " of `" + m.operand + "` from `" + bodyKey(tb) + "`";
                try {
                    double before = 0, after = 0, vol = 0;
                    std::string why2;
                    validSolid(*tb.shape, why2, before);
                    TopoDS_Shape out;
                    FaceLabelsPtr outLabels;
                    std::vector<LabelledShape> inputs = toolParts;
                    inputs.push_back({*tb.shape, tb.labels});
                    if (m.op == "intersect") {
                        BRepAlgoAPI_Common op;
                        setUpBoolean(op, *tb.shape, tool);
                        { solver::profile::Scope ps(solver::profile::BooleanBuilds); op.Build(); }
                        if (!op.IsDone() || op.HasErrors()) throw Standard_Failure("the boolean operation did not complete");
                        { solver::profile::Scope ps(solver::profile::BooleanSimplify); op.SimplifyResult(); }
                        out = op.Shape();
                        { solver::profile::Scope ps(solver::profile::BooleanLabels); outLabels = carryLabels(op, inputs, out); }
                    } else {
                        BRepAlgoAPI_Cut op;
                        setUpBoolean(op, *tb.shape, tool);
                        { solver::profile::Scope ps(solver::profile::BooleanBuilds); op.Build(); }
                        if (!op.IsDone() || op.HasErrors()) throw Standard_Failure("the boolean operation did not complete");
                        { solver::profile::Scope ps(solver::profile::BooleanSimplify); op.SimplifyResult(); }
                        out = op.Shape();
                        { solver::profile::Scope ps(solver::profile::BooleanLabels); outLabels = carryLabels(op, inputs, out); }
                    }
                    auto solids = solidsOf(out);
                    for (auto& s2 : solids) {
                        double v2;
                        std::string w2;
                        if (validSolid(s2, w2, v2)) after += v2;
                    }
                    if (std::fabs(after - before) > 1e-9 * std::max(1.0, before)) touchedAny = true;
                    if (solids.empty()) {
                        problem("removes_all", opName + " leaves nothing", "check the operand's size and position");
                        produced.push_back(tb);   // keep the target unchanged so the rest can still be shown
                        continue;
                    }
                    int index = 0;
                    for (auto& s2 : solids) {
                        std::string w2;
                        ++index;
                        // [KRN-4] A sliver thinner than the minimum feature size is not a part. The
                        // box is computed once here and kept on the body (tight boxes are slow).
                        Bnd_Box sb;
                        BRepBndLib::AddOptimal(s2, sb, false, false);
                        double ext = 0;
                        double bx0 = 0, by0 = 0, bz0 = 0, bx1 = 0, by1 = 0, bz1 = 0;
                        if (!sb.IsVoid()) {
                            sb.Get(bx0, by0, bz0, bx1, by1, bz1);
                            ext = std::min({bx1 - bx0, by1 - by0, bz1 - bz0});
                        }
                        if (ext < kMinFeatureSize) {
                            problem("sliver", opName + " leaves a sliver thinner than " + expr::formatNumber(kMinFeatureSize) + " mm",
                                    "make the cut coincide exactly with the face (a constraint), or keep clearly away from it [KRN-4]");
                            continue;
                        }
                        if (!validSolid(s2, w2, vol)) {
                            problem("geometry_invalid", opName + ": " + w2, "try slightly different values", Severity::Error, false);
                            continue;
                        }
                        Body nb = tb;
                        nb.name = solids.size() > 1 ? tb.layer + "#" + std::to_string(index) : tb.layer;
                        nb.features.push_back(m.name);
                        nb.shape = std::make_shared<TopoDS_Shape>(s2);
                        nb.labels = outLabels ? restrictLabels(*outLabels, s2) : nullptr;
                        nb.through.reset();
                        nb.mesh = Mesh{};
                        nb.bboxMin[0] = bx0; nb.bboxMin[1] = by0; nb.bboxMin[2] = bz0;
                        nb.bboxMax[0] = bx1; nb.bboxMax[1] = by1; nb.bboxMax[2] = bz1;
                        produced.push_back(std::move(nb));
                    }
                } catch (const Standard_Failure& e) {
                    problem("kernel_failure", opName + " failed: " + (e.GetMessageString() ? e.GetMessageString() : "kernel exception"),
                            "try slightly different values or another construction", Severity::Error, false);
                    produced.push_back(tb);
                }
            }
            if (!touchedAny)
                problem("modifier_misses", "it does not touch `" + tpath + "`: nothing was removed",
                        "check where the operand is (render_view with both layers)", Severity::Warning);
            std::sort(targets.rbegin(), targets.rend());
            for (size_t i : targets) res.bodies.erase(res.bodies.begin() + long(i));
            std::set<std::pair<std::string, std::string>> renumber;   // (instance, layer) of the results
            for (auto& b : produced) {
                renumber.insert({b.instance, b.layer});
                b.seq = res.nextSeq++;
                res.bodies.push_back(std::move(b));
            }
            // Bodies are numbered per layer, not per target: two bodies of one layer that each stay one
            // piece must not both be called by the bare layer name.
            for (auto& [inst, lay] : renumber) {
                std::vector<Body*> same;
                for (auto& b : res.bodies)
                    if (b.instance == inst && b.layer == lay) same.push_back(&b);
                for (size_t k = 0; k < same.size(); ++k)
                    same[k]->name = same.size() > 1 ? lay + "#" + std::to_string(k + 1) : lay;
            }
            // operandBodies indices may have shifted
            operandBodies.clear();
            for (size_t i = 0; i < res.bodies.size(); ++i)
                if (bodyIn(res.bodies[i], *opWhere)) operandBodies.push_back(i);
        }
    }
}

// [PERF-18] A run of consecutive cut modifiers with the same single target, as one boolean with all their
// operands as tools: the target is intersected once instead of once per modifier (the dog's body frame takes
// 21 cuts, a leg 16). Exactly what the modifiers do one by one when they cut disjoint places; whenever the
// precise per-modifier answer matters (a modifier that misses, nothing left, a sliver, an invalid solid, a
// kernel failure, an operand or target that does not resolve) it returns false and changes nothing, and the
// caller applies them one by one, which reports that answer. ROBOTCAD_BATCH_CUTS=0 turns it off.
// [PERF-20] Independent steps at once (ROBOTCAD_PARALLEL_STEPS=0: one after another; geom::setParallelSteps).
std::atomic<int>& parallelStepsSetting() {   // -1: from the environment
    static std::atomic<int> v{-1};
    return v;
}
bool parallelStepsOn() {
    const int v = parallelStepsSetting().load();
    if (v >= 0) return v == 1;
    static const bool env = [] {
        const char* e = std::getenv("ROBOTCAD_PARALLEL_STEPS");
        return !(e && std::string(e) == "0");
    }();
    return env;
}
// Steps running at once: each boolean is itself parallel (OCCT), so a few, not one per core.
int stepThreads() {
    int n = std::max(1, int(std::thread::hardware_concurrency()) / 2);
    if (const char* e = std::getenv("ROBOTCAD_THREADS")) n = std::max(1, std::atoi(e));
    return std::min(n, 4);
}

std::atomic<int>& batchCutsSetting() {   // -1: from the environment
    static std::atomic<int> v{-1};
    return v;
}
bool batchCutsOn() {
    static const bool env = [] {
        const char* e = std::getenv("ROBOTCAD_BATCH_CUTS");
        return !(e && std::string(e) == "0");
    }();
    const int v = batchCutsSetting().load();
    return v < 0 ? env : v != 0;
}

std::atomic<uint64_t>& cutRunCount() {
    static std::atomic<uint64_t> n{0};
    return n;
}

bool applyCutRun(eval::ComponentSystem& cs, BuildResult& res, const std::vector<const Modifier*>& run) {
    if (run.size() < 2) return false;
    const std::string& tpath = run.front()->targets.front();
    std::string why;
    auto tWhere = resolveLayer(cs, tpath, why);
    if (!tWhere) return false;
    std::vector<size_t> targets;
    for (size_t i = 0; i < res.bodies.size(); ++i)
        if (bodyIn(res.bodies[i], *tWhere) && res.bodies[i].shape) targets.push_back(i);
    if (targets.empty()) return false;
    Bnd_Box tbox;
    for (size_t i : targets) {
        tbox.Update(res.bodies[i].bboxMin[0], res.bodies[i].bboxMin[1], res.bodies[i].bboxMin[2]);
        tbox.Update(res.bodies[i].bboxMax[0], res.bodies[i].bboxMax[1], res.bodies[i].bboxMax[2]);
    }
    BRep_Builder bb;
    TopoDS_Compound tool;
    bb.MakeCompound(tool);
    std::vector<LabelledShape> toolParts;
    std::vector<std::vector<TopoDS_Shape>> toolsOf(run.size());   // each modifier's tool shapes
    std::vector<std::pair<size_t, LabelledShape>> sizedKeep;      // through operands, shown at the size used
    for (size_t k = 0; k < run.size(); ++k) {
        auto opWhere = resolveLayer(cs, run[k]->operand, why);
        if (!opWhere || *opWhere == *tWhere) return false;
        bool any = false;
        for (size_t i = 0; i < res.bodies.size(); ++i) {
            const Body& ob = res.bodies[i];
            if (!bodyIn(ob, *opWhere)) continue;
            if (ob.through) {
                auto sized = sizeThrough(*ob.through, tbox);
                if (!sized) return false;
                bb.Add(tool, sized->shape);
                toolParts.push_back(*sized);
                toolsOf[k].push_back(sized->shape);
                sizedKeep.push_back({i, *sized});
                any = true;
            } else if (ob.shape) {
                bb.Add(tool, *ob.shape);
                toolParts.push_back({*ob.shape, ob.labels});
                toolsOf[k].push_back(*ob.shape);
                any = true;
            }
        }
        if (!any) return false;
    }
    std::vector<Body> produced;
    try {
        // The tools fused first: tools that meet on a common face (screw holes starting on a recess's floor)
        // then leave no split faces in the target, as the cuts one by one would not.
        TopTools_ListOfShape fArgs, fTools;
        fArgs.Append(toolParts[0].shape);
        for (size_t k = 1; k < toolParts.size(); ++k) fTools.Append(toolParts[k].shape);
        BRepAlgoAPI_Fuse fuse;
        fuse.SetArguments(fArgs);
        fuse.SetTools(fTools);
        fuse.SetFuzzyValue(kFuzzy);
        fuse.SetRunParallel(parallelBooleans());
        fuse.SetNonDestructive(true);
        fuse.Build();
        if (!fuse.IsDone() || fuse.HasErrors()) return false;
        fuse.SimplifyResult();
        const TopoDS_Shape fused = fuse.Shape();
        const LabelledShape fusedTool{fused, carryLabels(fuse, toolParts, fused)};
        // A tool face as it is in the fused tool (pieces, or itself), for the history of the cut.
        auto inFused = [&](const TopoDS_Shape& f) {
            std::vector<TopoDS_Shape> out;
            const TopTools_ListOfShape& mod = fuse.Modified(f);
            if (!mod.IsEmpty())
                for (TopTools_ListIteratorOfListOfShape it(mod); it.More(); it.Next()) out.push_back(it.Value());
            else if (!fuse.IsDeleted(f))
                out.push_back(f);
            return out;
        };
        for (size_t i : targets) {
            const Body& tb = res.bodies[i];
            std::vector<LabelledShape> inputs{fusedTool, {*tb.shape, tb.labels}};
            BRepAlgoAPI_Cut op;
            setUpBoolean(op, *tb.shape, fused);
            op.Build();
            if (!op.IsDone() || op.HasErrors()) return false;
            op.SimplifyResult();
            const TopoDS_Shape out = op.Shape();
            // Each modifier must take something away: some face of its tool is in the result.
            for (auto& shapes : toolsOf) {
                bool touched = false;
                for (auto& sh : shapes) {
                    for (TopExp_Explorer ex(sh, TopAbs_FACE); ex.More() && !touched; ex.Next())
                        for (auto& f : inFused(ex.Current()))
                            if (!op.IsDeleted(f)) { touched = true; break; }
                    if (touched) break;
                }
                if (!touched) return false;
            }
            const FaceLabelsPtr outLabels = carryLabels(op, inputs, out);
            auto solids = solidsOf(out);
            if (solids.empty()) return false;
            int index = 0;
            for (auto& s2 : solids) {
                ++index;
                Bnd_Box sb;
                BRepBndLib::AddOptimal(s2, sb, false, false);
                if (sb.IsVoid()) return false;
                double bx0, by0, bz0, bx1, by1, bz1;
                sb.Get(bx0, by0, bz0, bx1, by1, bz1);
                if (std::min({bx1 - bx0, by1 - by0, bz1 - bz0}) < kMinFeatureSize) return false;
                std::string w2;
                double vol;
                if (!validSolid(s2, w2, vol)) return false;
                Body nb = tb;
                nb.name = solids.size() > 1 ? tb.layer + "#" + std::to_string(index) : tb.layer;
                for (auto* m : run) nb.features.push_back(m->name);
                nb.shape = std::make_shared<TopoDS_Shape>(s2);
                nb.labels = outLabels ? restrictLabels(*outLabels, s2) : nullptr;
                nb.through.reset();
                nb.mesh = Mesh{};
                nb.bboxMin[0] = bx0; nb.bboxMin[1] = by0; nb.bboxMin[2] = bz0;
                nb.bboxMax[0] = bx1; nb.bboxMax[1] = by1; nb.bboxMax[2] = bz1;
                produced.push_back(std::move(nb));
            }
        }
    } catch (const Standard_Failure&) {
        return false;
    }
    // Commit: as the modifiers one by one would leave it.
    for (auto& [i, sized] : sizedKeep) {
        Body& keep = res.bodies[i];
        keep.shape = std::make_shared<TopoDS_Shape>(sized.shape);
        keep.labels = sized.labels;
        keep.mesh = Mesh{};
        Bnd_Box kb;
        BRepBndLib::AddOptimal(sized.shape, kb, false, false);
        if (!kb.IsVoid()) kb.Get(keep.bboxMin[0], keep.bboxMin[1], keep.bboxMin[2], keep.bboxMax[0], keep.bboxMax[1], keep.bboxMax[2]);
    }
    std::sort(targets.rbegin(), targets.rend());
    for (size_t i : targets) res.bodies.erase(res.bodies.begin() + long(i));
    std::set<std::pair<std::string, std::string>> renumber;
    for (auto& b : produced) {
        renumber.insert({b.instance, b.layer});
        b.seq = res.nextSeq++;
        res.bodies.push_back(std::move(b));
    }
    for (auto& [inst, lay] : renumber) {
        std::vector<Body*> same;
        for (auto& b : res.bodies)
            if (b.instance == inst && b.layer == lay) same.push_back(&b);
        for (size_t k = 0; k < same.size(); ++k) same[k]->name = same.size() > 1 ? lay + "#" + std::to_string(k + 1) : lay;
    }
    return true;
}

void setBatchCuts(bool on) { batchCutsSetting().store(on ? 1 : 0); }
void setParallelSteps(bool on) { parallelStepsSetting().store(on ? 1 : 0); }

std::vector<Problem> checkKeepOuts(const std::string& component, const BuildResult& built) {
    std::vector<Problem> out;
    for (auto& k : built.bodies) {
        if (k.role != "keep_out" || !k.shape) continue;
        for (auto& m : built.bodies) {
            if (m.construction || m.reference || !m.shape || !m.route.empty()) continue;
            // The instance that declares a keep-out may occupy it itself.
            if (!k.instance.empty() && (m.instance == k.instance || m.instance.rfind(k.instance + "/", 0) == 0)) continue;
            if (k.instance.empty() && m.instance.empty()) continue;
            try {
                BRepAlgoAPI_Common common;
                setUpBoolean(common, *k.shape, *m.shape);
                common.Build();
                if (!common.IsDone()) continue;
                double vol = 0;
                for (auto& s : solidsOf(common.Shape())) {
                    GProp_GProps g;
                    BRepGProp::VolumeProperties(s, g);
                    vol += g.Mass();
                }
                if (vol <= std::pow(kMinFeatureSize, 3)) continue;
                Bnd_Box box;
                BRepBndLib::AddOptimal(common.Shape(), box, false, false);
                double x0, y0, z0, x1, y1, z1;
                box.Get(x0, y0, z0, x1, y1, z1);
                Problem p;
                p.code = "keep_out_violated";
                p.component = component;
                auto num = [](double v) {
                    char buf[40];
                    std::snprintf(buf, sizeof buf, "%.10g", std::fabs(v) < 1e-9 ? 0.0 : v);
                    return std::string(buf);
                };
                p.message = "part `" + bodyKey(m) + "` enters the keep-out `" + bodyKey(k) + "`; the overlap spans " +
                            num(x1 - x0) + " x " + num(y1 - y0) + " x " + num(z1 - z0) + " mm, from (" + num(x0) + ", " +
                            num(y0) + ", " + num(z0) + ")";
                p.hint = "move the part, or cut it with the keep-out volume if that is the intent";
                p.guide = "layers";
                p.members = {bodyKey(m), bodyKey(k)};
                out.push_back(p);
            } catch (const Standard_Failure&) {
            }
        }
    }
    return out;
}

namespace {
// The layer path that names a body's layer in the built Component, and what has to be exposed for it.
std::string layerPathOf(const Body& b, std::string& needs) {
    if (b.instance.empty()) return b.layer;
    const auto slash = b.instance.find('/');
    if (slash == std::string::npos) {
        needs = "`" + b.instance + "` must expose its layer `" + b.layer + "` (expose_layer)";
        return b.instance + "." + b.layer;
    }
    needs = "layer `" + b.layer + "` of `" + b.instance + "` must be exposed up to this level (expose_layer in each "
            "Component between), under the name used here";
    return b.instance.substr(0, slash) + "." + b.layer;
}

std::string identifierFrom(const std::string& s) {
    std::string out;
    for (char ch : s) out += std::isalnum(static_cast<unsigned char>(ch)) ? ch : '_';
    return out;
}

// [CD-1] The modifier that makes room for the smaller part in the larger one (the larger is usually the one with
// the pocket), written out: the operand is the smaller part's own (material) layer, which stays as it is.
std::string roomForHint(const std::string& component, const Body& a, const Body& b) {
    auto vol = [](const Body& x) {
        return (x.bboxMax[0] - x.bboxMin[0]) * (x.bboxMax[1] - x.bboxMin[1]) * (x.bboxMax[2] - x.bboxMin[2]);
    };
    const Body& inner = vol(a) <= vol(b) ? a : b;
    const Body& outer = &inner == &a ? b : a;
    std::string needsIn, needsOut;
    const std::string op = layerPathOf(inner, needsIn), target = layerPathOf(outer, needsOut);
    std::string t = "add_modifier(\"" + component + "\", \"room_for_" + identifierFrom(op) + "\", \"cut\", \"" + op +
                    "\", [\"" + target + "\"], \"Pocket in " + target + " for " + op + "\")";
    if (op == target)
        return "they are in one layer `" + op + "` but did not fuse; give one of them its own layer";
    t += " (it cuts all of `" + op + "` out of `" + target + "`; for the other way round, swap the two layers)";
    for (auto* n : {&needsIn, &needsOut})
        if (!n->empty()) t += "; " + *n;
    return t + " (guide \"layers\", Parts that overlap)";
}
} // namespace

namespace {
const eval::ComponentSystem* systemAtPath(const eval::ComponentSystem& root, const std::string& path) {
    const eval::ComponentSystem* s = &root;
    size_t from = 0;
    while (s && from < path.size()) {
        size_t to = path.find('/', from);
        if (to == std::string::npos) to = path.size();
        s = s->child(path.substr(from, to - from));
        from = to + 1;
    }
    return s;
}
bool motionDebug() {
    static const bool on = std::getenv("ROBOTCAD_MOTION_DEBUG") != nullptr;
    return on;
}
} // namespace

HomeFrames homeFrames(const BuildResult& atHome, const eval::ComponentSystem& home) {
    HomeFrames f;
    for (auto& u : home.system().unknowns) f.unknowns.push_back({u.path, int(u.role), u.value});
    for (auto& b : atHome.bodies) {
        if (b.instance.empty() || f.frames.count(b.instance)) continue;
        if (const eval::ComponentSystem* s = systemAtPath(home, b.instance)) {
            HomeFrames::Frame fr;
            s->worldTransform(fr.R, fr.t);
            f.frames.emplace(b.instance, fr);
        }
    }
    return f;
}

std::optional<BuildResult> movedToPose(const BuildResult& atHome, const eval::ComponentSystem& home,
                                       const eval::ComponentSystem& posed) {
    return movedToPose(atHome, homeFrames(atHome, home), posed);
}

std::optional<BuildResult> movedToPose(const BuildResult& atHome, const HomeFrames& home, const eval::ComponentSystem& posed,
                                       const MoveOptions& opt) {
    const auto& hu = home.unknowns;
    const auto& pu = posed.system().unknowns;
    if (hu.size() != pu.size()) {
        if (motionDebug()) std::fprintf(stderr, "movedToPose: %zu vs %zu unknowns\n", hu.size(), pu.size());
        return std::nullopt;
    }
    for (size_t i = 0; i < hu.size(); ++i) {
        if (hu[i].path != pu[i].path) {
            if (motionDebug()) std::fprintf(stderr, "movedToPose: path %s vs %s\n", hu[i].path.c_str(), pu[i].path.c_str());
            return std::nullopt;
        }
        if (hu[i].role != int(solver::UnknownRole::Dimension) && hu[i].role != int(solver::UnknownRole::Geometry)) continue;
        if (std::abs(hu[i].value - pu[i].value) > 1e-9 * std::max(1.0, std::abs(hu[i].value))) {
            if (motionDebug())
                std::fprintf(stderr, "movedToPose: %s (role %d) %.12g at home, %.12g posed\n", hu[i].path.c_str(),
                             hu[i].role, hu[i].value, pu[i].value);
            return std::nullopt;
        }
    }
    // Each instance's move from home to the pose: D = Rp * Rh^T (a rotation also for mirrored frames),
    // d = tp - D * th.
    struct Move {
        bool identity = true;
        Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
        Eigen::Vector3d d = Eigen::Vector3d::Zero();
        gp_Trsf tr;
    };
    std::map<std::string, Move> moves;
    auto moveOf = [&](const std::string& inst) -> const Move* {
        auto it = moves.find(inst);
        if (it != moves.end()) return &it->second;
        auto hf = home.frames.find(inst);
        const eval::ComponentSystem* ps = systemAtPath(posed, inst);
        if (hf == home.frames.end() || !ps) return nullptr;
        Eigen::Matrix3d Rp;
        Eigen::Vector3d tp;
        ps->worldTransform(Rp, tp);
        Move m;
        m.D = Rp * hf->second.R.transpose();
        m.d = tp - m.D * hf->second.t;
        m.identity = (m.D - Eigen::Matrix3d::Identity()).norm() < 1e-12 && m.d.norm() < 1e-9;
        if (!m.identity) {
            Eigen::Quaterniond qd(m.D);
            qd.normalize();
            m.tr.SetRotation(gp_Quaternion(qd.x(), qd.y(), qd.z(), qd.w()));
            m.tr.SetTranslationPart(gp_Vec(m.d.x(), m.d.y(), m.d.z()));
        }
        return &moves.emplace(inst, m).first->second;
    };
    auto movePoints = [](std::vector<float>& xyz, const Move& m, bool directions) {
        for (size_t i = 0; i + 2 < xyz.size(); i += 3) {
            Eigen::Vector3d p(xyz[i], xyz[i + 1], xyz[i + 2]);
            p = directions ? Eigen::Vector3d(m.D * p) : Eigen::Vector3d(m.D * p + m.d);
            xyz[i] = float(p.x());
            xyz[i + 1] = float(p.y());
            xyz[i + 2] = float(p.z());
        }
    };
    BuildResult out;
    out.problems = atHome.problems;
    out.bodies.reserve(atHome.bodies.size());
    // [CAB-2] Routes are laid again at the pose: a cable runs between links, nothing moves it rigidly. An
    // route's wires are consecutive in the build; the new ones take their place, so the order stays a rebuild's.
    // A route whose path is the same in its owner's frame (all its frames on one link) just moves with the owner.
    std::set<std::string> relaid;   // "instance/route" laid again
    for (const auto& hb : atHome.bodies) {
        if (!hb.route.empty()) {
            const std::string routeId = hb.instance + "/" + hb.route;
            if (relaid.count(routeId)) continue;   // its new wires are in already
            const eval::ComponentSystem* ps = systemAtPath(posed, hb.instance);
            if (!ps) return std::nullopt;
            const Route* decl = ps->component().route(hb.route);
            uint64_t key = 0;
            if (decl) {
                std::lock_guard<std::recursive_mutex> lock(evalMutex());
                key = routeKey(const_cast<eval::ComponentSystem&>(*ps), *decl);
            }
            if (key != 0 && key == hb.routeKey) goto rigid;   // its frames kept their places on the owner
            relaid.insert(routeId);
            Eigen::Matrix3d R;
            Eigen::Vector3d t;
            ps->worldTransform(R, t);
            std::vector<Problem> problems;
            std::vector<Body> wires;
            {
                std::lock_guard<std::recursive_mutex> lock(evalMutex());
                wires = routeBodies(ps->project(), const_cast<eval::ComponentSystem&>(*ps), R, t, problems, &hb.route,
                                    opt.quickRoutes && opt.meshes);
            }
            for (auto& p : problems) {
                bool known = false;
                for (auto& o : out.problems) known |= o.message == p.message;
                if (!known) out.problems.push_back(p);
            }
            for (auto& b : wires) {
                b.instance = hb.instance;
                b.reference = hb.reference;
                b.mirrored = hb.mirrored;
                b.meshTolerance = hb.meshTolerance;
                b.seq = hb.seq;
                if (opt.meshes && b.shape) b.mesh = tessellateBody(b);
                out.bodies.push_back(std::move(b));
            }
            continue;
        }
    rigid:
        Body b = hb;
        if (!opt.meshes) b.mesh = Mesh{};
        if (!b.instance.empty()) {
            const Move* m = moveOf(b.instance);
            if (!m) {
                if (motionDebug()) std::fprintf(stderr, "movedToPose: no system for %s\n", b.instance.c_str());
                return std::nullopt;
            }
            if (!m->identity) {
                if (b.through) {
                    // A through operand not yet sized: its direction and profile edges move like a shape.
                    auto t2 = std::make_shared<Through>(*b.through);
                    Eigen::Vector3d d = m->D * Eigen::Vector3d(b.through->dir[0], b.through->dir[1], b.through->dir[2]);
                    for (int k = 0; k < 3; ++k) t2->dir[k] = d[k];
                    BRepBuilderAPI_Transform mv(*b.through->faces, m->tr, true);
                    t2->faces = std::make_shared<TopoDS_Shape>(mv.Shape());
                    t2->sideLabels.clear();
                    for (auto& [e, l] : b.through->sideLabels) {
                        TopoDS_Shape me = mv.ModifiedShape(e);
                        if (!me.IsNull() && me.ShapeType() == TopAbs_EDGE) t2->sideLabels.push_back({TopoDS::Edge(me), l});
                    }
                    b.through = t2;
                }
                if (b.shape) {
                    // The home shape, located (not copied): the interference cache then knows pairs of links
                    // that kept their relative placement [PERF-12]. Shared shapes are only read (the booleans
                    // run non-destructive).
                    b.shape = std::make_shared<TopoDS_Shape>(hb.shape->Moved(TopLoc_Location(m->tr)));
                    if (hb.checkShape) b.checkShape = std::make_shared<TopoDS_Shape>(hb.checkShape->Moved(TopLoc_Location(m->tr)));
                    // Face labels map faces of the home shape; their order (what the view reads) is the
                    // same on the located shape, a lookup by face is not: kept only for the view.
                    if (!opt.meshes) b.labels.reset();
                    Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e300), hi = Eigen::Vector3d::Constant(-1e300);
                    for (int c = 0; c < 8; ++c) {
                        Eigen::Vector3d p((c & 1) ? hb.bboxMax[0] : hb.bboxMin[0], (c & 2) ? hb.bboxMax[1] : hb.bboxMin[1],
                                          (c & 4) ? hb.bboxMax[2] : hb.bboxMin[2]);
                        p = m->D * p + m->d;
                        lo = lo.cwiseMin(p);
                        hi = hi.cwiseMax(p);
                    }
                    for (int k = 0; k < 3; ++k) { b.bboxMin[k] = lo[k]; b.bboxMax[k] = hi[k]; }
                }
                if (opt.meshes) {
                    movePoints(b.mesh.positions, *m, false);
                    movePoints(b.mesh.normals, *m, true);
                    for (auto& e : b.mesh.edges) movePoints(e, *m, false);
                }
            }
        }
        out.bodies.push_back(std::move(b));
    }
    return out;
}

std::string compareMovedBuild(const BuildResult& moved, const BuildResult& rebuilt) {
    if (moved.bodies.size() != rebuilt.bodies.size())
        return std::to_string(moved.bodies.size()) + " bodies moved, " + std::to_string(rebuilt.bodies.size()) + " rebuilt";
    for (size_t i = 0; i < moved.bodies.size(); ++i) {
        const Body &a = moved.bodies[i], &b = rebuilt.bodies[i];
        const std::string who = a.instance + "/" + a.name;
        if (a.instance != b.instance || a.name != b.name || a.layer != b.layer) return "body " + std::to_string(i) + ": " + who + " vs " + b.instance + "/" + b.name;
        if (bool(a.shape) != bool(b.shape)) return who + ": shape on one side only";
        if (!a.shape) continue;
        GProp_GProps ga, gb;
        BRepGProp::VolumeProperties(*a.shape, ga);
        BRepGProp::VolumeProperties(*b.shape, gb);
        if (std::abs(ga.Mass() - gb.Mass()) > 1e-6 * std::max(1.0, std::abs(gb.Mass())) + 1e-6)
            return who + ": volume " + std::to_string(ga.Mass()) + " moved, " + std::to_string(gb.Mass()) + " rebuilt";
        if (std::abs(gb.Mass()) > 1e-9 && ga.CentreOfMass().Distance(gb.CentreOfMass()) > 1e-4)
            return who + ": centre of mass " + std::to_string(ga.CentreOfMass().Distance(gb.CentreOfMass())) + " mm apart";
        int fa = 0, fb = 0;
        for (TopExp_Explorer ex(*a.shape, TopAbs_FACE); ex.More(); ex.Next()) ++fa;
        for (TopExp_Explorer ex(*b.shape, TopAbs_FACE); ex.More(); ex.Next()) ++fb;
        if (fa != fb) return who + ": " + std::to_string(fa) + " faces moved, " + std::to_string(fb) + " rebuilt";
    }
    return {};
}

namespace {
// [PERF-12] The common volume of two material bodies, and a cache of it. A shape the build did not redo
// keeps its identity (the build cache and step nodes share shapes), so a pair whose two shapes and
// placements are unchanged since the last check is not computed again: a second check_design, or one after
// an edit that changed a single part, redoes only the pairs that changed. Entries hold their shapes and are
// dropped as soon as nothing else holds them, so the cache keeps no old geometry alive.
// ROBOTCAD_INTERFERENCE_CACHE=off disables it; verify mode (ROBOTCAD_BUILD_CACHE=verify) recomputes every hit.
bool verifyMode();

struct PairOverlap {
    double vol = 0;
    gp_Pnt centre;
    double box[6] = {0, 0, 0, 0, 0, 0};
};

// The common volume (world frame), and the common shape itself when it has volume (for the cache).
std::optional<PairOverlap> commonOf(const TopoDS_Shape& sa, const TopoDS_Shape& sb, TopoDS_Shape* commonOut = nullptr) {
    try {
        // [PERF-10] Only the common volume is needed: no history, oriented boxes inside the
        // boolean, no inverted-solid check (bodies are valid solids). About 2x faster.
        BRepAlgoAPI_Common common;
        TopTools_ListOfShape args, tools;
        args.Append(sa);
        tools.Append(sb);
        common.SetArguments(args);
        common.SetTools(tools);
        common.SetFuzzyValue(kFuzzy);
        common.SetToFillHistory(false);
        common.SetUseOBB(true);
        common.SetCheckInverted(false);
        common.SetNonDestructive(true);   // the shapes are shared by threads and by the cache: never touch them
        common.Build();
        if (!common.IsDone()) return std::nullopt;
        PairOverlap o;
        GProp_GProps total;
        for (auto& sd : solidsOf(common.Shape())) {
            GProp_GProps g;
            BRepGProp::VolumeProperties(sd, g);
            total.Add(g);
            o.vol += g.Mass();
        }
        if (o.vol > std::pow(kMinFeatureSize, 3)) {
            o.centre = total.CentreOfMass();
            Bnd_Box box;
            BRepBndLib::AddOptimal(common.Shape(), box, false, false);
            if (!box.IsVoid()) box.Get(o.box[0], o.box[1], o.box[2], o.box[3], o.box[4], o.box[5]);
            if (commonOut) *commonOut = common.Shape();
        }
        return o;
    } catch (const Standard_Failure&) {
    } catch (const std::exception&) {   // never out of a pool thread
    }
    return std::nullopt;
}

// [PERF-12] A pair's identity: both shapes (TShape and orientation) and B's placement relative to A's. Moving
// both rigidly together (two links that keep their relative placement in a motion sample) keeps the key.
// The relative transform is rounded (rotation to 1e-10, translation to 1e-7 mm): solver noise in a placement
// that did not really change must not miss; a value at a rounding boundary only misses.
struct PairKey {
    const void* ta = nullptr;
    const void* tb = nullptr;
    int oa = 0, ob = 0;
    std::array<long long, 12> rel{};
    auto operator<=>(const PairKey&) const = default;
};
PairKey pairKey(const TopoDS_Shape& a, const TopoDS_Shape& b) {
    PairKey k;
    k.ta = a.TShape().get();
    k.tb = b.TShape().get();
    k.oa = int(a.Orientation());
    k.ob = int(b.Orientation());
    const gp_Trsf rel = a.Location().Transformation().Inverted().Multiplied(b.Location().Transformation());
    for (int r = 1; r <= 3; ++r)
        for (int c = 1; c <= 4; ++c) {
            const double v = rel.Value(r, c);
            k.rel[size_t((r - 1) * 4 + c - 1)] = std::llround(c == 4 ? v * 1e7 : v * 1e10);
        }
    return k;
}
struct OverlapEntry {
    double vol = 0;
    PairOverlap world;        // as computed, with A where it was then (`a`): reused while A has not moved
    TopoDS_Shape commonInA;   // the common shape in A's frame (when it has volume): centre and box follow A
    TopoDS_Shape a, b;        // held, so that the shape behind a key cannot be freed and its address reused
};
std::mutex& overlapMutex() {
    static std::mutex m;
    return m;
}
std::map<PairKey, OverlapEntry>& overlapCache() {
    static std::map<PairKey, OverlapEntry> c;
    return c;
}
bool overlapCacheOn() {
    static const bool on = [] {
        const char* e = std::getenv("ROBOTCAD_INTERFERENCE_CACHE");
        return !(e && std::string(e) == "off");
    }();
    return on;
}
std::optional<PairOverlap> cachedOverlap(const TopoDS_Shape& a, const TopoDS_Shape& b) {
    if (!overlapCacheOn()) return std::nullopt;
    TopoDS_Shape commonInA;
    PairOverlap o;
    {
        std::lock_guard<std::mutex> lock(overlapMutex());
        auto it = overlapCache().find(pairKey(a, b));
        if (it == overlapCache().end()) return std::nullopt;
        o.vol = it->second.vol;
        if (it->second.a.Location() == a.Location()) return it->second.world;   // A where it was: as computed
        commonInA = it->second.commonInA;
    }
    if (o.vol > std::pow(kMinFeatureSize, 3) && !commonInA.IsNull()) {
        // Back to the world frame with A's placement now: centre and box.
        const TopoDS_Shape common = commonInA.Moved(a.Location());
        GProp_GProps total;
        for (auto& sd : solidsOf(common)) {
            GProp_GProps g;
            BRepGProp::VolumeProperties(sd, g);
            total.Add(g);
        }
        o.centre = total.CentreOfMass();
        Bnd_Box box;
        BRepBndLib::AddOptimal(common, box, false, false);
        if (!box.IsVoid()) box.Get(o.box[0], o.box[1], o.box[2], o.box[3], o.box[4], o.box[5]);
    }
    return o;
}
void storeOverlap(const TopoDS_Shape& a, const TopoDS_Shape& b, const PairOverlap& o, const TopoDS_Shape& common) {
    if (!overlapCacheOn()) return;
    OverlapEntry e{o.vol, o, {}, a, b};
    if (!common.IsNull()) e.commonInA = common.Moved(TopLoc_Location(a.Location().Transformation().Inverted()));
    std::lock_guard<std::mutex> lock(overlapMutex());
    if (overlapCache().size() >= 100000) overlapCache().clear();   // a long random motion check: start over
    overlapCache()[pairKey(a, b)] = std::move(e);
}
std::atomic<std::uint64_t> overlapHits{0};
void sweepOverlapCache() {
    std::lock_guard<std::mutex> lock(overlapMutex());
    auto& c = overlapCache();
    std::map<const void*, int> held;
    for (auto& [k, e] : c) {
        ++held[e.a.TShape().get()];
        ++held[e.b.TShape().get()];
    }
    for (auto it = c.begin(); it != c.end();) {
        const void *pa = it->second.a.TShape().get(), *pb = it->second.b.TShape().get();
        // Each TopoDS_Shape in the cache holds one reference to its TShape.
        const bool deadA = it->second.a.TShape()->GetRefCount() <= held[pa];
        const bool deadB = it->second.b.TShape()->GetRefCount() <= held[pb];
        it = (deadA || deadB) ? c.erase(it) : std::next(it);
    }
}
} // namespace

std::uint64_t interferenceCacheHits() { return overlapHits.load(); }

std::vector<Problem> checkInterference(const std::string& component, const BuildResult& built,
                                      const std::function<bool(const Body&, const Body&)>& includePair, int threads, bool useCache,
                                      bool routes) {
    solver::profile::Scope ps(solver::profile::InterferenceChecks);
    sweepOverlapCache();
    // [CD-1] Two different material bodies must not share volume. Touching is
    // fine (the common part has no volume); construction layers and reference
    // instances never count.
    std::vector<Problem> out;
    struct Item {
        const Body* body;
        Bnd_Box box;
    };
    std::vector<Item> items;
    for (auto& b : built.bodies) {
        if (b.construction || b.reference || !b.shape || b.through) continue;
        if (!b.route.empty() && (!routes || !b.checkShape)) continue;   // [CAB-6] wires: in check_design only
        Item it{&b, {}};
        BRepBndLib::Add(*b.shape, it.box, false);
        items.push_back(it);
    }
    auto num = [](double v) {
        char buf[40];
        std::snprintf(buf, sizeof buf, "%.4g", std::fabs(v) < 1e-6 ? 0.0 : v);
        return std::string(buf);
    };
    // The pairs whose boxes meet, then one exact boolean each: in parallel (largest shapes first, so
    // the threads finish together), the results kept in pair order (the same with any thread count).
    std::vector<std::pair<size_t, size_t>> pairs;
    for (size_t i = 0; i < items.size(); ++i)
        for (size_t j = i + 1; j < items.size(); ++j) {
            if (items[i].box.IsOut(items[j].box)) continue;
            if (includePair && !includePair(*items[i].body, *items[j].body)) continue;
            // [CAB-6] The wires of one route lie side by side: not tested against each other.
            if (!items[i].body->route.empty() && items[i].body->route == items[j].body->route &&
                items[i].body->instance == items[j].body->instance)
                continue;
            pairs.emplace_back(i, j);
        }
    std::vector<std::optional<Problem>> found(pairs.size());
    auto testPair = [&](size_t k) {
            const Body& a = *items[pairs[k].first].body;
            const Body& b = *items[pairs[k].second].body;
            solver::profile::add(solver::profile::InterferencePairs);
            // ROBOTCAD_PROFILE: pairs that take long are named (which pairs cost the time).
            struct SlowPair {
                const Body &a, &b;
                std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
                ~SlowPair() {
                    if (!solver::profile::enabled()) return;
                    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                    if (s >= 0.2) std::fprintf(stderr, "[profile] interference pair %.2f s: %s / %s\n", s, bodyKey(a).c_str(), bodyKey(b).c_str());
                }
            } slow{a, b};
            // [CAB-6] A wire is tested thinner (touching tolerance).
            const TopoDS_Shape& sa = a.checkShape ? *a.checkShape : *a.shape;
            const TopoDS_Shape& sb = b.checkShape ? *b.checkShape : *b.shape;
            std::optional<PairOverlap> o = useCache ? cachedOverlap(sa, sb) : std::nullopt;
            if (o) {
                solver::profile::add(solver::profile::InterferenceCacheHits);
                overlapHits.fetch_add(1, std::memory_order_relaxed);
            }
            if (!o || verifyMode()) {
                TopoDS_Shape common;
                std::optional<PairOverlap> fresh = commonOf(sa, sb, &common);
                if (o && fresh && (std::abs(o->vol - fresh->vol) > 1e-9 * std::max(1.0, fresh->vol) ||
                                   (fresh->vol > std::pow(kMinFeatureSize, 3) && o->centre.Distance(fresh->centre) > 1e-5))) {
                    std::fprintf(stderr, "interference cache mismatch for %s / %s: %.12g cached, %.12g fresh\n",
                                 bodyKey(a).c_str(), bodyKey(b).c_str(), o->vol, fresh->vol);
                    std::abort();
                }
                if (fresh && !o && useCache) storeOverlap(sa, sb, *fresh, common);
                o = fresh;
            }
            if (!o || o->vol <= std::pow(kMinFeatureSize, 3)) return;
            solver::profile::add(solver::profile::InterferenceHits);
            const double vol = o->vol;
            const gp_Pnt centre = o->centre;
            const double x0 = o->box[0], y0 = o->box[1], z0 = o->box[2], x1 = o->box[3], y1 = o->box[4], z1 = o->box[5];
            Problem p;
            p.code = "interference";
            p.component = component;
            p.message = "parts `" + bodyKey(a) + "` and `" + bodyKey(b) + "` overlap: " + num(vol) +
                        " mm3 in common, centred at (" + num(centre.X()) + ", " + num(centre.Y()) + ", " +
                        num(centre.Z()) + "), spanning " + num(x1 - x0) + " x " + num(y1 - y0) + " x " +
                        num(z1 - z0) + " mm";
            p.hint = "move one of them; if they are meant to be one part, give them one layer (or merge the "
                     "instance layers with declare_layer {merge}); if one should make room for the other (a part "
                     "sitting in a pocket of another), cut it out with its own layer as the operand: " +
                     roomForHint(component, a, b);
            p.guide = "layers";
            if (!a.route.empty() || !b.route.empty()) {   // [CAB-6]
                p.code = "cable_interference";
                p.message = std::string(!a.route.empty() && !b.route.empty() ? "cables" : "a cable and a part") + ": " +
                            p.message.substr(std::string("parts ").size());
                p.hint = "move the route's frames (a via, a through frame) so the cable passes clear, or make room for it "
                         "(widen its groove); touching is allowed, as long as each wire at 99 % of its diameter stays clear";
                p.guide = "cables";
            }
            p.members = {bodyKey(a), bodyKey(b)};
            found[k] = std::move(p);
    };
    // Faces of both shapes: a rough cost, to start the large pairs first.
    std::vector<size_t> order(pairs.size());
    for (size_t k = 0; k < order.size(); ++k) order[k] = k;
    if (pairs.size() > 1 && threads != 1) {
        std::vector<size_t> faces(items.size(), 0);
        for (size_t i = 0; i < items.size(); ++i)
            for (TopExp_Explorer ex(*items[i].body->shape, TopAbs_FACE); ex.More(); ex.Next()) ++faces[i];
        std::stable_sort(order.begin(), order.end(), [&](size_t x, size_t y) {
            return faces[pairs[x].first] * faces[pairs[x].second] > faces[pairs[y].first] * faces[pairs[y].second];
        });
    }
    int n = threads > 0 ? threads : int(std::max(1u, std::thread::hardware_concurrency()));
    if (threads <= 0)
        if (const char* e = std::getenv("ROBOTCAD_THREADS")) n = std::max(1, std::atoi(e));
    n = int(std::min<size_t>(size_t(n), pairs.size()));
    if (n <= 1) {
        for (size_t k : order) testPair(k);
    } else {
        std::atomic<size_t> next{0};
        std::vector<std::thread> pool;
        for (int t = 0; t < n; ++t)
            pool.emplace_back([&] {
                for (size_t q; (q = next.fetch_add(1)) < order.size();) testPair(order[q]);
            });
        for (auto& th : pool) th.join();
    }
    for (auto& p : found)
        if (p) out.push_back(std::move(*p));
    return out;
}

namespace {
// [BLD-C1] Identity of a Component's build: a 128-bit hash of everything the build reads.
struct BuildKey {
    uint64_t a = 0, b = 0;
    auto operator<=>(const BuildKey&) const = default;
};
using KeyMemo = std::map<const eval::ComponentSystem*, BuildKey>;
BuildResult buildCached(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt, KeyMemo& memo);
// [BLD-C8] Step nodes: the state after each feature or modifier, keyed by what the steps read.
struct StepRef {
    int step;
    const Feature* feature;
    const Modifier* modifier;
};
using SketchGeometry = std::map<std::string, std::vector<eval::EntityGeometry>>;
std::optional<BuildKey> nodeZeroKey(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt, KeyMemo& memo);
std::optional<BuildKey> stepNodeKey(const BuildKey& prev, const Project& project, eval::ComponentSystem& cs,
                                    eval::AnchorEvaluator& anchors, const SketchGeometry& geometry, const StepRef& st);
std::optional<BuildResult> nodeLookup(const BuildKey& key);
void nodeStore(const BuildKey& key, const BuildResult& state, std::set<const void*>& stored, const eval::ComponentSystem& cs);
bool& noStepNodes();   // set while verify mode rebuilds from scratch
bool stepNodesOn();
bool verifyMode();
std::string fingerprint(const BuildResult& r);
} // namespace

static BuildResult buildUncached(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt, KeyMemo& memo) {
    BuildResult res;
    const Component& comp = cs.component();
    const std::string& qn = comp.qualifiedName;
    // ROBOTCAD_PROFILE: each Component's build time, its own part apart from its children's.
    struct BuildTimer {
        const std::string& qn;
        bool on = solver::profile::enabled();
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        double children = 0, placing = 0, merges = 0, meshing = 0;
        ~BuildTimer() {
            if (!on) return;
            const double total = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            if (total >= 0.05)
                std::fprintf(stderr, "[profile] build %s: %.3f s, own %.3f s (placing %.3f, merges %.3f, meshing %.3f)\n",
                             qn.c_str(), total, total - children, placing, merges, meshing);
        }
    } buildTimer{qn};
    eval::AnchorEvaluator anchors(cs);
    auto geometry = cs.sketchGeometry();
    auto fail = [&](Problem p) { res.problems.push_back(std::move(p)); };

    // [CMP-5] Each instance's bodies, placed by its solved placement. Bodies of
    // different instances never fuse unless a layer of this Component merges them.
    // Children are built without meshes: every part is meshed once, where it finally sits, at the top
    // of the build. Meshing a child in its own frame and moving the mesh gave other triangles than
    // meshing the placed part, so the mesh depended on the path (a cache hit or not).
    BuildOptions childOpt = opt;
    childOpt.tessellate = false;
    const auto loopStart = std::chrono::steady_clock::now();
    for (auto& name : cs.childNames()) {
        eval::ComponentSystem* child = cs.child(name);
        const Instance* decl = comp.instance(name);
        const auto childStart = std::chrono::steady_clock::now();
        BuildResult sub = buildCached(project, *child, childOpt, memo);
        buildTimer.children += std::chrono::duration<double>(std::chrono::steady_clock::now() - childStart).count();
        for (auto p : sub.problems) {
            p.message = "in instance " + q(name) + " (" + child->component().qualifiedName + "): " + p.message;
            p.component = qn;
            res.problems.push_back(p);
        }
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        cs.childTransform(name, R, t);
        // [MIR-1] A mirrored instance: its bodies are reflected in its own frame, then placed.
        const Eigen::Matrix3d M = cs.mirrorMatrix(name);
        const bool mirrored = M.determinant() < 0;
        Eigen::Quaterniond qr(R * M);   // the rotation alone (M * M = I)
        gp_Trsf tr;
        tr.SetRotation(gp_Quaternion(qr.x(), qr.y(), qr.z(), qr.w()));
        tr.SetTranslationPart(gp_Vec(t.x(), t.y(), t.z()));
        if (mirrored) {
            gp_Trsf mir;
            int ax = M(0, 0) < 0 ? 0 : M(1, 1) < 0 ? 1 : 2;
            mir.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(ax == 0 ? 1 : 0, ax == 1 ? 1 : 0, ax == 2 ? 1 : 0)));
            tr.Multiply(mir);   // first the mirror, then the placement
        }
        for (auto& b : sub.bodies) {
            if (mirrored) b.mirrored = !b.mirrored;
            b.instance = b.instance.empty() ? name : name + "/" + b.instance;
            b.reference = b.reference || (decl && decl->reference);
            try {
                if (b.through) {
                    auto t2 = std::make_shared<Through>(*b.through);
                    Eigen::Vector3d d = R * Eigen::Vector3d(b.through->dir[0], b.through->dir[1], b.through->dir[2]);
                    for (int k = 0; k < 3; ++k) t2->dir[k] = d[k];
                    // The profile's edges, through the same transform, with the instance in front.
                    BRepBuilderAPI_Transform moved(*b.through->faces, tr, true);
                    t2->faces = std::make_shared<TopoDS_Shape>(moved.Shape());
                    t2->sideLabels.clear();
                    auto prefixed = [&](FaceLabel l) {
                        l.instance = l.instance.empty() ? name : name + "/" + l.instance;
                        return l;
                    };
                    for (auto& [e, l] : b.through->sideLabels) {
                        TopoDS_Shape m = moved.ModifiedShape(e);
                        if (!m.IsNull() && m.ShapeType() == TopAbs_EDGE) t2->sideLabels.push_back({TopoDS::Edge(m), prefixed(l)});
                    }
                    t2->startLabel = prefixed(b.through->startLabel);
                    t2->endLabel = prefixed(b.through->endLabel);
                    b.through = t2;
                }
                if (b.shape) {
                    // [PERF-13] Placed by location: the child's shape (from the build cache) keeps its
                    // identity, so meshes and interference results of unchanged parts are reused after
                    // any edit above them, and instances of one Component share their geometry. A mirrored
                    // instance is copied (a location cannot reflect).
                    b.shape = std::make_shared<TopoDS_Shape>(mirrored ? BRepBuilderAPI_Transform(*b.shape, tr, true).Shape()
                                                                      : b.shape->Moved(TopLoc_Location(tr)));
                    if (b.checkShape)   // [CAB-6]
                        b.checkShape = std::make_shared<TopoDS_Shape>(mirrored ? BRepBuilderAPI_Transform(*b.checkShape, tr, true).Shape()
                                                                                : b.checkShape->Moved(TopLoc_Location(tr)));
                    if (b.labels) b.labels = prefixLabels(*b.labels, *b.shape, name);
                    // The child's box, transformed: exact for axis-aligned placements, a little loose
                    // otherwise; recomputing a tight box over curved faces is slow.
                    Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e300), hi = Eigen::Vector3d::Constant(-1e300);
                    for (int c = 0; c < 8; ++c) {
                        Eigen::Vector3d p((c & 1) ? b.bboxMax[0] : b.bboxMin[0], (c & 2) ? b.bboxMax[1] : b.bboxMin[1],
                                          (c & 4) ? b.bboxMax[2] : b.bboxMin[2]);
                        p = R * p + t;
                        lo = lo.cwiseMin(p);
                        hi = hi.cwiseMax(p);
                    }
                    for (int k = 0; k < 3; ++k) { b.bboxMin[k] = lo[k]; b.bboxMax[k] = hi[k]; }
                }
            } catch (const Standard_Failure& e) {
                fail(kernelProblem(qn, "placing instance " + q(name), e.GetMessageString() ? e.GetMessageString() : "kernel exception", false, {name}));
                continue;
            }
            auto& m = b.mesh;
            if (mirrored)   // a reflection turns the faces inside out: keep the triangles facing outward
                for (size_t i = 0; i + 2 < m.indices.size(); i += 3) std::swap(m.indices[i + 1], m.indices[i + 2]);
            for (size_t i = 0; i + 2 < m.positions.size(); i += 3) {
                Eigen::Vector3d v = R * Eigen::Vector3d(m.positions[i], m.positions[i + 1], m.positions[i + 2]) + t;
                Eigen::Vector3d n = R * Eigen::Vector3d(m.normals[i], m.normals[i + 1], m.normals[i + 2]);
                for (int k = 0; k < 3; ++k) { m.positions[i + size_t(k)] = float(v[k]); m.normals[i + size_t(k)] = float(n[k]); }
            }
            for (auto& e : m.edges)
                for (size_t i = 0; i + 2 < e.size(); i += 3) {
                    Eigen::Vector3d v = R * Eigen::Vector3d(e[i], e[i + 1], e[i + 2]) + t;
                    for (int k = 0; k < 3; ++k) e[i + size_t(k)] = float(v[k]);
                }
            res.bodies.push_back(std::move(b));
        }
    }
    buildTimer.placing = std::chrono::duration<double>(std::chrono::steady_clock::now() - loopStart).count() - buildTimer.children;

    // [LAY-6] Layers that collect child layers, before this Component's own steps:
    // own features then fuse with the merged bodies, and modifiers cut them.
    const auto mergeStart = std::chrono::steady_clock::now();
    applyMerges(project, cs, res);
    for (size_t i = 0; i < res.bodies.size(); ++i) res.bodies[i].seq = i;   // [PERF-20] before the steps
    buildTimer.merges = std::chrono::duration<double>(std::chrono::steady_clock::now() - mergeStart).count();

    // [BLD-1] Features and modifiers, in their declared order (step).
    std::vector<StepRef> steps;
    for (auto& f : comp.features) steps.push_back({f.step, &f, nullptr});
    for (auto& m : comp.modifiers) steps.push_back({m.step, nullptr, &m});
    std::stable_sort(steps.begin(), steps.end(), [](const StepRef& a, const StepRef& b) { return a.step < b.step; });
    // [BLD-C8] Restore the latest cached step node and run only the steps after it. Only builds
    // without meshes (an edit's validation); a node is stored only while the state has no errors.
    auto hasError = [&] {
        return std::any_of(res.problems.begin(), res.problems.end(), [](const Problem& p) { return p.severity == Severity::Error; });
    };
    const bool useNodes = !opt.tessellate && stepNodesOn() && !noStepNodes() && !hasError();
    std::vector<std::optional<BuildKey>> nodeKeys(steps.size());
    std::set<const void*> storedShapes;
    size_t firstStep = 0;
    bool restored = false;
    if (useNodes) {
        std::optional<BuildKey> k = nodeZeroKey(project, cs, opt, memo);
        for (size_t i = 0; i < steps.size(); ++i) {
            if (k) k = stepNodeKey(*k, project, cs, anchors, geometry, steps[i]);
            nodeKeys[i] = k;
        }
        for (size_t i = steps.size(); i-- > 0;)
            if (nodeKeys[i])
                if (auto snap = nodeLookup(*nodeKeys[i])) {
                    res = std::move(*snap);
                    for (auto& b : res.bodies) storedShapes.insert(b.shape.get());
                    firstStep = i + 1;
                    restored = true;
                    break;
                }
    }
    auto storeNode = [&](size_t i) {
        if (useNodes && nodeKeys[i] && !hasError()) nodeStore(*nodeKeys[i], res, storedShapes, cs);
    };
    // [PERF-20] The steps run on a state given to them: this build's, or (independent steps at once) a part
    // of it holding the layers a step reads and writes. Evaluating anchors and expressions changes caches
    // of the system and the evaluator: one thread at a time.
    auto& anchorsOuter = anchors;
    auto runSteps = [&](BuildResult& res, size_t from, size_t to) {
    auto fail = [&](Problem p) { res.problems.push_back(std::move(p)); };
    auto designProblem = [&](const std::string& code, const std::string& msg, const std::string& hint,
                             const std::string& guide, std::vector<std::string> members) {
        Problem p;
        p.code = code;
        p.component = qn;
        p.message = msg;
        p.hint = hint;
        p.guide = guide;
        p.members = std::move(members);
        fail(p);
    };
    struct LockedAnchors {
        eval::AnchorEvaluator& a;
        eval::Placement evaluate(const std::string& d, const std::string& what) {
            std::lock_guard<std::recursive_mutex> lock(evalMutex());
            return a.evaluate(d, what);
        }
        eval::Placement sketchPlane(const std::string& sk) {
            std::lock_guard<std::recursive_mutex> lock(evalMutex());
            return a.sketchPlane(sk);
        }
    } anchors{anchorsOuter};
    auto scalarLocked = [&](auto&&... args) {
        std::lock_guard<std::recursive_mutex> lock(evalMutex());
        return cs.evaluateScalar(std::forward<decltype(args)>(args)...);
    };
    static const std::vector<eval::EntityGeometry> noGeometry;
    auto sketchGeom = [&](const std::string& name) -> const std::vector<eval::EntityGeometry>& {
        auto it = geometry.find(name);
        return it == geometry.end() ? noGeometry : it->second;
    };
    // This Component's own bodies of a layer (merged child bodies included).
    auto layerBodies = [&](const std::string& layerName) {
        std::vector<size_t> idx;
        for (size_t i = 0; i < res.bodies.size(); ++i) {
            const Body& b = res.bodies[i];
            if (b.instance.empty() && b.layer == layerName && b.shape && !b.through) idx.push_back(i);
        }
        return idx;
    };
    // Replaces a layer's bodies by the solids of `shape` [LAY-2]: one body per solid.
    auto replaceLayer = [&](const std::string& layerName, const std::vector<size_t>& old, const LabelledShape& shape,
                            const std::vector<std::string>& features) {
        const Layer* layer = comp.layer(layerName);
        std::vector<size_t> idx = old;
        std::sort(idx.rbegin(), idx.rend());
        for (size_t i : idx) res.bodies.erase(res.bodies.begin() + long(i));
        auto solids = solidsOf(shape.shape);
        int index = 0;
        for (auto& solid : solids) {
            std::string why;
            double vol;
            ++index;
            Body b;
            b.layer = layerName;
            b.name = solids.size() > 1 ? layerName + "#" + std::to_string(index) : layerName;
            if (!validSolid(solid, why, vol)) {
                fail(kernelProblem(qn, "body " + q(b.name), why, false, {layerName}));
                continue;
            }
            b.construction = layer->kind == "construction";
            b.role = layer->role;
            b.material = layer->material;
            if (auto m = project.material(layer->material)) b.colour = m->colour;
            else if (b.construction) b.colour = "#80A0FF";
            b.features = features;
            setShape(b, solid, shape.labels ? restrictLabels(*shape.labels, solid) : nullptr);
            b.seq = res.nextSeq++;
            res.bodies.push_back(std::move(b));
        }
    };
    // The layer's bodies as one labelled shape (a compound when there are several).
    auto layerShape = [&](const std::vector<size_t>& idx, std::vector<std::string>& features) {
        BRep_Builder bb;
        TopoDS_Compound comp2;
        bb.MakeCompound(comp2);
        std::vector<const Body*> bodies;
        for (size_t i : idx) {
            bb.Add(comp2, *res.bodies[i].shape);
            bodies.push_back(&res.bodies[i]);
            for (auto& f : res.bodies[i].features)
                if (std::find(features.begin(), features.end(), f) == features.end()) features.push_back(f);
        }
        TopoDS_Shape shape = idx.size() == 1 ? *res.bodies[idx[0]].shape : TopoDS_Shape(comp2);
        auto labels = labelFaces(shape, [&](const TopoDS_Face& face) {
            for (auto* b : bodies)
                if (b->labels)
                    if (auto* ls = b->labels->find(face)) return *ls;
            return LabelSet{};
        });
        return LabelledShape{shape, labels};
    };
    // [LAY-2] A feature's solid fuses with what its layer holds at this step.
    auto fuseIntoLayer = [&](const std::string& layerName, const std::string& featureName, const LabelledShape& part) {
        auto idx = layerBodies(layerName);
        std::vector<std::string> features;
        LabelledShape cur = part;
        if (!idx.empty()) {
            std::vector<LabelledShape> inputs;
            for (size_t i : idx) {
                inputs.push_back({*res.bodies[i].shape, res.bodies[i].labels});
                for (auto& f : res.bodies[i].features)
                    if (std::find(features.begin(), features.end(), f) == features.end()) features.push_back(f);
            }
            inputs.push_back(part);
            std::string err;
            std::optional<LabelledShape> fused;
            try {
                fused = fuseAll(inputs, err);
            } catch (const Standard_Failure& e) {
                err = e.GetMessageString() ? e.GetMessageString() : "kernel exception";
            }
            if (!fused) {
                fail(kernelProblem(qn, "fuse of " + q(featureName) + " into layer " + q(layerName), err, false, {featureName}));
                return;
            }
            cur = *fused;
        }
        features.push_back(featureName);
        replaceLayer(layerName, idx, cur, features);
    };

    auto vecText = [](const Eigen::Vector3d& v) {
        char b[96];
        auto z = [](double x) { return std::fabs(x) < 1e-9 ? 0.0 : x; };
        std::snprintf(b, sizeof b, "(%.4g, %.4g, %.4g)", z(v.x()), z(v.y()), z(v.z()));
        return std::string(b);
    };
    auto dirText = [&](const Eigen::Vector3d& v) {
        static const char* names[] = {"X", "Y", "Z"};
        for (int i = 0; i < 3; ++i)
            if (std::fabs(std::fabs(v[i]) - 1.0) < 1e-9) return std::string(v[i] > 0 ? "+" : "-") + names[i];
        return vecText(v);
    };

    // [FT-4, LBL-5] Fillet or chamfer: the layer's body so far, its edges found by query anchors.
    auto applyRounding = [&](const Feature& f, const std::string& fname) {
        auto layerIdx = layerBodies(f.layer);
        if (layerIdx.empty()) {
            designProblem("nothing_to_round", fname + ": layer " + q(f.layer) + " has no body yet at this step",
                          "add the fillet after the features that make the body (steps apply in order)", "labels", {f.name});
            return;
        }
        std::vector<std::string> layerFeatureNames;
        LabelledShape current = layerShape(layerIdx, layerFeatureNames);
        TopoDS_Shape body = current.shape;
        FaceLabelsPtr labels = current.labels;
        // The edges, with each query's expected count [QRY-3].
        std::vector<QueryBody> qb{{f.layer, body, labels}};
        std::vector<TopoDS_Edge> edges;
        std::vector<std::string> edgeLabels;
        for (auto& name : f.edges) {
            QueryDef d = queryOf(comp, name);
            if (d.kind != "edges") {
                designProblem("invalid_query", fname + ": " + q(name) + " is a faces query; " + f.type + " needs an edges query",
                              "declare edges(name, {of: face}) or {between: [a, b]}", "labels", {f.name, name});
                return;
            }
            std::vector<QueryMatch> found;
            try {
                found = evaluateQuery(d, qb, queryLookupFor(comp));
            } catch (const std::invalid_argument& e) {
                designProblem("invalid_query", fname + ": query anchor " + q(name) + ": " + e.what(), {}, "labels", {f.name, name});
                return;
            }
            if (!d.countOk(found.size())) {
                Problem p;
                p.code = "reference_broken";
                p.component = qn;
                p.message = fname + ": " + queryMismatch(name, d, found) + " (on layer " + q(f.layer) +
                            " as built by the features before " + q(f.name) + ")";
                p.hint = "fix the selector or its count; list_labels shows the edges [REF-1]";
                p.guide = "labels";
                p.members = {f.name, name};
                fail(p);
                return;
            }
            res.stepQueries[name] = StepQuery{f.name, qb, found};
            for (auto& m : found) {
                bool dup = false;
                for (auto& e : edges) dup |= e.IsSame(m.shape);
                if (dup) continue;
                edges.push_back(TopoDS::Edge(m.shape));
                edgeLabels.push_back(m.label);
            }
        }
        const bool isFillet = f.type == "fillet";
        double size = scalarLocked(isFillet ? f.radius : f.distance, expr::kLength, fname + (isFillet ? " radius" : " distance"));
        if (!(size >= kMinFeatureSize)) {
            designProblem("size_too_small", fname + ": the " + (isFillet ? "radius" : "distance") + " is " + expr::formatNumber(size) +
                                                " mm; the minimum is " + expr::formatNumber(kMinFeatureSize) + " mm",
                          {}, "labels", {f.name});
            return;
        }
        // The shortest edge meeting the selected ones: the usual limit on the size.
        auto shortestNeighbour = [&]() {
            TopTools_IndexedDataMapOfShapeListOfShape v2e;
            TopExp::MapShapesAndAncestors(body, TopAbs_VERTEX, TopAbs_EDGE, v2e);
            double best = 1e300;
            for (auto& e : edges)
                for (TopExp_Explorer vx(e, TopAbs_VERTEX); vx.More(); vx.Next()) {
                    int k = v2e.FindIndex(vx.Current());
                    if (k <= 0) continue;
                    for (TopTools_ListOfShape::Iterator it(v2e(k)); it.More(); it.Next()) {
                        if (it.Value().IsSame(e) || BRep_Tool::Degenerated(TopoDS::Edge(it.Value()))) continue;
                        GProp_GProps g;
                        BRepGProp::LinearProperties(it.Value(), g);
                        best = std::min(best, g.Mass());
                    }
                }
            return best;
        };
        auto tooLarge = [&](const std::string& detail) {
            double s = shortestNeighbour();
            char sbuf[32];
            std::snprintf(sbuf, sizeof sbuf, "%.4g", s);
            // Clearly smaller than the faces around it: the kernel's limit, not the design's.
            const bool kernel = s < 1e299 && size * 2 < s;
            Problem p;
            p.code = kernel ? "kernel_failure" : "radius_too_large";
            p.component = qn;
            p.message = fname + ": the " + f.type + " of " + expr::formatNumber(size) + " mm could not be built on " +
                        std::to_string(edges.size()) + " edge" + (edges.size() > 1 ? "s" : "") + " (" + edgeLabels[0] +
                        (edges.size() > 1 ? ", ..." : "") + "): " + detail +
                        (s < 1e299 ? "; the shortest edge next to them is " + std::string(sbuf) + " mm" : std::string()) +
                        (kernel ? " (likely a limitation of the geometry kernel: the size is small for these faces)"
                                : " (likely a design error: the size is too large for the faces around these edges)");
            p.hint = kernel ? "rounds that meet other rounds are hard for the kernel: make this feature before the other "
                              "fillet or chamfer, round those edges together in one feature, or change the size slightly"
                            : std::string("use a smaller ") + (isFillet ? "radius" : "distance") + ", or round fewer edges at once";
            p.guide = "labels";
            p.members = {f.name};
            fail(p);
        };
        TopoDS_Shape result;
        FaceLabelsPtr resultLabels;
        auto finish = [&](BRepBuilderAPI_MakeShape& mk) {
            result = mk.Shape();
            auto carried = carryLabels(mk, {{body, labels}}, result);
            std::vector<std::pair<TopoDS_Shape, FaceLabel>> made;
            for (size_t i = 0; i < edges.size(); ++i) {
                try {
                    for (TopTools_ListOfShape::Iterator it(mk.Generated(edges[i])); it.More(); it.Next())
                        if (it.Value().ShapeType() == TopAbs_FACE) made.push_back({it.Value(), FaceLabel{"", f.name, edgeLabels[i], f.type}});
                } catch (const Standard_Failure&) {
                }
            }
            resultLabels = labelFaces(result, [&](const TopoDS_Face& face) {
                LabelSet ls;
                if (auto* c = carried->find(face)) ls = *c;
                for (auto& [m, l] : made)
                    if (m.IsSame(face)) ls.push_back(l);
                return ls;
            });
        };
        try {
            if (isFillet) {
                BRepFilletAPI_MakeFillet mk(body);
                for (auto& e : edges) mk.Add(size, e);
                mk.Build();
                if (!mk.IsDone()) { tooLarge("the rounded surface does not fit between the neighbouring faces"); return; }
                finish(mk);
            } else {
                BRepFilletAPI_MakeChamfer mk(body);
                for (auto& e : edges) mk.Add(size, e);
                mk.Build();
                if (!mk.IsDone()) { tooLarge("the bevel does not fit between the neighbouring faces"); return; }
                finish(mk);
            }
        } catch (const Standard_Failure& e) {
            tooLarge(e.GetMessageString() ? e.GetMessageString() : "the kernel could not build it");
            return;
        }
        std::string why;
        double vol;
        if (!validSolid(result, why, vol)) { tooLarge(why); return; }
        layerFeatureNames.push_back(f.name);
        replaceLayer(f.layer, layerIdx, LabelledShape{result, resultLabels}, layerFeatureNames);
    };

    // A closed loop of a sketch as a wire; each edge recorded with the sketch entity it comes from [LBL-1].
    auto loopWire = [&](const Feature& f, const std::string& fname, const std::string& sketchName, const eval::Placement& plane,
            const eval::Loop* l, TopoDS_Wire& w, std::vector<std::pair<TopoDS_Edge, std::string>>& sourceEdges) {
        BRepBuilderAPI_MakeWire mw;
        if (l->entities.size() == 1) {
            const eval::EntityGeometry* g = nullptr;
            for (auto& e : sketchGeom(sketchName))
                if (e.name == l->entities[0]) g = &e;
            if (g && g->kind == EntityKind::Rectangle) {
                auto& v = g->v;
                if (!(std::fabs(v[2] - v[0]) >= kMinFeatureSize && std::fabs(v[3] - v[1]) >= kMinFeatureSize)) {
                    fail(kernelProblem(qn, fname + ": rectangle " + q(g->name), "its width or height is below the "
                                       "minimum feature size", true, {f.name, g->name}));
                    return false;
                }
                BRepBuilderAPI_MakePolygon poly;
                auto corners = eval::samplePolyline(*g);
                corners.pop_back();   // the closing point; Close() adds that side
                for (auto [u, w2] : corners) poly.Add(P(plane.toWorld(u, w2)));
                poly.Close();
                w = poly.Wire();
                // Sides in polygon order: bottom, right, top, left (as named in constraints).
                static const char* sideNames[] = {"bottom", "right", "top", "left"};
                int k = 0;
                for (BRepTools_WireExplorer we(w); we.More() && k < 4; we.Next(), ++k)
                    sourceEdges.push_back({we.Current(), g->name + "." + sideNames[k]});
                return true;
            }
        }
        for (size_t i = 0; i < l->entities.size(); ++i) {
            const eval::EntityGeometry* g = nullptr;
            for (auto& e : sketchGeom(sketchName))
                if (e.name == l->entities[i]) g = &e;
            bool ok;
            std::string err;
            TopoDS_Edge e = makeEdge(*g, plane, ok, err);
            if (!ok) {
                if (err.rfind("zero_length:", 0) == 0) {
                    Problem p;
                    p.code = "geometry_invalid";
                    p.component = qn;
                    p.message = fname + ": " + err.substr(12);
                    p.hint = "two of the profile's points coincide: remove that entity, or keep its ends apart. A point "
                             "placed on another entity's end is already that end: join the existing ends with "
                             "coincident instead of adding a segment between them";
                    p.guide = "sketches";
                    p.members = {f.name, g->name};
                    fail(p);
                    return false;
                }
                fail(kernelProblem(qn, fname + ": edge from " + q(g->name), err, true, {f.name, g->name}));
                return false;
            }
            sourceEdges.push_back({e, g->name});
            mw.Add(e);
            if (!mw.IsDone()) {
                fail(kernelProblem(qn, fname + ": joining " + q(g->name) + " into a closed outline",
                                   "its end does not meet the previous curve", true, {f.name, g->name}));
                return false;
            }
        }
        w = mw.Wire();
        return true;
    };

    // [FT-7] Loft: outlines of several sketches (or a tip point at either end) skinned into one solid.
    auto applyLoft = [&](const Feature& f, const std::string& fname) {
        BRepOffsetAPI_ThruSections mk(true, f.ruled);
        std::vector<std::pair<TopoDS_Edge, FaceLabel>> sides;   // from the first outline section
        bool haveSides = false;
        size_t outlines = 0;
        for (size_t i = 0; i < f.sections.size(); ++i) {
            const LoftSection& sec = f.sections[i];
            const std::string where = fname + ": section " + std::to_string(i + 1);
            if (!sec.point.empty()) {
                eval::Placement pt;
                try {
                    pt = anchors.evaluate(sec.point, where);
                } catch (const Rejection&) {
                    designProblem("unknown_anchor", where + ": " + q(sec.point) + " is not an anchor", {}, "sketches", {f.name});
                    return;
                }
                if (pt.type != "point" && pt.type != "frame") {
                    designProblem("section_invalid", where + ": " + q(sec.point) + " is a " + pt.type + "; a point is needed",
                                  {}, "sketches", {f.name});
                    return;
                }
                mk.AddVertex(BRepBuilderAPI_MakeVertex(P(pt.origin)));
                continue;
            }
            if (!comp.sketch(sec.sketch)) {
                designProblem("unknown_sketch", where + " uses sketch " + q(sec.sketch) + ", which does not exist", {}, "sketches", {f.name});
                return;
            }
            auto loops = eval::findLoops(sketchGeom(sec.sketch));
            const eval::Loop* loop = nullptr;
            if (sec.profile.empty()) {
                if (loops.loops.size() != 1) {
                    designProblem("profile_needed",
                                  where + ": sketch " + q(sec.sketch) + " has " + std::to_string(loops.loops.size()) +
                                      " closed loops; name the one to use: {sketch: " + q(sec.sketch) + ", profile: <entity>}",
                                  loops.problems.empty() ? std::string() : loops.problems[0], "sketches", {f.name});
                    return;
                }
                loop = &loops.loops[0];
            } else {
                for (auto& l : loops.loops)
                    for (auto& e : l.entities)
                        if (e == sec.profile) loop = &l;
                if (!loop) {
                    designProblem("profile_invalid", where + ": " + q(sec.profile) + " is not part of a closed loop of sketch " + q(sec.sketch),
                                  "close the loop with coincident constraints on its end points", "sketches", {f.name, sec.profile});
                    return;
                }
            }
            std::vector<std::pair<TopoDS_Edge, std::string>> src;
            TopoDS_Wire w;
            if (!loopWire(f, where, sec.sketch, anchors.sketchPlane(sec.sketch), loop, w, src)) return;
            if (!haveSides) {
                for (auto& [e, n] : src) sides.push_back({e, FaceLabel{"", f.name, n, "side"}});
                haveSides = true;
            }
            mk.AddWire(w);
            ++outlines;
        }
        if (outlines == 0) {
            designProblem("section_invalid", fname + ": a loft needs at least one outline section", {}, "sketches", {f.name});
            return;
        }
        try {
            mk.Build();
        } catch (const Standard_Failure&) {
        }
        if (!mk.IsDone()) {
            fail(kernelProblem(qn, fname, "the loft could not be built through its sections; sections that cross each other "
                                          "or twist a lot cannot be skinned", true, {f.name}));
            return;
        }
        const FaceLabel startLabel{"", f.name, "", "start"}, endLabel{"", f.name, "", "end"};
        TopoDS_Shape solid = mk.Shape();
        FaceLabelsPtr labels = labelSwept(mk, solid, sides, &startLabel, &endLabel);
        std::string why;
        double vol;
        if (!validSolid(solid, why, vol)) {
            fail(kernelProblem(qn, fname, why + " (sections in different directions, or a skin folding onto itself)", true, {f.name}));
            return;
        }
        fuseIntoLayer(f.layer, f.name, LabelledShape{solid, labels});
    };

    // [FT-8] Bevel: whole faces sloped about the line where each meets a hinge plane.
    auto applyBevel = [&](const Feature& f, const std::string& fname) {
        auto layerIdx = layerBodies(f.layer);
        if (layerIdx.empty()) {
            designProblem("nothing_to_round", fname + ": layer " + q(f.layer) + " has no body yet at this step",
                          "add the bevel after the features that make the body (steps apply in order)", "labels", {f.name});
            return;
        }
        std::vector<std::string> layerFeatureNames;
        LabelledShape current = layerShape(layerIdx, layerFeatureNames);
        TopoDS_Shape body = current.shape;
        std::vector<QueryBody> qb{{f.layer, body, current.labels}};
        // A faces query evaluated on the body at this step, with its expected count.
        auto facesOf = [&](const std::string& name, std::vector<QueryMatch>& found) {
            QueryDef d = queryOf(comp, name);
            if (d.kind != "faces") {
                designProblem("invalid_query", fname + ": " + q(name) + " is an edges query; a bevel needs faces queries",
                              "declare faces(name, {...})", "labels", {f.name, name});
                return false;
            }
            try {
                found = evaluateQuery(d, qb, queryLookupFor(comp));
            } catch (const std::invalid_argument& e) {
                designProblem("invalid_query", fname + ": query anchor " + q(name) + ": " + e.what(), {}, "labels", {f.name, name});
                return false;
            }
            if (!d.countOk(found.size())) {
                Problem p;
                p.code = "reference_broken";
                p.component = qn;
                p.message = fname + ": " + queryMismatch(name, d, found) + " (on layer " + q(f.layer) +
                            " as built by the features before " + q(f.name) + ")";
                p.hint = "fix the selector or its count; list_labels shows the faces [REF-1]";
                p.guide = "labels";
                p.members = {f.name, name};
                fail(p);
                return false;
            }
            res.stepQueries[name] = StepQuery{f.name, qb, found};
            return true;
        };
        // The hinge plane: one planar face of a faces query, or a plane anchor.
        gp_Pln hinge;
        if (const Anchor* ha = comp.anchor(f.hinge); ha && ha->type == "faces") {
            std::vector<QueryMatch> hf;
            if (!facesOf(f.hinge, hf)) return;
            if (hf.size() != 1 || hf[0].surface != "plane") {
                designProblem("hinge_invalid", fname + ": the hinge " + q(f.hinge) + " must name one planar face; it names " +
                                                   std::to_string(hf.size()) + (hf.size() == 1 ? " " + hf[0].surface + " face" : " faces"),
                              {}, "labels", {f.name, f.hinge});
                return;
            }
            BRepAdaptor_Surface sf(TopoDS::Face(hf[0].shape));
            hinge = sf.Plane();
        } else {
            eval::Placement pl;
            try {
                pl = anchors.evaluate(f.hinge, fname + " hinge");
            } catch (const Rejection&) {
                designProblem("hinge_invalid", fname + ": the hinge " + q(f.hinge) + " is neither a faces query anchor nor a plane anchor",
                              {}, "labels", {f.name, f.hinge});
                return;
            }
            if (pl.type != "plane" && pl.type != "frame") {
                designProblem("hinge_invalid", fname + ": the hinge " + q(f.hinge) + " is a " + pl.type + "; a plane is needed",
                              {}, "labels", {f.name, f.hinge});
                return;
            }
            hinge = gp_Pln(P(pl.origin), D(pl.z));
        }
        const double angle = scalarLocked(f.angle, expr::kAngle, fname + " angle");
        if (!(std::fabs(angle) >= 1e-4) || std::fabs(angle) >= std::numbers::pi / 2 - 1e-4) {
            designProblem("angle_invalid", fname + ": the angle must be between 0 and 90deg (either sign), not " +
                                               expr::formatNumber(angle * 180 / std::numbers::pi) + "deg",
                          {}, "labels", {f.name});
            return;
        }
        std::vector<TopoDS_Face> faces;
        std::vector<std::string> faceLabels;
        for (auto& name : f.faces) {
            std::vector<QueryMatch> found;
            if (!facesOf(name, found)) return;
            for (auto& m : found) {
                bool dup = false;
                for (auto& x : faces) dup |= x.IsSame(m.shape);
                if (!dup) { faces.push_back(TopoDS::Face(m.shape)); faceLabels.push_back(m.label); }
            }
        }
        const gp_Dir n = hinge.Axis().Direction();
        BRepOffsetAPI_DraftAngle mk(body);
        try {
            for (size_t i = 0; i < faces.size(); ++i) {
                BRepAdaptor_Surface sf(faces[i]);
                if (sf.GetType() == GeomAbs_Plane && sf.Plane().Axis().Direction().IsParallel(n, 1e-6)) {
                    designProblem("bevel_invalid", fname + ": face " + faceLabels[i] + " is parallel to the hinge plane, "
                                                   "so it cannot be tilted about it",
                                  "pick a hinge plane that crosses or bounds the face, e.g. the face next to it", "labels", {f.name});
                    return;
                }
                // Pulled from the hinge plane towards the face: a positive angle then removes material.
                GProp_GProps g;
                BRepGProp::SurfaceProperties(faces[i], g);
                gp_Vec toFace(hinge.Location(), g.CentreOfMass());
                gp_Dir pull = toFace.Dot(gp_Vec(n)) < 0 ? n.Reversed() : n;
                mk.Add(faces[i], pull, angle, hinge);
                if (!mk.AddDone()) {
                    designProblem("bevel_invalid", fname + ": face " + faceLabels[i] + " cannot be sloped about the hinge plane "
                                                   "(its neighbours cannot be extended to meet it)",
                                  "bevel fewer faces at once, or pick a hinge plane the face meets", "labels", {f.name});
                    return;
                }
            }
            mk.Build();
        } catch (const Standard_Failure&) {
        }
        auto tooLarge = [&](const std::string& detail) {
            designProblem("bevel_invalid", fname + ": the bevel of " + expr::formatNumber(angle * 180 / std::numbers::pi) +
                                               "deg on " + std::to_string(faces.size()) + " face" + (faces.size() > 1 ? "s" : "") +
                                               " (" + faceLabels[0] + (faces.size() > 1 ? ", ..." : "") + ") could not be built: " + detail,
                          "use a smaller angle (a face that slopes past its neighbours vanishes), or bevel fewer faces at once",
                          "labels", {f.name});
        };
        if (!mk.IsDone()) { tooLarge("the sloped faces do not close into a solid"); return; }
        TopoDS_Shape result = mk.Shape();
        std::string why;
        double vol;
        if (!validSolid(result, why, vol)) { tooLarge(why); return; }
        auto labels = carryLabels(mk, {{body, current.labels}}, result);
        layerFeatureNames.push_back(f.name);
        replaceLayer(f.layer, layerIdx, LabelledShape{result, labels}, layerFeatureNames);
    };

    for (size_t si = from; si < to; ++si) {
        if (si > from) storeNode(si - 1);   // the state after the previous step
        const StepRef& st = steps[si];
        res.nextSeq = uint64_t(si + 1) << 32;   // [PERF-20] bodies made by this step
        // ROBOTCAD_PROFILE: steps that take long are named.
        struct StepTimer {
            const StepRef& st;
            const std::string& qn;
            std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
            ~StepTimer() {
                if (!solver::profile::enabled()) return;
                double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                if (s >= 0.2)
                    std::fprintf(stderr, "[profile] step %.2f s: %s %s of %s\n", s, st.modifier ? "modifier" : "feature",
                                 (st.modifier ? st.modifier->name : st.feature->name).c_str(), qn.c_str());
            }
        } stepTimer{st, qn};
        if (st.modifier) {
            // [PERF-18] Consecutive cuts of the same single target: one boolean (nodes only after the run).
            std::vector<const Modifier*> run;
            if (batchCutsOn())
                for (size_t sj = si; sj < to && steps[sj].modifier; ++sj) {
                    const Modifier& m = *steps[sj].modifier;
                    if (m.op != "cut" || m.targets.size() != 1 || m.targets != st.modifier->targets ||
                        m.operand == m.targets.front() || !holdsLocked(m.requires_, comp, cs.params()))
                        break;
                    // A through operand is sized from the target's box as the cuts before it left it: it starts a run.
                    if (!run.empty()) {
                        std::string why;
                        auto where = resolveLayer(cs, m.operand, why);
                        if (!where) break;
                        if (std::any_of(res.bodies.begin(), res.bodies.end(), [&](const Body& b) { return b.through && bodyIn(b, *where); }))
                            break;
                    }
                    run.push_back(&m);
                }
            if (run.size() > 1 && applyCutRun(cs, res, run)) {
                cutRunCount().fetch_add(1);
                si += run.size() - 1;
                continue;
            }
            applyModifiers(project, cs, res, &st.modifier->name);
            continue;
        }
        const Feature& f = *st.feature;
        try {
            if (!holdsLocked(f.requires_, comp, cs.params())) continue;
            const std::string fname = "feature " + q(f.name) + " of " + q(qn);
            if (f.type == "fillet" || f.type == "chamfer" || f.type == "bevel") {
                if (!comp.layer(f.layer)) {
                    designProblem("unknown_layer", fname + " changes layer " + q(f.layer) + ", which does not exist", {}, "layers", {f.name});
                    continue;
                }
                if (f.type == "bevel") applyBevel(f, fname);
                else applyRounding(f, fname);
                continue;
            }
            if (f.type != "extrude" && f.type != "revolve" && f.type != "sweep" && f.type != "loft") {
                designProblem("not_implemented", fname + ": feature type " + q(f.type) + " is not available",
                              "extrude, revolve, sweep, loft, fillet, chamfer and bevel are available", "sketches", {f.name});
                continue;
            }
            const bool revolve = f.type == "revolve";
            const bool sweepFeature = f.type == "sweep";
            const Layer* layer = comp.layer(f.layer);
            if (!layer) {
                designProblem("unknown_layer", fname + " puts its result in layer " + q(f.layer) + ", which does not exist",
                              "declare the layer with declare_layer first", "layers", {f.name});
                continue;
            }
            if (layer->kind == "material" && !project.material(layer->material)) {
                designProblem("unknown_material",
                              "layer " + q(layer->name) + " refers to material " + q(layer->material) + ", which does not exist",
                              "create it with create_material", "layers", {layer->name});
                continue;
            }
            if (f.type == "loft") {
                applyLoft(f, fname);
                continue;
            }
            const bool through = f.extent == "through" && !revolve;
            const Sketch* sk = comp.sketch(f.sketch);
            if (!sk) {
                designProblem("unknown_sketch", fname + " uses sketch " + q(f.sketch) + ", which does not exist", {},
                              "sketches", {f.name});
                continue;
            }
            auto loops = eval::findLoops(sketchGeom(f.sketch));
            // Profile selection [SK-5].
            std::vector<const eval::Loop*> selected;
            if (f.profile.empty()) {
                if (loops.loops.size() != 1) {
                    designProblem("profile_needed",
                                  fname + ": sketch " + q(f.sketch) + " has " + std::to_string(loops.loops.size()) +
                                      " closed loops; name the ones to use with `profile` (any entity of each loop)",
                                  loops.problems.empty() ? std::string() : loops.problems[0], "sketches", {f.name});
                    continue;
                }
                selected.push_back(&loops.loops[0]);
            } else {
                bool bad = false;
                for (auto& name : f.profile) {
                    const eval::Loop* found = nullptr;
                    for (auto& l : loops.loops)
                        for (auto& e : l.entities)
                            if (e == name) found = &l;
                    if (!found) {
                        std::string why = sk->entity(name) ? "it is not part of a closed loop" : "there is no such entity";
                        if (!loops.problems.empty() && sk->entity(name)) why += " (" + loops.problems[0] + ")";
                        designProblem("profile_invalid", fname + ": profile entry " + q(name) + ": " + why,
                                      "close the loop with coincident constraints on its end points", "sketches", {f.name, name});
                        bad = true;
                        break;
                    }
                    if (std::find(selected.begin(), selected.end(), found) == selected.end()) selected.push_back(found);
                }
                if (bad) continue;
            }
            double distance = 0;
            eval::Placement plane = anchors.sketchPlane(f.sketch);
            gp_Ax1 revolveAxis;
            double revolveAngle = 2 * std::numbers::pi;
            if (revolve) {
                // The axis: a sketch line or the sketch's own x_axis / y_axis.
                Eigen::Vector3d a0, a1;
                if (f.axis == "x_axis" || f.axis == "y_axis" || f.axis.empty()) {
                    a0 = plane.toWorld(0, 0);
                    a1 = f.axis == "x_axis" ? plane.toWorld(1, 0) : plane.toWorld(0, 1);
                    if (f.axis.empty()) {
                        designProblem("axis_needed", fname + " needs an axis: a line of the sketch, or x_axis / y_axis",
                                      {}, "sketches", {f.name});
                        continue;
                    }
                } else {
                    const eval::EntityGeometry* g = nullptr;
                    for (auto& e : sketchGeom(f.sketch))
                        if (e.name == f.axis) g = &e;
                    if (g && g->kind == EntityKind::Line) {
                        a0 = plane.toWorld(g->v[0], g->v[1]);
                        a1 = plane.toWorld(g->v[2], g->v[3]);
                    } else {
                        // [FT-2] Any axis anchor.
                        eval::Placement ax;
                        try {
                            ax = anchors.evaluate(f.axis, fname + " axis");
                        } catch (const Rejection&) {
                            designProblem("axis_invalid", fname + ": the axis " + q(f.axis) + " is neither a line of sketch " +
                                                              q(f.sketch) + ", x_axis / y_axis, nor an axis anchor",
                                          {}, "sketches", {f.name});
                            continue;
                        }
                        if (ax.type != "axis" && ax.type != "frame") {
                            designProblem("axis_invalid", fname + ": the axis " + q(f.axis) + " is a " + ax.type + "; an axis is needed",
                                          {}, "sketches", {f.name});
                            continue;
                        }
                        a0 = ax.origin;
                        a1 = ax.origin + ax.z;
                    }
                }
                if ((a1 - a0).norm() < 1e-9) {
                    designProblem("axis_invalid", fname + ": the axis has zero length", {}, "sketches", {f.name});
                    continue;
                }
                revolveAxis = gp_Ax1(P(a0), D((a1 - a0).normalized()));
                if (!f.angle.empty()) revolveAngle = scalarLocked(f.angle, expr::kAngle, fname + " angle");
                if (!(revolveAngle > 1e-6) || revolveAngle > 2 * std::numbers::pi + 1e-9) {
                    designProblem("angle_invalid", fname + ": the angle must be above 0 and at most 360deg", {},
                                  "sketches", {f.name});
                    continue;
                }
            } else if (!through && !sweepFeature) {
            if (f.distance.empty()) {
                designProblem("distance_needed", fname + " needs a distance", {}, "sketches", {f.name});
                continue;
            }
            distance = scalarLocked(f.distance, expr::kLength, fname + " distance");
            }
            double taper = 0;
            if (!f.taper.empty() && f.type == "extrude") {
                taper = scalarLocked(f.taper, expr::kAngle, fname + " taper");
                if (std::fabs(taper) < 1e-9) taper = 0;
                if (through || std::fabs(taper) >= std::numbers::pi / 2 - 1e-4) {
                    designProblem("taper_invalid", fname + (through ? ": a through extrude takes no taper"
                                                                    : ": the taper must be between -90 and 90deg"),
                                  {}, "sketches", {f.name});
                    continue;
                }
            }
            if (!revolve && !through && !sweepFeature && !(distance >= kMinFeatureSize)) {
                designProblem("distance_too_small",
                              fname + ": the distance is " + std::to_string(distance) + " mm; the minimum is " +
                                  std::to_string(kMinFeatureSize) + " mm",
                              {}, "sketches", {f.name});
                continue;
            }
            // Selected loops whose outlines cross each other make no valid solid: name them.
            {
                auto cross = [](std::pair<double, double> a, std::pair<double, double> b, std::pair<double, double> c,
                                std::pair<double, double> d) {
                    auto o = [](auto p, auto q2, auto r) {
                        return (q2.first - p.first) * (r.second - p.second) - (q2.second - p.second) * (r.first - p.first);
                    };
                    double d1 = o(a, b, c), d2 = o(a, b, d), d3 = o(c, d, a), d4 = o(c, d, b);
                    const double eps = 1e-9;
                    return ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps)) && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps));
                };
                // Within one loop, non-neighbouring segments must not even touch (a crossing exactly at a sample
                // point is still a crossing). Collinear segments are left to the kernel.
                auto touches = [](std::pair<double, double> a, std::pair<double, double> b, std::pair<double, double> c,
                                  std::pair<double, double> d) {
                    auto o = [](auto p, auto q2, auto r) {
                        return (q2.first - p.first) * (r.second - p.second) - (q2.second - p.second) * (r.first - p.first);
                    };
                    const double eps = 1e-9;
                    double d1 = o(a, b, c), d2 = o(a, b, d), d3 = o(c, d, a), d4 = o(c, d, b);
                    if (std::fabs(d1) <= eps && std::fabs(d2) <= eps) return false;
                    return !((d1 > eps && d2 > eps) || (d1 < -eps && d2 < -eps)) && !((d3 > eps && d4 > eps) || (d3 < -eps && d4 < -eps));
                };
                bool overlap = false;
                // A loop whose outline crosses itself (a figure eight drawn with four lines) bounds no face: name
                // the two curves and where they cross.
                for (size_t i = 0; i < selected.size() && !overlap; ++i) {
                    auto& P = selected[i]->polygon;
                    auto& E = selected[i]->segmentEntity;
                    const size_t n = P.size();
                    for (size_t a = 0; a < n && !overlap; ++a)
                        for (size_t b = a + 2; b < n && !overlap; ++b) {
                            if (a == 0 && b == n - 1) continue;   // neighbours through the closing vertex
                            auto p0 = P[a], p1 = P[(a + 1) % n], p2 = P[b], p3 = P[(b + 1) % n];
                            if (!touches(p0, p1, p2, p3)) continue;
                            overlap = true;
                            const double dx = p1.first - p0.first, dy = p1.second - p0.second;
                            const double ex = p3.first - p2.first, ey = p3.second - p2.second;
                            const double den = dx * ey - dy * ex;
                            const double t = den != 0 ? ((p2.first - p0.first) * ey - (p2.second - p0.second) * ex) / den : 0;
                            char at[80];
                            std::snprintf(at, sizeof at, "(%.4g, %.4g)", p0.first + t * dx, p0.second + t * dy);
                            const std::string ea = E.size() == n ? selected[i]->entities[size_t(E[a])] : selected[i]->entities[0];
                            const std::string eb = E.size() == n ? selected[i]->entities[size_t(E[b])] : selected[i]->entities[0];
                            designProblem("profile_self_crossing",
                                          fname + ": the loop through " + q(selected[i]->entities[0]) + " crosses itself: " +
                                              (ea == eb ? q(ea) + " crosses itself" : q(ea) + " and " + q(eb) + " cross") +
                                              " at " + at + " (sketch coordinates), so it bounds no face",
                                          "a profile's outline must not cross itself; check where its points are placed (two "
                                          "corners swapped make a bow tie) and the constraints that place them; render_view "
                                          "of the sketch shows the loop",
                                          "sketches", {f.name, ea, eb});
                        }
                }
                for (size_t i = 0; i < selected.size() && !overlap; ++i)
                    for (size_t j = i + 1; j < selected.size() && !overlap; ++j) {
                        auto& A = selected[i]->polygon;
                        auto& B = selected[j]->polygon;
                        for (size_t a = 0; a < A.size() && !overlap; ++a)
                            for (size_t b = 0; b < B.size() && !overlap; ++b)
                                if (cross(A[a], A[(a + 1) % A.size()], B[b], B[(b + 1) % B.size()])) {
                                    overlap = true;
                                    designProblem("profile_invalid",
                                                  fname + ": the loops through " + q(selected[i]->entities[0]) + " and " +
                                                      q(selected[j]->entities[0]) + " overlap (their outlines cross), so they "
                                                      "make no valid solid",
                                                  "select only one of them in `profile`, or put one fully inside the other "
                                                  "(a hole) or apart, or make the shape with two features",
                                                  "sketches", {f.name, selected[i]->entities[0], selected[j]->entities[0]});
                                }
                    }
                if (overlap) continue;
            }
            // [FT-2] A revolve profile must stay on one side of its axis.
            std::string axisText;
            if (revolve) {
                Eigen::Vector3d a0(revolveAxis.Location().X(), revolveAxis.Location().Y(), revolveAxis.Location().Z());
                Eigen::Vector3d dir(revolveAxis.Direction().X(), revolveAxis.Direction().Y(), revolveAxis.Direction().Z());
                axisText = "the axis " + q(f.axis) + " is the world line through " + vecText(a0) + " along " + dirText(dir);
                bool coplanar = std::fabs(dir.dot(plane.z)) < 1e-9 && std::fabs((a0 - plane.origin).dot(plane.z)) < 1e-6;
                std::string crossing;
                if (coplanar) {
                    Eigen::Vector3d side = plane.z.cross(dir);
                    double lo = 0, hi = 0;
                    for (auto* l : selected)
                        for (auto [u, v] : l->polygon) {
                            double s = (plane.toWorld(u, v) - a0).dot(side);
                            lo = std::min(lo, s);
                            hi = std::max(hi, s);
                        }
                    if (lo < -1e-6 && hi > 1e-6)
                        crossing = "the profile crosses the revolve axis: it reaches " + expr::formatNumber(hi) + " mm on one side and " +
                                   expr::formatNumber(-lo) + " mm on the other";
                } else if (std::fabs(dir.dot(plane.z)) > 1e-9) {
                    double t = (plane.origin - a0).dot(plane.z) / dir.dot(plane.z);
                    Eigen::Vector3d X = a0 + dir * t;
                    double u = (X - plane.origin).dot(plane.x), v = (X - plane.origin).dot(plane.y);
                    for (auto* l : selected)
                        if (l->contains(u, v)) crossing = "the revolve axis passes through the profile at " + vecText(X);
                }
                if (!crossing.empty()) {
                    designProblem("profile_crosses_axis", fname + ": " + crossing + " (" + axisText + ")",
                                  "revolve a profile that lies on one side of the axis (it may touch it): often half the "
                                  "section, with one side on the axis",
                                  "sketches", {f.name});
                    continue;
                }
            }
            // [FT-3] Sweep: the path as one wire, starting where the profile is.
            TopoDS_Wire pathWire;
            if (sweepFeature) {
                const Sketch* ps = comp.sketch(f.pathSketch);
                if (!ps || f.path.empty()) {
                    designProblem("path_invalid", fname + " needs a path: curves of a sketch, in order", {}, "sketches", {f.name});
                    continue;
                }
                eval::Placement pathPlane = anchors.sketchPlane(f.pathSketch);
                auto pathGeometry = sketchGeom(f.pathSketch);
                std::vector<const eval::EntityGeometry*> curves;
                for (auto& n : f.path) {
                    const eval::EntityGeometry* g = nullptr;
                    for (auto& e : pathGeometry)
                        if (e.name == n) g = &e;
                    if (!g || g->kind == EntityKind::Point || g->kind == EntityKind::Rectangle) {
                        designProblem("path_invalid", fname + ": path entry " + q(n) + " is not a curve of sketch " + q(f.pathSketch),
                                      {}, "sketches", {f.name, n});
                        curves.clear();
                        break;
                    }
                    curves.push_back(g);
                }
                if (curves.empty()) continue;
                BRepBuilderAPI_MakeWire mw;
                bool bad = false;
                for (size_t i = 0; i < curves.size() && !bad; ++i) {
                    bool ok;
                    std::string err;
                    TopoDS_Edge e = makeEdge(*curves[i], pathPlane, ok, err);
                    if (!ok) {
                        fail(kernelProblem(qn, fname + ": path curve " + q(curves[i]->name),
                                           err.rfind("zero_length:", 0) == 0 ? err.substr(12) : err, true, {f.name}));
                        bad = true;
                        break;
                    }
                    mw.Add(e);
                    if (!mw.IsDone()) {
                        designProblem("path_invalid", fname + ": path curve " + q(curves[i]->name) + " does not meet " +
                                                          (i ? q(curves[i - 1]->name) : std::string("the previous one")),
                                      "list the path's curves in order and make consecutive ends coincident", "sketches", {f.name});
                        bad = true;
                    }
                }
                if (bad) continue;
                pathWire = mw.Wire();
                // Where the path starts and which way it goes: the end of the first curve not shared with the second.
                auto pts = eval::samplePolyline(*curves[0], 64);
                bool reversed = false;
                if (curves.size() > 1) {
                    auto next = eval::samplePolyline(*curves[1], 64);
                    auto d = [](auto a, auto b) { return std::hypot(a.first - b.first, a.second - b.second); };
                    double startShared = std::min(d(pts.front(), next.front()), d(pts.front(), next.back()));
                    double endShared = std::min(d(pts.back(), next.front()), d(pts.back(), next.back()));
                    reversed = startShared < endShared;
                }
                if (reversed) std::reverse(pts.begin(), pts.end());
                Eigen::Vector3d start = pathPlane.toWorld(pts[0].first, pts[0].second);
                Eigen::Vector3d tangent = (pathPlane.toWorld(pts[1].first, pts[1].second) - start).normalized();
                double off = (start - plane.origin).dot(plane.z);
                if (std::fabs(off) > 1e-4) {
                    designProblem("profile_not_at_path",
                                  fname + ": the profile's plane (sketch " + q(f.sketch) + ") must pass through the path's start " +
                                      vecText(start) + "; it is " + expr::formatNumber(std::fabs(off)) + " mm away",
                                  "put the profile sketch on a plane anchor at the path's start, normal along the path",
                                  "sketches", {f.name});
                    continue;
                }
                if (tangent.cross(plane.z).norm() > 1e-3) {
                    designProblem("profile_not_at_path",
                                  fname + ": the profile's plane must be perpendicular to the path at its start; the path "
                                          "starts along " + dirText(tangent) + " but the profile's normal is " + dirText(plane.z),
                                  "put the profile sketch on a plane whose normal is the path's starting direction",
                                  "sketches", {f.name});
                    continue;
                }
            }
            std::vector<TopoDS_Face> throughFaces;
            // Even-odd nesting among the selected loops: depth 0, 2, ... are outlines, odd ones are holes.
            auto depthOf = [&](const eval::Loop* l) {
                int d = 0;
                for (auto* o : selected)
                    if (o != l && o->contains(l->polygon[0].first, l->polygon[0].second)) ++d;
                return d;
            };
            TopoDS_Shape result;
            FaceLabelsPtr resultLabels;
            bool first = true, broken = false;
            std::vector<std::pair<TopoDS_Edge, std::string>> sourceEdges;   // profile curves by sketch entity [LBL-1]
            std::vector<std::pair<TopoDS_Edge, FaceLabel>> throughSides;
            const FaceLabel startLabel{"", f.name, "", "start"}, endLabel{"", f.name, "", "end"};
            for (auto* outer : selected) {
                int d = depthOf(outer);
                if (d % 2) continue;
                auto makeWire = [&](const eval::Loop* l, TopoDS_Wire& w) {
                    return loopWire(f, fname, f.sketch, plane, l, w, sourceEdges);
                };
                TopoDS_Wire ow;
                if (!makeWire(outer, ow)) { broken = true; break; }
                BRepBuilderAPI_MakeFace mf(ow, true);
                if (!mf.IsDone()) {
                    fail(kernelProblem(qn, fname + ": face from the loop through " + q(outer->entities[0]),
                                       "the outline is not planar or crosses itself", true, {f.name}));
                    broken = true;
                    break;
                }
                for (auto* inner : selected) {
                    if (inner == outer || depthOf(inner) != d + 1) continue;
                    if (!outer->contains(inner->polygon[0].first, inner->polygon[0].second)) continue;
                    TopoDS_Wire iw;
                    if (!makeWire(inner, iw)) { broken = true; break; }
                    // A hole must run against its outline. The wires follow the loops as drawn, so a hole
                    // drawn the other way round already does; reverse it only when it runs the same way.
                    const bool sameWay = (inner->signedArea > 0) == (outer->signedArea > 0);
                    mf.Add(sameWay ? TopoDS::Wire(iw.Reversed()) : iw);
                }
                if (broken) break;
                ShapeFix_Face fix(mf.Face());
                fix.Perform();
                TopoDS_Face face = fix.Face();
                std::vector<std::pair<TopoDS_Edge, FaceLabel>> sides;
                for (auto& [e, name] : nameProfileEdges(face, sourceEdges)) sides.push_back({e, FaceLabel{"", f.name, name, "side"}});
                if (through) {   // sized later, from the modifier's target [MOD-4]
                    throughFaces.push_back(face);
                    throughSides.insert(throughSides.end(), sides.begin(), sides.end());
                    first = false;
                    continue;
                }
                TopoDS_Shape solid;
                FaceLabelsPtr solidLabels;
                if (revolve) {
                    bool full = revolveAngle > 2 * std::numbers::pi - 1e-9;
                    BRepPrimAPI_MakeRevol rev = full ? BRepPrimAPI_MakeRevol(face, revolveAxis, true)
                                                     : BRepPrimAPI_MakeRevol(face, revolveAxis, revolveAngle, true);
                    if (!rev.IsDone()) {
                        fail(kernelProblem(qn, fname, "the revolution could not be built (" + axisText + ")", false, {f.name}));
                        broken = true;
                        break;
                    }
                    solid = rev.Shape();
                    solidLabels = labelSwept(rev, solid, sides, full ? nullptr : &startLabel, full ? nullptr : &endLabel);
                } else if (sweepFeature) {
                    BRepOffsetAPI_MakePipe pipe(pathWire, face);
                    pipe.Build();
                    if (!pipe.IsDone()) {
                        fail(kernelProblem(qn, fname, "the sweep could not be built; a path that bends tighter than the "
                                                      "profile's size folds the solid onto itself", true, {f.name}));
                        broken = true;
                        break;
                    }
                    solid = pipe.Shape();
                    solidLabels = labelSwept(pipe, solid, sides, &startLabel, &endLabel);
                } else {
                gp_Vec dir(D(plane.z));
                dir *= f.reverse ? -distance : distance;
                if (taper != 0) {
                    // [FT-1] Tapered: prisms from the sketch plane, their sides drafted about it.
                    auto drafted = [&](const gp_Vec& v, const FaceLabel* farLabel, TopoDS_Shape& out, FaceLabelsPtr& outLabels) {
                        BRepPrimAPI_MakePrism pr(face, v);
                        if (!pr.IsDone()) return false;
                        TopoDS_Shape straight = pr.Shape();
                        FaceLabelsPtr straightLabels = labelSwept(pr, straight, sides, f.symmetric ? nullptr : &startLabel, farLabel);
                        BRepOffsetAPI_DraftAngle da(straight);
                        const gp_Pln neutral(P(plane.origin), D(plane.z));
                        try {
                            for (TopExp_Explorer ex(straight, TopAbs_FACE); ex.More(); ex.Next()) {
                                bool cap = false;
                                for (const TopoDS_Shape c : {pr.FirstShape(), pr.LastShape()})
                                    for (TopExp_Explorer cx(c, TopAbs_FACE); cx.More(); cx.Next()) cap |= cx.Current().IsSame(ex.Current());
                                if (cap) continue;
                                da.Add(TopoDS::Face(ex.Current()), gp_Dir(v), taper, neutral);
                                if (!da.AddDone()) return false;
                            }
                            da.Build();
                        } catch (const Standard_Failure&) {
                            return false;
                        }
                        if (!da.IsDone()) return false;
                        out = da.Shape();
                        std::string why;
                        double vol;
                        if (!validSolid(out, why, vol)) return false;
                        outLabels = carryLabels(da, {{straight, straightLabels}}, out);
                        return true;
                    };
                    bool ok;
                    if (f.symmetric) {
                        TopoDS_Shape a, b;
                        FaceLabelsPtr la, lb;
                        ok = drafted(dir * 0.5, &endLabel, a, la) && drafted(dir * -0.5, &startLabel, b, lb);
                        if (ok) {
                            BRepAlgoAPI_Fuse fuse;
                            setUpBoolean(fuse, a, b);
                            fuse.SetFuzzyValue(0);   // as the shape constructor did
                            fuse.Build();
                            ok = fuse.IsDone();
                            if (ok) {
                                solid = fuse.Shape();
                                solidLabels = carryLabels(fuse, {{a, la}, {b, lb}}, solid);
                            }
                        }
                    } else {
                        ok = drafted(dir, &endLabel, solid, solidLabels);
                    }
                    if (!ok) {
                        const double reach = f.symmetric ? distance / 2 : distance;
                        designProblem("taper_invalid",
                                      fname + ": the taper of " + expr::formatNumber(taper * 180 / std::numbers::pi) +
                                          "deg could not be built: over " + expr::formatNumber(reach) + " mm the side faces move by " +
                                          expr::formatNumber(reach * std::tan(std::fabs(taper))) + " mm, and a profile (or a gap "
                                          "between outlines and holes) narrower than twice that closes before the far end",
                                      "use a smaller taper or a shorter distance; for a shape that ends in a point use loft "
                                      "with a {point} section",
                                      "sketches", {f.name});
                        broken = true;
                        break;
                    }
                } else {
                TopoDS_Shape base = face;
                if (f.symmetric) {
                    gp_Trsf t;
                    t.SetTranslation(dir * -0.5);
                    BRepBuilderAPI_Transform moved(face, t, true);
                    base = moved.Shape();
                    for (auto& [e, l] : sides) {
                        TopoDS_Shape m = moved.ModifiedShape(e);
                        if (!m.IsNull() && m.ShapeType() == TopAbs_EDGE) e = TopoDS::Edge(m);
                    }
                }
                BRepPrimAPI_MakePrism prism(base, dir);
                if (!prism.IsDone()) {
                    fail(kernelProblem(qn, fname, "the extrusion could not be built", false, {f.name}));
                    broken = true;
                    break;
                }
                solid = prism.Shape();
                solidLabels = labelSwept(prism, solid, sides, &startLabel, &endLabel);
                }
                }
                std::string why;
                double vol;
                if (!validSolid(solid, why, vol)) {
                    fail(kernelProblem(qn, fname, why, true, {f.name}));
                    broken = true;
                    break;
                }
                if (first) { result = solid; resultLabels = solidLabels; first = false; }
                else {
                    BRepAlgoAPI_Fuse fuse;
                    setUpBoolean(fuse, result, solid);
                    fuse.SetFuzzyValue(0);   // as the shape constructor did
                    fuse.Build();
                    if (!fuse.IsDone()) {
                        fail(kernelProblem(qn, fname + ": fuse of its outlines", "the boolean operation did not complete", false, {f.name}));
                        broken = true;
                        break;
                    }
                    resultLabels = carryLabels(fuse, {{result, resultLabels}, {solid, solidLabels}}, fuse.Shape());
                    result = fuse.Shape();
                }
            }
            if (through && !broken && !throughFaces.empty()) {
                BRep_Builder bb;
                TopoDS_Compound faces;
                bb.MakeCompound(faces);
                for (auto& fc : throughFaces) bb.Add(faces, fc);
                Body b;
                b.layer = f.layer;
                b.name = f.layer;
                b.construction = layer->kind == "construction";
            b.role = layer->role;
                b.role = layer->role;
                b.material = layer->material;
                if (auto m = project.material(layer->material)) b.colour = m->colour;
                else if (b.construction) b.colour = "#80A0FF";
                b.features = {f.name};
                b.through = std::make_shared<Through>();
                b.through->faces = std::make_shared<TopoDS_Shape>(faces);
                Eigen::Vector3d d = plane.z * (f.reverse ? -1.0 : 1.0);
                for (int k = 0; k < 3; ++k) b.through->dir[k] = d[k];
                b.through->symmetric = f.symmetric;
                b.through->sideLabels = throughSides;
                b.through->startLabel = startLabel;
                b.through->endLabel = endLabel;
                b.seq = res.nextSeq++;
                res.bodies.push_back(std::move(b));
                continue;
            }
            if (broken || first) {
                if (!broken && first)
                    designProblem("profile_invalid", fname + ": the selected loops contain no outline", {}, "sketches", {f.name});
                continue;
            }
            fuseIntoLayer(f.layer, f.name, LabelledShape{result, resultLabels});
        } catch (const Rejection& r) {
            Problem p = r.problem;
            p.component = qn;
            fail(p);
        } catch (const Standard_Failure& e) {
            fail(kernelProblem(qn, "feature " + q(f.name), e.GetMessageString() ? e.GetMessageString() : "kernel exception",
                               false, {f.name}));
        }
    }
    };
    // [PERF-20] Independent steps at once. A task is one step, or consecutive cuts of one target (the run of
    // PERF-18 forms inside it as it would in order). It runs on its own state: the bodies of the layers it reads
    // and writes, as the steps before it in the build order left them. It waits for the last earlier writer
    // of each; a task with a feature (a fillet may touch up its input's edges) also for the earlier readers
    // of what it replaces, so no shape is read while another step builds from it. Bodies keep the number of the step that made them, so the merged list is in
    // the order of one step after another; problems and step queries are taken in step order. A step whose
    // layers do not resolve waits for everything before it, and everything after waits for it.
    // Builds that store step nodes (an edit's validation) keep one step after another.
    if (useNodes || !parallelStepsOn() || steps.size() - firstStep < 2 || stepThreads() < 2) {
        runSteps(res, firstStep, steps.size());
    } else {
        using LayerKey = std::pair<std::string, std::string>;
        struct Task {
            size_t from, to;
            std::set<LayerKey> touches, writes;   // touches: read or written
            bool all = false;
            std::set<int> deps;
            std::map<LayerKey, int> source;   // where each touched layer comes from: a task, or -1 (before the steps)
            int barrier = -1;
        };
        auto mayBeThrough = [&](const LayerKey& k) {
            for (auto& b : res.bodies)
                if (b.through && bodyIn(b, k)) return true;
            if (!k.first.empty()) return false;
            for (auto& f : comp.features)
                if (f.layer == k.second && f.extent == "through") return true;
            return false;
        };
        std::vector<Task> tasks;
        for (size_t si = firstStep; si < steps.size();) {
            size_t sj = si + 1;
            const Modifier* m0 = steps[si].modifier;
            if (m0 && m0->op == "cut" && m0->targets.size() == 1)
                while (sj < steps.size() && steps[sj].modifier && steps[sj].modifier->op == "cut" &&
                       steps[sj].modifier->targets == m0->targets)
                    ++sj;
            Task t{si, sj};
            for (size_t k = si; k < sj && !t.all; ++k) {
                if (const Feature* f = steps[k].feature) {
                    t.touches.insert({"", f->layer});
                    t.writes.insert({"", f->layer});
                    continue;
                }
                const Modifier& m = *steps[k].modifier;
                std::string why;
                auto op = resolveLayer(cs, m.operand, why);
                if (!op) { t.all = true; break; }
                t.touches.insert(*op);
                if (mayBeThrough(*op)) t.writes.insert(*op);   // sized in place for its target
                for (auto& tp : m.targets) {
                    auto w = resolveLayer(cs, tp, why);
                    if (!w) { t.all = true; break; }
                    t.touches.insert(*w);
                    t.writes.insert(*w);
                }
            }
            tasks.push_back(std::move(t));
            si = sj;
        }
        {   // the graph
            std::map<LayerKey, int> lastWriter;
            std::map<LayerKey, std::vector<int>> readers;
            int lastBarrier = -1;
            for (int j = 0; j < int(tasks.size()); ++j) {
                Task& t = tasks[size_t(j)];
                t.barrier = lastBarrier;
                if (lastBarrier >= 0) t.deps.insert(lastBarrier);
                if (t.all) {
                    for (int i = 0; i < j; ++i) t.deps.insert(i);
                    lastBarrier = j;
                    lastWriter.clear();
                    readers.clear();
                    continue;
                }
                for (auto& k : t.touches) {
                    auto it = lastWriter.find(k);
                    const int w = it == lastWriter.end() ? -1 : it->second;
                    if (w >= 0) t.deps.insert(w);
                    t.source[k] = std::max(w, lastBarrier);
                }
                // Modifiers never change their inputs (non-destructive booleans; a through operand is sized
                // into a new shape): a task of modifiers alone need not wait for the readers of what it replaces.
                bool featureIn = false;
                for (size_t k = t.from; k < t.to; ++k) featureIn |= steps[k].feature != nullptr;
                if (featureIn)
                    for (auto& k : t.writes)
                        for (int r : readers[k]) t.deps.insert(r);
                for (auto& k : t.touches)
                    if (!t.writes.count(k)) readers[k].push_back(j);
                for (auto& k : t.writes) {
                    lastWriter[k] = j;
                    readers[k].clear();
                }
            }
        }
        // The state before the steps, by layer; each task's state after it, by layer.
        auto byLayer = [](std::vector<Body>&& bodies) {
            std::map<LayerKey, std::vector<Body>> m;
            for (auto& b : bodies) m[{b.instance, b.layer}].push_back(std::move(b));
            return m;
        };
        const std::map<LayerKey, std::vector<Body>> initial = byLayer(std::move(res.bodies));
        res.bodies.clear();
        const size_t n = tasks.size();
        std::vector<std::map<LayerKey, std::vector<Body>>> out(n);
        std::vector<BuildResult> partial(n);
        std::vector<std::exception_ptr> failed(n);
        // A task's written layers, as it left them (all of them for a task that waits for everything).
        auto writtenBy = [&](size_t i) {
            std::vector<LayerKey> keys;
            if (tasks[i].all)
                for (auto& [k, v] : out[i]) keys.push_back(k);
            else
                keys.assign(tasks[i].writes.begin(), tasks[i].writes.end());
            return keys;
        };
        // The whole state after tasks [0, upto).
        auto stateAfter = [&](size_t upto) {
            std::map<LayerKey, const std::vector<Body>*> st;
            for (auto& [k, v] : initial) st[k] = &v;
            static const std::vector<Body> none;
            for (size_t i = 0; i < upto; ++i)
                for (auto& k : writtenBy(i)) {
                    auto it = out[i].find(k);
                    st[k] = it == out[i].end() ? &none : &it->second;
                }
            return st;
        };
        auto runTask = [&](size_t j) {
            const Task& t = tasks[j];
            BuildResult local;
            if (t.all) {
                for (auto& [k, v] : stateAfter(j)) local.bodies.insert(local.bodies.end(), v->begin(), v->end());
            } else {
                for (auto& [k, src] : t.source) {
                    const std::map<LayerKey, std::vector<Body>>& from = src < 0 ? initial : out[size_t(src)];
                    if (auto it = from.find(k); it != from.end()) local.bodies.insert(local.bodies.end(), it->second.begin(), it->second.end());
                }
            }
            std::stable_sort(local.bodies.begin(), local.bodies.end(), [](const Body& a, const Body& b) { return a.seq < b.seq; });
            runSteps(local, t.from, t.to);
            out[j] = byLayer(std::move(local.bodies));
            partial[j].problems = std::move(local.problems);
            partial[j].stepQueries = std::move(local.stepQueries);
        };
        {   // the workers: a task starts when the tasks it waits for are done, the earliest first
            std::mutex m;
            std::condition_variable cv;
            std::vector<int> waiting(n);
            std::vector<std::vector<size_t>> dependents(n);
            for (size_t j = 0; j < n; ++j) {
                waiting[j] = int(tasks[j].deps.size());
                for (int d : tasks[j].deps) dependents[size_t(d)].push_back(j);
            }
            std::set<size_t> ready;
            for (size_t j = 0; j < n; ++j)
                if (waiting[j] == 0) ready.insert(j);
            size_t finished = 0;
            bool stop = false;
            auto worker = [&] {
                std::unique_lock<std::mutex> lock(m);
                while (true) {
                    cv.wait(lock, [&] { return stop || finished == n || !ready.empty(); });
                    if (stop || finished == n) return;
                    const size_t j = *ready.begin();
                    ready.erase(ready.begin());
                    lock.unlock();
                    try {
                        runTask(j);
                    } catch (...) {
                        failed[j] = std::current_exception();
                    }
                    lock.lock();
                    ++finished;
                    if (failed[j]) stop = true;
                    for (size_t d : dependents[j])
                        if (--waiting[d] == 0) ready.insert(d);
                    cv.notify_all();
                }
            };
            std::vector<std::thread> pool;
            const int threads = std::min<int>(stepThreads(), int(n));
            for (int i = 0; i < threads; ++i) pool.emplace_back(worker);
            for (auto& th : pool) th.join();
        }
        for (size_t j = 0; j < n; ++j)
            if (failed[j]) std::rethrow_exception(failed[j]);
        for (auto& [k, v] : stateAfter(n)) res.bodies.insert(res.bodies.end(), v->begin(), v->end());
        std::stable_sort(res.bodies.begin(), res.bodies.end(), [](const Body& a, const Body& b) { return a.seq < b.seq; });
        for (auto& p : partial) {
            res.problems.insert(res.problems.end(), p.problems.begin(), p.problems.end());
            for (auto& [name, q2] : p.stepQueries) res.stepQueries[name] = q2;
        }
        if (verifyMode()) {   // one step after another must give exactly the same
            BuildResult seq;
            for (auto& [k, v] : initial) seq.bodies.insert(seq.bodies.end(), v.begin(), v.end());
            std::stable_sort(seq.bodies.begin(), seq.bodies.end(), [](const Body& a, const Body& b) { return a.seq < b.seq; });
            seq.problems = res.problems;
            seq.problems.resize(res.problems.size() - [&] { size_t c = 0; for (auto& p : partial) c += p.problems.size(); return c; }());
            runSteps(seq, firstStep, steps.size());
            const std::string a = fingerprint(res), b = fingerprint(seq);
            if (a != b) {
                std::fprintf(stderr, "parallel steps mismatch for %s\n--- at once\n%s--- one after another\n%s", qn.c_str(), a.c_str(), b.c_str());
                std::abort();
            }
        }
    }
    if (steps.size() > firstStep) storeNode(steps.size() - 1);

    // [CAB-2] The routes' wires, in this Component's frame, after every step: nothing cuts or merges them.
    if (!comp.routes.empty()) {
        std::lock_guard<std::recursive_mutex> lock(evalMutex());
        for (auto& b : routeBodies(project, cs, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), res.problems)) {
            b.seq = res.nextSeq++;
            res.bodies.push_back(std::move(b));
        }
    }

    // At the top of the build, a through operand nothing used is sized from all the
    // other bodies, so that it can be shown.
    const bool unsized = std::any_of(res.bodies.begin(), res.bodies.end(), [](const Body& b) { return b.through && !b.shape; });
    if (!cs.parent() && unsized) {
        // The bodies' stored boxes: recomputing tight boxes over curved faces is slow.
        Bnd_Box all;
        for (auto& b : res.bodies)
            if (b.shape && !b.through) {
                all.Update(b.bboxMin[0], b.bboxMin[1], b.bboxMin[2]);
                all.Update(b.bboxMax[0], b.bboxMax[1], b.bboxMax[2]);
            }
        for (auto& b : res.bodies)
            if (b.through && !b.shape && !all.IsVoid()) {
                if (auto s = sizeThrough(*b.through, all)) setShape(b, s->shape, s->labels);
            }
        std::erase_if(res.bodies, [](const Body& b) { return b.through && !b.shape; });
    }
    // [MESH-1] Each own body's tolerance: its layer's, else the Component's (children's bodies got
    // theirs in their own build).
    for (auto& b : res.bodies)
        if (b.instance.empty()) {
            const Layer* l = cs.component().layer(b.layer);
            b.meshTolerance = l && l->meshTolerance > 0 ? l->meshTolerance : cs.component().meshTolerance;
        }
    const auto meshStart = std::chrono::steady_clock::now();
    if (opt.tessellate) {
        // [PERF-19] The bodies' meshes at once, largest first (a mesh is a function of its body alone).
        std::vector<Body*> todo;
        for (auto& b : res.bodies)
            if (b.shape && b.mesh.empty()) todo.push_back(&b);
        std::vector<size_t> faces(todo.size(), 0);
        for (size_t i = 0; i < todo.size(); ++i)
            for (TopExp_Explorer ex(*todo[i]->shape, TopAbs_FACE); ex.More(); ex.Next()) ++faces[i];
        std::vector<size_t> order(todo.size());
        for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::stable_sort(order.begin(), order.end(), [&](size_t x, size_t y) { return faces[x] > faces[y]; });
        forEachInParallel(order.size(), [&](size_t k) { todo[order[k]]->mesh = meshOfBody(*todo[order[k]], opt); });
    }
    buildTimer.meshing = std::chrono::duration<double>(std::chrono::steady_clock::now() - meshStart).count();
    if (restored && verifyMode()) {
        // [BLD-C4, BLD-C8] A restored node must give exactly what building every step gives.
        noStepNodes() = true;
        BuildResult fresh = buildUncached(project, cs, opt, memo);
        noStepNodes() = false;
        BuildResult restoredCopy = res;
        if (!opt.tessellate)   // meshes nobody asked for (children cached with meshes since): harmless
            for (auto* r2 : {&restoredCopy, &fresh})
                for (auto& b2 : r2->bodies) b2.mesh = {};
        const std::string a = fingerprint(restoredCopy), b = fingerprint(fresh);
        if (a != b) {
            std::fprintf(stderr, "step node mismatch for %s (restored after step %zu of %zu)\n--- restored\n%s--- fresh\n%s",
                         qn.c_str(), firstStep, steps.size(), a.c_str(), b.c_str());
            std::abort();
        }
    }
    return res;
}

// ---------------------------------------------------------------------------
// [BLD-C1..C5] Build cache. A Component's build result is kept, keyed by a hash
// of its definition, the solved values and parameters it uses, the materials,
// the build options, and recursively the same for every instance below it plus
// each instance's placement. A child is built in its own frame, so a cached
// child is reused under any placement. Shapes are shared, never modified in
// place; meshes are copied with the result.
// ---------------------------------------------------------------------------
namespace {

struct Hasher {
    uint64_t a = 0xcbf29ce484222325ull, b = 0x84222325cbf29ce4ull;
    void bytes(const void* p, size_t n) {
        auto* c = static_cast<const unsigned char*>(p);
        for (size_t i = 0; i < n; ++i) {
            a = (a ^ c[i]) * 0x100000001b3ull;
            b = ((b ^ c[i]) * 0x880355f21e6d1965ull);
            b ^= b >> 29;
        }
    }
    void str(const std::string& s) { size_t n = s.size(); bytes(&n, sizeof n); bytes(s.data(), n); }
    void num(double v) {   // rounded: solver noise must not cause misses
        char buf[40];
        if (std::fabs(v) < 1e-10) v = 0;
        int n = std::snprintf(buf, sizeof buf, "%.10g", v);
        str(std::string(buf, size_t(n)));
    }
    void key(const BuildKey& k) { bytes(&k.a, sizeof k.a); bytes(&k.b, sizeof k.b); }
};

BuildKey keyOf(const Project& project, const eval::ComponentSystem& cs, const BuildOptions& opt, KeyMemo& memo) {
    if (auto it = memo.find(&cs); it != memo.end()) return it->second;
    Hasher h;
    h.str("rc-build-1");
    h.num(cs.parent() ? 0 : 1);           // the top of a build sizes unused through operands
    h.num(opt.linearDeflection);
    h.num(opt.overrideTolerance ? 1 : 0);
    h.num(opt.angularDeflection);
    // Not opt.tessellate: a build without meshes (validation, measure) serves a later one that needs
    // them, which only tessellates what is missing (buildCached).
    const Component& comp = cs.component();
    h.str(comp.qualifiedName);
    h.str(io::componentGeometryText(comp));
    for (auto& [n, v] : cs.params().numbers) { h.str(n); h.num(v); }
    for (auto& [n, v] : cs.params().enums) { h.str(n); h.str(v); }
    for (auto& [n, set] : cs.params().sets) { h.str(n); for (auto& v : set) h.str(v); }
    // Solved values of this level. The instance's own placement lives in the
    // parent ("<prefix>placement.*") and is left out: it does not change the
    // child's geometry in its own frame.
    const std::string& prefix = cs.prefix();
    const std::string ownPlacement = prefix + "placement.";
    for (auto& u : cs.system().unknowns) {
        if (u.path.compare(0, prefix.size(), prefix) != 0) continue;
        if (!prefix.empty() && u.path.compare(0, ownPlacement.size(), ownPlacement) == 0) continue;
        h.str(u.path);
        h.num(u.value);
    }
    for (auto& [qn, m] : project.materials) { h.str(qn); h.str(m ? m->colour : std::string()); }
    for (auto& r : comp.routes) {   // [CAB-1] the cables the routes lay: their sections
        h.str(r.cable);
        if (const Component* cc = project.component(r.cable)) {
            h.str(io::componentGeometryText(*cc));
            for (auto& [path, v] : project.resolvedFor(r.cable).values) { h.str(path); h.num(v); }
        }
    }
    for (auto& name : cs.childNames()) {
        const eval::ComponentSystem* child = cs.child(name);
        h.str(name);
        if (!child) continue;
        h.key(keyOf(project, *child, opt, memo));
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        cs.childTransform(name, R, t);
        for (int i = 0; i < 9; ++i) h.num(R.data()[i]);
        for (int i = 0; i < 3; ++i) h.num(t[i]);
        const Instance* decl = cs.instanceDecl(name);
        h.num(decl && decl->reference ? 1 : 0);
    }
    BuildKey k{h.a, h.b};
    memo[&cs] = k;
    return k;
}

enum class CacheMode { On, Off, Verify };

CacheMode cacheMode() {
    static const CacheMode mode = [] {
        const char* e = std::getenv("ROBOTCAD_BUILD_CACHE");
        std::string v = e ? e : "";
        if (v == "off" || v == "0") return CacheMode::Off;
        if (v == "verify") return CacheMode::Verify;
        return CacheMode::On;
    }();
    return mode;
}

constexpr size_t kMaxEntries = 2048;   // Component results and step nodes [BLD-C8]
constexpr size_t kMaxBytes = size_t(512) << 20;

struct CacheEntry {
    BuildResult result;
    size_t bytes = 0;
    uint64_t lastUse = 0;
    BuildKey lineage{};   // the Component and its parameters: versions of "the same thing"
};

// Versions kept per Component and parameters: the current one plus a few for undo and redo. Every
// edit of a Component makes a new version; without this limit they piled up (a car each time).
constexpr size_t kVersionsPerLineage = 4;

struct Cache {
    std::mutex mutex;
    std::map<BuildKey, CacheEntry> entries;
    // [PERF-15] Keys being built now: a second caller waits for the first (the window's scene and its
    // validation ask for the same first build at once) and then takes the hit. Keys form a DAG [BLD-C7],
    // so a builder never waits on a key it holds.
    std::set<BuildKey> building;
    std::condition_variable built;
    size_t bytes = 0;
    uint64_t tick = 0;
    BuildCacheStats stats;
};

Cache& cache() {
    static Cache c;
    return c;
}

// What a shape really occupies: its faces' surfaces (B-spline poles dominate after lofts and
// fillets), their edges' curves, and the triangulation the mesher leaves on each face. It used to
// be guessed at 2 KB a face, far below a lofted car body, so the cache's limit did not hold.
size_t shapeBytes(const TopoDS_Shape& shape) {
    size_t n = 0;
    TopTools_IndexedMapOfShape faces, edges;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    for (int i = 1; i <= faces.Extent(); ++i) {
        const TopoDS_Face& f = TopoDS::Face(faces(i));
        n += 512;
        TopLoc_Location loc;
        Handle(Geom_Surface) surf = BRep_Tool::Surface(f, loc);
        if (auto bs = Handle(Geom_BSplineSurface)::DownCast(surf))
            n += size_t(bs->NbUPoles()) * size_t(bs->NbVPoles()) * 32 + size_t(bs->NbUKnots() + bs->NbVKnots()) * 12;
        else
            n += 256;
        if (Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(f, loc); !t.IsNull())
            n += size_t(t->NbNodes()) * (24 + 16 + 12) + size_t(t->NbTriangles()) * 12;
    }
    for (int i = 1; i <= edges.Extent(); ++i) {
        n += 384;   // the edge, its 3D curve and its curves on the faces
        double a, b;
        Handle(Geom_Curve) c = BRep_Tool::Curve(TopoDS::Edge(edges(i)), a, b);
        if (auto bc = Handle(Geom_BSplineCurve)::DownCast(c)) n += size_t(bc->NbPoles()) * 32 * 3;
    }
    return n;
}

size_t approxBytes(const BuildResult& r) {
    size_t n = 1024;
    for (auto& b : r.bodies) {
        n += 4096;   // bookkeeping and labels, rough
        n += (b.mesh.positions.size() + b.mesh.normals.size()) * sizeof(float) + b.mesh.indices.size() * sizeof(unsigned) +
             b.mesh.triangleFace.size() * sizeof(int);
        for (auto& e : b.mesh.edges) n += e.size() * sizeof(float);
        if (b.shape) n += shapeBytes(*b.shape);
    }
    return n;
}

// What verification compares: everything a caller can observe, at a tolerance
// far below any feature size.
std::string fingerprint(const BuildResult& r) {
    std::string out;
    char buf[256];
    auto n = [](double v) { return std::fabs(v) < 1e-7 ? 0.0 : v; };   // the key ignores noise below this too
    for (auto& b : r.bodies) {
        out += b.instance + "|" + b.name + "|" + b.layer + "|" + b.material + "|" + b.colour + "|" + b.role + "|" +
               (b.construction ? "c" : "") + (b.reference ? "r" : "") + (b.through ? "t" : "") + "|";
        for (auto& f : b.features) out += f + ",";
        if (b.shape) {
            GProp_GProps g;
            BRepGProp::VolumeProperties(*b.shape, g);
            int faces = 0, edges = 0;
            for (TopExp_Explorer ex(*b.shape, TopAbs_FACE); ex.More(); ex.Next()) ++faces;
            for (TopExp_Explorer ex(*b.shape, TopAbs_EDGE); ex.More(); ex.Next()) ++edges;
            std::snprintf(buf, sizeof buf, " vol=%.6g faces=%d edges=%d", n(g.Mass()), faces, edges);
            out += buf;
        }
        if (b.labels) {
            std::vector<std::string> ls;
            for (auto& l : b.labels->labels) ls.push_back(labelSetText(l));
            std::sort(ls.begin(), ls.end());
            out += " labels=";
            for (auto& l : ls) out += l + ";";
        }
        std::snprintf(buf, sizeof buf, " box=%.6g,%.6g,%.6g/%.6g,%.6g,%.6g tris=%zu\n", n(b.bboxMin[0]), n(b.bboxMin[1]),
                      n(b.bboxMin[2]), n(b.bboxMax[0]), n(b.bboxMax[1]), n(b.bboxMax[2]), b.mesh.indices.size() / 3);
        out += buf;
    }
    for (auto& p : r.problems) out += "problem " + p.code + ": " + p.message + "\n";
    for (auto& [name, sq] : r.stepQueries) {
        out += "step query " + name + " @" + sq.feature + ":";
        for (auto& m : sq.matches) out += " " + m.label;
        out += "\n";
    }
    return out;
}

// ---------------------------------------------------------------------------
// [BLD-C8] Step nodes.
// ---------------------------------------------------------------------------
bool& noStepNodes() {
    thread_local bool v = false;
    return v;
}
bool stepNodesOn() { return cacheMode() != CacheMode::Off; }
bool verifyMode() { return cacheMode() == CacheMode::Verify; }
} // namespace
bool buildVerifyMode() { return verifyMode(); }
namespace {

// Step nodes kept per Component and parameters: a Component has a few dozen steps; the latest
// version's chain and some of the previous one fit.
constexpr size_t kStepNodesPerLineage = 96;

void hashPlacement(Hasher& h, const eval::Placement& p) {
    h.str(p.type);
    for (const Eigen::Vector3d* v : {&p.origin, &p.x, &p.y, &p.z})
        for (int i = 0; i < 3; ++i) h.num((*v)[i]);
    h.str(p.surface);
    h.num(p.radius);
    h.num(p.mirrored ? 1 : 0);
}

BuildKey lineageOf(const eval::ComponentSystem& cs, const char* tag) {
    Hasher h;
    h.str(tag);
    h.str(cs.component().qualifiedName);
    h.num(cs.parent() ? 0 : 1);
    for (auto& [n, v] : cs.params().numbers) { h.str(n); h.num(v); }
    for (auto& [n, v] : cs.params().enums) { h.str(n); h.str(v); }
    for (auto& [n, set] : cs.params().sets) { h.str(n); for (auto& v : set) h.str(v); }
    return BuildKey{h.a, h.b};
}

// Node 0: the state before the Component's own steps (children placed, layer merges applied).
std::optional<BuildKey> nodeZeroKey(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt, KeyMemo& memo) {
    try {
        Hasher h;
        h.str("rc-step-node-0");
        const Component& comp = cs.component();
        h.key(lineageOf(cs, "lineage"));
        h.num(opt.linearDeflection);
        h.num(opt.overrideTolerance ? 1 : 0);
        h.num(opt.angularDeflection);
        h.num(opt.tessellate ? 1 : 0);
        for (auto& [qn, m] : project.materials) { h.str(qn); h.str(m ? m->colour : std::string()); }
        for (auto& name : cs.childNames()) {
            eval::ComponentSystem* child = cs.child(name);
            h.str(name);
            if (!child) continue;
            h.key(keyOf(project, *child, opt, memo));
            Eigen::Matrix3d R;
            Eigen::Vector3d t;
            cs.childTransform(name, R, t);
            for (int i = 0; i < 9; ++i) h.num(R.data()[i]);
            for (int i = 0; i < 3; ++i) h.num(t[i]);
            const Eigen::Matrix3d M = cs.mirrorMatrix(name);
            for (int i = 0; i < 9; ++i) h.num(M.data()[i]);
            const Instance* decl = cs.instanceDecl(name);
            h.num(decl && decl->reference ? 1 : 0);
        }
        for (auto& l : comp.layers) {
            if (l.merge.empty()) continue;
            h.str(l.name);
            h.str(l.kind);
            h.str(l.material);
            h.str(l.role);
            h.str(l.requires_);
            h.num(eval::requiresHolds(l.requires_, comp, cs.params()) ? 1 : 0);
            for (auto& m : l.merge) h.str(m);
        }
        return BuildKey{h.a, h.b};
    } catch (...) {
        return std::nullopt;   // cannot be keyed: this build uses no nodes
    }
}

// Node i: node i-1 and exactly what step i reads, as evaluated.
std::optional<BuildKey> stepNodeKey(const BuildKey& prev, const Project& project, eval::ComponentSystem& cs,
                                    eval::AnchorEvaluator& anchors, const SketchGeometry& geometry, const StepRef& st) {
    try {
        Hasher h;
        h.str("rc-step-node");
        h.key(prev);
        const Component& comp = cs.component();
        auto holds = [&](const std::string& cond) { return eval::requiresHolds(cond, comp, cs.params()); };
        auto layerDef = [&](const std::string& n) {
            h.str("L" + n);
            const Layer* l = comp.layer(n);
            if (!l) { h.str("-"); return; }
            h.str(l->kind);
            h.str(l->material);
            h.str(l->role);
            h.str(l->requires_);
            const Material* m = project.material(l->material);
            h.str(m ? m->colour : std::string());
            for (auto& x : l->merge) h.str(x);
        };
        auto list = [&](const std::vector<std::string>& v) { h.num(double(v.size())); for (auto& x : v) h.str(x); };
        if (st.modifier) {
            const Modifier& m = *st.modifier;
            h.str("M");
            h.str(m.name);
            h.str(m.op);
            h.str(m.operand);
            list(m.targets);
            h.str(m.requires_);
            const bool on = holds(m.requires_);
            h.num(on ? 1 : 0);
            if (on) {
                // Own layers; a child's exposed layer ("inst.layer") is covered by the child's key in node 0.
                for (const std::string* path : {&m.operand}) layerDef(*path);
                for (auto& t : m.targets) layerDef(t);
            }
            return BuildKey{h.a, h.b};
        }
        const Feature& f = *st.feature;
        h.str("F");
        for (const std::string* x : {&f.type, &f.name, &f.sketch, &f.distance, &f.extent, &f.layer, &f.axis, &f.angle,
                                     &f.taper, &f.hinge, &f.radius, &f.pathSketch, &f.requires_})
            h.str(*x);
        list(f.profile);
        list(f.faces);
        list(f.edges);
        list(f.path);
        h.num(f.symmetric ? 1 : 0);
        h.num(f.reverse ? 1 : 0);
        h.num(f.ruled ? 1 : 0);
        h.num(double(f.sections.size()));
        for (auto& sec : f.sections) { h.str(sec.sketch); h.str(sec.profile); h.str(sec.point); }
        const bool on = holds(f.requires_);
        h.num(on ? 1 : 0);
        if (!on) return BuildKey{h.a, h.b};
        layerDef(f.layer);
        auto sketchIn = [&](const std::string& name) {
            if (name.empty()) return;
            h.str("S" + name);
            if (auto it = geometry.find(name); it != geometry.end())
                for (auto& e : it->second) {
                    h.str(e.name);
                    h.num(double(int(e.kind)));
                    h.num(e.construction ? 1 : 0);
                    h.num(double(e.v.size()));
                    for (double x : e.v) h.num(x);
                    h.num(double(e.polyline.size()));
                    for (double x : e.polyline) h.num(x);
                }
            else
                h.str("(no geometry)");
            try {
                hashPlacement(h, anchors.sketchPlane(name));
            } catch (const Rejection& r) {
                h.str("error " + r.problem.message);
            }
        };
        sketchIn(f.sketch);
        sketchIn(f.pathSketch);
        for (auto& sec : f.sections) sketchIn(sec.sketch);
        auto anchorIn = [&](const std::string& name) {
            if (name.empty()) return;
            h.str("A" + name);
            const Anchor* a = comp.anchor(name);
            if (a && (a->type == "faces" || a->type == "edges")) return;   // a query: matched on the state, defs below
            try {
                hashPlacement(h, anchors.evaluate(name, "step node"));
            } catch (const Rejection& r) {
                h.str("error " + r.problem.message);
            }
        };
        anchorIn(f.axis);
        anchorIn(f.hinge);
        for (auto& sec : f.sections) anchorIn(sec.point);
        if (f.type == "fillet" || f.type == "chamfer" || f.type == "bevel")
            for (auto& a : comp.anchors)   // query definitions (one may name another)
                if (a.type == "faces" || a.type == "edges") {
                    h.str(a.name);
                    h.str(a.type);
                    h.str(a.definition);
                    h.str(a.requires_);
                }
        auto scalar = [&](const std::string& text, expr::Dim dim) {
            if (text.empty()) return;
            try {
                h.num(cs.evaluateScalar(text, dim, "step node"));
            } catch (const Rejection& r) {
                h.str("error " + r.problem.message);
            }
        };
        scalar(f.distance, expr::kLength);
        scalar(f.radius, expr::kLength);
        scalar(f.angle, expr::kAngle);
        scalar(f.taper, expr::kAngle);
        return BuildKey{h.a, h.b};
    } catch (...) {
        return std::nullopt;   // this step and those after it are not cached
    }
}

std::optional<BuildResult> nodeLookup(const BuildKey& key) {
    Cache& c = cache();
    std::lock_guard lock(c.mutex);
    auto it = c.entries.find(key);
    if (it == c.entries.end()) return std::nullopt;
    it->second.lastUse = ++c.tick;
    ++c.stats.stepHits;
    return it->second.result;   // shapes shared
}

void nodeStore(const BuildKey& key, const BuildResult& state, std::set<const void*>& stored, const eval::ComponentSystem& cs) {
    // What this node adds: the shapes not already in an earlier node of this build.
    size_t bytes = 1024;
    for (auto& b : state.bodies) {
        bytes += 1024;
        if (b.shape && stored.insert(b.shape.get()).second) bytes += shapeBytes(*b.shape);
    }
    const BuildKey lineage = lineageOf(cs, "step-lineage");
    Cache& c = cache();
    std::lock_guard lock(c.mutex);
    if (c.entries.count(key) || bytes > kMaxBytes / 4) return;
    c.entries[key] = CacheEntry{state, bytes, ++c.tick, lineage};
    c.bytes += bytes;
    ++c.stats.stepStores;
    for (;;) {   // the oldest nodes of this Component beyond the limit go first
        std::vector<std::map<BuildKey, CacheEntry>::iterator> same;
        for (auto it = c.entries.begin(); it != c.entries.end(); ++it)
            if (it->second.lineage == lineage) same.push_back(it);
        if (same.size() <= kStepNodesPerLineage) break;
        auto oldest = *std::min_element(same.begin(), same.end(), [](auto& x, auto& y) { return x->second.lastUse < y->second.lastUse; });
        c.bytes -= oldest->second.bytes;
        c.entries.erase(oldest);
        ++c.stats.evictions;
    }
    while (c.entries.size() > kMaxEntries || c.bytes > kMaxBytes) {   // least recently used goes first
        auto oldest = c.entries.begin();
        for (auto it = c.entries.begin(); it != c.entries.end(); ++it)
            if (it->second.lastUse < oldest->second.lastUse) oldest = it;
        c.bytes -= oldest->second.bytes;
        c.entries.erase(oldest);
        ++c.stats.evictions;
    }
}

BuildResult buildCached(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt, KeyMemo& memo) {
    const CacheMode mode = cacheMode();
    if (mode == CacheMode::Off) return buildUncached(project, cs, opt, memo);
    const BuildKey key = keyOf(project, cs, opt, memo);
    Cache& c = cache();
    std::optional<BuildResult> hit;
    {
        std::unique_lock lock(c.mutex);
        for (;;) {
            if (auto it = c.entries.find(key); it != c.entries.end()) {
                it->second.lastUse = ++c.tick;
                ++c.stats.hits;
                hit = it->second.result;   // shapes shared, meshes copied
                break;
            }
            if (!c.building.count(key)) {   // ours to build (also when the one we waited for stored nothing)
                c.building.insert(key);
                ++c.stats.misses;
                break;
            }
            ++c.stats.waits;
            c.built.wait(lock, [&] { return !c.building.count(key); });
        }
    }
    struct Release {   // the key is no longer being built: on return and on a throw
        Cache& c;
        BuildKey key;
        bool on;
        ~Release() {
            if (!on) return;
            {
                std::lock_guard lock(c.mutex);
                c.building.erase(key);
            }
            c.built.notify_all();
        }
    } release{c, key, !hit};
    if (hit) {
        if (opt.tessellate) {
            // Cached without meshes (a validation build): mesh the shapes now, once, and keep the meshes.
            bool added = false;
            for (auto& b : hit->bodies)
                if (b.shape && b.mesh.empty()) {
                    b.mesh = meshOfBody(b, opt);
                    added = true;
                    if (solver::profile::enabled())
                        std::fprintf(stderr, "[profile] cache hit meshed %s/%s: %zu triangles\n", cs.component().qualifiedName.c_str(),
                                     bodyKey(b).c_str(), b.mesh.indices.size() / 3);
                }
            if (added) {
                std::lock_guard lock(c.mutex);
                if (auto it = c.entries.find(key); it != c.entries.end()) {
                    const size_t before = it->second.bytes, after = approxBytes(*hit);
                    it->second.result = *hit;
                    it->second.bytes = after;
                    c.bytes = c.bytes - before + after;
                }
            }
        }
        if (mode == CacheMode::Verify) {
            BuildResult fresh = buildUncached(project, cs, opt, memo);
            BuildResult cached = *hit;
            if (!opt.tessellate)   // either may carry meshes nobody asked for (cached children): harmless
                for (auto* r2 : {&cached, &fresh})
                    for (auto& b : r2->bodies) b.mesh = {};
            std::string a = fingerprint(cached), b = fingerprint(fresh);
            if (a != b) {
                std::fprintf(stderr, "build cache mismatch for %s\n--- cached\n%s--- fresh\n%s",
                             cs.component().qualifiedName.c_str(), a.c_str(), b.c_str());
                std::abort();
            }
        }
        return std::move(*hit);
    }
    BuildResult res = buildUncached(project, cs, opt, memo);
    size_t bytes = approxBytes(res);
    std::lock_guard lock(c.mutex);
    c.building.erase(key);   // stored (or not) under this lock: a waiter wakes to the entry
    if (bytes <= kMaxBytes / 4 && !c.entries.count(key)) {
        BuildKey lineage;
        {
            Hasher h;
            h.str(cs.component().qualifiedName);
            h.num(cs.parent() ? 0 : 1);
            for (auto& [n, v] : cs.params().numbers) { h.str(n); h.num(v); }
            for (auto& [n, v] : cs.params().enums) { h.str(n); h.str(v); }
            for (auto& [n, set] : cs.params().sets) { h.str(n); for (auto& v : set) h.str(v); }
            lineage = BuildKey{h.a, h.b};
        }
        c.entries[key] = CacheEntry{res, bytes, ++c.tick, lineage};
        c.bytes += bytes;
        // Older versions of the same thing beyond the few kept go first.
        for (;;) {
            std::vector<std::map<BuildKey, CacheEntry>::iterator> same;
            for (auto it = c.entries.begin(); it != c.entries.end(); ++it)
                if (it->second.lineage == lineage) same.push_back(it);
            if (same.size() <= kVersionsPerLineage) break;
            auto oldest = *std::min_element(same.begin(), same.end(), [](auto& x, auto& y) {
                return x->second.lastUse < y->second.lastUse;
            });
            c.bytes -= oldest->second.bytes;
            c.entries.erase(oldest);
            ++c.stats.evictions;
        }
        while (c.entries.size() > kMaxEntries || c.bytes > kMaxBytes) {   // least recently used goes first
            auto oldest = c.entries.begin();
            for (auto it = c.entries.begin(); it != c.entries.end(); ++it)
                if (it->second.lastUse < oldest->second.lastUse) oldest = it;
            c.bytes -= oldest->second.bytes;
            c.entries.erase(oldest);
            ++c.stats.evictions;
        }
    }
    return res;
}

} // namespace

BuildResult build(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt) {
    solver::profile::Scope ps(solver::profile::GeometryBuilds);
    if (opt.tessellate) sweepMeshCache();
    KeyMemo memo;
    return buildCached(project, cs, opt, memo);
}

BuildCacheStats buildCacheStats() {
    Cache& c = cache();
    std::lock_guard lock(c.mutex);
    BuildCacheStats s = c.stats;
    s.cutRuns = cutRunCount().load();
    s.entries = c.entries.size();
    s.bytes = c.bytes;
    return s;
}

std::vector<QueryBody> queryBodies(const BuildResult& built, bool includeConstruction) {
    std::vector<QueryBody> out;
    for (auto& b : built.bodies)
        if (b.shape && b.labels && (includeConstruction || !b.construction)) out.push_back({bodyKey(b), *b.shape, b.labels});
    return out;
}

QueryDef queryOf(const Component& comp, const std::string& name) {
    const Anchor* a = comp.anchor(name);
    if (!a || (a->type != "faces" && a->type != "edges")) {
        std::vector<std::string> names;
        for (auto& x : comp.anchors)
            if (x.type == "faces" || x.type == "edges") names.push_back(x.name);
        std::string m = comp.qualifiedName + " has no query anchor " + q(name);
        auto sug = expr::suggestNames(name, names);
        if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
        throw reject("unknown_anchor", m, "declare one with declare_query(C, faces(...) or edges(...), doc)", "labels", {name});
    }
    try {
        return parseQuery(a->type, a->definition);
    } catch (const std::invalid_argument& e) {
        throw reject("invalid_query", "query anchor " + q(name) + ": " + e.what(), {}, "labels", {name});
    }
}

QueryLookup queryLookupFor(const Component& comp) {
    return [&comp](const std::string& n) -> std::optional<QueryDef> {
        const Anchor* a = comp.anchor(n);
        if (!a || (a->type != "faces" && a->type != "edges")) return std::nullopt;
        try {
            return parseQuery(a->type, a->definition);
        } catch (const std::invalid_argument&) {
            return std::nullopt;
        }
    };
}

std::vector<QueryMatch> queryMatches(const Component& comp, const std::string& name, const BuildResult& built,
                                     std::vector<QueryBody>& bodies, std::string* feature) {
    auto it = built.stepQueries.find(name);
    if (it != built.stepQueries.end()) {
        bodies = it->second.bodies;
        if (feature) *feature = it->second.feature;
        return it->second.matches;
    }
    bodies = queryBodies(built);
    if (feature) feature->clear();
    return runQuery(comp, name, bodies);
}

std::vector<QueryMatch> runQuery(const Component& comp, const std::string& name, const std::vector<QueryBody>& bodies) {
    QueryDef d = queryOf(comp, name);
    try {
        return evaluateQuery(d, bodies, queryLookupFor(comp));
    } catch (const std::invalid_argument& e) {
        throw reject("invalid_query", "query anchor " + q(name) + ": " + e.what(), {}, "labels", {name});
    }
}

std::string queryMismatch(const std::string& name, const QueryDef& d, const std::vector<QueryMatch>& found) {
    std::string what = d.kind == "faces" ? "face" : "edge";
    std::string m = "query anchor " + q(name) + " expects " + d.countText() + " " + what + (d.any || d.count != 1 ? "s" : "") +
                    " but finds " + std::to_string(found.size());
    if (found.empty()) m += ": it vanished";
    else if (!d.any && found.size() > size_t(d.count)) m += ": split or widened into " + std::to_string(found.size());
    if (!found.empty()) m += ". It matches now:" + describeMatches(found);
    return m;
}

std::vector<Problem> checkQueries(const Component& comp, const BuildResult& built) {
    std::vector<Problem> out;
    std::set<std::string> usedByFeatures;
    for (auto& f : comp.features)
        if (f.type == "fillet" || f.type == "chamfer")
            for (auto& e : f.edges) usedByFeatures.insert(e);
        else if (f.type == "bevel") {
            for (auto& e : f.faces) usedByFeatures.insert(e);
            usedByFeatures.insert(f.hinge);
        }
    auto bodies = queryBodies(built);
    for (auto& a : comp.anchors) {
        if (a.type != "faces" && a.type != "edges") continue;
        if (usedByFeatures.count(a.name)) continue;
        try {
            QueryDef d = queryOf(comp, a.name);
            auto found = evaluateQuery(d, bodies, queryLookupFor(comp));
            if (d.countOk(found.size())) continue;
            Problem p;
            p.code = "reference_broken";
            p.component = comp.qualifiedName;
            p.message = queryMismatch(a.name, d, found);
            p.hint = "change the selector or its count (count: N or \"any\") if this is intended; otherwise the edit "
                     "changed the geometry the query names [REF-1]";
            p.guide = "labels";
            p.members = {a.name};
            out.push_back(p);
        } catch (const Rejection& r) {
            Problem p = r.problem;
            p.component = comp.qualifiedName;
            out.push_back(p);
        } catch (const std::invalid_argument& e) {
            Problem p;
            p.code = "invalid_query";
            p.component = comp.qualifiedName;
            p.message = "query anchor " + q(a.name) + ": " + e.what();
            p.guide = "labels";
            p.members = {a.name};
            out.push_back(p);
        }
    }
    return out;
}

void clearBuildCache() {
    Cache& c = cache();
    std::lock_guard lock(c.mutex);
    c.entries.clear();
    c.bytes = 0;
}

} // namespace rc::geom
