#include "geom/Build.h"

#include "eval/Loops.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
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
#include <map>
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
    p.hint = designError ? "check the profile and the values that size it"
                         : "try slightly different values or a different construction; report it if it persists";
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
        case EntityKind::Point: break;
        }
    } catch (const Standard_Failure& e) {
        err = e.GetMessageString() ? e.GetMessageString() : "kernel exception";
    }
    ok = false;
    if (err.empty()) err = "the curve is degenerate (zero length or zero radius)";
    return {};
}

Mesh tessellate(const TopoDS_Shape& shape, const BuildOptions& opt) {
    Mesh m;
    BRepMesh_IncrementalMesh mesher(shape, opt.linearDeflection, false, opt.angularDeflection, true);
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
        const TopoDS_Face& face = TopoDS::Face(ex.Current());
        TopLoc_Location loc;
        Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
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

bool validSolid(const TopoDS_Shape& s, std::string& why, double& volume) {
    BRepCheck_Analyzer an(s);
    if (!an.IsValid()) { why = "the result is not a valid solid"; return false; }
    GProp_GProps props;
    BRepGProp::VolumeProperties(s, props);
    volume = props.Mass();
    if (!(volume > 1e-9)) { why = "the result has no volume (" + std::to_string(volume) + " mm^3)"; return false; }
    return true;
}

} // namespace

BuildResult build(const Project& project, eval::ComponentSystem& cs, const BuildOptions& opt) {
    BuildResult res;
    const Component& comp = cs.component();
    const std::string& qn = comp.qualifiedName;
    eval::AnchorEvaluator anchors(cs);
    auto geometry = cs.sketchGeometry();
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

    std::map<std::string, std::vector<std::pair<std::string, TopoDS_Shape>>> perLayer; // layer -> (feature, solid)

    for (const Feature& f : comp.features) {
        try {
            if (!eval::requiresHolds(f.requires_, comp, cs.params())) continue;
            const std::string fname = "feature " + q(f.name) + " of " + q(qn);
            if (f.type != "extrude") {
                designProblem("not_implemented", fname + ": feature type " + q(f.type) + " is not available yet",
                              "milestone 1 implements extrude", "sketches", {f.name});
                continue;
            }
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
            if (f.extent == "through") {
                designProblem("not_implemented", fname + ": the through extent sizes an operand from its target; it "
                                                         "needs modifiers, which come in milestone 3",
                              "use a distance", "layers", {f.name});
                continue;
            }
            const Sketch* sk = comp.sketch(f.sketch);
            if (!sk) {
                designProblem("unknown_sketch", fname + " uses sketch " + q(f.sketch) + ", which does not exist", {},
                              "sketches", {f.name});
                continue;
            }
            auto loops = eval::findLoops(geometry[f.sketch]);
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
            if (f.distance.empty()) {
                designProblem("distance_needed", fname + " needs a distance", {}, "sketches", {f.name});
                continue;
            }
            distance = cs.evaluateScalar(f.distance, expr::kLength, fname + " distance");
            if (!(distance >= kMinFeatureSize)) {
                designProblem("distance_too_small",
                              fname + ": the distance is " + std::to_string(distance) + " mm; the minimum is " +
                                  std::to_string(kMinFeatureSize) + " mm",
                              {}, "sketches", {f.name});
                continue;
            }
            eval::Placement plane = anchors.sketchPlane(f.sketch);
            // Even-odd nesting among the selected loops: depth 0, 2, ... are outlines, odd ones are holes.
            auto depthOf = [&](const eval::Loop* l) {
                int d = 0;
                for (auto* o : selected)
                    if (o != l && o->contains(l->polygon[0].first, l->polygon[0].second)) ++d;
                return d;
            };
            TopoDS_Shape result;
            bool first = true, broken = false;
            for (auto* outer : selected) {
                int d = depthOf(outer);
                if (d % 2) continue;
                auto makeWire = [&](const eval::Loop* l, TopoDS_Wire& w) {
                    BRepBuilderAPI_MakeWire mw;
                    for (size_t i = 0; i < l->entities.size(); ++i) {
                        const eval::EntityGeometry* g = nullptr;
                        for (auto& e : geometry[f.sketch])
                            if (e.name == l->entities[i]) g = &e;
                        bool ok;
                        std::string err;
                        TopoDS_Edge e = makeEdge(*g, plane, ok, err);
                        if (!ok) {
                            fail(kernelProblem(qn, fname + ": edge from " + q(g->name), err, true, {f.name, g->name}));
                            return false;
                        }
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
                    mf.Add(TopoDS::Wire(iw.Reversed()));
                }
                if (broken) break;
                ShapeFix_Face fix(mf.Face());
                fix.Perform();
                TopoDS_Face face = fix.Face();
                gp_Vec dir(D(plane.z));
                dir *= f.reverse ? -distance : distance;
                TopoDS_Shape base = face;
                if (f.symmetric) {
                    gp_Trsf t;
                    t.SetTranslation(dir * -0.5);
                    base = BRepBuilderAPI_Transform(face, t, true).Shape();
                }
                BRepPrimAPI_MakePrism prism(base, dir);
                if (!prism.IsDone()) {
                    fail(kernelProblem(qn, fname, "the extrusion could not be built", false, {f.name}));
                    broken = true;
                    break;
                }
                TopoDS_Shape solid = prism.Shape();
                std::string why;
                double vol;
                if (!validSolid(solid, why, vol)) {
                    fail(kernelProblem(qn, fname, why, true, {f.name}));
                    broken = true;
                    break;
                }
                if (first) { result = solid; first = false; }
                else {
                    BRepAlgoAPI_Fuse fuse(result, solid);
                    if (!fuse.IsDone()) {
                        fail(kernelProblem(qn, fname + ": fuse of its outlines", "the boolean operation did not complete", false, {f.name}));
                        broken = true;
                        break;
                    }
                    result = fuse.Shape();
                }
            }
            if (broken || first) {
                if (!broken && first)
                    designProblem("profile_invalid", fname + ": the selected loops contain no outline", {}, "sketches", {f.name});
                continue;
            }
            perLayer[f.layer].push_back({f.name, result});
        } catch (const Rejection& r) {
            Problem p = r.problem;
            p.component = qn;
            fail(p);
        } catch (const Standard_Failure& e) {
            fail(kernelProblem(qn, "feature " + q(f.name), e.GetMessageString() ? e.GetMessageString() : "kernel exception",
                               false, {f.name}));
        }
    }

    // [LAY-2] Geometry in the same layer fuses; different layers never fuse.
    for (auto& [layerName, parts] : perLayer) {
        const Layer* layer = comp.layer(layerName);
        TopoDS_Shape fused = parts[0].second;
        std::vector<std::string> features = {parts[0].first};
        bool ok = true;
        for (size_t i = 1; i < parts.size(); ++i) {
            try {
                BRepAlgoAPI_Fuse fuse(fused, parts[i].second);
                if (!fuse.IsDone() || fuse.HasErrors()) {
                    fail(kernelProblem(qn, "fuse of " + q(parts[i - 1].first) + " and " + q(parts[i].first) + " in layer " + q(layerName),
                                       "the boolean operation did not complete", false, {parts[i - 1].first, parts[i].first}));
                    ok = false;
                    break;
                }
                fuse.SimplifyResult();
                fused = fuse.Shape();
                features.push_back(parts[i].first);
            } catch (const Standard_Failure& e) {
                fail(kernelProblem(qn, "fuse in layer " + q(layerName), e.GetMessageString() ? e.GetMessageString() : "kernel exception", false, {}));
                ok = false;
                break;
            }
        }
        if (!ok) continue;
        int index = 0;
        int count = 0;
        for (TopExp_Explorer ex(fused, TopAbs_SOLID); ex.More(); ex.Next()) ++count;
        for (TopExp_Explorer ex(fused, TopAbs_SOLID); ex.More(); ex.Next()) {
            const TopoDS_Shape& solid = ex.Current();
            std::string why;
            double vol;
            ++index;
            Body b;
            b.layer = layerName;
            b.name = count > 1 ? layerName + "#" + std::to_string(index) : layerName;
            if (!validSolid(solid, why, vol)) {
                fail(kernelProblem(qn, "body " + q(b.name), why, false, {layerName}));
                continue;
            }
            b.construction = layer->kind == "construction";
            b.material = layer->material;
            if (auto m = project.material(layer->material)) b.colour = m->colour;
            else if (b.construction) b.colour = "#80A0FF";
            b.features = features;
            b.shape = std::make_shared<TopoDS_Shape>(solid);
            Bnd_Box box;
            BRepBndLib::AddOptimal(solid, box, false, false);
            if (!box.IsVoid()) {
                double x0, y0, z0, x1, y1, z1;
                box.Get(x0, y0, z0, x1, y1, z1);
                b.bboxMin[0] = x0; b.bboxMin[1] = y0; b.bboxMin[2] = z0;
                b.bboxMax[0] = x1; b.bboxMax[1] = y1; b.bboxMax[2] = z1;
            }
            if (opt.tessellate) b.mesh = tessellate(solid, opt);
            res.bodies.push_back(std::move(b));
        }
    }
    return res;
}

} // namespace rc::geom
