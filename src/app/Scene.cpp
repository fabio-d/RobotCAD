#include "app/Scene.h"
#include "render/Blueprints.h"
#include "solver/Profile.h"

#include <optional>

#include "eval/Anchors.h"
#include "eval/Loops.h"

#include <functional>

namespace rc::app {

namespace {

QVector3D toQ(const Eigen::Vector3d& v) { return QVector3D(float(v.x()), float(v.y()), float(v.z())); }

// Sketch curves and anchors of one level of the instance tree, in the root's
// frame. Ids carry the instance path ("instance:base/anchor:rim_frame") so the
// outline can show and hide them at any depth.
void addLevel(eval::ComponentSystem& cs, const std::string& path, Scene& scene, std::vector<Problem>& problems) {
    const Component& comp = cs.component();
    const std::string pre = path.empty() ? "" : "instance:" + path + "/";
    const std::string where = path.empty() ? "" : " in instance `" + path + "` (" + comp.qualifiedName + ")";
    Eigen::Matrix3d R;
    Eigen::Vector3d t;
    cs.worldTransform(R, t);
    auto world = [&](const Eigen::Vector3d& p) { return toQ(R * p + t); };
    auto dir = [&](const Eigen::Vector3d& v) { return toQ(R * v); };
    eval::AnchorEvaluator& ae = cs.anchors();
    auto geometry = cs.sketchGeometry();
    for (auto& s : comp.sketches) {
        if (!geometry.count(s.name)) continue;
        eval::Placement plane;
        try {
            plane = ae.sketchPlane(s.name);
        } catch (const Rejection& r) {
            if (path.empty()) problems.push_back(r.problem);
            continue;
        }
        for (auto& g : geometry[s.name]) {
            const SketchEntity* e = s.entity(g.name);
            SceneCurve c;
            c.id = pre + "entity:" + s.name + "." + g.name;
            c.label = std::string("Sketch entity `") + s.name + "." + g.name + "` (" + entityKindName(g.kind) + ")" + where;
            if (e && !e->doc.empty()) c.label += "\n" + e->doc;
            c.construction = g.construction;
            std::vector<std::pair<double, double>> pts;
            if (g.kind == EntityKind::Point) {
                double d = 0.6;
                pts = {{g.v[0] - d, g.v[1]}, {g.v[0] + d, g.v[1]}, {g.v[0], g.v[1]}, {g.v[0], g.v[1] - d}, {g.v[0], g.v[1] + d}};
            } else pts = eval::samplePolyline(g, 64);
            for (auto [u, v] : pts) c.points.push_back(world(plane.toWorld(u, v)));
            scene.curves.push_back(std::move(c));
        }
    }
    SceneAnchor origin;
    origin.id = pre + "anchor:origin";
    origin.label = "Anchor `origin` (frame): the frame of " + comp.qualifiedName + where;
    origin.type = "frame";
    origin.origin = world(Eigen::Vector3d::Zero());
    origin.x = dir(Eigen::Vector3d::UnitX());
    origin.y = dir(Eigen::Vector3d::UnitY());
    origin.z = dir(Eigen::Vector3d::UnitZ());
    scene.anchors.push_back(origin);
    for (auto& a : comp.anchors) {
        if (a.type == "faces" || a.type == "edges") continue;   // query anchors: found on built geometry
        if (!eval::requiresHolds(a.requires_, comp, cs.params())) continue;
        try {
            auto p = ae.anchor(a.name);
            SceneAnchor sa;
            sa.id = pre + "anchor:" + a.name;
            std::string exposed;
            for (auto& e : comp.exposures)
                if (e.kind == "anchor" && e.member == a.name) exposed += (exposed.empty() ? ", exposed as `" : "`, `") + e.as;
            if (!exposed.empty()) exposed += "`";
            sa.label = "Anchor `" + a.name + "` (" + a.type + ")" + where + exposed + "\n" + a.doc + "\ndefinition: " + a.definition;
            sa.type = a.type == "surface" ? "axis" : a.type;
            sa.origin = world(p.origin);
            sa.x = dir(p.x);
            sa.y = dir(p.y);
            sa.z = dir(p.z);
            scene.anchors.push_back(sa);
        } catch (const Rejection& r) {
            if (path.empty()) problems.push_back(r.problem);
        }
    }
    for (auto& name : cs.childNames())
        if (auto* child = cs.child(name)) addLevel(*child, path.empty() ? name : path + "/" + name, scene, problems);
}

} // namespace

Scene buildScene(const Project& project, const std::string& qn, std::vector<Problem>& problems,
                 const std::map<std::string, double>* pose, const std::vector<double>* start,
                 std::vector<double>* solved) {
    Scene scene;
    const Component* comp = project.component(qn);
    if (!comp) return scene;
    try {
        eval::ComponentSystem cs(project, *comp, project.resolvedFor(qn));
        if (pose && !pose->empty()) {
            // [UI-M2] The user's pose: placements follow the joints from home, or from `start`.
            solver::SolveResult r;
            if (start && start->size() == cs.system().unknowns.size()) {
                cs.system().setValues(*start);
                r.converged = true;
            } else {
                r = cs.solve();
            }
            if (r.converged) r = cs.moveToPose(*pose);
            if (!r.converged)
                problems.push_back(Problem{Severity::Warning, "pose_unreachable",
                                           "the view could not move the mechanism to the slider values", {}, {}, "joints"});
        }
        if (solved) *solved = cs.system().values();
        {
            // [BP-2] Blueprints first: a drawing to trace shows even when nothing builds yet.
            std::vector<std::string> why;
            scene.blueprints = render::blueprintDraws(*comp, cs.anchors(), &why);
            for (auto& w : why) problems.push_back(Problem{Severity::Warning, "blueprint", w, {}, {}, "blueprints"});
        }
        auto built = geom::build(project, cs);
        std::optional<solver::profile::Scope> bodiesScope(std::in_place, solver::profile::SceneBodies);
        for (auto& p : built.problems) problems.push_back(p);
        for (auto& b : built.bodies) {
            SceneBody sb;
            const eval::ComponentSystem* owner = b.instance.empty() ? &cs : cs.systemAt(b.instance);
            const Component* oc = owner ? &owner->component() : comp;
            sb.id = b.instance.empty() ? "layer:" + b.layer : "instance:" + b.instance + "/" + b.name;
            const Layer* layer = oc->layer(b.layer);
            std::string what = b.construction ? "Construction body" : b.reference ? "Reference body" : "Part";
            sb.label = what + " `" + b.name + "` in layer `" + b.layer + "`";
            if (!b.material.empty()) sb.label += ", material " + b.material;
            if (!b.instance.empty()) sb.label += "\nInstance `" + b.instance + "` of " + oc->qualifiedName;
            else sb.label += "\nComponent " + qn;
            if (!b.features.empty()) {
                sb.label += "\nmade by feature";
                for (auto& f : b.features) sb.label += " `" + f + "`";
            }
            if (layer && !layer->doc.empty()) sb.label += "\n" + layer->doc;
            sb.colour = QColor(QString::fromStdString(b.colour));
            sb.construction = b.construction || b.reference;   // drawn ghosted
            sb.kind = b.construction ? "construction" : "material";
            if (b.labels)
                for (auto& ls : b.labels->labels) sb.faceLabels.push_back(geom::labelSetText(ls));
            sb.mesh = std::move(b.mesh);
            scene.bodies.push_back(std::move(sb));
        }
        bodiesScope.reset();
        solver::profile::Scope anchorsScope(solver::profile::SceneAnchorsAndSketches);
        addLevel(cs, "", scene, problems);
    } catch (const Rejection& r) {
        problems.push_back(r.problem);
    }
    return scene;
}

} // namespace rc::app
