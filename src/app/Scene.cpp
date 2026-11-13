#include "app/Scene.h"

#include "eval/Anchors.h"
#include "eval/Loops.h"

namespace rc::app {

Scene buildScene(const Project& project, const std::string& qn, std::vector<Problem>& problems) {
    Scene scene;
    const Component* comp = project.component(qn);
    if (!comp) return scene;
    try {
        eval::ComponentSystem cs(project, *comp, project.resolvedFor(qn));
        auto built = geom::build(project, cs);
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
            if (b.labels)
                for (auto& ls : b.labels->labels) sb.faceLabels.push_back(geom::labelSetText(ls));
            sb.mesh = std::move(b.mesh);
            scene.bodies.push_back(std::move(sb));
        }
        eval::AnchorEvaluator ae(cs);
        auto geometry = cs.sketchGeometry();
        for (auto& s : comp->sketches) {
            if (!geometry.count(s.name)) continue;
            eval::Placement plane;
            try { plane = ae.sketchPlane(s.name); } catch (const Rejection& r) { problems.push_back(r.problem); continue; }
            for (auto& g : geometry[s.name]) {
                const SketchEntity* e = s.entity(g.name);
                SceneCurve c;
                c.id = "entity:" + s.name + "." + g.name;
                c.label = std::string("Sketch entity `") + s.name + "." + g.name + "` (" + entityKindName(g.kind) + ")";
                if (e && !e->doc.empty()) c.label += "\n" + e->doc;
                c.construction = g.construction;
                std::vector<std::pair<double, double>> pts;
                if (g.kind == EntityKind::Point) {
                    double d = 0.6;
                    pts = {{g.v[0] - d, g.v[1]}, {g.v[0] + d, g.v[1]}, {g.v[0], g.v[1]}, {g.v[0], g.v[1] - d}, {g.v[0], g.v[1] + d}};
                } else pts = eval::samplePolyline(g, 64);
                for (auto [u, v] : pts) {
                    auto w = plane.toWorld(u, v);
                    c.points.push_back(QVector3D(float(w.x()), float(w.y()), float(w.z())));
                }
                scene.curves.push_back(std::move(c));
            }
        }
        auto toQ = [](const Eigen::Vector3d& v) { return QVector3D(float(v.x()), float(v.y()), float(v.z())); };
        SceneAnchor origin;
        origin.id = "anchor:origin";
        origin.label = "Anchor `origin` (frame): the Component's own frame";
        origin.type = "frame";
        origin.x = {1, 0, 0};
        origin.y = {0, 1, 0};
        origin.z = {0, 0, 1};
        scene.anchors.push_back(origin);
        for (auto& a : comp->anchors) {
            if (a.type == "faces" || a.type == "edges") continue;   // query anchors: found on built geometry
            try {
                auto p = ae.anchor(a.name);
                SceneAnchor sa;
                sa.id = "anchor:" + a.name;
                sa.label = "Anchor `" + a.name + "` (" + a.type + ")\n" + a.doc + "\ndefinition: " + a.definition;
                sa.type = a.type;
                sa.origin = toQ(p.origin);
                sa.x = toQ(p.x);
                sa.y = toQ(p.y);
                sa.z = toQ(p.z);
                scene.anchors.push_back(sa);
            } catch (const Rejection& r) {
                problems.push_back(r.problem);
            }
        }
        // Exposed anchors of direct instances, where the parent sees them (for checking mates).
        for (auto& name : cs.childNames()) {
            const eval::ComponentSystem* child = cs.child(name);
            for (auto& e : child->component().exposures) {
                if (e.kind != "anchor") continue;
                try {
                    auto p = ae.evaluate(name + "." + e.as, "anchor");
                    SceneAnchor sa;
                    sa.id = "instance:" + name + "/anchor:" + e.as;
                    sa.label = "Anchor `" + name + "." + e.as + "` (" + p.type + "), exposed by instance `" + name +
                               "` of " + child->component().qualifiedName;
                    sa.type = p.type == "surface" ? "axis" : p.type;
                    sa.origin = toQ(p.origin);
                    sa.x = toQ(p.x);
                    sa.y = toQ(p.y);
                    sa.z = toQ(p.z);
                    scene.anchors.push_back(sa);
                } catch (const Rejection&) {
                }
            }
        }
    } catch (const Rejection& r) {
        problems.push_back(r.problem);
    }
    return scene;
}

} // namespace rc::app
