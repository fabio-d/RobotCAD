#include "app/Scene.h"
#include "render/Blueprints.h"
#include "solver/Profile.h"

#include <optional>

#include "eval/Anchors.h"
#include "eval/Loops.h"

#include <functional>
#include "geom/Build.h"
#include <cstdlib>
#include <cstdio>
#include <algorithm>
#include <mutex>

namespace rc::app {

namespace {

QVector3D toQ(const Eigen::Vector3d& v) { return QVector3D(float(v.x()), float(v.y()), float(v.z())); }

// [UI-M3] Sketch curves and anchors of one level of the instance tree, in that level's own frame (placed
// in the root's frame by placeLevel). Ids carry the instance path ("instance:base/anchor:rim_frame") so the
// outline can show and hide them at any depth.
struct LocalCurve {
    SceneCurve curve;                      // points filled when placed
    std::vector<Eigen::Vector3d> points;   // in the level's frame
};
struct LocalAnchor {
    SceneAnchor anchor;
    Eigen::Vector3d origin, x, y, z;
};
struct LevelData {
    std::string path;
    std::vector<LocalCurve> curves;
    std::vector<LocalAnchor> anchors;
    std::vector<Problem> problems;         // the root level's only
};

LevelData evalLevel(eval::ComponentSystem& cs, const std::string& path) {
    LevelData out;
    out.path = path;
    const Component& comp = cs.component();
    const std::string pre = path.empty() ? "" : "instance:" + path + "/";
    const std::string where = path.empty() ? "" : " in instance `" + path + "` (" + comp.qualifiedName + ")";
    eval::AnchorEvaluator& ae = cs.anchors();
    auto geometry = cs.sketchGeometry();
    for (auto& s : comp.sketches) {
        if (!geometry.count(s.name)) continue;
        eval::Placement plane;
        try {
            plane = ae.sketchPlane(s.name);
        } catch (const Rejection& r) {
            if (path.empty()) out.problems.push_back(r.problem);
            continue;
        }
        for (auto& g : geometry[s.name]) {
            const SketchEntity* e = s.entity(g.name);
            LocalCurve lc;
            SceneCurve& c = lc.curve;
            c.id = pre + "entity:" + s.name + "." + g.name;
            c.label = std::string("Sketch entity `") + s.name + "." + g.name + "` (" + entityKindName(g.kind) + ")" + where;
            if (e && !e->doc.empty()) c.label += "\n" + e->doc;
            c.construction = g.construction;
            std::vector<std::pair<double, double>> pts;
            if (g.kind == EntityKind::Point) {
                double d = 0.6;
                pts = {{g.v[0] - d, g.v[1]}, {g.v[0] + d, g.v[1]}, {g.v[0], g.v[1]}, {g.v[0], g.v[1] - d}, {g.v[0], g.v[1] + d}};
            } else pts = eval::samplePolyline(g, 64);
            for (auto [u, v] : pts) lc.points.push_back(plane.toWorld(u, v));
            out.curves.push_back(std::move(lc));
        }
    }
    LocalAnchor origin;
    origin.anchor.id = pre + "anchor:origin";
    origin.anchor.label = "Anchor `origin` (frame): the frame of " + comp.qualifiedName + where;
    origin.anchor.type = "frame";
    origin.origin = Eigen::Vector3d::Zero();
    origin.x = Eigen::Vector3d::UnitX();
    origin.y = Eigen::Vector3d::UnitY();
    origin.z = Eigen::Vector3d::UnitZ();
    out.anchors.push_back(origin);
    for (auto& a : comp.anchors) {
        if (a.type == "faces" || a.type == "edges") continue;   // query anchors: found on built geometry
        if (!eval::requiresHolds(a.requires_, comp, cs.params())) continue;
        try {
            auto p = ae.anchor(a.name);
            LocalAnchor la;
            SceneAnchor& sa = la.anchor;
            sa.id = pre + "anchor:" + a.name;
            std::string exposed;
            for (auto& e : comp.exposures)
                if (e.kind == "anchor" && e.member == a.name) exposed += (exposed.empty() ? ", exposed as `" : "`, `") + e.as;
            if (!exposed.empty()) exposed += "`";
            sa.label = "Anchor `" + a.name + "` (" + a.type + ")" + where + exposed + "\n" + a.doc + "\ndefinition: " + a.definition;
            sa.type = a.type == "surface" ? "axis" : a.type;
            la.origin = p.origin;
            la.x = p.x;
            la.y = p.y;
            la.z = p.z;
            out.anchors.push_back(la);
        } catch (const Rejection& r) {
            if (path.empty()) out.problems.push_back(r.problem);
        }
    }
    return out;
}

void placeLevel(const LevelData& d, const Eigen::Matrix3d& R, const Eigen::Vector3d& t, Scene& scene,
                std::vector<Problem>& problems) {
    auto world = [&](const Eigen::Vector3d& p) { return toQ(R * p + t); };
    auto dir = [&](const Eigen::Vector3d& v) { return toQ(R * v); };
    for (auto& lc : d.curves) {
        SceneCurve c = lc.curve;
        c.points.reserve(lc.points.size());
        for (auto& p : lc.points) c.points.push_back(world(p));
        scene.curves.push_back(std::move(c));
    }
    for (auto& la : d.anchors) {
        SceneAnchor a = la.anchor;
        a.origin = world(la.origin);
        a.x = dir(la.x);
        a.y = dir(la.y);
        a.z = dir(la.z);
        scene.anchors.push_back(std::move(a));
    }
    for (auto& p : d.problems) problems.push_back(p);
}

// Every level of the tree, parents before children (the order the view lists them in).
void forEachLevel(eval::ComponentSystem& cs, const std::string& path,
                  const std::function<void(eval::ComponentSystem&, const std::string&)>& f) {
    f(cs, path);
    for (auto& name : cs.childNames())
        if (auto* child = cs.child(name)) forEachLevel(*child, path.empty() ? name : path + "/" + name, f);
}

// What a level's own-frame anchors and sketches can depend on that a pose changes: the placement, joint and
// auxiliary unknowns of its subtree (dimensions and sketch geometry are held while posing [MOT-5]). Equal
// values: the level's local data is the same as at home.
std::vector<double> levelMotionState(const eval::ComponentSystem& root, const eval::ComponentSystem& level) {
    std::vector<double> out;
    const std::string dot = level.prefix();   // "" for the root, "stack/cyl." below it
    const std::string slash = dot.empty() ? "" : dot.substr(0, dot.size() - 1) + "/";
    for (auto& u : root.system().unknowns) {
        if (u.role == solver::UnknownRole::Dimension || u.role == solver::UnknownRole::Geometry) continue;
        if (!dot.empty() && u.path.rfind(dot, 0) != 0 && u.path.rfind(slash, 0) != 0) continue;
        out.push_back(u.value);
    }
    return out;
}

} // namespace

namespace {
// [UI-M3] The view of a revision's Component at home, for moving to poses (a few, for several tabs): the
// build and its frames, the solution, each level's anchors and sketches in its own frame, and one system to
// move (taken by one scene job at a time; another job builds its own).
struct HomeScene {
    std::weak_ptr<const Project> revision;
    std::string component;
    geom::BuildResult built;
    geom::HomeFrames frames;
    std::vector<double> values;                       // the solution at home
    std::map<std::string, LevelData> levels;          // by instance path
    std::map<std::string, std::vector<double>> levelState;
    mutable std::mutex spareMutex;
    mutable std::unique_ptr<eval::ComponentSystem> spare;
};
std::mutex& homeMutex() {
    static std::mutex m;
    return m;
}
std::vector<std::shared_ptr<const HomeScene>>& homeScenes() {
    static std::vector<std::shared_ptr<const HomeScene>> v;
    return v;
}
std::shared_ptr<const HomeScene> findHome(const Project& project, const std::string& qn) {
    std::lock_guard<std::mutex> lock(homeMutex());
    auto& v = homeScenes();
    std::erase_if(v, [](auto& h) { return h->revision.expired(); });
    for (auto& h : v)
        if (h->component == qn && h->revision.lock().get() == &project) return h;
    return nullptr;
}
// `cs` is at home (solved) and `built` its build; the system is kept to be moved by later poses.
std::shared_ptr<const HomeScene> keepHome(const std::shared_ptr<const Project>& revision, const std::string& qn,
                                          const geom::BuildResult& built, std::unique_ptr<eval::ComponentSystem> cs,
                                          std::map<std::string, LevelData>* evaluated = nullptr) {
    auto h = std::make_shared<HomeScene>();
    h->revision = revision;
    h->component = qn;
    h->built = built;
    h->frames = geom::homeFrames(built, *cs);
    h->values = cs->system().values();
    forEachLevel(*cs, "", [&](eval::ComponentSystem& level, const std::string& path) {
        auto it = evaluated ? evaluated->find(path) : decltype(evaluated->end()){};
        h->levels.emplace(path, evaluated && it != evaluated->end() ? std::move(it->second) : evalLevel(level, path));
        h->levelState.emplace(path, levelMotionState(*cs, level));
    });
    h->spare = std::move(cs);
    std::lock_guard<std::mutex> lock(homeMutex());
    auto& v = homeScenes();
    if (v.size() >= 4) v.erase(v.begin());
    v.push_back(h);
    return h;
}
bool sceneRebuilds() {
    static const bool on = [] {
        const char* e = std::getenv("ROBOTCAD_MOTION_REBUILD");
        return e && *e && *e != '0';
    }();
    return on;
}
bool hasError(const std::vector<Problem>& ps) {
    return std::any_of(ps.begin(), ps.end(), [](const Problem& p) { return p.severity == Severity::Error; });
}
} // namespace

Scene buildScene(const Project& project, const std::string& qn, std::vector<Problem>& problems,
                 const std::map<std::string, double>* pose, const std::vector<double>* start,
                 std::vector<double>* solved, const std::shared_ptr<const Project>& revision, bool quick) {
    Scene scene;
    const Component* comp = project.component(qn);
    if (!comp) return scene;
    try {
        const bool posed = pose && !pose->empty();
        const bool keep = revision && revision.get() == &project && !sceneRebuilds();
        std::shared_ptr<const HomeScene> home = keep && posed ? findHome(project, qn) : nullptr;
        if (keep && posed && !home) {
            // The view at home, kept for this revision: the next poses only move it.
            auto hcs = std::make_unique<eval::ComponentSystem>(project, *comp, project.resolvedFor(qn));
            if (hcs->solve().converged) {
                auto hb = geom::build(project, *hcs);
                if (!hasError(hb.problems)) home = keepHome(revision, qn, hb, std::move(hcs));
                // a failing build is shown as it is, at the pose
            }
        }
        // The system to move: the kept one when it is free, else a new one.
        std::unique_ptr<eval::ComponentSystem> csp;
        if (home) {
            std::lock_guard<std::mutex> lock(home->spareMutex);
            csp = std::move(home->spare);
        }
        const bool reused = csp != nullptr;
        if (!csp) csp = std::make_unique<eval::ComponentSystem>(project, *comp, project.resolvedFor(qn));
        struct GiveBack {   // the kept system goes back for the next pose, also after an exception
            std::shared_ptr<const HomeScene> home;
            std::unique_ptr<eval::ComponentSystem>* cs;
            ~GiveBack() {
                if (!home || !*cs) return;
                std::lock_guard<std::mutex> lock(home->spareMutex);
                if (!home->spare) home->spare = std::move(*cs);
            }
        } giveBack{home, &csp};
        eval::ComponentSystem& cs = *csp;
        if (posed) {
            // [UI-M2] The user's pose: placements follow the joints from home, or from `start`.
            solver::SolveResult r;
            if (start && start->size() == cs.system().unknowns.size()) {
                cs.system().setValues(*start);
                r.converged = true;
            } else if (home && home->values.size() == cs.system().unknowns.size()) {
                cs.system().setValues(home->values);   // home, solved once for this revision
                r.converged = true;
            } else {
                r = cs.solve();
            }
            // A kept system still has the pins of its last pose: they start where the joints are now.
            if (reused)
                for (auto& [k, v] : cs.jointValues()) cs.setJointValue(k, v);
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
        // [PERF-11] At a pose: the home bodies and meshes moved, when nothing but placements changed.
        std::optional<geom::BuildResult> moved;
        if (home) moved = geom::movedToPose(home->built, home->frames, cs, {.meshes = true, .quickRoutes = quick});
        if (moved) {
            solver::profile::add(solver::profile::MotionSamplesMoved);
            if (geom::buildVerifyMode() && !quick) {
                const std::string diff = geom::compareMovedBuild(*moved, geom::build(project, cs, {.tessellate = false}));
                if (!diff.empty()) {
                    std::fprintf(stderr, "view: moved build differs from the rebuild at the pose: %s\n", diff.c_str());
                    std::abort();
                }
            }
        }
        auto built = moved ? std::move(*moved) : geom::build(project, cs);
        // At home and nothing kept yet: this one is kept (the system was not moved, so it is home); its
        // build is copied before the meshes move into the scene.
        const bool keepNow = keep && !posed && !home && !findHome(project, qn) && !hasError(built.problems);
        std::optional<geom::BuildResult> keptBuild;
        if (keepNow) keptBuild = built;
        std::optional<solver::profile::Scope> bodiesScope(std::in_place, solver::profile::SceneBodies);
        for (auto& p : built.problems) problems.push_back(p);
        for (auto& b : built.bodies) {
            SceneBody sb;
            const eval::ComponentSystem* owner = b.instance.empty() ? &cs : cs.systemAt(b.instance);
            const Component* oc = owner ? &owner->component() : comp;
            sb.id = b.instance.empty() ? "layer:" + b.layer : "instance:" + b.instance + "/" + b.name;
            const Layer* layer = oc->layer(b.layer);
            std::string what = b.construction ? "Construction body" : b.reference ? "Reference body" : "Part";
            if (!b.route.empty()) what = "Cable wire";   // [CAB-2]
            sb.label = what + " `" + b.name + "`" + (b.route.empty() ? " in layer `" + b.layer + "`" : " of route `" + b.route + "`");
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
            sb.kind = !b.route.empty() ? "route" : b.construction ? "construction" : "material";
            if (b.labels)
                for (auto& ls : b.labels->labels) sb.faceLabels.push_back(geom::labelSetText(ls));
            sb.mesh = std::move(b.mesh);
            sb.owner = oc->qualifiedName;
            sb.layer = b.layer;
            sb.name = b.name;
            sb.instance = b.instance;
            if (owner) {   // [PLAN-12] the frame its toolpaths are laid in
                Eigen::Matrix3d R;
                Eigen::Vector3d t;
                owner->worldTransform(R, t);
                sb.frame = QMatrix4x4(float(R(0, 0)), float(R(0, 1)), float(R(0, 2)), float(t[0]), float(R(1, 0)), float(R(1, 1)),
                                      float(R(1, 2)), float(t[1]), float(R(2, 0)), float(R(2, 1)), float(R(2, 2)), float(t[2]), 0, 0, 0, 1);
            }
            scene.bodies.push_back(std::move(sb));
        }
        bodiesScope.reset();
        solver::profile::Scope anchorsScope(solver::profile::SceneAnchorsAndSketches);
        // [UI-M3] Anchors and sketches: a level with nothing moving inside it is as at home, only placed
        // where it is now; the others are evaluated at the pose.
        std::map<std::string, LevelData> evaluated;   // for keepHome
        forEachLevel(cs, "", [&](eval::ComponentSystem& level, const std::string& path) {
            Eigen::Matrix3d R;
            Eigen::Vector3d t;
            level.worldTransform(R, t);
            if (moved) {
                auto ld = home->levels.find(path);
                auto st = home->levelState.find(path);
                if (ld != home->levels.end() && st != home->levelState.end() && st->second == levelMotionState(cs, level)) {
                    solver::profile::add(solver::profile::SceneLevelsMoved);
                    if (geom::buildVerifyMode()) {   // the same as evaluating it at the pose
                        Scene a, b;
                        std::vector<Problem> pa, pb;
                        placeLevel(ld->second, R, t, a, pa);
                        placeLevel(evalLevel(level, path), R, t, b, pb);
                        bool same = a.curves.size() == b.curves.size() && a.anchors.size() == b.anchors.size();
                        for (size_t i = 0; same && i < a.curves.size(); ++i) {
                            same = a.curves[i].id == b.curves[i].id && a.curves[i].points.size() == b.curves[i].points.size();
                            for (size_t k = 0; same && k < a.curves[i].points.size(); ++k)
                                same = (a.curves[i].points[k] - b.curves[i].points[k]).length() < 1e-3f;
                        }
                        for (size_t i = 0; same && i < a.anchors.size(); ++i)
                            same = a.anchors[i].id == b.anchors[i].id && (a.anchors[i].origin - b.anchors[i].origin).length() < 1e-3f &&
                                   (a.anchors[i].z - b.anchors[i].z).length() < 1e-5f && (a.anchors[i].x - b.anchors[i].x).length() < 1e-5f;
                        if (!same) {
                            std::fprintf(stderr, "view: level `%s` placed from home differs from its evaluation at the pose\n", path.c_str());
                            std::abort();
                        }
                    }
                    placeLevel(ld->second, R, t, scene, problems);
                    return;
                }
            }
            LevelData d = evalLevel(level, path);
            placeLevel(d, R, t, scene, problems);
            if (keepNow) evaluated.emplace(path, std::move(d));
        });
        if (keepNow) {
            giveBack.home.reset();
            keepHome(revision, qn, *keptBuild, std::move(csp), &evaluated);
        }
    } catch (const Rejection& r) {
        problems.push_back(r.problem);
    }
    return scene;
}

} // namespace rc::app
