#include "render/ComponentView.h"
#include "render/Blueprints.h"

#include <algorithm>

#include "eval/Anchors.h"
#include "geom/Build.h"

#include <BRepAdaptor_Curve.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <TopoDS.hxx>

#include <deque>
#include <functional>
#include <set>

namespace rc::render {

namespace {
std::string q(const std::string& s) { return "`" + s + "`"; }

std::string bodyKey(const geom::Body& b) { return b.instance.empty() ? b.name : b.instance + "/" + b.name; }

bool matches(const geom::Body& b, const std::string& item) {
    std::string key = bodyKey(b);
    if (key == item || key.rfind(item + "/", 0) == 0) return true;            // body, or an instance subtree
    if (b.instance.empty() && b.layer == item) return true;                   // own layer
    if (!b.instance.empty() && b.instance + "/" + b.layer == item) return true; // instance's layer
    return false;
}
} // namespace

ViewResult renderComponent(const Project& project, eval::ComponentSystem& cs, const ViewRequest& req) {
    ViewResult res;
    auto built = geom::build(project, cs);
    res.problems = built.problems;
    for (auto& [item, style] : req.items) {
        bool any = false;
        for (auto& b : built.bodies) any |= matches(b, item);
        if (!any) {
            std::string list;
            for (auto& b : built.bodies) list += (list.empty() ? "" : ", ") + q(bodyKey(b));
            throw reject("unknown_item", "render_view: no body matches the item " + q(item) + "; the bodies are " +
                                             (list.empty() ? std::string("none") : list),
                         "name an instance path (\"cyl\"), a layer (\"solid\"), or \"instance/layer\"", "views");
        }
    }
    // [QRY-6] Highlighted queries: matched faces are drawn as their own pieces of
    // mesh in the chosen colour (no z-fighting); matched edges as overlay lines.
    std::map<std::string, std::map<int, QColor>> faceColour;   // body key -> face index -> colour
    std::vector<Overlay> overlays;
    {
        auto qbodies = geom::queryBodies(built);
        char next = char('A' + req.rulers.size() % 26);
        for (auto& h : req.highlights) {
            HighlightInfo info;
            info.query = h.query;
            info.colour = h.colour;
            info.label = h.label.empty() ? std::string(1, next++) : h.label;
            geom::QueryDef d = geom::queryOf(cs.component(), h.query);
            info.kind = d.kind;
            info.expected = d.countText();
            std::vector<geom::QueryBody> stepBodies;
            auto found = geom::queryMatches(cs.component(), h.query, built, stepBodies, &info.atStep);
            Overlay ov;
            ov.label = info.label;
            ov.colour = h.colour;
            for (auto& m : found) {
                info.matches.push_back(m.label);
                // A letter on each match, or only on the first when there are many (the colour shows the rest).
                if (found.size() <= 4 || ov.marks.empty()) ov.marks.push_back(Eigen::Vector3d(m.centre[0], m.centre[1], m.centre[2]));
                if (m.face) {
                    if (info.atStep.empty()) faceColour[qbodies[m.body].key][m.face] = h.colour;
                } else {
                    try {
                        BRepAdaptor_Curve c(TopoDS::Edge(m.shape));
                        GCPnts_QuasiUniformDeflection pts(c, 0.05);
                        std::vector<Eigen::Vector3d> line;
                        if (pts.IsDone())
                            for (int k = 1; k <= pts.NbPoints(); ++k) {
                                gp_Pnt pt = pts.Value(k);
                                line.push_back(Eigen::Vector3d(pt.X(), pt.Y(), pt.Z()));
                            }
                        ov.lines.push_back(line);
                    } catch (...) {
                    }
                }
            }
            overlays.push_back(ov);
            res.highlights.push_back(info);
        }
    }
    std::deque<geom::Mesh> meshes;   // split meshes, alive while drawing
    std::vector<ViewBody> bodies;
    for (auto& b : built.bodies) {
        ViewBody vb;
        vb.key = bodyKey(b);
        vb.mesh = &b.mesh;
        std::vector<std::pair<QColor, const geom::Mesh*>> pieces;
        if (auto fc = faceColour.find(vb.key); fc != faceColour.end() && b.mesh.triangleFace.size() * 3 == b.mesh.indices.size()) {
            // The body without its highlighted faces, then one piece per colour.
            auto subset = [&](const std::function<bool(int)>& keep) {
                geom::Mesh m;
                m.positions = b.mesh.positions;
                m.normals = b.mesh.normals;
                for (size_t t = 0; t < b.mesh.triangleFace.size(); ++t)
                    if (keep(b.mesh.triangleFace[t])) {
                        m.indices.insert(m.indices.end(), b.mesh.indices.begin() + long(3 * t), b.mesh.indices.begin() + long(3 * t + 3));
                        m.triangleFace.push_back(b.mesh.triangleFace[t]);
                    }
                return m;
            };
            meshes.push_back(subset([&](int f) { return !fc->second.count(f); }));
            meshes.back().edges = b.mesh.edges;
            vb.mesh = &meshes.back();
            std::map<QRgb, std::set<int>> byColour;
            for (auto& [f, c] : fc->second) byColour[c.rgb()].insert(f);
            for (auto& [rgb, faces] : byColour) {
                meshes.push_back(subset([&](int f) { return faces.count(f) > 0; }));
                pieces.push_back({QColor::fromRgb(rgb), &meshes.back()});
            }
        }
        vb.colour = QColor(QString::fromStdString(b.colour));
        if (b.reference || b.construction) vb.style.transparency = 0.6;   // ghosted [INS-4]
        if (b.construction && !req.showConstruction) vb.style.hidden = true;   // unless named in items
        // Later (more specific) items win: apply in order of key length.
        std::vector<std::pair<std::string, const ItemStyle*>> hits;
        for (auto& [item, style] : req.items)
            if (matches(b, item)) hits.push_back({item, &style});
        std::sort(hits.begin(), hits.end(), [](auto& a, auto& c) { return a.first.size() < c.first.size(); });
        for (auto& h : hits) vb.style = *h.second;
        // [PLAN-12] Drawn as something else (as printed), placed with the body's instance.
        if (req.replace && !b.construction && !b.reference && !vb.style.hidden) {
            const eval::ComponentSystem* owner = b.instance.empty() ? &cs : cs.systemAt(b.instance);
            const ViewRequest::Replacement* rp = owner ? req.replace(owner->component().qualifiedName, b.layer, b.name, b.instance, b.mesh) : nullptr;
            if (rp) {
                Eigen::Matrix3d R;
                Eigen::Vector3d t;
                owner->worldTransform(R, t);
                for (size_t i = 0; i < rp->pieces.size(); ++i) {
                    geom::Mesh m = rp->pieces[i].second;
                    for (size_t k = 0; k + 2 < m.positions.size(); k += 3) {
                        const Eigen::Vector3d p = R * Eigen::Vector3d(m.positions[k], m.positions[k + 1], m.positions[k + 2]) + t;
                        const Eigen::Vector3d n = R * Eigen::Vector3d(m.normals[k], m.normals[k + 1], m.normals[k + 2]);
                        for (int j = 0; j < 3; ++j) m.positions[k + size_t(j)] = float(p[j]), m.normals[k + size_t(j)] = float(n[j]);
                    }
                    meshes.push_back(std::move(m));
                    ViewBody pb = vb;
                    pb.key = vb.key + "#printed" + std::to_string(i);
                    pb.mesh = &meshes.back();
                    pb.colour = rp->pieces[i].first;
                    pb.style.colour = rp->pieces[i].first;
                    bodies.push_back(pb);
                }
                if (!rp->outline.empty()) {
                    Overlay ov;
                    ov.colour = rp->outlineColour;
                    for (auto& line : rp->outline) {
                        std::vector<Eigen::Vector3d> w;
                        for (auto& p : line) w.push_back(R * p + t);
                        ov.lines.push_back(w);
                    }
                    overlays.push_back(ov);
                }
                if (!rp->pieces.empty()) continue;   // the body itself is not drawn
            }
        }
        bodies.push_back(vb);
        for (auto& [colour, mesh] : pieces) {
            ViewBody hb = vb;
            hb.key = vb.key + "#highlight";
            hb.mesh = mesh;
            hb.colour = colour;
            hb.style.colour = colour;
            hb.style.transparency = 0;
            hb.style.hidden = false;
            bodies.push_back(hb);
        }
    }
    std::deque<geom::BuildResult> ghostBuilds;
    for (size_t g = 0; g < req.ghostPoses.size(); ++g) {
        ghostBuilds.push_back(geom::build(project, *req.ghostPoses[g]));
        for (auto& b : ghostBuilds.back().bodies) {
            if (b.construction || b.reference) continue;
            ViewBody vb;
            vb.key = bodyKey(b) + "@pose" + std::to_string(g + 2);
            vb.mesh = &b.mesh;
            vb.colour = QColor(QString::fromStdString(b.colour));
            vb.style.transparency = 0.7;
            bodies.push_back(vb);
        }
    }
    auto& ae = cs.anchors();
    std::vector<ViewAnchor> anchors;
    for (auto& name : req.anchors) {
        auto pl = ae.evaluate(name, "anchor " + q(name));
        anchors.push_back({name, pl.type, pl.origin, pl.x, pl.y, pl.z});
    }
    std::vector<Ruler> rulers;
    for (size_t i = 0; i < req.rulers.size(); ++i) {
        auto& rs = req.rulers[i];
        Ruler r;
        r.a = ae.evaluate(rs.from, "ruler from " + q(rs.from)).origin;
        r.b = ae.evaluate(rs.to, "ruler to " + q(rs.to)).origin;
        r.label = rs.label.empty() ? std::string(1, char('A' + i % 26)) : rs.label;
        if (rs.colour) r.colour = *rs.colour;
        rulers.push_back(r);
    }
    ViewOptions vo;
    vo.overlays = overlays;
    vo.width = req.width;
    vo.height = req.height;
    vo.title = req.title;
    if (!req.section.empty()) {
        auto pl = ae.evaluate(req.section, "section plane " + q(req.section));
        if (pl.type != "plane" && pl.type != "frame")
            throw reject("invalid_view", "render_view: the section " + q(req.section) + " must be a plane", {}, "views");
        vo.section = SectionPlane{pl.origin, pl.z};
    }
    std::vector<std::string> drawn;
    // [BP-4] The Component's blueprints, on their planes at this pose.
    std::vector<BlueprintDraw> allBlueprints = blueprintDraws(cs.component(), ae);
    if (req.blueprints)
        for (auto d : allBlueprints) {
            if (req.blueprintOpacity) d.opacity = *req.blueprintOpacity;
            vo.blueprints.push_back(d);
        }
    vo.sceneOpacity = req.sceneOpacity;
    vo.blueprintsOver = req.blueprintsOver;
    vo.blueprintsDrawn = &drawn;
    std::vector<QImage> images;
    auto cams = req.cameras;
    if (cams.empty()) cams.push_back(CameraSpec{"iso"});
    // [RV-10] A point of a camera: an anchor expression (its origin) or coordinates.
    auto point = [&](const std::string& expr, const std::optional<Eigen::Vector3d>& xyz, const std::string& what) {
        if (xyz) return *xyz;
        return ae.evaluate(expr, what + " " + q(expr)).origin;
    };
    for (auto& spec : cams) {
        Camera cam;
        const bool hasEye = !spec.eye.empty() || spec.eyeAt, hasTarget = !spec.lookAt.empty() || spec.lookAtPoint;
        if (!spec.anchor.empty() || hasEye) {
            Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
            cam.perspective = true;
            if (!spec.anchor.empty()) {
                auto pl = ae.evaluate(spec.anchor, "camera anchor " + q(spec.anchor));
                if (pl.type != "frame")
                    throw reject("invalid_view", "render_view: a camera anchor must be a frame; " + q(spec.anchor) + " is a " + pl.type,
                                 "or give the camera an eye point and look_at", "views");
                cam.eye = pl.origin + pl.x * spec.offset.x() + pl.y * spec.offset.y() + pl.z * spec.offset.z();
                cam.forward = pl.z;
                up = pl.y;
                cam.name = "camera at " + spec.anchor;
            } else {
                cam.eye = point(spec.eye, spec.eyeAt, "camera eye") + spec.offset;
                cam.name = "camera";
            }
            if (hasTarget) {
                const Eigen::Vector3d target = point(spec.lookAt, spec.lookAtPoint, "camera look_at");
                const Eigen::Vector3d d = target - cam.eye;
                if (d.norm() < 1e-6)
                    throw reject("invalid_view", "render_view: the camera's eye is at its look_at point", "move the eye away", "views");
                cam.forward = d.normalized();
                cam.name += " looking at " + (spec.lookAt.empty() ? std::string("a point") : spec.lookAt);
            }
            if (spec.up) up = *spec.up;
            // An up along the view: the next best (+Z, else +Y).
            if (up.norm() < 1e-9 || up.normalized().cross(cam.forward).norm() < 1e-3)
                up = std::abs(cam.forward.z()) < 0.999 ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitY();
            cam.up = up;
            cam.fovDeg = spec.fovDeg;
        } else if (spec.view.rfind("blueprint:", 0) == 0) {
            // [BP-4] Straight at a blueprint, orthographic: it shows the way it was drawn.
            const std::string name = spec.view.substr(10);
            auto it = std::find_if(allBlueprints.begin(), allBlueprints.end(), [&](auto& d) { return d.id == name; });
            if (it == allBlueprints.end()) {
                std::string list;
                for (auto& b : cs.component().blueprints) list += (list.empty() ? "" : ", ") + q(b.name);
                throw reject("invalid_view", "render_view: " + q(cs.component().qualifiedName) + " has no blueprint " +
                                                 q(name) + (list.empty() ? std::string("; it has none") : "; its blueprints are " + list),
                             {}, "views");
            }
            cam.perspective = false;
            cam.forward = -it->back;
            cam.up = it->up;
            cam.name = "blueprint " + name;
            if (req.region) {   // [BP-7] zoom on a region of the image (normalised coordinates of the whole file)
                const Blueprint* b = cs.component().blueprint(name);
                const BlueprintPlane pl = blueprintPlane(*b, ae);
                const auto& g = *req.region;
                const Eigen::Vector3d p0 = blueprintPoint(*b, pl, g[0], g[1]), p1 = blueprintPoint(*b, pl, g[2], g[3]);
                const double r0 = p0.dot(it->right), r1 = p1.dot(it->right), u0 = p0.dot(it->up), u1 = p1.dot(it->up);
                cam.window = std::array<double, 4>{std::min(r0, r1), std::max(r0, r1), std::min(u0, u1), std::max(u0, u1)};
                cam.name += " (region)";
            }
        } else {
            auto c = standardCamera(spec.view);
            if (!c) {
                std::string list;
                for (auto& n : standardViewNames()) list += (list.empty() ? "" : ", ") + n;
                throw reject("invalid_view", "render_view: unknown view " + q(spec.view) + "; the views are " + list, {}, "views");
            }
            cam = *c;
        }
        // [RV-11] Zoom on part of the view (a blueprint view's region is of its image, above).
        if (req.region && spec.view.rfind("blueprint:", 0) != 0) {
            cam.zoom = *req.region;
            cam.name += " (region)";
        }
        auto rs = rulers;
        images.push_back(renderView(bodies, anchors, rs, cam, vo));
        res.rulers.push_back(rs);
    }
    res.image = tile(images);
    for (auto& id : drawn)
        if (std::find(res.blueprintsDrawn.begin(), res.blueprintsDrawn.end(), id) == res.blueprintsDrawn.end())
            res.blueprintsDrawn.push_back(id);
    return res;
}

} // namespace rc::render
