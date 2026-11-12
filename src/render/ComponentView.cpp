#include "render/ComponentView.h"

#include "eval/Anchors.h"
#include "geom/Build.h"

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
    std::vector<ViewBody> bodies;
    for (auto& b : built.bodies) {
        ViewBody vb;
        vb.key = bodyKey(b);
        vb.mesh = &b.mesh;
        vb.colour = QColor(QString::fromStdString(b.colour));
        if (b.reference || b.construction) vb.style.transparency = 0.6;   // ghosted [INS-4]
        // Later (more specific) items win: apply in order of key length.
        std::vector<std::pair<std::string, const ItemStyle*>> hits;
        for (auto& [item, style] : req.items)
            if (matches(b, item)) hits.push_back({item, &style});
        std::sort(hits.begin(), hits.end(), [](auto& a, auto& c) { return a.first.size() < c.first.size(); });
        for (auto& h : hits) vb.style = *h.second;
        bodies.push_back(vb);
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
    vo.width = req.width;
    vo.height = req.height;
    vo.title = req.title;
    if (!req.section.empty()) {
        auto pl = ae.evaluate(req.section, "section plane " + q(req.section));
        if (pl.type != "plane" && pl.type != "frame")
            throw reject("invalid_view", "render_view: the section " + q(req.section) + " must be a plane", {}, "views");
        vo.section = SectionPlane{pl.origin, pl.z};
    }
    std::vector<QImage> images;
    auto cams = req.cameras;
    if (cams.empty()) cams.push_back(CameraSpec{"iso"});
    for (auto& spec : cams) {
        Camera cam;
        if (!spec.anchor.empty()) {
            auto pl = ae.evaluate(spec.anchor, "camera anchor " + q(spec.anchor));
            if (pl.type != "frame")
                throw reject("invalid_view", "render_view: a camera anchor must be a frame; " + q(spec.anchor) + " is a " + pl.type,
                             {}, "views");
            cam.perspective = true;
            cam.eye = pl.origin + pl.x * spec.offset.x() + pl.y * spec.offset.y() + pl.z * spec.offset.z();
            cam.forward = pl.z;
            cam.up = pl.y;
            cam.fovDeg = spec.fovDeg;
            cam.name = "camera at " + spec.anchor;
        } else {
            auto c = standardCamera(spec.view);
            if (!c) {
                std::string list;
                for (auto& n : standardViewNames()) list += (list.empty() ? "" : ", ") + n;
                throw reject("invalid_view", "render_view: unknown view " + q(spec.view) + "; the views are " + list, {}, "views");
            }
            cam = *c;
        }
        auto rs = rulers;
        images.push_back(renderView(bodies, anchors, rs, cam, vo));
        res.rulers.push_back(rs);
    }
    res.image = tile(images);
    return res;
}

} // namespace rc::render
