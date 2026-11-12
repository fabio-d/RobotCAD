#include "eval/Anchors.h"

#include "expr/Ast.h"

#include <Eigen/Geometry>

namespace rc::eval {

namespace {
std::string q(const std::string& s) { return "`" + s + "`"; }
} // namespace

AnchorEvaluator::AnchorEvaluator(ComponentSystem& cs) : cs_(cs) {}

double AnchorEvaluator::scalar(const expr::NodePtr& n, expr::Dim dim, const std::string& what) {
    return cs_.evaluateScalar(expr::toText(n), dim, what);
}

Placement AnchorEvaluator::anchor(const std::string& name) {
    if (auto it = cache_.find(name); it != cache_.end()) return it->second;
    const Anchor* a = cs_.component().anchor(name);
    if (!a) throw reject("unknown_anchor", "there is no anchor " + q(name), {}, "anchors", {name});
    if (inProgress_.count(name))
        throw reject("cycle", "anchor " + q(name) + " is defined in terms of itself", {}, "anchors", {name});
    inProgress_.insert(name);
    Placement p = evaluate(a->definition, "anchor " + q(name));
    inProgress_.erase(name);
    // The declared type decides what the anchor is; a frame can serve as any of them.
    if (a->type != p.type && p.type != "frame" && !(p.type == "plane" && a->type == "plane"))
        throw reject("anchor_type",
                     "anchor " + q(name) + " is declared as a " + a->type + " but its definition gives a " + p.type,
                     "change the declared type or the definition", "anchors", {name});
    p.type = a->type;
    cache_[name] = p;
    return p;
}

Placement AnchorEvaluator::evaluate(const std::string& definition, const std::string& what) {
    auto st = parseOrReject(definition, what);
    if (st.kind != expr::Statement::Kind::Expression)
        throw reject("invalid_anchor", what + ": the definition must be an anchor expression", {}, "anchors");
    return eval(st.lhs, what);
}

Placement AnchorEvaluator::eval(const expr::NodePtr& n, const std::string& what) {
    using expr::NodeKind;
    if (n->kind == NodeKind::Name) {
        const std::string& path = n->name;
        if (path == "origin") return Placement{};
        // Members of a frame-like anchor: F.xy, F.x, F.origin
        auto dot = path.rfind('.');
        if (dot != std::string::npos) {
            std::string head = path.substr(0, dot), tail = path.substr(dot + 1);
            bool frameHead = head == "origin" || (cs_.component().anchor(head) != nullptr);
            if (frameHead) {
                Placement f = head == "origin" ? Placement{} : anchor(head);
                Placement r = f;
                if (tail == "xy") { r.type = "plane"; return r; }
                if (tail == "xz") { r.type = "plane"; r.x = f.x; r.y = f.z; r.z = -f.y; return r; }
                if (tail == "yz") { r.type = "plane"; r.x = f.y; r.y = f.z; r.z = f.x; return r; }
                if (tail == "x" || tail == "y" || tail == "z") {
                    r.type = "axis";
                    Eigen::Vector3d d = tail == "x" ? f.x : tail == "y" ? f.y : f.z;
                    // keep a right-handed basis with z along the axis
                    Eigen::Vector3d ref = std::abs(d.dot(f.z)) < 0.9 ? f.z : f.x;
                    r.z = d;
                    r.x = ref.cross(d).normalized();
                    r.y = d.cross(r.x);
                    return r;
                }
                if (tail == "origin") { r.type = "point"; return r; }
            }
        }
        if (cs_.component().anchor(path)) return anchor(path);
        // A sketch point.
        auto sdot = path.find('.');
        if (sdot != std::string::npos && cs_.component().sketch(path.substr(0, sdot))) {
            std::string sketch = path.substr(0, sdot);
            auto v = cs_.evaluateCheck(path);
            if (v.kind != expr::ValueKind::Point)
                throw reject("invalid_anchor", what + ": " + q(path) + " is not a sketch point", {}, "anchors");
            Placement plane = sketchPlane(sketch);
            Placement r = plane;
            r.type = "point";
            r.origin = plane.toWorld(v.v[0], v.v[1]);
            return r;
        }
        std::vector<std::string> names = {"origin", "origin.xy", "origin.xz", "origin.yz", "origin.x", "origin.y", "origin.z"};
        for (auto& a : cs_.component().anchors) names.push_back(a.name);
        std::string m = what + ": unknown anchor " + q(path);
        auto sug = expr::suggestNames(path, names);
        if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
        throw reject("unknown_anchor", m, {}, "anchors");
    }
    if (n->kind == NodeKind::Call) {
        const std::string& f = n->name;
        auto arity = [&](size_t k) {
            if (n->args.size() != k)
                throw reject("invalid_anchor", what + ": `" + f + "` takes " + std::to_string(k) + " arguments", {},
                             "anchors");
        };
        auto axisLetter = [&](const expr::NodePtr& a) {
            if (a->kind != NodeKind::Name || (a->name != "x" && a->name != "y" && a->name != "z"))
                throw reject("invalid_anchor", what + ": expected x, y or z", {}, "anchors");
            return a->name[0];
        };
        if (f == "offset") {
            arity(2);
            Placement p = eval(n->args[0], what);
            if (p.type != "plane") throw reject("invalid_anchor", what + ": offset() needs a plane", {}, "anchors");
            p.origin += p.z * scalar(n->args[1], expr::kLength, what);
            return p;
        }
        if (f == "translate") {
            arity(4);
            Placement p = eval(n->args[0], what);
            p.origin += p.x * scalar(n->args[1], expr::kLength, what) + p.y * scalar(n->args[2], expr::kLength, what) +
                        p.z * scalar(n->args[3], expr::kLength, what);
            return p;
        }
        if (f == "rotate") {
            arity(3);
            Placement p = eval(n->args[0], what);
            char a = axisLetter(n->args[1]);
            double ang = scalar(n->args[2], expr::kAngle, what);
            Eigen::Vector3d ax = a == 'x' ? p.x : a == 'y' ? p.y : p.z;
            Eigen::AngleAxisd R(ang, ax);
            p.x = R * p.x;
            p.y = R * p.y;
            p.z = R * p.z;
            return p;
        }
        if (f == "frame_at") {
            arity(2);
            Placement pt = eval(n->args[0], what);
            Placement fr = eval(n->args[1], what);
            fr.origin = pt.origin;
            fr.type = "frame";
            return fr;
        }
        if (f == "axis_through") {
            arity(2);
            Placement pt = eval(n->args[0], what);
            Placement ax = eval(n->args[1], what);
            ax.origin = pt.origin;
            ax.type = "axis";
            return ax;
        }
        if (f == "midpoint") {
            arity(2);
            Placement a = eval(n->args[0], what), b = eval(n->args[1], what);
            a.origin = (a.origin + b.origin) / 2;
            a.type = "point";
            return a;
        }
        throw reject("invalid_anchor",
                     what + ": unknown anchor function `" + f +
                         "`; available: offset, translate, rotate, frame_at, axis_through, midpoint",
                     {}, "anchors");
    }
    throw reject("invalid_anchor", what + ": `" + expr::toText(n) + "` is not an anchor expression", {}, "anchors");
}

Placement AnchorEvaluator::sketchPlane(const std::string& sketch) {
    const Sketch* s = cs_.component().sketch(sketch);
    if (!s) throw reject("unknown_sketch", "there is no sketch " + q(sketch), {}, "sketches");
    Placement p = evaluate(s->plane, "the plane of sketch " + q(sketch));
    if (p.type != "plane" && p.type != "frame")
        throw reject("invalid_sketch_plane",
                     "sketch " + q(sketch) + " must lie on a plane, but " + q(s->plane) + " is a " + p.type,
                     "use e.g. origin.xy or a plane anchor", "sketches");
    return p;
}

std::map<std::string, Placement> AnchorEvaluator::all() {
    std::map<std::string, Placement> out;
    for (auto& a : cs_.component().anchors) {
        if (!requiresHolds(a.requires_, cs_.component(), cs_.params())) continue;
        out[a.name] = anchor(a.name);
    }
    return out;
}

} // namespace rc::eval
