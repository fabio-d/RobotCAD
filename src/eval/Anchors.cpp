#include "eval/Anchors.h"

#include "expr/Ast.h"

#include <Eigen/Geometry>

namespace rc::eval {

using ad::Var;

namespace {
std::string q(const std::string& s) { return "`" + s + "`"; }
} // namespace

V3 operator+(const V3& a, const V3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(const V3& a, const V3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(const V3& a, Var s) { return {a.x * s, a.y * s, a.z * s}; }
V3 operator*(const V3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
Var dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(const V3& a, const V3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Eigen::Matrix3d quaternionMatrix(double w, double x, double y, double z) {
    double n = w * w + x * x + y * y + z * z;
    if (n <= 0) return Eigen::Matrix3d::Identity();
    Eigen::Matrix3d R;
    R << w * w + x * x - y * y - z * z, 2 * (x * y - w * z), 2 * (x * z + w * y),
        2 * (x * y + w * z), w * w - x * x + y * y - z * z, 2 * (y * z - w * x),
        2 * (x * z - w * y), 2 * (y * z + w * x), w * w - x * x - y * y + z * z;
    return R / n;
}

SymPlacement transformed(const SymPlacement& p, const V3& t, const Var qv[4]) {
    // R(q) = M(q) / |q|^2: exactly a rotation for any q != 0, so the length of q
    // is fixed only by its unit-length row and never moves the geometry.
    Var w = qv[0], x = qv[1], y = qv[2], z = qv[3];
    Var n = w * w + x * x + y * y + z * z;
    Var r00 = (w * w + x * x - y * y - z * z) / n, r01 = (x * y - w * z) * 2.0 / n, r02 = (x * z + w * y) * 2.0 / n;
    Var r10 = (x * y + w * z) * 2.0 / n, r11 = (w * w - x * x + y * y - z * z) / n, r12 = (y * z - w * x) * 2.0 / n;
    Var r20 = (x * z - w * y) * 2.0 / n, r21 = (y * z + w * x) * 2.0 / n, r22 = (w * w - x * x - y * y + z * z) / n;
    auto rot = [&](const V3& v) {
        return V3{r00 * v.x + r01 * v.y + r02 * v.z, r10 * v.x + r11 * v.y + r12 * v.z, r20 * v.x + r21 * v.y + r22 * v.z};
    };
    SymPlacement r = p;
    r.o = rot(p.o) + t;
    r.x = rot(p.x);
    r.y = rot(p.y);
    r.z = rot(p.z);
    return r;
}

int mirrorAxis(const std::string& plane) {
    if (plane == "origin.yz") return 0;
    if (plane == "origin.xz") return 1;
    if (plane == "origin.xy") return 2;
    return -1;
}

SymPlacement reflectedLocal(const SymPlacement& p, int axis) {
    auto flip = [&](V3 v) {
        if (axis == 0) v.x = v.x * -1.0;
        else if (axis == 1) v.y = v.y * -1.0;
        else v.z = v.z * -1.0;
        return v;
    };
    SymPlacement r = p;
    r.o = flip(p.o);
    r.x = flip(p.x);
    r.y = flip(p.y);
    r.z = flip(p.z);
    if (p.type == "frame") r.mirrored = !p.mirrored;
    return r;
}

AnchorEvaluator::AnchorEvaluator(ComponentSystem& cs) : cs_(cs) {}

Var AnchorEvaluator::scalar(const expr::NodePtr& n, expr::Dim dim, const std::string& what) {
    return cs_.scalarVar(expr::toText(n), dim, what);
}

SymPlacement AnchorEvaluator::constantFrame() {
    auto& s = cs_.system();
    Var z0 = s.constant(0), one = s.constant(1);
    SymPlacement p;
    p.type = "frame";
    p.o = {z0, z0, z0};
    p.x = {one, z0, z0};
    p.y = {z0, one, z0};
    p.z = {z0, z0, one};
    return p;
}

Placement AnchorEvaluator::numeric(const SymPlacement& p) const {
    auto v = [&](const V3& a) { return Eigen::Vector3d(cs_.valueOf(a.x), cs_.valueOf(a.y), cs_.valueOf(a.z)); };
    Placement r;
    r.type = p.type;
    r.origin = v(p.o);
    r.x = v(p.x);
    r.y = v(p.y);
    r.z = v(p.z);
    r.surface = p.surface;
    r.mirrored = p.mirrored;
    if (p.radius.g) r.radius = cs_.valueOf(p.radius);
    return r;
}

SymPlacement AnchorEvaluator::symAnchor(const std::string& name) {
    if (auto it = cache_.find(name); it != cache_.end()) return it->second;
    const Anchor* a = cs_.component().anchor(name);
    if (!a) throw reject("unknown_anchor", "there is no anchor " + q(name), {}, "anchors", {name});
    if (a->type == "faces" || a->type == "edges")
        throw reject("query_anchor_here",
                     q(name) + " is a query anchor: it is found on built geometry, so it cannot be used in an anchor "
                               "expression, a sketch plane or a mate [ORD-3]",
                     "use it in measure, render_view highlight, fillet or chamfer; for placing things, use an analytic "
                     "anchor computed from the same dimensions",
                     "anchors", {name});
    if (!requiresHolds(a->requires_, cs_.component(), cs_.params()))
        throw reject("absent_member",
                     "anchor " + q(name) + " does not exist here because its `requires` condition `" + a->requires_ +
                         "` is false",
                     {}, "anchors", {name});
    if (inProgress_.count(name))
        throw reject("cycle", "anchor " + q(name) + " is defined in terms of itself", {}, "anchors", {name});
    inProgress_.insert(name);
    SymPlacement p;
    try {
        p = symEvaluate(a->definition, "anchor " + q(name));
    } catch (...) {
        inProgress_.erase(name);
        throw;
    }
    inProgress_.erase(name);
    // The declared type decides what the anchor is; a frame can serve as a point, axis or plane.
    if (a->type != p.type && p.type != "frame")
        throw reject("anchor_type",
                     "anchor " + q(name) + " is declared as a " + a->type + " but its definition gives a " + p.type,
                     "change the declared type or the definition", "anchors", {name});
    if (a->type == "surface" && p.type != "surface")
        throw reject("anchor_type", "anchor " + q(name) + " is a surface; define it with cylinder(...) or sphere(...)",
                     {}, "anchors", {name});
    p.type = a->type;
    cache_[name] = p;
    return p;
}

Placement AnchorEvaluator::anchor(const std::string& name) { return numeric(symAnchor(name)); }

Placement AnchorEvaluator::evaluate(const std::string& definition, const std::string& what) {
    return numeric(symEvaluate(definition, what));
}

SymPlacement AnchorEvaluator::symEvaluate(const std::string& definition, const std::string& what) {
    auto st = parseOrReject(definition, what);
    if (st.kind != expr::Statement::Kind::Expression)
        throw reject("invalid_anchor", what + ": the definition must be an anchor expression", {}, "anchors");
    return eval(st.lhs, what);
}

std::optional<SymPlacement> AnchorEvaluator::accessor(const SymPlacement& f, const std::string& tail) {
    SymPlacement r = f;
    r.surface.clear();
    if (f.type == "frame") {
        if (tail == "xy") { r.type = "plane"; return r; }
        if (tail == "xz") { r.type = "plane"; r.x = f.x; r.y = f.z; r.z = f.y * -1.0; return r; }
        if (tail == "yz") { r.type = "plane"; r.x = f.y; r.y = f.z; r.z = f.x; return r; }
        // An axis keeps a right-handed frame with z along the axis (cyclic order).
        if (tail == "x") { r.type = "axis"; r.x = f.y; r.y = f.z; r.z = f.x; return r; }
        if (tail == "y") { r.type = "axis"; r.x = f.z; r.y = f.x; r.z = f.y; return r; }
        if (tail == "z") { r.type = "axis"; return r; }
    }
    if (tail == "origin" && f.type != "point") { r.type = "point"; return r; }
    if (f.type == "surface" && tail == "axis" && f.surface == "cylinder") { r.type = "axis"; return r; }
    if (f.type == "surface" && tail == "centre" && f.surface == "sphere") { r.type = "point"; return r; }
    return std::nullopt;
}

SymPlacement AnchorEvaluator::nameRef(const std::string& path, const std::string& what) {
    if (path == "origin") return constantFrame();
    const Component& comp = cs_.component();
    if (comp.anchor(path)) return symAnchor(path);
    // Members of a frame-like anchor: F.xy, F.x, F.origin
    auto dot = path.rfind('.');
    if (dot != std::string::npos) {
        std::string head = path.substr(0, dot), tail = path.substr(dot + 1);
        bool known = head == "origin" || comp.anchor(head) != nullptr;
        // An instance's exposed anchor with an accessor: cyl.top_frame.xy
        auto idot = head.find('.');
        if (!known && idot != std::string::npos && comp.instance(head.substr(0, idot))) known = true;
        if (known) {
            SymPlacement f = nameRef(head, what);
            if (auto r = accessor(f, tail)) return *r;
            std::string offer = f.type == "frame"    ? "xy, xz, yz, x, y, z, origin"
                                : f.type == "surface" ? (f.surface == "cylinder" ? "axis" : "centre")
                                : f.type == "point"   ? "nothing (it is a point)"
                                                      : "origin";
            throw reject("invalid_anchor", what + ": " + q(head) + " is a " + f.type + " and has no " + q(tail) +
                                               "; it offers " + offer,
                         {}, "anchors");
        }
    }
    // An instance's exposed anchor: cyl.top_frame
    auto idot = path.find('.');
    if (idot != std::string::npos) {
        std::string inst = path.substr(0, idot), rest = path.substr(idot + 1);
        if (comp.instance(inst)) {
            ComponentSystem* child = cs_.child(inst);
            if (!child)
                throw reject("absent_member",
                             what + ": instance " + q(inst) + " does not exist here because its `requires` condition `" +
                                 comp.instance(inst)->requires_ + "` is false",
                             {}, "anchors");
            std::string why;
            auto local = child->anchors().symExposed(rest, &why);
            if (!local) throw reject("private_member", what + ": " + why, {}, "anchors", {path});
            // [MIR-1, MIR-2] A mirrored instance: the anchor's mirror image in the child's frame, then placed.
            if (int ax = mirrorAxis(comp.instance(inst)->mirror); ax >= 0) local = reflectedLocal(*local, ax);
            const PlacementVars* pv = cs_.placement(inst);
            auto& s = cs_.system();
            V3 t{s.var(pv->t[0]), s.var(pv->t[1]), s.var(pv->t[2])};
            Var qv[4] = {s.var(pv->q[0]), s.var(pv->q[1]), s.var(pv->q[2]), s.var(pv->q[3])};
            return transformed(*local, t, qv);
        }
    }
    // A sketch point.
    auto sdot = path.find('.');
    if (sdot != std::string::npos && comp.sketch(path.substr(0, sdot))) {
        std::string sketch = path.substr(0, sdot);
        Var u, v;
        if (!cs_.pointVars(path, u, v))
            throw reject("invalid_anchor", what + ": " + q(path) + " is not a sketch point", {}, "anchors");
        SymPlacement plane = symSketchPlane(sketch);
        SymPlacement r = plane;
        r.type = "point";
        r.o = plane.o + plane.x * u + plane.y * v;
        return r;
    }
    std::vector<std::string> names = {"origin", "origin.xy", "origin.xz", "origin.yz", "origin.x", "origin.y", "origin.z"};
    for (auto& a : comp.anchors) names.push_back(a.name);
    for (auto& in : comp.instances)
        if (auto* child = cs_.child(in.name))
            for (auto& e : child->component().exposures)
                if (e.kind == "anchor") names.push_back(in.name + "." + e.as);
    std::string m = what + ": unknown anchor " + q(path);
    std::string head = path.substr(0, path.find('.'));
    if (const Exposure* e = comp.exposure("anchor", head)) {
        m += "; " + q(head) + " is the public name under which " + comp.qualifiedName + " exposes " + q(e->member) +
             " to its users. Inside " + comp.qualifiedName + " write " + q(e->member + path.substr(head.size()));
        throw reject("unknown_anchor", m, {}, "instances");
    }
    auto sug = expr::suggestNames(path, names);
    if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
    throw reject("unknown_anchor", m, {}, "anchors");
}

std::optional<SymPlacement> AnchorEvaluator::symExposed(const std::string& publicName, std::string* why) {
    const Component& comp = cs_.component();
    std::string name = publicName, tail;
    const Exposure* e = comp.exposure("anchor", name);
    if (!e) {
        // An accessor on an exposed anchor: top_frame.xy
        auto dot = publicName.rfind('.');
        if (dot != std::string::npos) {
            name = publicName.substr(0, dot);
            tail = publicName.substr(dot + 1);
            e = comp.exposure("anchor", name);
        }
    }
    std::string inst = cs_.instancePath().empty() ? std::string("this Component") : q(cs_.instancePath());
    if (!e) {
        std::string base = tail.empty() ? publicName : name;
        if (comp.anchor(base) || !comp.kindsOf(base).empty()) {
            *why = q(base) + " of " + inst + " (" + comp.qualifiedName + ") is private; expose it with expose_anchor(\"" +
                   comp.qualifiedName + "\", \"" + base + "\") [EXP-6]";
        } else {
            std::vector<std::string> names;
            for (auto& x : comp.exposures)
                if (x.kind == "anchor") names.push_back(x.as);
            *why = inst + " (" + comp.qualifiedName + ") exposes no anchor " + q(base);
            auto sug = expr::suggestNames(base, names);
            if (!sug.empty()) *why += "; did you mean " + q(sug[0]) + "?";
            else if (names.empty()) *why += "; it exposes no anchors at all";
            else {
                *why += "; it exposes";
                for (size_t i = 0; i < names.size(); ++i) *why += (i ? ", " : " ") + q(names[i]);
            }
        }
        return std::nullopt;
    }
    if (!requiresHolds(e->requires_, comp, cs_.params())) {
        *why = "the exposure " + q(e->as) + " of " + comp.qualifiedName + " requires `" + e->requires_ +
               "`, which is false here";
        return std::nullopt;
    }
    SymPlacement p = nameRef(e->member, "exposed anchor " + q(e->as) + " of " + comp.qualifiedName);
    if (!tail.empty()) {
        auto r = accessor(p, tail);
        if (!r) {
            *why = "exposed anchor " + q(name) + " is a " + p.type + " and has no " + q(tail);
            return std::nullopt;
        }
        return r;
    }
    return p;
}

Placement AnchorEvaluator::exposed(const std::string& publicName) {
    std::string why;
    auto p = symExposed(publicName, &why);
    if (!p) throw reject("unknown_anchor", why, {}, "anchors");
    return numeric(*p);
}

SymPlacement AnchorEvaluator::eval(const expr::NodePtr& n, const std::string& what) {
    using expr::NodeKind;
    if (n->kind == NodeKind::Name) return nameRef(n->name, what);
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
        auto need = [&](const SymPlacement& p, std::initializer_list<const char*> types, const char* fn) {
            for (auto t : types)
                if (p.type == t) return;
            std::string list;
            for (auto t : types) list += (list.empty() ? "" : " or ") + std::string(t);
            throw reject("invalid_anchor", what + ": " + fn + "() needs a " + list + ", got a " + p.type, {}, "anchors");
        };
        if (f == "offset") {
            arity(2);
            SymPlacement p = eval(n->args[0], what);
            need(p, {"plane"}, "offset");
            p.o = p.o + p.z * scalar(n->args[1], expr::kLength, what);
            return p;
        }
        if (f == "translate") {
            arity(4);
            SymPlacement p = eval(n->args[0], what);
            p.o = p.o + p.x * scalar(n->args[1], expr::kLength, what) + p.y * scalar(n->args[2], expr::kLength, what) +
                  p.z * scalar(n->args[3], expr::kLength, what);
            return p;
        }
        if (f == "rotate") {
            arity(3);
            SymPlacement p = eval(n->args[0], what);
            char a = axisLetter(n->args[1]);
            Var ang = scalar(n->args[2], expr::kAngle, what);
            V3 k = a == 'x' ? p.x : a == 'y' ? p.y : p.z;
            Var c = ad::cos(ang), s = ad::sin(ang);
            // Rodrigues: v' = v cos + (k x v) sin + k (k.v)(1 - cos)
            auto rot = [&](const V3& v) { return v * c + cross(k, v) * s + k * (dot(k, v) * (1.0 - c)); };
            p.x = rot(p.x);
            p.y = rot(p.y);
            p.z = rot(p.z);
            return p;
        }
        if (f == "frame_at") {
            arity(2);
            SymPlacement pt = eval(n->args[0], what);
            SymPlacement fr = eval(n->args[1], what);
            need(fr, {"frame"}, "frame_at");
            fr.o = pt.o;
            return fr;
        }
        if (f == "axis_through") {
            arity(2);
            SymPlacement pt = eval(n->args[0], what);
            SymPlacement ax = eval(n->args[1], what);
            need(ax, {"axis"}, "axis_through");
            ax.o = pt.o;
            return ax;
        }
        if (f == "midpoint") {
            arity(2);
            SymPlacement a = eval(n->args[0], what), b = eval(n->args[1], what);
            a.o = (a.o + b.o) * 0.5;
            a.type = "point";
            return a;
        }
        if (f == "mirror") {
            // [MIR-2c] The mirror image of an anchor about a plane: a frame becomes a mirrored
            // (left-handed) frame, so that it can be mated to a mirrored instance's frame.
            arity(2);
            SymPlacement p = eval(n->args[0], what);
            SymPlacement pl = eval(n->args[1], what);
            need(pl, {"plane"}, "mirror (second argument)");
            Var nn = dot(pl.z, pl.z);
            auto dir = [&](const V3& v) { return v - pl.z * (dot(v, pl.z) * 2.0 / nn); };
            p.o = p.o - pl.z * (dot(p.o - pl.o, pl.z) * 2.0 / nn);
            p.x = dir(p.x);
            p.y = dir(p.y);
            p.z = dir(p.z);
            if (p.type == "frame") p.mirrored = !p.mirrored;
            return p;
        }
        if (f == "cylinder" || f == "sphere") {
            arity(2);
            SymPlacement p = eval(n->args[0], what);
            if (f == "cylinder") need(p, {"axis"}, "cylinder");
            p.type = "surface";
            p.surface = f;
            p.radius = scalar(n->args[1], expr::kLength, what);
            return p;
        }
        throw reject("invalid_anchor",
                     what + ": unknown anchor function `" + f +
                         "`; available: offset, translate, rotate, frame_at, axis_through, midpoint, cylinder, sphere, mirror",
                     {}, "anchors");
    }
    throw reject("invalid_anchor", what + ": `" + expr::toText(n) + "` is not an anchor expression", {}, "anchors");
}

SymPlacement AnchorEvaluator::symSketchPlane(const std::string& sketch) {
    const Sketch* s = cs_.component().sketch(sketch);
    if (!s) throw reject("unknown_sketch", "there is no sketch " + q(sketch), {}, "sketches");
    std::string key = "\x01sketch:" + sketch;
    if (auto it = cache_.find(key); it != cache_.end()) return it->second;
    SymPlacement p = symEvaluate(s->plane, "the plane of sketch " + q(sketch));
    if (p.type != "plane" && p.type != "frame")
        throw reject("invalid_sketch_plane",
                     "sketch " + q(sketch) + " must lie on a plane, but " + q(s->plane) + " is a " + p.type,
                     "use e.g. origin.xy or a plane anchor", "sketches");
    cache_[key] = p;
    return p;
}

Placement AnchorEvaluator::sketchPlane(const std::string& sketch) { return numeric(symSketchPlane(sketch)); }

std::map<std::string, Placement> AnchorEvaluator::all() {
    std::map<std::string, Placement> out;
    for (auto& a : cs_.component().anchors) {
        if (!requiresHolds(a.requires_, cs_.component(), cs_.params())) continue;
        if (a.type == "faces" || a.type == "edges") continue;   // query anchors
        out[a.name] = anchor(a.name);
    }
    return out;
}

} // namespace rc::eval
