#include <set>
#include "api/References.h"

#include "expr/Ast.h"

#include <algorithm>

#include <functional>
#include <map>

namespace rc::api {

namespace {

bool matchesPath(const std::string& path, const std::string& prefix) {
    return path == prefix || path.rfind(prefix + ".", 0) == 0;
}

std::string replacePrefix(const std::string& path, const std::string& from, const std::string& to) {
    return to + path.substr(from.size());
}

// Calls `f(text, scope, owner)` for every expression text in the Component.
// scope is the sketch name for sketch-scoped expressions, empty otherwise.
void forEachExpression(Component& c, const std::function<void(std::string&, const std::string&, const std::string&)>& f) {
    for (auto& p : c.parameters) { f(p.defaultText, "", "parameter `" + p.name + "`"); f(p.requires_, "", "parameter `" + p.name + "`"); }
    for (auto& d : c.dimensions) f(d.requires_, "", "dimension `" + d.name + "`");
    for (auto& a : c.anchors) {
        if (a.type != "faces" && a.type != "edges") f(a.definition, "", "anchor `" + a.name + "`");   // queries are not expressions
        f(a.requires_, "", "anchor `" + a.name + "`");
    }
    for (auto& l : c.layers) f(l.requires_, "", "layer `" + l.name + "`");
    for (auto& s : c.sketches) {
        f(s.plane, "", "sketch `" + s.name + "` (its plane)");
        f(s.requires_, "", "sketch `" + s.name + "`");
        for (auto& e : s.entities) {
            std::string owner = "entity `" + e.name + "` of sketch `" + s.name + "`";
            f(e.xExpr, s.name, owner); f(e.yExpr, s.name, owner); f(e.tFrom, s.name, owner);
            f(e.tTo, s.name, owner); f(e.tolerance, s.name, owner); f(e.requires_, "", owner);
        }
        for (auto& k : s.constraints) {
            f(k.value, s.name, "constraint `" + k.name + "`");
            f(k.requires_, "", "constraint `" + k.name + "`");
        }
    }
    for (auto& in : c.instances) {
        for (auto& [param, text] : in.bindings) f(text, "", "instance `" + in.name + "` (binding of " + param + ")");
        f(in.requires_, "", "instance `" + in.name + "`");
    }
    for (auto& ft : c.features) {
        f(ft.distance, "", "feature `" + ft.name + "`");
        f(ft.radius, "", "feature `" + ft.name + "`");
        f(ft.angle, "", "feature `" + ft.name + "`");
        f(ft.taper, "", "feature `" + ft.name + "`");
        f(ft.requires_, "", "feature `" + ft.name + "`");
    }
    for (auto& k : c.constraints) { f(k.value, "", "constraint `" + k.name + "`"); f(k.requires_, "", "constraint `" + k.name + "`"); }
    for (auto& ch : c.checks) { f(ch.expression, "", "check `" + ch.name + "`"); f(ch.requires_, "", "check `" + ch.name + "`"); }
    for (auto& e : c.exposures) f(e.requires_, "", "exposure `" + e.as + "`");
    // [CAB-2] A route's frames are anchor expressions, its bend radii expressions.
    for (auto& r : c.routes) {
        const std::string owner = "route `" + r.name + "`";
        f(r.from, "", owner);
        f(r.to, "", owner);
        for (auto& v : r.via) { f(v.anchor, "", owner); f(v.bendRadius, "", owner); }
        f(r.requires_, "", owner);
    }
    // [BP-1] A blueprint's plane: a standard view name, or an anchor (expression).
    static const std::set<std::string> sides = {"front", "back", "left", "right", "top", "bottom"};
    for (auto& b : c.blueprints) {
        if (!sides.count(b.on)) f(b.on, "", "blueprint `" + b.name + "` (its plane)");
        f(b.requires_, "", "blueprint `" + b.name + "`");
    }
}

// The name prefix that denotes the member in a given scope.
std::vector<std::string> prefixesFor(const std::string& kind, const std::string& name, const std::string& sketch,
                                     const std::string& scope) {
    if (kind == "parameter" || kind == "dimension" || kind == "anchor" || kind == "instance") return {name};
    if (kind == "entity") {
        if (scope == sketch) return {name, sketch + "." + name};
        return {sketch + "." + name};
    }
    if (kind == "sketch") return {name};
    return {};
}

} // namespace

std::vector<std::string> referrers(const Component& cIn, const std::string& kind, const std::string& name,
                                   const std::string& sketch) {
    Component c = cIn;
    std::vector<std::string> out;
    auto add = [&](const std::string& who) {
        if (std::find(out.begin(), out.end(), who) == out.end()) out.push_back(who);
    };
    forEachExpression(c, [&](std::string& text, const std::string& scope, const std::string& owner) {
        if (text.empty()) return;
        auto r = expr::parse(text);
        if (!r.ok()) return;
        auto prefixes = prefixesFor(kind, name, sketch, scope);
        for (auto& n : expr::collectNames(*r.statement))
            for (auto& p : prefixes)
                if (matchesPath(n, p)) add(owner);
    });
    for (auto& s : c.sketches)
        for (auto& k : s.constraints)
            for (auto& ref : k.refs) {
                if (kind == "entity" && s.name == sketch && matchesPath(ref, name)) add("constraint `" + k.name + "`");
            }
    // Component-level constraint references (mates) are anchor expressions.
    for (auto& k : c.constraints)
        for (auto& ref : k.refs) {
            auto r = expr::parse(ref);
            if (!r.ok()) continue;
            for (auto& n : expr::collectNames(*r.statement))
                for (auto& p : prefixesFor(kind, name, sketch, ""))
                    if (matchesPath(n, p)) add("constraint `" + k.name + "`");
        }
    for (auto& f : c.features) {
        if (kind == "entity" && f.sketch == sketch && f.axis == name) add("feature `" + f.name + "` (its axis)");
        if (kind == "sketch" && f.sketch == name) add("feature `" + f.name + "`");
        for (auto& sec : f.sections) {
            if (kind == "sketch" && sec.sketch == name) add("feature `" + f.name + "` (a loft section)");
            if (kind == "entity" && sec.sketch == sketch && sec.profile == name) add("feature `" + f.name + "` (a loft section)");
            if (kind == "anchor" && sec.point == name) add("feature `" + f.name + "` (a loft section)");
        }
        if (kind == "anchor") {
            for (auto& e : f.edges)
                if (e == name) add("feature `" + f.name + "` (its edges)");
            for (auto& e : f.faces)
                if (e == name) add("feature `" + f.name + "` (its faces)");
            if (f.hinge == name) add("feature `" + f.name + "` (its hinge)");
        }
        if (kind == "layer" && f.layer == name) add("feature `" + f.name + "`");
        if (kind == "entity" && f.sketch == sketch)
            for (auto& p : f.profile)
                if (p == name) add("feature `" + f.name + "` (its profile)");
    }
    // Layer paths in merges and modifiers: own layers, or "instance.layer".
    auto layerPathHits = [&](const std::string& path) {
        if (kind == "layer") return path == name;
        if (kind == "instance") return path.rfind(name + ".", 0) == 0;
        return false;
    };
    for (auto& l : c.layers)
        for (auto& p : l.merge)
            if (layerPathHits(p)) add("layer `" + l.name + "` (its merge list)");
    for (auto& m : c.modifiers) {
        if (layerPathHits(m.operand)) add("modifier `" + m.name + "` (its operand)");
        for (auto& t : m.targets)
            if (layerPathHits(t)) add("modifier `" + m.name + "` (its targets)");
    }
    for (auto& e : c.exposures) {
        if (e.kind == kind && e.member == name) add("exposure `" + e.as + "`");
        if (kind == "instance" && e.member.rfind(name + ".", 0) == 0) add("exposure `" + e.as + "`");
    }
    return out;
}

void renameMember(Component& c, const std::string& kind, const std::string& from, const std::string& to,
                  const std::string& sketch) {
    forEachExpression(c, [&](std::string& text, const std::string& scope, const std::string&) {
        if (text.empty()) return;
        auto r = expr::parse(text);
        if (!r.ok()) return;
        auto prefixes = prefixesFor(kind, from, sketch, scope);
        if (prefixes.empty()) return;
        bool changed = false;
        auto st = expr::renameNames(*r.statement, [&](const std::string& n) -> std::optional<std::string> {
            for (auto& p : prefixes)
                if (matchesPath(n, p)) {
                    changed = true;
                    std::string target = p == from ? to : (kind == "entity" ? sketch + "." + to : to);
                    return replacePrefix(n, p, target);
                }
            return std::nullopt;
        });
        if (changed) text = expr::toText(st);
    });
    for (auto& s : c.sketches) {
        if (kind == "entity" && s.name == sketch) {
            for (auto& k : s.constraints)
                for (auto& ref : k.refs)
                    if (matchesPath(ref, from)) ref = replacePrefix(ref, from, to);
            if (auto e = s.entity(from)) e->name = to;
        }
        if (kind == "sketch" && s.name == from) s.name = to;
        for (auto& k : s.constraints)
            if (kind == "constraint" && k.name == from) k.name = to;
    }
    for (auto& k : c.constraints)
        for (auto& ref : k.refs) {
            auto r = expr::parse(ref);
            if (!r.ok()) continue;
            auto prefixes = prefixesFor(kind, from, sketch, "");
            bool changed = false;
            auto st = expr::renameNames(*r.statement, [&](const std::string& n) -> std::optional<std::string> {
                for (auto& p : prefixes)
                    if (matchesPath(n, p)) {
                        changed = true;
                        return replacePrefix(n, p, to);
                    }
                return std::nullopt;
            });
            if (changed) ref = expr::toText(st);
        }
    for (auto& f : c.features) {
        if (kind == "entity" && f.sketch == sketch && f.axis == from) f.axis = to;
        if (kind == "sketch" && f.sketch == from) f.sketch = to;
        for (auto& sec : f.sections) {
            if (kind == "sketch" && sec.sketch == from) sec.sketch = to;
            if (kind == "entity" && sec.sketch == sketch && sec.profile == from) sec.profile = to;
            if (kind == "anchor" && sec.point == from) sec.point = to;
        }
        if (kind == "anchor") {
            for (auto& e : f.edges)
                if (e == from) e = to;
            for (auto& e : f.faces)
                if (e == from) e = to;
            if (f.hinge == from) f.hinge = to;
        }
        if (kind == "layer" && f.layer == from) f.layer = to;
        if (kind == "entity" && f.sketch == sketch)
            for (auto& p : f.profile)
                if (p == from) p = to;
        if (kind == "feature" && f.name == from) f.name = to;
    }
    auto renameIn = [&](auto& v) {
        for (auto& m : v)
            if (m.name == from) m.name = to;
    };
    if (kind == "parameter") renameIn(c.parameters);
    if (kind == "dimension") renameIn(c.dimensions);
    if (kind == "anchor") renameIn(c.anchors);
    if (kind == "layer") renameIn(c.layers);
    if (kind == "check") renameIn(c.checks);
    if (kind == "constraint") renameIn(c.constraints);
    if (kind == "instance") renameIn(c.instances);
    if (kind == "modifier") renameIn(c.modifiers);
    auto renamePath = [&](std::string& path) {
        if (kind == "layer" && path == from) path = to;
        if (kind == "instance" && path.rfind(from + ".", 0) == 0) path = to + path.substr(from.size());
    };
    for (auto& l : c.layers)
        for (auto& p : l.merge) renamePath(p);
    for (auto& m : c.modifiers) {
        renamePath(m.operand);
        for (auto& t : m.targets) renamePath(t);
    }
    for (auto& e : c.exposures) {
        if (e.kind == kind && e.member == from) e.member = to;
        if (kind == "instance" && e.member.rfind(from + ".", 0) == 0) e.member = to + e.member.substr(from.size());
    }
    c.sortMembers();
}

void renameResolved(ResolvedValues& r, const std::string& kind, const std::string& from, const std::string& to,
                    const std::string& sketch) {
    std::string a, b;
    if (kind == "dimension") { a = from; b = to; }
    else if (kind == "entity") { a = sketch + "." + from; b = sketch + "." + to; }
    else if (kind == "sketch") { a = from; b = to; }
    else if (kind == "instance") {
        std::map<std::string, double> out;
        for (auto& [k, v] : r.values) {
            bool under = k.rfind(from + ".", 0) == 0 || k.rfind(from + "/", 0) == 0;
            out[under ? to + k.substr(from.size()) : k] = v;
        }
        r.values = out;
        return;
    }
    else if (kind == "constraint") {
        // aux unknowns: "<sketch>.<constraint>.t1" or "<constraint>.t1"
        std::map<std::string, double> out;
        for (auto& [k, v] : r.values) {
            std::string key = k;
            auto pos = key.find(from + ".");
            if (pos != std::string::npos && (pos == 0 || key[pos - 1] == '.') && key.find('.', pos + from.size() + 1) == std::string::npos)
                key = key.substr(0, pos) + to + key.substr(pos + from.size());
            out[key] = v;
        }
        r.values = out;
        return;
    } else return;
    std::map<std::string, double> out;
    for (auto& [k, v] : r.values) out[matchesPath(k, a) ? replacePrefix(k, a, b) : k] = v;
    r.values = out;
}

} // namespace rc::api
