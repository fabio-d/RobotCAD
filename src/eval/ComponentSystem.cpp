#include "eval/ComponentSystem.h"
#include "solver/Profile.h"

#include "eval/Anchors.h"
#include "eval/Poses.h"
#include "eval/Loops.h"
#include "io/ProjectIO.h"
#include "expr/Ast.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <list>
#include <mutex>
#include <unordered_map>
#include <numbers>
#include <numeric>
#include <set>
#include <sstream>

namespace rc::eval {

using expr::Dim;
using expr::kAngle;
using expr::kLength;
using expr::kNone;
using expr::ValueKind;
using ad::Var;

// ---------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------

expr::Statement parseOrReject(const std::string& text, const std::string& what) {
    auto r = expr::parse(text);
    if (!r.ok())
        throw reject("syntax_error",
                     what + ": syntax error at column " + std::to_string(r.error->column) + " of `" + text + "`: " +
                         r.error->message,
                     "check the expression syntax", "expressions");
    return *r.statement;
}

namespace {

class ParamTable : public expr::SymbolTable {
public:
    const Component& c;
    explicit ParamTable(const Component& comp) : c(comp) {}
    std::optional<expr::Symbol> lookup(const std::string& p) const override {
        if (auto par = c.parameter(p)) {
            expr::Symbol s;
            s.kind = par->type == "boolean" ? ValueKind::Bool : ValueKind::Scalar;
            if (par->type == "number") {
                auto u = expr::parseUnitSpec(par->unit);
                s.dim = u ? u->dim : kNone;
            }
            return s;
        }
        // enum tests are written `param.value_name` and are booleans
        auto dot = p.find('.');
        if (dot != std::string::npos) {
            if (auto par = c.parameter(p.substr(0, dot)))
                if (par->type == "enum" || par->type == "enum_set") {
                    auto v = p.substr(dot + 1);
                    if (std::find(par->values.begin(), par->values.end(), v) != par->values.end())
                        return expr::Symbol{ValueKind::Bool, kNone, false};
                }
        }
        if (c.dimension(p)) return expr::Symbol{ValueKind::Scalar, kLength, true};
        return std::nullopt;
    }
    std::vector<std::string> visibleNames() const override {
        std::vector<std::string> v;
        for (auto& p : c.parameters) v.push_back(p.name);
        return v;
    }
};

double evalParamExpr(const std::string& text, const Component& c, const ParamValues& pv, const std::string& what,
                     bool* isBool = nullptr) {
    auto st = parseOrReject(text, what);
    if (st.kind != expr::Statement::Kind::Expression)
        throw reject("invalid_expression", what + ": expected a value, got an equation", {}, "expressions");
    ParamTable table(c);
    auto chk = expr::typeCheck(st, table, expr::Phase::Parameter);
    if (!chk.ok()) throw reject("invalid_expression", what + ": " + chk.error, {}, "expressions");
    expr::EvalContext<double> ctx;
    ctx.constant = [](double v) { return v; };
    ctx.toDouble = [](double v) { return v; };
    ctx.lookup = [&](const std::string& n) -> std::optional<expr::Value<double>> {
        expr::Value<double> v;
        if (auto it = pv.numbers.find(n); it != pv.numbers.end()) {
            auto par = c.parameter(n);
            if (par && par->type == "boolean") { v.kind = ValueKind::Bool; v.b = it->second != 0; }
            else v.v[0] = it->second;
            return v;
        }
        auto dot = n.find('.');
        if (dot != std::string::npos) {
            std::string pn = n.substr(0, dot), val = n.substr(dot + 1);
            v.kind = ValueKind::Bool;
            if (auto e = pv.enums.find(pn); e != pv.enums.end()) { v.b = e->second == val; return v; }
            if (auto s = pv.sets.find(pn); s != pv.sets.end()) { v.b = s->second.count(val) > 0; return v; }
        }
        return std::nullopt;
    };
    try {
        auto v = expr::evaluate(st.lhs, ctx);
        if (isBool) *isBool = v.kind == ValueKind::Bool;
        return v.kind == ValueKind::Bool ? (v.b ? 1.0 : 0.0) : v.v[0];
    } catch (const expr::EvalError& e) {
        throw reject("invalid_expression", what + ": " + e.what(), {}, "expressions");
    }
}

std::vector<std::string> splitList(const std::string& s) {
    std::vector<std::string> out;
    std::string cur;
    for (char ch : s) {
        if (ch == ',' || ch == ' ') {
            if (!cur.empty()) out.push_back(cur);
            cur.clear();
        } else cur += ch;
    }
    if (!cur.empty()) out.push_back(cur);
    return out;
}

} // namespace

ParamValues bindParameters(const Component& c, const std::map<std::string, std::string>& overrides,
                           const ParamValues* bound) {
    ParamValues pv;
    // Parameters may depend on other parameters; resolve in dependency order.
    std::set<std::string> done, inProgress;
    std::function<void(const Parameter&)> bind = [&](const Parameter& p) {
        if (done.count(p.name)) return;
        if (inProgress.count(p.name))
            throw reject("cycle", "parameter `" + p.name + "` depends on itself", {}, "expressions", {p.name});
        inProgress.insert(p.name);
        if (bound) {
            // Values bound by a parent instance, already evaluated in the parent's context.
            bool have = false;
            if (auto it = bound->numbers.find(p.name); it != bound->numbers.end()) { pv.numbers[p.name] = it->second; have = true; }
            if (auto it = bound->enums.find(p.name); it != bound->enums.end()) { pv.enums[p.name] = it->second; have = true; }
            if (auto it = bound->sets.find(p.name); it != bound->sets.end()) { pv.sets[p.name] = it->second; have = true; }
            if (have) {
                inProgress.erase(p.name);
                done.insert(p.name);
                return;
            }
        }
        std::string text = overrides.count(p.name) ? overrides.at(p.name) : p.defaultText;
        std::string what = "parameter `" + p.name + "`";
        if (p.type == "enum") {
            if (std::find(p.values.begin(), p.values.end(), text) == p.values.end())
                throw reject("invalid_parameter", what + ": `" + text + "` is not one of its values", {}, "expressions",
                             {p.name});
            pv.enums[p.name] = text;
        } else if (p.type == "enum_set") {
            std::set<std::string> s;
            for (auto& v : splitList(text)) {
                if (std::find(p.values.begin(), p.values.end(), v) == p.values.end())
                    throw reject("invalid_parameter", what + ": `" + v + "` is not one of its values", {},
                                 "expressions", {p.name});
                s.insert(v);
            }
            pv.sets[p.name] = s;
        } else {
            // dependencies first
            auto st = expr::parse(text);
            if (st.ok()) {
                std::vector<std::string> names;
                expr::collectNames(st.statement->lhs, names);
                for (auto& n : names) {
                    std::string head = n.substr(0, n.find('.'));
                    if (auto dep = c.parameter(head); dep && dep->name != p.name) bind(*dep);
                }
            }
            bool isBool = false;
            double v = evalParamExpr(text, c, pv, what, &isBool);
            if (p.type == "boolean" && !isBool)
                throw reject("invalid_parameter", what + " is boolean but its value is a number", {}, "expressions");
            if (p.type == "number" && isBool)
                throw reject("invalid_parameter", what + " is a number but its value is true/false", {}, "expressions");
            pv.numbers[p.name] = v;
        }
        inProgress.erase(p.name);
        done.insert(p.name);
    };
    for (auto& p : c.parameters) bind(p);
    return pv;
}

double evaluateConstant(const std::string& text, const std::string& what) {
    static const Component empty;
    return evalParamExpr(text, empty, ParamValues{}, what);
}

bool requiresHolds(const std::string& condition, const Component& c, const ParamValues& pv) {
    if (condition.empty()) return true;
    bool isBool = false;
    double v = evalParamExpr(condition, c, pv, "`requires` condition `" + condition + "`", &isBool);
    if (!isBool) throw reject("invalid_expression", "a `requires` condition must be true or false: `" + condition + "`");
    return v != 0;
}

// ---------------------------------------------------------------------------
// Name resolution
// ---------------------------------------------------------------------------

struct Ref {
    ValueKind kind = ValueKind::Scalar;
    Dim dim;
    bool solved = false;
    std::vector<Var> vars;      // components (empty when only typing)
    int unknown = -1;           // a single unknown (plain scalar), or -1
};

struct ComponentSystem::Scope {
    ComponentSystem& cs;
    std::string sketch;         // empty: Component scope
    bool makeVars = true;

    Var u(int idx) const { return cs.sys_.var(idx); }
    Var k(double v) const { return cs.sys_.constant(v); }

    std::optional<Ref> entityRef(const std::string& sk, const std::string& entity, const std::string& rest,
                                 std::string* why) const {
        auto sit = cs.entities_.find(sk);
        if (sit == cs.entities_.end()) return std::nullopt;
        auto eit = sit->second.find(entity);
        if (eit == sit->second.end()) {
            if (cs.absent_.count(sk + "." + entity) && why)
                *why = "`" + entity + "` does not exist in this Component because its `requires` condition is false";
            return std::nullopt;
        }
        const EntityVars& ev = eit->second;
        const SketchEntity& e = *ev.entity;
        auto scalarU = [&](int i, Dim d) {
            Ref r;
            r.kind = ValueKind::Scalar;
            r.dim = d;
            r.solved = true;
            r.unknown = ev.idx[size_t(i)];
            if (makeVars) r.vars = {u(r.unknown)};
            return r;
        };
        auto pointU = [&](int ix, int iy) {
            Ref r;
            r.kind = ValueKind::Point;
            r.dim = kLength;
            r.solved = true;
            if (makeVars) r.vars = {u(ev.idx[size_t(ix)]), u(ev.idx[size_t(iy)])};
            return r;
        };
        auto pointSub = [&](Ref p, const std::string& sub) -> std::optional<Ref> {
            if (sub.empty()) return p;
            if (sub == "x" || sub == "y") {
                Ref r;
                r.kind = ValueKind::Scalar;
                r.dim = kLength;
                r.solved = true;
                if (makeVars) r.vars = {p.vars[sub == "x" ? 0 : 1]};
                return r;
            }
            return std::nullopt;
        };
        auto split = [](const std::string& s) {
            auto d = s.find('.');
            return d == std::string::npos ? std::make_pair(s, std::string())
                                          : std::make_pair(s.substr(0, d), s.substr(d + 1));
        };
        auto [head, tail] = split(rest);
        switch (e.kind) {
        case EntityKind::Point:
            if (rest.empty()) return pointU(0, 1);
            if (rest == "x") return scalarU(0, kLength);
            if (rest == "y") return scalarU(1, kLength);
            break;
        case EntityKind::Line: {
            if (rest.empty()) {
                Ref r;
                r.kind = ValueKind::Line;
                r.dim = kLength;
                r.solved = true;
                if (makeVars) for (int i = 0; i < 4; ++i) r.vars.push_back(u(ev.idx[size_t(i)]));
                return r;
            }
            if (head == "start") {
                if (tail == "x") return scalarU(0, kLength);
                if (tail == "y") return scalarU(1, kLength);
                return pointSub(pointU(0, 1), tail);
            }
            if (head == "end") {
                if (tail == "x") return scalarU(2, kLength);
                if (tail == "y") return scalarU(3, kLength);
                return pointSub(pointU(2, 3), tail);
            }
            if (rest == "length") {
                Ref r;
                r.dim = kLength;
                r.solved = true;
                if (makeVars) {
                    Var dx = u(ev.idx[2]) - u(ev.idx[0]), dy = u(ev.idx[3]) - u(ev.idx[1]);
                    r.vars = {ad::sqrt(dx * dx + dy * dy)};
                }
                return r;
            }
            break;
        }
        case EntityKind::Circle:
        case EntityKind::Arc: {
            if (rest.empty()) {
                Ref r;
                r.kind = ValueKind::Circle;
                r.dim = kLength;
                r.solved = true;
                if (makeVars) r.vars = {u(ev.idx[0]), u(ev.idx[1]), u(ev.idx[2])};
                return r;
            }
            if (head == "centre" || head == "center") {
                if (tail == "x") return scalarU(0, kLength);
                if (tail == "y") return scalarU(1, kLength);
                return pointSub(pointU(0, 1), tail);
            }
            if (rest == "radius") return scalarU(2, kLength);
            if (rest == "diameter") {
                Ref r;
                r.dim = kLength;
                r.solved = true;
                if (makeVars) r.vars = {u(ev.idx[2]) * 2.0};
                return r;
            }
            if (e.kind == EntityKind::Arc) {
                if (rest == "start_angle") return scalarU(3, kAngle);
                if (rest == "end_angle") return scalarU(4, kAngle);
                if (head == "start" || head == "end") {
                    Ref p;
                    p.kind = ValueKind::Point;
                    p.dim = kLength;
                    p.solved = true;
                    if (makeVars) {
                        Var a = u(ev.idx[head == "start" ? 3 : 4]);
                        p.vars = {u(ev.idx[0]) + u(ev.idx[2]) * ad::cos(a), u(ev.idx[1]) + u(ev.idx[2]) * ad::sin(a)};
                    }
                    return pointSub(p, tail);
                }
            }
            break;
        }
        case EntityKind::Bezier: {
            int count = int(ev.idx.size() / 2);
            int i = -1;
            if (head == "start") i = 0;
            else if (head == "end") i = count - 1;
            else if (head.size() > 1 && head[0] == 'p' && std::all_of(head.begin() + 1, head.end(), ::isdigit))
                i = std::stoi(head.substr(1));
            if (i >= 0 && i < count) {
                if (tail == "x") return scalarU(2 * i, kLength);
                if (tail == "y") return scalarU(2 * i + 1, kLength);
                return pointSub(pointU(2 * i, 2 * i + 1), tail);
            }
            break;
        }
        case EntityKind::Rectangle: {
            // unknowns: 0 x0, 1 y0, 2 x1, 3 y1 (bottom-left and top-right corners)
            auto diff = [&](int hi, int lo) {
                Ref r;
                r.dim = kLength;
                r.solved = true;
                if (makeVars) r.vars = {u(ev.idx[size_t(hi)]) - u(ev.idx[size_t(lo)])};
                return r;
            };
            if (rest == "width") return diff(2, 0);
            if (rest == "height") return diff(3, 1);
            if (head == "centre" || head == "center") {
                Ref p;
                p.kind = ValueKind::Point;
                p.dim = kLength;
                p.solved = true;
                if (makeVars)
                    p.vars = {(u(ev.idx[0]) + u(ev.idx[2])) * 0.5, (u(ev.idx[1]) + u(ev.idx[3])) * 0.5};
                return pointSub(p, tail);
            }
            static const std::map<std::string, std::pair<int, int>> corners = {
                {"bottom_left", {0, 1}}, {"bottom_right", {2, 1}}, {"top_right", {2, 3}}, {"top_left", {0, 3}}};
            if (auto it = corners.find(head); it != corners.end()) {
                if (tail == "x") return scalarU(it->second.first, kLength);
                if (tail == "y") return scalarU(it->second.second, kLength);
                return pointSub(pointU(it->second.first, it->second.second), tail);
            }
            // Sides, counter-clockwise: usable wherever a line is.
            static const std::map<std::string, std::array<int, 4>> sides = {
                {"bottom", {0, 1, 2, 1}}, {"right", {2, 1, 2, 3}}, {"top", {2, 3, 0, 3}}, {"left", {0, 3, 0, 1}}};
            if (auto it = sides.find(head); it != sides.end()) {
                auto& s4 = it->second;
                Ref l;
                l.kind = ValueKind::Line;
                l.dim = kLength;
                l.solved = true;
                if (makeVars)
                    for (int i : s4) l.vars.push_back(u(ev.idx[size_t(i)]));
                if (tail.empty()) return l;
                if (tail == "start" || tail == "end") {
                    Ref p;
                    p.kind = ValueKind::Point;
                    p.dim = kLength;
                    p.solved = true;
                    if (makeVars) p.vars = tail == "start" ? std::vector<Var>{l.vars[0], l.vars[1]} : std::vector<Var>{l.vars[2], l.vars[3]};
                    return p;
                }
                if (tail == "length") {
                    Ref r;
                    r.dim = kLength;
                    r.solved = true;
                    if (makeVars) {
                        Var dx = l.vars[2] - l.vars[0], dy = l.vars[3] - l.vars[1];
                        r.vars = {ad::sqrt(dx * dx + dy * dy)};
                    }
                    return r;
                }
            }
            break;
        }
        case EntityKind::ExpressionCurve: {
            if (head == "start" || head == "end") {
                Ref p;
                p.kind = ValueKind::Point;
                p.dim = kLength;
                p.solved = true;
                if (makeVars) {
                    auto pts = cs.expressionCurvePoint(sk, e, head == "start" ? -1 : -2, Var{});
                    p.vars = {pts.first, pts.second};
                }
                return pointSub(p, tail);
            }
            break;
        }
        }
        if (why) {
            *why = "`" + entity + "` is a " + entityKindName(e.kind) + " and has no `" + rest + "`";
            switch (e.kind) {
            case EntityKind::Point: *why += "; use x or y"; break;
            case EntityKind::Line: *why += "; use start, end, length"; break;
            case EntityKind::Circle: *why += "; use centre, radius, diameter"; break;
            case EntityKind::Arc: *why += "; use centre, radius, start, end, start_angle, end_angle"; break;
            case EntityKind::Bezier: *why += "; use p0 ... p" + std::to_string(ev.idx.size() / 2 - 1) + ", start, end"; break;
            case EntityKind::ExpressionCurve: *why += "; use start, end"; break;
            case EntityKind::Rectangle:
                *why += "; use width, height, centre, bottom_left, bottom_right, top_right, top_left, or the sides "
                        "bottom, right, top, left";
                break;
            }
        }
        return std::nullopt;
    }

    std::optional<Ref> fixedSketchRef(const std::string& name) const {
        auto point = [&](double x, double y) {
            Ref r;
            r.kind = ValueKind::Point;
            r.dim = kLength;
            if (makeVars) r.vars = {k(x), k(y)};
            return r;
        };
        auto line = [&](double x1, double y1, double x2, double y2) {
            Ref r;
            r.kind = ValueKind::Line;
            r.dim = kLength;
            if (makeVars) r.vars = {k(x1), k(y1), k(x2), k(y2)};
            return r;
        };
        if (name == "origin") return point(0, 0);
        if (name == "origin.x" || name == "origin.y") {
            Ref r;
            r.dim = kLength;
            if (makeVars) r.vars = {k(0)};
            return r;
        }
        if (name == "x_axis") return line(0, 0, 1, 0);
        if (name == "y_axis") return line(0, 0, 0, 1);
        return std::nullopt;
    }

    std::optional<Ref> resolve(const std::string& path, std::string* why = nullptr) const {
        // Dimensions
        if (auto d = cs.comp_.dimension(path)) {
            if (cs.absent_.count("dimension:" + path)) {
                if (why) *why = "dimension `" + path + "` does not exist here because its `requires` condition `" +
                                d->requires_ + "` is false";
                return std::nullopt;
            }
            Ref r;
            auto ui = expr::parseUnitSpec(d->unit);
            r.dim = ui ? ui->dim : kNone;
            r.solved = true;
            if (cs.definitions_.count(path)) {
                if (makeVars) r.vars = {cs.definitionVar(path)};
            } else {
                r.unknown = cs.index_.at(path);
                if (makeVars) r.vars = {u(r.unknown)};
            }
            return r;
        }
        // Parameters
        if (auto p = cs.comp_.parameter(path)) {
            if (p->type == "number" || p->type == "boolean") {
                Ref r;
                r.kind = p->type == "boolean" ? ValueKind::Bool : ValueKind::Scalar;
                auto ui = expr::parseUnitSpec(p->unit);
                r.dim = ui ? ui->dim : kNone;
                if (makeVars) r.vars = {k(cs.params_.numbers.at(path))};
                return r;
            }
        }
        // A child instance's exposed dimension: cyl.radius [EXP-6]
        if (auto idot = path.find('.'); idot != std::string::npos) {
            std::string inst = path.substr(0, idot), rest = path.substr(idot + 1);
            if (const Instance* in = cs.comp_.instance(inst)) {
                ComponentSystem* child = cs.child(inst);
                if (!child) {
                    if (why)
                        *why = "instance `" + inst + "` does not exist here because its `requires` condition `" +
                               in->requires_ + "` is false";
                    return std::nullopt;
                }
                std::string w;
                auto member = child->exposedMember("dimension", rest, &w);
                if (!member) {
                    if (why) *why = w;
                    return std::nullopt;
                }
                Scope sub{*child, "", makeVars};
                return sub.resolve(*member, why);
            }
        }
        // Sketch scope: entities of this sketch and the fixed sketch references.
        auto dot = path.find('.');
        std::string head = dot == std::string::npos ? path : path.substr(0, dot);
        std::string rest = dot == std::string::npos ? std::string() : path.substr(dot + 1);
        if (!sketch.empty()) {
            if (auto f = fixedSketchRef(path)) return f;
            if (auto r = entityRef(sketch, head, rest, why)) return r;
            if (why && !why->empty()) return std::nullopt;
        }
        // Component scope: sketch.entity.sub
        if (cs.comp_.sketch(head) && !rest.empty()) {
            auto d2 = rest.find('.');
            std::string ent = d2 == std::string::npos ? rest : rest.substr(0, d2);
            std::string sub = d2 == std::string::npos ? std::string() : rest.substr(d2 + 1);
            if (ent == "origin" || ent == "x_axis" || ent == "y_axis") return fixedSketchRef(rest);
            return entityRef(head, ent, sub, why);
        }
        // A public name of this Component used inside it.
        if (why && why->empty())
            if (const Exposure* e = cs.comp_.exposure("dimension", path))
                *why = "`" + path + "` is the public name under which " + cs.comp_.qualifiedName + " exposes `" +
                       e->member + "` to its users; inside " + cs.comp_.qualifiedName + " write `" + e->member + "`";
        return std::nullopt;
    }

    std::vector<std::string> names() const {
        std::vector<std::string> v;
        for (auto& d : cs.comp_.dimensions) v.push_back(d.name);
        for (auto& p : cs.comp_.parameters) v.push_back(p.name);
        for (auto& in : cs.comp_.instances)
            if (auto* child = cs.child(in.name))
                for (auto& e : child->comp_.exposures)
                    if (e.kind == "dimension") v.push_back(in.name + "." + e.as);
        for (auto& [sk, ents] : cs.entities_)
            for (auto& [en, ev] : ents) {
                std::vector<std::string> subs;
                switch (ev.entity->kind) {
                case EntityKind::Point: subs = {"", ".x", ".y"}; break;
                case EntityKind::Line: subs = {"", ".start", ".end", ".length"}; break;
                case EntityKind::Circle: subs = {"", ".centre", ".radius", ".diameter"}; break;
                case EntityKind::Arc: subs = {"", ".centre", ".radius", ".start", ".end", ".start_angle", ".end_angle"}; break;
                case EntityKind::Bezier:
                    subs = {"", ".start", ".end"};
                    for (size_t i = 0; i < ev.idx.size() / 2; ++i) subs.push_back(".p" + std::to_string(i));
                    break;
                case EntityKind::ExpressionCurve: subs = {".start", ".end"}; break;
                case EntityKind::Rectangle:
                    subs = {".width", ".height", ".centre", ".bottom_left", ".bottom_right", ".top_right", ".top_left",
                            ".bottom", ".right", ".top", ".left"};
                    break;
                }
                for (auto& s : subs) v.push_back(sk == sketch ? en + s : sk + "." + en + s);
            }
        return v;
    }
};

namespace {
class ScopeTable : public expr::SymbolTable {
public:
    ComponentSystem::Scope* scope;
    std::unique_ptr<ComponentSystem::Scope> owned;
    std::optional<expr::Symbol> lookup(const std::string& p) const override {
        auto r = scope->resolve(p);
        if (!r) return std::nullopt;
        return expr::Symbol{r->kind, r->dim, r->solved};
    }
    std::vector<std::string> visibleNames() const override { return scope->names(); }
    std::optional<std::string> explainUnknown(const std::string& p) const override {
        std::string why;
        scope->resolve(p, &why);
        if (why.empty()) return std::nullopt;
        return why;
    }
};
} // namespace

std::unique_ptr<expr::SymbolTable> ComponentSystem::symbols(const std::string& sketch) const {
    auto t = std::make_unique<ScopeTable>();
    t->owned = std::make_unique<Scope>(Scope{const_cast<ComponentSystem&>(*this), sketch, false});
    t->scope = t->owned.get();
    return t;
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

ComponentSystem::ComponentSystem(const Project& project, const Component& component, const ResolvedValues& stored,
                                 BuildOptions options)
    : project_(project), ownedSys_(std::make_unique<solver::System>()), sys_(*ownedSys_), comp_(component) {
    chain_ = {component.qualifiedName};
    stored_ = stored;
    targets_ = options.targets;
    forced_ = options.forcedBranch;
    params_ = bindParameters(comp_, options.parameterOverrides);
    if (options.jointValues) jointValues_ = *options.jointValues;
    else {
        std::vector<Problem> ignored;   // reported by validation and check_design
        jointValues_ = poseValues(project_, comp_, "home", ignored);
    }
    solver::profile::Scope ps(solver::profile::SystemsBuilt);
    build(stored_, options);
}

ComponentSystem::ComponentSystem(ComponentSystem& parent, const Instance& inst, const Component& component,
                                 const ParamValues& params, ResolvedValues stored, ResolvedValues fallback,
                                 std::vector<std::string> chain)
    : project_(parent.project_), sys_(parent.sys_), parent_(&parent), comp_(component) {
    instancePath_ = parent.instancePath_.empty() ? inst.name : parent.instancePath_ + "/" + inst.name;
    instanceName_ = inst.name;
    prefix_ = instancePath_ + ".";
    chain_ = std::move(chain);
    stored_ = std::move(stored);
    fallback_ = std::move(fallback);
    inherited_ = true;
    params_ = bindParameters(comp_, {}, &params);
    // Branches forced inside this instance ("inst/name" in the parent).
    BuildOptions opt;
    const std::string mine = inst.name + "/";
    for (auto& [k, b] : parent.forced_)
        if (k.compare(0, mine.size(), mine) == 0) opt.forcedBranch[k.substr(mine.size())] = b;
    forced_ = opt.forcedBranch;
    // Joint values of this subtree: the parent's entries under "inst." and "inst/".
    for (auto& [k, v] : parent.jointValues_) {
        if (k.size() > inst.name.size() && k.compare(0, inst.name.size(), inst.name) == 0 &&
            (k[inst.name.size()] == '.' || k[inst.name.size()] == '/'))
            jointValues_[k.substr(inst.name.size() + 1)] = v;
    }
    pinnedByParent_ = parent.pinnedByParent_ || !inst.pose.empty();
    build(stored_, opt);
}

ComponentSystem::~ComponentSystem() = default;

ComponentSystem* ComponentSystem::child(const std::string& instance) const {
    auto it = children_.find(instance);
    return it == children_.end() ? nullptr : it->second.get();
}

const PlacementVars* ComponentSystem::placement(const std::string& instance) const {
    auto it = placements_.find(instance);
    return it == placements_.end() ? nullptr : &it->second;
}

const Instance* ComponentSystem::instanceDecl(const std::string& instance) const { return comp_.instance(instance); }

void ComponentSystem::childTransform(const std::string& instance, Eigen::Matrix3d& R, Eigen::Vector3d& t) const {
    const PlacementVars* pv = placement(instance);
    if (!pv) {
        R.setIdentity();
        t.setZero();
        return;
    }
    auto v = [&](int i) { return sys_.unknowns[size_t(i)].value; };
    R = quaternionMatrix(v(pv->q[0]), v(pv->q[1]), v(pv->q[2]), v(pv->q[3])) * mirrorMatrix(instance);
    t = Eigen::Vector3d(v(pv->t[0]), v(pv->t[1]), v(pv->t[2]));
}

// [MIR-1] The fixed reflection of a mirrored instance, in its own frame (identity when not mirrored):
// the instance's points are reflected first, then placed. Its determinant is -1 when mirrored.
Eigen::Matrix3d ComponentSystem::mirrorMatrix(const std::string& instance) const {
    Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
    if (const Instance* in = comp_.instance(instance))
        if (int ax = mirrorAxis(in->mirror); ax >= 0) M(ax, ax) = -1;
    return M;
}

// [MIR-3] Whether this level is seen mirrored from the root (an odd number of mirrored instances
// on the way down): its frames are left-handed and its joints turn the other way.
bool ComponentSystem::mirroredInRoot() const {
    Eigen::Matrix3d R;
    Eigen::Vector3d t;
    worldTransform(R, t);
    return R.determinant() < 0;
}

void ComponentSystem::worldTransform(Eigen::Matrix3d& R, Eigen::Vector3d& t) const {
    if (!parent_) {
        R.setIdentity();
        t.setZero();
        return;
    }
    Eigen::Matrix3d Rp, Rc;
    Eigen::Vector3d tp, tc;
    parent_->worldTransform(Rp, tp);
    parent_->childTransform(instanceName_, Rc, tc);
    R = Rp * Rc;
    t = Rp * tc + tp;
}

AnchorEvaluator& ComponentSystem::anchors() {
    if (!anchors_) anchors_ = std::make_unique<AnchorEvaluator>(*this);
    return *anchors_;
}

double ComponentSystem::valueOf(const ad::Var& v) const {
    if (!v.g || v.id < 0) return 0.0;
    auto x = sys_.values();
    if (valueCache_.size() != sys_.graph.size() || x != valueCacheX_) {
        sys_.graph.evaluate(x, valueCache_);
        valueCacheX_ = x;
    }
    return valueCache_[size_t(v.id)];
}

bool ComponentSystem::pointVars(const std::string& path, ad::Var& u, ad::Var& v) {
    Scope scope{*this, "", true};
    auto r = scope.resolve(path);
    if (!r || r->kind != ValueKind::Point || r->vars.size() < 2) return false;
    u = r->vars[0];
    v = r->vars[1];
    return true;
}

std::optional<std::string> ComponentSystem::exposedMember(const std::string& kind, const std::string& as,
                                                         std::string* why) const {
    const Exposure* e = comp_.exposure(kind, as);
    std::string inst = instancePath_.empty() ? std::string("this Component") : "`" + instancePath_ + "`";
    if (!e) {
        if (why) {
            bool exists = (kind == "dimension" && comp_.dimension(as)) || (kind == "anchor" && comp_.anchor(as)) ||
                          (kind == "layer" && comp_.layer(as)) || !comp_.kindsOf(as).empty();
            if (exists) {
                *why = "`" + as + "` of " + inst + " (" + comp_.qualifiedName + ") is private; expose it with expose_" +
                       kind + "(\"" + comp_.qualifiedName + "\", \"" + as + "\") [EXP-6]";
            } else {
                std::vector<std::string> names;
                for (auto& x : comp_.exposures)
                    if (x.kind == kind) names.push_back(x.as);
                *why = inst + " (" + comp_.qualifiedName + ") exposes no " + kind + " `" + as + "`";
                auto sug = expr::suggestNames(as, names);
                if (!sug.empty()) *why += "; did you mean `" + sug[0] + "`?";
            }
        }
        return std::nullopt;
    }
    if (!requiresHolds(e->requires_, comp_, params_)) {
        if (why)
            *why = "the exposure `" + e->as + "` of " + comp_.qualifiedName + " requires `" + e->requires_ +
                   "`, which is false here";
        return std::nullopt;
    }
    return e->member;
}

solver::Unknown ComponentSystem::makeUnknown(const std::string& localPath, const std::string& owner,
                                             solver::UnknownRole role, double fallbackDefault) {
    solver::Unknown u;
    u.path = prefix_ + localPath;
    u.owner = prefix_ + owner;
    u.role = role;
    u.value = startValue(stored_, localPath, fallbackDefault);
    if (inherited_) {
        u.inherited = true;
        u.fallback = startValue(fallback_, localPath, fallbackDefault);
    }
    return u;
}

namespace {
// Stored values of a child: the entries of `parent` under "inst." and "inst/".
void overlayChild(ResolvedValues& out, const ResolvedValues& parent, const std::string& inst) {
    for (auto it = parent.values.lower_bound(inst); it != parent.values.end(); ++it) {
        const std::string& k = it->first;
        if (k.compare(0, inst.size(), inst) != 0) break;
        if (k.size() > inst.size() && (k[inst.size()] == '.' || k[inst.size()] == '/'))
            out.values[k.substr(inst.size() + 1)] = it->second;
    }
}
} // namespace

void ComponentSystem::buildInstances() {
    for (auto& in : comp_.instances) {
        if (!requiresHolds(in.requires_, comp_, params_)) {
            absent_.insert("instance:" + in.name);
            continue;
        }
        auto fail = [&](const std::string& code, const std::string& msg, const std::string& hint = {}) {
            auto r = reject(code, "instance `" + in.name + "` of " + comp_.qualifiedName + ": " + msg, hint, "glossary",
                            {in.name});
            r.problem.component = comp_.qualifiedName;
            return r;
        };
        const Component* cc = project_.component(in.component);
        if (!cc) {
            std::string m = "there is no Component `" + in.component + "`";
            auto sug = expr::suggestNames(in.component, project_.elementNames());
            if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
            throw fail("unknown_component", m);
        }
        if (std::find(chain_.begin(), chain_.end(), in.component) != chain_.end()) {
            std::string cyc;
            for (auto& c : chain_) cyc += c + " -> ";
            throw fail("cycle", "Component cycle: " + cyc + in.component,
                       "a Component cannot contain itself, directly or through other Components [CMP-3]");
        }
        // Parameter bindings, evaluated in this Component's parameter context [EVAL-1].
        ParamValues bound;
        for (auto& [param, text] : in.bindings) {
            const Parameter* pp = cc->parameter(param);
            if (!pp) {
                std::vector<std::string> names;
                for (auto& p : cc->parameters) names.push_back(p.name);
                std::string m = in.component + " has no parameter `" + param + "`";
                auto sug = expr::suggestNames(param, names);
                if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
                throw fail("unknown_parameter", m);
            }
            std::string what = "binding of parameter `" + param + "`";
            if (pp->type == "enum") {
                if (std::find(pp->values.begin(), pp->values.end(), text) == pp->values.end())
                    throw fail("invalid_parameter", what + ": `" + text + "` is not one of its values");
                bound.enums[param] = text;
            } else if (pp->type == "enum_set") {
                std::set<std::string> set;
                for (auto& v : splitList(text)) {
                    if (std::find(pp->values.begin(), pp->values.end(), v) == pp->values.end())
                        throw fail("invalid_parameter", what + ": `" + v + "` is not one of its values");
                    set.insert(v);
                }
                bound.sets[param] = set;
            } else {
                bool isBool = false;
                double v = evalParamExpr(text, comp_, params_, what, &isBool);
                if ((pp->type == "boolean") != isBool)
                    throw fail("invalid_parameter", what + ": " + (isBool ? "a number is needed" : "true or false is needed"));
                if (pp->type == "number") {
                    // Unit check: the binding's dimension must match the parameter's [EXPR-6].
                    auto st = expr::parse(text);
                    ParamTable table(comp_);
                    if (st.ok()) {
                        auto chk = expr::typeCheck(*st.statement, table, expr::Phase::Parameter);
                        auto ui = expr::parseUnitSpec(pp->unit);
                        if (chk.ok() && ui && chk.type->dim != ui->dim)
                            throw fail("unit_mismatch", what + " must be in " + expr::dimName(ui->dim) + ", but `" +
                                                            text + "` is " + expr::dimName(chk.type->dim));
                    }
                }
                bound.numbers[param] = v;
            }
        }
        ResolvedValues own = project_.resolvedFor(in.component);
        ResolvedValues st = own, fb = own;
        overlayChild(st, stored_, in.name);
        if (inherited_) overlayChild(fb, fallback_, in.name);
        auto chain = chain_;
        chain.push_back(in.component);
        children_[in.name] = std::unique_ptr<ComponentSystem>(
            new ComponentSystem(*this, in, *cc, bound, std::move(st), std::move(fb), std::move(chain)));
        childOrder_.push_back(in.name);

        // [INS-2] Six placement unknowns: translation and a unit quaternion (4 values, 1 row).
        PlacementVars pv;
        const char* tn[3] = {"x", "y", "z"};
        const char* qn[4] = {"qw", "qx", "qy", "qz"};
        for (int i = 0; i < 3; ++i) {
            auto u = makeUnknown(in.name + ".placement." + tn[i], in.name + ".placement", solver::UnknownRole::Placement, 0.0);
            pv.t[i] = sys_.addUnknown(u);
            index_[in.name + ".placement." + tn[i]] = pv.t[i];
        }
        for (int i = 0; i < 4; ++i) {
            auto u = makeUnknown(in.name + ".placement." + qn[i], in.name + ".placement", solver::UnknownRole::Placement,
                                 i == 0 ? 1.0 : 0.0);
            pv.q[i] = sys_.addUnknown(u);
            index_[in.name + ".placement." + qn[i]] = pv.q[i];
        }
        {
            double n = 0;
            for (int i = 0; i < 4; ++i) n += std::pow(sys_.unknowns[size_t(pv.q[i])].value, 2);
            for (int i = 0; i < 4; ++i) {
                double& v = sys_.unknowns[size_t(pv.q[i])].value;
                v = n > 1e-12 ? v / std::sqrt(n) : (i == 0 ? 1.0 : 0.0);
            }
        }
        placements_[in.name] = pv;
        solver::Block b;
        b.name = "(unit length of " + prefix_ + in.name + " rotation)";
        b.declaredIn = comp_.qualifiedName;
        b.internal = true;
        Var w = sys_.var(pv.q[0]), x = sys_.var(pv.q[1]), y = sys_.var(pv.q[2]), z = sys_.var(pv.q[3]);
        b.rows = {(w * w + x * x + y * y + z * z - 1.0).id};
        b.aux = 1;
        b.nominal = 0;
        sys_.blocks.push_back(b);
    }
}

const BuiltConstraint* ComponentSystem::constraint(const std::string& name) const {
    for (auto& b : built_)
        if (b.name == name) return &b;
    return nullptr;
}

int ComponentSystem::unknownIndex(const std::string& path) const {
    for (size_t i = 0; i < sys_.unknowns.size(); ++i)
        if (sys_.unknowns[i].path == path) return int(i);
    return -1;
}

std::string ComponentSystem::declaredIn(const std::string& sketch) const {
    std::string c = instancePath_.empty() ? comp_.qualifiedName : "instance " + instancePath_ + " (" + comp_.qualifiedName + ")";
    return sketch.empty() ? c : c + " / sketch " + sketch;
}

double ComponentSystem::startValue(const ResolvedValues& stored, const std::string& path, double fallback) const {
    auto it = stored.values.find(path);
    return it == stored.values.end() ? fallback : it->second;
}

void ComponentSystem::build(const ResolvedValues& stored, const BuildOptions& opt) {
    auto present = [&](const MemberBase& m) { return requiresHolds(m.requires_, comp_, params_); };

    // Definitions `c := f(...)` are one-way: `c` is not an unknown [EXPR-5].
    auto collectDefinition = [&](const Constraint& c, const std::string& sketch) {
        if (c.type != "equation" || !present(c) || opt.skipConstraints.count(c.name)) return;
        auto st = expr::parse(c.value);
        if (st.ok() && st.statement->kind == expr::Statement::Kind::Definition)
            definitions_[st.statement->defined] = {st.statement->rhs, sketch};
    };
    for (auto& c : comp_.constraints) collectDefinition(c, "");
    for (auto& sk : comp_.sketches)
        for (auto& c : sk.constraints) collectDefinition(c, sk.name);

    for (auto& d : comp_.dimensions) {
        if (!present(d)) { absent_.insert("dimension:" + d.name); continue; }
        if (definitions_.count(d.name)) continue;
        solver::Unknown u = makeUnknown(d.name, d.name, solver::UnknownRole::Dimension, d.defaultValue);
        auto ui = expr::parseUnitSpec(d.unit);
        u.angle = ui && ui->dim == kAngle;
        index_[d.name] = sys_.addUnknown(u);
    }
    for (auto& sk : comp_.sketches) {
        if (!present(sk)) { absent_.insert("sketch:" + sk.name); continue; }
        auto& ents = entities_[sk.name];
        for (auto& e : sk.entities) {
            if (!present(e)) { absent_.insert(sk.name + "." + e.name); continue; }
            EntityVars ev;
            ev.entity = &e;
            std::vector<std::pair<std::string, std::string>> parts; // (path suffix, owner suffix)
            switch (e.kind) {
            case EntityKind::Point: parts = {{".x", ""}, {".y", ""}}; break;
            case EntityKind::Line:
                parts = {{".start.x", ".start"}, {".start.y", ".start"}, {".end.x", ".end"}, {".end.y", ".end"}};
                break;
            case EntityKind::Circle:
                parts = {{".centre.x", ".centre"}, {".centre.y", ".centre"}, {".radius", ".radius"}};
                break;
            case EntityKind::Arc:
                parts = {{".centre.x", ".centre"}, {".centre.y", ".centre"}, {".radius", ".radius"},
                         {".start_angle", ".start_angle"}, {".end_angle", ".end_angle"}};
                break;
            case EntityKind::Bezier:
                for (size_t i = 0; i < e.start.size() / 2; ++i) {
                    std::string p = ".p" + std::to_string(i);
                    parts.push_back({p + ".x", p});
                    parts.push_back({p + ".y", p});
                }
                break;
            case EntityKind::ExpressionCurve: break;
            case EntityKind::Rectangle:
                parts = {{".bottom_left.x", ""}, {".bottom_left.y", ""}, {".top_right.x", ""}, {".top_right.y", ""}};
                break;
            }
            for (size_t i = 0; i < parts.size(); ++i) {
                std::string local = sk.name + "." + e.name + parts[i].first;
                solver::Unknown u = makeUnknown(local, sk.name + "." + e.name + parts[i].second,
                                                solver::UnknownRole::Geometry, i < e.start.size() ? e.start[i] : 0.0);
                u.angle = parts[i].first.find("angle") != std::string::npos;
                int idx = sys_.addUnknown(u);
                index_[local] = idx;
                ev.idx.push_back(idx);
            }
            ents[e.name] = ev;
        }
    }
    buildInstances();
    for (auto& sk : comp_.sketches) {
        if (absent_.count("sketch:" + sk.name)) continue;
        for (auto& c : sk.constraints) {
            if (!present(c)) { absent_.insert("constraint:" + c.name); continue; }
            if (opt.skipConstraints.count(c.name)) continue;
            addConstraint(c, sk.name, stored, opt);
        }
    }
    for (auto& c : comp_.constraints) {
        if (!present(c)) { absent_.insert("constraint:" + c.name); continue; }
        if (opt.skipConstraints.count(c.name)) continue;
        addConstraint(c, "", stored, opt);
    }
    for (auto& j : comp_.joints) {
        if (!present(j)) { absent_.insert("joint:" + j.name); continue; }
        addJoint(j);
    }
}

std::string BuiltJoint::path(size_t var) const {
    const auto* vs = jointVariables(decl.type);
    std::string local = !vs || (*vs)[var].suffix.empty() ? name : name + "." + (*vs)[var].suffix;
    return instancePath.empty() ? local : instancePath + "." + local;
}

std::string ComponentSystem::riderOf(const SymPlacement& p) const {
    std::vector<int> deps, all;
    for (const V3* v : {&p.o, &p.x, &p.z})
        for (int i = 0; i < 3; ++i) {
            ad::Var c = (*v)[i];
            if (!c.g || c.id < 0) continue;
            deps.clear();
            sys_.graph.dependencies(c.id, deps);
            all.insert(all.end(), deps.begin(), deps.end());
        }
    std::string best = instancePath_;
    int bestDepth = -1;
    for (int u : all) {
        const auto& un = sys_.unknowns[size_t(u)];
        if (un.role != solver::UnknownRole::Placement) continue;
        static const std::string suffix = ".placement";
        if (un.owner.size() <= suffix.size()) continue;
        std::string s = un.owner.substr(0, un.owner.size() - suffix.size());   // "a/b.name"
        auto d = s.rfind('.');
        if (d != std::string::npos) s[d] = '/';
        int depth = int(std::count(s.begin(), s.end(), '/'));
        if (depth > bestDepth) { bestDepth = depth; best = s; }
    }
    return best;
}

// [JNT-1, JNT-2] b's frame = a's frame moved by the joint variables. Nine rows of rank 6,
// like mate_fixed; the variables are held by pose pins [MOT-2].
void ComponentSystem::addJoint(const Joint& j) {
    auto fail = [&](const std::string& msg, const std::string& hint = {}) {
        auto r = reject("invalid_joint", "joint `" + j.name + "` (" + j.type + "): " + msg, hint, "joints", {j.name});
        r.problem.component = comp_.qualifiedName;
        return r;
    };
    const auto* vars = jointVariables(j.type);
    if (!vars) {
        std::string m = "unknown joint type `" + j.type + "`";
        auto sug = expr::suggestNames(j.type, jointTypes());
        if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
        throw fail(m);
    }
    auto& ae = anchors();
    auto frame = [&](const std::string& ref) {
        SymPlacement p;
        try {
            p = ae.symEvaluate(ref, "joint `" + j.name + "`");
        } catch (Rejection& r) {
            r.problem.component = comp_.qualifiedName;
            r.problem.members.push_back(j.name);
            throw;
        }
        if (p.type != "frame")
            throw fail("`" + ref + "` is a " + p.type + "; a joint relates two frames",
                       "a frame carries the joint axis as its Z axis; derive one, e.g. frame(point, axis)");
        return p;
    };
    SymPlacement a = frame(j.a), b = frame(j.b);
    if (a.mirrored != b.mirrored)   // [MIR-2a] a joint, like a fixed mate, needs frames of one handedness
        throw fail("`" + (a.mirrored ? j.a : j.b) + "` is a mirrored (left-handed) frame and `" + (a.mirrored ? j.b : j.a) +
                       "` an ordinary one: no motion can carry one onto the other [MIR-2a]",
                   "relate two frames of the same handedness: mirror the ordinary one with mirror(frame, plane) "
                   "(guide \"mirroring\")");
    BuiltJoint bj;
    bj.name = j.name;
    bj.instancePath = instancePath_;
    bj.decl = j;
    bj.pinnedByParent = pinnedByParent_;
    bj.rider[0] = riderOf(a);
    bj.rider[1] = riderOf(b);
    bj.mirroredFrames = a.mirrored;
    for (int i = 0; i < 3; ++i) {
        bj.axisO[i] = a.o[i];
        bj.axisZ[i] = a.z[i];
        bj.axisX[i] = a.x[i];
        bj.axisY[i] = a.y[i];
    }
    std::vector<Var> q;
    for (auto& v : *vars) {
        std::string local = v.suffix.empty() ? j.name : j.name + "." + v.suffix;
        double start = 0.0;
        if (auto it = jointValues_.find(local); it != jointValues_.end()) start = it->second;
        solver::Unknown u;
        u.path = prefix_ + local;
        u.owner = prefix_ + j.name;
        u.role = solver::UnknownRole::Joint;
        u.angle = v.angle;
        u.value = start;
        int idx = sys_.addUnknown(u);
        index_[local] = idx;
        bj.vars.push_back(idx);
        q.push_back(sys_.var(idx));
    }
    // Compose: translations along a's axes, then rotations about the turned axes.
    // Keep in sync with jointMotion() in src/export/webgl/kinematics.js: the HTML export moves links with a JS copy of this.
    V3 o = a.o, x = a.x, y = a.y, z = a.z;
    auto rotZ = [&](Var t) { Var c = ad::cos(t), s = ad::sin(t); V3 nx = x * c + y * s, ny = y * c - x * s; x = nx; y = ny; };
    auto rotY = [&](Var t) { Var c = ad::cos(t), s = ad::sin(t); V3 nz = z * c + x * s, nx = x * c - z * s; z = nz; x = nx; };
    auto rotX = [&](Var t) { Var c = ad::cos(t), s = ad::sin(t); V3 ny = y * c + z * s, nz = z * c - y * s; y = ny; z = nz; };
    const std::string& T = j.type;
    if (T == "revolute") rotZ(q[0]);
    else if (T == "prismatic") o = o + z * q[0];
    else if (T == "cylindrical") { o = o + z * q[1]; rotZ(q[0]); }
    else if (T == "spherical") { rotZ(q[0]); rotY(q[1]); rotX(q[2]); }
    else if (T == "universal") { rotX(q[0]); rotY(q[1]); }
    else if (T == "planar") { o = o + a.x * q[0] + a.y * q[1]; rotZ(q[2]); }
    else if (T == "free") { o = o + a.x * q[0] + a.y * q[1] + a.z * q[2]; rotZ(q[3]); rotY(q[4]); rotX(q[5]); }
    solver::Block blk;
    blk.name = j.name;
    blk.declaredIn = declaredIn("");
    V3 dp = b.o - o, dx = b.x - x, dy = b.y - y;
    for (auto v : {dp.x, dp.y, dp.z, dx.x, dx.y, dx.z, dy.x, dy.y, dy.z}) blk.rows.push_back(v.id);
    blk.nominal = 6;
    sys_.blocks.push_back(blk);
    for (size_t i = 0; i < bj.vars.size(); ++i) {
        solver::Block pin;
        pin.name = "(pose of joint " + prefix_ + (vars->at(i).suffix.empty() ? j.name : j.name + "." + vars->at(i).suffix) + ")";
        pin.declaredIn = blk.declaredIn;
        pin.internal = true;
        pin.posePin = true;
        pin.pinnedByParent = pinnedByParent_;
        pin.rows = {(sys_.var(bj.vars[i]) - sys_.unknowns[size_t(bj.vars[i])].value).id};
        pin.nominal = 1;
        sys_.blocks.push_back(pin);
        bj.pins.push_back(int(sys_.blocks.size()) - 1);
    }
    joints_.push_back(std::move(bj));
}

std::vector<const BuiltJoint*> ComponentSystem::allJoints() const {
    std::vector<const BuiltJoint*> out;
    for (auto& j : joints_) out.push_back(&j);
    for (auto& name : childOrder_)
        if (auto* c = child(name))
            for (auto* j : c->allJoints()) out.push_back(j);
    return out;
}

std::map<std::string, double> ComponentSystem::jointValues() const {
    std::map<std::string, double> out;
    for (auto* j : allJoints())
        for (size_t i = 0; i < j->vars.size(); ++i) out[j->path(i)] = sys_.unknowns[size_t(j->vars[i])].value;
    return out;
}

bool ComponentSystem::setJointValue(const std::string& path, double value) {
    for (auto* j : allJoints())
        for (size_t i = 0; i < j->vars.size(); ++i)
            if (j->path(i) == path) {
                sys_.blocks[size_t(j->pins[i])].rows = {(sys_.var(j->vars[i]) - value).id};
                return true;
            }
    return false;
}

solver::SolveResult ComponentSystem::moveToPose(const std::map<std::string, double>& target, double maxStepAngle,
                                                double maxStepLength) {
    auto from = jointValues();
    int steps = 1;
    std::map<std::string, bool> isAngle;
    for (auto* j : allJoints()) {
        const auto* vs = jointVariables(j->decl.type);
        for (size_t i = 0; i < j->vars.size(); ++i) isAngle[j->path(i)] = vs && (*vs)[i].angle;
    }
    for (auto& [k, v] : target) {
        auto it = from.find(k);
        if (it == from.end()) continue;
        double d = std::fabs(v - it->second) / (isAngle[k] ? maxStepAngle : maxStepLength);
        steps = std::max(steps, int(std::ceil(d)));
    }
    solver::SolveResult r;
    r.converged = true;
    solver::SolveOptions opt;
    opt.freezeDimensions = true;
    // [PERF-6, MOT-5] Posing moves placements and joints: sketch geometry (in each Component's own
    // frame) and curve parameters keep their values too. A step that cannot converge so (a sketch
    // tied to a moving part) is retried with them free.
    solver::SolveOptions held = opt;
    held.frozen.assign(sys_.unknowns.size(), 0);
    for (size_t i = 0; i < sys_.unknowns.size(); ++i) {
        auto role = sys_.unknowns[i].role;
        held.frozen[i] = role == solver::UnknownRole::Geometry || role == solver::UnknownRole::Aux;
    }
    // [MOT-5] Steps that cannot converge are split in half and retried (to 1/256 of a step): a
    // large mechanism turned by a few degrees moves its far parts by a lot, and one Newton solve
    // from the old placements may not reach it (a straight-line guess for a rotation misses by
    // lever x angle^2 / 2). The split steps are the intermediate poses a caller would otherwise
    // have to make by hand.
    auto attempt = [&](double f) {
        for (auto& [k, v] : target)
            if (auto it = from.find(k); it != from.end()) setJointValue(k, it->second + (v - it->second) * f);
        // The joint unknowns jump to their pins; placements follow from there.
        for (auto* j : allJoints())
            for (size_t i = 0; i < j->vars.size(); ++i)
                if (auto it = target.find(j->path(i)); it != target.end() && from.count(j->path(i)))
                    sys_.unknowns[size_t(j->vars[i])].value = from[j->path(i)] + (it->second - from[j->path(i)]) * f;
        // Intermediate steps only need to stay near the path; the last one is solved fully.
        const double tolerance = f < 1.0 ? 1e-6 : opt.tolerance;
        const auto start = sys_.values();
        held.tolerance = tolerance;
        solver::SolveResult rr = sys_.solve(sys_.allBlocks(), held);
        if (!rr.converged) {
            solver::profile::add(solver::profile::PoseGeometryFreed);
            sys_.setValues(start);
            solver::SolveOptions free = opt;
            free.tolerance = tolerance;
            rr = sys_.solve(sys_.allBlocks(), free);
        }
        if (!rr.converged) sys_.setValues(start);
        return rr;
    };
    const double step = 1.0 / steps, smallest = step / 256;
    double done = 0.0, size = step;
    while (done < 1.0) {
        double f = std::min(1.0, done + size);
        if (1.0 - f < 1e-12) f = 1.0;
        const auto before = sys_.values();
        r = attempt(f);
        if (r.converged) {
            done = f;
            size = std::min(step, size * 2);   // back to full steps after a hard stretch
            continue;
        }
        if (size <= smallest) return r;
        sys_.setValues(before);
        size /= 2;
    }
    return r;
}

Var ComponentSystem::definitionVar(const std::string& name) const {
    if (auto it = definitionCache_.find(name); it != definitionCache_.end()) return it->second;
    if (definitionInProgress_.count(name))
        throw reject("cycle", "the definition of `" + name + "` depends on itself", "break the cycle of `:=` definitions",
                     "expressions", {name});
    definitionInProgress_.insert(name);
    auto& [rhs, scopeName] = definitions_.at(name);
    auto self = const_cast<ComponentSystem*>(this);
    Scope scope{*self, scopeName, true};
    expr::EvalContext<Var> ctx;
    ctx.constant = [&](double v) { return self->sys_.constant(v); };
    ctx.toDouble = [&](const Var& v) { return self->sys_.graph.valueOf(v.id, self->sys_.values()); };
    ctx.lookup = [&](const std::string& n) -> std::optional<expr::Value<Var>> {
        auto r = scope.resolve(n);
        if (!r) return std::nullopt;
        expr::Value<Var> v;
        v.kind = r->kind;
        for (size_t i = 0; i < r->vars.size() && i < 4; ++i) v.v[i] = r->vars[i];
        return v;
    };
    Var result;
    try {
        result = expr::evaluate(rhs, ctx).v[0];
    } catch (const expr::EvalError& e) {
        throw reject("invalid_expression", "definition of `" + name + "`: " + e.what(), {}, "expressions");
    }
    definitionInProgress_.erase(name);
    definitionCache_[name] = result;
    return result;
}

std::pair<Var, Var> ComponentSystem::expressionCurvePoint(const std::string& sketch, const SketchEntity& e, int which,
                                                          Var t) {
    // which: -1 start, -2 end, otherwise use t.
    Scope scope{*this, sketch, true};
    auto evalT = [&](const std::string& text) {
        auto st = parseOrReject(text, "expression curve `" + e.name + "`");
        expr::EvalContext<Var> ctx;
        ctx.constant = [&](double v) { return sys_.constant(v); };
        ctx.toDouble = [&](const Var& v) { return sys_.graph.valueOf(v.id, sys_.values()); };
        ctx.lookup = [&](const std::string& n) -> std::optional<expr::Value<Var>> {
            if (n == "t") { expr::Value<Var> v; v.v[0] = t; return v; }
            auto r = scope.resolve(n);
            if (!r) return std::nullopt;
            expr::Value<Var> v;
            v.kind = r->kind;
            for (size_t i = 0; i < r->vars.size() && i < 4; ++i) v.v[i] = r->vars[i];
            return v;
        };
        return expr::evaluate(st.lhs, ctx).v[0];
    };
    if (which == -1) t = evalT(e.tFrom);
    if (which == -2) t = evalT(e.tTo);
    return {evalT(e.xExpr), evalT(e.yExpr)};
}

// ---------------------------------------------------------------------------
// Constraints
// ---------------------------------------------------------------------------

namespace {

struct Curve {
    EntityKind kind;
    std::vector<Var> v;            // entity vars (line 4, circle 3, arc 5, bezier 2n)
    const SketchEntity* entity = nullptr;
    std::string sketch;
};

Var crossV(Var ax, Var ay, Var bx, Var by) { return ax * by - ay * bx; }
Var dotV(Var ax, Var ay, Var bx, Var by) { return ax * bx + ay * by; }

// Signed distance from point (px,py) to the line through l, positive on its left.
Var signedDistance(Var px, Var py, const std::vector<Var>& l) {
    Var dx = l[2] - l[0], dy = l[3] - l[1];
    return crossV(dx, dy, px - l[0], py - l[1]) / ad::sqrt(dx * dx + dy * dy);
}

// Bezier point and derivative by de Casteljau.
void bezierAt(const std::vector<Var>& cp, Var t, Var& x, Var& y, Var& dx, Var& dy) {
    size_t n = cp.size() / 2;
    std::vector<Var> X(n), Y(n);
    for (size_t i = 0; i < n; ++i) { X[i] = cp[2 * i]; Y[i] = cp[2 * i + 1]; }
    Var one = ad::constant(*t.g, 1.0);
    Var s = one - t;
    // derivative: n-1 times the curve of differences
    std::vector<Var> DX(n - 1), DY(n - 1);
    for (size_t i = 0; i + 1 < n; ++i) { DX[i] = X[i + 1] - X[i]; DY[i] = Y[i + 1] - Y[i]; }
    for (size_t level = 1; level < n; ++level)
        for (size_t i = 0; i + level < n; ++i) {
            X[i] = s * X[i] + t * X[i + 1];
            Y[i] = s * Y[i] + t * Y[i + 1];
        }
    for (size_t level = 1; level + 1 < n; ++level)
        for (size_t i = 0; i + level + 1 < n; ++i) {
            DX[i] = s * DX[i] + t * DX[i + 1];
            DY[i] = s * DY[i] + t * DY[i + 1];
        }
    x = X[0];
    y = Y[0];
    dx = DX[0] * double(n - 1);
    dy = DY[0] * double(n - 1);
}

} // namespace

void ComponentSystem::setBranch(int builtIndex, int branch) {
    auto& bc = built_[size_t(builtIndex)];
    bc.branch = branch;
    sys_.blocks[size_t(bc.block)].rows = bc.rowsByBranch[branch];
}

int ComponentSystem::addPin(int unknown, double value) {
    solver::Block b;
    b.name = "(moving " + sys_.unknowns[size_t(unknown)].path + ")";
    b.temporary = true;
    b.rows = {(sys_.var(unknown) - value).id};
    b.nominal = 1;
    sys_.blocks.push_back(b);
    return int(sys_.blocks.size()) - 1;
}

void ComponentSystem::addConstraint(const Constraint& c, const std::string& sketch, const ResolvedValues& stored,
                                    const BuildOptions& opt) {
    Scope scope{*this, sketch, true};
    const std::string where = sketch.empty() ? "" : " in sketch `" + sketch + "`";
    auto fail = [&](const std::string& msg, const std::string& hint = {}) -> Rejection {
        auto r = reject("invalid_constraint", "constraint `" + c.name + "`" + where + ": " + msg, hint,
                        "constraints", {c.name});
        r.problem.component = comp_.qualifiedName;
        return r;
    };
    auto resolveRef = [&](const std::string& ref) -> Ref {
        std::string why;
        auto r = scope.resolve(ref, &why);
        if (!r) {
            std::string m = "unknown reference `" + ref + "`";
            if (!why.empty()) m += "; " + why;
            else {
                auto sug = expr::suggestNames(ref, scope.names());
                if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
            }
            throw fail(m);
        }
        return *r;
    };
    auto pointRef = [&](const std::string& ref) {
        Ref r = resolveRef(ref);
        if (r.kind != ValueKind::Point)
            throw fail("`" + ref + "` is a " + expr::kindName(r.kind) + ", but a point is needed here",
                       r.kind == ValueKind::Line ? "use `" + ref + ".start` or `" + ref + ".end`"
                       : r.kind == ValueKind::Circle ? "use `" + ref + ".centre`"
                                                     : std::string());
        return r;
    };
    auto curveRef = [&](const std::string& ref) -> Curve {
        if (sketch.empty()) throw fail("curve references are only valid inside a sketch");
        if (ref == "x_axis" || ref == "y_axis") {
            Ref r = resolveRef(ref);
            return Curve{EntityKind::Line, r.vars, nullptr, sketch};
        }
        auto eit = entities_[sketch].find(ref);
        if (eit == entities_[sketch].end()) {
            Ref r = resolveRef(ref); // throws with suggestions
            if (r.kind == ValueKind::Line) return Curve{EntityKind::Line, r.vars, nullptr, sketch};  // e.g. a rectangle's side
            throw fail("`" + ref + "` is not a curve");
        }
        if (eit->second.entity->kind == EntityKind::Rectangle)
            throw fail("`" + ref + "` is a rectangle; name one of its sides: `" + ref + ".bottom`, `.right`, `.top` or `.left`");
        Curve cv{eit->second.entity->kind, {}, eit->second.entity, sketch};
        for (int i : eit->second.idx) cv.v.push_back(sys_.var(i));
        if (cv.kind == EntityKind::Point) throw fail("`" + ref + "` is a point, but a curve is needed here");
        return cv;
    };
    // A rectangle by name in this sketch, or "sketch.rect" in another one (sketch coordinates).
    auto rectVars = [&](const std::string& ref) -> std::optional<std::vector<Var>> {
        std::string sk = sketch, en = ref;
        if (auto d = ref.find('.'); d != std::string::npos) { sk = ref.substr(0, d); en = ref.substr(d + 1); }
        auto sit = entities_.find(sk);
        if (sit == entities_.end()) return std::nullopt;
        auto eit = sit->second.find(en);
        if (eit == sit->second.end() || eit->second.entity->kind != EntityKind::Rectangle) return std::nullopt;
        std::vector<Var> v;
        for (int i : eit->second.idx) v.push_back(sys_.var(i));
        return v;
    };
    auto lineRef = [&](const std::string& ref) {
        Ref r = resolveRef(ref);
        if (r.kind != ValueKind::Line) throw fail("`" + ref + "` is a " + std::string(expr::kindName(r.kind)) + ", but a line is needed");
        return r;
    };
    auto circleRef = [&](const std::string& ref) {
        Ref r = resolveRef(ref);
        if (r.kind != ValueKind::Circle)
            throw fail("`" + ref + "` is a " + std::string(expr::kindName(r.kind)) + ", but a circle or arc is needed");
        return r;
    };
    auto valueVar = [&](Dim expected, const char* what) -> Var {
        if (c.value.empty()) throw fail(std::string("needs a value (") + what + ")");
        auto st = parseOrReject(c.value, "constraint `" + c.name + "`");
        if (st.kind != expr::Statement::Kind::Expression) throw fail("the value must be an expression, not an equation");
        ScopeTable table;
        Scope typing{*this, sketch, false};
        table.scope = &typing;
        auto chk = expr::typeCheck(st, table, expr::Phase::Solve);
        if (!chk.ok()) throw fail(chk.error);
        if (chk.type->dim != expected)
            throw fail(std::string("the ") + what + " must be in " + expr::dimName(expected) + ", but `" + c.value +
                       "` is " + expr::dimName(chk.type->dim));
        for (auto& w : chk.warnings) warnings_.push_back("constraint `" + c.name + "`: " + w);
        expr::EvalContext<Var> ctx;
        ctx.constant = [&](double v) { return sys_.constant(v); };
        ctx.toDouble = [&](const Var& v) { return sys_.graph.valueOf(v.id, sys_.values()); };
        ctx.lookup = [&](const std::string& n) -> std::optional<expr::Value<Var>> {
            auto r = scope.resolve(n);
            if (!r) return std::nullopt;
            expr::Value<Var> v;
            v.kind = r->kind;
            for (size_t i = 0; i < r->vars.size() && i < 4; ++i) v.v[i] = r->vars[i];
            return v;
        };
        return expr::evaluate(st.lhs, ctx).v[0];
    };
    auto needRefs = [&](size_t n) {
        if (c.refs.size() != n)
            throw fail("`" + c.type + "` takes " + std::to_string(n) + " reference" + (n == 1 ? "" : "s") + ", got " +
                       std::to_string(c.refs.size()));
    };
    auto auxUnknown = [&](const std::string& suffix, double start) {
        std::string local = (sketch.empty() ? "" : sketch + ".") + c.name + "." + suffix;
        solver::Unknown u = makeUnknown(local, c.name, solver::UnknownRole::Aux, start);
        int idx = sys_.addUnknown(u);
        index_[local] = idx;
        return idx;
    };

    BuiltConstraint bc;
    bc.name = c.name;
    bc.sketch = sketch;
    int nominalOverride = -1;
    solver::Block block;
    block.name = c.name;
    block.declaredIn = declaredIn(sketch);
    std::vector<int> rows0, rows1;
    int aux = 0;
    std::vector<std::pair<int, int>> merges;

    auto x = [](const Ref& r, int i) { return r.vars[size_t(i)]; };

    // Curve evaluation with an auxiliary parameter.
    auto curveAt = [&](const Curve& cv, Var t, Var& px, Var& py, Var& dx, Var& dy) {
        switch (cv.kind) {
        case EntityKind::Line:
            dx = cv.v[2] - cv.v[0];
            dy = cv.v[3] - cv.v[1];
            px = cv.v[0] + t * dx;
            py = cv.v[1] + t * dy;
            break;
        case EntityKind::Circle:
        case EntityKind::Arc:
            px = cv.v[0] + cv.v[2] * ad::cos(t);
            py = cv.v[1] + cv.v[2] * ad::sin(t);
            dx = -(cv.v[2] * ad::sin(t));
            dy = cv.v[2] * ad::cos(t);
            break;
        case EntityKind::Bezier: bezierAt(cv.v, t, px, py, dx, dy); break;
        case EntityKind::ExpressionCurve: {
            auto p = expressionCurvePoint(cv.sketch, *cv.entity, 0, t);
            px = p.first;
            py = p.second;
            // derivative by a tiny central difference in the graph is not exact; use a second sample
            double h = 1e-6;
            auto q = expressionCurvePoint(cv.sketch, *cv.entity, 0, t + h);
            dx = (q.first - p.first) / h;
            dy = (q.second - p.second) / h;
            break;
        }
        default: break;
        }
    };
    // Parameter of the point on a curve nearest to (qx, qy), at the start values.
    auto nearestParam = [&](const Curve& cv, double qx, double qy, double* bestDist = nullptr) {
        auto xv = sys_.values();
        auto val = [&](Var v) { return sys_.graph.valueOf(v.id, xv); };
        double best = 1e300, bestT = 0;
        int samples = cv.kind == EntityKind::Line ? 0 : 128;
        if (cv.kind == EntityKind::Line) {
            double x1 = val(cv.v[0]), y1 = val(cv.v[1]), x2 = val(cv.v[2]), y2 = val(cv.v[3]);
            double dx = x2 - x1, dy = y2 - y1, L = dx * dx + dy * dy;
            bestT = L > 0 ? ((qx - x1) * dx + (qy - y1) * dy) / L : 0;
            double px = x1 + bestT * dx, py = y1 + bestT * dy;
            best = std::hypot(px - qx, py - qy);
        } else if (cv.kind == EntityKind::Circle || cv.kind == EntityKind::Arc) {
            double cx = val(cv.v[0]), cy = val(cv.v[1]), r = val(cv.v[2]);
            bestT = std::atan2(qy - cy, qx - cx);
            best = std::fabs(std::hypot(qx - cx, qy - cy) - r);
        } else {
            for (int i = 0; i <= samples; ++i) {
                double t = double(i) / samples;
                Var px, py, dx, dy;
                curveAt(cv, sys_.constant(t), px, py, dx, dy);
                double d = std::hypot(val(px) - qx, val(py) - qy);
                if (d < best) { best = d; bestT = t; }
            }
        }
        if (bestDist) *bestDist = best;
        return bestT;
    };

    const std::string& T = c.type;
    if (T == "equation") {
        auto st = parseOrReject(c.value, "constraint `" + c.name + "`");
        if (st.kind == expr::Statement::Kind::Definition) {
            if (!comp_.dimension(st.defined))
                throw fail("`" + st.defined + "` must be a dimension of this Component to be defined with `:=`");
            // Definitions are substitutions, not rows. Type-check the right side.
            ScopeTable table;
            Scope typing{*this, sketch, false};
            table.scope = &typing;
            auto chk = expr::typeCheck(st, table, expr::Phase::Solve);
            if (!chk.ok()) throw fail(chk.error);
            definitionVar(st.defined);
            return; // removes no DOF, adds no block
        }
        if (st.kind != expr::Statement::Kind::Equation)
            throw fail("an equation needs `=` (or `:=` for a one-way definition)", "write e.g. `a + b = 100mm`");
        ScopeTable table;
        Scope typing{*this, sketch, false};
        table.scope = &typing;
        auto chk = expr::typeCheck(st, table, expr::Phase::Solve);
        if (!chk.ok()) throw fail(chk.error);
        if (!chk.type->solved) throw fail("the equation does not involve any dimension or sketch geometry");
        for (auto& w : chk.warnings) warnings_.push_back("constraint `" + c.name + "`: " + w);
        // Plain equality of two unknowns: one shared unknown, bit-identical [DIM-4].
        if (st.lhs->kind == expr::NodeKind::Name && st.rhs->kind == expr::NodeKind::Name) {
            auto a = scope.resolve(st.lhs->name), b = scope.resolve(st.rhs->name);
            if (a && b && a->unknown >= 0 && b->unknown >= 0 && a->unknown != b->unknown) {
                merges.push_back({a->unknown, b->unknown});
            }
        }
        if (merges.empty()) {
            expr::EvalContext<Var> ctx;
            ctx.constant = [&](double v) { return sys_.constant(v); };
            ctx.toDouble = [&](const Var& v) { return sys_.graph.valueOf(v.id, sys_.values()); };
            ctx.lookup = [&](const std::string& n) -> std::optional<expr::Value<Var>> {
                auto r = scope.resolve(n);
                if (!r) return std::nullopt;
                expr::Value<Var> v;
                v.kind = r->kind;
                for (size_t i = 0; i < r->vars.size() && i < 4; ++i) v.v[i] = r->vars[i];
                return v;
            };
            try {
                Var l = expr::evaluate(st.lhs, ctx).v[0];
                Var r = expr::evaluate(st.rhs, ctx).v[0];
                rows0 = {(l - r).id};
            } catch (const expr::EvalError& e) {
                throw fail(e.what());
            }
        }
    } else if (T.rfind("mate_", 0) == 0) {
        if (!sketch.empty()) throw fail("mates are Component-level constraints; add them without sketch(...)");
        addMate(c, bc, rows0, rows1, nominalOverride);
    } else if (sketch.empty()) {
        throw fail("`" + T + "` is a sketch constraint; add it with sketch(\"<sketch name>\", " + T + "(...))",
                   "Component-level constraints are equations and mates (mate_fixed, mate_coaxial, ...)");
    } else if (T == "coincident") {
        needRefs(2);
        Ref a = resolveRef(c.refs[0]), b = resolveRef(c.refs[1]);
        if (a.kind != ValueKind::Point || b.kind != ValueKind::Point) {
            std::string curve = a.kind != ValueKind::Point ? c.refs[0] : c.refs[1];
            throw fail("`coincident` joins two points, but `" + curve + "` is a curve",
                       "use point_on_curve to put a point on a curve");
        }
        // Coincidence is two coordinate equations, never "distance = 0" [DIAG-6].
        rows0 = {(x(a, 0) - x(b, 0)).id, (x(a, 1) - x(b, 1)).id};
    } else if (T == "point_on_curve") {
        needRefs(2);
        Ref p = pointRef(c.refs[0]);
        Curve cv = curveRef(c.refs[1]);
        if (cv.kind == EntityKind::Line) {
            rows0 = {signedDistance(x(p, 0), x(p, 1), cv.v).id};
        } else if (cv.kind == EntityKind::Circle || cv.kind == EntityKind::Arc) {
            Var dx = x(p, 0) - cv.v[0], dy = x(p, 1) - cv.v[1];
            rows0 = {(ad::sqrt(dx * dx + dy * dy) - cv.v[2]).id};
        } else {
            auto xv = sys_.values();
            double qx = sys_.graph.valueOf(x(p, 0).id, xv), qy = sys_.graph.valueOf(x(p, 1).id, xv);
            int t = auxUnknown("t", nearestParam(cv, qx, qy));
            aux = 1;
            Var px, py, dx, dy;
            curveAt(cv, sys_.var(t), px, py, dx, dy);
            rows0 = {(px - x(p, 0)).id, (py - x(p, 1)).id};
        }
    } else if (T == "horizontal" || T == "vertical") {
        int k = T == "horizontal" ? 1 : 0;
        if (c.refs.size() == 1) {
            Ref l = lineRef(c.refs[0]);
            rows0 = {(x(l, 2 + k) - x(l, k)).id};
        } else {
            needRefs(2);
            Ref a = pointRef(c.refs[0]), b = pointRef(c.refs[1]);
            rows0 = {(x(b, k) - x(a, k)).id};
        }
    } else if (T == "parallel" || T == "perpendicular") {
        needRefs(2);
        Ref a = lineRef(c.refs[0]), b = lineRef(c.refs[1]);
        Var ax = x(a, 2) - x(a, 0), ay = x(a, 3) - x(a, 1), bx = x(b, 2) - x(b, 0), by = x(b, 3) - x(b, 1);
        Var norm = ad::sqrt((ax * ax + ay * ay) * (bx * bx + by * by));
        rows0 = {((T == "parallel" ? crossV(ax, ay, bx, by) : dotV(ax, ay, bx, by)) / norm).id};
    } else if (T == "tangent") {
        needRefs(2);
        Curve a = curveRef(c.refs[0]), b = curveRef(c.refs[1]);
        auto round = [](EntityKind k) { return k == EntityKind::Circle || k == EntityKind::Arc; };
        if (a.kind == EntityKind::Line && b.kind == EntityKind::Line)
            throw fail("two lines cannot be tangent", "use parallel or a coincident end point");
        if ((a.kind == EntityKind::Line && round(b.kind)) || (round(a.kind) && b.kind == EntityKind::Line)) {
            const Curve& line = a.kind == EntityKind::Line ? a : b;
            const Curve& circ = a.kind == EntityKind::Line ? b : a;
            Var sd = signedDistance(circ.v[0], circ.v[1], line.v);
            rows0 = {(sd - circ.v[2]).id};
            rows1 = {(sd + circ.v[2]).id};
            bc.indicator = sd.id;
            std::string ln = line.entity ? line.entity->name : "the axis";
            bc.branchText[0] = "the centre of `" + circ.entity->name + "` lies on the left of `" + ln + "` (seen along its direction)";
            bc.branchText[1] = "the centre of `" + circ.entity->name + "` lies on the right of `" + ln + "` (seen along its direction)";
        } else if (round(a.kind) && round(b.kind)) {
            Var dx = b.v[0] - a.v[0], dy = b.v[1] - a.v[1];
            Var d = ad::sqrt(dx * dx + dy * dy);
            auto xv = sys_.values();
            double ra = sys_.graph.valueOf(a.v[2].id, xv), rb = sys_.graph.valueOf(b.v[2].id, xv);
            rows0 = {(d - (a.v[2] + b.v[2])).id};
            rows1 = {(ra >= rb ? d - (a.v[2] - b.v[2]) : d - (b.v[2] - a.v[2])).id};
            bc.indicator = (ad::abs(d - ad::abs(a.v[2] - b.v[2])) - ad::abs(d - (a.v[2] + b.v[2]))).id;
            bc.branchText[0] = "external: `" + a.entity->name + "` and `" + b.entity->name + "` touch from outside";
            bc.branchText[1] = "internal: one of `" + a.entity->name + "` and `" + b.entity->name + "` lies inside the other";
            bc.branchName[0] = "external";
            bc.branchName[1] = "internal";
        } else {
            // General curves: a common point with parallel tangents, with the direction as branch.
            auto xv = sys_.values();
            // nearest pair by sampling a's parameter and projecting onto b
            double bestD = 1e300, bestTa = 0, bestTb = 0;
            for (int i = 0; i <= 64; ++i) {
                double ta = a.kind == EntityKind::Line ? double(i) / 64.0 : (round(a.kind) ? 2 * std::numbers::pi * i / 64.0 : double(i) / 64.0);
                Var px, py, dx, dy;
                curveAt(a, sys_.constant(ta), px, py, dx, dy);
                double d = 0;
                double tb = nearestParam(b, sys_.graph.valueOf(px.id, xv), sys_.graph.valueOf(py.id, xv), &d);
                if (d < bestD) { bestD = d; bestTa = ta; bestTb = tb; }
            }
            int ta = auxUnknown("t1", bestTa), tb = auxUnknown("t2", bestTb);
            aux = 2;
            Var ax, ay, adx, ady, bx, by, bdx, bdy;
            curveAt(a, sys_.var(ta), ax, ay, adx, ady);
            curveAt(b, sys_.var(tb), bx, by, bdx, bdy);
            Var cr = crossV(adx, ady, bdx, bdy), dt = dotV(adx, ady, bdx, bdy);
            rows0 = {(ax - bx).id, (ay - by).id, ad::atan2(cr, dt).id};
            rows1 = {(ax - bx).id, (ay - by).id, ad::atan2(-cr, -dt).id};
            bc.indicator = dt.id;
            auto dirWord = [&](bool same) {
                if (round(b.kind)) return std::string(same ? "counter-clockwise" : "clockwise") + " along `" + b.entity->name + "`";
                return std::string(same ? "in the same direction as" : "in the opposite direction to") + " `" + b.entity->name + "`";
            };
            bc.branchText[0] = "`" + a.entity->name + "` runs " + dirWord(true) + " at the tangent point";
            bc.branchText[1] = "`" + a.entity->name + "` runs " + dirWord(false) + " at the tangent point";
        }
    } else if (T == "equal") {
        needRefs(2);
        Ref a = resolveRef(c.refs[0]), b = resolveRef(c.refs[1]);
        auto lengthOf = [&](const Ref& r) {
            Var dx = x(r, 2) - x(r, 0), dy = x(r, 3) - x(r, 1);
            return ad::sqrt(dx * dx + dy * dy);
        };
        if (a.kind == ValueKind::Line && b.kind == ValueKind::Line) rows0 = {(lengthOf(a) - lengthOf(b)).id};
        else if (a.kind == ValueKind::Circle && b.kind == ValueKind::Circle) {
            int ia = unknownIndex(sketch + "." + c.refs[0] + ".radius"), ib = unknownIndex(sketch + "." + c.refs[1] + ".radius");
            merges.push_back({ia, ib});   // equal radii are one unknown [DIM-4]
        } else throw fail("`equal` relates two lines (lengths) or two circles/arcs (radii)");
    } else if (T == "symmetric") {
        needRefs(3);
        Ref p = pointRef(c.refs[0]), q = pointRef(c.refs[1]);
        Ref about = resolveRef(c.refs[2]);
        if (about.kind == ValueKind::Point) {
            rows0 = {((x(p, 0) + x(q, 0)) * 0.5 - x(about, 0)).id, ((x(p, 1) + x(q, 1)) * 0.5 - x(about, 1)).id};
        } else if (about.kind == ValueKind::Line) {
            Var mx = (x(p, 0) + x(q, 0)) * 0.5, my = (x(p, 1) + x(q, 1)) * 0.5;
            Var dx = x(about, 2) - x(about, 0), dy = x(about, 3) - x(about, 1);
            Var len = ad::sqrt(dx * dx + dy * dy);
            rows0 = {signedDistance(mx, my, about.vars).id,
                     (dotV(x(q, 0) - x(p, 0), x(q, 1) - x(p, 1), dx, dy) / len).id};
        } else throw fail("`symmetric` is about a point or a line");
    } else if (T == "midpoint") {
        needRefs(2);
        Ref p = pointRef(c.refs[0]);
        Ref l = lineRef(c.refs[1]);
        rows0 = {(x(p, 0) - (x(l, 0) + x(l, 2)) * 0.5).id, (x(p, 1) - (x(l, 1) + x(l, 3)) * 0.5).id};
    } else if (T == "concentric") {
        needRefs(2);
        Ref a = circleRef(c.refs[0]), b = circleRef(c.refs[1]);
        rows0 = {(x(a, 0) - x(b, 0)).id, (x(a, 1) - x(b, 1)).id};
    } else if (T == "distance") {
        needRefs(2);
        Ref a = resolveRef(c.refs[0]), b = resolveRef(c.refs[1]);
        Var v = valueVar(kLength, "distance");
        if (sys_.graph.isConstant(v.id) && sys_.graph.constantValue(v.id) <= 0.0)
            throw fail("a distance must be positive; a distance of zero has no useful derivative and makes DOF counts "
                       "wrong",
                       "use coincident (two points) or point_on_curve (point on a line) instead");
        if (a.kind == ValueKind::Point && b.kind == ValueKind::Point) {
            Var dx = x(b, 0) - x(a, 0), dy = x(b, 1) - x(a, 1);
            rows0 = {(ad::sqrt(dx * dx + dy * dy) - v).id};
        } else if ((a.kind == ValueKind::Point && b.kind == ValueKind::Line) ||
                   (a.kind == ValueKind::Line && b.kind == ValueKind::Point)) {
            const Ref& p = a.kind == ValueKind::Point ? a : b;
            const Ref& l = a.kind == ValueKind::Point ? b : a;
            const std::string& ln = a.kind == ValueKind::Point ? c.refs[1] : c.refs[0];
            const std::string& pn = a.kind == ValueKind::Point ? c.refs[0] : c.refs[1];
            Var sd = signedDistance(x(p, 0), x(p, 1), l.vars);
            rows0 = {(sd - v).id};
            rows1 = {(sd + v).id};
            bc.indicator = sd.id;
            bc.branchText[0] = "`" + pn + "` lies on the left of `" + ln + "` (seen along its direction)";
            bc.branchText[1] = "`" + pn + "` lies on the right of `" + ln + "` (seen along its direction)";
            bc.branchName[0] = "positive";
            bc.branchName[1] = "negative";
        } else if (a.kind == ValueKind::Line && b.kind == ValueKind::Line) {
            Var sd = signedDistance(x(b, 0), x(b, 1), a.vars);
            rows0 = {(sd - v).id};
            rows1 = {(sd + v).id};
            bc.indicator = sd.id;
            bc.branchText[0] = "`" + c.refs[1] + "` lies on the left of `" + c.refs[0] + "`";
            bc.branchText[1] = "`" + c.refs[1] + "` lies on the right of `" + c.refs[0] + "`";
            bc.branchName[0] = "positive";
            bc.branchName[1] = "negative";
        } else throw fail("`distance` measures between points, a point and a line, or two lines");
    } else if (T == "angle") {
        needRefs(2);
        Ref a = lineRef(c.refs[0]), b = lineRef(c.refs[1]);
        Var v = valueVar(kAngle, "angle");
        Var ax = x(a, 2) - x(a, 0), ay = x(a, 3) - x(a, 1), bx = x(b, 2) - x(b, 0), by = x(b, 3) - x(b, 1);
        // angle from a to b, counter-clockwise; residual wrapped to (-pi, pi]
        Var ang = ad::atan2(crossV(ax, ay, bx, by), dotV(ax, ay, bx, by));
        Var d = ang - v;
        rows0 = {ad::atan2(ad::sin(d), ad::cos(d)).id};
    } else if (T == "radius" || T == "diameter") {
        needRefs(1);
        Ref r = circleRef(c.refs[0]);
        Var v = valueVar(kLength, T.c_str());
        if (sys_.graph.isConstant(v.id) && sys_.graph.constantValue(v.id) <= 0.0) throw fail("the " + T + " must be positive");
        rows0 = {(x(r, 2) * (T == "radius" ? 1.0 : 2.0) - v).id};
    } else if (T == "offset" && rectVars(c.refs[0]) && rectVars(c.refs[1])) {
        // Two rectangles: b is a grown by the value on every side (negative shrinks) [4 DOF].
        auto ra = *rectVars(c.refs[0]), rb = *rectVars(c.refs[1]);
        Var v = valueVar(kLength, "offset");
        rows0 = {(rb[0] - (ra[0] - v)).id, (rb[1] - (ra[1] - v)).id, (rb[2] - (ra[2] + v)).id, (rb[3] - (ra[3] + v)).id};
    } else if (T == "offset") {
        needRefs(2);
        Ref a = resolveRef(c.refs[0]), b = resolveRef(c.refs[1]);
        Var v = valueVar(kLength, "offset");
        if (a.kind == ValueKind::Line && b.kind == ValueKind::Line) {
            Var ax = x(a, 2) - x(a, 0), ay = x(a, 3) - x(a, 1), bx = x(b, 2) - x(b, 0), by = x(b, 3) - x(b, 1);
            Var norm = ad::sqrt((ax * ax + ay * ay) * (bx * bx + by * by));
            rows0 = {(crossV(ax, ay, bx, by) / norm).id, (signedDistance(x(b, 0), x(b, 1), a.vars) - v).id};
        } else if (a.kind == ValueKind::Circle && b.kind == ValueKind::Circle) {
            rows0 = {(x(a, 0) - x(b, 0)).id, (x(a, 1) - x(b, 1)).id, (x(b, 2) - x(a, 2) - v).id};
        } else throw fail("`offset` relates two lines or two circles/arcs; the value is signed (positive: to the left "
                          "of a line, outward for a circle)");
    } else {
        static const std::vector<std::string> known = {
            "coincident", "point_on_curve", "horizontal", "vertical", "parallel", "perpendicular", "tangent",
            "equal", "symmetric", "midpoint", "concentric", "distance", "angle", "radius", "diameter", "offset",
            "equation"};
        std::string m = "unknown constraint type `" + T + "`";
        auto sug = expr::suggestNames(T, known);
        if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
        throw fail(m);
    }

    if (bc.startBranch) rows1 = rows0;   // both branches satisfy the same rows; the start decides
    bc.rowsByBranch[0] = rows0;
    bc.rowsByBranch[1] = rows1;
    bc.branchCount = rows1.empty() ? 1 : 2;
    bool forced = false;
    if (bc.branchCount == 2) {
        if (auto f = opt.forcedBranch.find(c.name); f != opt.forcedBranch.end()) {
            bc.branch = f->second;
            forced = true;
        } else {
            bc.branch = valueOf(Var{&sys_.graph, bc.indicator}) >= 0 ? 0 : 1;
        }
    }
    block.rows = bc.rowsByBranch[bc.branch];
    block.aux = aux;
    block.merges = merges;
    block.nominal = nominalOverride >= 0 ? nominalOverride : int(block.rows.size() + merges.size()) - aux;
    sys_.blocks.push_back(block);
    bc.block = int(sys_.blocks.size()) - 1;
    built_.push_back(bc);
    // [START-4] A mate being added may turn its moving instance so that the
    // local solver starts on the requested (or nearest) branch.
    if ((opt.alignStartFor == c.name || (forced && bc.startBranch)) && mateAlign_.count(c.name))
        alignStart(c.name, forced || bc.branchCount == 2 ? bc.branch : 0);
}

// ---------------------------------------------------------------------------
// Mates [CON-2, MATE-*]
// ---------------------------------------------------------------------------

void ComponentSystem::addMate(const Constraint& c, BuiltConstraint& bc, std::vector<int>& rows0,
                              std::vector<int>& rows1, int& nominal) {
    auto fail = [&](const std::string& msg, const std::string& hint = {}) -> Rejection {
        auto r = reject("invalid_constraint", "mate `" + c.name + "` (" + c.type + "): " + msg, hint, "mates", {c.name});
        r.problem.component = comp_.qualifiedName;
        return r;
    };
    auto& ae = anchors();
    const std::string& T = c.type;
    auto anchorRef = [&](size_t i, std::initializer_list<const char*> types) -> SymPlacement {
        if (i >= c.refs.size()) throw fail("needs " + std::to_string(i + 1) + " anchor references");
        SymPlacement p;
        try {
            p = ae.symEvaluate(c.refs[i], "mate `" + c.name + "`");
        } catch (Rejection& r) {
            r.problem.component = comp_.qualifiedName;
            if (std::find(r.problem.members.begin(), r.problem.members.end(), c.name) == r.problem.members.end())
                r.problem.members.push_back(c.name);
            throw;
        }
        for (auto t : types)
            if (p.type == t) return p;
        std::string list;
        for (auto t : types) list += (list.empty() ? "" : " or ") + std::string(t);
        std::string hint;
        const std::string& ref = c.refs[i];
        if (p.type == "frame") {
            for (auto t : types) {
                if (std::string(t) == "point") hint = "use `" + ref + ".origin` for its point";
                if (std::string(t) == "axis") hint = "use `" + ref + ".z` (or .x, .y) for one of its axes";
                if (std::string(t) == "plane") hint = "use `" + ref + ".xy` (or .xz, .yz) for one of its planes";
                if (!hint.empty()) break;
            }
        }
        throw fail("`" + ref + "` is a " + p.type + ", but a " + list + " is needed here", hint);
    };
    auto push = [&](std::vector<int>& rows, Var v) { rows.push_back(v.id); };
    auto vec = [](const V3& v) { return std::vector<Var>{v.x, v.y, v.z}; };
    auto head = [&](size_t i) -> std::string {
        if (i >= c.refs.size()) return {};
        auto d = c.refs[i].find('.');
        std::string h = d == std::string::npos ? c.refs[i] : c.refs[i].substr(0, d);
        return placements_.count(h) ? h : std::string();
    };
    // The instance that moves to satisfy the mate: the first reference's, else the second's.
    std::string moving = head(0);
    bool movingIsFirst = !moving.empty();
    if (moving.empty()) moving = head(1);
    bc.moving = moving;
    auto align = [&](const SymPlacement& a, const SymPlacement& b, bool frame) {
        if (moving.empty()) return;
        const SymPlacement& m = movingIsFirst ? a : b;
        const SymPlacement& t = movingIsFirst ? b : a;
        MateAlign al;
        al.moving = moving;
        al.frame = frame;
        al.mx = vec(m.x); al.my = vec(m.y); al.mz = vec(m.z);
        al.tx = vec(t.x); al.ty = vec(t.y); al.tz = vec(t.z);
        al.pivot = vec(m.o);
        mateAlign_[c.name] = al;
    };
    auto value = [&](expr::Dim d, const char* what) {
        if (c.value.empty()) throw fail(std::string("needs a value (") + what + ")");
        return scalarVar(c.value, d, "mate `" + c.name + "`");
    };
    auto sideBranches = [&](Var indicator, const std::string& same, const std::string& opposite,
                            const std::string& sameName, const std::string& oppositeName) {
        bc.startBranch = true;
        bc.indicator = indicator.id;
        bc.branchText[0] = same;
        bc.branchText[1] = opposite;
        bc.branchName[0] = sameName;
        bc.branchName[1] = oppositeName;
    };
    const std::string a0 = c.refs.size() > 0 ? "`" + c.refs[0] + "`" : "", a1 = c.refs.size() > 1 ? "`" + c.refs[1] + "`" : "";
    // [LNK-1] What each side rides on, for computing links.
    bc.mate = true;
    for (size_t i = 0; i < 2 && i < c.refs.size(); ++i) {
        try {
            bc.rider[i] = riderOf(ae.symEvaluate(c.refs[i], "mate `" + c.name + "`"));
        } catch (const Rejection&) {
        }
    }

    if (T == "mate_fixed" || T == "mate_offset_frame") {
        if (c.refs.size() != 2) throw fail("takes two frames");
        SymPlacement a = anchorRef(0, {"frame"}), b = anchorRef(1, {"frame"});
        if (a.mirrored != b.mirrored) {
            // [MIR-2a] No rigid placement carries a left-handed frame onto a right-handed one; the
            // engine does not flip an axis to make it fit [MIR-2]. The model chooses [MIR-2b].
            const std::string& mir = a.mirrored ? c.refs[0] : c.refs[1];
            const std::string& ord = a.mirrored ? c.refs[1] : c.refs[0];
            throw fail("`" + mir + "` is a mirrored (left-handed) frame and `" + ord + "` an ordinary one: no rigid "
                       "placement makes them coincide, they differ in handedness [MIR-2a]",
                       "either mate with anchors that have no handedness (points, axes, planes: e.g. mate_coincident "
                       "on the origins plus axis and plane mates), or mate it to a mirrored frame: declare "
                       "mirror(" + ord + ", <plane>) as an anchor and use that (guide \"mirroring\")");
        }
        V3 target = b.o;
        if (T == "mate_offset_frame") {
            // value "(dx, dy, dz)" along b's axes
            std::string v = c.value;
            auto l = v.find('('), r = v.rfind(')');
            if (l == std::string::npos || r == std::string::npos || r < l)
                throw fail("the offset must be written \"(dx, dy, dz)\", e.g. \"(10mm, 0mm, height)\"");
            std::vector<std::string> parts;
            int depth = 0;
            std::string cur;
            for (size_t i = l + 1; i < r; ++i) {
                char ch = v[i];
                if (ch == '(') ++depth;
                if (ch == ')') --depth;
                if (ch == ',' && depth == 0) { parts.push_back(cur); cur.clear(); }
                else cur += ch;
            }
            parts.push_back(cur);
            if (parts.size() != 3) throw fail("the offset needs three components (dx, dy, dz)");
            Var d[3];
            for (int i = 0; i < 3; ++i) d[i] = scalarVar(parts[size_t(i)], kLength, "mate `" + c.name + "` offset");
            target = b.o + b.x * d[0] + b.y * d[1] + b.z * d[2];
        }
        V3 dp = a.o - target, dx = a.x - b.x, dy = a.y - b.y;
        for (auto v : {dp.x, dp.y, dp.z, dx.x, dx.y, dx.z, dy.x, dy.y, dy.z}) push(rows0, v);
        nominal = 6;   // 9 rows of rank 6: the frames coincide, with no mirrored solution
        align(a, b, true);
        return;
    }
    if (T == "mate_coincident") {
        if (c.refs.size() != 2) throw fail("takes two points");
        SymPlacement a = anchorRef(0, {"point"}), b = anchorRef(1, {"point"});
        V3 d = a.o - b.o;
        push(rows0, d.x); push(rows0, d.y); push(rows0, d.z);
        return;
    }
    if (T == "mate_plane_coincident") {
        if (c.refs.size() != 2) throw fail("takes two planes");
        SymPlacement a = anchorRef(0, {"plane"}), b = anchorRef(1, {"plane"});
        push(rows0, dot(a.z, b.x)); push(rows0, dot(a.z, b.y)); push(rows0, dot(a.o - b.o, b.z));
        sideBranches(dot(a.z, b.z), "normals point the same way", "normals opposed (the planes face each other)",
                     "same_normal", "facing");
        align(a, b, false);
        return;
    }
    if (T == "mate_coaxial") {
        if (c.refs.size() != 2) throw fail("takes two axes");
        SymPlacement a = anchorRef(0, {"axis"}), b = anchorRef(1, {"axis"});
        V3 d = a.o - b.o;
        push(rows0, dot(a.z, b.x)); push(rows0, dot(a.z, b.y)); push(rows0, dot(d, b.x)); push(rows0, dot(d, b.y));
        sideBranches(dot(a.z, b.z), "the axes point the same way", "the axes point opposite ways", "same_direction",
                     "opposite_direction");
        align(a, b, false);
        return;
    }
    if (T == "mate_parallel") {
        if (c.refs.size() != 2) throw fail("takes two axes or two planes");
        SymPlacement a = anchorRef(0, {"axis", "plane"}), b = anchorRef(1, {"axis", "plane"});
        if (a.type != b.type) throw fail("relates two axes or two planes, not an axis and a plane");
        push(rows0, dot(a.z, b.x)); push(rows0, dot(a.z, b.y));
        sideBranches(dot(a.z, b.z), a.type == "axis" ? "the axes point the same way" : "the normals point the same way",
                     a.type == "axis" ? "the axes point opposite ways" : "the normals are opposed",
                     a.type == "axis" ? "same_direction" : "same_normal",
                     a.type == "axis" ? "opposite_direction" : "opposite_normal");
        align(a, b, false);
        return;
    }
    if (T == "mate_point_on_line") {
        if (c.refs.size() != 2) throw fail("takes a point and an axis");
        SymPlacement p = anchorRef(0, {"point"}), l = anchorRef(1, {"axis"});
        V3 d = p.o - l.o;
        push(rows0, dot(d, l.x)); push(rows0, dot(d, l.y));
        return;
    }
    if (T == "mate_point_on_plane" || T == "mate_distance_point_plane") {
        if (c.refs.size() != 2) throw fail("takes a point and a plane");
        SymPlacement p = anchorRef(0, {"point"}), pl = anchorRef(1, {"plane"});
        Var sd = dot(p.o - pl.o, pl.z);
        if (T == "mate_distance_point_plane") sd = sd - value(kLength, "a signed distance, positive on the normal side");
        push(rows0, sd);
        return;
    }
    if (T == "mate_distance_along_axis") {
        if (c.refs.size() != 3) throw fail("takes two points and an axis");
        SymPlacement p = anchorRef(0, {"point"}), q2 = anchorRef(1, {"point"}), ax = anchorRef(2, {"axis"});
        push(rows0, dot(p.o - q2.o, ax.z) - value(kLength, "a signed distance along the axis"));
        return;
    }
    if (T == "mate_angle_about_axis") {
        if (c.refs.size() != 3) throw fail("takes two directions (axes) and the axis the angle is measured about");
        SymPlacement a = anchorRef(0, {"axis"}), b = anchorRef(1, {"axis"}), k = anchorRef(2, {"axis"});
        V3 u = b.z - k.z * dot(b.z, k.z), v = a.z - k.z * dot(a.z, k.z);
        Var ang = ad::atan2(dot(k.z, cross(u, v)), dot(u, v));
        Var d = ang - value(kAngle, "an angle");
        push(rows0, ad::atan2(ad::sin(d), ad::cos(d)));
        bc.warnings.push_back("if " + a0 + " or " + a1 + " is parallel to the axis, the angle is undefined");
        return;
    }
    if (T == "mate_tangent") {
        if (c.refs.size() != 2) throw fail("takes two surfaces, or a surface and a plane");
        SymPlacement a = anchorRef(0, {"surface", "plane"}), b = anchorRef(1, {"surface", "plane"});
        if (a.type == "plane" && b.type == "plane")
            throw fail("two planes are not tangent; use mate_plane_coincident");
        if (a.type == "plane" || b.type == "plane") {
            const SymPlacement& s = a.type == "plane" ? b : a;
            const SymPlacement& pl = a.type == "plane" ? a : b;
            Var sd = dot(s.o - pl.o, pl.z);
            push(rows0, sd - s.radius);
            push(rows1, sd + s.radius);
            bc.indicator = sd.id;
            bc.branchText[0] = "the " + s.surface + " lies on the normal side of the plane";
            bc.branchText[1] = "the " + s.surface + " lies on the back side of the plane";
            bc.branchName[0] = "positive";
            bc.branchName[1] = "negative";
            return;
        }
        Var d;
        if (a.surface == "cylinder" && b.surface == "cylinder") {
            V3 w = b.o - a.o;
            V3 perp = w - a.z * dot(w, a.z);
            d = ad::sqrt(dot(perp, perp));
            bc.warnings.push_back("cylinder tangency assumes parallel axes; add mate_parallel for them");
        } else if (a.surface == "sphere" && b.surface == "sphere") {
            V3 w = b.o - a.o;
            d = ad::sqrt(dot(w, w));
        } else if (a.surface == "cylinder" || b.surface == "cylinder") {
            const SymPlacement& cyl = a.surface == "cylinder" ? a : b;
            const SymPlacement& sph = a.surface == "cylinder" ? b : a;
            V3 w = sph.o - cyl.o;
            V3 perp = w - cyl.z * dot(w, cyl.z);
            d = ad::sqrt(dot(perp, perp));
        }
        Var sum = a.radius + b.radius, diff = ad::abs(a.radius - b.radius);
        push(rows0, d - sum);
        push(rows1, d - diff);
        bc.indicator = (d - (sum + diff) * 0.5).id;
        bc.branchText[0] = "external: the surfaces touch from outside";
        bc.branchText[1] = "internal: one surface inside the other";
        bc.branchName[0] = "external";
        bc.branchName[1] = "internal";
        return;
    }
    if (T == "mate_symmetric") {
        if (c.refs.size() != 3) throw fail("takes two points, axes or planes and the plane of symmetry");
        SymPlacement a = anchorRef(0, {"point", "axis", "plane"}), b = anchorRef(1, {"point", "axis", "plane"});
        SymPlacement m = anchorRef(2, {"plane"});
        if (a.type != b.type) throw fail("relates two anchors of the same type (two points, two axes or two planes)");
        auto mirP = [&](const V3& p) { return p - m.z * (dot(p - m.o, m.z) * 2.0); };
        auto mirD = [&](const V3& v) { return v - m.z * (dot(v, m.z) * 2.0); };
        V3 o = mirP(a.o);
        if (a.type == "point") {
            V3 d = b.o - o;
            push(rows0, d.x); push(rows0, d.y); push(rows0, d.z);
        } else if (a.type == "axis") {
            V3 x = mirD(a.x), y = mirD(a.y);
            V3 d = b.o - o;
            push(rows0, dot(b.z, x)); push(rows0, dot(b.z, y)); push(rows0, dot(d, x)); push(rows0, dot(d, y));
        } else {
            V3 x = mirD(a.x), y = mirD(a.y), z = mirD(a.z);
            push(rows0, dot(b.z, x)); push(rows0, dot(b.z, y)); push(rows0, dot(b.o - o, z));
        }
        return;
    }
    static const std::vector<std::string> known = {
        "mate_fixed", "mate_offset_frame", "mate_coincident", "mate_plane_coincident", "mate_coaxial",
        "mate_point_on_line", "mate_parallel", "mate_point_on_plane", "mate_distance_point_plane",
        "mate_distance_along_axis", "mate_angle_about_axis", "mate_tangent", "mate_symmetric"};
    std::string m = "unknown mate type `" + T + "`";
    auto sug = expr::suggestNames(T, known);
    if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
    throw fail(m);
}

namespace {
Eigen::Quaterniond rotationBetween(const Eigen::Vector3d& from, const Eigen::Vector3d& to, const Eigen::Vector3d& perp) {
    double d = from.normalized().dot(to.normalized());
    if (d < -1.0 + 1e-12) return Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, perp.normalized()));
    return Eigen::Quaterniond::FromTwoVectors(from, to);
}
} // namespace

void ComponentSystem::alignStart(const std::string& constraint, int branch) {
    const MateAlign& al = mateAlign_.at(constraint);
    const PlacementVars* pv = placement(al.moving);
    if (!pv) return;
    auto v3 = [&](const std::vector<Var>& v) { return Eigen::Vector3d(valueOf(v[0]), valueOf(v[1]), valueOf(v[2])); };
    Eigen::Vector3d mx = v3(al.mx), my = v3(al.my), mz = v3(al.mz), tx = v3(al.tx), ty = v3(al.ty), tz = v3(al.tz);
    Eigen::Quaterniond delta = Eigen::Quaterniond::Identity();
    if (al.frame) {
        Eigen::Matrix3d M, Tm;
        M << mx, my, mz;
        Tm << tx, ty, tz;
        Eigen::Matrix3d D = Tm * M.transpose();
        Eigen::JacobiSVD<Eigen::Matrix3d> svd(D, Eigen::ComputeFullU | Eigen::ComputeFullV);
        D = svd.matrixU() * svd.matrixV().transpose();
        if (D.determinant() < 0) return;   // mirrored frames: the solver reports it
        delta = Eigen::Quaterniond(D);
    } else {
        double s = branch == 0 ? 1.0 : -1.0;
        Eigen::Vector3d want = tz * s;
        double ang = std::acos(std::clamp(mz.normalized().dot(want.normalized()), -1.0, 1.0));
        bool wrongSide = mz.dot(tz) * s < 0;
        if (!wrongSide && ang < M_PI / 3) return;   // near enough: the solver goes the nearest way
        delta = rotationBetween(mz, want, mx);
    }
    // Turn the instance about the moving anchor's point.
    Eigen::Vector3d pivot = v3(al.pivot);
    auto u = [&](int i) -> double& { return sys_.unknowns[size_t(i)].value; };
    Eigen::Quaterniond q(u(pv->q[0]), u(pv->q[1]), u(pv->q[2]), u(pv->q[3]));
    Eigen::Vector3d t(u(pv->t[0]), u(pv->t[1]), u(pv->t[2]));
    Eigen::Quaterniond nq = (delta * q.normalized()).normalized();
    Eigen::Vector3d nt = pivot + delta * (t - pivot);
    u(pv->q[0]) = nq.w(); u(pv->q[1]) = nq.x(); u(pv->q[2]) = nq.y(); u(pv->q[3]) = nq.z();
    for (int i = 0; i < 3; ++i) u(pv->t[i]) = nt[i];
    // Branches of the constraints built so far follow the new start.
    for (auto& b : built_) {
        if (b.branchCount != 2 || b.name == constraint) continue;
        int nb = valueOf(Var{&sys_.graph, b.indicator}) >= 0 ? 0 : 1;
        if (nb != b.branch) setBranch(int(&b - built_.data()), nb);
    }
}

// ---------------------------------------------------------------------------
// Solving and reporting
// ---------------------------------------------------------------------------

solver::SolveResult ComponentSystem::solve(const solver::SolveOptions& opt) {
    bool hasPlacements = !placements_.empty();
    solver::SolveResult r;
    if (targets_) {
        // A change names what it is about: other dimensions stay exactly where they are
        // if that is possible; only then may they move (and the move needs confirmation).
        auto start = sys_.values();
        auto keep = opt;
        keep.frozen.assign(sys_.unknowns.size(), 0);
        for (size_t i = 0; i < sys_.unknowns.size(); ++i) {
            const auto& u = sys_.unknowns[i];
            if (u.role != solver::UnknownRole::Dimension) continue;
            bool targeted = false;
            for (auto& t : *targets_)
                if (u.path == t || u.path.rfind(t + ".", 0) == 0) targeted = true;
            keep.frozen[i] = targeted ? 0 : 1;
        }
        r = sys_.solve(sys_.allBlocks(), keep);
        if (!r.converged) sys_.setValues(start);
    }
    if (r.converged) {
    } else if (hasPlacements) {
        // Instances move before dimensions do: a mate places its instance and leaves
        // free dimensions exactly where they were, when that is possible [AMB-6].
        auto start = sys_.values();
        auto frozen = opt;
        frozen.freezeDimensions = true;
        r = sys_.solve(sys_.allBlocks(), frozen);
        if (!r.converged) {
            sys_.setValues(start);
            r = sys_.solve(sys_.allBlocks(), opt);
        }
    } else r = sys_.solve(sys_.allBlocks(), opt);
    if (!r.converged) return r;
    // [KRN-1] Placements that constraints make axis-aligned are snapped to exact
    // values, so that coincident faces are bit-exact for the kernel.
    std::vector<int> qs;
    for (size_t i = 0; i < sys_.unknowns.size(); ++i)
        if (sys_.unknowns[i].role == solver::UnknownRole::Placement) qs.push_back(int(i));
    if (qs.empty()) return r;
    auto before = sys_.values();
    static const double exact[] = {0.0, 0.5, -0.5, 1.0, -1.0, M_SQRT1_2, -M_SQRT1_2};
    bool changed = false;
    for (int i : qs) {
        double& v = sys_.unknowns[size_t(i)].value;
        const std::string& path = sys_.unknowns[size_t(i)].path;
        bool rotation = path.size() > 3 && path[path.size() - 3] == '.' && path[path.size() - 2] == 'q';
        if (rotation) {
            for (double e : exact)
                if (v != e && std::fabs(v - e) < 1e-9) { v = e; changed = true; break; }
        } else if (v != 0.0 && std::fabs(v) < 1e-9) {
            v = 0.0;
            changed = true;
        }
    }
    if (changed) {
        Eigen::VectorXd res;
        sys_.evaluate(sys_.values(), sys_.allBlocks(), res, nullptr);
        if (res.size() && res.cwiseAbs().maxCoeff() > std::max(opt.tolerance * 10, r.residual * 10))
            sys_.setValues(before);   // snapping would break a constraint: keep the solved values
    }
    return r;
}

ResolvedValues ComponentSystem::resolvedValues() const {
    ResolvedValues rv;
    // [INS-6] A child's value is stored here only when it differs from what the
    // child's own stored values (or defaults) give.
    for (auto& u : sys_.unknowns) {
        if (u.role == solver::UnknownRole::Joint) continue;   // runtime state, never stored [JNT-10]
        if (!u.inherited || u.value != u.fallback) rv.values[u.path] = u.value;
    }
    return rv;
}

namespace {
std::string quote(const std::string& s) { return "`" + s + "`"; }
// Relative singular value under which constraints count as nearly dependent.
constexpr double kNearSingular = 1e-4;
} // namespace

namespace {
// [PERF-4] DOF reports by content. One edit used to analyse the same system up to twelve times
// (script checks, change report, validation, the window's panes). The key is the solver system
// itself (unknowns with exact values, blocks, the expression graph) plus the definitions of every
// Component in the tree (the report names their anchors): equal keys give equal reports.
// ROBOTCAD_ANALYSIS_CACHE=off disables it, =verify recomputes every hit and aborts on a difference.
struct KeyHasher {
    std::uint64_t a = 0xcbf29ce484222325ull, b = 0x84222325cbf29ce4ull;
    void bytes(const void* p, size_t n) {
        auto* c = static_cast<const unsigned char*>(p);
        for (size_t i = 0; i < n; ++i) {
            a = (a ^ c[i]) * 0x100000001b3ull;
            b = (b ^ c[i]) * 0x880355f21e6d1965ull;
            b ^= b >> 29;
        }
    }
    template <class T> void pod(const T& v) { bytes(&v, sizeof v); }
    void str(const std::string& s) { pod(s.size()); bytes(s.data(), s.size()); }
};
struct AnalysisKey {
    std::uint64_t a, b;
    bool operator==(const AnalysisKey&) const = default;
};
struct AnalysisKeyHash {
    size_t operator()(const AnalysisKey& k) const { return size_t(k.a ^ (k.b * 0x9E3779B97F4A7C15ull)); }
};
enum class CacheMode { On, Off, Verify };
CacheMode analysisCacheMode() {
    static const CacheMode m = [] {
        const char* e = std::getenv("ROBOTCAD_ANALYSIS_CACHE");
        if (e && !std::strcmp(e, "off")) return CacheMode::Off;
        if (e && !std::strcmp(e, "verify")) return CacheMode::Verify;
        return CacheMode::On;
    }();
    return m;
}
struct AnalysisCache {
    std::mutex mutex;
    std::list<std::pair<AnalysisKey, DofReport>> lru;   // most recent first
    std::unordered_map<AnalysisKey, std::list<std::pair<AnalysisKey, DofReport>>::iterator, AnalysisKeyHash> index;
    static constexpr size_t kMax = 256;
};
AnalysisCache& analysisCache() {
    static AnalysisCache c;
    return c;
}
std::string reportFingerprint(const DofReport& r) {
    std::string s = r.text("") + "|" + std::to_string(r.jointDof) + "|" + (r.unreliable ? r.unreliableReason : "");
    for (auto& g : r.groups) {
        s += "|" + std::to_string(g.dof) + ":" + g.text;
        for (auto& m : g.members) s += "," + m;
    }
    return s;
}
} // namespace

std::pair<std::uint64_t, std::uint64_t> ComponentSystem::contentKey() const {
    KeyHasher h;
    h.str("system-1");
    h.str(comp_.qualifiedName);
    h.str(prefix_);
    for (auto& u : sys_.unknowns) {
        h.str(u.path);
        h.pod(int(u.role));
        h.pod(u.value);
    }
    for (auto& bl : sys_.blocks) {
        h.str(bl.name);
        h.str(bl.declaredIn);
        h.pod(bl.rows.size());
        for (int r : bl.rows) h.pod(r);
        h.pod(bl.aux);
        h.pod(bl.nominal);
        h.pod(bl.merges.size());
        for (auto [x, y] : bl.merges) { h.pod(x); h.pod(y); }
        h.pod(char(bl.temporary));
        h.pod(char(bl.internal));
        h.pod(char(bl.posePin));
        h.pod(char(bl.pinnedByParent));
    }
    // [PERF-16] Only the nodes the rows depend on: rows are graph nodes and a node refers to earlier ones only,
    // so [0, highest row] is everything the equations read. Nodes appended later (checks, anchors, sketch planes
    // and curves evaluated on this system) no longer change the key: one DOF report per system, not one per
    // sequence of evaluations before it.
    int last = -1;
    for (auto& bl : sys_.blocks)
        for (int r : bl.rows) last = std::max(last, r);
    const size_t used = size_t(last + 1);
    h.pod(used);
    for (size_t i = 0; i < used; ++i) {
        const auto& n = sys_.graph.node(int(i));
        h.pod(n.op);
        h.pod(n.a);
        h.pod(n.b);
        h.pod(n.c);
    }
    {   // the definitions of every Component in the tree
        std::set<std::string> seen;
        std::function<void(const Component&)> walk = [&](const Component& c) {
            if (!seen.insert(c.qualifiedName).second) return;
            h.str(io::componentGeometryText(c));
            for (auto& in : c.instances)
                if (const Component* cc = project_.component(in.component)) walk(*cc);
        };
        walk(comp_);
    }
    return {h.a, h.b};
}

DofReport ComponentSystem::dofReport() const {
    const CacheMode mode = analysisCacheMode();
    if (mode == CacheMode::Off) return computeDofReport();
    const auto ck = contentKey();
    const AnalysisKey key{ck.first, ck.second};
    AnalysisCache& cache = analysisCache();
    {
        std::lock_guard lock(cache.mutex);
        if (auto it = cache.index.find(key); it != cache.index.end()) {
            cache.lru.splice(cache.lru.begin(), cache.lru, it->second);
            DofReport hit = it->second->second;
            solver::profile::add(solver::profile::AnalysisCacheHits);
            if (mode != CacheMode::Verify) return hit;
            DofReport fresh = computeDofReport();
            if (reportFingerprint(fresh) != reportFingerprint(hit)) {
                std::fprintf(stderr, "ROBOTCAD_ANALYSIS_CACHE=verify: cached DOF report differs for %s\n",
                             comp_.qualifiedName.c_str());
                std::abort();
            }
            return fresh;
        }
    }
    solver::profile::add(solver::profile::AnalysisCacheMisses);
    DofReport rep = computeDofReport();
    std::lock_guard lock(cache.mutex);
    if (!cache.index.count(key)) {
        cache.lru.emplace_front(key, rep);
        cache.index[key] = cache.lru.begin();
        if (cache.lru.size() > AnalysisCache::kMax) {
            cache.index.erase(cache.lru.back().first);
            cache.lru.pop_back();
        }
    }
    return rep;
}

DofReport ComponentSystem::computeDofReport() const {
    solver::profile::Scope ps(solver::profile::DofReports);
    DofReport rep;
    auto x = sys_.values();
    std::vector<int> blocks;
    for (size_t i = 0; i < sys_.blocks.size(); ++i)
        if (!sys_.blocks[i].temporary) blocks.push_back(int(i));
    int n = int(sys_.unknowns.size());
    int rank = sys_.rankAt(x, blocks);
    rep.designDof = n - rank;
    // [MOT-4] Joint DOF: what the pose pins hold (pins of instances pinned to a pose stay: rigid there).
    {
        std::vector<int> free;
        bool anyPin = false;
        for (int b : blocks) {
            const auto& bl = sys_.blocks[size_t(b)];
            if (bl.posePin && !bl.pinnedByParent) { anyPin = true; continue; }
            free.push_back(b);
        }
        if (anyPin) rep.jointDof = (n - sys_.rankAt(x, free)) - rep.designDof;
    }
    int generic = sys_.genericRank(x, blocks);
    if (generic != rank) {
        rep.unreliable = true;
        rep.unreliableReason =
            "count unreliable here: the geometry is at a special configuration (tangent, collinear or zero-size "
            "elements); nearby, the count would be " + std::to_string(n - generic) + " [DIAG-6]";
    } else if (sys_.nearSingular(x, blocks, kNearSingular)) {
        rep.unreliable = true;
        rep.unreliableReason =
            "count unreliable here: the geometry is near a special configuration (constraints that are almost "
            "dependent, e.g. curves that are almost tangent); the true count may be higher [DIAG-6]";
    }
    if (rep.designDof == 0) return rep;

    // Free directions: nullspace, reduced to row echelon form with dimensions as preferred pivots.
    Eigen::MatrixXd N = sys_.nullspace(x, blocks);   // n x k
    Eigen::MatrixXd B = N.transpose();               // k x n
    std::vector<int> order(static_cast<size_t>(n));
    std::iota(order.begin(), order.end(), 0);
    auto rankRole = [&](int i) {
        switch (sys_.unknowns[size_t(i)].role) {
        case solver::UnknownRole::Dimension: return 0;
        case solver::UnknownRole::Geometry: return 1;
        case solver::UnknownRole::Placement: return 2;
        case solver::UnknownRole::Aux: return 3;
        case solver::UnknownRole::Joint: return 4;
        }
        return 4;
    };
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return rankRole(a) < rankRole(b); });
    Eigen::Index k = B.rows();
    Eigen::Index pivotRow = 0;
    for (int col : order) {
        if (pivotRow >= k) break;
        Eigen::Index best = -1;
        double bestV = 1e-8;
        for (Eigen::Index r = pivotRow; r < k; ++r)
            if (std::fabs(B(r, col)) > bestV) { bestV = std::fabs(B(r, col)); best = r; }
        if (best < 0) continue;
        B.row(pivotRow).swap(B.row(best));
        B.row(pivotRow) /= B(pivotRow, col);
        for (Eigen::Index r = 0; r < k; ++r)
            if (r != pivotRow) B.row(r) -= B(r, col) * B.row(pivotRow);
        ++pivotRow;
    }
    // Group rows whose supports overlap.
    std::vector<std::set<int>> supports;
    for (Eigen::Index r = 0; r < k; ++r) {
        std::set<int> s;
        for (int j = 0; j < n; ++j)
            if (std::fabs(B(r, j)) > 1e-7) s.insert(j);
        supports.push_back(s);
    }
    std::vector<int> group(static_cast<size_t>(k));
    std::iota(group.begin(), group.end(), 0);
    std::function<int(int)> find = [&](int a) { return group[size_t(a)] == a ? a : group[size_t(a)] = find(group[size_t(a)]); };
    for (Eigen::Index a = 0; a < k; ++a)
        for (Eigen::Index b = a + 1; b < k; ++b) {
            bool overlap = false;
            for (int j : supports[size_t(a)]) overlap |= supports[size_t(b)].count(j) > 0;
            if (overlap) group[size_t(find(int(b)))] = find(int(a));
        }
    // [DIAG-4] Directions that only move one instance's placement are one group: that instance's
    // placement freedom, described in words ("not placed", "free to rotate about ..."), not one
    // line per translation axis.
    {
        std::map<std::string, int> byOwner;
        for (Eigen::Index r = 0; r < k; ++r) {
            std::string owner;
            bool only = !supports[size_t(r)].empty();
            for (int j : supports[size_t(r)]) {
                const auto& u = sys_.unknowns[size_t(j)];
                if (u.role != solver::UnknownRole::Placement || (!owner.empty() && u.owner != owner)) { only = false; break; }
                owner = u.owner;
            }
            if (!only) continue;
            auto [it, fresh] = byOwner.emplace(owner, int(r));
            if (!fresh) group[size_t(find(int(r)))] = find(it->second);
        }
    }
    // Merged unknowns: one name per shared value, whatever level the merges come from.
    const int nu = int(sys_.unknowns.size());
    std::vector<int> cls(static_cast<size_t>(nu));
    std::iota(cls.begin(), cls.end(), 0);
    std::function<int(int)> root = [&](int a) { return cls[size_t(a)] == a ? a : cls[size_t(a)] = root(cls[size_t(a)]); };
    std::map<int, int> lhsRank;   // unknowns written first in a merge, the most recent (highest level) first
    for (auto bi = blocks.rbegin(); bi != blocks.rend(); ++bi)
        for (auto [a, c] : sys_.blocks[size_t(*bi)].merges) {
            cls[size_t(root(c))] = root(a);
            lhsRank.emplace(a, int(lhsRank.size()));
        }
    std::map<int, std::vector<int>> classMembers;
    for (int j = 0; j < nu; ++j) classMembers[root(j)].push_back(j);
    auto isDim = [&](int j) { return sys_.unknowns[size_t(j)].role == solver::UnknownRole::Dimension; };
    auto depth = [&](int j) {
        const std::string& p = sys_.unknowns[size_t(j)].path;
        return int(std::count(p.begin(), p.end(), '/')) * 100 + int(std::count(p.begin(), p.end(), '.'));
    };
    // Representative of a class: a dimension, the shallowest, the one written first in an equation.
    std::map<int, int> classRep;
    std::map<int, bool> classHasDim;
    for (auto& [c, ms] : classMembers) {
        int best = ms[0];
        auto key = [&](int j) {
            auto it = lhsRank.find(j);
            return std::make_tuple(isDim(j) ? 0 : 1, depth(j), it == lhsRank.end() ? 1 << 30 : it->second, j);
        };
        for (int j : ms)
            if (key(j) < key(best)) best = j;
        classRep[c] = best;
        bool hasDim = false;
        for (int j : ms) hasDim |= isDim(j);
        classHasDim[c] = hasDim;
    }
    auto classLabel = [&](int j) {
        int c = root(j);
        int rp = classRep[c];
        std::string label = sys_.unknowns[size_t(rp)].path;
        auto ms = classMembers[c];
        std::stable_sort(ms.begin(), ms.end(), [&](int a, int b) { return isDim(a) > isDim(b); });
        std::string others;
        for (int o : ms)
            if (o != rp && sys_.unknowns[size_t(o)].role != solver::UnknownRole::Aux)
                others += " " + sys_.unknowns[size_t(o)].path;
        if (!others.empty()) label += " (shared with" + others + ")";
        return label;
    };
    std::map<int, DofGroup> groups;
    std::map<int, std::set<int>> groupUnknowns;
    for (Eigen::Index r = 0; r < k; ++r) {
        int g = find(int(r));
        groups[g].dof++;
        for (int j : supports[size_t(r)]) groupUnknowns[g].insert(j);
    }
    for (auto& [g, grp] : groups) {
        std::set<int> shown;
        std::set<std::string> owners, placed;
        // [DIAG-2] Name primitive dimensions when the freedom involves any; otherwise
        // placements; sketch geometry only when nothing else moves.
        int tier = 3;
        for (int j : groupUnknowns[g]) {
            const auto& u = sys_.unknowns[size_t(j)];
            if (u.role == solver::UnknownRole::Aux) continue;
            int t = classHasDim[root(j)] ? 0 : u.role == solver::UnknownRole::Placement ? 1 : 2;
            tier = std::min(tier, t);
        }
        bool onlyPlacement = tier == 1;
        for (int j : groupUnknowns[g]) {
            const auto& u = sys_.unknowns[size_t(j)];
            if (u.role == solver::UnknownRole::Aux) continue;
            int t = classHasDim[root(j)] ? 0 : u.role == solver::UnknownRole::Placement ? 1 : 2;
            if (t != tier) continue;
            if (u.role == solver::UnknownRole::Placement) {
                std::string inst = u.owner.substr(0, u.owner.size() - std::string(".placement").size());
                if (placed.insert(inst).second) grp.members.push_back(inst + " (placement)");
                owners.insert(u.owner);
                continue;
            }
            if (!shown.insert(root(j)).second) continue;
            grp.members.push_back(classLabel(j));
            owners.insert(u.owner);
        }
        if (grp.members.empty()) continue;
        // [DIAG-4] Placement freedom of one instance, in words.
        if (onlyPlacement && placed.size() == 1) {
            std::vector<Eigen::VectorXd> dirs;
            for (Eigen::Index r = 0; r < k; ++r)
                if (find(int(r)) == g) dirs.push_back(B.row(r).transpose());
            grp.text = describePlacementFreedom(*placed.begin(), dirs);
            rep.groups.push_back(grp);
            continue;
        }
        // Wording [DIAG-3, DIAG-4].
        bool onePoint = owners.size() == 1 && grp.members.size() == 2 &&
                        sys_.unknowns[size_t(*groupUnknowns[g].begin())].role == solver::UnknownRole::Geometry &&
                        grp.dof == 2;
        if (grp.members.size() == 1 && grp.dof == 1) grp.text = quote(grp.members[0]) + " is unconstrained";
        else if (onePoint) grp.text = quote(*owners.begin()) + " is free to move in the sketch plane (2 DOF)";
        else {
            grp.text = std::to_string(grp.dof) + " free DOF among ";
            for (size_t i = 0; i < grp.members.size(); ++i) grp.text += (i ? ", " : "") + quote(grp.members[i]);
        }
        rep.groups.push_back(grp);
    }
    return rep;
}

namespace {
std::string fmtVec(const Eigen::Vector3d& v) {
    std::ostringstream o;
    o.precision(4);
    auto c = [](double x) { return std::fabs(x) < 1e-9 ? 0.0 : x; };
    o << "(" << c(v.x()) << ", " << c(v.y()) << ", " << c(v.z()) << ")";
    return o.str();
}
} // namespace

const ComponentSystem* ComponentSystem::systemAt(const std::string& instancePath) const {
    const ComponentSystem* cur = this;
    size_t start = 0;
    while (start < instancePath.size()) {
        auto slash = instancePath.find('/', start);
        std::string name = instancePath.substr(start, slash == std::string::npos ? std::string::npos : slash - start);
        cur = cur->child(name);
        if (!cur) return nullptr;
        if (slash == std::string::npos) break;
        start = slash + 1;
    }
    return cur;
}

std::string ComponentSystem::describePlacementFreedom(const std::string& instPath,
                                                      const std::vector<Eigen::VectorXd>& dirs) const {
    std::string who = "`" + instPath + "`";
    int dof = int(dirs.size());
    auto idx = [&](const char* s) { return unknownIndex(instPath + ".placement." + s); };
    int it[3] = {idx("x"), idx("y"), idx("z")}, iq[4] = {idx("qw"), idx("qx"), idx("qy"), idx("qz")};
    for (int i : it) if (i < 0) return who + " has " + std::to_string(dof) + " free placement DOF";
    for (int i : iq) if (i < 0) return who + " has " + std::to_string(dof) + " free placement DOF";
    // The frame the placement is expressed in, relative to this Component.
    const ComponentSystem* inst = systemAt(instPath);
    const ComponentSystem* owner = inst ? inst->parent_ : nullptr;
    Eigen::Matrix3d Rw = Eigen::Matrix3d::Identity(), Rself;
    Eigen::Vector3d tw = Eigen::Vector3d::Zero(), tself;
    if (owner) {
        owner->worldTransform(Rw, tw);
        worldTransform(Rself, tself);
        // express relative to this system's frame
        tw = Rself.transpose() * (tw - tself);
        Rw = Rself.transpose() * Rw;
    }
    auto val = [&](int i) { return sys_.unknowns[size_t(i)].value; };
    Eigen::Quaterniond q(val(iq[0]), val(iq[1]), val(iq[2]), val(iq[3]));
    double qn = q.norm();
    q.normalize();
    Eigen::Vector3d t(val(it[0]), val(it[1]), val(it[2]));
    std::vector<Eigen::Vector3d> om, ve;
    for (auto& d : dirs) {
        Eigen::Quaterniond dq(d[iq[0]] / qn, d[iq[1]] / qn, d[iq[2]] / qn, d[iq[3]] / qn);
        Eigen::Quaterniond w = dq * q.conjugate();
        om.push_back(Rw * (2.0 * w.vec()));
        ve.push_back(Rw * Eigen::Vector3d(d[it[0]], d[it[1]], d[it[2]]));
    }
    Eigen::Vector3d tpos = Rw * t + tw;
    Eigen::MatrixXd W(3, dof), V(3, dof);
    for (int i = 0; i < dof; ++i) { W.col(i) = om[size_t(i)]; V.col(i) = ve[size_t(i)]; }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(W, Eigen::ComputeThinU | Eigen::ComputeThinV);
    auto sv = svd.singularValues();
    int rot = 0;
    for (Eigen::Index i = 0; i < sv.size(); ++i) rot += sv[i] > 1e-6 * std::max(1.0, sv[0]) ? 1 : 0;
    std::string n = " (" + std::to_string(dof) + " DOF)";
    if (dof == 6 && rot == 3) return who + " is not placed: free to move and rotate" + n + "; mate it, e.g. with mate_fixed between two frames";
    if (rot == 0) {
        Eigen::JacobiSVD<Eigen::MatrixXd> tsvd(V, Eigen::ComputeFullU);
        if (dof == 1) return who + " is free to slide along " + fmtVec(V.col(0).normalized()) + n;
        if (dof == 2) return who + " is free to slide in the plane normal to " + fmtVec(tsvd.matrixU().col(2)) + n;
        return who + " is free to move without turning" + n;
    }
    if (rot == 1) {
        // The rotating direction: the combination with the largest rotation.
        Eigen::VectorXd c = svd.matrixV().col(0);
        Eigen::Vector3d w = W * c, v = V * c;
        double w2 = w.squaredNorm();
        Eigen::Vector3d axisDir = w.normalized();
        Eigen::Vector3d p = tpos + w.cross(v) / w2;
        double pitch = w.dot(v) / w2;
        // Name the axis by an exposed anchor of the instance when one lies on it.
        std::string axisName;
        if (inst) {
            Eigen::Matrix3d Ri, Rs;
            Eigen::Vector3d ti, ts;
            inst->worldTransform(Ri, ti);
            worldTransform(Rs, ts);
            auto& ae = const_cast<ComponentSystem*>(inst)->anchors();
            for (auto& e : inst->comp_.exposures) {
                if (e.kind != "anchor") continue;
                try {
                    Placement a = ae.exposed(e.as);
                    if (a.type != "axis" && a.type != "frame") continue;
                    Eigen::Vector3d o = Rs.transpose() * (Ri * a.origin + ti - ts);
                    Eigen::Vector3d dz = Rs.transpose() * Ri * a.z;
                    bool parallel = dz.cross(axisDir).norm() < 1e-6;
                    bool onLine = (o - p).cross(axisDir).norm() < 1e-6 * std::max(1.0, (o - p).norm());
                    if (parallel && onLine) {
                        axisName = "`" + instPath + "." + e.as + (a.type == "frame" ? ".z" : "") + "`";
                        if (a.type == "axis") break;
                    }
                } catch (...) {
                }
            }
        }
        std::string about = axisName.empty() ? "the axis through " + fmtVec(p) + " along " + fmtVec(axisDir) : axisName;
        if (dof == 1) {
            if (std::fabs(pitch) > 1e-9) return who + " is free to move in a screw motion about " + about + n;
            return who + " is free to rotate about " + about + n;
        }
        return who + " is free to rotate about " + about + " and to slide (" + std::to_string(dof - 1) + " translation" +
               (dof - 1 == 1 ? "" : "s") + ")" + n;
    }
    return who + " has " + std::to_string(dof) + " free placement DOF: " + std::to_string(rot) + " rotations and " +
           std::to_string(dof - rot) + " translations";
}

// [DIAG-10] Freedom is information, not a fault: the design still evaluates.
std::string freeValuesNote(int dof) {
    return std::to_string(dof) + (dof == 1 ? " value is" : " values are") +
           " free: the part keeps its current sizes until something sets them";
}

std::string DofReport::text(const std::string& component) const {
    std::ostringstream o;
    o << "design DOF " << designDof;
    if (!component.empty()) o << " in " << component;
    if (designDof == 0) o << " (fully constrained)";
    else o << " (" << freeValuesNote(designDof) << ")";
    o << "; joint DOF " << jointDof;
    if (unreliable) o << "\n  WARNING: " << unreliableReason;
    for (auto& g : groups) o << "\n  " << g.text;
    return o.str();
}

std::map<std::string, std::vector<EntityGeometry>> ComponentSystem::sketchGeometry() const {
    std::map<std::string, std::vector<EntityGeometry>> out;
    auto x = sys_.values();
    for (auto& [sk, ents] : entities_) {
        auto& list = out[sk];
        for (auto& [name, ev] : ents) {
            EntityGeometry g;
            g.name = name;
            g.kind = ev.entity->kind;
            g.construction = ev.entity->construction;
            for (int i : ev.idx) g.v.push_back(x[size_t(i)]);
            if (g.kind == EntityKind::ExpressionCurve) {
                auto self = const_cast<ComponentSystem*>(this);
                // Sample by tolerance: start with 64 segments, refine until the chord error is within tolerance.
                double tol = 0.01;
                try { tol = self->evaluateScalar(ev.entity->tolerance, kLength, "tolerance of `" + name + "`", sk); }
                catch (...) {}
                double t0 = self->evaluateScalar(ev.entity->tFrom, kNone, "t_from of `" + name + "`", sk);
                double t1 = self->evaluateScalar(ev.entity->tTo, kNone, "t_to of `" + name + "`", sk);
                int segs = 16;
                std::vector<double> pts;
                for (int attempt = 0; attempt < 8; ++attempt) {
                    pts.clear();
                    double maxErr = 0;
                    std::vector<std::pair<double, double>> p;
                    for (int i = 0; i <= 2 * segs; ++i) {
                        double t = t0 + (t1 - t0) * i / (2.0 * segs);
                        auto pv = self->expressionCurvePoint(sk, *ev.entity, 0, self->sys_.constant(t));
                        p.push_back({self->sys_.graph.valueOf(pv.first.id, x), self->sys_.graph.valueOf(pv.second.id, x)});
                    }
                    for (int i = 0; i + 2 < int(p.size()); i += 2) {
                        double mx = (p[size_t(i)].first + p[size_t(i + 2)].first) / 2, my = (p[size_t(i)].second + p[size_t(i + 2)].second) / 2;
                        maxErr = std::max(maxErr, std::hypot(mx - p[size_t(i + 1)].first, my - p[size_t(i + 1)].second));
                    }
                    for (auto& [px, py] : p) { pts.push_back(px); pts.push_back(py); }
                    if (maxErr <= tol) break;
                    segs *= 2;
                }
                g.polyline = pts;
            }
            list.push_back(g);
        }
    }
    return out;
}

std::map<std::string, int> ComponentSystem::loopOrientations() const {
    std::map<std::string, int> out;
    auto geo = sketchGeometry();
    for (auto& [sk, ents] : geo) {
        auto loops = findLoops(ents);
        for (auto& l : loops.loops) out[sk + ":" + l.entities.front()] = l.signedArea >= 0 ? 1 : -1;
    }
    for (auto& b : built_)
        if (b.startBranch) out["#mate:" + b.name] = valueOf(Var{&sys_.graph, b.indicator}) >= 0 ? 1 : -1;
    return out;
}

expr::Value<double> ComponentSystem::evaluateCheck(const std::string& text, const std::string& sketch) {
    auto st = parseOrReject(text, "check");
    if (st.kind != expr::Statement::Kind::Expression) throw reject("invalid_expression", "a check is a test, not an equation: `" + text + "`", "write e.g. `a < b`", "expressions");
    ScopeTable table;
    Scope typing{*this, sketch, false};
    table.scope = &typing;
    auto chk = expr::typeCheck(st, table, expr::Phase::Check);
    if (!chk.ok()) throw reject("invalid_expression", "`" + text + "`: " + chk.error, {}, "expressions");
    Scope scope{*this, sketch, true};
    auto x = sys_.values();
    expr::EvalContext<Var> ctx;
    ctx.constant = [&](double v) { return sys_.constant(v); };
    ctx.toDouble = [&](const Var& v) { return sys_.graph.valueOf(v.id, x); };
    ctx.lookup = [&](const std::string& n) -> std::optional<expr::Value<Var>> {
        auto r = scope.resolve(n);
        if (!r) return std::nullopt;
        expr::Value<Var> v;
        v.kind = r->kind;
        for (size_t i = 0; i < r->vars.size() && i < 4; ++i) v.v[i] = r->vars[i];
        return v;
    };
    try {
        auto v = expr::evaluate(st.lhs, ctx);
        expr::Value<double> out;
        out.kind = v.kind;
        out.b = v.b;
        for (int i = 0; i < 4; ++i)
            if (v.v[i].g) out.v[i] = sys_.graph.valueOf(v.v[i].id, x);
        return out;
    } catch (const expr::EvalError& e) {
        throw reject("invalid_expression", "`" + text + "`: " + e.what(), {}, "expressions");
    }
}

Var ComponentSystem::scalarVar(const std::string& text, Dim expectedDim, const std::string& what,
                              const std::string& sketch) {
    auto st = parseOrReject(text, what);
    if (st.kind != expr::Statement::Kind::Expression)
        throw reject("invalid_expression", what + ": expected a value, got an equation", {}, "expressions");
    ScopeTable table;
    Scope typing{*this, sketch, false};
    table.scope = &typing;
    auto chk = expr::typeCheck(st, table, expr::Phase::Solve);
    if (!chk.ok()) throw reject("invalid_expression", what + ": " + chk.error, {}, "expressions");
    if (chk.type->kind != ValueKind::Scalar || chk.type->dim != expectedDim)
        throw reject("unit_mismatch", what + " must be in " + expr::dimName(expectedDim) + ", but `" + text + "` is " +
                                          expr::dimName(chk.type->dim),
                     {}, "expressions");
    for (auto& w : chk.warnings) warnings_.push_back(what + ": " + w);
    Scope scope{*this, sketch, true};
    expr::EvalContext<Var> ctx;
    ctx.constant = [&](double v) { return sys_.constant(v); };
    ctx.toDouble = [&](const Var& v) { return valueOf(v); };
    ctx.lookup = [&](const std::string& n) -> std::optional<expr::Value<Var>> {
        auto r = scope.resolve(n);
        if (!r) return std::nullopt;
        expr::Value<Var> v;
        v.kind = r->kind;
        for (size_t i = 0; i < r->vars.size() && i < 4; ++i) v.v[i] = r->vars[i];
        return v;
    };
    try {
        return expr::evaluate(st.lhs, ctx).v[0];
    } catch (const expr::EvalError& e) {
        throw reject("invalid_expression", what + ": " + e.what(), {}, "expressions");
    }
}

double ComponentSystem::evaluateScalar(const std::string& text, Dim expectedDim, const std::string& what,
                                       const std::string& sketch) {
    auto st = parseOrReject(text, what);
    if (st.kind != expr::Statement::Kind::Expression)
        throw reject("invalid_expression", what + ": expected a value, got an equation", {}, "expressions");
    ScopeTable table;
    Scope typing{*this, sketch, false};
    table.scope = &typing;
    auto chk = expr::typeCheck(st, table, expr::Phase::Check);
    if (!chk.ok()) throw reject("invalid_expression", what + ": " + chk.error, {}, "expressions");
    if (chk.type->kind != ValueKind::Scalar || chk.type->dim != expectedDim)
        throw reject("unit_mismatch", what + " must be in " + expr::dimName(expectedDim) + ", but `" + text + "` is " +
                                          expr::dimName(chk.type->dim),
                     {}, "expressions");
    auto v = evaluateCheck(text, sketch);
    return v.v[0];
}

} // namespace rc::eval
