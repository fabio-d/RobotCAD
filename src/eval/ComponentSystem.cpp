#include "eval/ComponentSystem.h"

#include "eval/Loops.h"
#include "expr/Ast.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <numeric>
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

ParamValues bindParameters(const Component& c, const std::map<std::string, std::string>& overrides) {
    ParamValues pv;
    // Parameters may depend on other parameters; resolve in dependency order.
    std::set<std::string> done, inProgress;
    std::function<void(const Parameter&)> bind = [&](const Parameter& p) {
        if (done.count(p.name)) return;
        if (inProgress.count(p.name))
            throw reject("cycle", "parameter `" + p.name + "` depends on itself", {}, "expressions", {p.name});
        inProgress.insert(p.name);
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
        return std::nullopt;
    }

    std::vector<std::string> names() const {
        std::vector<std::string> v;
        for (auto& d : cs.comp_.dimensions) v.push_back(d.name);
        for (auto& p : cs.comp_.parameters) v.push_back(p.name);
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
    : project_(project), comp_(component) {
    params_ = bindParameters(comp_, options.parameterOverrides);
    build(stored, options);
}

const BuiltConstraint* ComponentSystem::constraint(const std::string& name) const {
    for (auto& b : built_)
        if (b.name == name) return &b;
    return nullptr;
}

int ComponentSystem::unknownIndex(const std::string& path) const {
    auto it = index_.find(path);
    return it == index_.end() ? -1 : it->second;
}

std::string ComponentSystem::declaredIn(const std::string& sketch) const {
    return sketch.empty() ? comp_.qualifiedName : comp_.qualifiedName + " / sketch " + sketch;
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
        solver::Unknown u;
        u.path = d.name;
        u.owner = d.name;
        u.role = solver::UnknownRole::Dimension;
        auto ui = expr::parseUnitSpec(d.unit);
        u.angle = ui && ui->dim == kAngle;
        u.value = startValue(stored, d.name, d.defaultValue);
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
            }
            for (size_t i = 0; i < parts.size(); ++i) {
                solver::Unknown u;
                u.path = sk.name + "." + e.name + parts[i].first;
                u.owner = sk.name + "." + e.name + parts[i].second;
                u.role = solver::UnknownRole::Geometry;
                u.angle = parts[i].first.find("angle") != std::string::npos;
                u.value = startValue(stored, u.path, i < e.start.size() ? e.start[i] : 0.0);
                int idx = sys_.addUnknown(u);
                index_[u.path] = idx;
                ev.idx.push_back(idx);
            }
            ents[e.name] = ev;
        }
    }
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
            resolveRef(ref); // throws with suggestions
            throw fail("`" + ref + "` is not a curve");
        }
        Curve cv{eit->second.entity->kind, {}, eit->second.entity, sketch};
        for (int i : eit->second.idx) cv.v.push_back(sys_.var(i));
        if (cv.kind == EntityKind::Point) throw fail("`" + ref + "` is a point, but a curve is needed here");
        return cv;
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
        solver::Unknown u;
        u.path = (sketch.empty() ? "" : sketch + ".") + c.name + "." + suffix;
        u.owner = c.name;
        u.role = solver::UnknownRole::Aux;
        u.value = startValue(stored, u.path, start);
        int idx = sys_.addUnknown(u);
        index_[u.path] = idx;
        return idx;
    };

    BuiltConstraint bc;
    bc.name = c.name;
    bc.sketch = sketch;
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
    } else if (sketch.empty()) {
        throw fail("`" + T + "` is a sketch constraint; add it with sketch(\"<sketch name>\", " + T + "(...))",
                   "Component-level constraints in milestone 1 are equations");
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
        } else if (a.kind == ValueKind::Line && b.kind == ValueKind::Line) {
            Var sd = signedDistance(x(b, 0), x(b, 1), a.vars);
            rows0 = {(sd - v).id};
            rows1 = {(sd + v).id};
            bc.indicator = sd.id;
            bc.branchText[0] = "`" + c.refs[1] + "` lies on the left of `" + c.refs[0] + "`";
            bc.branchText[1] = "`" + c.refs[1] + "` lies on the right of `" + c.refs[0] + "`";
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

    bc.rowsByBranch[0] = rows0;
    bc.rowsByBranch[1] = rows1;
    bc.branchCount = rows1.empty() ? 1 : 2;
    if (bc.branchCount == 2) {
        if (auto f = opt.forcedBranch.find(c.name); f != opt.forcedBranch.end()) bc.branch = f->second;
        else {
            double ind = sys_.graph.valueOf(bc.indicator, sys_.values());
            bc.branch = ind >= 0 ? 0 : 1;
        }
    }
    block.rows = bc.rowsByBranch[bc.branch];
    block.aux = aux;
    block.merges = merges;
    block.nominal = int(block.rows.size() + merges.size()) - aux;
    sys_.blocks.push_back(block);
    bc.block = int(sys_.blocks.size()) - 1;
    built_.push_back(bc);
}

// ---------------------------------------------------------------------------
// Solving and reporting
// ---------------------------------------------------------------------------

solver::SolveResult ComponentSystem::solve(const solver::SolveOptions& opt) {
    return sys_.solve(sys_.allBlocks(), opt);
}

ResolvedValues ComponentSystem::resolvedValues() const {
    ResolvedValues rv;
    for (auto& u : sys_.unknowns) rv.values[u.path] = u.value;
    return rv;
}

namespace {
std::string quote(const std::string& s) { return "`" + s + "`"; }
// Relative singular value under which constraints count as nearly dependent.
constexpr double kNearSingular = 1e-4;
} // namespace

DofReport ComponentSystem::dofReport() const {
    DofReport rep;
    auto x = sys_.values();
    std::vector<int> blocks;
    for (size_t i = 0; i < sys_.blocks.size(); ++i)
        if (!sys_.blocks[i].temporary) blocks.push_back(int(i));
    int n = int(sys_.unknowns.size());
    int rank = sys_.rankAt(x, blocks);
    rep.designDof = n - rank;
    int generic = sys_.genericRank(x, blocks);
    if (generic != rank) {
        rep.unreliable = true;
        rep.unreliableReason =
            "count unreliable here: the geometry is at a special configuration (tangent, collinear or zero-size "
            "elements); nearby, the count would be " + std::to_string(n - generic) + " [DIAG-6]";
    } else if (double cond = sys_.conditioning(x, blocks); cond < kNearSingular) {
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
        case solver::UnknownRole::Aux: return 2;
        }
        return 3;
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
    // Merged unknowns: show one name for a shared value.
    std::map<int, std::vector<int>> shared;
    for (int b : blocks)
        for (auto [a, c] : sys_.blocks[size_t(b)].merges) {
            shared[a].push_back(c);
            shared[c].push_back(a);
        }
    std::map<int, DofGroup> groups;
    std::map<int, std::set<int>> groupUnknowns;
    for (Eigen::Index r = 0; r < k; ++r) {
        int g = find(int(r));
        groups[g].dof++;
        for (int j : supports[size_t(r)]) groupUnknowns[g].insert(j);
    }
    for (auto& [g, grp] : groups) {
        std::set<int> shown;
        std::set<std::string> owners;
        for (int j : groupUnknowns[g]) {
            const auto& u = sys_.unknowns[size_t(j)];
            if (u.role == solver::UnknownRole::Aux) continue;
            bool skip = false;
            for (int other : shared[j])
                if (shown.count(other)) skip = true;
            if (skip) continue;
            shown.insert(j);
            std::string label = u.path;
            if (!shared[j].empty()) {
                label += " (shared with";
                for (int other : shared[j]) label += " " + sys_.unknowns[size_t(other)].path;
                label += ")";
            }
            grp.members.push_back(label);
            owners.insert(u.owner);
        }
        if (grp.members.empty()) continue;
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

std::string DofReport::text(const std::string& component) const {
    std::ostringstream o;
    o << "design DOF " << designDof;
    if (!component.empty()) o << " in " << component;
    if (designDof == 0) o << " (fully constrained)";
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
