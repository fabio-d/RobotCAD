#include "expr/Semantics.h"

#include <algorithm>
#include <map>

namespace rc::expr {

const char* kindName(ValueKind k) {
    switch (k) {
    case ValueKind::Scalar: return "number";
    case ValueKind::Bool: return "boolean";
    case ValueKind::Point: return "point";
    case ValueKind::Line: return "line";
    case ValueKind::Circle: return "circle or arc";
    }
    return "?";
}

namespace detail {
double unitFactor(const Node& n) {
    auto u = lookupUnit(n.unit);
    return u ? u->factor : 1.0;
}
} // namespace detail

namespace {

size_t editDistance(const std::string& a, const std::string& b) {
    std::vector<size_t> prev(b.size() + 1), cur(b.size() + 1);
    for (size_t j = 0; j <= b.size(); ++j) prev[j] = j;
    for (size_t i = 1; i <= a.size(); ++i) {
        cur[0] = i;
        for (size_t j = 1; j <= b.size(); ++j) {
            size_t sub = prev[j - 1] + (a[i - 1] == b[j - 1] ? 0 : 1);
            cur[j] = std::min({prev[j] + 1, cur[j - 1] + 1, sub});
        }
        std::swap(prev, cur);
    }
    return prev[b.size()];
}

struct Fail {
    std::string message;
    int column;
};

class Checker {
public:
    Checker(const SymbolTable& s, Phase p) : symbols(s), phase(p) {}
    const SymbolTable& symbols;
    Phase phase;
    std::vector<std::string> warnings;

    TypeInfo scalar(Dim d, bool solved) { return {ValueKind::Scalar, d, solved}; }
    // A bare 0 meeting a quantity takes its unit.
    static void unify(TypeInfo& a, TypeInfo& b) {
        if (a.kind != ValueKind::Scalar || b.kind != ValueKind::Scalar) return;
        if (a.zero && !b.zero) a.dim = b.dim;
        else if (b.zero && !a.zero) b.dim = a.dim;
    }
    TypeInfo boolean(bool solved) { return {ValueKind::Bool, kNone, solved}; }

    [[noreturn]] void fail(const Node& n, const std::string& m) { throw Fail{m, n.column}; }

    void requireScalar(const Node& n, const TypeInfo& t, const char* what) {
        if (t.kind != ValueKind::Scalar)
            fail(n, std::string(what) + " needs a number, but `" + toText(std::make_shared<Node>(n)) +
                        "` is a " + kindName(t.kind));
    }
    void requireBool(const Node& n, const TypeInfo& t, const char* what) {
        if (t.kind != ValueKind::Bool)
            fail(n, std::string(what) + " needs a true/false value, but got a " + kindName(t.kind));
    }
    void forbidOverSolved(const Node& n, bool solved, const std::string& what) {
        if (phase == Phase::Solve && solved)
            fail(n, what + " is not allowed over dimensions or sketch geometry; it is allowed over parameters "
                           "(see guide \"expressions\")");
    }

    TypeInfo check(const NodePtr& np) {
        const Node& n = *np;
        switch (n.kind) {
        case NodeKind::Number: {
            auto u = lookupUnit(n.unit);
            if (!u) fail(n, "unknown unit `" + n.unit + "`; known units: " + knownUnitsText());
            TypeInfo t = scalar(u->dim, false);
            t.zero = n.unit.empty() && n.number == 0.0;   // `0` fits any unit
            return t;
        }
        case NodeKind::Bool: return boolean(false);
        case NodeKind::Name: {
            if (n.name == "pi") return scalar(kNone, false);
            auto s = symbols.lookup(n.name);
            if (!s) {
                std::string m = "unknown name `" + n.name + "`";
                if (auto why = symbols.explainUnknown(n.name)) m += "; " + *why;
                else {
                    auto sug = suggestNames(n.name, symbols.visibleNames());
                    if (!sug.empty()) {
                        m += "; did you mean ";
                        for (size_t i = 0; i < sug.size(); ++i) m += (i ? ", `" : "`") + sug[i] + "`";
                        m += "?";
                    }
                }
                fail(n, m);
            }
            if (phase == Phase::Parameter && s->solved)
                fail(n, "`" + n.name + "` is a solved value (a dimension or sketch geometry); a parameter may depend "
                        "only on other parameters [EVAL-2] (see guide \"expressions\")");
            return {s->kind, s->dim, s->solved};
        }
        case NodeKind::Unary: {
            auto a = check(n.args[0]);
            if (n.unop == UnOp::Not) {
                requireBool(n, a, "`not`");
                forbidOverSolved(n, a.solved, "`not`");
                return boolean(a.solved);
            }
            requireScalar(n, a, "unary `-`");
            return a;
        }
        case NodeKind::Cond: {
            auto c = check(n.args[0]);
            requireBool(*n.args[0], c, "a conditional");
            auto t = check(n.args[1]);
            auto e = check(n.args[2]);
            forbidOverSolved(n, c.solved || t.solved || e.solved, "a conditional (`? :`)");
            unify(t, e);
            if (t.kind != e.kind || t.dim != e.dim)
                fail(n, "both branches of a conditional must have the same type and unit (" + dimName(t.dim) +
                            " vs " + dimName(e.dim) + ")");
            return {t.kind, t.dim, c.solved || t.solved || e.solved};
        }
        case NodeKind::Binary: return checkBinary(n);
        case NodeKind::Call: return checkCall(n);
        }
        fail(n, "invalid expression");
    }

    TypeInfo checkBinary(const Node& n) {
        auto a = check(n.args[0]);
        auto b = check(n.args[1]);
        bool solved = a.solved || b.solved;
        switch (n.binop) {
        case BinOp::And:
        case BinOp::Or:
            requireBool(*n.args[0], a, "`and`/`or`");
            requireBool(*n.args[1], b, "`and`/`or`");
            forbidOverSolved(n, solved, "`and`/`or`");
            return boolean(solved);
        case BinOp::Lt: case BinOp::Le: case BinOp::Gt: case BinOp::Ge:
        case BinOp::Eq: case BinOp::Ne:
            if (a.kind == ValueKind::Bool && b.kind == ValueKind::Bool &&
                (n.binop == BinOp::Eq || n.binop == BinOp::Ne)) {
                forbidOverSolved(n, solved, "a comparison");
                return boolean(solved);
            }
            requireScalar(*n.args[0], a, "a comparison");
            requireScalar(*n.args[1], b, "a comparison");
            unify(a, b);
            if (a.dim != b.dim)
                fail(n, "cannot compare " + dimName(a.dim) + " with " + dimName(b.dim) + " (unit mismatch)");
            forbidOverSolved(n, solved, "a comparison");
            return boolean(solved);
        case BinOp::Add:
        case BinOp::Sub:
            requireScalar(*n.args[0], a, "`+`/`-`");
            requireScalar(*n.args[1], b, "`+`/`-`");
            unify(a, b);
            if (a.dim != b.dim)
                fail(n, "unit mismatch: cannot add or subtract " + dimName(a.dim) + " and " + dimName(b.dim) +
                            " (see guide \"expressions\")");
            {
                TypeInfo t = scalar(a.dim, solved);
                t.zero = a.zero && b.zero;
                return t;
            }
        case BinOp::Mul:
            requireScalar(*n.args[0], a, "`*`");
            requireScalar(*n.args[1], b, "`*`");
            return scalar(a.dim * b.dim, solved);
        case BinOp::Div:
            requireScalar(*n.args[0], a, "`/`");
            requireScalar(*n.args[1], b, "`/`");
            return scalar(a.dim / b.dim, solved);
        case BinOp::Pow: {
            requireScalar(*n.args[0], a, "`^`");
            requireScalar(*n.args[1], b, "`^`");
            if (!b.dim.dimensionless()) fail(n, "the exponent of `^` must have no unit");
            if (b.solved) fail(n, "the exponent of `^` must not depend on a solved value");
            if (a.dim.dimensionless()) return scalar(kNone, solved);
            // Base with a unit: the exponent must be an integer literal.
            const Node& e = *n.args[1];
            double v = 0;
            if (e.kind == NodeKind::Number) v = e.number;
            else if (e.kind == NodeKind::Unary && e.unop == UnOp::Neg && e.args[0]->kind == NodeKind::Number)
                v = -e.args[0]->number;
            else fail(n, "a quantity with a unit can only be raised to an integer literal power");
            if (v != std::round(v)) fail(n, "a quantity with a unit can only be raised to an integer power; use sqrt()");
            return scalar(a.dim.pow(int(v)), solved);
        }
        }
        fail(n, "invalid operator");
    }

    TypeInfo checkCall(const Node& n) {
        std::vector<TypeInfo> args;
        for (auto& a : n.args) args.push_back(check(a));
        bool solved = std::any_of(args.begin(), args.end(), [](auto& t) { return t.solved; });
        auto arity = [&](size_t k) {
            if (args.size() != k)
                fail(n, "`" + n.name + "` takes " + std::to_string(k) + " argument" + (k == 1 ? "" : "s") + ", got " +
                            std::to_string(args.size()));
        };
        auto argScalar = [&](size_t i) { requireScalar(*n.args[i], args[i], ("`" + n.name + "`").c_str()); };
        auto argKind = [&](size_t i, ValueKind k) {
            if (args[i].kind != k)
                fail(*n.args[i], "argument " + std::to_string(i + 1) + " of `" + n.name + "` must be a " + kindName(k) +
                                     ", got a " + kindName(args[i].kind));
        };
        const std::string& f = n.name;
        if (f == "sqrt") {
            arity(1); argScalar(0);
            Dim d = args[0].dim;
            if (d.length % 2 || d.angle % 2) fail(n, "sqrt of " + dimName(d) + " has no valid unit");
            return scalar({d.length / 2, d.angle / 2}, solved);
        }
        if (f == "sin" || f == "cos" || f == "tan") {
            arity(1); argScalar(0);
            if (args[0].dim != kAngle && args[0].dim != kNone)
                fail(n, "`" + f + "` needs an angle (deg or rad), got " + dimName(args[0].dim));
            return scalar(kNone, solved);
        }
        if (f == "asin" || f == "acos" || f == "atan") {
            arity(1); argScalar(0);
            if (!args[0].dim.dimensionless()) fail(n, "`" + f + "` needs a number without unit");
            return scalar(kAngle, solved);
        }
        if (f == "atan2") {
            arity(2); argScalar(0); argScalar(1);
            if (args[0].dim != args[1].dim) fail(n, "both arguments of `atan2` must have the same unit");
            return scalar(kAngle, solved);
        }
        if (f == "abs" || f == "min" || f == "max") {
            arity(f == "abs" ? 1 : 2);
            for (size_t i = 0; i < args.size(); ++i) argScalar(i);
            if (args.size() == 2 && args[0].dim != args[1].dim) fail(n, "both arguments of `" + f + "` must have the same unit");
            if (phase == Phase::Solve && solved)
                warnings.push_back("`" + f + "` over solved values has a kink where the solver can stall and DOF "
                                   "counts become unreliable; prefer a smooth formulation [EXPR-3]");
            return scalar(args[0].dim, solved);
        }
        if (f == "floor" || f == "ceil" || f == "round" || f == "mod") {
            arity(f == "mod" ? 2 : 1);
            for (size_t i = 0; i < args.size(); ++i) argScalar(i);
            if (args.size() == 2 && args[0].dim != args[1].dim) fail(n, "both arguments of `mod` must have the same unit");
            forbidOverSolved(n, solved, "`" + f + "`");
            return scalar(args[0].dim, solved);
        }
        if (f == "length") {
            arity(1); argKind(0, ValueKind::Line);
            return scalar(kLength, solved);
        }
        if (f == "distance" || f == "signed_distance") {
            arity(2); argKind(0, ValueKind::Point);
            if (args[1].kind != ValueKind::Point && args[1].kind != ValueKind::Line)
                fail(*n.args[1], "the second argument of `" + f + "` must be a point or a line");
            if (f == "signed_distance" && args[1].kind != ValueKind::Line)
                fail(*n.args[1], "`signed_distance` measures from a point to a line");
            if (f == "distance" && args[1].kind == ValueKind::Line && phase == Phase::Solve)
                warnings.push_back("`distance(point, line)` is unsigned and has a kink on the line; prefer "
                                   "`signed_distance` in equations");
            return scalar(kLength, solved);
        }
        if (f == "angle") {
            arity(2); argKind(0, ValueKind::Line); argKind(1, ValueKind::Line);
            return scalar(kAngle, solved);
        }
        static const std::vector<std::string> known = {"sqrt", "sin", "cos", "tan", "asin", "acos", "atan", "atan2",
                                                       "abs", "min", "max", "floor", "ceil", "round", "mod",
                                                       "length", "distance", "signed_distance", "angle"};
        std::string m = "unknown function `" + f + "`";
        auto sug = suggestNames(f, known);
        if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
        fail(n, m);
    }
};

} // namespace

std::vector<std::string> suggestNames(const std::string& wrong, const std::vector<std::string>& candidates, size_t max) {
    std::vector<std::pair<size_t, std::string>> scored;
    for (auto& c : candidates) {
        size_t d = editDistance(wrong, c);
        // Also match on the last path segment, so "radus" finds "outline.radius".
        auto dot = c.rfind('.');
        if (dot != std::string::npos) d = std::min(d, editDistance(wrong, c.substr(dot + 1)) + 1);
        size_t limit = std::max<size_t>(2, wrong.size() / 3);
        if (d <= limit) scored.push_back({d, c});
    }
    std::sort(scored.begin(), scored.end());
    std::vector<std::string> out;
    for (auto& [d, c] : scored) {
        if (out.size() >= max) break;
        out.push_back(c);
    }
    return out;
}

CheckResult typeCheck(const NodePtr& n, const SymbolTable& symbols, Phase phase) {
    CheckResult r;
    Checker c(symbols, phase);
    try {
        r.type = c.check(n);
    } catch (const Fail& f) {
        r.error = f.message;
        r.column = f.column;
    }
    r.warnings = std::move(c.warnings);
    return r;
}

CheckResult typeCheck(const Statement& s, const SymbolTable& symbols, Phase phase) {
    CheckResult r;
    Checker c(symbols, phase);
    try {
        if (s.kind == Statement::Kind::Expression) {
            r.type = c.check(s.lhs);
        } else if (s.kind == Statement::Kind::Equation) {
            auto a = c.check(s.lhs);
            auto b = c.check(s.rhs);
            if (a.kind != ValueKind::Scalar || b.kind != ValueKind::Scalar)
                throw Fail{"both sides of an equation must be numbers", s.lhs->column};
            Checker::unify(a, b);
            if (a.dim != b.dim)
                throw Fail{"unit mismatch: the left side is " + dimName(a.dim) + " and the right side is " +
                               dimName(b.dim) + " (see guide \"expressions\")",
                           s.rhs->column};
            r.type = TypeInfo{ValueKind::Scalar, a.dim, a.solved || b.solved};
        } else {
            auto b = c.check(s.rhs);
            if (b.kind != ValueKind::Scalar) throw Fail{"a definition must have a number on its right side", s.rhs->column};
            if (auto d = symbols.lookup(s.defined)) {
                if (b.zero) b.dim = d->dim;
                if (d->dim != b.dim)
                    throw Fail{"unit mismatch: `" + s.defined + "` is " + dimName(d->dim) + " but the right side is " +
                                   dimName(b.dim),
                               s.rhs->column};
            }
            r.type = b;
        }
    } catch (const Fail& f) {
        r.error = f.message;
        r.column = f.column;
    }
    r.warnings = std::move(c.warnings);
    return r;
}

} // namespace rc::expr
