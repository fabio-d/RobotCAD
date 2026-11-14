// Type checking and evaluation of expressions.
//
// Phases [EXPR-2..4]:
//   Parameter - only parameters; full language (floor, round, mod, conditionals).
//   Solve     - over dimensions and sketch geometry: arithmetic, powers, roots,
//               trigonometry, distances and angles. min/max/abs are accepted with
//               a warning. floor/round/ceil/mod, conditionals and comparisons are
//               rejected when they depend on a solved value.
//   Check     - read-only tests after solving; everything is allowed.
#pragma once

#include "expr/Ast.h"
#include "expr/Units.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace rc::expr {

enum class Phase { Parameter, Solve, Check };
enum class ValueKind { Scalar, Bool, Point, Line, Circle };

const char* kindName(ValueKind k);

struct Symbol {
    ValueKind kind = ValueKind::Scalar;
    Dim dim;
    bool solved = false;   // true for dimensions and sketch geometry (unknowns of the solver)
};

class SymbolTable {
public:
    virtual ~SymbolTable() = default;
    virtual std::optional<Symbol> lookup(const std::string& path) const = 0;
    // All names visible here, for "did you mean" suggestions [REP-5].
    virtual std::vector<std::string> visibleNames() const { return {}; }
    // Optional extra explanation for an unknown name (e.g. "member is private").
    virtual std::optional<std::string> explainUnknown(const std::string&) const { return std::nullopt; }
};

struct TypeInfo {
    ValueKind kind = ValueKind::Scalar;
    Dim dim;
    bool solved = false;   // depends on a solved value
    bool zero = false;     // a bare literal 0: zero in any unit, it takes the unit of what it meets
};

struct CheckResult {
    std::optional<TypeInfo> type;
    std::string error;       // empty when ok
    int column = 0;
    std::vector<std::string> warnings;
    bool ok() const { return error.empty(); }
};

CheckResult typeCheck(const NodePtr& n, const SymbolTable& symbols, Phase phase);
// Equation: both sides scalar with equal units. Expression: any type.
// Definition: right side scalar; the defined name's unit must match if it exists.
CheckResult typeCheck(const Statement& s, const SymbolTable& symbols, Phase phase);

// Closest names for "did you mean" [REP-5].
std::vector<std::string> suggestNames(const std::string& wrong, const std::vector<std::string>& candidates, size_t max = 3);

// ---------------------------------------------------------------------------
// Evaluation, generic over the number type (double, or rc::ad::Var).
// ---------------------------------------------------------------------------

struct EvalError : std::runtime_error {
    int column;
    EvalError(const std::string& m, int c) : std::runtime_error(m), column(c) {}
};

template <class T>
struct Value {
    ValueKind kind = ValueKind::Scalar;
    T v[4]{};   // Scalar: v[0]; Point: x,y; Line: x1,y1,x2,y2; Circle: cx,cy,r
    bool b = false;
};

template <class T>
struct EvalContext {
    std::function<std::optional<Value<T>>(const std::string&)> lookup;
    std::function<T(double)> constant;
    std::function<double(const T&)> toDouble; // only needed for comparisons/conditionals
};

namespace detail {
double unitFactor(const Node& n);
using std::sqrt; using std::sin; using std::cos; using std::tan; using std::asin;
using std::acos; using std::atan; using std::atan2; using std::abs;
inline double powi(double a, int n) { return std::pow(a, n); }
inline double min(double a, double b) { return a < b ? a : b; }
inline double max(double a, double b) { return a > b ? a : b; }
inline double compareTolerance(double a, double b) { return 1e-6 * std::max({1.0, std::fabs(a), std::fabs(b)}); }
} // namespace detail

template <class T>
Value<T> evaluate(const NodePtr& n, const EvalContext<T>& ctx) {
    using namespace detail;
    auto scalar = [](T x) { Value<T> r; r.kind = ValueKind::Scalar; r.v[0] = x; return r; };
    auto boolean = [](bool x) { Value<T> r; r.kind = ValueKind::Bool; r.b = x; return r; };
    switch (n->kind) {
    case NodeKind::Number: return scalar(ctx.constant(n->number * unitFactor(*n)));
    case NodeKind::Bool: return boolean(n->boolean);
    case NodeKind::Name: {
        if (n->name == "pi") return scalar(ctx.constant(3.14159265358979323846));
        auto v = ctx.lookup(n->name);
        if (!v) throw EvalError("unknown name `" + n->name + "`", n->column);
        return *v;
    }
    case NodeKind::Unary: {
        auto a = evaluate(n->args[0], ctx);
        if (n->unop == UnOp::Not) return boolean(!a.b);
        return scalar(-a.v[0]);
    }
    case NodeKind::Cond: {
        auto c = evaluate(n->args[0], ctx);
        return c.b ? evaluate(n->args[1], ctx) : evaluate(n->args[2], ctx);
    }
    case NodeKind::Binary: {
        auto a = evaluate(n->args[0], ctx);
        if (n->binop == BinOp::And) { if (!a.b) return boolean(false); return boolean(evaluate(n->args[1], ctx).b); }
        if (n->binop == BinOp::Or) { if (a.b) return boolean(true); return boolean(evaluate(n->args[1], ctx).b); }
        auto b = evaluate(n->args[1], ctx);
        switch (n->binop) {
        case BinOp::Add: return scalar(a.v[0] + b.v[0]);
        case BinOp::Sub: return scalar(a.v[0] - b.v[0]);
        case BinOp::Mul: return scalar(a.v[0] * b.v[0]);
        case BinOp::Div: return scalar(a.v[0] / b.v[0]);
        case BinOp::Pow: {
            double e = ctx.toDouble(b.v[0]);
            int ie = int(std::lround(e));
            if (double(ie) != e) {
                if constexpr (std::is_same_v<T, double>) return scalar(std::pow(a.v[0], e));
                else throw EvalError("the exponent of `^` must be an integer; use sqrt() for square roots", n->column);
            }
            return scalar(powi(a.v[0], ie));
        }
        case BinOp::Lt: return boolean(ctx.toDouble(a.v[0]) < ctx.toDouble(b.v[0]));
        // [CHK-1] Solved values carry the solver's tiny error, so ==, !=, <= and >= compare within a
        // tolerance (1e-6 of the larger value, at least 1e-6 mm or rad): 45deg == 0.78539816339 holds.
        case BinOp::Le: return boolean(ctx.toDouble(a.v[0]) <= ctx.toDouble(b.v[0]) + compareTolerance(ctx.toDouble(a.v[0]), ctx.toDouble(b.v[0])));
        case BinOp::Gt: return boolean(ctx.toDouble(a.v[0]) > ctx.toDouble(b.v[0]));
        case BinOp::Ge: return boolean(ctx.toDouble(a.v[0]) >= ctx.toDouble(b.v[0]) - compareTolerance(ctx.toDouble(a.v[0]), ctx.toDouble(b.v[0])));
        case BinOp::Eq:
            if (a.kind == ValueKind::Bool) return boolean(a.b == b.b);
            return boolean(std::fabs(ctx.toDouble(a.v[0]) - ctx.toDouble(b.v[0])) <= compareTolerance(ctx.toDouble(a.v[0]), ctx.toDouble(b.v[0])));
        case BinOp::Ne:
            if (a.kind == ValueKind::Bool) return boolean(a.b != b.b);
            return boolean(std::fabs(ctx.toDouble(a.v[0]) - ctx.toDouble(b.v[0])) > compareTolerance(ctx.toDouble(a.v[0]), ctx.toDouble(b.v[0])));
        default: break;
        }
        break;
    }
    case NodeKind::Call: {
        std::vector<Value<T>> args;
        for (auto& a : n->args) args.push_back(evaluate(a, ctx));
        const std::string& f = n->name;
        auto x = [&](size_t i) { return args[i].v[0]; };
        if (f == "sqrt") return scalar(sqrt(x(0)));
        if (f == "sin") return scalar(sin(x(0)));
        if (f == "cos") return scalar(cos(x(0)));
        if (f == "tan") return scalar(tan(x(0)));
        if (f == "asin") return scalar(asin(x(0)));
        if (f == "acos") return scalar(acos(x(0)));
        if (f == "atan") return scalar(atan(x(0)));
        if (f == "atan2") return scalar(atan2(x(0), x(1)));
        if (f == "abs") return scalar(abs(x(0)));
        if (f == "min") return scalar(min(x(0), x(1)));
        if (f == "max") return scalar(max(x(0), x(1)));
        if (f == "floor") return scalar(ctx.constant(std::floor(ctx.toDouble(x(0)))));
        if (f == "ceil") return scalar(ctx.constant(std::ceil(ctx.toDouble(x(0)))));
        if (f == "round") return scalar(ctx.constant(std::round(ctx.toDouble(x(0)))));
        if (f == "mod") {
            double a = ctx.toDouble(x(0)), b = ctx.toDouble(x(1));
            return scalar(ctx.constant(a - b * std::floor(a / b)));
        }
        if (f == "length") {
            auto& l = args[0];
            return scalar(sqrt((l.v[2] - l.v[0]) * (l.v[2] - l.v[0]) + (l.v[3] - l.v[1]) * (l.v[3] - l.v[1])));
        }
        if (f == "distance" || f == "signed_distance") {
            auto& p = args[0];
            auto& q = args[1];
            if (q.kind == ValueKind::Point) {
                T dx = q.v[0] - p.v[0], dy = q.v[1] - p.v[1];
                return scalar(sqrt(dx * dx + dy * dy));
            }
            // point to line: signed by the line direction, positive on the left
            T dx = q.v[2] - q.v[0], dy = q.v[3] - q.v[1];
            T s = (dx * (p.v[1] - q.v[1]) - dy * (p.v[0] - q.v[0])) / sqrt(dx * dx + dy * dy);
            return scalar(f == "distance" ? abs(s) : s);
        }
        if (f == "angle") {
            auto& l1 = args[0];
            auto& l2 = args[1];
            T ax = l1.v[2] - l1.v[0], ay = l1.v[3] - l1.v[1];
            T bx = l2.v[2] - l2.v[0], by = l2.v[3] - l2.v[1];
            return scalar(atan2(ax * by - ay * bx, ax * bx + ay * by));
        }
        throw EvalError("unknown function `" + f + "`", n->column);
    }
    }
    throw EvalError("cannot evaluate", n->column);
}

} // namespace rc::expr
