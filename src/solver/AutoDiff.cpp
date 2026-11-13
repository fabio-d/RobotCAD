#include <algorithm>
#include <functional>
#include "solver/AutoDiff.h"

#include <bit>
#include <cmath>

namespace rc::ad {

namespace {
double apply(Op op, double a, double b, int n) {
    switch (op) {
    case Op::Add: return a + b;
    case Op::Sub: return a - b;
    case Op::Mul: return a * b;
    case Op::Div: return a / b;
    case Op::Neg: return -a;
    case Op::Sqrt: return std::sqrt(a);
    case Op::Sin: return std::sin(a);
    case Op::Cos: return std::cos(a);
    case Op::Tan: return std::tan(a);
    case Op::Asin: return std::asin(a);
    case Op::Acos: return std::acos(a);
    case Op::Atan: return std::atan(a);
    case Op::Atan2: return std::atan2(a, b);
    case Op::Abs: return std::fabs(a);
    case Op::Min: return a < b ? a : b;
    case Op::Max: return a > b ? a : b;
    case Op::PowI: {
        double r = 1.0;
        int e = n < 0 ? -n : n;
        for (int i = 0; i < e; ++i) r *= a;
        return n < 0 ? 1.0 / r : r;
    }
    default: return 0.0;
    }
}
} // namespace

int Graph::constant(double v) {
    auto key = std::bit_cast<std::uint64_t>(v);
    auto it = constNodes_.find(key);
    if (it != constNodes_.end()) return it->second;
    nodes_.push_back({Op::Const, -1, -1, v});
    int id = int(nodes_.size()) - 1;
    constNodes_[key] = id;
    return id;
}

int Graph::variable(int unknown) {
    auto it = varNodes_.find(unknown);
    if (it != varNodes_.end()) return it->second;
    nodes_.push_back({Op::Var, unknown, -1, 0.0});
    int id = int(nodes_.size()) - 1;
    varNodes_[unknown] = id;
    return id;
}

int Graph::unary(Op op, int a) {
    if (isConstant(a)) return constant(apply(op, constantValue(a), 0.0, 0));
    nodes_.push_back({op, a, -1, 0.0});
    return int(nodes_.size()) - 1;
}

int Graph::binary(Op op, int a, int b) {
    if (isConstant(a) && isConstant(b)) return constant(apply(op, constantValue(a), constantValue(b), 0));
    // Cheap identities keep graphs small.
    if (op == Op::Add) {
        if (isConstant(a) && constantValue(a) == 0.0) return b;
        if (isConstant(b) && constantValue(b) == 0.0) return a;
    } else if (op == Op::Sub) {
        if (isConstant(b) && constantValue(b) == 0.0) return a;
    } else if (op == Op::Mul) {
        if (isConstant(a) && constantValue(a) == 1.0) return b;
        if (isConstant(b) && constantValue(b) == 1.0) return a;
        if ((isConstant(a) && constantValue(a) == 0.0) || (isConstant(b) && constantValue(b) == 0.0))
            return constant(0.0);
    } else if (op == Op::Div) {
        if (isConstant(b) && constantValue(b) == 1.0) return a;
    }
    nodes_.push_back({op, a, b, 0.0});
    return int(nodes_.size()) - 1;
}

int Graph::powi(int a, int n) {
    if (n == 1) return a;
    if (n == 0) return constant(1.0);
    if (isConstant(a)) return constant(apply(Op::PowI, constantValue(a), 0.0, n));
    nodes_.push_back({Op::PowI, a, n, 0.0});
    return int(nodes_.size()) - 1;
}

void Graph::evaluate(const std::vector<double>& x, std::vector<double>& v) const {
    v.resize(nodes_.size());
    for (size_t i = 0; i < nodes_.size(); ++i) {
        const Node& n = nodes_[i];
        switch (n.op) {
        case Op::Const: v[i] = n.c; break;
        case Op::Var: v[i] = x[size_t(n.a)]; break;
        case Op::PowI: v[i] = apply(n.op, v[size_t(n.a)], 0.0, n.b); break;
        default:
            v[i] = apply(n.op, v[size_t(n.a)], n.b >= 0 ? v[size_t(n.b)] : 0.0, 0);
        }
    }
}

double Graph::valueOf(int node, const std::vector<double>& x) const {
    std::vector<double> v;
    evaluate(x, v);
    return v[size_t(node)];
}

void Graph::gradient(int out, const std::vector<double>& v, std::vector<double>& adj,
                     std::vector<double>& row) const {
    adj.assign(size_t(out) + 1, 0.0);
    adj[size_t(out)] = 1.0;
    for (int i = out; i >= 0; --i) {
        double g = adj[size_t(i)];
        if (g == 0.0) continue;
        const Node& n = nodes_[size_t(i)];
        auto A = [&](double d) { adj[size_t(n.a)] += g * d; };
        auto B = [&](double d) { adj[size_t(n.b)] += g * d; };
        double a = n.a >= 0 && n.op != Op::Var ? v[size_t(n.a)] : 0.0;
        double b = n.b >= 0 && n.op != Op::PowI ? v[size_t(n.b)] : 0.0;
        switch (n.op) {
        case Op::Const: break;
        case Op::Var: row[size_t(n.a)] += g; break;
        case Op::Add: A(1); B(1); break;
        case Op::Sub: A(1); B(-1); break;
        case Op::Mul: A(b); B(a); break;
        case Op::Div: A(1.0 / b); B(-a / (b * b)); break;
        case Op::Neg: A(-1); break;
        case Op::Sqrt: A(a > 0 ? 0.5 / std::sqrt(a) : 0.0); break;
        case Op::Sin: A(std::cos(a)); break;
        case Op::Cos: A(-std::sin(a)); break;
        case Op::Tan: { double c = std::cos(a); A(1.0 / (c * c)); break; }
        case Op::Asin: A(1.0 / std::sqrt(std::max(1e-300, 1 - a * a))); break;
        case Op::Acos: A(-1.0 / std::sqrt(std::max(1e-300, 1 - a * a))); break;
        case Op::Atan: A(1.0 / (1 + a * a)); break;
        case Op::Atan2: {
            double d = a * a + b * b;
            if (d > 0) { A(b / d); B(-a / d); }
            break;
        }
        case Op::Abs: A(a >= 0 ? 1.0 : -1.0); break;
        case Op::Min: if (a <= b) A(1); else B(1); break;
        case Op::Max: if (a >= b) A(1); else B(1); break;
        case Op::PowI: A(n.b * apply(Op::PowI, a, 0.0, n.b - 1)); break;
        }
    }
}

const std::vector<int>& Graph::cone(int out) const {
    if (auto it = cones_.find(out); it != cones_.end()) return it->second;
    std::vector<int> nodes;
    if (coneMark_.size() < nodes_.size()) coneMark_.resize(nodes_.size(), 0);
    std::vector<int> stack{out};
    coneMark_[size_t(out)] = 1;
    while (!stack.empty()) {
        int i = stack.back();
        stack.pop_back();
        nodes.push_back(i);
        const Node& n = nodes_[size_t(i)];
        if (n.op == Op::Var || n.op == Op::Const) continue;
        for (int k : {n.a, n.op == Op::PowI ? -1 : n.b})
            if (k >= 0 && !coneMark_[size_t(k)]) {
                coneMark_[size_t(k)] = 1;
                stack.push_back(k);
            }
    }
    for (int i : nodes) coneMark_[size_t(i)] = 0;
    std::sort(nodes.begin(), nodes.end(), std::greater<int>());
    return cones_.emplace(out, std::move(nodes)).first->second;
}

void Graph::gradientTerms(int out, const std::vector<double>& v, std::vector<double>& adj,
                          std::vector<std::pair<int, double>>& terms) const {
    terms.clear();
    if (adj.size() < nodes_.size()) adj.resize(nodes_.size(), 0.0);
    const auto& nodes = cone(out);
    adj[size_t(out)] = 1.0;
    for (int i : nodes) {
        double g = adj[size_t(i)];
        if (g == 0.0) continue;
        const Node& n = nodes_[size_t(i)];
        auto A = [&](double d) { adj[size_t(n.a)] += g * d; };
        auto B = [&](double d) { adj[size_t(n.b)] += g * d; };
        double a = n.a >= 0 && n.op != Op::Var ? v[size_t(n.a)] : 0.0;
        double b = n.b >= 0 && n.op != Op::PowI ? v[size_t(n.b)] : 0.0;
        switch (n.op) {
        case Op::Const: break;
        case Op::Var: terms.emplace_back(n.a, g); break;
        case Op::Add: A(1); B(1); break;
        case Op::Sub: A(1); B(-1); break;
        case Op::Mul: A(b); B(a); break;
        case Op::Div: A(1.0 / b); B(-a / (b * b)); break;
        case Op::Neg: A(-1); break;
        case Op::Sqrt: A(a > 0 ? 0.5 / std::sqrt(a) : 0.0); break;
        case Op::Sin: A(std::cos(a)); break;
        case Op::Cos: A(-std::sin(a)); break;
        case Op::Tan: { double c = std::cos(a); A(1.0 / (c * c)); break; }
        case Op::Asin: A(1.0 / std::sqrt(std::max(1e-300, 1 - a * a))); break;
        case Op::Acos: A(-1.0 / std::sqrt(std::max(1e-300, 1 - a * a))); break;
        case Op::Atan: A(1.0 / (1 + a * a)); break;
        case Op::Atan2: {
            double d = a * a + b * b;
            if (d > 0) { A(b / d); B(-a / d); }
            break;
        }
        case Op::Abs: A(a >= 0 ? 1.0 : -1.0); break;
        case Op::Min: if (a <= b) A(1); else B(1); break;
        case Op::Max: if (a >= b) A(1); else B(1); break;
        case Op::PowI: A(n.b * apply(Op::PowI, a, 0.0, n.b - 1)); break;
        }
    }
    for (int i : nodes) adj[size_t(i)] = 0.0;
}

void Graph::dependencies(int out, std::vector<int>& unknowns) const {
    std::vector<char> live(size_t(out) + 1, 0);
    live[size_t(out)] = 1;
    for (int i = out; i >= 0; --i) {
        if (!live[size_t(i)]) continue;
        const Node& n = nodes_[size_t(i)];
        if (n.op == Op::Var) { unknowns.push_back(n.a); continue; }
        if (n.op == Op::Const) continue;
        if (n.a >= 0) live[size_t(n.a)] = 1;
        if (n.b >= 0 && n.op != Op::PowI) live[size_t(n.b)] = 1;
    }
}

Var operator+(Var a, Var b) { return {a.g, a.g->binary(Op::Add, a.id, b.id)}; }
Var operator-(Var a, Var b) { return {a.g, a.g->binary(Op::Sub, a.id, b.id)}; }
Var operator*(Var a, Var b) { return {a.g, a.g->binary(Op::Mul, a.id, b.id)}; }
Var operator/(Var a, Var b) { return {a.g, a.g->binary(Op::Div, a.id, b.id)}; }
Var operator-(Var a) { return {a.g, a.g->unary(Op::Neg, a.id)}; }
Var operator+(Var a, double b) { return a + constant(*a.g, b); }
Var operator-(Var a, double b) { return a - constant(*a.g, b); }
Var operator*(Var a, double b) { return a * constant(*a.g, b); }
Var operator/(Var a, double b) { return a / constant(*a.g, b); }
Var operator+(double a, Var b) { return constant(*b.g, a) + b; }
Var operator-(double a, Var b) { return constant(*b.g, a) - b; }
Var operator*(double a, Var b) { return constant(*b.g, a) * b; }
Var operator/(double a, Var b) { return constant(*b.g, a) / b; }
Var sqrt(Var a) { return {a.g, a.g->unary(Op::Sqrt, a.id)}; }
Var sin(Var a) { return {a.g, a.g->unary(Op::Sin, a.id)}; }
Var cos(Var a) { return {a.g, a.g->unary(Op::Cos, a.id)}; }
Var tan(Var a) { return {a.g, a.g->unary(Op::Tan, a.id)}; }
Var asin(Var a) { return {a.g, a.g->unary(Op::Asin, a.id)}; }
Var acos(Var a) { return {a.g, a.g->unary(Op::Acos, a.id)}; }
Var atan(Var a) { return {a.g, a.g->unary(Op::Atan, a.id)}; }
Var atan2(Var y, Var x) { return {y.g, y.g->binary(Op::Atan2, y.id, x.id)}; }
Var abs(Var a) { return {a.g, a.g->unary(Op::Abs, a.id)}; }
Var min(Var a, Var b) { return {a.g, a.g->binary(Op::Min, a.id, b.id)}; }
Var max(Var a, Var b) { return {a.g, a.g->binary(Op::Max, a.id, b.id)}; }
Var powi(Var a, int n) { return {a.g, a.g->powi(a.id, n)}; }

} // namespace rc::ad
