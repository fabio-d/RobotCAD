// Reverse-mode automatic differentiation over an expression graph.
// The solver builds every residual as a node of one Graph; Jacobian rows come
// from one reverse sweep per residual. Derivatives are exact, not finite
// differences (design decision in section 1.3).
#pragma once

#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace rc::ad {

enum class Op : std::uint8_t {
    Const, Var, Add, Sub, Mul, Div, Neg,
    Sqrt, Sin, Cos, Tan, Asin, Acos, Atan, Atan2, Abs, Min, Max, PowI
};

struct Node {
    Op op = Op::Const;
    int a = -1;      // first operand, or the unknown index for Var
    int b = -1;      // second operand, or the exponent for PowI
    double c = 0.0;  // Const value
};

class Graph {
public:
    int constant(double v);
    int variable(int unknown);
    int unary(Op op, int a);
    int binary(Op op, int a, int b);
    int powi(int a, int n);

    size_t size() const { return nodes_.size(); }
    const Node& node(int i) const { return nodes_[size_t(i)]; }
    bool isConstant(int i) const { return nodes_[size_t(i)].op == Op::Const; }
    double constantValue(int i) const { return nodes_[size_t(i)].c; }

    // Values of all nodes for the unknown vector x.
    void evaluate(const std::vector<double>& x, std::vector<double>& values) const;
    // Value of a single node (evaluates the whole prefix of the graph).
    double valueOf(int node, const std::vector<double>& x) const;
    // Adds d(node)/d(x_j) into row[j] for all unknowns j. `values` from evaluate().
    void gradient(int node, const std::vector<double>& values, std::vector<double>& scratch,
                  std::vector<double>& row) const;
    // Unknown indices that `node` depends on.
    void dependencies(int node, std::vector<int>& unknowns) const;
    // [PERF-7] The nodes `node` depends on (itself included), in descending order. Cached: a node
    // never changes once added. Not thread safe (a Graph belongs to one System, used by one thread).
    const std::vector<int>& cone(int node) const;
    // The same derivatives as gradient(), sweeping only cone(node): (unknown, d) terms in the order
    // gradient() adds them. `adj` is scratch of size() zeros, left zero.
    void gradientTerms(int node, const std::vector<double>& values, std::vector<double>& adj,
                       std::vector<std::pair<int, double>>& terms) const;

private:
    std::vector<Node> nodes_;
    std::unordered_map<int, int> varNodes_;
    std::unordered_map<std::uint64_t, int> constNodes_;
    mutable std::unordered_map<int, std::vector<int>> cones_;
    mutable std::vector<char> coneMark_;
};

// A value in a Graph, with arithmetic operators.
struct Var {
    Graph* g = nullptr;
    int id = -1;
};

Var operator+(Var a, Var b);
Var operator-(Var a, Var b);
Var operator*(Var a, Var b);
Var operator/(Var a, Var b);
Var operator-(Var a);
Var operator+(Var a, double b);
Var operator-(Var a, double b);
Var operator*(Var a, double b);
Var operator/(Var a, double b);
Var operator+(double a, Var b);
Var operator-(double a, Var b);
Var operator*(double a, Var b);
Var operator/(double a, Var b);
Var sqrt(Var a);
Var sin(Var a);
Var cos(Var a);
Var tan(Var a);
Var asin(Var a);
Var acos(Var a);
Var atan(Var a);
Var atan2(Var y, Var x);
Var abs(Var a);
Var min(Var a, Var b);
Var max(Var a, Var b);
Var powi(Var a, int n);
inline Var constant(Graph& g, double v) { return {&g, g.constant(v)}; }

} // namespace rc::ad
