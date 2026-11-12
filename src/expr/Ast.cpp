#include "expr/Ast.h"

#include <charconv>
#include <cmath>

namespace rc::expr {

NodePtr Node::makeNumber(double v, std::string unit, int col) {
    auto n = std::make_shared<Node>();
    n->kind = NodeKind::Number; n->number = v; n->unit = std::move(unit); n->column = col;
    return n;
}
NodePtr Node::makeBool(bool b, int col) {
    auto n = std::make_shared<Node>();
    n->kind = NodeKind::Bool; n->boolean = b; n->column = col;
    return n;
}
NodePtr Node::makeName(std::string path, int col) {
    auto n = std::make_shared<Node>();
    n->kind = NodeKind::Name; n->name = std::move(path); n->column = col;
    return n;
}
NodePtr Node::makeUnary(UnOp op, NodePtr a, int col) {
    auto n = std::make_shared<Node>();
    n->kind = NodeKind::Unary; n->unop = op; n->args = {std::move(a)}; n->column = col;
    return n;
}
NodePtr Node::makeBinary(BinOp op, NodePtr a, NodePtr b, int col) {
    auto n = std::make_shared<Node>();
    n->kind = NodeKind::Binary; n->binop = op; n->args = {std::move(a), std::move(b)}; n->column = col;
    return n;
}
NodePtr Node::makeCall(std::string fn, std::vector<NodePtr> args, int col) {
    auto n = std::make_shared<Node>();
    n->kind = NodeKind::Call; n->name = std::move(fn); n->args = std::move(args); n->column = col;
    return n;
}
NodePtr Node::makeCond(NodePtr c, NodePtr t, NodePtr e, int col) {
    auto n = std::make_shared<Node>();
    n->kind = NodeKind::Cond; n->args = {std::move(c), std::move(t), std::move(e)}; n->column = col;
    return n;
}

std::string formatNumber(double v) {
    if (v == 0.0) return "0";
    char buf[64];
    auto res = std::to_chars(buf, buf + sizeof buf, v);
    return std::string(buf, res.ptr);
}

namespace {

// Precedence, higher binds tighter. Mirrors Parser.yy.
int precedence(const Node& n) {
    switch (n.kind) {
    case NodeKind::Cond: return 1;
    case NodeKind::Binary:
        switch (n.binop) {
        case BinOp::Or: return 2;
        case BinOp::And: return 3;
        case BinOp::Lt: case BinOp::Le: case BinOp::Gt: case BinOp::Ge:
        case BinOp::Eq: case BinOp::Ne: return 5;
        case BinOp::Add: case BinOp::Sub: return 6;
        case BinOp::Mul: case BinOp::Div: return 7;
        case BinOp::Pow: return 9;
        }
        break;
    case NodeKind::Unary: return n.unop == UnOp::Not ? 4 : 8;
    default: return 10;
    }
    return 10;
}

const char* binText(BinOp op) {
    switch (op) {
    case BinOp::Add: return " + ";
    case BinOp::Sub: return " - ";
    case BinOp::Mul: return " * ";
    case BinOp::Div: return " / ";
    case BinOp::Pow: return "^";
    case BinOp::And: return " and ";
    case BinOp::Or: return " or ";
    case BinOp::Lt: return " < ";
    case BinOp::Le: return " <= ";
    case BinOp::Gt: return " > ";
    case BinOp::Ge: return " >= ";
    case BinOp::Eq: return " == ";
    case BinOp::Ne: return " != ";
    }
    return "?";
}

void print(const NodePtr& n, std::string& out);

void printChild(const NodePtr& child, int parentPrec, bool needStrict, std::string& out) {
    int p = precedence(*child);
    bool paren = needStrict ? p <= parentPrec : p < parentPrec;
    if (paren) out += '(';
    print(child, out);
    if (paren) out += ')';
}

void print(const NodePtr& n, std::string& out) {
    switch (n->kind) {
    case NodeKind::Number:
        out += formatNumber(n->number);
        out += n->unit;
        break;
    case NodeKind::Bool:
        out += n->boolean ? "true" : "false";
        break;
    case NodeKind::Name:
        out += n->name;
        break;
    case NodeKind::Unary:
        out += n->unop == UnOp::Neg ? "-" : "not ";
        printChild(n->args[0], precedence(*n), false, out);
        break;
    case NodeKind::Binary: {
        int p = precedence(*n);
        bool rightAssoc = n->binop == BinOp::Pow;
        bool nonAssoc = p == 5;
        printChild(n->args[0], p, rightAssoc || nonAssoc, out);
        out += binText(n->binop);
        printChild(n->args[1], p, !rightAssoc, out);
        break;
    }
    case NodeKind::Call:
        out += n->name;
        out += '(';
        for (size_t i = 0; i < n->args.size(); ++i) {
            if (i) out += ", ";
            print(n->args[i], out);
        }
        out += ')';
        break;
    case NodeKind::Cond:
        printChild(n->args[0], 1, true, out);
        out += " ? ";
        printChild(n->args[1], 1, true, out);
        out += " : ";
        printChild(n->args[2], 1, false, out);
        break;
    }
}

} // namespace

std::string toText(const NodePtr& n) {
    std::string s;
    if (n) print(n, s);
    return s;
}

std::string toText(const Statement& s) {
    switch (s.kind) {
    case Statement::Kind::Expression: return toText(s.lhs);
    case Statement::Kind::Equation: return toText(s.lhs) + " = " + toText(s.rhs);
    case Statement::Kind::Definition: return s.defined + " := " + toText(s.rhs);
    }
    return {};
}

NodePtr renameNames(const NodePtr& n, const std::function<std::optional<std::string>(const std::string&)>& rename) {
    if (!n) return n;
    if (n->kind == NodeKind::Name) {
        if (auto r = rename(n->name)) return Node::makeName(*r, n->column);
        return n;
    }
    if (n->args.empty()) return n;
    auto copy = std::make_shared<Node>(*n);
    for (auto& a : copy->args) a = renameNames(a, rename);
    return copy;
}

Statement renameNames(const Statement& s, const std::function<std::optional<std::string>(const std::string&)>& rename) {
    Statement r = s;
    r.lhs = renameNames(s.lhs, rename);
    r.rhs = renameNames(s.rhs, rename);
    if (s.kind == Statement::Kind::Definition)
        if (auto d = rename(s.defined)) r.defined = *d;
    return r;
}

void collectNames(const NodePtr& n, std::vector<std::string>& out) {
    if (!n) return;
    if (n->kind == NodeKind::Name) out.push_back(n->name);
    for (auto& a : n->args) collectNames(a, out);
}

std::vector<std::string> collectNames(const Statement& s) {
    std::vector<std::string> out;
    if (s.kind == Statement::Kind::Definition) out.push_back(s.defined);
    collectNames(s.lhs, out);
    collectNames(s.rhs, out);
    return out;
}

bool containsCall(const NodePtr& n, const std::vector<std::string>& functions, std::string* found) {
    if (!n) return false;
    if (n->kind == NodeKind::Call) {
        for (auto& f : functions)
            if (n->name == f) { if (found) *found = f; return true; }
    }
    for (auto& a : n->args)
        if (containsCall(a, functions, found)) return true;
    return false;
}

} // namespace rc::expr
