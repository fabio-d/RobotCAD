// The abstract syntax tree of the expression language [EXPR-*].
// Expressions are stored in the design as text [XML-4]; this tree is what the
// text parses into. toText() prints the canonical form, so the same expression
// always serializes identically [XML-2].
#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rc::expr {

struct Node;
using NodePtr = std::shared_ptr<const Node>;

enum class NodeKind { Number, Bool, Name, Unary, Binary, Call, Cond };
enum class UnOp { Neg, Not };
enum class BinOp { Add, Sub, Mul, Div, Pow, And, Or, Lt, Le, Gt, Ge, Eq, Ne };

struct Node {
    NodeKind kind = NodeKind::Number;
    double number = 0.0;      // Number: the literal as written
    std::string unit;         // Number: unit suffix as written ("mm", "deg", "")
    bool boolean = false;     // Bool
    std::string name;         // Name: dotted path; Call: function name
    UnOp unop = UnOp::Neg;
    BinOp binop = BinOp::Add;
    std::vector<NodePtr> args; // operands, call arguments, or cond/then/else
    int column = 0;           // 1-based column of the node in the source text

    static NodePtr makeNumber(double v, std::string unit, int col);
    static NodePtr makeBool(bool b, int col);
    static NodePtr makeName(std::string path, int col);
    static NodePtr makeUnary(UnOp op, NodePtr a, int col);
    static NodePtr makeBinary(BinOp op, NodePtr a, NodePtr b, int col);
    static NodePtr makeCall(std::string fn, std::vector<NodePtr> args, int col);
    static NodePtr makeCond(NodePtr c, NodePtr t, NodePtr e, int col);
};

// A top-level statement:
//   Expression  - a value or a test ("a < b"), used for checks and defaults
//   Equation    - "lhs = rhs", two-way, removes one DOF [EXPR-5]
//   Definition  - "name := rhs", one-way, defines `name` [EXPR-5]
struct Statement {
    enum class Kind { Expression, Equation, Definition };
    Kind kind = Kind::Expression;
    NodePtr lhs;              // Expression: the expression; Equation: left side
    NodePtr rhs;              // Equation/Definition: right side
    std::string defined;      // Definition: the defined name
};

struct ParseError {
    std::string message;
    int column = 0;
};

struct ParseResult {
    std::optional<Statement> statement;
    std::optional<ParseError> error;
    bool ok() const { return statement.has_value(); }
};

// Parses one statement. Thread safe (reentrant scanner).
ParseResult parse(const std::string& text);

// Canonical printing.
std::string toText(const NodePtr& n);
std::string toText(const Statement& s);
std::string formatNumber(double v); // shortest text that round-trips exactly

// Rewrites every Name whose path is mapped by `rename` (returns nullopt to keep).
NodePtr renameNames(const NodePtr& n, const std::function<std::optional<std::string>(const std::string&)>& rename);
Statement renameNames(const Statement& s, const std::function<std::optional<std::string>(const std::string&)>& rename);

// All Name paths in the tree, in order of appearance (duplicates kept).
void collectNames(const NodePtr& n, std::vector<std::string>& out);
std::vector<std::string> collectNames(const Statement& s);

// True if the tree contains a call to any of the given functions.
bool containsCall(const NodePtr& n, const std::vector<std::string>& functions, std::string* found = nullptr);

} // namespace rc::expr
