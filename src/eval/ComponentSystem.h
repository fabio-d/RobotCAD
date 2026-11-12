// Builds the constraint system of one Component and reports on it.
//
// Two-phase evaluation [EVAL-1]: parameters are bound first (structure is then
// fixed), then dimensions and sketch geometry are solved.
//
// Branches [AMB-*, START-*]: a constraint with discrete alternatives (tangent
// side, signed distance side, ...) is formulated with an explicit sign. The
// sign is read from the starting values at every solve, so the stored resolved
// values carry the chosen branch and no hidden constraint is stored [AMB-8].
#pragma once

#include "core/Model.h"
#include "core/Problem.h"
#include "expr/Semantics.h"
#include "solver/System.h"

#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace rc::eval {

// [EVAL-1] Bound parameter values.
struct ParamValues {
    std::map<std::string, double> numbers;            // number and boolean (0/1), internal units
    std::map<std::string, std::string> enums;         // enum
    std::map<std::string, std::set<std::string>> sets;// enum_set
};

// Binds parameter defaults (with optional overrides as expression text).
// Throws Rejection naming the parameter.
ParamValues bindParameters(const Component& c, const std::map<std::string, std::string>& overrides = {});

// Evaluates a `requires` condition; empty means true.
bool requiresHolds(const std::string& condition, const Component& c, const ParamValues& pv);

// One constraint as built into the system.
struct BuiltConstraint {
    std::string name;
    std::string sketch;             // empty for Component-level
    int block = -1;
    int branchCount = 1;
    int branch = 0;                 // 0: sign +1, 1: sign -1
    std::vector<int> rowsByBranch[2];
    int indicator = -1;             // node whose sign tells the branch at the start values
    std::string branchText[2];      // human description of each branch
    std::vector<std::string> warnings;
};

struct DofGroup {
    int dof = 0;
    std::vector<std::string> members;   // primitive paths [DIAG-2]
    std::string text;                   // e.g. "`section.p` is free to move (2 DOF)"
};

struct DofReport {
    int designDof = 0;
    int jointDof = 0;
    std::vector<DofGroup> groups;
    bool unreliable = false;            // [DIAG-6]
    std::string unreliableReason;
    std::string text(const std::string& component) const;
};

// Solved 2D geometry of one sketch entity (sketch coordinates, internal units).
struct EntityGeometry {
    std::string name;
    EntityKind kind = EntityKind::Point;
    std::vector<double> v;              // same layout as SketchEntity::start
    std::vector<double> polyline;       // ExpressionCurve: sampled x y pairs
    bool construction = false;
};

struct BuildOptions {
    std::map<std::string, int> forcedBranch;          // constraint name -> branch
    std::set<std::string> skipConstraints;            // constraint names left out
    std::map<std::string, std::string> parameterOverrides;
};

class ComponentSystem {
public:
    ComponentSystem(const Project& project, const Component& component, const ResolvedValues& stored,
                    BuildOptions options = {});

    const Component& component() const { return comp_; }
    const ParamValues& params() const { return params_; }
    solver::System& system() { return sys_; }
    const solver::System& system() const { return sys_; }
    std::vector<BuiltConstraint>& constraints() { return built_; }
    const std::vector<BuiltConstraint>& constraints() const { return built_; }
    const BuiltConstraint* constraint(const std::string& name) const;

    // Index of an unknown by path, or -1.
    int unknownIndex(const std::string& path) const;

    // Solves all blocks from the current values. Returns convergence info.
    solver::SolveResult solve(const solver::SolveOptions& opt = {});
    // Switches a constraint to a branch (its rows in the block).
    void setBranch(int builtIndex, int branch);

    // Resolved values after solving: every unknown by path.
    ResolvedValues resolvedValues() const;

    // Analysis at the current values.
    DofReport dofReport() const;
    std::vector<int> blocks() const { return sys_.allBlocks(); }

    // Geometry of each sketch after solving.
    std::map<std::string, std::vector<EntityGeometry>> sketchGeometry() const;

    // Value of an expression (Check phase) at the current values. Throws Rejection.
    expr::Value<double> evaluateCheck(const std::string& text, const std::string& sketch = {});
    // Value of a scalar expression in the solve phase, e.g. a feature distance.
    double evaluateScalar(const std::string& text, expr::Dim expectedDim, const std::string& what,
                          const std::string& sketch = {});

    // Symbol table for type checks in a scope (sketch name or empty for the Component).
    std::unique_ptr<expr::SymbolTable> symbols(const std::string& sketch) const;

    // Orientation of each closed loop (sign of signed area) at the current values;
    // a change between two solves is a branch change [START-3].
    std::map<std::string, int> loopOrientations() const;

    // Warnings collected while building (min/max use, etc.).
    const std::vector<std::string>& warnings() const { return warnings_; }

    // Builds an extra temporary block pinning an unknown to a value (for moving).
    int addPin(int unknown, double value);

    std::string declaredIn(const std::string& sketch) const;

    struct Scope;   // name resolution in a sketch or the Component (implementation detail)

private:
    friend struct Scope;
    ad::Var definitionVar(const std::string& name) const;
    // Point of an expression curve: which = -1 start, -2 end, otherwise at parameter t.
    std::pair<ad::Var, ad::Var> expressionCurvePoint(const std::string& sketch, const SketchEntity& e, int which,
                                                     ad::Var t);
    struct EntityVars {
        const SketchEntity* entity = nullptr;
        std::vector<int> idx;
    };

    void build(const ResolvedValues& stored, const BuildOptions& opt);
    void addConstraint(const Constraint& c, const std::string& sketch, const ResolvedValues& stored,
                       const BuildOptions& opt);
    double startValue(const ResolvedValues& stored, const std::string& path, double fallback) const;

    const Project& project_;
    Component comp_;
    ParamValues params_;
    solver::System sys_;
    std::vector<BuiltConstraint> built_;
    std::map<std::string, int> index_;
    std::map<std::string, std::map<std::string, EntityVars>> entities_; // sketch -> entity -> vars
    std::map<std::string, std::pair<expr::NodePtr, std::string>> definitions_; // dim -> (rhs, scope)
    std::set<std::string> absent_;   // members whose `requires` is false: "kind:name" or "sketch.entity"
    std::vector<std::string> warnings_;
    mutable std::map<std::string, ad::Var> definitionCache_;
    mutable std::set<std::string> definitionInProgress_;
};

// Throws a Rejection if the text does not parse; returns the statement.
expr::Statement parseOrReject(const std::string& text, const std::string& what);

} // namespace rc::eval
