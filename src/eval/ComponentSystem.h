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

#include <cstdint>
#include "core/Model.h"
#include "core/Problem.h"
#include "expr/Semantics.h"
#include "solver/System.h"

#include <Eigen/Dense>
#include <map>
#include <memory>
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

// Binds parameter defaults (with optional overrides as expression text, or as
// values already evaluated by a parent instance). Throws Rejection naming the parameter.
ParamValues bindParameters(const Component& c, const std::map<std::string, std::string>& overrides = {},
                           const ParamValues* bound = nullptr);

// Value of a constant expression ("90deg", "-(1rad - 90deg)"), internal units. Throws Rejection.
double evaluateConstant(const std::string& text, const std::string& what);

// Evaluates a `requires` condition; empty means true.
bool requiresHolds(const std::string& condition, const Component& c, const ParamValues& pv);

// One constraint as built into the system.
struct BuiltConstraint {
    std::string name;
    std::string sketch;             // empty for Component-level
    int block = -1;
    int branchCount = 1;
    int branch = 0;                 // 0: sign +1, 1: sign -1
    // Mates: both branches satisfy the same rows (an axis aligned or opposed);
    // the branch is the sign of the indicator, kept by the stored values [AMB-8].
    // A forced branch is reached by turning the moving instance's start [START-4].
    bool startBranch = false;
    std::string moving;             // instance that is turned to reach a branch
    std::vector<int> rowsByBranch[2];
    int indicator = -1;             // node whose sign tells the branch at the start values
    std::string branchText[2];      // human description of each branch
    std::string branchName[2];      // stable name to choose a branch up front ({branch: "..."}); empty: letters only
    std::vector<std::string> warnings;
    // [LNK-1] Mates: the instance node each anchor rides on (instance path from the root, "" = root).
    bool mate = false;
    std::string rider[2];
};

// [JNT-1] A joint as built: its variables (unknowns, canonical paths) and the pins
// that hold them at the current pose.
struct BuiltJoint {
    std::string name;                   // as declared
    std::string instancePath;           // level that declares it ("" = root)
    Joint decl;
    std::vector<int> vars;              // unknown indices, in jointVariables() order
    std::vector<int> pins;              // pose pin blocks, same order
    std::string rider[2];               // nodes of anchors a and b
    bool pinnedByParent = false;        // [JX-4]
    ad::Var axisO[3], axisZ[3];         // a's origin and Z axis, in the declaring level's frame
    ad::Var axisX[3], axisY[3];         // a's X and Y axes (the whole frame: what the HTML export composes joints in)
    bool mirroredFrames = false;        // [MIR-3] the joint relates two mirrored (left-handed) frames
    std::string path(size_t var) const; // canonical path of a variable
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

// "N values are free: the part keeps its current sizes until something sets them".
std::string freeValuesNote(int dof);

// Solved 2D geometry of one sketch entity (sketch coordinates, internal units).
struct EntityGeometry {
    std::string name;
    EntityKind kind = EntityKind::Point;
    std::vector<double> v;              // same layout as SketchEntity::start
    std::vector<double> polyline;       // ExpressionCurve: sampled x y pairs
    bool construction = false;
};

struct BuildOptions {
    // constraint name -> branch; "inst/sub/name" forces a constraint inside an instance [START-7]
    std::map<std::string, int> forcedBranch;
    std::set<std::string> skipConstraints;            // constraint names left out
    std::map<std::string, std::string> parameterOverrides;
    // [POSE-2] Joint values (canonical path -> internal value); unset: the `home` pose.
    std::optional<std::map<std::string, double>> jointValues;
    // A mate being added: its moving instance's start orientation may be turned
    // so that the local solver starts on the requested branch.
    std::string alignStartFor;
    // Names the change being made refers to. When set, solving first keeps every
    // dimension it does not name exactly where it is [AMB-6].
    std::optional<std::set<std::string>> targets;
};

class AnchorEvaluator;
struct SymPlacement;

// The placement of an instance: unknown indices of its translation (x, y, z)
// and unit quaternion (w, x, y, z), in the parent's frame.
struct PlacementVars {
    int t[3] = {-1, -1, -1};
    int q[4] = {-1, -1, -1, -1};
};

// The constraint system of one Component, including the subtree of its
// instances [SOL-1]: every instance's unknowns join this system with paths
// prefixed by the instance path ("cyl.radius", "stack/cyl.radius"), so that
// free exposed dimensions are determined by whoever constrains them [SOL-3]
// and private free ones are reported by full path [SOL-4, DIAG-2].
class ComponentSystem {
public:
    ComponentSystem(const Project& project, const Component& component, const ResolvedValues& stored,
                    BuildOptions options = {});
    ~ComponentSystem();
    ComponentSystem(const ComponentSystem&) = delete;
    ComponentSystem& operator=(const ComponentSystem&) = delete;

    // Hierarchy. The root has an empty instance path.
    const std::string& instancePath() const { return instancePath_; }
    const std::string& prefix() const { return prefix_; }        // "" or "cyl." or "stack/cyl."
    ComponentSystem* parent() const { return parent_; }
    ComponentSystem* child(const std::string& instance) const;  // nullptr if absent
    const std::vector<std::string>& childNames() const { return childOrder_; }
    const PlacementVars* placement(const std::string& instance) const;
    const Instance* instanceDecl(const std::string& instance) const;
    // World (root frame) transform of this system's own frame, numeric.
    void worldTransform(Eigen::Matrix3d& R, Eigen::Vector3d& t) const;
    // Transform of a child's frame in this system's frame, numeric.
    // [MIR-1] For a mirrored instance R includes the reflection (determinant -1).
    void childTransform(const std::string& instance, Eigen::Matrix3d& R, Eigen::Vector3d& t) const;
    Eigen::Matrix3d mirrorMatrix(const std::string& instance) const;
    bool mirroredInRoot() const;
    AnchorEvaluator& anchors();
    const Project& project() const { return project_; }

    const Component& component() const { return comp_; }
    const ParamValues& params() const { return params_; }
    solver::System& system() { return sys_; }
    const solver::System& system() const { return sys_; }
    std::vector<BuiltConstraint>& constraints() { return built_; }
    const std::vector<BuiltConstraint>& constraints() const { return built_; }
    const BuiltConstraint* constraint(const std::string& name) const;

    // Index of an unknown by full path (any level of the subtree), or -1.
    int unknownIndex(const std::string& path) const;

    // Solves all blocks from the current values. Returns convergence info.
    solver::SolveResult solve(const solver::SolveOptions& opt = {});
    // Switches a constraint to a branch (its rows in the block).
    void setBranch(int builtIndex, int branch);

    // Resolved values after solving: every unknown by path.
    ResolvedValues resolvedValues() const;

    // Analysis at the current values.
    DofReport dofReport() const;
    DofReport computeDofReport() const;   // without the cache [PERF-4]
    // [PERF-4] A hash of everything the system is: unknowns (exact values), blocks, the expression
    // graph, and the definitions of every Component in the tree. Equal keys, equal systems.
    std::pair<std::uint64_t, std::uint64_t> contentKey() const;
    std::vector<int> blocks() const { return sys_.allBlocks(); }

    // Geometry of each sketch after solving.
    std::map<std::string, std::vector<EntityGeometry>> sketchGeometry() const;

    // Value of an expression (Check phase) at the current values. Throws Rejection.
    expr::Value<double> evaluateCheck(const std::string& text, const std::string& sketch = {});
    // Value of a scalar expression in the solve phase, e.g. a feature distance.
    double evaluateScalar(const std::string& text, expr::Dim expectedDim, const std::string& what,
                          const std::string& sketch = {});
    // The same as a graph value (for anchors and mates, which must be differentiable).
    ad::Var scalarVar(const std::string& text, expr::Dim expectedDim, const std::string& what,
                      const std::string& sketch = {});
    // Current values of the whole graph (cached until the graph grows or values change).
    double valueOf(const ad::Var& v) const;
    // A sketch point by path ("section.outline.centre") as graph values, sketch coordinates.
    bool pointVars(const std::string& path, ad::Var& u, ad::Var& v);

    // Symbol table for type checks in a scope (sketch name or empty for the Component).
    std::unique_ptr<expr::SymbolTable> symbols(const std::string& sketch) const;

    // Orientation of each closed loop (sign of signed area) and the side of each
    // mate with branches, at the current values; a change between two solves is
    // a branch change [START-3]. Keys: "sketch:entity" or "mate:name".
    std::map<std::string, int> loopOrientations() const;

    // Warnings collected while building (min/max use, etc.).
    const std::vector<std::string>& warnings() const { return warnings_; }

    // Builds an extra temporary block pinning an unknown to a value (for moving).
    int addPin(int unknown, double value);

    // Joints of this level and below.
    std::vector<const BuiltJoint*> allJoints() const;
    // Current joint values by canonical path ("head/pan_servo.shaft").
    std::map<std::string, double> jointValues() const;
    // Moves the pose pins to new values (canonical paths; others keep theirs). Returns false for an unknown path.
    bool setJointValue(const std::string& path, double value);
    // Moves to a pose in steps (no step larger than `maxStep` rad or mm), solving placements with
    // dimensions held, so the solver follows the motion continuously.
    solver::SolveResult moveToPose(const std::map<std::string, double>& target, double maxStepAngle = 0.35,
                                   double maxStepLength = 20.0);
    // Instance node of a symbolic anchor: the deepest instance whose placement it depends on.
    std::string riderOf(const SymPlacement& p) const;

    std::string declaredIn(const std::string& sketch) const;

    struct Scope;   // name resolution in a sketch or the Component (implementation detail)

    // The system of a descendant instance by instance path ("stack/cyl"), or nullptr.
    const ComponentSystem* systemAt(const std::string& instancePath) const;
    // [DIAG-4] Free placement directions of one instance, in words.
    std::string describePlacementFreedom(const std::string& instancePath, const std::vector<Eigen::VectorXd>& dirs) const;

    // Public namespace of this Component (seen from its parent): an exposed
    // dimension as a reference, or a reason why the name is not usable [EXP-6].
    std::optional<std::string> exposedMember(const std::string& kind, const std::string& as, std::string* why) const;

private:
    friend struct Scope;
    ComponentSystem(ComponentSystem& parent, const Instance& inst, const Component& component,
                    const ParamValues& params, ResolvedValues stored, ResolvedValues fallback,
                    std::vector<std::string> chain);
    void buildInstances();
    void addJoint(const Joint& j);
    void addMate(const Constraint& c, BuiltConstraint& bc, std::vector<int>& rows0, std::vector<int>& rows1,
                 int& nominal);
    void alignStart(const std::string& constraint, int branch);
    // What turning the moving instance must line up, for alignStart.
    struct MateAlign {
        std::string moving;             // instance in this Component
        bool frame = false;             // whole frame, or only a direction
        std::vector<ad::Var> mx, my, mz, tx, ty, tz, pivot; // 3 values each
    };
    std::map<std::string, MateAlign> mateAlign_;
    std::optional<std::set<std::string>> targets_;
    std::map<std::string, int> forced_;          // forced branches of this level and below (paths relative to here)
    solver::Unknown makeUnknown(const std::string& localPath, const std::string& owner, solver::UnknownRole role,
                                double fallbackDefault);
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
    std::unique_ptr<solver::System> ownedSys_;
    solver::System& sys_;
    ComponentSystem* parent_ = nullptr;
    std::string instancePath_, instanceName_, prefix_;
    std::vector<std::string> chain_;            // qualified names from the root, for cycle detection
    ResolvedValues stored_, fallback_;          // [INS-6] cascade of stored values
    bool inherited_ = false;                    // unknowns belong to an instance (fallback applies)
    std::map<std::string, std::unique_ptr<ComponentSystem>> children_;
    std::vector<std::string> childOrder_;
    std::map<std::string, PlacementVars> placements_;
    std::unique_ptr<AnchorEvaluator> anchors_;
    mutable std::vector<double> valueCache_;
    mutable std::vector<double> valueCacheX_;
    Component comp_;
    ParamValues params_;
    std::vector<BuiltConstraint> built_;
    std::vector<BuiltJoint> joints_;
    std::map<std::string, double> jointValues_;   // relative to this level
    bool pinnedByParent_ = false;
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
