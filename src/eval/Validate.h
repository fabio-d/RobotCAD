// Engine operations that solve and validate: adding a constraint with the
// redundancy rule and candidates, moving a free element, and the full
// validation of a Component.
#pragma once

#include "core/Model.h"
#include "core/Problem.h"
#include "eval/ComponentSystem.h"

#include <Eigen/Geometry>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace rc::eval {

// [AMB-2, AMB-3] One branch offered to the model.
struct Candidate {
    std::string id;                        // "A", "B", ... stable between runs [SCR-6]
    std::string branch;                    // the branch's name, when it has one
    std::string description;
    std::vector<std::string> keyPoints;    // where key anchors end up, as text
    ResolvedValues values;
    std::map<std::string, std::vector<EntityGeometry>> geometry; // for the preview image (sketches)
    bool view3d = false;                   // preview as a 3D view of the Component at `values`
};

// [AMB-6] A change that needs the model's explicit choice before it is applied.
struct Proposal {
    std::string component;
    std::string reason;                    // what needs deciding and why
    std::vector<Candidate> candidates;
    std::string how;                       // how to confirm in a script
};

// Thrown to abort a script: nothing is applied [SCR-6].
struct ProposalAbort : std::runtime_error {
    Proposal proposal;
    explicit ProposalAbort(Proposal p) : std::runtime_error(p.reason), proposal(std::move(p)) {}
};

// The model's explicit choice, written into the script.
struct Choice {
    std::optional<std::string> candidate;  // candidate id
    std::optional<std::string> affinity;   // expression to minimize over the candidates [AMB-5]
    std::optional<std::string> branch;     // a branch by name ("same_direction", "external", "positive", ...)
};

struct ChangeOutcome {
    int removed = 0;                       // DOF removed by this change (constraints)
    DofReport dof;
    std::vector<std::string> flags;        // notices that are not errors
    std::string chosen;                    // candidate applied, if any
};

// [RED-*, AMB-*, START-*] Adds a constraint to a sketch (or the Component when
// sketch is empty), applying the redundancy rule and resolving branches.
// Throws Rejection or ProposalAbort; on success `project` holds the result.
ChangeOutcome addConstraint(Project& project, const std::string& component, const std::string& sketch,
                            const Constraint& c, const Choice& choice);

// [START-4] Moves a free unknown to a new value and re-solves with it pinned.
ChangeOutcome moveUnknown(Project& project, const std::string& component, const std::string& path, double value,
                          const Choice& choice);

// [START-4] Moves a free instance: shifts and turns its start placement (in the
// Component's frame, turning about the instance's origin), then re-solves to
// the nearest solution. Directions fixed by mates snap back.
ChangeOutcome moveInstance(Project& project, const std::string& component, const std::string& instance,
                           const Eigen::Vector3d& translate, const Eigen::Quaterniond& rotate, const Choice& choice);

// Components that contain instances of any of `changed`, directly or through
// other Components, ordered children first [REF-5].
std::vector<std::string> dependentsOf(const Project& project, const std::set<std::string>& changed);

// Re-solves a Component from its stored values after a structural edit and stores the result.
// Rejects on non-convergence or a branch change that was not confirmed.
// `solved` (when given) receives the solved system, for validateComponent and the change report.
ChangeOutcome resolveComponent(Project& project, const std::string& component, const Choice& choice = {},
                               std::unique_ptr<ComponentSystem>* solved = nullptr);

// Full validation of one Component, run at the end of every edit script
// [SCR-4]: parameters, references, redundancy, solving, declared checks.
// Returns the problems found (errors reject the transaction).
// `solved`: a system of this project's Component already solved at its stored values (resolveComponent's),
// used instead of building and solving another one.
std::vector<Problem> validateComponent(const Project& project, const std::string& component, ComponentSystem* solved = nullptr);

// [UI-R1] The validation an edit ran on what became a revision, kept for that revision (held weakly), so
// the window's problems pane does not run it again.
void rememberValidation(const std::shared_ptr<const Project>& revision, const std::string& component,
                        std::vector<Problem> problems);
std::optional<std::vector<Problem>> recallValidation(const std::shared_ptr<const Project>& revision,
                                                     const std::string& component);

// [BOM-1..4] How the Component and, for a product, everything in it are obtained: an undeclared supply
// method, a manufactured one without a process, "none" with material layers, a product that is a template,
// a print face that is not a faces anchor. Errors in check_design and the Problems pane; they do not reject
// edits (an older project is fixed one Component at a time).
std::vector<Problem> supplyProblems(const Project& project, const std::string& component);

// Declared checks evaluated at the current resolved values [CHK-2].
std::vector<Problem> evaluateChecks(ComponentSystem& cs);

} // namespace rc::eval
