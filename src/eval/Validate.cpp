#include "eval/Validate.h"
#include "solver/Profile.h"
#include "eval/Mechanism.h"
#include "eval/Poses.h"

#include "expr/Ast.h"
#include "eval/Anchors.h"
#include "geom/Build.h"

#include <optional>
#include <functional>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <map>
#include <list>
#include <mutex>
#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

namespace rc::eval {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

Rejection componentRejection(const std::string& component, std::string code, std::string message, std::string hint,
                             std::string guide, std::vector<std::string> members = {}) {
    auto r = reject(std::move(code), std::move(message), std::move(hint), std::move(guide), std::move(members));
    r.problem.component = component;
    return r;
}

const Component& requireComponent(const Project& p, const std::string& qn) {
    auto c = p.component(qn);
    if (!c) throw reject("unknown_component", "there is no Component " + q(qn));
    return *c;
}

std::vector<int> designBlocks(const solver::System& sys) {
    std::vector<int> v;
    for (size_t i = 0; i < sys.blocks.size(); ++i)
        if (!sys.blocks[i].temporary) v.push_back(int(i));
    return v;
}

bool valuesClose(double a, double b) { return std::fabs(a - b) <= 1e-9 * std::max(1.0, std::fabs(a)); }

// Names an expression or a constraint refers to, mapped to unknown-path prefixes.
std::set<std::string> targetedPaths(const Constraint& c, const std::string& sketch) {
    std::set<std::string> t;
    auto add = [&](const std::string& n) {
        t.insert(n);
        if (!sketch.empty()) t.insert(sketch + "." + n);
    };
    for (auto& r : c.refs) add(r);
    auto st = expr::parse(c.value);
    if (st.ok())
        for (auto& n : expr::collectNames(*st.statement)) add(n);
    return t;
}

bool isTargeted(const std::string& path, const std::set<std::string>& targets) {
    for (auto& t : targets)
        if (path == t || path.rfind(t + ".", 0) == 0) return true;
    return false;
}

// Text for where the key points of a solution are.
std::vector<std::string> keyPointText(const ComponentSystem& cs, const std::string& sketch) {
    std::vector<std::string> out;
    if (sketch.empty()) {
        // Component level: where each instance ends up.
        for (auto& name : cs.childNames()) {
            Eigen::Matrix3d R;
            Eigen::Vector3d t;
            cs.childTransform(name, R, t);
            std::ostringstream o;
            o.precision(4);
            auto c = [](double x) { return std::fabs(x) < 1e-9 ? 0.0 : x; };
            o << name << " origin at (" << c(t.x()) << ", " << c(t.y()) << ", " << c(t.z()) << "), its z axis along ("
              << c(R(0, 2)) << ", " << c(R(1, 2)) << ", " << c(R(2, 2)) << ")";
            out.push_back(o.str());
        }
        return out;
    }
    auto geo = cs.sketchGeometry();
    auto it = geo.find(sketch);
    if (it == geo.end()) return out;
    auto fmt = [](double x, double y) {
        std::ostringstream o;
        o.precision(4);
        o << "(" << x << ", " << y << ")";
        return o.str();
    };
    for (auto& g : it->second) {
        switch (g.kind) {
        case EntityKind::Point: out.push_back(g.name + " at " + fmt(g.v[0], g.v[1])); break;
        case EntityKind::Line: out.push_back(g.name + " from " + fmt(g.v[0], g.v[1]) + " to " + fmt(g.v[2], g.v[3])); break;
        case EntityKind::Circle:
        case EntityKind::Arc: out.push_back(g.name + " centre " + fmt(g.v[0], g.v[1])); break;
        case EntityKind::Rectangle: out.push_back(g.name + " from " + fmt(g.v[0], g.v[1]) + " to " + fmt(g.v[2], g.v[3])); break;
        case EntityKind::Bezier:
            out.push_back(g.name + " from " + fmt(g.v[0], g.v[1]) + " to " + fmt(g.v[g.v.size() - 2], g.v.back()));
            break;
        default: break;
        }
    }
    return out;
}

std::string blockNames(const solver::System& sys, const std::vector<int>& blocks) {
    std::string s;
    for (int b : blocks) {
        if (sys.blocks[size_t(b)].internal) continue;
        if (!s.empty()) s += ", ";
        s += q(sys.blocks[size_t(b)].name);
        auto& d = sys.blocks[size_t(b)].declaredIn;
        if (!d.empty()) s += " (" + d + ")";
    }
    return s;
}

// Applies a solved system to the project.
void store(Project& p, const std::string& qn, const ComponentSystem& cs) {
    p.editResolved(qn).values = cs.resolvedValues().values;
}

// Compares loop orientations before and after a solve [START-3].
std::vector<std::string> orientationFlips(const std::map<std::string, int>& before,
                                          const std::map<std::string, int>& after) {
    std::vector<std::string> flips;
    for (auto& [k, v] : after) {
        auto it = before.find(k);
        if (it != before.end() && it->second != v) {
            if (k.rfind("#mate:", 0) == 0) {
                flips.push_back("mate " + q(k.substr(6)) + " changed to its other branch (" +
                                (v > 0 ? "same direction" : "opposite direction") + ")");
                continue;
            }
            auto colon = k.find(':');
            flips.push_back("the loop through " + q(k.substr(colon + 1)) + " in sketch " + q(k.substr(0, colon)) +
                            " reversed its orientation (it is now the mirror image)");
        }
    }
    return flips;
}

// Free dimensions that moved without being targeted [AMB-6].
std::vector<std::string> movedFreeDimensions(const ComponentSystem& before, const ComponentSystem& after,
                                             const std::set<std::string>& targets) {
    std::vector<std::string> moved;
    const auto& sys = after.system();
    auto x = sys.values();
    std::optional<Eigen::MatrixXd> nullspace;   // [PERF-3] only when some dimension moved
    for (size_t i = 0; i < sys.unknowns.size(); ++i) {
        const auto& u = sys.unknowns[i];
        if (u.role != solver::UnknownRole::Dimension) continue;
        if (isTargeted(u.path, targets)) continue;
        int bi = before.unknownIndex(u.path);
        if (bi < 0) continue;
        double old = before.system().unknowns[size_t(bi)].value;
        if (valuesClose(old, u.value)) continue;
        if (!nullspace) nullspace = sys.nullspace(x, designBlocks(sys));
        const Eigen::MatrixXd& N = *nullspace;
        // The row norm does not depend on which orthonormal basis of the nullspace is used.
        bool isFree = N.cols() > 0 && N.row(Eigen::Index(i)).norm() > 1e-7;
        if (!isFree) continue;
        std::ostringstream o;
        o.precision(6);
        o << "free dimension " << q(u.path) << " moved from " << old << " to " << u.value;
        moved.push_back(o.str());
    }
    return moved;
}

std::string choiceHelp() {
    return "rerun the script with the choice written in: add_constraint(..., {candidate: \"A\"}), or by the branch's "
           "name when it has one: {branch: \"same_direction\"}, or an affinity: {affinity: \"<expression to minimize>\"}";
}

// Picks a candidate by id or affinity. Returns index or -1 (needs a proposal).
int pickCandidate(const Project& project, const std::string& qn, const Constraint* added, const std::string& sketch,
                  const std::vector<Candidate>& cands, const Choice& choice) {
    if (choice.candidate) {
        for (size_t i = 0; i < cands.size(); ++i)
            if (cands[i].id == *choice.candidate) return int(i);
        std::string ids;
        for (auto& c : cands) ids += (ids.empty() ? "" : ", ") + c.id;
        throw componentRejection(qn, "unknown_candidate",
                                 "candidate " + q(*choice.candidate) + " does not exist here; the candidates are " + ids,
                                 "rerun without the choice to see the candidates", "ambiguity");
    }
    if (choice.affinity) {
        int best = -1;
        double bestV = 0;
        for (size_t i = 0; i < cands.size(); ++i) {
            Project tmp = project;
            if (added) {
                Component& c = tmp.editComponent(qn);
                if (sketch.empty()) c.constraints.push_back(*added);
                else c.sketch(sketch)->constraints.push_back(*added);
            }
            ComponentSystem cs(tmp, *tmp.component(qn), cands[i].values);
            auto v = cs.evaluateCheck(*choice.affinity, sketch);
            if (v.kind != expr::ValueKind::Scalar)
                throw componentRejection(qn, "invalid_affinity", "an affinity must be a number to minimize, got a " +
                                                                     std::string(expr::kindName(v.kind)),
                                         {}, "ambiguity");
            if (best < 0 || v.v[0] < bestV) { best = int(i); bestV = v.v[0]; }
        }
        return best;
    }
    return -1;
}

} // namespace

std::vector<Problem> evaluateChecks(ComponentSystem& cs) {
    std::vector<Problem> out;
    const Component& comp = cs.component();
    for (auto& ch : comp.checks) {
        if (!requiresHolds(ch.requires_, comp, cs.params())) continue;
        auto st = expr::parse(ch.expression);
        expr::Value<double> v;
        try {
            v = cs.evaluateCheck(ch.expression);
        } catch (const Rejection& r) {
            Problem p = r.problem;
            p.message = "check " + q(ch.name) + ": " + p.message;
            p.component = comp.qualifiedName;
            out.push_back(p);
            continue;
        }
        if (v.kind != expr::ValueKind::Bool) {
            out.push_back(Problem{Severity::Error, "invalid_check", "check " + q(ch.name) + " is not a test (true/false)",
                                  {ch.name}, "write a comparison such as `a < b`", "checks", comp.qualifiedName});
            continue;
        }
        if (!v.b) {
            // Report measured values of both sides of the top comparison [CHK-2].
            std::string measured;
            if (st.ok() && st.statement->lhs->kind == expr::NodeKind::Binary && st.statement->lhs->args.size() == 2) {
                std::ostringstream o;
                o.precision(12);   // enough digits to show a difference that rounds away at 6
                try {
                    auto a = cs.evaluateCheck(expr::toText(st.statement->lhs->args[0]));
                    auto b = cs.evaluateCheck(expr::toText(st.statement->lhs->args[1]));
                    if (a.kind == expr::ValueKind::Scalar && b.kind == expr::ValueKind::Scalar)
                        o << "; measured " << expr::toText(st.statement->lhs->args[0]) << " = " << a.v[0] << ", "
                          << expr::toText(st.statement->lhs->args[1]) << " = " << b.v[0] << " (mm, rad)";
                } catch (...) {}
                measured = o.str();
            }
            Problem p;
            p.code = "check_failed";
            p.message = "check " + q(ch.name) + " fails: " + ch.expression + measured;
            p.members = {ch.name};
            p.hint = "change the design so that the check holds, or change the check if it no longer applies";
            p.guide = "checks";
            p.component = comp.qualifiedName;
            out.push_back(p);
        }
    }
    return out;
}

ChangeOutcome addConstraint(Project& project, const std::string& qn, const std::string& sketch, const Constraint& con,
                            const Choice& choice) {
    const Component& before = requireComponent(project, qn);
    if (!sketch.empty() && !before.sketch(sketch))
        throw componentRejection(qn, "unknown_sketch", "there is no sketch " + q(sketch) + " in " + q(qn), {}, "sketches");
    const auto& stored = project.resolvedFor(qn);

    // The project with the constraint added.
    Project withIt = project;
    {
        Component& c = withIt.editComponent(qn);
        if (sketch.empty()) c.constraints.push_back(con);
        else c.sketch(sketch)->constraints.push_back(con);
    }
    const Component& after = *withIt.component(qn);

    ComponentSystem base(project, before, stored);
    ComponentSystem cs(withIt, after, stored);
    const BuiltConstraint* bc = cs.constraint(con.name);
    ChangeOutcome out;
    for (auto& w : cs.warnings()) out.flags.push_back(w);
    if (!bc) {
        // A definition (`:=`) or an absent member: no block. Re-solve and store.
        auto r = cs.solve();
        if (!r.converged)
            throw componentRejection(qn, "no_solution",
                                     "no solution found after adding " + q(con.name) + " (residual " +
                                         std::to_string(r.residual) + ")",
                                     "move free elements closer to the intended shape with set_start_value and retry",
                                     "constraints", {con.name});
        store(withIt, qn, cs);
        out.dof = cs.dofReport();
        project = withIt;
        return out;
    }
    auto& sys = cs.system();
    auto x0 = sys.values();
    std::vector<int> others = designBlocks(sys);
    others.erase(std::remove(others.begin(), others.end(), bc->block), others.end());
    const int nominal = sys.blocks[size_t(bc->block)].nominal;

    // [RED-4] Rank before and after, at the current point and at nearby points.
    int removedHere = sys.removedBy(x0, others, bc->block);
    int removedGeneric = removedHere;
    // [PERF-3] Nearby points can only show more removed DOF, and no more than the nominal count.
    for (int s = 0; s < 2 && removedGeneric < nominal; ++s)
        removedGeneric = std::max(removedGeneric, sys.removedBy(solver::perturbed(x0, s, 1e-3), others, bc->block));
    if (removedGeneric < nominal) {
        auto overlap = sys.redundancyOverlap(x0, others, bc->block);
        // Redundant (can all hold) or conflicting (cannot): decided by solving them together,
        // not by the residual at the start values, which only says "not satisfied yet".
        bool consistent = sys.blockResidual(x0, bc->block) < 1e-7;
        if (!consistent) {
            ComponentSystem trial(withIt, after, stored);
            consistent = trial.solve().converged;
        }
        std::ostringstream m;
        m << q(con.name) << " (" << con.type << ") removes " << removedGeneric << " of " << nominal << " DOF; "
          << (nominal - removedGeneric) << " already fixed by " << (overlap.empty() ? "the other constraints" : blockNames(sys, overlap));
        if (!consistent) m << ". It also conflicts with them: they cannot all hold at once";
        std::string hint =
            !consistent ? "these constraints cannot all hold: change one of their values, or remove one of them "
                          "(get_dof_report and measure show where things stand)"
            : removedGeneric == 0
                ? "this constraint adds no information; leave it out"
                : "use a finer constraint that removes exactly the missing " + std::to_string(removedGeneric) +
                      " DOF (e.g. point_on_curve, distance, horizontal/vertical instead of coincident)";
        auto r = componentRejection(qn, consistent ? "redundant_constraint" : "conflicting_constraint", m.str(), hint,
                                    "redundancy", {con.name});
        for (int b : overlap) r.problem.members.push_back(sys.blocks[size_t(b)].name);
        throw r;
    }
    if (removedHere < removedGeneric)
        out.flags.push_back("count unreliable here: at the current geometry the new constraint looks partly "
                            "redundant; it is independent nearby [RED-7, DIAG-6]");
    out.removed = removedGeneric;

    auto orientBefore = base.loopOrientations();
    auto targets = targetedPaths(con, sketch);

    // Solve each branch from the same starting values.
    std::vector<Candidate> cands;
    std::vector<std::string> failures;
    bool reconciled = false;
    // A branch chosen up front by name: only that branch is tried, and the choice confirms it.
    int onlyBranch = -1;
    if (choice.branch) {
        std::string names;
        for (int b = 0; b < bc->branchCount; ++b)
            if (!bc->branchName[b].empty()) names += (names.empty() ? "" : ", ") + q(bc->branchName[b]);
        for (int b = 0; b < bc->branchCount; ++b)
            if (bc->branchName[b] == *choice.branch) onlyBranch = b;
        if (onlyBranch < 0)
            throw componentRejection(qn, "unknown_branch",
                                     names.empty() ? q(con.name) + " (" + con.type + ") has no named branches; "
                                                         "choose among its candidates with {candidate: \"A\"}"
                                                   : q(con.name) + " (" + con.type + ") has no branch " +
                                                         q(*choice.branch) + "; its branches are " + names,
                                     {}, "ambiguity", {con.name});
    }
    for (int b = 0; b < bc->branchCount; ++b) {
        if (onlyBranch >= 0 && b != onlyBranch) continue;
        BuildOptions opt;
        if (bc->branchCount > 1) opt.forcedBranch[con.name] = b;
        opt.alignStartFor = con.name;
        opt.targets = targets;
        ComponentSystem trial(withIt, after, stored, opt);
        auto r = trial.solve();
        if (r.converged && bc->startBranch) {
            // The solve must end on the requested side.
            auto sides = trial.loopOrientations();
            auto it = sides.find("#mate:" + con.name);
            if (it != sides.end() && (it->second > 0 ? 0 : 1) != b) r.converged = false;
        }
        if (!r.converged) {
            failures.push_back(bc->branchCount > 1 ? bc->branchText[b] : std::string());
            continue;
        }
        Candidate c;
        // Ids follow the branch, not the order of success, so they can be chosen up front.
        c.id = std::string(1, char('A' + (bc->branchCount > 1 ? b : int(cands.size()))));
        if (bc->branchCount > 1) c.branch = bc->branchName[b];
        c.description = bc->branchCount > 1 ? bc->branchText[b] : "the nearest solution";
        auto flips = orientationFlips(orientBefore, trial.loopOrientations());
        auto moved = movedFreeDimensions(base, trial, targets);
        for (auto& f : flips) c.description += "; " + f;
        for (auto& f : moved) c.description += "; " + f;
        c.values = trial.resolvedValues();
        if (!sketch.empty()) c.geometry = trial.sketchGeometry();
        else c.view3d = true;
        c.keyPoints = keyPointText(trial, sketch);
        // A result that flipped or moved something needs confirmation [AMB-6].
        if (!flips.empty() || !moved.empty()) reconciled = true;
        cands.push_back(c);
    }
    if (cands.empty()) {
        std::string m = "no solution found after adding " + q(con.name);
        if (bc->branchCount > 1) m += " on either branch";
        throw componentRejection(qn, "no_solution", m + ". This does not prove that no solution exists [START-5]",
                                 "move free elements closer to the intended shape with set_start_value and retry, or "
                                 "check the values of the constraints involved",
                                 "constraints", {con.name});
    }
    // Several valid branches, or any reconciliation, need the model's explicit choice.
    bool needsDecision = (cands.size() > 1 || reconciled) && onlyBranch < 0;
    int pick = 0;
    if (onlyBranch >= 0) out.chosen = cands[0].id + " (" + cands[0].branch + ")";
    if (needsDecision) {
        pick = pickCandidate(project, qn, &con, sketch, cands, choice);
        if (pick < 0) {
            Proposal p;
            p.component = qn;
            p.reason = cands.size() > 1
                           ? q(con.name) + " (" + con.type + ") has " + std::to_string(cands.size()) +
                                 " solutions; choose one"
                           : q(con.name) + " was applied, but the engine had to reconcile: " + cands[0].description;
            p.candidates = cands;
            p.how = choiceHelp();
            throw ProposalAbort(p);
        }
        out.chosen = cands[size_t(pick)].id;
    }
    withIt.editResolved(qn).values = cands[size_t(pick)].values.values;
    ComponentSystem final(withIt, after, withIt.resolvedFor(qn));
    out.dof = final.dofReport();
    if (out.dof.unreliable) out.flags.push_back(out.dof.unreliableReason);
    project = withIt;
    return out;
}

ChangeOutcome moveUnknown(Project& project, const std::string& qn, const std::string& path, double value,
                          const Choice& choice) {
    const Component& comp = requireComponent(project, qn);
    const auto& stored = project.resolvedFor(qn);
    ComponentSystem base(project, comp, stored);
    int idx = base.unknownIndex(path);
    if (idx < 0) {
        std::vector<std::string> all;
        for (auto& u : base.system().unknowns) all.push_back(u.path);
        std::string m = "there is no dimension or sketch value " + q(path) + " in " + q(qn);
        auto sug = expr::suggestNames(path, all);
        if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
        throw componentRejection(qn, "unknown_name", m, "get_resolved_values lists them", "constraints");
    }
    ComponentSystem cs(project, comp, stored);
    auto& sys = cs.system();
    auto x0 = sys.values();
    int pin = cs.addPin(idx, value);
    // [START-4] Only free elements can be moved: the pin must remove one DOF.
    std::vector<int> others = designBlocks(sys);
    if (sys.removedBy(x0, others, pin) < 1)
        throw componentRejection(qn, "not_free",
                                 q(path) + " is determined by constraints and cannot be moved; only free elements can",
                                 "change a dimension or constraint value instead, or remove a constraint",
                                 "constraints", {path});
    sys.unknowns[size_t(idx)].value = value;
    auto r = cs.solve();
    if (!r.converged)
        throw componentRejection(qn, "no_solution",
                                 "no solution found with " + q(path) + " moved to " + expr::formatNumber(value) +
                                     ". This does not prove that no solution exists [START-5]",
                                 "try a smaller move", "constraints", {path});
    // Re-solve without the pin from the moved values: the result must be a solution on its own.
    Project moved = project;
    moved.editResolved(qn).values = cs.resolvedValues().values;
    auto orientBefore = base.loopOrientations();
    ComponentSystem check(moved, comp, moved.resolvedFor(qn));
    check.solve();
    auto flips = orientationFlips(orientBefore, check.loopOrientations());
    auto movedDims = movedFreeDimensions(base, check, {path});
    ChangeOutcome out;
    if (!flips.empty() || !movedDims.empty()) {
        Candidate c;
        c.id = "A";
        c.description = "moved " + q(path);
        for (auto& f : flips) c.description += "; " + f;
        for (auto& f : movedDims) c.description += "; " + f;
        c.values = check.resolvedValues();
        c.geometry = check.sketchGeometry();
        std::vector<Candidate> cands{c};
        int pick = pickCandidate(project, qn, nullptr, {}, cands, choice);
        if (pick < 0) {
            Proposal p;
            p.component = qn;
            p.reason = "moving " + q(path) + " needs confirmation: " + c.description;
            p.candidates = cands;
            p.how = "rerun with set_start_value(..., {candidate: \"A\"}) to accept";
            throw ProposalAbort(p);
        }
        out.chosen = "A";
    }
    moved.editResolved(qn).values = check.resolvedValues().values;
    out.dof = check.dofReport();
    project = moved;
    return out;
}

ChangeOutcome moveInstance(Project& project, const std::string& qn, const std::string& instance,
                           const Eigen::Vector3d& translate, const Eigen::Quaterniond& rotate, const Choice& choice) {
    const Component& comp = requireComponent(project, qn);
    if (!comp.instance(instance))
        throw componentRejection(qn, "unknown_instance", q(qn) + " has no instance " + q(instance), {}, "instances");
    ComponentSystem base(project, comp, project.resolvedFor(qn));
    const PlacementVars* pv = base.placement(instance);
    if (!pv)
        throw componentRejection(qn, "absent_member", "instance " + q(instance) + " does not exist here (its `requires` is false)", {}, "instances");
    auto val = [&](int i) { return base.system().unknowns[size_t(i)].value; };
    Eigen::Vector3d t(val(pv->t[0]), val(pv->t[1]), val(pv->t[2]));
    Eigen::Quaterniond q0(val(pv->q[0]), val(pv->q[1]), val(pv->q[2]), val(pv->q[3]));
    Eigen::Vector3d nt = t + translate;
    Eigen::Quaterniond nq = (rotate.normalized() * q0.normalized()).normalized();
    Project moved = project;
    auto& rv = moved.editResolved(qn).values;
    const char* tn[3] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) rv[instance + ".placement." + tn[i]] = nt[i];
    rv[instance + ".placement.qw"] = nq.w();
    rv[instance + ".placement.qx"] = nq.x();
    rv[instance + ".placement.qy"] = nq.y();
    rv[instance + ".placement.qz"] = nq.z();
    ComponentSystem cs(moved, comp, moved.resolvedFor(qn));
    auto r = cs.solve();
    if (!r.converged)
        throw componentRejection(qn, "no_solution",
                                 "no solution found with " + q(instance) + " moved. This does not prove that no solution "
                                 "exists [START-5]",
                                 "try a smaller move", "constraints", {instance});
    Eigen::Matrix3d R1;
    Eigen::Vector3d t1;
    cs.childTransform(instance, R1, t1);
    Eigen::Matrix3d R0 = quaternionMatrix(q0.w(), q0.x(), q0.y(), q0.z()) * cs.mirrorMatrix(instance);
    double change = (t1 - t).norm() + (R1 - R0).norm() * std::max(1.0, t.norm());
    if (change < 1e-9)
        throw componentRejection(qn, "not_free",
                                 q(instance) + " did not move: its mates fix its placement in the directions of this move",
                                 "get_dof_report shows which directions are free", "instances", {instance});
    auto flips = orientationFlips(base.loopOrientations(), cs.loopOrientations());
    auto movedDims = movedFreeDimensions(base, cs, {instance});
    ChangeOutcome out;
    if (!flips.empty() || !movedDims.empty()) {
        Candidate c;
        c.id = "A";
        c.description = "moved " + q(instance);
        for (auto& f : flips) c.description += "; " + f;
        for (auto& f : movedDims) c.description += "; " + f;
        c.values = cs.resolvedValues();
        c.view3d = true;
        c.keyPoints = keyPointText(cs, {});
        std::vector<Candidate> cands{c};
        if (pickCandidate(project, qn, nullptr, {}, cands, choice) < 0) {
            Proposal p;
            p.component = qn;
            p.reason = "moving " + q(instance) + " needs confirmation: " + c.description;
            p.candidates = cands;
            p.how = "rerun with move_instance(..., {candidate: \"A\"}) to accept";
            throw ProposalAbort(p);
        }
        out.chosen = "A";
    }
    moved.editResolved(qn).values = cs.resolvedValues().values;
    out.dof = cs.dofReport();
    project = moved;
    return out;
}

std::vector<std::string> dependentsOf(const Project& project, const std::set<std::string>& changed) {
    // Components reachable upward through instances.
    std::set<std::string> found;
    bool grew = true;
    while (grew) {
        grew = false;
        for (auto& [qn, c] : project.components) {
            if (found.count(qn) || changed.count(qn)) continue;
            for (auto& in : c->instances)
                if (changed.count(in.component) || found.count(in.component)) {
                    found.insert(qn);
                    grew = true;
                    break;
                }
        }
    }
    // Children first: a Component comes after every dependent it contains.
    std::vector<std::string> order;
    std::set<std::string> placed;
    while (order.size() < found.size()) {
        size_t before = order.size();
        for (auto& qn : found) {
            if (placed.count(qn)) continue;
            bool ready = true;
            for (auto& in : project.component(qn)->instances)
                if (found.count(in.component) && !placed.count(in.component)) ready = false;
            if (ready) {
                order.push_back(qn);
                placed.insert(qn);
            }
        }
        if (order.size() == before) {   // a cycle: validation reports it
            for (auto& qn : found)
                if (!placed.count(qn)) order.push_back(qn), placed.insert(qn);
        }
    }
    return order;
}

ChangeOutcome resolveComponent(Project& project, const std::string& qn, const Choice& choice,
                               std::unique_ptr<ComponentSystem>* solved) {
    const Component& comp = requireComponent(project, qn);
    ComponentSystem base(project, comp, project.resolvedFor(qn));
    auto csp = std::make_unique<ComponentSystem>(project, comp, project.resolvedFor(qn));
    ComponentSystem& cs = *csp;
    auto r = cs.solve();
    if (!r.converged)
        throw componentRejection(qn, "no_solution",
                                 "no solution found for " + q(qn) + " after this change (residual " +
                                     expr::formatNumber(r.residual) + "). This does not prove that no solution exists",
                                 "move free elements with set_start_value and retry", "constraints");
    auto flips = orientationFlips(base.loopOrientations(), cs.loopOrientations());
    ChangeOutcome out;
    if (!flips.empty()) {
        Candidate c;
        c.id = "A";
        c.description = flips[0];
        c.values = cs.resolvedValues();
        c.geometry = cs.sketchGeometry();
        std::vector<Candidate> cands{c};
        if (pickCandidate(project, qn, nullptr, {}, cands, choice) < 0) {
            Proposal p;
            p.component = qn;
            p.reason = "the change caused a branch change: " + flips[0];
            p.candidates = cands;
            p.how = "rerun with {candidate: \"A\"} to accept, or make the change in smaller steps";
            throw ProposalAbort(p);
        }
        out.chosen = "A";
    }
    project.editResolved(qn).values = cs.resolvedValues().values;
    out.dof = cs.dofReport();
    for (auto& w : cs.warnings()) out.flags.push_back(w);
    if (solved) *solved = std::move(csp);
    return out;
}

namespace {
// [RED-5, PERF-14] The generic rank of the design blocks, cached by the system's content key (its unknowns
// with exact values, blocks and expression graph: everything the rank depends on). An edit that leaves the
// constraint system as it was (a doc, a feature, a layer) does not compute it again: on the dog it is three
// sparse ranks of the whole assembly, about 0.5 s. ROBOTCAD_ANALYSIS_CACHE=off|verify, like the DOF report.
int cachedGenericRank(const ComponentSystem& cs, const std::vector<double>& x, const std::vector<int>& blocks) {
    static const int mode = [] {
        const char* e = std::getenv("ROBOTCAD_ANALYSIS_CACHE");
        return e && !std::strcmp(e, "off") ? 0 : e && !std::strcmp(e, "verify") ? 2 : 1;
    }();
    if (mode == 0) return cs.system().genericRank(x, blocks);
    struct Key {
        std::pair<std::uint64_t, std::uint64_t> content;
        std::vector<int> blocks;
        auto operator<=>(const Key&) const = default;
    };
    static std::mutex m;
    static std::map<Key, int> cache;
    static std::list<Key> order;   // oldest first
    Key k{cs.contentKey(), blocks};
    {
        std::lock_guard<std::mutex> lock(m);
        if (auto it = cache.find(k); it != cache.end()) {
            if (mode == 2) {
                const int fresh = cs.system().genericRank(x, blocks);
                if (fresh != it->second) {
                    std::fprintf(stderr, "rank cache mismatch for %s: %d cached, %d fresh\n",
                                 cs.component().qualifiedName.c_str(), it->second, fresh);
                    std::abort();
                }
            }
            return it->second;
        }
    }
    const int rank = cs.system().genericRank(x, blocks);
    std::lock_guard<std::mutex> lock(m);
    if (cache.emplace(k, rank).second) {
        order.push_back(k);
        if (order.size() > 256) {
            cache.erase(order.front());
            order.pop_front();
        }
    }
    return rank;
}
} // namespace

std::vector<Problem> validateComponent(const Project& project, const std::string& qn, ComponentSystem* solved) {
    solver::profile::Scope ps(solver::profile::Validations);
    std::vector<Problem> out;
    const Component* comp = project.component(qn);
    if (!comp) return out;
    auto withComponent = [&](Problem p) {
        p.component = qn;
        out.push_back(p);
    };
    try {
        std::optional<ComponentSystem> own;
        if (!solved) own.emplace(project, *comp, project.resolvedFor(qn));
        ComponentSystem& cs = solved ? *solved : *own;
        auto& sys = cs.system();
        solver::SolveResult r;
        r.converged = true;
        if (!solved) r = cs.solve();
        if (!r.converged) {
            withComponent(Problem{Severity::Error, "no_solution",
                                  "no solution found for " + q(qn) + " (residual " + expr::formatNumber(r.residual) +
                                      "). This does not prove that no solution exists",
                                  {}, "move free elements with set_start_value and retry", "constraints"});
            return out;
        }
        // [RED-5] A constraint that has become redundant (e.g. after a parameter change).
        auto blocks = designBlocks(sys);
        auto x = sys.values();
        int nominal = 0;
        for (int b : blocks) nominal += sys.blocks[size_t(b)].nominal;
        int aux = 0;
        for (int b : blocks) aux += sys.blocks[size_t(b)].aux;
        int rank = cachedGenericRank(cs, x, blocks);
        if (rank - aux < nominal) {
            // Find the first constraint (in order) that is redundant with those before it.
            std::vector<int> prefix;
            for (int b : blocks) {
                int removed = sys.removedBy(x, prefix, b);
                if (removed < sys.blocks[size_t(b)].nominal && !sys.blocks[size_t(b)].internal) {
                    auto overlap = sys.redundancyOverlap(x, prefix, b);
                    std::ostringstream m;
                    m << q(sys.blocks[size_t(b)].name) << " now removes " << removed << " of "
                      << sys.blocks[size_t(b)].nominal << " DOF; already fixed by " << blockNames(sys, overlap);
                    withComponent(Problem{Severity::Error, "redundant_constraint", m.str(), {sys.blocks[size_t(b)].name},
                                          "remove or replace the constraint with a finer one", "redundancy"});
                    break;
                }
                prefix.push_back(b);
            }
        }
        for (auto& p : evaluateChecks(cs)) out.push_back(p);
        // [JNT-6, LNK-5] Joints relate two different links, in open chains.
        {
            auto mech = analyzeMechanism(cs);
            for (auto& p : mech.problems) withComponent(p);
            // [POSE-2, POSE-6] Every pose resolves and stays in range; an articulated Component has `home`.
            for (auto& ps : comp->poses) {
                std::vector<Problem> pp;
                poseValues(project, *comp, ps.name, pp);
                for (auto& p : pp) withComponent(p);
            }
            if (!comp->joints.empty() && !comp->pose("home"))
                withComponent(Problem{Severity::Warning, "missing_home",
                                      q(qn) + " has joints but no pose `home`; geometry is evaluated with its joints at 0 "
                                              "(or the nearest range end) [POSE-2]",
                                      {}, "define_pose(\"" + qn + "\", \"home\", {...}, \"...\")", "joints"});
        }
        // Anchors and sketch planes evaluate [ANC-*, SK-1].
        {
            AnchorEvaluator ae(cs);
            for (auto& a : comp->anchors) {
                if (!requiresHolds(a.requires_, *comp, cs.params())) continue;
                if (a.type == "faces" || a.type == "edges") continue;   // checked on the built geometry below
                try { ae.anchor(a.name); } catch (const Rejection& r) { withComponent(r.problem); }
            }
            for (auto& s : comp->sketches) {
                if (!requiresHolds(s.requires_, *comp, cs.params())) continue;
                try { ae.sketchPlane(s.name); } catch (const Rejection& r) { withComponent(r.problem); }
            }
        }
        // Geometry: every feature builds and every body is valid [KRN-6].
        geom::BuildOptions bo;
        bo.tessellate = false;
        auto built = geom::build(project, cs, bo);
        for (auto& p : built.problems) withComponent(p);
        // [MESH-2] A curved face far larger than the body's mesh tolerance: its mesh would be enormous
        // (flat faces never are). Refused, with the tolerance to set (the default suits small parts only).
        for (auto& b : built.bodies) {
            if (!b.instance.empty() || !b.shape) continue;   // an instance's bodies: its own Component's check
            const double size = geom::largestCurvedFaceSize(*b.shape);
            const double tol = geom::meshToleranceOf(b);
            if (size <= tol * geom::kMaxMeshSizeRatio) continue;
            // The smallest tolerance that passes, rounded up to a friendly value.
            double need = size / geom::kMaxMeshSizeRatio, nice = 0.01;
            for (double step : {0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0})
                if (step >= need) { nice = step; break; }
            const bool fromLayer = [&] { const Layer* l = comp->layer(b.layer); return l && l->meshTolerance > 0; }();
            char buf[64];
            std::snprintf(buf, sizeof buf, "%.0f", size);
            Problem p{Severity::Error, "mesh_too_fine",
                      "body `" + b.name + "` has a curved face " + buf + " mm across: at a mesh tolerance of " + expr::formatNumber(tol) +
                          " mm" + (b.meshTolerance > 0 ? (fromLayer ? " (its layer's)" : " (the Component's)")
                                                       : " (the default, meant for small parts)") +
                          " its mesh would have millions of triangles (minutes to draw, gigabytes of memory)",
                      {},
                      "set_mesh_tolerance(\"" + qn + "\", " + expr::formatNumber(nice) + ") (or only for this layer: {layer: \"" +
                          b.layer + "\"}); views and export get coarser, geometry and measurements stay exact",
                      "views"};
            p.members = {b.layer};
            withComponent(p);
        }
        // [REF-1] Query anchors still find what they expect.
        if (std::none_of(built.problems.begin(), built.problems.end(), [](const Problem& p) { return p.severity == Severity::Error; }))
            for (auto& p : geom::checkQueries(*comp, built)) withComponent(p);
        auto dof = cs.dofReport();
        if (dof.unreliable)
            withComponent(Problem{Severity::Warning, "dof_unreliable", dof.unreliableReason, {}, {}, "constraints"});
        for (auto& w : cs.warnings()) withComponent(Problem{Severity::Warning, "expression_warning", w, {}, {}, "expressions"});
    } catch (const Rejection& r) {
        Problem p = r.problem;
        p.component = qn;
        out.push_back(p);
    }
    return out;
}

namespace {
struct KeptValidation {
    std::weak_ptr<const Project> revision;
    std::string component;
    std::vector<Problem> problems;
};
std::mutex& keptMutex() {
    static std::mutex m;
    return m;
}
std::vector<KeptValidation>& kept() {
    static std::vector<KeptValidation> v;
    return v;
}
} // namespace

void rememberValidation(const std::shared_ptr<const Project>& revision, const std::string& component,
                        std::vector<Problem> problems) {
    std::lock_guard<std::mutex> lock(keptMutex());
    auto& v = kept();
    std::erase_if(v, [](auto& k) { return k.revision.expired(); });
    if (v.size() >= 64) v.erase(v.begin());
    v.push_back({revision, component, std::move(problems)});
}

std::optional<std::vector<Problem>> recallValidation(const std::shared_ptr<const Project>& revision,
                                                     const std::string& component) {
    std::lock_guard<std::mutex> lock(keptMutex());
    for (auto& k : kept())
        if (k.component == component && k.revision.lock() == revision) return k.problems;
    return std::nullopt;
}

std::vector<Problem> supplyProblems(const Project& project, const std::string& qn) {
    std::vector<Problem> out;
    const Component* root = project.component(qn);
    if (!root) return out;
    auto own = [&](const Component& c, const std::string& inProduct) {
        auto add = [&](const std::string& code, const std::string& message, const std::string& hint) {
            Problem p;
            p.code = code;
            p.component = qn;
            p.message = (inProduct.empty() ? "" : "in the product " + q(qn) + ": ") + message;
            p.hint = hint;
            p.guide = "bom";
            p.members = {c.qualifiedName};
            out.push_back(p);
        };
        const std::string n = q(c.qualifiedName);
        if (c.supplyMethod.empty())
            add("supply_method_missing", n + " does not say how it is obtained (supply_method)",
                "set_supply_method(\"" + c.qualifiedName + "\", \"purchased\" | \"manufactured\" (with a process) | \"none\")");
        else if (c.supplyMethod == "manufactured" && c.manufacturingProcess.empty())
            add("manufacturing_process_missing", n + " is manufactured but says not how (manufacturing_process)",
                "set_supply_method(\"" + c.qualifiedName + "\", \"manufactured\", \"fdm\" | \"resin\" | \"laser\" | \"cnc\" | \"other\")");
        else if (c.supplyMethod != "manufactured" && !c.manufacturingProcess.empty())
            add("manufacturing_process_unexpected", n + " is " + c.supplyMethod + " but has a manufacturing_process",
                "set_supply_method(\"" + c.qualifiedName + "\", \"" + c.supplyMethod + "\") drops it");
        if (c.supplyMethod == "none")
            for (auto& l : c.layers)
                if (l.kind == "material") {
                    add("supply_none_with_bodies", n + " has the supply method none but the material layer " + q(l.name),
                        "none is for assemblies without material bodies of their own: set purchased or manufactured");
                    break;
                }
        if (c.willGenerateBom && c.isTemplate())
            add("bom_on_template", n + " is a template (it has parameters) and cannot be a product",
                "set_will_generate_bom(\"" + c.qualifiedName + "\", false); mark a Component that instances it");
        for (auto& l : c.layers) {
            if (l.printFace.empty()) continue;
            const Anchor* a = c.anchor(l.printFace);
            if (!a || a->type != "faces")
                add("print_face_invalid", "layer " + q(l.name) + " of " + n + ": its print face " + q(l.printFace) +
                                              " is not a faces anchor of the Component",
                    "set_print_face(\"" + c.qualifiedName + "\", \"" + l.name + "\") goes back to the default");
        }
    };
    own(*root, "");
    // A product: every Component in it must say how it is obtained (a purchased one is not looked into).
    if (root->willGenerateBom) {
        std::set<std::string> seen{qn};
        std::function<void(const Component&)> walk = [&](const Component& c) {
            if (c.supplyMethod == "purchased") return;
            for (auto& in : c.instances) {
                if (!seen.insert(in.component).second) continue;
                if (const Component* cc = project.component(in.component)) {
                    own(*cc, qn);
                    walk(*cc);
                }
            }
        };
        walk(*root);
    }
    return out;
}

} // namespace rc::eval
