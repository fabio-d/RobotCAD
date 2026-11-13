// [START-6..12] Retry over branches when the nearest solution is rejected
// after building: a vanished or split reference, a kernel failure, a failed
// check. Constraints with two branches, at any level of the Component's
// instance tree, are flipped: single flips first, then pairs, then triples,
// each size in order of how little the design moves. Only constraints that can
// affect the failure take part: those connected, through shared unknowns, to
// what the failing item reads. The search stops after a fixed number of
// combinations or at the second valid result. The bound is a count, never a
// time, so the same edit gives the same answer everywhere.
#pragma once

#include "core/Model.h"
#include "core/Problem.h"
#include "eval/Validate.h"

#include <string>
#include <vector>

namespace rc::eval {

inline constexpr int kRetryBudget = 64;   // [START-9] combinations tried at most

// Problems a different branch might cure (geometry, references, checks).
bool retryable(const Problem& p);

struct RetryResult {
    std::vector<Candidate> valid;          // 0, 1 or 2 valid alternatives, nearest first
    std::vector<std::string> constraints;  // the constraints that took part (instance path / name)
    int tried = 0;                         // combinations solved
    bool exhaustive = false;               // every combination of the participants was tried
    int completeSize = 0;                  // all combinations up to this many flips were tried
    std::string summary;                   // what was searched, for the reply [START-10]
};

// Searches for a valid alternative to the stored solution of `component`,
// which validation rejected with `failures`.
RetryResult retryBranches(const Project& project, const std::string& component, const std::vector<Problem>& failures);

} // namespace rc::eval
