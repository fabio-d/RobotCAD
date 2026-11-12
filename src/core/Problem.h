// Problems: rejections, flags and failed checks [PRI-4, REP-4].
#pragma once

#include <stdexcept>
#include <string>
#include <vector>

namespace rc {

enum class Severity { Error, Warning, Info };

struct Problem {
    Severity severity = Severity::Error;
    std::string code;                  // stable identifier, e.g. "redundant_constraint"
    std::string message;               // what was wrong, in glossary terms
    std::vector<std::string> members;  // members involved, by path
    std::string hint;                  // what to try
    std::string guide;                 // which guide covers it
    std::string component;             // qualified name of the Component, if any
    std::string file;                  // for load-time problems
    int line = 0;                      // for load-time problems

    std::string text() const;          // one-paragraph rendering for replies
};

// Thrown by any operation that refuses an edit. Nothing has been changed.
struct Rejection : std::runtime_error {
    Problem problem;
    explicit Rejection(Problem p) : std::runtime_error(p.message), problem(std::move(p)) {}
};

// Convenience constructor.
Rejection reject(std::string code, std::string message, std::string hint = {}, std::string guide = {},
                 std::vector<std::string> members = {});

const char* severityName(Severity s);

} // namespace rc
