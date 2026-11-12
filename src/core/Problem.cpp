#include "core/Problem.h"

namespace rc {

const char* severityName(Severity s) {
    switch (s) {
    case Severity::Error: return "error";
    case Severity::Warning: return "warning";
    case Severity::Info: return "info";
    }
    return "?";
}

std::string Problem::text() const {
    std::string s;
    if (!file.empty()) {
        s += file;
        if (line > 0) s += ":" + std::to_string(line);
        s += ": ";
    }
    if (!component.empty() && file.empty()) s += "[" + component + "] ";
    s += message;
    if (!hint.empty()) s += "\nHint: " + hint;
    if (!guide.empty()) s += "\nSee guide \"" + guide + "\".";
    return s;
}

Rejection reject(std::string code, std::string message, std::string hint, std::string guide,
                 std::vector<std::string> members) {
    Problem p;
    p.code = std::move(code);
    p.message = std::move(message);
    p.hint = std::move(hint);
    p.guide = std::move(guide);
    p.members = std::move(members);
    return Rejection(std::move(p));
}

} // namespace rc
