// Running one script in a fresh, closed interpreter [SCR-*, SBX-*].
//
// - Only the registered functions and the maths helpers exist [SBX-1].
//   `query` scripts see only read functions [SCR-11].
// - No clock, no randomness, no files, no network, no modules [SCR-7, SBX-4].
// - A watchdog thread interrupts the engine on timeout or excessive memory
//   growth [SBX-2, SBX-3].
// - Each call starts a fresh interpreter: nothing survives between calls [SCR-8].
// - An `edit` script is one transaction: full validation at the end; on any
//   failure nothing is applied [SCR-3, SCR-4].
#pragma once

#include <map>

#include "core/Revisions.h"
#include "script/Context.h"

#include <QJsonValue>
#include <optional>
#include <string>
#include <vector>

namespace rc::script {

struct Limits {
    // [SCR-T1] The script's own run time; the rebuild and checks after it are not counted. The query and
    // edit tools take time_limit (seconds) to change it for one call, up to kMaxTimeLimitS.
    static constexpr int kMaxTimeLimitS = 900;
    int timeoutMs = 120000;
    long long memoryGrowthBytes = 1536LL * 1024 * 1024;
};

struct ScriptResult {
    bool ok = false;
    std::string kind;                 // "ok", "rejected", "proposal", "script_error", "timeout", "memory", "invalid"
    std::string text;                 // the reply text for the caller
    std::vector<Image> images;        // attached images, or candidate previews
    std::optional<Project> project;   // edit: the new project state when ok
    std::vector<TraceEntry> trace;
    std::vector<std::string> changed; // Components touched by an edit
    std::map<std::string, std::vector<Problem>> validated;   // edit: each accepted Component's validation
    double scriptSeconds = 0;         // the script itself (what the time limit covers)
    std::vector<std::string> flags;
    int line = 0;                     // script line of the failure
    std::optional<ShowRequest> show;  // [Q-8] for the user's window, when ok
};

ScriptResult runScript(const std::string& source, bool edit, const Project& start, const RevisionStack* revisions,
                       const Limits& limits = {}, const bom::Store* bomStore = nullptr);

// JavaScript features that do not work in this interpreter (recorded for the
// server instructions [SBX-5, O-11]).
const char* unsupportedJavaScript();

} // namespace rc::script
