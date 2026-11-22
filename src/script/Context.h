// State of one script call (one `query` or one `edit`).
#pragma once

#include "core/Model.h"
#include "core/Problem.h"
#include "core/Revisions.h"
#include "eval/Validate.h"
#include "script/ViewerState.h"

#include <QByteArray>
#include <QJSEngine>
#include <QJSValue>
#include <QVariant>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace rc::bom {
class Store;
}

namespace rc::script {

struct Image {
    std::string handle;     // "image:1"
    std::string label;
    QByteArray png;
    int width = 0, height = 0;
    std::string caption;    // appended to the label when attached (e.g. a ruler table)
};

struct TraceEntry {
    std::string function;
    std::string args;       // compact JSON, truncated
    std::string result;     // one line: compact JSON (truncated) or the error
    bool failed = false;
    std::string argsFull;   // the arguments as indented JSON (capped), for the monitor's detail view
    std::string resultFull; // the whole result as indented JSON (capped), or the error
};

// Caps on images per call and on their resolution [REP-7].
inline constexpr int kMaxImagesPerCall = 8;
inline constexpr int kMaxImageSide = 1600;

struct CallContext {
    QJSEngine* engine = nullptr;
    bool editMode = false;
    Project project;                        // working copy: an edit's, or a query's own (never kept) [SCR-11]
    bool queryChanged = false;              // [SCR-11] a query called a function that changes the design
    std::set<std::string> touched;          // Components to validate at the end [SCR-4]
    std::vector<TraceEntry> trace;          // functions called, in order [UI-MON2]
    std::vector<Image> rendered;            // render handles
    std::vector<Image> attached;            // returned to the caller [REP-6]
    std::vector<std::string> flags;         // notices for the change report
    std::string currentFunction;
    std::optional<Problem> failure;         // the last rejection (cleared when the script catches it)
    bool fatal = false;                     // an internal error: not catchable
    // [SCR-4] Checks that need the script's final state (e.g. remove_member's references), run before
    // the full validation; each returns a problem when the final state is still wrong.
    std::vector<std::function<std::optional<Problem>(const Project&)>> endChecks;
    std::optional<eval::Proposal> proposal; // the proposal that stopped the script
    std::vector<Image> proposalImages;
    int failureLine = 0;
    int nextImage = 1;
    // [START-11] Retry candidates confirmed in the script: Component -> candidate id.
    std::map<std::string, std::string> retryChoices;
    const RevisionStack* revisions = nullptr;
    const bom::Store* bomStore = nullptr;   // [BOM-8] the session's BOM data (bom(), print_plan())
    std::optional<ShowRequest> show;        // [Q-8] the last show_pose of the script

    // Lookups that reject with "did you mean" [REP-5].
    const Component& component(const std::string& qn) const;
    // Copy-on-write access for edits; marks the Component for final validation.
    Component& editComponent(const std::string& qn);

    QJSValue toJS(const QVariant& v) const { return engine->toScriptValue(v); }
};

} // namespace rc::script
