// Revisions and undo/redo [REV-*].
//
// A revision is an immutable snapshot of the whole project, resolved values
// included [REV-3]. Each successful edit, each undo and each redo produces
// exactly one revision [REV-2]. All revisions stay viewable for the session
// [REV-6]; nothing here is ever written to disk [REV-7].
#pragma once

#include "core/Model.h"

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace rc {

struct Revision {
    int id = 0;                                // 1, 2, 3 ... in order of creation
    std::string label;                         // "edit", "undo to #3", "load", ...
    int callId = 0;                            // the MCP call that produced it [REV-5]; 0 for load
    std::shared_ptr<const Project> project;
};

class RevisionStack {
public:
    explicit RevisionStack(Project initial);

    Revision current() const;
    std::optional<Revision> get(int id) const;
    std::vector<Revision> all() const;

    // A new edit: discards the redo sequence [REV-6].
    Revision pushEdit(Project p, std::string label, int callId);
    // Returns nullopt when there is nothing to undo / redo.
    std::optional<Revision> undo(int callId);
    std::optional<Revision> redo(int callId);
    bool canUndo() const;
    bool canRedo() const;

    // Save tracking (outside git mode).
    void markSaved();
    bool isSaved() const;

private:
    mutable std::mutex mutex_;
    std::vector<Revision> revisions_;          // every revision of the session
    std::vector<int> chain_;                   // edit states reachable by undo/redo (revision ids)
    size_t pos_ = 0;                           // index in chain_ of the current state
    int currentId_ = 1;
    std::shared_ptr<const Project> saved_;
};

} // namespace rc
