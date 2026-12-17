// Revisions and undo/redo.
//
// A revision is an immutable snapshot of the whole project, resolved values
// included. Each successful edit, each undo and each redo produces
// exactly one revision. All revisions stay viewable for the session;
// nothing here is ever written to disk.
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
    int callId = 0;                            // the MCP call that produced it; 0 for load
    std::shared_ptr<const Project> project;
};

class RevisionStack {
public:
    explicit RevisionStack(Project initial);

    Revision current() const;
    std::optional<Revision> get(int id) const;
    std::vector<Revision> all() const;

    // A new edit: discards the redo sequence.
    Revision pushEdit(Project p, std::string label, int callId);
    // Returns nullopt when there is nothing to undo / redo.
    std::optional<Revision> undo(int callId);
    std::optional<Revision> redo(int callId);
    bool canUndo() const;
    bool canRedo() const;

    // Save tracking.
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
