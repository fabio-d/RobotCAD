#include "core/Revisions.h"

namespace rc {

RevisionStack::RevisionStack(Project initial) {
    Revision r;
    r.id = 1;
    r.label = "load";
    r.project = std::make_shared<const Project>(std::move(initial));
    revisions_.push_back(r);
    chain_.push_back(1);
    pos_ = 0;
    currentId_ = 1;
    saved_ = r.project;
}

Revision RevisionStack::current() const {
    std::lock_guard lock(mutex_);
    return revisions_[size_t(currentId_ - 1)];
}

std::optional<Revision> RevisionStack::get(int id) const {
    std::lock_guard lock(mutex_);
    if (id < 1 || size_t(id) > revisions_.size()) return std::nullopt;
    return revisions_[size_t(id - 1)];
}

std::vector<Revision> RevisionStack::all() const {
    std::lock_guard lock(mutex_);
    return revisions_;
}

Revision RevisionStack::pushEdit(Project p, std::string label, int callId) {
    std::lock_guard lock(mutex_);
    Revision r;
    r.id = int(revisions_.size()) + 1;
    r.label = std::move(label);
    r.callId = callId;
    r.project = std::make_shared<const Project>(std::move(p));
    revisions_.push_back(r);
    chain_.resize(pos_ + 1);
    chain_.push_back(r.id);
    pos_ = chain_.size() - 1;
    currentId_ = r.id;
    return r;
}

std::optional<Revision> RevisionStack::undo(int callId) {
    std::lock_guard lock(mutex_);
    if (pos_ == 0) return std::nullopt;
    --pos_;
    const Revision& target = revisions_[size_t(chain_[pos_] - 1)];
    Revision r;
    r.id = int(revisions_.size()) + 1;
    r.label = "undo to #" + std::to_string(target.id);
    r.callId = callId;
    r.project = target.project;   // the exact snapshot, resolved values included [US-48]
    revisions_.push_back(r);
    currentId_ = r.id;
    return r;
}

std::optional<Revision> RevisionStack::redo(int callId) {
    std::lock_guard lock(mutex_);
    if (pos_ + 1 >= chain_.size()) return std::nullopt;
    ++pos_;
    const Revision& target = revisions_[size_t(chain_[pos_] - 1)];
    Revision r;
    r.id = int(revisions_.size()) + 1;
    r.label = "redo to #" + std::to_string(target.id);
    r.callId = callId;
    r.project = target.project;
    revisions_.push_back(r);
    currentId_ = r.id;
    return r;
}

bool RevisionStack::canUndo() const {
    std::lock_guard lock(mutex_);
    return pos_ > 0;
}

bool RevisionStack::canRedo() const {
    std::lock_guard lock(mutex_);
    return pos_ + 1 < chain_.size();
}

void RevisionStack::markSaved() {
    std::lock_guard lock(mutex_);
    saved_ = revisions_[size_t(currentId_ - 1)].project;
}

bool RevisionStack::isSaved() const {
    std::lock_guard lock(mutex_);
    return saved_ == revisions_[size_t(currentId_ - 1)].project;
}

} // namespace rc
