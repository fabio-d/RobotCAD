// [UI-R1] Background work for the window, newest request first. At most one job runs; a request
// made meanwhile waits, and a newer one replaces it (only the latest state matters). Results are
// applied on the GUI thread in request order, so the window only ever moves forward, and keeps
// showing the previous state while a job runs.
#pragma once

#include <QFutureWatcher>
#include <QObject>
#include <QtConcurrent/QtConcurrentRun>

#include <functional>
#include <utility>

namespace rc::app {

template <class R>
class LatestJob {
public:
    // `apply` runs on the GUI thread with each result; `busy` (optional) when running starts or stops.
    LatestJob(QObject* context, std::function<void(R)> apply, std::function<void(bool)> busy = {})
        : apply_(std::move(apply)), busy_(std::move(busy)) {
        watcher_ = new QFutureWatcher<R>(context);
        QObject::connect(watcher_, &QFutureWatcher<R>::finished, context, [this] {
            running_ = false;
            if (!watcher_->future().isCanceled()) apply_(watcher_->future().result());
            startNext();
            if (!running_ && busy_) busy_(false);
        });
    }
    ~LatestJob() {
        // A job still running finishes on its own; its result is no longer wanted.
        watcher_->disconnect();
        watcher_->deleteLater();
        if (running_ && busy_) busy_(false);
    }
    LatestJob(const LatestJob&) = delete;
    LatestJob& operator=(const LatestJob&) = delete;

    // `work` runs on a pool thread: it must only read what it captured (by value).
    void request(std::function<R()> work) {
        pending_ = std::move(work);
        if (!running_) {
            if (busy_) busy_(true);
            startNext();
        }
    }
    bool running() const { return running_; }

private:
    void startNext() {
        if (!pending_) return;
        auto work = std::move(pending_);
        pending_ = nullptr;
        running_ = true;
        watcher_->setFuture(QtConcurrent::run(std::move(work)));
    }

    std::function<void(R)> apply_;
    std::function<void(bool)> busy_;
    QFutureWatcher<R>* watcher_ = nullptr;
    std::function<R()> pending_;
    bool running_ = false;
};

} // namespace rc::app
