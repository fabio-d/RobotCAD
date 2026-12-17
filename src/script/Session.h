// The running session: the project in memory, its revisions, the MCP call
// log (monitor), and the direct tools.
//
// Calls are applied one at a time, in arrival order: everything goes
// through submit(), which runs on a single worker thread. The GUI reads
// revisions and the monitor (both thread safe) and is told about changes by
// signals.
#pragma once

#include "core/Revisions.h"
#include "script/Sandbox.h"

#include <QDateTime>
#include <QFuture>
#include <QJsonObject>
#include <QObject>
#include <QVariantMap>
#include <QThreadPool>
#include <atomic>
#include <map>
#include <optional>
#include <algorithm>
#include <mutex>
#include <utility>
#include <set>
#include "api/Bom.h"

namespace rc::script {

struct ToolReply {
    std::string text;
    std::vector<Image> images;
    bool isError = false;
    std::optional<ShowRequest> show;   // handed to the window after the call
};

// One MCP call (or UI action) as the monitor shows it.
struct MonitorEntry {
    int callId = 0;
    QDateTime time;
    std::string tool;
    std::string input;              // the script, or the arguments as JSON
    ToolReply reply;
    int revisionId = 0;             // the revision the call produced, or 0
    int revisionBefore = 0;         // the revision the call started from
    std::vector<TraceEntry> trace;
    std::string source = "mcp";     // "mcp" or "ui"
};

class Session : public QObject {
    Q_OBJECT
public:
    Session(Project initial, std::vector<Problem> loadProblems, QObject* parent = nullptr);
    ~Session() override;

    // At most this many MCP calls running or waiting at once; more are refused at once with
    // "busy, try again in 30 seconds" (nothing done). Calls from the window (save) are never refused.
    static constexpr int kMaxPendingMcp = 2;

    // Runs a tool call on the session thread; the future completes with the reply.
    // `requestKey` identifies the MCP request so that a later cancellation can find it.
    QFuture<ToolReply> submit(const std::string& tool, const QJsonObject& args, const std::string& source = "mcp",
                              const std::string& requestKey = {});
    // A job of the window (File > Save, Update of a bill of materials): on the same worker thread,
    // after any running call, but not an MCP call: no monitor entry, no call id, never refused.
    QFuture<ToolReply> submitInternal(const std::string& tool, const QJsonObject& args);
    ToolReply callInternal(const std::string& tool, const QJsonObject& args);
    // Same, synchronously (for tests and tools that run on the session thread already).
    ToolReply call(const std::string& tool, const QJsonObject& args, const std::string& source = "mcp",
                   const std::string& requestKey = {});

    // The client cancelled a request. A call that has not started yet is
    // skipped; an edit that was already applied stays applied (calls are atomic),
    // and the next reply says so, with the revision to undo.
    void noteCancelled(const std::string& requestKey);
    // A call (MCP or the window's) is running or waiting: the project cannot be switched now.
    bool busy() const { return pendingMcp_.load() > 0 || pool_.activeThreadCount() > 0; }

    RevisionStack& revisions() { return revisions_; }
    const RevisionStack& revisions() const { return revisions_; }
    std::vector<MonitorEntry> monitor() const;
    std::vector<Problem> loadProblems() const { return loadProblems_; }
    // Bills of materials, part notes and print plans of the products (not in the revisions).
    const bom::Store& bomStore() const { return bomStore_; }
    // The user's note on a part (from the window; the model uses set_part_note). Not a revision.
    void setPartNote(const std::string& root, const std::string& part, const std::string& text);
    // The window's edit of a print plan (it keeps its own undo). Not a revision.
    void setPlan(const std::string& root, const bom::Plan& plan);
    // Applies print plan operations (all or none; throws Rejection) and makes the groups' files
    // follow: renamed with their group, to the trash when it is deleted. Returns what was done. Any thread.
    std::string editPrintPlan(const std::string& root, const QVariantList& operations);
    // Thumbnails drawn later: not a change of the plan (nothing to save).
    void setThumbnails(const std::string& root, const std::map<std::string, std::string>& byPart) { bomStore_.setThumbnails(root, byPart); }
    // Unsaved: the revision differs from the saved one, or a plan (BOM snapshot, note, print plan)
    // changed since the last save.
    bool unsaved() const { return !revisions_.isSaved() || bomStore_.dirty(); }
    bool planUnsaved() const { return bomStore_.dirty(); }
    // Files of elements that no longer exist: a save leaves them on disk and lists them here; the window
    // asks the user whether to delete them. Taking the list empties it.
    std::vector<std::string> takeStaleFiles();
    Limits& limits() { return limits_; }

    // The direct tools, with their descriptions (MCP tools/list).
    struct ToolInfo {
        std::string name;
        std::string description;
        QJsonObject inputSchema;
        bool readOnly;
    };
    static std::vector<ToolInfo> tools();
    static std::string serverInstructions();
    static std::string guide(const std::string& topic, bool* found = nullptr);
    static std::vector<std::string> guideTopics();

signals:
    void revisionChanged(int revisionId);
    // Show the user a Component at these joint values (canonical path -> internal value).
    void showRequested(QString component, QString pose, QVariantMap values, QString note);
    void monitorChanged();
    void staleFilesFound();   // a save left files of removed elements on disk (takeStaleFiles)
    void savedChanged();   // the project was saved (or became unsaved) without a new revision
    void bomChanged(QString root);   // a snapshot, note or print plan changed
    void printFilesChanged(QString root);   // a group's files in print_plan/ were written

private:
    ToolReply dispatch(const std::string& tool, const QJsonObject& args, MonitorEntry& entry);
    ToolReply runScriptTool(const std::string& source, bool edit, MonitorEntry& entry,
                            std::optional<double> timeLimitS = std::nullopt);

    RevisionStack revisions_;
    std::vector<Problem> loadProblems_;
    std::set<std::string> knownFiles_;   // files on disk this session read or wrote
    std::mutex staleMutex_;
    std::vector<std::string> staleFiles_;
    bom::Store bomStore_;                // snapshots, notes, print plans: outside the revisions
    mutable std::mutex monitorMutex_;
    std::vector<MonitorEntry> monitor_;
    int nextCallId_ = 1;
    QThreadPool pool_;
    std::atomic<int> pendingMcp_{0};   // MCP calls running or waiting
    Limits limits_;

    std::mutex cancelMutex_;
    std::set<std::string> cancelled_;               // cancelled request keys not yet seen running
    std::map<std::string, int> appliedByKey_;       // request key -> revision it produced (recent)
    std::vector<std::string> notices_;              // told in the next reply
};

} // namespace rc::script
