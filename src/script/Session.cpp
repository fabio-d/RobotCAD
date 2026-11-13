#include "script/Session.h"

#include "api/Export.h"
#include "eval/Poses.h"
#include "solver/Profile.h"

#include "api/Registry.h"
#include "io/ProjectIO.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QtConcurrent/QtConcurrentRun>

#include <sstream>

// Resources in a static library must be registered explicitly.
static void initDocsResources() { Q_INIT_RESOURCE(docs); }

namespace rc::script {

static void ensureResources() {
    static const bool done = (initDocsResources(), true);
    (void)done;
}

namespace {

QString resourceText(const QString& path) {
    ensureResources();
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return {};
    return QString::fromUtf8(f.readAll());
}

QJsonObject schema(std::initializer_list<std::tuple<const char*, const char*, const char*, bool>> props) {
    QJsonObject p;
    QJsonArray required;
    for (auto& [name, type, doc, req] : props) {
        QJsonObject o;
        if (std::string(type) == "string|array") {
            o["anyOf"] = QJsonArray{QJsonObject{{"type", "string"}},
                                    QJsonObject{{"type", "array"}, {"items", QJsonObject{{"type", "string"}}}}};
        } else o["type"] = type;
        o["description"] = doc;
        p[name] = o;
        if (req) required.append(name);
    }
    QJsonObject s{{"type", "object"}, {"properties", p}};
    if (!required.isEmpty()) s["required"] = required;
    return s;
}

std::string scriptText(const QJsonObject& args) {
    return args.value("script").toString().toStdString();
}

} // namespace

Session::Session(Project initial, std::vector<Problem> loadProblems, QObject* parent)
    : QObject(parent), revisions_(std::move(initial)), loadProblems_(std::move(loadProblems)) {
    pool_.setMaxThreadCount(1);       // one call at a time, in arrival order [MCP-2]
    pool_.setExpiryTimeout(-1);
    pool_.setStackSize(64 * 1024 * 1024); // deep JavaScript recursion should fail cleanly, not crash
}

Session::~Session() { pool_.waitForDone(); }

std::vector<MonitorEntry> Session::monitor() const {
    std::lock_guard lock(monitorMutex_);
    return monitor_;
}

bool Session::gitMode() const {
    auto root = revisions_.current().project->root;
    if (root.empty()) return false;
    QDir d(QString::fromStdString(root));
    while (true) {
        if (QFileInfo::exists(d.filePath(".git"))) return true;
        if (!d.cdUp()) return false;
    }
}

QFuture<ToolReply> Session::submit(const std::string& tool, const QJsonObject& args, const std::string& source,
                                   const std::string& requestKey) {
    return QtConcurrent::run(&pool_, [this, tool, args, source, requestKey] { return call(tool, args, source, requestKey); });
}

void Session::noteCancelled(const std::string& requestKey) {
    if (requestKey.empty()) return;
    std::lock_guard lock(cancelMutex_);
    auto it = appliedByKey_.find(requestKey);
    if (it != appliedByKey_.end()) {
        notices_.push_back("the call you cancelled (request " + requestKey + ") had already been applied as revision #" +
                           std::to_string(it->second) + "; it is part of the design now. undo reverts it.");
        appliedByKey_.erase(it);
    } else {
        cancelled_.insert(requestKey);
    }
}

ToolReply Session::call(const std::string& tool, const QJsonObject& args, const std::string& source,
                        const std::string& requestKey) {
    if (!requestKey.empty()) {
        std::lock_guard lock(cancelMutex_);
        if (cancelled_.erase(requestKey)) {
            // Cancelled before it ran: nothing to do, nothing recorded.
            return {"Cancelled by the client before it ran; nothing was applied.", {}, true};
        }
    }
    MonitorEntry entry;
    {
        std::lock_guard lock(monitorMutex_);
        entry.callId = nextCallId_++;
    }
    entry.time = QDateTime::currentDateTime();
    entry.tool = tool;
    entry.source = source;
    entry.revisionBefore = revisions_.current().id;
    entry.input = (tool == "query" || tool == "edit") ? scriptText(args)
                                                      : QJsonDocument(args).toJson(QJsonDocument::Compact).toStdString();
    ToolReply reply;
    try {
        reply = dispatch(tool, args, entry);
    } catch (const Rejection& r) {
        reply.text = r.problem.text();
        reply.isError = true;
    } catch (const std::exception& e) {
        reply.text = std::string("internal error: ") + e.what();
        reply.isError = true;
    }
    {
        std::lock_guard lock(cancelMutex_);
        if (!requestKey.empty() && entry.revisionId) {
            if (cancelled_.erase(requestKey))   // cancelled while it was running
                notices_.push_back("the call you cancelled (request " + requestKey + ") finished before the "
                                   "cancellation arrived and was applied as revision #" +
                                   std::to_string(entry.revisionId) + "; undo reverts it.");
            else {
                appliedByKey_[requestKey] = entry.revisionId;
                if (appliedByKey_.size() > 64) appliedByKey_.erase(appliedByKey_.begin());
            }
        } else if (!requestKey.empty()) {
            cancelled_.erase(requestKey);       // a cancelled query has no effect to report
        }
        if (!notices_.empty()) {
            // Tell the client in the very next reply, whatever it is.
            std::string n;
            for (auto& x : notices_) n += "\nnotice: " + x;
            reply.text += n;
            notices_.clear();
        }
    }
    entry.reply = reply;
    {
        std::lock_guard lock(monitorMutex_);
        monitor_.push_back(entry);   // in memory only [UI-MON4]
    }
    emit monitorChanged();
    solver::profile::report(("after " + tool).c_str());
    if (entry.revisionId) emit revisionChanged(entry.revisionId);
    if (reply.show && !reply.isError) {
        QVariantMap v;
        for (auto& [k, x] : reply.show->jointValues) v[QString::fromStdString(k)] = x;
        emit showRequested(QString::fromStdString(reply.show->component), QString::fromStdString(reply.show->pose), v,
                           QString::fromStdString(reply.show->note));
    }
    return reply;
}

ToolReply Session::runScriptTool(const std::string& source, bool edit, MonitorEntry& entry) {
    Revision start = revisions_.current();
    ScriptResult r = runScript(source, edit, *start.project, &revisions_, limits_);
    entry.trace = r.trace;
    ToolReply reply;
    reply.text = r.text;
    reply.images = r.images;
    reply.isError = !r.ok;
    if (r.ok) reply.show = r.show;
    if (r.ok && edit && r.project) {
        // [SCR-3] One successful edit is exactly one revision.
        Revision rv = revisions_.pushEdit(std::move(*r.project), "edit", entry.callId);
        entry.revisionId = rv.id;
        reply.text += "\nrevision #" + std::to_string(rv.id);
        if (!gitMode()) reply.text += " (unsaved)";
    }
    return reply;
}

ToolReply Session::dispatch(const std::string& tool, const QJsonObject& args, MonitorEntry& entry) {
    const auto& reg = api::Registry::instance();
    if (tool == "query") return runScriptTool(scriptText(args), false, entry);
    if (tool == "edit") return runScriptTool(scriptText(args), true, entry);
    if (tool == "list_api") return {reg.list(args.value("filter").toString().toStdString()), {}, false};
    if (tool == "describe_api") {
        std::vector<std::string> names;
        QJsonValue v = args.value("names");
        if (v.isString()) names.push_back(v.toString().toStdString());
        for (auto x : v.toArray()) names.push_back(x.toString().toStdString());
        if (names.empty()) return {"describe_api needs `names`: one function name or an array of names.", {}, true};
        std::ostringstream o;
        bool error = false;
        for (auto& n : names) {
            if (auto f = reg.find(n)) o << reg.describe(*f) << "\n";
            else {
                std::vector<std::string> all;
                for (auto& f2 : reg.all()) all.push_back(f2.name);
                auto sug = expr::suggestNames(n, all);
                o << "There is no function `" << n << "`.";
                if (!sug.empty()) o << " Did you mean `" << sug[0] << "`?";
                o << " list_api lists them all.\n\n";
                error = true;
            }
        }
        return {o.str(), {}, error && names.size() == 1};
    }
    if (tool == "get_guide") {
        std::string topic = args.value("topic").toString().toStdString();
        bool found = true;
        std::string text = guide(topic, &found);
        return {text, {}, !found};
    }
    if (tool == "undo" || tool == "redo") {
        auto r = tool == "undo" ? revisions_.undo(entry.callId) : revisions_.redo(entry.callId);
        if (!r) return {tool == "undo" ? "Nothing to undo." : "Nothing to redo.", {}, false};
        entry.revisionId = r->id;
        std::string text = (tool == "undo" ? "Undone. " : "Redone. ") + std::string("The project is now as at ") +
                           r->label.substr(r->label.find('#')) + ", stored values included (revision #" +
                           std::to_string(r->id) + ").";
        if (!revisions_.isSaved() && !gitMode()) text += " Unsaved changes exist.";
        return {text, {}, false};
    }
    if (tool == "save") {
        auto cur = revisions_.current();
        if (cur.project->root.empty()) return {"This project has no directory; it cannot be saved.", {}, true};
        if (gitMode())
            return {"The project is inside a git repository, so it is in git mode: files are written only when a "
                    "revision is committed [SAVE-2]. commit_revision arrives in milestone 9; until then a project "
                    "in git mode cannot be written from here. Nothing was written.",
                    {}, true};
        io::saveProject(*cur.project);
        revisions_.markSaved();
        return {"Saved revision #" + std::to_string(cur.id) + " to " + cur.project->root + ".", {}, false};
    }
    if (tool == "export_mesh") {
        // [EXM-1] A direct tool: it writes files, outside the undoable design [TOOL-2].
        auto cur = revisions_.current();
        api::MeshExportRequest req;
        req.component = args.value("component").toString().toStdString();
        req.path = args.value("file").toString().toStdString();
        if (req.component.empty() || req.path.empty())
            return {"export_mesh needs `component` and `file` (ending in .stl or .obj).", {}, true};
        if (args.contains("tolerance")) req.tolerance = args.value("tolerance").toDouble();
        const Component* c = cur.project->component(req.component);
        if (!c) {
            std::vector<std::string> all;
            for (auto& [qn, x] : cur.project->components) all.push_back(qn);
            auto sug = expr::suggestNames(req.component, all);
            return {"There is no Component `" + req.component + "`." + (sug.empty() ? "" : " Did you mean `" + sug[0] + "`?"), {}, true};
        }
        std::string pose = args.value("pose").toString().toStdString();
        if (!pose.empty()) {
            if (!eval::poseExists(*cur.project, *c, pose)) return {eval::unknownPoseMessage(*cur.project, *c, pose) + ".", {}, true};
            std::vector<Problem> problems;
            req.pose = eval::poseValues(*cur.project, *c, pose, problems);
            for (auto& p : problems)
                if (p.severity == Severity::Error) return {p.text(), {}, true};
            req.poseLabel = "`" + pose + "`";
        }
        auto r = api::exportMesh(*cur.project, req);
        return {r.text, {}, !r.ok};
    }
    return {"Unknown tool `" + tool + "`.", {}, true};
}

std::vector<Session::ToolInfo> Session::tools() {
    auto desc = [](const char* name) {
        return resourceText(QString(":/docs/tools/%1.md").arg(name)).toStdString();
    };
    return {
        {"query", desc("query"), schema({{"script", "string", "JavaScript: read-only functions only; `return` a value", true}}), true},
        {"edit", desc("edit"), schema({{"script", "string", "JavaScript: one transaction; `return` a value", true}}), false},
        {"list_api", desc("list_api"), schema({{"filter", "string", "optional: part of a name, or a category", false}}), true},
        {"describe_api", desc("describe_api"), schema({{"names", "string|array", "a function name or an array of names", true}}), true},
        {"get_guide", desc("get_guide"), schema({{"topic", "string", "a topic; omit for the list of topics", false}}), true},
        {"undo", desc("undo"), schema({}), false},
        {"redo", desc("redo"), schema({}), false},
        {"save", desc("save"), schema({}), false},
        {"export_mesh", desc("export_mesh"),
         schema({{"component", "string", "qualified name of the Component", true},
                 {"file", "string", "path ending in .stl or .obj; relative paths are in the project directory", true},
                 {"pose", "string", "optional: a pose name; default home", false},
                 {"tolerance", "number", "optional: tessellation tolerance in mm (default 0.05)", false}}),
         false},
    };
}

std::string Session::serverInstructions() {
    std::string s = resourceText(":/docs/server_instructions.md").toStdString();
    s += "\nJAVASCRIPT IN SCRIPTS. Not available: ";
    s += unsupportedJavaScript();
    s += "\n";
    return s;
}

std::vector<std::string> Session::guideTopics() {
    ensureResources();
    std::vector<std::string> topics;
    for (auto& f : QDir(":/docs/guides").entryList(QDir::Files, QDir::Name)) {
        QString t = f;
        t.chop(3);
        topics.push_back(t.toStdString());
    }
    topics.push_back("reference");
    return topics;
}

std::string Session::guide(const std::string& topic, bool* found) {
    if (found) *found = true;
    if (topic.empty()) {
        std::string s = "Guide topics (get_guide(topic)):\n";
        for (auto& t : guideTopics()) {
            std::string text = t == "reference" ? "# reference\nEvery script function, generated from the registry."
                                                : resourceText(QString::fromStdString(":/docs/guides/" + t + ".md")).toStdString();
            std::string first = text.substr(0, text.find('\n'));
            std::string summary = text.size() > first.size() ? text.substr(first.size() + 1, text.find('\n', first.size() + 1) - first.size() - 1) : "";
            s += "  " + t + " - " + summary + "\n";
        }
        return s;
    }
    if (topic == "reference") {
        const auto& reg = api::Registry::instance();
        std::string s = "# reference\nEvery script function, from the same registration as the bindings [API-2].\n\n";
        for (auto& f : reg.all()) s += reg.describe(f) + "\n";
        return s;
    }
    QString text = resourceText(QString::fromStdString(":/docs/guides/" + topic + ".md"));
    if (text.isEmpty()) {
        if (found) *found = false;
        auto sug = expr::suggestNames(topic, guideTopics());
        std::string s = "There is no guide `" + topic + "`.";
        if (!sug.empty()) s += " Did you mean `" + sug[0] + "`?";
        return s + "\n" + guide({}, nullptr);
    }
    return text.toStdString();
}

} // namespace rc::script
