#include "script/Session.h"
#include "eval/Validate.h"

#include "api/BlueprintTool.h"
#include "api/Export.h"
#include "api/ExportSdf.h"
#include "api/PrintExport.h"
#include "slicer/Slicer.h"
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

#include <chrono>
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
    knownFiles_ = revisions_.current().project->loadedFiles;
    // [PLAN-6] The products' plan files, checked at load.
    for (auto& [root, text] : revisions_.current().project->printPlanTexts)
        if (auto d = bom::fromJson(text, nullptr)) bomStore_.set(root, std::move(*d));
    pool_.setMaxThreadCount(1);       // one call at a time, in arrival order [MCP-2]
    pool_.setExpiryTimeout(-1);
    pool_.setStackSize(64 * 1024 * 1024); // deep JavaScript recursion should fail cleanly, not crash
}

Session::~Session() { pool_.waitForDone(); }

std::vector<MonitorEntry> Session::monitor() const {
    std::lock_guard lock(monitorMutex_);
    return monitor_;
}

QFuture<ToolReply> Session::submit(const std::string& tool, const QJsonObject& args, const std::string& source,
                                   const std::string& requestKey) {
    if (source == "mcp") {
        // [MCP-5] A bounded queue: a client that keeps sending while a long call runs is told to wait,
        // instead of piling up calls that run minutes later.
        const int before = pendingMcp_.fetch_add(1);
        if (before >= kMaxPendingMcp) {
            pendingMcp_.fetch_sub(1);
            return QtFuture::makeReadyValueFuture(ToolReply{
                "RobotCAD is busy: " + std::to_string(before) + " calls are already running or waiting (at most " +
                    std::to_string(kMaxPendingMcp) + "). Nothing was done for this call. Try again in 30 seconds.",
                {}, true});
        }
        return QtConcurrent::run(&pool_, [this, tool, args, source, requestKey] {
            struct Done {
                std::atomic<int>& n;
                ~Done() { n.fetch_sub(1); }
            } done{pendingMcp_};
            return call(tool, args, source, requestKey);
        });
    }
    return QtConcurrent::run(&pool_, [this, tool, args, source, requestKey] { return call(tool, args, source, requestKey); });
}

QFuture<ToolReply> Session::submitInternal(const std::string& tool, const QJsonObject& args) {
    return QtConcurrent::run(&pool_, [this, tool, args] { return callInternal(tool, args); });
}

ToolReply Session::callInternal(const std::string& tool, const QJsonObject& args) {
    MonitorEntry entry;   // not recorded: the window's own job
    entry.tool = tool;
    entry.source = "ui";
    entry.revisionBefore = revisions_.current().id;
    ToolReply reply;
    const bool savedBefore = !unsaved();
    try {
        reply = dispatch(tool, args, entry);
    } catch (const Rejection& r) {
        reply.text = r.problem.text();
        reply.isError = true;
    } catch (const std::exception& e) {
        reply.text = std::string("internal error: ") + e.what();
        reply.isError = true;
    }
    if (entry.revisionId) emit revisionChanged(entry.revisionId);
    if (savedBefore != !unsaved()) emit savedChanged();
    return reply;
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
    bool savedStateChanged = false;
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
        const bool savedBefore = !unsaved();   // [PLAN-6] the design and the plans
        reply = dispatch(tool, args, entry);
        savedStateChanged = savedBefore != !unsaved();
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
    if (savedStateChanged) emit savedChanged();   // a save makes no revision, but the window must say "saved"
    if (reply.show && !reply.isError) {
        QVariantMap v;
        for (auto& [k, x] : reply.show->jointValues) v[QString::fromStdString(k)] = x;
        emit showRequested(QString::fromStdString(reply.show->component), QString::fromStdString(reply.show->pose), v,
                           QString::fromStdString(reply.show->note));
    }
    return reply;
}

ToolReply Session::runScriptTool(const std::string& source, bool edit, MonitorEntry& entry, std::optional<double> timeLimitS) {
    Revision start = revisions_.current();
    Limits limits = limits_;
    if (timeLimitS) limits.timeoutMs = int(*timeLimitS * 1000);
    const auto t0 = std::chrono::steady_clock::now();
    ScriptResult r = runScript(source, edit, *start.project, &revisions_, limits, &bomStore_);
    const double total = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    entry.trace = r.trace;
    ToolReply reply;
    reply.text = r.text;
    {   // A refused edit changed nothing: say that undo is not needed (it would revert the previous, good edit).
        const std::string head = "SCRIPT ABORTED, nothing applied.";
        if (edit && !r.ok && reply.text.compare(0, head.size(), head) == 0)
            reply.text.replace(0, head.size(), head + " The design is as it was before this call: do not undo (undo "
                                                      "would revert the previous edit, which was applied).");
    }
    reply.images = r.images;
    reply.isError = !r.ok;
    if (r.ok) reply.show = r.show;
    if (r.ok && edit && r.project) {
        // [SCR-3] One successful edit is exactly one revision.
        Revision rv = revisions_.pushEdit(std::move(*r.project), "edit", entry.callId);
        for (auto& [qn, problems] : r.validated) eval::rememberValidation(rv.project, qn, problems);
        entry.revisionId = rv.id;
        reply.text += "\nrevision #" + std::to_string(rv.id);
        reply.text += " (unsaved)";
    }
    if (total >= 10) {   // [SCR-T1] where a long call's time went
        char buf[160];
        std::snprintf(buf, sizeof buf, "\ntime: %.0f s (script %.0f s, of a limit of %d s; rebuild and checks after it %.0f s)",
                      total, r.scriptSeconds, limits.timeoutMs / 1000, std::max(0.0, total - r.scriptSeconds));
        reply.text += buf;
    }
    return reply;
}

ToolReply Session::dispatch(const std::string& tool, const QJsonObject& args, MonitorEntry& entry) {
    const auto& reg = api::Registry::instance();
    if (tool == "query" || tool == "edit") {
        // [SCR-T1] An optional time limit for this call, in seconds.
        std::optional<double> limit;
        if (args.contains("time_limit")) {
            const double v = args.value("time_limit").toDouble(-1);
            if (!(v >= 1 && v <= Limits::kMaxTimeLimitS))
                return {"time_limit is in seconds, from 1 to " + std::to_string(Limits::kMaxTimeLimitS) +
                            " (default " + std::to_string(limits_.timeoutMs / 1000) + "). Nothing was run.",
                        {}, true};
            limit = v;
        }
        return runScriptTool(scriptText(args), tool == "edit", entry, limit);
    }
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
        if (!revisions_.isSaved()) text += " Unsaved changes exist.";
        return {text, {}, false};
    }
    if (tool == "save") {
        auto cur = revisions_.current();
        if (cur.project->root.empty()) return {"This project has no directory; it cannot be saved.", {}, true};
        // [PLAN-6] The products' BOM data goes with the design, stale or not (its key is saved with it).
        std::map<std::string, std::string> plans;
        std::string hints;
        for (auto& root : bomStore_.roots()) {
            auto d = bomStore_.get(root);
            if (!d || d->empty() || !cur.project->component(root)) continue;
            plans[bom::planFilePath(root)] = bom::toJson(*d, root);
            const bool inUse = d->snapshot || !d->plan.groups.empty();
            if (inUse && (!d->snapshot || !bom::staleReason(*d->snapshot, bom::stalenessKeys(*cur.project, root)).empty()))
                hints += " The bill of materials for " + root + " no longer matches the design: you may want to remind the "
                         "user to update it.";
        }
        std::vector<std::string> stale;
        io::saveProject(*cur.project, knownFiles_, plans, &stale);
        revisions_.markSaved();
        bomStore_.markSaved();
        std::string text = "Saved revision #" + std::to_string(cur.id) + " to " + cur.project->root + ".";
        if (!stale.empty()) {
            {
                std::lock_guard<std::mutex> lock(staleMutex_);
                for (auto& f : stale)
                    if (std::find(staleFiles_.begin(), staleFiles_.end(), f) == staleFiles_.end()) staleFiles_.push_back(f);
            }
            text += " " + std::to_string(stale.size()) + " file" + (stale.size() == 1 ? "" : "s") +
                    " of elements that no longer exist stay on disk until the user decides (the window asks).";
            emit staleFilesFound();
        }
        if (!plans.empty()) text += " With the bills of materials and print plans of " + std::to_string(plans.size()) + " product" + (plans.size() == 1 ? "" : "s") + ".";
        return {text + hints, {}, false};
    }
    if (tool == "update_bom") {
        // [BOM-8] A direct tool: builds, groups and draws the product's parts and stores the snapshot, outside
        // the design (no revision, no undo).
        const std::string root = args.value("root").toString().toStdString();
        auto cur = revisions_.current();
        const Component* c = cur.project->component(root);
        if (!c) return {"update_bom needs `root`: a product (a Component with will_generate_bom). " +
                            std::string(root.empty() ? "" : "`" + root + "` does not exist."), {}, true};
        if (!c->willGenerateBom)
            return {"`" + root + "` is not a product: set_will_generate_bom(\"" + root + "\", true) in an edit makes it one "
                    "(get_guide(\"bom\")). Products: list_elements().filter(e => e.will_generate_bom).", {}, true};
        auto before = bomStore_.get(root);
        bom::Snapshot s = bom::compute(*cur.project, root);
        std::string text = bom::changes(before && before->snapshot ? &*before->snapshot : nullptr, s);
        // [PLAN-9] Renamed parts: the plan, the notes and (at the next export) the groups' files follow.
        const auto renames = before && before->snapshot ? bom::renamedParts(*before->snapshot, s) : std::map<std::string, std::string>{};
        std::string followed;
        for (auto& p : s.parts)   // [PLAN-10] into the thumbnail cache now (they are not saved with the plan)
            if (!p.thumbnail.empty()) bom::cacheThumbnail(bom::thumbnailKey(p, s.componentKeys), p.thumbnail);
        bomStore_.update(root, [&](bom::RootData& rd) {
            rd.snapshot = std::move(s);
            followed = bom::followRenames(rd, renames);
        });
        if (!followed.empty())
            text += "\nRenamed parts (the print plan and notes follow; the groups' files follow at their next export, keeping "
                    "placements): " + followed;
        text += "\nStored with the project's plans, apart from the design's history (undo does not change it); it "
                "reaches disk with save.";
        emit bomChanged(QString::fromStdString(root));
        emit savedChanged();
        return {text, {}, false};
    }
    if (tool == "edit_print_plan" || tool == "set_part_note") {
        // [PLAN-2] Direct tools: the plans are not part of the design (no revision, no undo).
        const std::string root = args.value("root").toString().toStdString();
        auto cur = revisions_.current();
        const Component* c = cur.project->component(root);
        if (!c || !c->willGenerateBom)
            return {"`" + root + "` is not a product (a Component with will_generate_bom). Products: "
                    "list_elements().filter(e => e.will_generate_bom).", {}, true};
        auto d = bomStore_.get(root);
        if (!d || !d->snapshot) return {"`" + root + "` has no bill of materials yet: call update_bom first.", {}, true};
        try {
            std::string text;
            if (tool == "set_part_note") {
                const std::string part = args.value("part").toString().toStdString();
                bool found = false;
                for (auto& p : d->snapshot->parts) found |= p.id == part;
                if (!found) return {"`" + part + "` is not a part of the bill of materials of `" + root + "` (bom(root).parts).", {}, true};
                bomStore_.setNote(root, part, args.value("text").toString().trimmed().toStdString());
                text = "Note kept for " + part + ".";
            } else {
                const QVariantList ops = args.value("operations").toArray().toVariantList();
                if (ops.isEmpty()) return {"edit_print_plan needs `operations`: an array of {op, ...}.", {}, true};
                text = editPrintPlan(root, ops);
                auto after = bomStore_.get(root);
                int warnings = 0;
                for (auto& p : bom::planProblems(*after, root)) warnings += p.severity != Severity::Info;
                text = "Print plan of " + root + ": " + text + "." +
                       (warnings ? " " + std::to_string(warnings) + " problem" + (warnings == 1 ? "" : "s") + ": print_plan(\"" + root + "\").problems." : "");
            }
            text += " Kept apart from the design's history (undo does not change it); it reaches disk with save.";
            emit bomChanged(QString::fromStdString(root));
            emit savedChanged();
            return {text, {}, false};
        } catch (const Rejection& r) {
            return {r.problem.text(), {}, true};
        }
    }
    if (tool == "export_print_plan") {
        // [PLAN-5] A direct tool: writes 3MF files (one per print group), outside the design and the plans.
        const std::string root = args.value("root").toString().toStdString();
        auto cur = revisions_.current();
        if (root.empty() || !cur.project->component(root))
            return {"export_print_plan needs `root`: a product. " + std::string(root.empty() ? "" : "`" + root + "` does not exist."), {}, true};
        auto d = bomStore_.get(root);
        if (!d) return {"`" + root + "` has no bill of materials yet: call update_bom first, then make its print plan.", {}, true};
        bom::ExportOptions opt;
        opt.group = args.value("group").toString().toStdString();
        opt.templateName = args.value("template").toString().toStdString();
        opt.reset = args.value("reset").toBool();
        opt.dryRun = args.value("check").toBool();
        auto r = bom::exportPrintGroups(*cur.project, *d, root, opt);
        emit printFilesChanged(QString::fromStdString(root));
        return {r.text, {}, !r.ok};
    }
    if (tool == "export_laser") {
        // [LASER-1] A direct tool: writes DXF and SVG files of the product's laser parts.
        const std::string root = args.value("root").toString().toStdString();
        auto cur = revisions_.current();
        if (root.empty() || !cur.project->component(root))
            return {"export_laser needs `root`: a product. " + std::string(root.empty() ? "" : "`" + root + "` does not exist."), {}, true};
        auto d = bomStore_.get(root);
        if (!d) return {"`" + root + "` has no bill of materials yet: call update_bom first.", {}, true};
        std::string dir = args.value("directory").toString().toStdString();
        if (!dir.empty() && QFileInfo(QString::fromStdString(dir)).isRelative() && !cur.project->root.empty())
            dir = QDir(QString::fromStdString(cur.project->root)).filePath(QString::fromStdString(dir)).toStdString();
        auto r = bom::exportLaser(*cur.project, *d, root, dir, args.value("format").toString().toStdString());
        return {r.text, {}, !r.ok};
    }
    if (tool == "export_mesh") {
        // [EXM-1] A direct tool: it writes files, outside the undoable design [TOOL-2].
        auto cur = revisions_.current();
        api::MeshExportRequest req;
        req.component = args.value("component").toString().toStdString();
        req.path = args.value("file").toString().toStdString();
        if (req.component.empty() || req.path.empty())
            return {"export_mesh needs `component` and `file` (ending in .stl, .obj or .html, or a folder with format \"sdf\").", {}, true};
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
        // [SDF-1] format "sdf": `file` is the Gazebo model's folder.
        const QString format = args.value("format").toString().toLower();
        if (!format.isEmpty() && format != "sdf" && format != "stl" && format != "obj" && format != "html")
            return {"export_mesh: `format` is \"sdf\" (a Gazebo model folder), or left out (the file's extension decides).", {}, true};
        if (format == "sdf") {
            api::SdfExportRequest sr;
            sr.component = req.component;
            sr.directory = req.path;
            sr.tolerance = req.tolerance;
            sr.pose = req.pose;
            sr.poseLabel = req.poseLabel;
            sr.bom = &bomStore_;
            auto r = api::exportSdf(*cur.project, sr);
            return {r.text, {}, !r.ok};
        }
        auto r = api::exportMesh(*cur.project, req);
        return {r.text, {}, !r.ok};
    }
    if (tool == "add_blueprint") {
        // [BP-2] A direct tool (it reads a file), but it changes the design: one revision, undoable.
        auto cur = revisions_.current();
        auto r = api::addBlueprint(*cur.project, args);
        Revision rv = revisions_.pushEdit(std::move(r.project), "add_blueprint", entry.callId);
        entry.revisionId = rv.id;
        return {r.text + "\nrevision #" + std::to_string(rv.id) + " (unsaved)", {}, false};
    }
    return {"Unknown tool `" + tool + "`.", {}, true};
}

std::vector<Session::ToolInfo> Session::tools() {
    auto desc = [](const char* name) {
        return resourceText(QString(":/docs/tools/%1.md").arg(name)).toStdString();
    };
    return {
        {"query", desc("query"), schema({{"script", "string", "JavaScript: `return` a value; changes are only for what-ifs and are discarded", true},
                                         {"time_limit", "number", "optional: seconds the script may run (default 120, at most 900); the rebuild and checks after it are not counted", false}}), true},
        {"edit", desc("edit"), schema({{"script", "string", "JavaScript: one transaction; `return` a value", true},
                                       {"time_limit", "number", "optional: seconds the script may run (default 120, at most 900); the rebuild and checks after it are not counted", false}}), false},
        {"list_api", desc("list_api"), schema({{"filter", "string", "optional: part of a name, or a category", false}}), true},
        {"describe_api", desc("describe_api"), schema({{"names", "string|array", "a function name or an array of names", true}}), true},
        {"get_guide", desc("get_guide"), schema({{"topic", "string", "a topic; omit for the list of topics", false}}), true},
        {"undo", desc("undo"), schema({}), false},
        {"redo", desc("redo"), schema({}), false},
        {"save", desc("save"), schema({}), false},
        {"update_bom", desc("update_bom"), schema({{"root", "string", "the product: a Component with will_generate_bom", true}}), false},
        {"edit_print_plan", desc("edit_print_plan"),
         schema({{"root", "string", "the product", true},
                 {"operations", "array", "applied in order, all or none: {op: \"add_group\", name, settings?}, "
                                         "{op: \"rename_group\", group, name}, {op: \"delete_group\", group}, "
                                         "{op: \"set_group\", group, settings?, done?}, {op: \"assign\", part, group, count} "
                                         "(count 0 removes), {op: \"move\", part, from?, to, count?} (from omitted: from Ungrouped)", true}}),
         false},
        {"set_part_note", desc("set_part_note"),
         schema({{"root", "string", "the product", true}, {"part", "string", "a part id (bom(root).parts)", true},
                 {"text", "string", "the note; empty removes it", true}}),
         false},
        {"export_print_plan", desc("export_print_plan"),
         schema({{"root", "string", "the product", true},
                 {"group", "string", "optional: one print group; default every group", false},
                 {"template", "string", "optional: the slicer template (Edit > Preferences) for files written anew; default: the user's default template", false},
                 {"reset", "boolean", "optional: write existing files anew from the template (the user's changes in the slicer are lost; the old file goes to the trash); default false: existing files are updated in place", false},
                 {"check", "boolean", "optional: write nothing, only say per group whether its file is out of date", false}}),
         false},
        {"export_laser", desc("export_laser"),
         schema({{"root", "string", "the product", true},
                 {"directory", "string", "optional: where the files go (relative: in the project directory); default exports/<Product>/laser", false},
                 {"format", "string", "optional: \"dxf\", \"svg\" or \"both\" (default)", false}}),
         false},
        {"export_mesh", desc("export_mesh"),
         schema({{"component", "string", "qualified name of the Component", true},
                 {"file", "string", "path ending in .stl, .obj or .html (a standalone WebGL page with joint sliders, poses and cables), or with format \"sdf\" the Gazebo model's folder (its name is the model's name); relative paths are in the project directory", true},
                 {"format", "string", "optional: \"sdf\" writes a Gazebo model (model.config, model.sdf, meshes/, _example/demo.world) into the folder `file`; default: the file's extension decides", false},
                 {"pose", "string", "optional: a pose name; default home", false},
                 {"tolerance", "number", "optional: tessellation tolerance in mm for every part; default: each part's own mesh tolerance (set_mesh_tolerance; 0.05 mm unless set)", false}}),
         false},
        {"add_blueprint", desc("add_blueprint"),
         schema({{"component", "string", "qualified name of the Component that carries it", true},
                 {"name", "string", "member name: what it shows, e.g. \"front_drawing\"", true},
                 {"image", "string", "path of the image file (PNG, JPEG, BMP, GIF, WebP); relative paths are in the project directory. Optional with replace", false},
                 {"on", "string", "front, back, left, right, top, bottom (the plane through the origin facing that view), or a frame anchor (its XY plane, image right = X, up = Y)", false},
                 {"width", "number", "mm: the real width of the WHOLE image (all its pixels, before any crop)", false},
                 {"scale", "object", "instead of width: {from: [u, v], to: [u, v], distance: mm}, two image points and their real distance", false},
                 {"origin", "array", "[u, v]: the image point placed at the plane's origin (default [0.5, 0.5], the image centre)", false},
                 {"crop", "array", "[u0, v0, u1, v1]: show only this part of the image (default all of it)", false},
                 {"opacity", "number", "0..1 (default 0.6)", false},
                 {"doc", "string", "what the image shows and where it comes from", false},
                 {"replace", "boolean", "change an existing blueprint: only the fields given change", false}}),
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

std::string Session::editPrintPlan(const std::string& root, const QVariantList& ops) {
    auto cur = revisions_.current();
    // [PLAN-8] The groups' files follow their group: renamed with it, to the trash when it is deleted.
    const slicer::Slicer& sl = slicer::current();
    // The project, and the output of each bed ([SLC-14] "<group>.gcode", "<group>.bed2.gcode", ...).
    std::vector<std::pair<std::string, int>> exts{{sl.projectExtension(), 0}};
    for (int b = 0; b < 64; ++b) exts.push_back({sl.outputExtension(), b});
    auto fileOf = [&](const std::string& g, const std::pair<std::string, int>& e) {
        return cur.project->root.empty() ? std::string() : slicer::bedOutputFile(bom::groupFile(*cur.project, root, g, e.first), e.second);
    };
    auto filesExist = [&](const std::string& g) {
        for (auto& e : exts)
            if (!fileOf(g, e).empty() && QFileInfo::exists(QString::fromStdString(fileOf(g, e)))) return true;
        return false;
    };
    std::string text;
    bomStore_.update(root, [&](bom::RootData& rd) { text = bom::applyPlanOperations(rd, ops, filesExist); });
    std::string fileNotes;
    for (auto& v : ops) {
        const QVariantMap op = v.toMap();
        const std::string kind = op.value("op").toString().toStdString(), g = op.value("group").toString().toStdString();
        for (auto& e : exts) {
            const QString from = QString::fromStdString(fileOf(g, e));
            if (from.isEmpty() || !QFileInfo::exists(from)) continue;
            if (kind == "rename_group") {
                const QString to = QString::fromStdString(fileOf(op.value("name").toString().toStdString(), e));
                const QString tmp = to + ".renaming";   // a change of case only, on any file system
                if (!(QFile::rename(from, tmp) && QFile::rename(tmp, to))) {
                    fileNotes += " Could not rename " + from.toStdString() + " to " + to.toStdString() + ": rename it by hand.";
                    continue;
                }
                std::string why;
                if (e.first == sl.projectExtension() &&
                    !sl.projectRenamed(to.toStdString(), g, op.value("name").toString().toStdString(), why))
                    fileNotes += " " + to.toStdString() + " was renamed but the names inside it could not follow (" + why + ").";
            } else if (kind == "delete_group") {
                if (QFile::moveToTrash(from)) fileNotes += " " + from.toStdString() + " went to the trash.";
                else fileNotes += " Could not move " + from.toStdString() + " to the trash: it stays.";
            }
        }
    }
    return text + fileNotes;
}

void Session::setPlan(const std::string& root, const bom::Plan& plan) {
    bomStore_.setPlan(root, plan);
    emit bomChanged(QString::fromStdString(root));
    emit savedChanged();
}

void Session::setPartNote(const std::string& root, const std::string& part, const std::string& text) {
    bomStore_.setNote(root, part, text);
    emit bomChanged(QString::fromStdString(root));
    emit savedChanged();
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

std::vector<std::string> Session::takeStaleFiles() {
    std::lock_guard<std::mutex> lock(staleMutex_);
    return std::exchange(staleFiles_, {});
}

} // namespace rc::script
