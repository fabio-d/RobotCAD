#include <cstdlib>
#include <cstdio>
#include <cmath>
#include "script/Sandbox.h"

#include "api/Convert.h"
#include "api/Registry.h"
#include "eval/Anchors.h"
#include "eval/Retry.h"
#include "eval/Validate.h"
#include "render/ComponentView.h"
#include "render/SketchImage.h"

#include <QJSEngine>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <fstream>
#include <mutex>
#include <sstream>
#include <thread>
#include <unistd.h>

namespace rc::script {

const char* unsupportedJavaScript() {
    return "async/await, spread inside braces `{...a}` (use Object.assign({}, a, b)), private class fields `#x`, "
           "Date, Math.random, import and require. Arrow functions, template strings, destructuring, array "
           "spread, for...of, classes, Map/Set and generators work. globalThis, Object.fromEntries and "
           "Array.prototype.flat/flatMap are provided.";
}

// ---------------------------------------------------------------------------
// Context helpers
// ---------------------------------------------------------------------------

const Component& CallContext::component(const std::string& qn) const {
    if (auto c = project.component(qn)) return *c;
    std::vector<std::string> names;
    for (auto& [k, v] : project.components) names.push_back(k);
    std::string m = "there is no Component `" + qn + "`";
    if (project.material(qn)) m += "; `" + qn + "` is a material";
    auto sug = expr::suggestNames(qn, names);
    if (!sug.empty()) m += "; did you mean `" + sug[0] + "`?";
    throw reject("unknown_component", m, "list_elements() lists the elements of the project", "glossary");
}

Component& CallContext::editComponent(const std::string& qn) {
    component(qn);   // rejects unknown names
    touched.insert(qn);
    return project.editComponent(qn);
}

namespace {

// ---------------------------------------------------------------------------
// Host object: the only bridge from JavaScript to the engine.
// ---------------------------------------------------------------------------

std::string jsonOf(const QJSValue& v);

namespace {
// One line for the trace table, and the full text (capped) for the detail view.
constexpr size_t kTraceFullCap = 20000;
std::string capped(std::string s) {
    if (s.size() > kTraceFullCap) s = s.substr(0, kTraceFullCap) + "\n... (truncated)";
    return s;
}
std::string oneLine(const QJSValue& v) {
    if (v.isUndefined()) return "";
    if (v.isString()) return v.toString().toStdString();
    QJsonValue j = QJsonValue::fromVariant(v.toVariant());
    std::string s;
    if (j.isObject()) s = QJsonDocument(j.toObject()).toJson(QJsonDocument::Compact).toStdString();
    else if (j.isArray()) s = QJsonDocument(j.toArray()).toJson(QJsonDocument::Compact).toStdString();
    else s = v.toString().toStdString();
    if (s.size() > 300) s = s.substr(0, 297) + "...";
    return s;
}
} // namespace

// The script caught a rejection with try/catch and carried on: the reply says so.
void noteCaught(CallContext& ctx) {
    ctx.flags.push_back("caught" + (ctx.failureLine ? " at line " + std::to_string(ctx.failureLine) : std::string()) +
                        ": " + ctx.failure->message);
    ctx.failure.reset();
    ctx.failureLine = 0;
}

class Host : public QObject {
    Q_OBJECT
public:
    CallContext* ctx = nullptr;

    Q_INVOKABLE QJSValue call(const QString& name, const QJSValue& args) {
        const auto* def = api::Registry::instance().find(name.toStdString());
        if (!def) {
            ctx->engine->throwError(QJSValue::ReferenceError, name + " is not defined");
            return {};
        }
        if (ctx->proposal || ctx->fatal) {
            // A proposal or an internal error stops the script; a try/catch must not let it continue [SCR-6].
            ctx->engine->throwError(QJSValue::GenericError, "the script was already stopped");
            return {};
        }
        if (ctx->failure) noteCaught(*ctx);   // the script caught the previous rejection and went on
        std::vector<QJSValue> a;
        int n = args.property("length").toInt();
        for (int i = 0; i < n; ++i) a.push_back(args.property(quint32(i)));
        ctx->currentFunction = def->name;
        TraceEntry t{def->name, api::summarizeArgs(a), {}, false, {}, {}};
        {
            std::string full;
            for (size_t i = 0; i < a.size(); ++i) {
                std::string one = jsonOf(a[i]);
                if (a[i].isString()) one = "\"" + one + "\"";
                full += (i ? ",\n" : "") + one;
            }
            t.argsFull = capped(full);
        }
        // A rejected call changes nothing, so a script that catches the rejection goes on from the state
        // before the call.
        std::optional<Project> before;
        size_t endChecksBefore = ctx->endChecks.size();
        if (!def->readOnly) before = ctx->project;
        try {
            QJSValue r = def->impl(*ctx, a);
            if (!def->readOnly && !ctx->editMode) ctx->queryChanged = true;   // [SCR-11] its own copy only
            t.result = oneLine(r);
            t.resultFull = capped(jsonOf(r));
            ctx->trace.push_back(t);
            return r;
        } catch (const Rejection& r) {
            if (before) ctx->project = std::move(*before);
            ctx->endChecks.resize(endChecksBefore);
            ctx->failure = r.problem;
            ctx->failureLine = 0;
            t.failed = true;
            t.result = r.problem.message;
            t.resultFull = r.problem.text();
            ctx->trace.push_back(t);
            // Catchable: an Error with the problem's code and hint.
            QJSValue err = ctx->engine->newErrorObject(QJSValue::GenericError,
                                                       QString::fromStdString("rejected: " + r.problem.message));
            err.setProperty("code", QString::fromStdString(r.problem.code));
            err.setProperty("hint", QString::fromStdString(r.problem.hint));
            err.setProperty("rejected", true);
            ctx->engine->throwError(err);
        } catch (const eval::ProposalAbort& p) {
            ctx->proposal = p.proposal;
            renderPreviews(p.proposal);
            t.failed = true;
            t.result = "proposal: " + p.proposal.reason;
            ctx->trace.push_back(t);
            ctx->engine->throwError(QJSValue::GenericError, QString::fromStdString("proposal: " + p.proposal.reason));
        } catch (const std::exception& e) {
            Problem pr;
            pr.code = "internal_error";
            pr.message = def->name + ": internal error: " + e.what();
            pr.hint = "this is a bug in RobotCAD; please report the script";
            ctx->failure = pr;
            ctx->fatal = true;
            t.failed = true;
            t.result = pr.message;
            ctx->trace.push_back(t);
            ctx->engine->throwError(QJSValue::GenericError, QString::fromStdString(pr.message));
        }
        return {};
    }

    // Records the script line of a failing call, from the JavaScript stack.
    Q_INVOKABLE void where(const QString& stack) {
        if (ctx->failureLine) return;
        static const QRegularExpression re("file:script:(\\d+)");
        auto m = re.match(stack);
        if (m.hasMatch()) ctx->failureLine = m.captured(1).toInt();
    }

    void renderPreviews(const eval::Proposal& p) {
        // [AMB-3] Each candidate comes with a preview image.
        for (auto& c : p.candidates) {
            if (ctx->proposalImages.size() >= size_t(kMaxImagesPerCall)) break;
            if (c.view3d) {
                try {
                    const Component* comp = ctx->project.component(p.component);
                    if (!comp) continue;
                    eval::ComponentSystem cs(ctx->project, *comp, c.values);
                    render::ViewRequest req;
                    req.width = 480;
                    req.height = 360;
                    req.title = "candidate " + c.id + " - " + p.component;
                    req.cameras = {render::CameraSpec{"iso"}};
                    auto view = render::renderComponent(ctx->project, cs, req);
                    Image img;
                    img.handle = "candidate:" + c.id;
                    img.label = "candidate " + c.id + (c.branch.empty() ? "" : " (" + c.branch + ")") + ": " + c.description;
                    img.png = render::toPng(view.image);
                    img.width = view.image.width();
                    img.height = view.image.height();
                    ctx->proposalImages.push_back(img);
                } catch (...) {
                }
                continue;
            }
            for (auto& [sk, ents] : c.geometry) {
                render::SketchImageOptions opt;
                opt.width = 480;
                opt.height = 360;
                opt.title = "candidate " + c.id + " - " + p.component + " / " + sk;
                Image img;
                img.handle = "candidate:" + c.id;
                img.label = "candidate " + c.id + (c.branch.empty() ? "" : " (" + c.branch + ")") + ": " + c.description;
                img.png = render::renderSketch(ents, opt);
                img.width = opt.width;
                img.height = opt.height;
                ctx->proposalImages.push_back(img);
                break;   // one image per candidate: the first sketch with geometry
            }
        }
    }
};

// ---------------------------------------------------------------------------
// Watchdog [SBX-2, SBX-3]
// ---------------------------------------------------------------------------

long long residentBytes() {
    std::ifstream f("/proc/self/statm");
    long long pages = 0, resident = 0;
    f >> pages >> resident;
    return resident * sysconf(_SC_PAGESIZE);
}

class Watchdog {
public:
    Watchdog(QJSEngine& e, const Limits& l) : engine_(e), limits_(l) {
        baseline_ = residentBytes();
        thread_ = std::thread([this] { run(); });
    }
    ~Watchdog() {
        {
            std::lock_guard lock(m_);
            done_ = true;
        }
        cv_.notify_all();
        thread_.join();
    }
    std::string reason() const { return reason_; }

private:
    void run() {
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(limits_.timeoutMs);
        std::unique_lock lock(m_);
        while (!done_) {
            cv_.wait_for(lock, std::chrono::milliseconds(10));
            if (done_) break;
            if (std::chrono::steady_clock::now() > deadline) {
                reason_ = "timeout";
                engine_.setInterrupted(true);
                break;
            }
            if (residentBytes() - baseline_ > limits_.memoryGrowthBytes) {
                reason_ = "memory";
                engine_.setInterrupted(true);
                break;
            }
        }
    }
    QJSEngine& engine_;
    Limits limits_;
    long long baseline_ = 0;
    std::thread thread_;
    std::mutex m_;
    std::condition_variable cv_;
    bool done_ = false;
    std::string reason_;
};

const char* kPrelude = R"JS(
(function (h, g, names) {
  for (var i = 0; i < names.length; ++i) (function (n) {
    g[n] = function () {
      var args = Array.prototype.slice.call(arguments);
      try { return h.call(n, args); }
      catch (e) { h.where(String(new Error().stack)); throw e; }
    };
  })(names[i]);
})(__host, this, __names);
delete this.__host;
delete this.__names;
delete this.Date;
Math.random = undefined;
delete Math.random;
this.globalThis = this;
if (!Object.fromEntries) Object.fromEntries = function (it) {
  var o = {};
  for (var p of it) o[p[0]] = p[1];
  return o;
};
if (!Array.prototype.flat) Object.defineProperty(Array.prototype, "flat", { value: function (d) {
  d = d === undefined ? 1 : d;
  var out = [];
  (function f(a, depth) { for (var x of a) { if (Array.isArray(x) && depth > 0) f(x, depth - 1); else out.push(x); } })(this, d);
  return out;
}});
if (!Array.prototype.flatMap) Object.defineProperty(Array.prototype, "flatMap", { value: function (fn, t) {
  return Array.prototype.flat.call(this.map(fn, t), 1);
}});
)JS";

namespace {
// Replies show numbers to 12 significant digits, and values within 1e-9 of zero as 0,
// so that floating-point noise (4.4e-16, 10.000000000000005) does not hide the value.
// Scripts themselves always see full precision.
QJsonValue tidyNumbers(const QJsonValue& v) {
    if (v.isDouble()) {
        double x = v.toDouble();
        if (std::fabs(x) < 1e-9) return 0.0;
        char buf[40];
        std::snprintf(buf, sizeof buf, "%.12g", x);
        return std::strtod(buf, nullptr);
    }
    if (v.isArray()) {
        QJsonArray a;
        for (const auto& e : v.toArray()) a.append(tidyNumbers(e));
        return a;
    }
    if (v.isObject()) {
        QJsonObject o;
        auto in = v.toObject();
        for (auto it = in.begin(); it != in.end(); ++it) o.insert(it.key(), tidyNumbers(it.value()));
        return o;
    }
    return v;
}
} // namespace

std::string jsonOf(const QJSValue& v) {
    if (v.isUndefined()) return "";
    if (v.isString()) return v.toString().toStdString();
    QVariant var = v.toVariant();
    QJsonValue j = tidyNumbers(QJsonValue::fromVariant(var));
    if (j.isDouble()) {
        char buf[40];
        std::snprintf(buf, sizeof buf, "%.12g", j.toDouble());
        return buf;
    }
    if (j.isObject()) return QJsonDocument(j.toObject()).toJson(QJsonDocument::Indented).toStdString();
    if (j.isArray()) return QJsonDocument(j.toArray()).toJson(QJsonDocument::Indented).toStdString();
    return v.toString().toStdString();
}

std::string formatProblem(const Problem& p, int line, const std::string& function) {
    std::ostringstream o;
    o << "SCRIPT ABORTED, nothing applied.\n";
    o << "Rejected";
    if (line) o << " at line " << line;
    if (!function.empty()) o << " in " << function;
    o << ": " << p.message;
    if (!p.hint.empty()) o << "\nHint: " << p.hint;
    if (!p.guide.empty()) o << "\nSee guide \"" << p.guide << "\".";
    return o.str();
}

std::string formatProposal(const eval::Proposal& p, int line, const std::string& function) {
    std::ostringstream o;
    o << "SCRIPT ABORTED, nothing applied.\n";
    o << "Proposal";
    if (line) o << " at line " << line;
    if (!function.empty()) o << " in " << function;
    o << ": " << p.reason << "\n";
    for (auto& c : p.candidates) {
        o << "  " << c.id << (c.branch.empty() ? "" : " (branch: \"" + c.branch + "\")") << ": " << c.description << "\n";
        for (auto& k : c.keyPoints) o << "       " << k << "\n";
    }
    o << "To choose: " << p.how << "\nNothing is confirmed for you; choose deliberately and say why. "
         "Preview images are attached (guide \"ambiguity\").";
    return o.str();
}

} // namespace

// World directions of anchors and sketch planes an edit added or redefined, so
// that a plane facing the wrong way shows up in the change report.
std::string vecText(const Eigen::Vector3d& v) {
    char b[96];
    auto z = [](double x) { return std::abs(x) < 1e-9 ? 0.0 : x; };
    std::snprintf(b, sizeof b, "(%.4g, %.4g, %.4g)", z(v.x()), z(v.y()), z(v.z()));
    return b;
}

std::string dirText(const Eigen::Vector3d& v) {
    static const char* names[] = {"X", "Y", "Z"};
    for (int i = 0; i < 3; ++i)
        if (std::abs(std::abs(v[i]) - 1.0) < 1e-9) return std::string(v[i] > 0 ? "+" : "-") + names[i];
    return vecText(v);
}

std::string placementReport(const Project& before, const Project& after, const std::string& qn,
                            eval::ComponentSystem* solved = nullptr) {
    const Component* c = after.component(qn);
    if (!c) return {};
    const Component* old = before.component(qn);
    std::ostringstream o;
    try {
        std::optional<eval::ComponentSystem> own;
        if (!solved) own.emplace(after, *c, after.resolvedFor(qn));
        eval::ComponentSystem& cs = solved ? *solved : *own;
        eval::AnchorEvaluator ae(cs);
        for (auto& an : c->anchors) {
            if (an.type == "faces" || an.type == "edges") continue;
            const Anchor* prev = old ? old->anchor(an.name) : nullptr;
            if (prev && prev->definition == an.definition && prev->type == an.type) continue;
            eval::Placement pl;
            try { pl = ae.anchor(an.name); } catch (const Rejection&) { continue; }
            o << "\n  anchor " << an.name << " (" << (pl.mirrored ? "mirrored frame, left-handed" : an.type) << "): ";
            if (an.type == "point") o << "at " << vecText(pl.origin);
            else if (an.type == "axis") o << "through " << vecText(pl.origin) << ", direction " << dirText(pl.z);
            else if (an.type == "plane") o << "through " << vecText(pl.origin) << ", normal " << dirText(pl.z);
            else if (an.type == "frame")
                o << "at " << vecText(pl.origin) << ", x " << dirText(pl.x) << ", y " << dirText(pl.y) << ", z " << dirText(pl.z);
            else o << "at " << vecText(pl.origin);
        }
        for (auto& sk : c->sketches) {
            const Sketch* prev = old ? old->sketch(sk.name) : nullptr;
            if (prev && prev->plane == sk.plane) continue;
            eval::Placement pl;
            try { pl = ae.sketchPlane(sk.name); } catch (const Rejection&) { continue; }
            o << "\n  sketch " << sk.name << " on " << sk.plane << ": origin " << vecText(pl.origin) << ", sketch x = "
              << dirText(pl.x) << ", sketch y = " << dirText(pl.y) << ", normal " << dirText(pl.z)
              << " (an extrude goes along the normal; reverse goes against it)";
        }
    } catch (const Rejection&) {
    } catch (const std::exception&) {
    }
    return o.str();
}

namespace {
ScriptResult runIn(CallContext& ctx, const std::string& source, bool edit, const Project& start, const RevisionStack* revisions,
                   const Limits& limits, const bom::Store* bomStore) {
    ScriptResult res;
    const auto started = std::chrono::steady_clock::now();
    QJSEngine engine;   // no extensions installed [SBX-1]
    ctx.engine = &engine;
    ctx.editMode = edit;
    ctx.project = start;
    ctx.revisions = revisions;
    ctx.bomStore = bomStore;
    Host host;
    host.ctx = &ctx;

    QJSValue names = engine.newArray();
    quint32 k = 0;
    for (auto& f : api::Registry::instance().all())
        names.setProperty(k++, QString::fromStdString(f.name));   // [SCR-11] queries too: on their own copy
    engine.globalObject().setProperty("__host", engine.newQObject(&host));
    engine.globalObject().setProperty("__names", names);
    QJSValue pre = engine.evaluate(QString::fromUtf8(kPrelude), "prelude", 1);
    if (pre.isError()) {
        res.kind = "internal";
        res.text = "internal error setting up the interpreter: " + pre.toString().toStdString();
        return res;
    }

    QJSValue result;
    QStringList exceptionTrace;
    std::string watchdogReason;
    {
        Watchdog dog(engine, limits);
        // The script body runs inside a function so that `return` works; line numbers are preserved.
        // Any thrown value counts as a failure, not only Error instances.
        result = engine.evaluate("(function(){" + QString::fromStdString(source) + "\n})()", "script", 1, &exceptionTrace);
        watchdogReason = dog.reason();
    }
    res.scriptSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    res.trace = ctx.trace;

    if (!watchdogReason.empty()) {
        res.kind = watchdogReason;
        res.text = watchdogReason == "timeout"
                       ? "SCRIPT ABORTED, nothing applied.\nThe script exceeded the time limit of " +
                             std::to_string(limits.timeoutMs / 1000) +
                             " s and was stopped (the limit covers the script itself; the rebuild and checks "
                             "after it are not counted). Split the work into several smaller scripts, or pass "
                             "time_limit (seconds, up to " + std::to_string(Limits::kMaxTimeLimitS) +
                             ") to the query or edit tool (guide \"scripts\")."
                       : "SCRIPT ABORTED, nothing applied.\nThe script used too much memory and was stopped "
                         "(guide \"scripts\").";
        return res;
    }
    if (ctx.proposal) {
        res.kind = "proposal";
        res.line = ctx.failureLine;
        std::string fn;
        for (auto it = ctx.trace.rbegin(); it != ctx.trace.rend(); ++it)
            if (it->failed) { fn = it->function; break; }
        res.text = formatProposal(*ctx.proposal, ctx.failureLine, fn);
        res.images = ctx.proposalImages;
        return res;
    }
    // A rejection the script caught: it ended normally, or it threw something else (its own error).
    if (ctx.failure && !ctx.fatal) {
        const bool threw = result.isError() || !exceptionTrace.isEmpty();
        const bool sameRejection = result.isError() && result.property("rejected").toBool() &&
                                   result.property("message").toString().toStdString() == "rejected: " + ctx.failure->message;
        if (!threw || !sameRejection) noteCaught(ctx);
    }
    if (ctx.failure) {
        res.kind = "rejected";
        res.line = ctx.failureLine;
        std::string fn;
        for (auto it = ctx.trace.rbegin(); it != ctx.trace.rend(); ++it)
            if (it->failed) { fn = it->function; break; }
        res.text = formatProblem(*ctx.failure, ctx.failureLine, fn);
        return res;
    }
    if (result.isError() || !exceptionTrace.isEmpty()) {
        res.kind = "script_error";
        int line = result.property("lineNumber").toInt();
        if (!line && !exceptionTrace.isEmpty()) {
            // Frames look like "<function>:<line>:<column>:<file>", e.g. ":2:-1:file:script".
            static const QRegularExpression lineRe("^[^:]*:(\\d+):-?\\d+:file:script$");
            for (auto& frame : exceptionTrace) {
                auto m = lineRe.match(frame);
                if (m.hasMatch()) { line = m.captured(1).toInt(); break; }
            }
        }
        res.line = line;
        std::string msg = result.toString().toStdString();
        std::ostringstream o;
        o << "SCRIPT ABORTED, nothing applied.\nJavaScript error" << (line ? " at line " + std::to_string(line) : std::string())
          << ": " << (result.isError() ? msg : "uncaught exception: " + msg);
        // [SCR-11] A mutating function in a query script is simply not defined.
        static const QRegularExpression notDefined("ReferenceError: (\\w+) is not defined");
        auto m = notDefined.match(QString::fromStdString(msg));
        if (m.hasMatch()) {
            std::string n = m.captured(1).toStdString();
            if (n == "Date") o << "\nHint: scripts have no clock (guide \"scripts\").";
            else {
                std::vector<std::string> all;
                for (auto& f : api::Registry::instance().all()) all.push_back(f.name);
                auto sug = expr::suggestNames(n, all);
                if (!sug.empty()) o << "\nHint: did you mean `" << sug[0] << "`?";
            }
        }
        if (msg.find("SyntaxError") != std::string::npos)
            o << "\nNote: unsupported here: " << unsupportedJavaScript();
        res.text = o.str();
        return res;
    }

    std::string value = jsonOf(result);
    if (value.size() > 60000)
        value = value.substr(0, 60000) + "\n... (reply truncated at 60000 characters; return a summary instead)";

    if (edit) {
        // [SCR-4] Full validation of everything the script touched.
        std::vector<Problem> errors;
        for (auto& check : ctx.endChecks)
            if (auto p = check(ctx.project)) errors.push_back(*p);
        if (!errors.empty()) {
            res.kind = "invalid";
            std::ostringstream o;
            o << "SCRIPT ABORTED, nothing applied.\nThe script ran to the end, but the final validation failed:\n";
            for (auto& e : errors) o << "- " << e.text() << "\n";
            res.text = o.str();
            return res;
        }
        std::vector<std::string> warnings;
        // [REF-5] Every Component that contains a touched one is re-solved and
        // re-validated too, children before parents.
        std::set<std::string> touchedSet(ctx.touched.begin(), ctx.touched.end());
        std::vector<std::string> order;
        {
            std::set<std::string> all = touchedSet;
            for (auto& d : eval::dependentsOf(ctx.project, touchedSet)) all.insert(d);
            std::set<std::string> placed;
            while (placed.size() < all.size()) {
                size_t before = placed.size();
                for (auto& qn : all) {
                    if (placed.count(qn)) continue;
                    bool ready = true;
                    if (auto c = ctx.project.component(qn))
                        for (auto& in : c->instances)
                            if (all.count(in.component) && !placed.count(in.component) && in.component != qn) ready = false;
                    if (ready) { order.push_back(qn); placed.insert(qn); }
                }
                if (placed.size() == before)
                    for (auto& qn : all)
                        if (!placed.count(qn)) { order.push_back(qn); placed.insert(qn); }
            }
        }
        // A Component that only contains a broken one fails for the same reason: name it once instead of
        // repeating every problem for each containing Component.
        std::vector<std::string> alsoBroken;
        std::set<std::string> failed;   // Components whose errors are already listed
        // The system resolveComponent solved, per Component: validation and the change report reuse it
        // (each one is seconds of building and solving on a large assembly).
        std::map<std::string, std::unique_ptr<eval::ComponentSystem>> solvedSystems;
        for (auto& qn : order) {
            if (!ctx.project.component(qn)) continue;
            const bool dependent = !touchedSet.count(qn);
            if (dependent && !errors.empty()) {
                alsoBroken.push_back(qn);
                continue;
            }
            auto asDependent = [&](Problem p) {
                if (dependent) p.message = "this edit breaks " + qn + ", which contains a changed Component: " + p.message;
                return p;
            };
            // Store the solved state of every touched Component (new unknowns get their values).
            try {
                eval::Choice none;
                eval::resolveComponent(ctx.project, qn, none, &solvedSystems[qn]);
            } catch (const Rejection& r) {
                errors.push_back(asDependent(r.problem));
                continue;
            } catch (const eval::ProposalAbort& a) {
                Problem p;
                p.code = "unconfirmed_change";
                p.component = qn;
                p.message = "at the end of the script the solve needed a decision: " + a.proposal.reason;
                p.hint = "make the change in smaller steps, or move elements with set_start_value first";
                p.guide = "ambiguity";
                errors.push_back(asDependent(p));
                continue;
            }
            auto problems = eval::validateComponent(ctx.project, qn, solvedSystems[qn].get());
            std::vector<Problem> compErrors;
            for (auto& p : problems)
                if (p.severity == Severity::Error) compErrors.push_back(p);
            // [START-6..11] The nearest solution was rejected after building: try other branches.
            if (!compErrors.empty() &&
                std::all_of(compErrors.begin(), compErrors.end(), [](const Problem& p) { return eval::retryable(p); })) {
                auto retry = eval::retryBranches(ctx.project, qn, compErrors);
                auto chosen = ctx.retryChoices.find(qn);
                const eval::Candidate* pick = nullptr;
                if (chosen != ctx.retryChoices.end())
                    for (auto& c : retry.valid)
                        if (c.id == chosen->second) pick = &c;
                if (pick) {
                    ctx.project.editResolved(qn).values = pick->values.values;
                    solvedSystems.erase(qn);   // other values now: validated and reported afresh
                    ctx.flags.push_back("retry: " + qn + " uses candidate " + pick->id + " (" + pick->description +
                                        ") because the nearest solution was rejected: " + compErrors[0].message);
                    problems = eval::validateComponent(ctx.project, qn);
                    compErrors.clear();
                    for (auto& p : problems)
                        if (p.severity == Severity::Error) compErrors.push_back(p);
                } else if (!retry.valid.empty()) {
                    eval::Proposal prop;
                    prop.component = qn;
                    prop.reason = "the nearest solution of " + qn + " was rejected: " + compErrors[0].message +
                                  (compErrors.size() > 1 ? " (and " + std::to_string(compErrors.size() - 1) + " more)" : "") +
                                  ". Another branch gives a valid design; " + retry.summary;
                    prop.candidates = retry.valid;
                    prop.how = "add confirm_retry(\"" + qn + "\", \"" + retry.valid[0].id +
                               "\") at the end of the script and run it again (the search is deterministic, so the "
                               "same candidate comes back), or change the edit";
                    if (chosen != ctx.retryChoices.end())
                        prop.reason += ". The confirmed candidate `" + chosen->second + "` is not among them";
                    host.renderPreviews(prop);
                    res.kind = "proposal";
                    res.text = formatProposal(prop, 0, "the final validation");
                    res.images = ctx.proposalImages;
                    res.trace = ctx.trace;
                    return res;
                } else if (!retry.constraints.empty()) {
                    for (auto& p : compErrors) p.message += " [retry: " + retry.summary + "]";
                }
            }
            for (auto& p : problems) {
                if (p.severity == Severity::Error) continue;
                warnings.push_back("[" + qn + "] " + p.message);
            }
            res.validated[qn] = problems;
            // An error inside an instance of a Component that already failed above is the same problem
            // again ("in instance `plate` (parts::Plate): ..."): name the instance once instead.
            for (auto& p : compErrors) {
                bool repeat = false;
                for (auto& f : failed)
                    if (p.message.rfind("in instance `", 0) == 0 && p.message.find("(" + f + "): ") != std::string::npos)
                        repeat = true;
                if (repeat) {
                    alsoBroken.push_back(qn);
                    continue;
                }
                errors.push_back(asDependent(p));
            }
            if (!compErrors.empty()) failed.insert(qn);
            if (dependent) ctx.touched.insert(qn);
        }
        if (!errors.empty()) {
            res.kind = "invalid";
            std::ostringstream o;
            o << "SCRIPT ABORTED, nothing applied.\nThe script ran to the end, but the final validation failed:\n";
            for (auto& e : errors) o << "- " << e.text() << "\n";
            std::sort(alsoBroken.begin(), alsoBroken.end());
            alsoBroken.erase(std::unique(alsoBroken.begin(), alsoBroken.end()), alsoBroken.end());
            if (!alsoBroken.empty()) {
                o << "- Fails for the same reasons, because it contains a Component above:";
                for (size_t i = 0; i < alsoBroken.size(); ++i) o << (i ? ", " : " ") << alsoBroken[i];
                o << "\n";
            }
            res.text = o.str();
            return res;
        }
        // Change report [REP-1, REP-2]: short.
        std::ostringstream o;
        if (!value.empty()) o << value << (value.back() == '\n' ? "" : "\n");
        o << "---\nApplied.";
        for (auto& qn : ctx.touched) {
            if (!ctx.project.component(qn)) {
                o << "\n" << qn << ": deleted";
                continue;
            }
            auto kept = solvedSystems.find(qn);
            eval::ComponentSystem* reuse = kept != solvedSystems.end() ? kept->second.get() : nullptr;
            try {
                std::optional<eval::ComponentSystem> own;
                if (!reuse) own.emplace(ctx.project, *ctx.project.component(qn), ctx.project.resolvedFor(qn));
                eval::ComponentSystem& cs = reuse ? *reuse : *own;
                auto d = cs.dofReport();
                o << "\n" << qn << ": design DOF " << d.designDof;
                if (d.designDof > 0) o << " (" << eval::freeValuesNote(d.designDof) << ")";
                if (d.jointDof > 0) o << ", joint DOF " << d.jointDof;
                if (d.designDof > 0 && d.designDof <= 3)
                    for (auto& g : d.groups) o << "; " << g.text;
                if (d.unreliable) o << " (count unreliable here)";
            } catch (const Rejection&) {
            }
            o << placementReport(start, ctx.project, qn, reuse);
        }
        for (auto& f : ctx.flags) o << "\nflag: " << f;
        for (auto& w : warnings) o << "\nwarning: " << w;
        res.text = o.str();
        res.changed.assign(ctx.touched.begin(), ctx.touched.end());
        res.flags = ctx.flags;
        res.project = std::move(ctx.project);
    } else {
        res.text = value;
        if (!ctx.flags.empty())
            for (auto& f : ctx.flags) res.text += "\nflag: " + f;
    }
    res.ok = true;
    res.kind = "ok";
    res.images = ctx.attached;
    res.show = ctx.show;
    return res;
}
} // namespace

ScriptResult runScript(const std::string& source, bool edit, const Project& start, const RevisionStack* revisions,
                       const Limits& limits, const bom::Store* bomStore) {
    CallContext ctx;
    ScriptResult res = runIn(ctx, source, edit, start, revisions, limits, bomStore);
    // [REP-6] A script that failed still returns what it attached: the views of the state it reached (not applied),
    // which are the ones that show what went wrong.
    if (!res.ok && !ctx.attached.empty()) {
        res.images.insert(res.images.end(), ctx.attached.begin(), ctx.attached.end());
        res.text += "\nThe attached image" + std::string(ctx.attached.size() > 1 ? "s show" : " shows") +
                    " the script's state when it was attached, which was not applied.";
    }
    // [SCR-11] A query that changed its own copy: say that none of it was kept.
    if (!edit && ctx.queryChanged) {
        const std::string rev = revisions ? " The design is still revision #" + std::to_string(revisions->current().id) + "." : "";
        const std::string notice =
            "Nothing was applied: changes in a query are only for trying what-ifs (a probe anchor, a parameter value, "
            "opened limits), and are discarded at the end." + rev + " To keep a change, make it in an edit.";
        res.text = res.ok ? notice + "\n---\n" + res.text : res.text + "\n" + notice;
    }
    return res;
}

} // namespace rc::script

#include "Sandbox.moc"
