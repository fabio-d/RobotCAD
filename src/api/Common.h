// Helpers shared by the function implementations.
#pragma once

#include "api/Convert.h"
#include "api/Registry.h"
#include "core/Model.h"
#include "script/Context.h"

#include <QVariantMap>
#include <algorithm>
#include <string>

namespace rc::api {

inline std::string q(const std::string& s) { return "`" + s + "`"; }

// [NAME-2] A doc is required for most members.
inline void requireDoc(script::CallContext& ctx, const std::string& doc, const std::string& what) {
    if (doc.empty() || std::all_of(doc.begin(), doc.end(), ::isspace))
        throw reject("doc_required",
                     ctx.currentFunction + ": a doc is required for " + what +
                         ". Say what it is for, which way it points and what its zero means; add information the "
                         "name does not carry",
                     "pass the doc as the last argument", "glossary");
}

// [SBX-8] The time limit interrupts JavaScript only; long native work (motion sampling, pose
// solving) calls this between steps so that it stops too, within one step of the limit.
inline void checkStopped(script::CallContext& ctx) {
    if (ctx.engine && ctx.engine->isInterrupted())
        throw reject("timeout", ctx.currentFunction + ": stopped at the script time limit",
                     "split the work into several smaller calls", "scripts");
}

// [PLAN-8] The top-level folder `print_plan` holds the print plans: no element or folder in it.
inline void requireNotReserved(script::CallContext& ctx, const std::string& qn) {
    if (qn.rfind("print_plan::", 0) == 0)
        throw reject("invalid_name", ctx.currentFunction + ": " + "`" + qn + "`: the top-level folder `print_plan` is reserved "
                     "for the print plans (print_plan/<Product>/); choose another folder", {}, "glossary");
}

// [NAME-1] Names are identifiers, unique per kind of member.
inline void requireIdentifier(script::CallContext& ctx, const std::string& name, const std::string& what) {
    if (!isValidIdentifier(name))
        throw reject("invalid_name",
                     ctx.currentFunction + ": " + q(name) + " is not a valid name for " + what +
                         "; use letters, digits and underscores, starting with a letter (reserved: and, or, not, "
                         "true, false, pi, origin)",
                     "choose a specific name that says what the thing is and where it is", "glossary");
}

template <class V>
void requireUnique(script::CallContext& ctx, const V& members, const std::string& name, const std::string& kind,
                   const std::string& component) {
    for (auto& m : members)
        if (m.name == name)
            throw reject("duplicate_name", ctx.currentFunction + ": " + component + " already has a " + kind + " named " +
                                               q(name),
                         "choose another name, or rename the existing one with rename()", "glossary");
}

template <class V, class T>
void insertSorted(V& v, T item) {
    auto it = std::lower_bound(v.begin(), v.end(), item, [](auto& a, auto& b) { return a.name < b.name; });
    v.insert(it, std::move(item));
}

inline QJSValue reply(script::CallContext& ctx, const QVariantMap& m) { return ctx.toJS(m); }

// Optional `doc`, `requires` and `note` fields from an options object.
template <class M>
void applyCommonOptions(const QJSValue& opts, M& m) {
    if (auto d = field(opts, "doc")) m.doc = *d;
    if (auto r = field(opts, "requires")) m.requires_ = *r;
    if (auto n = field(opts, "note")) m.notes.push_back(*n);
}

// [BLD-1] Position of a new feature or modifier in the build order: the end, or
// {before: "name"} / {after: "name"} another feature or modifier. Renumbers the
// steps so they stay 1..n. Rejects an unknown name.
inline int placeStep(script::CallContext& ctx, Component& c, const QJSValue& opts, const std::string& self = {}) {
    auto before = field(opts, "before"), after = field(opts, "after");
    std::vector<int*> ops;   // in build order
    std::vector<std::string> names;
    {
        std::vector<std::tuple<int, int*, std::string>> all;
        for (auto& f : c.features)
            if (f.name != self) all.push_back({f.step, &f.step, f.name});
        for (auto& m : c.modifiers)
            if (m.name != self) all.push_back({m.step, &m.step, m.name});
        std::stable_sort(all.begin(), all.end(), [](auto& a, auto& b) { return std::get<0>(a) < std::get<0>(b); });
        for (auto& [st, p, n] : all) { ops.push_back(p); names.push_back(n); }
    }
    if (!before && !after) {
        int mx = 0;
        for (int* p : ops) mx = std::max(mx, *p);
        return mx + 1;
    }
    if (before && after) throw reject("invalid_argument", ctx.currentFunction + ": give `before` or `after`, not both", {}, "sketches");
    const std::string& ref = before ? *before : *after;
    auto it = std::find(names.begin(), names.end(), ref);
    if (it == names.end()) {
        std::vector<std::pair<int, std::string>> full;   // the whole order, the moved step included
        for (auto& f : c.features) full.push_back({f.step, f.name});
        for (auto& m : c.modifiers) full.push_back({m.step, m.name});
        std::stable_sort(full.begin(), full.end(), [](auto& a, auto& b) { return a.first < b.first; });
        std::string list;
        for (auto& n : full) list += (list.empty() ? "" : ", ") + q(n.second);
        throw reject("unknown_member", ctx.currentFunction + ": there is no feature or modifier " + q(ref) + " in " + q(c.qualifiedName) +
                                           (list.empty() ? std::string() : "; the build order is " + list),
                     {}, "layers");
    }
    size_t pos = size_t(it - names.begin()) + (after ? 1 : 0);
    int step = 0, mine = 0;
    for (size_t i = 0; i <= ops.size(); ++i) {
        if (i == pos) mine = ++step;
        if (i < ops.size()) *ops[i] = ++step;
    }
    return mine;
}

} // namespace rc::api

namespace rc::geom { struct BuildResult; }
namespace rc::api {
// Matches of a declared query anchor (Functions_Labels.cpp): { expected, found, matches, problem? }.
QVariantMap queryAnchorSummary(script::CallContext& ctx, const std::string& comp, const std::string& name,
                               const geom::BuildResult& built);
} // namespace rc::api
