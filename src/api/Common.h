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

} // namespace rc::api

namespace rc::geom { struct BuildResult; }
namespace rc::api {
// Matches of a declared query anchor (Functions_Labels.cpp): { expected, found, matches, problem? }.
QVariantMap queryAnchorSummary(script::CallContext& ctx, const std::string& comp, const std::string& name,
                               const geom::BuildResult& built);
} // namespace rc::api
