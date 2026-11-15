// [BOM-5..9] The bill of materials of a product (PLAN_BOM.md): its parts (final material bodies, grouped
// by Component, layer, body and variant) and its purchased items, as a stored snapshot. It is kept apart
// from the design's history (no revisions, no undo), in the session's Store.
#pragma once

#include "core/Model.h"
#include "core/Problem.h"

#include <QVariant>

#include <array>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace rc::bom {

// One line of the BOM: a printed (or otherwise made) part, or a purchased item.
struct Part {
    std::string id;                    // Component.layer[#n], plus @<first instance> for a variant; purchased: the Component
    std::string component, layer, body;   // body: the body's name in its layer ("shell" or "shell#2")
    std::string variant;               // "" (one kind only), "plain", "cut by a, b", "variant 2"
    bool purchased = false;            // a purchased leaf: counted, not looked into
    std::string supply, process;       // of the Component ("" = undeclared: shown in red)
    std::string material, colour;
    int quantity = 0;
    std::vector<std::string> copies;   // instance path of each copy ("" = the product's own body)
    std::vector<std::string> cutBy;    // modifiers from outside the Component that shape this variant
    double volume = 0, area = 0;       // mm3, mm2
    std::array<double, 3> moments{};   // principal moments of inertia (unit density), sorted
    std::array<double, 3> size{};      // box in the Component's own frame, mm
    std::string doc;                   // the Component's doc
    std::string thumbnail;             // PNG, base64 ("" when none could be drawn)
};

struct Snapshot {
    std::string root;
    std::string key;                                   // the staleness key it was made at
    std::map<std::string, std::string> componentKeys;  // per Component reachable from the root
    std::string updated;                               // ISO time
    std::vector<Part> parts;
    std::vector<Problem> problems;
};

// [BOM-7] What the BOM depends on: the definitions of every Component reachable from the root (not inside
// purchased ones) with their properties and resolved values, not their docs. Per Component and in total.
struct Keys {
    std::string key;
    std::map<std::string, std::string> components;
};
Keys stalenessKeys(const Project& project, const std::string& root);
// Why a snapshot no longer matches the design ("" when it does): which Components changed, came or went.
std::string staleReason(const Snapshot& s, const Keys& now);

// Builds the product at home, lists and groups its parts, finds variants, draws thumbnails.
Snapshot compute(const Project& project, const std::string& root, bool thumbnails = true);
// The reply of update_bom: what changed since `before` (new, removed, re-counted parts).
std::string changes(const Snapshot* before, const Snapshot& after);

QVariantMap toVariant(const Part& p, const std::map<std::string, std::string>& notes);
QVariantMap toVariant(const Snapshot* s, const std::string& root, bool stale, const std::string& reason,
                      const std::map<std::string, std::string>& notes);

// The BOM data of every product of a session: snapshots and part notes (print plans come with phase 4).
// Thread-safe: tools write on the worker thread, the window reads on the GUI thread.
struct RootData {
    std::optional<Snapshot> snapshot;
    std::map<std::string, std::string> notes;   // by part id
};
class Store {
public:
    std::optional<RootData> get(const std::string& root) const;
    void setSnapshot(const std::string& root, Snapshot s);
    void setNote(const std::string& root, const std::string& part, const std::string& text);
    std::vector<std::string> roots() const;
    bool dirty() const;             // changed since the last save (or load)
    void markSaved();
    std::uint64_t version() const;  // grows with every change (the window refreshes on it)

private:
    mutable std::mutex m_;
    std::map<std::string, RootData> roots_;
    bool dirty_ = false;
    std::uint64_t version_ = 0;
};

} // namespace rc::bom
