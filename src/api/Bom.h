// [BOM-5..9] The bill of materials of a product (PLAN_BOM.md): its parts (final material bodies, grouped
// by Component, layer, body and variant) and its purchased items, as a stored snapshot. It is kept apart
// from the design's history (no revisions, no undo), in the session's Store.
#pragma once

#include "core/Model.h"
#include "core/Problem.h"

#include <QVariant>

#include <array>
#include <cstdint>
#include <functional>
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
    std::string thumbnail;             // PNG, base64 ("" when none could be drawn); not saved: the thumbnail cache
};

// [PLAN-10] Thumbnails are not saved with the plan: they are kept in memory only (a few KB each), keyed by the part's
// geometry (its Component's definition key, id, variant and size figures), and drawn again when missing (after a start).
std::string thumbnailKey(const Part& p, const std::map<std::string, std::string>& componentKeys);
std::string cachedThumbnail(const std::string& key);   // base64 PNG, "" when not cached
void cacheThumbnail(const std::string& key, const std::string& base64Png);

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

// [PLAN-1] A print plan: groups (one 3MF each), each with the parts it prints. A part may be split across
// groups; counts are for one product (more is spares).
struct PlanEntry {
    std::string part;   // part id
    int count = 0;
};
struct PlanGroup {
    std::string name;
    std::string settings;      // free text: what to print it with (shown, not interpreted)
    bool done = false;
    std::vector<PlanEntry> entries;
};
struct Plan {
    std::vector<PlanGroup> groups;
    std::array<double, 3> bed{250, 210, 220};   // mm, for the "larger than the bed" check
};
// Printed parts are the ones a print plan holds: made by fdm or resin.
inline bool isPrinted(const Part& p) { return !p.purchased && (p.process == "fdm" || p.process == "resin"); }

// The BOM data of every product of a session: snapshot, part notes and print plan.
// Thread-safe: tools write on the worker thread, the window reads on the GUI thread.
struct RootData {
    std::optional<Snapshot> snapshot;
    std::map<std::string, std::string> notes;   // by part id
    Plan plan;
    // [PLAN-9] Parts renamed since their groups' files were written: old part id -> current id. The export
    // renames their objects in the files in place (keeping placements and paint). Kept until the old id is used again.
    std::map<std::string, std::string> aliases;
    bool empty() const { return !snapshot && notes.empty() && plan.groups.empty(); }
};

// [PLAN-9] Parts that were renamed between two snapshots (a Component, folder, layer or instance renamed):
// old id -> new id, for ids gone from `before` and new in `after`, paired one to one when they have the same copies
// and share their Component or layer, or (an instance renamed) the same Component, layer, body and shape. [BOM-10] A
// part split into several follows the one with its first copy (the shape it was exported with).
std::map<std::string, std::string> renamedParts(const Snapshot& before, const Snapshot& after);
// Applies renames to the plan entries, the notes and the aliases. Returns "a -> b, ..." ("" when none).
std::string followRenames(RootData& d, const std::map<std::string, std::string>& renames);

// [PLAN-8] The print plan folder: a reserved top-level folder of the project, one sub-folder per product
// ("print_plan/robots/Dog/") holding the plan file and the groups' files.
inline const std::string kPrintPlanFolder = "print_plan";
// [PLAN-6] The file of a product's BOM data (project-relative): "print_plan/robots/Dog/plan.json".
std::string planFilePath(const std::string& root);
// The product whose plan file `rel` is ("" when it is not one).
std::string planFileRoot(const std::string& rel);
std::string toJson(const RootData& d, const std::string& root);
// nullopt with `error` when the text is not a valid plan file.
std::optional<RootData> fromJson(const std::string& text, std::string* error);

// [PLAN-3] How each printed part is assigned: needed (the BOM's quantity), assigned (over all groups).
struct Assignment {
    std::string part;
    int needed = 0, assigned = 0;
};
std::vector<Assignment> assignments(const RootData& d);
// [PLAN-4] Parts not fully assigned (Ungrouped), entries whose part no longer exists, parts larger than the
// bed, spares (more assigned than needed, info).
std::vector<Problem> planProblems(const RootData& d, const std::string& root);
// [PLAN-2] Applies plan operations, all or none: add_group, rename_group, delete_group, set_group, assign
// (set a part's count in a group; 0 removes it), move (count from one group to another). Returns a short
// summary, or throws Rejection.
// [PLAN-8] Group names are file names (slicer::validFileName), unique ignoring case. `filesExist(name)` says
// whether a group of that name already has files on disk (a rename onto them is refused).
std::string applyPlanOperations(RootData& d, const QVariantList& operations,
                                const std::function<bool(const std::string&)>& filesExist = {});
QVariantMap planToVariant(const RootData* d, const std::string& root, bool stale, const std::string& reason);
class Store {
public:
    std::optional<RootData> get(const std::string& root) const;
    void setSnapshot(const std::string& root, Snapshot s);
    void setNote(const std::string& root, const std::string& part, const std::string& text);
    void setPlan(const std::string& root, Plan plan);
    // [PLAN-10] Thumbnails drawn later (by part id, base64 PNG): not a change of the data (nothing to save).
    void setThumbnails(const std::string& root, const std::map<std::string, std::string>& byPart);
    void set(const std::string& root, RootData data);   // at load
    // Changes a product's data under the lock (all or none: `f` may throw, then nothing changes).
    void update(const std::string& root, const std::function<void(RootData&)>& f);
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
