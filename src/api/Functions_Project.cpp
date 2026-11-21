// Project and element functions: elements, materials, notes, docs, rename, search.
#include "api/Common.h"
#include "api/References.h"
#include "eval/Validate.h"
#include "expr/Semantics.h"

#include <QColor>

namespace rc::api {

namespace {

bool contains(const std::string& hay, const std::string& needle) {
    auto lower = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), ::tolower);
        return s;
    };
    return lower(hay).find(lower(needle)) != std::string::npos;
}

void requireQualifiedName(script::CallContext& ctx, const std::string& qn) {
    if (!isValidQualifiedName(qn))
        throw reject("invalid_name", ctx.currentFunction + ": " + q(qn) +
                                         " is not a valid qualified name; write folder::sub::Name with identifiers",
                     {}, "glossary");
    requireNotReserved(ctx, qn);
}

void requireFreeElementName(script::CallContext& ctx, const std::string& qn) {
    requireQualifiedName(ctx, qn);
    if (ctx.project.elementExists(qn))
        throw reject("duplicate_name", ctx.currentFunction + ": an element named " + q(qn) + " already exists (a " +
                                           ctx.project.elementType(qn) + ")",
                     "choose another name; a variant is a copy under a new name", "glossary");
}

void validColour(script::CallContext& ctx, const std::string& c) {
    if (c.size() != 7 || c[0] != '#' || !QColor::isValidColorName(QString::fromStdString(c)))
        throw badArgument(ctx, "colour " + q(c) + " must be written #RRGGBB");
}

} // namespace

namespace {
// The doc and notes of a target of set_doc / add_note / set_notes: "project", an element's
// qualified name, "Component.member", or "Component.sketch.entity".
struct DocTarget {
    std::string* doc = nullptr;              // null for the project
    std::vector<std::string>* notes = nullptr;
};

DocTarget docTarget(script::CallContext& ctx, const std::string& target, const char* fn) {
    if (target == "project") return {nullptr, &ctx.project.settings.notes};
    if (ctx.project.material(target)) {
        auto& m = ctx.project.editMaterial(target);
        return {&m.doc, &m.notes};
    }
    std::string comp, rest;   // the longest Component prefix
    for (auto& [qn, c] : ctx.project.components)
        if ((target == qn || target.rfind(qn + ".", 0) == 0) && qn.size() > comp.size()) {
            comp = qn;
            rest = target == qn ? "" : target.substr(qn.size() + 1);
        }
    if (comp.empty()) ctx.component(target);   // rejects with suggestions
    Component& c = ctx.editComponent(comp);
    if (rest.empty()) return {&c.doc, &c.notes};
    auto dot = rest.find('.');
    if (dot != std::string::npos)
        if (auto s = c.sketch(rest.substr(0, dot)))
            if (auto e = s->entity(rest.substr(dot + 1))) return {&e->doc, &e->notes};
    DocTarget t;
    auto find = [&](auto& v) {
        for (auto& m : v)
            if (m.name == rest) { t = {&m.doc, &m.notes}; return true; }
        return false;
    };
    if (find(c.parameters) || find(c.dimensions) || find(c.anchors) || find(c.layers) || find(c.sketches) ||
        find(c.features) || find(c.modifiers) || find(c.checks) || find(c.constraints) || find(c.instances) ||
        find(c.joints) || find(c.poses))
        return t;
    for (auto& s : c.sketches)
        if (find(s.constraints)) return t;
    throw reject("unknown_member", std::string(fn) + ": " + q(comp) + " has no member " + q(rest),
                 "members are named as in get_outline; sketch entities as \"Component.sketch.entity\"", "glossary");
}
} // namespace

void registerProjectFunctions(Registry& r) {
    r.add({.name = "list_elements",
           .category = "project",
           .readOnly = true,
           .args = {{"folder", "string", "a folder (namespace) such as \"shapes\"; omit for all elements", true}},
           .returns = "{ name: string, type: string, template?: boolean, supply_method?: string, manufacturing_process?: string, will_generate_bom?: boolean, doc: string }[]",
           .summary = "Elements (Components, materials) in the project, with types",
           .description = "Lists the elements of the project, optionally only those in one folder and its sub-folders. "
                          "Folders are namespaces; a qualified name is folder::sub::Name.",
           .reply = "array of { name: qualified name, type: \"component\" | \"material\", template: true when the "
                    "Component has parameters (Components only), supply_method: \"purchased\" | \"manufactured\" | "
                    "\"none\" | \"\" (not declared), manufacturing_process: \"fdm\" ... (manufactured), "
                    "will_generate_bom: a product (Components only) [BOM-1, BOM-2], doc: the element's doc }, sorted by "
                    "name. The products: list_elements().filter(e => e.will_generate_bom).",
           .errors = {},
           .guides = {"glossary"},
           .example = "return list_elements();",
           .impl = [](script::CallContext& ctx, const Args& a) {
               auto folder = optArgString(ctx, a, 0, "folder");
               QVariantList out;
               for (auto& n : ctx.project.elementNames()) {
                   if (folder && !(n.rfind(*folder + "::", 0) == 0)) continue;
                   QVariantMap m;
                   m["name"] = QString::fromStdString(n);
                   if (auto c = ctx.project.component(n)) {
                       m["type"] = "component";
                       m["template"] = c->isTemplate();
                       m["supply_method"] = QString::fromStdString(c->supplyMethod);
                       if (!c->manufacturingProcess.empty()) m["manufacturing_process"] = QString::fromStdString(c->manufacturingProcess);
                       m["will_generate_bom"] = c->willGenerateBom;
                       if (c->mass > 0) m["mass_g"] = c->mass;   // [MASS-1]
                       m["doc"] = QString::fromStdString(c->doc);
                   } else if (auto mt = ctx.project.material(n)) {
                       m["type"] = "material";
                       m["doc"] = QString::fromStdString(mt->doc);
                   }
                   out.push_back(m);
               }
               return ctx.toJS(out);
           }});

    r.add({.name = "search",
           .category = "project",
           .readOnly = true,
           .args = {{"text", "string", "words to find, case-insensitive", false}},
           .returns = "{ path: string, kind: string, where: string, text: string }[]",
           .summary = "Free-text search over names, docs and notes",
           .description = "Searches the names, docs and notes of every element and every member of every Component "
                          "(libraries come in a later milestone). Use it to find an existing Component before "
                          "creating a new one, and to find notes left by earlier sessions.",
           .reply = "array of { path: element or element.member, kind: what it is (component, material, dimension, "
                    "anchor, ...), where: \"name\" | \"doc\" | \"note\", text: the matching text (truncated to 200 "
                    "characters) }, at most 100 entries.",
           .errors = {},
           .guides = {"glossary"},
           .example = "return search(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string t = argString(ctx, a, 0, "text");
               QVariantList out;
               auto hit = [&](const std::string& path, const std::string& kind, const std::string& where, const std::string& text) {
                   if (out.size() >= 100 || !contains(text, t)) return;
                   QVariantMap m;
                   m["path"] = QString::fromStdString(path);
                   m["kind"] = QString::fromStdString(kind);
                   m["where"] = QString::fromStdString(where);
                   m["text"] = QString::fromStdString(text.substr(0, 200));
                   out.push_back(m);
               };
               auto member = [&](const std::string& base, const std::string& kind, const MemberBase& m) {
                   std::string path = base + "." + m.name;
                   hit(path, kind, "name", m.name);
                   hit(path, kind, "doc", m.doc);
                   for (auto& n : m.notes) hit(path, kind, "note", n);
               };
               for (auto& n : ctx.project.settings.notes) hit("project", "project", "note", n);
               for (auto& [qn, c] : ctx.project.components) {
                   hit(qn, "component", "name", qn);
                   hit(qn, "component", "doc", c->doc);
                   for (auto& n : c->notes) hit(qn, "component", "note", n);
                   for (auto& m : c->parameters) member(qn, "parameter", m);
                   for (auto& m : c->dimensions) member(qn, "dimension", m);
                   for (auto& m : c->anchors) member(qn, "anchor", m);
                   for (auto& m : c->layers) member(qn, "layer", m);
                   for (auto& m : c->features) member(qn, "feature", m);
                   for (auto& m : c->checks) member(qn, "check", m);
                   for (auto& m : c->constraints) member(qn, "constraint", m);
                   for (auto& s : c->sketches) {
                       member(qn, "sketch", s);
                       for (auto& e : s.entities) member(qn + "." + s.name, "sketch entity", e);
                       for (auto& k : s.constraints) member(qn + "." + s.name, "constraint", k);
                   }
               }
               for (auto& [qn, m] : ctx.project.materials) {
                   hit(qn, "material", "name", qn);
                   hit(qn, "material", "doc", m->doc);
                   for (auto& n : m->notes) hit(qn, "material", "note", n);
               }
               return ctx.toJS(out);
           }});

    r.add({.name = "get_project_notes",
           .category = "project",
           .readOnly = true,
           .args = {},
           .returns = "string[]",
           .summary = "Project-level notes (read these first)",
           .description = "Returns the notes attached to the project itself. Earlier sessions leave decisions and "
                          "conventions here; read them at the start of a session [INSTR-8].",
           .reply = "array of note texts, oldest first.",
           .errors = {},
           .guides = {"scripts"},
           .example = "return get_project_notes();",
           .impl = [](script::CallContext& ctx, const Args&) { return ctx.toJS(toVariant(ctx.project.settings.notes)); }});

    r.add({.name = "add_note",
           .category = "project",
           .readOnly = false,
           .args = {{"target", "string", "\"project\", an element's qualified name, or a member as \"Component.member\" "
                                         "(sketch entities as \"Component.sketch.entity\")", false},
                    {"text", "string", "the note: a non-obvious decision, a convention, a description of a series", false}},
           .returns = "{ ok: true }",
           .summary = "Attach a searchable note to the project, an element or a member",
           .description = "Notes are free text attached to anything and found by search(). Use them for decisions "
                          "that are not obvious from the design, and to describe a series of repeated items [PAT-5].",
           .reply = "{ ok: true }.",
           .errors = {"unknown target"},
           .guides = {"glossary", "repetition"},
           .example = "add_note(\"project\", \"All dimensions in mm; Z is up in every Component.\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string target = argString(ctx, a, 0, "target");
               std::string text = argString(ctx, a, 1, "text");
               docTarget(ctx, target, "add_note").notes->push_back(text);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "set_notes",
           .category = "project",
           .readOnly = false,
           .args = {{"target", "string", "\"project\", an element's qualified name, or a member as \"Component.member\"", false},
                    {"notes", "string | string[]", "the complete new list of notes (a string is one note); [] removes them all", false}},
           .returns = "{ ok: true, notes: number }",
           .summary = "Replace all notes of the project, an element or a member",
           .description = "Rewrites the notes of a target: read them (get_component_text, get_project_notes), then pass "
                          "the list as it should be, with outdated notes corrected or dropped. Notes are the design's "
                          "memory: keep them true.",
           .reply = "{ ok: true, notes: the number now attached }.",
           .errors = {"unknown target"},
           .guides = {"glossary"},
           .example = "set_notes(\"project\", [\"All dimensions in mm; Z is up in every Component.\"]);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string target = argString(ctx, a, 0, "target");
               QJSValue arr = a.size() > 1 ? a[1] : QJSValue();
               std::vector<std::string> notes;
               if (arr.isString()) {   // one note
                   if (!arr.toString().isEmpty()) notes.push_back(arr.toString().toStdString());
                   arr = ctx.engine->newArray(0);
               }
               if (!isArrayLike(arr)) throw badArgument(ctx, "notes is a string (one note) or a list of strings; [] removes them all");
               const int n = arr.property("length").toInt();
               for (int i = 0; i < n; ++i) {
                   QJSValue v = arr.property(quint32(i));
                   if (!v.isString()) throw badArgument(ctx, "notes[" + std::to_string(i) + "] is not a string");
                   std::string text = v.toString().toStdString();
                   if (!text.empty()) notes.push_back(text);
               }
               auto* dst = docTarget(ctx, target, "set_notes").notes;
               *dst = notes;
               return reply(ctx, {{"ok", true}, {"notes", int(dst->size())}});
           }});

    r.add({.name = "set_doc",
           .category = "project",
           .readOnly = false,
           .args = {{"target", "string", "an element's qualified name, or \"Component.member\" (sketch entities as "
                                         "\"Component.sketch.entity\")", false},
                    {"doc", "string", "the new doc", false}},
           .returns = "{ ok: true }",
           .summary = "Replace the doc of an element or member",
           .description = "Docs say what a thing is for, which way it points and what its zero means. Any member "
                          "can be targeted: parameters, dimensions, anchors, layers, sketches and their entities and "
                          "constraints, features, modifiers, checks, instances, joints, poses. When an edit makes a "
                          "doc wrong (a prism became a pyramid, a margin was removed), correct it in the same script: "
                          "a stale doc misleads the next session more than a missing one.",
           .reply = "{ ok: true }.",
           .errors = {"unknown target", "empty doc"},
           .guides = {"glossary"},
           .example = "set_doc(\"Main\", \"The project's output Component: a test bracket.\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string target = argString(ctx, a, 0, "target");
               std::string doc = argString(ctx, a, 1, "doc");
               requireDoc(ctx, doc, q(target));
               DocTarget t = docTarget(ctx, target, "set_doc");
               if (!t.doc) throw badArgument(ctx, "the project has notes, not a doc: use add_note or set_notes");
               *t.doc = doc;
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "create_material",
           .category = "materials",
           .readOnly = false,
           .args = {{"name", "string", "qualified name, e.g. \"materials::plastics::PLA\"; folders are created as needed", false},
                    {"colour", "string", "display colour #RRGGBB", false},
                    {"doc", "string", "what the material is", false}},
           .returns = "{ ok: true }",
           .summary = "Create a material element (a name and a colour)",
           .description = "A material is an element in its own file, with exactly two properties: a name and a colour "
                          "[LAY-4a]. It has no density or other physical data. Material layers refer to it by qualified name.",
           .reply = "{ ok: true }.",
           .errors = {"name already used", "invalid colour"},
           .guides = {"layers"},
           .example = "create_material(\"materials::plastics::PETG\", \"#3080C0\", \"PETG filament, translucent blue\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string qn = argString(ctx, a, 0, "name");
               std::string colour = argString(ctx, a, 1, "colour");
               std::string doc = argString(ctx, a, 2, "doc");
               requireFreeElementName(ctx, qn);
               validColour(ctx, colour);
               requireDoc(ctx, doc, "a material");
               Material& m = ctx.project.editMaterial(qn);
               m.qualifiedName = qn;
               m.colour = colour;
               m.doc = doc;
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "set_material_colour",
           .category = "materials",
           .readOnly = false,
           .args = {{"name", "string", "qualified name of the material", false},
                    {"colour", "string", "#RRGGBB", false}},
           .returns = "{ ok: true }",
           .summary = "Change a material's colour (no geometry is rebuilt)",
           .description = "Changes the display colour of every body in layers of this material. It is an edit and a "
                          "revision, but changes no geometry and triggers no solving [LAY-4d].",
           .reply = "{ ok: true }.",
           .errors = {"unknown material", "invalid colour"},
           .guides = {"layers"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA filament\");",
           .example = "set_material_colour(\"materials::PLA\", \"#F0F0F0\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string qn = argString(ctx, a, 0, "name");
               std::string colour = argString(ctx, a, 1, "colour");
               if (!ctx.project.material(qn)) throw reject("unknown_material", "there is no material " + q(qn), {}, "layers");
               validColour(ctx, colour);
               ctx.project.editMaterial(qn).colour = colour;
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "delete_material",
           .category = "materials",
           .readOnly = false,
           .args = {{"name", "string", "qualified name of the material", false}},
           .returns = "{ ok: true }",
           .summary = "Delete a material that no layer uses",
           .description = "Deletes a material element. Refused while any layer refers to it; list_dependents shows "
                          "which.",
           .reply = "{ ok: true }.",
           .errors = {"unknown material", "material still used by layers (named)"},
           .guides = {"layers"},
           .setup = "create_material(\"materials::Scrap\", \"#808080\", \"Unused test material\");",
           .example = "delete_material(\"materials::Scrap\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string qn = argString(ctx, a, 0, "name");
               if (!ctx.project.material(qn)) throw reject("unknown_material", "there is no material " + q(qn), {}, "layers");
               std::vector<std::string> users;
               for (auto& [cn, c] : ctx.project.components) {
                   for (auto& l : c->layers)
                       if (l.material == qn) users.push_back(cn + "." + l.name);
                   for (auto& in : c->instances)
                       if (in.component == qn) users.push_back(cn + "." + in.name);
               }
               if (!users.empty()) {
                   std::string list;
                   for (auto& u : users) list += (list.empty() ? "" : ", ") + q(u);
                   throw reject("still_used", "material " + q(qn) + " is used by layer(s) " + list,
                                "change those layers with set_material first", "layers", users);
               }
               ctx.project.materials.erase(qn);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "list_dependents",
           .category = "project",
           .readOnly = true,
           .args = {{"name", "string", "qualified name of an element", false}},
           .returns = "string[]",
           .summary = "Who uses an element (layers using a material, Components using a Component)",
           .description = "Lists the members that refer to an element. For a material: the layers that use it. For a "
                          "Component: the instances of it, in the Components that contain them.",
           .reply = "array of paths \"Component.member\".",
           .errors = {"unknown element"},
           .guides = {"glossary"},
           .example = "return list_dependents(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string qn = argString(ctx, a, 0, "name");
               if (!ctx.project.elementExists(qn)) ctx.component(qn);
               std::vector<std::string> users;
               for (auto& [cn, c] : ctx.project.components) {
                   for (auto& l : c->layers)
                       if (l.material == qn) users.push_back(cn + "." + l.name);
                   for (auto& in : c->instances)
                       if (in.component == qn) users.push_back(cn + "." + in.name);
                   for (auto& rt : c->routes)
                       if (rt.cable == qn) users.push_back(cn + "." + rt.name);   // [CAB-2]
               }
               return ctx.toJS(toVariant(users));
           }});

    // [PRJ-9] Folders: made, renamed and removed explicitly. A folder that holds elements exists anyway
    // (it is part of their names); create_folder keeps an empty one.
    auto isFolder = [](const Project& p, const std::string& f) {
        if (std::find(p.folders.begin(), p.folders.end(), f) != p.folders.end()) return true;
        for (auto& n : p.elementNames())
            if (n.rfind(f + "::", 0) == 0) return true;
        for (auto& x : p.folders)
            if (x.rfind(f + "::", 0) == 0) return true;
        return false;
    };
    auto requireFolderName = [](script::CallContext& ctx, const std::string& f) {
        if (!isValidQualifiedName(f))
            throw reject("invalid_name", ctx.currentFunction + ": " + q(f) + " is not a valid folder name; write "
                         "folder or folder::sub with identifiers", {}, "glossary");
        if (inReservedFolder(f))
            throw reject("invalid_name", ctx.currentFunction + ": the top-level folder `print_plan` is reserved for the "
                         "print plans (print_plan/<Product>/); choose another name", {}, "glossary");
    };

    r.add({.name = "create_folder",
           .category = "project",
           .readOnly = false,
           .args = {{"folder", "string", "the folder, e.g. \"parts\" or \"parts::fasteners\"", false}},
           .returns = "{ ok: true }",
           .summary = "Create an empty folder (kept on disk even while empty)",
           .description = "Folders are namespaces: an element named parts::Bolt is in folder `parts`. A folder that holds "
                          "elements needs no creating; create_folder makes one that stays while empty. Saving writes it as "
                          "a directory.",
           .reply = "{ ok: true }.",
           .errors = {"invalid name", "the folder already exists", "an element has that name"},
           .guides = {"glossary"},
           .example = "create_folder(\"parts::fasteners\");",
           .impl = [isFolder, requireFolderName](script::CallContext& ctx, const Args& a) {
               std::string f = argString(ctx, a, 0, "folder");
               requireFolderName(ctx, f);
               if (isFolder(ctx.project, f))
                   throw reject("duplicate_name", ctx.currentFunction + ": the folder " + q(f) + " already exists", {}, "glossary");
               if (ctx.project.elementExists(f))
                   throw reject("duplicate_name", ctx.currentFunction + ": " + q(f) + " is an element (a " +
                                ctx.project.elementType(f) + "), not a folder", "choose another name", "glossary");
               ctx.project.folders.push_back(f);
               std::sort(ctx.project.folders.begin(), ctx.project.folders.end());
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "rename_folder",
           .category = "project",
           .readOnly = false,
           .args = {{"folder", "string", "the folder, e.g. \"parts\"", false},
                    {"new_name", "string", "its new name, e.g. \"hardware\" or \"robot::parts\"", false}},
           .returns = "{ ok: true, renamed: string[], rewritten: string[] }",
           .summary = "Rename a folder: every element in it is renamed and every reference rewritten",
           .description = "Renames each element in the folder and its sub-folders, as rename does for one element, in "
                          "one revision: parts::Bolt becomes hardware::Bolt and every Component that uses it is "
                          "rewritten.",
           .reply = "{ ok: true, renamed: the elements' new names, rewritten: the members whose text was changed }.",
           .errors = {"no such folder", "invalid name", "a new name is already used"},
           .guides = {"glossary"},
           .setup = "create_component(\"parts::Plate\", \"A plate\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});",
           .example = "return rename_folder(\"parts\", \"hardware\").renamed;",
           .impl = [isFolder, requireFolderName](script::CallContext& ctx, const Args& a) {
               std::string from = argString(ctx, a, 0, "folder"), to = argString(ctx, a, 1, "new_name");
               requireFolderName(ctx, to);
               if (!isFolder(ctx.project, from))
                   throw reject("unknown_folder", ctx.currentFunction + ": there is no folder " + q(from), {}, "glossary");
               if (to == from || to.rfind(from + "::", 0) == 0)
                   throw badArgument(ctx, "a folder cannot be renamed into itself");
               if (isFolder(ctx.project, to))
                   throw reject("duplicate_name", ctx.currentFunction + ": the folder " + q(to) + " already exists",
                                "rename the elements one by one with rename to merge folders", "glossary");
               const auto* renameFn = Registry::instance().find("rename");
               QVariantList renamed, rewritten;
               for (auto& n : ctx.project.elementNames()) {
                   if (n.rfind(from + "::", 0) != 0) continue;
                   std::string nn = to + n.substr(from.size());
                   QJSValue res = renameFn->impl(ctx, {QJSValue(QString::fromStdString(n)), QJSValue(QString::fromStdString(nn))});
                   renamed.push_back(QString::fromStdString(nn));
                   for (auto& w : res.property("rewritten").toVariant().toList())
                       if (!rewritten.contains(w)) rewritten.push_back(w);
               }
               for (auto& f : ctx.project.folders)
                   if (f == from || f.rfind(from + "::", 0) == 0) f = to + f.substr(from.size());
               if (std::find(ctx.project.folders.begin(), ctx.project.folders.end(), to) == ctx.project.folders.end() &&
                   renamed.isEmpty())
                   ctx.project.folders.push_back(to);
               std::sort(ctx.project.folders.begin(), ctx.project.folders.end());
               return reply(ctx, {{"ok", true}, {"renamed", renamed}, {"rewritten", rewritten}});
           }});

    r.add({.name = "remove_folder",
           .category = "project",
           .readOnly = false,
           .args = {{"folder", "string", "the folder, e.g. \"old_parts\"", false}},
           .returns = "{ ok: true }",
           .summary = "Remove an empty folder",
           .description = "Removes a folder that holds no element (its empty sub-folders go with it). Delete or move "
                          "the elements first; the refusal lists them.",
           .reply = "{ ok: true }.",
           .errors = {"no such folder", "the folder is not empty (the elements are named)"},
           .guides = {"glossary"},
           .setup = "create_folder(\"old_parts\");",
           .example = "remove_folder(\"old_parts\");",
           .impl = [isFolder](script::CallContext& ctx, const Args& a) {
               std::string f = argString(ctx, a, 0, "folder");
               if (!isFolder(ctx.project, f))
                   throw reject("unknown_folder", ctx.currentFunction + ": there is no folder " + q(f), {}, "glossary");
               std::string inside;
               for (auto& n : ctx.project.elementNames())
                   if (n.rfind(f + "::", 0) == 0) inside += (inside.empty() ? "" : ", ") + q(n);
               if (!inside.empty())
                   throw reject("folder_not_empty", ctx.currentFunction + ": the folder " + q(f) + " is not empty: " + inside,
                                "delete the elements or move them with rename (or rename_folder) first", "glossary");
               auto& v = ctx.project.folders;
               v.erase(std::remove_if(v.begin(), v.end(), [&](const std::string& x) { return x == f || x.rfind(f + "::", 0) == 0; }),
                       v.end());
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "rename",
           .category = "project",
           .readOnly = false,
           .args = {{"target", "string", "an element's qualified name, or a member as \"Component.member\" (sketch "
                                         "entities as \"Component.sketch.entity\")", false},
                    {"new_name", "string", "the new qualified name (elements) or the new member name", false},
                    {"options", "{ kind?: string }", "kind of member when a name is used by several kinds: parameter, "
                                                     "dimension, anchor, layer, sketch, feature, constraint, check", true}},
           .returns = "{ ok: true, rewritten: string[] }",
           .summary = "Rename an element or member and rewrite every reference",
           .description = "Renames and rewrites every reference in the same revision [NAME-5]: expressions, constraint "
                          "references, profiles, sketch planes, anchor definitions, exposures, layers' materials, and "
                          "the stored resolved values. Moving an element to another folder is a rename of its "
                          "qualified name.",
           .reply = "{ ok: true, rewritten: the members whose text was changed }.",
           .errors = {"unknown target", "new name already used", "ambiguous member name (give options.kind)"},
           .guides = {"glossary"},
           .setup = "declare_dimension(\"Main\", \"len\", \"mm\", 10, \"Test length\");",
           .example = "return rename(\"Main.len\", \"plate_length\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string target = argString(ctx, a, 0, "target");
               std::string to = argString(ctx, a, 1, "new_name");
               QJSValue opts = argObject(ctx, a, 2, "options");
               QVariantList rewritten;
               if (ctx.project.elementExists(target)) {
                   requireFreeElementName(ctx, to);
                   if (auto m = ctx.project.material(target)) {
                       Material copy = *m;
                       copy.qualifiedName = to;
                       ctx.project.materials.erase(target);
                       ctx.project.materials[to] = std::make_shared<Material>(copy);
                       for (auto& [cn, c] : ctx.project.components) {
                           bool uses = false;
                           for (auto& l : c->layers) uses |= l.material == target;
                           if (!uses) continue;
                           Component& ec = ctx.editComponent(cn);
                           for (auto& l : ec.layers)
                               if (l.material == target) {
                                   l.material = to;
                                   rewritten.push_back(QString::fromStdString(cn + "." + l.name));
                               }
                       }
                   } else {
                       Component copy = *ctx.project.component(target);
                       copy.qualifiedName = to;
                       ctx.project.components.erase(target);
                       ctx.project.components[to] = std::make_shared<Component>(copy);
                       auto rv = ctx.project.resolvedFor(target);
                       ctx.project.resolved.erase(target);
                       ctx.project.editResolved(to) = rv;
                       ctx.touched.erase(target);
                       ctx.touched.insert(to);
                       // Instances of the Component follow the new name [NAME-5].
                       for (auto& [cn, cc] : ctx.project.components) {
                           bool uses = false;
                           for (auto& in : cc->instances) uses |= in.component == target;
                           for (auto& rt : cc->routes) uses |= rt.cable == target;   // [CAB-2]
                           if (!uses) continue;
                           Component& ec = ctx.editComponent(cn);
                           for (auto& in : ec.instances)
                               if (in.component == target) {
                                   in.component = to;
                                   rewritten.push_back(QString::fromStdString(cn + "." + in.name));
                               }
                           for (auto& rt : ec.routes)
                               if (rt.cable == target) {
                                   rt.cable = to;
                                   rewritten.push_back(QString::fromStdString(cn + "." + rt.name));
                               }
                       }
                   }
                   return reply(ctx, {{"ok", true}, {"rewritten", rewritten}});
               }
               std::string comp, rest;
               for (auto& [qn, c] : ctx.project.components)
                   if (target.rfind(qn + ".", 0) == 0 && qn.size() > comp.size()) {
                       comp = qn;
                       rest = target.substr(qn.size() + 1);
                   }
               if (comp.empty()) ctx.component(target);
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, to, "a member");
               std::string kind = field(opts, "kind").value_or("");
               std::string sketch;
               auto dot = rest.find('.');
               if (dot != std::string::npos) {
                   sketch = rest.substr(0, dot);
                   rest = rest.substr(dot + 1);
                   if (!c.sketch(sketch) || !c.sketch(sketch)->entity(rest))
                       throw reject("unknown_member", "rename: " + q(comp) + " has no sketch entity " + q(sketch + "." + rest), {}, "glossary");
                   if (c.sketch(sketch)->entity(to))
                       throw reject("duplicate_name", "rename: sketch " + q(sketch) + " already has an entity " + q(to), {}, "glossary");
                   kind = "entity";
               } else {
                   auto kinds = c.kindsOf(rest);
                   for (auto& s : c.sketches)
                       for (auto& k : s.constraints)
                           if (k.name == rest && std::find(kinds.begin(), kinds.end(), "constraint") == kinds.end())
                               kinds.push_back("constraint");
                   if (kinds.empty()) throw reject("unknown_member", "rename: " + q(comp) + " has no member " + q(rest), {}, "glossary");
                   if (kind.empty()) {
                       if (kinds.size() > 1)
                           throw badArgument(ctx, q(rest) + " names several kinds of member; give options.kind");
                       kind = kinds[0];
                   }
                   if (!c.kindsOf(to).empty() && std::find(c.kindsOf(to).begin(), c.kindsOf(to).end(), kind) != c.kindsOf(to).end())
                       throw reject("duplicate_name", "rename: " + q(comp) + " already has a " + kind + " named " + q(to), {}, "glossary");
               }
               for (auto& who : referrers(c, kind, rest, sketch)) rewritten.push_back(QString::fromStdString(who));
               renameMember(c, kind, rest, to, sketch);
               renameResolved(ctx.project.editResolved(comp), kind, rest, to, sketch);
               return reply(ctx, {{"ok", true}, {"rewritten", rewritten}});
           }});

    r.add({.name = "list_revisions",
           .category = "session",
           .readOnly = true,
           .args = {},
           .returns = "{ id: number, label: string, call: number, current: boolean }[]",
           .summary = "Revisions of this session (undo history)",
           .description = "Every successful edit, undo and redo is a revision [REV-2]. Revisions live in memory only "
                          "and are lost when the project is closed [REV-7].",
           .reply = "array of { id, label (\"edit\", \"undo to #3\", ...), call: the MCP call that produced it (0 = "
                    "load), current: true for the revision the project is at }.",
           .errors = {},
           .guides = {"revisions"},
           .example = "return list_revisions().length;",
           .impl = [](script::CallContext& ctx, const Args&) {
               QVariantList out;
               if (ctx.revisions) {
                   int cur = ctx.revisions->current().id;
                   for (auto& rv : ctx.revisions->all())
                       out.push_back(QVariantMap{{"id", rv.id}, {"label", QString::fromStdString(rv.label)},
                                                 {"call", rv.callId}, {"current", rv.id == cur}});
               }
               return ctx.toJS(out);
           }});

    r.add({.name = "log",
           .category = "session",
           .readOnly = true,
           .args = {{"value", "any", "anything; it is appended to the reply as a flag line", false}},
           .returns = "undefined",
           .summary = "Append a line to the reply (debugging aid)",
           .description = "Appends the value, as text, to the reply of this call. Prefer returning a summary.",
           .reply = "nothing; the text appears in the reply as `flag: log: ...`.",
           .errors = {},
           .guides = {"scripts"},
           .example = "log(\"checking dimensions\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string s = a.empty() ? "" : summarizeArgs(a);
               ctx.flags.push_back("log: " + s);
               return QJSValue();
           }});
}

} // namespace rc::api
