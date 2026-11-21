// [BOM-8] Reading bills of materials in scripts. Making one is the update_bom tool (not a script function:
// it is expensive, so it cannot be called in a loop).
#include "api/Bom.h"
#include "api/PrintExport.h"
#include "api/Mass.h"
#include "api/Motion.h"
#include "eval/ComponentSystem.h"
#include "geom/Build.h"
#include "api/Common.h"
#include "api/Convert.h"
#include "api/Registry.h"

namespace rc::api {

void registerBomFunctions(Registry& r) {
    r.add({.name = "bom",
           .category = "bom",
           .readOnly = true,
           .args = {{"root", "string", "a product (a Component with will_generate_bom)", false},
                    {"options", "{ print_faces?: boolean }", "print_faces: also where each printed part lies when printed (builds the product)", true}},
           .returns = "{ root, stale, reason?, updated?, parts: [...], problems: [...] }",
           .summary = "The stored bill of materials of a product, and whether it is out of date [BOM-8]",
           .description = "Returns the product's BOM snapshot, as the update_bom tool last made it: cheap, nothing is "
                          "built. stale is true when the design changed since (reason says which Components); call "
                          "update_bom then. Without a snapshot, stale is true and parts is empty. The BOM is kept "
                          "apart from the design's history: undo does not change it.",
           .reply = "{ root, stale: boolean, reason?: why it is stale, updated?: ISO time, parts: [{ id: part id "
                    "(Component.layer[#n], @<instance> for a variant; the Component for a purchased item), component, "
                    "purchased: boolean, supply_method, manufacturing_process?, layer?, body?, material?, variant?, "
                    "cut_by?: modifiers from outside that shape this variant, quantity, copies: instance paths, "
                    "volume? (mm3), size? ([x, y, z] mm, in the Component's frame), note?, print_face? (with "
                    "print_faces: { face: the print_face anchor, \"largest planar face\" or \"as modelled\", down: the outward "
                    "normal put on the bed, in the part's frame, area_mm2: what stands on the bed, footprint: [x, y] mm, "
                    "height_mm }) }], problems: [{ severity, "
                    "code, message, hint }] (part_variants, parts_look_identical, supply_method_missing, ...) }.",
           .errors = {"unknown Component", "not a product"},
           .guides = {"bom"},
           .setup = "set_will_generate_bom(\"Main\", true);",
           .example = "return bom(\"Main\").stale;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string root = argString(ctx, a, 0, "root");
               const Component& c = ctx.component(root);
               if (!c.willGenerateBom)
                   throw reject("not_a_product", "bom: " + q(root) + " is not a product",
                                "set_will_generate_bom(\"" + root + "\", true) makes it one", "bom");
               std::optional<bom::RootData> d;
               if (ctx.bomStore) d = ctx.bomStore->get(root);
               const bom::Snapshot* s = d && d->snapshot ? &*d->snapshot : nullptr;
               std::string reason;
               if (s) reason = bom::staleReason(*s, bom::stalenessKeys(ctx.project, root));
               static const std::map<std::string, std::string> none;
               QVariantMap out = bom::toVariant(s, root, !s || !reason.empty(), reason, d ? d->notes : none);
               QJSValue opts = argObject(ctx, a, 1, "options");
               if (s && !opts.isUndefined() && opts.property("print_faces").toBool()) {
                   // [PLAN-12] Where each printed part lies when printed (the export's choice).
                   const auto faces = bom::printFaces(ctx.project, *d, root);
                   QVariantList parts = out.value("parts").toList();
                   for (auto& pv : parts) {
                       QVariantMap pm = pv.toMap();
                       auto f = faces.find(pm.value("id").toString().toStdString());
                       if (f == faces.end()) continue;
                       pm["print_face"] = QVariantMap{
                           {"face", QString::fromStdString(f->second.face)},
                           {"down", QVariantList{f->second.down[0], f->second.down[1], f->second.down[2]}},
                           {"area_mm2", f->second.area},
                           {"footprint", QVariantList{f->second.size[0], f->second.size[1]}},
                           {"height_mm", f->second.size[2]}};
                       pv = pm;
                   }
                   out["parts"] = parts;
               }
               return ctx.toJS(out);
           }});

    r.add({.name = "mass_properties",
           .category = "bom",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ pose?: string | object, instance?: string }",
                     "pose: a named pose or joint values (default home); instance: only that instance's subtree", true}},
           .returns = "{ grams, centre: [x, y, z], known: [...], unknown: [...] }",
           .summary = "Mass and centre of mass, from known masses only [MASS-*]",
           .description = "The mass and centre of mass of the Component (or one instance's subtree) at a pose, counting only "
                          "masses that are known, never guessed [MASS-1]: a printed part (fdm, resin) from its print group's "
                          "sliced G-code (the plastic fed, infill and walls as printed, no supports) [MASS-2]; a purchased "
                          "Component, or any other with a declared mass (set_mass), with that mass at its centre-of-mass "
                          "anchor or the centre of its bodies' volume (a purchased Component is one item). Everything else is "
                          "listed in `unknown` with the reason (not sliced, no mass declared): the result is the known part "
                          "only. Cables are not counted. Builds the product and reads the G-code: a few seconds.",
           .reply = "{ grams: the known total, centre: [x, y, z] mm in the Component's frame (null when nothing is known), "
                    "known: [{ what, grams, centre, source }], unknown: [why, ...], cables_not_counted?: true }.",
           .errors = {"unknown Component", "unknown pose or joint", "unknown instance"},
           .guides = {"bom"},
           .setup = "create_component(\"parts::Servo\", \"A servo. Origin at its base, Z up.\", {supply_method: \"purchased\"});\n"
                    "set_mass(\"parts::Servo\", 9);\n"
                    "add_instance(\"Main\", \"servo\", \"parts::Servo\", {doc: \"The servo\"});",
           .example = "const m = mass_properties(\"Main\");\nreturn m.grams + \" g; unknown: \" + m.unknown.length;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               ctx.component(comp);
               QJSValue opts = argObject(ctx, a, 1, "options");
               const std::string instance = field(opts, "instance").value_or("");
               auto csp = systemAtPose(ctx, comp, opts.isUndefined() ? QJSValue() : opts.property("pose"));
               eval::ComponentSystem& cs = *csp;
               if (!instance.empty() && !cs.systemAt(instance))
                   throw reject("unknown_instance", "mass_properties: " + q(comp) + " has no instance " + q(instance), {}, "glossary");
               geom::BuildResult built = geom::build(ctx.project, cs);
               std::vector<bom::MassBody> bodies;
               for (auto& b : built.bodies) {
                   if (!instance.empty() && b.instance != instance && b.instance.rfind(instance + "/", 0) != 0) continue;
                   const eval::ComponentSystem* owner = b.instance.empty() ? &cs : cs.systemAt(b.instance);
                   bom::MassBody mb;
                   mb.owner = owner ? owner->component().qualifiedName : comp;
                   mb.layer = b.layer;
                   mb.name = b.name;
                   mb.instance = b.instance;
                   if (owner) owner->worldTransform(mb.R, mb.t);
                   mb.mesh = &b.mesh;
                   mb.skip = b.construction || b.reference;
                   mb.route = !b.route.empty();
                   bodies.push_back(mb);
               }
               std::map<std::string, bom::RootData> products;
               std::map<std::string, std::shared_ptr<const bom::AsPrinted>> printed;
               if (ctx.bomStore)
                   for (auto& root : ctx.bomStore->roots()) {
                       auto d = ctx.bomStore->get(root);
                       if (!d || !d->snapshot || !ctx.project.component(root)) continue;
                       printed[root] = std::make_shared<const bom::AsPrinted>(bom::asPrinted(ctx.project, *d, root));
                       products[root] = std::move(*d);
                   }
               const bom::MassResult m = bom::massProperties(ctx.project, comp, bodies, products, printed);
               auto v3 = [](const Eigen::Vector3d& v) { return QVariantList{v.x(), v.y(), v.z()}; };
               QVariantList known, unknown;
               for (auto& k : m.known)
                   known.push_back(QVariantMap{{"what", QString::fromStdString(k.what)}, {"grams", k.grams},
                                               {"centre", v3(k.centre)}, {"source", QString::fromStdString(k.source)}});
               for (auto& u : m.unknown) unknown.push_back(QString::fromStdString(u));
               QVariantMap out{{"grams", m.grams}, {"known", known}, {"unknown", unknown}};
               out["centre"] = m.known.empty() ? QVariant() : QVariant(v3(m.centre));
               if (m.cables) out["cables_not_counted"] = true;
               return ctx.toJS(out);
           }});

    r.add({.name = "print_plan",
           .category = "bom",
           .readOnly = true,
           .args = {{"root", "string", "a product (a Component with will_generate_bom)", false}},
           .returns = "{ root, stale, reason?, bed, groups: [...], ungrouped: [...], problems: [...] }",
           .summary = "A product's print plan: groups of printed parts, what is not assigned yet, its problems [PLAN-*]",
           .description = "Returns the product's print plan: its groups (one 3MF each), the printed parts (fdm and "
                          "resin) each holds, the parts not fully assigned (ungrouped) and the plan's problems "
                          "(part_ungrouped, part_missing, part_larger_than_bed, part_spares). Change it with the "
                          "edit_print_plan tool; the user may change it in View > Print Plan at any time, so read "
                          "it before changing it. Kept apart from the design's history (undo does not change it).",
           .reply = "{ root, stale: the bill of materials is out of date (reason), bed: [x, y, z] mm, groups: [{ name, "
                    "settings, template, done, entries: [{ part, count, missing? }] }], ungrouped: [{ part, count }], "
                    "problems: [{ severity, code, message, hint }] }.",
           .errors = {"unknown Component", "not a product"},
           .guides = {"bom"},
           .setup = "set_will_generate_bom(\"Main\", true);",
           .example = "return print_plan(\"Main\").groups.length;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string root = argString(ctx, a, 0, "root");
               const Component& c = ctx.component(root);
               if (!c.willGenerateBom)
                   throw reject("not_a_product", "print_plan: " + q(root) + " is not a product",
                                "set_will_generate_bom(\"" + root + "\", true) makes it one", "bom");
               std::optional<bom::RootData> d;
               if (ctx.bomStore) d = ctx.bomStore->get(root);
               std::string reason;
               bool stale = !d || !d->snapshot;
               if (!stale) {
                   reason = bom::staleReason(*d->snapshot, bom::stalenessKeys(ctx.project, root));
                   stale = !reason.empty();
               }
               return ctx.toJS(bom::planToVariant(d ? &*d : nullptr, root, stale, reason));
           }});
}

} // namespace rc::api
