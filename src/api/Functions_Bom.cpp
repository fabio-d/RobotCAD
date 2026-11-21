// [BOM-8] Reading bills of materials in scripts. Making one is the update_bom tool (not a script function:
// it is expensive, so it cannot be called in a loop).
#include "api/Bom.h"
#include "api/PrintExport.h"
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
