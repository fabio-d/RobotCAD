// [BOM-8] Reading bills of materials in scripts. Making one is the update_bom tool (not a script function:
// it is expensive, so it cannot be called in a loop).
#include "api/Bom.h"
#include "api/Common.h"
#include "api/Convert.h"
#include "api/Registry.h"

namespace rc::api {

void registerBomFunctions(Registry& r) {
    r.add({.name = "bom",
           .category = "bom",
           .readOnly = true,
           .args = {{"root", "string", "a product (a Component with will_generate_bom)", false}},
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
                    "volume? (mm3), size? ([x, y, z] mm, in the Component's frame), note? }], problems: [{ severity, "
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
               return ctx.toJS(bom::toVariant(s, root, !s || !reason.empty(), reason, d ? d->notes : none));
           }});
}

} // namespace rc::api
