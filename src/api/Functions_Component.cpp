// Component functions: create, copy, delete, text, parameters, dimensions,
// layers, anchors, exposure, removal, outline, resolved values.
#include "api/Common.h"
#include "eval/Poses.h"
#include "api/References.h"
#include "eval/Anchors.h"
#include "eval/Validate.h"
#include "expr/Ast.h"
#include "expr/Units.h"
#include "geom/Build.h"
#include "io/ProjectIO.h"

#include <cmath>
#include <set>

namespace rc::api {

namespace {

std::string displayUnitFor(const eval::ComponentSystem& cs, const solver::Unknown& u) {
    if (u.role == solver::UnknownRole::Dimension)
        if (auto d = cs.component().dimension(u.path)) return d->unit;
    if (u.role == solver::UnknownRole::Placement && u.path.size() > 3 && u.path.compare(u.path.size() - 3, 2, ".q") == 0)
        return "";   // a unit quaternion component
    return u.angle ? "deg" : "mm";
}

double toUnit(double internal, const std::string& unit) {
    auto u = expr::parseUnitSpec(unit);
    return internal / (u ? u->factor : 1.0);
}

QVariantMap memberMap(const MemberBase& m) {
    QVariantMap v;
    v["name"] = QString::fromStdString(m.name);
    if (!m.doc.empty()) v["doc"] = QString::fromStdString(m.doc);
    if (!m.requires_.empty()) v["requires"] = QString::fromStdString(m.requires_);
    if (!m.notes.empty()) v["notes"] = toVariant(m.notes);
    return v;
}

std::string exposedAs(const Component& c, const std::string& kind, const std::string& member) {
    std::string s;
    for (auto& e : c.exposures)
        if (e.kind == kind && e.member == member) s += (s.empty() ? "" : ", ") + e.as;
    return s;
}

void requireMemberExists(script::CallContext& ctx, const Component& c, const std::string& kind, const std::string& name) {
    // A child instance's exposed member: "cyl.radius" [EXP-2].
    if (auto dot = name.find('.'); dot != std::string::npos) {
        std::string inst = name.substr(0, dot), rest = name.substr(dot + 1);
        if (const Instance* in = c.instance(inst)) {
            const Component* cc = ctx.project.component(in->component);
            if (!cc) throw reject("unknown_component", ctx.currentFunction + ": instance " + q(inst) + " refers to a missing Component", {}, "glossary");
            if (cc->exposure(kind, rest)) return;
            std::string m = ctx.currentFunction + ": instance " + q(inst) + " (" + in->component + ") exposes no " + kind + " " + q(rest);
            bool privateMember = (kind == "dimension" && cc->dimension(rest)) || (kind == "anchor" && cc->anchor(rest)) ||
                                 (kind == "layer" && cc->layer(rest));
            if (privateMember)
                m += "; it is private there: expose it in " + in->component + " first, or use expose_through to do "
                     "both levels in one call [EXP-6, EXP-8]";
            throw reject("private_member", m, {}, "exposure");
        }
        // A layer path naming an instance the script adds later: checked when the
        // script ends, by the build of the final validation ("a script is validated
        // as a whole at its end").
        if (kind == "layer" && ctx.editMode && !c.instance(inst)) return;
    }
    // The implicit origin frame and its planes and axes can be exposed too.
    static const std::set<std::string> implicitAnchors = {"origin",   "origin.xy", "origin.xz", "origin.yz",
                                                          "origin.x", "origin.y",  "origin.z"};
    bool ok = (kind == "dimension" && c.dimension(name)) || (kind == "anchor" && (c.anchor(name) || implicitAnchors.count(name))) ||
              (kind == "layer" && c.layer(name));
    if (!ok) {
        std::vector<std::string> names;
        if (kind == "dimension") for (auto& d : c.dimensions) names.push_back(d.name);
        if (kind == "anchor") for (auto& d : c.anchors) names.push_back(d.name);
        if (kind == "layer") for (auto& d : c.layers) names.push_back(d.name);
        std::string m = ctx.currentFunction + ": " + q(c.qualifiedName) + " has no " + kind + " " + q(name);
        auto sug = expr::suggestNames(name, names);
        if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
        throw reject("unknown_member", m, {}, "anchors");
    }
}

Impl exposeImpl(const std::string& kind) {
    return [kind](script::CallContext& ctx, const Args& a) {
        std::string comp = argString(ctx, a, 0, "component");
        std::string member = argString(ctx, a, 1, "member");
        QJSValue opts = argObject(ctx, a, 2, "options");
        Component& c = ctx.editComponent(comp);
        requireMemberExists(ctx, c, kind, member);
        Exposure e;
        e.kind = kind;
        e.member = member;
        e.as = field(opts, "as").value_or(member);
        if (e.as.find('.') != std::string::npos && member.rfind("origin.", 0) == 0)
            throw reject("invalid_name", ctx.currentFunction + ": give " + q(member) + " a public name with {as: ...}",
                         {}, "anchors");
        e.requires_ = field(opts, "requires").value_or("");
        if (!field(opts, "as") && member.find('.') != std::string::npos)
            throw reject("invalid_name",
                         ctx.currentFunction + ": " + q(member) + " is a child's member; give it a public name with {as: \"" +
                             member.substr(member.rfind('.') + 1) + "\"} (or a clearer one)",
                         {}, "anchors");
        requireIdentifier(ctx, e.as, "a public name");
        for (auto& x : c.exposures)
            if (x.kind == kind && x.as == e.as)
                throw reject("duplicate_name", ctx.currentFunction + ": " + q(comp) + " already exposes a " + kind + " as " + q(e.as),
                             "choose another public name", "anchors");
        c.exposures.push_back(e);
        c.sortMembers();
        return reply(ctx, {{"ok", true}, {"exposed_as", QString::fromStdString(e.as)}});
    };
}

} // namespace

namespace {
// [BOM-1] A supply method and process that go together.
void checkSupply(script::CallContext& ctx, const std::string& method, const std::optional<std::string>& process) {
    if (!isSupplyMethod(method))
        throw badArgument(ctx, "supply_method is \"purchased\", \"manufactured\" or \"none\", not " + q(method));
    if (method == "manufactured") {
        if (!process || process->empty())
            throw badArgument(ctx, "a manufactured Component needs manufacturing_process: \"fdm\", \"resin\", \"laser\", \"cnc\" or \"other\"");
        if (!isManufacturingProcess(*process))
            throw badArgument(ctx, "manufacturing_process is \"fdm\", \"resin\", \"laser\", \"cnc\" or \"other\", not " + q(*process));
    } else if (process && !process->empty()) {
        throw badArgument(ctx, "manufacturing_process is only for manufactured Components (this one is " + method + ")");
    }
}
} // namespace

void registerComponentFunctions(Registry& r) {
    r.add({.name = "create_component",
           .category = "components",
           .readOnly = false,
           .args = {{"name", "string", "qualified name, e.g. \"shapes::Cylinder\"; folders are created as needed", false},
                    {"doc", "string", "what it is; where its origin is and which way its axes point", false},
                    {"properties", "{ supply_method: string, manufacturing_process?: string, will_generate_bom?: boolean }",
                     "how it is obtained [BOM-1]: supply_method \"purchased\" (bought: a screw, a servo), \"manufactured\" "
                     "(made: then manufacturing_process \"fdm\", \"resin\", \"laser\", \"cnc\" or \"other\") or \"none\" "
                     "(an assembly or holder with no material bodies of its own); will_generate_bom: true for a product "
                     "(it gets a bill of materials and a print plan)", false}},
           .returns = "{ ok: true }",
           .summary = "Create an empty Component (a reusable definition, like a class)",
           .description = "Creates a new, empty Component. A Component is a definition, not a physical part: it may "
                          "hold geometry, other Components' instances, or both. Its doc must say where its origin is "
                          "and which way its axes point. Its properties say how it is obtained, for the bill of "
                          "materials [BOM-1]; set_supply_method and set_will_generate_bom change them later.",
           .reply = "{ ok: true }.",
           .errors = {"name already used", "invalid qualified name", "missing doc", "missing or invalid supply_method",
                      "manufacturing_process missing (manufactured) or given (purchased, none)"},
           .guides = {"glossary", "sketches", "bom"},
           .example = "create_component(\"shapes::Plate\", \"Flat plate. Origin at a bottom corner, Z up.\", "
                      "{supply_method: \"manufactured\", manufacturing_process: \"fdm\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string qn = argString(ctx, a, 0, "name");
               std::string doc = argString(ctx, a, 1, "doc");
               QJSValue props = argObject(ctx, a, 2, "properties", false);
               if (!isValidQualifiedName(qn))
                   throw reject("invalid_name", "create_component: " + q(qn) + " is not a valid qualified name", {}, "glossary");
               requireNotReserved(ctx, qn);
               if (ctx.project.elementExists(qn))
                   throw reject("duplicate_name", "create_component: an element named " + q(qn) + " already exists", {}, "glossary");
               requireDoc(ctx, doc, "a Component");
               const auto method = field(props, "supply_method");
               if (!method)
                   throw badArgument(ctx, "properties.supply_method is required: \"purchased\", \"manufactured\" "
                                          "(with manufacturing_process) or \"none\" (guide \"bom\")");
               checkSupply(ctx, *method, field(props, "manufacturing_process"));
               const bool bom = boolField(props, "will_generate_bom");
               Component& c = ctx.project.editComponent(qn);
               c.qualifiedName = qn;
               c.doc = doc;
               c.supplyMethod = *method;
               c.manufacturingProcess = field(props, "manufacturing_process").value_or("");
               c.willGenerateBom = bom;
               ctx.touched.insert(qn);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "set_supply_method",
           .category = "components",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"supply_method", "string", "\"purchased\", \"manufactured\" or \"none\"", false},
                    {"manufacturing_process", "string", "manufactured only: \"fdm\", \"resin\", \"laser\", \"cnc\" or \"other\"", true}},
           .returns = "{ ok: true }",
           .summary = "How a Component is obtained: bought, made (and how), or neither (an assembly) [BOM-1]",
           .description = "Sets the Component's supply method for the bill of materials [BOM-1]. \"purchased\": a "
                          "bought part (a screw, a servo); the BOM lists it and does not look inside. \"manufactured\": "
                          "made, by manufacturing_process (fdm and resin parts go to the print plan). \"none\": an "
                          "assembly or a holder with no material bodies of its own. A Component without one is a "
                          "problem in check_design and the Problems pane.",
           .reply = "{ ok: true }.",
           .errors = {"unknown Component", "invalid supply_method or manufacturing_process",
                      "manufacturing_process missing (manufactured) or given (purchased, none)",
                      "none for a Component with material layers"},
           .guides = {"bom"},
           .setup = "create_component(\"parts::Bracket\", \"A bracket. Origin at its base, Z up.\", {supply_method: \"none\"});",
           .example = "return set_supply_method(\"parts::Bracket\", \"manufactured\", \"fdm\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string method = argString(ctx, a, 1, "supply_method");
               auto process = optArgString(ctx, a, 2, "manufacturing_process");
               checkSupply(ctx, method, process);
               Component& c = ctx.editComponent(comp);
               if (method == "none")
                   for (auto& l : c.layers)
                       if (l.kind == "material")
                           throw reject("invalid_argument",
                                        "set_supply_method: " + q(comp) + " has the material layer " + q(l.name) +
                                            ", so it is purchased or manufactured, not none",
                                        "none is for assemblies and holders without material bodies of their own", "bom");
               c.supplyMethod = method;
               c.manufacturingProcess = process.value_or("");
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "set_mass",
           .category = "components",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"grams", "number", "its mass in grams (a datasheet's); 0 or null: unknown again", false},
                    {"options", "{ centre?: string }", "centre: an anchor at its centre of mass (a point or frame); default: the centre of its bodies' volume", true}},
           .returns = "{ ok: true }",
           .summary = "Declare a Component's mass (and centre of mass), for mass_properties [MASS-1]",
           .description = "A Component's mass is unknown until declared: nothing is guessed from a density [MASS-1]. Declare "
                          "it for purchased parts (servos, screws, boards: from their datasheet) and other parts that are not "
                          "printed. Printed parts (fdm, resin) get theirs from their print group's sliced G-code instead, so "
                          "they are refused here. The centre of mass is the centre of the Component's bodies' volume unless "
                          "`centre` names an anchor of it (a servo's motor side is heavier). A design edit: undoable, saved.",
           .reply = "{ ok: true }.",
           .errors = {"unknown Component", "a printed Component (its mass comes from its G-code)", "grams below 0",
                      "unknown anchor, or not a point or frame"},
           .guides = {"bom"},
           .setup = "create_component(\"parts::Servo\", \"A servo. Origin at its base, Z up.\", {supply_method: \"purchased\"});",
           .example = "return set_mass(\"parts::Servo\", 9);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               const double grams = a.size() > 1 && (a[1].isNull() || a[1].isUndefined()) ? 0 : argNumber(ctx, a, 1, "grams");
               QJSValue opts = argObject(ctx, a, 2, "options");
               const Component& cur = ctx.component(comp);
               if (cur.manufacturingProcess == "fdm" || cur.manufacturingProcess == "resin")
                   throw reject("invalid_argument", "set_mass: " + q(comp) + " is printed (" + cur.manufacturingProcess +
                                "): its mass comes from its print group's sliced G-code (infill and walls included)",
                                "slice its group in View > Print Plan; mass_properties then knows it", "bom");
               if (!(grams >= 0) || !std::isfinite(grams)) throw badArgument(ctx, "grams is 0 or more");
               std::string centre = field(opts, "centre").value_or("");
               if (!centre.empty()) {
                   const Anchor* an = cur.anchor(centre);
                   if (!an) throw reject("unknown_anchor", "set_mass: " + q(comp) + " has no anchor " + q(centre), {}, "anchors");
                   if (an->type != "point" && an->type != "frame")
                       throw badArgument(ctx, "the centre is a point or frame anchor; " + q(centre) + " is a " + an->type);
               }
               Component& c = ctx.editComponent(comp);
               c.mass = grams;
               c.massCentre = grams > 0 ? centre : std::string();
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "set_will_generate_bom",
           .category = "components",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"on", "boolean", "true: this Component is a product, with a bill of materials and a print plan", false}},
           .returns = "{ ok: true }",
           .summary = "Mark a Component as a product: it gets a bill of materials and a print plan [BOM-2]",
           .description = "A product (a BOM root) gets a bill of materials (update_bom, bom) and a print plan "
                          "(print_plan, edit_print_plan) [BOM-2]. Templates (Components with parameters) cannot be "
                          "products: make a Component that instances one with its arguments. Roots are "
                          "list_elements().filter(e => e.will_generate_bom).",
           .reply = "{ ok: true }.",
           .errors = {"unknown Component", "a template"},
           .guides = {"bom"},
           .example = "return set_will_generate_bom(\"Main\", true);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               if (a.size() < 2 || !a[1].isBool()) throw badArgument(ctx, "on is true or false");
               const bool on = a[1].toBool();
               Component& c = ctx.editComponent(comp);
               if (on && c.isTemplate())
                   throw reject("invalid_argument", "set_will_generate_bom: " + q(comp) + " is a template (it has parameters)",
                                "make a Component that instances it with its arguments, and mark that one", "bom");
               c.willGenerateBom = on;
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "set_print_face",
           .category = "components",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"layer", "string", "one of its material layers", false},
                    {"anchor", "string", "a faces anchor of the Component that finds one planar face; omit to go back to the default", true}},
           .returns = "{ ok: true }",
           .summary = "The face a printed part lies on the bed with [BOM-4]",
           .description = "For the print plan and 3MF export [BOM-4]: the parts of this layer are turned so that this "
                          "face lies on the bed. Name a faces anchor (declare_anchor with a faces query) that finds "
                          "one planar face. Without one, the largest planar face the part can stand on is used.",
           .reply = "{ ok: true }.",
           .errors = {"unknown Component or layer", "not a material layer", "not a faces anchor"},
           .guides = {"bom", "labels"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"plate\", \"material\", \"materials::PLA\", \"The plate\");",
           .example = "return set_print_face(\"Main\", \"plate\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string layer = argString(ctx, a, 1, "layer");
               std::string anchor = optArgString(ctx, a, 2, "anchor").value_or("");
               Component& c = ctx.editComponent(comp);
               Layer* l = nullptr;
               for (auto& x : c.layers)
                   if (x.name == layer) l = &x;
               if (!l) requireMemberExists(ctx, c, "layer", layer);
               if (l->kind != "material")
                   throw reject("invalid_argument", "set_print_face: " + q(layer) + " is a construction layer: nothing of it is printed",
                                {}, "bom");
               if (!anchor.empty()) {
                   const Anchor* an = c.anchor(anchor);
                   if (!an) requireMemberExists(ctx, c, "anchor", anchor);
                   if (an->type != "faces")
                       throw reject("invalid_argument", "set_print_face: " + q(anchor) + " is a " + an->type + " anchor, not a faces anchor",
                                    "declare_anchor(..., \"faces\", <a query that finds one planar face>, ...)", "labels");
               }
               l->printFace = anchor;
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "copy_component",
           .category = "components",
           .readOnly = false,
           .args = {{"from", "string", "qualified name of the Component to copy", false},
                    {"to", "string", "qualified name of the new Component", false}},
           .returns = "{ ok: true }",
           .summary = "Copy a Component under a new name (how variants are made)",
           .description = "Copies a Component definition and its resolved values. There is no version pinning; a "
                          "variant is a copy under a new name.",
           .reply = "{ ok: true }.",
           .errors = {"unknown Component", "name already used"},
           .guides = {"glossary"},
           .example = "copy_component(\"Main\", \"MainVariant\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string from = argString(ctx, a, 0, "from");
               std::string to = argString(ctx, a, 1, "to");
               Component copy = ctx.component(from);
               if (!isValidQualifiedName(to) || ctx.project.elementExists(to))
                   throw reject("duplicate_name", "copy_component: " + q(to) + " is not a free, valid qualified name", {}, "glossary");
               requireNotReserved(ctx, to);
               copy.qualifiedName = to;
               ctx.project.components[to] = std::make_shared<Component>(copy);
               ctx.project.editResolved(to) = ctx.project.resolvedFor(from);
               ctx.touched.insert(to);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "delete_component",
           .category = "components",
           .readOnly = false,
           .args = {{"name", "string", "qualified name of the Component", false}},
           .returns = "{ ok: true }",
           .summary = "Delete a Component",
           .description = "Deletes a Component and its resolved values. Refused while another Component has an "
                          "instance of it; the reply names those instances.",
           .reply = "{ ok: true }.",
           .errors = {"unknown Component", "still instantiated (the instances are named)"},
           .guides = {"glossary"},
           .setup = "create_component(\"Scratch\", \"Temporary test Component\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});",
           .example = "delete_component(\"Scratch\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string qn = argString(ctx, a, 0, "name");
               ctx.component(qn);
               std::vector<std::string> users;
               for (auto& [cn, c] : ctx.project.components) {
                   for (auto& in : c->instances)
                       if (in.component == qn) users.push_back(cn + "." + in.name);
                   for (auto& rt : c->routes)
                       if (rt.cable == qn) users.push_back(cn + "." + rt.name);   // [CAB-2]
               }
               if (!users.empty()) {
                   std::string list;
                   for (auto& u : users) list += (list.empty() ? "" : ", ") + q(u);
                   throw reject("still_referenced", "delete_component: " + q(qn) + " is still used by " + list,
                                "remove those instances first (in the same script if you like)", "glossary", users);
               }
               ctx.project.components.erase(qn);
               ctx.project.resolved.erase(qn);
               ctx.touched.insert(qn);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "get_component_text",
           .category = "components",
           .readOnly = true,
           .args = {{"name", "string", "qualified name of the Component", false}},
           .returns = "string",
           .summary = "The XML of a Component",
           .description = "Returns the Component's definition exactly as it is saved (design intent; resolved values "
                          "are in a separate sidecar file).",
           .reply = "the XML text.",
           .errors = {"unknown Component"},
           .guides = {"scripts"},
           .example = "return get_component_text(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               return QJSValue(QString::fromStdString(io::componentToXml(ctx.component(argString(ctx, a, 0, "name")))));
           }});

    r.add({.name = "apply_component_text",
           .category = "components",
           .readOnly = false,
           .args = {{"name", "string", "qualified name of the Component (created if it does not exist)", false},
                    {"xml", "string", "the whole definition, as get_component_text returns it", false}},
           .returns = "{ ok: true, design_dof: number }",
           .summary = "Replace a whole Component definition from XML (bulk route)",
           .description = "Replaces the whole definition in one call [SCR-12]: the efficient route for bulk geometry "
                          "such as many gear teeth. Stored resolved values are kept for unknowns that still exist. "
                          "Unlike add_constraint, constraints arriving this way are not offered as candidates: each "
                          "solves to the branch nearest its starting values. The final validation of the script "
                          "still rejects redundant constraints, non-convergence and invalid geometry.",
           .reply = "{ ok: true, design_dof: design DOF after solving }.",
           .errors = {"XML problems (file, line, element, reason)", "name in the XML differs from `name`"},
           .guides = {"scripts", "constraints"},
           .example = "apply_component_text(\"Main\", get_component_text(\"Main\"));",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string qn = argString(ctx, a, 0, "name");
               std::string xml = argString(ctx, a, 1, "xml");
               std::vector<Problem> problems;
               auto c = io::componentFromXml(xml, "(apply_component_text)", problems);
               if (!c) {
                   std::string m = "apply_component_text: the XML is invalid:";
                   for (auto& p : problems) m += "\n  line " + std::to_string(p.line) + ": " + p.message;
                   throw reject("invalid_xml", m, "start from get_component_text and change it", "scripts");
               }
               if (c->qualifiedName != qn)
                   throw reject("name_mismatch", "apply_component_text: the XML declares " + q(c->qualifiedName) + ", not " + q(qn),
                                {}, "scripts");
               // [BP-1] Blueprint images are not in the text: each keeps the image it had, by name.
               const Component* before = ctx.project.component(qn);
               for (auto& b : c->blueprints) {
                   const Blueprint* was = before ? before->blueprint(b.name) : nullptr;
                   if (!was || !was->bytes)
                       throw reject("invalid_argument",
                                    "apply_component_text: blueprint " + q(b.name) + " has no image; the text cannot "
                                    "add a blueprint, only keep or change one that exists",
                                    "add it with the add_blueprint tool (it reads the image file)", "blueprints");
                   b.bytes = was->bytes;
                   b.format = was->format;
                   b.pixelWidth = was->pixelWidth;
                   b.pixelHeight = was->pixelHeight;
               }
               ctx.project.components[qn] = std::make_shared<Component>(*c);
               ctx.touched.insert(qn);
               auto out = eval::resolveComponent(ctx.project, qn);
               return reply(ctx, {{"ok", true}, {"design_dof", out.dof.designDof}});
           }});

    r.add({.name = "declare_parameter",
           .category = "components",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "parameter name", false},
                    {"type", "\"number\" | \"boolean\" | \"enum\" | \"enum_set\"", "the parameter's type", false},
                    {"default", "string | number | boolean", "default: an expression over other parameters (numbers "
                                                             "need a unit, e.g. \"4mm\"), true/false, an enum value, "
                                                             "or a comma list for enum_set", false},
                    {"doc", "string", "what it controls", false},
                    {"options", "{ unit?: string, values?: string[], requires?: string }", "unit of a number; allowed "
                                                                                             "values of an enum", true}},
           .returns = "{ ok: true }",
           .summary = "Declare a parameter (a template value bound at instantiation)",
           .description = "A parameter is fixed before solving and flows down from the parent [PAR-*]. Anything that "
                          "changes structure (whether a member exists) must be a parameter. A parameter may depend "
                          "only on other parameters, never on a dimension [EVAL-2]. A Component with parameters is "
                          "a Template Component.",
           .reply = "{ ok: true }.",
           .errors = {"duplicate name", "default depends on a dimension", "unit mismatch", "unknown enum value"},
           .guides = {"expressions", "glossary"},
           .example = "declare_parameter(\"Main\", \"hole_count\", \"number\", \"4\", \"Number of mounting holes\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string type = argString(ctx, a, 2, "type");
               if (a.size() < 4) throw badArgument(ctx, "argument `default` is missing");
               std::string def = a[3].isBool() ? (a[3].toBool() ? "true" : "false")
                                               : a[3].isNumber() ? expr::formatNumber(a[3].toNumber())
                                                                 : a[3].toString().toStdString();
               std::string doc = argString(ctx, a, 4, "doc");
               QJSValue opts = argObject(ctx, a, 5, "options");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a parameter");
               requireUnique(ctx, c.parameters, name, "parameter", comp);
               if (c.dimension(name)) throw reject("duplicate_name", "declare_parameter: " + q(name) + " is already a dimension", {}, "glossary");
               requireDoc(ctx, doc, "a parameter");
               if (type != "number" && type != "boolean" && type != "enum" && type != "enum_set")
                   throw badArgument(ctx, "type must be number, boolean, enum or enum_set");
               Parameter p;
               p.name = name;
               p.type = type;
               p.defaultText = def;
               p.doc = doc;
               p.unit = field(opts, "unit").value_or("");
               p.values = stringListField(ctx, opts, "values");
               p.requires_ = field(opts, "requires").value_or("");
               if (!p.unit.empty() && !expr::parseUnitSpec(p.unit)) throw badArgument(ctx, "unknown unit " + q(p.unit));
               if ((type == "enum" || type == "enum_set") && p.values.empty())
                   throw badArgument(ctx, "an enum needs options.values");
               c.parameters.push_back(p);   // declaration order: Bolt<length, diameter> as declared
               eval::bindParameters(c);   // cheap check: rejects bad defaults now, at the right line [SCR-4]
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "declare_dimension",
           .category = "components",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "dimension name", false},
                    {"unit", "string", "\"mm\", \"deg\", \"mm^2\", ...", false},
                    {"default", "number", "required default value, in `unit` [DIM-1]", false},
                    {"doc", "string", "what it measures, from where to where", false},
                    {"options", "{ requires?: string }", "optional `requires` condition over parameters", true}},
           .returns = "{ ok: true }",
           .summary = "Declare a dimension (a value with a unit, determined by solving)",
           .description = "A dimension is an unknown of the solver with a required default, so the Component can be "
                          "evaluated and rendered at any time [DIM-2]. If nothing constrains it, it keeps its current "
                          "value and is reported as a design DOF [DIM-3].",
           .reply = "{ ok: true }.",
           .errors = {"duplicate name", "unknown unit", "missing doc"},
           .guides = {"constraints", "expressions"},
           .example = "declare_dimension(\"Main\", \"wall\", \"mm\", 2, \"Wall thickness of the enclosure\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string unit = argString(ctx, a, 2, "unit");
               double def = argNumber(ctx, a, 3, "default");
               std::string doc = argString(ctx, a, 4, "doc");
               QJSValue opts = argObject(ctx, a, 5, "options");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a dimension");
               requireUnique(ctx, c.dimensions, name, "dimension", comp);
               if (c.parameter(name)) throw reject("duplicate_name", "declare_dimension: " + q(name) + " is already a parameter", {}, "glossary");
               requireDoc(ctx, doc, "a dimension");
               auto u = expr::parseUnitSpec(unit);
               if (!u) throw badArgument(ctx, "unknown unit " + q(unit) + "; known: " + expr::knownUnitsText());
               Dimension d;
               d.name = name;
               d.unit = unit;
               d.defaultValue = def * u->factor;
               d.doc = doc;
               d.requires_ = field(opts, "requires").value_or("");
               insertSorted(c.dimensions, d);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "set_dimension_default",
           .category = "components",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "dimension name", false},
                    {"value", "number", "new default, in the dimension's unit", false}},
           .returns = "{ ok: true }",
           .summary = "Change a dimension's default (not its current value)",
           .description = "Changes the default, which is used when no resolved value is stored. It does not move the "
                          "current value of the dimension; use set_start_value to move a free dimension, or a "
                          "constraint to determine it.",
           .reply = "{ ok: true }.",
           .errors = {"unknown dimension"},
           .guides = {"constraints"},
           .setup = "declare_dimension(\"Main\", \"wall\", \"mm\", 2, \"Wall thickness\");",
           .example = "set_dimension_default(\"Main\", \"wall\", 2.5);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               double v = argNumber(ctx, a, 2, "value");
               Component& c = ctx.editComponent(comp);
               Dimension* d = c.dimension(name);
               if (!d) throw reject("unknown_member", "set_dimension_default: " + q(comp) + " has no dimension " + q(name), {}, "constraints");
               auto u = expr::parseUnitSpec(d->unit);
               d->defaultValue = v * (u ? u->factor : 1.0);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "set_start_value",
           .category = "constraints",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"path", "string", "a free unknown: a dimension name or a sketch value such as "
                                       "\"profile.tip.centre.x\" (get_resolved_values lists them)", false},
                    {"value", "number | string", "new value: dimensions in their unit, sketch lengths in mm, angles "
                                                 "in deg; or text with a unit such as \"12mm\"", false},
                    {"options", "{ candidate?: string }", "confirmation, if the move needs one", true}},
           .returns = "{ ok: true, design_dof: number }",
           .summary = "Move a free element, the model's equivalent of dragging",
           .description = "Moves a free dimension or sketch value and re-solves with it held, then stores the result "
                          "[START-4]. Only stored values change, never constraints. Use it to set the value of a "
                          "free dimension, to bring geometry near the intended branch before adding a constraint, or "
                          "to help a solve that did not converge. Determined values cannot be moved.",
           .reply = "{ ok: true, design_dof: design DOF afterwards }.",
           .errors = {"unknown path (with did-you-mean)", "the value is determined by constraints",
                      "no solution found", "proposal: the move flipped a loop or moved another free dimension"},
           .guides = {"constraints", "ambiguity"},
           .setup = "declare_dimension(\"Main\", \"wall\", \"mm\", 2, \"Wall thickness\");",
           .example = "return set_start_value(\"Main\", \"wall\", 3);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string path = argString(ctx, a, 1, "path");
               if (a.size() < 3) throw badArgument(ctx, "argument `value` is missing");
               QJSValue opts = argObject(ctx, a, 3, "options");
               const Component& c = ctx.component(comp);
               ctx.touched.insert(comp);
               std::string unit = "mm";
               if (auto d = c.dimension(path)) unit = d->unit;
               else if (path.find("angle") != std::string::npos) unit = "deg";
               double v = numberIn(ctx, a[2], unit, "value");
               eval::Choice ch;
               ch.candidate = field(opts, "candidate");
               auto out = eval::moveUnknown(ctx.project, comp, path, v, ch);
               return reply(ctx, {{"ok", true}, {"design_dof", out.dof.designDof}});
           }});

    r.add({.name = "declare_layer",
           .category = "layers",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "layer name", false},
                    {"kind", "\"material\" | \"construction\"", "material: real parts; construction: never in the "
                                                                "product", false},
                    {"material_or_options", "string | { role: \"operand\" | \"keep_out\" }",
                     "material layers: the material's qualified name; construction layers: { role }", false},
                    {"doc", "string", "what the layer holds", false},
                    {"options", "{ merge?: string[], requires?: string }",
                     "merge: instances' exposed layers whose bodies join this layer and fuse with it (\"cyl.solid\")", true}},
           .returns = "{ ok: true }",
           .summary = "Declare a material or construction layer",
           .description = "A layer is a named set of bodies in a Component [LAY-*]. Geometry added to the same layer "
                          "fuses; different layers never fuse. A material layer's bodies are parts made of its "
                          "material. A construction layer holds operands (for modifiers) or keep-out volumes (that "
                          "must stay empty; check_design tests them), and never appears in the product. Bodies of "
                          "different instances never fuse on their own, even of one material: list them in `merge` "
                          "to make one body (same material only; bodies that touch only along a line or point, or "
                          "nearly touch, are rejected).",
           .reply = "{ ok: true }.",
           .errors = {"duplicate name", "unknown material", "invalid kind or role"},
           .guides = {"layers"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA filament\");",
           .example = "declare_layer(\"Main\", \"body\", \"material\", \"materials::PLA\", \"The printed body\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string kind = argString(ctx, a, 2, "kind");
               std::string doc = argString(ctx, a, 4, "doc");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a layer");
               requireUnique(ctx, c.layers, name, "layer", comp);
               requireDoc(ctx, doc, "a layer");
               Layer l;
               l.name = name;
               l.kind = kind;
               l.doc = doc;
               if (kind == "material") {
                   l.material = argString(ctx, a, 3, "material");
                   if (!ctx.project.material(l.material)) {
                       std::vector<std::string> names;
                       for (auto& [k, m] : ctx.project.materials) names.push_back(k);
                       std::string m = "declare_layer: there is no material " + q(l.material);
                       auto sug = expr::suggestNames(l.material, names);
                       if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
                       throw reject("unknown_material", m, "create it with create_material", "layers");
                   }
               } else if (kind == "construction") {
                   QJSValue o = argObject(ctx, a, 3, "options", false);
                   l.role = field(o, "role").value_or("");
                   if (l.role != "operand" && l.role != "keep_out")
                       throw badArgument(ctx, "a construction layer needs { role: \"operand\" } or { role: \"keep_out\" }");
               } else throw badArgument(ctx, "kind must be \"material\" or \"construction\"");
               QJSValue more = argObject(ctx, a, 5, "options");
               l.merge = stringListField(ctx, more, "merge");
               for (auto& path : l.merge) requireMemberExists(ctx, c, "layer", path);
               if (auto r2 = field(more, "requires")) l.requires_ = *r2;
               insertSorted(c.layers, l);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "add_modifier",
           .category = "layers",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "modifier name: what it makes (\"hollow\", \"screw_holes\")", false},
                    {"op", "\"cut\" | \"intersect\"", "cut removes the operand from the targets; intersect keeps only what is inside it", false},
                    {"operand", "string", "a layer: own (\"cavity\") or an instance's exposed one (\"servo.screw_clearance\")", false},
                    {"targets", "string[]", "layers to change: own or instances' exposed ones (\"plate.body\")", false},
                    {"doc", "string", "what it is for", false},
                    {"options", "{ requires?: string, before?: string, after?: string, replace?: boolean }",
                     "optional condition; before / after: another feature or modifier, to place this step there in "
                     "the build order (default: at the end); replace: true changes the existing modifier of that "
                     "name in place (its op, operand, targets, doc), keeping its place in the build order", true}},
           .returns = "{ ok: true }",
           .summary = "Cut (or intersect) target layers with an operand layer",
           .description = "A modifier is a step in the build order shared with features [BLD-1, MOD-3]: it cuts what the "
                          "targets hold at that step, after instances and layer merges; features added later are not "
                          "cut (so bosses added after a cavity cut stand). The operand is usually a construction layer, often from a child instance "
                          "(a servo's screw clearance): holes then line up by construction (the \"several outputs\" "
                          "pattern, guide \"layers\"). The material of what remains does not change [MOD-2]. A "
                          "target in a child instance changes that instance only; the same Component used elsewhere "
                          "is untouched [MOD-5]. An operand made with extent \"through\" has no length: the engine "
                          "sizes it to pass right through the targets [MOD-4]; never make operands longer \"to be "
                          "safe\". Layers deep in a child must be exposed up to this level [MOD-8]. To change a modifier (add a "
                          "target, say), call add_modifier again with the same name, the whole new definition and "
                          "{replace: true}: it keeps its place in the build order.",
           .reply = "{ ok: true }. The cut is built when the script ends; problems (a cut that misses, a sliver, a "
                    "kernel failure) are named then.",
           .errors = {"duplicate name", "unknown or private layer", "invalid op", "missing doc"},
           .guides = {"layers"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"walls\", \"material\", \"materials::PLA\", \"The block\");\n"
                    "declare_layer(\"Main\", \"bore\", \"construction\", {role: \"operand\"}, \"Volume of the bore\");\n"
                    "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
                    "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 10, layer: \"walls\"}));\n"
                    "add_sketch_entity(\"Main\", \"base\", circle(\"bore_outline\", {radius: 5}));\n"
                    "add_feature(\"Main\", extrude(\"bore_volume\", {sketch: \"base\", profile: [\"bore_outline\"], extent: \"through\", layer: \"bore\"}));",
           .example = "add_modifier(\"Main\", \"bore_hole\", \"cut\", \"bore\", [\"walls\"], \"The through hole\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string op = argString(ctx, a, 2, "op");
               std::string operand = argString(ctx, a, 3, "operand");
               if (a.size() < 5 || !isArrayLike(a[4])) throw badArgument(ctx, "targets must be an array of layer names");
               std::vector<std::string> targets;
               for (quint32 i = 0; i < quint32(a[4].property("length").toInt()); ++i)
                   targets.push_back(a[4].property(i).toString().toStdString());
               std::string doc = argString(ctx, a, 5, "doc");
               QJSValue opts = argObject(ctx, a, 6, "options");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a modifier");
               // {replace: true} [BLD-1]: the modifier of that name changes in place, keeping its step and notes.
               const bool replace = boolField(opts, "replace");
               int oldIndex = -1;
               for (size_t i = 0; i < c.modifiers.size(); ++i)
                   if (c.modifiers[i].name == name) oldIndex = int(i);
               if (replace && oldIndex < 0)
                   throw reject("unknown_member", "add_modifier: " + q(comp) + " has no modifier " + q(name) + " to replace",
                                "without `replace` it is added as a new modifier", "layers");
               if (!replace && oldIndex >= 0)
                   throw reject("duplicate_name", "add_modifier: " + q(comp) + " already has a modifier " + q(name),
                                "to change it in place, keeping its place in the build order: add_modifier(..., "
                                "{replace: true})", "layers");
               requireDoc(ctx, doc, "a modifier");
               if (op != "cut" && op != "intersect") throw badArgument(ctx, "op must be \"cut\" or \"intersect\"");
               if (targets.empty()) throw badArgument(ctx, "a modifier needs at least one target layer");
               requireMemberExists(ctx, c, "layer", operand);
               for (auto& t : targets) {
                   requireMemberExists(ctx, c, "layer", t);
                   if (t == operand) throw badArgument(ctx, "the operand cannot also be a target");
               }
               Modifier m;
               m.name = name;
               m.op = op;
               m.operand = operand;
               m.targets = targets;
               m.doc = doc;
               m.requires_ = field(opts, "requires").value_or("");
               if (replace) {
                   Modifier& old = c.modifiers[size_t(oldIndex)];
                   m.notes = old.notes;
                   if (!field(opts, "requires")) m.requires_ = old.requires_;
                   const bool moved = field(opts, "before") || field(opts, "after");
                   m.step = moved ? placeStep(ctx, c, opts, name) : old.step;
                   old = m;
                   return reply(ctx, {{"ok", true}, {"replaced", true}});
               }
               m.step = placeStep(ctx, c, opts);
               c.modifiers.push_back(m);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "move_operation",
           .category = "features",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "a feature or modifier", false},
                    {"position", "{ before: string } | { after: string }", "another feature or modifier", false}},
           .returns = "{ ok: true, order: string[] }",
           .summary = "Move a feature or modifier to another place in the build order",
           .description = "Features and modifiers are built in one order [BLD-1]; each works on the geometry left by "
                          "the steps before it. This moves one step without removing and re-adding it (removing would "
                          "also remove what refers to it). Query anchors a fillet uses are evaluated at the fillet's new "
                          "place.",
           .reply = "{ ok: true, order: the feature and modifier names in build order }.",
           .errors = {"unknown feature or modifier (the order is listed)", "both before and after"},
           .guides = {"layers"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"walls\", \"material\", \"materials::PLA\", \"The block\");\n"
                    "declare_layer(\"Main\", \"bore\", \"construction\", {role: \"operand\"}, \"Volume of the bore\");\n"
                    "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
                    "add_sketch_entity(\"Main\", \"base\", circle(\"bore_outline\", {radius: 5}));\n"
                    "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 10, layer: \"walls\"}));\n"
                    "add_feature(\"Main\", extrude(\"bore_volume\", {sketch: \"base\", profile: [\"bore_outline\"], extent: \"through\", layer: \"bore\"}));\n"
                    "add_modifier(\"Main\", \"bore_hole\", \"cut\", \"bore\", [\"walls\"], \"The through hole\");",
           .example = "return move_operation(\"Main\", \"bore_volume\", {before: \"block\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               QJSValue pos = argObject(ctx, a, 2, "position", false);
               Component& c = ctx.editComponent(comp);
               int* mine = nullptr;
               for (auto& f : c.features)
                   if (f.name == name) mine = &f.step;
               for (auto& m : c.modifiers)
                   if (m.name == name) {
                       if (mine) throw badArgument(ctx, q(name) + " names both a feature and a modifier; rename one first");
                       mine = &m.step;
                   }
               if (!mine) throw reject("unknown_member", "move_operation: " + q(comp) + " has no feature or modifier " + q(name), {}, "layers");
               if (!field(pos, "before") && !field(pos, "after")) throw badArgument(ctx, "position is {before: name} or {after: name}");
               *mine = placeStep(ctx, c, pos, name);
               std::vector<std::pair<int, std::string>> order;
               for (auto& f : c.features) order.push_back({f.step, f.name});
               for (auto& m : c.modifiers) order.push_back({m.step, m.name});
               std::sort(order.begin(), order.end());
               QVariantList names;
               for (auto& o : order) names.push_back(QString::fromStdString(o.second));
               return reply(ctx, {{"ok", true}, {"order", names}});
           }});

    r.add({.name = "set_mesh_tolerance",
           .category = "layers",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"tolerance", "number", "mm: how far the mesh may be from the true surface; 0 = back to the default", false},
                    {"options", "{ layer?: string }", "only this layer's bodies (default: the whole Component)", true}},
           .returns = "{ ok: true, tolerance, layer? }",
           .summary = "How finely a Component's (or one layer's) bodies are meshed for views and export",
           .description = "Views, render_view and export_mesh show bodies as triangle meshes; the tolerance is how far a "
                          "mesh may be from the true surface [MESH-1]. The default, 0.05 mm, suits SMALL parts only "
                          "(a few cm to a few dm). A big body at that tolerance needs millions of triangles: minutes "
                          "of meshing and gigabytes of memory, for detail no screen shows. So a body with a curved "
                          "face more than 20000 times its tolerance across is refused when the script ends [MESH-2], "
                          "and the error says which tolerance to set (flat faces mesh to a few triangles at any size). Set one for the Component, or for one layer (a car "
                          "body coarse, its badge fine). It applies to the Component's own bodies; each instance's "
                          "bodies use their own Component's. Geometry, measurements and checks are exact and never "
                          "use the mesh.",
           .reply = "{ ok: true, tolerance (mm, the value now in effect), layer? }.",
           .errors = {"unknown layer", "tolerance below 0 or above 10 mm"},
           .guides = {"views"},
           .example = "return set_mesh_tolerance(\"Main\", 0.5);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               double t = argNumber(ctx, a, 1, "tolerance");
               QJSValue opts = argObject(ctx, a, 2, "options");
               if (t < 0 || t > 10)
                   throw badArgument(ctx, "the tolerance is in mm, from 0 (the default, " +
                                              expr::formatNumber(geom::kDefaultMeshTolerance) + " mm) to 10");
               Component& c = ctx.editComponent(comp);
               std::string layer = field(opts, "layer").value_or("");
               QVariantMap m{{"ok", true}};
               if (!layer.empty()) {
                   Layer* l = nullptr;
                   for (auto& x : c.layers)
                       if (x.name == layer) l = &x;
                   if (!l) requireMemberExists(ctx, c, "layer", layer);
                   l->meshTolerance = t;
                   m["layer"] = QString::fromStdString(layer);
                   m["tolerance"] = t > 0 ? t : (c.meshTolerance > 0 ? c.meshTolerance : geom::kDefaultMeshTolerance);
               } else {
                   c.meshTolerance = t;
                   m["tolerance"] = t > 0 ? t : geom::kDefaultMeshTolerance;
               }
               return reply(ctx, m);
           }});

    r.add({.name = "set_material",
           .category = "layers",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"layer", "string", "a material layer", false},
                    {"material", "string", "qualified name of a material", false}},
           .returns = "{ ok: true }",
           .summary = "Change the material of a material layer",
           .description = "Changes which material a material layer refers to.",
           .reply = "{ ok: true }.",
           .errors = {"unknown layer or material", "construction layers have no material"},
           .guides = {"layers"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\ncreate_material(\"materials::ABS\", \"#404040\", \"ABS\");\n"
                    "declare_layer(\"Main\", \"body\", \"material\", \"materials::PLA\", \"The printed body\");",
           .example = "set_material(\"Main\", \"body\", \"materials::ABS\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string layer = argString(ctx, a, 1, "layer");
               std::string mat = argString(ctx, a, 2, "material");
               Component& c = ctx.editComponent(comp);
               Layer* l = nullptr;
               for (auto& x : c.layers)
                   if (x.name == layer) l = &x;
               if (!l) throw reject("unknown_member", "set_material: " + q(comp) + " has no layer " + q(layer), {}, "layers");
               if (l->kind != "material") throw reject("not_material_layer", "set_material: " + q(layer) + " is a construction layer", {}, "layers");
               if (!ctx.project.material(mat)) throw reject("unknown_material", "set_material: there is no material " + q(mat), {}, "layers");
               l->material = mat;
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "analytic",
           .category = "anchors",
           .readOnly = true,
           .args = {{"definition", "string", "an anchor expression (guide \"anchors\"), e.g. \"offset(origin.xy, wall)\"", false}},
           .returns = "{ analytic: string }",
           .summary = "Build an analytic anchor definition for declare_anchor",
           .description = "Wraps an anchor expression. Analytic anchors are computed from dimensions and sketch "
                          "entities, never from the built solid, so they survive when faces fuse away [ANC-2].",
           .reply = "{ analytic: the definition text }.",
           .errors = {},
           .guides = {"anchors"},
           .example = "return analytic(\"translate(origin, 0mm, 0mm, 10mm)\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               return reply(ctx, {{"analytic", QString::fromStdString(argString(ctx, a, 0, "definition"))}});
           }});

    r.add({.name = "declare_anchor",
           .category = "anchors",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "anchor name: say what and where (\"top_frame\", \"mount_hole_a_axis\")", false},
                    {"type", "\"point\" | \"axis\" | \"plane\" | \"frame\" | \"surface\"", "the anchor's type (surface: cylinder(...) or sphere(...), for mate_tangent)", false},
                    {"definition", "string | { analytic: string }", "anchor expression (guide \"anchors\")", false},
                    {"doc", "string", "what it is for, which way it points", false},
                    {"options", "{ requires?: string, replace?: boolean }",
                     "optional `requires` condition; replace: change the existing anchor of that name in place (same type), "
                     "keeping its exposure and everything that refers to it", true}},
           .returns = "{ ok: true, origin: number[3], direction?: number[3] }",
           .summary = "Declare a named geometric reference (anchor)",
           .description = "An anchor is a named point, axis, plane or frame used for referencing [ANC-*]. It is NOT a "
                          "Bezier control point. Components that should be attachable expose frames. "
                          "A Component with rotational symmetry must expose a frame or reference direction, not only "
                          "its axis [ANC-7]. To move or turn an anchor, declare it again with {replace: true}: "
                          "it keeps its name, type and exposure, so mates, routes and exposures on it follow.",
           .reply = "{ ok: true, origin: [x, y, z] in mm, direction: the axis direction or plane normal (axes and "
                    "planes only) } at the current values, with replaced: true when it replaced an anchor.",
           .errors = {"duplicate name", "unknown anchor in the definition (did you mean)", "definition gives a "
                                                                                           "different type",
                       "replace: no anchor of that name, or a different type"},
           .guides = {"anchors"},
           .setup = "declare_dimension(\"Main\", \"height\", \"mm\", 20, \"Height of the body\");",
           .example = "return declare_anchor(\"Main\", \"top_frame\", \"frame\", analytic(\"translate(origin, 0mm, 0mm, height)\"),\n"
                      "                      \"Centre of the top face, Z up, X is the reference direction\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string type = argString(ctx, a, 2, "type");
               if (a.size() < 4) throw badArgument(ctx, "argument `definition` is missing");
               std::string def = a[3].isString() ? a[3].toString().toStdString() : field(a[3], "analytic").value_or("");
               if (def.empty()) throw badArgument(ctx, "`definition` must be a string or analytic(\"...\")");
               std::string doc = argString(ctx, a, 4, "doc");
               QJSValue opts = argObject(ctx, a, 5, "options");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "an anchor");
               const bool replace = boolField(opts, "replace");
               Anchor* old = nullptr;
               for (auto& an : c.anchors)
                   if (an.name == name) old = &an;
               if (replace) {
                   if (!old)
                       throw reject("unknown_member", "declare_anchor: " + q(comp) + " has no anchor " + q(name) + " to replace",
                                    "without `replace` it is declared as a new anchor", "anchors");
                   if (old->type != type)
                       throw reject("invalid_argument", "declare_anchor: anchor " + q(name) + " is a " + old->type + "; replace keeps the type (" +
                                        type + " given)",
                                    "remove it (unexpose it first) and declare it anew to change its type", "anchors");
               } else if (old)
                   throw reject("duplicate_name", "declare_anchor: " + q(comp) + " already has an anchor " + q(name),
                                "pass {replace: true} to change it in place (it keeps its exposure), or choose another name", "anchors");
               requireDoc(ctx, doc, "an anchor");
               if (type == "curve")
                   throw reject("not_implemented", "declare_anchor: curve anchors arrive with path sweeps (milestone 4)", {}, "anchors");
               if (type != "point" && type != "axis" && type != "plane" && type != "frame" && type != "surface")
                   throw badArgument(ctx, "type must be point, axis, plane, frame or surface");
               Anchor an;
               an.name = name;
               an.type = type;
               an.definition = def;
               an.doc = doc;
               an.requires_ = field(opts, "requires").value_or("");
               if (old) *old = an;   // [ANC-8] in place: its exposure and everything that names it stay
               else insertSorted(c.anchors, an);
               eval::ComponentSystem cs(ctx.project, *ctx.project.component(comp), ctx.project.resolvedFor(comp));
               eval::AnchorEvaluator ae(cs);
               auto pl = ae.anchor(name);
               QVariantMap m{{"ok", true}, {"origin", QVariantList{pl.origin.x(), pl.origin.y(), pl.origin.z()}}};
               if (type == "axis" || type == "plane") m["direction"] = QVariantList{pl.z.x(), pl.z.y(), pl.z.z()};
               if (old) m["replaced"] = true;
               return reply(ctx, m);
           }});

    r.add({.name = "list_anchors",
           .category = "anchors",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ names?: string[] }", "only these anchors (default: all)", true}},
           .returns = "{ name, type, definition, doc, origin, x?, y?, z? }[]",
           .summary = "Anchors of a Component, evaluated at the current values",
           .description = "Lists the declared anchors with their definitions and current placement. The implicit "
                          "`origin` frame and its planes (origin.xy, origin.xz, origin.yz) and axes (origin.x, "
                          "origin.y, origin.z) always exist and are not listed. Query anchors (types faces and edges) "
                          "list what they find on the built geometry instead of a placement.",
           .reply = "array of { name, type, definition, doc, mirrored?: true for a mirrored (left-handed) frame, origin: [x,y,z] mm, x, y, z: unit vectors of the frame "
                    "(for an axis z is the direction, for a plane z is the normal) }.",
           .errors = {"unknown Component", "an anchor that cannot be evaluated (named)"},
           .guides = {"anchors"},
           .example = "return list_anchors(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               const Component& c = ctx.component(comp);
               QJSValue opts = argObject(ctx, a, 1, "options");
               std::set<std::string> only;
               if (!opts.isUndefined() && !opts.property("names").isUndefined())
                   for (auto& n : stringListField(ctx, opts, "names")) {
                       if (!c.anchor(n))
                           throw reject("unknown_anchor", "list_anchors: " + q(comp) + " has no anchor " + q(n), {}, "anchors");
                       only.insert(n);
                   }
               eval::ComponentSystem cs(ctx.project, c, ctx.project.resolvedFor(comp));
               eval::AnchorEvaluator ae(cs);
               QVariantList out;
               auto vec = [](const Eigen::Vector3d& v) { return QVariantList{v.x(), v.y(), v.z()}; };
               std::optional<geom::BuildResult> built;
               for (auto& an : c.anchors) {
                   if (!only.empty() && !only.count(an.name)) continue;
                   QVariantMap m = memberMap(an);
                   m["type"] = QString::fromStdString(an.type);
                   m["definition"] = QString::fromStdString(an.definition);
                   if (an.type == "faces" || an.type == "edges") {
                       // Query anchors: what they find on the built geometry now.
                       if (!built) {
                           geom::BuildOptions bo;
                           bo.tessellate = false;
                           built = geom::build(ctx.project, cs, bo);
                       }
                       try {
                           auto s = queryAnchorSummary(ctx, comp, an.name, *built);
                           for (auto it = s.begin(); it != s.end(); ++it) m[it.key()] = it.value();
                       } catch (const Rejection& r) {
                           m["problem"] = QString::fromStdString(r.problem.message);
                       }
                       out.push_back(m);
                       continue;
                   }
                   auto pl = ae.anchor(an.name);
                   m["origin"] = vec(pl.origin);
                   if (an.type != "point") {
                       m["x"] = vec(pl.x);
                       m["y"] = vec(pl.y);
                       m["z"] = vec(pl.z);
                   }
                   if (pl.mirrored) m["mirrored"] = true;   // [MIR-2] a left-handed frame, reported as such
                   auto ex = exposedAs(c, "anchor", an.name);
                   if (!ex.empty()) m["exposed_as"] = QString::fromStdString(ex);
                   out.push_back(m);
               }
               return ctx.toJS(out);
           }});

    r.add({.name = "expose_dimension",
           .category = "exposure",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"member", "string", "the dimension to make public: own (\"radius\") or a child's exposed one (\"cyl.radius\")", false},
                    {"options", "{ as?: string, requires?: string }", "public name (default: the same name)", true}},
           .returns = "{ ok: true, exposed_as: string }",
           .summary = "Make a dimension public to parents (optionally renamed)",
           .description = "Nothing is public unless exposed [EXP-1]. A parent can constrain only exposed members. "
                          "Exposure may rename, is selective, and the same member may be exposed several times "
                          "[EXP-3..5]. A child instance's exposed member is written \"instance.member\" [EXP-2].",
           .reply = "{ ok: true, exposed_as: the public name }.",
           .errors = {"unknown dimension", "public name already used"},
           .guides = {"anchors", "glossary"},
           .setup = "declare_dimension(\"Main\", \"radius\", \"mm\", 10, \"Radius of the section\");",
           .example = "expose_dimension(\"Main\", \"radius\");",
           .impl = exposeImpl("dimension")});

    r.add({.name = "expose_anchor",
           .category = "exposure",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"member", "string", "the anchor to make public: own (\"base_frame\") or a child's exposed one (\"cyl.top_frame\")", false},
                    {"options", "{ as?: string, requires?: string }", "public name (default: the same name)", true}},
           .returns = "{ ok: true, exposed_as: string }",
           .summary = "Make an anchor public to parents (optionally renamed)",
           .description = "Exposes an anchor so that parents can mate to it. The simplest rigid attachment is one "
                          "fixed mate between two exposed frames [MATE-1]. Of two coincident child anchors, expose one "
                          "and drop the other [EXP-4]. The implicit `origin` frame (and origin.xy, origin.z, ...) can be "
                          "exposed directly, e.g. expose_anchor(C, \"origin\", {as: \"mount_frame\"}).",
           .reply = "{ ok: true, exposed_as: the public name }.",
           .errors = {"unknown anchor", "public name already used"},
           .guides = {"anchors"},
           .setup = "declare_anchor(\"Main\", \"base_frame\", \"frame\", \"origin\", \"Bottom centre, Z up\");",
           .example = "expose_anchor(\"Main\", \"base_frame\", {as: \"mount_frame\"});",
           .impl = exposeImpl("anchor")});

    r.add({.name = "expose_layer",
           .category = "exposure",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"member", "string", "the layer to make public", false},
                    {"options", "{ as?: string, requires?: string }", "public name (default: the same name)", true}},
           .returns = "{ ok: true, exposed_as: string }",
           .summary = "Make a layer public to parents (one Component, several outputs)",
           .description = "Exposing a construction layer lets a parent reuse it, e.g. to cut matching holes: the "
                          "\"several outputs\" pattern (guide \"layers\").",
           .reply = "{ ok: true, exposed_as: the public name }.",
           .errors = {"unknown layer", "public name already used"},
           .guides = {"layers"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"body\", \"material\", \"materials::PLA\", \"The printed body\");",
           .example = "expose_layer(\"Main\", \"body\");",
           .impl = exposeImpl("layer")});

    r.add({.name = "unexpose",
           .category = "exposure",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"kind", "\"dimension\" | \"anchor\" | \"layer\" | \"joint\"", "kind of exposure; may be left out when only one exposure has that public name", false},
                    {"public_name", "string", "the name it is exposed as", true}},
           .returns = "{ ok: true, kind: string }",
           .summary = "Remove an exposure",
           .description = "Makes a member private again (under that public name). unexpose(C, \"radius\") works when "
                          "only one kind is exposed as `radius`; otherwise name the kind: unexpose(C, \"anchor\", \"radius\").",
           .reply = "{ ok: true }.",
           .errors = {"no such exposure"},
           .guides = {"anchors"},
           .setup = "declare_dimension(\"Main\", \"radius\", \"mm\", 10, \"Radius\");\nexpose_dimension(\"Main\", \"radius\");",
           .example = "unexpose(\"Main\", \"dimension\", \"radius\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string kind, as;
               if (a.size() < 3 || a[2].isUndefined()) {
                   as = argString(ctx, a, 1, "public_name");   // unexpose(C, name): the kind follows from the name
               } else {
                   kind = argString(ctx, a, 1, "kind");
                   as = argString(ctx, a, 2, "public_name");
               }
               Component& c = ctx.editComponent(comp);
               if (kind.empty()) {
                   std::vector<std::string> kinds;
                   for (auto& e : c.exposures)
                       if (e.as == as) kinds.push_back(e.kind);
                   if (kinds.size() > 1) {
                       std::string list;
                       for (auto& k : kinds) list += (list.empty() ? "" : ", ") + k;
                       throw reject("ambiguous_exposure", "unexpose: " + q(comp) + " exposes several things as " + q(as) + " (" + list + ")",
                                    "name the kind: unexpose(\"" + comp + "\", \"" + kinds[0] + "\", \"" + as + "\")", "anchors");
                   }
                   if (kinds.size() == 1) kind = kinds[0];
                   else kind = "member";
               }
               auto it = std::find_if(c.exposures.begin(), c.exposures.end(), [&](auto& e) { return e.kind == kind && e.as == as; });
               if (it == c.exposures.end())
                   throw reject("unknown_member", "unexpose: " + q(comp) + " does not expose a " + kind + " as " + q(as), {}, "anchors");
               c.exposures.erase(it);
               return reply(ctx, {{"ok", true}, {"kind", QString::fromStdString(kind)}});
           }});

    r.add({.name = "remove_member",
           .category = "components",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"kind", "string", "parameter, dimension, anchor, layer, sketch, entity, instance, feature, modifier, constraint, check, joint, pose, blueprint or route", false},
                    {"name", "string", "the member; for an entity write \"sketch.entity\"", false}},
           .returns = "{ ok: true }",
           .summary = "Remove a member (refused if anything still refers to it when the script ends)",
           .description = "Removes one member. Anything that is referenced must exist [REF-1], so removal is refused "
                          "while other members refer to it. The references are checked when the script ends, so "
                          "several members can be removed in one script in any order; anything still referring to "
                          "a removed member then is named. Removing a "
                          "sketch removes its entities and constraints. Removing an entity removes the sketch's "
                          "constraints on it (coincident, distance, tangent... that name it), and the reply lists them: "
                          "re-add the ones you still need for the entities that stay.",
           .reply = "{ ok: true }; for an entity, removed_constraints: the sketch constraints that went with it.",
           .errors = {"unknown member", "still referenced at the end of the script (the referrers are named)"},
           .guides = {"constraints", "scripts"},
           .setup = "declare_dimension(\"Main\", \"spare\", \"mm\", 1, \"Unused\");",
           .example = "remove_member(\"Main\", \"dimension\", \"spare\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string kind = argString(ctx, a, 1, "kind");
               std::string name = argString(ctx, a, 2, "name");
               Component& c = ctx.editComponent(comp);
               std::string sketch;
               if (kind == "entity") {
                   auto dot = name.find('.');
                   if (dot == std::string::npos) throw badArgument(ctx, "write an entity as \"sketch.entity\"");
                   sketch = name.substr(0, dot);
                   name = name.substr(dot + 1);
               }
               // The sketch's own constraints on a removed entity go with it: they mean nothing without it.
               std::vector<std::string> removedConstraints;
               if (kind == "entity")
                   if (Sketch* sk = c.sketch(sketch); sk && sk->entity(name)) {
                       auto on = [&](const Constraint& k) {
                           return std::any_of(k.refs.begin(), k.refs.end(), [&](const std::string& r) {
                               return r == name || r.rfind(name + ".", 0) == 0;
                           });
                       };
                       for (auto& k : sk->constraints)
                           if (on(k)) removedConstraints.push_back(k.name);
                       sk->constraints.erase(std::remove_if(sk->constraints.begin(), sk->constraints.end(), on),
                                             sk->constraints.end());
                   }
               // [SCR-4] References are checked when the script ends, so members can be removed in any order:
               // what still refers to this one then must have been removed or changed too.
               if (!referrers(c, kind, name, sketch).empty()) {
                   std::string call = "remove_member(" + q(comp) + ", " + q(kind) + ", " +
                                      q(sketch.empty() ? name : sketch + "." + name) + ")";
                   ctx.endChecks.push_back([comp, kind, name, sketch, call](const Project& p) -> std::optional<Problem> {
                       const Component* cc = p.component(comp);
                       if (!cc) return std::nullopt;   // the Component itself went
                       // Removed and added again under the same name: the references are valid.
                       if (sketch.empty()) {
                           auto kinds = cc->kindsOf(name);
                           if (std::find(kinds.begin(), kinds.end(), kind) != kinds.end()) return std::nullopt;
                       } else if (const Sketch* sk = cc->sketch(sketch)) {
                           for (auto& e : sk->entities)
                               if (e.name == name) return std::nullopt;
                       }
                       auto refs = referrers(*cc, kind, name, sketch);
                       if (refs.empty()) return std::nullopt;
                       std::string list;
                       for (auto& r2 : refs) list += (list.empty() ? "" : ", ") + r2;
                       Problem pr;
                       pr.code = "still_referenced";
                       pr.component = comp;
                       pr.message = call + ": " + kind + " " + q(name) + " is still referred to by " + list +
                                    " at the end of the script";
                       pr.hint = "remove or change those too, in the same script (any order)";
                       pr.guide = "scripts";
                       pr.members = refs;
                       return pr;
                   });
               }
               auto eraseNamed = [&](auto& v) {
                   auto it = std::find_if(v.begin(), v.end(), [&](auto& m) { return m.name == name; });
                   if (it == v.end()) return false;
                   v.erase(it);
                   return true;
               };
               bool done = false;
               if (kind == "parameter") done = eraseNamed(c.parameters);
               else if (kind == "dimension") done = eraseNamed(c.dimensions);
               else if (kind == "anchor") done = eraseNamed(c.anchors);
               else if (kind == "layer") done = eraseNamed(c.layers);
               else if (kind == "sketch") done = eraseNamed(c.sketches);
               else if (kind == "feature") done = eraseNamed(c.features);
               else if (kind == "check") done = eraseNamed(c.checks);
               else if (kind == "modifier") done = eraseNamed(c.modifiers);
               else if (kind == "joint") {
                   done = eraseNamed(c.joints);
                   // Poses and exposures that name it go with it.
                   for (auto& p : c.poses)
                       p.entries.erase(std::remove_if(p.entries.begin(), p.entries.end(),
                                                      [&](auto& e) { return e.joint == name || e.joint.rfind(name + ".", 0) == 0; }),
                                       p.entries.end());
                   c.exposures.erase(std::remove_if(c.exposures.begin(), c.exposures.end(),
                                                    [&](auto& e) { return e.kind == "joint" && (e.member == name || e.member.rfind(name + ".", 0) == 0); }),
                                     c.exposures.end());
               }
               else if (kind == "pose") done = eraseNamed(c.poses);
               else if (kind == "blueprint") done = eraseNamed(c.blueprints);
               else if (kind == "route") done = eraseNamed(c.routes);   // [CAB-2]
               else if (kind == "instance") {
                   done = eraseNamed(c.instances);
                   // Its stored placement and values go with it.
                   auto& rv = ctx.project.editResolved(comp).values;
                   for (auto it = rv.begin(); it != rv.end();)
                       it = (it->first.rfind(name + ".", 0) == 0 || it->first.rfind(name + "/", 0) == 0) ? rv.erase(it) : std::next(it);
               }
               else if (kind == "entity") {
                   if (auto s = c.sketch(sketch)) done = eraseNamed(s->entities);
               } else if (kind == "constraint") {
                   done = eraseNamed(c.constraints);
                   for (auto& s : c.sketches) done = done || eraseNamed(s.constraints);
               } else if (kind != "entity") {
                   done = false;
               }
               if (!done) {
                   // Name the kind the member actually is, with the call that removes it.
                   std::vector<std::string> kinds;
                   auto has = [&](const auto& v) { return std::any_of(v.begin(), v.end(), [&](const auto& m) { return m.name == name; }); };
                   if (has(c.parameters)) kinds.push_back("parameter");
                   if (has(c.dimensions)) kinds.push_back("dimension");
                   if (has(c.anchors)) kinds.push_back("anchor");
                   if (has(c.layers)) kinds.push_back("layer");
                   if (has(c.sketches)) kinds.push_back("sketch");
                   if (has(c.features)) kinds.push_back("feature");
                   if (has(c.modifiers)) kinds.push_back("modifier");
                   if (has(c.checks)) kinds.push_back("check");
                   if (has(c.instances)) kinds.push_back("instance");
                   if (has(c.joints)) kinds.push_back("joint");
                   if (has(c.poses)) kinds.push_back("pose");
                   if (has(c.blueprints)) kinds.push_back("blueprint");
                   bool isConstraint = has(c.constraints);
                   for (auto& sk : c.sketches) isConstraint = isConstraint || has(sk.constraints);
                   if (isConstraint) kinds.push_back("constraint");
                   static const char* known = "parameter, dimension, anchor, layer, sketch, entity, instance, feature, "
                                              "modifier, constraint, check, joint, pose or blueprint";
                   std::string m = "remove_member: " + q(comp) + " has no " + kind + " " + q(name);
                   std::string hint;
                   if (!kinds.empty()) {
                       const char first = kinds[0][0];
                       m += "; " + q(name) + " is " + (std::string("aeio").find(first) != std::string::npos ? "an " : "a ") + kinds[0];
                       hint = "remove_member(\"" + comp + "\", \"" + kinds[0] + "\", \"" + name + "\")";
                   } else if (kind == "constraint") {
                       // Names that look alike (a name typed from memory, a generated name guessed wrong).
                       std::vector<std::string> alike;
                       auto consider = [&](const std::string& n) {
                           const size_t k = std::min<size_t>(12, std::min(n.size(), name.size()));
                           if (n.find(name) != std::string::npos || name.find(n) != std::string::npos ||
                               (k >= 6 && n.compare(0, k, name, 0, k) == 0))
                               alike.push_back(n);
                       };
                       for (auto& x : c.constraints) consider(x.name);
                       for (auto& sk : c.sketches)
                           for (auto& x : sk.constraints) consider(x.name);
                       if (!alike.empty() && alike.size() <= 8) {
                           hint = "constraints with similar names: ";
                           for (size_t i = 0; i < alike.size(); ++i) hint += (i ? ", " : "") + q(alike[i]);
                       } else
                           hint = "get_outline lists the constraints (name, type, refs)";
                   } else {
                       hint = std::string("kind is one of: ") + known + "; get_outline lists the members";
                   }
                   throw reject("unknown_member", m, hint, "glossary");
               }
               if (!removedConstraints.empty()) {
                   QVariantList l;
                   for (auto& n : removedConstraints) l.push_back(QString::fromStdString(n));
                   return reply(ctx, {{"ok", true}, {"removed_constraints", l}});
               }
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "get_outline",
           .category = "components",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ show_hidden?: boolean }", "also list every member of each instance's Component, private ones included", true}},
           .returns = "Outline",
           .summary = "Members of a Component with docs (what the UI outline shows)",
           .description = "The structure of a Component: parameters, dimensions (with current values), anchors, "
                          "layers, sketches with their entities and constraints, features, Component-level "
                          "constraints, checks and exposures. Read this before working on a Component [INSTR-8].",
           .reply = "{ name, doc, template, notes?, parameters[], dimensions[] (name, unit, value in that unit, "
                    "default, doc, exposed_as?), anchors[] (name, type, definition, doc), layers[] (name, kind, "
                    "material or role, doc), sketches[] (name, plane, entities[] (name, kind, construction?, doc?), "
                    "constraints[] (name, type, refs, value?)), features[] (name, type, sketch, profile, distance, "
                    "layer), modifiers[] (name, op, operand, targets, doc; in order), instances[] (name, component, doc, "
                    "reference?, bind?, exposes: { dimensions, anchors, "
                    "layers }, members? with show_hidden), constraints[] (equations and mates), checks[] (name, "
                    "expression, doc), exposures[] (kind, member, as, remap?), joints[] (name, type, a, b, motor?, torque?, "
                    "ranges in deg or mm, doc), poses[] (name, values, doc), blueprints[] (name, on, doc; list_blueprints "
                    "gives their placement) }.",
           .errors = {"unknown Component"},
           .guides = {"glossary"},
           .example = "return get_outline(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               const Component& c = ctx.component(comp);
               const auto& rv = ctx.project.resolvedFor(comp);
               QVariantMap out;
               out["name"] = QString::fromStdString(c.qualifiedName);
               out["doc"] = QString::fromStdString(c.doc);
               out["template"] = c.isTemplate();
               if (c.mass > 0) out["mass_g"] = c.mass;   // [MASS-1]
               if (!c.massCentre.empty()) out["mass_centre"] = QString::fromStdString(c.massCentre);
               if (!c.notes.empty()) out["notes"] = toVariant(c.notes);
               QVariantList params, dims, anchors, layers, sketches, features, cons, checks, exps;
               for (auto& p : c.parameters) {
                   auto m = memberMap(p);
                   m["type"] = QString::fromStdString(p.type);
                   m["default"] = QString::fromStdString(p.defaultText);
                   if (!p.unit.empty()) m["unit"] = QString::fromStdString(p.unit);
                   if (!p.values.empty()) m["values"] = toVariant(p.values);
                   params.push_back(m);
               }
               for (auto& d : c.dimensions) {
                   auto m = memberMap(d);
                   m["unit"] = QString::fromStdString(d.unit);
                   m["default"] = toUnit(d.defaultValue, d.unit);
                   auto it = rv.values.find(d.name);
                   m["value"] = toUnit(it == rv.values.end() ? d.defaultValue : it->second, d.unit);
                   auto ex = exposedAs(c, "dimension", d.name);
                   if (!ex.empty()) m["exposed_as"] = QString::fromStdString(ex);
                   dims.push_back(m);
               }
               for (auto& an : c.anchors) {
                   auto m = memberMap(an);
                   m["type"] = QString::fromStdString(an.type);
                   m["definition"] = QString::fromStdString(an.definition);
                   auto ex = exposedAs(c, "anchor", an.name);
                   if (!ex.empty()) m["exposed_as"] = QString::fromStdString(ex);
                   anchors.push_back(m);
               }
               for (auto& l : c.layers) {
                   auto m = memberMap(l);
                   m["kind"] = QString::fromStdString(l.kind);
                   if (!l.material.empty()) m["material"] = QString::fromStdString(l.material);
                   if (!l.role.empty()) m["role"] = QString::fromStdString(l.role);
                   if (!l.merge.empty()) m["merge"] = toVariant(l.merge);
                   layers.push_back(m);
               }
               auto conMap = [](const Constraint& k) {
                   auto m = memberMap(k);
                   m["type"] = QString::fromStdString(k.type);
                   if (!k.refs.empty()) m["refs"] = toVariant(k.refs);
                   if (!k.value.empty()) m["value"] = QString::fromStdString(k.value);
                   return m;
               };
               for (auto& s : c.sketches) {
                   auto m = memberMap(s);
                   m["plane"] = QString::fromStdString(s.plane);
                   QVariantList ents, scons;
                   for (auto& e : s.entities) {
                       auto em = memberMap(e);
                       em["kind"] = entityKindName(e.kind);
                       if (e.construction) em["construction"] = true;
                       ents.push_back(em);
                   }
                   for (auto& k : s.constraints) scons.push_back(conMap(k));
                   m["entities"] = ents;
                   m["constraints"] = scons;
                   sketches.push_back(m);
               }
               for (auto& f : c.features) {
                   auto m = memberMap(f);
                   m["type"] = QString::fromStdString(f.type);
                   if (!f.sketch.empty()) m["sketch"] = QString::fromStdString(f.sketch);
                   if (!f.profile.empty()) m["profile"] = toVariant(f.profile);
                   if (!f.taper.empty()) m["taper"] = QString::fromStdString(f.taper);
                   if (!f.angle.empty()) m["angle"] = QString::fromStdString(f.angle);
                   if (!f.edges.empty()) m["edges"] = toVariant(f.edges);
                   if (!f.faces.empty()) m["faces"] = toVariant(f.faces);
                   if (!f.hinge.empty()) m["hinge"] = QString::fromStdString(f.hinge);
                   if (!f.sections.empty()) {
                       QVariantList secs;
                       for (auto& sec : f.sections) {
                           QVariantMap sm;
                           if (!sec.point.empty()) sm["point"] = QString::fromStdString(sec.point);
                           else sm["sketch"] = QString::fromStdString(sec.sketch);
                           if (!sec.profile.empty()) sm["profile"] = QString::fromStdString(sec.profile);
                           secs.push_back(sm);
                       }
                       m["sections"] = secs;
                   }
                   if (f.ruled) m["ruled"] = true;
                   if (!f.distance.empty()) m["distance"] = QString::fromStdString(f.distance);
                   if (f.symmetric) m["symmetric"] = true;
                   if (f.reverse) m["reverse"] = true;
                   if (f.extent != "distance") m["extent"] = QString::fromStdString(f.extent);
                   m["layer"] = QString::fromStdString(f.layer);
                   features.push_back(m);
               }
               QVariantList insts;
               bool showHidden = boolField(argObject(ctx, a, 1, "options"), "show_hidden");
               for (auto& in : c.instances) {
                   auto m = memberMap(in);
                   m["component"] = QString::fromStdString(in.component);
                   if (in.reference) m["reference"] = true;
                   if (!in.bindings.empty()) {
                       QVariantMap b;
                       for (auto& [k, v] : in.bindings) b[QString::fromStdString(k)] = QString::fromStdString(v);
                       m["bind"] = b;
                   }
                   if (auto cc = ctx.project.component(in.component)) {
                       QVariantMap ex;
                       for (auto& e : cc->exposures) {
                           QString key = QString::fromStdString(e.kind + "s");
                           QVariantList l = ex.value(key).toList();
                           l.push_back(QString::fromStdString(e.as));
                           ex[key] = l;
                       }
                       m["exposes"] = ex;
                       if (showHidden) {
                           // [EXP-9] Privacy limits what can be constrained, not what can be seen.
                           QVariantList priv;
                           for (auto& d : cc->dimensions) priv.push_back(QString::fromStdString("dimension " + d.name));
                           for (auto& an : cc->anchors) priv.push_back(QString::fromStdString("anchor " + an.name));
                           for (auto& l : cc->layers) priv.push_back(QString::fromStdString("layer " + l.name));
                           m["members"] = priv;
                       }
                   }
                   insts.push_back(m);
               }
               QVariantList mods;
               for (auto& md : c.modifiers) {
                   auto m = memberMap(md);
                   m["op"] = QString::fromStdString(md.op);
                   m["operand"] = QString::fromStdString(md.operand);
                   m["targets"] = toVariant(md.targets);
                   mods.push_back(m);
               }
               for (auto& k : c.constraints) cons.push_back(conMap(k));
               for (auto& ch : c.checks) {
                   auto m = memberMap(ch);
                   m["expression"] = QString::fromStdString(ch.expression);
                   checks.push_back(m);
               }
               for (auto& e : c.exposures) {
                   QVariantMap em{{"kind", QString::fromStdString(e.kind)},
                                  {"member", QString::fromStdString(e.member)},
                                  {"as", QString::fromStdString(e.as)}};
                   if (!e.remap.empty()) em["remap"] = QString::fromStdString(e.remap);
                   exps.push_back(em);
               }
               // [JNT-*, POSE-*] Joints with their ranges, poses with their entries.
               QVariantList joints, poses;
               for (auto& j : c.joints) {
                   auto m = memberMap(j);
                   m["type"] = QString::fromStdString(j.type);
                   m["a"] = QString::fromStdString(j.a);
                   m["b"] = QString::fromStdString(j.b);
                   if (j.motor) m["motor"] = true;
                   if (j.torque > 0) m["torque"] = j.torque;
                   QVariantMap ranges;
                   const auto* vars = jointVariables(j.type);
                   for (auto& [var, r] : j.ranges) {
                       bool angle = true;
                       if (vars)
                           for (auto& v : *vars)
                               if (v.suffix == var) angle = v.angle;
                       double f = angle ? 180.0 / M_PI : 1.0;
                       QString key = QString::fromStdString(var.empty() ? j.name : j.name + "." + var);
                       if (r.bounded) ranges[key] = QVariantList{r.lo * f, r.hi * f};
                       else ranges[key] = "unbounded";
                   }
                   m["ranges"] = ranges;
                   joints.push_back(m);
               }
               for (auto& p : c.poses) {
                   auto m = memberMap(p);
                   QVariantMap vals;
                   for (auto& e : p.entries) {
                       if (!e.instance.empty()) { vals[QString::fromStdString(e.instance)] = QString::fromStdString(e.pose); continue; }
                       std::string why;
                       auto ref = eval::resolveJoint(ctx.project, c, e.joint, false, &why);
                       double f = ref && !ref->angle ? 1.0 : 180.0 / M_PI;
                       vals[QString::fromStdString(e.joint)] = std::round(e.value * f * 1e6) / 1e6;
                   }
                   m["values"] = vals;
                   poses.push_back(m);
               }
               QVariantList bps;
               for (auto& b : c.blueprints) {
                   auto m = memberMap(b);
                   m["on"] = QString::fromStdString(b.on);
                   bps.push_back(m);
               }
               if (!bps.isEmpty()) out["blueprints"] = bps;
               out["joints"] = joints;
               out["poses"] = poses;
               out["parameters"] = params;
               out["dimensions"] = dims;
               out["anchors"] = anchors;
               out["layers"] = layers;
               out["sketches"] = sketches;
               out["instances"] = insts;
               out["features"] = features;
               out["modifiers"] = mods;
               out["constraints"] = cons;
               out["checks"] = checks;
               out["exposures"] = exps;
               return ctx.toJS(out);
           }});

    r.add({.name = "get_resolved_values",
           .category = "constraints",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false}},
           .returns = "{ values: { [path: string]: number }, units: string }",
           .summary = "Current solved values of every unknown (read them from .values)",
           .description = "The resolved values are part of the design [START-2]: they carry the chosen branch of "
                          "every constraint. Paths are those used by set_start_value and the DOF report. The values "
                          "are under `values`, not at the top level: get_resolved_values(C).values[\"wall\"].",
           .reply = "{ values: path -> value (dimensions in their declared unit, sketch lengths in mm, angles in "
                    "deg; curve parameters of constraints are unitless), units: a reminder of the units }.",
           .errors = {"unknown Component"},
           .guides = {"constraints"},
           .example = "var v = get_resolved_values(\"Main\").values;\nreturn Object.keys(v).length;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               const Component& c = ctx.component(comp);
               eval::ComponentSystem cs(ctx.project, c, ctx.project.resolvedFor(comp));
               QVariantMap values;
               for (auto& u : cs.system().unknowns) {
                   if (u.role == solver::UnknownRole::Joint) continue;   // runtime state: list_poses, get_mechanism
                   double v = u.role == solver::UnknownRole::Aux ? u.value : toUnit(u.value, displayUnitFor(cs, u));
                   values[QString::fromStdString(u.path)] = v;
               }
               return reply(ctx, {{"values", values},
                                  {"units", "dimensions in their declared unit; sketch lengths mm; angles deg"}});
           }});
}

} // namespace rc::api
