// Constraint builders, add_constraint, checks, the DOF report and check_design.
#include "api/Common.h"
#include "api/Motion.h"
#include "eval/Validate.h"
#include "expr/Ast.h"
#include "geom/Build.h"

#include <cstring>

namespace rc::api {

namespace {

struct BuilderSpec {
    const char* name;
    std::vector<const char*> refs;   // reference argument names
    const char* valueUnit;           // nullptr: no value; "mm" or "deg"
    const char* dof;                 // DOF removed, as documented [MATE-2]
    const char* summary;
    const char* description;
    const char* example;
    const char* setup;
    bool optionalSecondRef = false;  // horizontal/vertical: one line, or two points
};

std::string sanitize(const std::string& s) {
    std::string out;
    for (char ch : s) {
        if (std::isalnum((unsigned char)ch)) out += ch;
        else if (!out.empty() && out.back() != '_') out += '_';
    }
    while (!out.empty() && out.back() == '_') out.pop_back();
    return out;
}

Impl builder(const BuilderSpec& spec) {
    return [spec](script::CallContext& ctx, const Args& a) {
        QVariantMap m;
        m["constraint"] = spec.name;
        QVariantList refs;
        size_t i = 0;
        for (; i < spec.refs.size(); ++i) {
            if (spec.optionalSecondRef && i == 1 && (i >= a.size() || !a[i].isString())) break;
            refs.push_back(QString::fromStdString(argString(ctx, a, i, spec.refs[i])));
        }
        m["refs"] = refs;
        if (spec.valueUnit && std::string(spec.valueUnit) == "vec3") {
            // An offset "(dx, dy, dz)": an array of three numbers (mm) or expressions, or the text itself.
            if (i >= a.size() || a[i].isUndefined()) throw badArgument(ctx, "the offset is missing");
            if (isArrayLike(a[i])) {
                if (a[i].property("length").toInt() != 3) throw badArgument(ctx, "the offset needs three values [dx, dy, dz]");
                std::string t = "(";
                for (quint32 k = 0; k < 3; ++k)
                    t += (k ? ", " : "") + valueText(ctx, a[i].property(k), "mm", "the offset");
                m["value"] = QString::fromStdString(t + ")");
            } else m["value"] = QString::fromStdString(argString(ctx, a, i, "offset"));
            ++i;
        } else if (spec.valueUnit) {
            if (i >= a.size() || a[i].isUndefined()) throw badArgument(ctx, "the value is missing");
            m["value"] = QString::fromStdString(valueText(ctx, a[i], spec.valueUnit, "the value"));
            ++i;
        }
        if (i < a.size() && a[i].isObject()) {
            if (auto n = field(a[i], "name")) m["name"] = QString::fromStdString(*n);
            if (auto d = field(a[i], "doc")) m["doc"] = QString::fromStdString(*d);
        }
        return ctx.toJS(m);
    };
}

std::string uniqueConstraintName(const Component& c, std::string base) {
    auto used = [&](const std::string& n) {
        for (auto& k : c.constraints)
            if (k.name == n) return true;
        for (auto& s : c.sketches)
            for (auto& k : s.constraints)
                if (k.name == n) return true;
        return false;
    };
    if (base.empty() || !std::isalpha((unsigned char)base[0])) base = "c_" + base;
    if (!used(base)) return base;
    for (int i = 2;; ++i)
        if (!used(base + "_" + std::to_string(i))) return base + "_" + std::to_string(i);
}

QVariantMap outcomeMap(const eval::ChangeOutcome& out, const std::string& component, bool constraint) {
    QVariantMap m;
    if (constraint) m["removed"] = out.removed;
    m["design_dof"] = out.dof.designDof;
    if (out.dof.designDof > 0 && out.dof.groups.size() <= 3) {
        QVariantList free;
        for (auto& g : out.dof.groups) free.push_back(QString::fromStdString(g.text));
        m["free"] = free;
    }
    if (!out.flags.empty()) m["flags"] = toVariant(out.flags);
    if (!out.chosen.empty()) m["chosen"] = QString::fromStdString(out.chosen);
    (void)component;
    return m;
}

const char* kBuilderReply = "a description to pass to add_constraint (wrap sketch constraints with sketch()).";

} // namespace

void registerConstraintFunctions(Registry& r) {
    std::vector<BuilderSpec> specs = {
        {"coincident", {"a", "b"}, nullptr, "2", "Two points at the same place",
         "Joins two points. Formulated as two coordinate equations, never as distance = 0 [DIAG-6]. Refs are points "
         "such as \"line1.end\", \"circle1.centre\", \"bez.p2\" or \"origin\". To put a point on a curve use point_on_curve.",
         "return sketch(\"profile\", coincident(\"base_edge.end\", \"side_edge.start\"));", nullptr},
        {"point_on_curve", {"point", "curve"}, nullptr, "1", "A point lies on a line, circle, arc or curve",
         "Puts a point on a curve. A line counts as infinite; a circle or arc as its full circle; on a Bezier or "
         "expression curve an internal curve parameter is added.",
         "return sketch(\"profile\", point_on_curve(\"pin.centre\", \"rim\"));", nullptr},
        {"horizontal", {"line_or_point", "other_point"}, nullptr, "1", "A line, or two points, horizontal in the sketch",
         "horizontal(\"line\") or horizontal(\"p\", \"q\"): equal sketch y.",
         "return sketch(\"profile\", horizontal(\"base_edge\"));", nullptr, true},
        {"vertical", {"line_or_point", "other_point"}, nullptr, "1", "A line, or two points, vertical in the sketch",
         "vertical(\"line\") or vertical(\"p\", \"q\"): equal sketch x.",
         "return sketch(\"profile\", vertical(\"side_edge\"));", nullptr, true},
        {"parallel", {"line_a", "line_b"}, nullptr, "1", "Two lines parallel",
         "Two lines parallel (either direction).", "return sketch(\"profile\", parallel(\"top_edge\", \"base_edge\"));", nullptr},
        {"perpendicular", {"line_a", "line_b"}, nullptr, "1", "Two lines perpendicular",
         "Two lines at right angles.", "return sketch(\"profile\", perpendicular(\"side_edge\", \"base_edge\"));", nullptr},
        {"tangent", {"curve_a", "curve_b"}, nullptr, "1", "Two curves tangent (has two branches)",
         "Tangency between a line and a circle/arc, two circles/arcs (branches \"external\" and \"internal\"), "
         "or any curves including Bezier curves (a common point with parallel tangents). It has two solutions; "
         "adding it stops the script with two candidates (A, B) unless you give {candidate}, {branch} (two "
         "circles only) or {affinity} to add_constraint.",
         "return sketch(\"profile\", tangent(\"top_edge\", \"hub\"));", nullptr},
        {"equal", {"a", "b"}, nullptr, "1", "Two lines of equal length, or two circles/arcs of equal radius",
         "Equal lengths (lines) or equal radii (circles, arcs; then one shared unknown, bit-identical [DIM-4]).",
         "return sketch(\"profile\", equal(\"left_edge\", \"right_edge\"));", nullptr},
        {"symmetric", {"point_a", "point_b", "about"}, nullptr, "2", "Two points symmetric about a line or a point",
         "Point b is the mirror image of point a about a line (the line is the perpendicular bisector) or a point "
         "(the midpoint).", "return sketch(\"profile\", symmetric(\"left_edge.start\", \"right_edge.end\", \"y_axis\"));", nullptr},
        {"midpoint", {"point", "line"}, nullptr, "2", "A point at the middle of a line", "The point is the midpoint of the line.",
         "return sketch(\"profile\", midpoint(\"hole.centre\", \"base_edge\"));", nullptr},
        {"concentric", {"circle_a", "circle_b"}, nullptr, "2", "Two circles/arcs share a centre",
         "Same centre.", "return sketch(\"profile\", concentric(\"bore\", \"rim\"));", nullptr},
        {"distance", {"a", "b"}, "mm", "1", "Distance between points, point and line, or two lines",
         "Point-point: straight distance (must be positive; for zero use coincident). Point-line and line-line "
         "(measured from b's start to line a): two branches, the point on the left of the line seen along its "
         "direction (branch \"positive\") or on the right (\"negative\").",
         "return sketch(\"profile\", distance(\"base_edge.start\", \"base_edge.end\", \"length\"));", nullptr},
        {"angle", {"line_a", "line_b"}, "deg", "1", "Angle from line a to line b, counter-clockwise",
         "Directed angle from a to b (deg by default, or text such as \"30deg\").",
         "return sketch(\"profile\", angle(\"base_edge\", \"slope_edge\", 30));", nullptr},
        {"radius", {"circle"}, "mm", "1", "Radius of a circle or arc", "Fixes the radius to a value or expression.",
         "return sketch(\"profile\", radius(\"hole\", 3));", nullptr},
        {"diameter", {"circle"}, "mm", "1", "Diameter of a circle or arc", "Fixes the diameter.",
         "return sketch(\"profile\", diameter(\"hole\", \"bolt_d + 0.4mm\"));", nullptr},
        {"offset", {"a", "b"}, "mm", "2 (lines) or 3 (circles)", "b is a, offset by a distance",
         "Two lines: parallel at a signed distance (positive: b on the left of a). Two circles/arcs: concentric, "
         "b's radius = a's radius + value.", "return sketch(\"profile\", offset(\"outer_edge\", \"inner_edge\", \"-wall\"));", nullptr},
    };
    // [MATE-*] Mates: Component-level constraints between anchors of instances
    // (or an instance and this Component). Each documents the DOF it removes [MATE-2].
    const char* mateSetup =
        "create_component(\"parts::Peg\", \"A peg. Origin at the bottom centre, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
        "declare_anchor(\"parts::Peg\", \"base_frame\", \"frame\", \"origin\", \"Bottom centre, Z up, X the spin reference\");\n"
        "expose_anchor(\"parts::Peg\", \"base_frame\");\n"
        "add_instance(\"Main\", \"peg\", \"parts::Peg\", {doc: \"The locating peg\"});";
    std::vector<BuilderSpec> mates = {
        {"mate_fixed", {"a_frame", "b_frame"}, nullptr, "6", "Two frames coincide (the simplest rigid attachment)",
         "Frame a coincides with frame b: same origin and same axes. The simplest rigid attachment: expose frames "
         "and use one fixed mate [MATE-1]. The first frame's instance is the one that moves. A mirrored "
         "(left-handed) frame cannot be fixed to an ordinary one [MIR-2a]: mate it to mirror(frame, plane) "
         "(guide \"mirroring\").",
         "return mate_fixed(\"peg.base_frame\", \"origin\");", mateSetup},
        {"mate_offset_frame", {"a_frame", "b_frame"}, "vec3", "6", "Frame a = frame b moved by (dx, dy, dz) along b's axes",
         "Like mate_fixed with an offset along b's own axes, driven by dimensions: [dx, dy, dz] (mm or "
         "expressions) or the text \"(dx, dy, dz)\".",
         "return mate_offset_frame(\"peg.base_frame\", \"origin\", [10, 0, \"2mm\"]);", mateSetup},
        {"mate_coincident", {"a_point", "b_point"}, nullptr, "3", "Two points coincide",
         "Two point anchors at the same place (three coordinate equations). For a frame's point write "
         "\"frame.origin\". After a coaxial mate only 1 of its 3 DOF is left: use mate_point_on_plane or "
         "mate_distance_along_axis then.",
         "return mate_coincident(\"peg.base_frame.origin\", \"origin.origin\");", mateSetup},
        {"mate_plane_coincident", {"a_plane", "b_plane"}, nullptr, "3", "Two planes coincide (has two branches)",
         "The planes coincide; their normals point the same way (branch \"same_normal\") or are opposed, the "
         "planes facing each other (\"facing\"); choose up front with {branch: ...}. Planes of a frame: \"frame.xy\", \".xz\", \".yz\".",
         "return mate_plane_coincident(\"peg.base_frame.xy\", \"origin.xy\");", mateSetup},
        {"mate_coaxial", {"a_axis", "b_axis"}, nullptr, "4", "Two axes on one line (has two branches)",
         "The axes lie on one line, pointing the same way (branch \"same_direction\") or opposite ways "
         "(\"opposite_direction\"); choose up front with add_constraint(..., {branch: \"same_direction\"}). Leaves the slide "
         "along and the spin about the axis: both are design DOF until constrained [NOAUTO-2].",
         "return mate_coaxial(\"peg.base_frame.z\", \"origin.z\");", mateSetup},
        {"mate_point_on_line", {"point", "axis"}, nullptr, "2", "A point lies on an axis line",
         "The point lies on the (infinite) line of the axis.",
         "return mate_point_on_line(\"peg.base_frame.origin\", \"origin.z\");", mateSetup},
        {"mate_parallel", {"a", "b"}, nullptr, "2", "Two axes, or two planes, parallel (has two branches)",
         "Directions parallel, two branches: for axes \"same_direction\" or \"opposite_direction\", for planes "
         "\"same_normal\" or \"opposite_normal\" (choose up front with {branch: ...}).",
         "return mate_parallel(\"peg.base_frame.z\", \"origin.z\");", mateSetup},
        {"mate_point_on_plane", {"point", "plane"}, nullptr, "1", "A point lies on a plane",
         "The point lies in the plane.", "return mate_point_on_plane(\"peg.base_frame.origin\", \"origin.xy\");", mateSetup},
        {"mate_distance_point_plane", {"point", "plane"}, "mm", "1", "Signed distance from a point to a plane",
         "Distance of the point from the plane, signed: positive on the side the normal points to.",
         "return mate_distance_point_plane(\"peg.base_frame.origin\", \"origin.xy\", 5);", mateSetup},
        {"mate_distance_along_axis", {"a_point", "b_point", "axis"}, "mm", "1", "Signed distance between two points along an axis",
         "(a - b) measured along the axis direction equals the value (may be zero or negative).",
         "return mate_distance_along_axis(\"peg.base_frame.origin\", \"origin.origin\", \"origin.z\", 0);", mateSetup},
        {"mate_angle_about_axis", {"a_direction", "b_direction", "axis"}, "deg", "1", "Angle from direction b to direction a about an axis",
         "The angle, measured about the axis (right hand), from b's direction to a's, both projected onto the plane "
         "normal to the axis. Directions are axes such as \"frame.x\". This is how a spin left free by a coaxial "
         "mate is removed [NOAUTO-2].",
         "return mate_angle_about_axis(\"peg.base_frame.x\", \"origin.x\", \"origin.z\", 0);", mateSetup},
        {"mate_tangent", {"a", "b"}, nullptr, "1", "A surface tangent to a plane or another surface (has two branches)",
         "Surfaces are anchors of type surface: cylinder(axis, r) or sphere(point, r). Cylinder or sphere to plane: "
         "touching on the normal side (branch \"positive\") or the back side (\"negative\"). Two cylinders "
         "(parallel axes) or spheres: \"external\" or \"internal\". Cylinder tangency assumes parallel axes; make them parallel with mate_parallel.",
         "return mate_tangent(\"peg.side\", \"origin.xz\");", mateSetup},
        {"mate_symmetric", {"a", "b", "plane"}, nullptr, "3 (points, planes) or 4 (axes)", "b is the mirror image of a about a plane",
         "Places b at the mirror image of a: two points (3 DOF), two planes (3) or two axes (4; as lines, the "
         "direction sign is not used). No geometry is mirrored [MIR-5]; frames are not accepted because a mirrored "
         "frame is left-handed.",
         "return mate_symmetric(\"peg.base_frame.origin\", \"origin.origin\", \"origin.yz\");", mateSetup},
    };
    for (auto& s : mates) {
        FunctionDef f;
        f.name = s.name;
        f.category = "mates";
        f.readOnly = true;
        for (size_t i = 0; i < s.refs.size(); ++i) {
            std::string n = s.refs[i], doc;
            auto ends = [&](const char* suf) { return n.size() >= strlen(suf) && n.compare(n.size() - strlen(suf), strlen(suf), suf) == 0; };
            if (ends("frame")) doc = "a frame anchor, e.g. \"cyl.top_frame\" or \"origin\"";
            else if (ends("point")) doc = "a point anchor; a frame's point is written \"cyl.top_frame.origin\"";
            else if (ends("axis")) doc = "an axis anchor, e.g. \"cyl.axis\", or a frame's axis \"cyl.top_frame.z\"";
            else if (ends("direction")) doc = "an axis whose direction is used, e.g. a frame's \"cyl.top_frame.x\"";
            else if (ends("plane")) doc = "a plane anchor, e.g. a frame's plane \"cyl.top_frame.xy\" or \"origin.xy\"";
            else doc = "an anchor (see the description for the kinds accepted)";
            doc += "; own, or an instance's exposed one (\"inst.anchor\")";
            f.args.push_back({n, "string", doc, false});
        }
        if (s.valueUnit && std::string(s.valueUnit) == "vec3")
            f.args.push_back({"offset", "[dx, dy, dz] | string", "mm or expressions, along b's axes", false});
        else if (s.valueUnit)
            f.args.push_back({"value", "number | string", std::string("a number in ") + s.valueUnit + " or an expression", false});
        f.args.push_back({"options", "{ name?: string, doc?: string }", "constraint name and doc", true});
        f.returns = "ConstraintDescription";
        f.summary = std::string(s.summary) + " (removes " + s.dof + " DOF)";
        f.description = std::string(s.description) + " Removes " + s.dof +
                        " design DOF; a mate that removes fewer is rejected as redundant [RED-2]. Add it with "
                        "add_constraint (not inside sketch()).";
        f.reply = "a description to pass to add_constraint.";
        f.guides = {"mates", "redundancy"};
        f.example = s.example;
        f.setup = s.setup;
        f.impl = builder(s);
        r.add(f);
    }

    for (auto& s : specs) {
        FunctionDef f;
        f.name = s.name;
        f.category = "constraints";
        f.readOnly = true;
        for (size_t i = 0; i < s.refs.size(); ++i)
            f.args.push_back({s.refs[i], "string", "reference (entity or point path in the sketch)", s.optionalSecondRef && i == 1});
        if (s.valueUnit)
            f.args.push_back({"value", "number | string", std::string("a number in ") + s.valueUnit +
                                                              " or an expression over dimensions, e.g. \"wall * 2\"", false});
        f.args.push_back({"options", "{ name?: string, doc?: string }", "constraint name (otherwise derived from the "
                                                                       "type and references) and optional doc", true});
        f.returns = "ConstraintDescription";
        f.summary = std::string(s.summary) + " (removes " + s.dof + " DOF)";
        f.description = std::string(s.description) + " Removes " + s.dof + " design DOF; a constraint that removes "
                                                                             "fewer is rejected as redundant [RED-1].";
        f.reply = kBuilderReply;
        f.guides = {"constraints", "redundancy"};
        f.example = s.example;
        f.impl = builder(s);
        r.add(f);
    }

    r.add({.name = "equation",
           .category = "constraints",
           .readOnly = true,
           .args = {{"text", "string", "\"lhs = rhs\" (two-way, removes 1 DOF) or \"name := expr\" (one-way definition "
                                       "of a dimension, removes nothing)", false},
                    {"options", "{ name?: string, doc?: string }", "constraint name and doc", true}},
           .returns = "ConstraintDescription",
           .summary = "An equation over dimensions and sketch quantities",
           .description = "Equations use the expression language (guide \"expressions\"); every literal has a unit. "
                          "`a = b` between two plain values makes them one shared unknown, bit-identical [DIM-4]. "
                          "Inside a sketch, names are the sketch's entities (\"outline.radius\") and the Component's "
                          "dimensions and parameters.",
           .reply = kBuilderReply,
           .errors = {"syntax error (column)", "unit mismatch", "disallowed function over dimensions"},
           .guides = {"expressions", "constraints"},
           .example = "return equation(\"outline.radius = radius\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               QVariantMap m;
               m["constraint"] = "equation";
               m["refs"] = QVariantList{};
               m["value"] = QString::fromStdString(argString(ctx, a, 0, "text"));
               if (a.size() > 1 && a[1].isObject()) {
                   if (auto n = field(a[1], "name")) m["name"] = QString::fromStdString(*n);
                   if (auto d = field(a[1], "doc")) m["doc"] = QString::fromStdString(*d);
               }
               return ctx.toJS(m);
           }});

    r.add({.name = "sketch",
           .category = "constraints",
           .readOnly = true,
           .args = {{"sketch", "string", "sketch name", false},
                    {"constraint", "ConstraintDescription", "a constraint built with coincident(), tangent(), equation(), ...", false}},
           .returns = "ConstraintDescription",
           .summary = "Place a constraint in a sketch",
           .description = "Marks a constraint as belonging to a sketch; references are then resolved among that "
                          "sketch's entities. Constraints without sketch() are Component-level (equations over "
                          "dimensions, and mates).",
           .reply = kBuilderReply,
           .errors = {},
           .guides = {"constraints"},
           .example = "return sketch(\"profile\", horizontal(\"base_edge\"));",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string s = argString(ctx, a, 0, "sketch");
               QJSValue c = argObject(ctx, a, 1, "constraint", false);
               QJSValue m = cloneObject(ctx, c);
               m.setProperty("sketch", QString::fromStdString(s));
               return m;
           }});

    r.add({.name = "add_constraint",
           .category = "constraints",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"constraint", "ConstraintDescription", "from a builder, wrapped in sketch(...) for sketch constraints", false},
                    {"options", "{ candidate?: string, branch?: string, affinity?: string, name?: string, doc?: string, replace?: boolean }",
                     "candidate: your choice among the candidates of an earlier aborted run; branch: a branch by "
                     "name, chosen up front (same_direction / opposite_direction, same_normal / facing / "
                     "opposite_normal, external / internal, positive / negative); affinity: an "
                     "expression to minimize over the candidates (e.g. \"-tip.centre.y\" keeps the tip high); it is "
                     "not stored; replace: remove the constraint called `name` first (to change an equation's value in one call)", true}},
           .returns = "{ removed: number, design_dof: number, free?: string[], flags?: string[], chosen?: string }",
           .summary = "Add a constraint (redundancy-checked, candidates when ambiguous)",
           .description =
               "Adds a constraint and solves. Every accepted constraint must remove exactly its nominal DOF; a "
               "fully or partly redundant one is rejected, saying how much was redundant and with which "
               "constraint [RED-*]. A constraint with several solutions (tangent side, signed distance side) "
               "stops the script with candidates and preview images; rerun with {candidate: \"A\"} or an "
               "affinity [AMB-*]. If the solve moves a free dimension that this constraint does not mention, or "
               "mirrors a loop, that also needs confirmation [AMB-6]. The chosen branch is kept by the stored "
               "values, not by a hidden constraint.",
           .reply = "{ name: the constraint's name (generated from its type and references unless given), removed: DOF "
                    "removed, design_dof: design DOF of the Component afterwards, free: up to 3 "
                    "descriptions of the remaining freedom (by primitive path), flags: notices such as \"count "
                    "unreliable here\", chosen: the candidate applied }.",
           .errors = {"redundant: \"removes k of n; m already fixed by X\"", "conflicting with named constraints",
                      "no solution found (not proof that none exists)", "proposal with candidates (script aborted)",
                      "unknown reference (did you mean)", "unit mismatch"},
           .guides = {"constraints", "redundancy", "ambiguity"},
           .setup = "create_sketch(\"Main\", \"profile\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"profile\", line(\"base_edge\", {from: [0, 1], to: [40, 2]}));",
           .example = "return add_constraint(\"Main\", sketch(\"profile\", horizontal(\"base_edge\")));",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue c = argObject(ctx, a, 1, "constraint", false);
               QJSValue opts = argObject(ctx, a, 2, "options");
               auto type = field(c, "constraint");
               if (!type) throw badArgument(ctx, "expected a constraint built with a builder such as coincident() or equation()");
               const Component& comp0 = ctx.component(comp);
               ctx.touched.insert(comp);
               Constraint k;
               k.type = *type;
               k.refs = stringListField(ctx, c, "refs");
               k.value = field(c, "value").value_or("");
               k.doc = field(opts, "doc").value_or(field(c, "doc").value_or(""));
               std::string sketch = field(c, "sketch").value_or("");
               std::string name = field(opts, "name").value_or(field(c, "name").value_or(""));
               // {replace: true}: a constraint of that name is removed first, so a value is changed in one call.
               if (boolField(opts, "replace")) {
                   if (name.empty()) throw badArgument(ctx, "replace needs the constraint's name: {name: \"fix_wall\", replace: true}");
                   Component& ce = ctx.editComponent(comp);
                   bool found = false;
                   auto drop = [&](std::vector<Constraint>& v) {
                       auto it = std::find_if(v.begin(), v.end(), [&](auto& x) { return x.name == name; });
                       if (it != v.end()) { v.erase(it); found = true; }
                   };
                   drop(ce.constraints);
                   for (auto& s : ce.sketches) drop(s.constraints);
                   if (!found) throw reject("unknown_member", "add_constraint: " + q(comp) + " has no constraint " + q(name) + " to replace", {}, "constraints");
               }
               const Component& compNow = ctx.component(comp);
               if (name.empty()) {
                   std::string base = k.type;
                   for (auto& r2 : k.refs) base += "_" + r2;
                   // Named after what it sets, not the value: the name survives a change of value.
                   if (k.type == "equation") {
                       std::string lhs = k.value.substr(0, k.value.find_first_of(":="));
                       base = "eq_" + lhs;
                   }
                   name = uniqueConstraintName(compNow, sanitize(base));
               } else {
                   requireIdentifier(ctx, name, "a constraint");
                   if (uniqueConstraintName(compNow, name) != name)
                       throw reject("duplicate_name", "add_constraint: " + q(comp) + " already has a constraint " + q(name),
                                    "pass {replace: true} to replace it", "constraints");
               }
               k.name = name;
               eval::Choice ch;
               ch.candidate = field(opts, "candidate");
               ch.affinity = field(opts, "affinity");
               ch.branch = field(opts, "branch");
               auto out = eval::addConstraint(ctx.project, comp, sketch, k, ch);
               QVariantMap m = outcomeMap(out, comp, true);
               m["name"] = QString::fromStdString(name);
               return reply(ctx, m);
           }});

    r.add({.name = "add_check",
           .category = "checks",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "check name", false},
                    {"expression", "string", "a test in the expression language, e.g. \"hole_radius < wall - 2mm\"", false},
                    {"doc", "string", "why the check exists", false}},
           .returns = "{ ok: true, holds: boolean }",
           .summary = "Declare a check (an inequality or test; removes no DOF)",
           .description = "A declared check is evaluated on every edit; an edit that would violate it is rejected "
                          "with the check's name and the measured values [CHK-2]. It removes no DOF. Use it to "
                          "catch a wrongly assembled branch: \"these two points are on the same side\" [CHK-4]. "
                          "The check must hold when the script ends.",
           .reply = "{ ok: true, holds: whether it holds at the current values }.",
           .errors = {"duplicate name", "not a true/false test", "unit mismatch"},
           .guides = {"checks", "expressions"},
           .setup = "declare_dimension(\"Main\", \"wall\", \"mm\", 3, \"Wall thickness\");",
           .example = "return add_check(\"Main\", \"wall_printable\", \"wall >= 1.2mm\", \"Thinner walls do not print reliably\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string text = argString(ctx, a, 2, "expression");
               std::string doc = argString(ctx, a, 3, "doc");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a check");
               requireUnique(ctx, c.checks, name, "check", comp);
               requireDoc(ctx, doc, "a check");
               Check ch;
               ch.name = name;
               ch.expression = text;
               ch.doc = doc;
               insertSorted(c.checks, ch);
               eval::ComponentSystem cs(ctx.project, *ctx.project.component(comp), ctx.project.resolvedFor(comp));
               auto v = cs.evaluateCheck(text);
               if (v.kind != expr::ValueKind::Bool)
                   throw reject("invalid_check", "add_check: " + q(text) + " is not a true/false test", "write e.g. `a < b`", "checks");
               return reply(ctx, {{"ok", true}, {"holds", v.b}});
           }});

    r.add({.name = "get_dof_report",
           .category = "constraints",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false}},
           .returns = "{ design_dof: number, joint_dof: number, free?: string[], unreliable?: string, text: string }",
           .summary = "Design DOF and joint DOF, by primitive path",
           .description = "Reports the remaining freedom [DIAG-1..4]: design DOF (must reach zero for a finished "
                          "design) and joint DOF (deliberate motion left by joints) separately. Free "
                          "design DOF are named by primitive path, coupled freedom as a group (\"1 free DOF among "
                          "`a`, `b`\"). Counts come from a numeric rank and are estimates: near special "
                          "configurations (tangent, collinear, zero-size) the reply says \"count unreliable here\" "
                          "[DIAG-6].",
           .reply = "{ design_dof, joint_dof, free: one text per independent group of free unknowns, unreliable: "
                    "the reason when the count may be wrong, text: the whole report as text }.",
           .errors = {"unknown Component", "the Component cannot be solved (named)"},
           .guides = {"constraints"},
           .example = "return get_dof_report(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               eval::ComponentSystem cs(ctx.project, ctx.component(comp), ctx.project.resolvedFor(comp));
               return reply(ctx, toVariant(cs.dofReport(), comp));
           }});

    r.add({.name = "confirm_retry",
           .category = "constraints",
           .readOnly = false,
           .args = {{"component", "string", "the Component named in the proposal", false},
                    {"candidate", "string", "the candidate id from the proposal (\"A\", \"B\")", false}},
           .returns = "{ ok: true }",
           .summary = "Accept a branch retry proposed at the end of a script",
           .description = "When the nearest solution of a Component is rejected after building (a query anchor that "
                          "vanished or split, a failed check, a kernel failure), the engine tries other branches of the "
                          "constraints that can affect the failure [START-6..10] and proposes what it finds; nothing is "
                          "applied until you confirm [START-11, AMB-6]. Add this call to the same script and run it "
                          "again: the search is deterministic, so the candidate comes back with the same id and is "
                          "applied. The reply's flags say which branches were flipped.",
           .reply = "{ ok: true } (the choice is used when the script ends).",
           .errors = {"unknown Component"},
           .guides = {"ambiguity"},
           .example = "return confirm_retry(\"Main\", \"A\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string cand = argString(ctx, a, 1, "candidate");
               ctx.component(comp);
               ctx.retryChoices[comp] = cand;
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "check_design",
           .category = "checks",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ pose?: string | object }", "check at a pose (default home) [CD-1]", true}},
           .returns = "{ design_dof, joint_dof, bodies, parts, problems: Problem[], not_checked: string }",
           .summary = "Aggregate soundness report (compile plus lint)",
           .description = "Solves, builds and checks a Component and lists every problem with severity, members, "
                          "measured values and a hint [CD-*]. It covers: solving, redundancy, references, body validity "
                          "(valid, positive volume), layer merges and modifiers (misses, slivers, gaps, line contact), "
                          "keep-out volumes (no part from outside the declaring instance may enter one), interference "
                          "(two different parts sharing volume; touching is fine), declared checks, joints, poses and DOF, at "
                          "`home` or the pose given. Clearance, "
                          "containment and floating bodies come later; the reply says so.",
           .reply = "{ design_dof, joint_dof, bodies: number of bodies, parts: bodies in material layers, problems: "
                    "array of { severity, code, message, members?, hint?, guide? }, not_checked: what this "
                    "report does not cover }.",
           .errors = {"unknown Component"},
           .guides = {"checks", "problems"},
           .example = "return check_design(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               const Component& c = ctx.component(comp);
               QVariantList problems;
               {
                   QJSValue o = argObject(ctx, a, 1, "options");
                   if (!o.isUndefined()) targetPose(ctx, comp, o.property("pose"));   // rejects an unknown pose or joint
               }
               for (auto& p : eval::validateComponent(ctx.project, comp)) problems.push_back(toVariant(p));
               for (auto& p : eval::supplyProblems(ctx.project, comp)) problems.push_back(toVariant(p));   // [BOM-1]
               QVariantMap m;
               try {
                   QJSValue opts = argObject(ctx, a, 1, "options");
                   auto csp = systemAtPose(ctx, comp, opts.isUndefined() ? QJSValue() : opts.property("pose"));
                   eval::ComponentSystem& cs = *csp;
                   (void)c;
                   auto d = cs.dofReport();
                   m["design_dof"] = d.designDof;
                   m["joint_dof"] = d.jointDof;
                   if (d.designDof > 0) {
                       QVariantList free;
                       for (auto& g : d.groups) free.push_back(QString::fromStdString(g.text));
                       m["free"] = free;
                   }
                   geom::BuildOptions bo;
                   bo.tessellate = false;
                   auto built = geom::build(ctx.project, cs, bo);
                   int parts = 0;
                   for (auto& b : built.bodies) parts += b.construction ? 0 : 1;
                   m["bodies"] = int(built.bodies.size());
                   m["parts"] = parts;
                   for (auto& p : geom::checkKeepOuts(comp, built)) problems.push_back(toVariant(p));
                   for (auto& p : geom::checkInterference(comp, built, {}, 0, true, true)) problems.push_back(toVariant(p));
               } catch (const Rejection&) {
               }
               m["problems"] = problems;
               m["not_checked"] = "clearance, containment and floating bodies (later milestones); interference "
                                  "only at the current position (poses arrive with joints); cables at this pose only (not across motion)";
               return reply(ctx, m);
           }});
}

} // namespace rc::api
