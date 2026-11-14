// Sketch and feature functions.
#include "api/Common.h"
#include "eval/Validate.h"
#include "expr/Ast.h"

#include <numbers>

namespace rc::api {

namespace {

std::vector<double> point2(script::CallContext& ctx, const QJSValue& v, const char* what, std::vector<double> def) {
    if (v.isUndefined() || v.isNull()) return def;
    if (!isArrayLike(v) || v.property("length").toInt() != 2)
        throw badArgument(ctx, std::string(what) + " must be a point [x, y] (mm)");
    return {numberIn(ctx, v.property(0), "mm", what), numberIn(ctx, v.property(1), "mm", what)};
}

double numberOr(script::CallContext& ctx, const QJSValue& obj, const char* key, const std::string& unit, double def) {
    if (!obj.isObject()) return def;
    QJSValue v = obj.property(QLatin1String(key));
    if (v.isUndefined() || v.isNull()) return def;
    return numberIn(ctx, v, unit, key);
}

Impl entityBuilder(const std::string& kind) {
    return [kind](script::CallContext& ctx, const Args& a) {
        std::string name = argString(ctx, a, 0, "name");
        QJSValue m;
        if (kind == "bezier") {
            if (a.size() < 2 || !(isArrayLike(a[1]) || a[1].isObject()))
                throw badArgument(ctx, "bezier needs its control points: bezier(name, [[x0, y0], [x1, y1], ...])");
            if (isArrayLike(a[1])) {
                m = cloneObject(ctx, a.size() > 2 ? a[2] : QJSValue());
                m.setProperty("points", a[1]);
            } else m = cloneObject(ctx, a[1]);
        } else {
            m = cloneObject(ctx, a.size() > 1 ? a[1] : QJSValue());
        }
        m.setProperty("entity", QString::fromStdString(kind));
        m.setProperty("name", QString::fromStdString(name));
        return m;
    };
}

SketchEntity entityFrom(script::CallContext& ctx, const QJSValue& o) {
    if (!o.isObject() || !field(o, "entity"))
        throw badArgument(ctx, "expected a sketch entity built with point(), line(), rectangle(), circle(), arc(), "
                               "bezier() or expression_curve()");
    SketchEntity e;
    std::string kind = *field(o, "entity");
    e.name = field(o, "name").value_or("");
    requireIdentifier(ctx, e.name, "a sketch entity");
    if (e.name == "x_axis" || e.name == "y_axis") throw badArgument(ctx, "`x_axis` and `y_axis` are reserved in sketches");
    e.construction = boolField(o, "construction");
    e.doc = field(o, "doc").value_or("");
    if (auto n = field(o, "note")) e.notes.push_back(*n);
    const double deg = std::numbers::pi / 180;
    if (kind == "point") {
        e.kind = EntityKind::Point;
        e.start = point2(ctx, o.property("at"), "at", {0, 0});
    } else if (kind == "line") {
        e.kind = EntityKind::Line;
        auto from = point2(ctx, o.property("from"), "from", {0, 0});
        auto to = point2(ctx, o.property("to"), "to", {from[0] + 10, from[1]});
        e.start = {from[0], from[1], to[0], to[1]};
    } else if (kind == "circle") {
        e.kind = EntityKind::Circle;
        auto c = point2(ctx, o.property("centre"), "centre", {0, 0});
        e.start = {c[0], c[1], numberOr(ctx, o, "radius", "mm", 10)};
    } else if (kind == "rectangle") {
        e.kind = EntityKind::Rectangle;
        double w = numberOr(ctx, o, "width", "mm", 20), h = numberOr(ctx, o, "height", "mm", 10);
        std::vector<double> c = point2(ctx, o.property("centre"), "centre", {w / 2, h / 2});
        if (!o.property("corner").isUndefined()) {
            auto k = point2(ctx, o.property("corner"), "corner", {0, 0});
            c = {k[0] + w / 2, k[1] + h / 2};
        }
        if (!(w > 0) || !(h > 0)) throw badArgument(ctx, "a rectangle's width and height must be positive");
        e.start = {c[0] - w / 2, c[1] - h / 2, c[0] + w / 2, c[1] + h / 2};
    } else if (kind == "arc") {
        e.kind = EntityKind::Arc;
        auto c = point2(ctx, o.property("centre"), "centre", {0, 0});
        e.start = {c[0], c[1], numberOr(ctx, o, "radius", "mm", 10), numberOr(ctx, o, "start_angle", "deg", 0),
                   numberOr(ctx, o, "end_angle", "deg", 90 * deg)};
    } else if (kind == "bezier") {
        e.kind = EntityKind::Bezier;
        QJSValue pts = o.property("points");
        int n = isArrayLike(pts) ? pts.property("length").toInt() : 0;
        if (n < 3) throw badArgument(ctx, "a bezier needs at least 3 control points [[x, y], ...]");
        for (int i = 0; i < n; ++i) {
            auto p = point2(ctx, pts.property(quint32(i)), "control point", {});
            e.start.push_back(p[0]);
            e.start.push_back(p[1]);
        }
    } else if (kind == "expression_curve") {
        e.kind = EntityKind::ExpressionCurve;
        e.xExpr = field(o, "x").value_or("");
        e.yExpr = field(o, "y").value_or("");
        e.tFrom = field(o, "t_from").value_or("0");
        e.tTo = field(o, "t_to").value_or("1");
        e.tolerance = field(o, "tolerance").value_or("0.01mm");
        if (e.xExpr.empty() || e.yExpr.empty())
            throw badArgument(ctx, "an expression curve needs x and y: expressions of t, e.g. {x: \"r * cos(t * 1rad)\", ...}");
        for (auto* t : {&e.xExpr, &e.yExpr, &e.tFrom, &e.tTo, &e.tolerance})
            if (!expr::parse(*t).ok()) throw badArgument(ctx, "cannot parse " + q(*t));
    } else throw badArgument(ctx, "unknown entity kind " + q(kind));
    return e;
}

QJSValue shortReport(script::CallContext& ctx, const std::string& comp) {
    QVariantMap m{{"ok", true}};
    try {
        eval::ComponentSystem cs(ctx.project, *ctx.project.component(comp), ctx.project.resolvedFor(comp));
        m["design_dof"] = cs.dofReport().designDof;
    } catch (const Rejection&) {
        // Intermediate states may be invalid inside a script [SCR-4]; the final validation decides.
    }
    return reply(ctx, m);
}

const char* kEntityReply = "a description to pass to add_sketch_entity.";

} // namespace

void registerSketchFunctions(Registry& r) {
    r.add({.name = "create_sketch",
           .category = "sketches",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "sketch name", false},
                    {"plane", "string", "a plane anchor: origin.xy, origin.xz, origin.yz or a declared plane anchor", false},
                    {"options", "{ doc?: string, requires?: string }", "optional doc and condition", true}},
           .returns = "{ ok: true }",
           .summary = "Create a planar sketch on a plane anchor",
           .description = "A sketch is a planar drawing on a plane anchor [SK-1]. Sketch coordinates (x, y) follow the "
                          "plane's axes: origin.xy uses X and Y (normal +Z); origin.xz uses X and Z (normal -Y); "
                          "origin.yz uses Y and Z (normal +X). In the sketch, `origin` is the plane's origin and "
                          "`x_axis`, `y_axis` are fixed reference lines.",
           .reply = "{ ok: true }.",
           .errors = {"duplicate name", "unknown plane"},
           .guides = {"sketches"},
           .example = "create_sketch(\"Main\", \"base_profile\", \"origin.xy\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string plane = argString(ctx, a, 2, "plane");
               QJSValue opts = argObject(ctx, a, 3, "options");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a sketch");
               requireUnique(ctx, c.sketches, name, "sketch", comp);
               if (!expr::parse(plane).ok()) throw badArgument(ctx, "cannot parse the plane " + q(plane));
               Sketch s;
               s.name = name;
               s.plane = plane;
               applyCommonOptions(opts, s);
               insertSorted(c.sketches, s);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "point", .category = "sketches", .readOnly = true,
           .args = {{"name", "string", "entity name", false},
                    {"options", "{ at?: [x, y], construction?: boolean, doc?: string }", "start position (mm), default [0, 0]", true}},
           .returns = "EntityDescription",
           .summary = "Describe a sketch point",
           .description = "Builds the description of a point for add_sketch_entity. Coordinates are starting values: "
                          "the solver moves from there to the nearest solution, so start near the intended shape.",
           .reply = kEntityReply, .errors = {}, .guides = {"sketches"},
           .example = "return point(\"hinge_centre\", {at: [12, 5]});",
           .impl = entityBuilder("point")});
    r.add({.name = "line", .category = "sketches", .readOnly = true,
           .args = {{"name", "string", "entity name", false},
                    {"options", "{ from?: [x, y], to?: [x, y], construction?: boolean, doc?: string }",
                     "start geometry (mm); its points are `name.start` and `name.end`", true}},
           .returns = "EntityDescription",
           .summary = "Describe a line segment",
           .description = "A line from `start` to `end`. Its direction (start to end) matters for signed distances, "
                          "angles and tangent sides. Members: start, end, length.",
           .reply = kEntityReply, .errors = {}, .guides = {"sketches"},
           .example = "return line(\"base_edge\", {from: [0, 0], to: [40, 0]});",
           .impl = entityBuilder("line")});
    r.add({.name = "rectangle", .category = "sketches", .readOnly = true,
           .args = {{"name", "string", "entity name", false},
                    {"options", "{ width?: number, height?: number, centre?: [x, y], corner?: [x, y], construction?: boolean, doc?: string }",
                     "start geometry (mm): size (default 20 x 10) and the centre or the bottom-left corner", true}},
           .returns = "EntityDescription",
           .summary = "Describe an axis-aligned rectangle (one closed loop)",
           .description = "A rectangle whose sides follow the sketch axes; 4 DOF (its corners). Members: width, "
                          "height, centre, the corners bottom_left, bottom_right, top_left, top_right, and the "
                          "sides bottom, right, top, left (lines, counter-clockwise, usable wherever a line is). "
                          "It is one closed loop by itself. offset(a, b, d) between two rectangles makes b the "
                          "rectangle a grown by d on every side (negative shrinks). For a rotated rectangle use "
                          "four lines.",
           .reply = kEntityReply, .errors = {}, .guides = {"sketches"},
           .example = "return rectangle(\"outline\", {width: 120, height: 80, centre: [0, 0]});",
           .impl = entityBuilder("rectangle")});
    r.add({.name = "circle", .category = "sketches", .readOnly = true,
           .args = {{"name", "string", "entity name", false},
                    {"options", "{ centre?: [x, y], radius?: number, construction?: boolean, doc?: string }",
                     "start geometry (mm), default centre [0, 0], radius 10", true}},
           .returns = "EntityDescription",
           .summary = "Describe a circle",
           .description = "A full circle. Members: centre, radius, diameter.",
           .reply = kEntityReply, .errors = {}, .guides = {"sketches"},
           .example = "return circle(\"bore_outline\", {centre: [0, 0], radius: 3});",
           .impl = entityBuilder("circle")});
    r.add({.name = "arc", .category = "sketches", .readOnly = true,
           .args = {{"name", "string", "entity name", false},
                    {"options", "{ centre?: [x, y], radius?: number, start_angle?: number, end_angle?: number, construction?: boolean, doc?: string }",
                     "start geometry: mm and degrees; the arc runs counter-clockwise from start_angle to end_angle", true}},
           .returns = "EntityDescription",
           .summary = "Describe a circular arc",
           .description = "A counter-clockwise arc. Members: centre, radius, start, end (points), start_angle, end_angle.",
           .reply = kEntityReply, .errors = {}, .guides = {"sketches"},
           .example = "return arc(\"corner_round\", {centre: [5, 5], radius: 5, start_angle: 180, end_angle: 270});",
           .impl = entityBuilder("arc")});
    r.add({.name = "bezier", .category = "sketches", .readOnly = true,
           .args = {{"name", "string", "entity name", false},
                    {"points", "[number, number][]", "control points (mm), at least 3; p0 is the start, the last is the end", false},
                    {"options", "{ construction?: boolean, doc?: string }", "optional", true}},
           .returns = "EntityDescription",
           .summary = "Describe a Bezier curve",
           .description = "A Bezier curve of any degree. Its control points are sketch points `name.p0`, `name.p1`, "
                          "... (also `name.start`, `name.end`) and can be constrained like any other point [SK-3]. "
                          "Note: a Bezier control point is not an anchor.",
           .reply = kEntityReply, .errors = {}, .guides = {"sketches"},
           .example = "return bezier(\"finger_top\", [[8, 2], [20, 6], [35, 6], [50, 4]]);",
           .impl = entityBuilder("bezier")});
    r.add({.name = "expression_curve", .category = "sketches", .readOnly = true,
           .args = {{"name", "string", "entity name", false},
                    {"options", "{ x: string, y: string, t_from?: string, t_to?: string, tolerance?: string, doc?: string }",
                     "x(t), y(t) in the expression language (lengths); t is unitless; tolerance of the approximation", false}},
           .returns = "EntityDescription",
           .summary = "Describe a curve given by expressions x(t), y(t)",
           .description = "A curve such as an involute gear flank [SK-2], sampled to the stated tolerance. It may use "
                          "dimensions and parameters; it has no unknowns of its own. Members: start, end.",
           .reply = kEntityReply, .errors = {"unparsable expressions"}, .guides = {"sketches", "expressions"},
           .example = "return expression_curve(\"flank\", {x: \"10mm * cos(t * 1rad)\", y: \"10mm * sin(t * 1rad)\", t_from: \"0\", t_to: \"1\"});",
           .impl = entityBuilder("expression_curve")});

    r.add({.name = "add_sketch_entity",
           .category = "sketches",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"sketch", "string", "sketch name", false},
                    {"entity", "EntityDescription", "from point(), line(), circle(), arc(), bezier(), expression_curve()", false}},
           .returns = "{ ok: true, design_dof?: number }",
           .summary = "Add a sketch entity",
           .description = "Adds an entity to a sketch. Every sketch entity has a name, because face labels are "
                          "derived from it [SK-6]. Each new entity adds design DOF (a point 2, a line 4, a circle 3, "
                          "an arc 5, a Bezier 2 per control point) until constrained. Finish a sketch (constrain it) "
                          "before adding the feature that uses it.",
           .reply = "{ ok: true, design_dof: the Component's design DOF afterwards (omitted while the script's "
                    "intermediate state cannot be solved) }.",
           .errors = {"unknown sketch", "duplicate entity name", "name clashes with a dimension or parameter"},
           .guides = {"sketches"},
           .setup = "create_sketch(\"Main\", \"base_profile\", \"origin.xy\");",
           .example = "return add_sketch_entity(\"Main\", \"base_profile\", circle(\"rim\", {radius: 20}));",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string sketch = argString(ctx, a, 1, "sketch");
               if (a.size() < 3) throw badArgument(ctx, "argument `entity` is missing");
               SketchEntity e = entityFrom(ctx, a[2]);
               Component& c = ctx.editComponent(comp);
               Sketch* s = c.sketch(sketch);
               if (!s) throw reject("unknown_sketch", "add_sketch_entity: " + q(comp) + " has no sketch " + q(sketch),
                                    "create it with create_sketch", "sketches");
               requireUnique(ctx, s->entities, e.name, "entity in sketch " + q(sketch) + " of", comp);
               if (c.dimension(e.name) || c.parameter(e.name))
                   throw reject("duplicate_name", "add_sketch_entity: " + q(e.name) + " is already a dimension or parameter of " + q(comp),
                                "give the entity a different name", "sketches");
               insertSorted(s->entities, e);
               return shortReport(ctx, comp);
           }});

    r.add({.name = "extrude",
           .category = "features",
           .readOnly = true,
           .args = {{"name", "string", "feature name", false},
                    {"options", "{ sketch: string, layer: string, distance?: number | string, profile?: string[], symmetric?: boolean, reverse?: boolean, extent?: \"distance\" | \"through\", taper?: number | string }",
                     "distance in mm or an expression (\"height\"); profile: the loops to use, each named by any of "
                     "its entities (required when the sketch has several loops; nested loops become holes); taper: "
                     "draft angle in deg (positive narrows away from the sketch, holes widen; negative widens)", false}},
           .returns = "FeatureDescription",
           .summary = "Describe an extrusion of a sketch profile",
           .description = "Extrudes the selected closed loops of a sketch along the sketch normal [FT-1]. Selected "
                          "loops nested inside other selected loops become holes. `symmetric` extends half the "
                          "distance to each side; `reverse` extrudes against the normal. `taper` slopes every side face "
                          "by that angle, the profile exact at the sketch plane (both ways when symmetric): a "
                          "draft, a frustum or a tapered boss. A taper so steep that the profile closes before the "
                          "far end is rejected with the largest angle that fits. The through extent is used by "
                          "modifiers and takes no taper.",
           .reply = "a description to pass to add_feature.",
           .errors = {},
           .guides = {"sketches"},
           .example = "return extrude(\"body\", {sketch: \"base_profile\", distance: \"height\", layer: \"solid\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string name = argString(ctx, a, 0, "name");
               QJSValue o = argObject(ctx, a, 1, "options", false);
               QJSValue m = cloneObject(ctx, o);
               m.setProperty("feature", "extrude");
               m.setProperty("name", QString::fromStdString(name));
               return m;
           }});

    r.add({.name = "revolve",
           .category = "features",
           .readOnly = true,
           .args = {{"name", "string", "feature name", false},
                    {"options", "{ sketch: string, axis: string, layer: string, angle?: number | string, profile?: string[] }",
                     "axis: a line of the sketch (often a construction line), x_axis / y_axis of the sketch, or an axis "
                     "anchor (\"origin.z\", \"spindle_axis\"); angle in deg or an expression (default a full turn)", false}},
           .returns = "FeatureDescription",
           .summary = "Describe a revolution of a sketch profile about an axis",
           .description = "Turns the selected closed loops about an axis [FT-2]: a sketch line, the sketch's x_axis or "
                          "y_axis, or any axis anchor. The profile must lie on one side of the axis (it may touch it); "
                          "a profile that crosses the axis is rejected with where it crosses. The angle turns "
                          "counter-clockwise seen from the axis' tip. A cone is a triangle revolved about one of its "
                          "sides. Errors name the axis' world position and direction.",
           .reply = "a description to pass to add_feature.",
           .errors = {},
           .guides = {"sketches"},
           .example = "return revolve(\"body\", {sketch: \"half_section\", axis: \"y_axis\", layer: \"solid\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string name = argString(ctx, a, 0, "name");
               QJSValue o = argObject(ctx, a, 1, "options", false);
               QJSValue m = cloneObject(ctx, o);
               m.setProperty("feature", "revolve");
               m.setProperty("name", QString::fromStdString(name));
               return m;
           }});

    r.add({.name = "sweep",
           .category = "features",
           .readOnly = true,
           .args = {{"name", "string", "feature name", false},
                    {"options", "{ sketch: string, path: { sketch: string, entities: string[] }, layer: string, profile?: string[] }",
                     "sketch: the profile's sketch; path: curves of another sketch, listed in order from the path's "
                     "start, each meeting the next", false}},
           .returns = "FeatureDescription",
           .summary = "Describe a path sweep: a profile carried along a path",
           .description = "Carries the selected closed loops of a sketch along a path made of curves of another "
                          "sketch [FT-3] (a pipe, a rail, a handle). The profile's plane must pass through the path's "
                          "start and be perpendicular to it there: put the profile sketch on a plane anchor at the "
                          "path's start. The profile is not moved for you. \"Sweep\" means only this; the volume a "
                          "moving part passes through is an envelope.",
           .reply = "a description to pass to add_feature.",
           .errors = {},
           .guides = {"sketches"},
           .example = "return sweep(\"handle\", {sketch: \"handle_section\", path: {sketch: \"handle_route\", entities: [\"leg_a\", \"bend\", \"leg_b\"]}, layer: \"solid\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string name = argString(ctx, a, 0, "name");
               QJSValue o = argObject(ctx, a, 1, "options", false);
               QJSValue m = cloneObject(ctx, o);
               m.setProperty("feature", "sweep");
               m.setProperty("name", QString::fromStdString(name));
               return m;
           }});

    r.add({.name = "fillet",
           .category = "features",
           .readOnly = true,
           .args = {{"name", "string", "feature name", false},
                    {"options", "{ edges: string | string[], radius: number | string, layer: string }",
                     "edges: edges query anchors (declare_query); radius in mm or an expression; layer: the layer "
                     "whose body has those edges", false}},
           .returns = "FeatureDescription",
           .summary = "Describe a fillet: round the edges an edges query selects",
           .description = "Rounds edges with a radius [FT-4]. The edges are given by query anchors, evaluated on the "
                          "layer's body as built by the features before this one (not after merges and modifiers), "
                          "with their expected counts. The new faces are labelled `<fillet>:<edge label>:fillet` "
                          "[LBL-5]. A radius too large for the neighbouring faces is a design error, named with the "
                          "shortest neighbouring edge.",
           .reply = "a description to pass to add_feature.",
           .errors = {},
           .guides = {"labels"},
           .example = "return fillet(\"top_round\", {edges: \"top_rim\", radius: 2, layer: \"solid\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string name = argString(ctx, a, 0, "name");
               QJSValue o = argObject(ctx, a, 1, "options", false);
               QJSValue m = cloneObject(ctx, o);
               m.setProperty("feature", "fillet");
               m.setProperty("name", QString::fromStdString(name));
               return m;
           }});

    r.add({.name = "chamfer",
           .category = "features",
           .readOnly = true,
           .args = {{"name", "string", "feature name", false},
                    {"options", "{ edges: string | string[], distance: number | string, layer: string }",
                     "edges: edges query anchors; distance: the setback on both faces, mm or an expression", false}},
           .returns = "FeatureDescription",
           .summary = "Describe a chamfer: bevel the edges an edges query selects",
           .description = "Bevels edges with an equal setback on both faces [FT-4]. Edges come from query anchors as for "
                          "fillet. New faces are labelled `<chamfer>:<edge label>:chamfer` [LBL-5].",
           .reply = "a description to pass to add_feature.",
           .errors = {},
           .guides = {"labels"},
           .example = "return chamfer(\"top_bevel\", {edges: \"top_rim\", distance: 1, layer: \"solid\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string name = argString(ctx, a, 0, "name");
               QJSValue o = argObject(ctx, a, 1, "options", false);
               QJSValue m = cloneObject(ctx, o);
               m.setProperty("feature", "chamfer");
               m.setProperty("name", QString::fromStdString(name));
               return m;
           }});

    r.add({.name = "loft",
           .category = "features",
           .readOnly = true,
           .args = {{"name", "string", "feature name", false},
                    {"options", "{ sections: (string | { sketch: string, profile?: string } | { point: string })[], layer: string, ruled?: boolean }",
                     "sections in order: a sketch name (its only closed loop), {sketch, profile} (the loop through that "
                     "entity), or {point: anchor} as the first or last section (the loft ends in a tip); ruled: flat "
                     "faces between consecutive sections instead of a smooth skin", false}},
           .returns = "FeatureDescription",
           .summary = "Describe a loft: a solid skinned through outlines on different planes",
           .description = "Makes a solid through two or more sections [FT-7]: closed outlines in sketches on separate "
                          "planes (often parallel planes, but any planes), or a point anchor at either end. Corresponding "
                          "curves are matched in loop order, starting from each loop's first entity: give the sections "
                          "the same number of curves for a predictable skin. Each section is one outline; cut holes "
                          "with a separate feature or modifier. Side faces are labelled by the first section's "
                          "entities (role side); the first and last sections are the start and end faces. A pyramid or "
                          "a camera's viewing frustum is a loft from {point: \"lens_point\"} to a rectangle.",
           .reply = "a description to pass to add_feature.",
           .errors = {},
           .guides = {"sketches"},
           .example = "return loft(\"nozzle\", {sections: [\"inlet\", \"outlet\"], layer: \"solid\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string name = argString(ctx, a, 0, "name");
               QJSValue o = argObject(ctx, a, 1, "options", false);
               QJSValue m = cloneObject(ctx, o);
               m.setProperty("feature", "loft");
               m.setProperty("name", QString::fromStdString(name));
               return m;
           }});

    r.add({.name = "bevel",
           .category = "features",
           .readOnly = true,
           .args = {{"name", "string", "feature name", false},
                    {"options", "{ faces: string | string[], hinge: string, angle: number | string, layer: string }",
                     "faces: faces query anchors, the faces to slope; hinge: a faces query anchor naming one planar "
                     "face, or a plane anchor: where the sloped faces keep their place; angle in deg or an expression, "
                     "how far each face tilts from where it is (positive removes material)", false}},
           .returns = "FeatureDescription",
           .summary = "Describe a bevel: slope whole faces about a hinge plane",
           .description = "Tilts each selected face about the line where it meets the hinge plane [FT-8], so that the "
                          "whole face slopes (a chamfer only cuts off a strip along an edge). Typical: the side faces of "
                          "a plate, hinged on its top face, sloped 30deg to make a bevelled edge; or a cylinder's side "
                          "hinged on its base, which becomes a cone. Neighbouring faces are extended or trimmed to meet "
                          "the sloped ones. The faces keep their labels. A face parallel to the hinge plane cannot be "
                          "tilted about it; an angle so large that a face vanishes is rejected.",
           .reply = "a description to pass to add_feature.",
           .errors = {},
           .guides = {"labels"},
           .example = "return bevel(\"edge_bevel\", {faces: \"plate_sides\", hinge: \"plate_top\", angle: 30, layer: \"solid\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string name = argString(ctx, a, 0, "name");
               QJSValue o = argObject(ctx, a, 1, "options", false);
               QJSValue m = cloneObject(ctx, o);
               m.setProperty("feature", "bevel");
               m.setProperty("name", QString::fromStdString(name));
               return m;
           }});

    r.add({.name = "add_feature",
           .category = "features",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"feature", "FeatureDescription", "from extrude(), revolve(), sweep(), loft(), fillet(), chamfer() or bevel()", false},
                    {"options", "{ doc?: string, requires?: string, before?: string, after?: string, replace?: boolean }",
                     "optional doc and condition; before / after: another feature or modifier, to place this step "
                     "there in the build order (default: at the end); replace: true changes the existing feature "
                     "of that name in place", true}},
           .returns = "{ ok: true }",
           .summary = "Add a feature (makes geometry in a layer)",
           .description = "Adds a feature. Its result goes into the named layer [FT-6] and fuses with what that layer "
                          "holds at this step. Features and modifiers form one build order [BLD-1]: each works on the "
                          "geometry left by the steps before it (a boss added after a cavity cut stays; one added "
                          "before is cut away). The geometry is built and validated when the script ends; problems are named "
                          "then (open profiles, missing layers or materials, kernel failures).\n\n"
                          "To change a feature (its distance, profile, sketch, layer...), call add_feature again with the "
                          "same name and {replace: true}: the new description replaces the old one and keeps its place "
                          "in the build order, its doc, condition and notes (give doc / requires / before / after to "
                          "change those too). Do not remove and re-add it: a re-added feature goes to the end of the build "
                          "order, after cuts it used to come before.",
           .reply = "{ ok: true }, with replaced: true when it replaced a feature.",
           .errors = {"unknown sketch or layer", "duplicate feature name", "distance with a wrong unit"},
           .guides = {"sketches", "layers"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"The body\");\n"
                    "create_sketch(\"Main\", \"base_profile\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"base_profile\", circle(\"rim\", {radius: 20}));",
           .example = "add_feature(\"Main\", extrude(\"disc\", {sketch: \"base_profile\", distance: 5, layer: \"solid\"}));",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue o = argObject(ctx, a, 1, "feature", false);
               QJSValue opts = argObject(ctx, a, 2, "options");
               std::string type = field(o, "feature").value_or("");
               if (type != "extrude" && type != "revolve" && type != "sweep" && type != "loft" && type != "fillet" &&
                   type != "chamfer" && type != "bevel")
                   throw badArgument(ctx, "expected a feature built with extrude(), revolve(), sweep(), loft(), fillet(), chamfer() or bevel()");
               Component& c = ctx.editComponent(comp);
               Feature f;
               f.type = type;
               f.name = field(o, "name").value_or("");
               requireIdentifier(ctx, f.name, "a feature");
               // {replace: true} [BLD-1]: the feature of that name is replaced in place; it keeps its step in
               // the build order (unless before / after is given), its doc, condition and notes (unless given).
               const bool replace = boolField(opts, "replace");
               int oldIndex = -1;
               for (size_t i = 0; i < c.features.size(); ++i)
                   if (c.features[i].name == f.name) oldIndex = int(i);
               if (replace && oldIndex < 0) {
                   std::string names;
                   for (auto& x : c.features) names += (names.empty() ? "" : ", ") + q(x.name);
                   throw reject("unknown_member", "add_feature: " + q(comp) + " has no feature " + q(f.name) + " to replace" +
                                    (names.empty() ? std::string() : "; its features are " + names),
                                "without `replace` it is added as a new feature", "sketches");
               }
               if (!replace && oldIndex >= 0)
                   throw reject("duplicate_name", "add_feature: " + q(comp) + " already has a feature " + q(f.name),
                                "to change it in place, keeping its place in the build order: add_feature(C, ..., "
                                "{replace: true})", "sketches");
               if (replace) {
                   const Feature& old = c.features[size_t(oldIndex)];
                   f.doc = old.doc;
                   f.requires_ = old.requires_;
                   f.notes = old.notes;
               }
               auto commit = [&](Feature& nf) {
                   applyCommonOptions(opts, nf);
                   if (!replace) {
                       nf.step = placeStep(ctx, c, opts);
                       c.features.push_back(nf);
                       return reply(ctx, {{"ok", true}});
                   }
                   const bool moved = field(opts, "before") || field(opts, "after");
                   nf.step = moved ? placeStep(ctx, c, opts, nf.name) : c.features[size_t(oldIndex)].step;
                   c.features[size_t(oldIndex)] = nf;
                   return reply(ctx, {{"ok", true}, {"replaced", true}});
               };
               f.sketch = field(o, "sketch").value_or("");
               f.layer = field(o, "layer").value_or("");
               if (!c.layer(f.layer)) throw reject("unknown_layer", "add_feature: " + q(comp) + " has no layer " + q(f.layer),
                                                   "declare it with declare_layer", "layers");
               if (type == "fillet" || type == "chamfer") {
                   // [FT-4] Edges from query anchors; checked against the geometry when the script ends.
                   QJSValue e = o.property("edges");
                   if (e.isString()) f.edges = {e.toString().toStdString()};
                   else f.edges = stringListField(ctx, o, "edges");
                   if (f.edges.empty()) throw badArgument(ctx, type + " needs `edges`: the name of an edges query anchor (declare_query)");
                   for (auto& n : f.edges) {
                       const Anchor* an = c.anchor(n);
                       if (!an || an->type != "edges")
                           throw reject("unknown_anchor", "add_feature: " + q(n) + " is not an edges query anchor of " + q(comp),
                                        "declare it first: declare_query(C, edges(\"" + n + "\", {of: ...}), doc)", "labels");
                   }
                   QJSValue v = o.property(type == "fillet" ? "radius" : "distance");
                   if (v.isUndefined()) throw badArgument(ctx, type == "fillet" ? "a fillet needs a radius" : "a chamfer needs a distance");
                   if (type == "fillet") f.radius = valueText(ctx, v, "mm", "radius");
                   else f.distance = valueText(ctx, v, "mm", "distance");
                   return commit(f);
               }
               if (type == "bevel") {
                   // [FT-8] Faces from query anchors, a hinge plane; checked against the geometry when the script ends.
                   QJSValue fv = o.property("faces");
                   if (fv.isString()) f.faces = {fv.toString().toStdString()};
                   else f.faces = stringListField(ctx, o, "faces");
                   if (f.faces.empty()) throw badArgument(ctx, "a bevel needs `faces`: the name of a faces query anchor (declare_query)");
                   for (auto& n : f.faces) {
                       const Anchor* an = c.anchor(n);
                       if (!an || an->type != "faces")
                           throw reject("unknown_anchor", "add_feature: " + q(n) + " is not a faces query anchor of " + q(comp),
                                        "declare it first: declare_query(C, faces(\"" + n + "\", {...}), doc)", "labels");
                   }
                   f.hinge = field(o, "hinge").value_or("");
                   if (f.hinge.empty())
                       throw badArgument(ctx, "a bevel needs a `hinge`: a faces query anchor naming one planar face, or a plane anchor");
                   QJSValue ang = o.property("angle");
                   if (ang.isUndefined()) throw badArgument(ctx, "a bevel needs an angle");
                   f.angle = valueText(ctx, ang, "deg", "angle");
                   return commit(f);
               }
               if (type == "loft") {
                   // [FT-7] Sections: sketch names, {sketch, profile}, or {point} at either end.
                   QJSValue secs = o.property("sections");
                   const int n = secs.isArray() ? secs.property("length").toInt() : 0;
                   if (n < 2) throw badArgument(ctx, "a loft needs `sections`: at least two, in order");
                   for (int i = 0; i < n; ++i) {
                       QJSValue s = secs.property(quint32(i));
                       LoftSection sec;
                       if (s.isString()) sec.sketch = s.toString().toStdString();
                       else if (s.isObject()) {
                           sec.sketch = field(s, "sketch").value_or("");
                           sec.profile = field(s, "profile").value_or("");
                           sec.point = field(s, "point").value_or("");
                       }
                       const std::string where = "sections[" + std::to_string(i) + "]";
                       if (sec.point.empty() == sec.sketch.empty())
                           throw badArgument(ctx, where + " is a sketch name, {sketch, profile?} or {point}");
                       if (!sec.point.empty() && i != 0 && i != n - 1)
                           throw badArgument(ctx, where + ": a point may only be the first or the last section");
                       if (!sec.sketch.empty()) {
                           const Sketch* sk = c.sketch(sec.sketch);
                           if (!sk) throw reject("unknown_sketch", "add_feature: " + q(comp) + " has no sketch " + q(sec.sketch), {}, "sketches");
                           if (!sec.profile.empty() && !sk->entity(sec.profile))
                               throw reject("unknown_member", "add_feature: sketch " + q(sec.sketch) + " has no entity " + q(sec.profile), {}, "sketches");
                       }
                       f.sections.push_back(sec);
                   }
                   if (!f.sections.front().point.empty() && !f.sections.back().point.empty() && n == 2)
                       throw badArgument(ctx, "a loft needs at least one outline section between its points");
                   f.ruled = boolField(o, "ruled");
                   return commit(f);
               }
               if (!c.sketch(f.sketch)) throw reject("unknown_sketch", "add_feature: " + q(comp) + " has no sketch " + q(f.sketch), {}, "sketches");
               if (type == "sweep") {
                   QJSValue path = o.property("path");
                   f.pathSketch = field(path, "sketch").value_or("");
                   f.path = stringListField(ctx, path, "entities");
                   const Sketch* ps = c.sketch(f.pathSketch);
                   if (!ps) throw badArgument(ctx, "a sweep needs path: {sketch, entities}, with a sketch of " + q(comp));
                   if (f.path.empty()) throw badArgument(ctx, "path.entities lists the path's curves, in order from its start");
                   for (auto& n : f.path)
                       if (!ps->entity(n)) throw reject("unknown_member", "add_feature: sketch " + q(f.pathSketch) + " has no entity " + q(n), {}, "sketches");
               }
               f.profile = stringListField(ctx, o, "profile");
               f.symmetric = boolField(o, "symmetric");
               f.reverse = boolField(o, "reverse");
               f.extent = field(o, "extent").value_or("distance");
               if (f.extent != "distance" && f.extent != "through") throw badArgument(ctx, "extent is \"distance\" or \"through\"");
               if (type == "revolve") {
                   f.axis = field(o, "axis").value_or("");
                   if (f.axis.empty())
                       throw badArgument(ctx, "a revolve needs an axis: a line of the sketch, x_axis / y_axis of the sketch, or an axis anchor");
                   // A sketch line, the sketch's own axes, or any axis anchor (checked when the script ends).
                   QJSValue ang = o.property("angle");
                   if (!ang.isUndefined()) f.angle = valueText(ctx, ang, "deg", "angle");
               } else if (type == "extrude") {
               QJSValue d = o.property("distance");
               if (!d.isUndefined()) f.distance = valueText(ctx, d, "mm", "distance");
               else if (f.extent == "distance") throw badArgument(ctx, "an extrude needs a distance");
               QJSValue tp = o.property("taper");
               if (!tp.isUndefined()) {
                   if (f.extent == "through") throw badArgument(ctx, "a through extrude takes no taper");
                   f.taper = valueText(ctx, tp, "deg", "taper");
               }
               }
               for (auto& p : f.profile)
                   if (!c.sketch(f.sketch)->entity(p))
                       throw reject("unknown_member", "add_feature: sketch " + q(f.sketch) + " has no entity " + q(p), {}, "sketches");
               return commit(f);
           }});
}

} // namespace rc::api
