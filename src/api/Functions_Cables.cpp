// [CAB-*] Cables: a Component defines one (its section and wires); a route lays one through frames.
#include "api/Common.h"
#include "api/Convert.h"
#include "api/Motion.h"
#include "api/Registry.h"
#include "eval/ComponentSystem.h"
#include "geom/Cables.h"
#include "script/Sandbox.h"

#include <QJSValueIterator>
#include <cmath>

namespace rc::api {

namespace {

const char* kCableSetup =
    "create_material(\"materials::wire_black\", \"#202020\", \"Wire insulation, black\");\n"
    "create_material(\"materials::wire_red\", \"#C02020\", \"Wire insulation, red\");\n"
    "create_component(\"Lead\", \"A two-wire ribbon lead. It runs along X; the ribbon is across Y.\", {supply_method: \"none\"});\n"
    "create_sketch(\"Lead\", \"section\", \"origin.yz\");\n"
    "add_sketch_entity(\"Lead\", \"section\", circle(\"black\", {centre: [-0.635, 0], radius: 0.55}));\n"
    "add_sketch_entity(\"Lead\", \"section\", circle(\"red\", {centre: [0.635, 0], radius: 0.55}));\n"
    "define_cable(\"Lead\", \"section\", [{entity: \"black\", material: \"materials::wire_black\"},\n"
    "                                    {entity: \"red\", material: \"materials::wire_red\"}]);\n";

const char* kRouteSetup =
    "declare_anchor(\"Main\", \"start_frame\", \"frame\", analytic(\"origin\"), \"Where the lead starts; X along it\");\n"
    "declare_anchor(\"Main\", \"corner_frame\", \"frame\", analytic(\"translate(origin, 20mm, 0mm, 0mm)\"), \"The corner the lead turns at\");\n"
    "declare_anchor(\"Main\", \"end_frame\", \"frame\", analytic(\"translate(origin, 20mm, 15mm, 0mm)\"), \"Where the lead ends\");\n";

std::string ribbonKind(double axisToRibbon) {
    const double d = axisToRibbon * 180 / M_PI;
    return d < 30 ? "flat" : d > 60 ? "edgewise" : "mixed";
}

double toDeg(double rad) { return rad * 180 / M_PI; }

} // namespace

void registerCableFunctions(Registry& r) {
    r.add({.name = "define_cable",
           .category = "cables",
           .readOnly = false,
           .args = {{"component", "string", "qualified name: the Component that is the cable's library entry", false},
                    {"section", "string", "a sketch of the Component on a plane normal to its X axis (origin.yz): one circle or closed loop per wire", false},
                    {"wires", "{ entity: string, material: string }[]", "each wire: a circle of the section, or any entity of a closed loop of it (that loop), and its material (the colour)", false},
                    {"options", "{ min_bend_radius?: { flat?: number | string, edgewise?: number | string }, max_twist?: number }",
                     "limits from the datasheet, checked on every route (not given: not checked): the smallest bend radius of the "
                     "innermost wire's centre line, bent flat (through the ribbon's thickness) and edgewise (across its width), "
                     "in mm or a length expression; the fastest twist in deg per mm", true}},
           .returns = "{ ok: true, wires: number }",
           .summary = "Make a Component a cable definition: its section and wires [CAB-1]",
           .description = "A cable is defined once, in a library Component, and laid many times by routes [CAB-2]. Its "
                          "section is a sketch on a plane normal to the Component's X axis, with one circle per wire: "
                          "the cable runs along X and its ribbon lies across Y (draw the circles side by side along the "
                          "sketch's x, which is the Component's Y on origin.yz). Each wire names a circle and a material; "
                          "[CAB-8] a wire may also be any other closed loop, named by any of its entities (as extrude's "
                          "profile): a jacketed cable drawn as its jacket alone, e.g. a flat oval of two lines and two "
                          "arcs, or a rounded rectangle for a flat flex cable, is one body instead of many circles. "
                          "the wires are drawn in the material's colour. Calling it again replaces the definition. A "
                          "cable is not part of the bill of materials. Limits [CAB-6]: min_bend_radius (flat and edgewise; a "
                          "bend between the two is held to a blend of both) and max_twist are checked on every route by "
                          "check_design and the Problems pane, as warnings (cable_bend_too_tight, cable_twist_too_fast).",
           .reply = "{ ok: true, wires: the number of wires }.",
           .errors = {"unknown sketch", "a wire that is neither a circle nor part of a closed loop of the section", "two wires in one loop", "unknown material"},
           .guides = {"cables"},
           .setup = "create_material(\"materials::wire_black\", \"#202020\", \"Wire insulation, black\");\n"
                    "create_component(\"Lead\", \"A one-wire lead. It runs along X.\", {supply_method: \"none\"});\n"
                    "create_sketch(\"Lead\", \"section\", \"origin.yz\");\n"
                    "add_sketch_entity(\"Lead\", \"section\", circle(\"black\", {centre: [0, 0], radius: 0.55}));",
           .example = "return define_cable(\"Lead\", \"section\", [{entity: \"black\", material: \"materials::wire_black\"}]);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string section = argString(ctx, a, 1, "section");
               QJSValue list = a.size() > 2 ? a[2] : QJSValue();
               if (!isArrayLike(list)) throw badArgument(ctx, "wires must be an array of { entity, material }");
               Component& c = ctx.editComponent(comp);
               const Sketch* sk = c.sketch(section);
               if (!sk) throw reject("unknown_member", "define_cable: " + q(comp) + " has no sketch " + q(section), {}, "cables");
               CableDef d;
               d.section = section;
               bool loops = false;
               const int n = list.property("length").toInt();
               for (int i = 0; i < n; ++i) {
                   QJSValue w = list.property(quint32(i));
                   CableWire cw{field(w, "entity").value_or(""), field(w, "material").value_or("")};
                   const SketchEntity* e = sk->entity(cw.entity);
                   if (!e || e->kind == EntityKind::Point || e->construction)
                       throw reject("invalid_argument", "define_cable: wire " + q(cw.entity) + " is not a curve of sketch " + q(section),
                                    "one circle per wire, or any entity of a closed loop (that loop is the wire)", "cables");
                   if (e->kind != EntityKind::Circle) loops = true;
                   if (!ctx.project.material(cw.material))
                       throw reject("unknown_material", "define_cable: there is no material " + q(cw.material),
                                    "create_material makes one (a name and a colour)", "layers");
                   for (auto& o : d.wires)
                       if (o.entity == cw.entity) throw badArgument(ctx, "wire " + q(cw.entity) + " is listed twice");
                   d.wires.push_back(cw);
               }
               if (d.wires.empty()) throw badArgument(ctx, "a cable needs at least one wire");
               QJSValue opts = argObject(ctx, a, 3, "options");
               if (!opts.isUndefined()) {
                   QJSValue mb = opts.property("min_bend_radius");
                   if (!mb.isUndefined()) {
                       if (!mb.isObject()) throw badArgument(ctx, "min_bend_radius is { flat?, edgewise? } (mm or length expressions)");
                       if (QJSValue f = mb.property("flat"); !f.isUndefined()) d.minBendFlat = valueText(ctx, f, "mm", "min_bend_radius.flat");
                       if (QJSValue e = mb.property("edgewise"); !e.isUndefined())
                           d.minBendEdgewise = valueText(ctx, e, "mm", "min_bend_radius.edgewise");
                   }
                   if (QJSValue t = opts.property("max_twist"); !t.isUndefined()) {
                       if (!t.isNumber() || t.toNumber() <= 0) throw badArgument(ctx, "max_twist is a positive number of degrees per mm");
                       d.maxTwist = expr::formatNumber(t.toNumber());
                   }
               }
               c.cable = d;
               // [CAB-8] A loop is found on the solved sketch: check now that each one closes.
               if (loops) {
                   std::string why;
                   if (!geom::cableSection(ctx.project, comp, why))
                       throw reject("invalid_argument", "define_cable: " + why,
                                    "close the loop with coincident constraints on its end points, and name each loop once", "cables");
               }
               return reply(ctx, {{"ok", true}, {"wires", int(d.wires.size())}});
           }});

    r.add({.name = "add_route",
           .category = "cables",
           .readOnly = false,
           .args = {{"component", "string", "qualified name: the Component that holds both ends (and the frames on the way)", false},
                    {"name", "string", "route name: say which cable and where (\"knee_lead\")", false},
                    {"route", "{ cable: string, from: string, via?: ({ anchor: string, bend_radius: number | string } | { anchor: string, through: true })[], "
                              "to: string, length?: number | string, requires?: string }",
                     "cable: a Component with define_cable; from, to: frame anchors (own, or \"instance.exposed_frame\"); via, in "
                     "order: a corner the cable rounds (bend_radius of its centre line, mm or expression: the cable passes inside the "
                     "frame's origin), or a through frame (through: true: the cable passes through its origin along its +X); length: "
                     "the physical cable's length, if it has a fixed one (checked: cable_too_short)", false},
                    {"doc", "string", "what the cable connects and which way it goes", false}},
           .returns = "{ ok: true, length: number }",
           .summary = "Lay a cable through frames: straight runs rounded at corners, curves through through frames [CAB-2, CAB-7]",
           .description = "A route lays a cable from one frame to another. Between frames the cable runs straight; at each "
                          "via it turns on an arc of the given bend radius, so the via's origin is the corner the arc "
                          "rounds (the cable passes inside it), not a point on the cable. The frames' Y axes say which "
                          "way the ribbon lies across; the cable twists evenly from one frame to the next (at most half a "
                          "turn between two). A through frame (through: true) is different [CAB-7]: the cable passes "
                          "through its origin, along its +X; between a through frame and its neighbour (from, to or another "
                          "through frame, not a corner) the cable is a smooth curve leaving and arriving along both frames' X "
                          "(a cubic Bezier): use them where a cable crosses a joint, so the curve follows every pose. Use "
                          "get_route for the length, the bends and curves (flat or edgewise) and the twist. The wires are "
                          "bodies (`<route>.<wire>`) shown in the views and recomputed at every pose; check_design tests "
                          "them for interference (touching allowed), and the cable's limits and the route's length as "
                          "warnings [CAB-6]; not across motion yet, and not in the bill of materials or exports. "
                          "remove_member(component, \"route\", name) removes a route.",
           .reply = "{ ok: true, length: centre-line length in mm at the current values }.",
           .errors = {"duplicate name", "not a cable", "an anchor that is not a frame", "bends that do not fit between their frames",
                      "a bend tighter than the cable (a wire would fold)"},
           .guides = {"cables"},
           .setup = std::string(kCableSetup) + kRouteSetup,
           .example = "return add_route(\"Main\", \"lead\", {cable: \"Lead\", from: \"start_frame\",\n"
                      "    via: [{anchor: \"corner_frame\", bend_radius: 5}], to: \"end_frame\"}, \"Lead along X, then up Y\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               QJSValue spec = argObject(ctx, a, 2, "route", false);
               std::string doc = argString(ctx, a, 3, "doc");
               requireIdentifier(ctx, name, "a route");
               requireDoc(ctx, doc, "a route");
               Component& c = ctx.editComponent(comp);
               requireUnique(ctx, c.routes, name, "route", q(comp));
               Route rt;
               rt.name = name;
               rt.doc = doc;
               rt.cable = field(spec, "cable").value_or("");
               rt.from = field(spec, "from").value_or("");
               rt.to = field(spec, "to").value_or("");
               if (auto rq = field(spec, "requires")) rt.requires_ = *rq;
               if (QJSValue len = spec.property("length"); !len.isUndefined()) rt.length = valueText(ctx, len, "mm", "length");
               if (rt.from.empty() || rt.to.empty()) throw badArgument(ctx, "a route needs from and to (frame anchors)");
               const Component* cable = ctx.project.component(rt.cable);
               if (!cable || !cable->cable)
                   throw reject("not_a_cable", "add_route: " + q(rt.cable) + " is not a cable definition",
                                "define_cable gives a Component a section and wires", "cables");
               QJSValue via = spec.property("via");
               if (!via.isUndefined()) {
                   if (!isArrayLike(via)) throw badArgument(ctx, "via must be an array of { anchor, bend_radius } or { anchor, through: true }");
                   const int n = via.property("length").toInt();
                   for (int i = 0; i < n; ++i) {
                       QJSValue v = via.property(quint32(i));
                       RouteVia rv;
                       rv.anchor = field(v, "anchor").value_or("");
                       if (rv.anchor.empty()) throw badArgument(ctx, "each via needs an anchor");
                       QJSValue br = v.property("bend_radius");
                       rv.through = v.property("through").toBool();
                       if (rv.through && !br.isUndefined())
                           throw badArgument(ctx, "via " + q(rv.anchor) + " is a corner (bend_radius) or a through frame (through: true), not both");
                       if (!rv.through) {
                           if (br.isUndefined())
                               throw badArgument(ctx, "via " + q(rv.anchor) + " needs a bend_radius (a corner it rounds) or through: true "
                                                      "(a frame it passes through)");
                           rv.bendRadius = valueText(ctx, br, "mm", "bend_radius");
                       }
                       rt.via.push_back(rv);
                   }
               }
               insertSorted(c.routes, rt);
               // The path now, so a route that cannot be laid is refused with the reason.
               eval::ComponentSystem cs(ctx.project, c, ctx.project.resolvedFor(comp));
               std::vector<Problem> problems;
               std::string why;
               auto section = geom::cableSection(ctx.project, rt.cable, why);
               if (!section) throw reject("route_invalid", "add_route: " + why, {}, "cables");
               auto path = geom::routePath(cs, rt, &*section, problems);
               if (!path) throw Rejection(problems.front());
               return reply(ctx, {{"ok", true}, {"length", path->length}});
           }});

    r.add({.name = "get_route",
           .category = "cables",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"route", "string", "a route of the Component, or \"instance/route\" for one inside an instance", false},
                    {"options", "{ pose?: string | object, points?: boolean }",
                     "pose: a pose name or joint values (default home); points: also the centre line (points), its direction (along) and the ribbon's Y (across), in the Component's frame", true}},
           .returns = "{ cable, length, length_limit?, bends: [...], twists: [...], kinks?, min_flat_bend_radius?, min_edgewise_bend_radius?, max_twist_rate, max_twist?, start_angle, end_angle }",
           .summary = "A route's length, bends and twist [CAB-3, CAB-4]",
           .description = "Measures a laid cable at a pose. Each bend reports its radius, how far it turns and how the "
                          "ribbon lies in it: flat (bent through its thickness, the easy way), edgewise (bent across its "
                          "width, the stiff way) or mixed, with the angle between the bend's axis and the ribbon's Y. "
                          "Each twist is the turn of the ribbon about the direction of travel between two consecutive "
                          "frames. A curve [CAB-7] (between a through frame and its neighbour) is listed among the bends with "
                          "`to`, its tightest radius and its total turn. With the cable's limits [CAB-6], each bend has its "
                          "`limit` and `margin` (innermost - limit; negative: too tight). start_angle and end_angle compare the "
                          "first and last runs with the X axes of `from` and `to` (0 when the cable leaves and arrives along "
                          "them); kinks: through frames a straight run meets off their X. Without a route length, `length` is "
                          "simply what the cable needs: measure it to size a cable made to measure.",
           .reply = "{ cable, length (mm), length_limit? (the route's length, mm), bends: [{ kind: corner | curve, via, to? "
                    "(a curve's end frame), radius (mm; a curve: its tightest), angle (deg), ribbon: flat | edgewise | mixed, "
                    "axis_to_ribbon (deg), innermost (mm: the smallest radius a wire's centre line takes), limit?, margin? (mm) }], "
                    "twists: [{ from, to, angle (deg, signed about the direction of travel), length (mm), rate (deg/mm) }], "
                    "kinks?: [{ via, angle (deg) }], min_flat_bend_radius?, min_edgewise_bend_radius? (mm), max_twist_rate (deg/mm), "
                    "max_twist? (the cable's limit), start_angle, end_angle (deg), points?: [[x, y, z], ...] (mm), along?, "
                    "across?: unit vectors at each point }.",
           .errors = {"unknown route", "a route that cannot be laid at this pose"},
           .guides = {"cables"},
           .setup = std::string(kCableSetup) + kRouteSetup +
                    "add_route(\"Main\", \"lead\", {cable: \"Lead\", from: \"start_frame\", via: [{anchor: \"corner_frame\", "
                    "bend_radius: 5}], to: \"end_frame\"}, \"Lead along X, then up Y\");",
           .example = "return get_route(\"Main\", \"lead\").bends[0].ribbon;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string path = argString(ctx, a, 1, "route");
               QJSValue opts = argObject(ctx, a, 2, "options");
               ctx.component(comp);
               std::string inst, name = path;
               if (auto sl = path.rfind('/'); sl != std::string::npos) {
                   inst = path.substr(0, sl);
                   name = path.substr(sl + 1);
               }
               auto csp = systemAtPose(ctx, comp, opts.isUndefined() ? QJSValue() : opts.property("pose"));
               const eval::ComponentSystem* sub = inst.empty() ? csp.get() : csp->systemAt(inst);
               if (!sub) throw reject("unknown_item", "get_route: " + q(comp) + " has no instance " + q(inst), {}, "cables");
               const Route* rt = sub->component().route(name);
               if (!rt) {
                   std::string list;
                   for (auto& o : sub->component().routes) list += (list.empty() ? "" : ", ") + q(o.name);
                   throw reject("unknown_member", "get_route: " + q(sub->component().qualifiedName) + " has no route " + q(name) +
                                                      (list.empty() ? std::string("; it has none") : "; its routes are " + list),
                                {}, "cables");
               }
               std::string why;
               auto section = geom::cableSection(ctx.project, rt->cable, why);
               if (!section) throw reject("route_invalid", "get_route: " + why, {}, "cables");
               std::vector<Problem> problems;
               auto rp = geom::routePath(const_cast<eval::ComponentSystem&>(*sub), *rt, &*section, problems);
               if (!rp) throw Rejection(problems.front());
               QVariantList bends, twists;
               double minFlat = -1, minEdge = -1, maxRate = 0;
               for (auto& b : rp->bends) {
                   std::string kind = ribbonKind(b.axisToRibbon);
                   if (kind == "flat") minFlat = minFlat < 0 ? b.radius : std::min(minFlat, b.radius);
                   if (kind == "edgewise") minEdge = minEdge < 0 ? b.radius : std::min(minEdge, b.radius);
                   QVariantMap bm{{"kind", b.to.empty() ? "corner" : "curve"},
                                  {"via", QString::fromStdString(b.via)},
                                  {"radius", b.radius},
                                  {"angle", toDeg(b.angle)},
                                  {"ribbon", QString::fromStdString(kind)},
                                  {"axis_to_ribbon", toDeg(b.axisToRibbon)},
                                  {"innermost", b.innermost}};
                   if (!b.to.empty()) bm["to"] = QString::fromStdString(b.to);
                   if (double lim = section->minBendAt(b.axisToRibbon); lim >= 0) {
                       bm["limit"] = lim;
                       bm["margin"] = b.innermost - lim;
                   }
                   bends.push_back(bm);
               }
               for (auto& t : rp->twists) {
                   double rate = t.length > 1e-9 ? std::abs(toDeg(t.angle)) / t.length : 0;
                   maxRate = std::max(maxRate, rate);
                   twists.push_back(QVariantMap{{"from", QString::fromStdString(t.from)},
                                                {"to", QString::fromStdString(t.to)},
                                                {"angle", toDeg(t.angle)},
                                                {"length", t.length},
                                                {"rate", rate}});
               }
               QVariantMap out{{"cable", QString::fromStdString(rt->cable)},
                               {"length", rp->length},
                               {"bends", bends},
                               {"twists", twists},
                               {"max_twist_rate", maxRate},
                               {"start_angle", toDeg(rp->startAngle)},
                               {"end_angle", toDeg(rp->endAngle)}};
               if (minFlat >= 0) out["min_flat_bend_radius"] = minFlat;
               if (section->maxTwist > 0) out["max_twist"] = section->maxTwist;
               if (!rp->kinks.empty()) {
                   QVariantList kl;
                   for (auto& [v, k] : rp->kinks) kl.push_back(QVariantMap{{"via", QString::fromStdString(v)}, {"angle", toDeg(k)}});
                   out["kinks"] = kl;
               }
               if (!rt->length.empty()) {
                   try {
                       out["length_limit"] = const_cast<eval::ComponentSystem&>(*sub).evaluateScalar(rt->length, expr::kLength, "route length");
                   } catch (const Rejection&) {
                   }
               }
               if (minEdge >= 0) out["min_edgewise_bend_radius"] = minEdge;
               if (boolField(opts, "points")) {
                   Eigen::Matrix3d R;
                   Eigen::Vector3d t;
                   sub->worldTransform(R, t);
                   QVariantList pts, across, along;
                   for (size_t i = 0; i < rp->p.size(); ++i) {
                       Eigen::Vector3d w = R * rp->p[i] + t, y = R * rp->y[i], x = R * rp->x[i];
                       pts.push_back(QVariantList{w.x(), w.y(), w.z()});
                       across.push_back(QVariantList{y.x(), y.y(), y.z()});
                       along.push_back(QVariantList{x.x(), x.y(), x.z()});
                   }
                   out["points"] = pts;
                   out["across"] = across;
                   out["along"] = along;
               }
               return reply(ctx, out);
           }});
}

} // namespace rc::api
