// Composition: instances, bindings, moving instances, exposing through levels,
// the instance tree; and measuring: measure, get_bounding_box, render_view.
#include "eval/Poses.h"
#include "api/Common.h"
#include "render/Blueprints.h"
#include "api/Motion.h"
#include "eval/Anchors.h"
#include "eval/Validate.h"
#include "expr/Ast.h"
#include "geom/Build.h"
#include "render/ComponentView.h"
#include "api/PrintExport.h"

#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRep_Tool.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shape.hxx>

#include <Eigen/Geometry>
#include <QJSValueIterator>
#include <cmath>
#include <cstdio>
#include <functional>

namespace rc::api {

namespace {

QVariantList vec(const Eigen::Vector3d& v) {
    auto c = [](double x) { return std::fabs(x) < 1e-12 ? 0.0 : x; };
    return QVariantList{c(v.x()), c(v.y()), c(v.z())};
}

// Does `of` contain `qn`, directly or through other Components?
bool contains(const Project& p, const std::string& of, const std::string& qn, std::set<std::string>& seen) {
    if (of == qn) return true;
    if (!seen.insert(of).second) return false;
    const Component* c = p.component(of);
    if (!c) return false;
    for (auto& in : c->instances)
        if (contains(p, in.component, qn, seen)) return true;
    return false;
}

QVariantMap exposedSummary(const Component& c) {
    QVariantList dims, anchors, layers;
    for (auto& e : c.exposures) {
        QString n = QString::fromStdString(e.as);
        if (e.kind == "dimension") dims.push_back(n);
        else if (e.kind == "anchor") anchors.push_back(n);
        else if (e.kind == "layer") layers.push_back(n);
    }
    return QVariantMap{{"dimensions", dims}, {"anchors", anchors}, {"layers", layers}};
}

std::string bindingText(script::CallContext& ctx, const Component& child, const std::string& param, const QJSValue& v) {
    const Parameter* p = child.parameter(param);
    if (!p) {
        std::vector<std::string> names;
        for (auto& x : child.parameters) names.push_back(x.name);
        std::string m = ctx.currentFunction + ": " + child.qualifiedName + " has no parameter " + q(param);
        auto sug = expr::suggestNames(param, names);
        if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
        throw reject("unknown_parameter", m, {}, "instances");
    }
    if (p->type == "boolean" && v.isBool()) return v.toBool() ? "true" : "false";
    if (p->type == "enum_set" && isArrayLike(v)) {
        std::string s;
        int n = v.property("length").toInt();
        for (int i = 0; i < n; ++i) s += (i ? "," : "") + v.property(quint32(i)).toString().toStdString();
        return s;
    }
    if (p->type == "number") return valueText(ctx, v, p->unit.empty() ? "" : p->unit.c_str(), "the binding");
    return v.toString().toStdString();
}

QVariantMap transformMap(const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
    Eigen::AngleAxisd aa(R);
    QVariantList rows;
    for (int i = 0; i < 3; ++i) rows.push_back(vec(R.row(i).transpose()));
    return QVariantMap{{"translation", vec(t)},
                       {"rotation", rows},
                       {"axis", vec(aa.angle() > 1e-12 ? aa.axis() : Eigen::Vector3d::UnitZ())},
                       {"angle_deg", aa.angle() * 180.0 / M_PI}};
}

std::string bodyKey(const geom::Body& b) { return b.instance.empty() ? b.name : b.instance + "/" + b.name; }

// A measurement operand: an anchor expression, or { instance | layer | body } for bodies.
struct Operand {
    std::string text;
    bool body = false;
    bool query = false;                  // a query anchor: `shape` holds its faces or edges
    std::optional<eval::Placement> anchor;
    TopoDS_Compound shape;
};

Operand operand(script::CallContext& ctx, eval::ComponentSystem& cs, std::optional<geom::BuildResult>& built,
                const QJSValue& v, const char* what) {
    Operand o;
    if (v.isString()) {
        o.text = v.toString().toStdString();
        // [QRY-7] A query anchor: one planar face is a plane; one straight or circular edge, or one
        // cylindrical face, is an axis; anything else is measured as geometry, like a body.
        const Anchor* an = cs.component().anchor(o.text);
        if (an && (an->type == "faces" || an->type == "edges")) {
            if (!built) {
                geom::BuildOptions bo;
                bo.tessellate = false;
                built = geom::build(ctx.project, cs, bo);
            }
            std::vector<geom::QueryBody> qbodies;
            auto found = geom::queryMatches(cs.component(), o.text, *built, qbodies);
            if (found.empty())
                throw reject("reference_broken", ctx.currentFunction + ": query anchor " + q(o.text) + " finds nothing now", {}, "labels");
            o.query = true;
            {
                BRep_Builder bb;
                bb.MakeCompound(o.shape);
                for (auto& m : found) bb.Add(o.shape, m.shape);
            }
            if (found.size() == 1) {
                eval::Placement pl;
                const TopoDS_Shape& s = found[0].shape;
                Eigen::Vector3d c(found[0].centre[0], found[0].centre[1], found[0].centre[2]);
                auto toE = [](const gp_XYZ& x) { return Eigen::Vector3d(x.X(), x.Y(), x.Z()); };
                try {
                    if (s.ShapeType() == TopAbs_FACE) {
                        BRepAdaptor_Surface sf(TopoDS::Face(s));
                        if (sf.GetType() == GeomAbs_Plane) {
                            pl.type = "plane";
                            pl.origin = c;
                            pl.z = toE(sf.Plane().Axis().Direction().XYZ());
                            if (s.Orientation() == TopAbs_REVERSED) pl.z = -pl.z;
                            o.anchor = pl;
                        } else if (sf.GetType() == GeomAbs_Cylinder) {
                            pl.type = "axis";
                            pl.origin = toE(sf.Cylinder().Axis().Location().XYZ());
                            pl.z = toE(sf.Cylinder().Axis().Direction().XYZ());
                            o.anchor = pl;
                        }
                    } else {
                        BRepAdaptor_Curve cv(TopoDS::Edge(s));
                        if (cv.GetType() == GeomAbs_Line) {
                            pl.type = "axis";
                            pl.origin = c;
                            pl.z = toE(cv.Line().Direction().XYZ());
                            o.anchor = pl;
                        } else if (cv.GetType() == GeomAbs_Circle) {
                            pl.type = "axis";
                            pl.origin = toE(cv.Circle().Location().XYZ());
                            pl.z = toE(cv.Circle().Axis().Direction().XYZ());
                            o.anchor = pl;
                        }
                    }
                } catch (const Standard_Failure&) {
                }
                if (o.anchor) {
                    pl = *o.anchor;
                    pl.x = pl.z.unitOrthogonal();
                    pl.y = pl.z.cross(pl.x);
                    o.anchor = pl;
                    return o;
                }
            }
            o.body = true;
            return o;
        }
        o.anchor = cs.anchors().evaluate(o.text, std::string(what) + " " + q(o.text));
        return o;
    }
    if (!v.isObject()) throw badArgument(ctx, std::string(what) + " must be an anchor (string) or { instance | layer | body }");
    if (!built) {
        geom::BuildOptions bo;
        bo.tessellate = false;
        built = geom::build(ctx.project, cs, bo);
    }
    std::string inst = field(v, "instance").value_or(""), layer = field(v, "layer").value_or(""),
                body = field(v, "body").value_or("");
    o.body = true;
    o.text = !body.empty() ? body : !inst.empty() ? inst : layer;
    BRep_Builder bb;
    bb.MakeCompound(o.shape);
    int n = 0;
    for (auto& b : built->bodies) {
        bool hit = (!body.empty() && bodyKey(b) == body) ||
                   (!inst.empty() && (b.instance == inst || b.instance.rfind(inst + "/", 0) == 0) &&
                    (layer.empty() || b.layer == layer)) ||
                   (inst.empty() && body.empty() && !layer.empty() && b.instance.empty() && b.layer == layer);
        // An instance means its parts, like get_bounding_box: construction and reference bodies (a hole's
        // cutting cylinder, a keep-out) only when their layer or body is named or include_construction is set.
        if (hit && body.empty() && layer.empty() && (b.construction || b.reference) &&
            !boolField(v, "include_construction"))
            hit = false;
        if (hit && b.shape) {
            bb.Add(o.shape, *b.shape);
            ++n;
        }
    }
    if (n == 0) {
        std::string list;
        for (auto& b : built->bodies) list += (list.empty() ? "" : ", ") + q(bodyKey(b));
        throw reject("unknown_item", ctx.currentFunction + ": no body matches " + q(o.text) + "; the bodies are " +
                                         (list.empty() ? std::string("none") : list),
                     {}, "views");
    }
    return o;
}

} // namespace

void registerInstanceFunctions(Registry& r) {
    r.add({.name = "add_instance",
           .category = "instances",
           .readOnly = false,
           .args = {{"component", "string", "the Component that will contain the instance", false},
                    {"name", "string", "instance name: what this part is here (\"left_wheel\", \"cyl\")", false},
                    {"of", "string", "qualified name of the Component to instantiate", false},
                    {"options", "{ doc: string, bind?: { [parameter]: number | string | boolean }, reference?: boolean, requires?: string, pose?: string, mirror?: \"origin.xy\" | \"origin.xz\" | \"origin.yz\" }",
                     "doc (required): what the instance is for; bind: parameter values, as expressions over this "
                     "Component's parameters; reference: shown and measurable but not part of the product; mirror: "
                     "the mirror image of the Component across that plane of ITS OWN origin frame (guide "
                     "\"mirroring\": its frames become left-handed)", false}},
           .returns = "{ ok: true, design_dof_added: 6, exposes: { dimensions, anchors, layers } }",
           .summary = "Add an instance of another Component (an object of that class)",
           .description = "Adds an instance [INS-1]. It starts at the Component's origin with six free placement DOF "
                          "[INS-2]; mate it to place it (guide \"mates\"). Only the members the child exposes can be "
                          "used from here [EXP-6]; the reply lists them. A Component cannot contain itself, directly "
                          "or through others [CMP-3]. The child's free exposed dimensions become unknowns here "
                          "[SOL-3]. With `mirror` the instance is the Component's mirror image [MIR-1]: a different "
                          "manufactured part, whose frames are mirrored (left-handed) and cannot be fixed to ordinary "
                          "frames, and whose joints turn the other way; read guide \"mirroring\" first.",
           .reply = "{ ok: true, design_dof_added: 6, exposes: the child's public dimensions, anchors and layers }.",
           .errors = {"unknown Component (did you mean)", "Component cycle", "duplicate name", "unknown parameter",
                      "missing doc"},
           .guides = {"instances", "mates"},
           .setup = "create_component(\"parts::Peg\", \"A peg. Origin at the bottom centre, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"parts::Peg\", \"base_frame\", \"frame\", \"origin\", \"Bottom centre, Z up\");\n"
                    "expose_anchor(\"parts::Peg\", \"base_frame\");",
           .example = "return add_instance(\"Main\", \"peg\", \"parts::Peg\", {doc: \"The locating peg\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string of = argString(ctx, a, 2, "of");
               QJSValue opts = argObject(ctx, a, 3, "options", false);
               ctx.component(comp);
               const Component& child = ctx.component(of);
               std::set<std::string> seen;
               if (contains(ctx.project, of, comp, seen))
                   throw reject("cycle", "add_instance: " + q(of) + " contains " + q(comp) +
                                             " (directly or through other Components), so " + q(comp) +
                                             " cannot contain it [CMP-3]",
                                {}, "instances");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "an instance");
               requireUnique(ctx, c.instances, name, "instance", comp);
               if (c.sketch(name))
                   throw reject("duplicate_name", "add_instance: " + q(comp) + " has a sketch named " + q(name) +
                                                      "; an instance needs a different name, since both are written "
                                                      "`name.member`",
                                {}, "instances");
               Instance in;
               in.name = name;
               in.component = of;
               in.doc = field(opts, "doc").value_or("");
               requireDoc(ctx, in.doc, "an instance");
               in.reference = boolField(opts, "reference");
               in.requires_ = field(opts, "requires").value_or("");
               // [JX-4] Pinned to one of the child's poses: rigid here.
               in.pose = field(opts, "pose").value_or("");
               // [MIR-1] The plane is named explicitly; there is no default.
               in.mirror = field(opts, "mirror").value_or("");
               if (!in.mirror.empty() && eval::mirrorAxis(in.mirror) < 0)
                   throw reject("invalid_mirror",
                                "add_instance: mirror must be a plane of the Component's own origin frame: \"origin.xy\", "
                                "\"origin.xz\" or \"origin.yz\", not " + q(in.mirror) + " [MIR-1]",
                                "pick the plane the mirror image is reflected across, in the child's frame: for a part "
                                "built with +Y outward, origin.xz makes the other side's part", "mirroring");
               if (!in.pose.empty() && !eval::poseExists(ctx.project, child, in.pose))
                   throw reject("unknown_pose", "add_instance: " + eval::unknownPoseMessage(ctx.project, child, in.pose), {}, "joints");
               QJSValue bind = opts.property("bind");
               std::vector<std::string> order;
               for (auto& p : child.parameters) order.push_back(p.name);
               if (bind.isObject()) {
                   QJSValueIterator it(bind);
                   while (it.hasNext()) {
                       it.next();
                       std::string p = it.name().toStdString();
                       in.bindings.set(p, bindingText(ctx, child, p, it.value()), order);
                   }
               }
               insertSorted(c.instances, in);
               QVariantMap m{{"ok", true}, {"design_dof_added", 6}, {"exposes", exposedSummary(child)}};
               if (!in.mirror.empty()) {
                   // [MIR-4] Say what mirroring means here, every time.
                   m["mirrored"] = QString::fromStdString(
                       q(name) + " is the mirror image of " + q(of) + " across its own " + in.mirror +
                       ": a different manufactured part (exported as \"" + of + " (mirrored)\"). Its frames, origin "
                       "included, are mirrored (left-handed) frames: a fixed mate or a joint to an ordinary frame is "
                       "refused; mate it to mirror(<frame>, <plane>) or with points, axes and planes. Joints inside it "
                       "turn the other way seen from here: check get_mechanism's axes and remap when exposing. Guide "
                       "\"mirroring\".");
               }
               if (in.reference) m["note"] = "a reference instance: drawn ghosted, not part of the product";
               return reply(ctx, m);
           }});

    r.add({.name = "set_binding",
           .category = "instances",
           .readOnly = false,
           .args = {{"component", "string", "the Component that contains the instance", false},
                    {"instance", "string", "instance name", false},
                    {"parameter", "string", "a parameter of the instantiated Component", false},
                    {"value", "number | string | boolean | null", "an expression over this Component's parameters, "
                                                                    "an enum value; null removes the binding", false}},
           .returns = "{ ok: true }",
           .summary = "Bind (or unbind) a parameter of an instance",
           .description = "Parameters flow down [EVAL-1]: an instance's parameter is bound from the containing "
                          "Component's parameters, never from dimensions [EVAL-2]. Unbound parameters take their "
                          "default.",
           .reply = "{ ok: true }.",
           .errors = {"unknown instance or parameter", "a binding that refers to a dimension"},
           .guides = {"instances", "expressions"},
           .setup = "create_component(\"parts::Spacer\", \"A spacer. Origin at the bottom centre, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_parameter(\"parts::Spacer\", \"length\", \"number\", 10, \"Length\", {unit: \"mm\"});\n"
                    "add_instance(\"Main\", \"spacer\", \"parts::Spacer\", {doc: \"Spacer under the plate\"});",
           .example = "set_binding(\"Main\", \"spacer\", \"length\", 12);",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string inst = argString(ctx, a, 1, "instance");
               std::string param = argString(ctx, a, 2, "parameter");
               Component& c = ctx.editComponent(comp);
               Instance* in = c.instance(inst);
               if (!in) throw reject("unknown_instance", "set_binding: " + q(comp) + " has no instance " + q(inst), {}, "instances");
               const Component& child = ctx.component(in->component);
               if (a.size() < 4) throw badArgument(ctx, "argument `value` is missing");
               std::vector<std::string> order;
               for (auto& p : child.parameters) order.push_back(p.name);
               if (a[3].isNull()) in->bindings.erase(param);
               else in->bindings.set(param, bindingText(ctx, child, param, a[3]), order);
               return reply(ctx, {{"ok", true}});
           }});

    r.add({.name = "move_instance",
           .category = "instances",
           .readOnly = false,
           .args = {{"component", "string", "the Component that contains the instance", false},
                    {"instance", "string", "instance name", false},
                    {"move", "{ translate?: [x, y, z], rotate?: { axis: [x, y, z], angle: number | string } }",
                     "shift in mm and turn about the instance's origin (deg), in this Component's frame", false},
                    {"options", "{ candidate?: string }", "confirmation of an earlier proposal", true}},
           .returns = "{ design_dof: number, free?: string[], chosen?: string }",
           .summary = "Move a free instance (change its starting placement)",
           .description = "The model's equivalent of dragging [START-4]: changes only the instance's stored "
                          "placement, then solves to the nearest solution, so directions fixed by mates snap back. "
                          "Use it to bring an instance near the intended branch before a mate, or to set the value of "
                          "a placement DOF you leave free on purpose. If the solve moves anything else, it needs "
                          "confirmation [AMB-6].",
           .reply = "{ design_dof, free: remaining freedom, chosen }.",
           .errors = {"unknown instance", "not free (its mates fix the moved directions)", "no solution found",
                      "proposal (script aborted)"},
           .guides = {"instances", "ambiguity"},
           .setup = "create_component(\"parts::Peg\", \"A peg. Origin at the bottom centre, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "add_instance(\"Main\", \"peg\", \"parts::Peg\", {doc: \"The locating peg\"});",
           .example = "return move_instance(\"Main\", \"peg\", {translate: [0, 0, 10], rotate: {axis: [0, 0, 1], angle: 90}});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string inst = argString(ctx, a, 1, "instance");
               QJSValue mv = argObject(ctx, a, 2, "move", false);
               QJSValue opts = argObject(ctx, a, 3, "options");
               ctx.component(comp);
               ctx.touched.insert(comp);
               auto vec3 = [&](const QJSValue& v, const char* what) {
                   if (!isArrayLike(v) || v.property("length").toInt() != 3)
                       throw badArgument(ctx, std::string(what) + " must be [x, y, z]");
                   return Eigen::Vector3d(v.property(0).toNumber(), v.property(1).toNumber(), v.property(2).toNumber());
               };
               Eigen::Vector3d tr = Eigen::Vector3d::Zero();
               if (!mv.property("translate").isUndefined()) tr = vec3(mv.property("translate"), "translate");
               Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
               QJSValue rv = mv.property("rotate");
               if (!rv.isUndefined()) {
                   Eigen::Vector3d axis = vec3(rv.property("axis"), "rotate.axis");
                   if (axis.norm() < 1e-12) throw badArgument(ctx, "rotate.axis must not be zero");
                   double ang = numberIn(ctx, rv.property("angle"), "deg", "rotate.angle");
                   rot = Eigen::Quaterniond(Eigen::AngleAxisd(ang, axis.normalized()));
               }
               eval::Choice ch;
               ch.candidate = field(opts, "candidate");
               auto out = eval::moveInstance(ctx.project, comp, inst, tr, rot, ch);
               QVariantMap m{{"design_dof", out.dof.designDof}};
               if (out.dof.designDof > 0) {
                   QVariantList free;
                   for (auto& g : out.dof.groups) free.push_back(QString::fromStdString(g.text));
                   m["free"] = free;
               }
               if (!out.chosen.empty()) m["chosen"] = QString::fromStdString(out.chosen);
               return reply(ctx, m);
           }});

    r.add({.name = "expose_through",
           .category = "exposure",
           .readOnly = false,
           .args = {{"component", "string", "the top Component", false},
                    {"path", "string", "instance path and member: \"stack/cyl.radius\" (instances separated by /)", false},
                    {"options", "{ as?: string, kind?: \"dimension\" | \"anchor\" | \"layer\" }",
                     "public name at every level (default: the member's name); kind when the name is ambiguous", true}},
           .returns = "{ ok: true, exposed: string[] }",
           .summary = "Expose a deep member through several levels in one call",
           .description = "Encapsulation costs one exposure per level; this does them all [EXP-8]: it exposes the "
                          "member in its own Component (if not yet), then in every Component on the path, under the "
                          "same public name. Exposures that already exist with that name are kept.",
           .reply = "{ ok: true, exposed: \"Component: member as name\" for each exposure made }.",
           .errors = {"unknown instance on the path", "unknown member", "public name used for another member"},
           .guides = {"instances"},
           .setup = "create_component(\"parts::Pin\", \"A pin. Origin at its base, Z along it.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_dimension(\"parts::Pin\", \"length\", \"mm\", 8, \"Pin length\");\n"
                    "create_component(\"parts::Holder\", \"Holds a pin. Origin at the base.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "add_instance(\"parts::Holder\", \"pin\", \"parts::Pin\", {doc: \"The held pin\"});\n"
                    "add_instance(\"Main\", \"holder\", \"parts::Holder\", {doc: \"The pin holder\"});",
           .example = "return expose_through(\"Main\", \"holder/pin.length\", {as: \"pin_length\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string path = argString(ctx, a, 1, "path");
               QJSValue opts = argObject(ctx, a, 2, "options");
               auto dot = path.rfind('.');
               if (dot == std::string::npos) throw badArgument(ctx, "write the path as \"instance/instance.member\"");
               std::string instPath = path.substr(0, dot), member = path.substr(dot + 1);
               std::vector<std::string> insts;
               for (size_t s = 0;;) {
                   auto sl = instPath.find('/', s);
                   insts.push_back(instPath.substr(s, sl == std::string::npos ? std::string::npos : sl - s));
                   if (sl == std::string::npos) break;
                   s = sl + 1;
               }
               // The chain of Components from the top down.
               std::vector<std::string> chain{comp};
               for (auto& i : insts) {
                   const Component& c = ctx.component(chain.back());
                   const Instance* in = c.instance(i);
                   if (!in) throw reject("unknown_instance", "expose_through: " + q(chain.back()) + " has no instance " + q(i), {}, "instances");
                   chain.push_back(in->component);
               }
               const Component& leaf = ctx.component(chain.back());
               std::string kind = field(opts, "kind").value_or("");
               if (kind.empty()) {
                   if (leaf.dimension(member)) kind = "dimension";
                   else if (leaf.anchor(member)) kind = "anchor";
                   else if (leaf.layer(member)) kind = "layer";
                   else throw reject("unknown_member", "expose_through: " + q(chain.back()) + " has no dimension, anchor or layer " + q(member), {}, "instances");
               }
               std::string as = field(opts, "as").value_or(member);
               requireIdentifier(ctx, as, "a public name");
               QVariantList made;
               // Bottom up: the leaf exposes its member, each parent exposes the child's.
               std::string inner = member;
               for (size_t lvl = chain.size(); lvl-- > 0;) {
                   Component& c = ctx.editComponent(chain[lvl]);
                   std::string m = lvl + 1 == chain.size() ? member : insts[lvl] + "." + inner;
                   const Exposure* ex = c.exposure(kind, as);
                   if (ex && ex->member != m)
                       throw reject("duplicate_name", "expose_through: " + q(chain[lvl]) + " already exposes another " +
                                                          kind + " as " + q(as) + " (" + ex->member + ")",
                                    "choose another public name with {as}", "instances");
                   if (!ex) {
                       c.exposures.push_back(Exposure{kind, m, as, ""});
                       c.sortMembers();
                       made.push_back(QString::fromStdString(chain[lvl] + ": " + m + " as " + as));
                   }
                   inner = as;
               }
               return reply(ctx, {{"ok", true}, {"exposed", made}});
           }});

    r.add({.name = "get_instance_tree",
           .category = "instances",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false}},
           .returns = "{ name, component, reference?, origin, z_axis, x_axis, children }[]",
           .summary = "The instances of a Component, recursively, with their placements",
           .description = "Expands instances into the tree of [CMP-4]: every instance with its Component and its "
                          "solved placement in the top Component's frame.",
           .reply = "array of { name: instance path, component, reference, origin: [x,y,z] mm, x_axis, z_axis: unit "
                    "vectors of the instance's frame, children: the same, recursively }.",
           .errors = {"unknown Component", "the Component cannot be evaluated (named)"},
           .guides = {"instances"},
           .setup = "create_component(\"parts::Peg\", \"A peg. Origin at the bottom centre, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "add_instance(\"Main\", \"peg\", \"parts::Peg\", {doc: \"The locating peg\"});",
           .example = "return get_instance_tree(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               eval::ComponentSystem cs(ctx.project, ctx.component(comp), ctx.project.resolvedFor(comp));
               std::function<QVariantList(const eval::ComponentSystem&)> walk = [&](const eval::ComponentSystem& s) {
                   QVariantList out;
                   for (auto& n : s.childNames()) {
                       const eval::ComponentSystem* c = s.child(n);
                       Eigen::Matrix3d R;
                       Eigen::Vector3d t;
                       c->worldTransform(R, t);
                       QVariantMap m{{"name", QString::fromStdString(c->instancePath())},
                                     {"component", QString::fromStdString(c->component().qualifiedName)},
                                     {"origin", vec(t)},
                                     {"x_axis", vec(R.col(0))},
                                     {"z_axis", vec(R.col(2))}};
                       if (s.instanceDecl(n)->reference) m["reference"] = true;
                       auto kids = walk(*c);
                       if (!kids.isEmpty()) m["children"] = kids;
                       out.push_back(m);
                   }
                   return out;
               };
               return ctx.toJS(walk(cs));
           }});

    r.add({.name = "measure",
           .category = "views",
           .readOnly = true,
           .args = {{"component", "string", "the Component whose frame is used", false},
                    {"a", "string | { instance?: string, layer?: string, body?: string, include_construction?: boolean }",
                     "an anchor (\"cyl.top_frame\", \"tip_point\") or bodies; {instance} alone is its parts, "
                     "construction bodies only with include_construction", false},
                    {"b", "string | { instance?: string, layer?: string, body?: string, include_construction?: boolean }", "the same", false},
                    {"options", "{ pose?: string | object }", "a pose name or joint values ({pan: 30}); default home [ME-2]", true}},
           .returns = "{ distance?, signed_distance?, angle_deg?, min_distance?, transform?: { translation, rotation, axis, angle_deg } }",
           .summary = "Measure between anchors and bodies (numbers, not pictures)",
           .description = "Verification is numeric [PRI-5]. Between two points: the distance. Point and plane: the "
                          "signed distance (positive on the normal side). Point and axis: the distance to the line. "
                          "Two axes or planes: the angle between them and, if parallel, their distance. Two frames: "
                          "the distance between origins and the full transform of b in a's frame [ME-1]. With "
                          "bodies ({instance}, {layer}, {body}): the minimum distance (0 when they touch or overlap, or "
                          "when one is inside the other; then `inside` is true). {instance} alone means the instance's parts, as in "
                          "get_bounding_box: its construction bodies (a hole's cutting volume, a keep-out) count only with "
                          "{instance, include_construction: true}, or when you name their layer or body. A query anchor (declare_query) "
                          "works too [QRY-7]: one planar face is a plane, one straight or circular edge or one "
                          "cylindrical face is an axis (a circle's axis passes through its centre), anything else is "
                          "measured like a body. "
                          "There is no mass, volume or centre of mass [ME-4].",
           .reply = "distances in mm, angles in degrees; transform: translation [x,y,z] mm and rotation (3 rows) of b "
                    "in a's frame, and the same rotation as axis + angle_deg.",
           .errors = {"unknown anchor (did you mean)", "no body matches", "unknown pose or joint"},
           .guides = {"views", "anchors"},
           .setup = "declare_anchor(\"Main\", \"top_frame\", \"frame\", \"translate(origin, 0mm, 0mm, 20mm)\", \"Top centre, Z up\");",
           .example = "return measure(\"Main\", \"origin\", \"top_frame\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue opts = argObject(ctx, a, 3, "options");
               if (a.size() < 3) throw badArgument(ctx, "measure needs two operands");
               auto csp = systemAtPose(ctx, comp, opts.isUndefined() ? QJSValue() : opts.property("pose"));   // [ME-2]
               eval::ComponentSystem& cs = *csp;
               std::optional<geom::BuildResult> built;
               Operand A = operand(ctx, cs, built, a[1], "a"), B = operand(ctx, cs, built, a[2], "b");
               QVariantMap m;
               if (A.body || B.body) {
                   // Against bodies, a query anchor is its faces or edges, not its plane or axis.
                   TopoDS_Shape sa = A.body || A.query ? TopoDS_Shape(A.shape) : TopoDS_Shape(BRepBuilderAPI_MakeVertex(gp_Pnt(A.anchor->origin.x(), A.anchor->origin.y(), A.anchor->origin.z())).Vertex());
                   TopoDS_Shape sb = B.body || B.query ? TopoDS_Shape(B.shape) : TopoDS_Shape(BRepBuilderAPI_MakeVertex(gp_Pnt(B.anchor->origin.x(), B.anchor->origin.y(), B.anchor->origin.z())).Vertex());
                   BRepExtrema_DistShapeShape d(sa, sb);
                   if (!d.IsDone()) throw reject("kernel_failure", "measure: the minimum distance could not be computed", {}, "views");
                   // The kernel measures between boundaries: a point inside a body, or a body inside
                   // another, is at distance 0, not at the distance to the nearest face.
                   auto inside = [](const TopoDS_Shape& solidShape, const gp_Pnt& p) {
                       for (TopExp_Explorer ex(solidShape, TopAbs_SOLID); ex.More(); ex.Next()) {
                           BRepClass3d_SolidClassifier cls(ex.Current(), p, 1e-7);
                           if (cls.State() == TopAbs_IN) return true;
                       }
                       return false;
                   };
                   auto vertexOf = [](const TopoDS_Shape& s) {
                       TopExp_Explorer ex(s, TopAbs_VERTEX);
                       return ex.More() ? BRep_Tool::Pnt(TopoDS::Vertex(ex.Current())) : gp_Pnt();
                   };
                   bool contained = (B.body && inside(sb, vertexOf(sa))) || (A.body && inside(sa, vertexOf(sb)));
                   m["min_distance"] = contained ? 0.0 : d.Value();
                   if (contained) m["inside"] = true;
                   if (d.NbSolution() > 0) {
                       auto p1 = d.PointOnShape1(1), p2 = d.PointOnShape2(1);
                       m["closest_a"] = vec(Eigen::Vector3d(p1.X(), p1.Y(), p1.Z()));
                       m["closest_b"] = vec(Eigen::Vector3d(p2.X(), p2.Y(), p2.Z()));
                   }
                   return reply(ctx, m);
               }
               const eval::Placement& pa = *A.anchor;
               const eval::Placement& pb = *B.anchor;
               auto deg = [](double r) { return r * 180.0 / M_PI; };
               auto lineDist = [](const Eigen::Vector3d& p, const eval::Placement& l) {
                   Eigen::Vector3d d = p - l.origin;
                   return (d - l.z * d.dot(l.z)).norm();
               };
               bool aDir = pa.type == "axis" || pa.type == "plane", bDir = pb.type == "axis" || pb.type == "plane";
               if (pa.type == "frame" && pb.type == "frame") {
                   Eigen::Matrix3d Ra, Rb;
                   Ra << pa.x, pa.y, pa.z;
                   Rb << pb.x, pb.y, pb.z;
                   m["distance"] = (pb.origin - pa.origin).norm();
                   m["transform"] = transformMap(Ra.transpose() * Rb, Ra.transpose() * (pb.origin - pa.origin));
               } else if (aDir && bDir) {
                   double c = std::clamp(pa.z.dot(pb.z), -1.0, 1.0);
                   double ang = std::acos(c);
                   if (pa.type != pb.type) ang = std::fabs(M_PI / 2 - ang);   // axis to plane
                   m["angle_deg"] = deg(ang);
                   bool parallel = pa.z.cross(pb.z).norm() < 1e-9;
                   if (parallel && pa.type == "plane" && pb.type == "plane") m["distance"] = std::fabs((pb.origin - pa.origin).dot(pa.z));
                   else if (parallel && pa.type == "axis" && pb.type == "axis") m["distance"] = lineDist(pb.origin, pa);
                   else if (pa.type == "axis" && pb.type == "axis") {
                       Eigen::Vector3d n = pa.z.cross(pb.z).normalized();
                       m["distance"] = std::fabs((pb.origin - pa.origin).dot(n));   // between skew lines
                   }
               } else {
                   // At least one point (or frame used as its point).
                   const eval::Placement& p = aDir ? pb : pa;
                   const eval::Placement& o = aDir ? pa : pb;
                   if (o.type == "plane") {
                       double sd = (p.origin - o.origin).dot(o.z);
                       m["signed_distance"] = sd;
                       m["distance"] = std::fabs(sd);
                   } else if (o.type == "axis") m["distance"] = lineDist(p.origin, o);
                   else m["distance"] = (pb.origin - pa.origin).norm();
                   if (pa.type != "point" && pb.type != "point" && !aDir && !bDir) m["distance"] = (pb.origin - pa.origin).norm();
               }
               return reply(ctx, m);
           }});

    r.add({.name = "get_bounding_box",
           .category = "views",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ instance?: string, layer?: string, include_construction?: boolean, pose?: string | object }",
                     "limit to an instance (path) and/or a layer (own, or \"instance/layer\"); construction and reference "
                     "bodies count only when their layer is named or include_construction is true; pose: a pose name or joint values (default home)", true}},
           .returns = "{ min: number[3], max: number[3], size: number[3] }",
           .summary = "Axis-aligned bounding box in the Component's frame",
           .description = "The tight box around the selected bodies, in mm, in the Component's frame [ME-3]. By default "
                          "only parts count (material layers of the product), not ghosted operands, keep-outs or "
                          "reference instances.",
           .reply = "{ min, max, size: [x, y, z] in mm }.",
           .errors = {"no body matches", "nothing built"},
           .guides = {"views"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"The body\");\n"
                    "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"base\", circle(\"rim\", {radius: 20}));\n"
                    "add_feature(\"Main\", extrude(\"disc\", {sketch: \"base\", distance: 5, layer: \"solid\"}));",
           .example = "return get_bounding_box(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue opts = argObject(ctx, a, 1, "options");

               std::string inst = field(opts, "instance").value_or(""), layer = field(opts, "layer").value_or("");
               // "instance/layer" in `layer`, as render_view's items write it.
               if (auto sl = layer.rfind('/'); sl != std::string::npos && inst.empty()) {
                   inst = layer.substr(0, sl);
                   layer = layer.substr(sl + 1);
               }
               bool construction = boolField(opts, "include_construction");
               auto csp = systemAtPose(ctx, comp, opts.isUndefined() ? QJSValue() : opts.property("pose"));   // [ME-3]
               eval::ComponentSystem& cs = *csp;
               geom::BuildOptions bo;
               bo.tessellate = false;
               auto built = geom::build(ctx.project, cs, bo);
               Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e300), hi = Eigen::Vector3d::Constant(-1e300);
               int n = 0;
               for (auto& b : built.bodies) {
                   if (!inst.empty() && b.instance != inst && b.instance.rfind(inst + "/", 0) != 0) continue;
                   if (!layer.empty() && b.layer != layer) continue;
                   if (inst.empty() && !layer.empty() && !b.instance.empty()) continue;
                   // Parts only, unless a construction layer is named or asked for: the ghosted
                   // operands and keep-outs are not part of the object's size.
                   if ((b.construction || b.reference) && layer.empty() && !construction) continue;
                   if (!b.route.empty() && layer.empty()) continue;   // [CAB-2] cables are not the object's size
                   lo = lo.cwiseMin(Eigen::Vector3d(b.bboxMin[0], b.bboxMin[1], b.bboxMin[2]));
                   hi = hi.cwiseMax(Eigen::Vector3d(b.bboxMax[0], b.bboxMax[1], b.bboxMax[2]));
                   ++n;
               }
               if (n == 0) {
                   std::string list;
                   for (auto& b : built.bodies) list += (list.empty() ? "" : ", ") + q(bodyKey(b));
                   throw reject("unknown_item", "get_bounding_box: no body matches in " + q(comp) + "; the bodies are " +
                                                    (list.empty() ? std::string("none") : list),
                                "select with {instance: \"box_a\"}, {layer: \"walls\"}, both, or {layer: \"box_a/walls\"}", "views");
               }
               return reply(ctx, {{"min", vec(lo)}, {"max", vec(hi)}, {"size", vec(hi - lo)}});
           }});

    r.add({.name = "list_blueprints",
           .category = "views",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ pose?: string | object }", "for a blueprint on a frame anchor that moves with a joint: a pose (default home)", true}},
           .returns = "{ name, doc, on, pixels: [w, h], width_mm, height_mm, mm_per_pixel, origin: [u, v], crop: [u0, v0, u1, v1], "
                      "scale?: { from, to, distance }, opacity, axes: { right, up, towards_viewer }, "
                      "corners: { top_left, top_right, bottom_left, bottom_right }, view }[]",
           .summary = "The Component's blueprints (reference images) and where they lie",
           .description = "Blueprints are reference images (technical drawings, photos) a Component carries to trace "
                          "geometry over [BP-1]; add them with the add_blueprint tool (not a script function: it reads "
                          "an image file). Each is listed with its placement: the plane it lies on (`on`: a standard "
                          "view through the origin, or a frame anchor), the image's right, up and towards-the-viewer "
                          "directions, its size in mm and mm per pixel, and the corners of the shown part (the crop) in "
                          "the Component's frame. `view` is what render_view takes to look straight at it "
                          "(\"front\", or \"blueprint:<name>\" for one on a frame anchor). Image coordinates are "
                          "normalised: (0, 0) the top-left corner of the whole file, (1, 1) the bottom-right.",
           .reply = "One entry per blueprint, by name (none: an empty list).",
           .errors = {"unknown Component", "unknown pose"},
           .guides = {"blueprints"},
           .example = "return list_blueprints(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue opts = argObject(ctx, a, 1, "options");
               const Component& c = ctx.component(comp);
               QVariantList out;
               if (c.blueprints.empty()) return ctx.toJS(QVariant(out));
               auto csp = systemAtPose(ctx, comp, opts.isUndefined() ? QJSValue() : opts.property("pose"));
               auto axisName = [](const Eigen::Vector3d& d) {
                   const char* n[] = {"X", "Y", "Z"};
                   for (int i = 0; i < 3; ++i)
                       if (std::fabs(d[i]) > 0.9999) return QString(d[i] > 0 ? "+" : "-") + n[i];
                   return QString("[%1, %2, %3]").arg(d.x(), 0, 'g', 6).arg(d.y(), 0, 'g', 6).arg(d.z(), 0, 'g', 6);
               };
               auto vec = [](const Eigen::Vector3d& v) { return QVariantList{v.x(), v.y(), v.z()}; };
               for (auto& b : c.blueprints) {
                   render::BlueprintPlane pl = render::blueprintPlane(b, csp->anchors());
                   const double s = b.mmPerPixel();
                   QVariantMap m{{"name", QString::fromStdString(b.name)},
                                 {"doc", QString::fromStdString(b.doc)},
                                 {"on", QString::fromStdString(b.on)},
                                 {"pixels", QVariantList{b.pixelWidth, b.pixelHeight}},
                                 {"width_mm", (b.crop[2] - b.crop[0]) * b.pixelWidth * s},
                                 {"height_mm", (b.crop[3] - b.crop[1]) * b.pixelHeight * s},
                                 {"whole_image_mm", QVariantList{b.width, b.pixelHeight * s}},
                                 {"mm_per_pixel", s},
                                 {"origin", QVariantList{b.originU, b.originV}},
                                 {"crop", QVariantList{b.crop[0], b.crop[1], b.crop[2], b.crop[3]}},
                                 {"opacity", b.opacity},
                                 {"axes", QVariantMap{{"right", axisName(pl.right)}, {"up", axisName(pl.up)},
                                                      {"towards_viewer", axisName(pl.back)}}},
                                 {"corners", QVariantMap{{"top_left", vec(render::blueprintPoint(b, pl, b.crop[0], b.crop[1]))},
                                                         {"top_right", vec(render::blueprintPoint(b, pl, b.crop[2], b.crop[1]))},
                                                         {"bottom_left", vec(render::blueprintPoint(b, pl, b.crop[0], b.crop[3]))},
                                                         {"bottom_right", vec(render::blueprintPoint(b, pl, b.crop[2], b.crop[3]))}}},
                                 {"view", QString::fromStdString(render::isStandardSide(b.on) ? b.on : "blueprint:" + b.name)}};
                   if (b.scalePoints.size() == 5)
                       m["scale"] = QVariantMap{{"from", QVariantList{b.scalePoints[0], b.scalePoints[1]}},
                                                {"to", QVariantList{b.scalePoints[2], b.scalePoints[3]}},
                                                {"distance", b.scalePoints[4]}};
                   out.push_back(m);
               }
               return ctx.toJS(QVariant(out));
           }});

    r.add({.name = "render_view",
           .category = "views",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options",
                     "{ view?: string, views?: string[], cameras?: { anchor?: string, eye?: string | [x,y,z], look_at?: string | [x,y,z], up?: [x,y,z], fov?: number, offset?: [x,y,z] }[], "
                     "width?: number, height?: number, items?: { [item]: { colour?, style?: \"solid\" | \"contour\", "
                     "occlude?: boolean, transparency?: number, highlight?: boolean, hidden?: boolean } }, anchors?: string[], "
                     "rulers?: { from: string, to: string, colour: string, label?: string }[], "
                     "highlight?: { query: string, colour: string, label?: string }[], section?: string, pose?: string | object, "
                     "poses?: (string | object)[], construction?: boolean, blueprints?: boolean | { opacity?: number, scene_opacity?: number, over?: boolean }, "
                     "region?: number[], as_printed?: boolean, print_faces?: boolean | string }",
                     "views: iso, front, back, top, bottom, left, right (default iso; guide \"views\" gives each one's "
                     "orientation, e.g. bottom keeps X to the right), or \"blueprint:<name>\" (straight at a blueprint); several give one tiled image; construction: true "
                     "shows construction layers (hidden by default; naming one in items shows it too)", true}},
           .returns = "{ handle: string, rulers: { label, from, to, true_mm, projected_mm: number[] }[] }",
           .summary = "Render 3D views; returns a handle for attach() and the ruler table",
           .description = "Draws the Component with its instances [RV-*]. Several cameras in one call are tiled into "
                          "one image [RV-1]; a camera can sit on a frame anchor, looking along its +z with +y up "
                          "[RV-2], or at an `eye` point; `look_at` (a point: an anchor expression or [x, y, z] mm) turns it "
                          "towards that point, `up` sets the image's up (default the frame's +y, else +Z), `fov` in degrees "
                          "(default 50; smaller zooms in) [RV-10]. `region` [u0, v0, u1, v1] (normalised, 0, 0 top left) zooms "
                          "every view onto that part of the image it would show without it, to see a detail [RV-11]. Items are an instance path (\"cyl\"), a layer of this Component (\"solid\") or "
                          "\"instance/layer\"; each can be recoloured, drawn as contour only, on top of everything, "
                          "transparent, highlighted or hidden [RV-3]. `section` cuts away everything on the normal "
                          "side of a plane anchor [RV-4]. `anchors` draws anchors with their names [RV-5]. Rulers "
                          "are drawn in the colour you give each one (required; distinct from each other and from the red, green and "
                          "blue of anchor axes), with only their label (A, B, ... unless you name them); their numbers are in "
                          "the reply: the true 3D distance and the distance as drawn in each image, so "
                          "foreshortening is never misread and no number is hidden by geometry [RV-6]. `highlight` shows query "
                          "anchors (declare_query): matched faces in the colour you give, matched edges as thick lines "
                          "drawn on top, and a letter at each match; the reply's `highlights` table says which letter is "
                          "which query and lists the labels it found [QRY-6]. `pose` draws a named pose or joint values; `poses` draws several, "
                          "the first normally and the others ghosted over it [RV-7]. Blueprints (the Component's reference images, "
                          "list_blueprints) appear behind the Component in an orthographic view looking straight at them: "
                          "their standard view, or view \"blueprint:<name>\" for any blueprint; `region` [u0, v0, u1, v1] (normalised image "
                          "coordinates, like add_blueprint's crop) zooms a blueprint view onto that part of its image, to read "
                          "small print [BP-7]; `blueprints` "
                          "false leaves them out, or sets their opacity (0..1), the scene's opacity over them (scene_opacity, to see the "
                          "drawing through the model) and over: true to draw them on top of the scene [BP-4]. `as_printed` draws each sliced "
                          "printed part as its toolpaths from the print plan's G-code (the part itself: no supports), coloured by "
                          "feature like the slicer's preview, mapped back onto every copy at the pose; the reply's `as_printed` lists "
                          "them (group, height, filament, grams) [PLAN-12]. `print_faces` (true, or a colour) outlines on top the face "
                          "each printed part stands on when printed. A query used by a fillet or chamfer is shown as found at "
                          "that feature's step (the edges it rounded away), with `at_step` naming the feature [QRY-11]. Reference instances and construction layers are "
                          "ghosted. Pass the reply (or its handle) to attach() to see the image [RV-9]. Views are drawn with "
                          "OpenGL, like the 3D window.",
           .reply = "{ handle: for attach(), rulers: per ruler its label, from, to, true_mm and projected_mm (one per "
                    "camera, in order), highlights?: per highlight its label, query, colour, kind, expected, found and "
                    "the labels it matched, at_step? (the fillet or chamfer whose input it shows), as_printed?: [{ part, group, "
                    "height_mm, filament_mm, grams?, stale? }], print_notes?: why some parts are not as printed }.",
           .errors = {"unknown view (the views are listed)", "unknown item (the bodies are listed)", "unknown anchor",
                      "size above the cap", "unknown pose or joint", "no OpenGL (no display)",
                      "ruler without a colour, or with one too close to another ruler's or to an axis colour"},
           .guides = {"views"},
           .setup = "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                    "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"The body\");\n"
                    "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"base\", circle(\"rim\", {radius: 20}));\n"
                    "add_feature(\"Main\", extrude(\"disc\", {sketch: \"base\", distance: 5, layer: \"solid\"}));\n"
                    "declare_anchor(\"Main\", \"top_centre\", \"point\", \"translate(origin, 0mm, 0mm, 5mm)\", \"Centre of the top face\");",
           .example = "const v = render_view(\"Main\", {views: [\"iso\", \"front\"], rulers: [{from: \"origin\", to: \"top_centre\", label: \"thickness\", colour: \"#E07000\"}]});\n"
                      "attach(v, \"The disc\");\nreturn v.rulers;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue o = argObject(ctx, a, 1, "options");
               render::ViewRequest req;
               req.width = int(numberField(o, "width").value_or(640));
               req.height = int(numberField(o, "height").value_or(480));
               if (req.width < 64 || req.height < 64 || req.width > script::kMaxImageSide || req.height > script::kMaxImageSide)
                   throw badArgument(ctx, "image size must be between 64 and " + std::to_string(script::kMaxImageSide) + " pixels per side [REP-7]");
               if (auto v = field(o, "view")) req.cameras.push_back(render::CameraSpec{*v});
               for (auto& v : stringListField(ctx, o, "views")) req.cameras.push_back(render::CameraSpec{v});
               QJSValue cams = o.property("cameras");
               auto vec3 = [](const QJSValue& v) -> std::optional<Eigen::Vector3d> {
                   if (!isArrayLike(v) || v.property("length").toInt() != 3) return std::nullopt;
                   Eigen::Vector3d p;
                   for (int k = 0; k < 3; ++k) {
                       if (!v.property(quint32(k)).isNumber()) return std::nullopt;
                       p[k] = v.property(quint32(k)).toNumber();
                   }
                   return p;
               };
               if (isArrayLike(cams)) {
                   int n = cams.property("length").toInt();
                   for (int i = 0; i < n; ++i) {
                       QJSValue c = cams.property(quint32(i));
                       render::CameraSpec cs;
                       cs.anchor = field(c, "anchor").value_or("");
                       // [RV-10] A point: an anchor expression, or [x, y, z] in mm.
                       auto pointField = [&](const char* key, std::string& expr, std::optional<Eigen::Vector3d>& xyz) {
                           QJSValue v = c.property(key);
                           if (v.isUndefined() || v.isNull()) return;
                           if (v.isString()) expr = v.toString().toStdString();
                           else if (auto p = vec3(v)) xyz = *p;
                           else throw badArgument(ctx, std::string("camera ") + key + " is an anchor expression (a point) or [x, y, z] in mm");
                       };
                       pointField("eye", cs.eye, cs.eyeAt);
                       pointField("look_at", cs.lookAt, cs.lookAtPoint);
                       const bool hasEye = !cs.eye.empty() || cs.eyeAt;
                       if (cs.anchor.empty() && !hasEye)
                           throw badArgument(ctx, "each camera needs an anchor (a frame) or an eye point with look_at");
                       if (!cs.anchor.empty() && hasEye)
                           throw badArgument(ctx, "a camera has an anchor (a frame) or an eye point, not both");
                       if (hasEye && cs.lookAt.empty() && !cs.lookAtPoint)
                           throw badArgument(ctx, "a camera with an eye point needs look_at (where it looks)");
                       cs.fovDeg = numberField(c, "fov").value_or(50);
                       if (cs.fovDeg <= 0.5 || cs.fovDeg >= 170) throw badArgument(ctx, "camera fov is in degrees, between 0.5 and 170");
                       QJSValue off = c.property("offset");
                       if (isArrayLike(off)) cs.offset = Eigen::Vector3d(off.property(0).toNumber(), off.property(1).toNumber(), off.property(2).toNumber());
                       if (QJSValue upv = c.property("up"); !upv.isUndefined()) {
                           auto u = vec3(upv);
                           if (!u || u->norm() < 1e-9) throw badArgument(ctx, "camera up is a direction [x, y, z]");
                           cs.up = *u;
                       }
                       req.cameras.push_back(cs);
                   }
               }
               if (req.cameras.size() > 6) throw badArgument(ctx, "at most 6 cameras per call");
               QJSValue items = o.property("items");
               if (items.isObject()) {
                   QJSValueIterator it(items);
                   while (it.hasNext()) {
                       it.next();
                       QJSValue s = it.value();
                       render::ItemStyle st;
                       if (auto c = field(s, "colour")) {
                           QColor col(QString::fromStdString(*c));
                           if (!col.isValid()) throw badArgument(ctx, "colour " + q(*c) + " is not a colour (use #RRGGBB)");
                           st.colour = col;
                       }
                       st.style = field(s, "style").value_or("solid");
                       if (st.style != "solid" && st.style != "contour") throw badArgument(ctx, "style is \"solid\" or \"contour\"");
                       st.occlude = boolField(s, "occlude", true);
                       st.transparency = numberField(s, "transparency").value_or(0);
                       st.highlight = boolField(s, "highlight");
                       st.hidden = boolField(s, "hidden");
                       req.items[it.name().toStdString()] = st;
                   }
               }
               req.anchors = stringListField(ctx, o, "anchors");
               req.showConstruction = boolField(o, "construction");
               QJSValue rulers = o.property("rulers");
               if (isArrayLike(rulers)) {
                   int n = rulers.property("length").toInt();
                   for (int i = 0; i < n; ++i) {
                       QJSValue rv = rulers.property(quint32(i));
                       render::RulerSpec rs;
                       rs.from = field(rv, "from").value_or("");
                       rs.to = field(rv, "to").value_or("");
                       if (rs.from.empty() || rs.to.empty()) throw badArgument(ctx, "each ruler needs from and to (point anchors)");
                       rs.label = field(rv, "label").value_or("");
                       // Each ruler has a colour of the caller's choice, distinct from the others and
                       // from the anchors' axis colours, so lines and labels cannot be confused.
                       auto c = field(rv, "colour");
                       if (!c) throw badArgument(ctx, "each ruler needs a colour, e.g. {from, to, colour: \"#E07000\"}; pick one per ruler, distinct from the others");
                       QColor col(QString::fromStdString(*c));
                       if (!col.isValid()) throw badArgument(ctx, "ruler colour " + q(*c) + " is not a colour (write #RRGGBB)");
                       auto dist = [](const QColor& a, const QColor& b) {
                           return std::sqrt(std::pow(a.red() - b.red(), 2) + std::pow(a.green() - b.green(), 2) + std::pow(a.blue() - b.blue(), 2));
                       };
                       const std::pair<const char*, QColor> axes[] = {{"x axes (#D22828)", QColor(210, 40, 40)},
                                                                      {"y axes (#28A028)", QColor(40, 160, 40)},
                                                                      {"z axes (#2846DC)", QColor(40, 70, 220)}};
                       for (auto& [what, ax] : axes)
                           if (dist(col, ax) < 60)
                               throw badArgument(ctx, "ruler colour " + q(*c) + " is too close to the colour of anchor " + what +
                                                          "; choose another, e.g. #E07000 (orange), #C000C0 (magenta), #008C8C (teal)");
                       for (auto& other : req.rulers)
                           if (other.colour && dist(col, *other.colour) < 60)
                               throw badArgument(ctx, "ruler colour " + q(*c) + " is too close to that of another ruler; give each ruler its own colour");
                       rs.colour = col;
                       req.rulers.push_back(rs);
                   }
               }
               // [QRY-6] Highlighted query anchors: a colour each, chosen by the caller, a letter in the image.
               QJSValue hl = o.property("highlight");
               if (!hl.isUndefined() && !isArrayLike(hl))
                   throw badArgument(ctx, "highlight is an array of { query, colour, label? }");
               if (isArrayLike(hl)) {
                   int n = hl.property("length").toInt();
                   for (int i = 0; i < n; ++i) {
                       QJSValue hv = hl.property(quint32(i));
                       render::HighlightSpec hs;
                       hs.query = field(hv, "query").value_or("");
                       if (hs.query.empty()) throw badArgument(ctx, "each highlight needs `query`: the name of a query anchor (declare_query)");
                       auto c = field(hv, "colour");
                       if (!c) throw badArgument(ctx, "each highlight needs a colour, e.g. {query: \"" + hs.query + "\", colour: \"#E07000\"}");
                       hs.colour = QColor(QString::fromStdString(*c));
                       if (!hs.colour.isValid()) throw badArgument(ctx, "highlight colour " + q(*c) + " is not a colour (write #RRGGBB)");
                       hs.label = field(hv, "label").value_or("");
                       req.highlights.push_back(hs);
                   }
               }
               req.section = field(o, "section").value_or("");
               req.title = comp;
               // [BP-7] Zoom on a region of a blueprint: [u0, v0, u1, v1], normalised like add_blueprint's crop.
               if (QJSValue rg = o.isUndefined() ? QJSValue() : o.property("region"); !rg.isUndefined()) {
                   if (!isArrayLike(rg) || rg.property("length").toInt() != 4)
                       throw badArgument(ctx, "region is [u0, v0, u1, v1]: the top-left and bottom-right corners, from 0 to 1, "
                                              "of the part of the image to show (of the blueprint's image in a blueprint view)");
                   std::array<double, 4> g{};
                   for (int i = 0; i < 4; ++i) {
                       QJSValue x = rg.property(quint32(i));
                       g[size_t(i)] = x.isNumber() ? x.toNumber() : -1;
                       if (g[size_t(i)] < 0 || g[size_t(i)] > 1)
                           throw badArgument(ctx, "region values are normalised image coordinates, from 0 to 1, not pixels or mm");
                   }
                   if (g[2] <= g[0] || g[3] <= g[1]) throw badArgument(ctx, "region: u1 must be greater than u0, and v1 greater than v0");
                   req.region = g;
               }
               // [BP-4] Blueprints: on by default; false, or how to blend them.
               if (QJSValue bp = o.isUndefined() ? QJSValue() : o.property("blueprints"); !bp.isUndefined()) {
                   if (bp.isBool()) req.blueprints = bp.toBool();
                   else if (bp.isObject()) {
                       if (auto v = numberField(bp, "opacity")) req.blueprintOpacity = std::clamp(*v, 0.0, 1.0);
                       if (auto v = numberField(bp, "scene_opacity")) req.sceneOpacity = std::clamp(*v, 0.0, 1.0);
                       req.blueprintsOver = boolField(bp, "over");
                   } else throw badArgument(ctx, "blueprints is true, false or { opacity?, scene_opacity?, over? }");
               }
               // [RV-7] A pose, or several: the first drawn normally, the others ghosted.
               QJSValue poses = o.isUndefined() ? QJSValue() : o.property("poses");
               std::vector<std::unique_ptr<eval::ComponentSystem>> ghosts;
               QJSValue first = o.isUndefined() ? QJSValue() : o.property("pose");
               if (!poses.isUndefined()) {
                   if (!isArrayLike(poses) || poses.property("length").toInt() < 1)
                       throw badArgument(ctx, "poses is a list of poses (names or {joint: value} objects)");
                   first = poses.property(0);
                   for (int i = 1; i < poses.property("length").toInt(); ++i) {
                       ghosts.push_back(systemAtPose(ctx, comp, poses.property(quint32(i))));
                       req.ghostPoses.push_back(ghosts.back().get());
                   }
               }
               // [PLAN-12] As printed: sliced parts drawn as their toolpaths; print faces outlined.
               const bool asPrintedOpt = boolField(o, "as_printed");
               std::optional<QColor> faceColour;
               if (QJSValue pf = o.isUndefined() ? QJSValue() : o.property("print_faces"); !pf.isUndefined()) {
                   if (pf.isBool()) {
                       if (pf.toBool()) faceColour = QColor("#E000E0");
                   } else if (pf.isString() && QColor(pf.toString()).isValid()) {
                       faceColour = QColor(pf.toString());
                   } else {
                       throw badArgument(ctx, "print_faces is true or a colour (#RRGGBB)");
                   }
               }
               std::map<std::string, render::ViewRequest::Replacement> replacements;   // by part id
               std::map<std::string, bom::PrintedPart> sliced;   // by part id: [BOM-10] the shape that was sliced
               std::multimap<std::string, std::pair<std::string, std::vector<std::string>>> partsOf;   // owner|layer|body -> id, copies
               QVariantList printedInfo, printNotes;
               bool rootIsProduct = false;
               if ((asPrintedOpt || faceColour) && ctx.bomStore) {
                   for (auto& root : ctx.bomStore->roots()) {
                       auto d = ctx.bomStore->get(root);
                       if (!d || !d->snapshot || !ctx.project.component(root)) continue;
                       rootIsProduct |= root == comp;
                       for (auto& p : d->snapshot->parts)
                           if (bom::isPrinted(p)) partsOf.insert({p.component + "|" + p.layer + "|" + p.body, {p.id, p.copies}});
                       if (asPrintedOpt) {
                           const bom::AsPrinted ap = bom::asPrinted(ctx.project, *d, root);
                           for (auto& n : ap.notes) printNotes.push_back(QString::fromStdString(n));
                           for (auto& [id, pp] : ap.parts) {
                               bom::PrintedPart shape;
                               shape.slicedMesh = pp.slicedMesh;
                               shape.slicedFrame = pp.slicedFrame;
                               sliced[id] = std::move(shape);
                               // Flat ribbons along the toolpaths (0.45 mm wide, in the bed's plane), one mesh per colour;
                               // the part itself (no supports).
                               std::map<int, geom::Mesh> byFeature;
                               const Eigen::Vector3d up(pp.up[0], pp.up[1], pp.up[2]);
                               for (auto& sg : pp.segments) {
                                   if (sg.feature == slicer::Feature::Support || sg.feature == slicer::Feature::SupportInterface) continue;
                                   const Eigen::Vector3d a(sg.a[0], sg.a[1], sg.a[2]), b(sg.b[0], sg.b[1], sg.b[2]);
                                   Eigen::Vector3d side = up.cross(b - a);
                                   if (side.norm() < 1e-9) continue;
                                   side = side.normalized() * 0.225;
                                   geom::Mesh& m = byFeature[int(sg.feature)];
                                   const unsigned base = unsigned(m.positions.size() / 3);
                                   for (const Eigen::Vector3d& v : {Eigen::Vector3d(a - side), Eigen::Vector3d(a + side), Eigen::Vector3d(b + side), Eigen::Vector3d(b - side)}) {
                                       m.positions.insert(m.positions.end(), {float(v.x()), float(v.y()), float(v.z())});
                                       m.normals.insert(m.normals.end(), {float(up.x()), float(up.y()), float(up.z())});
                                   }
                                   m.indices.insert(m.indices.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
                               }
                               auto& r = replacements[id];
                               for (auto& [f, m] : byFeature) {
                                   const auto c = slicer::featureColour(slicer::Feature(f));
                                   r.pieces.push_back({QColor::fromRgbF(c[0], c[1], c[2]), std::move(m)});
                               }
                               QVariantMap pi{{"part", QString::fromStdString(id)}, {"group", QString::fromStdString(pp.group)},
                                              {"height_mm", pp.height}, {"filament_mm", pp.filamentMm}};
                               if (pp.grams >= 0) pi["grams"] = pp.grams;
                               if (pp.stale) pi["stale"] = true;
                               printedInfo.push_back(pi);
                           }
                       }
                       if (faceColour)
                           for (auto& [id, f] : bom::printFaces(ctx.project, *d, root)) {
                               auto& r = replacements[id];
                               r.outlineColour = *faceColour;
                               for (auto& e : f.outline)
                                   r.outline.push_back({Eigen::Vector3d(e[0][0], e[0][1], e[0][2]), Eigen::Vector3d(e[1][0], e[1][1], e[1][2])});
                           }
                   }
                   req.replace = [&](const std::string& owner, const std::string& layer, const std::string& body,
                                     const std::string& instance, const geom::Mesh& mesh) -> const render::ViewRequest::Replacement* {
                       auto [lo, hi] = partsOf.equal_range(owner + "|" + layer + "|" + body);
                       // [BOM-10] Only on a body of the shape that was sliced (not its mirror image: a stale BOM).
                       auto isSliced = [&](const std::string& id) {
                           auto f = sliced.find(id);
                           return f != sliced.end() && bom::slicedShape(f->second, mesh);
                       };
                       const std::string* pick = nullptr;
                       for (auto it = lo; it != hi; ++it) {   // the variant with this copy (copies are named from the product)
                           const auto& copies = it->second.second;
                           if (rootIsProduct && std::find(copies.begin(), copies.end(), instance) != copies.end()) pick = &it->second.first;
                       }
                       if (pick) {
                           if (!isSliced(*pick)) return nullptr;
                       } else {   // a Component alone: the printed part of that shape
                           for (auto it = lo; it != hi && !pick; ++it)
                               if (isSliced(it->second.first)) pick = &it->second.first;
                       }
                       if (!pick) return nullptr;
                       auto r = replacements.find(*pick);
                       return r == replacements.end() ? nullptr : &r->second;
                   };
               }
               auto csp = systemAtPose(ctx, comp, first);
               eval::ComponentSystem& cs = *csp;
               auto res = render::renderComponent(ctx.project, cs, req);
               script::Image img;
               img.handle = "image:" + std::to_string(ctx.nextImage++);
               img.png = render::toPng(res.image);
               img.width = res.image.width();
               img.height = res.image.height();
               QVariantList table;
               for (size_t i = 0; i < req.rulers.size(); ++i) {
                   QVariantList proj;
                   for (auto& cam : res.rulers) proj.push_back(cam[i].projected);
                   QVariantMap m{{"label", QString::fromStdString(res.rulers[0][i].label)},
                                 {"from", QString::fromStdString(req.rulers[i].from)},
                                 {"to", QString::fromStdString(req.rulers[i].to)},
                                 {"true_mm", res.rulers[0][i].trueDistance},
                                 {"projected_mm", proj}};
                   table.push_back(m);
                   std::string cap = res.rulers[0][i].label + " = " + expr::formatNumber(res.rulers[0][i].trueDistance) + " mm";
                   std::string drawn;
                   for (size_t c = 0; c < res.rulers.size(); ++c)
                       if (std::fabs(res.rulers[c][i].projected - res.rulers[0][i].trueDistance) > 1e-6 * std::max(1.0, res.rulers[0][i].trueDistance)) {
                           std::string camName = c < req.cameras.size() ? (!req.cameras[c].view.empty() ? req.cameras[c].view : "camera " + std::to_string(c + 1)) : "view";
                           char buf[64];
                           std::snprintf(buf, sizeof buf, "%.4g", res.rulers[c][i].projected);
                           drawn += (drawn.empty() ? "" : ", ") + camName + " " + buf + " mm";
                       }
                   if (!drawn.empty()) cap += " (as drawn: " + drawn + ")";
                   img.caption += (img.caption.empty() ? "" : "; ") + cap;
               }
               QVariantList hlTable;
               for (auto& h : res.highlights) {
                   QVariantList ms;
                   for (auto& x : h.matches) ms.push_back(QString::fromStdString(x));
                   hlTable.push_back(QVariantMap{{"label", QString::fromStdString(h.label)},
                                                 {"query", QString::fromStdString(h.query)},
                                                 {"colour", h.colour.name()},
                                                 {"kind", QString::fromStdString(h.kind)},
                                                 {"expected", QString::fromStdString(h.expected)},
                                                 {"found", int(h.matches.size())},
                                                 {"matches", ms}});
                   if (!h.atStep.empty())
                       hlTable.back() = [&] {
                           auto x = hlTable.back().toMap();
                           x["at_step"] = QString::fromStdString(h.atStep);
                           return x;
                       }();
                   img.caption += (img.caption.empty() ? "" : "; ") + h.label + " = " + h.query + " (" +
                                  std::to_string(h.matches.size()) + " " + h.kind +
                                  (h.atStep.empty() ? "" : ", as found before " + h.atStep + " rounded them") + ")";
               }
               ctx.rendered.push_back(img);
               QVariantMap m{{"handle", QString::fromStdString(img.handle)}, {"rulers", table}};
               if (!hlTable.isEmpty()) m["highlights"] = hlTable;
               if (asPrintedOpt) {
                   m["as_printed"] = printedInfo;
                   if (printedInfo.isEmpty())
                       printNotes.push_back("no sliced part: the print groups' G-code is made by the user (View > Print Plan, Slice)");
               }
               if (!printNotes.isEmpty()) m["print_notes"] = printNotes;
               if (!res.blueprintsDrawn.empty()) {
                   QVariantList ids;
                   for (auto& id : res.blueprintsDrawn) ids.push_back(QString::fromStdString(id));
                   m["blueprints"] = ids;
               }
               if (!res.problems.empty()) {
                   QVariantList probs;
                   for (auto& p : res.problems) probs.push_back(QString::fromStdString(p.message));
                   m["problems"] = probs;
               }
               return reply(ctx, m);
           }});
}

} // namespace rc::api
