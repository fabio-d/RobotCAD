// Motion: joints, exposure of joints, poses, the mechanism, pose solving and
// motion checks [JNT-*, JX-*, POSE-*, GM-*, IK-*, CM-*].
#include "api/Motion.h"
#include "solver/Profile.h"
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <tuple>
#include <mutex>
#include "eval/Anchors.h"
#include "eval/Mechanism.h"
#include "eval/Poses.h"
#include "eval/Validate.h"
#include "expr/Ast.h"
#include "expr/Semantics.h"
#include "geom/Build.h"
#include "script/ViewerState.h"

#include <QJSValueIterator>
#include <atomic>
#include <QThread>
#include <QtConcurrent/QtConcurrentRun>
#include <cmath>
#include <set>

namespace rc::api {

namespace {

constexpr double kDeg = M_PI / 180.0;

double shown(const eval::JointRef& j, double v) { return j.angle ? v / kDeg : v; }

QVariantList v3(const Eigen::Vector3d& v) {
    auto c = [](double x) { return std::fabs(x) < 1e-9 ? 0.0 : std::round(x * 1e6) / 1e6; };
    return {c(v.x()), c(v.y()), c(v.z())};
}

std::string describeAxis(const Eigen::Vector3d& a) {
    static const char* names[3] = {"X", "Y", "Z"};
    for (int i = 0; i < 3; ++i)
        if (std::fabs(std::fabs(a[i]) - 1.0) < 1e-6) return std::string(a[i] > 0 ? "+" : "-") + names[i];
    char buf[96];
    std::snprintf(buf, sizeof buf, "(%.3g, %.3g, %.3g)", a.x(), a.y(), a.z());
    return buf;
}

eval::JointRef requireJoint(script::CallContext& ctx, const Component& c, const std::string& key) {
    std::string why;
    auto r = eval::resolveJoint(ctx.project, c, key, false, &why);
    if (!r) throw reject("unknown_joint", ctx.currentFunction + ": " + why, "get_mechanism lists the joints", "joints");
    return *r;
}

// A joint value: a number in degrees (angles) or millimetres, or text with a unit.
double jointValue(script::CallContext& ctx, const QJSValue& v, bool angle, const std::string& what) {
    return numberIn(ctx, v, angle ? "deg" : "mm", what.c_str());
}

// Range argument: [lo, hi] for a one-variable joint, or { variable: [lo, hi] }.
void readRanges(script::CallContext& ctx, const QJSValue& opts, Joint& j) {
    const auto* vars = jointVariables(j.type);
    QJSValue rv = opts.property("range");
    std::set<std::string> unbounded;
    QJSValue ub = opts.property("unbounded");
    if (ub.isBool() && ub.toBool())
        for (auto& v : *vars) unbounded.insert(v.suffix);
    else if (!ub.isUndefined())
        for (auto& s : stringListField(ctx, opts, "unbounded")) unbounded.insert(s);
    auto readPair = [&](const QJSValue& p, const eval::JointRef& ref, const std::string& var) {
        if (!isArrayLike(p) || p.property("length").toInt() != 2)
            throw badArgument(ctx, "range" + (var.empty() ? std::string() : " of `" + var + "`") + " must be [lo, hi]");
        JointRange r;
        r.lo = jointValue(ctx, p.property(0), ref.angle, "range");
        r.hi = jointValue(ctx, p.property(1), ref.angle, "range");
        if (!(r.lo < r.hi)) throw badArgument(ctx, "a range needs lo < hi");
        return r;
    };
    for (auto& v : *vars) {
        eval::JointRef ref;
        ref.angle = v.angle;
        if (unbounded.count(v.suffix)) {
            JointRange r;
            r.bounded = false;
            j.ranges[v.suffix] = r;
            continue;
        }
        if (v.suffix.empty() && isArrayLike(rv)) {
            j.ranges[""] = readPair(rv, ref, "");
            continue;
        }
        if (rv.isObject() && !isArrayLike(rv) && !rv.property(QString::fromStdString(v.suffix)).isUndefined()) {
            j.ranges[v.suffix] = readPair(rv.property(QString::fromStdString(v.suffix)), ref, v.suffix);
            continue;
        }
        std::string var = v.suffix.empty() ? j.name : j.name + "." + v.suffix;
        throw reject("range_required",
                     ctx.currentFunction + ": joint " + q(j.name) + " needs a range for " + q(var) + " [JNT-1]",
                     v.suffix.empty() ? "add {range: [-90, 90]} (degrees for angles, millimetres for slides), or {unbounded: true} for a wheel"
                                      : "add {range: {" + v.suffix + ": [lo, hi], ...}} or list it in {unbounded: [\"" + v.suffix + "\"]}",
                     "joints");
    }
}

void collectBodies(const geom::BuildResult& built, const eval::Mechanism& m, std::vector<QVariantList>& perLink) {
    perLink.assign(m.links.size(), {});
    for (auto& b : built.bodies) {
        int l = m.linkOf(b.instance);
        if (l < 0) continue;
        perLink[size_t(l)].push_back(QString::fromStdString(b.instance.empty() ? b.name : b.instance + "/" + b.name));
    }
}

// Deterministic samples for random mode [SCR-7].
struct Lcg {
    uint64_t s;
    double next() {
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        return double(s >> 11) / double(1ULL << 53);
    }
};

std::string pairKey(const Problem& p) {
    std::string k = p.code;
    for (auto& m : p.members) k += "|" + m;
    return k;
}

} // namespace

std::vector<PoseEntry> poseEntries(script::CallContext& ctx, const Component& comp, const QJSValue& values,
                                   const std::string& prefix) {
    std::vector<PoseEntry> out;
    if (!values.isObject() || isArrayLike(values))
        throw badArgument(ctx, "pose values must be an object such as {pan: 30, tilt: -10, gripper: \"open\"}");
    QJSValueIterator it(values);
    while (it.hasNext()) {
        it.next();
        std::string key = it.name().toStdString();
        QJSValue v = it.value();
        const Instance* inst = prefix.empty() ? comp.instance(key) : nullptr;
        if (inst && v.isString()) {
            const Component* cc = ctx.project.component(inst->component);
            std::string pn = v.toString().toStdString();
            if (cc && !eval::poseExists(ctx.project, *cc, pn))
                throw reject("unknown_pose", ctx.currentFunction + ": instance " + q(key) + ": " +
                                                 eval::unknownPoseMessage(ctx.project, *cc, pn), {}, "joints");
            PoseEntry e;
            e.instance = key;
            e.pose = pn;
            out.push_back(e);
            continue;
        }
        if (v.isObject() && !isArrayLike(v)) {
            // { instance: { exposed_joint: value } }
            for (auto& e : poseEntries(ctx, comp, v, prefix + key + ".")) out.push_back(e);
            continue;
        }
        auto ref = requireJoint(ctx, comp, prefix + key);
        PoseEntry e;
        e.joint = prefix + key;
        e.value = jointValue(ctx, v, ref.angle, "value of " + q(prefix + key));
        out.push_back(e);
    }
    return out;
}

std::map<std::string, double> targetPose(script::CallContext& ctx, const std::string& comp, const QJSValue& pose,
                                         std::vector<std::string>* outOfRange) {
    const Component& c = ctx.component(comp);
    std::vector<Problem> problems;
    std::map<std::string, double> values;
    if (pose.isUndefined() || pose.isNull()) values = eval::poseValues(ctx.project, c, "home", problems);
    else if (pose.isString()) {
        std::string pn = pose.toString().toStdString();
        if (!eval::poseExists(ctx.project, c, pn))
            throw reject("unknown_pose", ctx.currentFunction + ": " + eval::unknownPoseMessage(ctx.project, c, pn),
                         eval::reachablePoses(ctx.project, c).empty() ? "define_pose defines one" : "", "joints");
        values = eval::poseValues(ctx.project, c, pn, problems);
    } else {
        Component tmp = c;
        Pose p;
        p.name = "__given";
        p.entries = poseEntries(ctx, c, pose);
        tmp.poses.push_back(p);
        values = eval::poseValues(ctx.project, tmp, "__given", problems);
    }
    for (auto& p : problems)
        if (p.severity == Severity::Error) {
            std::string msg = p.message;
            const std::string given = "pose `__given`: ";   // the values passed in, not a pose of the design
            if (msg.rfind(given, 0) == 0) msg = msg.substr(given.size());
            if (outOfRange && p.code == "out_of_range") {
                outOfRange->push_back(msg);
                continue;
            }
            Problem x = p;
            x.message = ctx.currentFunction + ": " + msg;
            x.members.clear();
            throw Rejection{x};
        }
    return values;
}

namespace {
// [PERF-8] Solved poses, shared by every script and thread: posed measures, views and checks at a
// pose already reached skip the move. Key: the system's content key and the target. A hit sets the
// joint pins exactly as the move's last step does, so what follows is bit-identical.
// ROBOTCAD_POSE_CACHE=off disables it, =verify also moves and aborts on any difference.
struct PoseCache {
    std::mutex mutex;
    std::map<std::tuple<std::uint64_t, std::uint64_t, std::map<std::string, double>>, std::vector<double>> solved;
};
PoseCache& poseCache() {
    static PoseCache c;
    return c;
}
std::string poseCacheMode() {
    static const std::string m = [] { const char* e = std::getenv("ROBOTCAD_POSE_CACHE"); return std::string(e ? e : "on"); }();
    return m;
}
} // namespace

std::unique_ptr<eval::ComponentSystem> systemAtTarget(const Project& project, const std::string& comp,
                                                      const std::map<std::string, double>& target, double* residual) {
    const Component& c = *project.component(comp);
    auto cs = std::make_unique<eval::ComponentSystem>(project, c, project.resolvedFor(comp));
    const std::string mode = poseCacheMode();
    std::optional<std::tuple<std::uint64_t, std::uint64_t, std::map<std::string, double>>> key;
    std::optional<std::vector<double>> hit;
    if (mode != "off") {
        auto ck = cs->contentKey();
        key.emplace(ck.first, ck.second, target);
        std::lock_guard lock(poseCache().mutex);
        if (auto it = poseCache().solved.find(*key); it != poseCache().solved.end()) hit = it->second;
    }
    if (hit && mode != "verify") {
        solver::profile::add(solver::profile::PoseCacheHits);
        // The pins as moveToPose's last step leaves them (from + (v - from) * 1.0).
        auto from = cs->jointValues();
        for (auto& [k, v] : target)
            if (auto it = from.find(k); it != from.end()) cs->setJointValue(k, it->second + (v - it->second) * 1.0);
        cs->system().setValues(*hit);
        return cs;
    }
    solver::profile::add(solver::profile::PoseCacheMisses);
    auto r = cs->solve();
    if (r.converged) r = cs->moveToPose(target);
    if (!r.converged) {
        if (residual) *residual = r.residual;
        return nullptr;
    }
    if (key) {
        auto values = cs->system().values();
        if (hit && *hit != values) {
            std::fprintf(stderr, "ROBOTCAD_POSE_CACHE=verify: cached pose differs for %s\n", comp.c_str());
            std::abort();
        }
        std::lock_guard lock(poseCache().mutex);
        if (poseCache().solved.size() > 512) poseCache().solved.clear();
        poseCache().solved[*key] = std::move(values);
    }
    return cs;
}

std::unique_ptr<eval::ComponentSystem> systemAtPose(script::CallContext& ctx, const std::string& comp, const QJSValue& pose) {
    ctx.component(comp);
    auto target = targetPose(ctx, comp, pose);
    double residual = 0;
    auto cs = systemAtTarget(ctx.project, comp, target, &residual);
    if (!cs)
        throw reject("no_solution",
                     ctx.currentFunction + ": the mechanism of " + q(comp) + " could not be brought to this pose (residual " +
                         expr::formatNumber(residual) + ")",
                     "check the joint values and ranges; the move is already made in small steps, so the pose may be unreachable or the mechanism near a singular position", "joints");
    return cs;
}

QVariantMap jointValueMap(const Project& project, const Component& comp, const std::map<std::string, double>& values) {
    QVariantMap out;
    std::map<std::string, std::string> alias;   // canonical -> exposed name (own, or a child's: "head.pan")
    std::map<std::string, eval::JointRef> exposedRef;
    std::map<std::string, eval::JointRef> refs;
    for (auto& j : eval::allJoints(project, comp)) {
        refs[j.path()] = j;
        if (auto o = eval::outerJointName(project, comp, j.path())) {
            alias[j.path()] = o->first;
            exposedRef[o->first] = o->second;
        }
    }
    for (auto& [path, v] : values) {
        auto a = alias.find(path);
        if (a != alias.end()) {
            const auto& r = exposedRef[a->second];
            double outer = (v - r.offset) / r.scale;
            out[QString::fromStdString(a->second)] = std::round(shown(r, outer) * 1e6) / 1e6;
            continue;
        }
        auto it = refs.find(path);
        if (it == refs.end()) continue;
        out[QString::fromStdString(path)] = std::round(shown(it->second, v) * 1e6) / 1e6;
    }
    return out;
}

void registerMotionFunctions(Registry& r) {
    r.add({.name = "add_joint",
           .category = "motion",
           .readOnly = false,
           .args = {{"component", "string", "qualified name: the lowest Component that contains both anchors [JNT-7]", false},
                    {"name", "string", "joint name, e.g. \"shaft\", \"pan\"", false},
                    {"type", "\"revolute\" | \"prismatic\" | \"cylindrical\" | \"spherical\" | \"universal\" | \"planar\" | \"free\"", "joint type", false},
                    {"a", "string", "frame anchor on the fixed side, e.g. \"body.shaft_frame\"; its Z axis is the joint axis", false},
                    {"b", "string", "frame anchor on the moving side, e.g. \"horn.hub_frame\"", false},
                    {"options", "{ range?: [number, number] | { [variable]: [number, number] }, unbounded?: boolean | string[], motor?: boolean, torque?: number, doc: string }",
                     "range in degrees (angles) or mm (slides); unbounded for wheels and propellers; motor flag; torque: the motor's limit in N m "
                     "(angles) or N (slides), e.g. a servo's stall torque from its datasheet (motor joints only); doc required", false}},
           .returns = "{ ok: true, design_dof: number, joint_dof: number, mechanism: string }",
           .summary = "Declare a joint: deliberate motion between two links",
           .description = "A joint relates the links that carry anchors a and b [JNT-1]: b's frame is a's frame moved "
                          "by the joint variables. revolute: one angle about a's Z axis; prismatic: one slide along a's "
                          "Z; cylindrical: angle and slide; spherical: yaw, pitch, roll; universal: angle_x, angle_y; "
                          "planar: x, y, angle; free: x, y, z, yaw, pitch, roll (a robot not attached to the world) "
                          "[JNT-2, JNT-3]. At value 0 the two frames coincide, so place the anchors where the parts "
                          "meet at the joint's zero. Variables are named by the joint (\"shaft\") or joint.variable "
                          "(\"base.x\"). The joint's values are not stored: geometry is evaluated at pose `home` "
                          "[JNT-10, POSE-2]. Two links are related by mates (then they are one link) or by exactly one "
                          "joint; a joint inside one link, or one that closes a loop, is rejected in this version "
                          "[JNT-6]. The moving side must not also be mated to the fixed side.",
           .reply = "{ ok: true, design_dof, joint_dof: the freedom joints leave, mechanism: links and joints in one line }.",
           .errors = {"unknown joint type", "an anchor that is not a frame", "missing range or doc",
                      "both anchors on one link (already mated)", "a closed loop"},
           .guides = {"joints", "mates"},
           .setup = "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot of the arm, Z is the axis\");\n"
                    "expose_anchor(\"Arm\", \"pivot_frame\");\n"
                    "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"The swinging arm\"});\n"
                    "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge on the base, Z is the axis\");",
           .example = "return add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\",\n"
                      "                 {range: [-90, 90], doc: \"Arm swing; 0 is along +X, positive counter-clockwise seen from +Z\"});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               std::string type = argString(ctx, a, 2, "type");
               std::string fa = argString(ctx, a, 3, "a");
               std::string fb = argString(ctx, a, 4, "b");
               QJSValue opts = argObject(ctx, a, 5, "options", false);
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a joint");
               requireUnique(ctx, c.joints, name, "joint", comp);
               if (!jointVariables(type)) {
                   std::string m = ctx.currentFunction + ": unknown joint type " + q(type);
                   auto sug = expr::suggestNames(type, jointTypes());
                   if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
                   throw reject("invalid_joint", m, "types: revolute, prismatic, cylindrical, spherical, universal, planar, free", "joints");
               }
               Joint j;
               j.name = name;
               j.type = type;
               j.a = fa;
               j.b = fb;
               j.motor = boolField(opts, "motor");
               if (auto t = numberField(opts, "torque")) {   // [JNT-11]
                   if (!j.motor) throw badArgument(ctx, "a torque is a motor's: give motor: true too");
                   if (!(*t > 0)) throw badArgument(ctx, "torque must be above 0 (N m for angles, N for slides)");
                   j.torque = *t;
               }
               j.doc = field(opts, "doc").value_or("");
               requireDoc(ctx, j.doc, "a joint (what moves, which way is positive, what 0 means)");
               readRanges(ctx, opts, j);
               insertSorted(c.joints, j);
               // The structure first (links do not need a solve) [JNT-6]: a joint inside one link
               // or closing a loop cannot be solved, and the reason is clearer than "no solution".
               {
                   eval::ComponentSystem pre(ctx.project, *ctx.project.component(comp), ctx.project.resolvedFor(comp));
                   auto mech = eval::analyzeMechanism(pre);
                   for (auto& p : mech.problems)
                       if (p.members.size() && p.members[0] == name) {
                           Problem x = p;
                           x.message = ctx.currentFunction + ": " + x.message;
                           throw Rejection{x};
                       }
               }
               auto out = eval::resolveComponent(ctx.project, comp);
               eval::ComponentSystem cs(ctx.project, *ctx.project.component(comp), ctx.project.resolvedFor(comp));
               auto mech = eval::analyzeMechanism(cs);
               return reply(ctx, {{"ok", true},
                                  {"design_dof", out.dof.designDof},
                                  {"joint_dof", out.dof.jointDof},
                                  {"mechanism", QString::fromStdString(mech.summary())}});
           }});

    r.add({.name = "set_joint_range",
           .category = "motion",
           .readOnly = false,
           .args = {{"component", "string", "qualified name of the Component that declares the joint", false},
                    {"joint", "string", "the joint's own name, e.g. \"lift\"", false},
                    {"options", "{ range?: [number, number] | { [variable]: [number, number] }, unbounded?: boolean | string[] }",
                     "the new range in degrees (angles) or mm (slides), as in add_joint; variables not named keep theirs", false}},
           .returns = "{ ok: true, ranges: { [variable]: [lo, hi] | \"unbounded\" } }",
           .summary = "Change the range of a joint",
           .description = "Changes a joint's range without removing it, so its poses and exposures stay. A pose or an "
                          "exposed range outside the new range is reported when the script ends: change it in the "
                          "same script. For a joint with several variables, name them: {range: {x: [0, 50]}}.",
           .reply = "{ ok: true, ranges: the joint's ranges after the change, in degrees or mm }.",
           .errors = {"unknown joint", "lo not below hi", "a variable the joint does not have"},
           .guides = {"joints"},
           .setup = "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot of the arm, Z is the axis\");\n"
                    "expose_anchor(\"Arm\", \"pivot_frame\");\n"
                    "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"The swinging arm\"});\n"
                    "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge on the base, Z is the axis\");\n"
                    "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [-90, 90], doc: \"Arm swing\"});",
           .example = "return set_joint_range(\"Main\", \"hinge\", {range: [-45, 120]});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "joint");
               QJSValue opts = argObject(ctx, a, 2, "options", false);
               Component& c = ctx.editComponent(comp);
               auto it = std::find_if(c.joints.begin(), c.joints.end(), [&](const Joint& j) { return j.name == name; });
               if (it == c.joints.end()) {
                   std::vector<std::string> names;
                   for (auto& j : c.joints) names.push_back(j.name);
                   auto sug = expr::suggestNames(name, names);
                   throw reject("unknown_member", ctx.currentFunction + ": " + q(comp) + " has no joint " + q(name) +
                                                      (sug.empty() ? std::string() : "; did you mean " + q(sug[0]) + "?"),
                                "an exposed joint is changed where it is declared (its own Component)", "joints");
               }
               const auto* vars = jointVariables(it->type);
               QJSValue rv = opts.property("range");
               std::set<std::string> unbounded;
               QJSValue ub = opts.property("unbounded");
               if (ub.isBool() && ub.toBool())
                   for (auto& v : *vars) unbounded.insert(v.suffix);
               else if (!ub.isUndefined() && !ub.isBool())
                   for (auto& s : stringListField(ctx, opts, "unbounded")) unbounded.insert(s);
               std::set<std::string> known;
               for (auto& v : *vars) known.insert(v.suffix);
               if (rv.isObject() && !isArrayLike(rv)) {
                   auto keys = rv.toVariant().toMap().keys();
                   for (auto& k : keys)
                       if (!known.count(k.toStdString()))
                           throw badArgument(ctx, "joint " + q(name) + " has no variable " + q(k.toStdString()));
               }
               for (auto& u : unbounded)
                   if (!known.count(u)) throw badArgument(ctx, "joint " + q(name) + " has no variable " + q(u));
               if (rv.isUndefined() && unbounded.empty()) throw badArgument(ctx, "give range or unbounded");
               auto readPair = [&](const QJSValue& p, bool angle, const std::string& var) {
                   if (!isArrayLike(p) || p.property("length").toInt() != 2)
                       throw badArgument(ctx, "range" + (var.empty() ? std::string() : " of `" + var + "`") + " must be [lo, hi]");
                   JointRange r;
                   r.lo = jointValue(ctx, p.property(0), angle, "range");
                   r.hi = jointValue(ctx, p.property(1), angle, "range");
                   if (!(r.lo < r.hi)) throw badArgument(ctx, "a range needs lo < hi");
                   return r;
               };
               if (isArrayLike(rv) && !(vars->size() == 1 && (*vars)[0].suffix.empty()))
                   throw badArgument(ctx, "joint " + q(name) + " has several variables: write {range: {variable: [lo, hi]}}");
               for (auto& v : *vars) {
                   if (unbounded.count(v.suffix)) {
                       JointRange r;
                       r.bounded = false;
                       it->ranges[v.suffix] = r;
                   } else if (v.suffix.empty() && isArrayLike(rv)) {
                       it->ranges[""] = readPair(rv, v.angle, "");
                   } else if (rv.isObject() && !isArrayLike(rv) && !rv.property(QString::fromStdString(v.suffix)).isUndefined()) {
                       it->ranges[v.suffix] = readPair(rv.property(QString::fromStdString(v.suffix)), v.angle, v.suffix);
                   }
               }
               QVariantMap ranges;
               for (auto& v : *vars) {
                   const auto& r = it->ranges[v.suffix];
                   const double f = v.angle ? 180.0 / M_PI : 1.0;
                   QString key = QString::fromStdString(v.suffix.empty() ? name : name + "." + v.suffix);
                   if (!r.bounded) ranges[key] = "unbounded";
                   else ranges[key] = QVariantList{std::round(r.lo * f * 1e6) / 1e6, std::round(r.hi * f * 1e6) / 1e6};
               }
               return reply(ctx, {{"ok", true}, {"ranges", ranges}});
           }});

    r.add({.name = "set_joint_motor",
           .category = "motion",
           .readOnly = false,
           .args = {{"component", "string", "qualified name of the Component that declares the joint", false},
                    {"joint", "string", "the joint's own name, e.g. \"shaft\"", false},
                    {"options", "{ motor?: boolean, torque?: number | null }",
                     "motor: whether a motor drives it; torque: the motor's limit in N m (angles) or N (slides), null = not known", false}},
           .returns = "{ ok: true, motor: boolean, torque: number | null }",
           .summary = "Mark a joint as driven by a motor, and give the motor's torque [JNT-5, JNT-11]",
           .description = "Changes a joint's motor flag and the motor's torque limit without removing the joint, so its poses and "
                          "exposures stay. The torque is per variable: N m for angles, N for slides, e.g. a servo's stall torque "
                          "from its datasheet (MG90S: about 0.2 N m). The Gazebo export (export_mesh with format \"sdf\") limits "
                          "the joint's effort and its position controller to it. A joint that is not a motor has no torque: "
                          "motor: false clears it.",
           .reply = "{ ok: true, motor, torque: N m or N, null when not known }.",
           .errors = {"unknown joint", "a torque on a joint that is not a motor", "torque not above 0"},
           .guides = {"joints"},
           .setup = "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot of the arm, Z is the axis\");\n"
                    "expose_anchor(\"Arm\", \"pivot_frame\");\n"
                    "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"The swinging arm\"});\n"
                    "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge on the base, Z is the axis\");\n"
                    "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [-90, 90], doc: \"Arm swing\"});",
           .example = "return set_joint_motor(\"Main\", \"hinge\", {motor: true, torque: 0.2});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "joint");
               QJSValue opts = argObject(ctx, a, 2, "options", false);
               Component& c = ctx.editComponent(comp);
               auto it = std::find_if(c.joints.begin(), c.joints.end(), [&](const Joint& j) { return j.name == name; });
               if (it == c.joints.end()) {
                   std::vector<std::string> names;
                   for (auto& j : c.joints) names.push_back(j.name);
                   auto sug = expr::suggestNames(name, names);
                   throw reject("unknown_member", ctx.currentFunction + ": " + q(comp) + " has no joint " + q(name) +
                                                      (sug.empty() ? std::string() : "; did you mean " + q(sug[0]) + "?"),
                                "an exposed joint is changed where it is declared (its own Component)", "joints");
               }
               QJSValue m = opts.property("motor"), t = opts.property("torque");
               if (m.isUndefined() && t.isUndefined()) throw badArgument(ctx, "give motor or torque");
               if (!m.isUndefined()) {
                   if (!m.isBool()) throw badArgument(ctx, "motor is true or false");
                   it->motor = m.toBool();
                   if (!it->motor) it->torque = 0;
               }
               if (t.isNull()) it->torque = 0;
               else if (!t.isUndefined()) {
                   if (!t.isNumber() || !(t.toNumber() > 0)) throw badArgument(ctx, "torque must be a number above 0 (N m for angles, N for slides), or null");
                   if (!it->motor) throw badArgument(ctx, "joint " + q(name) + " is not a motor: give motor: true too");
                   it->torque = t.toNumber();
               }
               return reply(ctx, {{"ok", true}, {"motor", it->motor}, {"torque", it->torque > 0 ? QVariant(it->torque) : QVariant()}});
           }});

    r.add({.name = "expose_joint",
           .category = "exposure",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"member", "string", "own joint (\"shaft\") or a child's exposed one (\"pan_servo.shaft\")", false},
                    {"options", "{ as?: string, remap?: string, range?: [number, number] }",
                     "public name; remap \"pan = shaft - 90deg\" (sign and offset); a narrower range in the exposed units", true}},
           .returns = "{ ok: true, exposed_as: string, range?: [number, number] }",
           .summary = "Make a joint public to parents, optionally renamed, remapped and narrowed",
           .description = "Exposes a joint so that parents can set it in poses and move it [JX-1]. `remap` gives the "
                          "exposed value as the joint's value with a sign and an offset: \"tilt = -(shaft - 90deg)\" "
                          "makes tilt 0 where the servo shaft is at 90deg and turns the sign [JX-2]. `range` may "
                          "narrow the range, never widen it [JX-3]. In the remap, the joint is written by its own "
                          "last name (\"shaft\" for \"pan_servo.shaft\").",
           .reply = "{ ok: true, exposed_as, range: the exposed range in degrees or mm }.",
           .errors = {"unknown joint", "a remap that is not +-joint + offset", "a range wider than the joint's", "public name already used"},
           .guides = {"joints"},
           .setup = "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot, Z is the axis\");\n"
                    "expose_anchor(\"Arm\", \"pivot_frame\");\n"
                    "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"The arm\"});\n"
                    "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge, Z is the axis\");\n"
                    "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [0, 180], doc: \"Swing from +X\"});",
           .example = "return expose_joint(\"Main\", \"hinge\", {as: \"swing\", remap: \"swing = hinge - 90deg\", range: [-60, 60]});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string member = argString(ctx, a, 1, "member");
               QJSValue opts = argObject(ctx, a, 2, "options");
               Component& c = ctx.editComponent(comp);
               auto inner = requireJoint(ctx, c, member);
               Exposure e;
               e.kind = "joint";
               e.member = member;
               std::string last = member.substr(member.rfind('.') == std::string::npos ? 0 : member.rfind('.') + 1);
               e.as = field(opts, "as").value_or(last);
               requireIdentifier(ctx, e.as, "a public name");
               for (auto& x : c.exposures)
                   if (x.kind == "joint" && x.as == e.as)
                       throw reject("duplicate_name", ctx.currentFunction + ": " + q(comp) + " already exposes a joint as " + q(e.as),
                                    "choose another public name", "joints");
               e.remap = field(opts, "remap").value_or("");
               double s = 1, o = 0;
               if (!e.remap.empty()) eval::parseRemap(e.remap, e.as, last, inner.angle, s, o);
               double lo = inner.lo * s + o, hi = inner.hi * s + o;
               if (lo > hi) std::swap(lo, hi);
               QJSValue rv = opts.property("range");
               if (!rv.isUndefined()) {
                   if (!isArrayLike(rv) || rv.property("length").toInt() != 2) throw badArgument(ctx, "range must be [lo, hi]");
                   e.lo = jointValue(ctx, rv.property(0), inner.angle, "range");
                   e.hi = jointValue(ctx, rv.property(1), inner.angle, "range");
                   if (!(e.lo < e.hi)) throw badArgument(ctx, "a range needs lo < hi");
                   if (inner.bounded && (e.lo < lo - 1e-9 || e.hi > hi + 1e-9)) {
                       eval::JointRef shownRef = inner;
                       throw reject("range_widened",
                                    ctx.currentFunction + ": the range [" + eval::formatJointValue(shownRef, e.lo) + ", " +
                                        eval::formatJointValue(shownRef, e.hi) + "] is wider than " + q(member) + "'s [" +
                                        eval::formatJointValue(shownRef, lo) + ", " + eval::formatJointValue(shownRef, hi) +
                                        "] in exposed terms; exposure may only narrow it [JX-3]",
                                    {}, "joints");
                   }
                   e.narrowed = true;
               }
               c.exposures.push_back(e);
               c.sortMembers();
               QVariantMap m{{"ok", true}, {"exposed_as", QString::fromStdString(e.as)}};
               if (e.narrowed || inner.bounded)
                   m["range"] = QVariantList{shown(inner, e.narrowed ? e.lo : lo), shown(inner, e.narrowed ? e.hi : hi)};
               return reply(ctx, m);
           }});

    r.add({.name = "define_pose",
           .category = "motion",
           .readOnly = false,
           .args = {{"component", "string", "qualified name", false},
                    {"name", "string", "pose name; every articulated Component needs `home`", false},
                    {"values", "object", "{ joint: degrees or mm (or \"30deg\"), instance: \"its pose\" | { its exposed joint: value } }", false},
                    {"doc", "string", "what the pose is for", false},
                    {"options", "{ replace?: boolean }", "replace an existing pose of this name", true}},
           .returns = "{ ok: true, values: { joint: value } }",
           .summary = "Define a named pose: joint values by name [POSE-1]",
           .description = "A pose sets joint values, by own name, exposed name or \"instance.exposed_name\", and may "
                          "name poses of child instances ({gripper: \"open\"}) [POSE-5]. Joints it does not set keep "
                          "their `home` values. `home` is required for every articulated Component: geometry, checks "
                          "and views use it unless told otherwise [POSE-2]. Values outside a joint's range are "
                          "rejected [POSE-6]. The values are by value, for open chains [POSE-3]. Poses are saved only "
                          "by you, never by the UI; to save what the user shows in their view, read get_viewer_state "
                          "first [POSE-7].",
           .reply = "{ ok: true, values: every joint the pose sets, in degrees or mm, by exposed name where there is one }.",
           .errors = {"unknown joint or instance pose", "value out of range", "duplicate pose", "missing doc"},
           .guides = {"joints"},
           .setup = "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot, Z is the axis\");\n"
                    "expose_anchor(\"Arm\", \"pivot_frame\");\n"
                    "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"The arm\"});\n"
                    "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge, Z is the axis\");\n"
                    "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [-90, 90], doc: \"Swing from +X\"});",
           .example = "define_pose(\"Main\", \"home\", {hinge: 0}, \"Arm along +X\");\n"
                      "return define_pose(\"Main\", \"raised\", {hinge: 60}, \"Arm swung 60 degrees\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               std::string name = argString(ctx, a, 1, "name");
               QJSValue values = a.size() > 2 ? a[2] : QJSValue();
               std::string doc = argString(ctx, a, 3, "doc");
               QJSValue opts = argObject(ctx, a, 4, "options");
               Component& c = ctx.editComponent(comp);
               requireIdentifier(ctx, name, "a pose");
               requireDoc(ctx, doc, "a pose");
               bool replace = boolField(opts, "replace");
               if (c.pose(name) && !replace)
                   throw reject("duplicate_name", ctx.currentFunction + ": " + q(comp) + " already has a pose " + q(name),
                                "pass {replace: true} to redefine it", "joints");
               Pose p;
               p.name = name;
               p.doc = doc;
               p.entries = poseEntries(ctx, c, values);
               c.poses.erase(std::remove_if(c.poses.begin(), c.poses.end(), [&](auto& x) { return x.name == name; }), c.poses.end());
               insertSorted(c.poses, p);
               std::vector<Problem> problems;
               auto vals = eval::poseValues(ctx.project, c, name, problems);
               for (auto& pr : problems)
                   if (pr.severity == Severity::Error) {
                       Problem x = pr;
                       x.message = ctx.currentFunction + ": " + x.message;
                       throw Rejection{x};
                   }
               return reply(ctx, {{"ok", true}, {"values", jointValueMap(ctx.project, c, vals)}});
           }});

    r.add({.name = "list_poses",
           .category = "motion",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false}},
           .returns = "{ name, doc, values }[]",
           .summary = "The named poses of a Component with all their joint values",
           .description = "Each pose usable in this Component with its doc and the value of every joint at that pose "
                          "(including joints it leaves at `home`), in degrees or mm, by the name this Component uses "
                          "for each joint. Its own poses come first, then those of its instances, named "
                          "\"instance.pose\" (\"head.look_left_up\"): usable wherever a pose name is taken, the rest "
                          "of the Component at home [POSE-9].",
           .reply = "array of { name, doc, values: { joint: value }, instance?: the instance whose pose it is, "
                    "defined_in?: its Component, problems?: string[] }.",
           .errors = {"unknown Component"},
           .guides = {"joints"},
           .example = "return list_poses(\"Main\");",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               const Component& c = ctx.component(comp);
               QVariantList out;
               for (auto& name : eval::reachablePoses(ctx.project, c)) {
                   // Own poses, then the instances' as "instance.pose" [POSE-9].
                   const Component* owner = &c;
                   std::string last = name, inst;
                   for (size_t dot; (dot = last.find('.')) != std::string::npos;) {
                       const Instance* in = owner->instance(last.substr(0, dot));
                       inst += (inst.empty() ? "" : ".") + last.substr(0, dot);
                       owner = in ? ctx.project.component(in->component) : nullptr;
                       if (!owner) break;
                       last = last.substr(dot + 1);
                   }
                   const Pose* p = owner ? owner->pose(last) : nullptr;
                   if (!p) continue;
                   std::vector<Problem> problems;
                   auto vals = eval::poseValues(ctx.project, c, name, problems);
                   QVariantMap m{{"name", QString::fromStdString(name)},
                                 {"doc", QString::fromStdString(p->doc)},
                                 {"values", jointValueMap(ctx.project, c, vals)}};
                   if (!inst.empty()) {
                       m["instance"] = QString::fromStdString(inst);
                       m["defined_in"] = QString::fromStdString(owner->qualifiedName);
                   }
                   QVariantList pr;
                   for (auto& x : problems) pr.push_back(QString::fromStdString(x.message));
                   if (!pr.isEmpty()) m["problems"] = pr;
                   out.push_back(m);
               }
               return ctx.toJS(out);
           }});

    r.add({.name = "get_mechanism",
           .category = "motion",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ pose?: string | object, brief?: boolean }",
                     "pose for joint values and axis directions (default home); brief: only summary and text", true}},
           .returns = "{ links, joints, loops, drivers, mechanism_dof, design_dof, flags, problems, summary, text }",
           .summary = "The kinematic structure: links, joints, drivers, mechanism DOF [GM-*]",
           .description = "Links are computed, never declared: everything mated together, at any level, is one link "
                          "[LNK-1]. This is the only way to see them [LNK-6]: use it after mating to confirm which "
                          "bodies move together. The fixed link is the one holding the Component's own origin "
                          "[LNK-4]. Joints are listed with their links, range, current value and axis in this "
                          "Component's frame. Drivers are the motor joints (all joints when none is a motor) [GM-5].",
           .reply = "{ links: [{ name: \"L0\", fixed, members: instance paths (\"\" = own bodies), bodies: body paths }], "
                    "joints: [{ name, path, exposed_as?, mirrored?: text when positive turns the other way (inside a mirrored instance), type, motor, torque (N m or N, null when not known), links: [a, b], variables: [{ name: as this Component's poses and check_motion take it, "
                    "path: the internal instance path, value, range?, unit }], axis: [x,y,z], origin: [x,y,z] mm, doc }], "
                    "loops: [] (open chains), drivers: variable names (as poses take them), mechanism_dof, design_dof, flags: [text], problems: [Problem], summary: one line }.",
           .errors = {"unknown Component", "unknown pose"},
           .guides = {"joints"},
           .example = "return get_mechanism(\"Main\").summary;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue opts = argObject(ctx, a, 1, "options");
               auto cs = systemAtPose(ctx, comp, opts.isUndefined() ? QJSValue() : opts.property("pose"));
               auto mech = eval::analyzeMechanism(*cs);
               geom::BuildOptions bo;
               bo.tessellate = false;
               auto built = geom::build(ctx.project, *cs, bo);
               std::vector<QVariantList> bodies;
               collectBodies(built, mech, bodies);
               QVariantList links;
               for (size_t i = 0; i < mech.links.size(); ++i) {
                   QVariantList members;
                   for (auto& n : mech.links[i].nodes) members.push_back(QString::fromStdString(n));
                   links.push_back(QVariantMap{{"name", QString::fromStdString(mech.links[i].name)},
                                               {"fixed", mech.links[i].fixed},
                                               {"members", members},
                                               {"bodies", bodies[i]}});
               }
               std::map<std::string, eval::JointRef> refs;
               for (auto& j : eval::allJoints(ctx.project, cs->component())) refs[j.path()] = j;
               // Joints named as this Component sees them (as poses and check_motion take them), not by the
               // internal instance path; the path stays in `path`.
               auto seenAs = [&](const std::string& path) {
                   if (auto o = eval::outerJointName(ctx.project, cs->component(), path)) return o->first;
                   return path;
               };
               for (auto& d : mech.drivers) d = seenAs(d);
               QVariantList joints;
               for (auto& mj : mech.joints) {
                   QVariantList vars;
                   for (size_t i = 0; i < mj.variables.size(); ++i) {
                       // In the exposed terms where the joint is exposed (remap and narrowed range) [JX-3], as
                       // poses and check_motion take it; otherwise the joint's own.
                       eval::JointRef ref = refs[mj.variables[i]];
                       double value = mj.values[i];
                       if (auto o = eval::outerJointName(ctx.project, cs->component(), mj.variables[i])) {
                           ref = o->second;
                           value = (value - ref.offset) / ref.scale;
                       }
                       QVariantMap v{{"name", QString::fromStdString(seenAs(mj.variables[i]))},
                                     {"path", QString::fromStdString(mj.variables[i])},
                                     {"value", std::round(shown(ref, value) * 1e6) / 1e6},
                                     {"unit", ref.angle ? "deg" : "mm"}};
                       if (ref.bounded)
                           v["range"] = QVariantList{std::round(shown(ref, ref.lo) * 1e6) / 1e6, std::round(shown(ref, ref.hi) * 1e6) / 1e6};
                       else v["range"] = "unbounded";
                       vars.push_back(v);
                   }
                   QVariantMap m{{"name", QString::fromStdString(mj.joint->name)},
                                 {"path", QString::fromStdString(mj.path)},
                                 {"type", QString::fromStdString(mj.joint->decl.type)},
                                 {"motor", mj.joint->decl.motor},
                                 {"torque", mj.joint->decl.torque > 0 ? QVariant(mj.joint->decl.torque) : QVariant()},
                                 {"links", QVariantList{mj.link[0] >= 0 ? QString::fromStdString(mech.links[size_t(mj.link[0])].name) : "?",
                                                        mj.link[1] >= 0 ? QString::fromStdString(mech.links[size_t(mj.link[1])].name) : "?"}},
                                 {"variables", vars},
                                 {"axis", v3(mj.axis)},
                                 {"origin", v3(mj.origin)},
                                 {"doc", QString::fromStdString(mj.joint->decl.doc)}};
                   if (!mj.exposedAs.empty()) m["exposed_as"] = QString::fromStdString(mj.exposedAs);
                   if (mj.mirrored)   // [MIR-3, MIR-4]
                       m["mirrored"] = "positive turns clockwise about the axis seen from its tip (the mirror image of "
                                       "the joint's own sense); remap when exposing to choose the sign";
                   if (mj.joint->pinnedByParent) m["pinned"] = true;
                   joints.push_back(m);
               }
               QVariantList drivers, flags, problems;
               for (auto& d : mech.drivers) drivers.push_back(QString::fromStdString(d));
               for (auto& f : mech.flags) flags.push_back(QString::fromStdString(f));
               for (auto& p : mech.problems) problems.push_back(toVariant(p));
               // A text form like the design document's example.
               std::string text;
               for (size_t i = 0; i < mech.links.size(); ++i) {
                   text += mech.links[i].name + (mech.links[i].fixed ? " (fixed to origin):" : ":");
                   for (auto& b : bodies[i]) text += " " + b.toString().toStdString();
                   if (bodies[i].isEmpty()) {
                       for (auto& n : mech.links[i].nodes) text += " [" + (n.empty() ? std::string("own") : n) + "]";
                   }
                   text += "\n";
               }
               for (auto& mj : mech.joints) {
                   std::string seen;
                   for (auto& v : mj.variables) seen += (seen.empty() ? "" : ", ") + seenAs(v);
                   text += seen + (seen != mj.path ? " (" + mj.path + ")" : "") + " " + mj.joint->decl.type +
                           (mj.joint->decl.motor ? ", motor" : "") + ", " +
                           (mj.link[0] >= 0 ? mech.links[size_t(mj.link[0])].name : "?") + "-" +
                           (mj.link[1] >= 0 ? mech.links[size_t(mj.link[1])].name : "?") + ", axis " + describeAxis(mj.axis) +
                           (mj.mirrored ? " (mirrored: positive turns clockwise about it)" : "") + "\n";
               }
               auto dof = cs->dofReport();
               if (boolField(opts, "brief"))
                   return reply(ctx, {{"summary", QString::fromStdString(mech.summary())},
                                      {"text", QString::fromStdString(text)}});
               return reply(ctx, {{"links", links},
                                  {"joints", joints},
                                  {"loops", QVariantList{}},
                                  {"drivers", drivers},
                                  {"mechanism_dof", mech.mechanismDof},
                                  {"design_dof", dof.designDof},
                                  {"flags", flags},
                                  {"problems", problems},
                                  {"summary", QString::fromStdString(mech.summary())},
                                  {"text", QString::fromStdString(text)}});
           }});

    r.add({.name = "solve_pose",
           .category = "motion",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"request", "{ goals: string[], free: string[], from?: string | object }",
                     "goals \"a = b\" between point anchors (or a point and \"(x, y, z)\" in this Component's frame); "
                     "the joints that may move; the starting pose (default home)", false}},
           .returns = "{ reached, residual, values, candidates, limits_hit, near_singular }",
           .summary = "Find joint values that meet temporary goals (inverse kinematics) [IK-*]",
           .description = "Moves only the `free` joints, from the starting pose, until the goals hold. Stores nothing: "
                          "define a pose from the result [IK-2]. Several solutions are returned as candidates, "
                          "those within the joints' ranges first, then by least joint travel from the start [IK-5]. An unreachable goal is not an error: "
                          "`reached` is false and `residual` (mm) says how far off it stays [IK-6]. Values outside a "
                          "joint's range are reported in `limits_hit` [IK-4]. A goal \"tip = target\" uses the anchors' "
                          "points (a frame's origin).",
           .reply = "{ reached: boolean, residual: mm, values: the best candidate's joint values (deg or mm), "
                    "candidates: [{ id, values, residual, travel, limits_hit }], limits_hit: [joint], near_singular: boolean }.",
           .errors = {"unknown joint", "unknown anchor", "a goal that is not `a = b`"},
           .guides = {"joints"},
           .setup = "create_component(\"Arm\", \"A bar 50 mm long along +X. Origin at its pivot.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot, Z is the axis\");\n"
                    "declare_anchor(\"Arm\", \"tip_point\", \"point\", \"translate(origin, 50mm, 0mm, 0mm)\", \"End of the bar\");\n"
                    "expose_anchor(\"Arm\", \"pivot_frame\");\nexpose_anchor(\"Arm\", \"tip_point\");\n"
                    "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"The arm\"});\n"
                    "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge, Z is the axis\");\n"
                    "declare_anchor(\"Main\", \"target_point\", \"point\", \"translate(origin, 0mm, 50mm, 0mm)\", \"Where the tip should go\");\n"
                    "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [-180, 180], doc: \"Swing from +X\"});\n"
                    "define_pose(\"Main\", \"home\", {hinge: 0}, \"Along +X\");",
           .example = "return solve_pose(\"Main\", {goals: [\"arm.tip_point = target_point\"], free: [\"hinge\"]}).values;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue req = argObject(ctx, a, 1, "request", false);
               const Component& c = ctx.component(comp);
               auto goals = stringListField(ctx, req, "goals");
               auto freeKeys = stringListField(ctx, req, "free");
               if (goals.empty()) throw badArgument(ctx, "`goals` is required, e.g. [\"arm.tip_point = target_point\"]");
               if (freeKeys.empty()) throw badArgument(ctx, "`free` lists the joints that may move, e.g. [\"pan\", \"tilt\"]");
               // [PERF-9] One setup per descent: its own system at the start pose, with the goal rows.
               // The first is built here (it validates the request); the starts run on pool threads,
               // each with its own setup, and are merged below in start order.
               const auto fromTarget = targetPose(ctx, comp, req.property("from"));
               struct Setup {
                   std::unique_ptr<eval::ComponentSystem> cs;
                   std::vector<eval::JointRef> freeRefs;
                   std::vector<int> freeVars;
                   int goalBlock = -1;
                   std::vector<int> blocks;
                   std::vector<double> start;
               };
               auto makeSetup = [&](std::unique_ptr<eval::ComponentSystem> csIn) {
                   Setup st;
                   st.cs = std::move(csIn);
                   auto& sys = st.cs->system();
                   // Free joints: their pins are left out of the solve.
                   for (auto& k : freeKeys) {
                       auto ref = eval::resolveJoint(ctx.project, c, k, false, nullptr);
                       if (!ref) ref = requireJoint(ctx, c, k);
                       st.freeRefs.push_back(*ref);
                       for (auto* j : st.cs->allJoints())
                           for (size_t i = 0; i < j->vars.size(); ++i)
                               if (j->path(i) == ref->path()) st.freeVars.push_back(j->vars[i]);
                   }
                   // Goals: point = point, or point = (x, y, z).
                   auto& ae = st.cs->anchors();
                   solver::Block goal;
                   goal.name = "(goal)";
                   goal.temporary = true;
                   auto pointOf = [&](std::string s2) -> eval::V3 {
                       s2.erase(0, s2.find_first_not_of(' '));
                       s2.erase(s2.find_last_not_of(' ') + 1);
                       if (!s2.empty() && s2[0] == '(') {
                           auto inner = s2.substr(1, s2.size() - 2);
                           std::vector<std::string> parts;
                           std::string cur;
                           for (char ch : inner) {
                               if (ch == ',') { parts.push_back(cur); cur.clear(); }
                               else cur += ch;
                           }
                           parts.push_back(cur);
                           if (parts.size() != 3) throw badArgument(ctx, "a position is written \"(x, y, z)\" with units");
                           eval::V3 pt;
                           pt.x = sys.constant(eval::evaluateConstant(parts[0], "goal x"));
                           pt.y = sys.constant(eval::evaluateConstant(parts[1], "goal y"));
                           pt.z = sys.constant(eval::evaluateConstant(parts[2], "goal z"));
                           return pt;
                       }
                       auto sp = ae.symEvaluate(s2, "goal");
                       return sp.o;
                   };
                   for (auto& g : goals) {
                       auto eq = g.find('=');
                       if (eq == std::string::npos) throw badArgument(ctx, "a goal is written \"a = b\", got " + q(g));
                       eval::V3 p = pointOf(g.substr(0, eq)), t = pointOf(g.substr(eq + 1));
                       eval::V3 d = p - t;
                       goal.rows.push_back(d.x.id);
                       goal.rows.push_back(d.y.id);
                       goal.rows.push_back(d.z.id);
                   }
                   sys.blocks.push_back(goal);
                   st.goalBlock = int(sys.blocks.size()) - 1;
                   // The mechanism alone (pins included): solved exactly at every trial.
                   for (int b2 = 0; b2 < int(sys.blocks.size()); ++b2)
                       if (!sys.blocks[size_t(b2)].temporary) st.blocks.push_back(b2);
                   st.start = sys.values();
                   return st;
               };
               Setup main = makeSetup(systemAtPose(ctx, comp, req.property("from")));
               auto& cs = main.cs;
               auto& sys = cs->system();
               const auto& freeRefs = main.freeRefs;
               const auto& freeVars = main.freeVars;
               const auto& start = main.start;
               std::vector<double> startJ;
               for (int v : freeVars) startJ.push_back(start[size_t(v)]);
               struct Sol { std::vector<double> j; double residual; std::vector<double> x; };
               std::vector<Sol> sols;
               solver::SolveOptions so;
               so.freezeDimensions = true;
               std::atomic<bool> stop{false};
               // Goal rows at joint values q, with placements solved from the current state.
               auto goalAt = [&](Setup& st, const std::vector<double>& qv, Eigen::VectorXd& r) {
                   auto& sy = st.cs->system();
                   for (size_t i = 0; i < st.freeVars.size(); ++i) {
                       st.cs->setJointValue(st.freeRefs[i].path(), qv[i]);
                       sy.unknowns[size_t(st.freeVars[i])].value = qv[i];
                   }
                   if (!sy.solve(st.blocks, so).converged) return false;
                   sy.evaluate(sy.values(), {st.goalBlock}, r, nullptr);
                   return true;
               };
               // Damped least squares in joint space [IK-6]: an unreachable goal ends at the closest pose.
               auto descend = [&](Setup& st, std::vector<double> qv) -> std::optional<Sol> {
                   auto& sy = st.cs->system();
                   sy.setValues(st.start);
                   Eigen::VectorXd r;
                   if (!goalAt(st, qv, r)) return std::nullopt;
                   double lambda = 1e-3;
                   const size_t n = qv.size();
                   for (int it = 0; it < 80 && r.norm() > 1e-10; ++it) {
                       if (stop.load()) return std::nullopt;
                       auto here = sy.values();
                       Eigen::MatrixXd J(r.size(), Eigen::Index(n));
                       for (size_t i = 0; i < n; ++i) {
                           auto qh = qv;
                           double h = 1e-6;
                           qh[i] += h;
                           Eigen::VectorXd rh;
                           if (!goalAt(st, qh, rh)) return std::nullopt;
                           J.col(Eigen::Index(i)) = (rh - r) / h;
                           sy.setValues(here);
                       }
                       bool improved = false;
                       for (int tries = 0; tries < 12 && !improved; ++tries) {
                           Eigen::MatrixXd A = J.transpose() * J;
                           A.diagonal() += lambda * (A.diagonal().array() + 1e-9).matrix();
                           Eigen::VectorXd dq = A.ldlt().solve(-J.transpose() * r);
                           std::vector<double> qn = qv;
                           for (size_t i = 0; i < n; ++i) qn[i] += dq[Eigen::Index(i)];
                           sy.setValues(here);
                           Eigen::VectorXd rn;
                           if (goalAt(st, qn, rn) && rn.norm() < r.norm()) {
                               qv = qn;
                               r = rn;
                               lambda = std::max(lambda / 4, 1e-9);
                               improved = true;
                           } else {
                               lambda *= 8;
                           }
                       }
                       if (!improved) {
                           sy.setValues(here);
                           goalAt(st, qv, r);
                           break;
                       }
                   }
                   Sol sol;
                   sol.j = qv;
                   sol.residual = r.size() ? r.norm() / std::sqrt(double(goals.size())) : 0.0;
                   sol.x = sy.values();
                   return sol;
               };
               // Starts: the current pose, then turned by quarter and half turns (deterministic).
               std::vector<std::vector<double>> starts{startJ};
               const double offs[] = {M_PI / 2, -M_PI / 2, M_PI};
               for (double o : offs)
                   for (size_t i = 0; i < freeVars.size(); ++i) {
                       if (!freeRefs[i].angle) continue;
                       auto s = startJ;
                       s[i] += o;
                       starts.push_back(s);
                   }
               if (starts.size() > 12) starts.resize(12);
               std::vector<std::optional<Sol>> descents(starts.size());
               {
                   // Setups are made here (they may report bad goals); the descents run in parallel.
                   std::vector<Setup> setups;
                   setups.push_back(std::move(main));
                   for (size_t i = 1; i < starts.size(); ++i) {
                       auto other = systemAtTarget(ctx.project, comp, fromTarget);
                       if (!other) other = systemAtPose(ctx, comp, req.property("from"));
                       setups.push_back(makeSetup(std::move(other)));
                   }
                   std::vector<QFuture<void>> running;
                   for (size_t i = 0; i < starts.size(); ++i)
                       running.push_back(QtConcurrent::run([&, i] { descents[i] = descend(setups[i], starts[i]); }));
                   for (auto& f : running)
                       while (!f.isFinished()) {
                           if (ctx.engine && ctx.engine->isInterrupted()) stop = true;
                           QThread::msleep(2);
                       }
                   checkStopped(ctx);
                   main = std::move(setups[0]);
               }
               for (auto& found : descents) {
                   if (!found) continue;
                   Sol sol = *found;
                   // Angles into (-180, 180] around the start for comparison.
                   for (size_t i = 0; i < sol.j.size(); ++i)
                       if (freeRefs[i].angle) sol.j[i] = startJ[i] + std::remainder(sol.j[i] - startJ[i], 2 * M_PI);
                   bool dup = false;
                   for (auto& o : sols) {
                       double d = 0;
                       for (size_t i = 0; i < o.j.size(); ++i) d = std::max(d, std::fabs(o.j[i] - sol.j[i]));
                       if (d < 1e-4) { dup = true; if (sol.residual < o.residual) o = sol; }
                   }
                   if (!dup) sols.push_back(sol);
               }
               // Unreached starts that end elsewhere are not separate answers: keep the closest only.
               if (!sols.empty()) {
                   bool anyReached = false;
                   for (auto& s : sols) anyReached |= s.residual < 1e-6;
                   if (!anyReached) {
                       auto best = *std::min_element(sols.begin(), sols.end(), [](auto& x, auto& y) { return x.residual < y.residual; });
                       sols = {best};
                   } else
                       sols.erase(std::remove_if(sols.begin(), sols.end(), [](auto& s) { return s.residual >= 1e-6; }), sols.end());
               }
               sys.setValues(start);
               auto travel = [&](const Sol& s) {
                   double t = 0;
                   for (size_t i = 0; i < s.j.size(); ++i) t += std::fabs(s.j[i] - startJ[i]) * (freeRefs[i].angle ? 180 / M_PI : 1);
                   return t;
               };
               // Best residual first (reached ones), then least travel [IK-5].
               auto inRange = [&](const Sol& s) {
                   for (size_t i = 0; i < s.j.size(); ++i) {
                       const auto& ref = freeRefs[i];
                       double outer = (s.j[i] - ref.offset) / ref.scale;
                       if (ref.bounded && (outer < ref.lo - 1e-9 || outer > ref.hi + 1e-9)) return false;
                   }
                   return true;
               };
               std::sort(sols.begin(), sols.end(), [&](const Sol& x, const Sol& y) {
                   bool rx = x.residual < 1e-6, ry = y.residual < 1e-6;
                   if (rx != ry) return rx;
                   if (!rx) return x.residual < y.residual;
                   bool ix = inRange(x), iy = inRange(y);
                   if (ix != iy) return ix;
                   return travel(x) < travel(y);
               });
               if (sols.size() > 8) sols.resize(8);
               QVariantList cands;
               QVariantMap best;
               QVariantList bestLimits;
               double bestResidual = sols.empty() ? -1 : sols[0].residual;
               for (size_t k = 0; k < sols.size(); ++k) {
                   QVariantMap vals;
                   QVariantList limits;
                   for (size_t i = 0; i < freeKeys.size(); ++i) {
                       const auto& ref = freeRefs[i];
                       double outer = (sols[k].j[i] - ref.offset) / ref.scale;
                       vals[QString::fromStdString(freeKeys[i])] = std::round(shown(ref, outer) * 1e4) / 1e4;
                       if (ref.bounded && (outer < ref.lo - 1e-9 || outer > ref.hi + 1e-9))
                           limits.push_back(QString::fromStdString(freeKeys[i]));
                   }
                   cands.push_back(QVariantMap{{"id", QString(QChar('A' + int(k)))},
                                               {"values", vals},
                                               {"residual", std::round(sols[k].residual * 1e6) / 1e6},
                                               {"travel", std::round(travel(sols[k]) * 1e3) / 1e3},
                                               {"limits_hit", limits}});
                   if (k == 0) { best = vals; bestLimits = limits; }
               }
               bool near = false;
               if (!sols.empty()) {
                   // [IK-4] Near a singular position: the goal loses rank in the free joints there.
                   sys.setValues(sols[0].x);
                   Eigen::VectorXd r0;
                   if (goalAt(main, sols[0].j, r0)) {
                       auto here = sys.values();
                       Eigen::MatrixXd Jf(r0.size(), Eigen::Index(freeVars.size()));
                       for (size_t i = 0; i < freeVars.size(); ++i) {
                           auto qh = sols[0].j;
                           qh[i] += 1e-6;
                           Eigen::VectorXd rh;
                           sys.setValues(here);
                           if (goalAt(main, qh, rh)) Jf.col(Eigen::Index(i)) = (rh - r0) / 1e-6;
                           else Jf.col(Eigen::Index(i)).setZero();
                       }
                       Eigen::JacobiSVD<Eigen::MatrixXd> svd(Jf);
                       auto sv = svd.singularValues();
                       Eigen::Index expected = std::min(Jf.rows(), Jf.cols());
                       if (expected > 0 && sv(expected - 1) < 1e-4 * std::max(1.0, sv(0))) near = true;
                   }
                   sys.setValues(start);
               }
               return reply(ctx, {{"reached", bestResidual >= 0 && bestResidual < 1e-6},
                                  {"residual", bestResidual < 0 ? QVariant() : QVariant(std::round(bestResidual * 1e6) / 1e6)},
                                  {"values", best},
                                  {"candidates", cands},
                                  {"limits_hit", bestLimits},
                                  {"near_singular", near}});
           }});

    r.add({.name = "show_pose",
           .category = "motion",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"pose", "string | object", "a pose name (\"head.look_left_up\" for an instance's), or an object "
                                                "combining instances' poses and joint values ({head: \"look_left_up\", "
                                                "gripper: {opening: 20}, hinge: 30}), the rest at home", false},
                    {"options", "{ note?: string, allow_out_of_range?: boolean }",
                     "note: one line shown with the pose, telling the user what to look at; allow_out_of_range: show "
                     "values outside the joints' ranges (what would happen if the range were wider)", true}},
           .returns = "{ shown: boolean, component, values, out_of_range?: string[] }",
           .summary = "Show the user a Component at a pose in their window: \"look at this now\" [Q-8]",
           .description = "Opens the Component in the user's window (or switches to its tab) and sets its pose there, "
                          "marked there as set via MCP, with the note. Use it to point the user at a problem: the pose "
                          "where check_motion found a collision, a solve_pose result, a pose you want them to judge. It "
                          "changes only the view: nothing is saved, and the user can move on with the Motion panel. "
                          "With allow_out_of_range the values may lie outside the ranges, to show what a wider range "
                          "would hit; the reply lists them. Query scripts only (it is not part of the design). One "
                          "call shows one complete pose: to pose several instances, combine them in one object; a "
                          "later call in the same script replaces an earlier one. Takes effect when the script ends "
                          "successfully. render_view takes the same pose forms. Without a window (tests, headless) "
                          "nothing is shown and `shown` is false.",
           .reply = "{ shown: a window will show it, component, values: every joint in degrees or mm by the names this "
                    "Component uses, out_of_range?: the values outside their ranges }.",
           .errors = {"unknown Component, pose or joint", "a value out of range (without allow_out_of_range)"},
           .guides = {"joints"},
           .setup = "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot, Z is the axis\");\n"
                    "expose_anchor(\"Arm\", \"pivot_frame\");\n"
                    "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"The arm\"});\n"
                    "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge, Z is the axis\");\n"
                    "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [-90, 90], doc: \"Swing from +X\"});\n"
                    "define_pose(\"Main\", \"home\", {hinge: 0}, \"Arm along +X\");",
           .example = "return show_pose(\"Main\", {hinge: 120}, {note: \"Past 90 degrees the arm would hit the base\", allow_out_of_range: true});",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               if (ctx.editMode)
                   throw reject("query_only", "show_pose works in query scripts only: it changes the user's view, not the design",
                                "finish the edit, then call show_pose in a query", "joints");
               if (ctx.queryChanged)   // [SCR-11] the window shows the design, not this query's what-if
                   throw reject("query_changed", "show_pose cannot show a query's own changes: the window shows the design, "
                                                 "and this query changed its copy of it",
                                "call show_pose before changing anything, or make the change in an edit first", "joints");
               QJSValue pose = a.size() > 1 ? a[1] : QJSValue();
               if (pose.isUndefined()) throw badArgument(ctx, "show_pose needs a pose: a name or joint values");
               QJSValue opts = argObject(ctx, a, 2, "options");
               const bool allow = boolField(opts, "allow_out_of_range");
               std::vector<std::string> outside;
               auto values = targetPose(ctx, comp, pose, allow ? &outside : nullptr);
               const Component& c = ctx.component(comp);
               script::ShowRequest s;
               s.component = comp;
               if (pose.isString()) s.pose = pose.toString().toStdString();
               s.jointValues = values;
               s.note = field(opts, "note").value_or("");
               ctx.show = s;
               QVariantMap m{{"shown", script::showHandlerInstalled()},
                             {"component", QString::fromStdString(comp)},
                             {"values", jointValueMap(ctx.project, c, values)}};
               if (!outside.empty()) {
                   QVariantList l;
                   for (auto& o : outside) l.push_back(QString::fromStdString(o));
                   m["out_of_range"] = l;
               }
               return reply(ctx, m);
           }});

    r.add({.name = "get_viewer_state",
           .category = "motion",
           .readOnly = true,
           .args = {},
           .returns = "{ component, pose?, values?, xray }",
           .summary = "What the user's window shows: the open Component and the joint values they set [Q-6]",
           .description = "The user poses a mechanism with the sliders and pose buttons of the Motion panel. That is "
                          "view state: nothing is saved. When they ask to keep it (\"save this as `open`\"), read the "
                          "values here and define the pose yourself [POSE-7, US-5].",
           .reply = "{ component: the Component in the current tab (\"\" if none), pose?: the named pose last applied "
                    "(absent once a slider moved), values?: every joint value in degrees or mm, by exposed name where "
                    "there is one (absent when at home), xray: X-ray mode on }.",
           .errors = {},
           .guides = {"joints"},
           .example = "return get_viewer_state();",
           .impl = [](script::CallContext& ctx, const Args&) {
               auto s = script::viewerState();
               QVariantMap m{{"component", QString::fromStdString(s.component)}, {"xray", s.xray}};
               if (!s.pose.empty()) m["pose"] = QString::fromStdString(s.pose);
               if (!s.jointValues.empty())
                   if (const Component* c = ctx.project.component(s.component)) {
                       std::vector<Problem> ignored;
                       auto all = eval::poseValues(ctx.project, *c, "home", ignored);
                       for (auto& [k, v] : s.jointValues) all[k] = v;
                       m["values"] = jointValueMap(ctx.project, *c, all);
                   }
               return reply(ctx, m);
           }});

    r.add({.name = "check_motion",
           .category = "motion",
           .readOnly = true,
           .args = {{"component", "string", "qualified name", false},
                    {"options", "{ path?: (string | object)[], grid?: { [joint]: number }, random?: number, seed?: number, steps?: number, exclude?: string[] }",
                     "one mode: path (poses in order, `steps` samples per segment, default 10), grid (samples per joint over "
                     "its range; 1 holds it at home; joints not named stay at home), random (number of samples, with `seed`)", false}},
           .returns = "{ samples, clear, problems, segments?, regions?, effective_ranges?, not_checked }",
           .summary = "Interference and keep-out checks while joints move [CM-*]",
           .description = "Runs the interference and keep-out tests of check_design at sampled poses [CM-1]. path: "
                          "linear in joint space between the poses, reported per segment, because order matters "
                          "[CM-2, CM-6]. grid: steps the named joints over their ranges and reports, for each problem, "
                          "the region of joint values where it occurs. random: samples joint space (deterministic "
                          "with `seed`) [SCR-7]. Joints not named stay at home; `exclude` keeps joints at home in "
                          "random mode [CM-3]. The reply states its limits: a clear result covers the samples only, "
                          "not the motion between them [CM-5]. Cost: each sample moves the parts and tests the pairs from different "
                          "links, typically 20-100 ms on small designs and seconds on large assemblies; a script has 120 s "
                          "(time_limit), so keep to a few hundred samples per call and split larger checks.",
           .reply = "{ samples, clear: no problem at any sample, problems: [{ code, message, members, at: first pose "
                    "(joint values), count }], segments?: per path segment { from, to, clear, first_problem_at: "
                    "fraction }, regions?: per problem { message, ranges: { joint: [lo, hi] } }, effective_ranges?: "
                    "{ joint: [lo, hi] }: the clear sampled values around home, moving that joint alone with the others "
                    "at home (grid) [CM-4], sampled_ranges (random: each joint's range as sampled), not_checked: text }.",
           .errors = {"no mode or several modes", "unknown joint or pose", "a grid over an unbounded joint"},
           .guides = {"joints", "checks"},
           .setup = "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                    "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot, Z is the axis\");\n"
                    "expose_anchor(\"Arm\", \"pivot_frame\");\n"
                    "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"The arm\"});\n"
                    "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge, Z is the axis\");\n"
                    "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [-90, 90], doc: \"Swing\"});\n"
                    "define_pose(\"Main\", \"home\", {hinge: 0}, \"Along +X\");",
           .example = "return check_motion(\"Main\", {grid: {hinge: 7}}).clear;",
           .impl = [](script::CallContext& ctx, const Args& a) {
               std::string comp = argString(ctx, a, 0, "component");
               QJSValue opts = argObject(ctx, a, 1, "options", false);
               const Component& c = ctx.component(comp);
               bool hasPath = !opts.property("path").isUndefined(), hasGrid = !opts.property("grid").isUndefined(),
                    hasRandom = !opts.property("random").isUndefined();
               if (int(hasPath) + int(hasGrid) + int(hasRandom) != 1)
                   throw badArgument(ctx, "give exactly one mode: path, grid or random");
               auto home = targetPose(ctx, comp, QJSValue());
               auto cs = systemAtPose(ctx, comp, QJSValue());
               // The samples: (label, joint values by key in this Component's namespace, target).
               struct Sample {
                   std::map<std::string, double> shownValues;   // key -> deg/mm
                   std::map<std::string, double> target;
                   int segment = -1;
                   double t = 0;
               };
               std::vector<Sample> samples;
               std::vector<std::string> keys;   // the joints that move
               std::map<std::string, eval::JointRef> refs;
               auto valuesAsShown = [&](const std::map<std::string, double>& target) {
                   std::map<std::string, double> out;
                   for (auto& k : keys) {
                       auto& ref = refs[k];
                       double outer = (target.at(ref.path()) - ref.offset) / ref.scale;
                       out[k] = std::round(shown(ref, outer) * 1e4) / 1e4;
                   }
                   return out;
               };
               QVariantList segInfo;
               std::vector<std::pair<std::string, std::string>> segNames;
               if (hasPath) {
                   QJSValue p = opts.property("path");
                   if (!isArrayLike(p) || p.property("length").toInt() < 2)
                       throw badArgument(ctx, "path is a list of at least two poses (names or {joint: value} objects)");
                   int n = p.property("length").toInt();
                   std::vector<std::map<std::string, double>> poses;
                   std::vector<std::string> names;
                   for (int i = 0; i < n; ++i) {
                       QJSValue v = p.property(quint32(i));
                       poses.push_back(targetPose(ctx, comp, v));
                       names.push_back(v.isString() ? v.toString().toStdString() : "pose " + std::to_string(i + 1));
                   }
                   // The keys: every joint the path moves, by its name in this Component.
                   for (auto& j : eval::allJoints(ctx.project, c)) {
                       bool moves = false;
                       for (auto& ps : poses) moves |= std::fabs(ps.at(j.path()) - poses[0].at(j.path())) > 1e-12;
                       if (!moves) continue;
                       // Sampled over the range the Component sees: an exposure may narrow it [JX-3].
                       std::string key = j.path();
                       if (auto o = eval::outerJointName(ctx.project, c, j.path())) {
                           key = o->first;
                           refs[key] = o->second;
                           if (!o->second.bounded) continue;
                       } else refs[key] = j;
                       keys.push_back(key);
                   }
                   int steps = std::max(1, int(numberField(opts, "steps").value_or(10)));
                   for (int s = 0; s + 1 < n; ++s) {
                       segNames.push_back({names[size_t(s)], names[size_t(s + 1)]});
                       for (int k = (s == 0 ? 0 : 1); k <= steps; ++k) {
                           double t = double(k) / steps;
                           Sample sm;
                           for (auto& [path, v0] : poses[size_t(s)]) sm.target[path] = v0 + (poses[size_t(s + 1)].at(path) - v0) * t;
                           sm.segment = s;
                           sm.t = t;
                           samples.push_back(sm);
                       }
                   }
               } else if (hasGrid) {
                   QJSValue g = opts.property("grid");
                   QJSValueIterator it(g);
                   std::vector<std::vector<double>> axes;
                   while (it.hasNext()) {
                       it.next();
                       std::string key = it.name().toStdString();
                       auto ref = requireJoint(ctx, c, key);
                       const int n = it.value().toInt();
                       if (!ref.bounded && n != 1)
                           throw reject("unbounded_joint", ctx.currentFunction + ": " + q(key) + " has no range to step over",
                                        "use path or random mode for it, or give the joint a range", "joints");
                       if (n < 1) throw badArgument(ctx, "grid." + key + " is the number of samples over its range (1 = held at home)");
                       std::vector<double> vs;
                       if (n == 1) vs.push_back((home.at(ref.path()) - ref.offset) / ref.scale);   // held at its home value
                       else {
                           for (int i = 0; i < n; ++i) vs.push_back(ref.lo + (ref.hi - ref.lo) * i / (n - 1));
                           // [CM-4] Home itself is always sampled, so the effective range starts from home and
                           // not from the grid value nearest to it (which may be in a collision).
                           const double h = (home.at(ref.path()) - ref.offset) / ref.scale;
                           const double eps = 1e-9 * std::max(1.0, ref.hi - ref.lo);
                           if (h > ref.lo - eps && h < ref.hi + eps &&
                               std::none_of(vs.begin(), vs.end(), [&](double v) { return std::fabs(v - h) <= eps; })) {
                               vs.push_back(h);
                               std::sort(vs.begin(), vs.end());
                           }
                       }
                       keys.push_back(key);
                       refs[key] = ref;
                       axes.push_back(vs);
                   }
                   if (keys.empty()) throw badArgument(ctx, "grid names at least one joint, e.g. {pan: 9, tilt: 7}");
                   size_t total = 1;
                   for (auto& ax : axes) total *= ax.size();
                   if (total > 5000) throw badArgument(ctx, "the grid has " + std::to_string(total) + " samples; at most 5000");
                   for (size_t k = 0; k < total; ++k) {
                       Sample sm;
                       sm.target = home;
                       size_t rem = k;
                       // Serpentine order: neighbouring samples are close, so the solver follows.
                       std::vector<size_t> idx(axes.size());
                       for (size_t d = axes.size(); d-- > 0;) {
                           idx[d] = rem % axes[d].size();
                           rem /= axes[d].size();
                       }
                       for (size_t d = 1; d < axes.size(); ++d)
                           if (idx[d - 1] % 2 == 1) idx[d] = axes[d].size() - 1 - idx[d];
                       for (size_t d = 0; d < axes.size(); ++d) {
                           auto& ref = refs[keys[d]];
                           sm.target[ref.path()] = ref.scale * axes[d][idx[d]] + ref.offset;
                       }
                       samples.push_back(sm);
                   }
               } else {
                   int n = std::max(1, opts.property("random").toInt());
                   if (n > 5000) throw badArgument(ctx, "at most 5000 random samples");
                   std::set<std::string> excluded;
                   for (auto& k : stringListField(ctx, opts, "exclude")) excluded.insert(requireJoint(ctx, c, k).path());
                   for (auto& j : eval::allJoints(ctx.project, c)) {
                       if (excluded.count(j.path()) || !j.bounded) continue;
                       bool pinned = false;
                       for (auto* bj : cs->allJoints())
                           if (bj->pinnedByParent)
                               for (size_t i = 0; i < bj->vars.size(); ++i) pinned |= bj->path(i) == j.path();
                       if (pinned) continue;
                       // Sampled over the range the Component sees: an exposure may narrow it [JX-3].
                       std::string key = j.path();
                       if (auto o = eval::outerJointName(ctx.project, c, j.path())) {
                           key = o->first;
                           refs[key] = o->second;
                           if (!o->second.bounded) continue;
                       } else refs[key] = j;
                       keys.push_back(key);
                   }
                   Lcg rng{uint64_t(numberField(opts, "seed").value_or(1)) * 2654435761ULL + 1};
                   for (int k = 0; k < n; ++k) {
                       Sample sm;
                       sm.target = home;
                       for (auto& key : keys) {
                           auto& ref = refs[key];
                           double v = ref.lo + (ref.hi - ref.lo) * rng.next();
                           sm.target[ref.path()] = ref.scale * v + ref.offset;
                       }
                       samples.push_back(sm);
                   }
               }
               if (hasRandom && samples.size() > 2) {
                   // Visit the random samples nearest-neighbour first: the mechanism then moves a short way
                   // between samples, which is several times faster than jumping across joint space.
                   auto dist = [&](const Sample& x, const Sample& y) {
                       double d = 0;
                       for (auto& key : keys) {
                           auto& ref = refs[key];
                           double span = ref.bounded ? std::max(ref.hi - ref.lo, 1e-9) : 1.0;
                           d += std::pow((x.target.at(ref.path()) - y.target.at(ref.path())) / span, 2);
                       }
                       return d;
                   };
                   std::vector<Sample> ordered;
                   std::vector<char> used(samples.size(), 0);
                   Sample cur;
                   cur.target = home;
                   for (size_t n = 0; n < samples.size(); ++n) {
                       size_t best = 0;
                       double bd = 1e300;
                       for (size_t k = 0; k < samples.size(); ++k)
                           if (!used[k]) {
                               double d = dist(cur, samples[k]);
                               if (d < bd) { bd = d; best = k; }
                           }
                       used[best] = 1;
                       ordered.push_back(samples[best]);
                       cur = samples[best];
                   }
                   samples = std::move(ordered);
               }
               for (auto& sm : samples) sm.shownValues = valuesAsShown(sm.target);
               // Run.
               struct Seen { Problem p; std::map<std::string, double> at; int count = 0; std::map<std::string, std::pair<double, double>> region; };
               std::map<std::string, Seen> seen;
               std::vector<int> segFirst(segNames.size(), -1);
               std::vector<double> segFirstT(segNames.size(), -1);
               std::vector<char> sampleClear(samples.size(), 1);
               int unsolved = 0;
               geom::BuildOptions bo;
               bo.tessellate = false;
               // [PERF-9] The samples in fixed chunks of kChunk, each on a pool thread with its own system
               // that starts at home and moves through its samples in order. The chunking does not depend
               // on the machine, so the results are the same with any number of threads (ROBOTCAD_THREADS=1
               // runs the chunks one after another); they are merged below in sample order.
               struct SampleResult {
                   bool solved = false;
                   std::vector<Problem> found;
               };
               std::vector<SampleResult> results(samples.size());
               // [PERF-10] Parts in one link are rigidly attached: whether they overlap does not depend on
               // the joints. Those pairs are checked once, at home, and that result counts for every
               // sample; each sample checks only pairs from different links.
               const auto mech = eval::analyzeMechanism(*cs);
               auto sameLink = [&mech](const geom::Body& a, const geom::Body& b) {
                   int la = mech.linkOf(a.instance), lb = mech.linkOf(b.instance);
                   return la >= 0 && la == lb;
               };
               // [PERF-11] Samples move the home bodies instead of rebuilding (a rebuild at a new pose redoes
               // every modifier's boolean: seconds per sample on the dog).
               const geom::BuildResult atHome = geom::build(ctx.project, *cs, bo);
               const std::vector<Problem> rigidFound = geom::checkInterference(comp, atHome, sameLink);
               const geom::HomeFrames frames = geom::homeFrames(atHome, *cs);
               const bool moveBodies = [] {
                   const char* e = std::getenv("ROBOTCAD_MOTION_REBUILD");
                   return !(e && *e && *e != '0');
               }();
               {
                   constexpr size_t kChunk = 16;
                   std::atomic<bool> stop{false};
                   const Project& project = ctx.project;
                   auto runChunk = [&, home](size_t first) {
                       auto fresh = [&] {
                           auto s = std::make_unique<eval::ComponentSystem>(project, c, project.resolvedFor(comp));
                           auto r0 = s->solve();
                           if (r0.converged) s->moveToPose(home);
                           return s;
                       };
                       auto sys = fresh();
                       const size_t last = std::min(samples.size(), first + kChunk);
                       for (size_t k = first; k < last && !stop.load(); ++k) {
                           auto r = sys->moveToPose(samples[k].target);
                           if (!r.converged) {
                               sys = fresh();   // start over from home for the next sample
                               continue;
                           }
                           results[k].solved = true;
                           std::optional<geom::BuildResult> moved;
                           if (moveBodies) moved = geom::movedToPose(atHome, frames, *sys);
                           if (moved) solver::profile::add(solver::profile::MotionSamplesMoved);
                           if (moved && geom::buildVerifyMode()) {
                               const std::string diff = geom::compareMovedBuild(*moved, geom::build(project, *sys, bo));
                               if (!diff.empty()) {
                                   std::fprintf(stderr, "check_motion: moved build differs from the rebuild at sample %zu: %s\n", k, diff.c_str());
                                   std::abort();
                               }
                           }
                           const geom::BuildResult built = moved ? std::move(*moved) : geom::build(project, *sys, bo);
                           results[k].found = rigidFound;
                           for (auto& p : geom::checkInterference(comp, built, [&](const geom::Body& a, const geom::Body& b) { return !sameLink(a, b); }, 1))
                               results[k].found.push_back(p);
                           for (auto& p : geom::checkKeepOuts(comp, built)) results[k].found.push_back(p);
                       }
                   };
                   static const int threads = [] {
                       const char* e = std::getenv("ROBOTCAD_THREADS");
                       return e ? std::max(1, std::atoi(e)) : 0;
                   }();
                   std::vector<QFuture<void>> running;
                   for (size_t first = 0; first < samples.size(); first += kChunk) {
                       if (threads == 1) {
                           checkStopped(ctx);
                           runChunk(first);
                       } else {
                           running.push_back(QtConcurrent::run([&runChunk, first] { runChunk(first); }));
                       }
                   }
                   for (auto& f : running) {
                       while (!f.isFinished()) {
                           if (ctx.engine && ctx.engine->isInterrupted()) stop = true;
                           QThread::msleep(5);
                       }
                   }
                   checkStopped(ctx);
               }
               for (size_t k = 0; k < samples.size(); ++k) {
                   auto& sm = samples[k];
                   if (!results[k].solved) {
                       ++unsolved;
                       sampleClear[k] = 0;
                       continue;
                   }
                   const std::vector<Problem>& found = results[k].found;
                   for (auto& p : found) {
                       sampleClear[k] = 0;
                       auto key = pairKey(p);
                       auto& s = seen[key];
                       if (s.count == 0) {
                           s.p = p;
                           s.at = sm.shownValues;
                       }
                       ++s.count;
                       for (auto& [jk, v] : sm.shownValues) {
                           auto it = s.region.find(jk);
                           if (it == s.region.end()) s.region[jk] = {v, v};
                           else it->second = {std::min(it->second.first, v), std::max(it->second.second, v)};
                       }
                       if (sm.segment >= 0 && segFirst[size_t(sm.segment)] < 0) {
                           segFirst[size_t(sm.segment)] = int(k);
                           segFirstT[size_t(sm.segment)] = sm.t;
                       }
                   }
               }
               QVariantList problems, regions;
               for (auto& [key, s] : seen) {
                   QVariantMap at;
                   for (auto& [jk, v] : s.at) at[QString::fromStdString(jk)] = v;
                   QVariantMap pm = toVariant(s.p);
                   pm["at"] = at;
                   pm["count"] = s.count;
                   problems.push_back(pm);
                   if (hasGrid || hasRandom) {
                       QVariantMap ranges;
                       for (auto& [jk, lh] : s.region) ranges[QString::fromStdString(jk)] = QVariantList{lh.first, lh.second};
                       regions.push_back(QVariantMap{{"message", QString::fromStdString(s.p.message)}, {"ranges", ranges}, {"count", s.count}});
                   }
               }
               int clearCount = 0;
               for (char ch : sampleClear) clearCount += ch;
               QVariantMap m{{"samples", int(samples.size())},
                             {"clear", seen.empty() && unsolved == 0},
                             {"clear_samples", clearCount},
                             {"problems", problems}};
               if (unsolved) m["unsolved_samples"] = unsolved;
               if (hasPath) {
                   for (size_t s = 0; s < segNames.size(); ++s) {
                       QVariantMap sg{{"from", QString::fromStdString(segNames[s].first)},
                                      {"to", QString::fromStdString(segNames[s].second)},
                                      {"clear", segFirst[s] < 0}};
                       if (segFirst[s] >= 0) sg["first_problem_at"] = segFirstT[s];
                       segInfo.push_back(sg);
                   }
                   m["segments"] = segInfo;
               }
               if (hasGrid) {
                   m["regions"] = regions;
                   // [CM-4] Effective range per joint: the clear values next to home, others at any sampled value.
                   QVariantMap eff;
                   // Along each joint, the others at the grid value nearest their home value.
                   std::map<std::string, double> nearestHome;
                   for (auto& key : keys) {
                       auto& ref = refs[key];
                       double homeV = shown(ref, (home.at(ref.path()) - ref.offset) / ref.scale);
                       double best = 1e300;
                       for (auto& sm : samples) {
                           double v = sm.shownValues[key];
                           if (std::fabs(v - homeV) < std::fabs(best - homeV)) best = v;
                       }
                       nearestHome[key] = best;
                   }
                   for (auto& key : keys) {
                       auto& ref = refs[key];
                       double homeV = shown(ref, (home.at(ref.path()) - ref.offset) / ref.scale);
                       std::map<double, bool> clearAt;   // value -> the sample with it clear
                       for (size_t k = 0; k < samples.size(); ++k) {
                           bool others = true;
                           for (auto& o : keys)
                               if (o != key && samples[k].shownValues[o] != nearestHome[o]) others = false;
                           if (!others) continue;
                           double v = samples[k].shownValues[key];
                           auto it = clearAt.find(v);
                           if (it == clearAt.end()) clearAt[v] = sampleClear[k];
                           else it->second = it->second && sampleClear[k];
                       }
                       std::vector<std::pair<double, bool>> vs(clearAt.begin(), clearAt.end());
                       size_t hi = 0;
                       for (size_t i = 0; i < vs.size(); ++i)
                           if (std::fabs(vs[i].first - homeV) < std::fabs(vs[hi].first - homeV)) hi = i;
                       if (vs.empty() || !vs[hi].second) {
                           eff[QString::fromStdString(key)] = "blocked at home";
                           continue;
                       }
                       size_t lo = hi, up = hi;
                       while (lo > 0 && vs[lo - 1].second) --lo;
                       while (up + 1 < vs.size() && vs[up + 1].second) ++up;
                       eff[QString::fromStdString(key)] = QVariantList{vs[lo].first, vs[up].first};
                   }
                   m["effective_ranges"] = eff;
               }
               if (hasRandom) {
                   m["regions"] = regions;
                   // What was covered: each joint's range as this Component sees it (exposures narrow it).
                   QVariantMap covered;
                   for (auto& key : keys) {
                       const auto& ref = refs[key];
                       covered[QString::fromStdString(key)] = QVariantList{std::round(shown(ref, ref.lo) * 1e6) / 1e6, std::round(shown(ref, ref.hi) * 1e6) / 1e6};
                   }
                   m["sampled_ranges"] = covered;
               }
               m["not_checked"] = QString::fromStdString(
                   "only the " + std::to_string(samples.size()) +
                   " sampled poses were checked: a collision between samples is not excluded, and \"clear\" is not a "
                   "proof [CM-5]. Interpolation is linear in joint space; where contact decides the motion it can "
                   "mislead [CM-6]. Clearance is not checked.");
               return reply(ctx, m);
           }});
}

} // namespace rc::api
