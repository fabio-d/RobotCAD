#include <algorithm>
#include "eval/Poses.h"

#include "eval/ComponentSystem.h"
#include "expr/Semantics.h"

#include <QRegularExpression>
#include <cmath>

namespace rc::eval {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

// Own joint variable "shaft" or "base.x".
std::optional<JointRef> ownJoint(const Component& comp, const std::string& key) {
    std::string jn = key, suffix;
    if (!comp.joint(jn)) {
        auto dot = key.rfind('.');
        if (dot == std::string::npos) return std::nullopt;
        jn = key.substr(0, dot);
        suffix = key.substr(dot + 1);
    }
    const Joint* j = comp.joint(jn);
    if (!j) return std::nullopt;
    const auto* vars = jointVariables(j->type);
    if (!vars) return std::nullopt;
    for (auto& v : *vars) {
        if (v.suffix != suffix) continue;
        JointRef r;
        r.variable = key;
        r.joint = j;
        r.declaredIn = comp.qualifiedName;
        r.angle = v.angle;
        auto it = j->ranges.find(suffix);
        if (it != j->ranges.end()) {
            r.bounded = it->second.bounded;
            r.lo = it->second.lo;
            r.hi = it->second.hi;
        } else r.bounded = false;
        return r;
    }
    return std::nullopt;
}

std::string lastName(const std::string& path) {
    auto d = path.rfind('.');
    return d == std::string::npos ? path : path.substr(d + 1);
}

} // namespace

void parseRemap(const std::string& remap, const std::string& as, const std::string& inner, bool angle, double& sign,
                double& offset) {
    auto fail = [&](const std::string& m) {
        return reject("invalid_remap", "remap " + q(remap) + ": " + m,
                      "write `" + as + " = " + inner + " - 90deg` or `" + as + " = -(" + inner + " - 90deg)`", "joints");
    };
    auto eq = remap.find('=');
    if (eq == std::string::npos) throw fail("needs `=`");
    std::string lhs = remap.substr(0, eq), rhs = remap.substr(eq + 1);
    lhs.erase(0, lhs.find_first_not_of(' '));
    lhs.erase(lhs.find_last_not_of(' ') + 1);
    if (lhs != as) throw fail("the left side must be the exposed name " + q(as));
    QRegularExpression word("\\b" + QRegularExpression::escape(QString::fromStdString(inner)) + "\\b");
    QString r = QString::fromStdString(rhs);
    if (!r.contains(word)) throw fail("the right side must use the joint's own name " + q(inner));
    const char* unit = angle ? "rad" : "mm";
    QString r0 = r, r1 = r;
    r0.replace(word, QString("(0%1)").arg(unit));
    r1.replace(word, QString("(1%1)").arg(unit));
    double f0 = evaluateConstant(r0.toStdString(), "remap"), f1 = evaluateConstant(r1.toStdString(), "remap");
    double s = f1 - f0;
    if (std::fabs(std::fabs(s) - 1.0) > 1e-9) throw fail("must be the joint value with a sign and an offset (slope +1 or -1)");
    sign = s > 0 ? 1.0 : -1.0;
    offset = f0;
}

std::optional<JointRef> resolveJoint(const Project& project, const Component& comp, const std::string& key,
                                     bool publicOnly, std::string* why) {
    if (!publicOnly)
        if (auto r = ownJoint(comp, key)) return r;
    if (const Exposure* e = comp.exposure("joint", key)) {
        auto inner = resolveJoint(project, comp, e->member, false, why);
        if (!inner) return std::nullopt;
        double s = 1, o = 0;
        if (!e->remap.empty()) parseRemap(e->remap, e->as, lastName(e->member), inner->angle, s, o);
        // value_inner = s * exposed - s * o; unknown = S * value_inner + O
        JointRef r = *inner;
        r.scale = inner->scale * s;
        r.offset = inner->offset - inner->scale * s * o;
        // range in exposed units: the inner range mapped, narrowed by the exposure [JX-3]
        if (inner->bounded) {
            double a = s * inner->lo + o, b = s * inner->hi + o;
            r.lo = std::min(a, b);
            r.hi = std::max(a, b);
        }
        if (e->narrowed) {
            r.bounded = true;
            r.lo = e->lo;
            r.hi = e->hi;
        }
        return r;
    }
    // "instance.name": a name the child exposes.
    auto dot = key.find('.');
    if (dot != std::string::npos) {
        std::string inst = key.substr(0, dot), rest = key.substr(dot + 1);
        if (const Instance* in = comp.instance(inst)) {
            const Component* cc = project.component(in->component);
            if (!cc) return std::nullopt;
            auto r = resolveJoint(project, *cc, rest, true, why);
            if (!r) return std::nullopt;
            r->instancePath = r->instancePath.empty() ? inst : inst + "/" + r->instancePath;
            return r;
        }
    }
    if (why) {
        std::vector<std::string> names;
        if (!publicOnly)
            for (auto& j : comp.joints) {
                const auto* vars = jointVariables(j.type);
                if (vars)
                    for (auto& v : *vars) names.push_back(v.suffix.empty() ? j.name : j.name + "." + v.suffix);
            }
        for (auto& e : comp.exposures)
            if (e.kind == "joint") names.push_back(e.as);
        // A child instance's exposed joints are reached as "instance.joint".
        if (!publicOnly)
            for (auto& in : comp.instances)
                if (const Component* cc = project.component(in.component))
                    for (auto& e : cc->exposures)
                        if (e.kind == "joint") names.push_back(in.name + "." + e.as);
        *why = comp.qualifiedName + " has no " + std::string(publicOnly ? "exposed " : "") + "joint " + q(key);
        bool privateOne = publicOnly && ownJoint(comp, key);
        if (privateOne) *why += " (it is private; expose it with expose_joint(\"" + comp.qualifiedName + "\", \"" + key + "\"))";
        auto sug = expr::suggestNames(key, names);
        if (!privateOne && !sug.empty()) *why += "; did you mean " + q(sug[0]) + "?";
        else if (!privateOne && !names.empty()) {
            *why += "; its joints are";
            for (size_t i = 0; i < names.size(); ++i) *why += (i ? ", " : " ") + q(names[i]);
        }
    }
    return std::nullopt;
}

std::optional<std::pair<std::string, JointRef>> outerJointName(const Project& project, const Component& comp,
                                                               const std::string& path) {
    for (auto& e : comp.exposures) {
        if (e.kind != "joint") continue;
        if (auto r = resolveJoint(project, comp, e.as, false, nullptr); r && r->path() == path) return std::make_pair(e.as, *r);
    }
    // A child instance's exposed name: the first level of the instance path. The joint is either deeper in the child
    // ("leg/servo.shaft": cut at the slash) or the child's own ("leg.hip_shaft": cut at the first dot; a variable may
    // itself hold a dot, "leg.base.x", which stays in `inner`).
    const auto dot = path.find('.');
    const auto slash = path.find('/');
    if (dot == std::string::npos) return std::nullopt;
    const auto cut = (slash != std::string::npos && slash < dot) ? slash : dot;
    const std::string inst = path.substr(0, cut), inner = path.substr(cut + 1);
    const Instance* in = nullptr;
    for (auto& x : comp.instances)
        if (x.name == inst) in = &x;
    const Component* child = in ? project.component(in->component) : nullptr;
    if (!child) return std::nullopt;
    for (auto& e : child->exposures) {
        if (e.kind != "joint") continue;
        auto r = resolveJoint(project, *child, e.as, false, nullptr);
        if (!r || r->path() != inner) continue;
        const std::string key = inst + "." + e.as;
        if (auto outer = resolveJoint(project, comp, key, false, nullptr); outer && outer->path() == path)
            return std::make_pair(key, *outer);
    }
    return std::nullopt;
}

std::vector<JointRef> allJoints(const Project& project, const Component& comp) {
    std::vector<JointRef> out;
    for (auto& j : comp.joints) {
        const auto* vars = jointVariables(j.type);
        if (!vars) continue;
        for (auto& v : *vars)
            if (auto r = ownJoint(comp, v.suffix.empty() ? j.name : j.name + "." + v.suffix)) out.push_back(*r);
    }
    for (auto& in : comp.instances) {
        const Component* cc = project.component(in.component);
        if (!cc) continue;
        for (auto r : allJoints(project, *cc)) {
            r.instancePath = r.instancePath.empty() ? in.name : in.name + "/" + r.instancePath;
            out.push_back(r);
        }
    }
    return out;
}

namespace {

// A child's canonical path seen from its parent: "shaft" -> "servo.shaft", "horn.spin" -> "servo/horn.spin".
std::string prefixKey(const Component& child, const std::string& inst, const std::string& key) {
    if (key.find('/') != std::string::npos) return inst + "/" + key;
    auto dot = key.find('.');
    if (dot != std::string::npos && child.instance(key.substr(0, dot))) return inst + "/" + key;
    return inst + "." + key;
}

Problem poseProblem(const Component& comp, const std::string& pose, const std::string& msg, const std::string& hint = {}) {
    Problem p;
    p.severity = Severity::Error;
    p.code = "invalid_pose";
    p.component = comp.qualifiedName;
    p.message = (pose.empty() ? "" : "pose " + q(pose) + ": ") + msg;
    p.hint = hint;
    p.guide = "joints";
    if (!pose.empty()) p.members = {pose};
    return p;
}

void setFrom(const Project& project, const Component& comp, const std::string& poseName, int depth,
             std::map<std::string, double>& out, std::vector<Problem>& problems);

// Defaults of a subtree: 0 (or the nearest range end), each child at its pinned pose or home,
// then the Component's own home.
void defaults(const Project& project, const Component& comp, int depth, std::map<std::string, double>& out,
              std::vector<Problem>& problems) {
    if (depth > 32) return;
    for (auto& j : allJoints(project, comp))
        if (j.instancePath.empty()) out[j.path()] = j.bounded ? std::clamp(0.0, j.lo, j.hi) : 0.0;
    for (auto& in : comp.instances) {
        const Component* cc = project.component(in.component);
        if (!cc) continue;
        std::map<std::string, double> sub;
        defaults(project, *cc, depth + 1, sub, problems);
        if (!in.pose.empty()) setFrom(project, *cc, in.pose, depth + 1, sub, problems);
        for (auto& [k, v] : sub) out[prefixKey(*cc, in.name, k)] = v;
    }
    if (comp.pose("home")) setFrom(project, comp, "home", depth, out, problems);
}

void setFrom(const Project& project, const Component& comp, const std::string& poseName, int depth,
             std::map<std::string, double>& out, std::vector<Problem>& problems) {
    const Pose* p = comp.pose(poseName);
    if (!p) {
        // [POSE-9] "instance.pose": a child's pose, the rest at home.
        if (auto dot = poseName.find('.'); dot != std::string::npos && depth < 16) {
            const std::string inst = poseName.substr(0, dot), rest = poseName.substr(dot + 1);
            const Instance* in = comp.instance(inst);
            const Component* cc = in ? project.component(in->component) : nullptr;
            if (cc && in->pose.empty()) {
                std::map<std::string, double> sub;
                defaults(project, *cc, depth + 1, sub, problems);
                setFrom(project, *cc, rest, depth + 1, sub, problems);
                for (auto& [k, v] : sub) out[prefixKey(*cc, inst, k)] = v;
                return;
            }
        }
        std::vector<std::string> names;
        for (auto& x : comp.poses) names.push_back(x.name);
        problems.push_back(poseProblem(comp, "", unknownPoseMessage(project, comp, poseName),
                                       reachablePoses(project, comp).empty() ? "define_pose defines one" : ""));
        return;
    }
    for (auto& e : p->entries) {
        if (!e.instance.empty()) {
            const Instance* in = comp.instance(e.instance);
            const Component* cc = in ? project.component(in->component) : nullptr;
            if (!cc) {
                problems.push_back(poseProblem(comp, poseName, "there is no instance " + q(e.instance)));
                continue;
            }
            std::map<std::string, double> sub;
            defaults(project, *cc, depth + 1, sub, problems);
            setFrom(project, *cc, e.pose, depth + 1, sub, problems);
            for (auto& [k, v] : sub) out[prefixKey(*cc, e.instance, k)] = v;
            continue;
        }
        std::string why;
        auto r = resolveJoint(project, comp, e.joint, false, &why);
        if (!r) {
            problems.push_back(poseProblem(comp, poseName, why));
            continue;
        }
        if (r->bounded && (e.value < r->lo - 1e-9 || e.value > r->hi + 1e-9)) {
            problems.push_back(poseProblem(comp, poseName,
                                           q(e.joint) + " = " + formatJointValue(*r, e.value) + " is outside its range [" +
                                               formatJointValue(*r, r->lo) + ", " + formatJointValue(*r, r->hi) + "]",
                                           "change the value or the range [POSE-6]"));
            problems.back().code = "out_of_range";
        }
        out[r->path()] = r->scale * e.value + r->offset;
    }
}

} // namespace

namespace {
void collectPoses(const Project& project, const Component& comp, const std::string& prefix, int depth,
                  std::vector<std::string>& out) {
    for (auto& p : comp.poses) out.push_back(prefix + p.name);   // an instance's home too: the parent's home may differ
    if (depth > 16) return;
    for (auto& in : comp.instances) {
        if (!in.pose.empty()) continue;   // pinned: rigid, no poses of its own here
        if (const Component* cc = project.component(in.component)) collectPoses(project, *cc, prefix + in.name + ".", depth + 1, out);
    }
}
} // namespace

std::vector<std::string> reachablePoses(const Project& project, const Component& comp) {
    std::vector<std::string> out;
    collectPoses(project, comp, "", 0, out);
    return out;
}

bool poseExists(const Project& project, const Component& comp, const std::string& name) {
    if (name == "home" || comp.pose(name)) return true;
    auto dot = name.find('.');
    if (dot == std::string::npos) return false;
    const Instance* in = comp.instance(name.substr(0, dot));
    const Component* cc = in && in->pose.empty() ? project.component(in->component) : nullptr;
    return cc && poseExists(project, *cc, name.substr(dot + 1));
}

std::string unknownPoseMessage(const Project& project, const Component& comp, const std::string& name) {
    std::string m = q(comp.qualifiedName) + " has no pose " + q(name);
    auto all = reachablePoses(project, comp);
    std::vector<std::string> inChildren;
    for (auto& n : all)
        if (n.size() > name.size() + 1 && n.compare(n.size() - name.size() - 1, std::string::npos, "." + name) == 0)
            inChildren.push_back(n);
    if (!inChildren.empty()) {
        m += "; poses of instances are named by the instance: ";
        for (size_t i = 0; i < inChildren.size() && i < 4; ++i) m += (i ? ", " : "") + q(inChildren[i]);
        return m;
    }
    auto sug = expr::suggestNames(name, all);
    if (!sug.empty()) m += "; did you mean " + q(sug[0]) + "?";
    else if (!all.empty()) m += "; list_poses lists the poses usable here";
    return m;
}

std::map<std::string, double> poseValues(const Project& project, const Component& comp, const std::string& pose,
                                         std::vector<Problem>& problems) {
    std::map<std::string, double> out;
    defaults(project, comp, 0, out, problems);
    if (!pose.empty() && pose != "home") setFrom(project, comp, pose, 0, out, problems);
    return out;
}

void applyJointValues(const Project& project, const Component& comp, const std::map<std::string, double>& values,
                      std::map<std::string, double>& base, std::vector<Problem>& problems) {
    for (auto& [key, v] : values) {
        std::string why;
        auto r = resolveJoint(project, comp, key, false, &why);
        if (!r) {
            problems.push_back(poseProblem(comp, "", why));
            continue;
        }
        if (r->bounded && (v < r->lo - 1e-9 || v > r->hi + 1e-9)) {
            problems.push_back(poseProblem(comp, "", q(key) + " = " + formatJointValue(*r, v) + " is outside its range [" +
                                                         formatJointValue(*r, r->lo) + ", " + formatJointValue(*r, r->hi) + "]"));
            problems.back().code = "out_of_range";
        }
        base[r->path()] = r->scale * v + r->offset;
    }
}

std::string formatJointValue(const JointRef& j, double internal) {
    auto clean = [](double v) { return std::round(v * 1e9) / 1e9; };   // no conversion noise (-29.999999999999996)
    if (j.angle) return expr::formatNumber(clean(internal * 180.0 / M_PI)) + "deg";
    return expr::formatNumber(clean(internal)) + "mm";
}

} // namespace rc::eval
