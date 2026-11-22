#include "eval/Mechanism.h"

#include "eval/Poses.h"

#include <functional>
#include <map>
#include <numeric>
#include <set>
#include <sstream>

namespace rc::eval {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }
std::string nodeName(const std::string& n) { return n.empty() ? "the Component's own bodies" : q(n); }

void collect(const ComponentSystem& cs, std::vector<const ComponentSystem*>& out) {
    out.push_back(&cs);
    for (auto& n : cs.childNames())
        if (auto* c = cs.child(n)) collect(*c, out);
}

} // namespace

int Mechanism::linkOf(const std::string& node) const {
    for (size_t i = 0; i < links.size(); ++i)
        for (auto& n : links[i].nodes)
            if (n == node) return int(i);
    return -1;
}

Mechanism analyzeMechanism(ComponentSystem& root) {
    Mechanism m;
    std::vector<const ComponentSystem*> levels;
    collect(root, levels);
    std::vector<std::string> nodes;
    for (auto* l : levels) nodes.push_back(l->instancePath());
    std::map<std::string, int> idx;
    for (size_t i = 0; i < nodes.size(); ++i) idx[nodes[i]] = int(i);
    std::vector<int> uf(nodes.size());
    std::iota(uf.begin(), uf.end(), 0);
    std::function<int(int)> find = [&](int a) { return uf[size_t(a)] == a ? a : uf[size_t(a)] = find(uf[size_t(a)]); };
    auto nodeIdx = [&](const std::string& n) { auto it = idx.find(n); return it == idx.end() ? -1 : it->second; };
    // [LNK-1] Mates make one link.
    for (auto* l : levels)
        for (auto& bc : l->constraints()) {
            if (!bc.mate) continue;
            int a = nodeIdx(bc.rider[0]), b = nodeIdx(bc.rider[1]);
            if (a >= 0 && b >= 0) uf[size_t(find(a))] = find(b);
        }
    // Links: the one holding the root node first (fixed), then in order of discovery through joints.
    std::map<int, std::vector<std::string>> groups;
    for (size_t i = 0; i < nodes.size(); ++i) groups[find(int(i))].push_back(nodes[i]);
    auto joints = root.allJoints();
    std::vector<int> order;
    std::set<int> seen;
    auto visit = [&](int g) { if (seen.insert(g).second) order.push_back(g); };
    visit(find(0));
    for (size_t k = 0; k < order.size(); ++k)   // breadth first along joints
        for (auto* j : joints) {
            int a = nodeIdx(j->rider[0]), b = nodeIdx(j->rider[1]);
            if (a < 0 || b < 0) continue;
            int ga = find(a), gb = find(b);
            if (ga == order[k]) visit(gb);
            if (gb == order[k]) visit(ga);
        }
    for (auto& [g, ns] : groups) visit(g);
    std::map<int, int> linkIndex;
    for (int g : order) {
        MechLink L;
        L.name = "L" + std::to_string(m.links.size());
        L.fixed = g == find(0);
        L.nodes = groups[g];
        linkIndex[g] = int(m.links.size());
        m.links.push_back(L);
    }
    // Joints between links; one relation per pair, no loops (open chains) [JNT-6].
    std::vector<int> luf(m.links.size());
    std::iota(luf.begin(), luf.end(), 0);
    std::function<int(int)> lfind = [&](int a) { return luf[size_t(a)] == a ? a : luf[size_t(a)] = lfind(luf[size_t(a)]); };
    const Project& project = root.project();
    const Component& comp = root.component();
    for (auto* j : joints) {
        MechJoint mj;
        mj.joint = j;
        mj.path = j->instancePath.empty() ? j->name : j->instancePath + "." + j->name;
        for (size_t i = 0; i < j->vars.size(); ++i) {
            mj.variables.push_back(j->path(i));
            mj.values.push_back(root.system().unknowns[size_t(j->vars[i])].value);
        }
        for (auto& e : comp.exposures) {
            if (e.kind != "joint") continue;
            auto r = resolveJoint(project, comp, e.as, false, nullptr);
            if (r && !mj.variables.empty() && r->path() == mj.variables[0]) mj.exposedAs = e.as;
        }
        if (const ComponentSystem* level = root.systemAt(j->instancePath)) {
            Eigen::Matrix3d R;
            Eigen::Vector3d t;
            level->worldTransform(R, t);
            Eigen::Vector3d o(level->valueOf(j->axisO[0]), level->valueOf(j->axisO[1]), level->valueOf(j->axisO[2]));
            Eigen::Vector3d z(level->valueOf(j->axisZ[0]), level->valueOf(j->axisZ[1]), level->valueOf(j->axisZ[2]));
            mj.origin = R * o + t;
            mj.axis = R * z;
            auto vec = [&](const ad::Var* v) { return Eigen::Vector3d(level->valueOf(v[0]), level->valueOf(v[1]), level->valueOf(v[2])); };
            mj.frameX = R * vec(j->axisX);
            mj.frameY = R * vec(j->axisY);
            mj.mirrored = (R.determinant() < 0) != j->mirroredFrames;
        }
        int a = nodeIdx(j->rider[0]), b = nodeIdx(j->rider[1]);
        if (a >= 0) mj.link[0] = linkIndex[find(a)];
        if (b >= 0) mj.link[1] = linkIndex[find(b)];
        auto problem = [&](const std::string& code, const std::string& msg, const std::string& hint) {
            Problem p;
            p.code = code;
            p.component = root.component().qualifiedName;
            p.message = "joint " + q(mj.path) + ": " + msg;
            p.hint = hint;
            p.guide = "joints";
            p.members = {j->name};
            m.problems.push_back(p);
        };
        if (mj.link[0] >= 0 && mj.link[0] == mj.link[1]) {
            problem("joint_within_link",
                    "both of its anchors ride on link " + m.links[size_t(mj.link[0])].name + " (" +
                        nodeName(j->rider[0]) + " and " + nodeName(j->rider[1]) +
                        " are already rigidly connected by mates), so it cannot move [JNT-6]",
                    "remove the mate that joins them, or the joint");
        } else if (mj.link[0] >= 0 && mj.link[1] >= 0) {
            int la = lfind(mj.link[0]), lb = lfind(mj.link[1]);
            if (la == lb)
                problem("closed_loop",
                        "it closes a loop: links " + m.links[size_t(mj.link[0])].name + " and " +
                            m.links[size_t(mj.link[1])].name + " are already connected through other joints. Closed "
                            "loops arrive in a later milestone; this version supports open chains [LNK-5]",
                        "connect each link to the chain once");
            else luf[size_t(la)] = lb;
        }
        m.joints.push_back(mj);
    }
    // Mates between links that joints already connect would also close a loop: they join
    // the two links, and a joint inside one link was reported above.
    auto rep = root.dofReport();
    m.mechanismDof = rep.jointDof;
    bool anyMotor = false;
    for (auto& mj : m.joints) anyMotor |= mj.joint->decl.motor && !mj.joint->pinnedByParent;
    for (auto& mj : m.joints) {
        if (mj.joint->pinnedByParent) continue;
        if (!anyMotor || mj.joint->decl.motor)
            for (auto& v : mj.variables) m.drivers.push_back(v);
        if (anyMotor && !mj.joint->decl.motor)
            m.flags.push_back("passive joint " + q(mj.path) + " (no motor): it moves only when something moves it [LOOP-11]");
    }
    return m;
}

std::string Mechanism::summary() const {
    std::ostringstream o;
    o << links.size() << " link" << (links.size() == 1 ? "" : "s") << ", " << joints.size() << " joint"
      << (joints.size() == 1 ? "" : "s") << ", 0 loops; mechanism DOF " << mechanismDof;
    if (!drivers.empty()) {
        o << "; drivers";
        for (size_t i = 0; i < drivers.size(); ++i) o << (i ? ", " : " ") << drivers[i];
    }
    return o.str();
}

} // namespace rc::eval
