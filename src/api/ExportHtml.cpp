// [EXM-7] The HTML export: one standalone page (WebGL) with the Component's parts, its joints as sliders and its
// named poses, and its cables laid again at every pose. The page is the template in src/export/webgl (Qt
// resources), its placeholders filled with the model as JSON.
#include "api/Export.h"

#include "core/Resources.h"

#include "eval/Anchors.h"
#include "eval/ComponentSystem.h"
#include "eval/Mechanism.h"
#include "eval/Poses.h"
#include "geom/Build.h"
#include "geom/Cables.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <TopoDS_TShape.hxx>

#include <cmath>
#include <deque>
#include <set>


namespace rc::api::detail {

namespace {

QJsonArray matrix(const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {   // 4 x 4, column-major
    QJsonArray m;
    for (int c = 0; c < 3; ++c) {
        for (int r = 0; r < 3; ++r) m.append(R(r, c));
        m.append(0);
    }
    for (int r = 0; r < 3; ++r) m.append(t[r]);
    m.append(1);
    return m;
}

QJsonArray frame(const Eigen::Vector3d& x, const Eigen::Vector3d& y, const Eigen::Vector3d& z, const Eigen::Vector3d& o) {
    Eigen::Matrix3d R;
    R.col(0) = x;
    R.col(1) = y;
    R.col(2) = z;
    return matrix(R, o);
}

QJsonArray vec(const double* v, int n) {
    QJsonArray a;
    for (int i = 0; i < n; ++i) a.append(v[i]);
    return a;
}

void worldOf(const eval::ComponentSystem& root, const std::string& instance, Eigen::Matrix3d& R, Eigen::Vector3d& t) {
    R.setIdentity();
    t.setZero();
    if (const eval::ComponentSystem* s = instance.empty() ? &root : root.systemAt(instance)) s->worldTransform(R, t);
}

// The link of an instance node: its own, else its parent's.
int linkOfNode(const eval::Mechanism& mech, std::string node) {
    for (;;) {
        int l = mech.linkOf(node);
        if (l >= 0 || node.empty()) return std::max(l, 0);
        size_t cut = node.rfind('/');
        node = cut == std::string::npos ? "" : node.substr(0, cut);
    }
}

std::string htmlEscape(const std::string& s) {
    std::string o;
    for (char c : s) {
        if (c == '<') o += "&lt;";
        else if (c == '>') o += "&gt;";
        else if (c == '&') o += "&amp;";
        else if (c == '"') o += "&quot;";
        else o += c;
    }
    return o;
}

QString readResource(const QString& name, std::string& error) {
    QFile f(":/webgl/" + name);
    if (!f.open(QIODevice::ReadOnly)) {
        error = "the page template " + name.toStdString() + " is missing from this build";
        return {};
    }
    return QString::fromUtf8(f.readAll());
}

bool replaceOnce(QString& text, const QString& what, const QString& with, std::string& error) {
    int at = text.indexOf(what);
    if (at < 0 || text.indexOf(what, at + 1) >= 0) {
        error = "the page template has no single placeholder " + what.toStdString();
        return false;
    }
    text.replace(at, what.size(), with);
    return true;
}

} // namespace

QJsonObject htmlModel(const Project& project, const Component& comp, eval::ComponentSystem& cs, const geom::BuildResult& built,
                      const std::string& poseLabel, int& meshCount, int& cableCount) {
    QJsonObject model;
    model["title"] = QString::fromStdString(comp.qualifiedName);
    model["pose"] = QString::fromStdString(poseLabel);
    eval::Mechanism mech = eval::analyzeMechanism(cs);

    // Meshes, each in its instance's frame, shared by the copies of a shape (twelve servos: one mesh).
    QJsonArray meshes, bodies;
    struct Shared {
        const void* tshape;
        bool mirrored;
        size_t vertices, indices;
        int index;
    };
    std::vector<Shared> shared;
    for (auto& b : built.bodies) {
        if (b.construction || b.reference || b.through || b.mesh.empty() || !b.route.empty()) continue;   // as STL and OBJ [EXM-5]
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        worldOf(cs, b.instance, R, t);
        const Eigen::Matrix3d Ri = R.inverse();
        const geom::Mesh& m = b.mesh;
        const size_t nv = m.positions.size() / 3;
        const void* key = b.shape ? static_cast<const void*>(b.shape->TShape().get()) : nullptr;
        int index = -1;
        for (auto& s : shared)
            if (key && s.tshape == key && s.mirrored == b.mirrored && s.vertices == nv && s.indices == m.indices.size()) index = s.index;
        if (index < 0) {
            std::vector<Eigen::Vector3d> local(nv);
            Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e300), hi = Eigen::Vector3d::Constant(-1e300);
            for (size_t k = 0; k < nv; ++k) {
                local[k] = Ri * (Eigen::Vector3d(m.positions[3 * k], m.positions[3 * k + 1], m.positions[3 * k + 2]) - t);
                lo = lo.cwiseMin(local[k]);
                hi = hi.cwiseMax(local[k]);
            }
            for (int c = 0; c < 3; ++c) hi[c] = std::max(hi[c], lo[c] + 1e-6);
            QByteArray p(int(nv * 3 * sizeof(uint16_t)), Qt::Uninitialized), ix;
            auto* q = reinterpret_cast<uint16_t*>(p.data());
            for (size_t k = 0; k < nv; ++k)
                for (int c = 0; c < 3; ++c) q[3 * k + c] = uint16_t(std::lround((local[k][c] - lo[c]) / (hi[c] - lo[c]) * 65535));
            ix.append(reinterpret_cast<const char*>(m.indices.data()), int(m.indices.size() * sizeof(uint32_t)));
            QJsonObject jm;
            jm["lo"] = vec(lo.data(), 3);
            jm["hi"] = vec(hi.data(), 3);
            jm["p"] = QString::fromLatin1(p.toBase64());
            jm["i"] = QString::fromLatin1(ix.toBase64());
            index = int(meshes.size());
            meshes.append(jm);
            shared.push_back({key, b.mirrored, nv, m.indices.size(), index});
        }
        QJsonObject jb;
        jb["name"] = QString::fromStdString(b.instance.empty() ? b.name : b.instance + "/" + b.name);
        jb["mesh"] = index;
        jb["link"] = linkOfNode(mech, b.instance);
        jb["colour"] = QString::fromStdString(b.colour);
        jb["m"] = matrix(R, t);
        bodies.append(jb);
    }
    model["meshes"] = meshes;
    model["bodies"] = bodies;
    meshCount = int(meshes.size());

    // Links and joints; the tree outward from the fixed link (open chains [JNT-6]).
    QJsonArray links, joints, tree;
    for (auto& l : mech.links) links.append(QJsonObject{{"name", QString::fromStdString(l.name)}, {"fixed", l.fixed}});
    std::vector<int> jointIndex(mech.joints.size(), -1);
    for (size_t k = 0; k < mech.joints.size(); ++k) {
        const auto& mj = mech.joints[k];
        if (mj.link[0] < 0 || mj.link[1] < 0 || mj.link[0] == mj.link[1] || !mj.joint) continue;
        QJsonObject jj;
        jj["name"] = QString::fromStdString(mj.path);
        jj["type"] = QString::fromStdString(mj.joint->decl.type);
        QJsonArray vars;
        for (auto& v : mj.variables) vars.append(QString::fromStdString(v));
        jj["vars"] = vars;
        jj["q0"] = vec(mj.values.data(), int(mj.values.size()));
        jj["frame"] = frame(mj.frameX, mj.frameY, mj.axis, mj.origin);
        jj["link"] = QJsonArray{mj.link[0], mj.link[1]};
        jointIndex[k] = int(joints.size());
        joints.append(jj);
    }
    std::vector<bool> reached(mech.links.size(), false);
    std::deque<int> queue;
    for (size_t i = 0; i < mech.links.size(); ++i)
        if (mech.links[i].fixed) {
            reached[i] = true;
            queue.push_back(int(i));
        }
    while (!queue.empty()) {
        int cur = queue.front();
        queue.pop_front();
        for (size_t k = 0; k < mech.joints.size(); ++k) {
            if (jointIndex[k] < 0) continue;
            const auto& mj = mech.joints[k];
            if (mj.link[0] != cur && mj.link[1] != cur) continue;
            const int other = mj.link[0] == cur ? mj.link[1] : mj.link[0];
            if (reached[size_t(other)]) continue;
            reached[size_t(other)] = true;
            tree.append(QJsonObject{{"link", other}, {"from", cur}, {"joint", jointIndex[k]}, {"forward", mj.link[0] == cur}});
            queue.push_back(other);
        }
    }
    model["links"] = links;
    model["joints"] = joints;
    model["tree"] = tree;

    // Sliders: every joint variable, in its exposed terms where it is exposed (as the app's Motion panel).
    const auto values = cs.jointValues();
    QJsonObject jv;
    for (auto& [k, v] : values) jv[QString::fromStdString(k)] = v;
    model["values"] = jv;
    QJsonArray variables;
    for (auto& inner : eval::allJoints(project, comp)) {
        const std::string path = inner.path();
        if (!values.count(path)) continue;
        eval::JointRef j = inner;
        std::string alias;
        if (auto o = eval::outerJointName(project, comp, path)) {
            alias = o->first;
            if (auto r = eval::resolveJoint(project, comp, alias, false, nullptr)) j = *r;
        }
        QJsonObject v;
        v["path"] = QString::fromStdString(path);
        v["label"] = QString::fromStdString(alias.empty() ? path : alias + " (" + path + ")");
        v["angle"] = j.angle;
        v["lo"] = j.bounded ? j.lo : (j.angle ? -M_PI : -100.0);
        v["hi"] = j.bounded ? j.hi : (j.angle ? M_PI : 100.0);
        v["scale"] = j.scale;
        v["offset"] = j.offset;
        if (j.joint) v["doc"] = QString::fromStdString(j.joint->doc);
        variables.append(v);
    }
    model["variables"] = variables;

    // Poses: home, then the named ones; an instance's pose ("head.look_left") moves that instance only.
    QJsonArray poses;
    std::vector<std::string> names{"home"};
    for (auto& n : eval::reachablePoses(project, comp))
        if (n != "home") names.push_back(n);
    for (auto& n : names) {
        std::vector<Problem> problems;
        auto pv = eval::poseValues(project, comp, n, problems);
        const auto dot = n.find('.');
        QJsonObject vals;
        for (auto& [k, v] : pv) {
            if (dot != std::string::npos) {
                const std::string inst = n.substr(0, dot);
                if (k.rfind(inst + "/", 0) != 0 && k.rfind(inst + ".", 0) != 0) continue;
            }
            vals[QString::fromStdString(k)] = v;
        }
        QJsonObject p{{"name", QString::fromStdString(n)}, {"values", vals}};
        if (auto* decl = comp.pose(n)) p["doc"] = QString::fromStdString(decl->doc);
        poses.append(p);
    }
    model["poses"] = poses;

    // Cables: what the page needs to lay each route again (cables.js): its stations' frames where exported and the
    // links they ride on, its owner's frame, its wires' sections.
    QJsonArray routes;
    std::set<std::pair<std::string, std::string>> done;
    for (auto& b : built.bodies) {
        if (b.route.empty() || !done.insert({b.instance, b.route}).second) continue;
        auto* owner = const_cast<eval::ComponentSystem*>(b.instance.empty() ? &cs : cs.systemAt(b.instance));
        if (!owner) continue;
        const Route* route = nullptr;
        for (auto& r : owner->component().routes)
            if (r.name == b.route) route = &r;
        if (!route) continue;
        std::string why;
        auto section = geom::cableSection(project, route->cable, why);
        if (!section) continue;
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        owner->worldTransform(R, t);
        QJsonArray stations;
        try {
            auto station = [&](const std::string& anchor, const char* kind, double r) {
                const std::string what = "route `" + route->name + "`";
                eval::SymPlacement sp = owner->anchors().symEvaluate(anchor, what);
                eval::Placement p = owner->anchors().numeric(sp);
                stations.append(QJsonObject{{"name", QString::fromStdString(anchor)}, {"kind", kind}, {"r", r},
                                            {"link", linkOfNode(mech, owner->riderOf(sp))},
                                            {"f", frame(R * p.x, R * p.y, R * p.z, R * p.origin + t)}});
            };
            station(route->from, "end", 0);
            for (auto& v : route->via)
                station(v.anchor, v.through ? "through" : "corner",
                        v.through ? 0.0 : owner->evaluateScalar(v.bendRadius, expr::kLength, "bend radius"));
            station(route->to, "end", 0);
        } catch (const Rejection&) {
            continue;   // not laid in the app either
        }
        QJsonArray wires;
        for (auto& w : section->wires) {
            QJsonObject jw{{"name", QString::fromStdString(w.name)}, {"colour", QString::fromStdString(w.colour)},
                           {"y", w.y}, {"z", w.z}, {"r", w.r}};
            if (!w.round()) {
                QJsonArray ring;
                for (auto& o : w.ring) ring.append(QJsonArray{o.x(), o.y()});
                jw["ring"] = ring;
            }
            wires.append(jw);
        }
        routes.append(QJsonObject{{"name", QString::fromStdString(b.instance.empty() ? route->name : b.instance + "/" + route->name)},
                                  {"owner", QJsonObject{{"link", linkOfNode(mech, b.instance)}, {"m", matrix(R, t)}}},
                                  {"stations", stations},
                                  {"wires", wires}});
    }
    model["routes"] = routes;
    cableCount = int(routes.size());
    return model;
}

QString htmlScript(const QString& name, std::string& error) {
    initWebglResources();
    return readResource(name, error);
}

bool htmlPage(const QJsonObject& model, QByteArray& out, std::string& error) {
    initWebglResources();
    QString page = readResource("viewer.html", error);
    if (page.isEmpty()) return false;
    if (!replaceOnce(page, "$title$", QString::fromStdString(htmlEscape(model["title"].toString().toStdString())), error)) return false;
    QString json = QString::fromUtf8(QJsonDocument(model).toJson(QJsonDocument::Compact));
    json.replace("</", "<\\/");   // never ends the script element
    if (!replaceOnce(page, "/*$model$*/null", json, error)) return false;
    // [UI-V9] The tool bar's icons: the app's own SVG files.
    initIconResources();
    QJsonObject icons;
    for (const char* name : {"ortho", "fit", "view-iso", "view-front", "view-back", "view-left", "view-right", "view-top", "view-bottom"}) {
        QFile f(QString(":/icons/%1.svg").arg(name));
        if (!f.open(QIODevice::ReadOnly)) {
            error = std::string("the icon ") + name + ".svg is missing from this build";
            return false;
        }
        icons[name] = QString::fromUtf8(f.readAll());
    }
    QString iconJson = QString::fromUtf8(QJsonDocument(icons).toJson(QJsonDocument::Compact));
    iconJson.replace("</", "<\\/");
    if (!replaceOnce(page, "/*$icons$*/null", iconJson, error)) return false;
    for (const char* name : {"kinematics.js", "cables.js", "viewer.js"}) {
        QString code = readResource(name, error);
        if (code.isEmpty()) return false;
        if (code.contains("</script", Qt::CaseInsensitive)) {
            error = std::string("the page script ") + name + " contains </script";
            return false;
        }
        if (!replaceOnce(page, QString("<script src=\"%1\"></script>").arg(name), "<script>\n" + code + "</script>", error)) return false;
    }
    out = page.toUtf8();
    return true;
}

} // namespace rc::api::detail
