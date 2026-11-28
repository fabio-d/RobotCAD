// [SDF-*] The Gazebo export: model.config, model.sdf, meshes/*.stl and _example/demo.world (see ExportSdf.h).
#include "api/ExportSdf.h"

#include "api/Bom.h"
#include "api/Mass.h"
#include "api/Motion.h"
#include "api/PrintExport.h"
#include "eval/ComponentSystem.h"
#include "eval/Mechanism.h"
#include "eval/Poses.h"
#include "geom/Build.h"

#include <QColor>
#include <QDir>
#include <QFileInfo>
#include <QRegularExpression>
#include <QSaveFile>

#include <TopoDS_TShape.hxx>

#include <cmath>
#include <cstring>
#include <deque>
#include <set>
#include <sstream>

namespace rc::api {

namespace {

constexpr double kM = 1e-3;   // mm -> m

struct Frame {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    Frame inverse() const { return {R.transpose(), -(R.transpose() * t)}; }   // R orthonormal
    Frame operator*(const Frame& o) const { return {R * o.R, R * o.t + t}; }
};

// A right-handed orthonormal frame from (possibly left-handed, slightly skew) axes: X kept, Y orthogonalised.
Eigen::Matrix3d rightHanded(const Eigen::Matrix3d& m) {
    Eigen::Vector3d x = m.col(0).normalized();
    Eigen::Vector3d y = (m.col(1) - x * x.dot(m.col(1))).normalized();
    Eigen::Matrix3d r;
    r.col(0) = x;
    r.col(1) = y;
    r.col(2) = x.cross(y);
    return r;
}

std::string fmt(double v) {
    std::ostringstream o;
    o.precision(9);
    o << (std::abs(v) < 1e-15 ? 0.0 : v);
    return o.str();
}

std::string vec3(const Eigen::Vector3d& v) { return fmt(v.x()) + " " + fmt(v.y()) + " " + fmt(v.z()); }

// SDF pose text: x y z (m) roll pitch yaw, R = Rz(yaw) Ry(pitch) Rx(roll).
std::string pose(const Frame& f) {
    const Eigen::Matrix3d& R = f.R;
    double roll, pitch, yaw;
    if (std::abs(R(2, 0)) < 1 - 1e-12) {
        pitch = std::asin(-R(2, 0));
        roll = std::atan2(R(2, 1), R(2, 2));
        yaw = std::atan2(R(1, 0), R(0, 0));
    } else {   // gimbal lock: yaw = 0
        pitch = R(2, 0) < 0 ? M_PI / 2 : -M_PI / 2;
        roll = std::atan2(-R(1, 2), R(1, 1));
        yaw = 0;
    }
    return vec3(f.t * kM) + " " + fmt(roll) + " " + fmt(pitch) + " " + fmt(yaw);
}

std::string xmlEscape(const std::string& s) {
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

// A name for SDF (and Gazebo topics): letters, digits, _ and -.
std::string sdfName(const std::string& s) {
    std::string o;
    for (char c : s) o += (std::isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_';
    if (o.empty() || o.rfind("__", 0) == 0) o = "n" + o;   // "__" starts reserved names
    return o;
}

std::string unique(std::set<std::string>& used, const std::string& base) {
    std::string n = base;
    for (int k = 2; !used.insert(n).second; ++k) n = base + "_" + std::to_string(k);
    return n;
}

bool writeFile(const QString& path, const QByteArray& data, std::string& error) {
    QDir().mkpath(QFileInfo(path).absolutePath());
    QSaveFile f(path);
    if (!f.open(QIODevice::WriteOnly) || f.write(data) != data.size() || !f.commit()) {
        error = "could not write " + path.toStdString() + ": " + f.errorString().toStdString();
        return false;
    }
    return true;
}

// Binary STL in metres, vertices in `local` (a body's mesh mapped into its visual's frame).
QByteArray stl(const std::string& header, const std::vector<Eigen::Vector3f>& v, const std::vector<unsigned>& idx) {
    QByteArray d(80, '\0');
    std::memcpy(d.data(), header.data(), std::min<size_t>(header.size(), 80));
    uint32_t n = uint32_t(idx.size() / 3);
    d.append(reinterpret_cast<const char*>(&n), 4);
    d.reserve(84 + 50 * int(n));
    for (size_t i = 0; i + 2 < idx.size(); i += 3) {
        const Eigen::Vector3f &a = v[idx[i]], &b = v[idx[i + 1]], &c = v[idx[i + 2]];
        Eigen::Vector3f nn = (b - a).cross(c - a);
        if (nn.norm() > 0) nn.normalize();
        d.append(reinterpret_cast<const char*>(nn.data()), 12);
        d.append(reinterpret_cast<const char*>(a.data()), 12);
        d.append(reinterpret_cast<const char*>(b.data()), 12);
        d.append(reinterpret_cast<const char*>(c.data()), 12);
        uint16_t attr = 0;
        d.append(reinterpret_cast<const char*>(&attr), 2);
    }
    return d;
}

// The link of an instance node: its own, else its parent's (as the HTML export).
int linkOfNode(const eval::Mechanism& mech, std::string node) {
    for (;;) {
        int l = mech.linkOf(node);
        if (l >= 0 || node.empty()) return std::max(l, 0);
        size_t cut = node.rfind('/');
        node = cut == std::string::npos ? "" : node.substr(0, cut);
    }
}

// Volume, first and second moments of a closed mesh (world, mm), by signed tetrahedra from the origin.
struct Moments {
    double V = 0;
    Eigen::Vector3d first = Eigen::Vector3d::Zero();   // integral of x dV
    Eigen::Matrix3d second = Eigen::Matrix3d::Zero();  // integral of x x^T dV
};
Moments moments(const geom::Mesh& m) {
    Moments r;
    auto v = [&](unsigned i) { return Eigen::Vector3d(m.positions[i * 3], m.positions[i * 3 + 1], m.positions[i * 3 + 2]); };
    for (size_t k = 0; k + 2 < m.indices.size(); k += 3) {
        const Eigen::Vector3d a = v(m.indices[k]), b = v(m.indices[k + 1]), c = v(m.indices[k + 2]);
        const double vol = a.dot(b.cross(c)) / 6;
        const Eigen::Vector3d s = a + b + c;
        r.V += vol;
        r.first += vol * s / 4;
        r.second += vol / 20 * (a * a.transpose() + b * b.transpose() + c * c.transpose() + s * s.transpose());
    }
    if (r.V < 0) r.V = -r.V, r.first = -r.first, r.second = -r.second;   // wound inwards
    return r;
}

// One elementary motion of a joint (a factor of its motion, in the order of the factors from anchor a).
struct Step {
    bool rotation = true;
    int axis = 2;       // 0 x, 1 y, 2 z of the joint's frame (turned by the steps before it)
    size_t var = 0;     // which of the joint's variables
};
std::vector<Step> steps(const std::string& type) {
    if (type == "revolute") return {{true, 2, 0}};
    if (type == "prismatic") return {{false, 2, 0}};
    if (type == "cylindrical") return {{false, 2, 1}, {true, 2, 0}};
    if (type == "spherical") return {{true, 2, 0}, {true, 1, 1}, {true, 0, 2}};
    if (type == "universal") return {{true, 0, 0}, {true, 1, 1}};
    if (type == "planar") return {{false, 0, 0}, {false, 1, 1}, {true, 2, 2}};
    return {};   // free: no joint
}
Frame elementary(const Step& s, double q) {
    Frame f;
    Eigen::Vector3d u = Eigen::Vector3d::Unit(s.axis);
    if (s.rotation) f.R = Eigen::AngleAxisd(q, u).toRotationMatrix();
    else f.t = u * q;
    return f;
}

struct SdfLink {
    std::string name;
    Frame frame;                       // in the model's frame (mm), right-handed
    double mass = 0;                   // g
    Eigen::Vector3d first = Eigen::Vector3d::Zero();    // g mm, world
    Eigen::Matrix3d second = Eigen::Matrix3d::Zero();   // g mm2, world, about the origin
    std::vector<std::string> visuals;  // SDF text
    bool helper = false;               // between the joints of a chain
};

} // namespace

MeshExportResult exportSdf(const Project& project, const SdfExportRequest& req) {
    MeshExportResult res;
    const Component* comp = project.component(req.component);
    if (!comp) {
        res.text = "There is no Component `" + req.component + "`.";
        return res;
    }
    QString dir = QString::fromStdString(req.directory);
    if (dir.isEmpty()) {
        res.text = "Give the model's folder: its name is the model's name.";
        return res;
    }
    if (QFileInfo(dir).isRelative()) {
        if (project.root.empty()) {
            res.text = "This project has no directory: give an absolute path.";
            return res;
        }
        dir = QDir(QString::fromStdString(project.root)).absoluteFilePath(dir);
    }
    dir = QDir::cleanPath(dir);
    const std::string modelName = QFileInfo(dir).fileName().toStdString();
    if (!QRegularExpression("^[A-Za-z0-9_][A-Za-z0-9_.-]*$").match(QString::fromStdString(modelName)).hasMatch()) {
        res.text = "The folder's name `" + modelName + "` is the model's name, and Gazebo finds a model by it (model://" + modelName +
                   "): use letters, digits, _, - and . only (no spaces). Nothing was written.";
        return res;
    }
    if (QFileInfo(dir).exists() && !QFileInfo(dir).isDir()) {
        res.text = dir.toStdString() + " is a file, not a folder. Nothing was written.";
        return res;
    }
    if (req.tolerance < 0 || req.tolerance > 10) {
        res.text = "The tolerance must be above 0 and at most 10 mm (or left out: each part's own mesh tolerance).";
        return res;
    }

    // The Component at the pose, built.
    std::map<std::string, double> target = req.pose;
    if (target.empty()) {
        std::vector<Problem> problems;
        target = eval::poseValues(project, *comp, "home", problems);
    }
    double residual = 0;
    auto cs = systemAtTarget(project, req.component, target, &residual);
    if (!cs) {
        res.text = "The mechanism of `" + req.component + "` could not be brought to pose " + req.poseLabel + " (residual " + fmt(residual) +
                   "). Nothing was written.";
        return res;
    }
    auto dof = cs->dofReport();
    if (dof.designDof > 0) {
        std::string w = "`" + req.component + "` is not fully constrained (" + std::to_string(dof.designDof) +
                        " design DOF); the current values were used:";
        for (auto& g : dof.groups) w += "\n  - " + g.text;
        res.warnings.push_back(w);
    }
    geom::BuildOptions opt;
    if (req.tolerance > 0) {
        opt.linearDeflection = req.tolerance;
        opt.overrideTolerance = true;
    }
    auto built = geom::build(project, *cs, opt);
    for (auto& p : built.problems)
        if (p.severity == Severity::Error) {
            res.text = "The geometry of `" + req.component + "` does not build: " + p.text() + "\nNothing was written.";
            return res;
        }

    // [SDF-1] The mechanism: a tree of links (open chains).
    eval::Mechanism mech = eval::analyzeMechanism(*cs);
    for (auto& p : mech.problems)
        if (p.code == "closed_loop" || p.code == "joint_within_link") {
            res.text = "The mechanism of `" + req.component + "` is not a tree of links, which a Gazebo model needs: " + p.text() +
                       "\nNothing was written.";
            return res;
        }

    // [SDF-4] Masses: every body's must be known.
    std::vector<bom::MassBody> massBodies;
    for (auto& b : built.bodies) {
        const eval::ComponentSystem* owner = b.instance.empty() ? cs.get() : cs->systemAt(b.instance);
        bom::MassBody mb;
        mb.owner = owner ? owner->component().qualifiedName : req.component;
        mb.layer = b.layer;
        mb.name = b.name;
        mb.instance = b.instance;
        if (owner) owner->worldTransform(mb.R, mb.t);
        mb.mesh = &b.mesh;
        mb.skip = b.construction || b.reference || b.through || b.mesh.empty();
        mb.route = !b.route.empty();
        massBodies.push_back(mb);
    }
    std::map<std::string, bom::RootData> products;
    std::map<std::string, std::shared_ptr<const bom::AsPrinted>> printed;
    if (req.bom)
        for (auto& root : req.bom->roots()) {
            auto d = req.bom->get(root);
            if (!d || !d->snapshot || !project.component(root)) continue;
            printed[root] = std::make_shared<const bom::AsPrinted>(bom::asPrinted(project, *d, root));
            products[root] = std::move(*d);
        }
    const bom::MassResult mass = bom::massProperties(project, req.component, massBodies, products, printed);
    if (!mass.unknown.empty()) {
        std::ostringstream o;
        o << "Gazebo needs the mass of every link, and " << mass.unknown.size() << " part" << (mass.unknown.size() == 1 ? "'s" : "s'")
          << " mass is not known (mass_properties counts known masses only):";
        size_t k = 0;
        for (auto& u : mass.unknown) {
            if (++k > 25) {
                o << "\n  ... and " << mass.unknown.size() - 25 << " more";
                break;
            }
            o << "\n  " << u;
        }
        o << "\nDeclare purchased parts' masses (set_mass) and slice the print groups of printed parts (View > Print Plan), "
             "then export again. Nothing was written.";
        res.text = o.str();
        return res;
    }

    // Links: named after the instance of their largest part (by its box), else their outermost instance ("base" for the
    // Component's own bodies).
    std::set<std::string> used;
    std::vector<SdfLink> links(mech.links.size());
    std::vector<std::pair<double, std::string>> largest(mech.links.size(), {-1.0, std::string()});
    for (auto& b : built.bodies) {
        if (b.construction || b.reference || b.through || b.mesh.empty() || !b.route.empty()) continue;
        const double v = (b.bboxMax[0] - b.bboxMin[0]) * (b.bboxMax[1] - b.bboxMin[1]) * (b.bboxMax[2] - b.bboxMin[2]);
        auto& l = largest[size_t(linkOfNode(mech, b.instance))];
        if (v > l.first) l = {v, b.instance};
    }
    for (size_t i = 0; i < mech.links.size(); ++i) {
        std::string best = largest[i].second;
        if (largest[i].first < 0) {
            bool any = false;
            for (auto& n : mech.links[i].nodes) {
                auto depth = [](const std::string& s) { return s.empty() ? -1 : int(std::count(s.begin(), s.end(), '/')); };
                if (!any || depth(n) < depth(best) || (depth(n) == depth(best) && n < best)) best = n;
                any = true;
            }
        }
        links[i].name = unique(used, best.empty() ? "base" : sdfName(best));
    }

    // Joints: ranges and exposed names by variable.
    std::map<std::string, eval::JointRef> refs;
    for (auto& j : eval::allJoints(project, *comp)) refs[j.path()] = j;

    // [SDF-1] The tree outward from the fixed link (else the first); links no joint reaches float on their own.
    struct SdfJoint {
        std::string text;
        std::string name;
        bool motor = false;
        double torque = 0;      // [JNT-11] N m or N; 0 = not known
        bool rotation = true;
    };
    std::vector<SdfJoint> joints;
    std::vector<bool> reached(mech.links.size(), false);
    int jointCount = 0, helperCount = 0;
    std::vector<std::string> fixedJoints;
    auto grow = [&](int start) {
        std::deque<int> queue{start};
        reached[size_t(start)] = true;
        while (!queue.empty()) {
            const int cur = queue.front();
            queue.pop_front();
            for (auto& mj : mech.joints) {
                if (!mj.joint || mj.link[0] < 0 || mj.link[1] < 0 || mj.link[0] == mj.link[1]) continue;
                if (mj.link[0] != cur && mj.link[1] != cur) continue;
                const int other = mj.link[0] == cur ? mj.link[1] : mj.link[0];
                if (reached[size_t(other)]) continue;
                const std::string& type = mj.joint->decl.type;
                if (type == "free") continue;   // [SDF-3] the other link floats
                reached[size_t(other)] = true;
                queue.push_back(other);
                const bool forward = mj.link[0] == cur;   // parent is anchor a's link
                Eigen::Matrix3d F;
                F.col(0) = mj.frameX;
                F.col(1) = mj.frameY;
                F.col(2) = mj.axis;
                const double hand = F.determinant() < 0 ? -1 : 1;   // [MIR-3] a left-handed frame turns the other way
                const std::string base = sdfName(mj.exposedAs.empty() ? mj.path : mj.exposedAs);
                if (mj.joint->pinnedByParent) {   // [JX-4] held by its parent: rigid
                    std::string name = unique(used, base);
                    links[size_t(other)].frame = links[size_t(cur)].frame;
                    std::ostringstream o;
                    o << "    <joint name=\"" << name << "\" type=\"fixed\">\n      <parent>" << links[size_t(cur)].name
                      << "</parent>\n      <child>" << links[size_t(other)].name << "</child>\n    </joint>\n";
                    joints.push_back({o.str(), name, false});
                    fixedJoints.push_back(name);
                    continue;
                }
                // The elementary steps at the exported values, in world coordinates.
                struct Placed {
                    Step s;
                    Eigen::Vector3d axis, point;
                    Eigen::Matrix3d frame;
                };
                std::vector<Placed> placed;
                Frame G{F, mj.origin};
                for (auto& s : steps(type)) {
                    Placed p{s, G.R.col(s.axis).normalized() * (s.rotation ? hand : 1.0), G.t, G.R};
                    placed.push_back(p);
                    const double q0 = s.var < mj.values.size() ? mj.values[s.var] : 0;
                    G = G * elementary(s, q0);
                }
                if (!forward) std::reverse(placed.begin(), placed.end());
                int parent = cur;
                for (size_t k = 0; k < placed.size(); ++k) {
                    const Placed& p = placed[k];
                    const std::string var = p.s.var < mj.variables.size() ? mj.variables[p.s.var] : mj.path;
                    const double q0 = p.s.var < mj.values.size() ? mj.values[p.s.var] : 0;
                    Eigen::Vector3d axis = forward ? p.axis : Eigen::Vector3d(-p.axis);
                    // Limits about the exported value (0 there), in the exposed terms when exposed with a plain sign.
                    std::string name = placed.size() == 1 ? base : sdfName(mj.exposedAs.empty() ? var : mj.exposedAs + "_" + var.substr(var.rfind('.') + 1));
                    bool bounded = false;
                    double lo = 0, hi = 0;
                    if (auto it = refs.find(var); it != refs.end()) {
                        eval::JointRef r = it->second;
                        double v0 = q0;
                        std::string alias;
                        if (auto o = eval::outerJointName(project, *comp, var)) {
                            if (auto rr = eval::resolveJoint(project, *comp, o->first, false, nullptr);
                                rr && std::abs(std::abs(rr->scale) - 1) < 1e-12) {
                                alias = o->first;
                                r = *rr;
                                v0 = (q0 - r.offset) / r.scale;
                                if (r.scale < 0) axis = -axis;   // internal = -exposed: the exposed value turns the other way
                            }
                        }
                        if (placed.size() == 1 && !alias.empty()) name = sdfName(alias);
                        bounded = r.bounded;
                        lo = r.lo - v0;
                        hi = r.hi - v0;
                        if (bounded && (lo > 1e-9 || hi < -1e-9))
                            res.warnings.push_back("joint `" + (alias.empty() ? var : alias) + "` is outside its range at pose " + req.poseLabel);
                    }
                    if (!p.s.rotation) lo *= kM, hi *= kM;
                    name = unique(used, name);
                    // The child: the next helper link, or the link the joint carries.
                    int child = other;
                    if (k + 1 < placed.size()) {
                        SdfLink h;
                        h.name = unique(used, name + "_link");
                        h.helper = true;
                        child = int(links.size());
                        links.push_back(h);
                        reached.push_back(true);
                        ++helperCount;
                    }
                    // The child's frame: on the joint (the joint's own frame is the child's).
                    links[size_t(child)].frame = Frame{rightHanded(p.frame), p.point};
                    const std::string sdfType = p.s.rotation ? (bounded ? "revolute" : "continuous") : "prismatic";
                    std::ostringstream o;
                    o << "    <joint name=\"" << name << "\" type=\"" << sdfType << "\">\n";
                    if (const std::string& doc = mj.joint->decl.doc; !doc.empty()) o << "      <!-- " << xmlEscape(doc) << " -->\n";
                    o << "      <parent>" << links[size_t(parent)].name << "</parent>\n      <child>" << links[size_t(child)].name << "</child>\n";
                    o << "      <axis>\n        <xyz expressed_in=\"__model__\">" << vec3(axis.normalized()) << "</xyz>\n";
                    const double torque = mj.joint->decl.motor ? mj.joint->decl.torque : 0;   // [JNT-11]
                    if (bounded || !p.s.rotation || torque > 0) {
                        o << "        <limit>\n";
                        if (bounded) o << "          <lower>" << fmt(lo) << "</lower>\n          <upper>" << fmt(hi) << "</upper>\n";
                        else if (!p.s.rotation) o << "          <lower>-1e16</lower>\n          <upper>1e16</upper>\n";
                        if (torque > 0) o << "          <effort>" << fmt(torque) << "</effort>\n";
                        o << "        </limit>\n";
                    }
                    o << "      </axis>\n    </joint>\n";
                    const bool motor = mj.joint->decl.motor && placed.size() == 1;
                    joints.push_back({o.str(), name, motor, torque, p.s.rotation});
                    ++jointCount;
                    parent = child;
                }
            }
        }
    };
    int fixedLink = -1;
    for (size_t i = 0; i < mech.links.size(); ++i)
        if (mech.links[i].fixed && fixedLink < 0) fixedLink = int(i);
    if (!mech.links.empty()) grow(std::max(fixedLink, 0));
    int floating = 0;
    for (size_t i = 0; i < mech.links.size(); ++i)
        if (!reached[i]) {
            ++floating;
            grow(int(i));
        }

    // Visuals and collisions: each body's mesh in its instance's frame, shared by copies of a shape.
    struct Shared {
        const void* tshape;
        bool mirrored;
        size_t vertices, indices;
        std::string file;
    };
    std::vector<Shared> shared;
    std::set<std::string> fileNames;
    std::map<std::string, QByteArray> meshFiles;   // path below the model folder -> STL
    int parts = 0, triangles = 0, cables = 0;
    double minZ = 1e300;
    std::vector<int> linkOfBody(built.bodies.size(), -1);
    for (size_t bi = 0; bi < built.bodies.size(); ++bi) {
        const auto& b = built.bodies[bi];
        if (!b.route.empty()) {
            ++cables;
            continue;
        }
        if (b.construction || b.reference || b.through || b.mesh.empty()) continue;
        const int li = linkOfNode(mech, b.instance);
        linkOfBody[bi] = li;
        SdfLink& L = links[size_t(li)];
        Frame inst{massBodies[bi].R, massBodies[bi].t};
        if (inst.R.determinant() < 0) inst.R.col(2) = -inst.R.col(2);   // [MIR-1] mirrored: the mesh holds the mirror image
        inst.R = rightHanded(inst.R);
        const geom::Mesh& m = b.mesh;
        const size_t nv = m.positions.size() / 3;
        for (size_t k = 0; k < nv; ++k) minZ = std::min(minZ, double(m.positions[3 * k + 2]));
        const void* key = b.shape ? static_cast<const void*>(b.shape->TShape().get()) : nullptr;
        std::string file;
        for (auto& s : shared)
            if (key && s.tshape == key && s.mirrored == b.mirrored && s.vertices == nv && s.indices == m.indices.size()) file = s.file;
        const std::string label = b.instance.empty() ? b.name : b.instance + "/" + b.name;
        if (file.empty()) {
            const Frame inv = inst.inverse();
            std::vector<Eigen::Vector3f> local(nv);
            for (size_t k = 0; k < nv; ++k)
                local[k] = ((inv.R * Eigen::Vector3d(m.positions[3 * k], m.positions[3 * k + 1], m.positions[3 * k + 2]) + inv.t) * kM).cast<float>();
            std::string owner = massBodies[bi].owner;
            owner = owner.substr(owner.rfind(':') + 1);
            file = "meshes/" + unique(fileNames, sdfName(owner + "_" + b.name) + (b.mirrored ? "_mirrored" : "")) + ".stl";
            meshFiles[file] = stl("RobotCAD " + label + (b.mirrored ? " MIRRORED" : "") + ", m", local, m.indices);
            shared.push_back({key, b.mirrored, nv, m.indices.size(), file});
        }
        ++parts;
        triangles += int(m.indices.size() / 3);
        const std::string vname = sdfName(label);
        const std::string at = pose(L.frame.inverse() * inst);
        QColor c(QString::fromStdString(b.colour));
        const std::string rgb = fmt(c.redF()) + " " + fmt(c.greenF()) + " " + fmt(c.blueF()) + " 1";
        std::ostringstream o;
        o << "      <visual name=\"" << vname << "\">\n        <pose>" << at << "</pose>\n"
          << "        <geometry><mesh><uri>" << file << "</uri></mesh></geometry>\n"
          << "        <material><ambient>" << rgb << "</ambient><diffuse>" << rgb << "</diffuse><specular>0.1 0.1 0.1 1</specular></material>\n"
          << "      </visual>\n"
          << "      <collision name=\"" << vname << "_collision\">\n        <pose>" << at << "</pose>\n"
          << "        <geometry><mesh><uri>" << file << "</uri></mesh></geometry>\n      </collision>\n";
        L.visuals.push_back(o.str());
    }
    if (!parts) {
        res.text = "`" + req.component + "` has no material parts to export (construction layers and reference instances are left out). "
                   "Nothing was written.";
        return res;
    }

    // [SDF-4] Inertia: each known mass spread over its bodies' volume, moved rigidly onto its known centre.
    std::vector<Moments> bodyMoments(built.bodies.size());
    std::vector<bool> haveMoments(built.bodies.size(), false);
    for (auto& item : mass.known) {
        double V = 0;
        Eigen::Vector3d first = Eigen::Vector3d::Zero();
        std::set<int> itemLinks;
        for (size_t bi : item.bodies) {
            if (bi >= built.bodies.size() || linkOfBody[bi] < 0) continue;
            if (!haveMoments[bi]) bodyMoments[bi] = moments(built.bodies[bi].mesh), haveMoments[bi] = true;
            V += bodyMoments[bi].V;
            first += bodyMoments[bi].first;
            itemLinks.insert(linkOfBody[bi]);
        }
        if (V <= 0) continue;
        const Eigen::Vector3d d = itemLinks.size() == 1 ? Eigen::Vector3d(item.centre - first / V) : Eigen::Vector3d::Zero();
        for (size_t bi : item.bodies) {
            if (bi >= built.bodies.size() || linkOfBody[bi] < 0) continue;
            const Moments& mo = bodyMoments[bi];
            const double rho = item.grams / V;   // g per mm3
            SdfLink& L = links[size_t(linkOfBody[bi])];
            const Eigen::Vector3d c = mo.V > 0 ? Eigen::Vector3d(mo.first / mo.V) : Eigen::Vector3d::Zero();
            L.mass += rho * mo.V;
            L.first += rho * (mo.first + mo.V * d);
            L.second += rho * (mo.second + mo.V * (d * c.transpose() + c * d.transpose() + d * d.transpose()));
        }
    }

    // model.sdf
    std::ostringstream sdf;
    sdf << "<?xml version=\"1.0\"?>\n<!-- Exported by RobotCAD from Component " << xmlEscape(req.component) << " at pose "
        << xmlEscape(req.poseLabel) << ". Units: metres, kilograms, radians. Joint positions are 0 at that pose. -->\n"
        << "<sdf version=\"1.9\">\n  <model name=\"" << modelName << "\">\n";
    double totalKg = 0;
    std::vector<std::string> massless;
    for (auto& L : links) {
        sdf << "    <link name=\"" << L.name << "\">\n      <pose>" << pose(L.frame) << "</pose>\n";
        double m = L.mass * kM;   // kg
        Eigen::Vector3d com = Eigen::Vector3d::Zero();
        Eigen::Matrix3d I = Eigen::Matrix3d::Zero();
        if (L.mass > 0) {
            const Eigen::Vector3d c = L.first / L.mass;   // world, mm
            const Eigen::Matrix3d C = L.second - L.mass * c * c.transpose();   // about the centre, g mm2
            const Eigen::Matrix3d Iw = Eigen::Matrix3d::Identity() * C.trace() - C;
            I = L.frame.R.transpose() * Iw * L.frame.R * 1e-9;   // kg m2, in the link's frame
            com = L.frame.R.transpose() * (c - L.frame.t);
        }
        if (m <= 0) {
            // A helper link of a chain, or a link without material: a token mass so the physics engine accepts it.
            if (!L.helper) massless.push_back(L.name);
            m = 1e-6;
            I = Eigen::Matrix3d::Identity() * 1e-12;
        }
        totalKg += L.helper || L.mass <= 0 ? 0 : m;
        // Keep it positive definite (a thin or point-like body): a floor relative to its largest moment.
        const double floor = std::max(1e-12, I.diagonal().maxCoeff() * 1e-6);
        for (int k = 0; k < 3; ++k) I(k, k) = std::max(I(k, k), floor);
        sdf << "      <inertial>\n        <pose>" << vec3(com * kM) << " 0 0 0</pose>\n        <mass>" << fmt(m) << "</mass>\n"
            << "        <inertia><ixx>" << fmt(I(0, 0)) << "</ixx><ixy>" << fmt(I(0, 1)) << "</ixy><ixz>" << fmt(I(0, 2))
            << "</ixz><iyy>" << fmt(I(1, 1)) << "</iyy><iyz>" << fmt(I(1, 2)) << "</iyz><izz>" << fmt(I(2, 2)) << "</izz></inertia>\n"
            << "      </inertial>\n";
        for (auto& v : L.visuals) sdf << v;
        sdf << "    </link>\n";
    }
    for (auto& j : joints) sdf << j.text;
    // Motor joints: a position controller each (target 0 = the exported pose), and the joint states published.
    // [JNT-11] With the motor's torque: full torque at 0.05 rad (or 2 mm) off target, limited to it. Without: a guess
    // for small servos (gain 2, at most 1 N m), and a warning.
    int motors = 0;
    std::vector<std::string> noTorque;
    for (auto& j : joints)
        if (j.motor) {
            ++motors;
            const double limit = j.torque > 0 ? j.torque : 1.0;
            const double p = j.torque > 0 ? j.torque / (j.rotation ? 0.05 : 0.002) : 2.0;
            if (j.torque <= 0) noTorque.push_back(j.name);
            sdf << "    <plugin filename=\"gz-sim-joint-position-controller-system\" name=\"gz::sim::systems::JointPositionController\">\n"
                << "      <joint_name>" << j.name << "</joint_name>\n      <p_gain>" << fmt(p) << "</p_gain>\n      <i_gain>0</i_gain>\n"
                << "      <d_gain>" << fmt(p * 0.01) << "</d_gain>\n      <cmd_max>" << fmt(limit) << "</cmd_max>\n      <cmd_min>"
                << fmt(-limit) << "</cmd_min>\n    </plugin>\n";
        }
    if (!noTorque.empty()) {
        std::string w = "motor joints without a torque (set_joint_motor) got a guessed controller (gain 2, at most 1 N m or 1 N):";
        for (auto& n : noTorque) w += " " + n;
        res.warnings.push_back(w);
    }
    sdf << "    <plugin filename=\"gz-sim-joint-state-publisher-system\" name=\"gz::sim::systems::JointStatePublisher\"/>\n";
    sdf << "  </model>\n</sdf>\n";

    std::ostringstream config;
    config << "<?xml version=\"1.0\"?>\n<model>\n  <name>" << modelName << "</name>\n  <version>1.0</version>\n"
           << "  <sdf version=\"1.9\">model.sdf</sdf>\n  <author>\n    <name>RobotCAD</name>\n  </author>\n"
           << "  <description>" << xmlEscape(req.component) << " (" << xmlEscape(comp->doc) << "), exported by RobotCAD at pose "
           << xmlEscape(req.poseLabel) << "</description>\n</model>\n";

    std::ostringstream world;
    const double z = (minZ < 1e299 ? -minZ : 0) * kM + 0.002;   // resting just above the ground
    world << "<?xml version=\"1.0\"?>\n<!-- A world with the model " << modelName << " on the ground. Run it with:\n"
          << "       GZ_SIM_RESOURCE_PATH=<the folder that holds " << modelName << "> gz sim _example/demo.world\n-->\n"
          << "<sdf version=\"1.9\">\n  <world name=\"demo\">\n"
          << "    <physics name=\"1ms\" type=\"ignored\">\n      <max_step_size>0.001</max_step_size>\n"
          << "      <real_time_factor>1.0</real_time_factor>\n    </physics>\n"
          << "    <plugin filename=\"gz-sim-physics-system\" name=\"gz::sim::systems::Physics\"/>\n"
          << "    <plugin filename=\"gz-sim-user-commands-system\" name=\"gz::sim::systems::UserCommands\"/>\n"
          << "    <plugin filename=\"gz-sim-scene-broadcaster-system\" name=\"gz::sim::systems::SceneBroadcaster\"/>\n"
          << "    <light type=\"directional\" name=\"sun\">\n      <cast_shadows>true</cast_shadows>\n      <pose>0 0 10 0 0 0</pose>\n"
          << "      <diffuse>0.8 0.8 0.8 1</diffuse>\n      <specular>0.2 0.2 0.2 1</specular>\n"
          << "      <direction>-0.5 0.1 -0.9</direction>\n    </light>\n"
          << "    <model name=\"ground_plane\">\n      <static>true</static>\n      <link name=\"link\">\n"
          << "        <collision name=\"collision\"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>\n"
          << "        <visual name=\"visual\"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>\n"
          << "          <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material></visual>\n"
          << "      </link>\n    </model>\n"
          << "    <include>\n      <uri>model://" << modelName << "</uri>\n      <name>" << modelName << "</name>\n"
          << "      <pose>0 0 " << fmt(z) << " 0 0 0</pose>\n    </include>\n  </world>\n</sdf>\n";

    std::string error;
    auto put = [&](const std::string& rel, const QByteArray& data) {
        const QString path = dir + "/" + QString::fromStdString(rel);
        if (!writeFile(path, data, error)) return false;
        res.files.push_back(path.toStdString());
        return true;
    };
    if (!put("model.config", QByteArray::fromStdString(config.str())) || !put("model.sdf", QByteArray::fromStdString(sdf.str())) ||
        !put("_example/demo.world", QByteArray::fromStdString(world.str()))) {
        res.text = error;
        return res;
    }
    for (auto& [rel, data] : meshFiles)
        if (!put(rel, data)) {
            res.text = error;
            return res;
        }

    if (!massless.empty()) {
        std::string w = "links with no material part were given a token mass (1 mg):";
        for (auto& n : massless) w += " " + n;
        res.warnings.push_back(w);
    }
    if (cables) res.warnings.push_back("cables are left out (they have no mass yet)");
    res.ok = true;
    std::ostringstream o;
    o << "Exported `" << req.component << "` at pose " << req.poseLabel << " as the Gazebo model `" << modelName << "` (SDF 1.9) to "
      << dir.toStdString() << ":\n  " << links.size() - size_t(helperCount) << " link" << (links.size() - size_t(helperCount) == 1 ? "" : "s");
    if (helperCount) o << " (and " << helperCount << " helper link" << (helperCount == 1 ? "" : "s") << " between the joints of multi-axis joints)";
    o << ", " << jointCount << " joint" << (jointCount == 1 ? "" : "s");
    if (!fixedJoints.empty()) o << " and " << fixedJoints.size() << " fixed";
    o << ", " << parts << " part" << (parts == 1 ? "" : "s") << " (" << meshFiles.size() << " mesh files, " << triangles
      << " triangles, visual and collision), " << fmt(totalKg * 1000) << " g.";
    if (floating) o << "\n  " << floating << " link" << (floating == 1 ? " is" : "s are") << " not joined to the rest: free in the model.";
    if (motors)
        o << "\n  " << motors << " motor joint" << (motors == 1 ? "" : "s") << " with a position controller (target 0 = this pose; "
          << "command: gz topic -t /model/" << modelName << "/joint/<joint>/0/cmd_pos -m gz.msgs.Double -p 'data: 0.3').";
    o << "\n  Joints:";
    for (auto& j : joints) o << " " << j.name;
    o << "\n  Try it: GZ_SIM_RESOURCE_PATH=" << QFileInfo(dir).absolutePath().toStdString() << " gz sim " << dir.toStdString()
      << "/_example/demo.world";
    for (auto& w : res.warnings) o << "\nwarning: " << w;
    res.text = o.str();
    return res;
}

} // namespace rc::api
