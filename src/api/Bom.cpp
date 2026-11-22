#include "api/Bom.h"

#include "eval/ComponentSystem.h"
#include "geom/Build.h"
#include "geom/Congruence.h"
#include "io/ProjectIO.h"
#include "render/ViewImage.h"
#include "slicer/Slicer.h"

#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <Standard_Failure.hxx>
#include <TopLoc_Location.hxx>

#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>
#include <QStandardPaths>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <set>
#include <sstream>

namespace rc::bom {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

// FNV-1a, 64 bit, as hex.
struct Fnv {
    std::uint64_t h = 1469598103934665603ULL;
    void add(const std::string& s) {
        for (unsigned char c : s) {
            h ^= c;
            h *= 1099511628211ULL;
        }
        h ^= 0xff;   // separator
        h *= 1099511628211ULL;
    }
    std::string hex() const {
        char b[20];
        std::snprintf(b, sizeof b, "%016llx", static_cast<unsigned long long>(h));
        return b;
    }
};

std::string numberText(double v) {
    char b[32];
    std::snprintf(b, sizeof b, "%.17g", v);
    return b;
}

struct Fingerprint {
    double volume = 0, area = 0;
    std::array<double, 3> moments{};
    bool same(const Fingerprint& o) const {
        auto close = [](double a, double b) { return std::abs(a - b) <= 1e-6 * std::max({1.0, std::abs(a), std::abs(b)}); };
        return close(volume, o.volume) && close(area, o.area) && close(moments[0], o.moments[0]) &&
               close(moments[1], o.moments[1]) && close(moments[2], o.moments[2]);
    }
};

Fingerprint fingerprintOf(const TopoDS_Shape& s) {
    Fingerprint f;
    try {
        GProp_GProps v, a;
        BRepGProp::VolumeProperties(s, v);
        BRepGProp::SurfaceProperties(s, a);
        f.volume = v.Mass();
        f.area = a.Mass();
        GProp_PrincipalProps pp = v.PrincipalProperties();
        double i1 = 0, i2 = 0, i3 = 0;
        pp.Moments(i1, i2, i3);
        f.moments = {i1, i2, i3};
        std::sort(f.moments.begin(), f.moments.end());
    } catch (const Standard_Failure&) {
    }
    return f;
}

// [BOM-10] Volume, area and principal moments do not change under reflection: a part and its mirror image (from a
// mirrored instance, or from a parameter that moves a feature to the other side) have the same fingerprint. Copies
// whose fingerprints match are compared as shapes (geom::congruent). When that cannot tell (axes not defined: a
// round part, or two equal moments), the mirrored flag decides, as before.

// The box of a body in its Component's own frame (children are placed by location).
std::array<double, 3> localSize(const TopoDS_Shape& s) {
    Bnd_Box b;
    try {
        BRepBndLib::AddOptimal(s.Located(TopLoc_Location()), b, false, false);
    } catch (const Standard_Failure&) {
    }
    if (b.IsVoid()) return {0, 0, 0};
    double x0, y0, z0, x1, y1, z1;
    b.Get(x0, y0, z0, x1, y1, z1);
    return {x1 - x0, y1 - y0, z1 - z0};
}

// A small picture of some meshes, iso view; "" when nothing could be drawn (no display).
std::string thumbnailOf(const std::vector<const geom::Body*>& bodies) {
    std::vector<render::ViewBody> vb;
    for (auto* b : bodies) {
        if (!b || b->mesh.empty()) continue;
        render::ViewBody v;
        v.key = b->instance.empty() ? b->name : b->instance + "/" + b->name;
        v.mesh = &b->mesh;
        v.colour = QColor(QString::fromStdString(b->colour));
        vb.push_back(v);
    }
    if (vb.empty()) return {};
    try {
        auto cam = render::standardCamera("iso");
        if (!cam) return {};
        cam->name.clear();
        render::ViewOptions opt;
        opt.width = 192;
        opt.height = 192;
        opt.scaleBar = false;
        std::vector<render::Ruler> rulers;
        QImage img = render::renderView(vb, {}, rulers, *cam, opt);
        if (img.isNull()) return {};
        return render::toPng(img).toBase64().toStdString();
    } catch (...) {
        return {};
    }
}

std::string pathWithDots(std::string p) {
    std::replace(p.begin(), p.end(), '/', '.');
    return p;
}

} // namespace

Keys stalenessKeys(const Project& project, const std::string& root) {
    Keys k;
    std::function<void(const std::string&)> visit = [&](const std::string& qn) {
        if (k.components.count(qn)) return;
        const Component* c = project.component(qn);
        if (!c) {
            k.components[qn] = "missing";
            return;
        }
        Fnv h;
        h.add(io::componentGeometryText(*c));
        h.add(c->supplyMethod);
        h.add(c->manufacturingProcess);
        h.add(c->willGenerateBom ? "bom" : "");
        // Not the print faces: they change how a part is exported, not what the parts are.
        for (auto& [path, v] : project.resolvedFor(qn).values) h.add(path + "=" + numberText(v));
        k.components[qn] = h.hex();
        if (c->supplyMethod == "purchased" && qn != root) return;   // not looked into
        for (auto& in : c->instances) visit(in.component);
    };
    visit(root);
    Fnv all;
    all.add(root);
    for (auto& [qn, h] : k.components) all.add(qn + ":" + h);
    k.key = all.hex();
    return k;
}

std::string staleReason(const Snapshot& s, const Keys& now) {
    if (s.key == now.key) return {};
    std::vector<std::string> changed, added, removed;
    for (auto& [qn, h] : now.components) {
        auto it = s.componentKeys.find(qn);
        if (it == s.componentKeys.end()) added.push_back(qn);
        else if (it->second != h) changed.push_back(qn);
    }
    for (auto& [qn, h] : s.componentKeys)
        if (!now.components.count(qn)) removed.push_back(qn);
    std::ostringstream o;
    auto list = [&](const std::vector<std::string>& v, const char* what) {
        if (v.empty()) return;
        if (o.tellp() > 0) o << "; ";
        for (size_t i = 0; i < v.size() && i < 5; ++i) o << (i ? ", " : "") << q(v[i]);
        if (v.size() > 5) o << " and " << v.size() - 5 << " more";
        o << " " << what;
    };
    list(changed, changed.size() == 1 ? "changed" : "changed");
    list(added, "added");
    list(removed, "no longer used");
    std::string r = o.str();
    return r.empty() ? "the design changed" : r;
}

Snapshot compute(const Project& project, const std::string& rootName, bool thumbnails) {
    Snapshot s;
    s.root = rootName;
    auto keys = stalenessKeys(project, rootName);
    s.key = keys.key;
    s.componentKeys = keys.components;
    s.updated = QDateTime::currentDateTimeUtc().toString(Qt::ISODate).toStdString();
    const Component* root = project.component(rootName);
    auto problem = [&](Severity sev, const std::string& code, const std::string& msg, const std::string& hint,
                       std::vector<std::string> members = {}) {
        Problem p;
        p.severity = sev;
        p.code = code;
        p.component = rootName;
        p.message = msg;
        p.hint = hint;
        p.guide = "bom";
        p.members = std::move(members);
        s.problems.push_back(p);
    };
    if (!root) {
        problem(Severity::Error, "unknown_component", q(rootName) + " does not exist", {});
        return s;
    }
    eval::ComponentSystem cs(project, *root, project.resolvedFor(rootName));
    if (!cs.solve().converged) {
        problem(Severity::Error, "no_solution", "the product " + q(rootName) + " does not solve, so it has no parts to list",
                "check_design shows why");
        return s;
    }
    geom::BuildOptions bo;
    bo.tessellate = thumbnails;
    const geom::BuildResult built = geom::build(project, cs, bo);
    for (auto& p : built.problems)
        if (p.severity == Severity::Error) {
            problem(Severity::Error, "build_failed", "the product does not build: " + p.message, "check_design shows the problems");
            return s;
        }

    // Purchased leaves (counted, not looked into) and reference instances (left out), from the instance tree.
    std::map<std::string, std::vector<std::string>> purchased;   // Component -> instance paths
    std::vector<std::string> skipped;                            // instance paths whose bodies are not parts
    std::function<void(const eval::ComponentSystem&, const std::string&)> walk = [&](const eval::ComponentSystem& sys,
                                                                                      const std::string& path) {
        for (auto& name : sys.childNames()) {
            const eval::ComponentSystem* child = sys.child(name);
            if (!child) continue;
            const std::string cp = path.empty() ? name : path + "/" + name;
            const Instance* decl = sys.instanceDecl(name);
            if (decl && decl->reference) {
                skipped.push_back(cp);
                continue;
            }
            if (child->component().supplyMethod == "purchased") {
                purchased[child->component().qualifiedName].push_back(cp);
                skipped.push_back(cp);
                continue;
            }
            walk(*child, cp);
        }
    };
    if (root->supplyMethod == "purchased") purchased[rootName].push_back("");
    else walk(cs, "");
    auto inSkipped = [&](const std::string& inst) {
        for (auto& p : skipped)
            if (inst == p || inst.rfind(p + "/", 0) == 0) return true;
        return false;
    };

    // Final material bodies, grouped by Component, layer and body.
    struct Copy {
        const geom::Body* body;
        Fingerprint fp;
        std::vector<std::string> extra;   // modifiers from outside the Component
        mutable std::optional<std::pair<geom::SolidMesh, geom::ShapeFrame>> shape;   // [BOM-10] made when first compared
    };
    std::map<std::tuple<std::string, std::string, std::string>, std::vector<Copy>> groups;
    std::map<std::tuple<std::string, std::string, std::string>, const Component*> owners;
    if (root->supplyMethod != "purchased")
        for (auto& b : built.bodies) {
            if (b.construction || b.reference || !b.shape || b.through || !b.route.empty()) continue;   // [CAB-2] no cables
            if (!b.instance.empty() && inSkipped(b.instance)) continue;
            const eval::ComponentSystem* os = b.instance.empty() ? &cs : cs.systemAt(b.instance);
            const Component& oc = os ? os->component() : *root;
            std::set<std::string> own;
            for (auto& f : oc.features) own.insert(f.name);
            for (auto& m : oc.modifiers) own.insert(m.name);
            Copy c{&b, fingerprintOf(*b.shape), {}, {}};
            for (auto& f : b.features)
                if (!own.count(f) && std::find(c.extra.begin(), c.extra.end(), f) == c.extra.end()) c.extra.push_back(f);
            auto key = std::make_tuple(oc.qualifiedName, b.layer, b.name);
            groups[key].push_back(c);
            owners[key] = &oc;
        }

    for (auto& [key, copies] : groups) {
        const auto& [comp, layer, body] = key;
        const Component& oc = *owners[key];
        // Copies with the same shape are one part; different shapes are variants.
        auto shapeOf = [](const Copy& c) -> const std::pair<geom::SolidMesh, geom::ShapeFrame>& {
            if (!c.shape) {
                geom::SolidMesh m = geom::solidMesh(c.body->mesh);
                geom::ShapeFrame f = geom::shapeFrame(m);
                c.shape.emplace(std::move(m), f);
            }
            return *c.shape;
        };
        auto sameShape = [&](const Copy& x, const Copy& y) {
            const auto& [mx, fx] = shapeOf(x);
            const auto& [my, fy] = shapeOf(y);
            auto r = geom::congruent(mx, fx, my, fy);
            if (r) return *r;
            return x.body->mirrored == y.body->mirrored;   // [MIR-1] axes not defined: the instance's mirror decides
        };
        std::vector<std::vector<const Copy*>> clusters;
        for (auto& c : copies) {
            bool placed = false;
            for (auto& cl : clusters)
                // [MIR-1] A mirror image has the same volume, area and moments but is another part to make.
                if (cl.front()->fp.same(c.fp) && sameShape(*cl.front(), c)) {
                    cl.push_back(&c);
                    placed = true;
                    break;
                }
            if (!placed) clusters.push_back({&c});
        }
        const std::string base = comp + "." + body;
        std::map<std::string, int> labelCount;
        std::vector<std::string> labels;
        for (auto& cl : clusters) {
            std::string label;
            if (cl.front()->extra.empty()) label = cl.front()->body->mirrored ? "mirrored" : "plain";
            else {
                label = cl.front()->body->mirrored ? "mirrored, cut by " : "cut by ";
                for (size_t i = 0; i < cl.front()->extra.size(); ++i) label += (i ? ", " : "") + cl.front()->extra[i];
            }
            labels.push_back(label);
            ++labelCount[label];
        }
        std::map<std::string, int> seen;
        bool baseTaken = false;
        for (size_t i = 0; i < clusters.size(); ++i) {
            auto& cl = clusters[i];
            Part p;
            p.component = comp;
            p.layer = layer;
            p.body = body;
            p.supply = oc.supplyMethod;
            p.process = oc.manufacturingProcess;
            p.material = cl.front()->body->material;
            p.colour = cl.front()->body->colour;
            p.doc = oc.doc;
            p.quantity = int(cl.size());
            for (auto* c : cl) p.copies.push_back(c->body->instance);
            p.cutBy = cl.front()->extra;
            p.volume = cl.front()->fp.volume;
            p.area = cl.front()->fp.area;
            p.moments = cl.front()->fp.moments;
            p.size = localSize(*cl.front()->body->shape);
            if (clusters.size() == 1) {
                p.id = base;
            } else {
                // Named by what makes it differ; numbered when that is the same for several shapes.
                p.variant = labelCount[labels[i]] > 1 ? "variant " + std::to_string(++seen[labels[i]]) : labels[i];
                if (!baseTaken && labels[i] == "plain") {
                    p.id = base;
                    baseTaken = true;
                } else {
                    p.id = base + "@" + pathWithDots(p.copies.front());
                }
            }
            if (thumbnails) p.thumbnail = thumbnailOf({cl.front()->body});
            s.parts.push_back(std::move(p));
        }
        if (clusters.size() > 1) {
            std::string list;
            for (size_t i = 0; i < clusters.size(); ++i) list += (i ? "; " : "") + labels[i] + " x" + std::to_string(clusters[i].size());
            problem(Severity::Info, "part_variants",
                    q(base) + " makes " + std::to_string(clusters.size()) + " different parts (" + list + ")",
                    "a modifier of a containing Component cuts some copies in place; if that is not meant, cut all of them or none",
                    {base});
        }
    }
    for (auto& [comp, paths] : purchased) {
        Part p;
        p.id = comp;
        p.component = comp;
        p.purchased = true;
        p.supply = "purchased";
        p.quantity = int(paths.size());
        p.copies = paths;
        if (const Component* c = project.component(comp)) p.doc = c->doc;
        if (thumbnails) {
            std::vector<const geom::Body*> bodies;
            const std::string& first = paths.front();
            for (auto& b : built.bodies)
                if (!b.construction && !b.reference && b.shape && b.route.empty() &&
                    (first.empty() || b.instance == first || b.instance.rfind(first + "/", 0) == 0))
                    bodies.push_back(&b);
            p.thumbnail = thumbnailOf(bodies);
        }
        s.parts.push_back(std::move(p));
    }
    std::sort(s.parts.begin(), s.parts.end(), [](const Part& a, const Part& b) {
        return std::tie(a.purchased, a.component, a.body, a.id) < std::tie(b.purchased, b.component, b.body, b.id);
    });
    // [BOM-6] The fingerprint cross-check: different parts that look the same (a duplicated Component?).
    for (size_t i = 0; i < s.parts.size(); ++i)
        for (size_t j = i + 1; j < s.parts.size(); ++j) {
            const Part &a = s.parts[i], &b = s.parts[j];
            if (a.purchased || b.purchased || a.component == b.component) continue;
            Fingerprint fa{a.volume, a.area, a.moments}, fb{b.volume, b.area, b.moments};
            if (fa.volume > 0 && fa.same(fb))
                problem(Severity::Info, "parts_look_identical",
                        "the parts " + q(a.id) + " and " + q(b.id) + " have the same volume, area and moments",
                        "if they are one part, use one Component for both", {a.id, b.id});
        }
    // Components in the product that do not say how they are obtained.
    for (auto& p : s.parts)
        if (p.supply.empty())
            problem(Severity::Warning, "supply_method_missing", q(p.component) + " (part " + q(p.id) + ") does not say how it is obtained",
                    "set_supply_method(\"" + p.component + "\", ...)", {p.component});
    return s;
}

std::string changes(const Snapshot* before, const Snapshot& after) {
    int printed = 0, made = 0, bought = 0, items = 0;
    for (auto& p : after.parts) {
        if (p.purchased) {
            ++items;
            bought += p.quantity;
        } else {
            ++made;
            if (p.process == "fdm" || p.process == "resin") printed += p.quantity;
        }
    }
    std::ostringstream o;
    o << "Bill of materials of " << q(after.root) << ": " << made << " made parts (" << printed << " printed copies), "
      << items << " purchased items (" << bought << " in all).";
    for (auto& pr : after.problems)
        if (pr.severity == Severity::Error) o << "\nError: " << pr.message;
    if (!before) {
        o << "\nFirst bill of materials of this product.";
    } else {
        std::map<std::string, const Part*> old, now;
        for (auto& p : before->parts) old[p.id] = &p;
        for (auto& p : after.parts) now[p.id] = &p;
        std::vector<std::string> added, removed, counted;
        for (auto& [id, p] : now) {
            auto it = old.find(id);
            if (it == old.end()) added.push_back(id + " x" + std::to_string(p->quantity));
            else if (it->second->quantity != p->quantity)
                counted.push_back(id + ": " + std::to_string(it->second->quantity) + " -> " + std::to_string(p->quantity));
        }
        for (auto& [id, p] : old)
            if (!now.count(id)) removed.push_back(id);
        auto list = [&](const char* what, const std::vector<std::string>& v) {
            if (v.empty()) return;
            o << "\n" << what << ": ";
            for (size_t i = 0; i < v.size(); ++i) o << (i ? ", " : "") << v[i];
        };
        list("New parts", added);
        list("Removed parts", removed);
        list("Re-counted", counted);
        if (added.empty() && removed.empty() && counted.empty()) o << "\nNo change in the parts or their counts.";
    }
    int infos = 0;
    for (auto& pr : after.problems)
        if (pr.severity != Severity::Error) ++infos;
    if (infos) o << "\n" << infos << " note" << (infos == 1 ? "" : "s") << " (variants, look-alike parts, undeclared supply): bom(\"" << after.root << "\").problems.";
    return o.str();
}

QVariantMap toVariant(const Part& p, const std::map<std::string, std::string>& notes) {
    auto list = [](const std::vector<std::string>& v) {
        QVariantList l;
        for (auto& x : v) l.push_back(QString::fromStdString(x));
        return l;
    };
    QVariantMap m{{"id", QString::fromStdString(p.id)},
                  {"component", QString::fromStdString(p.component)},
                  {"purchased", p.purchased},
                  {"supply_method", QString::fromStdString(p.supply)},
                  {"quantity", p.quantity},
                  {"copies", list(p.copies)}};
    if (!p.purchased) {
        m["layer"] = QString::fromStdString(p.layer);
        m["body"] = QString::fromStdString(p.body);
        m["manufacturing_process"] = QString::fromStdString(p.process);
        m["material"] = QString::fromStdString(p.material);
        m["volume"] = p.volume;
        m["size"] = QVariantList{p.size[0], p.size[1], p.size[2]};
        if (!p.variant.empty()) m["variant"] = QString::fromStdString(p.variant);
        if (!p.cutBy.empty()) m["cut_by"] = list(p.cutBy);
    }
    if (auto it = notes.find(p.id); it != notes.end()) m["note"] = QString::fromStdString(it->second);
    return m;
}

QVariantMap toVariant(const Snapshot* s, const std::string& root, bool stale, const std::string& reason,
                      const std::map<std::string, std::string>& notes) {
    QVariantMap m{{"root", QString::fromStdString(root)}, {"stale", stale}};
    if (!s) {
        m["reason"] = "there is no bill of materials yet: call the update_bom tool";
        m["parts"] = QVariantList{};
        return m;
    }
    if (stale) m["reason"] = QString::fromStdString(reason + ": call the update_bom tool");
    m["updated"] = QString::fromStdString(s->updated);
    QVariantList parts;
    for (auto& p : s->parts) parts.push_back(toVariant(p, notes));
    m["parts"] = parts;
    QVariantList problems;
    for (auto& p : s->problems)
        problems.push_back(QVariantMap{{"severity", QString::fromStdString(severityName(p.severity))},
                                       {"code", QString::fromStdString(p.code)},
                                       {"message", QString::fromStdString(p.message)},
                                       {"hint", QString::fromStdString(p.hint)}});
    m["problems"] = problems;
    return m;
}


// ---------------------------------------------------------------------------------------------------
// [PLAN-*] Print plans and the plan file.

std::string planFilePath(const std::string& root) {
    std::string p = root;
    for (size_t i; (i = p.find("::")) != std::string::npos;) p.replace(i, 2, "/");
    return kPrintPlanFolder + "/" + p + "/plan.json";
}

std::string planFileRoot(const std::string& rel) {
    const std::string head = kPrintPlanFolder + "/", tail = "/plan.json";
    if (rel.size() <= head.size() + tail.size() || rel.compare(0, head.size(), head) != 0 ||
        rel.compare(rel.size() - tail.size(), tail.size(), tail) != 0)
        return {};
    std::string p = rel.substr(head.size(), rel.size() - head.size() - tail.size());
    for (size_t i; (i = p.find('/')) != std::string::npos;) p.replace(i, 1, "::");
    return isValidQualifiedName(p) ? p : std::string();
}

namespace {
QString qs(const std::string& s) { return QString::fromStdString(s); }
std::string ss(const QJsonValue& v) { return v.toString().toStdString(); }
QJsonArray strings(const std::vector<std::string>& v) {
    QJsonArray a;
    for (auto& x : v) a.push_back(qs(x));
    return a;
}
std::vector<std::string> strings(const QJsonValue& v) {
    std::vector<std::string> out;
    for (auto x : v.toArray()) out.push_back(ss(x));
    return out;
}
QJsonArray numbers3(const std::array<double, 3>& v) { return QJsonArray{v[0], v[1], v[2]}; }
std::array<double, 3> numbers3(const QJsonValue& v) {
    auto a = v.toArray();
    return {a.size() > 0 ? a[0].toDouble() : 0, a.size() > 1 ? a[1].toDouble() : 0, a.size() > 2 ? a[2].toDouble() : 0};
}
} // namespace

std::string toJson(const RootData& d, const std::string& root) {
    QJsonObject o;
    o["format"] = 1;
    o["root"] = qs(root);
    if (d.snapshot) {
        const Snapshot& sn = *d.snapshot;
        QJsonObject so;
        so["key"] = qs(sn.key);
        so["updated"] = qs(sn.updated);
        QJsonObject keys;
        for (auto& [qn, k] : sn.componentKeys) keys[qs(qn)] = qs(k);
        so["component_keys"] = keys;
        QJsonArray parts;
        for (auto& p : sn.parts) {
            QJsonObject po{{"id", qs(p.id)},          {"component", qs(p.component)}, {"layer", qs(p.layer)},
                           {"body", qs(p.body)},      {"variant", qs(p.variant)},     {"purchased", p.purchased},
                           {"supply", qs(p.supply)},  {"process", qs(p.process)},     {"material", qs(p.material)},
                           {"colour", qs(p.colour)},  {"quantity", p.quantity},       {"copies", strings(p.copies)},
                           {"cut_by", strings(p.cutBy)}, {"volume", p.volume},        {"area", p.area},
                           {"moments", numbers3(p.moments)}, {"size", numbers3(p.size)}, {"doc", qs(p.doc)}};
            if (!p.thumbnail.empty()) cacheThumbnail(thumbnailKey(p, sn.componentKeys), p.thumbnail);   // [PLAN-10]
            parts.push_back(po);
        }
        so["parts"] = parts;
        QJsonArray problems;
        for (auto& p : sn.problems)
            problems.push_back(QJsonObject{{"severity", qs(severityName(p.severity))}, {"code", qs(p.code)},
                                           {"message", qs(p.message)}, {"hint", qs(p.hint)}, {"members", strings(p.members)}});
        so["problems"] = problems;
        o["snapshot"] = so;
    }
    QJsonObject notes;
    for (auto& [id, t] : d.notes) notes[qs(id)] = qs(t);
    o["notes"] = notes;
    QJsonObject aliases;
    for (auto& [a, b] : d.aliases) aliases[qs(a)] = qs(b);
    if (!aliases.isEmpty()) o["renamed_parts"] = aliases;
    QJsonObject plan;
    plan["bed"] = numbers3(d.plan.bed);
    QJsonArray groups;
    for (auto& g : d.plan.groups) {
        QJsonArray entries;
        for (auto& e : g.entries) entries.push_back(QJsonObject{{"part", qs(e.part)}, {"count", e.count}});
        groups.push_back(QJsonObject{{"name", qs(g.name)}, {"settings", qs(g.settings)},
                                     {"done", g.done}, {"entries", entries}});
    }
    plan["groups"] = groups;
    o["plan"] = plan;
    return QJsonDocument(o).toJson(QJsonDocument::Indented).toStdString();
}

std::optional<RootData> fromJson(const std::string& text, std::string* error) {
    auto fail = [&](const std::string& why) -> std::optional<RootData> {
        if (error) *error = why;
        return std::nullopt;
    };
    QJsonParseError pe;
    QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(text), &pe);
    if (pe.error != QJsonParseError::NoError) return fail("not valid JSON: " + pe.errorString().toStdString());
    if (!doc.isObject()) return fail("not a JSON object");
    QJsonObject o = doc.object();
    if (o.value("format").toInt() != 1) return fail("unsupported format (expected \"format\": 1)");
    RootData d;
    if (o.contains("snapshot")) {
        QJsonObject so = o.value("snapshot").toObject();
        Snapshot sn;
        sn.root = ss(o.value("root"));
        sn.key = ss(so.value("key"));
        sn.updated = ss(so.value("updated"));
        const QJsonObject keys = so.value("component_keys").toObject();
        for (auto it = keys.begin(); it != keys.end(); ++it) sn.componentKeys[it.key().toStdString()] = ss(it.value());
        for (auto v : so.value("parts").toArray()) {
            QJsonObject po = v.toObject();
            Part p;
            p.id = ss(po.value("id"));
            if (p.id.empty()) return fail("a part without an id");
            p.component = ss(po.value("component"));
            p.layer = ss(po.value("layer"));
            p.body = ss(po.value("body"));
            p.variant = ss(po.value("variant"));
            p.purchased = po.value("purchased").toBool();
            p.supply = ss(po.value("supply"));
            p.process = ss(po.value("process"));
            p.material = ss(po.value("material"));
            p.colour = ss(po.value("colour"));
            p.quantity = po.value("quantity").toInt();
            p.copies = strings(po.value("copies"));
            p.cutBy = strings(po.value("cut_by"));
            p.volume = po.value("volume").toDouble();
            p.area = po.value("area").toDouble();
            p.moments = numbers3(po.value("moments"));
            p.size = numbers3(po.value("size"));
            p.doc = ss(po.value("doc"));
            p.thumbnail = cachedThumbnail(thumbnailKey(p, sn.componentKeys));   // [PLAN-10] not in the file
            sn.parts.push_back(std::move(p));
        }
        for (auto v : so.value("problems").toArray()) {
            QJsonObject po = v.toObject();
            Problem p;
            const std::string sev = ss(po.value("severity"));
            p.severity = sev == "warning" ? Severity::Warning : sev == "info" ? Severity::Info : Severity::Error;
            p.code = ss(po.value("code"));
            p.message = ss(po.value("message"));
            p.hint = ss(po.value("hint"));
            p.members = strings(po.value("members"));
            p.component = sn.root;
            p.guide = "bom";
            sn.problems.push_back(p);
        }
        d.snapshot = std::move(sn);
    }
    const QJsonObject notes = o.value("notes").toObject();
    for (auto it = notes.begin(); it != notes.end(); ++it) d.notes[it.key().toStdString()] = ss(it.value());
    const QJsonObject aliases = o.value("renamed_parts").toObject();
    for (auto it = aliases.begin(); it != aliases.end(); ++it) d.aliases[it.key().toStdString()] = ss(it.value());
    QJsonObject plan = o.value("plan").toObject();
    if (plan.contains("bed")) d.plan.bed = numbers3(plan.value("bed"));
    std::set<std::string> names;
    for (auto v : plan.value("groups").toArray()) {
        QJsonObject go = v.toObject();
        PlanGroup g;
        g.name = ss(go.value("name"));
        if (g.name.empty()) return fail("a print group without a name");
        if (!names.insert(g.name).second) return fail("two print groups named `" + g.name + "`");
        g.settings = ss(go.value("settings"));
        g.done = go.value("done").toBool();
        for (auto e : go.value("entries").toArray()) {
            QJsonObject eo = e.toObject();
            PlanEntry pe2{ss(eo.value("part")), eo.value("count").toInt()};
            if (pe2.part.empty() || pe2.count <= 0) return fail("group `" + g.name + "`: an entry needs a part and a count above 0");
            g.entries.push_back(pe2);
        }
        d.plan.groups.push_back(std::move(g));
    }
    return d;
}

std::map<std::string, std::string> renamedParts(const Snapshot& before, const Snapshot& after) {
    std::set<std::string> oldIds, newIds;
    for (auto& p : before.parts) oldIds.insert(p.id);
    for (auto& p : after.parts) newIds.insert(p.id);
    std::vector<const Part*> gone, fresh;
    for (auto& p : before.parts)
        if (!newIds.count(p.id)) gone.push_back(&p);
    for (auto& p : after.parts)
        if (!oldIds.count(p.id)) fresh.push_back(&p);
    auto sameShape = [](const Part& a, const Part& b) {
        auto near = [](double x, double y) { return std::abs(x - y) <= 1e-6 * std::max({1.0, std::abs(x), std::abs(y)}); };
        return near(a.volume, b.volume) && near(a.area, b.area);
    };
    auto pairs = [&](const Part& o, const Part& n) {
        if (o.purchased != n.purchased) return false;
        if (o.copies == n.copies) return o.component == n.component || (o.layer == n.layer && o.body == n.body);
        return o.component == n.component && o.layer == n.layer && o.body == n.body && o.quantity == n.quantity && sameShape(o, n);
    };
    std::map<std::string, std::string> out;
    for (const Part* o : gone) {
        const Part* match = nullptr;
        int count = 0;
        for (const Part* n : fresh)
            if (pairs(*o, *n)) match = n, ++count;
        if (count != 1) continue;
        int back = 0;   // one to one: no other gone part pairs with it
        for (const Part* o2 : gone) back += pairs(*o2, *match);
        if (back == 1) out[o->id] = match->id;
    }
    // [BOM-10] A part split into several (copies found to differ, e.g. mirror images): it follows the new part that
    // has its first copy, whose shape it was (the one exported for printing); the others are new parts.
    for (const Part* o : gone) {
        if (out.count(o->id) || o->purchased || o->copies.empty()) continue;
        const Part* match = nullptr;
        bool split = true;
        for (const Part* n : fresh) {
            if (n->purchased || n->component != o->component || n->layer != o->layer || n->body != o->body) continue;
            bool inside = !n->copies.empty();
            for (auto& c : n->copies) inside = inside && std::find(o->copies.begin(), o->copies.end(), c) != o->copies.end();
            if (!inside) continue;
            if (std::find(n->copies.begin(), n->copies.end(), o->copies.front()) != n->copies.end()) match = n;
        }
        if (!match) continue;
        for (auto& [from, to] : out) split = split && to != match->id;
        if (split) out[o->id] = match->id;
    }
    return out;
}

std::string followRenames(RootData& d, const std::map<std::string, std::string>& renames) {
    std::string text;
    for (auto& [from, to] : renames) {
        text += (text.empty() ? "" : ", ") + from + " -> " + to;
        for (auto& g : d.plan.groups)
            for (auto& e : g.entries)
                if (e.part == from) e.part = to;
        if (auto it = d.notes.find(from); it != d.notes.end()) {
            if (!d.notes.count(to)) d.notes[to] = it->second;
            d.notes.erase(it);
        }
        // Earlier aliases follow too (a -> from becomes a -> to); the new one is added.
        for (auto& [a, cur] : d.aliases)
            if (cur == from) cur = to;
        d.aliases[from] = to;
    }
    // An alias whose old id is a part again (renamed back, or reused) is dropped; so is one onto itself.
    std::set<std::string> now;
    if (d.snapshot)
        for (auto& p : d.snapshot->parts) now.insert(p.id);
    for (auto it = d.aliases.begin(); it != d.aliases.end();)
        it = now.count(it->first) || it->first == it->second ? d.aliases.erase(it) : std::next(it);
    return text;
}

std::vector<Assignment> assignments(const RootData& d) {
    std::vector<Assignment> out;
    std::map<std::string, int> assigned;
    for (auto& g : d.plan.groups)
        for (auto& e : g.entries) assigned[e.part] += e.count;
    if (d.snapshot)
        for (auto& p : d.snapshot->parts)
            if (isPrinted(p)) out.push_back({p.id, p.quantity, assigned[p.id]});
    return out;
}

std::vector<Problem> planProblems(const RootData& d, const std::string& root) {
    std::vector<Problem> out;
    auto add = [&](Severity sev, const std::string& code, const std::string& msg, const std::string& hint, std::vector<std::string> m) {
        Problem p;
        p.severity = sev;
        p.code = code;
        p.component = root;
        p.message = msg;
        p.hint = hint;
        p.guide = "bom";
        p.members = std::move(m);
        out.push_back(p);
    };
    std::map<std::string, const Part*> parts;
    if (d.snapshot)
        for (auto& p : d.snapshot->parts) parts[p.id] = &p;
    for (auto& a : assignments(d)) {
        if (a.assigned < a.needed)
            add(Severity::Warning, "part_ungrouped",
                q(a.part) + ": " + std::to_string(a.needed - a.assigned) + " of " + std::to_string(a.needed) + " not in a print group",
                "assign them to a group (edit_print_plan, or in View > Print Plan drag them from Ungrouped onto a group)", {a.part});
        else if (a.assigned > a.needed)
            add(Severity::Info, "part_spares",
                q(a.part) + ": " + std::to_string(a.assigned) + " assigned for " + std::to_string(a.needed) + " needed (" +
                    std::to_string(a.assigned - a.needed) + " spare)",
                {}, {a.part});
    }
    const auto& bed = d.plan.bed;
    for (auto& g : d.plan.groups)
        for (auto& e : g.entries) {
            auto it = parts.find(e.part);
            if (it == parts.end()) {
                add(Severity::Warning, "part_missing",
                    "group " + q(g.name) + " holds " + q(e.part) + ", which the bill of materials no longer has",
                    "remove it from the group (edit_print_plan assign with count 0), or update the bill of materials", {e.part});
                continue;
            }
            // Some way of laying it down must fit (the print face fixes one; the export checks that one).
            std::array<double, 3> sz = it->second->size;
            std::sort(sz.begin(), sz.end());
            bool fits = false;
            do {
                fits |= sz[0] <= bed[0] && sz[1] <= bed[1] && sz[2] <= bed[2];
            } while (!fits && std::next_permutation(sz.begin(), sz.end()));
            if (!fits)
                add(Severity::Warning, "part_larger_than_bed",
                    q(e.part) + " (" + numberText(std::round(it->second->size[0])) + " x " + numberText(std::round(it->second->size[1])) +
                        " x " + numberText(std::round(it->second->size[2])) + " mm) does not fit the bed (" + numberText(bed[0]) + " x " +
                        numberText(bed[1]) + " x " + numberText(bed[2]) + " mm) in any orientation",
                    "split the part, or set a larger bed", {e.part});
        }
    return out;
}

std::string applyPlanOperations(RootData& d, const QVariantList& operations,
                                const std::function<bool(const std::string&)>& filesExist) {
    Plan plan = d.plan;   // all or none
    std::set<std::string> known;
    if (d.snapshot)
        for (auto& p : d.snapshot->parts)
            if (isPrinted(p)) known.insert(p.id);
    auto group = [&](const QVariantMap& op, const char* key) -> PlanGroup& {
        const std::string n = op.value(key).toString().toStdString();
        for (auto& g : plan.groups)
            if (g.name == n) return g;
        std::string list;
        for (auto& g : plan.groups) list += (list.empty() ? "" : ", ") + q(g.name);
        throw reject("unknown_group", "there is no print group " + q(n), list.empty() ? "add_group makes one" : "groups: " + list, "bom");
    };
    auto setCount = [](PlanGroup& g, const std::string& part, int count) {
        auto it = std::find_if(g.entries.begin(), g.entries.end(), [&](auto& e) { return e.part == part; });
        if (count <= 0) {
            if (it != g.entries.end()) g.entries.erase(it);
        } else if (it != g.entries.end()) {
            it->count = count;
        } else {
            g.entries.push_back({part, count});
        }
    };
    auto countIn = [](const PlanGroup& g, const std::string& part) {
        for (auto& e : g.entries)
            if (e.part == part) return e.count;
        return 0;
    };
    std::vector<std::string> done;
    int i = 0;
    std::string at;
    auto sameIgnoringCase = [](const std::string& a, const std::string& b) {
        return QString::fromStdString(a).compare(QString::fromStdString(b), Qt::CaseInsensitive) == 0;
    };
    // [PLAN-8] A group's name is its files' name.
    auto validGroupName = [&](const std::string& n, const PlanGroup* self) {
        if (n.empty()) throw reject("invalid_argument", at + "needs `name`", {}, "bom");
        std::string why;
        if (!slicer::validFileName(n, why))
            throw reject("invalid_name", at + q(n) + " cannot be a print group's name: " + why +
                         " (it names the group's files)", {}, "bom");
        for (auto& g : plan.groups)
            if (&g != self && sameIgnoringCase(g.name, n))
                throw reject("duplicate_name", at + "there is already a group " + q(g.name) + " (names differ by more than case)", {}, "bom");
    };
    for (auto& v : operations) {
        ++i;
        const QVariantMap op = v.toMap();
        const std::string kind = op.value("op").toString().toStdString();
        at = "operation " + std::to_string(i) + " (" + kind + "): ";
        auto partOf = [&](bool mustExist) {
            const std::string p = op.value("part").toString().toStdString();
            if (p.empty()) throw reject("invalid_argument", at + "needs `part`", {}, "bom");
            if (mustExist && !known.count(p))
                throw reject("unknown_part", at + q(p) + " is not a printed part of the bill of materials",
                             "bom(root).parts lists them (manufactured with fdm or resin)", "bom");
            return p;
        };
        {
            if (kind == "add_group") {
                const std::string n = op.value("name").toString().toStdString();
                validGroupName(n, nullptr);
                PlanGroup g;
                g.name = n;
                g.settings = op.value("settings").toString().toStdString();
                plan.groups.push_back(g);
                done.push_back("added " + q(n));
            } else if (kind == "rename_group") {
                PlanGroup& g = group(op, "group");
                const std::string n = op.value("name").toString().toStdString();
                validGroupName(n, &g);
                if (filesExist && !sameIgnoringCase(n, g.name) && filesExist(n))
                    throw reject("duplicate_name", at + "the print plan folder already has files named " + q(n) +
                                 " (of a group deleted earlier, or put there by hand)", "choose another name, or move those files away", "bom");
                done.push_back("renamed " + q(g.name) + " to " + q(n));
                g.name = n;
            } else if (kind == "delete_group") {
                PlanGroup& g = group(op, "group");
                const std::string n = g.name;
                plan.groups.erase(std::find_if(plan.groups.begin(), plan.groups.end(), [&](auto& x) { return x.name == n; }));
                done.push_back("deleted " + q(n) + " (its parts are ungrouped)");
            } else if (kind == "set_group") {
                PlanGroup& g = group(op, "group");
                if (op.contains("settings")) g.settings = op.value("settings").toString().toStdString();
                if (op.contains("done")) g.done = op.value("done").toBool();
                done.push_back("set " + q(g.name));
            } else if (kind == "assign") {
                PlanGroup& g = group(op, "group");
                const int count = op.value("count").toInt();
                const std::string p = partOf(count > 0);
                setCount(g, p, count);
                done.push_back(count > 0 ? q(p) + " x" + std::to_string(count) + " in " + q(g.name) : q(p) + " removed from " + q(g.name));
            } else if (kind == "move") {
                const std::string p = partOf(false);
                PlanGroup& to = group(op, "to");
                const bool fromUngrouped = !op.contains("from");
                int have = 0;
                if (!fromUngrouped) have = countIn(group(op, "from"), p);
                else {
                    int needed = 0, assigned = 0;
                    if (d.snapshot)
                        for (auto& pt : d.snapshot->parts)
                            if (pt.id == p) needed = pt.quantity;
                    for (auto& g : plan.groups) assigned += countIn(g, p);
                    have = std::max(0, needed - assigned);
                    if (!known.count(p)) throw reject("unknown_part", at + q(p) + " is not a printed part of the bill of materials", {}, "bom");
                }
                const int count = op.contains("count") ? op.value("count").toInt() : have;
                if (count <= 0 || count > have)
                    throw reject("invalid_argument",
                                 at + "can move 1 to " + std::to_string(have) + " of " + q(p) + (fromUngrouped ? " (ungrouped)" : ""), {}, "bom");
                if (!fromUngrouped) {
                    PlanGroup& from = group(op, "from");
                    setCount(from, p, have - count);
                }
                setCount(to, p, countIn(to, p) + count);
                done.push_back("moved " + std::to_string(count) + " of " + q(p) + " to " + q(to.name));
            } else {
                throw reject("invalid_argument", at + "unknown op; ops are add_group, rename_group, delete_group, set_group, assign, move",
                             {}, "bom");
            }
        }
    }
    d.plan = std::move(plan);
    std::string out;
    for (auto& x : done) out += (out.empty() ? "" : "; ") + x;
    return out.empty() ? "nothing to do" : out;
}

QVariantMap planToVariant(const RootData* d, const std::string& root, bool stale, const std::string& reason) {
    QVariantMap m{{"root", qs(root)}, {"stale", stale}};
    if (stale) m["reason"] = qs((reason.empty() ? "there is no bill of materials yet" : reason) + ": call the update_bom tool");
    QVariantList groups, ungrouped, problems;
    if (d) {
        std::set<std::string> known;
        if (d->snapshot)
            for (auto& p : d->snapshot->parts) known.insert(p.id);
        for (auto& g : d->plan.groups) {
            QVariantList entries;
            for (auto& e : g.entries) {
                QVariantMap em{{"part", qs(e.part)}, {"count", e.count}};
                if (!known.count(e.part)) em["missing"] = true;
                entries.push_back(em);
            }
            groups.push_back(QVariantMap{{"name", qs(g.name)}, {"settings", qs(g.settings)},
                                         {"done", g.done}, {"entries", entries}});
        }
        for (auto& a : assignments(*d))
            if (a.assigned < a.needed) ungrouped.push_back(QVariantMap{{"part", qs(a.part)}, {"count", a.needed - a.assigned}});
        for (auto& p : planProblems(*d, root))
            problems.push_back(QVariantMap{{"severity", qs(severityName(p.severity))}, {"code", qs(p.code)},
                                           {"message", qs(p.message)}, {"hint", qs(p.hint)}});
        m["bed"] = QVariantList{d->plan.bed[0], d->plan.bed[1], d->plan.bed[2]};
    }
    m["groups"] = groups;
    m["ungrouped"] = ungrouped;
    m["problems"] = problems;
    return m;
}

std::string thumbnailKey(const Part& p, const std::map<std::string, std::string>& componentKeys) {
    auto ck = componentKeys.find(p.component);
    std::ostringstream o;
    o.precision(9);
    o << (ck != componentKeys.end() ? ck->second : std::string()) << '|' << p.id << '|' << p.variant << '|' << p.volume << '|'
      << p.area << '|' << p.moments[0] << ',' << p.moments[1] << ',' << p.moments[2];
    for (auto& c : p.cutBy) o << '|' << c;
    return QCryptographicHash::hash(QByteArray::fromStdString(o.str()), QCryptographicHash::Sha1).toHex().toStdString();
}

namespace {
std::mutex& thumbnailMutex() {
    static std::mutex m;
    return m;
}
std::map<std::string, std::string>& thumbnailMemory() {
    static std::map<std::string, std::string> m;
    return m;
}
} // namespace

std::string cachedThumbnail(const std::string& key) {
    std::lock_guard<std::mutex> lock(thumbnailMutex());
    auto& mem = thumbnailMemory();
    auto it = mem.find(key);
    return it == mem.end() ? std::string() : it->second;
}

void cacheThumbnail(const std::string& key, const std::string& base64Png) {
    std::lock_guard<std::mutex> lock(thumbnailMutex());
    thumbnailMemory()[key] = base64Png;
}

void Store::setThumbnails(const std::string& root, const std::map<std::string, std::string>& byPart) {
    std::lock_guard<std::mutex> lock(m_);
    auto it = roots_.find(root);
    if (it == roots_.end() || !it->second.snapshot) return;
    for (auto& p : it->second.snapshot->parts)
        if (auto t = byPart.find(p.id); t != byPart.end() && p.thumbnail.empty()) {
            p.thumbnail = t->second;
            cacheThumbnail(thumbnailKey(p, it->second.snapshot->componentKeys), t->second);
        }
    ++version_;
}

std::optional<RootData> Store::get(const std::string& root) const {
    std::lock_guard<std::mutex> lock(m_);
    auto it = roots_.find(root);
    if (it == roots_.end()) return std::nullopt;
    return it->second;
}

void Store::setSnapshot(const std::string& root, Snapshot s) {
    std::lock_guard<std::mutex> lock(m_);
    roots_[root].snapshot = std::move(s);
    dirty_ = true;
    ++version_;
}

void Store::setNote(const std::string& root, const std::string& part, const std::string& text) {
    std::lock_guard<std::mutex> lock(m_);
    if (text.empty()) roots_[root].notes.erase(part);
    else roots_[root].notes[part] = text;
    dirty_ = true;
    ++version_;
}

void Store::setPlan(const std::string& root, Plan plan) {
    std::lock_guard<std::mutex> lock(m_);
    roots_[root].plan = std::move(plan);
    dirty_ = true;
    ++version_;
}

void Store::set(const std::string& root, RootData data) {
    std::lock_guard<std::mutex> lock(m_);
    roots_[root] = std::move(data);
    ++version_;
}

void Store::update(const std::string& root, const std::function<void(RootData&)>& f) {
    std::lock_guard<std::mutex> lock(m_);
    RootData copy = roots_[root];
    f(copy);   // may throw: nothing changes
    roots_[root] = std::move(copy);
    dirty_ = true;
    ++version_;
}

std::vector<std::string> Store::roots() const {
    std::lock_guard<std::mutex> lock(m_);
    std::vector<std::string> out;
    for (auto& [r, d] : roots_) out.push_back(r);
    return out;
}

bool Store::dirty() const {
    std::lock_guard<std::mutex> lock(m_);
    return dirty_;
}

void Store::markSaved() {
    std::lock_guard<std::mutex> lock(m_);
    dirty_ = false;
    ++version_;
}

std::uint64_t Store::version() const {
    std::lock_guard<std::mutex> lock(m_);
    return version_;
}

} // namespace rc::bom
