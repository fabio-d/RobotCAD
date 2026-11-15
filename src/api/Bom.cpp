#include "api/Bom.h"

#include "eval/ComponentSystem.h"
#include "geom/Build.h"
#include "io/ProjectIO.h"
#include "render/ViewImage.h"

#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <Standard_Failure.hxx>
#include <TopLoc_Location.hxx>

#include <QDateTime>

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
        for (auto& l : c->layers) h.add(l.name + "=" + l.printFace);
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
    };
    std::map<std::tuple<std::string, std::string, std::string>, std::vector<Copy>> groups;
    std::map<std::tuple<std::string, std::string, std::string>, const Component*> owners;
    if (root->supplyMethod != "purchased")
        for (auto& b : built.bodies) {
            if (b.construction || b.reference || !b.shape || b.through) continue;
            if (!b.instance.empty() && inSkipped(b.instance)) continue;
            const eval::ComponentSystem* os = b.instance.empty() ? &cs : cs.systemAt(b.instance);
            const Component& oc = os ? os->component() : *root;
            std::set<std::string> own;
            for (auto& f : oc.features) own.insert(f.name);
            for (auto& m : oc.modifiers) own.insert(m.name);
            Copy c{&b, fingerprintOf(*b.shape), {}};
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
        std::vector<std::vector<const Copy*>> clusters;
        for (auto& c : copies) {
            bool placed = false;
            for (auto& cl : clusters)
                // [MIR-1] A mirror image has the same volume, area and moments but is another part to make.
                if (cl.front()->fp.same(c.fp) && cl.front()->body->mirrored == c.body->mirrored) {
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
                if (!b.construction && !b.reference && b.shape &&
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
