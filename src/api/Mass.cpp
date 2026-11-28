#include "api/Mass.h"

#include "eval/ComponentSystem.h"

#include <cmath>
#include <sstream>

namespace rc::bom {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

// The volume and its centre of a closed mesh (world), by signed tetrahedra.
void addVolume(const geom::Mesh& m, double& volume, Eigen::Vector3d& moment) {
    auto v = [&](unsigned i) { return Eigen::Vector3d(m.positions[i * 3], m.positions[i * 3 + 1], m.positions[i * 3 + 2]); };
    for (size_t k = 0; k + 2 < m.indices.size(); k += 3) {
        const Eigen::Vector3d a = v(m.indices[k]), b = v(m.indices[k + 1]), c = v(m.indices[k + 2]);
        const double vol = a.dot(b.cross(c)) / 6;
        volume += vol;
        moment += vol * (a + b + c) / 4;
    }
}

} // namespace

std::string MassResult::text() const {
    std::ostringstream o;
    o.precision(3);
    o << std::fixed;
    o.precision(1);
    o << grams << " g";
    if (!unknown.empty()) o << ", " << unknown.size() << (unknown.size() == 1 ? " part" : " parts") << " unknown";
    return o.str();
}

MassResult massProperties(const Project& project, const std::string& component, const std::vector<MassBody>& bodies,
                          const std::map<std::string, RootData>& products,
                          const std::map<std::string, std::shared_ptr<const AsPrinted>>& printed) {
    MassResult r;
    // Printed parts by Component, layer and body name (variants: the one with this copy, else the plain one).
    struct PartRef {
        const Part* part;
        const PrintedPart* printed;
        std::string root;
    };
    std::multimap<std::string, PartRef> parts;
    for (auto& [root, d] : products) {
        if (!d.snapshot) continue;
        auto ap = printed.find(root);
        for (auto& p : d.snapshot->parts) {
            if (!isPrinted(p)) continue;
            const PrintedPart* pp = nullptr;
            if (ap != printed.end() && ap->second)
                if (auto f = ap->second->parts.find(p.id); f != ap->second->parts.end()) pp = &f->second;
            parts.insert({p.component + "|" + p.layer + "|" + p.body, {&p, pp, root}});
        }
    }
    // The Component at each instance path prefix, from the shown one down.
    std::map<std::string, const Component*> compAt;
    auto componentAt = [&](const std::string& path) -> const Component* {
        if (auto it = compAt.find(path); it != compAt.end()) return it->second;
        const Component* c = project.component(component);
        size_t start = 0;
        while (c && start < path.size()) {
            const size_t slash = path.find('/', start);
            const std::string name = path.substr(start, slash == std::string::npos ? std::string::npos : slash - start);
            const Instance* in = c->instance(name);
            c = in ? project.component(in->component) : nullptr;
            start = slash == std::string::npos ? path.size() : slash + 1;
        }
        return compAt[path] = c;
    };
    // Items with a declared mass (or purchased): the outermost such Component on each body's path.
    struct Declared {
        const Component* comp = nullptr;
        double volume = 0;
        Eigen::Vector3d moment = Eigen::Vector3d::Zero();
        bool frameKnown = false;
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        std::vector<size_t> bodies;
    };
    std::map<std::string, Declared> declared;   // by instance path
    std::map<std::string, bool> printedSeen;    // printed bodies counted (owner instance + body)
    std::map<std::string, std::string> unknownByKey;
    for (size_t bi = 0; bi < bodies.size(); ++bi) {
        const MassBody& b = bodies[bi];
        if (b.skip) continue;
        if (b.route) {
            r.cables = true;
            continue;
        }
        // The outermost declared or purchased Component on the path ("" = the shown one itself).
        std::string at;
        const Component* dc = nullptr;
        std::vector<std::string> prefixes{""};
        for (size_t i = 0; i < b.instance.size(); ++i)
            if (b.instance[i] == '/') prefixes.push_back(b.instance.substr(0, i));
        if (!b.instance.empty()) prefixes.push_back(b.instance);
        for (auto& p : prefixes) {
            const Component* c = componentAt(p);
            if (c && (c->supplyMethod == "purchased" || c->mass > 0)) {
                at = p;
                dc = c;
                break;
            }
        }
        if (dc) {
            Declared& d = declared[at];
            d.comp = dc;
            d.bodies.push_back(bi);
            if (b.mesh) addVolume(*b.mesh, d.volume, d.moment);
            if (b.instance == at && b.owner == dc->qualifiedName) d.frameKnown = true, d.R = b.R, d.t = b.t;
            continue;
        }
        const Component* oc = project.component(b.owner);
        const std::string label = (b.instance.empty() ? std::string() : b.instance + "/") + b.name + " (" + b.owner + "." + b.layer + ")";
        if (oc && (oc->manufacturingProcess == "fdm" || oc->manufacturingProcess == "resin")) {
            auto [lo, hi] = parts.equal_range(b.owner + "|" + b.layer + "|" + b.name);
            const PartRef* pick = nullptr;
            for (auto it = lo; it != hi; ++it) {
                const auto& copies = it->second.part->copies;
                if (it->second.root == component && std::find(copies.begin(), copies.end(), b.instance) != copies.end()) pick = &it->second;
            }
            // [BOM-10] Not a copy of a product (a Component alone): the printed part of that shape.
            for (auto it = lo; it != hi && !pick; ++it)
                if (it->second.printed && b.mesh && slicedShape(*it->second.printed, *b.mesh)) pick = &it->second;
            for (auto it = lo; it != hi && !pick; ++it)
                if (it->second.part->id.find('@') == std::string::npos) pick = &it->second;
            // In a bill of materials, but no printed part of its shape: not sliced (or another shape was).
            for (auto it = lo; it != hi && !pick; ++it)
                if (!it->second.printed) pick = &it->second;
            if (lo != hi && !pick) pick = &lo->second;
            if (!pick) {
                unknownByKey[label] = label + ": printed, not in a product's bill of materials";
            } else if (!pick->printed) {
                unknownByKey[label] = label + ": printed, its print group is not sliced (" + pick->part->id + ")";
            } else if (!b.mesh || !slicedShape(*pick->printed, *b.mesh)) {
                // [BOM-10] e.g. the mirror image of what was sliced (the bill of materials is out of date)
                unknownByKey[label] = label + ": printed, but not the shape that was sliced for " + pick->part->id +
                                      " (update_bom, then export and slice again)";
            } else if (pick->printed->grams < 0) {
                unknownByKey[label] = label + ": its G-code's filament profile has no density";
            } else {
                MassItem it;
                it.what = label;
                it.grams = pick->printed->grams;
                it.centre = b.R * Eigen::Vector3d(pick->printed->centre[0], pick->printed->centre[1], pick->printed->centre[2]) + b.t;
                it.source = "G-code of " + q(pick->printed->group) + (pick->printed->stale ? " (older than its 3MF)" : "");
                it.bodies = {bi};
                r.known.push_back(it);
            }
            continue;
        }
        unknownByKey[label] = label + ": no mass declared (set_mass)";
    }
    for (auto& [path, d] : declared) {
        const std::string label = (path.empty() ? std::string("(itself)") : path) + " (" + d.comp->qualifiedName + ")";
        if (d.comp->mass <= 0) {
            r.unknown.push_back(label + ": " + (d.comp->supplyMethod == "purchased" ? "purchased, " : "") + "no mass declared (set_mass)");
            continue;
        }
        MassItem it;
        it.what = label;
        it.grams = d.comp->mass;
        it.source = "declared";
        it.bodies = d.bodies;
        bool placed = false;
        if (!d.comp->massCentre.empty() && d.frameKnown) {
            try {
                eval::ComponentSystem cs(project, *d.comp, project.resolvedFor(d.comp->qualifiedName));
                cs.solve();
                auto pl = cs.anchors().evaluate(d.comp->massCentre, "anchor " + q(d.comp->massCentre));
                it.centre = d.R * pl.origin + d.t;
                it.source += ", centre at anchor " + q(d.comp->massCentre);
                placed = true;
            } catch (...) {
            }
        }
        if (!placed) {
            if (std::abs(d.volume) < 1e-9) {
                r.unknown.push_back(label + ": a declared mass but no body to place it");
                continue;
            }
            it.centre = d.moment / d.volume;
            it.source += ", centre of its volume";
        }
        r.known.push_back(it);
    }
    for (auto& [k, why] : unknownByKey) r.unknown.push_back(why);
    Eigen::Vector3d m = Eigen::Vector3d::Zero();
    for (auto& it : r.known) {
        r.grams += it.grams;
        m += it.grams * it.centre;
    }
    if (r.grams > 0) r.centre = m / r.grams;
    return r;
}

} // namespace rc::bom
