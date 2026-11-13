#include "eval/Retry.h"

#include "geom/Labels.h"
#include "solver/System.h"

#include <QRegularExpression>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <sstream>

namespace rc::eval {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

// One constraint with two branches somewhere in the instance tree.
struct Participant {
    std::string key;          // "name" for the Component's own, "inst/sub/name" below
    std::string text[2];      // branch descriptions
    std::string name[2];      // branch names
    int block = -1;
    int current = 0;          // the branch at the stored values
    bool startBranch = false;
    const ComponentSystem* owner = nullptr;
    int indicator = -1;
};

void collect(const ComponentSystem& cs, std::vector<Participant>& out) {
    const std::string pre = cs.instancePath().empty() ? "" : cs.instancePath() + "/";
    for (auto& bc : cs.constraints()) {
        if (bc.branchCount != 2 || bc.block < 0) continue;
        Participant p;
        p.key = pre + bc.name;
        p.text[0] = bc.branchText[0];
        p.text[1] = bc.branchText[1];
        p.name[0] = bc.branchName[0];
        p.name[1] = bc.branchName[1];
        p.block = bc.block;
        p.current = bc.branch;
        p.startBranch = bc.startBranch;
        p.owner = &cs;
        p.indicator = bc.indicator;
        out.push_back(p);
    }
    for (auto& n : cs.childNames())
        if (auto* c = cs.child(n)) collect(*c, out);
}

// Identifier-like tokens of an expression (dimension names, sketch paths, instance members).
std::vector<std::string> tokens(const std::string& text) {
    static const QRegularExpression re("[A-Za-z_][A-Za-z0-9_]*(\\.[A-Za-z_][A-Za-z0-9_]*)*");
    std::vector<std::string> out;
    auto it = re.globalMatch(QString::fromStdString(text));
    while (it.hasNext()) out.push_back(it.next().captured(0).toStdString());
    return out;
}

// Unknown-path prefixes the failing items read [START-7]; `all` when unknown.
void seeds(const Component& comp, const std::vector<Problem>& failures, std::set<std::string>& out, bool& all) {
    std::function<void(const geom::FaceSelector&)> fromSelector = [&](const geom::FaceSelector& s) {
        if (s.instance) {
            std::string first = s.instance->substr(0, s.instance->find('/'));
            out.insert(first + ".");
            out.insert(first + "/");
            return;
        }
        if (s.feature) {
            if (const Feature* f = comp.feature(*s.feature)) {
                out.insert(f->sketch + ".");
                for (auto& t : tokens(f->distance + " " + f->angle)) out.insert(t);
                return;
            }
        }
        all = true;
    };
    auto fromQuery = [&](const Anchor& a) {
        try {
            auto d = geom::parseQuery(a.type, a.definition);
            if (d.kind == "faces") fromSelector(d.select);
            for (auto& r : d.refs) {
                if (auto* s = std::get_if<geom::FaceSelector>(&r)) fromSelector(*s);
                else if (const Anchor* other = comp.anchor(std::get<std::string>(r))) {
                    try {
                        auto od = geom::parseQuery(other->type, other->definition);
                        if (od.kind == "faces") fromSelector(od.select);
                    } catch (...) {
                        all = true;
                    }
                } else all = true;
            }
        } catch (...) {
            all = true;
        }
    };
    for (auto& p : failures) {
        if (p.members.empty()) { all = true; continue; }
        for (auto& m : p.members) {
            if (const Anchor* a = comp.anchor(m); a && (a->type == "faces" || a->type == "edges")) fromQuery(*a);
            else if (const Feature* f = comp.feature(m)) {
                if (f->type == "fillet" || f->type == "chamfer" || f->type == "bevel") {
                    for (auto& e : f->edges)
                        if (const Anchor* a2 = comp.anchor(e)) fromQuery(*a2);
                    for (auto& e : f->faces)
                        if (const Anchor* a2 = comp.anchor(e)) fromQuery(*a2);
                    if (const Anchor* a2 = comp.anchor(f->hinge); a2 && a2->type == "faces") fromQuery(*a2);
                    for (auto& t : tokens(f->distance + " " + f->radius + " " + f->angle)) out.insert(t);
                } else {
                    if (!f->sketch.empty()) out.insert(f->sketch + ".");
                    for (auto& sec : f->sections)
                        if (!sec.sketch.empty()) out.insert(sec.sketch + ".");
                    for (auto& t : tokens(f->distance + " " + f->angle + " " + f->taper)) out.insert(t);
                }
            } else if (const Check* c = comp.check(m)) {
                for (auto& t : tokens(c->expression)) {
                    out.insert(t);
                    out.insert(t + ".");
                    auto dot = t.find('.');
                    if (dot != std::string::npos) out.insert(t.substr(0, dot) + ".");   // a sketch or an instance
                }
            } else all = true;
        }
    }
}

bool startsWith(const std::string& s, const std::string& p) { return s.compare(0, p.size(), p) == 0; }

// Blocks connected, through shared unknowns, to the seed unknowns.
std::set<int> relevantBlocks(const ComponentSystem& cs, const std::set<std::string>& prefixes, bool all) {
    const solver::System& sys = cs.system();
    std::vector<int> design;
    for (size_t i = 0; i < sys.blocks.size(); ++i)
        if (!sys.blocks[i].temporary) design.push_back(int(i));
    if (all) return std::set<int>(design.begin(), design.end());
    const auto x = sys.values();
    std::vector<double> x2 = x;
    for (size_t i = 0; i < x2.size(); ++i) x2[i] += 1e-3 * double((i % 7) + 1);
    std::map<int, std::vector<int>> cols;   // block -> unknowns it touches
    for (int b : design) {
        std::set<int> c;
        for (const std::vector<double>* xs : {&x, static_cast<const std::vector<double>*>(&x2)}) {
            Eigen::VectorXd r;
            Eigen::MatrixXd J;
            sys.evaluate(*xs, {b}, r, &J);
            for (Eigen::Index j = 0; j < J.cols(); ++j)
                if (J.col(j).cwiseAbs().maxCoeff() > 1e-12) c.insert(int(j));
        }
        for (auto [u, v] : sys.blocks[size_t(b)].merges) { c.insert(u); c.insert(v); }
        cols[b] = std::vector<int>(c.begin(), c.end());
    }
    std::set<int> reached;
    for (size_t i = 0; i < sys.unknowns.size(); ++i) {
        const std::string& path = sys.unknowns[i].path;
        for (auto& p : prefixes)
            if (path == p || (!p.empty() && (p.back() == '.' || p.back() == '/') && startsWith(path, p))) reached.insert(int(i));
    }
    std::set<int> blocks;
    bool grew = true;
    while (grew) {
        grew = false;
        for (int b : design) {
            if (blocks.count(b)) continue;
            bool touches = false;
            for (int u : cols[b]) touches |= reached.count(u) > 0;
            if (!touches) continue;
            blocks.insert(b);
            for (int u : cols[b]) reached.insert(u);
            grew = true;
        }
    }
    return blocks;
}

std::string fingerprint(const ResolvedValues& v) {
    std::string s;
    char buf[64];
    for (auto& [k, x] : v.values) {
        std::snprintf(buf, sizeof buf, "=%.6g;", std::fabs(x) < 1e-9 ? 0.0 : x);
        s += k + buf;
    }
    return s;
}

const char* sizeWord(int k) {
    switch (k) {
    case 1: return "single";
    case 2: return "double";
    case 3: return "triple";
    default: return "multiple";
    }
}

} // namespace

bool retryable(const Problem& p) {
    static const std::set<std::string> codes = {"reference_broken", "kernel_failure", "geometry_invalid", "sliver",
                                                "removes_all",      "degenerate_contact", "ambiguous_gap",   "check_failed",
                                                "through_misses",   "fillet_failed",    "radius_too_large"};
    return p.severity == Severity::Error && codes.count(p.code);
}

RetryResult retryBranches(const Project& project, const std::string& qn, const std::vector<Problem>& failures) {
    RetryResult res;
    const Component* comp = project.component(qn);
    if (!comp) return res;
    const ResolvedValues& stored = project.resolvedFor(qn);

    ComponentSystem base(project, *comp, stored);
    base.solve();
    // Every unknown of the tree (resolvedValues leaves out instance values equal to the child's own).
    auto fullValues = [](const ComponentSystem& c) {
        ResolvedValues v;
        for (auto& u : c.system().unknowns) v.values[u.path] = u.value;
        return v;
    };
    const ResolvedValues reference = fullValues(base);   // the nearest solution
    std::vector<Participant> all;
    collect(base, all);
    std::set<std::string> prefixes;
    bool everything = false;
    seeds(*comp, failures, prefixes, everything);
    auto blocks = relevantBlocks(base, prefixes, everything);
    std::vector<Participant> parts;
    for (auto& p : all)
        if (blocks.count(p.block)) parts.push_back(p);
    for (auto& p : parts) res.constraints.push_back(p.key);

    auto listText = [&]() {
        std::string s;
        for (size_t i = 0; i < parts.size() && i < 12; ++i) s += (i ? ", " : "") + q(parts[i].key);
        if (parts.size() > 12) s += ", ...";
        return s;
    };
    if (parts.empty()) {
        res.summary = "no constraint with two branches can affect it, so no other branch was tried [START-7]";
        return res;
    }

    const int n = int(parts.size());
    std::set<std::string> seen{fingerprint(reference)};
    std::vector<double> singleDistance(size_t(n), std::numeric_limits<double>::infinity());

    // Solves one combination; returns the resolved values when it converges on the requested branches.
    ResolvedValues lastFull;   // all unknowns of the last solved combination (for de-duplication)
    auto solveCombo = [&](const std::vector<int>& combo, double& distance) -> std::optional<ResolvedValues> {
        BuildOptions opt;
        for (int i : combo) opt.forcedBranch[parts[size_t(i)].key] = 1 - parts[size_t(i)].current;
        ComponentSystem trial(project, *comp, stored, opt);
        auto r = trial.solve();
        if (!r.converged) return std::nullopt;
        // Branches decided by the start (mates) must end on the requested side.
        for (int i : combo) {
            const Participant& p = parts[size_t(i)];
            if (!p.startBranch) continue;
            std::string path = p.key.substr(0, p.key.rfind('/') == std::string::npos ? 0 : p.key.rfind('/'));
            const ComponentSystem* owner = path.empty() || p.key.find('/') == std::string::npos ? &trial : trial.systemAt(path);
            if (!owner) return std::nullopt;
            std::string local = p.key.substr(p.key.find('/') == std::string::npos ? 0 : p.key.rfind('/') + 1);
            const BuiltConstraint* bc = owner->constraint(local);
            if (!bc) return std::nullopt;
            int side = trial.valueOf(ad::Var{&trial.system().graph, bc->indicator}) >= 0 ? 0 : 1;
            if (side != 1 - p.current) return std::nullopt;
        }
        ResolvedValues full = fullValues(trial);
        double d2 = 0;
        for (auto& [k, x] : full.values)
            if (auto it = reference.values.find(k); it != reference.values.end()) d2 += (x - it->second) * (x - it->second);
        distance = std::sqrt(d2);
        lastFull = full;
        return trial.resolvedValues();
    };
    auto describe = [&](const std::vector<int>& combo, double distance) {
        std::string s = "flips ";
        for (size_t j = 0; j < combo.size(); ++j) {
            const Participant& p = parts[size_t(combo[j])];
            int to = 1 - p.current;
            s += (j ? ", " : "") + q(p.key) + " to " + (p.text[to].empty() ? "its other branch" : p.text[to]);
            if (!p.name[to].empty()) s += " (\"" + p.name[to] + "\")";
        }
        char buf[64];
        std::snprintf(buf, sizeof buf, "; the solution moves by %.4g in total (mm, rad)", distance);
        return s + buf;
    };
    auto validate = [&](const std::vector<int>& combo, const ResolvedValues& v, double distance) {
        Project tmp = project;
        tmp.editResolved(qn).values = v.values;
        for (auto& p : validateComponent(tmp, qn))
            if (p.severity == Severity::Error) return;
        Candidate c;
        c.id = std::string(1, char('A' + res.valid.size()));
        c.description = describe(combo, distance);
        c.values = v;
        // A preview: the 3D view when there is geometry, else the sketches.
        c.view3d = !comp->features.empty() || !comp->instances.empty();
        if (!c.view3d) {
            ComponentSystem shown(tmp, *tmp.component(qn), v);
            c.geometry = shown.sketchGeometry();
        }
        res.valid.push_back(c);
    };

    // [START-8] Single flips: solve them all, then validate the ones that move the design least first.
    struct Solved {
        std::vector<int> combo;
        ResolvedValues values;
        double distance;
    };
    std::vector<Solved> singles;
    for (int i = 0; i < n && res.tried < kRetryBudget; ++i) {
        ++res.tried;
        double d = 0;
        if (auto v = solveCombo({i}, d)) {
            singleDistance[size_t(i)] = d;
            if (seen.insert(fingerprint(lastFull)).second) singles.push_back({{i}, *v, d});
        }
    }
    std::stable_sort(singles.begin(), singles.end(), [](auto& a, auto& b) { return a.distance < b.distance; });
    for (auto& s : singles) {
        if (res.valid.size() >= 2) break;
        validate(s.combo, s.values, s.distance);
    }
    int completed = res.tried == n ? 1 : 0;

    // Pairs, triples, ...: in order of the estimated movement (sum of the single flips').
    for (int k = 2; k <= n && res.valid.size() < 2 && res.tried < kRetryBudget && completed == k - 1; ++k) {
        std::vector<std::vector<int>> combos;
        std::vector<int> idx(static_cast<size_t>(k), 0);
        std::function<void(int, int)> gen = [&](int start, int depth) {
            if (depth == k) { combos.push_back(idx); return; }
            for (int i = start; i < n; ++i) {
                idx[size_t(depth)] = i;
                gen(i + 1, depth + 1);
                if (combos.size() > 20000) return;
            }
        };
        gen(0, 0);
        auto estimate = [&](const std::vector<int>& c) {
            double s = 0;
            for (int i : c) s += std::isinf(singleDistance[size_t(i)]) ? 1e12 : singleDistance[size_t(i)];
            return s;
        };
        std::stable_sort(combos.begin(), combos.end(), [&](auto& a, auto& b) { return estimate(a) < estimate(b); });
        size_t done = 0;
        for (auto& c : combos) {
            if (res.valid.size() >= 2 || res.tried >= kRetryBudget) break;
            ++res.tried;
            ++done;
            double d = 0;
            auto v = solveCombo(c, d);
            if (!v || !seen.insert(fingerprint(lastFull)).second) continue;
            validate(c, *v, d);
        }
        if (done == combos.size()) completed = k;
    }
    res.completeSize = completed;
    res.exhaustive = completed == n;

    std::ostringstream o;
    std::string list = listText();
    if (res.exhaustive)
        o << "tried every combination of branches of " << n << " constraint" << (n > 1 ? "s" : "") << " that can affect it ("
          << list << ")";
    else if (completed > 0)
        o << "searched all " << sizeWord(completed) << (completed > 1 ? " and smaller" : "") << " flips of " << n
          << " constraints (" << list << "), " << res.tried << " combinations, not exhaustive";
    else
        o << "searched " << res.tried << " of the single flips of " << n << " constraints (" << list << "), not exhaustive";
    if (res.valid.empty() && res.exhaustive) o << ": no valid alternative exists among these branches";
    else if (res.valid.empty()) o << ": no valid alternative found";
    res.summary = o.str();
    return res;
}

} // namespace rc::eval
