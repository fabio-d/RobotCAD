#include <TopExp_Explorer.hxx>
#include <TopTools_ListOfShape.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
// robotcad_compare: are two versions of a design the same, in results?
//
//   robotcad_compare <project A> <project B> <Component> [--samples N] [--b-sequential-cuts]
//
// Builds the Component in both projects at its named poses and at N deterministic random joint
// samples (default 6), and compares, matched by path:
//   - every body: material, mirrored flag, volume, and the volume of the symmetric difference
//     (in one and not the other), with OpenCASCADE booleans: "identical" means that is ~0;
//   - every anchor of every level, in the root frame: origin, and whether its axes match;
//   - the mechanism: joints, axis directions, design and joint DOF.
// Prints what differs, and exits 0 only when bodies and anchor origins all match.
// A read-only tool: nothing is written to either project.
#include "api/Motion.h"
#include "eval/Anchors.h"
#include "eval/ComponentSystem.h"
#include "eval/Mechanism.h"
#include "eval/Poses.h"
#include "geom/Build.h"
#include "io/ProjectIO.h"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>

#include <QCoreApplication>

#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <set>
#include <string>

using namespace rc;

namespace {

double volume(const TopoDS_Shape& s) {
    GProp_GProps g;
    BRepGProp::VolumeProperties(s, g);
    return g.Mass();
}

struct Snapshot {
    std::map<std::string, const geom::Body*> bodies;
    struct A { Eigen::Vector3d o, x, y, z; bool mirrored; std::string type; };
    std::map<std::string, A> anchors;
    std::map<std::string, Eigen::Vector3d> jointAxes;
    int designDof = 0, jointDof = 0;
    geom::BuildResult built;
    std::unique_ptr<eval::ComponentSystem> cs;
    bool ok = false;
    std::string why;
};

Snapshot take(const Project& p, const std::string& comp, const std::map<std::string, double>& target) {
    Snapshot s;
    double residual = 0;
    s.cs = api::systemAtTarget(p, comp, target, &residual);
    if (!s.cs) {
        s.why = "the pose does not solve (residual " + std::to_string(residual) + ")";
        return s;
    }
    s.built = geom::build(p, *s.cs);
    for (auto& b : s.built.bodies)
        if (b.shape) s.bodies[(b.instance.empty() ? "" : b.instance + "/") + b.name] = &b;
    std::function<void(eval::ComponentSystem&, const std::string&)> walk = [&](eval::ComponentSystem& level,
                                                                               const std::string& path) {
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        level.worldTransform(R, t);
        try {
            for (auto& [name, a] : level.anchors().all()) {
                Snapshot::A w{R * a.origin + t, R * a.x, R * a.y, R * a.z, a.mirrored != (R.determinant() < 0), a.type};
                s.anchors[(path.empty() ? "" : path + "/") + name] = w;
            }
        } catch (const std::exception&) {
        }
        for (auto& c : level.childNames())
            if (auto* child = level.child(c)) walk(*child, path.empty() ? c : path + "/" + c);
    };
    walk(*s.cs, "");
    auto mech = eval::analyzeMechanism(*s.cs);
    for (auto& j : mech.joints) s.jointAxes[j.path] = j.axis;
    auto dof = s.cs->dofReport();
    s.designDof = dof.designDof;
    s.jointDof = dof.jointDof;
    s.ok = true;
    return s;
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    if (argc < 4) {
        std::fprintf(stderr, "usage: robotcad_compare <project A> <project B> <Component> [--samples N]\n");
        return 2;
    }
    const std::string dirA = argv[1], dirB = argv[2], comp = argv[3];
    int samples = 6;
    for (int i = 4; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--samples") samples = std::atoi(argv[i + 1]);
    // --b-sequential-cuts: B is built with each cut modifier on its own (PERF-18), A batched: the same project
    // twice shows whether batching changes any result.
    bool bSequential = false, bSequentialSteps = false;
    for (int i = 4; i < argc; ++i) {
        if (std::string(argv[i]) == "--b-sequential-cuts") bSequential = true;
        // --b-sequential-steps: B runs its steps one after another (PERF-20), A at once.
        if (std::string(argv[i]) == "--b-sequential-steps") bSequentialSteps = true;
    }
    std::vector<Problem> pa, pb;
    Project A = io::loadProject(dirA, pa), B = io::loadProject(dirB, pb);
    if (!A.component(comp) || !B.component(comp)) {
        std::fprintf(stderr, "no Component %s in one of the projects\n", comp.c_str());
        return 2;
    }

    // The samples: every named pose of A, then deterministic random joint values within the ranges.
    std::vector<std::pair<std::string, std::map<std::string, double>>> targets;
    for (auto& pose : A.component(comp)->poses) {
        std::vector<Problem> ignored;
        targets.push_back({"pose " + pose.name, eval::poseValues(A, *A.component(comp), pose.name, ignored)});
    }
    if (targets.empty()) targets.push_back({"home", {}});
    auto joints = eval::allJoints(A, *A.component(comp));
    uint64_t seed = 12345;
    auto rnd = [&] { seed = seed * 6364136223846793005ULL + 1442695040888963407ULL; return double(seed >> 11) / double(1ULL << 53); };
    std::vector<Problem> ignored;
    auto home = eval::poseValues(A, *A.component(comp), "home", ignored);
    for (int k = 0; k < samples; ++k) {
        auto t = home;
        for (auto& j : joints)
            if (j.bounded) t[j.path()] = j.scale * (j.lo + rnd() * (j.hi - j.lo)) + j.offset;
        targets.push_back({"random sample " + std::to_string(k + 1), t});
    }

    int bad = 0;
    double worstXor = 0, worstAnchor = 0;
    std::set<std::string> axisDiffs, onlyA, onlyB;
    for (auto& [label, target] : targets) {
        if (bSequential) { geom::setBatchCuts(true); geom::clearBuildCache(); }
        if (bSequentialSteps) { geom::setParallelSteps(true); geom::clearBuildCache(); }
        Snapshot a = take(A, comp, target);
        if (bSequential) { geom::setBatchCuts(false); geom::clearBuildCache(); }
        if (bSequentialSteps) { geom::setParallelSteps(false); geom::clearBuildCache(); }
        Snapshot b = take(B, comp, target);
        std::printf("== %s\n", label.c_str());
        if (!a.ok || !b.ok) {
            std::printf("   A: %s  B: %s\n", a.ok ? "ok" : a.why.c_str(), b.ok ? "ok" : b.why.c_str());
            ++bad;
            continue;
        }
        if (a.designDof != b.designDof || a.jointDof != b.jointDof) {
            std::printf("   DOF differ: A design %d joint %d, B design %d joint %d\n", a.designDof, a.jointDof,
                        b.designDof, b.jointDof);
            ++bad;
        }
        int compared = 0;
        for (auto& [key, ba] : a.bodies) {
            auto it = b.bodies.find(key);
            if (it == b.bodies.end()) { onlyA.insert("body " + key); ++bad; continue; }
            const geom::Body* bb = it->second;
            double va = volume(*ba->shape), vb = volume(*bb->shape);
            // Fuzzy, as the build's booleans: two copies of one solid have coincident faces, which an exact
            // common can miss entirely.
            double common = 0;
            {
                BRepAlgoAPI_Common op;
                TopTools_ListOfShape args, tools;
                args.Append(*ba->shape);
                tools.Append(*bb->shape);
                op.SetArguments(args);
                op.SetTools(tools);
                op.SetFuzzyValue(1e-5);
                op.Build();
                if (op.IsDone()) common = volume(op.Shape());
            }
            double x = std::max(0.0, va + vb - 2 * common);
            worstXor = std::max(worstXor, x);
            ++compared;
            auto faces = [](const TopoDS_Shape& sh) { int n = 0; for (TopExp_Explorer e(sh, TopAbs_FACE); e.More(); e.Next()) ++n; return n; };
            const int fa = faces(*ba->shape), fb = faces(*bb->shape);
            if (fa != fb) {
                std::printf("   body %s: %d faces in A, %d in B (same solid split differently)\n", key.c_str(), fa, fb);
                ++bad;
            }
            const bool differ = x > 1e-6 * std::max(1.0, va);
            if (differ || ba->material != bb->material) {
                std::printf("   body %s: volume A %.6f B %.6f, in one but not the other %.6f mm3, material %s / %s\n",
                            key.c_str(), va, vb, x, ba->material.c_str(), bb->material.c_str());
                Bnd_Box xa, xb;
                BRepBndLib::AddOptimal(*ba->shape, xa, false, false);
                BRepBndLib::AddOptimal(*bb->shape, xb, false, false);
                double a0, a1, a2, a3, a4, a5, b0, b1, b2, b3, b4, b5;
                xa.Get(a0, a1, a2, a3, a4, a5);
                xb.Get(b0, b1, b2, b3, b4, b5);
                std::printf("     box A (%.4f %.4f %.4f)-(%.4f %.4f %.4f) B (%.4f %.4f %.4f)-(%.4f %.4f %.4f)\n", a0, a1, a2, a3,
                            a4, a5, b0, b1, b2, b3, b4, b5);
                ++bad;
            }
            if (ba->mirrored != bb->mirrored)
                std::printf("   body %s: mirrored A %d B %d (same solid; B marks it as a mirror image)\n", key.c_str(),
                            ba->mirrored, bb->mirrored);
        }
        for (auto& [key, bb] : b.bodies)
            if (!a.bodies.count(key)) { onlyB.insert("body " + key); ++bad; }
        int anchorsCompared = 0;
        for (auto& [key, aa] : a.anchors) {
            auto it = b.anchors.find(key);
            if (it == b.anchors.end()) { onlyA.insert("anchor " + key); continue; }
            const auto& ab = it->second;
            double d = (aa.o - ab.o).norm();
            worstAnchor = std::max(worstAnchor, d);
            ++anchorsCompared;
            if (d > 1e-6) {
                std::printf("   anchor %s: origin moved by %.9f mm\n", key.c_str(), d);
                ++bad;
            }
            if (aa.type != "point" && ((aa.x - ab.x).norm() > 1e-6 || (aa.y - ab.y).norm() > 1e-6 || (aa.z - ab.z).norm() > 1e-6))
                axisDiffs.insert(key + (aa.mirrored != ab.mirrored ? " (handedness differs)" : ""));
        }
        for (auto& [key, ab] : b.anchors)
            if (!a.anchors.count(key)) onlyB.insert("anchor " + key);
        for (auto& [j, axA] : a.jointAxes) {
            auto it = b.jointAxes.find(j);
            if (it == b.jointAxes.end() || (axA - it->second).norm() > 1e-6) {
                std::printf("   joint %s: axis differs\n", j.c_str());
                ++bad;
            }
        }
        std::printf("   %d bodies compared, %d anchors compared\n", compared, anchorsCompared);
    }
    std::printf("\nWorst symmetric difference of a body: %.3g mm3. Worst anchor origin distance: %.3g mm.\n", worstXor,
                worstAnchor);
    if (!onlyA.empty()) {
        std::printf("Only in A:\n");
        for (auto& k : onlyA) std::printf("  %s\n", k.c_str());
    }
    if (!onlyB.empty()) {
        std::printf("Only in B:\n");
        for (auto& k : onlyB) std::printf("  %s\n", k.c_str());
    }
    if (!axisDiffs.empty()) {
        std::printf("Anchors whose axes differ (origins equal):\n");
        for (auto& k : axisDiffs) std::printf("  %s\n", k.c_str());
    }
    std::printf("%s\n", bad == 0 ? "RESULT: identical bodies, anchor origins and mechanism" : "RESULT: DIFFERENT (see above)");
    return bad == 0 ? 0 : 1;
}
