// [PERF-2] Counters and timers for finding where solving time goes. ROBOTCAD_PROFILE=1 makes the
// session print them to stderr after every tool call (then resets them). Off: a relaxed atomic add.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace rc::solver::profile {

enum Counter : int {
    SystemsBuilt,        // ComponentSystem constructions
    DofReports,
    JacobianAssemblies,
    RankDense,           // dense SVD ranks
    RankSparse,          // sparse ranks used
    SparseUntrusted,     // sparse factor not trusted: dense used instead
    StepDense,
    StepSparse,
    NewtonIterations,
    ConditioningDense,
    ConditioningSparse,
    NullspaceDense,
    NullspaceSparse,
    AnalysisCacheHits,
    AnalysisCacheMisses,
    PoseCacheHits,
    PoseCacheMisses,
    GeometryBuilds,
    InterferenceChecks,
    Validations,
    PoseGeometryFreed,
    SceneAnchorsAndSketches,
    SceneBodies,
    SolveJacobian,
    SolveLineSearch,
    InterferencePairs,
    InterferenceHits,
    MotionSamplesMoved,  // [PERF-11] check_motion samples placed by moving the home bodies
    InterferenceCacheHits,   // [PERF-12] pairs whose common volume was known
    MeshCacheHits,       // [PERF-13] display meshes reused by shape identity
    SceneLevelsMoved,    // [UI-M3] levels whose anchors and sketches were placed from home
    Tessellations,       // display meshes made (OCCT mesher and edge sampling)
    BooleanBuilds,       // modifier booleans: the kernel's Build()
    BooleanSimplify,     // SimplifyResult (unify same domain)
    BooleanLabels,       // carryLabels after a boolean
    SolidChecks,         // validSolid: BRepCheck_Analyzer and volume
    kCount
};

inline const char* name(int c) {
    static const char* n[] = {"systems built", "dof reports", "jacobians", "rank dense", "rank sparse",
                              "sparse untrusted", "step dense", "step sparse", "newton iterations",
                              "conditioning dense", "conditioning sparse", "nullspace dense", "nullspace sparse",
                              "analysis cache hits", "analysis cache misses", "pose cache hits", "pose cache misses",
                              "geometry builds", "interference checks", "validations", "pose steps retried with geometry free",
                              "scene anchors+sketches", "scene bodies", "solve: jacobian", "solve: line search",
                              "interference booleans", "interference overlaps", "motion samples moved, not rebuilt", "interference cache hits", "mesh cache hits", "scene levels placed from home", "tessellations",
                              "boolean builds", "boolean simplify", "boolean labels", "solid checks"};
    return n[c];
}

inline bool enabled() {
    static const bool on = [] { const char* e = std::getenv("ROBOTCAD_PROFILE"); return e && *e && *e != '0'; }();
    return on;
}

struct Data {
    std::array<std::atomic<std::int64_t>, kCount> count{};
    std::array<std::atomic<std::int64_t>, kCount> micros{};
};
inline Data& data() {
    static Data d;
    return d;
}

inline void add(Counter c, std::int64_t n = 1) {
    if (enabled()) data().count[c].fetch_add(n, std::memory_order_relaxed);
}

// Time spent, attributed to a counter (also counts one event).
class Scope {
public:
    explicit Scope(Counter c) : c_(c), on_(enabled()) {
        if (on_) t0_ = std::chrono::steady_clock::now();
    }
    ~Scope() {
        if (!on_) return;
        auto us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0_).count();
        data().count[c_].fetch_add(1, std::memory_order_relaxed);
        data().micros[c_].fetch_add(us, std::memory_order_relaxed);
    }
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;

private:
    Counter c_;
    bool on_;
    std::chrono::steady_clock::time_point t0_;
};

// Prints and resets (one line per non-zero counter).
inline void report(const char* what) {
    if (!enabled()) return;
    std::fprintf(stderr, "[profile] %s\n", what);
    for (int i = 0; i < kCount; ++i) {
        auto n = data().count[i].exchange(0);
        auto us = data().micros[i].exchange(0);
        if (n == 0) continue;
        if (us) std::fprintf(stderr, "[profile]   %-22s %8lld  %10.3f s\n", name(i), (long long)n, us / 1e6);
        else std::fprintf(stderr, "[profile]   %-22s %8lld\n", name(i), (long long)n);
    }
}

} // namespace rc::solver::profile

namespace rc::solver::timing {

// [PERF-B1] ROBOTCAD_TIMING=1: "[timing] <seconds since start> <event>" on stderr, for tools/bench.py
// (first view shown, panes filled). Off: one static bool test.
inline bool enabled() {
    static const bool on = [] { const char* e = std::getenv("ROBOTCAD_TIMING"); return e && *e && *e != '0'; }();
    return on;
}
inline std::chrono::steady_clock::time_point start() {
    static const auto t0 = std::chrono::steady_clock::now();
    return t0;
}
inline void mark(const std::string& what) {
    if (!enabled()) return;
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start()).count();
    std::fprintf(stderr, "[timing] %.3f %s\n", s, what.c_str());
    std::fflush(stderr);
}

} // namespace rc::solver::timing
