// Closed loops (profiles) of a solved sketch [SK-5].
// Curves whose end points coincide are chained into loops. Construction
// geometry and points are ignored. A loop is named by any of its entities.
#pragma once

#include "eval/ComponentSystem.h"

#include <string>
#include <utility>
#include <vector>

namespace rc::eval {

struct Loop {
    std::vector<std::string> entities;   // in traversal order
    std::vector<bool> reversed;          // traversed end -> start
    std::vector<std::pair<double, double>> polygon; // sampled outline, for area and containment
    std::vector<int> segmentEntity;      // for each polygon segment (polygon[k] -> polygon[k+1]), its entity
    double signedArea = 0.0;             // > 0 counter-clockwise
    bool contains(double x, double y) const;
};

struct LoopResult {
    std::vector<Loop> loops;
    std::vector<std::string> problems;   // open chains, branching vertices
};

inline constexpr double kCoincidenceTolerance = 1e-6; // mm; far below the minimum feature size [KRN-3]

LoopResult findLoops(const std::vector<EntityGeometry>& entities);

// Samples one entity as a polyline in its own direction (start to end).
std::vector<std::pair<double, double>> samplePolyline(const EntityGeometry& g, int segments = 32);

} // namespace rc::eval
