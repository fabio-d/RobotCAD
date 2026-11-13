// A numeric constraint system: unknowns, residual blocks, solving and rank
// analysis. Knows nothing about sketches or Components; eval/ builds Systems.
//
// [SOL-5] Iterative and numeric. [RED-4] Redundancy by rank before/after.
// [DIAG-6] Ranks are estimates; unreliability is detected by re-measuring the
// rank at nearby perturbed points.
#pragma once

#include "solver/AutoDiff.h"

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace rc::solver {

enum class UnknownRole { Dimension, Geometry, Placement, Aux, Joint };

struct Unknown {
    std::string path;      // e.g. "radius", "section.outline.centre.x", "section.c3.t1"
    double value = 0.0;    // current value (start value before solving)
    UnknownRole role = UnknownRole::Geometry;
    std::string owner;     // the member it belongs to, for grouped reporting ("section.outline")
    bool angle = false;    // radians, for display
    // [INS-6] An unknown of a child instance: `fallback` is the value it would
    // have from the child's own stored values (or default). The parent stores
    // the value only when it differs, so subtrees are not duplicated.
    bool inherited = false;
    double fallback = 0.0;
};

// A constraint (or other relation) contributes a block of residual rows.
struct Block {
    std::string name;            // as reported: constraint name
    std::string declaredIn;      // e.g. "shapes::Cylinder / sketch section"
    std::vector<int> rows;       // graph nodes, one per scalar equation
    int aux = 0;                 // auxiliary unknowns it introduced (curve parameters)
    int nominal = 0;             // DOF it nominally removes = rows - aux
    std::vector<std::pair<int, int>> merges; // plain equalities a = b, represented as one unknown [DIM-4]
    bool temporary = false;      // pins used for "moving" an element; never reported as constraints
    bool internal = false;       // bookkeeping rows (unit quaternions); never named in reports
    // [MOT-2] Holds a joint variable at the current pose. With these, the design DOF are
    // counted as before; without them, what is left over is the joint DOF.
    bool posePin = false;
    bool pinnedByParent = false; // [JX-4] the instance is pinned to a pose: rigid, not a joint DOF
};

struct SolveOptions {
    double tolerance = 1e-10;
    int maxIterations = 100;
    bool freezeDimensions = false;   // dimensions keep their values exactly (only geometry and placements move)
    std::vector<char> frozen;        // per unknown: keeps its value exactly (empty: none)
};

struct SolveResult {
    bool converged = false;
    double residual = 0.0;   // max |r|
    int iterations = 0;
};

class System {
public:
    ad::Graph graph;
    std::vector<Unknown> unknowns;
    std::vector<Block> blocks;

    int addUnknown(Unknown u);
    ad::Var var(int unknown) { return {&graph, graph.variable(unknown)}; }
    ad::Var constant(double v) { return ad::constant(graph, v); }

    std::vector<double> values() const;
    void setValues(const std::vector<double>& x);

    // Residuals and Jacobian (rows of the selected blocks; columns = all unknowns).
    void evaluate(const std::vector<double>& x, const std::vector<int>& blockIds, Eigen::VectorXd& r,
                  Eigen::MatrixXd* J) const;

    // Solves the selected blocks from the current values, in the merged
    // formulation (equal unknowns are one column, so they end bit-identical).
    SolveResult solve(const std::vector<int>& blockIds, const SolveOptions& opt = {});

    // Rank of the Jacobian of the selected blocks at x (unmerged formulation).
    int rankAt(const std::vector<double>& x, const std::vector<int>& blockIds) const;
    // Generic rank: the maximum over x and a few deterministic perturbations.
    int genericRank(const std::vector<double>& x, const std::vector<int>& blockIds) const;

    // Smallest singular value above the rank tolerance, relative to the largest
    // (1 when well conditioned). Small values mean "near a special configuration".
    double conditioning(const std::vector<double>& x, const std::vector<int>& blockIds) const;
    // [PERF-3] conditioning(x, blockIds) < threshold, decided cheaply when a bound settles it.
    bool nearSingular(const std::vector<double>& x, const std::vector<int>& blockIds, double threshold) const;
    void equilibrate(Eigen::MatrixXd& J) const;          // placement columns and all rows to unit length
    double conditioningOf(const Eigen::MatrixXd& J) const;   // of an equilibrated Jacobian

    // Design DOF of the selected blocks at x: unknowns - rank.
    int dofAt(const std::vector<double>& x, const std::vector<int>& blockIds) const;

    // Orthonormal basis of the nullspace (n x k) of the Jacobian at x.
    Eigen::MatrixXd nullspace(const std::vector<double>& x, const std::vector<int>& blockIds) const;

    // How many of `added`'s nominal DOF are actually removed when it joins `base`.
    int removedBy(const std::vector<double>& x, const std::vector<int>& base, int added) const;

    // Smallest subset of `base` that keeps `added` exactly as redundant as with all of `base`.
    std::vector<int> redundancyOverlap(const std::vector<double>& x, const std::vector<int>& base, int added) const;

    // Max |residual| of one block.
    double blockResidual(const std::vector<double>& x, int block) const;

    std::vector<int> allBlocks() const;

    static double rankTolerance(const Eigen::VectorXd& singularValues);

private:
    std::vector<int> mergeRepresentatives(const std::vector<int>& blockIds) const;
};

// Perturbation used for generic-rank estimates (deterministic, no randomness).
std::vector<double> perturbed(const std::vector<double>& x, int seed, double scale);

} // namespace rc::solver
