// [MASS-*] Mass and centre of mass of what is shown: only known masses are counted, never guessed [MASS-1].
// - printed parts (fdm, resin): from their print group's sliced G-code (plastic fed, no supports) [MASS-2];
// - purchased Components, and any other Component with a declared mass (set_mass): that mass, at its centre-of-mass
//   anchor or the centre of its bodies' volume; a purchased Component is one item (nothing inside it is looked at);
// - anything else is unknown, and listed.
#pragma once

#include "api/PrintExport.h"
#include "core/Model.h"
#include "geom/Build.h"

#include <Eigen/Dense>

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace rc::bom {

// One body as shown: where it comes from, its frame and mesh (world).
struct MassBody {
    std::string owner, layer, name, instance;   // the Component holding it, its layer and name, its instance path
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();   // the owner's frame: world = R * own + t
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    const geom::Mesh* mesh = nullptr;           // world coordinates
    bool skip = false;                          // construction, reference: not part of the thing
    bool route = false;                         // a cable's wire: not counted (cables have no mass yet)
};

struct MassItem {
    std::string what;        // "hip_servo (parts::servo::SG90::Case)"
    double grams = 0;
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    std::string source;      // "G-code of `OneTestLeg`", "declared", "declared, centre at anchor `x`"
    std::vector<size_t> bodies;   // [SDF-4] indices into the bodies given to massProperties: what the mass is of
};
struct MassResult {
    double grams = 0;                           // of the known items
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    std::vector<MassItem> known;
    std::vector<std::string> unknown;           // what has no known mass, and why
    bool cables = false;                        // some cable wires were not counted
    std::string text() const;                   // "36.7 g, 3 parts unknown"
};

// `component`: the Component shown (instance paths are from it). `printed`: as printed, by product.
MassResult massProperties(const Project& project, const std::string& component, const std::vector<MassBody>& bodies,
                          const std::map<std::string, RootData>& products,
                          const std::map<std::string, std::shared_ptr<const AsPrinted>>& printed);

} // namespace rc::bom
