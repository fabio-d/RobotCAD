// Units of the expression language [EXPR-6].
// Two base quantities: length and angle. Angle is kept as its own quantity so
// that "mm + deg" is a rejection. Internal units are millimetres and radians.
#pragma once

#include <optional>
#include <string>

namespace rc::expr {

struct Dim {
    int length = 0;
    int angle = 0;
    bool operator==(const Dim&) const = default;
    bool dimensionless() const { return length == 0 && angle == 0; }
    Dim operator*(const Dim& o) const { return {length + o.length, angle + o.angle}; }
    Dim operator/(const Dim& o) const { return {length - o.length, angle - o.angle}; }
    Dim pow(int n) const { return {length * n, angle * n}; }
};

inline constexpr Dim kLength{1, 0};
inline constexpr Dim kAngle{0, 1};
inline constexpr Dim kNone{0, 0};

struct UnitInfo {
    Dim dim;
    double factor = 1.0; // value_in_internal_units = value_in_this_unit * factor
};

// A single unit name as it may follow a literal: mm, cm, m, in, deg, rad, or "".
std::optional<UnitInfo> lookupUnit(const std::string& name);

// A unit specification as used when declaring a dimension:
// "mm", "deg", "mm^2", "mm/rad", "1" or "" (dimensionless).
std::optional<UnitInfo> parseUnitSpec(const std::string& spec);

// Canonical display name of a quantity, using mm and deg: "mm", "deg", "mm^2", "mm/deg", "1".
std::string dimName(const Dim& d);

// The unit names accepted after a literal, for messages.
std::string knownUnitsText();

} // namespace rc::expr
