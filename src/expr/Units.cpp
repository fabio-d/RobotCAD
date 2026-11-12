#include "expr/Units.h"

#include <cmath>
#include <map>
#include <numbers>

namespace rc::expr {

namespace {
const std::map<std::string, UnitInfo>& table() {
    static const std::map<std::string, UnitInfo> t = {
        {"", {kNone, 1.0}},
        {"mm", {kLength, 1.0}},
        {"cm", {kLength, 10.0}},
        {"m", {kLength, 1000.0}},
        {"in", {kLength, 25.4}},
        {"deg", {kAngle, std::numbers::pi / 180.0}},
        {"rad", {kAngle, 1.0}},
    };
    return t;
}
} // namespace

std::optional<UnitInfo> lookupUnit(const std::string& name) {
    auto it = table().find(name);
    if (it == table().end()) return std::nullopt;
    return it->second;
}

std::optional<UnitInfo> parseUnitSpec(const std::string& specIn) {
    std::string spec;
    for (char c : specIn) if (c != ' ') spec += c;
    if (spec.empty() || spec == "1") return UnitInfo{kNone, 1.0};
    UnitInfo result{kNone, 1.0};
    size_t i = 0;
    bool divide = false;
    while (i < spec.size()) {
        size_t j = i;
        while (j < spec.size() && std::isalpha((unsigned char)spec[j])) ++j;
        std::string name = spec.substr(i, j - i);
        auto u = lookupUnit(name);
        if (!u || name.empty()) return std::nullopt;
        int power = 1;
        if (j < spec.size() && spec[j] == '^') {
            size_t k = j + 1;
            bool neg = k < spec.size() && spec[k] == '-';
            if (neg) ++k;
            size_t start = k;
            while (k < spec.size() && std::isdigit((unsigned char)spec[k])) ++k;
            if (k == start) return std::nullopt;
            power = std::stoi(spec.substr(start, k - start)) * (neg ? -1 : 1);
            j = k;
        } else if (j < spec.size() && std::isdigit((unsigned char)spec[j])) {
            // "mm2" shorthand for mm^2
            size_t k = j;
            while (k < spec.size() && std::isdigit((unsigned char)spec[k])) ++k;
            power = std::stoi(spec.substr(j, k - j));
            j = k;
        }
        if (divide) power = -power;
        result.dim = result.dim * u->dim.pow(power);
        result.factor *= std::pow(u->factor, power);
        if (j == spec.size()) break;
        if (spec[j] == '*') divide = false;
        else if (spec[j] == '/') divide = true;
        else return std::nullopt;
        i = j + 1;
    }
    return result;
}

std::string dimName(const Dim& d) {
    if (d.dimensionless()) return "1";
    auto part = [](const char* n, int p) {
        std::string s = n;
        if (p != 1) s += "^" + std::to_string(p);
        return s;
    };
    std::string num, den;
    if (d.length > 0) num = part("mm", d.length);
    if (d.angle > 0) num += (num.empty() ? "" : "*") + part("deg", d.angle);
    if (d.length < 0) den = part("mm", -d.length);
    if (d.angle < 0) den += (den.empty() ? "" : "*") + part("deg", -d.angle);
    if (num.empty()) num = "1";
    return den.empty() ? num : num + "/" + den;
}

std::string knownUnitsText() { return "mm, cm, m, in, deg, rad"; }

} // namespace rc::expr
