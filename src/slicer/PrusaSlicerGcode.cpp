// [SLC-13] Reading PrusaSlicer's ASCII G-code back: extrusion moves (G1, and G2/G3 arcs split into short pieces) by
// object (M486 labels) and feature (;TYPE: comments), absolute XYZ, relative or absolute E.
#include "slicer/PrusaSlicer.h"

#include <QFile>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>

namespace rc::slicer {

namespace {

Feature featureOf(const char* t) {
    auto is = [&](const char* s) { return std::strncmp(t, s, std::strlen(s)) == 0; };
    if (is("External perimeter")) return Feature::OuterWall;
    if (is("Overhang perimeter")) return Feature::Overhang;
    if (is("Perimeter")) return Feature::InnerWall;
    if (is("Internal infill")) return Feature::Infill;
    if (is("Solid infill")) return Feature::SolidInfill;
    if (is("Top solid infill") || is("Ironing")) return Feature::TopSurface;
    if (is("Bridge infill") || is("Internal bridge infill")) return Feature::Bridge;
    if (is("Support material interface")) return Feature::SupportInterface;
    if (is("Support material")) return Feature::Support;
    if (is("Skirt") || is("Brim")) return Feature::Skirt;
    if (is("Wipe tower")) return Feature::WipeTower;
    return Feature::Other;
}

// The value after a letter in a G-code line ("X12.5"), if present (comments excluded by the caller).
bool param(const char* line, char letter, double& out) {
    for (const char* p = line; *p; ++p)
        if (*p == letter && (p == line || p[-1] == ' ')) {
            char* end = nullptr;
            out = std::strtod(p + 1, &end);
            return end != p + 1;
        }
    return false;
}

} // namespace

std::optional<Toolpaths> PrusaSlicer::readToolpaths(const std::string& output, std::string& why) const {
    QFile f(QString::fromStdString(output));
    if (!f.open(QIODevice::ReadOnly)) {
        why = "cannot read it";
        return std::nullopt;
    }
    const QByteArray all = f.readAll();
    if (all.startsWith("GCDE")) {
        why = "it is binary G-code (slice it from RobotCAD, which writes ASCII)";
        return std::nullopt;
    }
    Toolpaths tp;
    std::map<int, int> objectOf;              // M486 index -> objects index
    std::map<std::string, int> copies;        // name -> copies seen
    std::map<std::string, int> named;         // a comment label line -> objects index
    int labelIndex = -1, current = -1;
    double x = 0, y = 0, z = 0, e = 0;
    bool relE = false, absXYZ = true;
    Feature feature = Feature::Other;
    std::string line;
    const char* p = all.constData();
    const char* end = p + all.size();
    while (p < end) {
        const char* nl = static_cast<const char*>(std::memchr(p, '\n', size_t(end - p)));
        if (!nl) nl = end;
        line.assign(p, nl);
        p = nl + 1;
        if (line.empty()) continue;
        // Object labels in the other styles: OctoPrint comments, Klipper's EXCLUDE_OBJECT.
        auto startObject = [&](std::string name) {
            while (!name.empty() && (name.back() == ' ' || name.back() == '\r' || name.back() == '\'')) name.pop_back();
            if (!name.empty() && name.front() == '\'') name.erase(0, 1);
            if (auto idp = name.find(" id:"); idp != std::string::npos) name.resize(idp);
            auto it = named.find(line);
            if (it == named.end()) {
                it = named.emplace(line, int(tp.objects.size())).first;
                tp.objects.push_back({name, copies[name]++});
            }
            current = it->second;
        };
        if (line.compare(0, 18, "; printing object ") == 0) {
            startObject(line.substr(18));
            continue;
        }
        if (line.compare(0, 23, "; stop printing object ") == 0 || line.compare(0, 18, "EXCLUDE_OBJECT_END") == 0) {
            current = -1;
            continue;
        }
        if (line.compare(0, 26, "EXCLUDE_OBJECT_START NAME=") == 0) {
            startObject(line.substr(26));
            continue;
        }
        if (line[0] == ';') {
            if (line.compare(0, 6, ";TYPE:") == 0) feature = featureOf(line.c_str() + 6);
            else if (line.compare(0, 21, "; filament_diameter =") == 0) tp.filamentDiameter = std::atof(line.c_str() + 21);
            else if (line.compare(0, 20, "; filament_density =") == 0) tp.filamentDensity = std::atof(line.c_str() + 20);
            continue;
        }
        if (const auto c = line.find(';'); c != std::string::npos) line.resize(c);
        const char* l = line.c_str();
        if (line.compare(0, 4, "M486") == 0) {
            double v = 0;
            if (line.size() > 5 && line[5] == 'A') {   // the name of the last index given
                std::string name = line.substr(6);
                while (!name.empty() && (name.back() == ' ' || name.back() == '\r')) name.pop_back();
                // "name id:0 copy 1" (several copies): the name alone
                if (auto idp = name.find(" id:"); idp != std::string::npos) name.resize(idp);
                objectOf[labelIndex] = int(tp.objects.size());
                tp.objects.push_back({name, copies[name]++});
            } else if (param(l, 'S', v)) {
                labelIndex = int(v);
                current = v < 0 ? -1 : (objectOf.count(int(v)) ? objectOf[int(v)] : -1);
            }
            continue;
        }
        if (line.compare(0, 3, "M83") == 0) { relE = true; continue; }
        if (line.compare(0, 3, "M82") == 0) { relE = false; continue; }
        if (line.compare(0, 3, "G90") == 0) { absXYZ = true; continue; }
        if (line.compare(0, 3, "G91") == 0) { absXYZ = false; continue; }
        if (line.compare(0, 3, "G92") == 0) {
            double v;
            if (param(l, 'E', v)) e = v;
            continue;
        }
        const bool g1 = line.compare(0, 3, "G1 ") == 0 || line.compare(0, 3, "G0 ") == 0;
        const bool arc = line.compare(0, 3, "G2 ") == 0 || line.compare(0, 3, "G3 ") == 0;
        if (!g1 && !arc) continue;
        double nx = x, ny = y, nz = z, v;
        if (param(l, 'X', v)) nx = absXYZ ? v : x + v;
        if (param(l, 'Y', v)) ny = absXYZ ? v : y + v;
        if (param(l, 'Z', v)) nz = absXYZ ? v : z + v;
        double de = 0;
        if (param(l, 'E', v)) {
            de = relE ? v : v - e;
            e = relE ? e + v : v;
        }
        const bool extruding = de > 1e-9 && (nx != x || ny != y);
        if (extruding) {
            const Feature ft = feature;
            if (arc) {
                double i = 0, j = 0;
                param(l, 'I', i);
                param(l, 'J', j);
                const double cx = x + i, cy = y + j, r = std::hypot(i, j);
                double a0 = std::atan2(y - cy, x - cx), a1 = std::atan2(ny - cy, nx - cx);
                const bool cw = line[1] == '2';
                double sweep = a1 - a0;
                if (cw && sweep >= 0) sweep -= 2 * M_PI;
                if (!cw && sweep <= 0) sweep += 2 * M_PI;
                const int n = std::max(1, std::min(64, int(std::ceil(std::abs(sweep) * r / 0.5))));   // pieces of about 0.5 mm
                double px = x, py = y, pz = z;
                for (int k = 1; k <= n; ++k) {
                    const double t = double(k) / n, a = a0 + sweep * t;
                    const double qx = k == n ? nx : cx + r * std::cos(a), qy = k == n ? ny : cy + r * std::sin(a), qz = z + (nz - z) * t;
                    tp.segments.push_back({{float(px), float(py), float(pz)}, {float(qx), float(qy), float(qz)}, float(de / n), ft, current});
                    px = qx, py = qy, pz = qz;
                }
            } else {
                tp.segments.push_back({{float(x), float(y), float(z)}, {float(nx), float(ny), float(nz)}, float(de), feature, current});
            }
        }
        x = nx, y = ny, z = nz;
    }
    // Pieces outside any object: the skirt, the wipe tower, purges (shown with the bed, never with a part).
    return tp;
}

} // namespace rc::slicer
