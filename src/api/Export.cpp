#include "api/Export.h"

#include "api/Motion.h"
#include "eval/Poses.h"
#include "geom/Build.h"

#include <QColor>
#include <QDir>
#include <QFileInfo>
#include <QSaveFile>

#include <cmath>
#include <cstring>
#include <set>
#include <sstream>

namespace rc::api {

namespace {

struct Part {
    std::string name;       // "base/frame" (instance path / body), unique
    std::string material;   // qualified name, may be empty
    std::string colour;
    bool mirrored = false;  // [MIR-1] the mirror image of its Component: a different manufactured part
    const geom::Mesh* mesh;
};

std::string fileSafe(const std::string& s) {
    std::string o;
    for (char c : s) o += (std::isalnum((unsigned char)c) || c == '-' || c == '_') ? c : (c == '#' ? '-' : '_');
    return o;
}

std::string fmt(double v) {
    std::ostringstream o;
    o.precision(9);
    o << (std::abs(v) < 1e-12 ? 0.0 : v);
    return o.str();
}

void vertex(const geom::Mesh& m, unsigned k, float out[3]) {
    for (int i = 0; i < 3; ++i) out[i] = m.positions[3 * k + i];
}

void facetNormal(const float a[3], const float b[3], const float c[3], float n[3]) {
    float u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    n[0] = u[1] * v[2] - u[2] * v[1];
    n[1] = u[2] * v[0] - u[0] * v[2];
    n[2] = u[0] * v[1] - u[1] * v[0];
    float l = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    for (int i = 0; i < 3; ++i) n[i] = l > 0 ? n[i] / l : 0;
}

bool writeFile(const QString& path, const QByteArray& data, std::string& error) {
    QDir().mkpath(QFileInfo(path).absolutePath());
    QSaveFile f(path);   // atomic: a failed export leaves no half-written file
    if (!f.open(QIODevice::WriteOnly) || f.write(data) != data.size() || !f.commit()) {
        error = "could not write " + path.toStdString() + ": " + f.errorString().toStdString();
        return false;
    }
    return true;
}

// Binary STL, millimetres.
QByteArray stl(const Part& p) {
    QByteArray d(80, '\0');
    std::string header = "RobotCAD " + p.name + (p.mirrored ? " MIRRORED" : "") + (p.material.empty() ? "" : " (" + p.material + ")") + ", mm";
    std::memcpy(d.data(), header.data(), std::min<size_t>(header.size(), 80));
    const auto& m = *p.mesh;
    uint32_t n = uint32_t(m.indices.size() / 3);
    d.append(reinterpret_cast<const char*>(&n), 4);
    for (size_t i = 0; i + 2 < m.indices.size(); i += 3) {
        float a[3], b[3], c[3], nn[3];
        vertex(m, m.indices[i], a);
        vertex(m, m.indices[i + 1], b);
        vertex(m, m.indices[i + 2], c);
        facetNormal(a, b, c, nn);
        d.append(reinterpret_cast<const char*>(nn), 12);
        d.append(reinterpret_cast<const char*>(a), 12);
        d.append(reinterpret_cast<const char*>(b), 12);
        d.append(reinterpret_cast<const char*>(c), 12);
        uint16_t attr = 0;
        d.append(reinterpret_cast<const char*>(&attr), 2);
    }
    return d;
}

} // namespace

MeshExportResult exportMesh(const Project& project, const MeshExportRequest& req) {
    MeshExportResult res;
    const Component* comp = project.component(req.component);
    if (!comp) {
        res.text = "There is no Component `" + req.component + "`.";
        return res;
    }
    QString path = QString::fromStdString(req.path);
    QString suffix = QFileInfo(path).suffix().toLower();
    if (suffix != "stl" && suffix != "obj" && suffix != "html") {
        res.text = "The file must end in .stl, .obj or .html (the format follows the extension).";
        return res;
    }
    if (QFileInfo(path).isRelative()) {
        if (project.root.empty()) {
            res.text = "This project has no directory: give an absolute path.";
            return res;
        }
        path = QDir(QString::fromStdString(project.root)).absoluteFilePath(path);
    }
    path = QDir::cleanPath(path);
    if (req.tolerance < 0 || req.tolerance > 10) {
        res.text = "The tolerance must be above 0 and at most 10 mm (or left out: each part's own mesh tolerance).";
        return res;
    }

    std::map<std::string, double> target = req.pose;
    if (target.empty()) {
        std::vector<Problem> problems;
        target = eval::poseValues(project, *comp, "home", problems);
    }
    double residual = 0;
    auto cs = systemAtTarget(project, req.component, target, &residual);
    if (!cs) {
        res.text = "The mechanism of `" + req.component + "` could not be brought to pose " + req.poseLabel +
                   " (residual " + fmt(residual) + "). Nothing was written.";
        return res;
    }
    auto dof = cs->dofReport();
    if (dof.designDof > 0) {
        // [EXM-2] Not fully constrained: export anyway, with the current values, and say what is free.
        std::string w = "`" + req.component + "` is not fully constrained (" + std::to_string(dof.designDof) +
                        " design DOF); the current values were used:";
        for (auto& g : dof.groups) w += "\n  - " + g.text;
        res.warnings.push_back(w);
    }
    geom::BuildOptions opt;
    if (req.tolerance > 0) {
        opt.linearDeflection = req.tolerance;
        opt.overrideTolerance = true;
    }
    auto built = geom::build(project, *cs, opt);
    for (auto& p : built.problems)
        if (p.severity == Severity::Error) {
            res.text = "The geometry of `" + req.component + "` does not build: " + p.text() + "\nNothing was written.";
            return res;
        }

    std::vector<Part> parts;
    int skipped = 0;
    for (auto& b : built.bodies) {
        if (b.construction || b.reference || b.through || b.mesh.empty() || !b.route.empty()) {   // [EXM-5] [CAB-2]
            ++skipped;
            continue;
        }
        Part p;
        p.name = b.instance.empty() ? b.name : b.instance + "/" + b.name;
        p.material = b.material;
        p.colour = b.colour;
        p.mirrored = b.mirrored;
        p.mesh = &b.mesh;
        parts.push_back(p);
    }
    if (parts.empty()) {
        res.text = "`" + req.component + "` has no material parts to export (construction layers and reference "
                   "instances are left out). Nothing was written.";
        return res;
    }

    int triangles = 0;
    for (auto& p : parts) triangles += int(p.mesh->indices.size() / 3);
    std::string error;
    int meshes = 0, cables = 0;
    if (suffix == "html") {
        // [EXM-7] One page: the parts, the joints, the poses and the cables.
        QByteArray page;
        auto model = detail::htmlModel(project, *comp, *cs, built, req.poseLabel, meshes, cables);
        if (!detail::htmlPage(model, page, error) || !writeFile(path, page, error)) {
            res.text = error;
            return res;
        }
        res.files.push_back(path.toStdString());
    } else if (suffix == "stl") {
        // [EXM-4] No names, no materials: one file per part.
        QFileInfo fi(path);
        for (auto& p : parts) {
            QString file = parts.size() == 1 ? path
                                             : fi.absolutePath() + "/" + fi.completeBaseName() + "_" +
                                                   QString::fromStdString(fileSafe(p.name)) + ".stl";
            if (!writeFile(file, stl(p), error)) {
                res.text = error;
                return res;
            }
            res.files.push_back(file.toStdString());
        }
    } else {
        // OBJ: one object per part, each with its material; materials in a .mtl next to it.
        QFileInfo fi(path);
        QString mtlName = fi.completeBaseName() + ".mtl";
        std::ostringstream obj, mtl;
        obj << "# RobotCAD export of " << req.component << " at pose " << req.poseLabel << ", units: mm\n";
        obj << "mtllib " << mtlName.toStdString() << "\n";
        mtl << "# RobotCAD materials for " << req.component << "\n";
        std::set<std::string> written;
        size_t base = 1;
        for (auto& p : parts) {
            std::string mat = p.material.empty() ? "unassigned" : p.material;
            if (written.insert(mat).second) {
                QColor c(QString::fromStdString(p.colour));
                mtl << "\nnewmtl " << mat << "\n";
                mtl << "Kd " << fmt(c.redF()) << " " << fmt(c.greenF()) << " " << fmt(c.blueF()) << "\n";
                mtl << "Ka 0 0 0\nKs 0.1 0.1 0.1\nNs 20\nd 1\nillum 2\n";
            }
            const auto& m = *p.mesh;
            size_t nv = m.positions.size() / 3;
            bool normals = m.normals.size() == m.positions.size();
            if (p.mirrored) obj << "\n# " << p.name << " is a mirror image: a different part from its Component";
            obj << "\no " << p.name << "\ng " << p.name << "\nusemtl " << mat << "\n";
            for (size_t k = 0; k < nv; ++k)
                obj << "v " << fmt(m.positions[3 * k]) << " " << fmt(m.positions[3 * k + 1]) << " " << fmt(m.positions[3 * k + 2]) << "\n";
            if (normals)
                for (size_t k = 0; k < nv; ++k)
                    obj << "vn " << fmt(m.normals[3 * k]) << " " << fmt(m.normals[3 * k + 1]) << " " << fmt(m.normals[3 * k + 2]) << "\n";
            for (size_t i = 0; i + 2 < m.indices.size(); i += 3) {
                obj << "f";
                for (int j = 0; j < 3; ++j) {
                    size_t v = base + m.indices[i + j];
                    obj << " " << v;
                    if (normals) obj << "//" << v;
                }
                obj << "\n";
            }
            base += nv;
        }
        QString mtlPath = fi.absolutePath() + "/" + mtlName;
        if (!writeFile(path, QByteArray::fromStdString(obj.str()), error) ||
            !writeFile(mtlPath, QByteArray::fromStdString(mtl.str()), error)) {
            res.text = error;
            return res;
        }
        res.files = {path.toStdString(), mtlPath.toStdString()};
    }

    res.ok = true;
    std::ostringstream o;
    o << "Exported `" << req.component << "` at pose " << req.poseLabel << " (" << parts.size() << " part"
      << (parts.size() == 1 ? "" : "s") << ", " << triangles << " triangles, "
      << (req.tolerance > 0 ? "tolerance " + fmt(req.tolerance) + " mm for every part"
                            : std::string("each part at its own mesh tolerance (default ") + fmt(geom::kDefaultMeshTolerance) + " mm)")
      << ", units mm) to:";
    for (auto& f : res.files) o << "\n  " << f;
    if (suffix == "html")
        o << "\nA standalone page (WebGL): " << meshes << " distinct mesh" << (meshes == 1 ? "" : "es") << ", a slider per joint, the named "
          << "poses" << (cables ? ", and " + std::to_string(cables) + " cable route" + (cables == 1 ? "" : "s") + " laid again at every pose" : "")
          << ". It moves the parts only: no checks.";
    o << "\nParts:";
    for (auto& p : parts) o << "\n  " << p.name << (p.mirrored ? " (mirrored)" : "") << (p.material.empty() ? "" : " - " + p.material);
    if (skipped && suffix != "html") o << "\nLeft out: " << skipped << " construction, reference or cable bod" << (skipped == 1 ? "y" : "ies") << ".";
    for (auto& w : res.warnings) o << "\nwarning: " << w;
    res.text = o.str();
    return res;
}

} // namespace rc::api
