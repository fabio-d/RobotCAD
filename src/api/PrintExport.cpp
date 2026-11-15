#include "api/PrintExport.h"

#include "eval/ComponentSystem.h"
#include "geom/Build.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <QDir>
#include <QColor>
#include <QFileInfo>

#include <Eigen/Geometry>
#include <lib3mf_implicit.hpp>
#include <zip.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <unordered_map>

namespace rc::bom {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

// A planar face of a shape: outward normal, centroid, area (world, the shape's location applied).
struct Planar {
    Eigen::Vector3d n, c;
    double area = 0;
};
std::vector<Planar> planarFaces(const TopoDS_Shape& shape) {
    std::vector<Planar> out;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
        const TopoDS_Face f = TopoDS::Face(ex.Current());
        try {
            BRepAdaptor_Surface s(f);
            if (s.GetType() != GeomAbs_Plane) continue;
            gp_Dir d = s.Plane().Axis().Direction();
            if (f.Orientation() == TopAbs_REVERSED) d.Reverse();
            GProp_GProps g;
            BRepGProp::SurfaceProperties(f, g);
            const gp_Pnt c = g.CentreOfMass();
            out.push_back({{d.X(), d.Y(), d.Z()}, {c.X(), c.Y(), c.Z()}, g.Mass()});
        } catch (const Standard_Failure&) {
        }
    }
    return out;
}

// The face is a plane the part can stand on (nothing of the part beyond it): its outward normal, from the
// geometry (a mirroring location leaves OCCT's face orientation pointing in).
std::optional<Eigen::Vector3d> supportNormal(const Planar& f, const std::vector<std::array<float, 3>>& vertices, double tol) {
    const double d0 = f.n.dot(f.c);
    bool out = true, in = true;
    for (auto& v : vertices) {
        const double d = f.n.dot(Eigen::Vector3d(v[0], v[1], v[2])) - d0;
        out = out && d <= tol;
        in = in && d >= -tol;
        if (!out && !in) return std::nullopt;
    }
    return out ? f.n : Eigen::Vector3d(-f.n);
}

struct Item {   // one copy to place
    size_t object;
    double w, d;
};

} // namespace

PrintMesh weldMesh(const std::vector<float>& positions, const std::vector<unsigned>& indices) {
    PrintMesh m;
    std::unordered_map<std::string, unsigned> index;
    std::vector<unsigned> remap(positions.size() / 3);
    for (size_t i = 0; i + 2 < positions.size(); i += 3) {
        char key[96];
        std::snprintf(key, sizeof key, "%.4f %.4f %.4f", double(positions[i]), double(positions[i + 1]), double(positions[i + 2]));
        auto [it, fresh] = index.emplace(key, unsigned(m.vertices.size()));
        if (fresh) m.vertices.push_back({positions[i], positions[i + 1], positions[i + 2]});
        remap[i / 3] = it->second;
    }
    for (size_t t = 0; t + 2 < indices.size(); t += 3) {
        const unsigned a = remap[indices[t]], b = remap[indices[t + 1]], c = remap[indices[t + 2]];
        if (a == b || b == c || a == c) continue;
        m.triangles.push_back({a, b, c});
    }
    // Outward: a positive enclosed volume.
    double vol = 0;
    for (auto& t : m.triangles) {
        const Eigen::Vector3d a(m.vertices[t[0]][0], m.vertices[t[0]][1], m.vertices[t[0]][2]),
            b(m.vertices[t[1]][0], m.vertices[t[1]][1], m.vertices[t[1]][2]), c(m.vertices[t[2]][0], m.vertices[t[2]][1], m.vertices[t[2]][2]);
        vol += a.dot(b.cross(c)) / 6;
    }
    if (vol < 0)
        for (auto& t : m.triangles) std::swap(t[1], t[2]);
    return m;
}

std::array<double, 9> restOn(const std::array<double, 3>& n, const std::vector<std::array<float, 3>>& vertices) {
    Eigen::Vector3d nv(n[0], n[1], n[2]);
    if (nv.norm() < 1e-12) nv = -Eigen::Vector3d::UnitZ();
    const Eigen::Matrix3d down = Eigen::Quaterniond::FromTwoVectors(nv.normalized(), -Eigen::Vector3d::UnitZ()).toRotationMatrix();
    // Then about Z: the smallest footprint (1 degree steps over a quarter turn; a box repeats after that).
    double bestArea = 1e300;
    Eigen::Matrix3d best = down;
    for (int deg = 0; deg < 90; ++deg) {
        const Eigen::Matrix3d r = Eigen::AngleAxisd(deg * M_PI / 180, Eigen::Vector3d::UnitZ()).toRotationMatrix() * down;
        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
        for (auto& v : vertices) {
            const Eigen::Vector3d p = r * Eigen::Vector3d(v[0], v[1], v[2]);
            for (int k = 0; k < 2; ++k) lo[k] = std::min(lo[k], p[k]), hi[k] = std::max(hi[k], p[k]);
        }
        const double area = (hi[0] - lo[0]) * (hi[1] - lo[1]);
        if (area < bestArea - 1e-6) bestArea = area, best = r;
    }
    std::array<double, 9> out;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) out[size_t(i * 3 + j)] = best(i, j);
    return out;
}

bool readZipEntry(const std::string& zipPath, const std::string& entry, std::string& out) {
    int err = 0;
    zip_t* z = zip_open(zipPath.c_str(), ZIP_RDONLY, &err);
    if (!z) return false;
    bool ok = false;
    zip_stat_t st;
    if (zip_stat(z, entry.c_str(), 0, &st) == 0 && (st.valid & ZIP_STAT_SIZE)) {
        if (zip_file_t* f = zip_fopen(z, entry.c_str(), 0)) {
            out.resize(size_t(st.size));
            ok = zip_fread(f, out.data(), st.size) == zip_int64_t(st.size);
            zip_fclose(f);
        }
    }
    zip_close(z);
    return ok;
}

std::string defaultExportDirectory(const Project& project, const std::string& root) {
    const QString base = project.root.empty() ? QDir::currentPath() : QString::fromStdString(project.root);
    return QDir(base).filePath("exports/" + QString::fromStdString(leafOf(root))).toStdString();
}

PrintExportResult exportPrintGroups(const Project& project, const RootData& data, const std::string& root,
                                    const std::string& group, const std::string& directory) {
    PrintExportResult r;
    if (!data.snapshot) {
        r.text = "There is no bill of materials of " + q(root) + " yet: update_bom(\"" + root + "\") first.";
        return r;
    }
    if (std::string why = staleReason(*data.snapshot, stalenessKeys(project, root)); !why.empty()) {
        r.text = "The bill of materials of " + q(root) + " is out of date (" + why + "): update_bom(\"" + root +
                 "\") first, then check the print plan (its parts may have changed).";
        return r;
    }
    std::vector<const PlanGroup*> groups;
    for (auto& g : data.plan.groups)
        if (group.empty() || g.name == group) groups.push_back(&g);
    if (groups.empty()) {
        r.text = group.empty() ? "The print plan of " + q(root) + " has no groups yet."
                               : "The print plan of " + q(root) + " has no group " + q(group) + ".";
        return r;
    }
    const Component* rootC = project.component(root);
    if (!rootC) {
        r.text = "There is no Component " + q(root) + ".";
        return r;
    }

    // The product at home, and where each instance is.
    eval::ComponentSystem cs(project, *rootC, project.resolvedFor(root));
    if (!cs.solve().converged) {
        r.text = "The product " + q(root) + " does not solve: check_design shows why.";
        return r;
    }
    const geom::BuildResult built = geom::build(project, cs);
    for (auto& p : built.problems)
        if (p.severity == Severity::Error) {
            r.text = "The product does not build: " + p.message;
            return r;
        }
    const geom::HomeFrames frames = geom::homeFrames(built, cs);
    std::map<std::string, std::optional<geom::BuildResult>> ownBuilds;   // a Component alone, for its print face

    // One printable mesh per part (the first copy's body as built in the product).
    std::map<std::string, PrintMesh> meshes;
    std::vector<std::string> warnings;
    auto meshOf = [&](const Part& p) -> const PrintMesh* {
        if (auto it = meshes.find(p.id); it != meshes.end()) return &it->second;
        const std::string inst = p.copies.empty() ? "" : p.copies.front();
        const geom::Body* body = nullptr;
        for (auto& b : built.bodies)
            if (!b.construction && !b.reference && b.shape && b.instance == inst && b.name == p.body) body = &b;
        if (!body || body->mesh.empty()) {
            warnings.push_back("part " + q(p.id) + " was not found in the product as built now: left out");
            return nullptr;
        }
        PrintMesh m = weldMesh(body->mesh.positions, body->mesh.indices);
        // Which way down: the layer's print face, else the largest planar face it can stand on.
        const std::vector<Planar> faces = planarFaces(*body->shape);
        double size = 0;
        for (int k = 0; k < 3; ++k) size = std::max(size, body->bboxMax[k] - body->bboxMin[k]);
        const double tol = 0.02 + 1e-5 * size;
        std::optional<Eigen::Vector3d> down;
        const Component* pc = project.component(p.component);
        const Layer* layer = pc ? pc->layer(p.layer) : nullptr;
        if (layer && !layer->printFace.empty()) {
            try {
                auto& own = ownBuilds[p.component];
                if (!own) {
                    eval::ComponentSystem ocs(project, *pc, project.resolvedFor(p.component));
                    if (ocs.solve().converged) {
                        geom::BuildOptions bo;
                        bo.tessellate = false;
                        own = geom::build(project, ocs, bo);
                    }
                }
                std::vector<geom::QueryBody> qb;
                auto found = own ? geom::queryMatches(*pc, layer->printFace, *own, qb) : std::vector<geom::QueryMatch>{};
                std::vector<Planar> pf = found.size() == 1 ? planarFaces(found[0].shape) : std::vector<Planar>{};
                if (pf.size() == 1) {
                    geom::HomeFrames::Frame fr;
                    if (auto it = frames.frames.find(inst); it != frames.frames.end()) fr = it->second;
                    const Eigen::Vector3d c = fr.R * pf[0].c + fr.t, n = (fr.R * pf[0].n).normalized();
                    // The face in the product (cuts may have changed it): nearest centroid, same direction.
                    const Planar* best = nullptr;
                    double bestD = 1e300;
                    for (auto& f : faces)
                        if (std::abs(f.n.dot(n)) > 0.999 && (f.c - c).norm() < bestD) bestD = (f.c - c).norm(), best = &f;
                    std::optional<Eigen::Vector3d> outward = best ? supportNormal(*best, m.vertices, tol) : std::nullopt;
                    if (best && !outward) {
                        warnings.push_back("part " + q(p.id) + ": its print face " + q(layer->printFace) +
                                           " is not one it can stand on (part of it is beyond that plane): printed on it anyway, "
                                           "supports needed");
                        outward = n.dot(best->n) > 0 ? best->n : Eigen::Vector3d(-best->n);
                    }
                    down = outward ? *outward : n;
                    m.face = layer->printFace;
                } else {
                    warnings.push_back("part " + q(p.id) + ": its print face " + q(layer->printFace) +
                                       " does not find one planar face; turned onto its largest planar face instead");
                }
            } catch (const std::exception& e) {
                warnings.push_back("part " + q(p.id) + ": its print face " + q(layer->printFace) + " failed (" + e.what() +
                                   "); turned onto its largest planar face instead");
            }
        }
        if (!down) {
            const Planar* best = nullptr;
            Eigen::Vector3d bestN;
            for (auto& f : faces) {
                auto n = supportNormal(f, m.vertices, tol);
                if (n && (!best || f.area > best->area * 1.0001 || (f.area > best->area * 0.9999 && n->z() < bestN.z()))) {
                    best = &f;
                    bestN = *n;
                }
            }
            if (best) {
                down = bestN;
                m.face = "largest planar face";
            } else {
                down = -Eigen::Vector3d::UnitZ();
                m.face = "as modelled";
                warnings.push_back("part " + q(p.id) + " has no planar face to stand on: left as modelled (supports needed)");
            }
        }
        const auto R = restOn({down->x(), down->y(), down->z()}, m.vertices);
        double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
        for (auto& v : m.vertices) {
            const std::array<float, 3> p0 = v;
            for (int i = 0; i < 3; ++i) v[size_t(i)] = float(R[size_t(i * 3)] * p0[0] + R[size_t(i * 3 + 1)] * p0[1] + R[size_t(i * 3 + 2)] * p0[2]);
            for (int i = 0; i < 3; ++i) lo[i] = std::min(lo[i], double(v[size_t(i)])), hi[i] = std::max(hi[i], double(v[size_t(i)]));
        }
        const double cx = (lo[0] + hi[0]) / 2, cy = (lo[1] + hi[1]) / 2;
        for (auto& v : m.vertices) v = {float(v[0] - cx), float(v[1] - cy), float(v[2] - lo[2])};
        m.size = {hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]};
        return &meshes.emplace(p.id, std::move(m)).first->second;
    };

    const QString dir = QString::fromStdString(directory.empty() ? defaultExportDirectory(project, root) : directory);
    if (!QDir().mkpath(dir)) {
        r.text = "Could not make the directory " + q(dir.toStdString()) + ".";
        return r;
    }
    auto wrapper = Lib3MF::CWrapper::loadLibrary();
    std::vector<std::string> lines;
    for (const PlanGroup* g : groups) {
        auto model = wrapper->CreateModel();
        model->SetUnit(Lib3MF::eModelUnit::MilliMeter);
        model->GetMetaDataGroup()->AddMetaData("", "Application", "RobotCAD", "xs:string", false);
        model->GetMetaDataGroup()->AddMetaData("", "Title", root + " - " + g->name, "xs:string", false);
        auto materials = model->AddBaseMaterialGroup();
        std::map<std::string, Lib3MF_uint32> materialIds;
        std::vector<Lib3MF::PMeshObject> objects;
        std::vector<Item> items;
        int copies = 0;
        for (auto& e : g->entries) {
            const Part* part = nullptr;
            for (auto& p : data.snapshot->parts)
                if (p.id == e.part) part = &p;
            if (!part) {
                warnings.push_back("group " + q(g->name) + ": part " + q(e.part) + " is no longer in the bill of materials: left out");
                continue;
            }
            if (e.count <= 0) continue;
            const PrintMesh* m = meshOf(*part);
            if (!m) continue;
            std::vector<Lib3MF::sPosition> vs(m->vertices.size());
            for (size_t i = 0; i < vs.size(); ++i) vs[i] = {{m->vertices[i][0], m->vertices[i][1], m->vertices[i][2]}};
            std::vector<Lib3MF::sTriangle> ts(m->triangles.size());
            for (size_t i = 0; i < ts.size(); ++i) ts[i] = {{m->triangles[i][0], m->triangles[i][1], m->triangles[i][2]}};
            auto obj = model->AddMeshObject();
            obj->SetName(part->id);
            obj->SetGeometry(vs, ts);
            if (!part->material.empty()) {
                auto it = materialIds.find(part->material);
                if (it == materialIds.end()) {
                    QColor c(QString::fromStdString(part->colour.empty() ? "#B0B0B0" : part->colour));
                    if (const Material* mat = project.material(part->material)) c = QColor(QString::fromStdString(mat->colour));
                    it = materialIds.emplace(part->material, materials->AddMaterial(part->material, wrapper->RGBAToColor(
                                                                                        Lib3MF_uint8(c.red()), Lib3MF_uint8(c.green()),
                                                                                        Lib3MF_uint8(c.blue()), 255))).first;
                }
                obj->SetObjectLevelProperty(materials->GetResourceID(), it->second);
            }
            obj->GetMetaDataGroup()->AddMetaData("http://robotcad.dev/3mf/2026", "part", part->id, "xs:string", false);
            objects.push_back(obj);
            for (int i = 0; i < e.count; ++i) items.push_back({objects.size() - 1, m->size[0], m->size[1]});
            copies += e.count;
        }
        if (objects.empty()) {
            lines.push_back("group " + q(g->name) + ": nothing to print, no file written");
            continue;
        }
        // A grid on the bed: rows from the front left, the deepest parts first; beyond the bed's depth it goes
        // on (the slicer's Arrange spreads them, or the group is split).
        std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.d > b.d; });
        const double gap = 6, margin = 5, bedW = data.plan.bed[0], bedD = data.plan.bed[1];
        double x = margin, y = margin, rowD = 0, maxY = 0;
        for (auto& it : items) {
            if (x > margin && x + it.w > bedW - margin) {
                x = margin;
                y += rowD + gap;
                rowD = 0;
            }
            Lib3MF::sTransform t{};
            t.m_Fields[0][0] = t.m_Fields[1][1] = t.m_Fields[2][2] = 1;
            t.m_Fields[3][0] = Lib3MF_single(x + it.w / 2);
            t.m_Fields[3][1] = Lib3MF_single(y + it.d / 2);
            model->AddBuildItem(objects[it.object].get(), t);
            x += it.w + gap;
            rowD = std::max(rowD, it.d);
            maxY = std::max(maxY, y + it.d);
        }
        // The template's settings: printer, filament, print (PrusaSlicer reads them with "open as project").
        std::string templateNote;
        if (!g->templateFile.empty()) {
            QString t = QString::fromStdString(g->templateFile);
            if (QFileInfo(t).isRelative() && !project.root.empty()) t = QDir(QString::fromStdString(project.root)).filePath(t);
            std::string config;
            if (readZipEntry(t.toStdString(), "Metadata/Slic3r_PE.config", config)) {
                auto att = model->AddAttachment("/Metadata/Slic3r_PE.config", "http://schemas.slic3r.org/3mf/2017/06/config");
                att->ReadFromBuffer(Lib3MF::CInputVector<Lib3MF_uint8>(reinterpret_cast<const Lib3MF_uint8*>(config.data()), config.size()));
                templateNote = ", settings from " + q(g->templateFile);
            } else {
                warnings.push_back("group " + q(g->name) + ": its template " + q(t.toStdString()) +
                                   " is not a PrusaSlicer project 3MF (no Metadata/Slic3r_PE.config): PrusaSlicer's current settings apply");
            }
        }
        QString name = QString::fromStdString(g->name);
        for (QChar& ch : name)
            if (!ch.isLetterOrNumber() && ch != '-' && ch != '_' && ch != ' ') ch = '_';
        const QString file = QDir(dir).filePath(name + ".3mf");
        try {
            model->QueryWriter("3mf")->WriteToFile(file.toStdString());
        } catch (const std::exception& e) {
            r.text = "Could not write " + q(file.toStdString()) + ": " + e.what();
            return r;
        }
        r.files.push_back(file.toStdString());
        std::string line = "group " + q(g->name) + ": " + file.toStdString() + " (" + std::to_string(objects.size()) +
                           (objects.size() == 1 ? " part, " : " parts, ") + std::to_string(copies) +
                           (copies == 1 ? " copy" : " copies") + templateNote + ")";
        if (maxY > bedD - margin) line += "; more than one bed's depth: use the slicer's Arrange (A), or split the group";
        lines.push_back(line);
    }
    r.ok = !r.files.empty();
    std::string text = r.ok ? "Exported " + std::to_string(r.files.size()) + (r.files.size() == 1 ? " file" : " files") + " (3MF, mm):\n"
                            : "Nothing exported:\n";
    for (auto& l : lines) text += "- " + l + "\n";
    std::string turned;
    for (auto& [id, m] : meshes) turned += (turned.empty() ? "" : ", ") + id + " on " + m.face;
    if (!turned.empty()) text += "Each part lies on its print face: " + turned + ".\n";
    for (auto& w : warnings) text += "warning: " + w + "\n";
    if (r.ok)
        text += "In PrusaSlicer, open the file and choose \"Open as project\" (\"Open as models only\" drops the template's "
                "printer, filament and print settings); a file without a template may make it ask whether the objects are "
                "one multi-part object: answer No. Writing files is not an edit: nothing to undo or save.";
    r.text = text;
    return r;
}

} // namespace rc::bom
