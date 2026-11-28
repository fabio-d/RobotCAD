#include "api/PrintExport.h"

#include "eval/ComponentSystem.h"
#include "geom/Build.h"
#include "geom/Congruence.h"
#include "slicer/Slicer.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <gp_Trsf.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>

#include <QDir>
#include <QColor>
#include <QFile>
#include <QFileInfo>
#include <QXmlStreamReader>
#include <QXmlStreamWriter>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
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




// ---------------------------------------------------------------------------------------------------------------
// The product built at home, and which way down each part goes (shared by the 3MF and laser exports).
struct ProductAtHome {
    const Project& project;
    std::optional<eval::ComponentSystem> cs;
    geom::BuildResult built;
    geom::HomeFrames frames;
    std::map<std::string, std::optional<geom::BuildResult>> ownBuilds;   // a Component alone, for its print face
    std::vector<std::string> warnings;
    std::string error;

    ProductAtHome(const Project& p, const Component& rootC, const std::string& root) : project(p) {
        cs.emplace(p, rootC, p.resolvedFor(root));
        if (!cs->solve().converged) {
            error = "The product " + q(root) + " does not solve: check_design shows why.";
            return;
        }
        built = geom::build(p, *cs);
        for (auto& pr : built.problems)
            if (pr.severity == Severity::Error) {
                error = "The product does not build: " + pr.message;
                return;
            }
        frames = geom::homeFrames(built, *cs);
    }

    // A copy's body as built in the product (nullptr when it is not there).
    const geom::Body* copyBody(const Part& p, const std::string& inst) const {
        for (auto& b : built.bodies)
            if (!b.construction && !b.reference && b.route.empty() && b.shape && b.instance == inst && b.layer == p.layer &&
                b.name == p.body && !b.mesh.empty())
                return &b;
        return nullptr;
    }

    // The first copy's body as built in the product.
    const geom::Body* bodyOf(const Part& p) {
        const std::string inst = p.copies.empty() ? "" : p.copies.front();
        if (const geom::Body* b = copyBody(p, inst)) return b;
        for (auto& b : built.bodies)
            if (!b.construction && !b.reference && b.route.empty() && b.shape && b.instance == inst && b.name == p.body && !b.mesh.empty()) return &b;
        warnings.push_back("part " + q(p.id) + " was not found in the product as built now: left out");
        return nullptr;
    }

    // Which way down (an outward normal, world): the layer's print face, else the largest planar face it can
    // stand on. `face` says which; `verb` is for the messages ("printed", "cut").
    Eigen::Vector3d downOf(const Part& p, const geom::Body& body, const std::vector<std::array<float, 3>>& vertices,
                           std::string& face, const std::string& verb) {
        const std::string inst = p.copies.empty() ? "" : p.copies.front();
        const std::vector<Planar> faces = planarFaces(*body.shape);
        double size = 0;
        for (int k = 0; k < 3; ++k) size = std::max(size, body.bboxMax[k] - body.bboxMin[k]);
        const double tol = 0.02 + 1e-5 * size;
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
                    std::optional<Eigen::Vector3d> outward = best ? supportNormal(*best, vertices, tol) : std::nullopt;
                    if (best && !outward) {
                        warnings.push_back("part " + q(p.id) + ": its print face " + q(layer->printFace) +
                                           " is not one it can stand on (part of it is beyond that plane): " + verb +
                                           " on it anyway" + (verb == "printed" ? ", supports needed" : ""));
                        outward = n.dot(best->n) > 0 ? best->n : Eigen::Vector3d(-best->n);
                    }
                    face = layer->printFace;
                    return outward ? *outward : n;
                }
                warnings.push_back("part " + q(p.id) + ": its print face " + q(layer->printFace) +
                                   " does not find one planar face; its largest planar face is used instead");
            } catch (const std::exception& e) {
                warnings.push_back("part " + q(p.id) + ": its print face " + q(layer->printFace) + " failed (" + e.what() +
                                   "); its largest planar face is used instead");
            }
        }
        const Planar* best = nullptr;
        Eigen::Vector3d bestN;
        for (auto& f : faces) {
            auto n = supportNormal(f, vertices, tol);
            if (n && (!best || f.area > best->area * 1.0001 || (f.area > best->area * 0.9999 && n->z() < bestN.z()))) {
                best = &f;
                bestN = *n;
            }
        }
        if (best) {
            face = "largest planar face";
            return bestN;
        }
        face = "as modelled";
        warnings.push_back("part " + q(p.id) + " has no planar face to lie on: left as modelled" +
                           (verb == "printed" ? " (supports needed)" : ""));
        return -Eigen::Vector3d::UnitZ();
    }
};

// A part's printable mesh: its first copy's body as built in the product, turned onto its print face, centred
// in x and y and resting on z = 0; with how it was turned (for mapping the slicer's toolpaths back).
std::optional<PrintMesh> printMeshOf(ProductAtHome& home, const Part& p) {
    const geom::Body* body = home.bodyOf(p);
    if (!body) return std::nullopt;
    PrintMesh m = weldMesh(body->mesh.positions, body->mesh.indices);
    const Eigen::Vector3d down = home.downOf(p, *body, m.vertices, m.face, "printed");
    const auto R = restOn({down.x(), down.y(), down.z()}, m.vertices);
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    for (auto& v : m.vertices) {
        const std::array<float, 3> p0 = v;
        for (int i = 0; i < 3; ++i) v[size_t(i)] = float(R[size_t(i * 3)] * p0[0] + R[size_t(i * 3 + 1)] * p0[1] + R[size_t(i * 3 + 2)] * p0[2]);
        for (int i = 0; i < 3; ++i) lo[i] = std::min(lo[i], double(v[size_t(i)])), hi[i] = std::max(hi[i], double(v[size_t(i)]));
    }
    const double cx = (lo[0] + hi[0]) / 2, cy = (lo[1] + hi[1]) / 2;
    for (auto& v : m.vertices) v = {float(v[0] - cx), float(v[1] - cy), float(v[2] - lo[2])};
    m.size = {hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]};
    m.rotation = R;
    m.offset = {cx, cy, lo[2]};
    m.down = {down.x(), down.y(), down.z()};
    // Its frame: where the first copy's instance is in the product at home (the part's own frame is its Component's).
    geom::HomeFrames::Frame fr;
    if (auto it = home.frames.frames.find(body->instance); it != home.frames.frames.end()) fr = it->second;
    for (int i = 0; i < 3; ++i) {
        m.instanceT[size_t(i)] = fr.t[i];
        for (int j = 0; j < 3; ++j) m.instanceR[size_t(i * 3 + j)] = fr.R(i, j);
    }
    // The area it stands on: the triangles lying on the bed.
    for (auto& t : m.triangles) {
        const auto& a = m.vertices[t[0]];
        const auto& b = m.vertices[t[1]];
        const auto& c = m.vertices[t[2]];
        if (a[2] < 0.01f && b[2] < 0.01f && c[2] < 0.01f)
            m.contactArea += std::abs((double(b[0]) - a[0]) * (double(c[1]) - a[1]) - (double(c[0]) - a[0]) * (double(b[1]) - a[1])) / 2;
    }
    return m;
}

std::string printPlanDirectory(const Project& project, const std::string& root) {
    QString rel = QString::fromStdString(root);
    rel.replace("::", "/");
    return QDir(QString::fromStdString(project.root)).filePath(QString::fromStdString(kPrintPlanFolder) + "/" + rel).toStdString();
}

std::string groupFile(const Project& project, const std::string& root, const std::string& group, const std::string& extension) {
    return QDir(QString::fromStdString(printPlanDirectory(project, root))).filePath(QString::fromStdString(group + "." + extension)).toStdString();
}

std::string defaultExportDirectory(const Project& project, const std::string& root) {
    const QString base = project.root.empty() ? QDir::currentPath() : QString::fromStdString(project.root);
    return QDir(base).filePath("exports/" + QString::fromStdString(leafOf(root))).toStdString();
}

PrintExportResult exportPrintGroups(const Project& project, const RootData& data, const std::string& root,
                                    const ExportOptions& opt) {
    PrintExportResult r;
    const std::string& group = opt.group;
    if (project.root.empty()) {
        r.text = "The project has no directory yet: save it first (print groups go to its print_plan/ folder).";
        return r;
    }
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
    const slicer::Slicer& sl = slicer::current();
    // The template for files written anew: the one asked for, else the user's default (Preferences).
    std::string templateFile, templateName;
    if (!opt.templateName.empty()) {
        for (auto& t : slicer::templates(sl.id()))
            if (t.name == opt.templateName) templateFile = t.file, templateName = t.name;
        if (templateFile.empty()) {
            std::string list;
            for (auto& t : slicer::templates(sl.id())) list += (list.empty() ? "" : ", ") + q(t.name);
            r.text = "There is no " + sl.name() + " template " + q(opt.templateName) + " (Edit > Preferences). " +
                     (list.empty() ? "There are no templates yet." : "Templates: " + list + ".");
            return r;
        }
    } else if (auto t = slicer::defaultTemplate(sl.id())) {
        templateFile = t->file, templateName = t->name;
    }

    // The product at home, and where each instance is.
    ProductAtHome home(project, *rootC, root);
    if (!home.error.empty()) {
        r.text = home.error;
        return r;
    }
    std::vector<std::string>& warnings = home.warnings;

    // One printable mesh per part (the first copy's body as built in the product).
    std::map<std::string, PrintMesh> meshes;
    auto meshOf = [&](const Part& p) -> const PrintMesh* {
        if (auto it = meshes.find(p.id); it != meshes.end()) return &it->second;
        auto m = printMeshOf(home, p);
        if (!m) return nullptr;
        return &meshes.emplace(p.id, std::move(*m)).first->second;
    };

    const QString dir = QString::fromStdString(opt.directory.empty() ? printPlanDirectory(project, root) : opt.directory);
    if (!opt.dryRun && !QDir().mkpath(dir)) {
        r.text = "Could not make the directory " + q(dir.toStdString()) + ".";
        return r;
    }
    std::vector<std::string> lines;
    std::set<std::string> ourIds;
    for (auto& p : data.snapshot->parts) ourIds.insert(p.id);
    int written = 0;
    for (const PlanGroup* g : groups) {
        GroupExport ge;
        ge.group = g->name;
        ge.file = opt.directory.empty() ? groupFile(project, root, g->name, sl.projectExtension())
                                        : QDir(dir).filePath(QString::fromStdString(g->name + "." + sl.projectExtension())).toStdString();
        slicer::ProjectRequest req;
        req.file = ge.file;
        req.title = root + " - " + g->name;
        req.ownIds = ourIds;
        req.aliases = data.aliases;
        req.bed = data.plan.bed;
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
            std::string colour = part->colour;
            if (const Material* mat = project.material(part->material)) colour = mat->colour;
            req.parts.push_back({part->id, part->material, colour, m, e.count});
        }
        const bool exists = QFileInfo::exists(QString::fromStdString(ge.file));
        if (exists && !opt.reset) {
            // [PLAN-7] Updated in place, keeping the user's work in the slicer.
            ge.result = sl.updateProject(req, opt.dryRun);
            if (!ge.result.ok)
                lines.push_back("group " + q(g->name) + ": " + ge.file + " could not be updated (" + ge.result.error +
                                "); left as it was. reset: true writes it anew from a template (the changes made in " +
                                sl.name() + " are lost)");
            else
                lines.push_back("group " + q(g->name) + ": " + ge.file + ": " + ge.result.line);
        } else if (opt.dryRun) {
            ge.result.ok = ge.result.changed = true;
            ge.result.line = exists ? "would be written anew" : "not exported yet";
            lines.push_back("group " + q(g->name) + ": " + ge.result.line);
        } else {
            req.templateFile = templateFile;
            // A reset: the old file goes to the trash (it may hold the user's work).
            if (exists && !QFile::moveToTrash(QString::fromStdString(ge.file)) && !QFile::remove(QString::fromStdString(ge.file))) {
                lines.push_back("group " + q(g->name) + ": " + ge.file + " could not be replaced (cannot move it to the trash)");
                r.groups.push_back(std::move(ge));
                continue;
            }
            if (templateFile.empty())
                warnings.push_back("group " + q(g->name) + ": there is no " + sl.name() +
                                   " template (Edit > Preferences): the slicer's current settings apply");
            ge.result = sl.newProject(req);
            if (ge.result.ok)
                lines.push_back("group " + q(g->name) + ": " + ge.file + (exists ? " (reset, the old file is in the trash)" : "") +
                                ": " + ge.result.line);
            else
                lines.push_back("group " + q(g->name) + ": " + ge.file + ": " + ge.result.error);
        }
        for (auto& w : ge.result.warnings) warnings.push_back("group " + q(g->name) + ": " + w);
        if (ge.result.ok && ge.result.changed && !opt.dryRun) {
            r.files.push_back(ge.file);
            ++written;
        }
        r.groups.push_back(std::move(ge));
    }
    bool anyOk = false;
    for (auto& ge : r.groups) anyOk |= ge.result.ok;
    r.ok = anyOk;
    std::string text = opt.dryRun ? "Checked " + std::to_string(r.groups.size()) + (r.groups.size() == 1 ? " group" : " groups") + ":\n"
                       : r.ok    ? "Exported to " + dir.toStdString() + " (" + std::to_string(written) + (written == 1 ? " file" : " files") +
                                    " written; 3MF, mm):\n"
                                 : "Nothing exported:\n";
    for (auto& l : lines) text += "- " + l + "\n";
    std::string turned;
    for (auto& [id, m] : meshes) turned += (turned.empty() ? "" : ", ") + id + " on " + m.face;
    if (!turned.empty() && !opt.dryRun) text += "Each part lies on its print face: " + turned + ".\n";
    for (auto& w : warnings) text += "warning: " + w + "\n";
    if (r.ok && !opt.dryRun)
        text += "In " + sl.name() + ", open the file and choose \"Open as project\" (\"Open as models only\" drops the template's "
                "printer, filament and print settings); a file without a template may make it ask whether the objects are "
                "one multi-part object: answer No. Save it there: the next export updates it in place. Writing files is not "
                "an edit: nothing to undo or save.";
    r.text = text;
    return r;
}


// ---------------------------------------------------------------------------------------------------------------
// [PLAN-12] As printed: the slicer's toolpaths mapped back onto the parts.

namespace {
// Congruent; when that cannot tell (round, or meshed differently), the volumes decide.
bool sameSolid(const geom::SolidMesh& a, const geom::ShapeFrame& fa, const geom::SolidMesh& b, const geom::ShapeFrame& fb) {
    if (auto r = geom::congruent(a, fa, b, fb)) return *r;
    return fa.ok && fb.ok && std::abs(fa.volume - fb.volume) <= 1e-3 * std::max(fa.volume, fb.volume);
}
} // namespace

bool slicedShape(const PrintedPart& pp, const geom::Mesh& body) {
    if (!pp.slicedMesh) return false;
    const geom::SolidMesh m = geom::solidMesh(body);
    return sameSolid(m, geom::shapeFrame(m), *pp.slicedMesh, pp.slicedFrame);
}

AsPrinted asPrinted(const Project& project, const RootData& data, const std::string& root) {
    AsPrinted out;
    const Component* rootC = project.component(root);
    if (project.root.empty() || !data.snapshot || !rootC) return out;
    const slicer::Slicer& sl = slicer::current();
    struct Group {
        std::string name;
        slicer::ProjectContents project;
        std::vector<std::optional<slicer::Toolpaths>> beds;   // [SLC-14] per bed, in that bed's own coordinates
        std::vector<bool> stale;                              // per bed: its G-code is older than the 3MF
    };
    std::vector<Group> groups;
    for (auto& g : data.plan.groups) {
        const std::string gcode = groupFile(project, root, g.name, sl.outputExtension());
        const std::string file = groupFile(project, root, g.name, sl.projectExtension());
        if (!QFileInfo::exists(QString::fromStdString(gcode))) continue;
        std::string why;
        auto pc = sl.readProject(file, why);
        if (!pc) {
            auto tp = sl.readToolpaths(gcode, why);
            if (!tp) {
                out.notes.push_back("group " + q(g.name) + ": its G-code cannot be read: " + why);
                continue;
            }
            out.notes.push_back("group " + q(g.name) + ": its 3MF cannot be read (" + why + "): its toolpaths are shown on the bed only");
            out.beds[g.name] = std::move(*tp);
            continue;
        }
        Group gr;
        gr.name = g.name;
        gr.beds.resize(size_t(pc->beds));
        gr.stale.resize(size_t(pc->beds));
        slicer::Toolpaths& merged = out.beds[g.name];   // all beds, in the first bed's coordinates (as in the 3MF)
        slicer::OutputSummary total;
        bool anySummary = false;
        for (int bed = 0; bed < pc->beds; ++bed) {
            const std::string bedGcode = slicer::bedOutputFile(gcode, bed);
            const std::string bedName = pc->beds > 1 ? "group " + q(g.name) + " bed " + std::to_string(bed + 1) : "group " + q(g.name);
            if (!QFileInfo::exists(QString::fromStdString(bedGcode))) {
                out.notes.push_back(bedName + ": not sliced (" + bedGcode + " is missing): slice the group again");
                continue;
            }
            auto tp = sl.readToolpaths(bedGcode, why);
            if (!tp) {
                out.notes.push_back(bedName + ": its G-code cannot be read: " + why);
                continue;
            }
            if (auto sum = sl.readSummary(bedGcode)) {
                if (sum->grams) total.grams = total.grams.value_or(0) + *sum->grams;
                if (sum->millimetres) total.millimetres = total.millimetres.value_or(0) + *sum->millimetres;
                if (!sum->time.empty()) total.time += (total.time.empty() ? "" : " + ") + sum->time;
                anySummary = true;
            }
            const std::array<double, 2> off = bed < int(pc->bedOffsets.size()) ? pc->bedOffsets[size_t(bed)] : std::array<double, 2>{0, 0};
            if (tp->objects.empty()) {
                // No object labels in the G-code (the template's "label objects" is off): each piece goes to the copy whose
                // footprint on the bed holds it (copies must not overlap on the bed anyway).
                std::map<size_t, int> copies;
                struct Box {
                    double lo[2], hi[2];
                };
                std::vector<Box> boxes;
                for (auto& it : pc->items) {
                    if (it.bed != bed) continue;
                    const auto& o = pc->objects[it.object];
                    const auto& t = it.transform;
                    Box bx{{1e300, 1e300}, {-1e300, -1e300}};
                    for (auto& v : o.vertices) {
                        const double x = v[0] * t[0] + v[1] * t[3] + v[2] * t[6] + t[9] - off[0], y = v[0] * t[1] + v[1] * t[4] + v[2] * t[7] + t[10] - off[1];
                        bx.lo[0] = std::min(bx.lo[0], x - 1), bx.lo[1] = std::min(bx.lo[1], y - 1);
                        bx.hi[0] = std::max(bx.hi[0], x + 1), bx.hi[1] = std::max(bx.hi[1], y + 1);
                    }
                    boxes.push_back(bx);
                    tp->objects.push_back({o.name, copies[it.object]++});
                }
                for (auto& sg : tp->segments) {
                    if (sg.feature == slicer::Feature::Skirt || sg.feature == slicer::Feature::WipeTower) continue;
                    const double mx = (sg.a[0] + sg.b[0]) / 2, my = (sg.a[1] + sg.b[1]) / 2;
                    for (size_t i = 0; i < boxes.size(); ++i)
                        if (mx >= boxes[i].lo[0] && mx <= boxes[i].hi[0] && my >= boxes[i].lo[1] && my <= boxes[i].hi[1]) {
                            sg.object = int(i);
                            break;
                        }
                }
            }
            // A part (or the user's own object) on this bed that the G-code has nothing for: not printable, off the
            // bed, or sliced before it was added. Said, never just drawn as modelled.
            {
                std::set<std::string> printed, said;
                std::vector<size_t> count(tp->objects.size(), 0);
                for (auto& sg : tp->segments)
                    if (sg.object >= 0 && size_t(sg.object) < count.size()) ++count[size_t(sg.object)];
                for (size_t i = 0; i < tp->objects.size(); ++i)
                    if (count[i]) printed.insert(tp->objects[i].name);
                for (auto& it : pc->items) {
                    const std::string& name = pc->objects[it.object].name;
                    if (it.bed != bed || printed.count(name) || !said.insert(name).second) continue;
                    out.notes.push_back(name + " is in " + q(g.name) + "'s 3MF" + (pc->beds > 1 ? " (bed " + std::to_string(bed + 1) + ")" : "") +
                                        " but no G-code was generated");
                }
            }
            // Into the merged toolpaths, moved to where the bed is.
            const int objectBase = int(merged.objects.size());
            merged.objects.insert(merged.objects.end(), tp->objects.begin(), tp->objects.end());
            for (auto sg : tp->segments) {
                sg.a[0] += float(off[0]), sg.b[0] += float(off[0]), sg.a[1] += float(off[1]), sg.b[1] += float(off[1]);
                if (sg.object >= 0) sg.object += objectBase;
                merged.segments.push_back(sg);
            }
            merged.filamentDiameter = tp->filamentDiameter, merged.filamentDensity = tp->filamentDensity;
            gr.stale[size_t(bed)] = QFileInfo(QString::fromStdString(bedGcode)).lastModified() < QFileInfo(QString::fromStdString(file)).lastModified();
            gr.beds[size_t(bed)] = std::move(*tp);
        }
        if (anySummary) out.summaries[g.name] = total;
        gr.project = std::move(*pc);
        groups.push_back(std::move(gr));
    }
    if (groups.empty()) return out;
    ProductAtHome home(project, *rootC, root);
    if (!home.error.empty()) {
        out.notes.push_back(home.error + " The toolpaths are shown on the beds only.");
        return out;
    }
    // Where each labelled copy's plastic is on its bed (x, y), by bed.
    struct Box {
        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
        bool any = false;
    };
    std::map<const slicer::Toolpaths*, std::vector<Box>> boxCache;
    auto toolpathBoxes = [&](const slicer::Toolpaths& tp) -> const std::vector<Box>& {
        auto [it, fresh] = boxCache.try_emplace(&tp);
        if (fresh) {
            it->second.resize(tp.objects.size());
            for (auto& sg : tp.segments) {
                if (sg.object < 0 || size_t(sg.object) >= tp.objects.size()) continue;
                Box& b = it->second[size_t(sg.object)];
                for (const float* pt : {sg.a, sg.b})
                    for (int i = 0; i < 2; ++i) b.lo[i] = std::min(b.lo[i], double(pt[i])), b.hi[i] = std::max(b.hi[i], double(pt[i]));
                b.any = true;
            }
        }
        return it->second;
    };
    for (auto& p : data.snapshot->parts) {
        if (!isPrinted(p)) continue;
        // The first group and bed, and the first copy there, that print this part.
        std::vector<std::pair<const Group*, int>> bedRefs;
        for (auto& g : groups)
            for (int bed = 0; bed < int(g.beds.size()); ++bed)
                if (g.beds[size_t(bed)]) bedRefs.push_back({&g, bed});
        for (auto& [gp, bed] : bedRefs) {
            const Group& g = *gp;
            const slicer::Toolpaths& tp = *g.beds[size_t(bed)];
            // Its object: named by its id, or by an older id it was renamed from (the file follows at its next export).
            auto named = [&](const std::string& name) {
                if (name == p.id) return true;
                auto a = data.aliases.find(name);
                return a != data.aliases.end() && a->second == p.id;
            };
            const slicer::ProjectItem* item = nullptr;
            const slicer::ProjectObject* obj = nullptr;
            for (auto& it : g.project.items)
                if (it.bed == bed && named(g.project.objects[it.object].name)) {
                    item = &it;
                    obj = &g.project.objects[it.object];
                    break;
                }
            if (!item || obj->vertices.empty()) continue;
            // Its toolpaths: those of the copy printed where that item is. The G-code numbers copies in the order
            // it prints them, not in the 3MF's order, so the first copy there may be another item [MASS-2].
            int tpObject = -1;
            {
                double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
                for (auto& v : obj->vertices)
                    for (int i = 0; i < 2; ++i) {
                        // bed = obj * M (3MF row vectors), in its bed's own frame
                        const auto& t = item->transform;
                        const double b = t[size_t(i)] * v[0] + t[size_t(3 + i)] * v[1] + t[size_t(6 + i)] * v[2] + t[size_t(9 + i)] - item->bedOffset[size_t(i)];
                        lo[i] = std::min(lo[i], b), hi[i] = std::max(hi[i], b);
                    }
                const double cx = (lo[0] + hi[0]) / 2, cy = (lo[1] + hi[1]) / 2;
                const auto& boxes = toolpathBoxes(tp);
                double best = 1e300;
                for (size_t i = 0; i < tp.objects.size(); ++i) {
                    if (!named(tp.objects[i].name) || !boxes[i].any) continue;
                    const double d = std::hypot((boxes[i].lo[0] + boxes[i].hi[0]) / 2 - cx, (boxes[i].lo[1] + boxes[i].hi[1]) / 2 - cy);
                    if (d < best) best = d, tpObject = int(i);
                }
            }
            if (tpObject < 0) continue;
            auto m = printMeshOf(home, p);
            if (!m) break;
            // [BOM-10] Only what was sliced is shown as printed: the 3MF's object must still be the part as built now
            // (else the design changed since the export), and each copy must still be that shape (else the bill of
            // materials is out of date: e.g. a copy became the mirror image). Refused copies are drawn as modelled.
            const auto sameAs = [](const geom::SolidMesh& a, const geom::SolidMesh& b) {
                return sameSolid(a, geom::shapeFrame(a), b, geom::shapeFrame(b));
            };
            if (!sameAs(geom::SolidMesh{obj->vertices, obj->triangles}, geom::SolidMesh{m->vertices, m->triangles})) {
                out.notes.push_back("part " + q(p.id) + ": not the shape in group " + q(g.name) +
                                    "'s 3MF (the design changed since it was exported): export and slice again; shown as modelled");
                break;
            }
            std::vector<std::string> shown;
            auto firstMesh = std::make_shared<geom::SolidMesh>(geom::solidMesh(home.bodyOf(p)->mesh));
            {
                const geom::Body* first = home.bodyOf(p);
                for (auto& c : p.copies) {
                    const geom::Body* b = c == p.copies.front() ? first : home.copyBody(p, c);
                    if (b && (b == first || (b->mirrored == first->mirrored && sameAs(*firstMesh, geom::solidMesh(b->mesh)))))
                        shown.push_back(c);
                    else
                        out.notes.push_back("part " + q(p.id) + ": the copy " + q(c) + " is not the shape that was sliced " +
                                            "(the bill of materials is out of date: update_bom, then export and slice again); shown as modelled");
                }
            }
            // bed -> object: the item's transform inverted (3MF: row vectors, bed = obj * M).
            const auto& t = item->transform;
            Eigen::Matrix3d A;
            A << t[0], t[3], t[6], t[1], t[4], t[7], t[2], t[5], t[8];
            const Eigen::Vector3d T(t[9] - item->bedOffset[0], t[10] - item->bedOffset[1], t[11]);   // in its bed's own frame
            // object -> our rest frame: the printed volume's box (the slicer recentres objects).
            double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
            for (auto& tr : obj->triangles)
                for (unsigned k : tr)
                    for (int i = 0; i < 3; ++i)
                        lo[i] = std::min(lo[i], double(obj->vertices[k][size_t(i)])), hi[i] = std::max(hi[i], double(obj->vertices[k][size_t(i)]));
            const Eigen::Vector3d cObj((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]);
            Eigen::Matrix3d R, Ri;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) R(i, j) = m->rotation[size_t(i * 3 + j)], Ri(i, j) = m->instanceR[size_t(i * 3 + j)];
            const Eigen::Vector3d off(m->offset[0], m->offset[1], m->offset[2]), Ti(m->instanceT[0], m->instanceT[1], m->instanceT[2]);
            const Eigen::Matrix3d Ainv = A.inverse();
            auto toLocal = [&](const float* b) {
                const Eigen::Vector3d obj3 = Ainv * (Eigen::Vector3d(b[0], b[1], b[2]) - T);
                const Eigen::Vector3d homeP = R.transpose() * (obj3 - cObj + off);
                return Eigen::Vector3d(Ri.transpose() * (homeP - Ti));
            };
            PrintedPart pp;
            pp.part = p.id;
            pp.group = g.name;
            pp.bed = bed;
            pp.beds = int(g.beds.size());
            pp.stale = g.stale[size_t(bed)];
            pp.copies = std::move(shown);
            pp.slicedFrame = geom::shapeFrame(*firstMesh);
            pp.slicedMesh = std::move(firstMesh);
            const Eigen::Vector3d up = (Ri.transpose() * (R.transpose() * (Ainv * Eigen::Vector3d::UnitZ()))).normalized();
            pp.up = {up.x(), up.y(), up.z()};
            for (auto& sgm : tp.segments) {
                if (sgm.object != tpObject) continue;
                slicer::Segment l = sgm;
                const Eigen::Vector3d a = toLocal(sgm.a), b = toLocal(sgm.b);
                for (int i = 0; i < 3; ++i) l.a[i] = float(a[i]), l.b[i] = float(b[i]);
                l.object = -1;
                pp.height = std::max(pp.height, double(std::max(sgm.a[2], sgm.b[2])));
                const bool support = sgm.feature == slicer::Feature::Support || sgm.feature == slicer::Feature::SupportInterface;
                (support ? pp.supportMm : pp.filamentMm) += sgm.e;
                pp.segments.push_back(l);
                pp.bedZ.push_back(std::max(sgm.a[2], sgm.b[2]));
            }
            pp.grams = tp.filamentDensity > 0 ? pp.filamentMm * tp.gramsPerMm() : -1;   // the profile may not say
            {   // [MASS-2] where its plastic is: the pieces' middles, weighted by the filament fed (no supports)
                Eigen::Vector3d c = Eigen::Vector3d::Zero();
                double w = 0;
                for (auto& sg : pp.segments) {
                    if (sg.feature == slicer::Feature::Support || sg.feature == slicer::Feature::SupportInterface) continue;
                    c += sg.e * (Eigen::Vector3d(sg.a[0], sg.a[1], sg.a[2]) + Eigen::Vector3d(sg.b[0], sg.b[1], sg.b[2])) / 2;
                    w += sg.e;
                }
                if (w > 0) c /= w;
                pp.centre = {c.x(), c.y(), c.z()};
            }
            out.parts[p.id] = std::move(pp);
            break;
        }
    }
    return out;
}

std::map<std::string, PrintFace> printFaces(const Project& project, const RootData& data, const std::string& root) {
    std::map<std::string, PrintFace> out;
    const Component* rootC = project.component(root);
    if (!data.snapshot || !rootC) return out;
    ProductAtHome home(project, *rootC, root);
    if (!home.error.empty()) return out;
    for (auto& p : data.snapshot->parts) {
        if (!isPrinted(p)) continue;
        auto m = printMeshOf(home, p);
        if (!m) continue;
        Eigen::Matrix3d Ri;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) Ri(i, j) = m->instanceR[size_t(i * 3 + j)];
        const Eigen::Vector3d d = (Ri.transpose() * Eigen::Vector3d(m->down[0], m->down[1], m->down[2])).normalized();
        PrintFace f;
        // The outline of what stands on the bed: edges of one contact triangle only, mapped back.
        {
            Eigen::Matrix3d R;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) R(i, j) = m->rotation[size_t(i * 3 + j)];
            const Eigen::Vector3d off(m->offset[0], m->offset[1], m->offset[2]), Ti(m->instanceT[0], m->instanceT[1], m->instanceT[2]);
            std::map<std::pair<unsigned, unsigned>, int> edges;
            for (auto& t : m->triangles)
                if (m->vertices[t[0]][2] < 0.01f && m->vertices[t[1]][2] < 0.01f && m->vertices[t[2]][2] < 0.01f)
                    for (int k = 0; k < 3; ++k) {
                        const unsigned a = t[size_t(k)], b = t[size_t((k + 1) % 3)];
                        ++edges[{std::min(a, b), std::max(a, b)}];
                    }
            auto local = [&](unsigned v) {
                const Eigen::Vector3d rest(m->vertices[v][0], m->vertices[v][1], m->vertices[v][2]);
                const Eigen::Vector3d p = Ri.transpose() * (R.transpose() * (rest + off) - Ti);
                return std::array<double, 3>{p.x(), p.y(), p.z()};
            };
            for (auto& [e, n] : edges)
                if (n == 1) f.outline.push_back({local(e.first), local(e.second)});
        }
        f.face = m->face;
        f.down = {d.x(), d.y(), d.z()};
        f.area = m->contactArea;
        f.size = m->size;
        out[p.id] = f;
    }
    return out;
}


// ---------------------------------------------------------------------------------------------------------------
// [LASER-1] Laser parts as DXF (R12: LINE, ARC, CIRCLE) and SVG: the outline of the face the part lies on.

namespace {

struct Seg2 {
    enum Kind { Line, Arc, Circle } kind = Line;
    double x1 = 0, y1 = 0, x2 = 0, y2 = 0;   // from, to (traversal order)
    double cx = 0, cy = 0, r = 0;
    bool ccw = true;                         // arcs: counter-clockwise from (x1, y1) to (x2, y2), Z up
};
using Loop = std::vector<Seg2>;

// The loops (outer first) of a planar face lying in z = const, viewed from +Z.
std::vector<Loop> faceLoops(const TopoDS_Face& face) {
    std::vector<Loop> loops;
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    std::vector<TopoDS_Wire> wires{outer};
    for (TopExp_Explorer ex(face, TopAbs_WIRE); ex.More(); ex.Next())
        if (!ex.Current().IsSame(outer)) wires.push_back(TopoDS::Wire(ex.Current()));
    for (auto& w : wires) {
        Loop loop;
        for (BRepTools_WireExplorer we(w, face); we.More(); we.Next()) {
            const TopoDS_Edge& e = we.Current();
            BRepAdaptor_Curve c(e);
            const bool rev = we.Orientation() == TopAbs_REVERSED;
            const double u1 = c.FirstParameter(), u2 = c.LastParameter();
            const gp_Pnt a = c.Value(rev ? u2 : u1), b = c.Value(rev ? u1 : u2);
            Seg2 sg;
            sg.x1 = a.X(), sg.y1 = a.Y(), sg.x2 = b.X(), sg.y2 = b.Y();
            if (c.GetType() == GeomAbs_Line) {
                loop.push_back(sg);
            } else if (c.GetType() == GeomAbs_Circle) {
                const gp_Circ ci = c.Circle();
                sg.cx = ci.Location().X(), sg.cy = ci.Location().Y(), sg.r = ci.Radius();
                sg.ccw = (ci.Axis().Direction().Z() > 0) != rev;
                sg.kind = std::abs(std::abs(u2 - u1) - 2 * M_PI) < 1e-9 ? Seg2::Circle : Seg2::Arc;
                loop.push_back(sg);
            } else {   // anything else: short straight pieces (0.01 mm from the curve)
                GCPnts_TangentialDeflection d(c, u1, u2, 0.1, 0.01);
                std::vector<gp_Pnt> pts;
                for (int i = 1; i <= d.NbPoints(); ++i) pts.push_back(d.Value(i));
                if (rev) std::reverse(pts.begin(), pts.end());
                for (size_t i = 0; i + 1 < pts.size(); ++i) loop.push_back({Seg2::Line, pts[i].X(), pts[i].Y(), pts[i + 1].X(), pts[i + 1].Y()});
            }
        }
        if (!loop.empty()) loops.push_back(std::move(loop));
    }
    return loops;
}

double degrees(double y, double x) {
    double a = std::atan2(y, x) * 180 / M_PI;
    return a < 0 ? a + 360 : a;
}

std::string dxfOf(const std::vector<Loop>& loops, const std::string& comment) {
    std::string o;
    auto g = [&](int code, const std::string& v) { o += std::to_string(code) + "\n" + v + "\n"; };
    auto n = [](double v) { return QString::number(v, 'f', 6).toStdString(); };
    g(999, comment);
    g(0, "SECTION");
    g(2, "HEADER");
    g(9, "$ACADVER");
    g(1, "AC1009");
    g(0, "ENDSEC");
    g(0, "SECTION");
    g(2, "ENTITIES");
    for (auto& loop : loops)
        for (auto& sg : loop) {
            if (sg.kind == Seg2::Line) {
                g(0, "LINE"), g(8, "CUT");
                g(10, n(sg.x1)), g(20, n(sg.y1)), g(30, "0");
                g(11, n(sg.x2)), g(21, n(sg.y2)), g(31, "0");
            } else if (sg.kind == Seg2::Circle) {
                g(0, "CIRCLE"), g(8, "CUT");
                g(10, n(sg.cx)), g(20, n(sg.cy)), g(30, "0"), g(40, n(sg.r));
            } else {   // ARC: counter-clockwise from the start angle to the end angle
                const double a1 = degrees(sg.y1 - sg.cy, sg.x1 - sg.cx), a2 = degrees(sg.y2 - sg.cy, sg.x2 - sg.cx);
                g(0, "ARC"), g(8, "CUT");
                g(10, n(sg.cx)), g(20, n(sg.cy)), g(30, "0"), g(40, n(sg.r));
                g(50, n(sg.ccw ? a1 : a2)), g(51, n(sg.ccw ? a2 : a1));
            }
        }
    g(0, "ENDSEC");
    g(0, "EOF");
    return o;
}

std::string svgOf(const std::vector<Loop>& loops, double w, double h, const std::string& title) {
    auto n = [](double v) { return QString::number(v, 'f', 4).toStdString(); };
    auto Y = [&](double y) { return h - y; };   // SVG's y goes down
    std::string o = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" + n(w) +
                    "mm\" height=\"" + n(h) + "mm\" viewBox=\"0 0 " + n(w) + " " + n(h) + "\">\n<title>" +
                    QString::fromStdString(title).toHtmlEscaped().toStdString() + "</title>\n";
    const std::string style = " fill=\"none\" stroke=\"#FF0000\" stroke-width=\"0.1\"";
    for (auto& loop : loops) {
        if (loop.size() == 1 && loop[0].kind == Seg2::Circle) {
            o += "<circle cx=\"" + n(loop[0].cx) + "\" cy=\"" + n(Y(loop[0].cy)) + "\" r=\"" + n(loop[0].r) + "\"" + style + "/>\n";
            continue;
        }
        std::string d = "M " + n(loop[0].x1) + " " + n(Y(loop[0].y1));
        for (auto& sg : loop) {
            if (sg.kind == Seg2::Line) {
                d += " L " + n(sg.x2) + " " + n(Y(sg.y2));
            } else if (sg.kind == Seg2::Circle) {   // a full circle inside a loop: two halves
                const double mx = 2 * sg.cx - sg.x1, my = 2 * sg.cy - sg.y1;
                const std::string sweep = sg.ccw ? "0" : "1";
                d += " A " + n(sg.r) + " " + n(sg.r) + " 0 0 " + sweep + " " + n(mx) + " " + n(Y(my));
                d += " A " + n(sg.r) + " " + n(sg.r) + " 0 0 " + sweep + " " + n(sg.x2) + " " + n(Y(sg.y2));
            } else {
                double a1 = std::atan2(sg.y1 - sg.cy, sg.x1 - sg.cx), a2 = std::atan2(sg.y2 - sg.cy, sg.x2 - sg.cx);
                double span = sg.ccw ? a2 - a1 : a1 - a2;
                while (span <= 0) span += 2 * M_PI;
                // Flipping y keeps the picture as seen: counter-clockwise stays counter-clockwise on the page, and
                // SVG's sweep flag 1 is clockwise there.
                d += " A " + n(sg.r) + " " + n(sg.r) + " 0 " + (span > M_PI ? "1" : "0") + " " + (sg.ccw ? "0" : "1") + " " +
                     n(sg.x2) + " " + n(Y(sg.y2));
            }
        }
        o += "<path d=\"" + d + " Z\"" + style + "/>\n";
    }
    return o + "</svg>\n";
}

} // namespace

PrintExportResult exportLaser(const Project& project, const RootData& data, const std::string& root,
                              const std::string& directory, const std::string& format) {
    PrintExportResult r;
    if (!data.snapshot) {
        r.text = "There is no bill of materials of " + q(root) + " yet: update_bom(\"" + root + "\") first.";
        return r;
    }
    if (std::string why = staleReason(*data.snapshot, stalenessKeys(project, root)); !why.empty()) {
        r.text = "The bill of materials of " + q(root) + " is out of date (" + why + "): update_bom(\"" + root + "\") first.";
        return r;
    }
    const bool dxf = format.empty() || format == "both" || format == "dxf", svg = format.empty() || format == "both" || format == "svg";
    if (!dxf && !svg) {
        r.text = "format is \"dxf\", \"svg\" or \"both\" (the default), not " + q(format) + ".";
        return r;
    }
    std::vector<const Part*> parts;
    for (auto& p : data.snapshot->parts)
        if (!p.purchased && p.process == "laser") parts.push_back(&p);
    if (parts.empty()) {
        r.text = "The product " + q(root) + " has no laser parts (Components manufactured with manufacturing_process "
                 "\"laser\"; set_supply_method in an edit).";
        return r;
    }
    const Component* rootC = project.component(root);
    if (!rootC) {
        r.text = "There is no Component " + q(root) + ".";
        return r;
    }
    ProductAtHome home(project, *rootC, root);
    if (!home.error.empty()) {
        r.text = home.error;
        return r;
    }
    const QString dir = QString::fromStdString(directory.empty() ? defaultExportDirectory(project, root) + "/laser" : directory);
    if (!QDir().mkpath(dir)) {
        r.text = "Could not make the directory " + q(dir.toStdString()) + ".";
        return r;
    }
    std::vector<std::string> lines;
    for (const Part* p : parts) {
        const geom::Body* body = home.bodyOf(*p);
        if (!body) continue;
        PrintMesh m = weldMesh(body->mesh.positions, body->mesh.indices);
        std::string faceName;
        const Eigen::Vector3d down = home.downOf(*p, *body, m.vertices, faceName, "cut");
        const auto R = restOn({down.x(), down.y(), down.z()}, m.vertices);
        gp_Trsf t;
        t.SetValues(R[0], R[1], R[2], 0, R[3], R[4], R[5], 0, R[6], R[7], R[8], 0);
        TopoDS_Shape lying;
        try {
            lying = BRepBuilderAPI_Transform(*body->shape, t, true).Shape();
        } catch (const Standard_Failure& e) {
            home.warnings.push_back("part " + q(p->id) + " could not be turned onto its face: left out");
            continue;
        }
        Bnd_Box box;
        BRepBndLib::AddOptimal(lying, box, false, false);
        double x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);
        const double tol = 0.02 + 1e-5 * std::max({x1 - x0, y1 - y0, z1 - z0});
        // The bottom face (the sheet's), and what else is flat: a top of the same area, nothing in between.
        TopoDS_Face bottom;
        double bottomArea = 0, topArea = 0;
        bool steps = false;
        for (TopExp_Explorer ex(lying, TopAbs_FACE); ex.More(); ex.Next()) {
            const TopoDS_Face f = TopoDS::Face(ex.Current());
            BRepAdaptor_Surface su(f);
            if (su.GetType() != GeomAbs_Plane) continue;
            if (std::abs(su.Plane().Axis().Direction().Z()) < 0.9999) continue;
            GProp_GProps g;
            BRepGProp::SurfaceProperties(f, g);
            const double z = g.CentreOfMass().Z();
            if (std::abs(z - z0) < tol) {
                if (g.Mass() > bottomArea) bottomArea = g.Mass(), bottom = f;
            } else if (std::abs(z - z1) < tol) {
                topArea += g.Mass();
            } else {
                steps = true;
            }
        }
        if (bottom.IsNull()) {
            home.warnings.push_back("part " + q(p->id) + " has no flat face to cut it from a sheet: left out");
            continue;
        }
        if (steps || std::abs(topArea - bottomArea) > 0.01 * bottomArea)
            home.warnings.push_back("part " + q(p->id) + " is not a plain plate (pockets, steps or bevels): only its outline is cut");
        std::vector<Loop> loops = faceLoops(bottom);
        for (auto& loop : loops)   // the sheet's corner at (0, 0)
            for (auto& sg : loop) {
                sg.x1 -= x0, sg.x2 -= x0, sg.cx -= x0;
                sg.y1 -= y0, sg.y2 -= y0, sg.cy -= y0;
            }
        const double w = x1 - x0, h = y1 - y0, thickness = z1 - z0;
        QString base = QString::fromStdString(p->id);
        for (QChar& ch : base)
            if (!ch.isLetterOrNumber() && ch != '-' && ch != '_' && ch != '.') ch = '_';
        base += QString("_x%1").arg(p->quantity);
        char info[200];
        std::snprintf(info, sizeof info, "%s x%d, %.2f mm thick, %s, %.1f x %.1f mm", p->id.c_str(), p->quantity, thickness,
                      p->material.empty() ? "no material" : p->material.c_str(), w, h);
        std::vector<std::string> written;
        auto write = [&](const QString& name, const std::string& text) {
            QFile f(QDir(dir).filePath(name));
            if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate) || f.write(text.data(), qint64(text.size())) != qint64(text.size())) {
                home.warnings.push_back("could not write " + f.fileName().toStdString());
                return;
            }
            r.files.push_back(f.fileName().toStdString());
            written.push_back(name.toStdString());
        };
        if (dxf) write(base + ".dxf", dxfOf(loops, std::string("RobotCAD: ") + info + ", mm"));
        if (svg) write(base + ".svg", svgOf(loops, w, h, std::string("RobotCAD: ") + info));
        std::string files;
        for (auto& x : written) files += (files.empty() ? "" : ", ") + x;
        lines.push_back(std::string(info) + " (lying on its " + faceName + "): " + files);
    }
    r.ok = !r.files.empty();
    std::string text = r.ok ? "Exported " + std::to_string(lines.size()) + " laser part" + (lines.size() == 1 ? "" : "s") + " to " +
                                  dir.toStdString() + " (mm; DXF R12 with LINE, ARC and CIRCLE on layer CUT; SVG):\n"
                            : "Nothing exported:\n";
    for (auto& l : lines) text += "- " + l + "\n";
    for (auto& w : home.warnings) text += "warning: " + w + "\n";
    if (r.ok) text += "The quantity is in each file's name. Writing files is not an edit: nothing to undo or save.";
    r.text = text;
    return r;
}

} // namespace rc::bom
