#include "api/PrintExport.h"

#include "eval/ComponentSystem.h"
#include "geom/Build.h"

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
#include <lib3mf_implicit.hpp>
#include <zip.h>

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


// ---------------------------------------------------------------------------------------------------------------
// [PLAN-7] Updating an earlier export in place, keeping what the user did in PrusaSlicer.

namespace {

// Writes one entry of a zip archive (replacing it); the other entries are copied as they are.
bool replaceZipEntries(const std::string& zipPath, const std::map<std::string, std::string>& entries, std::string& error) {
    int err = 0;
    zip_t* z = zip_open(zipPath.c_str(), 0, &err);
    if (!z) {
        error = "cannot open it as a zip archive";
        return false;
    }
    std::vector<std::string> keep;   // the buffers must live until zip_close
    keep.reserve(entries.size());
    for (auto& [name, data] : entries) {
        keep.push_back(data);
        zip_source_t* src = zip_source_buffer(z, keep.back().data(), keep.back().size(), 0);
        if (!src || zip_file_add(z, name.c_str(), src, ZIP_FL_OVERWRITE | ZIP_FL_ENC_UTF_8) < 0) {
            if (src) zip_source_free(src);
            error = std::string("cannot write ") + name + ": " + zip_strerror(z);
            zip_discard(z);
            return false;
        }
    }
    if (zip_close(z) != 0) {
        error = std::string("cannot write the archive: ") + zip_strerror(z);
        zip_discard(z);
        return false;
    }
    return true;
}

struct Tri {
    unsigned v[3];
    bool painted = false;   // PrusaSlicer's triangle paint (supports, seam, colours, fuzzy skin)
};
struct ModelObject {
    std::vector<std::array<double, 3>> vertices;
    std::vector<Tri> triangles;
};
struct BuildItem {
    std::string objectId;
    double t[12] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0};   // 3MF order: m00 m01 m02 m10 ... m30 m31 m32
};
struct ConfigVolume {
    int first = 0, last = -1;
    std::string type, name;
};
struct ConfigObject {
    std::string name;
    std::vector<ConfigVolume> volumes;
};

// The world box (x, y) of an object's vertices under a build item's transform.
std::array<double, 4> worldBox(const std::vector<std::array<double, 3>>& vs, const double* t) {
    std::array<double, 4> b{1e300, 1e300, -1e300, -1e300};
    for (auto& v : vs) {
        const double x = v[0] * t[0] + v[1] * t[3] + v[2] * t[6] + t[9], y = v[0] * t[1] + v[1] * t[4] + v[2] * t[7] + t[10];
        b[0] = std::min(b[0], x), b[1] = std::min(b[1], y), b[2] = std::max(b[2], x), b[3] = std::max(b[3], y);
    }
    return b;
}
bool overlaps(const std::array<double, 4>& a, const std::array<double, 4>& b) {
    return a[0] < b[2] - 0.01 && b[0] < a[2] - 0.01 && a[1] < b[3] - 0.01 && b[1] < a[3] - 0.01;
}

QString num(double v) { return QString::number(v, 'g', 9); }

} // namespace

struct GroupPart {
    std::string id;
    const PrintMesh* mesh;
    int count;
};

// Returns the reply line, or "" with `error` set when the file cannot be updated (it is left as it was).
std::string updateExport(const std::string& file, const std::vector<GroupPart>& parts, const std::set<std::string>& ourIds,
                         const std::array<double, 3>& bed, std::vector<std::string>& warnings, std::string& error) {
    std::string modelText, configText;
    if (!readZipEntry(file, "3D/3dmodel.model", modelText)) {
        error = "it has no 3D/3dmodel.model";
        return "";
    }
    readZipEntry(file, "Metadata/Slic3r_PE_model.config", configText);

    // Read: the objects' meshes and the build items.
    std::map<std::string, ModelObject> objects;
    std::vector<BuildItem> items;
    int maxId = 0;
    {
        QXmlStreamReader x(QByteArray::fromStdString(modelText));
        ModelObject* cur = nullptr;
        bool inBuild = false;
        while (!x.atEnd()) {
            x.readNext();
            if (x.isStartElement()) {
                const auto n = x.name();
                const auto a = x.attributes();
                if (n == u"object") {
                    const std::string id = a.value("id").toString().toStdString();
                    maxId = std::max(maxId, a.value("id").toInt());
                    cur = &objects[id];
                } else if (n == u"basematerials" || n == u"colorgroup" || n == u"texture2d") {
                    maxId = std::max(maxId, a.value("id").toInt());
                } else if (n == u"vertex" && cur) {
                    cur->vertices.push_back({a.value("x").toDouble(), a.value("y").toDouble(), a.value("z").toDouble()});
                } else if (n == u"triangle" && cur) {
                    Tri t{{a.value("v1").toUInt(), a.value("v2").toUInt(), a.value("v3").toUInt()}};
                    for (auto& at : a)
                        if (at.name() != u"v1" && at.name() != u"v2" && at.name() != u"v3" && at.name() != u"pid" &&
                            at.name() != u"p1" && at.name() != u"p2" && at.name() != u"p3")
                            t.painted = true;
                    cur->triangles.push_back(t);
                } else if (n == u"build") {
                    inBuild = true;
                } else if (n == u"item" && inBuild) {
                    BuildItem it;
                    it.objectId = a.value("objectid").toString().toStdString();
                    const QStringList f = a.value("transform").toString().split(' ', Qt::SkipEmptyParts);
                    if (f.size() == 12)
                        for (int i = 0; i < 12; ++i) it.t[i] = f[i].toDouble();
                    items.push_back(it);
                }
            } else if (x.isEndElement()) {
                if (x.name() == u"object") cur = nullptr;
                if (x.name() == u"build") inBuild = false;
            }
        }
        if (x.hasError()) {
            error = "its 3D/3dmodel.model is not valid XML (" + x.errorString().toStdString() + ")";
            return "";
        }
    }
    // Read: names and volumes (PrusaSlicer's own file).
    std::map<std::string, ConfigObject> config;
    {
        QXmlStreamReader x(QByteArray::fromStdString(configText));
        ConfigObject* cur = nullptr;
        ConfigVolume* vol = nullptr;
        while (!x.atEnd()) {
            x.readNext();
            if (!x.isStartElement()) {
                if (x.isEndElement() && x.name() == u"volume") vol = nullptr;
                if (x.isEndElement() && x.name() == u"object") cur = nullptr;
                continue;
            }
            const auto a = x.attributes();
            if (x.name() == u"object") {
                cur = &config[a.value("id").toString().toStdString()];
            } else if (x.name() == u"volume" && cur) {
                cur->volumes.push_back({a.value("firstid").toInt(), a.value("lastid").toInt(), {}, {}});
                vol = &cur->volumes.back();
            } else if (x.name() == u"metadata" && cur) {
                const std::string key = a.value("key").toString().toStdString(), value = a.value("value").toString().toStdString();
                if (a.value("type") == u"object" && key == "name") cur->name = value;
                if (vol && key == "volume_type") vol->type = value;
                if (vol && key == "name") vol->name = value;
            }
        }
    }

    // Which objects are ours (named by a part id), per part.
    std::map<std::string, std::vector<std::string>> byPart;   // part id -> object ids, in file order
    for (auto& [id, o] : objects) {
        auto c = config.find(id);
        const std::string name = c != config.end() ? c->second.name : "";
        if (!name.empty() && ourIds.count(name)) byPart[name].push_back(id);
    }
    std::set<std::string> removeObjects;
    std::map<std::string, int> removeItemsOf;   // object id -> how many of its items to drop (from the end)
    struct NewMesh {
        std::vector<std::array<double, 3>> vertices;
        std::vector<std::array<unsigned, 3>> triangles;
        std::vector<std::pair<int, int>> ranges;   // per volume, new firstid/lastid
    };
    std::map<std::string, NewMesh> replaced;
    struct Added {
        std::string part;
        const PrintMesh* mesh;
    };
    std::vector<Added> added;
    std::vector<std::string> changed, kept, grown, painted, newParts, gone, recounted;
    std::set<std::string> inGroup;
    for (auto& gp : parts) inGroup.insert(gp.id);
    for (auto& [part, ids] : byPart)
        if (!inGroup.count(part)) {
            for (auto& id : ids) removeObjects.insert(id);
            gone.push_back(part);
        }

    for (auto& gp : parts) {
        auto found = byPart.find(gp.id);
        if (found == byPart.end()) {
            for (int i = 0; i < gp.count; ++i) added.push_back({gp.id, gp.mesh});
            newParts.push_back(gp.id + (gp.count > 1 ? " x" + std::to_string(gp.count) : ""));
            continue;
        }
        // The mesh: replaced in each object of this part when it changed.
        bool partChanged = false, partPainted = false;
        for (auto& id : found->second) {
            ModelObject& o = objects[id];
            ConfigObject& co = config[id];
            if (co.volumes.empty()) co.volumes.push_back({0, int(o.triangles.size()) - 1, "ModelPart", gp.id});
            size_t pv = 0;   // the part's volume: the first model part
            for (size_t i = 0; i < co.volumes.size(); ++i)
                if (co.volumes[i].type.empty() || co.volumes[i].type == "ModelPart") {
                    pv = i;
                    break;
                }
            // The part's old vertices: its box (object frame) is where the new one goes.
            std::set<unsigned> used;
            const auto& V = co.volumes[pv];
            for (int t = std::max(0, V.first); t <= V.last && t < int(o.triangles.size()); ++t)
                for (unsigned k : o.triangles[size_t(t)].v) used.insert(k);
            double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
            for (unsigned k : used)
                if (k < o.vertices.size())
                    for (int i = 0; i < 3; ++i) lo[i] = std::min(lo[i], o.vertices[k][size_t(i)]), hi[i] = std::max(hi[i], o.vertices[k][size_t(i)]);
            const double off[3] = {(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]};
            std::vector<std::array<double, 3>> nv;
            for (auto& v : gp.mesh->vertices) nv.push_back({v[0] + off[0], v[1] + off[1], v[2] + off[2]});
            // Unchanged: the same vertices (to 1 micron) in the same number: left exactly as it is (and its paint).
            bool same = used.size() == nv.size() && int(gp.mesh->triangles.size()) == V.last - V.first + 1;
            if (same) {
                std::vector<std::array<double, 3>> a, b = nv;
                for (unsigned k : used) a.push_back(o.vertices[k]);
                auto cmp = [](const std::array<double, 3>& p, const std::array<double, 3>& q2) {
                    for (int i = 0; i < 3; ++i)
                        if (std::abs(p[size_t(i)] - q2[size_t(i)]) > 5e-4) return p[size_t(i)] < q2[size_t(i)];
                    return false;
                };
                std::sort(a.begin(), a.end(), cmp);
                std::sort(b.begin(), b.end(), cmp);
                for (size_t i = 0; same && i < a.size(); ++i)
                    for (int k = 0; k < 3; ++k) same = same && std::abs(a[i][size_t(k)] - b[i][size_t(k)]) < 1e-3;
            }
            if (same) continue;
            partChanged = true;
            // The object's new mesh: the part's volume replaced, the other volumes (modifiers the user added) kept.
            NewMesh m;
            std::map<unsigned, unsigned> remap;
            for (size_t vi = 0; vi < co.volumes.size(); ++vi) {
                const int first = int(m.triangles.size());
                if (vi == pv) {
                    const unsigned base = unsigned(m.vertices.size());
                    for (auto& v : nv) m.vertices.push_back(v);
                    for (auto& t : gp.mesh->triangles) m.triangles.push_back({t[0] + base, t[1] + base, t[2] + base});
                    for (int t = std::max(0, co.volumes[vi].first); t <= co.volumes[vi].last && t < int(o.triangles.size()); ++t)
                        partPainted = partPainted || o.triangles[size_t(t)].painted;
                } else {
                    for (int t = std::max(0, co.volumes[vi].first); t <= co.volumes[vi].last && t < int(o.triangles.size()); ++t) {
                        std::array<unsigned, 3> nt{};
                        for (int k = 0; k < 3; ++k) {
                            const unsigned old = o.triangles[size_t(t)].v[k];
                            auto it = remap.find(old);
                            if (it == remap.end()) {
                                it = remap.emplace(old, unsigned(m.vertices.size())).first;
                                m.vertices.push_back(old < o.vertices.size() ? o.vertices[old] : std::array<double, 3>{0, 0, 0});
                            }
                            nt[size_t(k)] = it->second;
                        }
                        m.triangles.push_back(nt);
                    }
                }
                m.ranges.push_back({first, int(m.triangles.size()) - 1});
            }
            // Grown into a neighbour on the bed?
            for (auto& it : items) {
                if (it.objectId != id) continue;
                const auto nb = worldBox(nv, it.t), ob = worldBox([&] {
                    std::vector<std::array<double, 3>> v;
                    for (unsigned k : used) v.push_back(o.vertices[k]);
                    return v;
                }(), it.t);
                for (auto& other : items) {
                    if (&other == &it || removeObjects.count(other.objectId)) continue;
                    auto oo = objects.find(other.objectId);
                    if (oo == objects.end()) continue;
                    const auto b = worldBox(oo->second.vertices, other.t);
                    if (overlaps(nb, b) && !overlaps(ob, b)) {
                        grown.push_back(gp.id);
                        break;
                    }
                }
            }
            replaced[id] = std::move(m);
        }
        (partChanged ? changed : kept).push_back(gp.id);
        if (partPainted) painted.push_back(gp.id);
        // The count: copies added off the bed, or the last ones taken away.
        int have = 0;
        for (auto& it : items)
            if (std::find(found->second.begin(), found->second.end(), it.objectId) != found->second.end()) ++have;
        if (gp.count > have) {
            for (int i = have; i < gp.count; ++i) added.push_back({gp.id, gp.mesh});
            recounted.push_back(gp.id + " " + std::to_string(have) + " -> " + std::to_string(gp.count));
        } else if (gp.count < have) {
            int drop = have - gp.count;
            for (auto oit = found->second.rbegin(); oit != found->second.rend() && drop > 0; ++oit) {
                int itemsOf = 0;
                for (auto& it : items) itemsOf += it.objectId == *oit;
                const int d = std::min(drop, itemsOf);
                if (d == itemsOf) removeObjects.insert(*oit);
                else removeItemsOf[*oit] = d;
                drop -= d;
            }
            recounted.push_back(gp.id + " " + std::to_string(have) + " -> " + std::to_string(gp.count));
        }
    }

    // New objects: off the bed, to the right, for the user to place (Arrange).
    struct NewObject {
        int id;
        std::string part;
        const PrintMesh* mesh;
        double x, y;
    };
    std::vector<NewObject> fresh;
    {
        double x = bed[0] + 20, y = 0, rowD = 0;
        for (auto& a : added) {
            if (y + a.mesh->size[1] > bed[1] && y > 0) {
                x += rowD + 10;
                y = 0;
                rowD = 0;
            }
            fresh.push_back({++maxId, a.part, a.mesh, x + a.mesh->size[0] / 2, y + a.mesh->size[1] / 2});
            y += a.mesh->size[1] + 10;
            rowD = std::max(rowD, a.mesh->size[0]);
        }
    }
    if (replaced.empty() && removeObjects.empty() && removeItemsOf.empty() && fresh.empty())
        return "group file " + file + ": already up to date, left as it was";

    // Write the model again: the changed objects' meshes, without the removed objects and items, the new ones added.
    auto writeMesh = [](QXmlStreamWriter& w, const std::vector<std::array<double, 3>>& vs, const auto& ts) {
        w.writeStartElement("mesh");
        w.writeStartElement("vertices");
        for (auto& v : vs) {
            w.writeEmptyElement("vertex");
            w.writeAttribute("x", num(v[0]));
            w.writeAttribute("y", num(v[1]));
            w.writeAttribute("z", num(v[2]));
        }
        w.writeEndElement();
        w.writeStartElement("triangles");
        for (auto& t : ts) {
            w.writeEmptyElement("triangle");
            w.writeAttribute("v1", QString::number(t[0]));
            w.writeAttribute("v2", QString::number(t[1]));
            w.writeAttribute("v3", QString::number(t[2]));
        }
        w.writeEndElement();
        w.writeEndElement();
    };
    QByteArray modelOut;
    {
        QXmlStreamReader x(QByteArray::fromStdString(modelText));
        QXmlStreamWriter w(&modelOut);
        std::map<std::string, int> itemsSeen;
        int skipDepth = 0;   // inside an element being left out
        std::string inObject;
        while (!x.atEnd()) {
            x.readNext();
            if (x.hasError()) break;
            if (skipDepth > 0) {
                if (x.isStartElement()) ++skipDepth;
                else if (x.isEndElement()) --skipDepth;
                continue;
            }
            if (x.isStartElement()) {
                const auto a = x.attributes();
                if (x.name() == u"object") {
                    const std::string id = a.value("id").toString().toStdString();
                    if (removeObjects.count(id)) {
                        skipDepth = 1;
                        continue;
                    }
                    inObject = id;
                } else if (x.name() == u"mesh" && replaced.count(inObject)) {
                    std::vector<std::array<unsigned, 3>> ts = replaced[inObject].triangles;
                    writeMesh(w, replaced[inObject].vertices, ts);
                    skipDepth = 1;
                    continue;
                } else if (x.name() == u"item") {
                    const std::string id = a.value("objectid").toString().toStdString();
                    if (removeObjects.count(id)) {
                        skipDepth = 1;
                        continue;
                    }
                    if (auto r = removeItemsOf.find(id); r != removeItemsOf.end()) {
                        int total = 0;
                        for (auto& it : items) total += it.objectId == id;
                        if (++itemsSeen[id] > total - r->second) {
                            skipDepth = 1;
                            continue;
                        }
                    }
                }
            } else if (x.isEndElement()) {
                if (x.name() == u"object") inObject.clear();
                if (x.name() == u"resources")
                    for (auto& f : fresh) {
                        w.writeStartElement("object");
                        w.writeAttribute("id", QString::number(f.id));
                        w.writeAttribute("type", "model");
                        std::vector<std::array<double, 3>> vs;
                        for (auto& v : f.mesh->vertices) vs.push_back({v[0], v[1], v[2]});
                        writeMesh(w, vs, f.mesh->triangles);
                        w.writeEndElement();
                    }
                if (x.name() == u"build")
                    for (auto& f : fresh) {
                        w.writeEmptyElement("item");
                        w.writeAttribute("objectid", QString::number(f.id));
                        w.writeAttribute("transform", QString("1 0 0 0 1 0 0 0 1 %1 %2 0").arg(num(f.x), num(f.y)));
                        w.writeAttribute("printable", "1");
                    }
            }
            w.writeCurrentToken(x);
        }
        if (x.hasError()) {
            error = "its 3D/3dmodel.model could not be read again (" + x.errorString().toStdString() + ")";
            return "";
        }
    }
    // And PrusaSlicer's object file: volumes' triangle ranges, instance counts, removed and new objects.
    QByteArray configOut;
    if (!configText.empty()) {
        QXmlStreamReader x(QByteArray::fromStdString(configText));
        QXmlStreamWriter w(&configOut);
        int skipDepth = 0;
        std::string inObject;
        size_t volumeIndex = 0;
        while (!x.atEnd()) {
            x.readNext();
            if (x.hasError()) break;
            if (skipDepth > 0) {
                if (x.isStartElement()) ++skipDepth;
                else if (x.isEndElement()) --skipDepth;
                continue;
            }
            if (x.isStartElement() && x.name() == u"object") {
                const std::string id = x.attributes().value("id").toString().toStdString();
                if (removeObjects.count(id)) {
                    skipDepth = 1;
                    continue;
                }
                inObject = id;
                volumeIndex = 0;
                if (auto r = removeItemsOf.find(id); r != removeItemsOf.end()) {
                    w.writeStartElement("object");
                    for (auto& at : x.attributes())
                        w.writeAttribute(at.qualifiedName().toString(),
                                         at.name() == u"instances_count" ? QString::number(at.value().toInt() - r->second) : at.value().toString());
                    continue;
                }
            } else if (x.isStartElement() && x.name() == u"volume" && replaced.count(inObject)) {
                const auto& ranges = replaced[inObject].ranges;
                w.writeStartElement("volume");
                for (auto& at : x.attributes()) {
                    QString v = at.value().toString();
                    if (volumeIndex < ranges.size() && at.name() == u"firstid") v = QString::number(ranges[volumeIndex].first);
                    if (volumeIndex < ranges.size() && at.name() == u"lastid") v = QString::number(ranges[volumeIndex].second);
                    w.writeAttribute(at.qualifiedName().toString(), v);
                }
                ++volumeIndex;
                continue;
            } else if (x.isEndElement() && x.name() == u"config") {
                for (auto& f : fresh) {
                    w.writeStartElement("object");
                    w.writeAttribute("id", QString::number(f.id));
                    w.writeAttribute("instances_count", "1");
                    auto meta = [&](const char* type, const char* key, const QString& value) {
                        w.writeEmptyElement("metadata");
                        w.writeAttribute("type", type);
                        w.writeAttribute("key", key);
                        w.writeAttribute("value", value);
                    };
                    meta("object", "name", QString::fromStdString(f.part));
                    w.writeStartElement("volume");
                    w.writeAttribute("firstid", "0");
                    w.writeAttribute("lastid", QString::number(int(f.mesh->triangles.size()) - 1));
                    meta("volume", "name", QString::fromStdString(f.part));
                    meta("volume", "volume_type", "ModelPart");
                    meta("volume", "matrix", "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1");
                    w.writeEndElement();
                    w.writeEndElement();
                }
            }
            w.writeCurrentToken(x);
        }
        if (x.hasError()) {
            error = "its Metadata/Slic3r_PE_model.config could not be read again (" + x.errorString().toStdString() + ")";
            return "";
        }
    }
    std::map<std::string, std::string> entries{{"3D/3dmodel.model", modelOut.toStdString()}};
    if (!configOut.isEmpty()) entries["Metadata/Slic3r_PE_model.config"] = configOut.toStdString();
    if (!replaceZipEntries(file, entries, error)) return "";

    auto list = [](const std::vector<std::string>& v) {
        std::string s;
        for (auto& x : v) s += (s.empty() ? "" : ", ") + x;
        return s;
    };
    std::string line = "updated " + file + " in place, keeping the placements and PrusaSlicer's settings";
    if (!changed.empty()) line += "; new shape: " + list(changed);
    if (!kept.empty()) line += "; unchanged: " + list(kept);
    if (!recounted.empty()) line += "; copies: " + list(recounted);
    if (!newParts.empty()) line += "; new parts (placed beside the bed: Arrange or place them): " + list(newParts);
    if (!gone.empty()) line += "; removed (no longer in the group): " + list(gone);
    for (auto& p : painted) warnings.push_back(p + ": its paint in PrusaSlicer (supports, seam, colours) is gone with its old shape");
    std::sort(grown.begin(), grown.end());
    grown.erase(std::unique(grown.begin(), grown.end()), grown.end());
    for (auto& g : grown) warnings.push_back(g + " grew into a neighbour on the bed: check the plate in PrusaSlicer (Arrange)");
    if (!fresh.empty() || !changed.empty()) warnings.push_back("the file's thumbnail still shows the old plate until PrusaSlicer saves it");
    return line;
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

    // The first copy's body as built in the product.
    const geom::Body* bodyOf(const Part& p) {
        const std::string inst = p.copies.empty() ? "" : p.copies.front();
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

std::string defaultExportDirectory(const Project& project, const std::string& root) {
    const QString base = project.root.empty() ? QDir::currentPath() : QString::fromStdString(project.root);
    return QDir(base).filePath("exports/" + QString::fromStdString(leafOf(root))).toStdString();
}

PrintExportResult exportPrintGroups(const Project& project, const RootData& data, const std::string& root,
                                    const std::string& group, const std::string& directory, bool fresh) {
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
        const geom::Body* body = home.bodyOf(p);
        if (!body) return nullptr;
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
        return &meshes.emplace(p.id, std::move(m)).first->second;
    };

    const QString dir = QString::fromStdString(directory.empty() ? defaultExportDirectory(project, root) : directory);
    if (!QDir().mkpath(dir)) {
        r.text = "Could not make the directory " + q(dir.toStdString()) + ".";
        return r;
    }
    auto wrapper = Lib3MF::CWrapper::loadLibrary();
    std::vector<std::string> lines;
    std::set<std::string> ourIds;
    for (auto& p : data.snapshot->parts) ourIds.insert(p.id);
    for (const PlanGroup* g : groups) {
        QString name = QString::fromStdString(g->name);
        for (QChar& ch : name)
            if (!ch.isLetterOrNumber() && ch != '-' && ch != '_' && ch != ' ') ch = '_';
        const QString file = QDir(dir).filePath(name + ".3mf");
        // [PLAN-7] A file PrusaSlicer saved (it has its object file): updated in place, keeping the user's work.
        std::string probe;
        if (!fresh && QFileInfo::exists(file) && readZipEntry(file.toStdString(), "Metadata/Slic3r_PE_model.config", probe)) {
            std::vector<GroupPart> gps;
            for (auto& e : g->entries) {
                const Part* part = nullptr;
                for (auto& p : data.snapshot->parts)
                    if (p.id == e.part) part = &p;
                if (!part) {
                    warnings.push_back("group " + q(g->name) + ": part " + q(e.part) + " is no longer in the bill of materials: left out");
                    continue;
                }
                if (e.count <= 0) continue;
                if (const PrintMesh* m = meshOf(*part)) gps.push_back({part->id, m, e.count});
            }
            std::string error;
            const std::string line = updateExport(file.toStdString(), gps, ourIds, data.plan.bed, warnings, error);
            if (line.empty()) {
                lines.push_back("group " + q(g->name) + ": " + file.toStdString() + " could not be updated (" + error +
                                "); left as it was. fresh: true writes it anew (PrusaSlicer's changes in it are lost)");
                continue;
            }
            r.files.push_back(file.toStdString());
            lines.push_back("group " + q(g->name) + ": " + line);
            continue;
        }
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
