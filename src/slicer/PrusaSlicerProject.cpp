// [SLC-6, SLC-7] PrusaSlicer project files (3MF): a print group's file written anew from a template, and updated in
// place keeping what the user did in PrusaSlicer ([PLAN-7]; moved here from api/PrintExport.cpp).
#include "slicer/PrusaSlicer.h"

#include "io/Zip.h"

#include <QColor>
#include <QFileInfo>
#include <QXmlStreamReader>
#include <QFile>
#include <QRegularExpression>
#include <QXmlStreamWriter>

#include <lib3mf_implicit.hpp>
#include <zip.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace rc::slicer {

namespace {

std::string q(const std::string& s) { return "`" + s + "`"; }

struct Item {   // one copy to place
    size_t object;
    double w, d;
};

} // namespace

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

// [SLC-15] A 3MF written by lib3mf made a PrusaSlicer project: slic3rpe:Version3mf in the model and
// Metadata/Slic3r_PE_model.config with each object's name, copies and one printed volume.
bool markAsPrusaSlicerProject(const std::string& file, std::string& error) {
    std::string model;
    if (!io::readZipEntry(file, "3D/3dmodel.model", model)) {
        error = "it was written, but cannot be read again";
        return false;
    }
    struct Obj {
        std::string id, name;
        int triangles = 0, items = 0;
    };
    std::vector<Obj> objs;
    std::map<std::string, size_t> index;
    {
        QXmlStreamReader x(QByteArray::fromStdString(model));
        Obj* cur = nullptr;
        while (!x.atEnd()) {
            x.readNext();
            if (x.isStartElement()) {
                const auto a = x.attributes();
                if (x.name() == u"object") {
                    index[a.value("id").toString().toStdString()] = objs.size();
                    objs.push_back({a.value("id").toString().toStdString(), a.value("name").toString().toStdString()});
                    cur = &objs.back();
                } else if (x.name() == u"triangle" && cur) {
                    ++cur->triangles;
                } else if (x.name() == u"item") {
                    if (auto it = index.find(a.value("objectid").toString().toStdString()); it != index.end()) ++objs[it->second].items;
                }
            } else if (x.isEndElement() && x.name() == u"object") {
                cur = nullptr;
            }
        }
        if (x.hasError()) {
            error = "it was written, but its 3D/3dmodel.model is not valid XML (" + x.errorString().toStdString() + ")";
            return false;
        }
    }
    // The version: after the model's start tag, with its namespace.
    QString m = QString::fromStdString(model);
    const qsizetype start = m.indexOf("<model");
    const qsizetype end = start < 0 ? -1 : m.indexOf('>', start);
    if (end < 0) {
        error = "it was written, but has no <model> element";
        return false;
    }
    m.insert(end + 1, "\n <metadata name=\"slic3rpe:Version3mf\">1</metadata>");
    if (!m.mid(start, end - start).contains("xmlns:slic3rpe"))
        m.insert(start + 6, " xmlns:slic3rpe=\"http://schemas.slic3r.org/3mf/2017/06\"");

    QByteArray config;
    QXmlStreamWriter w(&config);
    w.setAutoFormatting(true);
    w.writeStartDocument();
    w.writeStartElement("config");
    auto meta = [&](const char* type, const char* key, const QString& value) {
        w.writeEmptyElement("metadata");
        w.writeAttribute("type", type);
        w.writeAttribute("key", key);
        w.writeAttribute("value", value);
    };
    for (auto& o : objs) {
        if (o.items == 0) continue;
        w.writeStartElement("object");
        w.writeAttribute("id", QString::fromStdString(o.id));
        w.writeAttribute("instances_count", QString::number(o.items));
        meta("object", "name", QString::fromStdString(o.name));
        w.writeStartElement("volume");
        w.writeAttribute("firstid", "0");
        w.writeAttribute("lastid", QString::number(o.triangles - 1));
        meta("volume", "name", QString::fromStdString(o.name));
        meta("volume", "volume_type", "ModelPart");
        meta("volume", "matrix", "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1");
        w.writeEndElement();
        w.writeEndElement();
    }
    w.writeEndElement();
    w.writeEndDocument();
    return replaceZipEntries(file, {{"3D/3dmodel.model", m.toStdString()}, {"Metadata/Slic3r_PE_model.config", config.toStdString()}}, error);
}

// [SLC-14] PrusaSlicer 2.9's beds: the first at the origin, the others in a grid beside it, each a bed and a fifth
// apart (its MultipleBeds layout: bed n at grid cell (x, y), filled by growing squares). An item is on the bed
// whose area holds the middle of its footprint (the nearest bed when it lies in a gap).
constexpr double kBedGap = 1.0 / 5.0;
std::array<int, 2> bedCell(int id) {
    if (id == 0) return {0, 0};
    ++id;
    int a = 1;
    while ((a + 1) * (a + 1) < id) ++a;
    id -= a * a;
    int x = a, y = a;
    if (id <= a) y = id - 1;
    else x = id - a - 1;
    return {x, y};
}

void assignBeds(ProjectContents& pc) {
    if (!pc.bed) return;
    const double W = (*pc.bed)[0], D = (*pc.bed)[1], sx = W * (1 + kBedGap), sy = D * (1 + kBedGap);
    constexpr int kMaxBeds = 64;
    int most = 0;
    for (auto& it : pc.items) {
        const auto& o = pc.objects[it.object];
        const auto& t = it.transform;
        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
        for (auto& tr : o.triangles)
            for (unsigned k : tr) {
                const auto& v = o.vertices[k];
                const double x = v[0] * t[0] + v[1] * t[3] + v[2] * t[6] + t[9], y = v[0] * t[1] + v[1] * t[4] + v[2] * t[7] + t[10];
                lo[0] = std::min(lo[0], x), lo[1] = std::min(lo[1], y), hi[0] = std::max(hi[0], x), hi[1] = std::max(hi[1], y);
            }
        if (lo[0] > hi[0]) continue;
        const double cx = (lo[0] + hi[0]) / 2, cy = (lo[1] + hi[1]) / 2;
        int best = 0;
        double bestD = 1e300;
        for (int id = 0; id < kMaxBeds; ++id) {
            const auto c = bedCell(id);
            for (int sign : {1, -1}) {   // beds beyond the first row: behind or in front, whichever holds it
                const double ox = c[0] * sx, oy = sign * c[1] * sy;
                const double dx = std::max({ox - cx, 0.0, cx - (ox + W)}), dy = std::max({oy - cy, 0.0, cy - (oy + D)});
                const double d = dx * dx + dy * dy;
                if (d < bestD - 1e-9) bestD = d, best = id, it.bedOffset = {ox, oy};
                if (c[1] == 0) break;
            }
        }
        it.bed = best;
        most = std::max(most, best);
    }
    pc.beds = most + 1;
    pc.bedOffsets.assign(size_t(pc.beds), {0, 0});
    for (int id = 0; id < pc.beds; ++id) pc.bedOffsets[size_t(id)] = {bedCell(id)[0] * sx, bedCell(id)[1] * sy};
    for (auto& it : pc.items) pc.bedOffsets[size_t(it.bed)] = it.bedOffset;   // the side the items are on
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

ProjectResult PrusaSlicer::updateProject(const ProjectRequest& r, bool dryRun) const {
    ProjectResult res;
    const std::string& file = r.file;
    const auto& bed = r.bed;
    const auto& ourIds = r.ownIds;
    std::vector<std::string>& warnings = res.warnings;
    std::string& error = res.error;
    std::string modelText, configText;
    if (!io::readZipEntry(file, "3D/3dmodel.model", modelText)) {
        error = "it has no 3D/3dmodel.model";
        return res;
    }
    io::readZipEntry(file, "Metadata/Slic3r_PE_model.config", configText);

    // Read: the objects' meshes and the build items.
    std::map<std::string, ModelObject> objects;
    std::map<std::string, std::string> modelNames;   // the object's name attribute (our own export has no config)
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
                    if (a.hasAttribute("name")) modelNames[id] = a.value("name").toString().toStdString();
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
            return res;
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
    std::map<std::string, std::pair<std::string, std::string>> renameObjects;   // object id -> old name, new name
    std::set<std::string> staleParts;   // objects named like a part that is not in the product
    for (auto& [id, o] : objects) {
        auto c = config.find(id);
        std::string name = c != config.end() ? c->second.name : "";
        if (name.empty()) name = modelNames.count(id) ? modelNames[id] : "";
        if (!name.empty() && ourIds.count(name)) byPart[name].push_back(id);
        else if (auto al = r.aliases.find(name); !name.empty() && al != r.aliases.end() && ourIds.count(al->second)) {
            byPart[al->second].push_back(id);   // [PLAN-9] a renamed part: its object is renamed in place
            renameObjects[id] = {name, al->second};
        } else if (static const QRegularExpression partId(R"(^[A-Za-z_]\w*(::[A-Za-z_]\w*)*\.[A-Za-z_]\w*$)");
                   partId.match(QString::fromStdString(name)).hasMatch() &&
                   !QString::fromStdString(name).contains(QRegularExpression(R"(\.(stl|obj|3mf|amf|step|stp|svg)$)",
                                                                             QRegularExpression::CaseInsensitiveOption))) {
            // [SLC-16] Named like a part, but none of the product's (a part since deleted, one of another design,
            // or the user's own): kept, as everything not ours, but said, since it is printed with the rest.
            staleParts.insert(name);
        }
    }
    for (auto& name : staleParts)
        warnings.push_back(q(name) + " in the file is named like a part but is not one of the design's: kept as it is "
                           "(it is printed with the rest; delete it in PrusaSlicer if it is not wanted)");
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
        const Mesh* mesh;
    };
    std::vector<Added> added;
    std::vector<std::string> changed, kept, grown, painted, newParts, gone, recounted;
    std::set<std::string> inGroup;
    for (auto& gp : r.parts) inGroup.insert(gp.id);
    for (auto& [part, ids] : byPart)
        if (!inGroup.count(part)) {
            for (auto& id : ids) removeObjects.insert(id);
            gone.push_back(part);
        }

    for (auto& gp : r.parts) {
        if (!gp.mesh || gp.copies <= 0) continue;
        auto found = byPart.find(gp.id);
        if (found == byPart.end()) {
            for (int i = 0; i < gp.copies; ++i) added.push_back({gp.id, gp.mesh});
            newParts.push_back(gp.id + (gp.copies > 1 ? " x" + std::to_string(gp.copies) : ""));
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
        if (gp.copies > have) {
            for (int i = have; i < gp.copies; ++i) added.push_back({gp.id, gp.mesh});
            recounted.push_back(gp.id + " " + std::to_string(have) + " -> " + std::to_string(gp.copies));
        } else if (gp.copies < have) {
            int drop = have - gp.copies;
            for (auto oit = found->second.rbegin(); oit != found->second.rend() && drop > 0; ++oit) {
                int itemsOf = 0;
                for (auto& it : items) itemsOf += it.objectId == *oit;
                const int d = std::min(drop, itemsOf);
                if (d == itemsOf) removeObjects.insert(*oit);
                else removeItemsOf[*oit] = d;
                drop -= d;
            }
            recounted.push_back(gp.id + " " + std::to_string(have) + " -> " + std::to_string(gp.copies));
        }
    }

    // New objects: off the bed, to the right, for the user to place (Arrange).
    struct NewObject {
        int id;
        std::string part;
        const Mesh* mesh;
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
    res.ok = true;
    res.changed = !(replaced.empty() && removeObjects.empty() && removeItemsOf.empty() && fresh.empty() && renameObjects.empty());
    if (!res.changed) {
        res.line = "already up to date, left as it was";
        return res;
    }
    if (dryRun) {
        res.line = "out of date";
        return res;
    }
    res.ok = false;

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
                    if (auto rn = renameObjects.find(id); rn != renameObjects.end() && a.hasAttribute("name")) {
                        w.writeStartElement("object");
                        for (auto& at : a)
                            w.writeAttribute(at.qualifiedName().toString(),
                                             at.name() == u"name" ? QString::fromStdString(rn->second.second) : at.value().toString());
                        continue;
                    }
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
                        w.writeAttribute("name", QString::fromStdString(f.part));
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
            return res;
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
            } else if (x.isStartElement() && x.name() == u"metadata" && renameObjects.count(inObject)) {
                const auto& rn = renameObjects[inObject];
                const auto a = x.attributes();
                if (a.value("key") == u"name" && a.value("value").toString().toStdString() == rn.first) {
                    w.writeStartElement("metadata");
                    for (auto& at : a)
                        w.writeAttribute(at.qualifiedName().toString(),
                                         at.name() == u"value" ? QString::fromStdString(rn.second) : at.value().toString());
                    continue;
                }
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
            return res;
        }
    }
    std::map<std::string, std::string> entries{{"3D/3dmodel.model", modelOut.toStdString()}};
    if (!configOut.isEmpty()) entries["Metadata/Slic3r_PE_model.config"] = configOut.toStdString();
    if (!replaceZipEntries(file, entries, error)) return res;

    auto list = [](const std::vector<std::string>& v) {
        std::string s;
        for (auto& x : v) s += (s.empty() ? "" : ", ") + x;
        return s;
    };
    std::string line = "updated in place, keeping the placements and PrusaSlicer's settings";
    if (!renameObjects.empty()) {
        std::set<std::string> rn;
        for (auto& [id, names] : renameObjects) rn.insert(names.first + " -> " + names.second);
        line += "; renamed: " + list(std::vector<std::string>(rn.begin(), rn.end()));
    }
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
    res.ok = true;
    res.line = line;
    return res;
}

ProjectResult PrusaSlicer::newProject(const ProjectRequest& r) const {
    ProjectResult res;
    std::vector<std::string>& warnings = res.warnings;
    auto wrapper = Lib3MF::CWrapper::loadLibrary();
    auto model = wrapper->CreateModel();
    model->SetUnit(Lib3MF::eModelUnit::MilliMeter);
    model->GetMetaDataGroup()->AddMetaData("", "Application", "RobotCAD", "xs:string", false);
    model->GetMetaDataGroup()->AddMetaData("", "Title", r.title, "xs:string", false);
    auto materials = model->AddBaseMaterialGroup();
    std::map<std::string, Lib3MF_uint32> materialIds;
    std::vector<Lib3MF::PMeshObject> objects;
    std::vector<Item> items;
    int copies = 0;
    for (auto& part : r.parts) {
        if (part.copies <= 0 || !part.mesh) continue;
        const Mesh* m = part.mesh;
        std::vector<Lib3MF::sPosition> vs(m->vertices.size());
        for (size_t i = 0; i < vs.size(); ++i) vs[i] = {{m->vertices[i][0], m->vertices[i][1], m->vertices[i][2]}};
        std::vector<Lib3MF::sTriangle> ts(m->triangles.size());
        for (size_t i = 0; i < ts.size(); ++i) ts[i] = {{m->triangles[i][0], m->triangles[i][1], m->triangles[i][2]}};
        auto obj = model->AddMeshObject();
        obj->SetName(part.id);
        obj->SetGeometry(vs, ts);
        if (!part.material.empty()) {
            auto it = materialIds.find(part.material);
            if (it == materialIds.end()) {
                QColor c(QString::fromStdString(part.colour.empty() ? "#B0B0B0" : part.colour));
                it = materialIds.emplace(part.material, materials->AddMaterial(part.material, wrapper->RGBAToColor(
                                                                                    Lib3MF_uint8(c.red()), Lib3MF_uint8(c.green()),
                                                                                    Lib3MF_uint8(c.blue()), 255))).first;
            }
            obj->SetObjectLevelProperty(materials->GetResourceID(), it->second);
        }
        obj->GetMetaDataGroup()->AddMetaData("http://robotcad.dev/3mf/2026", "part", part.id, "xs:string", false);
        objects.push_back(obj);
        for (int i = 0; i < part.copies; ++i) items.push_back({objects.size() - 1, m->size[0], m->size[1]});
        copies += part.copies;
    }
    if (objects.empty()) {
        res.error = "nothing to print, no file written";
        return res;
    }
    // A grid on the bed: rows from the front left, the deepest parts first; beyond the bed's depth it goes
    // on (the slicer's Arrange spreads them, or the group is split).
    std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.d > b.d; });
    const double gap = 6, margin = 5, bedW = r.bed[0], bedD = r.bed[1];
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
    if (!r.templateFile.empty()) {
        const QString t = QString::fromStdString(r.templateFile);
        std::string config;
        if (io::readZipEntry(t.toStdString(), "Metadata/Slic3r_PE.config", config)) {
            auto att = model->AddAttachment("/Metadata/Slic3r_PE.config", "http://schemas.slic3r.org/3mf/2017/06/config");
            att->ReadFromBuffer(Lib3MF::CInputVector<Lib3MF_uint8>(reinterpret_cast<const Lib3MF_uint8*>(config.data()), config.size()));
            templateNote = ", settings from " + q(QFileInfo(t).completeBaseName().toStdString());
        } else {
            warnings.push_back("the template " + q(t.toStdString()) +
                               " is not a PrusaSlicer project 3MF (no Metadata/Slic3r_PE.config): PrusaSlicer's current settings apply");
        }
    }
    try {
        model->QueryWriter("3mf")->WriteToFile(r.file);
    } catch (const std::exception& e) {
        res.error = std::string("cannot write it: ") + e.what();
        return res;
    }
    // [SLC-15] PrusaSlicer's own form: its format version (without it PrusaSlicer takes the file for another
    // program's: one object gets the file's name, an object's copies become separate objects) and its object file
    // with each object's name and copies, so the names that updateProject matches by survive a save in PrusaSlicer.
    if (!markAsPrusaSlicerProject(r.file, res.error)) return res;
    std::string line = "written anew ("+ std::to_string(objects.size()) +
                       (objects.size() == 1 ? " part, " : " parts, ") + std::to_string(copies) +
                       (copies == 1 ? " copy" : " copies") + templateNote + ")";
    if (maxY > bedD - margin) line += "; more than one bed's depth: use the slicer's Arrange (A), or split the group";
    res.ok = res.changed = true;
    res.line = line;
    return res;
}

std::optional<ProjectContents> PrusaSlicer::readProject(const std::string& file, std::string& why) const {
    std::string modelText, configText;
    if (!io::readZipEntry(file, "3D/3dmodel.model", modelText)) {
        why = "it has no 3D/3dmodel.model";
        return std::nullopt;
    }
    io::readZipEntry(file, "Metadata/Slic3r_PE_model.config", configText);
    ProjectContents out;
    io::readZipEntry(file, "Metadata/thumbnail.png", out.thumbnail);
    std::string tw;
    if (auto info = templateInfo(file, tw)) out.bed = info->bed;
    // PrusaSlicer's object file: names and which triangle ranges are printed (ModelPart) volumes.
    struct Vol {
        int first, last;
        std::string type;
    };
    std::map<std::string, std::pair<std::string, std::vector<Vol>>> config;   // object id -> name, volumes
    {
        QXmlStreamReader x(QByteArray::fromStdString(configText));
        std::string cur;
        while (!x.atEnd()) {
            x.readNext();
            if (!x.isStartElement()) continue;
            const auto a = x.attributes();
            if (x.name() == u"object") cur = a.value("id").toString().toStdString();
            else if (x.name() == u"volume" && !cur.empty()) config[cur].second.push_back({a.value("firstid").toInt(), a.value("lastid").toInt(), {}});
            else if (x.name() == u"metadata" && !cur.empty()) {
                const std::string key = a.value("key").toString().toStdString(), value = a.value("value").toString().toStdString();
                if (a.value("type") == u"object" && key == "name") config[cur].first = value;
                if (a.value("type") == u"volume" && key == "volume_type" && !config[cur].second.empty()) config[cur].second.back().type = value;
            }
        }
    }
    std::map<std::string, size_t> index;   // object id -> objects index
    QXmlStreamReader x(QByteArray::fromStdString(modelText));
    ProjectObject* cur = nullptr;
    std::vector<std::array<unsigned, 3>> tris;
    std::string curId;
    bool inBuild = false;
    auto finish = [&] {
        if (!cur) return;
        auto c = config.find(curId);
        if (c != config.end() && !c->second.first.empty()) cur->name = c->second.first;
        for (size_t t = 0; t < tris.size(); ++t) {
            bool printed = true;
            if (c != config.end() && !c->second.second.empty()) {
                printed = false;
                for (auto& v : c->second.second)
                    if (int(t) >= v.first && int(t) <= v.last) printed = v.type.empty() || v.type == "ModelPart";
            }
            if (printed) cur->triangles.push_back(tris[t]);
        }
        tris.clear();
        cur = nullptr;
    };
    while (!x.atEnd()) {
        x.readNext();
        if (x.isStartElement()) {
            const auto a = x.attributes();
            if (x.name() == u"object") {
                curId = a.value("id").toString().toStdString();
                index[curId] = out.objects.size();
                out.objects.push_back({a.value("name").toString().toStdString(), {}, {}});
                cur = &out.objects.back();
            } else if (x.name() == u"vertex" && cur) {
                cur->vertices.push_back({a.value("x").toFloat(), a.value("y").toFloat(), a.value("z").toFloat()});
            } else if (x.name() == u"triangle" && cur) {
                tris.push_back({a.value("v1").toUInt(), a.value("v2").toUInt(), a.value("v3").toUInt()});
            } else if (x.name() == u"build") {
                inBuild = true;
            } else if (x.name() == u"item" && inBuild) {
                auto it = index.find(a.value("objectid").toString().toStdString());
                if (it == index.end()) continue;
                ProjectItem item;
                item.object = it->second;
                const QStringList f = a.value("transform").toString().split(' ', Qt::SkipEmptyParts);
                if (f.size() == 12)
                    for (int i = 0; i < 12; ++i) item.transform[size_t(i)] = f[i].toDouble();
                item.printable = a.value("printable") != u"0";
                out.items.push_back(item);
            }
        } else if (x.isEndElement() && x.name() == u"object") {
            finish();
        }
    }
    if (x.hasError()) {
        why = "its 3D/3dmodel.model is not valid XML (" + x.errorString().toStdString() + ")";
        return std::nullopt;
    }
    for (auto& o : out.objects)   // drop indices beyond the vertices (a broken file must not crash the view)
        o.triangles.erase(std::remove_if(o.triangles.begin(), o.triangles.end(), [&](auto& t) {
                              return t[0] >= o.vertices.size() || t[1] >= o.vertices.size() || t[2] >= o.vertices.size();
                          }), o.triangles.end());
    assignBeds(out);
    return out;
}

bool PrusaSlicer::bedProject(const std::string& project, int bed, const std::string& file, std::string& why) const {
    auto pc = readProject(project, why);
    if (!pc) return false;
    std::string model;
    if (!io::readZipEntry(project, "3D/3dmodel.model", model)) {
        why = "it has no 3D/3dmodel.model";
        return false;
    }
    std::set<std::string> ids;   // the objects readProject knows (items of others are skipped there too)
    {
        QXmlStreamReader x(QByteArray::fromStdString(model));
        while (!x.atEnd())
            if (x.readNext() == QXmlStreamReader::StartElement && x.name() == u"object") ids.insert(x.attributes().value("id").toString().toStdString());
    }
    // Rewrite each <item .../> of the build in order: only bed `bed`'s are printable, moved onto the first bed.
    const QString text = QString::fromStdString(model);
    static const QRegularExpression itemRe(R"re(<item\b[^>]*/>)re");
    static const QRegularExpression attrRe(R"re(\s(objectid|transform|printable)="([^"]*)")re");
    QString outText;
    qsizetype last = 0;
    size_t k = 0;
    bool any = false;
    for (auto m = itemRe.globalMatch(text); m.hasNext();) {
        const auto im = m.next();
        outText += text.mid(last, im.capturedStart() - last);
        last = im.capturedEnd();
        QString el = im.captured(0);
        QString objectId;
        for (auto am = attrRe.globalMatch(el); am.hasNext();) {
            const auto a = am.next();
            if (a.captured(1) == "objectid") objectId = a.captured(2);
        }
        if (!ids.count(objectId.toStdString()) || k >= pc->items.size()) {
            outText += el;
            continue;
        }
        const ProjectItem& it = pc->items[k++];
        const bool on = it.bed == bed && it.printable;
        any |= on;
        el.remove(QRegularExpression(R"re(\sprintable="[^"]*")re"));
        if (on) {
            auto t = it.transform;
            t[9] -= it.bedOffset[0];
            t[10] -= it.bedOffset[1];
            QStringList f;
            for (double v : t) f << QString::number(v, 'g', 12);
            el.replace(QRegularExpression(R"re(\stransform="[^"]*")re"), " transform=\"" + f.join(' ') + "\"");
        }
        el.replace(QRegularExpression(R"re(\s*/>$)re"), on ? " printable=\"1\"/>" : " printable=\"0\"/>");
        outText += el;
    }
    outText += text.mid(last);
    if (!any) {
        why = "bed " + std::to_string(bed + 1) + " has no printable item";
        return false;
    }
    QFile::remove(QString::fromStdString(file));
    if (!QFile::copy(QString::fromStdString(project), QString::fromStdString(file))) {
        why = "cannot write " + file;
        return false;
    }
    QFile(QString::fromStdString(file)).setPermissions(QFileDevice::ReadOwner | QFileDevice::WriteOwner);
    return replaceZipEntries(file, {{"3D/3dmodel.model", outText.toStdString()}}, why);
}

bool PrusaSlicer::projectRenamed(const std::string& file, const std::string& oldName, const std::string& newName,
                                 std::string& why) const {
    auto esc = [](const std::string& v) { return QString::fromStdString(v).toHtmlEscaped(); };
    std::map<std::string, std::string> entries;
    std::string model, config;
    if (!io::readZipEntry(file, "3D/3dmodel.model", model)) {
        why = "it has no 3D/3dmodel.model";
        return false;
    }
    QString m = QString::fromStdString(model);
    const QString before = m;
    for (const char* key : {"Title", "Description"})
        m.replace(QString("<metadata name=\"%1\">%2</metadata>").arg(key, esc(oldName)),
                  QString("<metadata name=\"%1\">%2</metadata>").arg(key, esc(newName)));
    if (m != before) entries["3D/3dmodel.model"] = m.toStdString();
    if (io::readZipEntry(file, "Metadata/Slic3r_PE_model.config", config)) {
        QString c = QString::fromStdString(config);
        const QString was = c;
        const std::string ext = "." + projectExtension();
        c.replace("key=\"source_file\" value=\"" + esc(oldName + ext) + "\"", "key=\"source_file\" value=\"" + esc(newName + ext) + "\"");
        if (c != was) entries["Metadata/Slic3r_PE_model.config"] = c.toStdString();
    }
    if (entries.empty()) return true;
    return replaceZipEntries(file, entries, why);
}

} // namespace rc::slicer
