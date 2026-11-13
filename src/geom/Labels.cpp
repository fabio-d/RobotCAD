#include <TopExp_Explorer.hxx>
#include <BRepBuilderAPI_ModifyShape.hxx>
#include "geom/Labels.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeShape.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Pln.hxx>

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <stdexcept>

namespace rc::geom {

std::string FaceLabel::text() const {
    std::string s = instance.empty() ? "" : instance + "/";
    s += feature;
    // A replaced edge's label (fillet, chamfer) is bracketed: it contains colons and a bar.
    if (!entity.empty()) s += ":" + (entity.find(" | ") != std::string::npos ? "[" + entity + "]" : entity);
    return s + ":" + role;
}

std::string labelSetText(const LabelSet& s) {
    if (s.empty()) return "(unlabelled)";
    std::string out;
    for (size_t i = 0; i < s.size(); ++i) out += (i ? " + " : "") + s[i].text();
    return out;
}

const LabelSet* FaceLabels::find(const TopoDS_Shape& face) const {
    int i = faces.FindIndex(face);
    return i > 0 ? &labels[size_t(i - 1)] : nullptr;
}

namespace {

void normalise(LabelSet& s) {
    std::sort(s.begin(), s.end());
    s.erase(std::unique(s.begin(), s.end()), s.end());
}

std::shared_ptr<FaceLabels> emptyFor(const TopoDS_Shape& shape) {
    auto out = std::make_shared<FaceLabels>();
    TopExp::MapShapes(shape, TopAbs_FACE, out->faces);
    out->labels.resize(size_t(out->faces.Extent()));
    return out;
}

} // namespace

FaceLabelsPtr labelFaces(const TopoDS_Shape& shape, const std::function<LabelSet(const TopoDS_Face&)>& of) {
    auto out = emptyFor(shape);
    for (int i = 1; i <= out->faces.Extent(); ++i) {
        out->labels[size_t(i - 1)] = of(TopoDS::Face(out->faces(i)));
        normalise(out->labels[size_t(i - 1)]);
    }
    return out;
}

FaceLabelsPtr carryLabels(BRepBuilderAPI_MakeShape& op, const std::vector<LabelledShape>& inputs, const TopoDS_Shape& result) {
    auto out = emptyFor(result);
    for (auto& in : inputs) {
        if (!in.labels) continue;
        for (int i = 1; i <= in.labels->faces.Extent(); ++i) {
            const TopoDS_Shape& f = in.labels->faces(i);
            const LabelSet& ls = in.labels->labels[size_t(i - 1)];
            if (ls.empty()) continue;
            auto add = [&](const TopoDS_Shape& img) {
                int k = out->faces.FindIndex(img);
                if (k > 0) {
                    auto& dst = out->labels[size_t(k - 1)];
                    dst.insert(dst.end(), ls.begin(), ls.end());
                }
            };
            bool deleted = false;
            try { deleted = op.IsDeleted(f); } catch (...) {}
            if (deleted) continue;
            const TopTools_ListOfShape* mods = nullptr;
            try { mods = &op.Modified(f); } catch (...) {}
            if (mods && !mods->IsEmpty()) {
                for (TopTools_ListOfShape::Iterator it(*mods); it.More(); it.Next())
                    if (it.Value().ShapeType() == TopAbs_FACE) add(it.Value());
            } else if (out->faces.FindIndex(f) > 0) {
                add(f);   // unchanged: the face itself is in the result
            } else if (auto* mod = dynamic_cast<BRepBuilderAPI_ModifyShape*>(&op)) {
                // A shape modification (draft) reports its images through ModifiedShape only.
                try {
                    TopoDS_Shape img = mod->ModifiedShape(f);
                    for (TopExp_Explorer ex(img, TopAbs_FACE); ex.More(); ex.Next()) add(ex.Current());
                } catch (...) {
                }
            }
        }
    }
    for (auto& s : out->labels) normalise(s);
    return out;
}

FaceLabelsPtr restrictLabels(const FaceLabels& all, const TopoDS_Shape& part) {
    auto out = emptyFor(part);
    for (int i = 1; i <= out->faces.Extent(); ++i)
        if (auto* ls = all.find(out->faces(i))) out->labels[size_t(i - 1)] = *ls;
    return out;
}

FaceLabelsPtr prefixLabels(const FaceLabels& in, const TopoDS_Shape& placedShape, const std::string& instance) {
    // A placed copy has the same structure, so faces correspond one to one in
    // MapShapes order.
    auto out = emptyFor(placedShape);
    if (out->faces.Extent() != in.faces.Extent()) return out;
    for (size_t i = 0; i < out->labels.size(); ++i) {
        LabelSet s = in.labels[i];
        for (auto& l : s) l.instance = l.instance.empty() ? instance : instance + "/" + l.instance;
        normalise(s);
        out->labels[i] = std::move(s);
    }
    return out;
}

std::string EdgeInfo::text() const {
    std::string s = a + " | " + b;
    if (ofPair > 1) s += " #" + std::to_string(index);
    return s;
}

void faceInfo(const TopoDS_Face& f, std::string& type, double& area, std::array<double, 3>& centre,
              std::array<double, 3>* normal) {
    GProp_GProps g;
    BRepGProp::SurfaceProperties(f, g);
    area = g.Mass();
    gp_Pnt c = g.CentreOfMass();
    centre = {c.X(), c.Y(), c.Z()};
    type = "other";
    try {
        BRepAdaptor_Surface s(f);
        switch (s.GetType()) {
        case GeomAbs_Plane: {
            type = "plane";
            if (normal) {
                gp_Dir n = s.Plane().Axis().Direction();
                if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
                *normal = {n.X(), n.Y(), n.Z()};
            }
            break;
        }
        case GeomAbs_Cylinder: type = "cylinder"; break;
        case GeomAbs_Cone: type = "cone"; break;
        case GeomAbs_Sphere: type = "sphere"; break;
        case GeomAbs_Torus: type = "torus"; break;
        case GeomAbs_BSplineSurface:
        case GeomAbs_BezierSurface: type = "freeform"; break;
        case GeomAbs_SurfaceOfRevolution: type = "revolution"; break;
        case GeomAbs_SurfaceOfExtrusion: type = "extrusion"; break;
        default: break;
        }
    } catch (...) {
    }
}

void edgeInfo(const TopoDS_Edge& e, std::string& type, double& length, std::array<double, 3>& centre) {
    GProp_GProps g;
    BRepGProp::LinearProperties(e, g);
    length = g.Mass();
    gp_Pnt c = g.CentreOfMass();
    centre = {c.X(), c.Y(), c.Z()};
    type = "other";
    try {
        BRepAdaptor_Curve cv(e);
        switch (cv.GetType()) {
        case GeomAbs_Line: type = "line"; break;
        case GeomAbs_Circle: type = "circle"; break;
        case GeomAbs_Ellipse: type = "ellipse"; break;
        case GeomAbs_BSplineCurve:
        case GeomAbs_BezierCurve: type = "freeform"; break;
        default: break;
        }
    } catch (...) {
    }
}

namespace {
// Stable order of geometric items: by rounded centre.
bool centreLess(const std::array<double, 3>& a, const std::array<double, 3>& b) {
    for (int k = 0; k < 3; ++k) {
        double x = std::round(a[size_t(k)] * 1e4), y = std::round(b[size_t(k)] * 1e4);
        if (x != y) return x < y;
    }
    return false;
}
} // namespace

std::vector<EdgeInfo> labelEdges(const TopoDS_Shape& shape, const FaceLabels& labels) {
    TopTools_IndexedDataMapOfShapeListOfShape anc;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, anc);
    struct Raw {
        EdgeInfo info;
        std::array<double, 3> centre;
    };
    std::vector<Raw> raw;
    for (int i = 1; i <= anc.Extent(); ++i) {
        const TopoDS_Edge& e = TopoDS::Edge(anc.FindKey(i));
        if (BRep_Tool::Degenerated(e)) continue;
        std::vector<int> faces;
        for (TopTools_ListOfShape::Iterator it(anc(i)); it.More(); it.Next()) {
            int k = labels.faces.FindIndex(it.Value());
            if (k > 0 && std::find(faces.begin(), faces.end(), k) == faces.end()) faces.push_back(k);
        }
        if (faces.size() != 2) continue;   // a seam (one face on both sides) or a free edge
        Raw r;
        r.info.edge = e;
        std::string ta = labelSetText(labels.labels[size_t(faces[0] - 1)]);
        std::string tb = labelSetText(labels.labels[size_t(faces[1] - 1)]);
        if (tb < ta) {
            std::swap(ta, tb);
            std::swap(faces[0], faces[1]);
        }
        r.info.faceA = faces[0];
        r.info.faceB = faces[1];
        r.info.a = ta;
        r.info.b = tb;
        std::string type;
        double len;
        edgeInfo(e, type, len, r.centre);
        raw.push_back(r);
    }
    std::stable_sort(raw.begin(), raw.end(), [](const Raw& x, const Raw& y) {
        if (x.info.a != y.info.a) return x.info.a < y.info.a;
        if (x.info.b != y.info.b) return x.info.b < y.info.b;
        return centreLess(x.centre, y.centre);
    });
    std::vector<EdgeInfo> out;
    for (size_t i = 0; i < raw.size();) {
        size_t j = i;
        while (j < raw.size() && raw[j].info.a == raw[i].info.a && raw[j].info.b == raw[i].info.b) ++j;
        for (size_t k = i; k < j; ++k) {
            EdgeInfo e = raw[k].info;
            e.index = int(k - i + 1);
            e.ofPair = int(j - i);
            out.push_back(e);
        }
        i = j;
    }
    return out;
}

// ---------------------------------------------------------------------------
// Queries
// ---------------------------------------------------------------------------

bool FaceSelector::matches(const FaceLabel& l) const {
    if (instance && l.instance != *instance) return false;
    if (feature && l.feature != *feature) return false;
    if (role && l.role != *role) return false;
    if (entity && l.entity != *entity && l.entity.rfind(*entity + ".", 0) != 0) return false;
    return true;
}

bool FaceSelector::matches(const LabelSet& s) const {
    for (auto& l : s)
        if (matches(l)) return true;
    return false;
}

std::string FaceSelector::text() const {
    std::string s = "{";
    auto add = [&](const char* k, const std::optional<std::string>& v) {
        if (!v) return;
        if (s.size() > 1) s += ", ";
        s += std::string(k) + ": \"" + *v + "\"";
    };
    add("instance", instance);
    add("feature", feature);
    add("entity", entity);
    add("role", role);
    return s + "}";
}

std::string QueryDef::countText() const {
    if (any) return "at least one";
    return "exactly " + std::to_string(count);
}

namespace {

QJsonObject selectorJson(const FaceSelector& s) {
    QJsonObject o;
    if (s.instance) o["instance"] = QString::fromStdString(*s.instance);
    if (s.feature) o["feature"] = QString::fromStdString(*s.feature);
    if (s.entity) o["entity"] = QString::fromStdString(*s.entity);
    if (s.role) o["role"] = QString::fromStdString(*s.role);
    return o;
}

FaceSelector selectorFrom(const QJsonObject& o, const std::string& where) {
    FaceSelector s;
    for (auto it = o.begin(); it != o.end(); ++it) {
        std::string k = it.key().toStdString();
        if (!it.value().isString())
            throw std::invalid_argument(where + ": `" + k + "` must be a string");
        std::string v = it.value().toString().toStdString();
        if (k == "instance") s.instance = v;
        else if (k == "feature") s.feature = v;
        else if (k == "entity") s.entity = v;
        else if (k == "role") {
            if (v != "side" && v != "start" && v != "end" && v != "fillet" && v != "chamfer")
                throw std::invalid_argument(where + ": role must be side, start, end, fillet or chamfer, not \"" + v + "\"");
            s.role = v;
        } else
            throw std::invalid_argument(where + ": unknown field `" + k + "`; a face selector has instance, feature, entity and role");
    }
    return s;
}

QJsonValue refJson(const FaceRef& r) {
    if (auto* n = std::get_if<std::string>(&r)) return QString::fromStdString(*n);
    return selectorJson(std::get<FaceSelector>(r));
}

FaceRef refFrom(const QJsonValue& v, const std::string& where) {
    if (v.isString()) return v.toString().toStdString();
    if (v.isObject()) return selectorFrom(v.toObject(), where);
    throw std::invalid_argument(where + ": a face is the name of a faces query or a selector object");
}

} // namespace

std::string queryToText(const QueryDef& q) {
    QJsonObject o;
    if (q.kind == "faces") {
        o = selectorJson(q.select);
    } else if (q.mode == "between") {
        QJsonArray a;
        for (auto& r : q.refs) a.append(refJson(r));
        o["between"] = a;
    } else {
        o["of"] = q.refs.empty() ? QJsonValue() : refJson(q.refs[0]);
    }
    if (q.any) o["count"] = "any";
    else if (q.count != 1) o["count"] = q.count;
    return QJsonDocument(o).toJson(QJsonDocument::Compact).toStdString();
}

QueryDef parseQuery(const std::string& kind, const std::string& text) {
    QueryDef q;
    q.kind = kind;
    QJsonParseError err;
    auto doc = QJsonDocument::fromJson(QByteArray::fromStdString(text), &err);
    if (!doc.isObject()) throw std::invalid_argument("the query is not a JSON object: " + err.errorString().toStdString());
    QJsonObject o = doc.object();
    QJsonValue count = o.take("count");
    if (count.isString() && count.toString() == "any") q.any = true;
    else if (count.isDouble() && count.toDouble() >= 1 && count.toDouble() == std::floor(count.toDouble())) q.count = count.toInt();
    else if (!count.isUndefined()) throw std::invalid_argument("count must be a whole number of at least 1, or \"any\"");
    if (kind == "faces") {
        q.select = selectorFrom(o, "faces");
    } else if (kind == "edges") {
        if (o.contains("between") == o.contains("of"))
            throw std::invalid_argument("an edges query has exactly one of `between: [face, face]` or `of: face`");
        if (o.contains("between")) {
            q.mode = "between";
            QJsonArray a = o.take("between").toArray();
            if (a.size() != 2) throw std::invalid_argument("`between` takes exactly two faces");
            for (auto v : a) q.refs.push_back(refFrom(v, "between"));
        } else {
            q.mode = "of";
            q.refs.push_back(refFrom(o.take("of"), "of"));
        }
        if (!o.isEmpty())
            throw std::invalid_argument("unknown field `" + o.begin().key().toStdString() + "` in an edges query");
    } else {
        throw std::invalid_argument("a query is `faces` or `edges`");
    }
    return q;
}

std::vector<QueryMatch> evaluateQuery(const QueryDef& q, const std::vector<QueryBody>& bodies, const QueryLookup& lookup) {
    std::vector<QueryMatch> out;
    auto faceSel = [&](const FaceRef& r, int depth) -> FaceSelector {
        if (auto* s = std::get_if<FaceSelector>(&r)) return *s;
        const std::string& name = std::get<std::string>(r);
        auto d = lookup ? lookup(name) : std::nullopt;
        if (!d) throw std::invalid_argument("there is no faces query `" + name + "`");
        if (d->kind != "faces") throw std::invalid_argument("`" + name + "` is an edges query; a face is needed here");
        (void)depth;
        return d->select;
    };
    for (size_t b = 0; b < bodies.size(); ++b) {
        const QueryBody& body = bodies[b];
        if (!body.labels) continue;
        if (q.kind == "faces") {
            for (int i = 1; i <= body.labels->faces.Extent(); ++i) {
                const LabelSet& ls = body.labels->labels[size_t(i - 1)];
                if (!q.select.matches(ls)) continue;
                QueryMatch m;
                m.body = b;
                m.face = i;
                m.shape = body.labels->faces(i);
                m.label = labelSetText(ls);
                faceInfo(TopoDS::Face(m.shape), m.surface, m.size, m.centre);
                out.push_back(m);
            }
            continue;
        }
        FaceSelector a = faceSel(q.refs[0], 0);
        std::optional<FaceSelector> c;
        if (q.mode == "between") c = faceSel(q.refs[1], 0);
        for (auto& e : labelEdges(body.shape, *body.labels)) {
            const LabelSet& la = body.labels->labels[size_t(e.faceA - 1)];
            const LabelSet& lb = body.labels->labels[size_t(e.faceB - 1)];
            bool hit = c ? ((a.matches(la) && c->matches(lb)) || (a.matches(lb) && c->matches(la)))
                         : (a.matches(la) || a.matches(lb));
            if (!hit) continue;
            QueryMatch m;
            m.body = b;
            m.shape = e.edge;
            m.label = e.text();
            edgeInfo(e.edge, m.surface, m.size, m.centre);
            out.push_back(m);
        }
    }
    return out;
}

std::string describeMatches(const std::vector<QueryMatch>& m, size_t limit) {
    auto num = [](double v) {
        char buf[40];
        std::snprintf(buf, sizeof buf, "%.4g", std::fabs(v) < 1e-6 ? 0.0 : v);
        return std::string(buf);
    };
    std::string s;
    for (size_t i = 0; i < m.size() && i < limit; ++i)
        s += "\n  " + m[i].label + " (" + m[i].surface + ") at (" + num(m[i].centre[0]) + ", " + num(m[i].centre[1]) + ", " +
             num(m[i].centre[2]) + ")";
    if (m.size() > limit) s += "\n  ... and " + std::to_string(m.size() - limit) + " more";
    return s;
}

} // namespace rc::geom
