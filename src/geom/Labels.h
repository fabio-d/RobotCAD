// Provenance labels of faces and edges [LBL-*], and query anchors over them
// [ANC-4, QRY-*].
//
// Every face of a built body carries the labels of where it came from: the
// instance path, the feature, the sketch entity and the role (side, start, end;
// fillet and chamfer faces name the edge they replaced). Labels are attached
// when a feature creates a face and carried through every later kernel
// operation from that operation's history (modified, deleted) [LBL-3]. A face
// split by an operation gives several faces with the same label [LBL-4]; faces
// merged into one keep every label they had.
//
// An edge is labelled by the faces that meet there [LBL-2].
#pragma once

#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

class BRepBuilderAPI_MakeShape;

namespace rc::geom {

struct FaceLabel {
    std::string instance;   // instance path below the built Component; "" for its own features
    std::string feature;
    std::string entity;     // sketch entity ("outline.top"); for fillet/chamfer faces the replaced edge
    std::string role;       // side | start | end | fillet | chamfer
    // "[instance/]feature:entity:role", or "[instance/]feature:role" without an entity.
    std::string text() const;
    auto operator<=>(const FaceLabel&) const = default;
};
using LabelSet = std::vector<FaceLabel>;   // sorted, unique; empty = unlabelled
std::string labelSetText(const LabelSet& s); // labels joined with " + ", or "(unlabelled)"

// Labels of the faces of one shape, in TopExp::MapShapes order.
struct FaceLabels {
    TopTools_IndexedMapOfShape faces;       // 1-based
    std::vector<LabelSet> labels;           // 0-based, aligned with faces
    const LabelSet* find(const TopoDS_Shape& face) const;
};
using FaceLabelsPtr = std::shared_ptr<const FaceLabels>;

// Labels for a freshly made shape: `of` gives the labels of each face.
FaceLabelsPtr labelFaces(const TopoDS_Shape& shape, const std::function<LabelSet(const TopoDS_Face&)>& of);

// Carries labels through a kernel operation [LBL-3]: every face of `result`
// that is an input face, or an image of one (modified), gets that face's labels.
struct LabelledShape {
    TopoDS_Shape shape;
    FaceLabelsPtr labels;
};
FaceLabelsPtr carryLabels(BRepBuilderAPI_MakeShape& op, const std::vector<LabelledShape>& inputs, const TopoDS_Shape& result);

// The labels of a part of a labelled shape (one solid of a compound).
FaceLabelsPtr restrictLabels(const FaceLabels& all, const TopoDS_Shape& part);

// Adds an instance level in front of every label (a child seen from its parent).
FaceLabelsPtr prefixLabels(const FaceLabels& in, const TopoDS_Shape& placedShape, const std::string& instance);

// Edges of a labelled shape with their labels [LBL-2]: the label sets of the two
// faces that meet there; `index` (1, 2, ...) tells apart separate edges between
// the same two faces. Seam and degenerate edges are left out.
struct EdgeInfo {
    TopoDS_Edge edge;
    int faceA = 0, faceB = 0;               // 1-based indices into FaceLabels::faces
    int index = 1;
    int ofPair = 1;                         // how many edges join the same two label sets
    std::string text() const;               // "A | B", "A | B #2"
    std::string a, b;                       // the two label set texts, sorted
};
std::vector<EdgeInfo> labelEdges(const TopoDS_Shape& shape, const FaceLabels& labels);

// ---------------------------------------------------------------------------
// Queries [QRY-*]
// ---------------------------------------------------------------------------

struct FaceSelector {
    std::optional<std::string> instance, feature, entity, role;
    bool matches(const FaceLabel& l) const;
    bool matches(const LabelSet& s) const;
    std::string text() const;               // {feature: "x", role: "side"}
    bool empty() const { return !instance && !feature && !entity && !role; }
};

// A face reference inside an edge query: a named faces query, or an inline selector.
using FaceRef = std::variant<std::string, FaceSelector>;

struct QueryDef {
    std::string kind = "faces";             // faces | edges
    FaceSelector select;                    // faces
    std::string mode;                       // edges: between | of
    std::vector<FaceRef> refs;              // edges: two refs (between) or one (of)
    int count = 1;                          // expected count; 0 with `any`
    bool any = false;                       // at least one
    std::string countText() const;         // "exactly 1", "exactly 3", "at least one"
    bool countOk(size_t n) const { return any ? n >= 1 : n == size_t(count); }
};

// Definition text as stored in the file (compact JSON) and back. parseQuery
// throws std::invalid_argument with a readable reason.
std::string queryToText(const QueryDef& q);
QueryDef parseQuery(const std::string& kind, const std::string& text);

// One candidate body for a query.
struct QueryBody {
    std::string key;                        // body path, e.g. "body" or "lid/shell"
    TopoDS_Shape shape;
    FaceLabelsPtr labels;
};

struct QueryMatch {
    size_t body = 0;                        // index into the candidate bodies
    int face = 0;                           // faces: 1-based face index
    TopoDS_Shape shape;                     // the face or the edge
    std::string label;                      // the face's label set text, or the edge label
    std::array<double, 3> centre{};         // area or length centroid
    std::string surface;                    // plane | cylinder | cone | sphere | torus | other (faces); line | circle | other (edges)
    double size = 0;                        // area (mm2) or length (mm)
};

// Resolves a named faces query (for edge refs); nullopt if there is none.
using QueryLookup = std::function<std::optional<QueryDef>(const std::string& name)>;

// Every match of the query among the bodies, in a stable order. Throws
// std::invalid_argument for a reference to a query that does not exist.
std::vector<QueryMatch> evaluateQuery(const QueryDef& q, const std::vector<QueryBody>& bodies, const QueryLookup& lookup);

// One line per match: "label at (x, y, z)" for count-mismatch messages [QRY-4].
std::string describeMatches(const std::vector<QueryMatch>& m, size_t limit = 12);

// Surface type, area and centroid of a face; type and length of an edge.
void faceInfo(const TopoDS_Face& f, std::string& type, double& area, std::array<double, 3>& centre,
              std::array<double, 3>* normal = nullptr);
void edgeInfo(const TopoDS_Edge& e, std::string& type, double& length, std::array<double, 3>& centre);

} // namespace rc::geom
