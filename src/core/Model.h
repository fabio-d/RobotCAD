// The design model: plain, explicit data [PRI-6]. No executable code, no
// generated identifiers [XML-1]; everything is identified by name.
//
// Values are stored in internal units (mm, rad) where they are numbers, and as
// expression text where they are expressions [XML-4].
#pragma once

#include <map>
#include <set>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rc {

// ---------------------------------------------------------------------------
// Members of a Component
// ---------------------------------------------------------------------------

struct MemberBase {
    std::string name;
    std::string doc;
    std::string requires_;           // `requires` condition over parameters [PAR-3]; empty = always
    std::vector<std::string> notes;  // free text, searchable [NAME-4]
};

// [PAR-1] A template value bound at instantiation. Flows down.
struct Parameter : MemberBase {
    std::string type = "number";     // number | boolean | enum | enum_set
    std::string unit;                // number only
    std::vector<std::string> values; // enum, enum_set: allowed values
    std::string defaultText;         // number/boolean: expression; enum: a value; enum_set: comma list
};

// [DIM-1] A continuous value with a unit, found by solving.
struct Dimension : MemberBase {
    std::string unit = "mm";
    double defaultValue = 0.0;       // internal units (mm, rad)
};

enum class EntityKind { Point, Line, Circle, Arc, Bezier, ExpressionCurve, Rectangle };
const char* entityKindName(EntityKind k);
std::optional<EntityKind> entityKindFromName(const std::string& s);

// [SK-2] A sketch entity. `start` holds the starting geometry (sketch coordinates,
// internal units); the solver moves from there. Layouts:
//   Point  [x, y]            Line [x1, y1, x2, y2]      Circle [cx, cy, r]
//   Arc    [cx, cy, r, a0, a1] (counter-clockwise from a0 to a1)
//   Bezier [x0, y0, x1, y1, ...] control points, degree = count - 1
//   Rectangle [x0, y0, x1, y1]: axis-aligned in the sketch, corner (x0, y0) bottom-left, (x1, y1) top-right
//   ExpressionCurve: no unknowns; x(t), y(t) over [t0, t1]
struct SketchEntity : MemberBase {
    EntityKind kind = EntityKind::Point;
    std::vector<double> start;
    bool construction = false;        // construction geometry is never part of a profile
    std::string xExpr, yExpr;         // ExpressionCurve
    std::string tFrom = "0", tTo = "1";
    std::string tolerance = "0.01mm";
};

// A constraint. `type` is one of the sketch constraint types or "equation".
// `refs` name entities or points; `value` is an expression (distance, angle,
// radius, offset) or the equation text.
struct Constraint : MemberBase {
    std::string type;
    std::vector<std::string> refs;
    std::string value;
};

struct Sketch : MemberBase {
    std::string plane = "origin.xy";  // a plane anchor [SK-1]
    std::vector<SketchEntity> entities;   // kept sorted by name
    std::vector<Constraint> constraints;  // in order of addition
    const SketchEntity* entity(const std::string& n) const;
    SketchEntity* entity(const std::string& n);
};

// [FT-7] One section of a loft: a closed loop of a sketch, or a point anchor (first or last only).
struct LoftSection {
    std::string sketch;
    std::string profile;               // an entity of the loop; empty = the sketch's only loop
    std::string point;                 // a point anchor instead of a sketch: the loft ends in a tip
    auto operator<=>(const LoftSection&) const = default;
};

// [FT-*] A feature: extrude, revolve, sweep (a profile along a path), loft, fillet, chamfer, bevel.
struct Feature : MemberBase {
    std::string type = "extrude";
    std::string sketch;                // the profile's sketch (none for fillet and chamfer)
    std::vector<std::string> profile;  // loops used, each named by one of its entities [SK-5]
    std::string distance;              // expression
    bool symmetric = false;
    bool reverse = false;
    std::string extent = "distance";   // distance | through
    std::string layer;
    std::string axis;                  // revolve: a sketch line, x_axis / y_axis of the sketch, or an axis anchor
    std::string angle;                 // revolve: expression, empty = a full turn; bevel: the tilt
    std::string taper;                 // extrude: draft angle expression, empty = straight [FT-1]
    std::vector<LoftSection> sections; // loft: in order [FT-7]
    bool ruled = false;                // loft: flat faces between sections
    std::vector<std::string> faces;    // bevel: faces query anchors [FT-8]
    std::string hinge;                 // bevel: a faces query (one planar face) or a plane anchor
    std::vector<std::string> edges;    // fillet, chamfer: edges query anchors [FT-4]
    std::string radius;                // fillet: radius expression
    std::string pathSketch;            // sweep: the sketch holding the path
    std::vector<std::string> path;     // sweep: the path's entities, in order from its start [FT-3]
    int step = 0;                      // [BLD-1] position in the build order, shared with modifiers
};

// [LAY-*]
struct Layer : MemberBase {
    std::string kind = "material";     // material | construction
    std::string material;              // qualified name of a material element
    std::string role;                  // construction: operand | keep_out
    // Child layers this layer collects and fuses with its own geometry, e.g.
    // "cyl.solid" (an instance's exposed layer). Nothing fuses unless listed here.
    std::vector<std::string> merge;
    double meshTolerance = 0;          // [MESH-1] mm; 0 = the Component's
    // [BOM-4] The face its printed parts lie on the bed with: a faces anchor of the Component (one planar
    // face); empty = the largest planar face the part can stand on.
    std::string printFace;
};

// [MOD-*] A modifier: cuts (or intersects) target layers with an operand.
// Modifiers apply in file order, after features and layer merges.
struct Modifier : MemberBase {
    std::string op = "cut";            // cut | intersect
    std::string operand;               // own layer, or an instance's exposed layer ("servo.screw_clearance")
    std::vector<std::string> targets;  // own layers or instances' exposed layers
    int step = 0;                      // [BLD-1] position in the build order, shared with features
};

// [ANC-*] An anchor. The definition is text in the anchor vocabulary (guide "anchors").
struct Anchor : MemberBase {
    std::string type = "frame";        // point | axis | plane | frame | curve | surface
    std::string definition;
};

// [CHK-1] A declared check.
struct Check : MemberBase {
    std::string expression;
};

// [INS-*] An instance of another Component: an object of that class. Its
// placement (six unknowns) is solved in this Component from the mates.
// [PAR-*] An instance's parameter values, in the template's declaration order (as the template lists
// its parameters: Bolt<length, diameter>), so they read the same everywhere.
class Bindings {
public:
    using Entry = std::pair<std::string, std::string>;   // parameter -> expression over the parent's parameters
    const std::string* find(const std::string& param) const {
        for (auto& e : entries_)
            if (e.first == param) return &e.second;
        return nullptr;
    }
    // Sets one, placed by `order` (the template's parameter names, in declaration order).
    void set(const std::string& param, const std::string& value, const std::vector<std::string>& order = {}) {
        for (auto& e : entries_)
            if (e.first == param) { e.second = value; return; }
        auto rank = [&](const std::string& p) {
            for (size_t i = 0; i < order.size(); ++i)
                if (order[i] == p) return i;
            return order.size();
        };
        auto at = entries_.begin();
        while (at != entries_.end() && rank(at->first) <= rank(param)) ++at;
        entries_.insert(at, {param, value});
    }
    bool erase(const std::string& param) {
        for (auto it = entries_.begin(); it != entries_.end(); ++it)
            if (it->first == param) { entries_.erase(it); return true; }
        return false;
    }
    bool empty() const { return entries_.empty(); }
    size_t size() const { return entries_.size(); }
    auto begin() const { return entries_.begin(); }
    auto end() const { return entries_.end(); }
    auto begin() { return entries_.begin(); }
    auto end() { return entries_.end(); }
    bool operator==(const Bindings&) const = default;

private:
    std::vector<Entry> entries_;
};

struct Instance : MemberBase {
    std::string component;                         // qualified name of the instantiated Component
    Bindings bindings;                             // parameter -> expression over this Component's parameters
    bool reference = false;                        // [INS-4] shown and measurable, never part of the product
    std::string pose;                              // [JX-4] pinned to this pose of the child: rigid here
    // [MIR-1] Mirrored across this plane of the child's own origin frame ("origin.xy", "origin.xz" or
    // "origin.yz"); empty = not mirrored. Its frames are left-handed mirrored frames [MIR-2].
    std::string mirror;
};

// [JNT-1] A joint: a relation between the links that carry anchors a and b
// (two frames). b's frame is a's frame moved by the joint variables. It creates
// no geometry. Values are runtime state, never stored [JNT-10].
struct JointRange {
    bool bounded = true;
    double lo = 0.0, hi = 0.0;       // internal units (rad, mm)
};
struct Joint : MemberBase {
    std::string type = "revolute";   // revolute | prismatic | cylindrical | spherical | universal | planar | free
    std::string a, b;                // frame anchors
    bool motor = false;              // [JNT-5] a flag only
    double torque = 0;               // [JNT-11] a motor's limit: N m (angles) or N (slides), per variable; 0 = not known
    std::map<std::string, JointRange> ranges;   // by variable ("" for one-variable joints)
};

// The variables of a joint type, in order: suffix ("" for the joint's own name) and kind.
struct JointVariable {
    std::string suffix;              // "", or "x", "angle", ... (path "<joint>.<suffix>")
    bool angle = true;
    std::string meaning;             // for docs and reports
};
const std::vector<JointVariable>* jointVariables(const std::string& type);   // nullptr: unknown type
const std::vector<std::string>& jointTypes();

// [POSE-1] A named set of joint values. An entry sets a joint (by own name,
// exposed name or "instance.exposed_joint"), or names a pose of a child instance [POSE-5].
struct PoseEntry {
    std::string joint;               // joint reference, or empty
    double value = 0.0;              // internal units
    std::string instance, pose;      // a child instance and one of its poses
};
struct Pose : MemberBase {
    std::vector<PoseEntry> entries;
};

// [BP-1] A blueprint: a reference image (a technical drawing) the Component carries, to trace
// geometry over. Not geometry: never built, exported or checked. The image bytes are kept as
// added (saved next to the Component as <Name>.blueprint.<name>.<format>). Image coordinates
// are normalised: (0, 0) the top-left corner of the whole file, (1, 1) the bottom-right.
struct Blueprint : MemberBase {
    std::string on;                          // a standard view (front, back, left, right, top, bottom) or a frame anchor
    std::string format;                      // png, jpg, ... (the file's own format)
    std::shared_ptr<const std::string> bytes;
    int pixelWidth = 0, pixelHeight = 0;     // the whole file
    double width = 0;                        // mm: what the whole file's width spans in the world
    std::vector<double> scalePoints;         // empty, or u1 v1 u2 v2 distance_mm: how `width` was found
    double originU = 0.5, originV = 0.5;     // the image point placed at the plane's origin
    double crop[4] = {0, 0, 1, 1};           // u0 v0 u1 v1: the part of the image shown
    double opacity = 0.6;
    double mmPerPixel() const { return pixelWidth > 0 ? width / pixelWidth : 0; }
};

// [CAB-1] A cable definition: the Component that carries it is the cable's library entry. Its section is a
// sketch of circles, one per wire, on a plane normal to the Component's X axis (origin.yz): the cable runs
// along X, its ribbon is across Y. Each wire names a circle of that sketch and a material.
struct CableWire {
    std::string entity;              // a circle of the section sketch
    std::string material;            // qualified name of a material element (its colour)
    bool operator==(const CableWire&) const = default;
};
struct CableDef {
    std::string section;             // the section sketch
    std::vector<CableWire> wires;    // in declaration order
    // [CAB-6] Limits, from the datasheet; empty = not checked. Bend radii are length expressions (the innermost
    // wire's centre line); max twist in deg per mm.
    std::string minBendFlat, minBendEdgewise, maxTwist;
    bool operator==(const CableDef&) const = default;
};

// [CAB-2] A route: a cable laid through frames of this Component (own anchors or anchors its instances
// expose). The path is straight between the frames' origins and turns at each corner `via` on an arc of the given
// bend radius (the frame is the corner the arc rounds, not a point on the cable); [CAB-7] it passes through a
// through `via` along its X, as a curve to a neighbouring through frame or end. The frames' Y axes give the
// ribbon's direction across; the cable twists evenly between them. A route is not part of the product (no BOM);
// check_design tests its wires and limits [CAB-6].
struct RouteVia {
    std::string anchor;              // a frame anchor
    std::string bendRadius;          // expression (length): a corner the cable turns at (empty for a through frame)
    bool through = false;            // [CAB-7] the cable passes through the origin along +X (no bend radius)
    bool operator==(const RouteVia&) const = default;
};
struct Route : MemberBase {
    std::string cable;               // qualified name of a Component with a cable definition
    std::string from, to;            // frame anchors: the cable's two ends
    std::vector<RouteVia> via;       // in order from `from`
    std::string length;              // [CAB-6] expression: the physical cable's length (empty: made to measure, not checked)
};

// [EXP-*] An exposure: makes a member (or a child's exposed member) public, optionally renamed.
struct Exposure {
    std::string kind;                  // dimension | anchor | layer | joint
    std::string member;                // path of the member inside this Component
    std::string as;                    // public name
    std::string requires_;
    // Joints [JX-2, JX-3]: `remap` ("pan = shaft - 90deg") makes the exposed value
    // +-inner + offset; an optional narrower range in exposed units (internal: rad, mm).
    std::string remap;
    bool narrowed = false;
    double lo = 0.0, hi = 0.0;
};

// ---------------------------------------------------------------------------
// Elements
// ---------------------------------------------------------------------------

// [BOM-1] The allowed values of Component::supplyMethod and ::manufacturingProcess.
inline bool isSupplyMethod(const std::string& s) { return s == "purchased" || s == "manufactured" || s == "none"; }
inline bool isManufacturingProcess(const std::string& s) {
    return s == "fdm" || s == "resin" || s == "laser" || s == "cnc" || s == "other";
}

struct Component {
    std::string qualifiedName;
    std::string doc;
    std::vector<std::string> notes;
    std::vector<Parameter> parameters;     // sorted by name
    std::vector<Dimension> dimensions;     // sorted by name
    std::vector<Anchor> anchors;           // sorted by name
    std::vector<Layer> layers;             // sorted by name
    std::vector<Sketch> sketches;          // sorted by name
    std::vector<Instance> instances;       // sorted by name
    std::vector<Feature> features;         // in order
    std::vector<Modifier> modifiers;       // in order [MOD-3]
    std::vector<Constraint> constraints;   // Component-level (equations), in order
    std::vector<Check> checks;             // sorted by name
    std::vector<Exposure> exposures;       // sorted by public name
    std::vector<Joint> joints;             // sorted by name
    std::vector<Pose> poses;               // sorted by name
    std::vector<Blueprint> blueprints;     // sorted by name [BP-1]
    std::vector<Route> routes;             // sorted by name [CAB-2]
    std::optional<CableDef> cable;         // [CAB-1] this Component defines a cable
    // [MESH-1] Display and export mesh tolerance (chordal deviation), mm; 0 = the default, 0.05 mm,
    // which suits small parts only: a body much larger than its tolerance is refused [MESH-2].
    double meshTolerance = 0;
    // [BOM-1..3] How the thing is obtained (PLAN_BOM.md): "purchased", "manufactured" or "none" (an assembly
    // or holder without material bodies of its own); empty = not declared yet (a design problem, not a load
    // problem, so older projects still open).
    std::string supplyMethod;
    std::string manufacturingProcess;   // manufactured: fdm | resin | laser | cnc | other
    bool willGenerateBom = false;       // a product: it gets a bill of materials and a print plan
    // [MASS-1] Its mass in grams, as declared (purchased parts: from a datasheet); 0 = unknown. Printed parts get
    // theirs from their sliced G-code instead. `massCentre`: an anchor at its centre of mass ("" = the centre of its
    // bodies' volume).
    double mass = 0;
    std::string massCentre;

    bool isTemplate() const { return !parameters.empty(); }
    std::string shortName() const;

    const Parameter* parameter(const std::string& n) const;
    const Dimension* dimension(const std::string& n) const;
    Dimension* dimension(const std::string& n);
    const Anchor* anchor(const std::string& n) const;
    const Layer* layer(const std::string& n) const;
    const Sketch* sketch(const std::string& n) const;
    Sketch* sketch(const std::string& n);
    const Feature* feature(const std::string& n) const;
    const Check* check(const std::string& n) const;
    const Instance* instance(const std::string& n) const;
    const Modifier* modifier(const std::string& n) const;
    Instance* instance(const std::string& n);
    const Exposure* exposure(const std::string& kind, const std::string& as) const;
    const Joint* joint(const std::string& n) const;
    const Pose* pose(const std::string& n) const;
    const Blueprint* blueprint(const std::string& n) const;
    const Route* route(const std::string& n) const;

    // Which kinds of member a name denotes. Names are unique per kind [NAME-1].
    std::vector<std::string> kindsOf(const std::string& n) const;
    void sortMembers();
};

// [LAY-4a] A material: a name and a colour, nothing else.
struct Material {
    std::string qualifiedName;
    std::string colour = "#B0B0B0";
    std::string doc;
    std::vector<std::string> notes;
};

// [PRJ-3] Resolved values of one Component, by unknown path, internal units.
struct ResolvedValues {
    std::map<std::string, double> values;
    bool operator==(const ResolvedValues&) const = default;
};

struct LibraryRef {
    std::string path;     // may contain $HOME and $ROBOTCAD_INSTALL [LIB-1]
    std::string prefix;   // namespace prefix [LIB-4]
};

struct ProjectSettings {
    std::vector<std::string> notes;
    std::vector<LibraryRef> libraries;
};

// The whole project in memory. Copying is cheap: elements are shared and
// immutable; an edit replaces the element it changes (copy on write).
class Project {
public:
    std::string root;                 // directory on disk (may be empty for a scratch project)
    ProjectSettings settings;
    std::map<std::string, std::shared_ptr<const Component>> components;
    std::map<std::string, std::shared_ptr<const Material>> materials;
    std::map<std::string, std::shared_ptr<const ResolvedValues>> resolved; // by Component
    std::vector<std::string> folders;          // [PRJ-9] explicit folders "a::b" (create_folder), kept even when empty
    std::vector<std::string> unknownFiles;     // adopted unknown files, relative paths
    std::set<std::string> loadedFiles;         // [SAVE-6] owned files read when the project was opened
    // [PLAN-6] The print plan files read at load (product -> JSON text); the session takes them from here.
    std::map<std::string, std::string> printPlanTexts;

    const Component* component(const std::string& qn) const;
    const Material* material(const std::string& qn) const;
    const ResolvedValues& resolvedFor(const std::string& qn) const;

    // Copy-on-write access: replaces the shared element with a private copy.
    Component& editComponent(const std::string& qn);
    Material& editMaterial(const std::string& qn);
    ResolvedValues& editResolved(const std::string& qn);

    bool elementExists(const std::string& qn) const;
    std::vector<std::string> elementNames() const;   // components and materials
    std::string elementType(const std::string& qn) const; // "component", "material" or ""

    static Project newProject(const std::string& root); // [PRJ-5] one empty Component "Main"
};

// Qualified names [XML-1]: "folder::sub::Name".
bool isValidIdentifier(const std::string& s);
bool isValidQualifiedName(const std::string& s);
// [PLAN-8] "print_plan" is reserved as a top-level folder (the print plans live there): true for that folder and
// anything in it.
bool inReservedFolder(const std::string& qn);
std::string folderOf(const std::string& qn);   // "a::b" for "a::b::C"
std::string leafOf(const std::string& qn);     // "C"

} // namespace rc
