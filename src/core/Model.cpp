#include "core/Model.h"

#include <algorithm>
#include <cctype>

namespace rc {

const char* entityKindName(EntityKind k) {
    switch (k) {
    case EntityKind::Point: return "point";
    case EntityKind::Line: return "line";
    case EntityKind::Circle: return "circle";
    case EntityKind::Arc: return "arc";
    case EntityKind::Bezier: return "bezier";
    case EntityKind::ExpressionCurve: return "expression_curve";
    case EntityKind::Rectangle: return "rectangle";
    }
    return "?";
}

std::optional<EntityKind> entityKindFromName(const std::string& s) {
    for (auto k : {EntityKind::Point, EntityKind::Line, EntityKind::Circle, EntityKind::Arc, EntityKind::Bezier,
                   EntityKind::ExpressionCurve, EntityKind::Rectangle})
        if (s == entityKindName(k)) return k;
    return std::nullopt;
}

namespace {
template <class V>
auto findByName(V& v, const std::string& n) -> decltype(&v[0]) {
    for (auto& m : v)
        if (m.name == n) return &m;
    return nullptr;
}
template <class V>
void sortByName(V& v) {
    std::stable_sort(v.begin(), v.end(), [](auto& a, auto& b) { return a.name < b.name; });
}
} // namespace

const SketchEntity* Sketch::entity(const std::string& n) const { return findByName(entities, n); }
SketchEntity* Sketch::entity(const std::string& n) { return findByName(entities, n); }

std::string Component::shortName() const { return leafOf(qualifiedName); }
const Parameter* Component::parameter(const std::string& n) const { return findByName(parameters, n); }
const Dimension* Component::dimension(const std::string& n) const { return findByName(dimensions, n); }
Dimension* Component::dimension(const std::string& n) { return findByName(dimensions, n); }
const Anchor* Component::anchor(const std::string& n) const { return findByName(anchors, n); }
const Layer* Component::layer(const std::string& n) const { return findByName(layers, n); }
const Sketch* Component::sketch(const std::string& n) const { return findByName(sketches, n); }
Sketch* Component::sketch(const std::string& n) { return findByName(sketches, n); }
const Feature* Component::feature(const std::string& n) const { return findByName(features, n); }
const Check* Component::check(const std::string& n) const { return findByName(checks, n); }
const Instance* Component::instance(const std::string& n) const { return findByName(instances, n); }
const Modifier* Component::modifier(const std::string& n) const { return findByName(modifiers, n); }
Instance* Component::instance(const std::string& n) { return findByName(instances, n); }
const Exposure* Component::exposure(const std::string& kind, const std::string& as) const {
    for (auto& e : exposures)
        if (e.kind == kind && e.as == as) return &e;
    return nullptr;
}

const Joint* Component::joint(const std::string& n) const {
    for (auto& j : joints)
        if (j.name == n) return &j;
    return nullptr;
}

const Pose* Component::pose(const std::string& n) const {
    for (auto& p : poses)
        if (p.name == n) return &p;
    return nullptr;
}

const Blueprint* Component::blueprint(const std::string& n) const {
    for (auto& b : blueprints)
        if (b.name == n) return &b;
    return nullptr;
}

const Route* Component::route(const std::string& n) const {
    for (auto& r : routes)
        if (r.name == n) return &r;
    return nullptr;
}

const std::vector<std::string>& jointTypes() {
    static const std::vector<std::string> t = {"revolute", "prismatic", "cylindrical", "spherical",
                                               "universal", "planar",    "free"};
    return t;
}

// [JNT-2] b = a * T(variables). Rotations are about a's axes, applied in the listed order.
const std::vector<JointVariable>* jointVariables(const std::string& type) {
    static const std::map<std::string, std::vector<JointVariable>> vars = {
        {"revolute", {{"", true, "rotation about a's Z axis"}}},
        {"prismatic", {{"", false, "translation along a's Z axis"}}},
        {"cylindrical", {{"angle", true, "rotation about a's Z axis"}, {"slide", false, "translation along a's Z axis"}}},
        {"spherical",
         {{"yaw", true, "rotation about a's Z axis"}, {"pitch", true, "then about the turned Y axis"},
          {"roll", true, "then about the turned X axis"}}},
        {"universal", {{"angle_x", true, "rotation about a's X axis"}, {"angle_y", true, "then about the turned Y axis"}}},
        {"planar",
         {{"x", false, "translation along a's X axis"}, {"y", false, "translation along a's Y axis"},
          {"angle", true, "rotation about a's Z axis"}}},
        {"free",
         {{"x", false, "translation along a's X axis"}, {"y", false, "translation along a's Y axis"},
          {"z", false, "translation along a's Z axis"}, {"yaw", true, "rotation about a's Z axis"},
          {"pitch", true, "then about the turned Y axis"}, {"roll", true, "then about the turned X axis"}}},
    };
    auto it = vars.find(type);
    return it == vars.end() ? nullptr : &it->second;
}

std::vector<std::string> Component::kindsOf(const std::string& n) const {
    std::vector<std::string> k;
    if (parameter(n)) k.push_back("parameter");
    if (dimension(n)) k.push_back("dimension");
    if (anchor(n)) k.push_back("anchor");
    if (layer(n)) k.push_back("layer");
    if (sketch(n)) k.push_back("sketch");
    if (feature(n)) k.push_back("feature");
    if (check(n)) k.push_back("check");
    if (instance(n)) k.push_back("instance");
    if (modifier(n)) k.push_back("modifier");
    if (joint(n)) k.push_back("joint");
    if (pose(n)) k.push_back("pose");
    if (blueprint(n)) k.push_back("blueprint");
    if (route(n)) k.push_back("route");
    for (auto& c : constraints)
        if (c.name == n) { k.push_back("constraint"); break; }
    return k;
}

void Component::sortMembers() {
    // Parameters keep their declaration order: it is the template's signature, Bolt<length, diameter>.
    sortByName(dimensions);
    sortByName(anchors);
    sortByName(layers);
    sortByName(sketches);
    sortByName(checks);
    sortByName(instances);
    sortByName(joints);
    sortByName(poses);
    sortByName(blueprints);
    sortByName(routes);
    for (auto& s : sketches) sortByName(s.entities);
    std::stable_sort(exposures.begin(), exposures.end(), [](auto& a, auto& b) {
        return a.kind != b.kind ? a.kind < b.kind : a.as < b.as;
    });
}

const Component* Project::component(const std::string& qn) const {
    auto it = components.find(qn);
    return it == components.end() ? nullptr : it->second.get();
}

const Material* Project::material(const std::string& qn) const {
    auto it = materials.find(qn);
    return it == materials.end() ? nullptr : it->second.get();
}

const ResolvedValues& Project::resolvedFor(const std::string& qn) const {
    static const ResolvedValues empty;
    auto it = resolved.find(qn);
    return it == resolved.end() || !it->second ? empty : *it->second;
}

namespace {
template <class T>
T& cow(std::shared_ptr<const T>& p) {
    if (!p) p = std::make_shared<T>();
    else if (p.use_count() > 1) p = std::make_shared<T>(*p);
    return const_cast<T&>(*p);
}
} // namespace

Component& Project::editComponent(const std::string& qn) { return cow(components[qn]); }
Material& Project::editMaterial(const std::string& qn) { return cow(materials[qn]); }
ResolvedValues& Project::editResolved(const std::string& qn) { return cow(resolved[qn]); }

bool Project::elementExists(const std::string& qn) const {
    return components.count(qn) || materials.count(qn);
}

std::vector<std::string> Project::elementNames() const {
    std::vector<std::string> v;
    for (auto& [k, c] : components) v.push_back(k);
    for (auto& [k, m] : materials) v.push_back(k);
    std::sort(v.begin(), v.end());
    return v;
}

std::string Project::elementType(const std::string& qn) const {
    if (components.count(qn)) return "component";
    if (materials.count(qn)) return "material";
    return {};
}

Project Project::newProject(const std::string& root) {
    Project p;
    p.root = root;
    auto main = std::make_shared<Component>();
    main->qualifiedName = "Main";
    main->doc = "The project's output Component.";
    p.components["Main"] = main;
    return p;
}

bool isValidIdentifier(const std::string& s) {
    if (s.empty() || !(std::isalpha((unsigned char)s[0]) || s[0] == '_')) return false;
    for (char c : s)
        if (!(std::isalnum((unsigned char)c) || c == '_')) return false;
    static const char* reserved[] = {"and", "or", "not", "true", "false", "pi", "origin"};
    for (auto r : reserved)
        if (s == r) return false;
    return true;
}

bool isValidQualifiedName(const std::string& s) {
    size_t start = 0;
    while (true) {
        size_t p = s.find("::", start);
        std::string part = s.substr(start, p == std::string::npos ? std::string::npos : p - start);
        if (!isValidIdentifier(part)) return false;
        if (p == std::string::npos) return true;
        start = p + 2;
    }
}

bool inReservedFolder(const std::string& qn) { return qn == "print_plan" || qn.rfind("print_plan::", 0) == 0; }

std::string folderOf(const std::string& qn) {
    auto p = qn.rfind("::");
    return p == std::string::npos ? std::string() : qn.substr(0, p);
}

std::string leafOf(const std::string& qn) {
    auto p = qn.rfind("::");
    return p == std::string::npos ? qn : qn.substr(p + 2);
}

} // namespace rc
