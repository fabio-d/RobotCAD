#include "io/ProjectIO.h"
#include "api/Bom.h"

#include "expr/Ast.h"
#include "expr/Units.h"

#include <QColor>
#include <QDir>
#include <QDirIterator>
#include <optional>
#include <QRegularExpression>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>
#include <QXmlStreamReader>
#include <QXmlStreamWriter>

#include <algorithm>
#include <charconv>
#include <set>
#include <sstream>

namespace rc::io {

namespace {

QString q(const std::string& s) { return QString::fromStdString(s); }
std::string s(const QStringView& v) { return v.toString().toStdString(); }

std::string joinNumbers(const std::vector<double>& v) {
    std::string out;
    for (size_t i = 0; i < v.size(); ++i) {
        if (i) out += ' ';
        out += expr::formatNumber(v[i]);
    }
    return out;
}

std::string joinWords(const std::vector<std::string>& v, const char* sep = " ") {
    std::string out;
    for (size_t i = 0; i < v.size(); ++i) {
        if (i) out += sep;
        out += v[i];
    }
    return out;
}

std::vector<std::string> splitWords(const std::string& t) {
    std::vector<std::string> v;
    std::istringstream in(t);
    std::string w;
    while (in >> w) v.push_back(w);
    return v;
}

class Writer {
public:
    QString buffer;
    QXmlStreamWriter w{&buffer};
    Writer() {
        w.setAutoFormatting(true);
        w.setAutoFormattingIndent(4);
        w.writeStartDocument();
    }
    void attr(const char* n, const std::string& v, bool always = false) {
        if (always || !v.empty()) w.writeAttribute(QLatin1String(n), q(v));
    }
    void member(const MemberBase& m) {
        attr("name", m.name, true);
    }
    void common(const MemberBase& m) {
        attr("requires", m.requires_);
        attr("doc", m.doc);
    }
    void notes(const std::vector<std::string>& ns) {
        for (auto& n : ns) w.writeTextElement(QStringLiteral("note"), q(n));
    }
    std::string finish() {
        w.writeEndDocument();
        return buffer.toStdString();
    }
};

std::string dimensionDefaultText(const Dimension& d) {
    auto u = expr::parseUnitSpec(d.unit);
    double f = u ? u->factor : 1.0;
    return expr::formatNumber(d.defaultValue / f);
}

void writeConstraint(Writer& x, const Constraint& c) {
    x.w.writeStartElement("constraint");
    x.member(c);
    x.attr("type", c.type, true);
    x.attr("refs", joinWords(c.refs));
    x.attr("value", c.value);
    x.common(c);
    x.notes(c.notes);
    x.w.writeEndElement();
}

} // namespace

std::string componentToXml(const Component& c) {
    Writer x;
    x.w.writeStartElement("component");
    x.attr("name", c.qualifiedName, true);
    x.w.writeAttribute("format", QString::number(kFormatVersion));
    if (c.meshTolerance > 0) x.attr("mesh-tolerance", expr::formatNumber(c.meshTolerance));
    x.attr("supply", c.supplyMethod);
    x.attr("process", c.manufacturingProcess);
    if (c.willGenerateBom) x.attr("bom", "true");
    if (c.mass > 0) x.attr("mass", expr::formatNumber(c.mass));   // [MASS-1] grams
    x.attr("mass-centre", c.massCentre);
    if (!c.doc.empty()) x.w.writeTextElement("doc", q(c.doc));
    x.notes(c.notes);
    for (auto& p : c.parameters) {
        x.w.writeStartElement("parameter");
        x.member(p);
        x.attr("type", p.type, true);
        x.attr("unit", p.unit);
        x.attr("values", joinWords(p.values));
        x.attr("default", p.defaultText, true);
        x.common(p);
        x.notes(p.notes);
        x.w.writeEndElement();
    }
    for (auto& d : c.dimensions) {
        x.w.writeStartElement("dimension");
        x.member(d);
        x.attr("unit", d.unit, true);
        x.attr("default", dimensionDefaultText(d), true);
        x.common(d);
        x.notes(d.notes);
        x.w.writeEndElement();
    }
    for (auto& a : c.anchors) {
        x.w.writeStartElement("anchor");
        x.member(a);
        x.attr("type", a.type, true);
        x.attr("definition", a.definition, true);
        x.common(a);
        x.notes(a.notes);
        x.w.writeEndElement();
    }
    for (auto& l : c.layers) {
        x.w.writeStartElement("layer");
        x.member(l);
        x.attr("kind", l.kind, true);
        x.attr("material", l.material);
        x.attr("role", l.role);
        x.attr("merge", joinWords(l.merge));
        if (l.meshTolerance > 0) x.attr("mesh-tolerance", expr::formatNumber(l.meshTolerance));
        x.attr("print-face", l.printFace);
        x.common(l);
        x.notes(l.notes);
        x.w.writeEndElement();
    }
    for (auto& sk : c.sketches) {
        x.w.writeStartElement("sketch");
        x.member(sk);
        x.attr("plane", sk.plane, true);
        x.common(sk);
        x.notes(sk.notes);
        for (auto& e : sk.entities) {
            x.w.writeStartElement(QLatin1String(entityKindName(e.kind)));
            x.member(e);
            if (e.kind == EntityKind::ExpressionCurve) {
                x.attr("x", e.xExpr, true);
                x.attr("y", e.yExpr, true);
                x.attr("t_from", e.tFrom, true);
                x.attr("t_to", e.tTo, true);
                x.attr("tolerance", e.tolerance, true);
            } else {
                x.attr("start", joinNumbers(e.start), true);
            }
            if (e.construction) x.attr("construction", "true");
            x.common(e);
            x.notes(e.notes);
            x.w.writeEndElement();
        }
        for (auto& con : sk.constraints) writeConstraint(x, con);
        x.w.writeEndElement();
    }
    for (auto& in : c.instances) {
        x.w.writeStartElement("instance");
        x.member(in);
        x.attr("component", in.component, true);
        if (in.reference) x.attr("reference", "true");
        x.attr("pose", in.pose);
        x.attr("mirror", in.mirror);
        x.common(in);
        for (auto& [param, value] : in.bindings) {
            x.w.writeEmptyElement("bind");
            x.attr("parameter", param, true);
            x.attr("value", value, true);
        }
        x.notes(in.notes);
        x.w.writeEndElement();
    }
    // [BLD-1] Features and modifiers interleaved, in build order.
    {
        std::vector<std::pair<int, std::pair<const Feature*, const Modifier*>>> ops;
        for (auto& f : c.features) ops.push_back({f.step, {&f, nullptr}});
        for (auto& m : c.modifiers) ops.push_back({m.step, {nullptr, &m}});
        std::stable_sort(ops.begin(), ops.end(), [](auto& a, auto& b) { return a.first < b.first; });
        for (auto& [step, op] : ops) {
            if (op.first) {
                const Feature& f = *op.first;
        x.w.writeStartElement("feature");
        x.member(f);
        x.attr("type", f.type, true);
        x.attr("sketch", f.sketch);
        x.attr("profile", joinWords(f.profile));
        x.attr("edges", joinWords(f.edges));
        x.attr("radius", f.radius);
        x.attr("path_sketch", f.pathSketch);
        x.attr("path", joinWords(f.path));
        x.attr("extent", f.extent == "distance" ? std::string() : f.extent);
        x.attr("distance", f.distance);
        x.attr("axis", f.axis);
        x.attr("angle", f.angle);
        x.attr("taper", f.taper);
        x.attr("faces", joinWords(f.faces));
        x.attr("hinge", f.hinge);
        if (f.symmetric) x.attr("symmetric", "true");
        if (f.reverse) x.attr("reverse", "true");
        if (f.ruled) x.attr("ruled", "true");
        x.attr("layer", f.layer, true);
        x.common(f);
        for (auto& sec : f.sections) {
            x.w.writeStartElement("section");
            x.attr("sketch", sec.sketch);
            x.attr("profile", sec.profile);
            x.attr("point", sec.point);
            x.w.writeEndElement();
        }
        x.notes(f.notes);
        x.w.writeEndElement();
                } else {
                const Modifier& m = *op.second;
        x.w.writeStartElement("modifier");
        x.member(m);
        x.attr("op", m.op, true);
        x.attr("operand", m.operand, true);
        x.attr("targets", joinWords(m.targets), true);
        x.common(m);
        x.notes(m.notes);
        x.w.writeEndElement();
                }
        }
    }
    for (auto& con : c.constraints) writeConstraint(x, con);
    for (auto& ch : c.checks) {
        x.w.writeStartElement("check");
        x.member(ch);
        x.attr("expression", ch.expression, true);
        x.common(ch);
        x.notes(ch.notes);
        x.w.writeEndElement();
    }
    for (auto& j : c.joints) {
        x.w.writeStartElement("joint");
        x.member(j);
        x.attr("type", j.type, true);
        x.attr("a", j.a, true);
        x.attr("b", j.b, true);
        if (j.motor) x.attr("motor", "true");
        if (j.torque > 0) x.attr("torque", expr::formatNumber(j.torque));
        x.common(j);
        for (auto& [var, r] : j.ranges) {
            x.w.writeEmptyElement("range");
            x.attr("variable", var);
            if (r.bounded) {
                x.attr("lo", expr::formatNumber(r.lo), true);
                x.attr("hi", expr::formatNumber(r.hi), true);
            } else x.attr("unbounded", "true");
        }
        x.notes(j.notes);
        x.w.writeEndElement();
    }
    for (auto& p : c.poses) {
        x.w.writeStartElement("pose");
        x.member(p);
        x.common(p);
        for (auto& e : p.entries) {
            x.w.writeEmptyElement("set");
            if (!e.instance.empty()) {
                x.attr("instance", e.instance, true);
                x.attr("pose", e.pose, true);
            } else {
                x.attr("joint", e.joint, true);
                x.attr("value", expr::formatNumber(e.value), true);
            }
        }
        x.notes(p.notes);
        x.w.writeEndElement();
    }
    for (auto& b : c.blueprints) {
        // [BP-1] The image itself is a file of its own (blueprintPath), written by saveProject.
        x.w.writeStartElement("blueprint");
        x.member(b);
        x.attr("on", b.on, true);
        x.attr("format", b.format, true);
        x.attr("pixels", std::to_string(b.pixelWidth) + " " + std::to_string(b.pixelHeight), true);
        x.attr("width", expr::formatNumber(b.width), true);
        if (!b.scalePoints.empty()) x.attr("scale", joinNumbers(b.scalePoints));
        x.attr("origin", joinNumbers({b.originU, b.originV}), true);
        if (!(b.crop[0] == 0 && b.crop[1] == 0 && b.crop[2] == 1 && b.crop[3] == 1))
            x.attr("crop", joinNumbers({b.crop[0], b.crop[1], b.crop[2], b.crop[3]}));
        x.attr("opacity", expr::formatNumber(b.opacity), true);
        x.common(b);
        x.notes(b.notes);
        x.w.writeEndElement();
    }
    if (c.cable) {   // [CAB-1]
        x.w.writeStartElement("cable");
        x.attr("section", c.cable->section, true);
        x.attr("min_bend_flat", c.cable->minBendFlat);
        x.attr("min_bend_edgewise", c.cable->minBendEdgewise);
        x.attr("max_twist", c.cable->maxTwist);
        for (auto& w : c.cable->wires) {
            x.w.writeEmptyElement("wire");
            x.attr("entity", w.entity, true);
            x.attr("material", w.material, true);
        }
        x.w.writeEndElement();
    }
    for (auto& r : c.routes) {   // [CAB-2]
        x.w.writeStartElement("route");
        x.member(r);
        x.attr("cable", r.cable, true);
        x.attr("from", r.from, true);
        x.attr("to", r.to, true);
        x.attr("length", r.length);
        x.common(r);
        for (auto& v : r.via) {
            x.w.writeEmptyElement("via");
            x.attr("anchor", v.anchor, true);
            if (v.through) x.attr("through", "true");
            else x.attr("bend_radius", v.bendRadius, true);
        }
        x.notes(r.notes);
        x.w.writeEndElement();
    }
    for (auto& e : c.exposures) {
        x.w.writeStartElement("expose");
        x.attr("kind", e.kind, true);
        x.attr("member", e.member, true);
        x.attr("as", e.as, true);
        x.attr("requires", e.requires_);
        x.attr("remap", e.remap);
        if (e.narrowed) {
            x.attr("lo", expr::formatNumber(e.lo), true);
            x.attr("hi", expr::formatNumber(e.hi), true);
        }
        x.w.writeEndElement();
    }
    x.w.writeEndElement();
    return x.finish();
}

// [BLD-C1] What decides geometry and solving: the definition without docs, notes and blueprints, so
// editing a doc or a note rebuilds and re-solves nothing.
std::string componentGeometryText(const Component& c) {
    Component g = c;
    auto clear = [](auto& v) {
        for (auto& m : v) {
            m.doc.clear();
            m.notes.clear();
        }
    };
    g.doc.clear();
    g.notes.clear();
    // [BOM-1] How a thing is obtained and how it lies on the bed change no geometry.
    g.supplyMethod.clear();
    g.manufacturingProcess.clear();
    g.willGenerateBom = false;
    for (auto& l : g.layers) l.printFace.clear();
    clear(g.parameters);
    clear(g.dimensions);
    clear(g.anchors);
    clear(g.layers);
    clear(g.sketches);
    for (auto& sk : g.sketches) {
        clear(sk.entities);
        clear(sk.constraints);
    }
    clear(g.instances);
    clear(g.features);
    clear(g.modifiers);
    clear(g.constraints);
    clear(g.checks);
    clear(g.joints);
    clear(g.poses);
    clear(g.routes);
    g.blueprints.clear();
    return componentToXml(g);
}

std::string resolvedToXml(const std::string& qn, const ResolvedValues& r) {
    Writer x;
    x.w.writeStartElement("resolved");
    x.attr("component", qn, true);
    x.w.writeAttribute("format", QString::number(kFormatVersion));
    for (auto& [k, v] : r.values) {
        x.w.writeEmptyElement("value");
        x.attr("of", k, true);
        x.attr("v", expr::formatNumber(v), true);
    }
    x.w.writeEndElement();
    return x.finish();
}

std::string materialToXml(const Material& m) {
    Writer x;
    x.w.writeStartElement("material");
    x.attr("name", m.qualifiedName, true);
    x.w.writeAttribute("format", QString::number(kFormatVersion));
    x.attr("colour", m.colour, true);
    x.attr("doc", m.doc);
    x.notes(m.notes);
    x.w.writeEndElement();
    return x.finish();
}

std::string projectSettingsToXml(const ProjectSettings& st) {
    Writer x;
    x.w.writeStartElement("project");
    x.w.writeAttribute("format", QString::number(kFormatVersion));
    x.notes(st.notes);
    for (auto& l : st.libraries) {
        x.w.writeEmptyElement("library");
        x.attr("path", l.path, true);
        x.attr("prefix", l.prefix, true);
    }
    x.w.writeEndElement();
    return x.finish();
}

// ---------------------------------------------------------------------------
// Reading with validation
// ---------------------------------------------------------------------------

namespace {

struct Reader {
    QXmlStreamReader r;
    std::string file;
    std::vector<Problem>& problems;
    bool failed = false;

    Reader(const std::string& text, std::string f, std::vector<Problem>& p)
        : r(QByteArray::fromStdString(text)), file(std::move(f)), problems(p) {}

    void problem(const std::string& msg, const std::string& hint = {}) {
        Problem p;
        p.code = "invalid_file";
        p.file = file;
        p.line = int(r.lineNumber());
        p.message = msg;
        p.hint = hint;
        p.guide = "problems";
        problems.push_back(p);
        failed = true;
    }

    std::string element() const { return r.name().toString().toStdString(); }

    // Validates the attribute set of the current element.
    bool attrs(std::initializer_list<const char*> required, std::initializer_list<const char*> optional) {
        bool ok = true;
        auto a = r.attributes();
        for (auto req : required)
            if (!a.hasAttribute(QLatin1String(req))) {
                problem("element <" + element() + "> is missing the required attribute `" + req + "`");
                ok = false;
            }
        for (auto& at : a) {
            std::string n = s(at.name());
            bool known = false;
            for (auto x : required) known |= n == x;
            for (auto x : optional) known |= n == x;
            if (!known) {
                problem("element <" + element() + "> has an unknown attribute `" + n + "`");
                ok = false;
            }
        }
        return ok;
    }
    std::string get(const char* n) const { return s(r.attributes().value(QLatin1String(n))); }

    bool nextChild() {
        while (!r.atEnd()) {
            auto t = r.readNext();
            if (t == QXmlStreamReader::StartElement) return true;
            if (t == QXmlStreamReader::EndElement) return false;
            if (t == QXmlStreamReader::Characters && !r.isWhitespace()) {
                problem("unexpected text inside <" + element() + ">");
            }
        }
        return false;
    }

    std::string text() { return r.readElementText().toStdString(); }

    void unknownElement(const std::string& parent) {
        problem("unknown element <" + element() + "> inside <" + parent + ">");
        r.skipCurrentElement();
    }

    bool finish() {
        if (r.hasError()) {
            problem("XML is not well formed: " + r.errorString().toStdString());
        }
        return !failed;
    }

    template <class M>
    void readMemberCommon(M& m) {
        m.name = get("name");
        m.doc = get("doc");
        m.requires_ = get("requires");
        if (!isValidIdentifier(m.name)) problem("`" + m.name + "` is not a valid name in <" + element() + ">");
    }

    void readNotes(std::vector<std::string>& notes, const std::string& parent) {
        while (nextChild()) {
            if (r.name() == QLatin1String("note")) notes.push_back(text());
            else unknownElement(parent);
        }
    }

    std::vector<double> numbers(const std::string& t) {
        std::vector<double> v;
        for (auto& w : splitWords(t)) {
            // from_chars, not stod: stod refuses subnormals (ERANGE), which the solver can leave in resolved
            // values (1.6e-319 for a zero) and formatNumber writes as they are.
            const char* b = w.data() + (!w.empty() && w[0] == '+' ? 1 : 0);
            const char* e = w.data() + w.size();
            double d = 0;
            auto res = std::from_chars(b, e, d, std::chars_format::general);
            if (res.ec != std::errc() || res.ptr != e || b == e) problem("`" + w + "` is not a number in <" + element() + ">");
            else v.push_back(d);
        }
        return v;
    }

    Constraint readConstraint() {
        Constraint c;
        attrs({"name", "type"}, {"refs", "value", "requires", "doc"});
        readMemberCommon(c);
        c.type = get("type");
        c.refs = splitWords(get("refs"));
        c.value = get("value");
        readNotes(c.notes, "constraint");
        return c;
    }
};

bool isTrue(const std::string& v) { return v == "true"; }

size_t expectedStartCount(EntityKind k) {
    switch (k) {
    case EntityKind::Point: return 2;
    case EntityKind::Line: return 4;
    case EntityKind::Circle: return 3;
    case EntityKind::Rectangle: return 4;
    case EntityKind::Arc: return 5;
    default: return 0;
    }
}

} // namespace

std::optional<Component> componentFromXml(const std::string& text, const std::string& file,
                                          std::vector<Problem>& problems) {
    Reader x(text, file, problems);
    Component c;
    int buildStep = 0;
    if (!x.nextChild() || x.r.name() != QLatin1String("component")) {
        x.problem("the root element must be <component>");
        return std::nullopt;
    }
    x.attrs({"name", "format"}, {"mesh-tolerance", "supply", "process", "bom", "mass", "mass-centre"});
    c.qualifiedName = x.get("name");
    if (!x.get("mesh-tolerance").empty()) {
        auto t = x.numbers(x.get("mesh-tolerance"));
        if (t.size() == 1 && t[0] > 0) c.meshTolerance = t[0];
        else x.problem("mesh-tolerance is one number above 0 (mm)");
    }
    if (!isValidQualifiedName(c.qualifiedName)) x.problem("`" + c.qualifiedName + "` is not a valid qualified name");
    c.supplyMethod = x.get("supply");
    c.manufacturingProcess = x.get("process");
    if (!c.supplyMethod.empty() && !isSupplyMethod(c.supplyMethod))
        x.problem("supply `" + c.supplyMethod + "` is not one of purchased, manufactured, none");
    if (!c.manufacturingProcess.empty() && !isManufacturingProcess(c.manufacturingProcess))
        x.problem("process `" + c.manufacturingProcess + "` is not one of fdm, resin, laser, cnc, other");
    if (!x.get("mass").empty()) {   // [MASS-1]
        auto m = x.numbers(x.get("mass"));
        if (m.size() == 1 && m[0] > 0) c.mass = m[0];
        else x.problem("mass is one number above 0 (grams)");
    }
    c.massCentre = x.get("mass-centre");
    if (!x.get("bom").empty()) {
        if (x.get("bom") == "true") c.willGenerateBom = true;
        else if (x.get("bom") != "false") x.problem("bom is true or false");
    }
    if (x.get("format") != std::to_string(kFormatVersion))
        x.problem("unsupported format version `" + x.get("format") + "`");
    while (x.nextChild()) {
        auto el = x.element();
        if (el == "doc") c.doc = x.text();
        else if (el == "note") c.notes.push_back(x.text());
        else if (el == "parameter") {
            Parameter p;
            x.attrs({"name", "type", "default"}, {"unit", "values", "requires", "doc"});
            x.readMemberCommon(p);
            p.type = x.get("type");
            p.unit = x.get("unit");
            p.values = splitWords(x.get("values"));
            p.defaultText = x.get("default");
            if (p.type != "number" && p.type != "boolean" && p.type != "enum" && p.type != "enum_set")
                x.problem("parameter `" + p.name + "` has unknown type `" + p.type + "`");
            x.readNotes(p.notes, "parameter");
            c.parameters.push_back(p);
        } else if (el == "dimension") {
            Dimension d;
            x.attrs({"name", "unit", "default"}, {"requires", "doc"});
            x.readMemberCommon(d);
            d.unit = x.get("unit");
            auto u = expr::parseUnitSpec(d.unit);
            if (!u) x.problem("dimension `" + d.name + "` has unknown unit `" + d.unit + "`");
            auto v = x.numbers(x.get("default"));
            if (v.size() != 1) x.problem("dimension `" + d.name + "` needs one number as default");
            else d.defaultValue = v[0] * (u ? u->factor : 1.0);
            x.readNotes(d.notes, "dimension");
            c.dimensions.push_back(d);
        } else if (el == "anchor") {
            Anchor a;
            x.attrs({"name", "type", "definition"}, {"requires", "doc"});
            x.readMemberCommon(a);
            a.type = x.get("type");
            a.definition = x.get("definition");
            x.readNotes(a.notes, "anchor");
            c.anchors.push_back(a);
        } else if (el == "layer") {
            Layer l;
            x.attrs({"name", "kind"}, {"material", "role", "merge", "mesh-tolerance", "print-face", "requires", "doc"});
            x.readMemberCommon(l);
            l.kind = x.get("kind");
            l.material = x.get("material");
            l.role = x.get("role");
            l.merge = splitWords(x.get("merge"));
            l.printFace = x.get("print-face");
            if (!x.get("mesh-tolerance").empty()) {
                auto t = x.numbers(x.get("mesh-tolerance"));
                if (t.size() == 1 && t[0] > 0) l.meshTolerance = t[0];
                else x.problem("layer `" + l.name + "`: mesh-tolerance is one number above 0 (mm)");
            }
            if (l.kind != "material" && l.kind != "construction")
                x.problem("layer `" + l.name + "` has unknown kind `" + l.kind + "`");
            x.readNotes(l.notes, "layer");
            c.layers.push_back(l);
        } else if (el == "sketch") {
            Sketch sk;
            x.attrs({"name", "plane"}, {"requires", "doc"});
            x.readMemberCommon(sk);
            sk.plane = x.get("plane");
            while (x.nextChild()) {
                auto se = x.element();
                if (se == "note") sk.notes.push_back(x.text());
                else if (se == "constraint") sk.constraints.push_back(x.readConstraint());
                else if (auto k = entityKindFromName(se)) {
                    SketchEntity e;
                    e.kind = *k;
                    if (*k == EntityKind::ExpressionCurve) {
                        x.attrs({"name", "x", "y", "t_from", "t_to", "tolerance"}, {"construction", "requires", "doc"});
                        e.xExpr = x.get("x");
                        e.yExpr = x.get("y");
                        e.tFrom = x.get("t_from");
                        e.tTo = x.get("t_to");
                        e.tolerance = x.get("tolerance");
                    } else {
                        x.attrs({"name", "start"}, {"construction", "requires", "doc"});
                        e.start = x.numbers(x.get("start"));
                        size_t n = expectedStartCount(*k);
                        if (*k == EntityKind::Bezier) {
                            if (e.start.size() < 6 || e.start.size() % 2)
                                x.problem("bezier `" + x.get("name") + "` needs at least 3 control points (x y pairs)");
                        } else if (e.start.size() != n) {
                            x.problem(std::string(entityKindName(*k)) + " `" + x.get("name") + "` needs " +
                                      std::to_string(n) + " start numbers");
                        }
                    }
                    x.readMemberCommon(e);
                    e.construction = isTrue(x.get("construction"));
                    x.readNotes(e.notes, se);
                    sk.entities.push_back(e);
                } else x.unknownElement("sketch");
            }
            c.sketches.push_back(sk);
        } else if (el == "instance") {
            Instance in;
            x.attrs({"name", "component"}, {"reference", "requires", "doc", "pose", "mirror"});
            x.readMemberCommon(in);
            in.component = x.get("component");
            in.reference = isTrue(x.get("reference"));
            in.pose = x.get("pose");
            in.mirror = x.get("mirror");
            if (!in.mirror.empty() && in.mirror != "origin.xy" && in.mirror != "origin.xz" && in.mirror != "origin.yz")
                x.problem("instance `" + in.name + "`: mirror must be origin.xy, origin.xz or origin.yz, not `" + in.mirror + "`");
            if (!isValidQualifiedName(in.component))
                x.problem("instance `" + in.name + "`: `" + in.component + "` is not a valid qualified name");
            while (x.nextChild()) {
                if (x.r.name() == QLatin1String("bind")) {
                    x.attrs({"parameter", "value"}, {});
                    in.bindings.set(x.get("parameter"), x.get("value"), {});   // file order kept
                    x.r.skipCurrentElement();
                } else if (x.r.name() == QLatin1String("note")) in.notes.push_back(x.text());
                else x.unknownElement("instance");
            }
            c.instances.push_back(in);
        } else if (el == "feature") {
            Feature f;
            x.attrs({"name", "type", "layer"},
                    {"sketch", "profile", "extent", "distance", "axis", "angle", "symmetric", "reverse", "requires", "doc",
                     "edges", "radius", "path_sketch", "path", "taper", "faces", "hinge", "ruled"});
            x.readMemberCommon(f);
            f.type = x.get("type");
            f.sketch = x.get("sketch");
            f.profile = splitWords(x.get("profile"));
            f.edges = splitWords(x.get("edges"));
            f.radius = x.get("radius");
            f.pathSketch = x.get("path_sketch");
            f.path = splitWords(x.get("path"));
            f.extent = x.get("extent").empty() ? "distance" : x.get("extent");
            f.distance = x.get("distance");
            f.axis = x.get("axis");
            f.angle = x.get("angle");
            f.symmetric = isTrue(x.get("symmetric"));
            f.reverse = isTrue(x.get("reverse"));
            f.taper = x.get("taper");
            f.faces = splitWords(x.get("faces"));
            f.hinge = x.get("hinge");
            f.ruled = isTrue(x.get("ruled"));
            f.layer = x.get("layer");
            while (x.nextChild()) {
                if (x.r.name() == QLatin1String("note")) f.notes.push_back(x.text());
                else if (x.r.name() == QLatin1String("section")) {
                    x.attrs({}, {"sketch", "profile", "point"});
                    f.sections.push_back(LoftSection{x.get("sketch"), x.get("profile"), x.get("point")});
                    x.r.skipCurrentElement();
                } else x.unknownElement("feature");
            }
            f.step = ++buildStep;   // [BLD-1] file order is build order
            c.features.push_back(f);
        } else if (el == "modifier") {
            Modifier m;
            x.attrs({"name", "op", "operand", "targets"}, {"requires", "doc"});
            x.readMemberCommon(m);
            m.op = x.get("op");
            m.operand = x.get("operand");
            m.targets = splitWords(x.get("targets"));
            if (m.op != "cut" && m.op != "intersect") x.problem("modifier `" + m.name + "` has unknown op `" + m.op + "` (cut or intersect)");
            x.readNotes(m.notes, "modifier");
            m.step = ++buildStep;
            c.modifiers.push_back(m);
        } else if (el == "constraint") {
            c.constraints.push_back(x.readConstraint());
        } else if (el == "check") {
            Check ch;
            x.attrs({"name", "expression"}, {"requires", "doc"});
            x.readMemberCommon(ch);
            ch.expression = x.get("expression");
            x.readNotes(ch.notes, "check");
            c.checks.push_back(ch);
        } else if (el == "joint") {
            Joint j;
            x.attrs({"name", "type", "a", "b"}, {"motor", "torque", "requires", "doc"});
            x.readMemberCommon(j);
            j.type = x.get("type");
            j.a = x.get("a");
            j.b = x.get("b");
            j.motor = isTrue(x.get("motor"));
            if (!x.get("torque").empty()) {
                auto t = x.numbers(x.get("torque"));
                if (t.size() != 1 || !(t[0] > 0)) x.problem("joint `" + j.name + "`: torque must be a number above 0");
                else if (!j.motor) x.problem("joint `" + j.name + "`: a torque needs motor=\"true\"");
                else j.torque = t[0];
            }
            if (!jointVariables(j.type)) x.problem("joint `" + j.name + "` has unknown type `" + j.type + "`");
            while (x.nextChild()) {
                if (x.r.name() == QLatin1String("range")) {
                    x.attrs({}, {"variable", "lo", "hi", "unbounded"});
                    JointRange r;
                    r.bounded = !isTrue(x.get("unbounded"));
                    if (r.bounded) {
                        auto lo = x.numbers(x.get("lo")), hi = x.numbers(x.get("hi"));
                        if (lo.size() != 1 || hi.size() != 1) x.problem("joint `" + j.name + "`: a range needs lo and hi");
                        else { r.lo = lo[0]; r.hi = hi[0]; }
                    }
                    j.ranges[x.get("variable")] = r;
                    x.r.skipCurrentElement();
                } else if (x.r.name() == QLatin1String("note")) j.notes.push_back(x.text());
                else x.unknownElement("joint");
            }
            c.joints.push_back(j);
        } else if (el == "pose") {
            Pose p;
            x.attrs({"name"}, {"requires", "doc"});
            x.readMemberCommon(p);
            while (x.nextChild()) {
                if (x.r.name() == QLatin1String("set")) {
                    x.attrs({}, {"joint", "value", "instance", "pose"});
                    PoseEntry e;
                    e.joint = x.get("joint");
                    e.instance = x.get("instance");
                    e.pose = x.get("pose");
                    if (!e.joint.empty()) {
                        auto v = x.numbers(x.get("value"));
                        if (v.size() != 1) x.problem("pose `" + p.name + "`: joint `" + e.joint + "` needs one value");
                        else e.value = v[0];
                    } else if (e.instance.empty() || e.pose.empty())
                        x.problem("pose `" + p.name + "`: each <set> names a joint and a value, or an instance and a pose");
                    p.entries.push_back(e);
                    x.r.skipCurrentElement();
                } else if (x.r.name() == QLatin1String("note")) p.notes.push_back(x.text());
                else x.unknownElement("pose");
            }
            c.poses.push_back(p);
        } else if (el == "blueprint") {
            Blueprint b;
            x.attrs({"name", "on", "format", "pixels", "width", "origin", "opacity"}, {"scale", "crop", "requires", "doc"});
            x.readMemberCommon(b);
            b.on = x.get("on");
            b.format = x.get("format");
            auto px = x.numbers(x.get("pixels")), w = x.numbers(x.get("width")), o = x.numbers(x.get("origin")),
                 op = x.numbers(x.get("opacity"));
            if (px.size() != 2 || w.size() != 1 || o.size() != 2 || op.size() != 1)
                x.problem("blueprint `" + b.name + "`: pixels and origin are two numbers, width and opacity one");
            else {
                b.pixelWidth = int(px[0]);
                b.pixelHeight = int(px[1]);
                b.width = w[0];
                b.originU = o[0];
                b.originV = o[1];
                b.opacity = op[0];
            }
            if (!x.get("scale").empty()) {
                b.scalePoints = x.numbers(x.get("scale"));
                if (b.scalePoints.size() != 5) x.problem("blueprint `" + b.name + "`: scale is u1 v1 u2 v2 distance");
            }
            if (!x.get("crop").empty()) {
                auto cr = x.numbers(x.get("crop"));
                if (cr.size() != 4) x.problem("blueprint `" + b.name + "`: crop is u0 v0 u1 v1");
                else for (int i = 0; i < 4; ++i) b.crop[i] = cr[size_t(i)];
            }
            x.readNotes(b.notes, "blueprint");
            c.blueprints.push_back(b);
        } else if (el == "cable") {   // [CAB-1]
            if (c.cable) x.problem("a Component defines at most one cable");
            CableDef d;
            x.attrs({"section"}, {"min_bend_flat", "min_bend_edgewise", "max_twist"});
            d.section = x.get("section");
            d.minBendFlat = x.get("min_bend_flat");
            d.minBendEdgewise = x.get("min_bend_edgewise");
            d.maxTwist = x.get("max_twist");
            while (x.nextChild()) {
                if (x.r.name() == QLatin1String("wire")) {
                    x.attrs({"entity", "material"}, {});
                    d.wires.push_back(CableWire{x.get("entity"), x.get("material")});
                    x.r.skipCurrentElement();
                } else x.unknownElement("cable");
            }
            c.cable = d;
        } else if (el == "route") {   // [CAB-2]
            Route r;
            x.attrs({"name", "cable", "from", "to"}, {"requires", "doc", "length"});
            x.readMemberCommon(r);
            r.cable = x.get("cable");
            r.from = x.get("from");
            r.to = x.get("to");
            r.length = x.get("length");
            while (x.nextChild()) {
                if (x.r.name() == QLatin1String("via")) {
                    x.attrs({"anchor"}, {"bend_radius", "through"});
                    RouteVia v{x.get("anchor"), x.get("bend_radius"), isTrue(x.get("through"))};
                    // [CAB-7] A via is a corner (bend_radius) or a through frame, never both.
                    if (v.through == !v.bendRadius.empty())
                        x.problem("a route's via has either a bend_radius (a corner) or through=\"true\"");
                    r.via.push_back(v);
                    x.r.skipCurrentElement();
                } else if (x.r.name() == QLatin1String("note")) r.notes.push_back(x.text());
                else x.unknownElement("route");
            }
            c.routes.push_back(r);
        } else if (el == "expose") {
            Exposure e;
            x.attrs({"kind", "member", "as"}, {"requires", "remap", "lo", "hi"});
            e.kind = x.get("kind");
            e.member = x.get("member");
            e.as = x.get("as");
            e.requires_ = x.get("requires");
            e.remap = x.get("remap");
            if (!x.get("lo").empty()) {
                auto lo = x.numbers(x.get("lo")), hi = x.numbers(x.get("hi"));
                if (lo.size() == 1 && hi.size() == 1) {
                    e.narrowed = true;
                    e.lo = lo[0];
                    e.hi = hi[0];
                }
            }
            x.r.skipCurrentElement();
            c.exposures.push_back(e);
        } else {
            x.unknownElement("component");
        }
    }
    if (!x.finish()) return std::nullopt;
    c.sortMembers();
    return c;
}

std::optional<ResolvedValues> resolvedFromXml(const std::string& text, const std::string& file,
                                              std::vector<Problem>& problems) {
    Reader x(text, file, problems);
    ResolvedValues rv;
    if (!x.nextChild() || x.r.name() != QLatin1String("resolved")) {
        x.problem("the root element must be <resolved>");
        return std::nullopt;
    }
    x.attrs({"component", "format"}, {});
    while (x.nextChild()) {
        if (x.element() == "value") {
            x.attrs({"of", "v"}, {});
            auto v = x.numbers(x.get("v"));
            if (v.size() == 1) rv.values[x.get("of")] = v[0];
            x.r.skipCurrentElement();
        } else x.unknownElement("resolved");
    }
    if (!x.finish()) return std::nullopt;
    return rv;
}

std::optional<Material> materialFromXml(const std::string& text, const std::string& file,
                                        std::vector<Problem>& problems) {
    Reader x(text, file, problems);
    Material m;
    if (!x.nextChild() || x.r.name() != QLatin1String("material")) {
        x.problem("the root element must be <material>");
        return std::nullopt;
    }
    x.attrs({"name", "format", "colour"}, {"doc"});
    m.qualifiedName = x.get("name");
    m.colour = x.get("colour");
    m.doc = x.get("doc");
    if (!QColor::isValidColorName(q(m.colour)) || m.colour.size() != 7 || m.colour[0] != '#')
        x.problem("material colour `" + m.colour + "` must be written #RRGGBB");
    x.readNotes(m.notes, "material");
    if (!x.finish()) return std::nullopt;
    return m;
}

ProjectSettings projectSettingsFromXml(const std::string& text, const std::string& file,
                                       std::vector<Problem>& problems) {
    Reader x(text, file, problems);
    ProjectSettings st;
    if (!x.nextChild() || x.r.name() != QLatin1String("project")) {
        x.problem("the root element must be <project>");
        return st;
    }
    x.attrs({"format"}, {});
    while (x.nextChild()) {
        if (x.element() == "note") st.notes.push_back(x.text());
        else if (x.element() == "library") {
            x.attrs({"path", "prefix"}, {});
            st.libraries.push_back({x.get("path"), x.get("prefix")});
            x.r.skipCurrentElement();
        } else x.unknownElement("project");
    }
    x.finish();
    return st;
}

// ---------------------------------------------------------------------------
// Files
// ---------------------------------------------------------------------------

namespace {
std::string qnToPath(const std::string& qn) {
    std::string p;
    size_t start = 0;
    while (true) {
        size_t k = qn.find("::", start);
        if (k == std::string::npos) { p += qn.substr(start); break; }
        p += qn.substr(start, k - start) + "/";
        start = k + 2;
    }
    return p;
}
} // namespace

std::string componentPath(const std::string& qn) { return qnToPath(qn) + ".component.xml"; }
std::string resolvedPath(const std::string& qn) { return qnToPath(qn) + ".resolved.xml"; }
std::string materialPath(const std::string& qn) { return qnToPath(qn) + ".material.xml"; }
std::string blueprintPath(const std::string& qn, const Blueprint& b) {
    return qnToPath(qn) + ".blueprint." + b.name + "." + b.format;
}

std::map<std::string, std::string> projectFiles(const Project& p) {
    std::map<std::string, std::string> files;
    files["project.xml"] = projectSettingsToXml(p.settings);
    for (auto& [qn, c] : p.components) {
        files[componentPath(qn)] = componentToXml(*c);
        files[resolvedPath(qn)] = resolvedToXml(qn, p.resolvedFor(qn));
        for (auto& b : c->blueprints)
            if (b.bytes) files[blueprintPath(qn, b)] = *b.bytes;
    }
    for (auto& [qn, m] : p.materials) files[materialPath(qn)] = materialToXml(*m);
    return files;
}

void writeFileAtomic(const std::string& path, const std::string& content) {
    QFileInfo fi(q(path));
    QDir().mkpath(fi.absolutePath());
    QSaveFile f(q(path));
    if (!f.open(QIODevice::WriteOnly))
        throw reject("save_failed", "cannot write `" + path + "`: " + f.errorString().toStdString());
    f.write(content.data(), qint64(content.size()));
    if (!f.commit())
        throw reject("save_failed", "cannot write `" + path + "`: " + f.errorString().toStdString());
}

namespace {
// A blueprint image: <Component path>.blueprint.<name>.<format> [BP-1].
bool isBlueprintFile(const QString& rel) {
    static const QRegularExpression re(QStringLiteral("\\.blueprint\\.[A-Za-z][A-Za-z0-9_]*\\.[A-Za-z0-9]+$"));
    return re.match(rel).hasMatch();
}

bool isOwnedFile(const QString& rel) {
    // [PLAN-8] In the print plan folder only the plan files are ours; the rest belongs to the print plan screen.
    if (rel.startsWith(QString::fromStdString(bom::kPrintPlanFolder) + "/")) return !bom::planFileRoot(rel.toStdString()).empty();
    return rel == "project.xml" || rel.endsWith(".component.xml") || rel.endsWith(".resolved.xml") ||
           rel.endsWith(".material.xml") || isBlueprintFile(rel);
}

std::string pathToQn(QString rel, const QString& suffix) {
    rel.chop(suffix.size());
    return rel.replace('/', "::").toStdString();
}

std::string readAll(const QString& path) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) return {};
    return f.readAll().toStdString();
}
} // namespace

Project loadProject(const std::string& dirPath, std::vector<Problem>& problems) {
    QDir dir(q(dirPath));
    Project p;
    p.root = dir.absolutePath().toStdString();
    bool anyFile = false;

    auto unreadable = [&](const std::string& rel, const std::string& what) {
        Problem pr;
        pr.code = "unreadable_file";
        pr.file = rel;
        pr.message = "cannot read " + what + " `" + rel + "`";
        pr.hint = "check its permissions";
        pr.guide = "problems";
        problems.push_back(pr);
    };
    // The text of an owned file; nullopt (and the problem) when it cannot be read.
    auto readOwned = [&](const QString& rel) -> std::optional<std::string> {
        QFile f(dir.filePath(rel));
        if (!f.open(QIODevice::ReadOnly)) {
            unreadable(rel.toStdString(), "the file");
            return std::nullopt;
        }
        p.loadedFiles.insert(rel.toStdString());
        return f.readAll().toStdString();
    };
    if (!dir.exists() || !QFileInfo(dir.absolutePath()).isReadable()) unreadable(dirPath, "the project directory");
    {   // [PRJ-10] A directory that cannot be listed would hide its files.
        QDirIterator di(dir.absolutePath(), QDir::Dirs | QDir::NoDotAndDotDot | QDir::Hidden, QDirIterator::Subdirectories);
        while (di.hasNext()) {
            QString abs = di.next();
            QString rel = dir.relativeFilePath(abs);
            if (rel.startsWith(".git")) continue;
            QFileInfo fi(abs);
            if (!fi.isReadable() || !fi.isExecutable()) unreadable(rel.toStdString(), "the directory");
        }
    }
    if (dir.exists("project.xml")) {
        anyFile = true;
        if (auto text = readOwned("project.xml"))
            p.settings = projectSettingsFromXml(*text, "project.xml", problems);
    }

    std::map<std::string, std::string> origin; // qualified name -> file, for duplicate detection
    QDirIterator it(dir.absolutePath(), QDir::Files | QDir::NoDotAndDotDot | QDir::Hidden, QDirIterator::Subdirectories);
    std::vector<QString> rels;
    while (it.hasNext()) rels.push_back(dir.relativeFilePath(it.next()));
    std::sort(rels.begin(), rels.end());
    std::set<std::string> folders;
    for (auto& rel : rels) {
        if (rel.startsWith(".git/") || rel == ".git" || rel == ".gitignore") continue;
        if (rel == "favourites.json") continue;   // the UI's favourites (view state, not design)
        // [PLAN-8] The groups' 3MF and G-code files: the print plan screen's, not elements or unknown files.
        if (rel.startsWith(QString::fromStdString(bom::kPrintPlanFolder) + "/") && bom::planFileRoot(rel.toStdString()).empty()) continue;
        std::string relS = rel.toStdString();
        if (!isOwnedFile(rel)) {
            p.unknownFiles.push_back(relS);
            continue;
        }
        anyFile = true;
        if (rel == "project.xml" || isBlueprintFile(rel)) continue;   // images: read with their Component
        auto read = readOwned(rel);
        if (!read) continue;
        const std::string& text = *read;
        if (rel.endsWith(".component.xml")) {
            std::string qn = pathToQn(rel, ".component.xml");
            auto c = componentFromXml(text, relS, problems);
            if (!c) continue;
            if (c->qualifiedName != qn) {
                Problem pr;
                pr.code = "name_mismatch";
                pr.file = relS;
                pr.message = "the file declares Component `" + c->qualifiedName + "` but its path means `" + qn + "`";
                pr.hint = "rename the file or fix the name attribute; the path decides the qualified name";
                pr.guide = "problems";
                problems.push_back(pr);
                c->qualifiedName = qn;
            }
            if (origin.count(qn)) {
                Problem pr;
                pr.code = "duplicate_element";
                pr.file = relS;
                pr.message = "two elements are named `" + qn + "`: `" + origin[qn] + "` and `" + relS + "`";
                pr.guide = "problems";
                problems.push_back(pr);
                continue;
            }
            origin[qn] = relS;
            p.components[qn] = std::make_shared<Component>(std::move(*c));
        } else if (rel.endsWith(".resolved.xml")) {
            std::string qn = pathToQn(rel, ".resolved.xml");
            if (auto rv = resolvedFromXml(text, relS, problems))
                p.resolved[qn] = std::make_shared<ResolvedValues>(std::move(*rv));
        } else if (!bom::planFileRoot(relS).empty()) {
            // [PLAN-6] A product's bill of materials, notes and print plan: checked now, taken by the session.
            std::string why;
            if (!bom::fromJson(text, &why)) {
                Problem pr;
                pr.code = "invalid_file";
                pr.file = relS;
                pr.message = "the print plan file is not valid: " + why;
                pr.guide = "bom";
                problems.push_back(pr);
                continue;
            }
            p.printPlanTexts[bom::planFileRoot(relS)] = text;
        } else if (rel.endsWith(".material.xml")) {
            std::string qn = pathToQn(rel, ".material.xml");
            auto m = materialFromXml(text, relS, problems);
            if (!m) continue;
            if (m->qualifiedName != qn) {
                Problem pr;
                pr.code = "name_mismatch";
                pr.file = relS;
                pr.message = "the file declares material `" + m->qualifiedName + "` but its path means `" + qn + "`";
                pr.guide = "problems";
                problems.push_back(pr);
                m->qualifiedName = qn;
            }
            if (origin.count(qn)) {
                Problem pr;
                pr.code = "duplicate_element";
                pr.file = relS;
                pr.message = "two elements are named `" + qn + "`: `" + origin[qn] + "` and `" + relS + "`";
                pr.guide = "problems";
                problems.push_back(pr);
                continue;
            }
            origin[qn] = relS;
            p.materials[qn] = std::make_shared<Material>(std::move(*m));
        }
    }
    // [BP-1] Blueprint images, next to their Component.
    for (auto& [qn, cp] : p.components) {
        if (cp->blueprints.empty()) continue;
        auto c = std::make_shared<Component>(*cp);
        for (auto& b : c->blueprints) {
            const std::string rel = blueprintPath(qn, b);
            QFile f(dir.filePath(q(rel)));
            if (f.exists() && !f.open(QIODevice::ReadOnly)) {
                unreadable(rel, "the blueprint image");
                continue;
            }
            if (!f.isOpen()) {
                Problem pr;
                pr.code = "missing_file";
                pr.file = rel;
                pr.component = qn;
                pr.message = "the image of blueprint `" + b.name + "` of `" + qn + "` is missing: `" + rel + "`";
                pr.hint = "put the image back, or add the blueprint again with add_blueprint";
                pr.guide = "views";
                problems.push_back(pr);
                continue;
            }
            b.bytes = std::make_shared<const std::string>(f.readAll().toStdString());
            p.loadedFiles.insert(rel);
        }
        cp = c;
    }
    // Print plans whose product does not exist.
    for (auto& [qn, text] : p.printPlanTexts)
        if (!p.components.count(qn)) {
            Problem pr;
            pr.code = "orphan_print_plan";
            pr.file = bom::planFilePath(qn);
            pr.message = "a print plan for `" + qn + "`, which does not exist";
            pr.hint = "delete the file, or restore the Component it belongs to";
            pr.guide = "bom";
            problems.push_back(pr);
        }
    // Resolved values whose Component does not exist.
    for (auto it2 = p.resolved.begin(); it2 != p.resolved.end();) {
        if (!p.components.count(it2->first)) {
            Problem pr;
            pr.code = "orphan_resolved_values";
            pr.file = resolvedPath(it2->first);
            pr.message = "resolved values for `" + it2->first + "`, which does not exist";
            pr.hint = "delete the file, or restore the Component it belongs to";
            problems.push_back(pr);
            it2 = p.resolved.erase(it2);
        } else ++it2;
    }
    // [PRJ-9] Explicit folders (as "a::b"): empty directories, i.e. folders made with create_folder that
    // hold nothing yet. Folders that hold elements follow from the elements' names. A directory holding
    // only unknown files (exports, notes) is not a folder.
    {
        QDirIterator di(dir.absolutePath(), QDir::Dirs | QDir::NoDotAndDotDot, QDirIterator::Subdirectories);
        while (di.hasNext()) {
            QString abs = di.next();
            QString rel = dir.relativeFilePath(abs);
            if (rel.startsWith('.') || rel.contains("/.")) continue;
            if (!QDirIterator(abs, QDir::Files | QDir::Hidden | QDir::NoDotAndDotDot, QDirIterator::Subdirectories).hasNext())
                folders.insert(rel.replace('/', "::").toStdString());
        }
    }
    p.folders.assign(folders.begin(), folders.end());
    if (!anyFile) {
        auto fresh = Project::newProject(p.root);
        fresh.unknownFiles = p.unknownFiles;
        fresh.folders = p.folders;
        return fresh;
    }
    return p;
}

std::string openRefusal(const std::vector<Problem>& loadProblems) {
    if (loadProblems.empty()) return {};
    std::string out = "The project cannot be opened: " + std::to_string(loadProblems.size()) +
                      (loadProblems.size() == 1 ? " file problem" : " file problems") +
                      ". Opening it anyway could lose or overwrite files on the next save. Fix the files and open it again.\n";
    for (auto& p : loadProblems) {
        out += "\n- " + (p.file.empty() ? std::string() : p.file + (p.line > 0 ? ":" + std::to_string(p.line) : "") + ": ") +
               p.message;
        if (!p.hint.empty()) out += " (" + p.hint + ")";
    }
    return out;
}

void saveProject(const Project& p, std::set<std::string>& known, const std::map<std::string, std::string>& extra,
                 std::vector<std::string>* stale) {
    if (p.root.empty()) throw reject("save_failed", "the project has no directory to save to");
    QDir dir(q(p.root));
    auto files = projectFiles(p);
    for (auto& [rel, content] : extra) files[rel] = content;   // [PLAN-6] print plans, written with the design
    for (auto& [rel, content] : files) {
        std::string path = dir.filePath(q(rel)).toStdString();
        // Skip unchanged files so that timestamps stay meaningful.
        if (readAll(q(path)) == content) continue;
        writeFileAtomic(path, content);
    }
    // [SAVE-6] Remove the files of elements that no longer exist: only files this session read at load or
    // wrote itself, never one that appeared on disk meanwhile (it was never read, so it is not ours to drop).
    for (auto& rel : known)
        if (!files.count(rel) && isOwnedFile(q(rel)) && QFile::exists(dir.filePath(q(rel)))) {
            if (stale) stale->push_back(rel);
            else QFile::remove(dir.filePath(q(rel)));
        }
    known.clear();
    for (auto& [rel, content] : files) known.insert(rel);
    // [PRJ-9] Folders: every folder exists as a directory (an empty one too); a directory left empty
    // that is no longer a folder goes (deepest first; never one holding other files).
    std::set<QString> keep;
    for (auto& f : p.folders) keep.insert(q(f).replace("::", "/"));
    for (auto& k : keep) dir.mkpath(k);
    std::vector<QString> dirs;
    QDirIterator di(dir.absolutePath(), QDir::Dirs | QDir::NoDotAndDotDot, QDirIterator::Subdirectories);
    while (di.hasNext()) dirs.push_back(dir.relativeFilePath(di.next()));
    std::sort(dirs.begin(), dirs.end(), [](const QString& a, const QString& b) { return a.count('/') > b.count('/'); });
    for (auto& d : dirs) {
        if (d.startsWith('.') || d.contains("/.") || keep.count(d)) continue;
        bool holdsKept = false;
        for (auto& k : keep) holdsKept |= k.startsWith(d + "/");
        if (!holdsKept) dir.rmdir(d);   // only succeeds when empty
    }
}

std::vector<std::string> removeProjectFiles(const std::string& root, const std::vector<std::string>& rels) {
    QDir dir(q(root));
    std::vector<std::string> failed;
    for (auto& rel : rels) {
        if (!isOwnedFile(q(rel))) continue;   // only element files, never anything else
        if (!QFile::remove(dir.filePath(q(rel)))) { failed.push_back(rel); continue; }
        for (QString d = QFileInfo(q(rel)).path(); d != "." && !d.isEmpty(); d = QFileInfo(d).path())
            if (!dir.rmdir(d)) break;   // only empty ones
    }
    return failed;
}

} // namespace rc::io
