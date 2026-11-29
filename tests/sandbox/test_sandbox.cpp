// Scripts and sandbox [SCR-*, SBX-*], replies and documentation tools.
#include "eval/ComponentSystem.h"
#include "geom/Build.h"
#include "api/Registry.h"
#include "io/ProjectIO.h"
#include "script/Session.h"

#include <QDir>
#include <QProcess>
#include <QJsonArray>
#include <QSignalSpy>
#include <QtTest>
#include <QFile>
#include <QJsonObject>
#include <QRegularExpression>
#include <QTemporaryDir>

#include "api/PrintExport.h"
#include "api/Export.h"
#include "api/Motion.h"
#include "eval/Poses.h"
#include "geom/Cables.h"
#include <QJSEngine>
#include <QJsonDocument>
#include "slicer/Slicer.h"
#include <lib3mf_implicit.hpp>
#include <zip.h>
#include <set>
#include <cmath>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>

using namespace rc;
using namespace rc::script;

namespace {
QJsonObject s(const char* text) { return QJsonObject{{"script", QString::fromUtf8(text)}}; }
QJsonObject s(const std::string& text) { return s(text.c_str()); }

std::map<std::string, std::string> files(Session& ses) { return io::projectFiles(*ses.revisions().current().project); }

QString txt(const ToolReply& r) { return QString::fromStdString(r.text); }

// [EXM-7] The HTML page's scripts (kinematics.js, cables.js, run in QJSEngine) against the C++ at `target`: every body's
// placement, and every route's samples. "ok ..." with the largest differences, else what differs.
QString compareHtmlWithSolver(const Project& project, const std::string& name, const std::map<std::string, double>& target, int* meshCount) {
    const Component& comp = *project.component(name);
    std::vector<Problem> problems;
    auto cs0 = api::systemAtTarget(project, name, eval::poseValues(project, comp, "home", problems));
    auto cs1 = api::systemAtTarget(project, name, target);
    if (!cs0 || !cs1) return "the solver could not reach a pose";
    auto built = geom::build(project, *cs0);
    int meshes = 0, cables = 0;
    QJsonObject model = api::detail::htmlModel(project, comp, *cs0, built, "home", meshes, cables);
    if (meshCount) *meshCount = meshes;
    auto mat = [](const eval::ComponentSystem* s) {
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        s->worldTransform(R, t);
        QJsonArray m;
        for (int c = 0; c < 3; ++c) {
            for (int r = 0; r < 3; ++r) m.append(R(r, c));
            m.append(0);
        }
        for (int r = 0; r < 3; ++r) m.append(t[r]);
        m.append(1);
        return m;
    };
    QJsonObject expected, values;
    for (auto& b : built.bodies)
        if (!b.instance.empty()) expected[QString::fromStdString(b.instance)] = mat(cs1->systemAt(b.instance));
    for (auto& [p, v] : target) values[QString::fromStdString(p)] = v;
    // The routes as the C++ lays them at the pose, in the world, in the order the model lists them.
    QJsonArray paths;
    std::set<std::pair<std::string, std::string>> done;
    for (auto& b : built.bodies) {
        if (b.route.empty() || !done.insert({b.instance, b.route}).second) continue;
        auto* owner = const_cast<eval::ComponentSystem*>(b.instance.empty() ? cs1.get() : cs1->systemAt(b.instance));
        const Route* route = nullptr;
        for (auto& r : owner->component().routes)
            if (r.name == b.route) route = &r;
        std::vector<Problem> ignored;
        auto path = geom::routePath(*owner, *route, nullptr, ignored);
        Eigen::Matrix3d R;
        Eigen::Vector3d t;
        owner->worldTransform(R, t);
        QJsonArray cp, cy;
        if (path)
            for (size_t i = 0; i < path->p.size(); ++i) {
                Eigen::Vector3d p = R * path->p[i] + t, y = R * path->y[i];
                cp.append(QJsonArray{p.x(), p.y(), p.z()});
                cy.append(QJsonArray{y.x(), y.y(), y.z()});
            }
        paths.append(QJsonObject{{"p", cp}, {"y", cy}});
    }
    QJSEngine js;
    std::string err;
    for (const char* f : {"kinematics.js", "cables.js"}) {
        auto v = js.evaluate(api::detail::htmlScript(f, err), f);
        if (v.isError()) return v.toString();
    }
    auto json = [](const QJsonObject& o) { return QString::fromUtf8(QJsonDocument(o).toJson(QJsonDocument::Compact)); };
    js.globalObject().setProperty("model", js.evaluate("(" + json(model) + ")"));
    js.globalObject().setProperty("values", js.evaluate("(" + json(values) + ")"));
    js.globalObject().setProperty("expected", js.evaluate("(" + json(expected) + ")"));
    js.globalObject().setProperty("cpaths", js.evaluate("(" + json(QJsonObject{{"a", paths}}) + ").a"));
    auto v = js.evaluate(R"(
        var D = linkMotions(model, values), links = 0, worst = "", moved = false;
        for (var i = 0; i < model.bodies.length; ++i) {
            var b = model.bodies[i], cut = b.name.lastIndexOf("/");
            if (cut < 0) continue;
            var M = m4mul(D[b.link], b.m), e = expected[b.name.substring(0, cut)], d = 0;
            for (var k = 0; k < 16; ++k) d = Math.max(d, Math.abs(M[k] - e[k]) / (k >= 12 ? 100 : 1));
            if (d > links) { links = d; worst = b.name; }
        }
        for (i = 0; i < D.length; ++i) moved = moved || Math.abs(D[i][0] - 1) > 1e-6 || Math.abs(D[i][5] - 1) > 1e-6;
        var far = 0, turn = 0, wires = 0, resampled = 0;
        for (var r = 0; r < model.routes.length; ++r) {
            var path, c = cpaths[r];
            try { path = routeAtPose(model.routes[r], D); } catch (e) { throw "route " + model.routes[r].name + ": " + e; }
            if (!path || !c.p.length) { if (!path !== !c.p.length) throw "route " + model.routes[r].name + ": laid by only one side"; continue; }
            if (path.p.length === c.p.length)
                for (i = 0; i < path.p.length; ++i) {
                    far = Math.max(far, v3norm(v3sub(m4point(path.owner, path.p[i]), c.p[i])));
                    turn = Math.max(turn, v3norm(v3sub(m4vector(path.owner, path.y[i]), c.y[i])));
                }
            else {   // a run's sample count is ceil(length / step): a length on a boundary may round either way
                resampled += 1;
                for (i = 0; i < path.p.length; ++i) {
                    var p = m4point(path.owner, path.p[i]), y = m4vector(path.owner, path.y[i]), best = Infinity, by = null;
                    for (var k = 0; k + 1 < c.p.length; ++k) {
                        var a = c.p[k], ab = v3sub(c.p[k + 1], a), L2 = v3dot(ab, ab);
                        var u = L2 > 0 ? clamp(v3dot(v3sub(p, a), ab) / L2, 0, 1) : 0;
                        var dd = v3norm(v3sub(p, v3add(a, v3scale(ab, u))));
                        if (dd < best) { best = dd; by = u < 0.5 ? c.y[k] : c.y[k + 1]; }
                    }
                    far = Math.max(far, best / 1e4);    // within 0.01 mm of the C++ polyline (samples elsewhere on an arc)
                    turn = Math.max(turn, v3norm(v3sub(y, by)) / 5e4);   // ribbon direction at the nearest C++ sample
                }
            }
            wires += wireMesh(path, model.routes[r].wires[0]).indices.length > 0 ? 1 : 0;
        }
        [links, worst, far, turn, moved, wires, model.routes.length, resampled].join(",");
    )");
    if (v.isError()) return "differs: " + v.toString();
    const auto parts = v.toString().split(",");
    if (v.isError() || parts.size() != 8) return "differs: " + v.toString();
    const bool ok = parts[0].toDouble() < 1e-6 && parts[2].toDouble() < 1e-6 && parts[3].toDouble() < 1e-6 && parts[4] == "true" &&
                    parts[5] == parts[6];
    return QString(ok ? "ok" : "differs") + ": links " + parts[0] + " (" + parts[1] + "), cable samples " + parts[2] + " mm, ribbon " +
           parts[3] + ", moved " + parts[4] + ", routes laid " + parts[5] + " of " + parts[6] + ", meshes " + QString::number(meshes) +
           " for " + QString::number(model["bodies"].toArray().size()) + " bodies" +
           (parts[7] == "0" ? "" : ", " + parts[7] + " route(s) sampled differently (compared as curves)");
}
} // namespace

class TestSandbox : public QObject {
    Q_OBJECT
    QTemporaryDir home_;   // the slicers' settings and templates (and the trash) go here, not into the user's

private slots:
    void initTestCase() {
        qputenv("XDG_CONFIG_HOME", home_.filePath("config").toUtf8());
        qputenv("XDG_DATA_HOME", home_.filePath("data").toUtf8());
    }

    void editIsAllOrNothing() {
        Session ses(Project::newProject(""), {});
        auto before = files(ses);
        auto r = ses.call("edit", s("create_component(\"shapes::A\", \"A test Component\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                                    "declare_dimension(\"shapes::A\", \"w\", \"mm\", 1, \"Width\");\n"
                                    "declare_dimension(\"shapes::A\", \"w\", \"mm\", 1, \"Width again\");"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("line 3"), qPrintable(txt(r)));
        QVERIFY(txt(r).contains("nothing applied"));
        QVERIFY(files(ses) == before);                       // byte-identical
        QCOMPARE(int(ses.revisions().all().size()), 1);
    }

    void throwingAnyValueRollsBack() {
        Session ses(Project::newProject(""), {});
        auto before = files(ses);
        auto r = ses.call("edit", s("declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");\nthrow \"stop here\";"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("stop here") && txt(r).contains("line 2"), qPrintable(txt(r)));
        QVERIFY(files(ses) == before);
    }

    void oneEditOneRevision() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s("declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");\n"
                                    "declare_dimension(\"Main\", \"b\", \"mm\", 2, \"B\");"));
        QVERIFY2(!r.isError, r.text.c_str());
        QCOMPARE(int(ses.revisions().all().size()), 2);
        QVERIFY(txt(r).contains("Main: design DOF 2"));
        QVERIFY(txt(r).contains("(unsaved)"));
        ses.call("undo", {});
        QVERIFY(!ses.revisions().current().project->component("Main")->dimension("a"));
        ses.call("redo", {});
        QVERIFY(ses.revisions().current().project->component("Main")->dimension("a"));
        QCOMPARE(int(ses.revisions().all().size()), 4);     // undo and redo are revisions too
    }

    void changeReportGivesWorldDirections() {
        // A plane translated from the origin keeps the origin's +Z normal; the report says so.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s("declare_anchor(\"Main\", \"back_plane\", \"plane\", \"translate(origin, -7mm, 0mm, 0mm)\", \"Back\");\n"
                                    "declare_anchor(\"Main\", \"side_plane\", \"plane\", \"origin.yz\", \"Side\");\n"
                                    "create_sketch(\"Main\", \"p\", \"origin.xz\");"));
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).contains("anchor back_plane (plane): through (-7, 0, 0), normal +Z"), qPrintable(txt(r)));
        QVERIFY2(txt(r).contains("anchor side_plane (plane): through (0, 0, 0), normal +X"), qPrintable(txt(r)));
        QVERIFY2(txt(r).contains("sketch p on origin.xz") && txt(r).contains("normal -Y"), qPrintable(txt(r)));
        // Unchanged anchors are not repeated.
        r = ses.call("edit", s("declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");"));
        QVERIFY2(!txt(r).contains("back_plane"), qPrintable(txt(r)));
    }

    void exposeOriginAndLateMerge() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"shapes::Peg\", \"A peg\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"shapes::Peg\", \"body\", \"material\", \"materials::PLA\", \"Body\");\n"
            "create_sketch(\"shapes::Peg\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"shapes::Peg\", \"base\", circle(\"rim\", {radius: 2}));\n"
            "add_constraint(\"shapes::Peg\", sketch(\"base\", coincident(\"rim.centre\", \"origin\")));\n"
            "add_constraint(\"shapes::Peg\", sketch(\"base\", equation(\"rim.radius = 2mm\")));\n"
            "add_feature(\"shapes::Peg\", extrude(\"peg\", {sketch: \"base\", distance: 5, layer: \"body\"}));\n"
            "expose_anchor(\"shapes::Peg\", \"origin\", {as: \"base_frame\"});\n"
            "expose_layer(\"shapes::Peg\", \"body\");\n"
            // The merge names an instance added further down: checked when the script ends.
            "declare_layer(\"Main\", \"pegs\", \"material\", \"materials::PLA\", \"Pegs\", {merge: [\"peg_a.body\"]});\n"
            "add_instance(\"Main\", \"peg_a\", \"shapes::Peg\", {doc: \"First peg\"});\n"
            "add_constraint(\"Main\", mate_fixed(\"peg_a.base_frame\", \"origin\"));"));
        QVERIFY2(!r.isError, r.text.c_str());
        // A merge naming an instance that never appears still fails at the end.
        r = ses.call("edit", s("declare_layer(\"Main\", \"more\", \"material\", \"materials::PLA\", \"More\", {merge: [\"peg_z.body\"]});"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("peg_z"), qPrintable(txt(r)));
    }

    void interferenceVersusTouching() {
        // [CD-1] Two parts sharing volume are reported; touching parts are not.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_dimension(\"Main\", \"lift\", \"mm\", 3, \"Height of the upper disc\");\n"
            "add_constraint(\"Main\", equation(\"lift = 3mm\", {name: \"fix_lift\"}));\n"
            "declare_anchor(\"Main\", \"upper_plane\", \"plane\", \"offset(origin.xy, lift)\", \"Bottom of the upper disc\");\n"
            "for (const [layer, plane] of [[\"lower\", \"origin.xy\"], [\"upper\", \"upper_plane\"]]) {\n"
            "  declare_layer(\"Main\", layer, \"material\", \"materials::PLA\", \"A disc\");\n"
            "  create_sketch(\"Main\", layer + \"_section\", plane);\n"
            "  add_sketch_entity(\"Main\", layer + \"_section\", circle(\"rim\", {radius: 5}));\n"
            "  add_constraint(\"Main\", sketch(layer + \"_section\", coincident(\"rim.centre\", \"origin\")));\n"
            "  add_constraint(\"Main\", sketch(layer + \"_section\", equation(\"rim.radius = 5mm\")));\n"
            "  add_feature(\"Main\", extrude(layer + \"_disc\", {sketch: layer + \"_section\", distance: 5, layer: layer}));\n"
            "}"));
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("query", s("return check_design(\"Main\").problems.filter(p => p.code == \"interference\");"));
        QVERIFY2(txt(r).contains("parts `lower` and `upper` overlap") && txt(r).contains("157.1 mm3"), qPrintable(txt(r)));
        // The hint writes out the modifier that makes room for one in the other; applying it clears the overlap.
        const QString modifier = "add_modifier(\\\"Main\\\", \\\"room_for_lower\\\", \\\"cut\\\", \\\"lower\\\", [\\\"upper\\\"]";
        QVERIFY2(txt(r).contains(modifier), qPrintable(txt(r)));
        r = ses.call("edit", s("add_modifier(\"Main\", \"room_for_lower\", \"cut\", \"lower\", [\"upper\"], \"Pocket in upper for lower\");"));
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("query", s("return check_design(\"Main\").problems.filter(p => p.code == \"interference\").length;"));
        QCOMPARE(txt(r), QString("0"));
        r = ses.call("edit", s("remove_member(\"Main\", \"modifier\", \"room_for_lower\");"));
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("edit", s("set_constraint_value(\"Main\", \"fix_lift\", \"lift = 5mm\");"));
        if (r.isError) r = ses.call("edit", s("remove_member(\"Main\", \"constraint\", \"fix_lift\");\n"
                                              "add_constraint(\"Main\", equation(\"lift = 5mm\", {name: \"fix_lift\"}));"));
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("query", s("return check_design(\"Main\").problems.filter(p => p.code == \"interference\").length;"));
        QCOMPARE(txt(r), QString("0"));
    }

    // [CAB-6, CAB-7] Cable checks: limits, length, kinks and interference (touching allowed); through frames and curves.
    void cableChecks() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::wire_black\", \"#202020\", \"black\");\n"
            "create_material(\"materials::wire_red\", \"#C02020\", \"red\");\n"
            "create_material(\"materials::PLA\", \"#8090A0\", \"PLA\");\n"
            "create_component(\"Lead\", \"A two-wire ribbon. Runs along X; ribbon across Y.\", {supply_method: \"none\"});\n"
            "create_sketch(\"Lead\", \"section\", \"origin.yz\");\n"
            "add_sketch_entity(\"Lead\", \"section\", circle(\"black\", {centre: [-0.635, 0], radius: 0.55}));\n"
            "add_sketch_entity(\"Lead\", \"section\", circle(\"red\", {centre: [0.635, 0], radius: 0.55}));\n"
            "define_cable(\"Lead\", \"section\", [{entity: \"black\", material: \"materials::wire_black\"}, {entity: \"red\", material: \"materials::wire_red\"}],\n"
            "             {min_bend_radius: {flat: 2, edgewise: 6}, max_twist: 2});\n"
            "set_supply_method(\"Main\", \"manufactured\", \"fdm\");\n"
            "declare_layer(\"Main\", \"block\", \"material\", \"materials::PLA\", \"The block with a groove\");\n"
            "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"floor\", {width: 40, height: 20, centre: [20, 0]}));\n"
            "add_feature(\"Main\", extrude(\"floor\", {sketch: \"base\", profile: [\"floor\"], distance: 3.9, layer: \"block\"}));\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"wall_a\", {width: 40, height: 8.815, centre: [20, 5.5925]}));\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"wall_b\", {width: 40, height: 8.815, centre: [20, -5.5925]}));\n"
            "add_feature(\"Main\", extrude(\"walls\", {sketch: \"base\", profile: [\"wall_a\", \"wall_b\"], distance: 5, layer: \"block\"}));\n"
            "declare_anchor(\"Main\", \"in_frame\", \"frame\", analytic(\"translate(origin, -5mm, 0mm, 4.45mm)\"), \"Lead start\");\n"
            "declare_anchor(\"Main\", \"out_frame\", \"frame\", analytic(\"translate(origin, 45mm, 0mm, 4.45mm)\"), \"Lead end\");\n"
            "add_route(\"Main\", \"lead\", {cable: \"Lead\", from: \"in_frame\", to: \"out_frame\"}, \"Lead lying in the groove\");"));
        QVERIFY2(!r.isError, r.text.c_str());
        auto codes = [&](const char* extra) {
            auto q = ses.call("query", s((QString(extra) + "\nreturn check_design(\"Main\").problems.map(p => p.code).join(\",\");").toStdString().c_str()));
            return txt(q);
        };
        // A lead lying exactly in its groove touches it: no interference. Pushed 0.1 mm into a wall: interference.
        QVERIFY2(!codes("").contains("cable_interference"), qPrintable(codes("")));
        QString moved = codes("remove_member(\"Main\", \"route\", \"lead\");\n"
                              "declare_anchor(\"Main\", \"a2\", \"frame\", analytic(\"translate(origin, -5mm, 0.1mm, 4.4mm)\"), \"off\");\n"
                              "declare_anchor(\"Main\", \"b2\", \"frame\", analytic(\"translate(origin, 45mm, 0.1mm, 4.4mm)\"), \"off\");\n"
                              "add_route(\"Main\", \"lead2\", {cable: \"Lead\", from: \"a2\", to: \"b2\"}, \"Pushed into a wall\");");
        QVERIFY2(moved.contains("cable_interference"), qPrintable(moved));
        // Limits and length, above the block: an edgewise corner too tight, a twist too fast, a cable too short, a kink.
        QString lim = codes(
            "declare_anchor(\"Main\", \"s\", \"frame\", analytic(\"translate(origin, 0mm, 0mm, 20mm)\"), \"start\");\n"
            "declare_anchor(\"Main\", \"c\", \"frame\", analytic(\"translate(origin, 20mm, 0mm, 20mm)\"), \"corner, ribbon in the bend's plane\");\n"
            "declare_anchor(\"Main\", \"t\", \"frame\", analytic(\"rotate(translate(origin, 20mm, 10mm, 20mm), x, 90deg)\"), \"twisted, kinked\");\n"
            "declare_anchor(\"Main\", \"e\", \"frame\", analytic(\"rotate(translate(origin, 20mm, 30mm, 20mm), z, 90deg)\"), \"end\");\n"
            "add_route(\"Main\", \"over\", {cable: \"Lead\", from: \"s\", via: [{anchor: \"c\", bend_radius: 3}, {anchor: \"t\", through: true}],\n"
            "          to: \"e\", length: 20}, \"Over the block\");");
        for (const char* c : {"cable_bend_too_tight", "cable_twist_too_fast", "cable_too_short", "cable_kink"})
            QVERIFY2(lim.contains(c), qPrintable(c + (": " + lim)));
        // Through frames: a curve between them leaves and arrives along their X; listed among the bends.
        r = ses.call("query", s(
            "declare_anchor(\"Main\", \"p\", \"frame\", analytic(\"translate(origin, 0mm, 0mm, 30mm)\"), \"start, X along +X\");\n"
            "declare_anchor(\"Main\", \"q\", \"frame\", analytic(\"rotate(translate(origin, 30mm, 30mm, 40mm), z, 90deg)\"), \"X along +Y\");\n"
            "declare_anchor(\"Main\", \"z\", \"frame\", analytic(\"rotate(translate(origin, 30mm, 50mm, 40mm), z, 90deg)\"), \"end\");\n"
            "add_route(\"Main\", \"free\", {cable: \"Lead\", from: \"p\", via: [{anchor: \"q\", through: true}], to: \"z\"}, \"A free span\");\n"
            "const g = get_route(\"Main\", \"free\", {points: true});\n"
            "const curve = g.bends.filter(b => b.kind == \"curve\");\n"
            "const a0 = g.along[0], n = g.points.length;\n"
            "return [curve.length, curve[0].via, curve[0].to, Math.round(a0[0] * 1000), g.start_angle < 0.01, g.end_angle < 0.01, "
            "        curve[0].limit !== undefined, (g.kinks || []).length].join(\",\");"));
        QVERIFY2(!r.isError && txt(r).endsWith("1,p,q,1000,true,true,true,0"), qPrintable(txt(r)));
        // A via is a corner or a through frame, not both; the file keeps both kinds and the limits.
        r = ses.call("query", s("add_route(\"Main\", \"bad\", {cable: \"Lead\", from: \"in_frame\", via: [{anchor: \"out_frame\", bend_radius: 2, through: true}], "
                                "to: \"in_frame\"}, \"bad\");"));
        QVERIFY2(r.isError && txt(r).contains("not both"), qPrintable(txt(r)));
        r = ses.call("edit", s("declare_anchor(\"Main\", \"mid\", \"frame\", analytic(\"translate(origin, 20mm, 0mm, 4.45mm)\"), \"Groove middle\");\n"
                               "remove_member(\"Main\", \"route\", \"lead\");\n"
                               "add_route(\"Main\", \"lead\", {cable: \"Lead\", from: \"in_frame\", via: [{anchor: \"mid\", through: true}], to: \"out_frame\", "
                               "length: 80}, \"Lead lying in the groove\");"));
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("query", s("return get_component_text(\"Main\") + get_component_text(\"Lead\");"));
        QVERIFY2(txt(r).contains("through=\"true\"") && txt(r).contains("length=\"80") && txt(r).contains("min_bend_edgewise=\"6") &&
                     txt(r).contains("max_twist=\"2\""),
                 qPrintable(txt(r)));
    }

    // [CAB-8] A wire may be any closed loop (a flat oval jacket); [ANC-8] an anchor replaced in place keeps its exposure.
    void flatCableAndAnchorReplace() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::jacket\", \"#E0E0E0\", \"jacket\");\n"
            "create_component(\"Cord\", \"A flat oval cord, 6 x 2 mm. Runs along X; flat across Y.\", {supply_method: \"none\"});\n"
            "create_sketch(\"Cord\", \"section\", \"origin.yz\");\n"
            "add_sketch_entity(\"Cord\", \"section\", line(\"top\", {from: [2, 1], to: [-2, 1]}));\n"
            "add_sketch_entity(\"Cord\", \"section\", arc(\"left_end\", {centre: [-2, 0], radius: 1, start_angle: 90, end_angle: 270}));\n"
            "add_sketch_entity(\"Cord\", \"section\", line(\"bottom\", {from: [-2, -1], to: [2, -1]}));\n"
            "add_sketch_entity(\"Cord\", \"section\", arc(\"right_end\", {centre: [2, 0], radius: 1, start_angle: -90, end_angle: 90}));\n"
            "return define_cable(\"Cord\", \"section\", [{entity: \"top\", material: \"materials::jacket\"}]);"));
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("edit", s(
            "declare_anchor(\"Main\", \"s\", \"frame\", analytic(\"translate(origin, 0mm, 0mm, 10mm)\"), \"start\");\n"
            "declare_anchor(\"Main\", \"e\", \"frame\", analytic(\"translate(origin, 40mm, 0mm, 10mm)\"), \"end\");\n"
            "expose_anchor(\"Main\", \"e\");\n"
            "add_route(\"Main\", \"cord\", {cable: \"Cord\", from: \"s\", to: \"e\"}, \"A straight cord\");\n"
            "const b = get_bounding_box(\"Main\", {layer: \"cord\"});\n"
            "return b.min.concat(b.max).map(v => Math.round(v * 100) / 100).join(\",\");"));
        QVERIFY2(!r.isError && txt(r).startsWith("0,-3,9,40,3,11"), qPrintable(txt(r)));
        // A flat corner tighter than half the thickness folds it; a wider one is fine and measured at the centroid.
        auto corner = [&](const char* radius) {
            return ses.call("query", s((QString(
                "declare_anchor(\"Main\", \"c\", \"frame\", analytic(\"translate(origin, 40mm, 0mm, 10mm)\"), \"corner\");\n"
                "declare_anchor(\"Main\", \"up\", \"frame\", analytic(\"rotate(translate(origin, 40mm, 0mm, 40mm), y, -90deg)\"), \"up\");\n"
                "add_route(\"Main\", \"bent\", {cable: \"Cord\", from: \"s\", via: [{anchor: \"c\", bend_radius: %1}], to: \"up\"}, \"bent\");\n"
                "return get_route(\"Main\", \"bent\").bends[0].innermost;").arg(radius)).toStdString().c_str()));
        };
        r = corner("0.8");
        QVERIFY2(r.isError && txt(r).contains("would fold") && txt(r).contains("reach towards the centre"), qPrintable(txt(r)));
        r = corner("3");
        QVERIFY2(!r.isError && txt(r).endsWith("3"), qPrintable(txt(r)));
        // Two wires in one loop, and a point, are refused.
        r = ses.call("query", s("define_cable(\"Cord\", \"section\", [{entity: \"top\", material: \"materials::jacket\"}, "
                                "{entity: \"left_end\", material: \"materials::jacket\"}]);"));
        QVERIFY2(r.isError && txt(r).contains("same loop"), qPrintable(txt(r)));
        // [ANC-8] Replace moves the exposed end; the route follows. Without replace: refused, pointing to it.
        r = ses.call("edit", s("declare_anchor(\"Main\", \"e\", \"frame\", analytic(\"translate(origin, 60mm, 0mm, 10mm)\"), \"end, further\", {replace: true});\n"
                               "return get_bounding_box(\"Main\", {layer: \"cord\"}).max[0];"));
        QVERIFY2(!r.isError && txt(r).startsWith("60"), qPrintable(txt(r)));
        r = ses.call("query", s("return get_component_text(\"Main\");"));
        QVERIFY2(txt(r).contains("60mm") && txt(r).contains("expose"), qPrintable(txt(r)));
        r = ses.call("query", s("declare_anchor(\"Main\", \"e\", \"frame\", analytic(\"translate(origin, 1mm, 0mm, 0mm)\"), \"again\");"));
        QVERIFY2(r.isError && txt(r).contains("replace: true"), qPrintable(txt(r)));
        r = ses.call("query", s("declare_anchor(\"Main\", \"e\", \"point\", analytic(\"translate(origin, 1mm, 0mm, 0mm)\"), \"a point\", {replace: true});"));
        QVERIFY2(r.isError && txt(r).contains("keeps the type"), qPrintable(txt(r)));
        r = ses.call("query", s("declare_anchor(\"Main\", \"nope\", \"frame\", analytic(\"translate(origin, 1mm, 0mm, 0mm)\"), \"x\", {replace: true});"));
        QVERIFY2(r.isError && txt(r).contains("to replace"), qPrintable(txt(r)));
    }

    // [EXM-7] The HTML export: one page, placeholders filled, copies sharing a mesh; its scripts (run here in QJSEngine)
    // move the links as the solver does and lay the cable as routePath does, at another pose.
    void htmlExportMatchesTheSolver() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#8090A0\", \"PLA\");\n"
            "create_material(\"materials::wire_red\", \"#C02020\", \"red\");\n"
            "create_component(\"Lead\", \"A two-wire ribbon. Runs along X; ribbon across Y.\", {supply_method: \"none\"});\n"
            "create_sketch(\"Lead\", \"section\", \"origin.yz\");\n"
            "add_sketch_entity(\"Lead\", \"section\", circle(\"a\", {centre: [-0.6, 0], radius: 0.5}));\n"
            "add_sketch_entity(\"Lead\", \"section\", circle(\"b\", {centre: [0.6, 0], radius: 0.5}));\n"
            "define_cable(\"Lead\", \"section\", [{entity: \"a\", material: \"materials::wire_red\"}, {entity: \"b\", material: \"materials::wire_red\"}]);\n"
            "create_component(\"Arm\", \"A bar along X. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"Arm\", \"bar\", \"material\", \"materials::PLA\", \"Bar\");\n"
            "create_sketch(\"Arm\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Arm\", \"base\", rectangle(\"r\", {width: 30, height: 4, centre: [15, 0]}));\n"
            "add_feature(\"Arm\", extrude(\"bar\", {sketch: \"base\", distance: 3, layer: \"bar\"}));\n"
            "expose_layer(\"Arm\", \"bar\");\n"
            "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot\");\n"
            "declare_anchor(\"Arm\", \"tip_frame\", \"frame\", analytic(\"rotate(translate(origin, 30mm, 0mm, 0mm), y, 20deg)\"), \"Tip\");\n"
            "declare_anchor(\"Arm\", \"lead_frame\", \"frame\", analytic(\"translate(origin, 15mm, 0mm, 6mm)\"), \"Lead passes here\");\n"
            "for (const a of [\"pivot_frame\", \"tip_frame\", \"lead_frame\"]) expose_anchor(\"Arm\", a);\n"
            "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"First arm\"});\n"
            "add_instance(\"Main\", \"tip\", \"Arm\", {doc: \"Second arm\"});\n"
            "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", analytic(\"rotate(translate(origin, 10mm, 5mm, 0mm), x, 30deg)\"), \"Hinge\");\n"
            "declare_anchor(\"Main\", \"start_frame\", \"frame\", analytic(\"translate(origin, -10mm, 5mm, 6mm)\"), \"Lead start\");\n"
            "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [-90, 90], doc: \"Swing\"});\n"
            "add_joint(\"Main\", \"wrist\", \"universal\", \"arm.tip_frame\", \"tip.pivot_frame\", {range: {angle_x: [-60, 60], angle_y: [-60, 60]}, doc: \"Wrist\"});\n"
            "define_pose(\"Main\", \"up\", {hinge: 40}, \"Up\");\n"
            "add_route(\"Main\", \"lead\", {cable: \"Lead\", from: \"start_frame\", via: [{anchor: \"arm.lead_frame\", through: true}], "
            "to: \"tip.lead_frame\"}, \"Across both joints\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        auto project = ses.revisions().current().project;

        QTemporaryDir dir;
        api::MeshExportRequest req;
        req.component = "Main";
        req.path = dir.filePath("main.html").toStdString();
        auto res = api::exportMesh(*project, req);
        QVERIFY2(res.ok, res.text.c_str());
        QFile f(dir.filePath("main.html"));
        QVERIFY(f.open(QIODevice::ReadOnly));
        const QString page = QString::fromUtf8(f.readAll());
        QVERIFY(!page.contains("$title$") && !page.contains("/*$model$*/") && !page.contains("/*$icons$*/") && !page.contains("<script src="));
        QVERIFY(page.contains("<title>Main</title>") && page.contains("<svg") && page.contains("function layPath"));
        QVERIFY2(QString::fromStdString(res.text).contains("1 cable route"), res.text.c_str());

        // The model at home; the page's scripts against the solver at another pose (copies share one mesh).
        const Component& comp = *project->component("Main");
        std::vector<Problem> problems;
        auto target = eval::poseValues(*project, comp, "home", problems);
        double k = 0.3;
        for (auto& j : eval::allJoints(*project, comp)) target[j.path()] = (k += 0.2);
        int meshes = 0;
        const QString cmp = compareHtmlWithSolver(*project, "Main", target, &meshes);
        QCOMPARE(meshes, 1);
        QVERIFY2(cmp.startsWith("ok"), qPrintable(cmp));
    }

    // ROBOTCAD_HTML_CHECK=<project dir>:<Component>: the same comparison on a real project, every joint at 0.15 of its range.
    void htmlExportOnAProject() {
        const QString spec = qEnvironmentVariable("ROBOTCAD_HTML_CHECK");
        if (spec.isEmpty()) QSKIP("set ROBOTCAD_HTML_CHECK=<project dir>:<Component>");
        std::vector<Problem> problems;
        Project project = io::loadProject(spec.section(':', 0, 0).toStdString(), problems);
        const std::string name = spec.section(':', 1).toStdString();
        const Component& comp = *project.component(name);
        auto target = eval::poseValues(project, comp, "home", problems);
        int i = 0;
        for (auto& j : eval::allJoints(project, comp)) target[j.path()] = (j.bounded ? 0.15 * (++i % 2 ? j.hi : j.lo) : 0.1);
        const QString cmp = compareHtmlWithSolver(project, name, target, nullptr);
        QVERIFY2(cmp.startsWith("ok"), qPrintable(cmp));
        qInfo("%s", qPrintable(cmp));
    }

    // [SCR-11] A query may change its own copy to try a what-if; nothing is kept, and the reply says so.
    void queryChangesOnlyItsOwnCopy() {
        Session ses(Project::newProject(""), {});
        const int rev = ses.revisions().current().id;
        auto r = ses.call("query", s("create_component(\"X\", \"doc\", {supply_method: \"none\"});\n"
                                     "return list_elements().map(e => e.name).includes(\"X\");"));
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).startsWith("Nothing was applied") && txt(r).contains("only for trying what-ifs") &&
                     txt(r).contains("revision #" + QString::number(rev)) && txt(r).endsWith("true"),
                 qPrintable(txt(r)));
        QCOMPARE(ses.revisions().current().id, rev);
        r = ses.call("query", s("return list_elements().map(e => e.name).includes(\"X\");"));
        QCOMPARE(txt(r), QString("false"));   // a plain query: no notice
        r = ses.call("query", s("return typeof add_constraint + typeof get_outline;"));
        QCOMPARE(txt(r), QString("functionfunction"));
        // The window shows the design, not the query's what-if.
        r = ses.call("query", s("create_component(\"Y\", \"doc\", {supply_method: \"none\"});\nshow_pose(\"Main\", {});"));
        QVERIFY2(r.isError && txt(r).contains("cannot show a query's own changes"), qPrintable(txt(r)));
    }

    // [REP-6] A failed edit still returns what it attached: the state it reached, not applied.
    void failedEditReturnsItsImages() {
        Session ses(Project::newProject(""), {});
        const int rev = ses.revisions().current().id;
        auto r = ses.call("edit", s("create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                                    "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"The body\");\n"
                                    "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
                                    "add_sketch_entity(\"Main\", \"base\", circle(\"rim\", {radius: 20}));\n"
                                    "add_feature(\"Main\", extrude(\"disc\", {sketch: \"base\", distance: 5, layer: \"solid\"}));\n"
                                    "attach(render_view(\"Main\", {view: \"top\"}), \"the disc\");\n"
                                    "throw new Error(\"the disc is too small\");"));
        QVERIFY(r.isError);
        QCOMPARE(int(r.images.size()), 1);
        QVERIFY2(txt(r).contains("too small") && txt(r).contains("which was not applied"), qPrintable(txt(r)));
        QCOMPARE(ses.revisions().current().id, rev);
    }

    void noClockRandomFilesNetworkModules() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("query", s("return [typeof Date, typeof Math.random, typeof require, typeof Qt, typeof print,"
                                     " typeof XMLHttpRequest, typeof console, typeof __host, typeof gc].join(',');"));
        QCOMPARE(txt(r), QString("undefined,undefined,undefined,undefined,undefined,undefined,undefined,undefined,undefined"));
        // Every form of import [SBX-4].
        for (const char* src : {"import x from '/etc/passwd'; return 1;", "return import('/etc/passwd');",
                                "import('/etc/passwd').then(x => 1); return 1;", "export const a = 1;"}) {
            r = ses.call("query", s(src));
            QVERIFY2(r.isError, src);
        }
        // Reaching the global object another way gives the same closed world.
        r = ses.call("query", s("const g = Function('return this')(); return typeof g.Date + typeof g.__host;"));
        QCOMPARE(txt(r), QString("undefinedundefined"));
        r = ses.call("query", s("return typeof (new Function('return Date'))();"));
        QVERIFY(r.isError);  // ReferenceError: Date is not defined
    }

    void infiniteLoopIsStopped() {
        Session ses(Project::newProject(""), {});
        ses.limits().timeoutMs = 500;
        QElapsedTimer t;
        t.start();
        auto r = ses.call("edit", s("declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");\nwhile (true) {}"));
        QVERIFY(r.isError);
        QVERIFY(txt(r).contains("time limit"));
        QVERIFY(t.elapsed() < 5000);
        QCOMPARE(int(ses.revisions().all().size()), 1);
    }

    void memoryExhaustionIsStopped() {
        Session ses(Project::newProject(""), {});
        ses.limits().memoryGrowthBytes = 300LL * 1024 * 1024;
        auto r = ses.call("query", s("const a = []; while (true) a.push(new Array(100000).fill(1.5)); return 0;"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("too much memory") || txt(r).contains("JavaScript error"), qPrintable(txt(r)));
        // The application is still alive and usable.
        r = ses.call("query", s("return 1 + 1;"));
        QCOMPARE(txt(r), QString("2"));
    }

    void catchingARejection() {
        // A rejected call changes nothing and throws a catchable Error with the problem's code; the reply says so.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s("var code = '';\n"
                                    "try { create_component(\"Main\", \"duplicate\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"}); } catch (e) { code = e.code; }\n"
                                    "declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");\nreturn code;"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY2(txt(r).contains("caught at line 2") && txt(r).contains("already exists"), qPrintable(txt(r)));
        QVERIFY(ses.revisions().current().project->component("Main")->dimension("a"));
        QCOMPARE(int(ses.revisions().all().size()), 2);
        // Not caught: the script is aborted as before.
        r = ses.call("edit", s("declare_dimension(\"Main\", \"b\", \"mm\", 1, \"B\");\n"
                               "create_component(\"Main\", \"duplicate\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("line 2") && txt(r).contains("nothing applied"), qPrintable(txt(r)));
        QVERIFY(!ses.revisions().current().project->component("Main")->dimension("b"));
        // Caught, then the script fails on its own: the rejection is not reported as the cause.
        r = ses.call("edit", s("try { create_component(\"Main\", \"x\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"}); } catch (e) {}\nthrow \"mine\";"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("mine"), qPrintable(txt(r)));
    }

    void removeMembersInAnyOrder() {
        // [SCR-4] References are checked at the end of the script, not at each removal.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s("declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");\n"
                                    "declare_dimension(\"Main\", \"b\", \"mm\", 2, \"B\");\n"
                                    "add_constraint(\"Main\", equation(\"b = 2 * a\"), {name: \"twice\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit", s("remove_member(\"Main\", \"dimension\", \"a\");\n"
                               "remove_member(\"Main\", \"constraint\", \"twice\");\n"
                               "remove_member(\"Main\", \"dimension\", \"b\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY(!ses.revisions().current().project->component("Main")->dimension("a"));
        ses.call("undo", {});
        // Something still refers to the removed member when the script ends: named, nothing applied.
        r = ses.call("edit", s("remove_member(\"Main\", \"dimension\", \"a\");"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("still referred to by") && txt(r).contains("twice") &&
                     txt(r).contains("at the end of the script"), qPrintable(txt(r)));
        QVERIFY(ses.revisions().current().project->component("Main")->dimension("a"));
        // Removed and declared again under the same name: the references stay valid.
        r = ses.call("edit", s("remove_member(\"Main\", \"dimension\", \"a\");\n"
                               "declare_dimension(\"Main\", \"a\", \"mm\", 3, \"A again\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
    }

    // [BOM-1, BOM-2, BOM-4] How Components are obtained: required in create_component, setters with their rules,
    // list_elements fields, design problems (not edit rejections) in check_design, a product's children.
    void supplyMethods() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s("create_component(\"p::A\", \"A part\");"));
        QVERIFY2(r.isError && txt(r).contains("properties"), qPrintable(txt(r)));
        r = ses.call("edit", s("create_component(\"p::A\", \"A part\", {supply_method: \"made\"});"));
        QVERIFY2(r.isError && txt(r).contains("purchased"), qPrintable(txt(r)));
        r = ses.call("edit", s("create_component(\"p::A\", \"A part\", {supply_method: \"manufactured\"});"));
        QVERIFY2(r.isError && txt(r).contains("manufacturing_process"), qPrintable(txt(r)));
        r = ses.call("edit", s("create_component(\"p::A\", \"A part\", {supply_method: \"purchased\", manufacturing_process: \"fdm\"});"));
        QVERIFY2(r.isError && txt(r).contains("only for manufactured"), qPrintable(txt(r)));
        // Main of a new project has none: a design problem, which does not stop edits.
        r = ses.call("query", s("return check_design(\"Main\").problems.map(p => p.code).join(\",\");"));
        QVERIFY2(txt(r).contains("supply_method_missing"), qPrintable(txt(r)));
        r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Part\", \"A printed part. Origin at a corner.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Part\", \"body\", \"material\", \"materials::PLA\", \"The part\");\n"
            "create_component(\"p::Screw\", \"A bought screw. Origin at its head.\", {supply_method: \"purchased\"});\n"
            "create_component(\"p::Sub\", \"A sub-assembly. Origin at its base.\", {supply_method: \"none\"});\n"
            "create_component(\"p::Loose\", \"Undeclared (as in an older project).\", {supply_method: \"none\"});\n"
            "add_instance(\"p::Sub\", \"part\", \"p::Part\", {doc: \"The part\"});\n"
            "add_instance(\"p::Sub\", \"loose\", \"p::Loose\", {doc: \"Undeclared\"});\n"
            "add_instance(\"Main\", \"sub\", \"p::Sub\", {doc: \"The sub-assembly\"});\n"
            "add_instance(\"Main\", \"screw\", \"p::Screw\", {doc: \"A screw\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit", s("set_supply_method(\"p::Part\", \"none\");"));
        QVERIFY2(r.isError && txt(r).contains("material layer"), qPrintable(txt(r)));
        r = ses.call("query", s("return JSON.stringify(list_elements(\"p\").map(e => [e.name, e.supply_method, e.manufacturing_process || \"\", e.will_generate_bom]));"));
        QVERIFY2(txt(r).contains("[\"p::Part\",\"manufactured\",\"fdm\",false]") && txt(r).contains("[\"p::Screw\",\"purchased\",\"\",false]"), qPrintable(txt(r)));
        r = ses.call("query", s("return list_elements().filter(e => e.will_generate_bom).map(e => e.name).join(\",\");"));
        QCOMPARE(txt(r).trimmed(), QString("Main"));
        r = ses.call("query", s("return check_design(\"Main\").problems.filter(p => p.guide == \"bom\").length;"));
        QCOMPARE(txt(r).trimmed(), QString("0"));
        // A product reports a Component in it that does not say (written as an older file would be).
        {
            Project p = *ses.revisions().current().project;
            p.editComponent("p::Loose").supplyMethod.clear();
            Session older(std::move(p), {});
            r = older.call("query", s("return check_design(\"Main\").problems.filter(p => p.code == \"supply_method_missing\").map(p => p.message).join(\"|\");"));
            QVERIFY2(txt(r).contains("in the product `Main`") && txt(r).contains("p::Loose"), qPrintable(txt(r)));
            r = older.call("edit", s("set_doc(\"p::Loose\", \"Still undeclared, but edits go on.\");"));
            QVERIFY2(!r.isError, qPrintable(txt(r)));
        }
        // Templates are not products; the print face is a faces anchor.
        r = ses.call("edit", s("create_component(\"p::T\", \"A template\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                               "declare_parameter(\"p::T\", \"n\", \"number\", 2, \"How many\");\n"
                               "set_will_generate_bom(\"p::T\", true);"));
        QVERIFY2(r.isError && txt(r).contains("template"), qPrintable(txt(r)));
        r = ses.call("edit", s("declare_anchor(\"p::Part\", \"pt\", \"point\", \"origin\", \"A point\");\n"
                               "set_print_face(\"p::Part\", \"body\", \"pt\");"));
        QVERIFY2(r.isError && txt(r).contains("not a faces anchor"), qPrintable(txt(r)));
    }

    // [BOM-10] A parameter that puts a feature on the other side makes the mirror image: the same volume, area and
    // principal moments, but another part to make. Copies turned around are still one part.
    void bomMirrorByParameter() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Hook\", \"A plate with a peg on one side. Origin at its centre, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_parameter(\"p::Hook\", \"side\", \"number\", 1, \"Which side the peg is on: +1 on +X, -1 on -X\");\n"
            "declare_layer(\"p::Hook\", \"body\", \"material\", \"materials::PLA\", \"The plate\");\n"
            "create_sketch(\"p::Hook\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Hook\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_feature(\"p::Hook\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 4, layer: \"body\"}), {doc: \"The slab\"});\n"
            "create_sketch(\"p::Hook\", \"peg_sketch\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Hook\", \"peg_sketch\", circle(\"peg_round\", {radius: 3}));\n"
            "add_constraint(\"p::Hook\", sketch(\"peg_sketch\", equation(\"peg_round.centre.x = side*12mm\")));\n"
            "add_constraint(\"p::Hook\", sketch(\"peg_sketch\", equation(\"peg_round.centre.y = 5mm\")));\n"
            "add_feature(\"p::Hook\", extrude(\"peg\", {sketch: \"peg_sketch\", profile: [\"peg_round\"], distance: 10, layer: \"body\"}), {doc: \"The peg\"});\n"
            "expose_layer(\"p::Hook\", \"body\");\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "add_instance(\"Main\", \"right\", \"p::Hook\", {doc: \"Peg on +X\"});\n"
            "add_instance(\"Main\", \"right_turned\", \"p::Hook\", {doc: \"Peg on +X, turned\"});\n"
            "add_instance(\"Main\", \"left\", \"p::Hook\", {doc: \"Peg on -X\", bind: {side: -1}});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit", s("move_instance(\"Main\", \"right_turned\", {translate: [100, 0, 0], rotate: {axis: [0, 0, 1], angle: 90}});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("query", s("const b = bom(\"Main\"); return JSON.stringify(b.parts.map(p => [p.id, p.quantity, p.copies]));"));
        QVERIFY2(txt(r).contains("[\"p::Hook.body\",1,[\"left\"]]") && txt(r).contains("[\"p::Hook.body@right\",2,[\"right\",\"right_turned\"]]"),
                 qPrintable(txt(r)));
    }

    // [BOM-10] A part split in two (its copies found to differ) follows the new part with its first copy: the shape
    // it was exported with. The other half is a new part.
    void bomSplitFollowsFirstCopy() {
        auto part = [](std::string id, std::vector<std::string> copies) {
            bom::Part p;
            p.id = std::move(id);
            p.component = "printed::Thigh";
            p.layer = "thigh";
            p.body = "thigh";
            p.copies = std::move(copies);
            p.quantity = int(p.copies.size());
            return p;
        };
        bom::Snapshot before, after;
        before.parts = {part("printed::Thigh.thigh", {"fl/thigh", "fr/thigh", "rl/thigh", "rr/thigh"})};
        after.parts = {part("printed::Thigh.thigh@fr.thigh", {"fr/thigh", "rl/thigh"}),
                       part("printed::Thigh.thigh@fl.thigh", {"fl/thigh", "rr/thigh"})};
        auto r = bom::renamedParts(before, after);
        QCOMPARE(r.size(), size_t(1));
        QCOMPARE(QString::fromStdString(r["printed::Thigh.thigh"]), QString("printed::Thigh.thigh@fl.thigh"));
    }

    // [PLAN-5] 3MF export: one file per group, a named object per part on its print face (default: the largest
    // face it stands on), its copies as build items on the bed, the template's settings; refused when stale.
    void printExport() {
        QTemporaryDir dir;
        Session ses(Project::newProject(dir.path().toStdString()), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Block\", \"A block. Origin at its base centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Block\", \"body\", \"material\", \"materials::PLA\", \"The block\");\n"
            "create_sketch(\"p::Block\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Block\", \"base\", rectangle(\"outline\", {width: 20, height: 10, centre: [0, 0]}));\n"
            "add_feature(\"p::Block\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 40, layer: \"body\"}), {doc: \"The block\"});\n"
            "declare_query(\"p::Block\", faces(\"top\", {feature: \"slab\", role: \"end\"}), \"Top face, +Z\");\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (let i = 0; i < 3; ++i) add_instance(\"Main\", \"b\" + i, \"p::Block\", {doc: \"A block\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(r.isError && txt(r).contains("update_bom first"), qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        // A template: a zip with PrusaSlicer's settings file.
        const QString tpl = dir.filePath("template.3mf");
        {
            int err = 0;
            zip_t* z = zip_open(tpl.toUtf8().constData(), ZIP_CREATE | ZIP_TRUNCATE, &err);
            QVERIFY(z);
            static const char cfg[] = "; generated by PrusaSlicer\n; fill_density = 37%\n; printer_settings_id = Test printer\n";
            zip_source_t* src = zip_source_buffer(z, cfg, sizeof cfg - 1, 0);
            QVERIFY(zip_file_add(z, "Metadata/Slic3r_PE.config", src, ZIP_FL_OVERWRITE) >= 0);
            QCOMPARE(zip_close(z), 0);
        }
        {   // [SLC-4] The user's template (Preferences): the default, used for files written anew.
            std::string why;
            QVERIFY2(slicer::addTemplate("prusa-slicer", tpl.toStdString(), "PLA test", why), why.c_str());
        }
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "add_group"}, {"name", "Plate 1"}},
            QJsonObject{{"op", "move"}, {"part", "p::Block.body"}, {"to", "Plate 1"}, {"count", 3}}}}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        auto read = [&](const QString& file, std::vector<std::array<double, 3>>& sizes, std::vector<std::string>& names, int& items) {
            auto wrapper = Lib3MF::CWrapper::loadLibrary();
            auto model = wrapper->CreateModel();
            model->QueryReader("3mf")->ReadFromFile(file.toStdString());
            auto objects = model->GetMeshObjects();
            while (objects->MoveNext()) {
                auto m = objects->GetCurrentMeshObject();
                names.push_back(m->GetName());
                std::vector<Lib3MF::sPosition> vs;
                m->GetVertices(vs);
                double lo[3] = {1e9, 1e9, 1e9}, hi[3] = {-1e9, -1e9, -1e9};
                for (auto& v : vs)
                    for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], double(v.m_Coordinates[k])), hi[k] = std::max(hi[k], double(v.m_Coordinates[k]));
                sizes.push_back({hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]});
                QVERIFY(std::abs(lo[2]) < 1e-4);   // resting on the bed
                QCOMPARE(int(vs.size()), 8);       // welded: a box has 8 corners
            }
            auto it = model->GetBuildItems();
            items = 0;
            while (it->MoveNext()) ++items;
        };
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError && txt(r).contains("Open as project") && txt(r).contains("largest planar face") &&
                     txt(r).contains("settings from `PLA test`"),
                 qPrintable(txt(r)));
        const QString file = dir.filePath("print_plan/Main/Plate 1.3mf");   // [PLAN-8] the fixed folder
        QVERIFY(QFileInfo::exists(file));
        std::vector<std::array<double, 3>> sizes;
        std::vector<std::string> names;
        int items = 0;
        read(file, sizes, names, items);
        QCOMPARE(names, std::vector<std::string>{"p::Block.body"});
        QCOMPARE(items, 3);
        QVERIFY2(std::abs(sizes[0][2] - 10) < 1e-3, qPrintable(QString::number(sizes[0][2])));   // on its largest side
        std::string config;
        QVERIFY(bom::readZipEntry(file.toStdString(), "Metadata/Slic3r_PE.config", config));
        QVERIFY(QString::fromStdString(config).contains("fill_density = 37%"));
        {   // [SLC-15] In PrusaSlicer's own form: its format version, and each object's name and copies.
            std::string model, objects;
            QVERIFY(bom::readZipEntry(file.toStdString(), "3D/3dmodel.model", model));
            QVERIFY(QString::fromStdString(model).contains("<metadata name=\"slic3rpe:Version3mf\">1</metadata>"));
            QVERIFY(QString::fromStdString(model).contains("xmlns:slic3rpe=\"http://schemas.slic3r.org/3mf/2017/06\""));
            QVERIFY(bom::readZipEntry(file.toStdString(), "Metadata/Slic3r_PE_model.config", objects));
            const QString o = QString::fromStdString(objects);
            QVERIFY2(o.contains("instances_count=\"3\"") && o.contains("key=\"name\" value=\"p::Block.body\"") &&
                         o.contains("value=\"ModelPart\"") && o.contains("lastid=\"11\""),
                     qPrintable(o));
        }
        // The print face: standing on its top face (upside down), 40 high.
        r = ses.call("edit", s("set_print_face(\"p::Block\", \"body\", \"top\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("export_print_plan", {{"root", "Main"}, {"group", "Plate 1"}, {"check", true}});
        QVERIFY2(!r.isError && txt(r).contains("out of date"), qPrintable(txt(r)));   // the dry run
        r = ses.call("export_print_plan", {{"root", "Main"}, {"group", "Plate 1"}});
        QVERIFY2(!r.isError && txt(r).contains("on top") && txt(r).contains("updated in place"), qPrintable(txt(r)));   // the print face is not in the BOM key
        r = ses.call("export_print_plan", {{"root", "Main"}, {"group", "Plate 1"}, {"check", true}});
        QVERIFY2(!r.isError && txt(r).contains("already up to date"), qPrintable(txt(r)));
        sizes.clear();
        names.clear();
        read(file, sizes, names, items);
        QVERIFY2(std::abs(sizes[0][2] - 40) < 1e-3, qPrintable(QString::number(sizes[0][2])));
        config.clear();
        QVERIFY(bom::readZipEntry(file.toStdString(), "Metadata/Slic3r_PE.config", config));   // the settings stay
        QVERIFY(QString::fromStdString(config).contains("fill_density = 37%"));
        // [SLC-15] Saved again by PrusaSlicer, the part keeps its name: one object, its copies its instances, and
        // with a single copy (PrusaSlicer names the one object of another program's 3MF after the file). The file
        // saved so is up to date: the part is not added a second time.
        if (const slicer::Command cmd = slicer::command("prusa-slicer"); !cmd.empty()) {
            auto resave = [&](const QString& out) {
                QProcess pr;
                QStringList args;
                for (auto& a : cmd.args) args << QString::fromStdString(a);
                args << "--export-3mf" << "-o" << out << file;
                pr.start(QString::fromStdString(cmd.program), args);
                QVERIFY(pr.waitForFinished(60000) && pr.exitCode() == 0);
            };
            auto objectsOf = [](const QString& f) {
                std::string c;
                bom::readZipEntry(f.toStdString(), "Metadata/Slic3r_PE_model.config", c);
                return QString::fromStdString(c);
            };
            const QString again = dir.filePath("again.3mf");
            resave(again);
            QString o = objectsOf(again);
            QVERIFY2(o.count("<object ") == 1 && o.contains("instances_count=\"3\"") &&
                         o.contains("type=\"object\" key=\"name\" value=\"p::Block.body\""),
                     qPrintable(o));
            r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
                QJsonObject{{"op", "assign"}, {"part", "p::Block.body"}, {"group", "Plate 1"}, {"count", 1}}}}});
            QVERIFY2(!r.isError, qPrintable(txt(r)));
            r = ses.call("export_print_plan", {{"root", "Main"}, {"reset", true}});
            QVERIFY2(!r.isError && txt(r).contains("written anew"), qPrintable(txt(r)));
            QFile::remove(again);
            resave(again);
            o = objectsOf(again);
            QVERIFY2(o.count("<object ") == 1 && o.contains("type=\"object\" key=\"name\" value=\"p::Block.body\""), qPrintable(o));
            QVERIFY(QFile::remove(file) && QFile::rename(again, file));
            r = ses.call("export_print_plan", {{"root", "Main"}, {"group", "Plate 1"}});
            QVERIFY2(!r.isError && txt(r).contains("already up to date") && !txt(r).contains("new parts"), qPrintable(txt(r)));
        }
        // A design change makes the BOM stale: refused until update_bom.
        r = ses.call("edit", s("add_feature(\"p::Block\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 30, layer: \"body\"}), {replace: true});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(r.isError && txt(r).contains("out of date"), qPrintable(txt(r)));
        QVERIFY(ses.monitor().size() > 0);
    }

    // [PLAN-7] A group's file saved from PrusaSlicer (tests/sandbox/data: our export of three blocks and two pins,
    // arranged in PrusaSlicer, infill 40%) is updated in place: unchanged, it is left alone; a changed part's mesh
    // is replaced where it lies, a copy taken away, everything else in the file kept byte for byte.
    void printExportUpdatesInPlace() {
        QTemporaryDir dir;
        Session ses(Project::newProject(dir.path().toStdString()), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Block\", \"A block. Origin at its base centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Block\", \"body\", \"material\", \"materials::PLA\", \"The block\");\n"
            "create_sketch(\"p::Block\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Block\", \"base\", rectangle(\"outline\", {width: 20, height: 10, centre: [0, 0]}));\n"
            "add_feature(\"p::Block\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 40, layer: \"body\"}), {doc: \"The block\"});\n"
            "create_component(\"p::Pin\", \"A pin. Origin at its base centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Pin\", \"body\", \"material\", \"materials::PLA\", \"The pin\");\n"
            "create_sketch(\"p::Pin\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Pin\", \"base\", rectangle(\"outline\", {width: 8, height: 8, centre: [0, 0]}));\n"
            "add_feature(\"p::Pin\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 12, layer: \"body\"}), {doc: \"The pin\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (let i = 0; i < 3; ++i) add_instance(\"Main\", \"b\" + i, \"p::Block\", {doc: \"A block\"});\n"
            "for (let i = 0; i < 2; ++i) add_instance(\"Main\", \"p\" + i, \"p::Pin\", {doc: \"A pin\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "add_group"}, {"name", "Plate 1"}},
            QJsonObject{{"op", "move"}, {"part", "p::Block.body"}, {"to", "Plate 1"}, {"count", 3}},
            QJsonObject{{"op", "move"}, {"part", "p::Pin.body"}, {"to", "Plate 1"}, {"count", 2}}}}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QDir().mkpath(dir.filePath("print_plan/Main"));
        const QString file = dir.filePath("print_plan/Main/Plate 1.3mf");
        QVERIFY(QFile::copy(QString(ROBOTCAD_SOURCE_DIR) + "/tests/sandbox/data/plate_saved_by_prusaslicer.3mf", file));
        auto bytes = [](const QString& f) {
            QFile x(f);
            x.open(QIODevice::ReadOnly);
            return x.readAll();
        };
        const QByteArray original = bytes(file);
        auto entry = [](const QString& f, const char* name) {
            std::string out;
            bom::readZipEntry(f.toStdString(), name, out);
            return out;
        };
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError && txt(r).contains("already up to date"), qPrintable(txt(r)));
        QCOMPARE(bytes(file), original);   // not even rewritten
        // The block gets shorter (40 -> 30), one pin fewer.
        r = ses.call("edit", s("add_feature(\"p::Block\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 30, layer: \"body\"}), {replace: true});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "assign"}, {"part", "p::Pin.body"}, {"group", "Plate 1"}, {"count", 1}}}}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError && txt(r).contains("updated") && txt(r).contains("new shape: p::Block.body") &&
                     txt(r).contains("p::Pin.body 2 -> 1"),
                 qPrintable(txt(r)));
        for (const char* e : {"Metadata/Slic3r_PE.config", "Metadata/thumbnail.png", "_rels/.rels", "[Content_Types].xml"})
            QVERIFY2(entry(file, e) == entry(QString(ROBOTCAD_SOURCE_DIR) + "/tests/sandbox/data/plate_saved_by_prusaslicer.3mf", e), e);
        // Where PrusaSlicer arranged them, they stay; the last pin is gone.
        const QString model = QString::fromStdString(entry(file, "3D/3dmodel.model"));
        for (const char* t : {"125 105 5", "151 105.000001 5", "99 105 5", "125 137 4"})
            QVERIFY2(model.contains(QString("transform=\"1 0 0 0 1 0 0 0 1 %1\"").arg(t)), t);
        QVERIFY(!model.contains("125 73 4"));
        QVERIFY(!model.contains("<object id=\"5\""));
        // The blocks' meshes are 30 long now, centred where they were and resting where they rested.
        auto wrapper = Lib3MF::CWrapper::loadLibrary();
        auto m = wrapper->CreateModel();
        m->QueryReader("3mf")->ReadFromFile(file.toStdString());   // still a valid 3MF
        auto it = m->GetMeshObjects();
        int blocks = 0;
        while (it->MoveNext()) {
            auto o = it->GetCurrentMeshObject();
            std::vector<Lib3MF::sPosition> vs;
            o->GetVertices(vs);
            double lo[3] = {1e9, 1e9, 1e9}, hi[3] = {-1e9, -1e9, -1e9};
            for (auto& v : vs)
                for (int k = 0; k < 3; ++k) lo[k] = std::min(lo[k], double(v.m_Coordinates[k])), hi[k] = std::max(hi[k], double(v.m_Coordinates[k]));
            if (std::abs((hi[2] - lo[2]) - 10) > 1e-3) continue;   // the pins: 8 high
            ++blocks;
            QVERIFY2(std::abs(std::max(hi[0] - lo[0], hi[1] - lo[1]) - 30) < 1e-3, "block length");
            QVERIFY(std::abs(lo[2] + 5) < 1e-3);                                    // rests at -5, as PrusaSlicer had it
            QVERIFY(std::abs(lo[0] + hi[0]) < 1e-3 && std::abs(lo[1] + hi[1]) < 1e-3);   // centred
        }
        QCOMPARE(blocks, 3);
        const QString cfg = QString::fromStdString(entry(file, "Metadata/Slic3r_PE_model.config"));
        QVERIFY(cfg.contains("p::Block.body") && !cfg.contains("<object id=\"5\""));
        // [PLAN-9] A renamed part keeps its objects (and their placements): renamed in the file in place.
        r = ses.call("edit", s("rename(\"p::Block\", \"p::Brick\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError && txt(r).contains("p::Block.body -> p::Brick.body"), qPrintable(txt(r)));
        r = ses.call("query", s("return print_plan(\"Main\").groups[0].entries.map(e => e.part).join(\",\");"));
        QVERIFY2(txt(r).contains("p::Brick.body") && !txt(r).contains("Block"), qPrintable(txt(r)));
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError && txt(r).contains("renamed: p::Block.body -> p::Brick.body") && !txt(r).contains("new parts"), qPrintable(txt(r)));
        {
            const QString m2 = QString::fromStdString(entry(file, "3D/3dmodel.model"));
            for (const char* t : {"125 105 5", "151 105.000001 5", "99 105 5"})
                QVERIFY2(m2.contains(QString("transform=\"1 0 0 0 1 0 0 0 1 %1\"").arg(t)), t);
            const QString c2 = QString::fromStdString(entry(file, "Metadata/Slic3r_PE_model.config"));
            QVERIFY(c2.contains("p::Brick.body") && !c2.contains("p::Block.body"));
        }
        r = ses.call("export_print_plan", {{"root", "Main"}, {"check", true}});
        QVERIFY2(!r.isError && txt(r).contains("already up to date"), qPrintable(txt(r)));
        // [PLAN-8] Group names are file names; renaming a group renames its files and the names inside.
        QFile g(dir.filePath("print_plan/Main/Plate 1.gcode"));
        QVERIFY(g.open(QIODevice::WriteOnly));
        g.write("; G-code\n");
        g.close();
        for (const char* bad : {"a/b", "CON", "x.", ""}) {
            r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{QJsonObject{{"op", "rename_group"}, {"group", "Plate 1"}, {"name", bad}}}}});
            QVERIFY2(r.isError, bad);
        }
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{QJsonObject{{"op", "add_group"}, {"name", "plate 1"}}}}});
        QVERIFY2(r.isError && txt(r).contains("case"), qPrintable(txt(r)));
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{QJsonObject{{"op", "rename_group"}, {"group", "Plate 1"}, {"name", "Blocks"}}}}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        const QString renamed = dir.filePath("print_plan/Main/Blocks.3mf");
        QVERIFY(!QFileInfo::exists(file) && QFileInfo::exists(renamed) && QFileInfo::exists(dir.filePath("print_plan/Main/Blocks.gcode")));
        QVERIFY(QString::fromStdString(entry(renamed, "Metadata/Slic3r_PE_model.config")).contains("source_file\" value=\"Blocks.3mf\""));
        // reset: written anew from the default template; the old file goes to the trash.
        r = ses.call("export_print_plan", {{"root", "Main"}, {"reset", true}});
        QVERIFY2(!r.isError && txt(r).contains("trash") && txt(r).contains("PLA test"), qPrintable(txt(r)));
        QVERIFY(QString::fromStdString(entry(renamed, "Metadata/Slic3r_PE_model.config")).contains("p::Brick.body"));   // ours, not PrusaSlicer's
        // Deleting the group sends its files to the trash.
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{QJsonObject{{"op", "delete_group"}, {"group", "Blocks"}}}}});
        QVERIFY2(!r.isError && txt(r).contains("trash"), qPrintable(txt(r)));
        QVERIFY(!QFileInfo::exists(renamed) && !QFileInfo::exists(dir.filePath("print_plan/Main/Blocks.gcode")));
        // The top-level folder print_plan is reserved.
        r = ses.call("edit", s("create_component(\"print_plan::X\", \"A thing\", {supply_method: \"none\"});"));
        QVERIFY2(r.isError && txt(r).contains("reserved"), qPrintable(txt(r)));
    }

    // [SLC-16] An object named like a part that is not one of the design's (the pins of the file saved from
    // PrusaSlicer, in a design without them) is kept, and said.
    void printExportWarnsOfDeletedParts() {
        QTemporaryDir dir;
        Session ses(Project::newProject(dir.path().toStdString()), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Block\", \"A block. Origin at its base centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Block\", \"body\", \"material\", \"materials::PLA\", \"The block\");\n"
            "create_sketch(\"p::Block\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Block\", \"base\", rectangle(\"outline\", {width: 20, height: 10, centre: [0, 0]}));\n"
            "add_feature(\"p::Block\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 40, layer: \"body\"}), {doc: \"The block\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (let i = 0; i < 3; ++i) add_instance(\"Main\", \"b\" + i, \"p::Block\", {doc: \"A block\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "add_group"}, {"name", "Plate 1"}},
            QJsonObject{{"op", "move"}, {"part", "p::Block.body"}, {"to", "Plate 1"}, {"count", 3}}}}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QDir().mkpath(dir.filePath("print_plan/Main"));
        const QString file = dir.filePath("print_plan/Main/Plate 1.3mf");
        QVERIFY(QFile::copy(QString(ROBOTCAD_SOURCE_DIR) + "/tests/sandbox/data/plate_saved_by_prusaslicer.3mf", file));
        QFile(file).setPermissions(QFileDevice::ReadOwner | QFileDevice::WriteOwner);
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError && txt(r).contains("`p::Pin.body` in the file is named like a part but is not one of the design's") &&
                     !txt(r).contains("`p::Block.body` in the file"),
                 qPrintable(txt(r)));
        std::string cfg;
        QVERIFY(bom::readZipEntry(file.toStdString(), "Metadata/Slic3r_PE_model.config", cfg));
        QVERIFY(QString::fromStdString(cfg).contains("p::Pin.body"));   // kept
    }

    // [PLAN-12] As printed: PrusaSlicer's toolpaths (sliced for real) mapped back into the part's own frame: every
    // point of the block's toolpaths lies in its own box, whatever face it was printed on and wherever its copies
    // are. And the print face for agents. Skipped where PrusaSlicer is not installed.
    void asPrinted() {
        const slicer::Command cmd = slicer::command("prusa-slicer");
        if (cmd.empty()) QSKIP("PrusaSlicer is not installed");
        QTemporaryDir dir;
        Session ses(Project::newProject(dir.path().toStdString()), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Block\", \"A block. Origin at its base centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Block\", \"body\", \"material\", \"materials::PLA\", \"The block\");\n"
            "create_sketch(\"p::Block\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Block\", \"base\", rectangle(\"outline\", {width: 20, height: 10, centre: [0, 0]}));\n"
            "add_feature(\"p::Block\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 16, layer: \"body\"}), {doc: \"The block\"});\n"
            "declare_query(\"p::Block\", faces(\"base_face\", {feature: \"slab\", role: \"start\"}), \"The base, -Z\");\n"
            "set_print_face(\"p::Block\", \"body\", \"base_face\");\n"
            "declare_anchor(\"p::Block\", \"base\", \"frame\", \"origin\", \"Base centre, Z up\");\n"
            "expose_anchor(\"p::Block\", \"base\");\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "add_instance(\"Main\", \"b0\", \"p::Block\", {doc: \"A block, moved and turned (the copy the toolpaths are mapped through)\"});\n"
            "add_instance(\"Main\", \"b1\", \"p::Block\", {doc: \"A block\"});\n"
            "add_constraint(\"Main\", mate_fixed(\"b0.base\", \"rotate(translate(origin, 50mm, 30mm, 5mm), x, 30deg)\"));"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY(!ses.call("update_bom", {{"root", "Main"}}).isError);
        QVERIFY(!ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "add_group"}, {"name", "Blocks"}},
            QJsonObject{{"op", "move"}, {"part", "p::Block.body"}, {"to", "Blocks"}}}}}).isError);
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError && txt(r).contains("on base_face"), qPrintable(txt(r)));
        const std::string file3mf = dir.filePath("print_plan/Main/Blocks.3mf").toStdString(), gcode = dir.filePath("print_plan/Main/Blocks.gcode").toStdString();
        QProcess pr;
        QStringList args;
        for (auto& a : cmd.args) args << QString::fromStdString(a);
        for (auto& a : slicer::current().sliceArguments(file3mf, gcode)) args << QString::fromStdString(a);
        pr.start(QString::fromStdString(cmd.program), args);
        QVERIFY(pr.waitForFinished(120000) && pr.exitCode() == 0);
        auto project = ses.revisions().current().project;
        const auto d = ses.bomStore().get("Main");
        bom::AsPrinted ap = bom::asPrinted(*project, *d, "Main");
        QVERIFY2(ap.notes.empty(), ap.notes.empty() ? "" : ap.notes[0].c_str());
        if (!ap.parts.count("p::Block.body"))
            for (auto& o : ap.beds["Blocks"].objects) qInfo("object in the G-code: '%s' copy %d", o.name.c_str(), o.copy);
        QVERIFY(ap.parts.count("p::Block.body"));
        const bom::PrintedPart& pp = ap.parts.at("p::Block.body");
        QVERIFY(pp.segments.size() > 100 && !pp.stale);
        QVERIFY2(std::abs(pp.height - 16) < 0.3, qPrintable(QString::number(pp.height)));   // on its base: 16 high
        QVERIFY2(std::abs(pp.up[2] - 1) < 1e-6, qPrintable(QString("%1 %2 %3").arg(pp.up[0]).arg(pp.up[1]).arg(pp.up[2])));   // built towards -X
        double worst = 0;
        for (auto& sg : pp.segments)
            for (const float* pt : {sg.a, sg.b}) {
                const double ox = std::max(0.0, std::abs(pt[0]) - 10.0), oy = std::max(0.0, std::abs(pt[1]) - 5.0),
                             oz = std::max({0.0, -double(pt[2]), double(pt[2]) - 16.0});
                worst = std::max(worst, std::max({ox, oy, oz}));
            }
        QVERIFY2(worst < 0.35, qPrintable(QString("a toolpath point is %1 mm outside the block").arg(worst)));   // half a line width
        QVERIFY2((pp.grams > 0.5 || pp.grams == -1) && pp.filamentMm > 100, qPrintable(QString("%1 g, %2 mm, support %3 mm, %4 segments").arg(pp.grams).arg(pp.filamentMm).arg(pp.supportMm).arg(pp.segments.size())));
        QVERIFY(ap.summaries.count("Blocks"));
        // The print face for agents: down is -Z in the block's frame, standing on 20 x 10.
        auto faces = bom::printFaces(*project, *d, "Main");
        QVERIFY(faces.count("p::Block.body"));
        const auto& f = faces.at("p::Block.body");
        QCOMPARE(f.face, std::string("base_face"));
        QVERIFY(std::abs(f.down[2] + 1) < 1e-6 && std::abs(f.area - 200) < 0.5 && std::abs(f.size[2] - 16) < 1e-3);
        QCOMPARE(int(f.outline.size()), 4);   // the base's four edges, in the block's frame (z = 0)
        for (auto& e : f.outline) QVERIFY(std::abs(e[0][2]) < 1e-6 && std::abs(e[1][2]) < 1e-6);
        // The same for agents: bom(root, {print_faces: true}).
        r = ses.call("query", s("const p = bom(\"Main\", {print_faces: true}).parts.find(x => x.id == \"p::Block.body\");"
                               "return p.print_face.face + \" \" + p.print_face.down.map(v => Math.round(v) + 0).join(\",\") + \" \" + Math.round(p.print_face.area_mm2);"));
        QVERIFY2(!r.isError && txt(r).trimmed() == "base_face 0,0,-1 200", qPrintable(txt(r)));
        // [BOM-10] Only what was sliced is shown or weighed as printed: a copy changed since (the bill of materials
        // not updated) is refused, with a note; the other copies keep their toolpaths.
        QCOMPARE(pp.copies, (std::vector<std::string>{"b0", "b1"}));
        r = ses.call("edit", s("declare_layer(\"Main\", \"notch\", \"construction\", {role: \"operand\"}, \"A notch\");\n"
                               "create_sketch(\"Main\", \"n\", \"origin.xy\");\n"
                               "add_sketch_entity(\"Main\", \"n\", circle(\"c\", {radius: 3}));\n"
                               "add_constraint(\"Main\", sketch(\"n\", coincident(\"c.centre\", \"origin\")));\n"
                               "add_feature(\"Main\", extrude(\"notch_volume\", {sketch: \"n\", profile: [\"c\"], extent: \"through\", layer: \"notch\"}));\n"
                               "expose_layer(\"p::Block\", \"body\");\n"
                               "add_modifier(\"Main\", \"notch_cut\", \"cut\", \"notch\", [\"b1.body\"], \"A notch in one block\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        project = ses.revisions().current().project;
        ap = bom::asPrinted(*project, *d, "Main");
        QVERIFY(ap.parts.count("p::Block.body"));
        QCOMPARE(ap.parts.at("p::Block.body").copies, std::vector<std::string>{"b0"});
        QVERIFY2(ap.notes.size() == 1 && ap.notes[0].find("`b1`") != std::string::npos && ap.notes[0].find("update_bom") != std::string::npos,
                 ap.notes.empty() ? "no note" : ap.notes[0].c_str());
        r = ses.call("query", s("return mass_properties(\"Main\").unknown.filter(u => u.includes(\"not the shape that was sliced\")).map(u => u.split(\"/\")[0]).join(\",\");"));
        QVERIFY2(!r.isError && txt(r).trimmed() == "b1", qPrintable(txt(r)));
        // A part exported into the group but not sliced since: said, not just drawn as modelled.
        r = ses.call("edit", s("create_component(\"p::Peg\", \"A peg. Origin at its base centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                               "declare_layer(\"p::Peg\", \"body\", \"material\", \"materials::PLA\", \"The peg\");\n"
                               "create_sketch(\"p::Peg\", \"base\", \"origin.xy\");\n"
                               "add_sketch_entity(\"p::Peg\", \"base\", rectangle(\"outline\", {width: 6, height: 4, centre: [0, 0]}));\n"
                               "add_feature(\"p::Peg\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 8, layer: \"body\"}), {doc: \"The peg\"});\n"
                               "add_instance(\"Main\", \"peg\", \"p::Peg\", {doc: \"A peg\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY(!ses.call("update_bom", {{"root", "Main"}}).isError);
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{QJsonObject{{"op", "move"}, {"part", "p::Peg.body"}, {"to", "Blocks"}}}}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        project = ses.revisions().current().project;
        ap = bom::asPrinted(*project, *ses.bomStore().get("Main"), "Main");
        bool said = false;
        for (auto& n : ap.notes) said |= n == "p::Peg.body is in `Blocks`'s 3MF but no G-code was generated";
        QString all;
        for (auto& n : ap.notes) all += QString::fromStdString(n) + "\n";
        QVERIFY2(said, qPrintable(all));
    }

    // [MASS-2] The G-code numbers a part's copies in the order it prints them, not in the 3MF's item order: the
    // toolpaths (and so the centre of mass) are those of the copy printed where the mapped item is. G-code written
    // here, printing the copies in the reverse of the 3MF's order; no slicer needed.
    void asPrintedCopyOrder() {
        QTemporaryDir dir;
        Session ses(Project::newProject(dir.path().toStdString()), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Block\", \"A block. Origin at its base centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Block\", \"body\", \"material\", \"materials::PLA\", \"The block\");\n"
            "create_sketch(\"p::Block\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Block\", \"base\", rectangle(\"outline\", {width: 20, height: 10, centre: [0, 0]}));\n"
            "add_feature(\"p::Block\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 16, layer: \"body\"}), {doc: \"The block\"});\n"
            "declare_query(\"p::Block\", faces(\"base_face\", {feature: \"slab\", role: \"start\"}), \"The base, -Z\");\n"
            "set_print_face(\"p::Block\", \"body\", \"base_face\");\n"
            "declare_anchor(\"p::Block\", \"base\", \"frame\", \"origin\", \"Base centre, Z up\");\n"
            "expose_anchor(\"p::Block\", \"base\");\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (let i = 0; i < 3; ++i) {\n"
            "  add_instance(\"Main\", \"b\" + i, \"p::Block\", {doc: \"A block\"});\n"
            "  add_constraint(\"Main\", mate_fixed(\"b\" + i + \".base\", \"translate(origin, \" + (40 * i) + \"mm, \" + (-25 * i) + \"mm, 0mm)\"));\n"
            "}"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY(!ses.call("update_bom", {{"root", "Main"}}).isError);
        QVERIFY(!ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "add_group"}, {"name", "Blocks"}},
            QJsonObject{{"op", "move"}, {"part", "p::Block.body"}, {"to", "Blocks"}}}}}).isError);
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        const std::string file3mf = dir.filePath("print_plan/Main/Blocks.3mf").toStdString();
        std::string why;
        auto pc = slicer::current().readProject(file3mf, why);
        QVERIFY2(pc && pc->items.size() == 3, why.c_str());
        // Each item's footprint on the bed; the G-code prints the last item first.
        QFile gc(dir.filePath("print_plan/Main/Blocks.gcode"));
        QVERIFY(gc.open(QIODevice::WriteOnly));
        QByteArray g = "; generated by a test\nM83\nG90\n";
        for (int k = 0; k < 3; ++k) {
            const auto& it = pc->items[size_t(2 - k)];
            const auto& o = pc->objects[it.object];
            const auto& t = it.transform;
            double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
            for (auto& v : o.vertices)
                for (int i = 0; i < 2; ++i) {
                    const double b = t[size_t(i)] * v[0] + t[size_t(3 + i)] * v[1] + t[size_t(6 + i)] * v[2] + t[size_t(9 + i)];
                    lo[i] = std::min(lo[i], b), hi[i] = std::max(hi[i], b);
                }
            // As PrusaSlicer does: the labels defined first, then selected again to print.
            g += QByteArray("M486 S") + QByteArray::number(k) + "\nM486 A" + QByteArray::fromStdString(o.name) + "\nM486 S" +
                 QByteArray::number(k) + "\n";
            for (double z = 0.2; z < 16; z += 0.4) {
                g += ";TYPE:Perimeter\n";
                g += QString("G1 X%1 Y%2 Z%3\n").arg(lo[0] + 0.5).arg(lo[1] + 0.5).arg(z).toUtf8();
                g += QString("G1 X%1 Y%2 E1\n").arg(hi[0] - 0.5).arg(lo[1] + 0.5).toUtf8();
                g += QString("G1 X%1 Y%2 E1\n").arg(hi[0] - 0.5).arg(hi[1] - 0.5).toUtf8();
                g += QString("G1 X%1 Y%2 E1\n").arg(lo[0] + 0.5).arg(hi[1] - 0.5).toUtf8();
                g += QString("G1 X%1 Y%2 E1\n").arg(lo[0] + 0.5).arg(lo[1] + 0.5).toUtf8();
            }
            g += "M486 S-1\n";
        }
        g += "; filament_diameter = 1.75\n; filament_density = 1.24\n";
        gc.write(g);
        gc.close();
        auto project = ses.revisions().current().project;
        bom::AsPrinted ap = bom::asPrinted(*project, *ses.bomStore().get("Main"), "Main");
        QString notes;
        for (auto& n : ap.notes) notes += QString::fromStdString(n) + "\n";
        QVERIFY2(ap.parts.count("p::Block.body"), qPrintable(notes));
        const auto& c = ap.parts.at("p::Block.body").centre;
        QVERIFY2(std::abs(c[0]) < 0.5 && std::abs(c[1]) < 0.5 && std::abs(c[2] - 8) < 0.5,
                 qPrintable(QString("centre %1 %2 %3 (the block's own: 0 0 8)").arg(c[0]).arg(c[1]).arg(c[2])));
        // And mass_properties places each copy's centre in its own block.
        r = ses.call("query", s("return mass_properties(\"Main\").known.map(k => k.what.split(\"/\")[0] + \" \" + "
                                "k.centre.map(v => Math.round(v) + 0).join(\",\")).sort().join(\"; \");"));
        QVERIFY2(!r.isError && txt(r).trimmed() == "b0 0,0,8; b1 40,-25,8; b2 80,-50,8", qPrintable(txt(r)));
    }

    // [LASER-1] Laser parts as DXF and SVG: the outline of the face a part lies on, holes included; arcs as ARC
    // (counter-clockwise, bulging the right way), a stepped part reported.
    void laserExport() {
        QTemporaryDir dir;
        Session ses(Project::newProject(dir.path().toStdString()), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::Acrylic\", \"#80C0FF\", \"3 mm acrylic\");\n"
            "create_component(\"p::D\", \"A D-shaped plate. Origin at the flat edge's middle.\", {supply_method: \"manufactured\", manufacturing_process: \"laser\"});\n"
            "declare_layer(\"p::D\", \"sheet\", \"material\", \"materials::Acrylic\", \"The plate\");\n"
            "create_sketch(\"p::D\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::D\", \"base\", arc(\"round\", {centre: [0, 0], radius: 20, start_angle: 0, end_angle: 180}));\n"
            "add_sketch_entity(\"p::D\", \"base\", line(\"flat\", {from: [-20, 0], to: [20, 0]}));\n"
            "add_sketch_entity(\"p::D\", \"base\", circle(\"hole\", {centre: [0, 8], radius: 3}));\n"
            "add_feature(\"p::D\", extrude(\"plate\", {sketch: \"base\", profile: [\"round\", \"flat\", \"hole\"], distance: 3, layer: \"sheet\"}), {doc: \"The plate\"});\n"
            "create_component(\"p::Step\", \"A stepped block. Origin at its base centre.\", {supply_method: \"manufactured\", manufacturing_process: \"laser\"});\n"
            "declare_layer(\"p::Step\", \"sheet\", \"material\", \"materials::Acrylic\", \"The block\");\n"
            "create_sketch(\"p::Step\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Step\", \"base\", rectangle(\"outline\", {width: 30, height: 20, centre: [0, 0]}));\n"
            "add_sketch_entity(\"p::Step\", \"base\", rectangle(\"boss\", {width: 6, height: 6, centre: [0, 0]}));\n"
            "add_feature(\"p::Step\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 3, layer: \"sheet\"}), {doc: \"The slab\"});\n"
            "add_feature(\"p::Step\", extrude(\"pin\", {sketch: \"base\", profile: [\"boss\"], distance: 6, layer: \"sheet\"}), {doc: \"The boss\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (let i = 0; i < 2; ++i) add_instance(\"Main\", \"d\" + i, \"p::D\", {doc: \"A plate\"});\n"
            "add_instance(\"Main\", \"step\", \"p::Step\", {doc: \"The block\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("export_laser", {{"root", "Main"}});
        QVERIFY2(r.isError && txt(r).contains("update_bom"), qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("export_laser", {{"root", "Main"}, {"directory", "laser"}});
        QVERIFY2(!r.isError && txt(r).contains("p::D.sheet x2, 3.00 mm thick") && txt(r).contains("not a plain plate") &&
                     txt(r).contains("p::Step.sheet"),
                 qPrintable(txt(r)));
        auto read = [&](const QString& name) {
            QFile f(dir.filePath("laser/" + name));
            f.open(QIODevice::ReadOnly);
            return QString::fromUtf8(f.readAll());
        };
        // DXF: one ARC, one LINE, one CIRCLE; group code / value pairs.
        const QStringList dx = read("p__D.sheet_x2.dxf").split('\n');
        QVERIFY(dx.size() > 10);
        std::vector<std::map<int, double>> ents;
        std::vector<QString> kinds;
        for (int i = 0; i + 1 < dx.size(); i += 2) {
            const int code = dx[i].trimmed().toInt();
            if (code == 0 && (dx[i + 1] == "LINE" || dx[i + 1] == "ARC" || dx[i + 1] == "CIRCLE")) {
                kinds.push_back(dx[i + 1]);
                ents.emplace_back();
            } else if (!ents.empty() && code != 0) {
                ents.back()[code] = dx[i + 1].toDouble();
            } else if (code == 0) {
                ents.emplace_back();   // ENDSEC etc.: stop filling the last entity
                kinds.push_back(dx[i + 1]);
            }
        }
        int nArc = 0, nLine = 0, nCircle = 0;
        std::map<int, double> arc, line, circ;
        for (size_t i = 0; i < kinds.size(); ++i) {
            if (kinds[i] == "ARC") ++nArc, arc = ents[i];
            if (kinds[i] == "LINE") ++nLine, line = ents[i];
            if (kinds[i] == "CIRCLE") ++nCircle, circ = ents[i];
        }
        QCOMPARE(nArc, 1);
        QCOMPARE(nLine, 1);
        QCOMPARE(nCircle, 1);
        QVERIFY(std::abs(arc[40] - 20) < 1e-6 && std::abs(circ[40] - 3) < 1e-6);
        // The arc's ends are the line's ends; its middle (counter-clockwise from 50 to 51) is on the hole's side.
        const double cx = arc[10], cy = arc[20], a1 = arc[50] * M_PI / 180, a2 = arc[51] * M_PI / 180;
        auto near = [](double x, double y, double u, double v) { return std::hypot(x - u, y - v) < 1e-4; };
        const double sx = cx + 20 * std::cos(a1), sy = cy + 20 * std::sin(a1), ex = cx + 20 * std::cos(a2), ey = cy + 20 * std::sin(a2);
        QVERIFY((near(sx, sy, line[10], line[20]) && near(ex, ey, line[11], line[21])) ||
                (near(sx, sy, line[11], line[21]) && near(ex, ey, line[10], line[20])));
        double mid = a1 + std::fmod(a2 - a1 + 4 * M_PI, 2 * M_PI) / 2;
        const double mx = cx + 20 * std::cos(mid), my = cy + 20 * std::sin(mid);
        QVERIFY2(std::hypot(mx - circ[10], my - circ[20]) < 20 - 8 + 1e-3, "the arc bulges away from the hole");
        // SVG: the same loops, its size in mm, the arc's sweep the DXF's direction seen on the y-down page.
        const QString svg = read("p__D.sheet_x2.svg");
        QVERIFY2(svg.contains("<circle") && svg.contains("mm\" height="), qPrintable(svg));
        {   // The arc on the page: from its start to its end with the sweep flag, its middle on the hole's side.
            const QRegularExpression pathRe("M ([-0-9.]+) ([-0-9.]+) L ([-0-9.]+) ([-0-9.]+) A 20.0000 20.0000 0 0 ([01]) ([-0-9.]+) ([-0-9.]+)");
            const QRegularExpression circleRe("cx=\"([-0-9.]+)\" cy=\"([-0-9.]+)\"");
            auto pm = pathRe.match(svg), cm = circleRe.match(svg);
            QVERIFY2(pm.hasMatch() && cm.hasMatch(), qPrintable(svg));
            const double x0 = pm.captured(3).toDouble(), y0 = pm.captured(4).toDouble(), x1 = pm.captured(6).toDouble(),
                         y1 = pm.captured(7).toDouble(), hx = cm.captured(1).toDouble(), hy = cm.captured(2).toDouble();
            const bool clockwise = pm.captured(5) == "1";   // on the page (y down)
            // Centre: the chord's middle (a half circle); the middle of the arc is a quarter turn from the start.
            const double ccx = (x0 + x1) / 2, ccy = (y0 + y1) / 2, a0 = std::atan2(y0 - ccy, x0 - ccx);
            const double am = a0 + (clockwise ? 1 : -1) * M_PI / 2;   // y down: clockwise is increasing angle
            const double mx = ccx + 20 * std::cos(am), my = ccy + 20 * std::sin(am);
            QVERIFY2(std::hypot(mx - hx, my - hy) < 12 + 1e-3, qPrintable(svg));
        }
        QVERIFY(QFileInfo::exists(dir.filePath("laser/p__Step.sheet_x1.dxf")));
        r = ses.call("export_laser", {{"root", "Main"}, {"directory", "laser"}, {"format", "pdf"}});
        QVERIFY(r.isError);
    }

    // [BOM-5..8] The bill of materials: identical copies grouped, a copy cut by a containing Component is a
    // variant (named by the modifier, with the @instance id), purchased items counted and not looked into;
    // update_bom reports changes; bom() says when the design changed since.
    void billOfMaterials() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Plate\", \"A plate. Origin at its centre, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Plate\", \"body\", \"material\", \"materials::PLA\", \"The plate\");\n"
            "create_sketch(\"p::Plate\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Plate\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_feature(\"p::Plate\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 4, layer: \"body\"}), {doc: \"The slab\"});\n"
            "expose_layer(\"p::Plate\", \"body\");\n"
            "create_component(\"p::Screw\", \"A bought screw. Origin at its head, Z along it.\", {supply_method: \"purchased\"});\n"
            "declare_layer(\"p::Screw\", \"steel\", \"material\", \"materials::PLA\", \"The screw\");\n"
            "create_sketch(\"p::Screw\", \"s\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Screw\", \"s\", circle(\"shank\", {radius: 1.5}));\n"
            "add_constraint(\"p::Screw\", sketch(\"s\", coincident(\"shank.centre\", \"origin\")));\n"
            "add_feature(\"p::Screw\", extrude(\"pin\", {sketch: \"s\", profile: [\"shank\"], distance: 10, layer: \"steel\"}), {doc: \"The shank\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (const n of [\"plate_a\", \"plate_b\"]) add_instance(\"Main\", n, \"p::Plate\", {doc: \"A plate\"});\n"
            "for (const n of [\"s1\", \"s2\", \"s3\"]) add_instance(\"Main\", n, \"p::Screw\", {doc: \"A screw\"});\n"
            "declare_layer(\"Main\", \"hole\", \"construction\", {role: \"operand\"}, \"Room for a cable\");\n"
            "create_sketch(\"Main\", \"h\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"h\", circle(\"bore\", {radius: 3}));\n"
            "add_constraint(\"Main\", sketch(\"h\", coincident(\"bore.centre\", \"origin\")));\n"
            "add_feature(\"Main\", extrude(\"bore_volume\", {sketch: \"h\", profile: [\"bore\"], extent: \"through\", layer: \"hole\"}));\n"
            "add_modifier(\"Main\", \"cable_hole\", \"cut\", \"hole\", [\"plate_b.body\"], \"A cable hole in one plate\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("query", s("return JSON.stringify(bom(\"Main\"));"));
        QVERIFY2(txt(r).contains("\"stale\":true") && txt(r).contains("update_bom"), qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError && txt(r).contains("2 made parts") && txt(r).contains("1 purchased items (3 in all)") &&
                     txt(r).contains("First bill"), qPrintable(txt(r)));
        r = ses.call("query", s("const b = bom(\"Main\"); return JSON.stringify([b.stale, b.parts.map(p => [p.id, p.quantity, p.variant || \"\", (p.cut_by || []).join(\"+\")]), b.problems.map(p => p.code)]);"));
        QVERIFY2(txt(r).contains("[false,") && txt(r).contains("[\"p::Plate.body\",1,\"plain\",\"\"]") &&
                     txt(r).contains("[\"p::Plate.body@plate_b\",1,\"cut by cable_hole\",\"cable_hole\"]") &&
                     txt(r).contains("[\"p::Screw\",3,\"\",\"\"]") && txt(r).contains("part_variants"),
                 qPrintable(txt(r)));
        // A doc does not make it stale; a size does, and the reason names the Component.
        r = ses.call("edit", s("set_doc(\"p::Plate\", \"A plate. Origin at its centre, Z up. Printed flat.\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("query", s("return bom(\"Main\").stale;"));
        QCOMPARE(txt(r).trimmed(), QString("false"));
        r = ses.call("edit", s("remove_member(\"Main\", \"modifier\", \"cable_hole\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("query", s("const b = bom(\"Main\"); return b.stale + \" \" + b.reason;"));
        QVERIFY2(txt(r).startsWith("true") && txt(r).contains("`Main` changed"), qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(txt(r).contains("Re-counted: p::Plate.body: 1 -> 2") && txt(r).contains("Removed parts: p::Plate.body@plate_b"), qPrintable(txt(r)));
        // Undo makes the design as before: the snapshot (made after) is stale again; undo does not touch it.
        r = ses.call("undo", {});
        r = ses.call("query", s("const b = bom(\"Main\"); return b.stale + \" \" + b.parts.length;"));
        QVERIFY2(txt(r).startsWith("true 2"), qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "p::Plate"}});
        QVERIFY2(r.isError && txt(r).contains("not a product"), qPrintable(txt(r)));
    }

    // [PLAN-1..6] Print plans: operations all or none, ungrouped / spares / missing parts, kept apart from undo,
    // the unsaved marker, written with save next to the product and read back at load.
    void printPlans() {
        QTemporaryDir dir;
        Project start = Project::newProject(dir.path().toStdString());
        Session ses(std::move(start), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Foot\", \"A foot. Origin at its centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Foot\", \"body\", \"material\", \"materials::PLA\", \"The foot\");\n"
            "create_sketch(\"p::Foot\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Foot\", \"base\", rectangle(\"outline\", {width: 20, height: 20, centre: [0, 0]}));\n"
            "add_feature(\"p::Foot\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 5, layer: \"body\"}), {doc: \"The slab\"});\n"
            "create_component(\"p::Beam\", \"A long beam. Origin at one end.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Beam\", \"body\", \"material\", \"materials::PLA\", \"The beam\");\n"
            "create_sketch(\"p::Beam\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Beam\", \"base\", rectangle(\"outline\", {width: 400, height: 10, centre: [200, 0]}));\n"
            "add_feature(\"p::Beam\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 10, layer: \"body\"}), {doc: \"The slab\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (let i = 0; i < 8; ++i) add_instance(\"Main\", \"foot\" + i, \"p::Foot\", {doc: \"A foot\"});\n"
            "add_instance(\"Main\", \"beam\", \"p::Beam\", {doc: \"The beam\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{QJsonObject{{"op", "add_group"}, {"name", "A"}}}}});
        QVERIFY2(r.isError && txt(r).contains("update_bom first"), qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY(ses.unsaved());
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "add_group"}, {"name", "Plate 1"}, {"settings", "PLA, 0.2 mm"}},
            QJsonObject{{"op", "add_group"}, {"name", "Plate 2"}},
            QJsonObject{{"op", "move"}, {"part", "p::Foot.body"}, {"to", "Plate 1"}, {"count", 4}},
            QJsonObject{{"op", "move"}, {"part", "p::Foot.body"}, {"to", "Plate 2"}, {"count", 3}}}}});
        QVERIFY2(!r.isError && txt(r).contains("moved 4"), qPrintable(txt(r)));
        r = ses.call("query", s("const p = print_plan(\"Main\"); return JSON.stringify([p.groups.map(g => g.name + \":\" + g.entries.map(e => e.part + \"x\" + e.count)), p.ungrouped.map(u => u.part + \"x\" + u.count), p.problems.map(x => x.code).sort()]);"));
        QVERIFY2(txt(r).contains("Plate 1:p::Foot.bodyx4") && txt(r).contains("Plate 2:p::Foot.bodyx3") &&
                     txt(r).contains("p::Foot.bodyx1") && txt(r).contains("p::Beam.bodyx1") && txt(r).contains("part_ungrouped"),
                 qPrintable(txt(r)));
        // All or none: the second operation fails, the first does not happen.
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "add_group"}, {"name", "Plate 3"}},
            QJsonObject{{"op", "assign"}, {"part", "p::Nothing.body"}, {"group", "Plate 3"}, {"count", 1}}}}});
        QVERIFY2(r.isError && txt(r).contains("not a printed part"), qPrintable(txt(r)));
        r = ses.call("query", s("return print_plan(\"Main\").groups.length;"));
        QCOMPARE(txt(r).trimmed(), QString("2"));
        // Spares (info) and a part larger than the bed (the 400 mm beam on the default bed).
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "assign"}, {"part", "p::Foot.body"}, {"group", "Plate 2"}, {"count", 6}},
            QJsonObject{{"op", "move"}, {"part", "p::Beam.body"}, {"to", "Plate 1"}}}}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("query", s("return print_plan(\"Main\").problems.map(x => x.code).sort().join(\",\");"));
        QVERIFY2(txt(r).contains("part_spares") && txt(r).contains("part_larger_than_bed") && !txt(r).contains("part_ungrouped"), qPrintable(txt(r)));
        r = ses.call("set_part_note", {{"root", "Main"}, {"part", "p::Foot.body"}, {"text", "Print with a brim"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        // Undo changes the design, not the plan.
        r = ses.call("edit", s("set_doc(\"p::Foot\", \"A foot. Origin at its centre. TPU later.\");"));
        r = ses.call("undo", {});
        r = ses.call("query", s("return print_plan(\"Main\").groups.length + \" \" + bom(\"Main\").parts.filter(p => p.note).length;"));
        QCOMPARE(txt(r).trimmed(), QString("2 1"));
        // Saved with the design, next to the product; the marker clears; read back at load.
        r = ses.call("save", {});
        QVERIFY2(!r.isError && txt(r).contains("print plans of 1 product"), qPrintable(txt(r)));
        QVERIFY(!ses.unsaved());
        QVERIFY(QFile::exists(dir.filePath("print_plan/Main/plan.json")));
        std::vector<Problem> problems;
        Project back = io::loadProject(dir.path().toStdString(), problems);
        QVERIFY2(io::openRefusal(problems).empty(), io::openRefusal(problems).c_str());
        Session again(std::move(back), {});
        r = again.call("query", s("const p = print_plan(\"Main\"); return p.stale + \" \" + p.groups.map(g => g.name).join(\"|\") + \" \" + bom(\"Main\").parts.find(x => x.id == \"p::Foot.body\").note;"));
        QCOMPARE(txt(r).trimmed(), QString("false Plate 1|Plate 2 Print with a brim"));
        QVERIFY(!again.unsaved());
        // A stale BOM: save says so (gently).
        r = again.call("edit", s("add_instance(\"Main\", \"foot8\", \"p::Foot\", {doc: \"One more foot\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = again.call("save", {});
        QVERIFY2(txt(r).contains("no longer matches the design"), qPrintable(txt(r)));
    }

    void cutBodiesKeepTheirNumbers() {
        // A cut through a layer of two separate blocks, each staying one piece: they stay `pads#1` and
        // `pads#2` (each target was named alone, so both came out as `pads`).
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_layer(\"Main\", \"pads\", \"material\", \"materials::PLA\", \"Two pads\");\n"
            "declare_layer(\"Main\", \"bore\", \"construction\", {role: \"operand\"}, \"Bore volumes\");\n"
            "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"left\", {width: 20, height: 20, centre: [-20, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"right\", {width: 20, height: 20, centre: [20, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"slot\", {width: 50, height: 4, centre: [0, 0]}));\n"
            "add_feature(\"Main\", extrude(\"pad_blocks\", {sketch: \"base\", profile: [\"left\", \"right\"], distance: 10, layer: \"pads\"}), {doc: \"The pads\"});\n"
            "add_feature(\"Main\", extrude(\"slot_volume\", {sketch: \"base\", profile: [\"slot\"], distance: 3, layer: \"bore\"}));\n"
            "add_modifier(\"Main\", \"slot_cut\", \"cut\", \"bore\", [\"pads\"], \"A shallow slot across both pads\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        auto project = ses.revisions().current().project;
        eval::ComponentSystem cs(*project, *project->component("Main"), project->resolvedFor("Main"));
        geom::BuildOptions noMesh;
        noMesh.tessellate = false;
        auto built = geom::build(*project, cs, noMesh);
        std::set<std::string> names;
        for (auto& b : built.bodies)
            if (b.layer == "pads") names.insert(b.name);
        QVERIFY2(names == (std::set<std::string>{"pads#1", "pads#2"}), (names.empty() ? std::string("none") : *names.begin()).c_str());
    }

    void stepsChangeInPlace() {
        // add_feature / add_modifier {replace: true}: the step changes and keeps its place in the build order.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_layer(\"Main\", \"walls\", \"material\", \"materials::PLA\", \"Block\");\n"
            "declare_layer(\"Main\", \"bore\", \"construction\", {role: \"operand\"}, \"Bore volume\");\n"
            "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", circle(\"bore_outline\", {radius: 5}));\n"
            "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 10, layer: \"walls\"}), {doc: \"The block\"});\n"
            "add_feature(\"Main\", extrude(\"bore_volume\", {sketch: \"base\", profile: [\"bore_outline\"], extent: \"through\", layer: \"bore\"}));\n"
            "add_modifier(\"Main\", \"bore_hole\", \"cut\", \"bore\", [\"walls\"], \"The hole\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        auto stepOf = [&](const std::string& n) {
            const Component* c = ses.revisions().current().project->component("Main");
            for (auto& f : c->features) if (f.name == n) return f.step;
            for (auto& m : c->modifiers) if (m.name == n) return m.step;
            return -1;
        };
        const int blockStep = stepOf("block"), holeStep = stepOf("bore_hole");
        // Without replace: refused, with the hint.
        r = ses.call("edit", s("add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 20, layer: \"walls\"}));"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("replace: true"), qPrintable(txt(r)));
        r = ses.call("edit", s("return add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 20, layer: \"walls\"}), {replace: true});"));
        QVERIFY2(!r.isError && txt(r).contains("replaced"), qPrintable(txt(r)));
        const Component* c = ses.revisions().current().project->component("Main");
        QCOMPARE(stepOf("block"), blockStep);
        QCOMPARE(QString::fromStdString(c->features[0].distance), QString("20mm"));
        QCOMPARE(QString::fromStdString(c->features[0].doc), QString("The block"));   // kept
        r = ses.call("query", s("return get_bounding_box(\"Main\").size[2];"));
        QVERIFY2(txt(r).contains("20"), qPrintable(txt(r)));
        // A modifier, the same way.
        r = ses.call("edit", s("add_modifier(\"Main\", \"bore_hole\", \"cut\", \"bore\", [\"walls\"], \"The hole, changed\", {replace: true});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QCOMPARE(stepOf("bore_hole"), holeStep);
        // Nothing of that name to replace.
        r = ses.call("edit", s("add_modifier(\"Main\", \"nothing\", \"cut\", \"bore\", [\"walls\"], \"x\", {replace: true});"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("to replace"), qPrintable(txt(r)));
        // measure {instance} means parts; here {layer} names the construction layer explicitly.
        r = ses.call("query", s("return measure(\"Main\", \"translate(origin, 0mm, 0mm, 5mm)\", {layer: \"bore\"});"));
        QVERIFY2(!r.isError && txt(r).contains("\"inside\": true"), qPrintable(txt(r)));
    }

    void measureInstanceMeansParts() {
        // A point in a hole: inside the hole's cutting volume, but not inside the part.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"Plate\", \"A plate with a hole. Origin at the hole, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"Plate\", \"walls\", \"material\", \"materials::PLA\", \"Plate\");\n"
            "declare_layer(\"Plate\", \"bore\", \"construction\", {role: \"operand\"}, \"Bore volume\");\n"
            "create_sketch(\"Plate\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Plate\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_sketch_entity(\"Plate\", \"base\", circle(\"bore_outline\", {radius: 5}));\n"
            "add_feature(\"Plate\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 10, layer: \"walls\"}));\n"
            "add_feature(\"Plate\", extrude(\"bore_volume\", {sketch: \"base\", profile: [\"bore_outline\"], distance: 10, layer: \"bore\"}));\n"
            "add_modifier(\"Plate\", \"bore_hole\", \"cut\", \"bore\", [\"walls\"], \"The hole\");\n"
            "declare_anchor(\"Plate\", \"hole_frame\", \"frame\", \"origin\", \"At the hole\");\n"
            "expose_anchor(\"Plate\", \"hole_frame\");\n"
            "add_instance(\"Main\", \"plate\", \"Plate\", {doc: \"Plate\"});\n"
            "add_constraint(\"Main\", mate_fixed(\"plate.hole_frame\", \"origin\"));"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        const char* pt = "translate(origin, 0mm, 0mm, 5mm)";
        r = ses.call("query", s(std::string("return measure(\"Main\", \"") + pt + "\", {instance: \"plate\"});"));
        QVERIFY2(!r.isError && !txt(r).contains("\"inside\": true") && txt(r).contains("\"min_distance\": 5"), qPrintable(txt(r)));
        r = ses.call("query", s(std::string("return measure(\"Main\", \"") + pt + "\", {instance: \"plate\", include_construction: true});"));
        QVERIFY2(!r.isError && txt(r).contains("\"inside\": true"), qPrintable(txt(r)));
    }

    void removingAnEntityRemovesItsConstraints() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_sketch(\"Main\", \"p\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"p\", circle(\"hub\", {radius: 10}));\n"
            "add_sketch_entity(\"Main\", \"p\", line(\"edge\", {from: [-20, 12], to: [20, 12]}));\n"
            "add_constraint(\"Main\", sketch(\"p\", coincident(\"hub.centre\", \"origin\")), {name: \"hub_at_origin\"});\n"
            "add_constraint(\"Main\", sketch(\"p\", radius(\"hub\", 10)), {name: \"hub_size\"});\n"
            "add_constraint(\"Main\", sketch(\"p\", horizontal(\"edge\")), {name: \"edge_level\"});"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit", s("return remove_member(\"Main\", \"entity\", \"p.hub\");"));
        QVERIFY2(!r.isError && txt(r).contains("hub_at_origin") && txt(r).contains("hub_size") &&
                     !txt(r).contains("edge_level"),
                 qPrintable(txt(r)));
        const Sketch* sk = ses.revisions().current().project->component("Main")->sketch("p");
        QCOMPARE(int(sk->constraints.size()), 1);
    }

    void generatedMateNamesAreWhole() {
        // The generated name is the type and the references in full, so it can be written from them.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_component(\"Arm\", \"A part. Origin at its pivot.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_anchor(\"Arm\", \"a_rather_long_mounting_frame_name_on_the_arm\", \"frame\", \"origin\", \"Mount\");\n"
            "expose_anchor(\"Arm\", \"a_rather_long_mounting_frame_name_on_the_arm\");\n"
            "add_instance(\"Main\", \"left_upper_arm\", \"Arm\", {doc: \"Arm\"});\n"
            "declare_anchor(\"Main\", \"the_equally_long_seat_frame_on_the_main_body\", \"frame\", \"origin\", \"Seat\");\n"
            "return add_constraint(\"Main\", mate_fixed(\"left_upper_arm.a_rather_long_mounting_frame_name_on_the_arm\", "
            "\"the_equally_long_seat_frame_on_the_main_body\")).name;"));
        const QString full = "mate_fixed_left_upper_arm_a_rather_long_mounting_frame_name_on_the_arm_the_equally_long_seat_frame_on_the_main_body";
        QVERIFY2(!r.isError && txt(r).contains(full), qPrintable(txt(r)));
        // A wrong guess: similar names are suggested.
        r = ses.call("edit", s("remove_member(\"Main\", \"constraint\", \"mate_fixed_left_upper_arm\");"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("similar names") && txt(r).contains(full), qPrintable(txt(r)));
        r = ses.call("edit", s(("remove_member(\"Main\", \"constraint\", \"" + full + "\");").toStdString()));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
    }

    void holesDrawnEitherWay() {
        // A hole inside an outline is a hole whichever way it was drawn (the car session's window openings).
        for (bool clockwise : {true, false}) {
            Session ses(Project::newProject(""), {});
            const char* hole = clockwise ? "[[100,100],[100,300],[300,300],[300,100],[100,100]]"
                                         : "[[100,100],[300,100],[300,300],[100,300],[100,100]]";
            std::string script = std::string(
                "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
                "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"Plate\");\n"
                "create_sketch(\"Main\", \"s\", \"origin.xz\");\n"
                "const line = (n, a, b) => add_sketch_entity(\"Main\", \"s\", expression_curve(n, {x: `${a[0]}mm + t * ${b[0] - a[0]}mm`, "
                "y: `${a[1]}mm + t * ${b[1] - a[1]}mm`, t_from: \"0\", t_to: \"1\"}));\n"
                "const o = [[0,0],[1000,0],[1000,500],[0,500],[0,0]], h = ") + hole + ";\n"
                "for (let i = 0; i < 4; ++i) { line(\"o\" + (i + 1), o[i], o[i + 1]); line(\"h\" + (i + 1), h[i], h[i + 1]); }\n"
                "add_feature(\"Main\", extrude(\"v\", {sketch: \"s\", profile: [\"o1\", \"h1\"], distance: 100, layer: \"solid\"}));";
            auto r = ses.call("edit", s(script));
            QVERIFY2(!r.isError, qPrintable(txt(r)));
            // The hole's centre is not in the material.
            r = ses.call("query", s("return measure(\"Main\", \"translate(origin, 200mm, 0mm, 200mm)\", {layer: \"solid\"});"));
            QVERIFY2(!r.isError && !txt(r).contains("\"inside\": true") && txt(r).contains("\"min_distance\": 100"), qPrintable(txt(r)));
        }
    }

    void selfCrossingLoopIsNamed() {
        // A bow tie (two corners swapped) is reported as a loop crossing itself, with the two curves and the point.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"Plate\");\n"
            "create_sketch(\"Main\", \"s\", \"origin.xy\");\n"
            "const line = (n, a, b) => add_sketch_entity(\"Main\", \"s\", expression_curve(n, {x: `${a[0]}mm + t * ${b[0] - a[0]}mm`, "
            "y: `${a[1]}mm + t * ${b[1] - a[1]}mm`, t_from: \"0\", t_to: \"1\"}));\n"
            "const o = [[0,0],[100,100],[100,0],[0,100],[0,0]];\n"
            "for (let i = 0; i < 4; ++i) line(\"o\" + (i + 1), o[i], o[i + 1]);\n"
            "add_feature(\"Main\", extrude(\"v\", {sketch: \"s\", profile: [\"o1\"], distance: 10, layer: \"solid\"}));"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("crosses itself: `o1` and `o3` cross at (50, 50)"), qPrintable(txt(r)));
        QVERIFY2(txt(r).contains("do not undo"), qPrintable(txt(r)));   // a refused edit changed nothing
    }

    void renderAfterEditReusesTheBuild() {
        // The edit's validation builds without meshes; the next render must reuse those shapes and only
        // mesh them (the car session: the first render after an edit rebuilt everything, minutes).
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"Block\");\n"
            "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 10, layer: \"solid\"}));"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        auto project = ses.revisions().current().project;
        const Component* c = project->component("Main");
        geom::clearBuildCache();
        eval::ComponentSystem cs1(*project, *c, project->resolvedFor("Main"));
        geom::BuildOptions noMesh;
        noMesh.tessellate = false;
        auto a = geom::build(*project, cs1, noMesh);
        QVERIFY(!a.bodies.empty() && a.bodies[0].mesh.empty());
        const auto before = geom::buildCacheStats();
        eval::ComponentSystem cs2(*project, *c, project->resolvedFor("Main"));
        auto b = geom::build(*project, cs2);
        const auto after = geom::buildCacheStats();
        QCOMPARE(after.misses, before.misses);   // nothing rebuilt
        QVERIFY(after.hits > before.hits);
        QVERIFY(!b.bodies.empty() && !b.bodies[0].mesh.empty());
        // The meshes are kept: a third build finds them cached.
        eval::ComponentSystem cs3(*project, *c, project->resolvedFor("Main"));
        auto d = geom::build(*project, cs3);
        QVERIFY(!d.bodies[0].mesh.empty());
        QCOMPARE(geom::buildCacheStats().misses, before.misses);
    }

    void meshToleranceForBigBodies() {
        // [MESH-1, MESH-2] A 2 m disc (a curved face 2 m across) at the default 0.05 mm is refused, with
        // the tolerance to set; a flat 1 m plate is fine (holesDrawnEitherWay).
        Session ses(Project::newProject(""), {});
        const char* block =
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"Block\");\n"
            "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"base\", circle(\"outline\", {radius: 1000}));\n"
            "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 100, layer: \"solid\"}));\n";
        auto r = ses.call("edit", s(block));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("has a curved face 2830 mm across") && txt(r).contains("the default, meant for small parts") &&
                     txt(r).contains("set_mesh_tolerance(\"Main\", 0.2)"),
                 qPrintable(txt(r)));
        r = ses.call("edit", s(std::string(block) + "set_mesh_tolerance(\"Main\", 0.2);"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("query", s("return get_component_text(\"Main\");"));
        QVERIFY2(txt(r).contains("mesh-tolerance=\"0.2\""), qPrintable(txt(r)));
        // A layer's own tolerance wins over the Component's, and is checked too.
        r = ses.call("edit", s("set_mesh_tolerance(\"Main\", 0.05, {layer: \"solid\"});"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("(its layer's)"), qPrintable(txt(r)));
        r = ses.call("edit", s("return set_mesh_tolerance(\"Main\", 1, {layer: \"solid\"});"));
        QVERIFY2(!r.isError && txt(r).contains("\"layer\": \"solid\""), qPrintable(txt(r)));
        // The mesh follows it: coarser layer, fewer triangles than the Component's 0.2 would give.
        auto project = ses.revisions().current().project;
        eval::ComponentSystem cs(*project, *project->component("Main"), project->resolvedFor("Main"));
        auto built = geom::build(*project, cs);
        QVERIFY(!built.bodies.empty());
        QCOMPARE(built.bodies[0].meshTolerance, 1.0);
    }

    void docEditsRebuildNothing() {
        // [BLD-C1] Docs and notes are not in the cache key: editing one rebuilds no geometry.
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_layer(\"Main\", \"solid\", \"material\", \"materials::PLA\", \"Block\");\n"
            "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 10, layer: \"solid\"}));"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        const auto before = geom::buildCacheStats();
        r = ses.call("edit", s("set_doc(\"Main\", \"A different doc\"); add_note(\"Main\", \"a note\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QCOMPARE(geom::buildCacheStats().misses, before.misses);
    }

    void busyRefusesExtraMcpCalls() {
        // [MCP-5] One MCP call running and one waiting: a third is refused at once, nothing done.
        Session ses(Project::newProject(""), {});
        auto slow = ses.submit("query", s("let x = 0; for (let i = 0; i < 1.5e8; ++i) x += i % 7; return x;"));
        auto waiting = ses.submit("query", s("return 1;"));
        auto refused = ses.submit("edit", s("declare_dimension(\"Main\", \"d\", \"mm\", 1, \"D\");"));
        QVERIFY(refused.isFinished());
        QVERIFY(refused.result().isError);
        QVERIFY2(QString::fromStdString(refused.result().text).contains("Try again in 30 seconds"),
                 refused.result().text.c_str());
        // The window's own calls are never refused.
        auto fromWindow = ses.submit("save", {}, "ui");
        QVERIFY(!QString::fromStdString(fromWindow.result().text).contains("busy"));
        QVERIFY(!slow.result().isError);
        QVERIFY(!waiting.result().isError);
        QVERIFY(!ses.revisions().current().project->component("Main")->dimension("d"));   // refused: not applied
        // Free again: accepted.
        auto later = ses.submit("query", s("return 2;"));
        QVERIFY(!later.result().isError);
    }

    void cutRunsMatchOneByOne() {
        // [PERF-18] Consecutive cuts of one target are one boolean; the result is the one the cuts give one by one
        // (same volume, same faces, same problems). Order holds: a feature between cuts ends a run (the bore
        // cut after the boss goes through the boss); screw holes starting on a pocket's floor leave no split faces;
        // a cut that misses still reports it (that run is applied one by one).
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_layer(\"Main\", \"walls\", \"material\", \"materials::PLA\", \"Block\");\n"
            "for (const n of [\"pocket\", \"holes\", \"slot\", \"bore\", \"far\"])\n"
            "    declare_layer(\"Main\", n, \"construction\", {role: \"operand\"}, \"Operand \" + n);\n"
            "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"pocket_outline\", {width: 10, height: 8, centre: [-10, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"slot_outline\", {width: 4, height: 20, centre: [3, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", circle(\"bore_outline\", {radius: 1, centre: [12, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", circle(\"far_outline\", {radius: 1, centre: [100, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", circle(\"boss_outline\", {radius: 3, centre: [12, 0]}));\n"
            "create_sketch(\"Main\", \"floor\", \"translate(origin.xy, 0mm, 0mm, 4mm)\");\n"
            "add_sketch_entity(\"Main\", \"floor\", circle(\"hole_a\", {radius: 1, centre: [-12, 0]}));\n"
            "add_sketch_entity(\"Main\", \"floor\", circle(\"hole_b\", {radius: 1, centre: [-8, 0]}));\n"
            "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: 10, layer: \"walls\"}));\n"
            "add_feature(\"Main\", extrude(\"pocket_volume\", {sketch: \"base\", profile: [\"pocket_outline\"], distance: 4, layer: \"pocket\"}));\n"
            "add_feature(\"Main\", extrude(\"hole_volume\", {sketch: \"floor\", profile: [\"hole_a\", \"hole_b\"], distance: 10, layer: \"holes\"}));\n"
            "add_feature(\"Main\", extrude(\"slot_volume\", {sketch: \"base\", profile: [\"slot_outline\"], distance: 3, layer: \"slot\"}));\n"
            "add_feature(\"Main\", extrude(\"bore_volume\", {sketch: \"base\", profile: [\"bore_outline\"], extent: \"through\", layer: \"bore\"}));\n"
            "add_feature(\"Main\", extrude(\"far_volume\", {sketch: \"base\", profile: [\"far_outline\"], distance: 5, layer: \"far\"}));\n"
            "add_modifier(\"Main\", \"pocket_cut\", \"cut\", \"pocket\", [\"walls\"], \"Pocket from below\");\n"
            "add_modifier(\"Main\", \"holes_cut\", \"cut\", \"holes\", [\"walls\"], \"Holes from the pocket floor up\");\n"
            "add_modifier(\"Main\", \"slot_cut\", \"cut\", \"slot\", [\"walls\"], \"Slot from below\");\n"
            "add_feature(\"Main\", extrude(\"boss\", {sketch: \"base\", profile: [\"boss_outline\"], distance: 14, layer: \"walls\"}));\n"
            "add_modifier(\"Main\", \"bore_cut\", \"cut\", \"bore\", [\"walls\"], \"Bore through the boss\");\n"
            "add_modifier(\"Main\", \"far_cut\", \"cut\", \"far\", [\"walls\"], \"Misses the block\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        auto project = ses.revisions().current().project;
        struct Result { double volume = 0; int faces = 0; std::set<std::string> codes; };
        auto take = [&](bool batch) {
            geom::setBatchCuts(batch);
            geom::clearBuildCache();
            eval::ComponentSystem cs(*project, *project->component("Main"), project->resolvedFor("Main"));
            geom::BuildOptions noMesh;
            noMesh.tessellate = false;
            auto built = geom::build(*project, cs, noMesh);
            Result out;
            for (auto& p : built.problems) out.codes.insert(p.code);
            for (auto& b : built.bodies)
                if (b.layer == "walls" && b.shape) {
                    GProp_GProps g;
                    BRepGProp::VolumeProperties(*b.shape, g);
                    out.volume += g.Mass();
                    for (TopExp_Explorer ex(*b.shape, TopAbs_FACE); ex.More(); ex.Next()) ++out.faces;
                }
            return out;
        };
        const Result one = take(false);
        const auto runsBefore = geom::buildCacheStats().cutRuns;
        const Result batched = take(true);
        QVERIFY2(geom::buildCacheStats().cutRuns > runsBefore, "pocket, holes and slot were not cut as one run");
        geom::setBatchCuts(true);
        geom::clearBuildCache();
        QVERIFY2(std::fabs(one.volume - batched.volume) < 1e-6, qPrintable(QString("%1 vs %2").arg(one.volume).arg(batched.volume)));
        QCOMPARE(batched.faces, one.faces);
        QVERIFY(batched.codes == one.codes);
        QVERIFY2(batched.codes.count("modifier_misses"), "the cut that misses is reported");
        // The block, less pocket, holes, slot and bore, plus the boss above it (the bore goes through the boss).
        const double pi = 3.14159265358979323846;
        const double expected = 40 * 30 * 10 - 10 * 8 * 4 - 2 * pi * 1 * 1 * 6 - 4 * 20 * 3 + pi * 9 * 4 - pi * 1 * 14;
        QVERIFY2(std::fabs(batched.volume - expected) < 0.05, qPrintable(QString("%1 vs %2").arg(batched.volume).arg(expected)));
    }

    void stepNodesReuseEarlierSteps() {
        // [BLD-C8] An edit that adds a step at the end restores the earlier steps; one that changes an
        // early step reuses nothing after it, and the result follows the change (verify mode, which the
        // tests run in, also rebuilds every restored node from scratch and compares).
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "declare_layer(\"Main\", \"walls\", \"material\", \"materials::PLA\", \"Block\");\n"
            "declare_layer(\"Main\", \"bore\", \"construction\", {role: \"operand\"}, \"Bore volume\");\n"
            "declare_dimension(\"Main\", \"height\", \"mm\", 10, \"Block height\");\n"
            "create_sketch(\"Main\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_sketch_entity(\"Main\", \"base\", circle(\"bore_outline\", {radius: 5}));\n"
            "add_feature(\"Main\", extrude(\"block\", {sketch: \"base\", profile: [\"outline\"], distance: \"height\", layer: \"walls\"}));\n"
            "add_feature(\"Main\", extrude(\"bore_volume\", {sketch: \"base\", profile: [\"bore_outline\"], extent: \"through\", layer: \"bore\"}));\n"
            "add_modifier(\"Main\", \"bore_hole\", \"cut\", \"bore\", [\"walls\"], \"The hole\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        auto stats = geom::buildCacheStats();
        // A step added at the end: the three before it come from a node.
        r = ses.call("edit", s(
            "create_sketch(\"Main\", \"top\", \"translate(origin.xy, 0mm, 0mm, height)\");\n"
            "add_sketch_entity(\"Main\", \"top\", circle(\"boss_outline\", {radius: 3, centre: [12, 0]}));\n"
            "add_feature(\"Main\", extrude(\"boss\", {sketch: \"top\", profile: [\"boss_outline\"], distance: 4, layer: \"walls\"}));"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY2(geom::buildCacheStats().stepHits > stats.stepHits, "no step node was restored for an added last step");
        r = ses.call("query", s("return get_bounding_box(\"Main\").size[2];"));
        QVERIFY2(txt(r).contains("14"), qPrintable(txt(r)));
        // An early step changes (the block's height): the later steps follow it.
        r = ses.call("edit", s("set_start_value(\"Main\", \"height\", 20);"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("query", s("return get_bounding_box(\"Main\").size[2];"));
        QVERIFY2(txt(r).contains("24"), qPrintable(txt(r)));
        r = ses.call("query", s("return measure(\"Main\", \"translate(origin, 0mm, 0mm, 15mm)\", {layer: \"walls\"});"));
        QVERIFY2(!txt(r).contains("\"inside\": true"), qPrintable(txt(r)));   // the bore goes through the taller block
    }

    void timeLimitPerCall() {
        // [SCR-T1] time_limit (seconds) on query and edit; out of range refused; the message says what it covers.
        Session ses(Project::newProject(""), {});
        QJsonObject slow{{"script", "let x = 0; for (let i = 0; i < 5e9; ++i) x += i % 7; return x;"}, {"time_limit", 1}};
        auto r = ses.call("query", slow);
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("time limit of 1 s") && txt(r).contains("not counted") && txt(r).contains("time_limit"),
                 qPrintable(txt(r)));
        r = ses.call("query", QJsonObject{{"script", "return 1;"}, {"time_limit", 5000}});
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("from 1 to 900"), qPrintable(txt(r)));
        // A call of 10 s or more says where its time went.
        r = ses.call("query", QJsonObject{{"script", "let x = 0; for (let i = 0; i < 8e8; ++i) x += i % 7; return x;"}, {"time_limit", 60}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY2(txt(r).contains("time: ") && txt(r).contains("of a limit of 60 s"), qPrintable(txt(r)));
    }

    void jointRangeCanBeChanged() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_anchor(\"Arm\", \"pivot_frame\", \"frame\", \"origin\", \"Pivot\");\n"
            "expose_anchor(\"Arm\", \"pivot_frame\");\n"
            "add_instance(\"Main\", \"arm\", \"Arm\", {doc: \"Arm\"});\n"
            "declare_anchor(\"Main\", \"hinge_frame\", \"frame\", \"origin\", \"Hinge\");\n"
            "add_joint(\"Main\", \"hinge\", \"revolute\", \"hinge_frame\", \"arm.pivot_frame\", {range: [-90, 90], doc: \"Swing\"});\n"
            "define_pose(\"Main\", \"up\", {hinge: 80}, \"Up\");"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("edit", s("return set_joint_range(\"Main\", \"hinge\", {range: [-45, 120]}).ranges.hinge;"));
        QVERIFY2(!r.isError && txt(r).contains("-45") && txt(r).contains("120"), qPrintable(txt(r)));
        // A pose left outside the new range: named when the script ends, nothing applied.
        r = ses.call("edit", s("set_joint_range(\"Main\", \"hinge\", {range: [-45, 60]});"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("outside its range"), qPrintable(txt(r)));
    }

    void javascriptErrorsHaveLines() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("query", s("const a = 1;\nconst b = 2;\nreturn undefinedThing + a;"));
        QVERIFY(txt(r).contains("line 3"));
        r = ses.call("query", s("return get_outlin(\"Main\");"));
        QVERIFY2(txt(r).contains("did you mean `get_outline`"), qPrintable(txt(r)));
    }

    void javascriptFeatureMatrix() {
        // [SBX-5] What works is recorded in the server instructions.
        Session ses(Project::newProject(""), {});
        auto ok = [&](const char* src, const char* expect) {
            auto r = ses.call("query", s(src));
            QVERIFY2(!r.isError && txt(r) == expect, qPrintable(QString(src) + " -> " + txt(r)));
        };
        ok("return [1, 2].map(x => x * 2).join();", "2,4");
        ok("return `a${1 + 1}`;", "a2");
        ok("const {a, b: [c]} = {a: 1, b: [2]}; return String(a + c);", "3");
        ok("return String(Math.max(...[1, 5, 3]));", "5");
        ok("let t = 0; for (const x of [1, 2, 3]) t += x; return String(t);", "6");
        ok("return JSON.stringify(Object.fromEntries([['a', 1]]));", "{\"a\":1}");
        ok("return String([[1], [2, [3]]].flat(2).length);", "3");
        ok("return typeof globalThis;", "object");
        ok("class A { constructor() { this.x = 1; } } return String(new A().x);", "1");
        ok("return String(new Map([[1, 2]]).size);", "1");
        ok("return JSON.stringify(Object.assign({}, {a: 1}, {b: 2}));", "{\"a\":1,\"b\":2}");
        auto r = ses.call("query", s("return {...{a: 1}};"));
        QVERIFY(r.isError);
        QVERIFY(txt(r).contains("Object.assign"));   // the reply says what to use instead
        QVERIFY(QString::fromStdString(Session::serverInstructions()).contains("spread inside braces"));
        
    }

    void deterministicXml() {
        const char* script =
            "create_component(\"shapes::Plate\", \"Plate, origin at a corner\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "for (let i = 0; i < 4; i++) declare_dimension(\"shapes::Plate\", \"d\" + i, \"mm\", i + 1, \"Size \" + i);\n"
            "create_sketch(\"shapes::Plate\", \"p\", \"origin.xy\");\n"
            "add_sketch_entity(\"shapes::Plate\", \"p\", circle(\"c\", {centre: [1, 2], radius: 3}));\n"
            "add_constraint(\"shapes::Plate\", sketch(\"p\", coincident(\"c.centre\", \"origin\")));";
        Session a(Project::newProject(""), {}), b(Project::newProject(""), {});
        QVERIFY(!a.call("edit", s(script)).isError);
        QVERIFY(!b.call("edit", s(script)).isError);
        QVERIFY(files(a) == files(b));
    }

    void imagesOnlyWhenAttached() {
        Session ses(Project::newProject(""), {});
        ses.call("edit", s("create_sketch(\"Main\", \"p\", \"origin.xy\");\n"
                           "add_sketch_entity(\"Main\", \"p\", circle(\"rim\", {radius: 5}));"));
        auto r = ses.call("query", s("for (let i = 0; i < 3; i++) render_sketch(\"Main\", \"p\"); return 'ok';"));
        QCOMPARE(int(r.images.size()), 0);
        r = ses.call("query", s("attach(render_sketch(\"Main\", \"p\"), \"rim\"); return 'ok';"));
        QCOMPARE(int(r.images.size()), 1);
        QVERIFY(r.images[0].png.startsWith("\x89PNG"));
        r = ses.call("query", s("const h = render_sketch(\"Main\", \"p\"); for (let i = 0; i < 9; i++) attach(h, 'x');"));
        QVERIFY(r.isError);
        QVERIFY(txt(r).contains("REP-7"));
        r = ses.call("query", s("render_sketch(\"Main\", \"p\", {width: 5000});"));
        QVERIFY(r.isError);
    }

    void proposalAbortsWithImages() {
        Session ses(Project::newProject(""), {});
        auto setup = ses.call("edit", s(
            "create_sketch(\"Main\", \"p\", \"origin.xy\");\n"
            "add_sketch_entity(\"Main\", \"p\", circle(\"hub\", {radius: 10}));\n"
            "add_sketch_entity(\"Main\", \"p\", line(\"edge\", {from: [-20, 12], to: [20, 12]}));\n"
            "add_constraint(\"Main\", sketch(\"p\", coincident(\"hub.centre\", \"origin\")));\n"
            "add_constraint(\"Main\", sketch(\"p\", radius(\"hub\", 10)));\n"
            "add_constraint(\"Main\", sketch(\"p\", horizontal(\"edge\")));"));
        QVERIFY2(!setup.isError, setup.text.c_str());
        const char* script = "add_constraint(\"Main\", sketch(\"p\", tangent(\"edge\", \"hub\")));";
        auto r = ses.call("edit", s(script));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("Proposal at line 1 in add_constraint") && txt(r).contains("  A: ") &&
                     txt(r).contains("  B: "),
                 qPrintable(txt(r)));
        QCOMPARE(int(r.images.size()), 2);
        auto r2 = ses.call("edit", s(script));
        QCOMPARE(txt(r2), txt(r));   // stable candidates
        r = ses.call("edit", s("return add_constraint(\"Main\", sketch(\"p\", tangent(\"edge\", \"hub\")), {candidate: \"A\"});"));
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY(txt(r).contains("\"chosen\": \"A\""));
    }

    void documentationTools() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("list_api", {});
        QVERIFY(txt(r).contains("add_constraint  (E)"));
        r = ses.call("describe_api", QJsonObject{{"names", "add_constraint"}});
        QVERIFY(txt(r).startsWith("add_constraint(component: string"));
        QVERIFY(txt(r).contains("Reply:") && txt(r).contains("Example:"));
        r = ses.call("describe_api", QJsonObject{{"names", "add_constrant"}});
        QVERIFY(txt(r).contains("Did you mean `add_constraint`"));
        r = ses.call("get_guide", {});
        QVERIFY(txt(r).contains("glossary"));
        r = ses.call("get_guide", QJsonObject{{"topic", "reference"}});
        QVERIFY(txt(r).contains("check_design"));
        // Every guide named by a function exists [TEST: every rejection names a guide that exists].
        auto topics = Session::guideTopics();
        for (auto& f : api::Registry::instance().all())
            for (auto& g : f.guides)
                QVERIFY2(std::find(topics.begin(), topics.end(), g) != topics.end(), (f.name + " -> " + g).c_str());
        // Server instructions carry the required points [INSTR-*].
        QString instr = QString::fromStdString(Session::serverInstructions());
        for (auto key : {"NOT a physical part", "WILL GET TERMS WRONG", "LABELS ARE YOUR MOST IMPORTANT", "ALWAYS VERIFY",
                         "Nothing is confirmed for you", "Nothing is saved automatically", "Images come back only",
                         "list_api", "describe_api", "get_guide"})
            QVERIFY2(instr.contains(key), key);
        QVERIFY(!instr.contains(" object "));
        for (auto& t : Session::tools()) QVERIFY2(!t.description.empty(), t.name.c_str());
    }

    void guidesNamedInSourceExist() {
        // Every `guide` string used in rejections in the engine must be a topic.
        auto topics = Session::guideTopics();
        QDir src(QString(ROBOTCAD_SOURCE_DIR) + "/src");
        QRegularExpression re("\"(glossary|sketches|layers|anchors|constraints|redundancy|ambiguity|expressions|"
                              "checks|repetition|scripts|revisions|problems|known_gaps|[a-z_]+)\"\\);?\\s*$");
        QDirIterator it(src.path(), {"*.cpp"}, QDir::Files, QDirIterator::Subdirectories);
        QRegularExpression guideRef("guide \\\\\"([a-z_]+)\\\\\"");
        while (it.hasNext()) {
            QFile f(it.next());
            f.open(QIODevice::ReadOnly);
            QString text = f.readAll();
            auto m = guideRef.globalMatch(text);
            while (m.hasNext()) {
                std::string g = m.next().captured(1).toStdString();
                QVERIFY2(std::find(topics.begin(), topics.end(), g) != topics.end(), (f.fileName().toStdString() + ": " + g).c_str());
            }
        }
    }

    // [PRJ-9, UI-X5] Folders: an empty one is kept and saved; renaming rewrites references; removing needs empty.
    void folders() {
        QTemporaryDir dir;
        Project p = io::loadProject(dir.path().toStdString(), *new std::vector<Problem>());
        Session ses(p, {});
        auto r = ses.call("edit", s("create_folder(\"parts::fasteners\");\n"
                                    "create_component(\"parts::Plate\", \"A plate\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                                    "add_instance(\"Main\", \"plate\", \"parts::Plate\", {doc: \"The plate\"});"));
        QVERIFY2(!r.isError, r.text.c_str());
        ses.call("save", {});
        QVERIFY(QDir(dir.filePath("parts/fasteners")).exists());   // empty, still there
        Project again = io::loadProject(dir.path().toStdString(), *new std::vector<Problem>());
        QVERIFY(std::count(again.folders.begin(), again.folders.end(), "parts::fasteners") == 1);
        r = ses.call("edit", s("remove_folder(\"parts\");"));
        QVERIFY(r.isError && txt(r).contains("not empty") && txt(r).contains("parts::Plate"));
        r = ses.call("edit", s("return rename_folder(\"parts\", \"hardware\").renamed;"));
        QVERIFY2(!r.isError && txt(r).contains("hardware::Plate"), r.text.c_str());
        auto cur = ses.revisions().current().project;
        QCOMPARE(QString::fromStdString(cur->component("Main")->instances[0].component), QString("hardware::Plate"));
        QVERIFY(std::count(cur->folders.begin(), cur->folders.end(), "hardware::fasteners") == 1);
        r = ses.call("edit", s("remove_folder(\"hardware::fasteners\");"));
        QVERIFY2(!r.isError, r.text.c_str());
        ses.call("save", {});
        // [SAVE-7] The old files are listed, not deleted; the window deletes them when the user says so.
        auto stale = ses.takeStaleFiles();
        QVERIFY(std::count(stale.begin(), stale.end(), "parts/Plate.component.xml") == 1);
        QVERIFY(QFile::exists(dir.filePath("parts/Plate.component.xml")));
        QVERIFY(io::removeProjectFiles(dir.path().toStdString(), stale).empty());
        QVERIFY(!QDir(dir.filePath("parts")).exists());               // emptied, gone
        QVERIFY(!QDir(dir.filePath("hardware/fasteners")).exists());
        QVERIFY(QFile::exists(dir.filePath("hardware/Plate.component.xml")));
    }

    // A child's error is listed once, not again for the Component that contains it (both edited).
    void childErrorsListedOnce() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"m::Al\", \"#C0C0C0\", \"Aluminium\");\n"
            "create_component(\"p::Plate\", \"A plate\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Plate\", \"plate\", \"material\", \"m::Al\", \"The plate\");\n"
            "declare_layer(\"p::Plate\", \"holes\", \"construction\", {role: \"operand\"}, \"Holes\");\n"
            "add_modifier(\"p::Plate\", \"drill\", \"cut\", \"holes\", [\"plate\"], \"Holes\");\n"
            "add_instance(\"Main\", \"plate\", \"p::Plate\", {doc: \"The plate\"});"));
        QVERIFY(r.isError);
        QCOMPARE(txt(r).count("drill"), 1);
        QVERIFY2(txt(r).contains("Fails for the same reasons, because it contains a Component above: Main"), qPrintable(txt(r)));
    }

    // A list read with get_project_notes can be written back with set_notes as it is.
    void notesRoundTrip() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s("set_notes(\"project\", [\"one\", \"two\"]);\n"
                                    "const n = get_project_notes(); n[1] = \"three\"; set_notes(\"project\", n);\n"
                                    "return get_project_notes().join(\",\");"));
        QVERIFY2(!r.isError && txt(r).contains("one,three"), qPrintable(txt(r)));
    }

    void saveWritesOnlyOnSave() {
        QTemporaryDir dir;
        QDir(dir.path()).mkdir(".git");   // a project inside a git repository saves like any other
        Project p = io::loadProject(dir.path().toStdString(), *new std::vector<Problem>());
        Session ses(p, {});
        ses.call("edit", s("declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");"));
        QVERIFY(!QFile::exists(dir.filePath("Main.component.xml")));   // nothing written until save
        QVERIFY(ses.unsaved());
        QSignalSpy saved(&ses, &Session::savedChanged);   // the window's "unsaved" label follows it
        auto r = ses.call("save", {});
        QVERIFY2(!r.isError, r.text.c_str());
        QCOMPARE(saved.count(), 1);
        QVERIFY(QFile::exists(dir.filePath("Main.component.xml")));
        QVERIFY(!ses.unsaved());
    }
};

QTEST_MAIN(TestSandbox)
#include "test_sandbox.moc"
