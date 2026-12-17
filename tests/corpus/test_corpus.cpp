// Regression corpus [TEST-1, TEST-2, TEST-5]: complete scripts (tests/corpus/scripts)
// run from a starting project, asserting on DOF reports, problems, measurements and XML.
// Milestone 1 covers the single-Component parts of the worked examples.
#include <QJsonObject>
#include <QJsonArray>
#include <QJsonDocument>
#include "api/Motion.h"
#include "eval/ComponentSystem.h"
#include "eval/Poses.h"
#include "geom/Build.h"
#include "io/ProjectIO.h"
#include "script/Session.h"

#include <QElapsedTimer>
#include <QProcess>
#include <QStandardPaths>
#include <QXmlStreamReader>
#include <QFile>
#include <QTemporaryDir>
#include <cstring>
#include <QtTest>

#include <BRepAlgoAPI_Common.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <gp_Ax2.hxx>
#include <gp_Trsf.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <cmath>

using namespace rc;

namespace {
QString scriptFile(const char* name) {
    QFile f(QString(ROBOTCAD_SOURCE_DIR) + "/tests/corpus/scripts/" + name);
    f.open(QIODevice::ReadOnly);
    return QString::fromUtf8(f.readAll());
}
script::ToolReply run(script::Session& s, const char* tool, const QString& script) {
    return s.call(tool, {{"script", script}});
}
script::ToolReply runFile(script::Session& s, const char* tool, const char* file) { return run(s, tool, scriptFile(file)); }
QString txt(const script::ToolReply& r) { return QString::fromStdString(r.text); }
// Volume of a Component's bodies as built at the session's current revision.
double builtVolume(script::Session& s, const char* comp, std::string* problems = nullptr) {
    const Project& p = *s.revisions().current().project;
    eval::ComponentSystem cs(p, *p.component(comp), p.resolvedFor(comp));
    auto r = geom::build(p, cs);
    if (problems)
        for (auto& pr : r.problems) *problems += pr.text() + "\n";
    double v = 0;
    for (auto& b : r.bodies) {
        if (!b.shape) continue;
        GProp_GProps g;
        BRepGProp::VolumeProperties(*b.shape, g);
        v += g.Mass();
    }
    return v;
}
} // namespace

class TestCorpus : public QObject {
    Q_OBJECT
private slots:
    // DESIGN_DOC 16.1, edit 1: shapes::Cylinder.
    void foundingExampleCylinder() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "founding_cylinder.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        // Free dimensions carry up: two design DOF, the shared radius reported once.
        QVERIFY(txt(r).contains("\"design_dof\": 2"));
        QVERIFY(txt(r).contains("`height` is unconstrained"));
        QVERIFY(txt(r).contains("`radius (shared with section.outline.radius)` is unconstrained"));
        auto& rv = ses.revisions().current().project->resolvedFor("shapes::Cylinder").values;
        QCOMPARE(rv.at("radius"), rv.at("section.outline.radius"));   // bit-identical [DIM-4]

        r = runFile(ses, "query", "founding_cylinder_verify.query.js");
        QCOMPARE(txt(r), QString("0,1,20"));

        // Moving the free height moves the analytic anchor with it.
        r = run(ses, "edit", "set_start_value(\"shapes::Cylinder\", \"height\", 35);");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "query", "return String(list_anchors(\"shapes::Cylinder\").find(a => a.name === \"top_frame\").origin[2]);");
        QCOMPARE(txt(r), QString("35"));
        // Undo restores the stored values exactly [US-48].
        ses.call("undo", {});
        r = run(ses, "query", "return String(list_anchors(\"shapes::Cylinder\").find(a => a.name === \"top_frame\").origin[2]);");
        QCOMPARE(txt(r), QString("20"));

        // Same script from the same start: identical files [TEST-2].
        script::Session again(Project::newProject(""), {});
        runFile(again, "edit", "founding_cylinder.edit.js");
        QVERIFY(io::projectFiles(*again.revisions().current().project) ==
                io::projectFiles(*ses.revisions().current().project));
    }

    // DESIGN_DOC 16.3, the shell's outer block (the cavity cut needs modifiers, milestone 3).
    void uselessBoxShellOuterBlock() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "shell_outer_block.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        // The sketch is fully determined by the dimensions; only the four dimensions remain free.
        QVERIFY2(txt(r).startsWith("4\n"), r.text.c_str());
        r = runFile(ses, "query", "shell_verify.query.js");
        QCOMPARE(txt(r), QString("60,40"));
        // A check that would be violated rejects the edit with the measured value [CHK-2].
        r = run(ses, "edit", "set_start_value(\"box::Shell\", \"wall\", 0.8);");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("wall_printable") && txt(r).contains("measured"), r.text.c_str());
    }

    // DESIGN_DOC 16.3, the arm's tangent: an aborted script with candidates, then the choice written in.
    void uselessBoxArmTangent() {
        script::Session ses(Project::newProject(""), {});
        QString first = scriptFile("arm_tangent.edit.js");
        auto r = run(ses, "edit", first);
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("Proposal at line 8"), r.text.c_str());
        QCOMPARE(int(r.images.size()), 2);
        QCOMPARE(int(ses.revisions().all().size()), 1);   // nothing applied
        QString second = first;
        second.replace("tangent(\"finger_top\", \"hub_outline\")));", "tangent(\"finger_top\", \"hub_outline\")), {candidate: \"A\"});");
        r = run(ses, "edit", second);
        QVERIFY2(!r.isError, r.text.c_str());
    }

    // DESIGN_DOC 16.1, edit 2: three Components, free dimensions carried up, the redundancy rule and the spin.
    void foundingExampleStack() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "founding_cylinder.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        r = runFile(ses, "edit", "stack_shapes.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).startsWith("2\n"), r.text.c_str());
        r = runFile(ses, "edit", "stack.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        // Three design DOF: the shared radius once, and both heights, by full path [DIAG-2, SOL-3].
        QVERIFY2(txt(r).contains("\"design_dof\": 3"), r.text.c_str());
        QVERIFY2(txt(r).contains("`cyl.radius (shared with cone.radius "), r.text.c_str());
        QVERIFY2(txt(r).contains("`cyl.height` is unconstrained"), r.text.c_str());
        QVERIFY2(txt(r).contains("`cone.height (shared with cone.half_section.axis_line.start.y)` is unconstrained"), r.text.c_str());
        auto project = ses.revisions().current().project;
        // The cone sits on the cylinder: its apex at 20 + 15 mm.
        r = run(ses, "query", "const m = measure(\"shapes::Stack\", \"origin\", \"cone.apex_point\"); return String(m.distance);");
        QCOMPARE(txt(r), QString("35"));
        // Bit-identical shared radius [DIM-4], and the child values are not duplicated in the parent [INS-6].
        r = run(ses, "edit", "add_constraint(\"shapes::Stack\", equation(\"cyl.radius = 12mm\")); return 0;");
        QVERIFY2(!r.isError, r.text.c_str());
        project = ses.revisions().current().project;
        auto& sv = project->resolvedFor("shapes::Stack").values;
        QCOMPARE(sv.at("cyl.radius"), sv.at("cone.radius"));
        QCOMPARE(sv.at("cyl.radius"), 12.0);
        QVERIFY(!sv.count("cyl.height"));   // unchanged from the Cylinder's own value
        // A parent constraint on a private child member is rejected with a hint to expose it [EXP-6].
        r = run(ses, "edit", "add_constraint(\"shapes::Stack\", equation(\"cyl.section.outline.radius = 5mm\"));");
        QVERIFY(r.isError);
        r = run(ses, "edit", "add_instance(\"shapes::Stack\", \"extra\", \"shapes::Cylinder\", {doc: \"x\"}); add_constraint(\"shapes::Stack\", mate_fixed(\"extra.missing_frame\", \"origin\"));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("exposes no anchor `missing_frame`"), r.text.c_str());
        // A public name used inside its own Component: the error says which inner name to use.
        r = run(ses, "query", "return measure(\"shapes::Stack\", \"origin\", \"apex_point\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("public name") && txt(r).contains("`cone.apex_point`"), r.text.c_str());
        // A Component cycle is rejected at edit time [CMP-3].
        r = run(ses, "edit", "add_instance(\"shapes::Cylinder\", \"loop\", \"shapes::Stack\", {doc: \"x\"});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("cycle") || txt(r).contains("cannot contain"), r.text.c_str());
        // A render with a ruler: projected and true distances.
        r = run(ses, "query", "const v = render_view(\"shapes::Stack\", {views: [\"front\", \"iso\"], rulers: [{from: \"origin\", to: \"cone.apex_point\", label: \"h\", colour: \"#E07000\"}]}); attach(v, \"stack\"); return v.rulers[0].true_mm + \",\" + v.rulers[0].projected_mm[0];");
        QVERIFY2(!r.isError, r.text.c_str());
        QCOMPARE(txt(r), QString("35,35"));
        QCOMPARE(int(r.images.size()), 1);
        // Same scripts, same files [TEST-2].
        script::Session again(Project::newProject(""), {});
        runFile(again, "edit", "founding_cylinder.edit.js");
        runFile(again, "edit", "stack_shapes.edit.js");
        runFile(again, "edit", "stack.edit.js");
        run(again, "edit", "add_constraint(\"shapes::Stack\", equation(\"cyl.radius = 12mm\")); return 0;");
        QVERIFY(io::projectFiles(*again.revisions().current().project) == io::projectFiles(*ses.revisions().current().project));        // A frame expression declared as a point gives its origin.
        r = run(ses, "edit", "declare_anchor(\"shapes::Cone\", \"tip_again\", \"point\", \"translate(origin, 0mm, 0mm, height)\", \"x\"); return list_anchors(\"shapes::Cone\").find(a => a.name === \"tip_again\").origin[2];");
        QVERIFY2(!r.isError && txt(r).startsWith("15"), r.text.c_str());
    }

    // DESIGN_DOC 16.1: the fine-grained mates, the "removes 1 of 3" rejection and the spin DOF [RED-2, NOAUTO-2].
    void foundingExampleFineMates() {
        script::Session ses(Project::newProject(""), {});
        runFile(ses, "edit", "founding_cylinder.edit.js");
        runFile(ses, "edit", "stack_shapes.edit.js");
        auto r = runFile(ses, "edit", "stack_fine.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).contains("`cone` is free to rotate about `cone.axis`"), r.text.c_str());
        QVERIFY2(txt(r).contains("\"design_dof\": 5"), r.text.c_str());   // spin + 4 dimensions (no shared radius here)
        // A coincident mate after coaxial is partly redundant.
        QString bad = scriptFile("stack_fine.edit.js");
        bad.replace("add_constraint(S, mate_point_on_plane(", "add_constraint(S, mate_coincident(\"cone.base_frame.origin\", \"cyl.top_frame.origin\"));\n//");
        script::Session ses2(Project::newProject(""), {});
        runFile(ses2, "edit", "founding_cylinder.edit.js");
        runFile(ses2, "edit", "stack_shapes.edit.js");
        r = run(ses2, "edit", bad);
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("removes 1 of 3"), r.text.c_str());
        QVERIFY2(txt(r).contains("coaxial"), r.text.c_str());
        // The spin is removed only by an explicit constraint.
        r = run(ses, "edit", "return add_constraint(\"shapes::Stack2\", mate_angle_about_axis(\"cone.base_frame.x\", \"cyl.top_frame.x\", \"cyl.axis\", \"0deg\")).design_dof;");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).startsWith("4"), r.text.c_str());
    }

    // Branches chosen up front by name: no proposal, and the named side is applied.
    void namedBranches() {
        script::Session ses(Project::newProject(""), {});
        runFile(ses, "edit", "founding_cylinder.edit.js");
        runFile(ses, "edit", "stack_shapes.edit.js");
        auto r = run(ses, "edit", "create_component(\"t::B\", \"test\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                                  "add_instance(\"t::B\", \"c\", \"shapes::Cylinder\", {doc: \"x\"});\n"
                                  "return add_constraint(\"t::B\", mate_coaxial(\"c.axis\", \"origin.z\"), {branch: \"opposite_direction\"}).chosen;");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).contains("opposite_direction"), r.text.c_str());
        r = run(ses, "query", "return String(get_instance_tree(\"t::B\")[0].z_axis[2]);");
        QCOMPARE(txt(r), QString("-1"));
        // An unknown name lists the names.
        r = run(ses, "edit", "create_component(\"t::C\", \"test\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                             "add_instance(\"t::C\", \"c\", \"shapes::Cylinder\", {doc: \"x\"});\n"
                             "add_constraint(\"t::C\", mate_coaxial(\"c.axis\", \"origin.z\"), {branch: \"aligned\"});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("same_direction") && txt(r).contains("opposite_direction"), r.text.c_str());
        // Proposals show the names next to the ids.
        r = run(ses, "edit", "create_component(\"t::D\", \"test\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                             "add_instance(\"t::D\", \"c\", \"shapes::Cylinder\", {doc: \"x\"});\n"
                             "add_constraint(\"t::D\", mate_coaxial(\"c.axis\", \"origin.z\"));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("A (branch: \"same_direction\")"), r.text.c_str());
        // Rulers need a colour of their own.
        r = run(ses, "query", "return render_view(\"shapes::Cylinder\", {rulers: [{from: \"origin\", to: \"top_frame\"}]});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("needs a colour"), r.text.c_str());
        r = run(ses, "query", "return render_view(\"shapes::Cylinder\", {rulers: [{from: \"origin\", to: \"top_frame\", colour: \"#E03030\"}]});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("x axes"), r.text.c_str());
    }

    // Milestone 3, the hollow shell: a through cavity cut out of the walls.
    void hollowShell() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "shell_hollow.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).contains("\"dof\": 4") && txt(r).contains("\"parts\": 1") && txt(r).contains("\"problems\": 0"), r.text.c_str());
        // Hollow: the middle of the interior is 27 mm from the walls (the floor is 3 mm thick).
        r = run(ses, "query", "return String(measure(\"box::Shell\", \"cavity_centre\", {layer: \"walls\"}).min_distance);");
        QCOMPARE(txt(r).left(5), QString("27"));
        auto box = run(ses, "query", "return get_bounding_box(\"box::Shell\", {layer: \"walls\"}).size.join(\",\");");
        QCOMPARE(txt(box), QString("120,80,60"));
        // A thinner wall re-cuts: the cavity follows the offset constraint.
        r = run(ses, "edit", "add_constraint(\"box::Shell\", equation(\"wall = 2mm\")); return measure(\"box::Shell\", \"cavity_centre\", {layer: \"walls\"}).min_distance;");
        QVERIFY2(!r.isError && txt(r).startsWith("28"), r.text.c_str());
    }

    // Milestone 3, shared clearance volumes: a cut into one instance only [MOD-5].
    void sharedClearanceVolumes() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "clearance.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).contains("\"parts\": 3") && txt(r).contains("\"problems\": 0"), r.text.c_str());
        r = runFile(ses, "query", "clearance_verify.query.js");
        QCOMPARE(txt(r), QString("true,0"));
        // A rigid assembly with instances far apart is not "near a special configuration".
        r = run(ses, "query", "return get_dof_report(\"demo::Mount\").unreliable === undefined;");
        QCOMPARE(txt(r), QString("true"));
        // Bounding boxes count parts only; a child's layer can be written instance/layer.
        r = run(ses, "query", "return get_bounding_box(\"demo::Mount\", {instance: \"servo\"}).size.join(\",\") + \";\" + get_bounding_box(\"demo::Mount\", {layer: \"servo/screw_clearance\"}).min[2];");
        QCOMPARE(txt(r), QString("40,20,20;-1"));
        // The right plate is untouched: a point at the same place on it is inside metal.
        r = run(ses, "query", "return String(measure(\"demo::Mount\", \"translate(origin, 95mm, 20mm, 2.5mm)\", {instance: \"right_plate\"}).min_distance);");
        QCOMPARE(txt(r), QString("0"));
        // A keep-out volume entered by another part is reported [LAY-5].
        r = runFile(ses, "edit", "keep_out.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).contains("keep_out_violated") && txt(r).contains("cover/solid") && txt(r).contains("servo/horn_space"), r.text.c_str());
        // A private layer of a child cannot be cut from above [MOD-8].
        r = run(ses, "edit", "add_modifier(\"demo::Mount\", \"bad\", \"cut\", \"servo.case\", [\"left_plate.solid\"], \"x\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("private"), r.text.c_str());
    }

    // Milestone 3: the stack merged into one body [LAY-6].
    void mergedStack() {
        script::Session ses(Project::newProject(""), {});
        runFile(ses, "edit", "founding_cylinder.edit.js");
        runFile(ses, "edit", "stack_shapes.edit.js");
        runFile(ses, "edit", "stack.edit.js");
        auto r = runFile(ses, "edit", "stack_merged.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).startsWith("1,0"), r.text.c_str());
        // A merge of different materials is rejected.
        r = run(ses, "edit", "create_material(\"materials::ABS\", \"#303030\", \"ABS\"); set_material(\"shapes::Cone\", \"solid\", \"materials::ABS\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("one material"), r.text.c_str());
    }

    // Mates: each removes exactly its documented DOF [17.5].
    void mateDofCounts() {
        script::Session ses(Project::newProject(""), {});
        runFile(ses, "edit", "founding_cylinder.edit.js");
        runFile(ses, "edit", "stack_shapes.edit.js");
        struct Case { const char* mate; int removed; };
        std::vector<Case> cases = {
            {"mate_fixed(\"c.top_frame\", \"origin\")", 6},
            {"mate_offset_frame(\"c.top_frame\", \"origin\", [1, 2, 3])", 6},
            {"mate_coincident(\"c.top_frame.origin\", \"origin.origin\")", 3},
            {"mate_plane_coincident(\"c.top_frame.xy\", \"origin.xy\"), {candidate: \"A\"}", 3},
            {"mate_coaxial(\"c.axis\", \"origin.z\"), {candidate: \"A\"}", 4},
            {"mate_point_on_line(\"c.top_frame.origin\", \"origin.z\")", 2},
            {"mate_parallel(\"c.axis\", \"origin.z\"), {candidate: \"A\"}", 2},
            {"mate_point_on_plane(\"c.top_frame.origin\", \"origin.xy\")", 1},
            {"mate_distance_point_plane(\"c.top_frame.origin\", \"origin.xy\", 5)", 1},
            {"mate_distance_along_axis(\"c.top_frame.origin\", \"origin.origin\", \"origin.z\", 5)", 1},
            {"mate_angle_about_axis(\"c.top_frame.x\", \"origin.x\", \"origin.z\", 30)", 1},
            {"mate_tangent(\"c.side_surface\", \"origin.yz\"), {candidate: \"A\"}", 1},
            {"mate_symmetric(\"c.top_frame.origin\", \"origin.origin\", \"origin.yz\")", 3},
        };
        int i = 0;
        for (auto& c : cases) {
            QString comp = QString("t::M%1").arg(i++);
            QString script = QString("create_component(\"%1\", \"test\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\nadd_instance(\"%1\", \"c\", \"shapes::Cylinder\", {doc: \"x\"});\n"
                                     "return add_constraint(\"%1\", %2).removed;").arg(comp, c.mate);
            auto r = run(ses, "edit", script);
            QVERIFY2(!r.isError, (std::string(c.mate) + ": " + r.text).c_str());
            QVERIFY2(txt(r).startsWith(QString::number(c.removed) + "\n"), (std::string(c.mate) + ": " + r.text).c_str());
        }
    }

    // [LBL-3, LBL-6] Labels survive each supported operation.
    void labelsSurviveEachOperation() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "labels_ops.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        auto labels = [&](const char* comp) {
            return txt(run(ses, "query", scriptFile("labels_list.query.js").replace("__COMPONENT__", QString("\"%1\"").arg(comp))));
        };
        // Full revolve: no start/end; partial revolve: both. Fused bottoms keep both labels.
        QCOMPARE(labels("lab::Peg"),
                 QString("body: fin:end, fin:fin_profile.bottom:side+turned:profile.bottom:side, fin:fin_profile.right:side, "
                         "fin:fin_profile.top:side, fin:start, turned:profile.right:side, turned:profile.top:side"));
        // Symmetric extrude, reverse extrude, merged instances (prefixed), a through cut (hole wall) and an
        // intersect (the trimmed ends take the trim block's labels).
        QString plate = labels("lab::Plate");
        QVERIFY2(plate.contains("plate: drill_hole:bore:side, foot:end, foot:foot_rim:side, peg_a/fin:end, peg_a/fin:fin_profile.right:side, "
                                "peg_a/fin:fin_profile.top:side, peg_a/fin:start, peg_a/turned:profile.right:side, "
                                "peg_a/turned:profile.top:side, peg_b/fin:end, "),
                 qPrintable(plate));
        QVERIFY2(plate.contains("slab:end, slab:outline.bottom:side, slab:outline.top:side, slab:start, "
                                "trim_block:trim_box.left:side, trim_block:trim_box.right:side"),
                 qPrintable(plate));
        // The slab's own ends were trimmed away.
        QVERIFY(!plate.contains("slab:outline.left") && !plate.contains("slab:outline.right"));
    }

    // [LBL-4, QRY-3] A face split by a cut: exactly one is rejected, "any" passes.
    void splitFaceAndCounts() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "labels_ops.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "edit", "create_sketch(\"lab::Plate\", \"slot_sketch\", \"origin.xy\");\n"
                             "add_sketch_entity(\"lab::Plate\", \"slot_sketch\", rectangle(\"slot\", {width: 4, height: 30, centre: [15, 0]}));\n"
                             "declare_layer(\"lab::Plate\", \"slot_cutter\", \"construction\", {role: \"operand\"}, \"Slot\");\n"
                             "add_feature(\"lab::Plate\", extrude(\"slot_cut\", {sketch: \"slot_sketch\", extent: \"through\", symmetric: true, layer: \"slot_cutter\"}));\n"
                             "add_modifier(\"lab::Plate\", \"slot\", \"cut\", \"slot_cutter\", [\"plate\"], \"Slot across the plate\");\n"
                             "declare_query(\"lab::Plate\", faces(\"front_wall\", {feature: \"slab\", entity: \"outline.bottom\"}), \"Front wall\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("`front_wall` expects exactly 1 face but finds 2: split or widened into 2") &&
                     txt(r).contains("slab:outline.bottom:side (plane) at ("),
                 r.text.c_str());
        r = run(ses, "edit", QString::fromStdString(ses.monitor().back().input).replace("\"Front wall\")", "\"Front wall\", {})")
                                 .replace("{feature: \"slab\", entity: \"outline.bottom\"})", "{feature: \"slab\", entity: \"outline.bottom\"}, {count: \"any\"})"));
        QVERIFY2(!r.isError, r.text.c_str());
    }

    // [REF-1, REF-2, REF-5] A parent's query on a child's face: an edit to the child that
    // makes the face vanish is rejected, naming the parent.
    void referenceBrokenInDependent() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "labels_ops.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "edit", "declare_query(\"lab::Plate\", faces(\"peg_a_fin_end\", {instance: \"peg_a\", feature: \"fin\", role: \"end\"}), \"End face of peg a's fin\");");
        QVERIFY2(!r.isError, r.text.c_str());
        // A full turn has no end face.
        r = run(ses, "edit", "remove_member(\"lab::Peg\", \"feature\", \"fin\");\n"
                             "add_feature(\"lab::Peg\", revolve(\"fin\", {sketch: \"fin_section\", axis: \"y_axis\", layer: \"body\"}));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("this edit breaks lab::Plate") && txt(r).contains("`peg_a_fin_end` expects exactly 1 face but finds 0: it vanished"),
                 r.text.c_str());
    }

    // [QRY-6, QRY-7] Query anchors in measure and render_view highlight.
    void queriesInMeasureAndViews() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "labels_ops.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "edit", "declare_query(\"lab::Plate\", faces(\"plate_top\", {feature: \"slab\", role: \"end\"}), \"Top\");\n"
                             "declare_query(\"lab::Plate\", faces(\"plate_bottom\", {feature: \"slab\", role: \"start\"}), \"Bottom\");\n"
                             "declare_query(\"lab::Plate\", faces(\"hole_wall\", {feature: \"drill_hole\"}), \"Hole\");\n"
                             "declare_query(\"lab::Plate\", edges(\"top_rim\", {of: \"plate_top\"}, {count: \"any\"}), \"Rim\");");
        QVERIFY2(!r.isError, r.text.c_str());
        // A planar face is a plane, a cylindrical face an axis.
        r = run(ses, "query", "return [measure(\"lab::Plate\", \"plate_top\", \"plate_bottom\").distance, "
                              "measure(\"lab::Plate\", \"hole_wall\", \"origin\").distance].join(\",\");");
        QCOMPARE(txt(r), QString("4,12"));
        r = run(ses, "query", "const v = render_view(\"lab::Plate\", {highlight: [{query: \"plate_top\", colour: \"#E07000\"}, "
                              "{query: \"top_rim\", colour: \"#008C8C\", label: \"rim\"}]});\n"
                              "attach(v, \"plate\");\nreturn v.highlights.map(h => h.label + \"=\" + h.query + \":\" + h.found).join(\",\");");
        QVERIFY2(!r.isError, r.text.c_str());
        QCOMPARE(txt(r), QString("A=plate_top:1,rim=top_rim:13"));
        QCOMPARE(int(r.images.size()), 1);
        // A query anchor cannot place anything [ORD-3].
        r = run(ses, "edit", "create_sketch(\"lab::Plate\", \"on_top\", \"plate_top\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("is a query anchor"), r.text.c_str());
    }

    // [START-6, START-10, START-11] A failed check: the retry proposes the other branch; confirming applies it.
    void retryAfterFailedCheck() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "retry_side.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        const QString add = "add_check(\"Main\", \"p_below\", \"s.p.y < 0mm\", \"The point must be below the base\");";
        r = run(ses, "edit", add);
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("Proposal in the final validation: the nearest solution of Main was rejected: check `p_below` fails") &&
                     txt(r).contains("tried every combination of branches of 1 constraint that can affect it (`p_off_base`)") &&
                     txt(r).contains("A: flips `p_off_base` to `p` lies on the right of `base`"),
                 r.text.c_str());
        QCOMPARE(int(r.images.size()), 1);
        QCOMPARE(int(ses.revisions().all().size()), 2);   // nothing applied
        r = run(ses, "edit", add + "\nconfirm_retry(\"Main\", \"A\");");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).contains("flag: retry: Main uses candidate A"), r.text.c_str());
        QCOMPARE(ses.revisions().current().project->resolvedFor("Main").values.at("s.p.y"), -5.0);
        // Nothing valid among the branches: said so, exhaustively.
        r = run(ses, "edit", "add_check(\"Main\", \"p_far\", \"s.p.y > 100mm\", \"Impossible\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("no valid alternative exists among these branches"), r.text.c_str());
    }

    // [START-6, START-7] A query that vanishes: the retry flips the constraint that placed the hole.
    void retryAfterVanishedQuery() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "retry_hole.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        const QString add = "declare_query(\"Main\", faces(\"bore_wall\", {feature: \"drill_hole\"}), \"Wall of the hole\");";
        r = run(ses, "edit", add);
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("`bore_wall` expects exactly 1 face but finds 0: it vanished") &&
                     txt(r).contains("A: flips `bore_offset`"),
                 r.text.c_str());
        r = run(ses, "edit", add + "\nconfirm_retry(\"Main\", \"A\");");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "query", "return list_anchors(\"Main\")[0].found;");
        QCOMPARE(txt(r), QString("1"));
    }

    // [START-9, START-10] The bound is a count: with 7 independent branches and an impossible
    // check, the search stops after 64 combinations and says what it covered.
    void retryBudget() {
        script::Session ses(Project::newProject(""), {});
        QString s = "create_sketch(\"Main\", \"s\", \"origin.xy\");\n"
                    "add_sketch_entity(\"Main\", \"s\", line(\"base\", {from: [0, 0], to: [10, 0]}));\n"
                    "add_constraint(\"Main\", sketch(\"s\", coincident(\"base.start\", \"origin\")));\n"
                    "add_constraint(\"Main\", sketch(\"s\", horizontal(\"base\")));\n"
                    "add_constraint(\"Main\", sketch(\"s\", equation(\"base.length = 10mm\")));\n"
                    "for (let i = 1; i <= 7; ++i) {\n"
                    "  add_sketch_entity(\"Main\", \"s\", point(\"p\" + i, {at: [i, 2]}));\n"
                    "  add_constraint(\"Main\", sketch(\"s\", equation(\"p\" + i + \".x = \" + i + \"mm\")));\n"
                    "  add_constraint(\"Main\", sketch(\"s\", distance(\"p\" + i, \"base\", 2)), {name: \"p\" + i + \"_side\", branch: \"positive\"});\n"
                    "}";
        auto r = run(ses, "edit", s);
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "edit", "add_check(\"Main\", \"impossible\", \"s.p1.y + s.p2.y + s.p3.y + s.p4.y + s.p5.y + s.p6.y + s.p7.y > 100mm\", \"Cannot hold\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("searched all triple and smaller flips of 7 constraints (`p1_side`, `p2_side`") &&
                     txt(r).contains("64 combinations, not exhaustive: no valid alternative found"),
                 r.text.c_str());
        // Deterministic: the same reply again.
        auto again = run(ses, "edit", "add_check(\"Main\", \"impossible\", \"s.p1.y + s.p2.y + s.p3.y + s.p4.y + s.p5.y + s.p6.y + s.p7.y > 100mm\", \"Cannot hold\");");
        QCOMPARE(txt(again), txt(r));
    }

    // [START-7] A constraint inside an instance takes part, flipped in the parent's solve.
    void retryInsideInstance() {
        script::Session ses(Project::newProject(""), {});
        QString arm = scriptFile("retry_side.edit.js").replace("const C = \"Main\";", "const C = \"lab::Arm\";\ncreate_component(C, \"Arm\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});")
                          .replace("return list_anchors(C);", "");
        auto r = run(ses, "edit", arm +
                                      "declare_dimension(C, \"p_height\", \"mm\", 0, \"Height of p\");\n"
                                      "add_constraint(C, equation(\"p_height = s.p.y\"));\n"
                                      "expose_dimension(C, \"p_height\");\n"
                                      "expose_anchor(C, \"origin\", {as: \"base_frame\"});\n"
                                      "add_instance(\"Main\", \"arm\", C, {doc: \"The arm\"});\n"
                                      "add_constraint(\"Main\", mate_fixed(\"arm.base_frame\", \"origin\"));");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "edit", "add_check(\"Main\", \"below\", \"arm.p_height < 0mm\", \"Below\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("A: flips `arm/p_off_base`"), r.text.c_str());
    }

    // [FT-1, FT-7, FT-8] Tapered extrude (with holes, symmetric), loft (from a point, round to rectangle), bevel.
    void taperLoftBevel() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "taper_loft_bevel.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        auto frustum = [](double a1, double a2, double h) { return h / 3 * (a1 + a2 + std::sqrt(a1 * a2)); };
        const double t10 = std::tan(10 * std::numbers::pi / 180), t5 = std::tan(5 * std::numbers::pi / 180),
                     t30 = std::tan(30 * std::numbers::pi / 180);
        std::string probs;
        double top = 20 - 2 * 10 * t10;
        QVERIFY2(std::fabs(builtVolume(ses, "lab::Frustum", &probs) - frustum(400, top * top, 10)) < 1e-3, probs.c_str());
        // Ring: each half is a cone frustum minus a widening bore.
        double ro = 10 - 3 * t5, ri = 4 + 3 * t5, pi = std::numbers::pi;
        double ring = 2 * (pi * 3 / 3 * (100 + ro * ro + 10 * ro) - pi * 3 / 3 * (16 + ri * ri + 4 * ri));
        QVERIFY2(std::fabs(builtVolume(ses, "lab::Ring", &probs) - ring) < 1e-3, probs.c_str());
        QVERIFY2(std::fabs(builtVolume(ses, "lab::View", &probs) - 40 * 30 * 60 / 3.0) < 1e-3, probs.c_str());
        double nozzle = builtVolume(ses, "lab::Nozzle", &probs);
        QVERIFY2(nozzle > 64 * 20 && nozzle < pi * 64 * 20, probs.c_str());
        double b = 5 * t30;
        const double plate = 5.0 / 6 * (800 + (40 - 2 * b) * (20 - 2 * b) + 4 * (40 - b) * (20 - b));   // prismatoid
        QVERIFY2(std::fabs(builtVolume(ses, "lab::Plate", &probs) - plate) < 1e-3, probs.c_str());
        // Labels: tapered sides keep their entities; the loft's sides come from its first outline section.
        QString labels = txt(run(ses, "query", scriptFile("labels_list.query.js").replace("__COMPONENT__", "\"lab::Frustum\"")));
        QCOMPARE(labels, QString("solid: frustum:end, frustum:outline.bottom:side, frustum:outline.left:side, "
                                 "frustum:outline.right:side, frustum:outline.top:side, frustum:start"));
        labels = txt(run(ses, "query", scriptFile("labels_list.query.js").replace("__COMPONENT__", "\"lab::View\"")));
        QVERIFY2(labels.contains("cone:frame.bottom:side") && labels.contains("cone:end") && !labels.contains("cone:start"),
                 labels.toUtf8().constData());
        labels = txt(run(ses, "query", scriptFile("labels_list.query.js").replace("__COMPONENT__", "\"lab::Plate\"")));
        QCOMPARE(labels, QString("solid: plate:end, plate:outline.bottom:side, plate:outline.left:side, "
                                 "plate:outline.right:side, plate:outline.top:side, plate:start"));
        // The file keeps all of it.
        QString xml = QString::fromStdString(io::componentToXml(*ses.revisions().current().project->component("lab::View")));
        QVERIFY2(xml.contains("<section point=\"origin\"/>") && xml.contains("<section sketch=\"far\"/>") && xml.contains("ruled=\"true\""),
                 xml.toUtf8().constData());

        // Too steep: the frustum's faces would meet before 10 mm.
        r = run(ses, "edit", "remove_member(\"lab::Frustum\", \"feature\", \"frustum\");\n"
                             "add_feature(\"lab::Frustum\", extrude(\"frustum\", {sketch: \"base\", distance: 10, taper: 50, layer: \"solid\"}));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("the taper of 50deg could not be built"), r.text.c_str());
        // A bevel hinged on a face parallel to the one it slopes.
        r = run(ses, "edit", "declare_query(\"lab::Plate\", faces(\"plate_bottom\", {feature: \"plate\", role: \"start\"}), \"Bottom\");\n"
                             "add_feature(\"lab::Plate\", bevel(\"bad\", {faces: \"plate_bottom\", hinge: \"plate_top\", angle: 10, layer: \"solid\"}));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("parallel to the hinge plane"), r.text.c_str());
        // A point in the middle of a loft.
        r = run(ses, "edit", "add_feature(\"lab::View\", loft(\"bad\", {sections: [\"far\", {point: \"origin\"}, \"far\"], layer: \"view\"}));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("a point may only be the first or the last section"), r.text.c_str());
    }

    // [FT-4, LBL-5, LBL-6] Chamfer and fillet: labels of the new faces, survival of the others, strict counts.
    void filletAndChamfer() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "rounding.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QString labels = txt(run(ses, "query", scriptFile("labels_list.query.js").replace("__COMPONENT__", "\"Main\"")));
        QCOMPARE(labels, QString("solid: block:end, block:outline.bottom:side, block:outline.left:side, block:outline.right:side, "
                                 "block:outline.top:side, block:start, "
                                 "corner_bevel:[block:outline.bottom:side | block:outline.left:side]:chamfer, "
                                 "top_round:[block:end | block:outline.bottom:side]:fillet, "
                                 "top_round:[block:end | block:outline.left:side]:fillet, "
                                 "top_round:[block:end | block:outline.right:side]:fillet, "
                                 "top_round:[block:end | block:outline.top:side]:fillet, "
                                 "top_round:[block:end | corner_bevel:[block:outline.bottom:side | block:outline.left:side]:chamfer]:fillet"));
        // [QRY-11] The rim the fillet rounded is highlighted as found at the fillet's step, not as 0 edges.
        r = run(ses, "query", "var v = render_view(\"Main\", {highlight: [{query: \"top_rim\", colour: \"#E07000\"}]});\n"
                              "return JSON.stringify(v.highlights);");
        QVERIFY2(txt(r).contains("\"found\":5") && txt(r).contains("\"at_step\":\"top_round\""), r.text.c_str());
        // A radius too large is a design error, named with the neighbouring edge.
        r = run(ses, "edit", "remove_member(\"Main\", \"feature\", \"top_round\");\n"
                             "add_feature(\"Main\", fillet(\"top_round\", {edges: \"top_rim\", radius: 12, layer: \"solid\"}));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("the fillet of 12 mm could not be built on 5 edges") && txt(r).contains("likely a design error"),
                 r.text.c_str());
        // The rim query is evaluated just before the fillet: a strict count catches the chamfer's extra edge.
        r = run(ses, "edit", "remove_member(\"Main\", \"feature\", \"top_round\");\n"
                             "remove_member(\"Main\", \"anchor\", \"top_rim\");\n"
                             "declare_query(\"Main\", edges(\"top_rim\", {of: \"block_top\"}, {count: 4}), \"Top edges\");\n"
                             "add_feature(\"Main\", fillet(\"top_round\", {edges: \"top_rim\", radius: 3, layer: \"solid\"}));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("`top_rim` expects exactly 4 edges but finds 5") && txt(r).contains("as built by the features before `top_round`"),
                 r.text.c_str());
    }

    // [FT-2, FT-3, LBL-6] Sweep and revolve about an axis anchor: labels; the profile checks.
    void sweepAndRevolveAboutAnchor() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "sweep_handle.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QString labels = txt(run(ses, "query", scriptFile("labels_list.query.js").replace("__COMPONENT__", "\"Main\"")));
        QCOMPARE(labels, QString("solid: handle:end, handle:rod:side, handle:rod:side, handle:rod:side, handle:start"));
        r = run(ses, "edit", "create_component(\"lab::Ring\", \"Half ring\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                             "declare_layer(\"lab::Ring\", \"solid\", \"material\", \"materials::PLA\", \"Body\");\n"
                             "declare_anchor(\"lab::Ring\", \"spindle_axis\", \"axis\", \"axis_through(translate(origin, 20mm, 0mm, 0mm), origin.z)\", \"Spindle\");\n"
                             "create_sketch(\"lab::Ring\", \"sec\", \"origin.xz\");\n"
                             "add_sketch_entity(\"lab::Ring\", \"sec\", rectangle(\"ring_rect\", {width: 4, height: 6, corner: [2, 0]}));\n"
                             "add_feature(\"lab::Ring\", revolve(\"ring\", {sketch: \"sec\", axis: \"spindle_axis\", angle: 180, layer: \"solid\"}));\n"
                             "return get_bounding_box(\"lab::Ring\").min.concat(get_bounding_box(\"lab::Ring\").max).join(\",\");");
        QVERIFY2(txt(r).startsWith("2,-18,0,38,0,6"), r.text.c_str());
        labels = txt(run(ses, "query", scriptFile("labels_list.query.js").replace("__COMPONENT__", "\"lab::Ring\"")));
        QCOMPARE(labels, QString("solid: ring:end, ring:ring_rect.bottom:side, ring:ring_rect.left:side, ring:ring_rect.right:side, "
                                 "ring:ring_rect.top:side, ring:start"));
        // A profile across its axis is named, with the axis in world terms.
        r = run(ses, "edit", "create_sketch(\"lab::Ring\", \"bad\", \"origin.xz\");\n"
                             "add_sketch_entity(\"lab::Ring\", \"bad\", rectangle(\"r\", {width: 10, height: 6, centre: [0, 0]}));\n"
                             "add_feature(\"lab::Ring\", revolve(\"spun\", {sketch: \"bad\", axis: \"y_axis\", layer: \"solid\"}));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("the profile crosses the revolve axis: it reaches 5 mm on one side and 5 mm on the other "
                                 "(the axis `y_axis` is the world line through (0, 0, 0) along +Z)"),
                 r.text.c_str());
        // Overlapping loops are named.
        r = run(ses, "edit", "create_sketch(\"lab::Ring\", \"two\", \"origin.xy\");\n"
                             "add_sketch_entity(\"lab::Ring\", \"two\", circle(\"a_disc\", {radius: 5, centre: [0, 40]}));\n"
                             "add_sketch_entity(\"lab::Ring\", \"two\", circle(\"b_disc\", {radius: 5, centre: [6, 40]}));\n"
                             "add_feature(\"lab::Ring\", extrude(\"pair\", {sketch: \"two\", profile: [\"a_disc\", \"b_disc\"], distance: 3, layer: \"solid\"}));");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("the loops through `a_disc` and `b_disc` overlap"), r.text.c_str());
    }

    // DESIGN_DOC 17.4 step 2: the snap-fit enclosure (fillets, many features, labels, referential integrity).
    void snapFitEnclosure() {
        script::Session ses(Project::newProject(""), {});
        for (const char* f : {"enclosure_base.edit.js", "enclosure_lid.edit.js", "enclosure_assembly.edit.js"}) {
            auto r = runFile(ses, "edit", f);
            QVERIFY2(!r.isError, (std::string(f) + ": " + r.text).c_str());
            QVERIFY2(txt(r).contains("\"design_dof\": 0") && txt(r).contains("\"problems\": [\n    ]"), (std::string(f) + ": " + r.text).c_str());
        }
        auto r = run(ses, "query", "return list_anchors(\"enclosure::Enclosure\").filter(a => a.type == \"faces\").map(a => a.name + \":\" + a.found).join(\",\");");
        QCOMPARE(txt(r), QString("base_pilot_walls:4,lid_hole_walls:4"));
        // [REF-5, REF-6] Removing a clearance hole from the lid breaks the assembly, which is named.
        r = run(ses, "edit", "remove_member(\"enclosure::Lid\", \"feature\", \"clearance_holes\");\n"
                             "add_feature(\"enclosure::Lid\", extrude(\"clearance_holes\", {sketch: \"clearance_sketch\", "
                             "profile: [\"hole_front_left\", \"hole_front_right\", \"hole_back_right\"], extent: \"through\", symmetric: true, layer: \"clearance\"}), {before: \"drill_clearance\"});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("this edit breaks enclosure::Enclosure") && txt(r).contains("`lid_hole_walls` expects exactly 4 faces but finds 3"),
                 r.text.c_str());
        // [CD-1] A hook taller than its window collides with the base's wall.
        r = run(ses, "edit", "remove_member(\"enclosure::Lid\", \"constraint\", \"fix_hook_height\");\n"
                             "add_constraint(\"enclosure::Lid\", equation(\"hook_height = 3.4mm\"), {name: \"fix_hook_height\"});");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "query", "return check_design(\"enclosure::Enclosure\").problems.filter(p => p.code == \"interference\").map(p => p.members.join(\" x \")).join(\"; \");");
        QCOMPARE(txt(r), QString("base/shell x lid/plate"));
    }

    // [BLD-1] Features and modifiers in one build order.
    void fixingDimensions() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "fixing_dimensions.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).startsWith("0"), r.text.c_str());
        // A defined dimension is not an unknown: it is not among the resolved values.
        r = run(ses, "query", "return JSON.stringify(get_resolved_values(\"Main\").values);");
        QVERIFY2(!txt(r).contains("inner_width"), r.text.c_str());
        r = run(ses, "edit", "add_constraint(\"Main\", equation(\"inner_width = 70mm\"));");
        QVERIFY2(r.isError, r.text.c_str());
        // A misspelt option key is rejected with the keys the signature lists.
        r = run(ses, "edit", "move_instance(\"Main\", \"peg\", {position: [0, 0, 10]});");
        QVERIFY2(r.isError && txt(r).contains("has no key `position`") && txt(r).contains("translate"), r.text.c_str());
        // Equations are named after what they set; {replace: true} changes the value in one call.
        r = run(ses, "edit", "add_constraint(\"Main\", equation(\"wall = 2.4mm\"), {name: \"eq_wall\", replace: true});\n"
                             "return get_outline(\"Main\").constraints.map(c => c.name + \" \" + c.value).join(\";\");");
        QVERIFY2(!r.isError && txt(r).contains("eq_wall wall = 2.4mm") && !txt(r).contains("wall = 2mm"), r.text.c_str());
        r = run(ses, "edit", "add_constraint(\"Main\", equation(\"wall = 2mm\"), {name: \"eq_wall\", replace: true});");
        QVERIFY2(!r.isError, r.text.c_str());
        // A tolerant equality is one check.
        r = run(ses, "edit", "add_check(\"Main\", \"inner_matches\", \"abs(inner_width - 76mm) < 0.01mm\", \"Inner width as drawn\");");
        QVERIFY2(!r.isError, r.text.c_str());
    }

    // [GM-*, JX-3] A joint a child declares itself (path "h.shaft", no slash) is seen from the parent by the child's
    // exposed name, with the exposure's narrowed range: get_mechanism (the window's sliders) and list_poses alike.
    void childOwnJointSeenByExposedName() {
        script::Session ses(Project::newProject(""), {});
        auto r = run(ses, "edit",
                     "create_component(\"Leaf\", \"A plate. Origin at its pivot.\", {supply_method: \"none\"});\n"
                     "declare_anchor(\"Leaf\", \"pivot_frame\", \"frame\", \"origin\", \"The pivot, Z along the axis\");\n"
                     "expose_anchor(\"Leaf\", \"pivot_frame\");\n"
                     "create_component(\"Hinge\", \"Two leaves on one joint of its own.\", {supply_method: \"none\"});\n"
                     "add_instance(\"Hinge\", \"a\", \"Leaf\", {doc: \"Fixed leaf\"});\n"
                     "add_instance(\"Hinge\", \"b\", \"Leaf\", {doc: \"Moving leaf\"});\n"
                     "add_constraint(\"Hinge\", mate_fixed(\"a.pivot_frame\", \"origin\"));\n"
                     "add_joint(\"Hinge\", \"shaft\", \"revolute\", \"a.pivot_frame\", \"b.pivot_frame\", {range: [-90, 90], doc: \"The hinge\"});\n"
                     "expose_joint(\"Hinge\", \"shaft\", {as: \"swing\", remap: \"swing = -shaft\", range: [-20, 30]});\n"
                     "expose_anchor(\"Hinge\", \"a.pivot_frame\", {as: \"base_frame\"});\n"
                     "define_pose(\"Hinge\", \"home\", {swing: 0}, \"Closed\");\n"
                     "create_component(\"Rig\", \"A hinge on the origin.\", {supply_method: \"none\"});\n"
                     "add_instance(\"Rig\", \"h\", \"Hinge\", {doc: \"The hinge\"});\n"
                     "add_constraint(\"Rig\", mate_fixed(\"h.base_frame\", \"origin\"));\n"
                     "define_pose(\"Rig\", \"home\", {h: {swing: 0}}, \"Closed\");\n"
                     "define_pose(\"Rig\", \"open\", {h: {swing: 25}}, \"Open\");\n"
                     "return 1;");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "query", "var v = get_mechanism(\"Rig\").joints[0].variables[0];\n"
                              "return JSON.stringify([v.name, v.path, v.range]);");
        QCOMPARE(txt(r), QString("[\"h.swing\",\"h.shaft\",[-20,30]]"));
        r = run(ses, "query", "return JSON.stringify(list_poses(\"Rig\").filter(p => p.name == \"open\").map(p => p.values));");
        QCOMPARE(txt(r), QString("[{\"h.swing\":25}]"));
    }

    // Milestone 5 reference model: DESIGN_DOC 16.4.
    void panTiltHead() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "pan_tilt.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        // [GM-*] Three links, two joints, in the design document's form.
        QVERIFY2(txt(r).contains("L0 (fixed to origin): base/plate pan_servo/body/case") &&
                     txt(r).contains("L1: pan_bracket/bracket pan_servo/horn/horn tilt_servo/body/case") &&
                     txt(r).contains("L2: cradle/cradle cradle/field_of_view tilt_servo/horn/horn") &&
                     txt(r).contains("pan (pan_servo.shaft) revolute, motor, L0-L1, axis +Z"),
                 r.text.c_str());
        QVERIFY2(txt(r).contains("pantilt::PanTiltHead: design DOF 0, joint DOF 2"), r.text.c_str());
        const char* H = "\"pantilt::PanTiltHead\"";
        r = run(ses, "query", QString("var m = get_mechanism(%1); return [m.links.length, m.joints.length, m.mechanism_dof, m.drivers.join(\",\")].join(\" \");").arg(H));
        QCOMPARE(txt(r), QString("3 2 2 pan,tilt"));
        // [JX-2] The remap: tilt 0 is shaft 90; list_poses reports by exposed name.
        r = run(ses, "query", QString("return JSON.stringify(list_poses(%1).map(p => [p.name, p.values]));").arg(H));
        QCOMPARE(txt(r), QString("[[\"home\",{\"pan\":0,\"tilt\":0}],[\"look_left_up\",{\"pan\":60,\"tilt\":40}],"
                                 "[\"pan_servo.home\",{\"pan\":0,\"tilt\":0}],[\"tilt_servo.home\",{\"pan\":0,\"tilt\":0}]]"));
        // [CM-2] Grid: the field of view is blocked when the camera tilts down; clear above.
        r = run(ses, "query", QString("var m = check_motion(%1, {grid: {pan: 5, tilt: 8}}); return JSON.stringify(m.effective_ranges);").arg(H));
        QCOMPARE(txt(r), QString("{\"pan\":[-90,90],\"tilt\":[-20,60]}"));
        // Path: per segment, order matters.
        r = run(ses, "query", QString("return JSON.stringify(check_motion(%1, {path: [\"home\", \"look_left_up\", {tilt: -80}], steps: 4}).segments.map(s => s.clear));").arg(H));
        QCOMPARE(txt(r), QString("[true,false]"));
        // [IK-*] Back from a measured point to the joint values, least travel first.
        r = run(ses, "query", QString("var t = measure(%1, \"origin\", \"frame_at(cradle.lens_point, origin)\", {pose: \"look_left_up\"}).transform.translation;\n"
                                      "var s = solve_pose(%1, {goals: [\"cradle.lens_point = (\" + t.map(v => v + \"mm\").join(\", \") + \")\"], free: [\"pan\", \"tilt\"]});\n"
                                      "return JSON.stringify([s.reached, s.values, s.near_singular]);").arg(H));
        QCOMPARE(txt(r), QString("[true,{\"pan\":60,\"tilt\":40},false]"));
        // [POSE-6] Out of range; [JX-3] no widening; [JNT-6] a joint inside one link.
        r = run(ses, "edit", QString("define_pose(%1, \"too_far\", {tilt: 70}, \"Beyond the range\");").arg(H));
        QVERIFY2(r.isError && txt(r).contains("outside its range"), r.text.c_str());
        r = run(ses, "edit", QString("expose_joint(%1, \"pan_servo.shaft\", {as: \"pan_wide\", remap: \"pan_wide = shaft - 90deg\", range: [-100, 90]});").arg(H));
        QVERIFY2(r.isError && txt(r).contains("only narrow"), r.text.c_str());
        r = run(ses, "edit", QString("add_joint(%1, \"bad\", \"revolute\", \"base.bottom_frame\", \"pan_servo.mount_frame\", {range: [0, 10], doc: \"Base to servo body\"});").arg(H));
        QVERIFY2(r.isError && txt(r).contains("already rigidly connected"), r.text.c_str());
        // [JNT-10] Joints and poses are saved; joint values are not stored as resolved values.
        auto files = io::projectFiles(*ses.revisions().current().project);
        std::string servo = files["pantilt/Servo.component.xml"];
        QVERIFY2(servo.find("<joint name=\"shaft\" type=\"revolute\"") != std::string::npos && servo.find("<pose name=\"home\"") != std::string::npos,
                 servo.c_str());
        QVERIFY(files["pantilt/PanTiltHead.component.xml"].find("remap=\"tilt = -(shaft - 90deg)\"") != std::string::npos);
        for (auto& [f, text] : files)
            if (f.find(".resolved.xml") != std::string::npos) QVERIFY2(text.find("shaft") == std::string::npos, f.c_str());
        // Round trip of the articulated Components.
        for (auto f : {"pantilt/Servo.component.xml", "pantilt/PanTiltHead.component.xml"}) {
            std::vector<Problem> problems;
            auto c = io::componentFromXml(files[f], f, problems);
            QVERIFY2(c && problems.empty(), f);
            c->qualifiedName = std::string(f).find("Servo") != std::string::npos ? "pantilt::Servo" : "pantilt::PanTiltHead";
            QCOMPARE(QString::fromStdString(io::componentToXml(*c)), QString::fromStdString(files[f]));
        }
        // [JX-3] From a parent, random samples stay inside the head's narrowed ranges and are named as the
        // parent sees them (head.pan, head.tilt), not by the servo's inner shaft.
        r = run(ses, "edit", "expose_anchor(\"pantilt::PanTiltHead\", \"origin\", {as: \"base_frame\"});\n"
                             "create_component(\"Rig\", \"Test rig carrying the head\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                             "add_instance(\"Rig\", \"head\", \"pantilt::PanTiltHead\", {doc: \"The head\"});\n"
                             "add_constraint(\"Rig\", mate_fixed(\"head.base_frame\", \"origin\"));");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "query", "var m = check_motion(\"Rig\", {random: 20, seed: 2});\n"
                              "return JSON.stringify(m.sampled_ranges) + \" | \" + JSON.stringify(m.problems.map(p => p.at));");
        QVERIFY2(txt(r).startsWith("{\"head.pan\":[-90,90],\"head.tilt\":[-80,60]}"), r.text.c_str());
        QVERIFY2(!txt(r).contains("shaft"), r.text.c_str());
        // [POSE-7] The head's poses are usable in the rig as "head.pose"; a bare name points there.
        r = run(ses, "query", "return list_poses(\"Rig\").map(p => p.name + \"=\" + JSON.stringify(p.values)).join(\" \");");
        QVERIFY2(txt(r).contains("head.look_left_up={\"head.pan\":60,\"head.tilt\":40}") && txt(r).contains("head.home="),
                 r.text.c_str());
        r = run(ses, "query", "return check_motion(\"Rig\", {path: [\"head.home\", \"head.look_left_up\"], steps: 2}).clear;");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "query", "return check_motion(\"Rig\", {path: [\"home\", \"look_left_up\"]});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("`Rig` has no pose `look_left_up`; poses of instances are named by the instance: `head.look_left_up`"),
                 r.text.c_str());
        r = run(ses, "edit", "define_pose(\"Rig\", \"home\", {head: \"home\"}, \"Head at home\");\n"
                             "add_instance(\"Rig\", \"spare\", \"pantilt::PanTiltHead\", {pose: \"look_left_upp\", doc: \"Spare\"});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("did you mean `look_left_up`"), r.text.c_str());
        // [SBX-8] A long motion check stops at the time limit, within one sample of it.
        {
            const int saved = ses.limits().timeoutMs;
            ses.limits().timeoutMs = 1500;
            QElapsedTimer clock;
            clock.start();
            r = run(ses, "query", "return check_motion(\"Rig\", {random: 3000, seed: 1}).clear;");
            ses.limits().timeoutMs = saved;
            QVERIFY(r.isError);
            QVERIFY2(txt(r).contains("exceeded the time limit"), r.text.c_str());
            QVERIFY2(clock.elapsed() < 6000, QByteArray::number(clock.elapsed()).constData());
        }
        // [DIAG-4] An instance with no mate: one group, in words.
        r = run(ses, "edit", "add_instance(\"Rig\", \"spare\", \"pantilt::PanTiltHead\", {doc: \"A loose spare head\"});");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "query", "return get_dof_report(\"Rig\").free.join(\"; \");");
        QVERIFY2(txt(r).contains("`spare` is not placed: free to move and rotate (6 DOF)") && !txt(r).contains("slide"),
                 r.text.c_str());
        r = run(ses, "edit", "remove_member(\"Rig\", \"dimension\", \"spare\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("`spare` is a instance") || txt(r).contains("`spare` is an instance"), r.text.c_str());
        QVERIFY2(txt(r).contains("remove_member(\"Rig\", \"instance\", \"spare\")"), r.text.c_str());
        r = run(ses, "edit", "remove_member(\"Rig\", \"instance\", \"spare\");");
        QVERIFY2(!r.isError, r.text.c_str());
        // A grid count of 1 holds the joint at home: 5 samples, not 5 x 2.
        r = run(ses, "query", "var m = check_motion(\"Rig\", {grid: {\"head.pan\": 5, \"head.tilt\": 1}});\n"
                              "return m.not_checked.split(\" \")[2];");
        QVERIFY2(txt(r) == "5", r.text.c_str());
        // [Q-8] show_pose: combined instance poses in one call; ranges enforced unless allowed; query only.
        r = run(ses, "query", "var s = show_pose(\"Rig\", {head: \"look_left_up\"}, {note: \"Look here\"});\n"
                              "return JSON.stringify([s.shown, s.values]);");
        QVERIFY2(txt(r) == "[false,{\"head.pan\":60,\"head.tilt\":40}]", r.text.c_str());
        r = run(ses, "query", "return show_pose(\"Rig\", {\"head.tilt\": 75});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("is outside its range"), r.text.c_str());
        r = run(ses, "query", "return JSON.stringify(show_pose(\"Rig\", {\"head.tilt\": 75}, {allow_out_of_range: true}));");
        QVERIFY2(!r.isError && txt(r).contains("\"head.tilt\":75") && txt(r).contains("out_of_range"), r.text.c_str());
        r = run(ses, "edit", "show_pose(\"Rig\", \"home\");");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("show_pose works in query scripts only"), r.text.c_str());
        r = run(ses, "query", "attach(render_view(\"Rig\", {pose: {head: \"look_left_up\"}}), \"combined\"); return 1;");
        QVERIFY2(!r.isError, r.text.c_str());
        // Docs and notes of a joint can be corrected.
        r = run(ses, "edit", "set_doc(\"pantilt::PanTiltHead.pan_servo\", \"Pan servo, shaft vertical, under the bracket\");\n"
                             "add_note(\"pantilt::Servo.shaft\", \"old note\");\n"
                             "set_notes(\"pantilt::Servo.shaft\", [\"Zero is mid travel\"]);");
        QVERIFY2(!r.isError, r.text.c_str());
        QString comp = QString::fromStdString(io::componentToXml(*ses.revisions().current().project->component("pantilt::Servo")));
        QVERIFY2(comp.contains("Zero is mid travel") && !comp.contains("old note"), comp.toUtf8().constData());
    }

    // [EXM-1..6] Mesh export: a direct tool. STL one file per part; OBJ one file, named objects, materials.
    void meshExport() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "pan_tilt.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QTemporaryDir dir;
        QString obj = dir.filePath("head.obj"), stl = dir.filePath("out/head.stl");
        r = ses.call("export_mesh", {{"component", "pantilt::PanTiltHead"}, {"file", obj}, {"pose", "look_left_up"}});
        QVERIFY2(!r.isError && txt(r).contains("at pose `look_left_up`") && !txt(r).contains("warning"), r.text.c_str());
        QFile f(obj), m(dir.filePath("head.mtl"));
        QVERIFY(f.open(QIODevice::ReadOnly) && m.open(QIODevice::ReadOnly));
        QString o = f.readAll(), mtl = m.readAll();
        QVERIFY2(o.contains("mtllib head.mtl") && o.contains("\no base/plate\n") && o.contains("usemtl ") &&
                     !o.contains("field_of_view"),   // a keep-out: construction, left out
                 qPrintable(o.left(400)));
        QVERIFY2(mtl.contains("newmtl ") && mtl.contains("\nKd "), qPrintable(mtl));
        // STL: a file per part, binary, 50 bytes per triangle after the 84-byte header.
        r = ses.call("export_mesh", {{"component", "pantilt::PanTiltHead"}, {"file", stl}, {"tolerance", 0.2}});
        QVERIFY2(!r.isError && txt(r).contains("at pose home"), r.text.c_str());
        auto stlFiles = QDir(dir.filePath("out")).entryList({"head_*.stl"});
        QVERIFY2(stlFiles.contains("head_base_plate.stl") && stlFiles.size() >= 5, qPrintable(stlFiles.join(",")));
        QFile s(dir.filePath("out/head_base_plate.stl"));
        QVERIFY(s.open(QIODevice::ReadOnly));
        QByteArray d = s.readAll();
        uint32_t n = 0;
        std::memcpy(&n, d.constData() + 80, 4);
        QVERIFY(n > 0 && d.size() == 84 + 50 * qsizetype(n));
        // Errors: a wrong extension, an unknown pose; nothing written.
        r = ses.call("export_mesh", {{"component", "pantilt::PanTiltHead"}, {"file", dir.filePath("x.step")}});
        QVERIFY2(r.isError && txt(r).contains(".stl, .obj or .html"), r.text.c_str());
        r = ses.call("export_mesh", {{"component", "pantilt::PanTiltHead"}, {"file", obj}, {"pose", "nope"}});
        QVERIFY2(r.isError && txt(r).contains("no pose"), r.text.c_str());
        // [EXM-2] Not fully constrained: written, with a warning naming the free DOF.
        r = ses.call("edit", {{"script", "create_component(\"Loose\", \"A head not placed yet\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
                                         "add_instance(\"Loose\", \"head\", \"pantilt::PanTiltHead\", {doc: \"Head\"});\n"
                                         "return 1;"}});
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("export_mesh", {{"component", "Loose"}, {"file", dir.filePath("loose.obj")}});
        QVERIFY2(!r.isError && txt(r).contains("warning: `Loose` is not fully constrained (6 design DOF)") &&
                     txt(r).contains("not placed"),
                 r.text.c_str());
    }


    // [SDF-*] Gazebo export: refused while a mass is unknown; then model.config, model.sdf, meshes/ and _example/demo.world,
    // the joints moving the parts as the solver does (exposed names, signs and ranges), and `gz sdf -k` when Gazebo is here.
    void sdfExport() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "pan_tilt.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QTemporaryDir tmp;
        const QString dir = tmp.filePath("pan_tilt_head");
        r = ses.call("export_mesh", {{"component", "pantilt::PanTiltHead"}, {"file", dir}, {"format", "sdf"}});
        QVERIFY2(r.isError && txt(r).contains("mass is not known") && txt(r).contains("set_mass"), r.text.c_str());
        QVERIFY(!QFileInfo::exists(dir + "/model.sdf"));
        r = ses.call("export_mesh", {{"component", "pantilt::PanTiltHead"}, {"file", tmp.filePath("bad name")}, {"format", "sdf"}});
        QVERIFY2(r.isError && txt(r).contains("no spaces"), r.text.c_str());
        r = run(ses, "edit", "for (const c of [\"ServoCase\", \"ServoHorn\", \"Base\", \"PanBracket\", \"TiltCradle\"])\n"
                             "  set_supply_method(\"pantilt::\" + c, \"manufactured\", \"cnc\");\n"
                             "set_mass(\"pantilt::ServoCase\", 9); set_mass(\"pantilt::ServoHorn\", 1); set_mass(\"pantilt::Base\", 20);\n"
                             "set_mass(\"pantilt::PanBracket\", 6); set_mass(\"pantilt::TiltCradle\", 5);");
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("export_mesh", {{"component", "pantilt::PanTiltHead"}, {"file", dir}, {"format", "sdf"}, {"tolerance", 0.5}});
        QVERIFY2(!r.isError && txt(r).contains("as the Gazebo model `pan_tilt_head`") && txt(r).contains("2 joints") &&
                     txt(r).contains("motor joints without a torque") && txt(r).contains("pan tilt"),
                 r.text.c_str());
        // [JNT-11] The servo's torque: saved with the joint, the joints' effort and their controllers' limit.
        r = run(ses, "edit", "set_joint_motor(\"pantilt::Servo\", \"shaft\", {torque: 0.2});");
        QVERIFY2(!r.isError, r.text.c_str());
        r = run(ses, "edit", "set_joint_motor(\"pantilt::Servo\", \"shaft\", {torque: -1});");
        QVERIFY2(r.isError && txt(r).contains("above 0"), r.text.c_str());
        QVERIFY(QString::fromStdString(io::componentToXml(*ses.revisions().current().project->component("pantilt::Servo"))).contains("torque=\"0.2\""));
        r = ses.call("export_mesh", {{"component", "pantilt::PanTiltHead"}, {"file", dir}, {"format", "sdf"}, {"tolerance", 0.5}});
        QVERIFY2(!r.isError && !txt(r).contains("without a torque"), r.text.c_str());
        for (const char* f : {"model.config", "model.sdf", "_example/demo.world"}) QVERIFY2(QFileInfo::exists(dir + "/" + f), f);
        QVERIFY(!QDir(dir + "/meshes").entryList({"*.stl"}).isEmpty());
        QFile cf(dir + "/model.config"), wf(dir + "/_example/demo.world");
        QVERIFY(cf.open(QIODevice::ReadOnly) && wf.open(QIODevice::ReadOnly));
        QVERIFY(QString(cf.readAll()).contains("<name>pan_tilt_head</name>"));
        QVERIFY(QString(wf.readAll()).contains("<uri>model://pan_tilt_head</uri>"));

        // Read the links' poses and the joints back.
        QFile sf(dir + "/model.sdf");
        QVERIFY(sf.open(QIODevice::ReadOnly));
        struct J {
            QString type, parent, child;
            Eigen::Vector3d axis;
            double lo = 0, hi = 0;
        };
        std::map<QString, Eigen::Vector3d> linkAt;
        std::map<QString, J> joints;
        double kg = 0;
        QXmlStreamReader x(&sf);
        QString link, joint;
        auto nums = [](const QString& s) {
            std::vector<double> v;
            for (auto& p : s.split(' ', Qt::SkipEmptyParts)) v.push_back(p.toDouble());
            return v;
        };
        while (!x.atEnd()) {
            if (!x.readNextStartElement()) {
                if (x.isEndElement() && x.name() == u"link") link.clear();
                if (x.isEndElement() && x.name() == u"joint") joint.clear();
                continue;
            }
            const auto n = x.name();
            if (n == u"link") link = x.attributes().value("name").toString();
            else if (n == u"joint") {
                joint = x.attributes().value("name").toString();
                joints[joint].type = x.attributes().value("type").toString();
            } else if (n == u"pose" && !link.isEmpty() && !linkAt.count(link)) {
                auto v = nums(x.readElementText());
                linkAt[link] = Eigen::Vector3d(v[0], v[1], v[2]);
            } else if (n == u"mass" && !link.isEmpty()) kg += x.readElementText().toDouble();
            else if (n == u"parent" && !joint.isEmpty()) joints[joint].parent = x.readElementText();
            else if (n == u"child" && !joint.isEmpty()) joints[joint].child = x.readElementText();
            else if (n == u"xyz" && !joint.isEmpty()) {
                auto v = nums(x.readElementText());
                joints[joint].axis = Eigen::Vector3d(v[0], v[1], v[2]);
            } else if (n == u"lower" && !joint.isEmpty()) joints[joint].lo = x.readElementText().toDouble();
            else if (n == u"upper" && !joint.isEmpty()) joints[joint].hi = x.readElementText().toDouble();
        }
        QVERIFY2(!x.hasError(), qPrintable(x.errorString()));
        {
            QFile again(dir + "/model.sdf");
            QVERIFY(again.open(QIODevice::ReadOnly));
            const QString text = again.readAll();
            QVERIFY2(text.count("<effort>0.2</effort>") == 2 && text.count("<cmd_max>0.2</cmd_max>") == 2 && text.contains("<p_gain>4</p_gain>"),
                     qPrintable(text.right(1200)));
        }
        QVERIFY2(joints.count("pan") && joints.count("tilt"), qPrintable(QString::number(joints.size())));
        QCOMPARE(joints["pan"].type, QString("revolute"));
        QVERIFY(std::abs(joints["pan"].lo + M_PI / 2) < 1e-6 && std::abs(joints["pan"].hi - M_PI / 2) < 1e-6);
        QVERIFY2(std::abs(joints["tilt"].lo + 80 * M_PI / 180) < 1e-6 && std::abs(joints["tilt"].hi - 60 * M_PI / 180) < 1e-6,
                 qPrintable(QString::number(joints["tilt"].lo)));
        // 9 + 1 per servo (two), base 20, bracket 6, cradle 5: 51 g.
        QVERIFY2(std::abs(kg - 0.051) < 1e-6, qPrintable(QString::number(kg, 'g', 9)));

        // Turning `pan` then `tilt` by +0.3 rad about the exported axes moves the cradle as the solver does.
        const Project& project = *ses.revisions().current().project;
        const Component& head = *project.component("pantilt::PanTiltHead");
        std::vector<Problem> problems;
        auto home = eval::poseValues(project, head, "home", problems);
        auto cradleCentre = [&](const std::map<std::string, double>& at) {
            auto cs = api::systemAtTarget(project, "pantilt::PanTiltHead", at);
            Eigen::Vector3d c = Eigen::Vector3d::Zero();
            int n = 0;
            for (auto& b : geom::build(project, *cs).bodies)
                if (b.instance == "cradle" && !b.construction)
                    for (size_t k = 0; k < b.mesh.positions.size(); k += 3, ++n)
                        c += Eigen::Vector3d(b.mesh.positions[k], b.mesh.positions[k + 1], b.mesh.positions[k + 2]) * 1e-3;
            return Eigen::Vector3d(c / std::max(n, 1));
        };
        const double th = 0.3;
        auto turned = home;
        turned["pan_servo.shaft"] += th;    // pan = shaft - 90deg
        turned["tilt_servo.shaft"] -= th;   // tilt = -(shaft - 90deg)
        auto rotate = [](const Eigen::Vector3d& p, const Eigen::Vector3d& o, const Eigen::Vector3d& a, double t) {
            return Eigen::Vector3d(Eigen::AngleAxisd(t, a.normalized()) * (p - o) + o);
        };
        // tilt first (outer joint, in the home frame), then pan carries everything (axes in the model frame at home).
        const J &pan = joints["pan"], &tilt = joints["tilt"];
        Eigen::Vector3d p = cradleCentre(home);
        p = rotate(p, linkAt[tilt.child], tilt.axis, th);
        p = rotate(p, linkAt[pan.child], pan.axis, th);
        const Eigen::Vector3d solver = cradleCentre(turned);
        QVERIFY2((p - solver).norm() < 1e-5, qPrintable(QString("sdf %1 %2 %3, solver %4 %5 %6").arg(p.x()).arg(p.y()).arg(p.z())
                                                             .arg(solver.x()).arg(solver.y()).arg(solver.z())));

        // Gazebo's own check, when Gazebo is installed: gz on the PATH, or the program ROBOTCAD_GZ names.
        QString gz = qEnvironmentVariable("ROBOTCAD_GZ");
        if (gz.isEmpty()) gz = QStandardPaths::findExecutable("gz");
        if (gz.isEmpty() || !QFileInfo(gz).isExecutable())
            QSKIP("Gazebo's gz is not on the PATH and ROBOTCAD_GZ is not set: gz sdf -k not run");
        QProcess pr;
        pr.start(gz, {"sdf", "-k", dir + "/model.sdf"});
        QVERIFY(pr.waitForFinished(60000));
        const QString out = pr.readAllStandardOutput() + pr.readAllStandardError();
        QVERIFY2(pr.exitCode() == 0 && out.contains("Valid"), qPrintable(out));
    }

    // [BP-*] Blueprints: members added by the add_blueprint tool, listed with their placement, drawn
    // behind the Component in the orthographic view looking straight at them, saved with the project.
    void blueprints() {
        QTemporaryDir dir;
        script::Session ses(Project::newProject(dir.path().toStdString()), {});
        auto r = runFile(ses, "edit", "founding_cylinder.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        QImage red(200, 100, QImage::Format_ARGB32);
        red.fill(QColor(220, 0, 0));
        QString png = dir.filePath("drawing.png");
        QVERIFY(red.save(png));
        auto add = [&](QJsonObject o) {
            o["component"] = "shapes::Cylinder";
            if (!o.contains("doc")) o["doc"] = "A red test drawing";
            return ses.call("add_blueprint", o);
        };
        // Coordinates are normalised; pixels are refused.
        r = add({{"name", "front_drawing"}, {"image", png}, {"on", "front"}, {"width", 400}, {"origin", QJsonArray{100, 50}}});
        QVERIFY2(r.isError && txt(r).contains("normalised"), r.text.c_str());
        r = add({{"name", "front_drawing"}, {"image", png}, {"on", "nowhere"}, {"width", 400}});
        QVERIFY2(r.isError && txt(r).contains("frame anchor"), r.text.c_str());
        // 200 x 100 px, 400 mm wide: 2 mm per pixel; the image centre 10 mm above the origin (the cylinder's middle).
        r = add({{"name", "front_drawing"}, {"image", png}, {"on", "front"}, {"width", 400}, {"origin", QJsonArray{0.5, 0.55}},
                 {"opacity", 1}});
        QVERIFY2(!r.isError && txt(r).contains("2 mm per pixel") && txt(r).contains("revision #"), r.text.c_str());
        r = run(ses, "query", "return JSON.stringify(list_blueprints(\"shapes::Cylinder\"));");
        QVERIFY2(txt(r).contains("\"height_mm\":200") && txt(r).contains("\"right\":\"+X\"") && txt(r).contains("\"up\":\"+Z\"") &&
                     txt(r).contains("\"top_left\":[-200,0,110") && txt(r).contains("\"mm_per_pixel\":2") &&
                     txt(r).contains("\"view\":\"front\""),
                 r.text.c_str());
        auto pixelAt = [&](const char* opts, double fx, double fy, QString* reply) {
            auto rr = run(ses, "query", QString("var v = render_view(\"shapes::Cylinder\", %1); attach(v, \"x\"); return JSON.stringify(v);").arg(opts));
            *reply = txt(rr);
            if (rr.images.empty()) return QColor();
            QImage im = QImage::fromData(rr.images[0].png);
            return im.pixelColor(int(fx * im.width()), int(fy * im.height()));
        };
        QString rep;
        QColor c = pixelAt("{view: \"front\"}", 0.2, 0.5, &rep);
        QVERIFY2(rep.contains("\"blueprints\":[\"front_drawing\"]") && c.red() > 180 && c.green() < 60, qPrintable(rep + " " + c.name()));
        // Not in other views; off on request; the scene translucent over it.
        c = pixelAt("{view: \"top\"}", 0.2, 0.5, &rep);
        QVERIFY2(!rep.contains("blueprints") && c.red() > 200 && c.green() > 200, qPrintable(rep + " " + c.name()));
        c = pixelAt("{view: \"front\", blueprints: false}", 0.2, 0.5, &rep);
        QVERIFY2(!rep.contains("blueprints") && c.green() > 200, qPrintable(c.name()));
        QColor body = pixelAt("{view: \"front\"}", 0.5, 0.5, &rep);   // the cylinder, over the drawing
        QColor ghost = pixelAt("{view: \"front\", blueprints: {scene_opacity: 0.3}}", 0.5, 0.5, &rep);
        QVERIFY2(ghost.green() < body.green() - 50, qPrintable(body.name() + " " + ghost.name()));
        QColor faint = pixelAt("{view: \"front\", blueprints: {opacity: 0.2}}", 0.2, 0.5, &rep);
        QVERIFY2(faint.green() > 150, qPrintable(faint.name()));
        // [BP-7] region zooms on part of the image: its top-left corner holds only the drawing, no cylinder.
        c = pixelAt("{view: \"blueprint:front_drawing\", region: [0, 0, 0.1, 0.1]}", 0.5, 0.5, &rep);
        QVERIFY2(c.red() > 180 && c.green() < 60, qPrintable(rep + " " + c.name()));
        // [RV-11] Any view: region zooms on part of the image as framed without it (blueprints off: the scene only).
        auto isBody = [&](const QColor& x) { return std::abs(x.red() - body.red()) < 40 && std::abs(x.green() - body.green()) < 40; };
        c = pixelAt("{view: \"front\", blueprints: false, region: [0, 0, 0.1, 0.1]}", 0.5, 0.5, &rep);
        QVERIFY2(!isBody(c) && c.green() > 200, qPrintable(rep + " " + c.name()));
        c = pixelAt("{view: \"front\", blueprints: false, region: [0.45, 0.45, 0.55, 0.55]}", 0.05, 0.05, &rep);
        QVERIFY2(isBody(c), qPrintable(rep + " " + c.name()));
        // [RV-10] A camera at an eye point looking at a point: the cylinder at the centre, or not.
        c = pixelAt("{cameras: [{eye: [0, -300, 10], look_at: [0, 0, 10], fov: 10}], blueprints: false}", 0.5, 0.5, &rep);
        QVERIFY2(c.green() < 200, qPrintable(rep + " " + c.name()));
        c = pixelAt("{cameras: [{eye: [0, -300, 10], look_at: [300, 0, 10], fov: 10}], blueprints: false}", 0.5, 0.5, &rep);
        QVERIFY2(c.green() > 200, qPrintable(rep + " " + c.name()));
        c = pixelAt("{cameras: [{eye: \"translate(origin, 0mm, -300mm, 10mm)\", look_at: \"translate(origin, 0mm, 0mm, 10mm)\", fov: 10}], "
                    "blueprints: false, region: [0, 0, 0.2, 0.2]}", 0.5, 0.5, &rep);
        QVERIFY2(rep.contains("handle"), qPrintable(rep));
        r = run(ses, "query", "return render_view(\"shapes::Cylinder\", {cameras: [{eye: [0, -300, 10]}]}).handle;");
        QVERIFY2(r.isError && txt(r).contains("needs look_at"), r.text.c_str());
        r = run(ses, "query", "return render_view(\"shapes::Cylinder\", {cameras: [{anchor: \"origin\", eye: [0, -300, 10], look_at: [0, 0, 0]}]}).handle;");
        QVERIFY2(r.isError && txt(r).contains("not both"), r.text.c_str());
        r = run(ses, "query", "return render_view(\"shapes::Cylinder\", {cameras: [{eye: [0, 0, 5], look_at: [0, 0, 5]}]}).handle;");
        QVERIFY2(r.isError && txt(r).contains("look_at point"), r.text.c_str());
        // On a frame anchor, scaled from two points, cropped; seen with view "blueprint:<name>".
        r = run(ses, "edit", "declare_anchor(\"shapes::Cylinder\", \"side_frame\", \"frame\", "
                             "\"rotate(translate(origin, 50mm, 0mm, 0mm), y, 90deg)\", \"Beside the cylinder, Z along +X\");");
        QVERIFY2(!r.isError, r.text.c_str());
        r = add({{"name", "side_photo"}, {"image", png}, {"on", "side_frame"},
                 {"scale", QJsonObject{{"from", QJsonArray{0, 0.5}}, {"to", QJsonArray{1, 0.5}}, {"distance", 100}}},
                 {"crop", QJsonArray{0.25, 0, 0.75, 1}}});
        QVERIFY2(!r.isError && txt(r).contains("0.5 mm per pixel") && txt(r).contains("50 x 50 mm"), r.text.c_str());
        r = run(ses, "query", "var b = list_blueprints(\"shapes::Cylinder\").filter(x => x.name == \"side_photo\")[0]; "
                              "return JSON.stringify([b.view, b.width_mm, b.axes, b.scale.distance]);");
        QVERIFY2(txt(r).contains("blueprint:side_photo") && txt(r).contains("50,") && txt(r).contains("\"towards_viewer\":\"+X\""),
                 r.text.c_str());
        c = pixelAt("{view: \"blueprint:side_photo\"}", 0.75, 0.5, &rep);   // right of the cylinder
        QVERIFY2(rep.contains("side_photo") && c.red() > 180 && c.green() < 130, qPrintable(rep + " " + c.name()));
        // A blueprint's frame anchor cannot be removed while it is used.
        r = run(ses, "edit", "remove_member(\"shapes::Cylinder\", \"anchor\", \"side_frame\");");
        QVERIFY2(r.isError && txt(r).contains("blueprint `side_photo`"), r.text.c_str());
        // replace: only the given fields change; the image stays.
        r = add({{"name", "side_photo"}, {"replace", true}, {"opacity", 0.3}});
        QVERIFY2(!r.isError && txt(r).contains("Changed") && txt(r).contains("0.5 mm per pixel"), r.text.c_str());
        // The text route keeps the images; it cannot add one.
        r = run(ses, "edit", "apply_component_text(\"shapes::Cylinder\", get_component_text(\"shapes::Cylinder\"));");
        QVERIFY2(!r.isError, r.text.c_str());
        // Saved next to the Component, read back the same.
        r = ses.call("save", {});
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY(QFile::exists(dir.filePath("shapes/Cylinder.blueprint.front_drawing.png")));
        std::vector<Problem> problems;
        Project back = io::loadProject(dir.path().toStdString(), problems);
        QVERIFY(problems.empty());
        const Blueprint* lb = back.component("shapes::Cylinder")->blueprint("side_photo");
        QVERIFY(lb && lb->bytes && lb->pixelWidth == 200 && std::abs(lb->width - 100) < 1e-9 && std::abs(lb->opacity - 0.3) < 1e-9 &&
                lb->crop[0] == 0.25);
        // Removed with remove_member; the next save lists the file for the window to ask [SAVE-7], and it goes
        // when the user says delete.
        r = run(ses, "edit", "remove_member(\"shapes::Cylinder\", \"blueprint\", \"front_drawing\");");
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("save", {});
        QVERIFY2(txt(r).contains("stay on disk until the user decides"), r.text.c_str());
        QVERIFY(QFile::exists(dir.filePath("shapes/Cylinder.blueprint.front_drawing.png")));
        auto stale = ses.takeStaleFiles();
        QVERIFY(stale == std::vector<std::string>{"shapes/Cylinder.blueprint.front_drawing.png"});
        QVERIFY(ses.takeStaleFiles().empty());
        QVERIFY(io::removeProjectFiles(dir.path().toStdString(), stale).empty());
        QVERIFY(!QFile::exists(dir.filePath("shapes/Cylinder.blueprint.front_drawing.png")));
        QVERIFY(QFile::exists(dir.filePath("shapes/Cylinder.blueprint.side_photo.png")));
        // Undo brings it back.
        ses.call("undo", {});
        r = run(ses, "query", "return list_blueprints(\"shapes::Cylinder\").length;");
        QVERIFY2(txt(r).contains("2"), r.text.c_str());
        // Saved again after the undo: the image file is written back.
        r = ses.call("save", {});
        QVERIFY2(!r.isError, r.text.c_str());
        QFile again(dir.filePath("shapes/Cylinder.blueprint.front_drawing.png"));
        QVERIFY(again.open(QIODevice::ReadOnly));
        QFile original(png);
        QVERIFY(original.open(QIODevice::ReadOnly));
        QCOMPARE(again.readAll(), original.readAll());
    }


    // [MOT-5] Large levers: a pose step that cannot converge is split, so far poses are reached
    // without intermediate poses (the traced wheel loader's lift failed past 6 degrees).
    // [MIR-1..4] A mirrored instance: the exact mirror image; its frames are left-handed and mate only to
    // mirrored frames (mirror(F, plane)); its joint turns the other way; its STL is a proper solid.
    void mirroredInstance() {
        QTemporaryDir projectDir;   // [PLAN-8] the print plan goes into the project's folder
        script::Session ses(Project::newProject(projectDir.path().toStdString()), {});
        auto r = runFile(ses, "edit", "mirror_bracket.edit.js");
        QVERIFY2(!r.isError && txt(r).contains("left-handed") && txt(r).contains("arm::Bracket (mirrored)"), qPrintable(txt(r)));
        // An ordinary frame and a mirrored one: refused, with the options [MIR-2a].
        r = run(ses, "edit", "add_constraint(\"Main\", mate_fixed(\"bracket_r.mount_frame\", \"origin\"));");
        QVERIFY2(r.isError && txt(r).contains("differ in handedness") && txt(r).contains("mirror("), qPrintable(txt(r)));
        // Mirror to mirror: the right mount is the left one mirrored about Main's XZ plane [MIR-2b, MIR-2c].
        r = run(ses, "edit",
                "declare_anchor(\"Main\", \"right_mount_frame\", \"frame\", \"mirror(left_mount_frame, origin.xz)\", "
                "\"Right mount: the left mount mirrored about the mid-plane (left-handed)\");\n"
                "add_constraint(\"Main\", mate_fixed(\"bracket_r.mount_frame\", \"right_mount_frame\"));\n"
                "return JSON.stringify(list_anchors(\"Main\", {names: [\"right_mount_frame\"]}));");
        QVERIFY2(!r.isError && txt(r).contains("\"mirrored\":true") && txt(r).contains("Main: design DOF 0") &&
                     txt(r).contains("anchor right_mount_frame (mirrored frame, left-handed)"), qPrintable(txt(r)));
        // Geometry: the right bracket is exactly the left one mirrored about y = 0 (zero symmetric difference).
        const Project& p = *ses.revisions().current().project;
        eval::ComponentSystem cs(p, *p.component("Main"), p.resolvedFor("Main"));
        auto built = geom::build(p, cs);
        TopoDS_Shape left, right;
        for (auto& b : built.bodies) {
            if (b.layer != "plate" || !b.shape) continue;
            if (b.instance == "bracket_l") left = *b.shape;
            if (b.instance == "bracket_r") { right = *b.shape; QVERIFY(b.mirrored); }
        }
        QVERIFY(!left.IsNull() && !right.IsNull());
        gp_Trsf mir;
        mir.SetMirror(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)));
        TopoDS_Shape image = BRepBuilderAPI_Transform(left, mir, true).Shape();
        auto vol = [](const TopoDS_Shape& s) { GProp_GProps g; BRepGProp::VolumeProperties(s, g); return g.Mass(); };
        double common = vol(BRepAlgoAPI_Common(image, right).Shape());
        QVERIFY2(std::abs(vol(left) - vol(right)) < 1e-6 && std::abs(vol(right) - common) < 1e-6,
                 qPrintable(QString("left %1 right %2 common %3").arg(vol(left)).arg(vol(right)).arg(common)));
        // The hole is on the other side: at y = -35 (mirrored), not at y = +35.
        r = run(ses, "query", "return [measure(\"Main\", \"translate(origin, 12mm, -35mm, 2mm)\", {body: \"bracket_r/plate\"}).inside === true, "
                              "measure(\"Main\", \"translate(origin, 12mm, -25mm, 2mm)\", {body: \"bracket_r/plate\"}).inside === true];");
        QVERIFY2(txt(r).simplified().remove(' ') == "[false,true]", qPrintable(txt(r)));   // the hole is on the mirrored side
        // The joint inside turns the other way, and says so [MIR-3, MIR-4].
        r = run(ses, "query", "return get_mechanism(\"Main\", {brief: true}).text;");
        QVERIFY2(txt(r).contains("bracket_r.fold") && txt(r).contains("mirrored: positive turns clockwise"), qPrintable(txt(r)));
        QVERIFY2(!txt(r).contains("bracket_l.fold revolute, L0-L1, axis +Y (mirrored"), qPrintable(txt(r)));
        // [PERF-11] check_motion moves the home bodies instead of rebuilding: the same as a rebuild at the
        // pose, also inside a mirrored instance (verify mode compares every sample and aborts on a difference).
        {
            eval::ComponentSystem home(p, *p.component("Main"), p.resolvedFor("Main"));
            QVERIFY(home.solve().converged);
            const auto atHome = geom::build(p, home, {.tessellate = false});
            eval::ComponentSystem posed(p, *p.component("Main"), p.resolvedFor("Main"));
            QVERIFY(posed.solve().converged);
            auto target = posed.jointValues();
            QVERIFY(target.size() == 2);
            double sign = 1;
            for (auto& [k, v] : target) { v += sign * 0.6; sign = -sign; }
            QVERIFY(posed.moveToPose(target).converged);
            auto moved = geom::movedToPose(atHome, home, posed);
            QVERIFY2(moved.has_value(), "the moved path was not taken");
            const std::string diff = geom::compareMovedBuild(*moved, geom::build(p, posed, {.tessellate = false}));
            QVERIFY2(diff.empty(), diff.c_str());
            QVERIFY(geom::compareMovedBuild(atHome, geom::build(p, posed, {.tessellate = false})) != "");   // the flaps did move
        }
        // [PERF-12] Samples where one bracket's fold keeps its value: the pairs inside that bracket kept their
        // relative placement, so their results come from the cache (verify mode recomputes each hit and compares).
        const auto hitsBefore = geom::interferenceCacheHits();
        r = run(ses, "query", "return check_motion(\"Main\", {grid: {\"bracket_l.fold\": 3, \"bracket_r.fold\": 3}}).samples;");
        QVERIFY2(!r.isError && txt(r).trimmed() == "9", qPrintable(txt(r)));
        QVERIFY2(geom::interferenceCacheHits() > hitsBefore, "no pair came from the cache");
        // [BOM-6, MIR-1, BOM-10] In a bill of materials the mirror image is its own part (same volume and moments), as
        // the blind hole leaves the plate with no mirror symmetry (with a through hole it would be the same part).
        r = run(ses, "edit", "set_supply_method(\"Main\", \"none\");\nset_will_generate_bom(\"Main\", true);");
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = run(ses, "query", "return bom(\"Main\").parts.filter(p => p.layer == \"plate\").map(p => p.variant + \" x\" + p.quantity).sort().join(\",\");");
        QVERIFY2(txt(r).trimmed() == "mirrored x1,plain x1", qPrintable(txt(r)));
        // The exported mesh of the mirrored part is a proper solid (triangles facing outward: positive volume).
        QTemporaryDir dir;
        auto e = ses.call("export_mesh", {{"component", "Main"}, {"file", dir.filePath("b.stl")}});
        QVERIFY2(!e.isError && txt(e).contains("(mirrored)"), qPrintable(txt(e)));
        auto stlVolume = [](const QString& path) {
            QFile f(path);
            f.open(QIODevice::ReadOnly);
            QByteArray d = f.readAll();
            uint32_t n;
            std::memcpy(&n, d.constData() + 80, 4);
            double v = 0;
            for (uint32_t i = 0; i < n; ++i) {
                float t[12];
                std::memcpy(t, d.constData() + 84 + i * 50, 48);
                const float *a = t + 3, *b = t + 6, *c = t + 9;
                v += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0;
            }
            return v;
        };
        double vl = stlVolume(dir.filePath("b_bracket_l_plate.stl")), vr = stlVolume(dir.filePath("b_bracket_r_plate.stl"));
        QVERIFY2(vr > 0 && std::abs(vl - vr) < 0.01 * vl, qPrintable(QString("stl volumes %1 %2").arg(vl).arg(vr)));
        // [PLAN-5] Exported for printing, the mirror image also lies on a face (its normals come from the geometry,
        // not from the face orientation a mirroring location leaves inverted).
        r = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{QJsonObject{{"op", "add_group"}, {"name", "All"}}}}});
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        r = run(ses, "query", "return JSON.stringify(print_plan(\"Main\").ungrouped.map(u => u.part));");
        for (auto v : QJsonDocument::fromJson(txt(r).toUtf8()).array()) {
            auto m = ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{QJsonObject{{"op", "move"}, {"part", v.toString()}, {"to", "All"}}}}});
            QVERIFY2(!m.isError, qPrintable(txt(m)));
        }
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError && !txt(r).contains("as modelled") && !txt(r).contains("warning: part"), qPrintable(txt(r)));
    }

    void longLevers() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "long_boom.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        for (int deg : {7, 30, 60, -75}) {
            r = run(ses, "query", QString("return get_bounding_box(\"crane::Crane\", {pose: {luff: %1}}).size[2];").arg(deg));
            QVERIFY2(!r.isError, r.text.c_str());
            // The boom's far end swings 3000 mm x sin(angle) from the pivot height (positive lowers it).
            double h = 3000.0 * std::sin(deg * M_PI / 180);
            double z = txt(r).toDouble(), expect = (2050.0 + std::max(0.0, -h)) - std::min(0.0, 1950.0 - std::max(0.0, h));
            QVERIFY2(z > expect - 120 && z < expect + 120, qPrintable(QString("%1 deg: %2 vs %3").arg(deg).arg(z).arg(expect)));
        }
    }

    void buildOrder() {
        script::Session ses(Project::newProject(""), {});
        auto r = runFile(ses, "edit", "build_order.edit.js");
        QVERIFY2(!r.isError, r.text.c_str());
        // One body: the boss added after the cut fused with the walls and floor.
        r = run(ses, "query", "return list_labels(\"Main\").filter(b => !b.construction).map(b => b.body).join(\",\");");
        QCOMPARE(txt(r), QString("shell"));
        QString labels = txt(run(ses, "query", scriptFile("labels_list.query.js").replace("__COMPONENT__", "\"Main\"")));
        QVERIFY2(labels.contains("boss_post:boss:side") && labels.contains("pilot_volume:pilot_hole:side") &&
                     labels.contains("pilot_lead_in:[block:end + boss_post:end | pilot_volume:pilot_hole:side]:chamfer"),
                 qPrintable(labels));
        // Moving the boss before the cut: the cut removes it, and the queries that relied on it fail.
        r = run(ses, "edit", "return move_operation(\"Main\", \"boss_post\", {before: \"hollow\"});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("pilot_rim") && txt(r).contains("finds 0"), r.text.c_str());
        // The order is reported; an unknown name lists it.
        r = run(ses, "edit", "return move_operation(\"Main\", \"pilot_lead_in\", {after: \"nothing\"});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("the build order is `block`, `cavity_block`, `hollow`, `boss_post`, `pilot_volume`, `drill`, `pilot_lead_in`"),
                 r.text.c_str());
        // The order survives saving: features and modifiers interleave in the file.
        auto files = io::projectFiles(*ses.revisions().current().project);
        std::string xml = files["Main.component.xml"];
        QVERIFY(xml.find("name=\"hollow\"") < xml.find("name=\"boss_post\"") && xml.find("name=\"boss_post\"") < xml.find("name=\"drill\""));
    }
};

QTEST_MAIN(TestCorpus)
#include "test_corpus.moc"
