// Regression corpus [TEST-1, TEST-2, TEST-5]: complete scripts (tests/corpus/scripts)
// run from a starting project, asserting on DOF reports, problems, measurements and XML.
// Milestone 1 covers the single-Component parts of the worked examples.
#include "io/ProjectIO.h"
#include "script/Session.h"

#include <QFile>
#include <QtTest>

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
        auto r = run(ses, "edit", "create_component(\"t::B\", \"test\");\n"
                                  "add_instance(\"t::B\", \"c\", \"shapes::Cylinder\", {doc: \"x\"});\n"
                                  "return add_constraint(\"t::B\", mate_coaxial(\"c.axis\", \"origin.z\"), {branch: \"opposite_direction\"}).chosen;");
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY2(txt(r).contains("opposite_direction"), r.text.c_str());
        r = run(ses, "query", "return String(get_instance_tree(\"t::B\")[0].z_axis[2]);");
        QCOMPARE(txt(r), QString("-1"));
        // An unknown name lists the names.
        r = run(ses, "edit", "create_component(\"t::C\", \"test\");\n"
                             "add_instance(\"t::C\", \"c\", \"shapes::Cylinder\", {doc: \"x\"});\n"
                             "add_constraint(\"t::C\", mate_coaxial(\"c.axis\", \"origin.z\"), {branch: \"aligned\"});");
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("same_direction") && txt(r).contains("opposite_direction"), r.text.c_str());
        // Proposals show the names next to the ids.
        r = run(ses, "edit", "create_component(\"t::D\", \"test\");\n"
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
            QString script = QString("create_component(\"%1\", \"test\");\nadd_instance(\"%1\", \"c\", \"shapes::Cylinder\", {doc: \"x\"});\n"
                                     "return add_constraint(\"%1\", %2).removed;").arg(comp, c.mate);
            auto r = run(ses, "edit", script);
            QVERIFY2(!r.isError, (std::string(c.mate) + ": " + r.text).c_str());
            QVERIFY2(txt(r).startsWith(QString::number(c.removed) + "\n"), (std::string(c.mate) + ": " + r.text).c_str());
        }
    }
};

QTEST_MAIN(TestCorpus)
#include "test_corpus.moc"
