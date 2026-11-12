// XML format: deterministic output, round trip, validation messages, revisions.
#include "core/Model.h"
#include "core/Revisions.h"
#include "io/ProjectIO.h"

#include <QTemporaryDir>
#include <QtTest>

using namespace rc;

namespace {
Component sample() {
    Component c;
    c.qualifiedName = "shapes::Cylinder";
    c.doc = "Right circular cylinder. Origin at the bottom centre, Z along the axis.";
    Dimension r;
    r.name = "radius"; r.unit = "mm"; r.defaultValue = 10; r.doc = "Radius of the circular section";
    Dimension h;
    h.name = "height"; h.unit = "mm"; h.defaultValue = 20; h.doc = "Length along the axis";
    c.dimensions = {r, h};
    Sketch s;
    s.name = "section"; s.plane = "origin.xy";
    SketchEntity e;
    e.name = "outline"; e.kind = EntityKind::Circle; e.start = {0, 0, 0.1 + 0.2};
    s.entities.push_back(e);
    Constraint k;
    k.name = "centred"; k.type = "coincident"; k.refs = {"outline.centre", "origin"};
    s.constraints.push_back(k);
    Constraint eq;
    eq.name = "radius_is_dimension"; eq.type = "equation"; eq.value = "outline.radius = radius";
    s.constraints.push_back(eq);
    c.sketches.push_back(s);
    Layer l;
    l.name = "solid"; l.kind = "material"; l.material = "materials::plastics::PLA"; l.doc = "The cylinder body";
    c.layers.push_back(l);
    Feature f;
    f.name = "body"; f.sketch = "section"; f.profile = {"outline"}; f.distance = "height"; f.layer = "solid";
    c.features.push_back(f);
    c.exposures.push_back({"dimension", "radius", "radius", ""});
    c.sortMembers();
    return c;
}
} // namespace

class TestIO : public QObject {
    Q_OBJECT
private slots:
    void deterministicRoundTrip() {
        auto c = sample();
        std::string a = io::componentToXml(c);
        std::vector<Problem> problems;
        auto back = io::componentFromXml(a, "x", problems);
        QVERIFY2(back, problems.empty() ? "" : problems[0].text().c_str());
        QVERIFY(problems.empty());
        std::string b = io::componentToXml(*back);
        QCOMPARE(QString::fromStdString(b), QString::fromStdString(a));
        // Bit-exact start values.
        QCOMPARE(back->sketches[0].entities[0].start[2], 0.1 + 0.2);
        // One member per line [XML-3].
        QVERIFY(QString::fromStdString(a).contains(
            "<dimension name=\"height\" unit=\"mm\" default=\"20\" doc=\"Length along the axis\"/>"));
    }

    void validationNamesFileLineElement() {
        std::vector<Problem> problems;
        std::string text =
            "<?xml version=\"1.0\"?>\n<component name=\"Main\" format=\"1\">\n"
            "  <dimension name=\"a\" unit=\"mm\" default=\"1\" colour=\"red\"/>\n"
            "  <widget name=\"w\"/>\n"
            "</component>\n";
        auto c = io::componentFromXml(text, "Main.component.xml", problems);
        QVERIFY(!c);
        QCOMPARE(int(problems.size()), 2);
        QCOMPARE(QString::fromStdString(problems[0].file), QString("Main.component.xml"));
        QCOMPARE(problems[0].line, 3);
        QVERIFY(QString::fromStdString(problems[0].message).contains("unknown attribute `colour`"));
        QVERIFY(QString::fromStdString(problems[1].message).contains("unknown element <widget>"));
    }

    void saveLoadSaveIsByteIdentical() {
        QTemporaryDir dir;
        Project p = Project::newProject(dir.path().toStdString());
        auto c = sample();
        p.components[c.qualifiedName] = std::make_shared<Component>(c);
        Material m;
        m.qualifiedName = "materials::plastics::PLA"; m.colour = "#E0C060"; m.doc = "Polylactic acid";
        p.materials[m.qualifiedName] = std::make_shared<Material>(m);
        p.editResolved(c.qualifiedName).values["radius"] = 1.0 / 3.0;
        io::saveProject(p);
        auto files1 = io::projectFiles(p);
        std::vector<Problem> problems;
        Project q = io::loadProject(dir.path().toStdString(), problems);
        QVERIFY(problems.empty());
        QCOMPARE(q.resolvedFor(c.qualifiedName).values.at("radius"), 1.0 / 3.0);
        auto files2 = io::projectFiles(q);
        QCOMPARE(files1.size(), files2.size());
        for (auto& [k, v] : files1) QCOMPARE(QString::fromStdString(files2[k]), QString::fromStdString(v));
        QVERIFY(QFile::exists(dir.filePath("shapes/Cylinder.component.xml")));
        QVERIFY(QFile::exists(dir.filePath("materials/plastics/PLA.material.xml")));
        // Deleting an element removes its file on save.
        q.components.erase(c.qualifiedName);
        q.resolved.erase(c.qualifiedName);
        q.root = dir.path().toStdString();
        io::saveProject(q);
        QVERIFY(!QFile::exists(dir.filePath("shapes/Cylinder.component.xml")));
    }

    void emptyDirectoryIsNewProject() {
        QTemporaryDir dir;
        std::vector<Problem> problems;
        Project p = io::loadProject(dir.path().toStdString(), problems);
        QVERIFY(p.component("Main"));
        QCOMPARE(int(p.components.size()), 1);
    }

    void loadProblems() {
        QTemporaryDir dir;
        QDir d(dir.path());
        d.mkpath("a");
        io::writeFileAtomic(dir.filePath("a/Thing.component.xml").toStdString(),
                            "<?xml version=\"1.0\"?>\n<component name=\"a::Other\" format=\"1\"/>\n");
        io::writeFileAtomic(dir.filePath("notes.txt").toStdString(), "hello");
        std::vector<Problem> problems;
        Project p = io::loadProject(dir.path().toStdString(), problems);
        QCOMPARE(int(problems.size()), 1);
        QCOMPARE(QString::fromStdString(problems[0].code), QString("name_mismatch"));
        QVERIFY(p.component("a::Thing"));
        QCOMPARE(int(p.unknownFiles.size()), 1);
    }

    void copyOnWrite() {
        Project a = Project::newProject("");
        Project b = a;
        b.editComponent("Main").doc = "changed";
        QVERIFY(a.component("Main")->doc != "changed");
        QCOMPARE(QString::fromStdString(b.component("Main")->doc), QString("changed"));
    }

    void undoRedoRevisions() {
        RevisionStack st(Project::newProject(""));
        Project p1 = *st.current().project;
        p1.editResolved("Main").values["x"] = 1;
        auto r2 = st.pushEdit(p1, "edit", 1);
        Project p2 = *st.current().project;
        p2.editResolved("Main").values["x"] = 2;
        st.pushEdit(p2, "edit", 2);
        QVERIFY(!st.isSaved());
        auto u = st.undo(3);
        QVERIFY(u);
        QCOMPARE(u->project, r2.project);      // exact snapshot, stored values included
        QCOMPARE(u->id, 4);                    // undo is a revision of its own [REV-2]
        auto u2 = st.undo(4);
        QVERIFY(u2);
        QVERIFY(st.isSaved());                 // back at the loaded state
        QVERIFY(!st.undo(5));
        auto r = st.redo(5);
        QCOMPARE(r->project, r2.project);
        // A new edit discards the redo sequence.
        st.pushEdit(*st.current().project, "edit", 6);
        QVERIFY(!st.canRedo());
        QCOMPARE(int(st.all().size()), 7);     // every revision stays viewable
    }
};

QTEST_GUILESS_MAIN(TestIO)
#include "test_io.moc"
