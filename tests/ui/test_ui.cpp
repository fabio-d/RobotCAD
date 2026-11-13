// The window's views without showing them: picking, measuring, entering instances, previews.
#include "app/MaterialPanel.h"
#include "app/Scene.h"
#include "script/Session.h"
#include "app/View3D.h"
#include "geom/Build.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <QSignalSpy>
#include <QtTest>

using namespace rc;
using namespace rc::app;

namespace {

SceneBody box(const std::string& id, double x0, double y0, double z0, double dx, double dy, double dz) {
    SceneBody b;
    b.id = id;
    b.label = "Part `" + id + "`";
    b.colour = QColor("#8090A0");
    b.mesh = geom::tessellateShape(BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), dx, dy, dz).Shape());
    return b;
}

QPoint at(View3D& v, const QVector3D& w) { return v.toScreen(w).toPoint(); }

} // namespace

class TestUi : public QObject {
    Q_OBJECT
private slots:
    // [UI-V5] Rulers: vertex to vertex with components; face to vertex; CTRL+click steps deeper.
    void measure() {
        View3D v;
        v.resize(800, 600);
        Scene s;
        s.bodies.push_back(box("layer:block", 0, 0, 0, 20, 10, 5));
        v.setScene(s, false);
        v.setStandardView("iso");   // from -X, -Y, above: the corner at the origin faces the camera
        v.setMode(View3D::Mode::Measure);
        QSignalSpy spy(&v, &View3D::measured);
        v.clickAt(at(v, {0, 0, 0}), false);
        QCOMPARE(int(v.measureItems().size()), 1);
        QCOMPARE(v.measureItems()[0].kind, PickItem::Vertex);
        v.clickAt(at(v, {20, 0, 5}), false);
        QVERIFY2(v.measurement().text.contains("vertex to vertex: distance 20.616 mm") &&
                     v.measurement().text.contains("dX 20.000, dY 0.000, dZ 5.000 mm (world axes)"),
                 qPrintable(v.measurement().text));
        QCOMPARE(spy.count(), 1);
        // A third click starts over: the top face (a plane) to the corner below it.
        v.clickAt(at(v, {10, 5, 5}), false);
        QCOMPARE(int(v.measureItems().size()), 1);
        QCOMPARE(v.measureItems()[0].kind, PickItem::Face);
        v.clickAt(at(v, {0, 0, 0}), false);
        QVERIFY2(v.measurement().text.contains("vertex to planar face: distance 5.000 mm"), qPrintable(v.measurement().text));
        // CTRL+click on the same spot: the face behind it (the bottom), then parallel planes.
        // Near the front corner, the ray through the top leaves through the bottom.
        QPoint top = at(v, {3, 2, 5});
        v.clickAt(top, false);
        v.clickAt(top, true);
        QCOMPARE(int(v.measureItems().size()), 1);
        auto bottom = v.measureItems()[0];
        QVERIFY2(bottom.kind == PickItem::Face && std::abs(bottom.hit.z()) < 1e-3, qPrintable(QString::number(bottom.hit.z())));
        v.clickAt(at(v, {10, 0, 2.5}), false);   // the front face (y = 0): perpendicular to the bottom
        QVERIFY2(v.measurement().text.contains("not parallel (90.00 deg): no distance"), qPrintable(v.measurement().text));
        // Straight edges are lines: the edge along X at the top front, to the bottom back edge.
        v.clearMeasure();
        v.clickAt(at(v, {10, 0, 5}), false);
        QCOMPARE(v.measureItems()[0].kind, PickItem::Edge);
        v.clickAt(at(v, {10, 0, 0}), false);
        QVERIFY2(v.measurement().text.contains("parallel, distance 5.000 mm"), qPrintable(v.measurement().text));
        // A frame anchor as the reference axes: rotated 90 degrees about Z.
        Scene s2 = s;
        SceneAnchor f;
        f.id = "anchor:turned";
        f.label = "Anchor `turned` (frame)";
        f.type = "frame";
        f.origin = {40, 0, 0};
        f.x = {0, 1, 0};
        f.y = {-1, 0, 0};
        f.z = {0, 0, 1};
        s2.anchors.push_back(f);
        v.setScene(s2, true);
        QCOMPARE(int(v.frameAnchors().size()), 1);
        v.clearMeasure();
        v.clickAt(at(v, {0, 0, 0}), false);
        v.clickAt(at(v, {20, 0, 5}), false);
        v.setMeasureReference("anchor:turned");
        QVERIFY2(v.measurement().text.contains("dX 0.000, dY -20.000, dZ 5.000 mm (axes of frame `turned`)"),
                 qPrintable(v.measurement().text));
    }

    // [UI-S1, UI-S2] Selecting picks bodies; inside an entered instance the rest cannot be picked.
    void selectAndEnter() {
        View3D v;
        v.resize(800, 600);
        Scene s;
        s.bodies.push_back(box("layer:base", 0, 0, 0, 40, 40, 4));
        s.bodies.push_back(box("instance:arm/link", 10, 10, 4, 6, 6, 30));
        v.setScene(s, false);
        v.setStandardView("iso");
        QSignalSpy sel(&v, &View3D::selected);
        v.clickAt(at(v, {13, 10, 20}), false);
        QCOMPARE(sel.last().at(0).toString(), QString("instance:arm/link"));
        // CTRL+click on the same spot: the base behind the arm, then round to the arm again.
        v.clickAt(at(v, {13, 10, 20}), true);
        QCOMPARE(sel.last().at(0).toString(), QString("layer:base"));
        v.clickAt(at(v, {13, 10, 20}), true);
        QCOMPARE(sel.last().at(0).toString(), QString("instance:arm/link"));
        // Entered: only the arm is pickable.
        v.setContext("arm");
        QVERIFY(v.inContext("instance:arm/link") && !v.inContext("layer:base"));
        v.clickAt(at(v, {35, 5, 4}), false);
        QCOMPARE(sel.last().at(0).toString(), QString());
        v.setContext("");
        v.clickAt(at(v, {35, 5, 4}), false);
        QCOMPARE(sel.last().at(0).toString(), QString("layer:base"));
    }

    // [UI-MAT1] The preview: four shapes in the material's colour; properties and use.
    void materialPanel() {
        auto p = std::make_shared<Project>(Project::newProject(""));
        auto m = std::make_shared<Material>();
        m->qualifiedName = "materials::PLA";
        m->colour = "#30A050";
        m->doc = "Printed plastic";
        m->notes = {"Soft above 60 C"};
        p->materials[m->qualifiedName] = m;
        Scene sc = materialPreviewScene(QColor("#30A050"), "materials::PLA");
        QCOMPARE(int(sc.bodies.size()), 4);
        for (auto& b : sc.bodies) QVERIFY(!b.mesh.empty() && b.colour == QColor("#30A050"));
        MaterialPanel panel;
        panel.showMaterial(p, "materials::PLA");
        QVERIFY2(panel.propertiesText().contains("materials::PLA") && panel.propertiesText().contains("Soft above 60 C") &&
                     panel.propertiesText().contains("no layer yet"),
                 qPrintable(panel.propertiesText()));
    }

    // Pictures of the real views for a person to look at: ROBOTCAD_UI_SHOTS=<dir>, with
    // QT_QPA_PLATFORM=xcb (a window appears briefly). Skipped otherwise.
    void screenshots() {
        QString dir = qEnvironmentVariable("ROBOTCAD_UI_SHOTS");
        if (dir.isEmpty() || QGuiApplication::platformName() == "offscreen") QSKIP("set ROBOTCAD_UI_SHOTS and use xcb");
        script::Session ses(Project::newProject(""), {});
        QFile f(QString(ROBOTCAD_SOURCE_DIR) + "/tests/corpus/scripts/pan_tilt.edit.js");
        QVERIFY(f.open(QIODevice::ReadOnly));
        auto r = ses.call("edit", {{"script", QString::fromUtf8(f.readAll())}});
        QVERIFY2(!r.isError, r.text.c_str());
        auto project = ses.revisions().current().project;
        std::vector<Problem> problems;
        Scene scene = buildScene(*project, "pantilt::PanTiltHead", problems);
        View3D v;
        v.resize(900, 650);
        v.show();
        QVERIFY(QTest::qWaitForWindowExposed(&v));
        v.setScene(scene, false);
        v.setStandardView("iso");
        auto corner = [&](const std::string& id, bool hiX, bool hiY, bool hiZ) {
            for (auto& b : scene.bodies)
                if (b.id == id) {
                    QVector3D lo(1e9, 1e9, 1e9), hi(-1e9, -1e9, -1e9);
                    for (size_t i = 0; i + 2 < b.mesh.positions.size(); i += 3)
                        for (int k = 0; k < 3; ++k) {
                            lo[k] = std::min(lo[k], b.mesh.positions[i + size_t(k)]);
                            hi[k] = std::max(hi[k], b.mesh.positions[i + size_t(k)]);
                        }
                    return QVector3D(hiX ? hi.x() : lo.x(), hiY ? hi.y() : lo.y(), hiZ ? hi.z() : lo.z());
                }
            return QVector3D();
        };
        auto centre = [&](const std::string& id, int axis, bool top) {
            for (auto& b : scene.bodies)
                if (b.id == id) {
                    QVector3D lo(1e9, 1e9, 1e9), hi(-1e9, -1e9, -1e9);
                    for (size_t i = 0; i + 2 < b.mesh.positions.size(); i += 3)
                        for (int k = 0; k < 3; ++k) {
                            lo[k] = std::min(lo[k], b.mesh.positions[i + size_t(k)]);
                            hi[k] = std::max(hi[k], b.mesh.positions[i + size_t(k)]);
                        }
                    QVector3D c = (lo + hi) / 2;
                    c[axis] = top ? hi[axis] : lo[axis];
                    return c;
                }
            return QVector3D();
        };
        std::string ids;
        for (auto& b : scene.bodies) ids += b.id + " ";
        // Measure: a corner of the base plate to a corner of the cradle, split along the world axes.
        v.setMode(View3D::Mode::Measure);
        v.clickAt(at(v, corner("instance:base/plate", false, false, true)), false);
        v.clickAt(at(v, corner("instance:cradle/cradle", true, false, true)), false);
        (void)centre;
        QTest::qWait(200);
        QVERIFY(v.grabFramebuffer().save(dir + "/measure.png"));
        qInfo("%s\nbodies: %s", qPrintable(v.measurement().text), ids.c_str());
        // Entered instance: the rest ghosted, a selection in orange.
        v.setMode(View3D::Mode::Select);
        v.setContext("cradle");
        v.setSelected("instance:cradle/cradle");
        QTest::qWait(200);
        QVERIFY(v.grabFramebuffer().save(dir + "/entered.png"));
        // The material preview.
        MaterialPanel panel;
        panel.resize(320, 420);
        panel.show();
        auto p = std::make_shared<Project>(*project);
        if (!p->materials.empty()) panel.showMaterial(p, p->materials.begin()->first);
        QVERIFY(QTest::qWaitForWindowExposed(&panel));
        QTest::qWait(300);
        QVERIFY(panel.grab().save(dir + "/material.png"));
    }
};

QTEST_MAIN(TestUi)
#include "test_ui.moc"
