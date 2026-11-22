// The window's views without showing them: picking, measuring, entering instances, previews.
#include <QJsonArray>
#include "app/HelpWindow.h"
#include "app/MaterialPanel.h"
#include "app/MainWindow.h"
#include "app/BomPanel.h"
#include "app/PrintPlanPanel.h"
#include "app/ProjectHost.h"
#include <QPointer>
#include "app/PreferencesDialog.h"
#include "slicer/Slicer.h"
#include <QLineEdit>
#include <QStandardPaths>
#include <QTreeWidget>
#include <QToolButton>
#include <QListWidget>
#include <QMenu>
#include "mcp/McpServer.h"
#include "app/Scene.h"
#include "script/Session.h"
#include "app/View3D.h"
#include "geom/Build.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <QPainter>
#include <QSignalSpy>
#include <QFrame>
#include <QSpinBox>
#include <QAction>
#include <QTabWidget>
#include <QDockWidget>
#include <QtTest>
#include "eval/ComponentSystem.h"
#include <array>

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
    // [SLC-5] Edit > Preferences: a tab per slicer, its executable and its templates (test settings only).
    void preferencesDialog() {
        // A settings folder of its own: never the user's, nor one another test running at the same time uses.
        QTemporaryDir home;
        const QByteArray oldConfig = qgetenv("XDG_CONFIG_HOME"), oldData = qgetenv("XDG_DATA_HOME");
        qputenv("XDG_CONFIG_HOME", home.filePath("config").toUtf8());
        qputenv("XDG_DATA_HOME", home.filePath("data").toUtf8());
        const std::string id = "prusa-slicer";
        QVERIFY(QString::fromStdString(slicer::templateDirectory(id)).startsWith(home.path()));
        PreferencesDialog dlg;
        QCOMPARE(dlg.tabs()->count(), int(slicer::slicers().size()));
        QCOMPARE(dlg.tabs()->tabText(0), QString("PrusaSlicer"));
        QWidget* page = dlg.tabs()->widget(0);
        auto* list = page->findChild<QTreeWidget*>("templates");
        auto* path = page->findChild<QLineEdit*>("executable");
        QVERIFY(list && path);
        QCOMPARE(list->topLevelItemCount(), 0);
        path->setText("/opt/x/prusa-slicer");
        emit path->editingFinished();
        QCOMPARE(slicer::executableOverride(id), std::string("/opt/x/prusa-slicer"));
        slicer::setExecutableOverride(id, "");
        qputenv("XDG_CONFIG_HOME", oldConfig);
        qputenv("XDG_DATA_HOME", oldData);
        if (oldConfig.isEmpty()) qunsetenv("XDG_CONFIG_HOME");
        if (oldData.isEmpty()) qunsetenv("XDG_DATA_HOME");
    }

    // [UI-V5] Rulers: vertex to vertex with components; face to vertex; Shift+click steps deeper; Ctrl+click axes.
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
        // Shift+click on the same spot: the face behind it (the bottom), then parallel planes.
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
        v.clearMeasure();
        v.clickAt(at(v, {0, 0, 0}), false);
        v.clickAt(at(v, {20, 0, 5}), false);
        v.clickAt(at(v, {40, 0, 0}), false, true);   // Ctrl+click: the frame's axes
        QVERIFY2(v.measurement().text.contains("dX 0.000, dY -20.000, dZ 5.000 mm (axes of frame `turned`)"),
                 qPrintable(v.measurement().text));
        QCOMPARE(int(v.measureItems().size()), 2);       // a reference click does not replace a measured item
        // A planar face as the reference: the top face, normal +Z.
        v.clickAt(at(v, {10, 5, 5}), false, true);
        QVERIFY2(v.measurement().text.contains("normal 5.000") && v.measurement().text.contains("planar face"),
                 qPrintable(v.measurement().text));
        // A vertex cannot be a reference: nothing changes.
        QVERIFY(!v.setMeasureReference(v.candidates(at(v, {0, 0, 0}))[0]));
        // Empty space: world axes again.
        v.clickAt(QPoint(5, 5), false, true);
        QVERIFY2(v.measurement().text.contains("(world axes)"), qPrintable(v.measurement().text));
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
        // Shift+click on the same spot: the base behind the arm, then round to the arm again.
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

    // [UI-S3] Fit frames the whole box, in a wide view and in a tall one, perspective and ortho, from any
    // standard view; and frames again when the view gets its size later (until the camera moves).
    void fitFramesEverything() {
        View3D v;
        Scene s;
        s.bodies.push_back(box("layer:block", 0, 0, 0, 100, 40, 20));
        auto inside = [&](double margin) {   // every corner on screen, the widest not far from the edge
            double fill = 0;
            for (int i = 0; i < 8; ++i) {
                const QPointF p = v.toScreen(QVector3D(i & 1 ? 100 : 0, i & 2 ? 40 : 0, i & 4 ? 20 : 0));
                if (p.x() < 0 || p.y() < 0 || p.x() > v.width() || p.y() > v.height()) return false;
                fill = std::max({fill, std::abs(p.x() - v.width() / 2.0) / (v.width() / 2.0),
                                 std::abs(p.y() - v.height() / 2.0) / (v.height() / 2.0)});
            }
            return fill > margin;   // not lost in the middle either
        };
        v.setScene(s, false);
        for (QSize size : {QSize(600, 200), QSize(150, 500)})
            for (bool ortho : {false, true})
                for (const char* view : {"iso", "front", "top", "left"}) {
                    v.resize(size);
                    v.setOrtho(ortho);
                    v.setStandardView(view);
                    v.fitAll();
                    QVERIFY2(inside(0.75), qPrintable(QString("%1x%2 %3 %4").arg(size.width()).arg(size.height()).arg(ortho).arg(view)));
                }
        v.setOrtho(false);
        v.resize(600, 200);
        v.fitAll();
        v.resize(150, 500);   // resized after the fit
        v.show();
        QVERIFY(QTest::qWaitForWindowExposed(&v));
        if (!inside(0)) QSKIP("no OpenGL here (offscreen): resizeGL is not called");
        QVERIFY(inside(0.75));
    }

    // [UI-V8] Orbiting turns about the point under the cursor (it stays put on screen) and goes over
    // the top without stopping; the wheel zooms toward the cursor; ortho keeps the size at the target.
    // [UI-SH1] Screenshot: frozen picture, drawing, copy of the visible part; any view change ends it.
    void screenshot() {
        View3D v;
        v.resize(400, 300);
        Scene s;
        s.bodies.push_back(box("layer:block", 0, 0, 0, 20, 10, 5));
        v.setScene(s, false);
        v.show();
        QVERIFY(QTest::qWaitForWindowExposed(&v));
        QSignalSpy ended(&v, &View3D::screenshotEnded);
        v.startScreenshot();
        QVERIFY(v.screenshotting());
        QImage before = v.screenshotImage();
        if (before.isNull()) QSKIP("no OpenGL here (offscreen): run with a display");
        QCOMPARE(before.size() / before.devicePixelRatio(), QSize(400, 300));
        QTest::mousePress(&v, Qt::LeftButton, {}, QPoint(50, 250));
        QTest::mouseMove(&v, QPoint(150, 250));
        QTest::mouseRelease(&v, Qt::LeftButton, {}, QPoint(150, 250));
        QImage after = v.screenshotImage();
        const qreal dpr = after.devicePixelRatio();
        QCOMPARE(after.pixelColor(QPoint(100, 250) * dpr).red() > 180 && after.pixelColor(QPoint(100, 250) * dpr).green() < 80, true);
        // Ctrl+Z takes the stroke back (and stays in the mode); Ctrl+Shift+Z brings it again.
        QTest::keyClick(&v, Qt::Key_Z, Qt::ControlModifier);
        QVERIFY(v.screenshotting());
        QVERIFY(v.screenshotImage().pixelColor(QPoint(100, 250) * dpr) != after.pixelColor(QPoint(100, 250) * dpr));
        QTest::keyClick(&v, Qt::Key_Z, Qt::ControlModifier | Qt::ShiftModifier);
        QCOMPARE(v.screenshotImage().pixelColor(QPoint(100, 250) * dpr), after.pixelColor(QPoint(100, 250) * dpr));
        // Smaller window: the picture keeps its size and only the visible middle is copied.
        v.resize(200, 300);
        QCOMPARE(v.screenshotImage().size() / v.screenshotImage().devicePixelRatio(), QSize(200, 300));
        QVERIFY(v.screenshotting());   // resizing does not end it
        v.setStandardView("top");     // nor does anything else but Esc (or the tool bar)
        QTest::keyClick(&v, Qt::Key_1);
        QVERIFY(v.screenshotting());
        QTest::keyClick(&v, Qt::Key_Escape);
        QVERIFY(!v.screenshotting());
        QCOMPARE(ended.count(), 1);
    }

    void navigation() {
        View3D v;
        v.resize(800, 600);
        Scene s;
        s.bodies.push_back(box("layer:block", 0, 0, 0, 40, 30, 20));
        v.setScene(s, false);
        v.setStandardView("front");
        QCOMPARE(v.viewName(), QString("front"));
        QVERIFY((v.cameraBack() - QVector3D(0, -1, 0)).length() < 1e-5f && (v.cameraUp() - QVector3D(0, 0, 1)).length() < 1e-5f);
        const QVector3D w(30, 0, 15);   // on the front face
        QPoint p = at(v, w);
        auto mouse = [&](QEvent::Type t, QPoint pos, Qt::MouseButtons b, Qt::KeyboardModifiers m = {}) {
            QMouseEvent e(t, QPointF(pos), v.mapToGlobal(QPointF(pos)), t == QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton, b, m);
            QCoreApplication::sendEvent(&v, &e);
        };
        mouse(QEvent::MouseButtonPress, p, Qt::LeftButton);
        for (int i = 1; i <= 10; ++i) mouse(QEvent::MouseMove, p + QPoint(5 * i, 3 * i), Qt::LeftButton);
        mouse(QEvent::MouseButtonRelease, p + QPoint(50, 30), Qt::NoButton);
        QVERIFY2(QLineF(v.toScreen(w), QPointF(p)).length() < 1.0, qPrintable(QString("%1 %2").arg(v.toScreen(w).x()).arg(v.toScreen(w).y())));
        QCOMPARE(v.viewName(), QString());
        // Straight up over the top: 300 px = 120 degrees, no clamp at the pole.
        v.setStandardView("front");
        mouse(QEvent::MouseButtonPress, QPoint(5, 5), Qt::LeftButton);   // empty space: about the centre
        for (int i = 1; i <= 30; ++i) mouse(QEvent::MouseMove, QPoint(5, 5 + 10 * i), Qt::LeftButton);
        mouse(QEvent::MouseButtonRelease, QPoint(5, 305), Qt::NoButton);
        QVERIFY2(v.cameraUp().z() < -0.4f && v.cameraBack().z() > 0.8f,
                 qPrintable(QString("up z %1 back z %2").arg(v.cameraUp().z()).arg(v.cameraBack().z())));
        // Zoom toward the cursor: the point under it at the target's depth stays put.
        v.setStandardView("front");
        v.fitAll();
        QVector3D t = v.target();
        QPoint c(600, 200);
        QVector3D under = t + v.cameraRight() * float(c.x() - 400) * v.pixelSize() - v.cameraUp() * float(c.y() - 300) * v.pixelSize();
        QWheelEvent we(QPointF(c), v.mapToGlobal(QPointF(c)), QPoint(), QPoint(0, 240), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
        QCoreApplication::sendEvent(&v, &we);
        QVERIFY(v.distance() < 200);
        QVERIFY2(QLineF(v.toScreen(under), QPointF(c)).length() < 1.0, "zoom moved the point under the cursor");
        // Ortho: the same size at the target; measuring still works.
        QPointF before = v.toScreen(t + v.cameraRight() * 10);
        v.setOrtho(true);
        QVERIFY(QLineF(v.toScreen(t + v.cameraRight() * 10), before).length() < 1.0);
        v.setMode(View3D::Mode::Measure);
        v.setStandardView("top");
        v.clickAt(at(v, {0, 0, 20}), false);
        v.clickAt(at(v, {40, 30, 20}), false);
        QVERIFY2(v.measurement().text.contains("distance 50.000 mm"), qPrintable(v.measurement().text));
    }

    // [UI-H1] The documentation browser: every guide, search, links between guides.
    void help() {
        HelpWindow h;
        QVERIFY(h.currentText().contains("VOCABULARY"));
        QVERIFY(h.visibleTopics().contains("joints") && h.visibleTopics().contains("reference"));
        h.showTopic("joints");
        QVERIFY(h.currentText().startsWith("joints"));
        auto* search = h.findChild<QLineEdit*>();
        search->setText("loft taper");
        QStringList v = h.visibleTopics();
        QVERIFY2(v.contains("sketches") && !v.contains("joints"), qPrintable(v.join(",")));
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
    // [UI-M3, PERF-11] With its revision, a pose moves the home bodies and meshes instead of rebuilding:
    // the same triangles as at home, where a rebuild at the pose puts them (verify mode also compares the
    // geometry with a rebuild and aborts on a difference).
    void sceneAtPoseMovesTheHomeBuild() {
        script::Session ses(Project::newProject(""), {});
        QFile f(QString(ROBOTCAD_SOURCE_DIR) + "/tests/corpus/scripts/pan_tilt.edit.js");
        QVERIFY(f.open(QIODevice::ReadOnly));
        auto r = ses.call("edit", {{"script", QString::fromUtf8(f.readAll())}});
        QVERIFY2(!r.isError, r.text.c_str());
        auto project = ses.revisions().current().project;
        const std::string qn = "pantilt::PanTiltHead";
        std::map<std::string, double> pose;
        {
            eval::ComponentSystem cs(*project, *project->component(qn), project->resolvedFor(qn));
            QVERIFY(cs.solve().converged);
            pose = cs.jointValues();
        }
        QVERIFY(!pose.empty());
        for (auto& [k, v] : pose) v += 0.4;
        std::vector<Problem> problems;
        Scene home = buildScene(*project, qn, problems, nullptr, nullptr, nullptr, project);
        Scene moved = buildScene(*project, qn, problems, &pose, nullptr, nullptr, project);
        Scene rebuilt = buildScene(*project, qn, problems, &pose);   // no revision: built at the pose
        QCOMPARE(moved.bodies.size(), rebuilt.bodies.size());
        QCOMPARE(moved.bodies.size(), home.bodies.size());
        auto box = [](const SceneBody& b) {
            std::array<float, 6> bb{1e9f, 1e9f, 1e9f, -1e9f, -1e9f, -1e9f};
            for (size_t i = 0; i + 2 < b.mesh.positions.size(); i += 3)
                for (int k = 0; k < 3; ++k) {
                    bb[size_t(k)] = std::min(bb[size_t(k)], b.mesh.positions[i + size_t(k)]);
                    bb[size_t(k) + 3] = std::max(bb[size_t(k) + 3], b.mesh.positions[i + size_t(k)]);
                }
            return bb;
        };
        int movedBodies = 0;
        for (size_t i = 0; i < moved.bodies.size(); ++i) {
            const auto &m = moved.bodies[i], &h = home.bodies[i], &b = rebuilt.bodies[i];
            QCOMPARE(m.id, b.id);
            QCOMPARE(m.mesh.indices.size(), h.mesh.indices.size());   // the home triangles, moved
            const auto bm = box(m), bb = box(b), bh = box(h);
            for (int k = 0; k < 6; ++k) QVERIFY2(std::abs(bm[size_t(k)] - bb[size_t(k)]) < 0.2f, m.id.c_str());
            for (int k = 0; k < 6; ++k)
                if (std::abs(bm[size_t(k)] - bh[size_t(k)]) > 0.5f) { ++movedBodies; break; }
        }
        QVERIFY(movedBodies > 0);
        // A second pose moves the kept system again (from the pins of the first): still where a rebuild puts
        // every body, anchor and curve.
        std::map<std::string, double> pose2 = pose;
        for (auto& [k, v] : pose2) v -= 0.9;
        Scene moved2 = buildScene(*project, qn, problems, &pose2, nullptr, nullptr, project);
        Scene rebuilt2 = buildScene(*project, qn, problems, &pose2);
        QCOMPARE(moved2.bodies.size(), rebuilt2.bodies.size());
        for (size_t i = 0; i < moved2.bodies.size(); ++i) {
            const auto bm = box(moved2.bodies[i]), bb = box(rebuilt2.bodies[i]);
            for (int k = 0; k < 6; ++k) QVERIFY2(std::abs(bm[size_t(k)] - bb[size_t(k)]) < 0.2f, moved2.bodies[i].id.c_str());
        }
        QCOMPARE(moved2.anchors.size(), rebuilt2.anchors.size());
        for (size_t i = 0; i < moved2.anchors.size(); ++i) {
            QCOMPARE(moved2.anchors[i].id, rebuilt2.anchors[i].id);
            QVERIFY2((moved2.anchors[i].origin - rebuilt2.anchors[i].origin).length() < 1e-3f, moved2.anchors[i].id.c_str());
        }
        QCOMPARE(moved2.curves.size(), rebuilt2.curves.size());
    }

    // [PERF-13] Children are placed by location, so an edit that leaves the parts alone reuses their meshes
    // (verify mode meshes again and compares every reused mesh).
    void meshesSurviveAnEdit() {
        script::Session ses(Project::newProject(""), {});
        QFile f(QString(ROBOTCAD_SOURCE_DIR) + "/tests/corpus/scripts/pan_tilt.edit.js");
        QVERIFY(f.open(QIODevice::ReadOnly));
        auto r = ses.call("edit", {{"script", QString::fromUtf8(f.readAll())}});
        QVERIFY2(!r.isError, r.text.c_str());
        const std::string qn = "pantilt::PanTiltHead";
        std::vector<Problem> problems;
        Scene before = buildScene(*ses.revisions().current().project, qn, problems);
        r = ses.call("edit", {{"script", "set_doc(\"pantilt::PanTiltHead\", get_outline(\"pantilt::PanTiltHead\").doc + \" \");"}});
        QVERIFY2(!r.isError, r.text.c_str());
        const auto hits = geom::meshCacheHits();
        Scene after = buildScene(*ses.revisions().current().project, qn, problems);
        QCOMPARE(after.bodies.size(), before.bodies.size());
        QVERIFY2(geom::meshCacheHits() > hits, "no mesh was reused");
    }

    // [PRJ-11] File > New Project and Open Project: which folders each takes, and a switch in the running program
    // (a new session and window: nothing of the old project carries over; the MCP server answers for the new one).
    void projectSwitch() {
        QTemporaryDir root;
        const QString a = root.filePath("a"), b = root.filePath("b"), other = root.filePath("other");
        {   // project A, saved, with one Component of its own
            QDir().mkpath(a);
            script::Session ses(Project::newProject(a.toStdString()), {});
            auto r = ses.call("edit", {{"script", "create_component(\"a::Only\", \"Only in A. Origin at its centre.\", {supply_method: \"none\"});"}});
            QVERIFY2(!r.isError, r.text.c_str());
            r = ses.call("save", {});
            QVERIFY2(!r.isError, r.text.c_str());
        }
        QDir().mkpath(b);
        QDir().mkpath(other);
        QFile f(other + "/notes.txt");
        QVERIFY(f.open(QIODevice::WriteOnly));
        f.write("not a project");
        f.close();

        // New: an empty folder or a missing one, nothing else. Open: a folder with project.xml only (an empty one too).
        QVERIFY(ProjectHost::newProjectRefusal(b).isEmpty());
        QVERIFY(ProjectHost::newProjectRefusal(root.filePath("missing")).isEmpty());
        QVERIFY(!ProjectHost::newProjectRefusal(a).isEmpty());
        QVERIFY(!ProjectHost::newProjectRefusal(other).isEmpty());
        QVERIFY(ProjectHost::openProjectRefusal(a).isEmpty());
        QVERIFY(!ProjectHost::openProjectRefusal(b).isEmpty());
        QVERIFY(!ProjectHost::openProjectRefusal(other).isEmpty());
        QVERIFY(!ProjectHost::openProjectRefusal(root.filePath("missing")).isEmpty());

        mcp::McpServer server(nullptr);   // not listening: requests are handed to it directly
        auto elements = [&] {
            QJsonObject call{{"jsonrpc", "2.0"}, {"id", 1}, {"method", "tools/call"},
                             {"params", QJsonObject{{"name", "query"}, {"arguments", QJsonObject{{"script",
                                 "return list_elements().map(e => e.name).join(',');"}}}}}};
            auto fut = server.handle(call);
            fut.waitForFinished();
            return QJsonDocument(fut.result()).toJson(QJsonDocument::Compact);
        };
        ProjectHost host(&server, true);
        QVERIFY(host.open(a).isEmpty());
        QVERIFY(host.window()->windowTitle().contains(a));
        QVERIFY(elements().contains("a::Only"));
        QPointer<MainWindow> oldWindow = host.window();
        QPointer<script::Session> oldSession = host.session();
        QVERIFY(oldWindow->findChild<QAction*>() != nullptr);

        QVERIFY(host.open(b).isEmpty());
        QVERIFY(host.window() != oldWindow.data());
        QVERIFY(host.window()->windowTitle().contains(b));
        QVERIFY(!elements().contains("a::Only"));
        QTRY_VERIFY(oldWindow.isNull());
        QTRY_VERIFY(oldSession.isNull());
        // Back to A: it is read from disk again.
        QVERIFY(host.open(a).isEmpty());
        QVERIFY(elements().contains("a::Only"));
    }

    // [UI-T1, UI-T2] View > Bill of Materials / Print Plan open special tabs that hide every dock; a design
    // tab gets its docks back; a dock reopened in a special tab is remembered for special tabs.
    void specialTabsHideDocks() {
        script::Session ses(Project::newProject(""), {});
        mcp::McpServer server(&ses);   // not listening: the window only shows its address
        MainWindow w(&ses, &server);
        auto action = [&](const QString& text) -> QAction* {
            for (auto* a : w.findChildren<QAction*>())
                if (a->text() == text) return a;
            return nullptr;
        };
        QVERIFY(action("MCP &Monitor"));
        QVERIFY(action("&Bill of Materials"));
        QVERIFY(action("&Print Plan"));
        w.openComponent("Main");
        auto* problems = w.findChild<QDockWidget*>("problems");
        auto* outline = w.findChild<QDockWidget*>("outline");
        QVERIFY(problems && outline);
        QVERIFY(!problems->isHidden() && !outline->isHidden());
        action("&Bill of Materials")->trigger();
        for (auto* d : w.findChildren<QDockWidget*>()) QVERIFY2(d->isHidden(), qPrintable(d->objectName()));
        problems->show();   // reopened inside a special tab
        auto* tabs = w.findChild<QTabWidget*>();
        QVERIFY(tabs);
        tabs->setCurrentIndex(0);   // the design tab
        QVERIFY(!problems->isHidden() && !outline->isHidden());
        action("&Print Plan")->trigger();
        QVERIFY(!problems->isHidden());   // remembered for special tabs
        QVERIFY(outline->isHidden());
        action("&Bill of Materials")->trigger();   // already open: focused, not added again
        int bomTabs = 0;
        for (int i = 0; i < tabs->count(); ++i) bomTabs += tabs->tabText(i) == "Bill of Materials";
        QCOMPARE(bomTabs, 1);
        // [UI-T2] The MCP Monitor hides every dock (it is a special tab: the one reopened there is closed
        // again first); a material tab only the outline and the motion.
        problems->hide();
        tabs->setCurrentIndex(0);
        QVERIFY(!problems->isHidden());
        action("MCP &Monitor")->trigger();
        for (auto* d : w.findChildren<QDockWidget*>()) QVERIFY2(d->isHidden(), qPrintable(d->objectName()));
        auto r = ses.call("edit", {{"script", "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");"}});
        QVERIFY2(!r.isError, r.text.c_str());
        tabs->setCurrentIndex(0);
        w.openMaterial("materials::PLA");
        QVERIFY(outline->isHidden() && w.findChild<QDockWidget*>("motion")->isHidden());
        QVERIFY(!w.findChild<QDockWidget*>("project")->isHidden() && !problems->isHidden());
        tabs->setCurrentIndex(0);
        QVERIFY(!outline->isHidden());
    }

    // [UI-S3] Find in 3D view (outline and BOM): entered down to the item, as double clicks would.
    void findInViewEntersInstances() {
        script::Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", {{"script",
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Plate\", \"A plate. Origin at its centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Plate\", \"body\", \"material\", \"materials::PLA\", \"The plate\");\n"
            "create_sketch(\"p::Plate\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Plate\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_feature(\"p::Plate\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 4, layer: \"body\"}), {doc: \"The slab\"});\n"
            "create_component(\"p::Pair\", \"Two plates. Origin between them.\", {supply_method: \"none\"});\n"
            "add_instance(\"p::Pair\", \"left\", \"p::Plate\", {doc: \"One\"});\n"
            "add_instance(\"p::Pair\", \"right\", \"p::Plate\", {doc: \"Two\"});\n"
            "add_instance(\"Main\", \"pair\", \"p::Pair\", {doc: \"The pair\"});"}});
        QVERIFY2(!r.isError, r.text.c_str());
        mcp::McpServer server(&ses);
        MainWindow w(&ses, &server);
        w.openComponent("Main");
        w.findInView("instance:pair/right/body", false);   // before the scene arrived: done when it does
        QWidget* page = w.findChild<QTabWidget*>()->currentWidget();
        View3D* view = qobject_cast<View3D*>(page) ? qobject_cast<View3D*>(page) : page->findChild<View3D*>();
        QVERIFY(view);
        QTRY_COMPARE(view->context(), std::string("pair/right"));
        w.findInView("instance:pair", true);   // an instance is entered itself
        QCOMPARE(view->context(), std::string("pair"));
        w.findInView("root", false);
        QCOMPARE(view->context(), std::string());
    }

    // [UI-T3] Switching tabs never resizes the window (a special page's minimum size used to grow it).
    void tabSwitchKeepsWindowSize() {
        script::Session ses(Project::newProject(""), {});
        mcp::McpServer server(&ses);
        MainWindow w(&ses, &server);
        w.resize(900, 560);
        w.show();
        w.openComponent("Main");
        QApplication::processEvents();
        const QSize before = w.size();
        for (const QString& name : {"&Bill of Materials", "&Print Plan", "MCP &Monitor"}) {
            for (auto* a : w.findChildren<QAction*>())
                if (a->text() == name) a->trigger();
            QApplication::processEvents();
            QCOMPARE(w.size(), before);
            w.findChild<QTabWidget*>()->setCurrentIndex(0);
            QApplication::processEvents();
            QCOMPARE(w.size(), before);
        }
    }

    // [BOM-9] The BOM tab shows the snapshot: a Component per row with its total, variants below; the banner
    // when the design changed since.
    void bomPanelShowsSnapshot() {
        script::Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", {{"script",
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Plate\", \"A plate. Origin at its centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Plate\", \"body\", \"material\", \"materials::PLA\", \"The plate\");\n"
            "create_sketch(\"p::Plate\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Plate\", \"base\", rectangle(\"outline\", {width: 40, height: 30, centre: [0, 0]}));\n"
            "add_feature(\"p::Plate\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 4, layer: \"body\"}), {doc: \"The slab\"});\n"
            "create_component(\"p::Screw\", \"A bought screw. Origin at its head.\", {supply_method: \"purchased\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (const n of [\"a\", \"b\"]) add_instance(\"Main\", n, \"p::Plate\", {doc: \"A plate\"});\n"
            "for (const n of [\"s1\", \"s2\", \"s3\"]) add_instance(\"Main\", n, \"p::Screw\", {doc: \"A screw\"});"}});
        QVERIFY2(!r.isError, r.text.c_str());
        BomPanel panel(&ses);
        panel.refresh();
        auto* tree = panel.findChild<QTreeWidget*>();
        QVERIFY(tree);
        QCOMPARE(tree->topLevelItemCount(), 0);   // no snapshot yet
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, r.text.c_str());
        panel.refresh();
        QCOMPARE(tree->topLevelItemCount(), 2);
        QStringList rows;
        for (int i = 0; i < tree->topLevelItemCount(); ++i)
            rows << tree->topLevelItem(i)->text(1) + "|" + tree->topLevelItem(i)->text(0) + "|" + tree->topLevelItem(i)->text(2);
        QVERIFY2(rows.contains("p::Plate|2|Manufactured (FDM)") && rows.contains("p::Screw|3|Purchased"), qPrintable(rows.join("; ")));
        QCOMPARE(tree->headerItem()->text(0), QString("Quantity"));
        tree->sortByColumn(0, Qt::DescendingOrder);   // [BOM-9] sortable by a header click
        QCOMPARE(tree->topLevelItem(0)->text(1), QString("p::Screw"));
        tree->sortByColumn(1, Qt::AscendingOrder);
        QCOMPARE(tree->topLevelItem(0)->text(1), QString("p::Plate"));
        QVERIFY(panel.findChildren<QComboBox*>().size() == 1);   // the product picker, no filters
        // [UI-J1] The window's Update is not an MCP call: nothing in the monitor.
        const size_t calls = ses.monitor().size();
        r = ses.submitInternal("update_bom", {{"root", "Main"}}).result();
        QVERIFY2(!r.isError, r.text.c_str());
        QCOMPARE(ses.monitor().size(), calls);
        auto banner = [&] {
            for (auto* l : panel.findChildren<QLabel*>())
                if (l->text().contains("out of date")) return l->isVisibleTo(&panel);
            return false;
        };
        QVERIFY(!banner());
        r = ses.call("edit", {{"script", "set_sketch_values(\"p::Plate\", \"base\", {\"outline.width\": 50});"}});
        if (r.isError) r = ses.call("edit", {{"script", "add_feature(\"p::Plate\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 6, layer: \"body\"}), {replace: true});"}});
        QVERIFY2(!r.isError, r.text.c_str());
        panel.refresh();
        QVERIFY(banner());
        tree->setCurrentItem(tree->topLevelItem(0));   // selecting a part fills the details
        bool detail = false;
        for (auto* l : panel.findChildren<QLabel*>()) detail |= l->text().contains("Volume:");
        QVERIFY(detail);
    }

    // [PLAN-2] The Print Plan tab: a section per group plus Ungrouped; changes from the tab with its own undo.
    void printPlanPanelEdits() {
        script::Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", {{"script",
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Foot\", \"A foot. Origin at its centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Foot\", \"body\", \"material\", \"materials::PLA\", \"The foot\");\n"
            "create_sketch(\"p::Foot\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Foot\", \"base\", rectangle(\"outline\", {width: 20, height: 20, centre: [0, 0]}));\n"
            "add_feature(\"p::Foot\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 5, layer: \"body\"}), {doc: \"The slab\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "for (let i = 0; i < 4; ++i) add_instance(\"Main\", \"foot\" + i, \"p::Foot\", {doc: \"A foot\"});"}});
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("update_bom", {{"root", "Main"}});
        QVERIFY2(!r.isError, r.text.c_str());
        PrintPlanPanel panel(&ses);
        panel.refresh();
        auto* groups = panel.findChild<QListWidget*>("groups");
        auto* parts = panel.findChild<QListWidget*>("parts");
        QVERIFY(groups && parts);
        QCOMPARE(groups->count(), 1);   // Ungrouped only
        QVERIFY(groups->item(0)->text().startsWith("Ungrouped (4)"));
        QCOMPARE(parts->count(), 1);    // its parts: the foot, x4
        QCOMPARE(parts->item(0)->data(Qt::UserRole + 1).toInt(), 4);
        bool ungroupedProblem = false;
        for (auto& p : panel.problems()) ungroupedProblem |= p.code == "part_ungrouped";
        QVERIFY(ungroupedProblem);
        QVERIFY(panel.apply({QVariantMap{{"op", "add_group"}, {"name", "Plate 1"}},
                             QVariantMap{{"op", "move"}, {"part", "p::Foot.body"}, {"to", "Plate 1"}, {"count", 3}}}));
        QApplication::processEvents();
        QCOMPARE(groups->count(), 2);
        panel.selectGroup("Plate 1");
        QCOMPARE(parts->count(), 1);
        QCOMPARE(parts->item(0)->data(Qt::UserRole + 1).toInt(), 3);
        QCOMPARE(ses.bomStore().get("Main")->plan.groups.at(0).entries.at(0).count, 3);
        QVERIFY(ses.unsaved());
        // The export button: "Export" until the group has a file; reset from template in its menu.
        auto* exp = panel.findChild<QToolButton*>("export");
        QVERIFY(exp && exp->text() == "Export" && exp->menu() && !exp->menu()->actions().isEmpty());
        // Back to Ungrouped (what a drop on it does), and an invalid group name is refused by the plan.
        QVERIFY(panel.apply({QVariantMap{{"op", "assign"}, {"part", "p::Foot.body"}, {"group", "Plate 1"}, {"count", 1}}}));
        QCOMPARE(ses.bomStore().get("Main")->plan.groups.at(0).entries.at(0).count, 1);
        QVERIFY(groups->item(0)->text().startsWith("Ungrouped (3)"));
        bom::RootData copy = *ses.bomStore().get("Main");
        bool refused = false;
        try {
            bom::applyPlanOperations(copy, {QVariantMap{{"op", "add_group"}, {"name", "a/b"}}});
        } catch (const Rejection&) {
            refused = true;
        }
        QVERIFY(refused);
    }

    // [SLC-10] Slicing from the Print Plan tab: PrusaSlicer's own G-code, written under a temporary name and renamed;
    // its figures read back. Skipped where PrusaSlicer is not installed.
    void printPlanSlices() {
        if (slicer::command("prusa-slicer").empty()) QSKIP("PrusaSlicer is not installed");
        QTemporaryDir dir;
        script::Session ses(Project::newProject(dir.path().toStdString()), {});
        auto r = ses.call("edit", {{"script",
            "create_material(\"materials::PLA\", \"#E0C060\", \"PLA\");\n"
            "create_component(\"p::Foot\", \"A foot. Origin at its centre.\", {supply_method: \"manufactured\", manufacturing_process: \"fdm\"});\n"
            "declare_layer(\"p::Foot\", \"body\", \"material\", \"materials::PLA\", \"The foot\");\n"
            "create_sketch(\"p::Foot\", \"base\", \"origin.xy\");\n"
            "add_sketch_entity(\"p::Foot\", \"base\", rectangle(\"outline\", {width: 20, height: 20, centre: [0, 0]}));\n"
            "add_feature(\"p::Foot\", extrude(\"slab\", {sketch: \"base\", profile: [\"outline\"], distance: 3, layer: \"body\"}), {doc: \"The slab\"});\n"
            "set_supply_method(\"Main\", \"none\");\n"
            "set_will_generate_bom(\"Main\", true);\n"
            "add_instance(\"Main\", \"foot\", \"p::Foot\", {doc: \"A foot\"});"}});
        QVERIFY2(!r.isError, r.text.c_str());
        QVERIFY(!ses.call("update_bom", {{"root", "Main"}}).isError);
        QVERIFY(!ses.call("edit_print_plan", {{"root", "Main"}, {"operations", QJsonArray{
            QJsonObject{{"op", "add_group"}, {"name", "Feet"}},
            QJsonObject{{"op", "move"}, {"part", "p::Foot.body"}, {"to", "Feet"}}}}}).isError);
        r = ses.call("export_print_plan", {{"root", "Main"}});
        QVERIFY2(!r.isError, r.text.c_str());
        PrintPlanPanel panel(&ses);
        panel.refresh();
        panel.selectGroup("Feet");
        QTRY_VERIFY_WITH_TIMEOUT(!panel.checking(), 60000);
        panel.slice("Feet");
        QVERIFY(panel.slicing());
        QTRY_VERIFY_WITH_TIMEOUT(!panel.slicing(), 120000);
        const QString gcode = dir.filePath("print_plan/Main/Feet.gcode");
        QVERIFY(QFileInfo::exists(gcode));
        QVERIFY(!QFileInfo::exists(dir.filePath("print_plan/Main/Feet.slicing.gcode")));
        QVERIFY(slicer::current().readSummary(gcode.toStdString()));
        QTRY_VERIFY_WITH_TIMEOUT(!panel.checking(), 60000);
        const bom::GroupStatus* st = nullptr;
        for (auto& s2 : panel.statuses()) if (s2.group == "Feet") st = &s2;
        QVERIFY(st && st->project == bom::FileState::Ready && st->output == bom::FileState::Ready);
    }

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
        // [BP-2] A blueprint behind the front view (ortho), its top left marked; and render_view's.
        QImage drawing(400, 300, QImage::Format_ARGB32);
        drawing.fill(Qt::white);
        {
            QPainter p(&drawing);
            p.setPen(QPen(Qt::black, 4));
            p.drawRect(2, 2, 396, 296);
            p.setFont(QFont("Sans", 28));
            p.drawText(QRect(10, 10, 300, 50), Qt::AlignLeft, "TOP LEFT");
            p.drawLine(200, 0, 200, 300);
            p.drawLine(0, 150, 400, 150);
        }
        QString png = dir + "/drawing.png";
        QVERIFY(drawing.save(png));
        auto ab = ses.call("add_blueprint", {{"component", "pantilt::PanTiltHead"}, {"name", "front_drawing"},
                                             {"image", png}, {"on", "front"}, {"width", 160},
                                             {"origin", QJsonArray{0.5, 0.75}}, {"doc", "Test drawing"}});
        QVERIFY2(!ab.isError, ab.text.c_str());
        v.setContext("");
        std::vector<Problem> bpProblems;
        v.setScene(buildScene(*ses.revisions().current().project, "pantilt::PanTiltHead", bpProblems), true);
        v.setOrtho(true);
        v.setStandardView("front");
        v.fitAll();
        QTest::qWait(200);
        QCOMPARE(v.visibleBlueprints().size(), size_t(1));
        QVERIFY(v.grabFramebuffer().save(dir + "/blueprint_view.png"));
        auto rv = ses.call("query", {{"script", "var v = render_view(\"pantilt::PanTiltHead\", {view: \"front\", blueprints: {scene_opacity: 0.6}}); attach(v, \"bp\"); return v;"}});
        QVERIFY2(!rv.images.empty(), rv.text.c_str());
        QFile out(dir + "/blueprint_render.png");
        QVERIFY(out.open(QIODevice::WriteOnly));
        out.write(rv.images[0].png);
        out.close();
        QVERIFY(v.lookAtBlueprint("front_drawing") && v.viewName() == "front");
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
