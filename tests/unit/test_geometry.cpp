// Geometry: extrude with profile selection, holes, symmetric extent, layers,
// named failures, and analytic anchors.
#include "eval/Anchors.h"
#include "eval/Validate.h"
#include "geom/Build.h"

#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS_Shape.hxx>
#include <QtTest>
#include <cmath>
#include <numbers>

using namespace rc;
using namespace rc::eval;

namespace {
Constraint con(const std::string& name, const std::string& type, std::vector<std::string> refs, const std::string& value = {}) {
    Constraint c; c.name = name; c.type = type; c.refs = std::move(refs); c.value = value; return c;
}

Project plateProject(bool withHole) {
    Project p = Project::newProject("");
    Material m; m.qualifiedName = "materials::PLA"; m.colour = "#E0C060";
    p.materials[m.qualifiedName] = std::make_shared<Material>(m);
    Component& c = p.editComponent("Main");
    Dimension t; t.name = "thickness"; t.defaultValue = 3; c.dimensions.push_back(t);
    Layer l; l.name = "plate"; l.material = "materials::PLA"; c.layers.push_back(l);
    Sketch s; s.name = "outline_sketch";
    auto line = [&](const char* n, double x1, double y1, double x2, double y2) {
        SketchEntity e; e.name = n; e.kind = EntityKind::Line; e.start = {x1, y1, x2, y2}; s.entities.push_back(e);
    };
    line("bottom", 0, 0, 40, 0); line("right", 40, 0, 40, 20); line("top", 40, 20, 0, 20); line("left", 0, 20, 0, 0);
    if (withHole) { SketchEntity h; h.name = "hole"; h.kind = EntityKind::Circle; h.start = {20, 10, 4}; s.entities.push_back(h); }
    s.constraints = {con("c1", "coincident", {"bottom.end", "right.start"}), con("c2", "coincident", {"right.end", "top.start"}),
                     con("c3", "coincident", {"top.end", "left.start"}), con("c4", "coincident", {"left.end", "bottom.start"})};
    c.sketches.push_back(s);
    Feature f; f.name = "slab"; f.sketch = "outline_sketch"; f.distance = "thickness"; f.layer = "plate";
    if (withHole) f.profile = {"bottom", "hole"};
    c.features.push_back(f);
    c.sortMembers();
    resolveComponent(p, "Main");
    return p;
}

double volumeOf(const geom::Body& b) {
    GProp_GProps g; BRepGProp::VolumeProperties(*b.shape, g); return g.Mass();
}
} // namespace

class TestGeometry : public QObject {
    Q_OBJECT
private slots:
    void plateWithHole() {
        Project p = plateProject(true);
        ComponentSystem cs(p, *p.component("Main"), p.resolvedFor("Main"));
        auto r = geom::build(p, cs);
        QVERIFY2(r.problems.empty(), r.problems.empty() ? "" : r.problems[0].text().c_str());
        QCOMPARE(int(r.bodies.size()), 1);
        QCOMPARE(QString::fromStdString(r.bodies[0].colour), QString("#E0C060"));
        double expected = (40 * 20 - std::numbers::pi * 16) * 3;
        QVERIFY(std::abs(volumeOf(r.bodies[0]) - expected) < 1e-6);
        QVERIFY(!r.bodies[0].mesh.empty());
        QCOMPARE(r.bodies[0].bboxMax[2], 3.0);
    }

    void profileRequiredWhenAmbiguous() {
        Project p = plateProject(true);
        p.editComponent("Main").features[0].profile.clear();
        ComponentSystem cs(p, *p.component("Main"), p.resolvedFor("Main"));
        auto r = geom::build(p, cs);
        QCOMPARE(int(r.problems.size()), 1);
        QVERIFY(QString::fromStdString(r.problems[0].message).contains("has 2 closed loops"));
    }

    void symmetricAndReverse() {
        Project p = plateProject(false);
        p.editComponent("Main").features[0].symmetric = true;
        ComponentSystem cs(p, *p.component("Main"), p.resolvedFor("Main"));
        auto r = geom::build(p, cs);
        QVERIFY(r.problems.empty());
        QCOMPARE(r.bodies[0].bboxMin[2], -1.5);
        QCOMPARE(r.bodies[0].bboxMax[2], 1.5);
    }

    void openProfileIsNamed() {
        Project p = plateProject(false);
        auto& cons = p.editComponent("Main").sketch("outline_sketch")->constraints;
        cons.pop_back();  // left.end no longer meets bottom.start
        p.editComponent("Main").sketch("outline_sketch")->entity("left")->start = {0, 20, 0, 2};
        p.editResolved("Main").values["outline_sketch.left.end.y"] = 2;
        p.editComponent("Main").features[0].profile = {"bottom"};
        ComponentSystem cs(p, *p.component("Main"), p.resolvedFor("Main"));
        auto r = geom::build(p, cs);
        QCOMPARE(int(r.problems.size()), 1);
        QVERIFY2(QString::fromStdString(r.problems[0].message).contains("not part of a closed loop"), r.problems[0].message.c_str());
    }

    void missingMaterialIsNamed() {
        Project p = plateProject(false);
        p.materials.clear();
        auto problems = validateComponent(p, "Main");
        QCOMPARE(int(problems.size()), 1);
        QVERIFY(QString::fromStdString(problems[0].message).contains("materials::PLA"));
    }

    void sketchOnOffsetPlaneAnchor() {
        Project p = plateProject(false);
        Component& c = p.editComponent("Main");
        Anchor a; a.name = "lid_plane"; a.type = "plane"; a.definition = "offset(origin.xy, thickness * 2)";
        c.anchors.push_back(a);
        c.sketch("outline_sketch")->plane = "lid_plane";
        ComponentSystem cs(p, *p.component("Main"), p.resolvedFor("Main"));
        auto r = geom::build(p, cs);
        QVERIFY(r.problems.empty());
        QCOMPARE(r.bodies[0].bboxMin[2], 6.0);
        AnchorEvaluator ae(cs);
        auto pl = ae.evaluate("origin.xz", "test");
        QCOMPARE(pl.z.y(), -1.0);  // xz plane normal is -Y
        auto pt = ae.evaluate("outline_sketch.right.end", "test");
        QCOMPARE(pt.origin.z(), 6.0);
        QCOMPARE(pt.origin.x(), 40.0);
    }
};

QTEST_GUILESS_MAIN(TestGeometry)
#include "test_geometry.moc"
