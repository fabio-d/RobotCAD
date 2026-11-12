// Solver and diagnostics on sketches: DOF reports, redundancy, conflicts,
// candidates, affinity, unreliable counts, no-solution, moving free elements.
#include "eval/ComponentSystem.h"
#include "eval/Validate.h"

#include <QtTest>
#include <cmath>

using namespace rc;
using namespace rc::eval;

namespace {

Project baseProject() {
    Project p = Project::newProject("");
    Component& c = p.editComponent("Main");
    Sketch s;
    s.name = "section";
    c.sketches.push_back(s);
    return p;
}

void addEntity(Project& p, const std::string& name, EntityKind k, std::vector<double> start) {
    Component& c = p.editComponent("Main");
    SketchEntity e;
    e.name = name;
    e.kind = k;
    e.start = std::move(start);
    c.sketch("section")->entities.push_back(e);
    c.sortMembers();
    resolveComponent(p, "Main");
}

void addDimension(Project& p, const std::string& name, double v) {
    Component& c = p.editComponent("Main");
    Dimension d;
    d.name = name;
    d.unit = "mm";
    d.defaultValue = v;
    c.dimensions.push_back(d);
    c.sortMembers();
    resolveComponent(p, "Main");
}

Constraint con(const std::string& name, const std::string& type, std::vector<std::string> refs,
               const std::string& value = {}) {
    Constraint c;
    c.name = name;
    c.type = type;
    c.refs = std::move(refs);
    c.value = value;
    return c;
}

ChangeOutcome add(Project& p, const Constraint& c, Choice ch = {}) { return addConstraint(p, "Main", "section", c, ch); }

double val(const Project& p, const std::string& path) { return p.resolvedFor("Main").values.at(path); }

QString msgOf(const std::function<void()>& f) {
    try {
        f();
    } catch (const Rejection& r) {
        return QString::fromStdString(r.problem.message + " | " + r.problem.hint);
    } catch (const ProposalAbort& a) {
        return "PROPOSAL: " + QString::fromStdString(a.proposal.reason);
    }
    return "NO ERROR";
}

} // namespace

class TestSolver : public QObject {
    Q_OBJECT
private slots:
    void circleDofAndSharedRadius() {
        Project p = baseProject();
        addDimension(p, "radius", 10);
        addEntity(p, "outline", EntityKind::Circle, {1, 2, 5});
        auto out = add(p, con("centred", "coincident", {"outline.centre", "origin"}));
        QCOMPARE(out.removed, 2);
        QCOMPARE(out.dof.designDof, 2); // circle radius + dimension radius
        QCOMPARE(val(p, "section.outline.centre.x"), 0.0);
        out = add(p, con("radius_is_dimension", "equation", {}, "outline.radius = radius"));
        QCOMPARE(out.removed, 1);
        QCOMPARE(out.dof.designDof, 1);
        QCOMPARE(int(out.dof.groups.size()), 1);
        QVERIFY2(QString::fromStdString(out.dof.groups[0].text).contains("radius"), out.dof.groups[0].text.c_str());
        // Shared unknown: bit-identical [DIM-4]; the dimension's value wins as representative.
        QCOMPARE(val(p, "section.outline.radius"), val(p, "radius"));
        QCOMPARE(val(p, "radius"), 10.0);
    }

    void fullyRedundantRejected() {
        Project p = baseProject();
        addEntity(p, "l", EntityKind::Line, {0, 0, 10, 1});
        add(p, con("level", "horizontal", {"l"}));
        auto m = msgOf([&] { add(p, con("level_again", "horizontal", {"l"})); });
        QVERIFY2(m.contains("removes 0 of 1") && m.contains("`level`"), qPrintable(m));
    }

    void partlyRedundantNamesTheOther() {
        // [RED-2, RED-3] "removes 1 of 2; 1 already fixed by ..."
        Project p = baseProject();
        addEntity(p, "a", EntityKind::Point, {0, 0});
        addEntity(p, "b", EntityKind::Point, {5, 1});
        add(p, con("same_height", "horizontal", {"a", "b"}));
        auto m = msgOf([&] { add(p, con("joined", "coincident", {"a", "b"})); });
        QVERIFY2(m.contains("removes 1 of 2") && m.contains("1 already fixed by `same_height`"), qPrintable(m));
        QVERIFY2(!m.contains("conflicts"), qPrintable(m));   // they can both hold: redundant, not conflicting
    }

    void conflictReportedWithSet() {
        Project p = baseProject();
        addEntity(p, "a", EntityKind::Point, {0, 0});
        addEntity(p, "b", EntityKind::Point, {5, 0});
        add(p, con("a_fixed", "coincident", {"a", "origin"}));
        add(p, con("b_level", "horizontal", {"a", "b"}));
        add(p, con("span", "distance", {"a", "b"}, "10mm"));
        auto m = msgOf([&] { add(p, con("span2", "distance", {"a", "b"}, "20mm")); });
        QVERIFY2(m.contains("conflicts") && m.contains("`span`"), qPrintable(m));
    }

    void distanceZeroRejected() {
        Project p = baseProject();
        addEntity(p, "a", EntityKind::Point, {0, 0});
        addEntity(p, "b", EntityKind::Point, {5, 0});
        auto m = msgOf([&] { add(p, con("d", "distance", {"a", "b"}, "0mm")); });
        QVERIFY2(m.contains("coincident"), qPrintable(m));
    }

    void unitMismatchRejected() {
        Project p = baseProject();
        addEntity(p, "a", EntityKind::Point, {0, 0});
        addEntity(p, "b", EntityKind::Point, {5, 0});
        auto m = msgOf([&] { add(p, con("d", "distance", {"a", "b"}, "30deg")); });
        QVERIFY2(m.contains("must be in mm"), qPrintable(m));
    }

    void tangentGivesTwoCandidatesAndChoiceIsStable() {
        Project p = baseProject();
        addEntity(p, "hub", EntityKind::Circle, {0, 0, 10});
        addEntity(p, "edge", EntityKind::Line, {-20, 12, 20, 12});
        add(p, con("hub_fixed", "coincident", {"hub.centre", "origin"}));
        add(p, con("hub_size", "radius", {"hub"}, "10mm"));
        add(p, con("edge_level", "horizontal", {"edge"}));
        Project before = p;
        Proposal first;
        try {
            add(p, con("touch", "tangent", {"edge", "hub"}));
            QFAIL("expected a proposal");
        } catch (const ProposalAbort& a) {
            first = a.proposal;
        }
        QCOMPARE(int(first.candidates.size()), 2);
        QCOMPARE(QString::fromStdString(first.candidates[0].id), QString("A"));
        // Nothing applied.
        QVERIFY(p.resolvedFor("Main") == before.resolvedFor("Main"));
        // Ids are stable across runs [SCR-6].
        try { add(p, con("touch", "tangent", {"edge", "hub"})); } catch (const ProposalAbort& a) {
            QCOMPARE(a.proposal.candidates[1].description, first.candidates[1].description);
        }
        Choice ch;
        ch.candidate = "B";
        add(p, con("touch", "tangent", {"edge", "hub"}), ch);
        double y = val(p, "section.edge.start.y");
        QVERIFY(std::abs(std::abs(y) - 10) < 1e-9);
        // The chosen branch persists through later solves [AMB-8]: re-solve keeps it.
        resolveComponent(p, "Main");
        QCOMPARE(val(p, "section.edge.start.y"), y);
    }

    void affinityPicksBranch() {
        Project p = baseProject();
        addEntity(p, "hub", EntityKind::Circle, {0, 0, 10});
        addEntity(p, "edge", EntityKind::Line, {-20, 3, 20, 3});
        add(p, con("hub_fixed", "coincident", {"hub.centre", "origin"}));
        add(p, con("hub_size", "radius", {"hub"}, "10mm"));
        add(p, con("edge_level", "horizontal", {"edge"}));
        Choice ch;
        ch.affinity = "-edge.start.y";   // keep the edge above the hub
        add(p, con("touch", "tangent", {"edge", "hub"}), ch);
        QVERIFY(std::abs(val(p, "section.edge.start.y") - 10) < 1e-9);
        // The affinity leaves no trace in the design.
        auto& cs = p.component("Main")->sketch("section")->constraints;
        QCOMPARE(QString::fromStdString(cs.back().value), QString(""));
    }

    void bezierTangentToCircleClockwiseCandidates() {
        Project p = baseProject();
        addEntity(p, "hub_outline", EntityKind::Circle, {0, 0, 8});
        addEntity(p, "finger_top", EntityKind::Bezier, {8, 2, 20, 6, 35, 6, 50, 4});
        add(p, con("hub_fixed", "coincident", {"hub_outline.centre", "origin"}));
        try {
            add(p, con("leaves_hub", "tangent", {"finger_top", "hub_outline"}));
            QFAIL("expected a proposal");
        } catch (const ProposalAbort& a) {
            QCOMPARE(int(a.proposal.candidates.size()), 2);
            QVERIFY(QString::fromStdString(a.proposal.candidates[0].description).contains("counter-clockwise"));
            QVERIFY(QString::fromStdString(a.proposal.candidates[1].description).contains("clockwise"));
        }
    }

    void unreliableCountAtTangentCircles() {
        // [DIAG-6] A point on two circles that happen to be tangent.
        Project p = baseProject();
        addEntity(p, "c1", EntityKind::Circle, {-5, 0, 5});
        addEntity(p, "c2", EntityKind::Circle, {5, 0, 5});
        addEntity(p, "pt", EntityKind::Point, {0, 0.1});
        for (auto [n, t, r, v] : std::vector<std::tuple<const char*, const char*, std::vector<std::string>, const char*>>{
                 {"c1_x", "horizontal", {"c1.centre", "origin"}, ""},
                 {"c2_x", "horizontal", {"c2.centre", "origin"}, ""},
                 {"c1_r", "radius", {"c1"}, "5mm"},
                 {"c2_r", "radius", {"c2"}, "5mm"},
                 {"c1_at", "distance", {"origin", "c1.centre"}, "5mm"},
                 {"c2_at", "distance", {"origin", "c2.centre"}, "5mm"}}) {
            Choice ch;
            ch.candidate = "A";
            try { add(p, con(n, t, r, v)); } catch (const ProposalAbort&) { add(p, con(n, t, r, v), ch); }
        }
        add(p, con("on_c1", "point_on_curve", {"pt", "c1"}));
        ChangeOutcome out;
        try {
            out = add(p, con("on_c2", "point_on_curve", {"pt", "c2"}));
        } catch (const Rejection& r) {
            QFAIL(r.problem.message.c_str());
        }
        QVERIFY2(out.dof.unreliable, out.dof.text("Main").c_str());
        QVERIFY(QString::fromStdString(out.dof.unreliableReason).contains("unreliable"));
    }

    void noSolutionWording() {
        Project p = baseProject();
        addEntity(p, "c1", EntityKind::Circle, {-20, 0, 5});
        addEntity(p, "c2", EntityKind::Circle, {20, 0, 5});
        addEntity(p, "pt", EntityKind::Point, {0, 1});
        Choice A;
        A.candidate = "A";
        add(p, con("c1_y", "horizontal", {"c1.centre", "origin"}));
        try { add(p, con("c1_x", "distance", {"origin", "c1.centre"}, "20mm")); } catch (const ProposalAbort&) { add(p, con("c1_x", "distance", {"origin", "c1.centre"}, "20mm"), A); }
        add(p, con("c1_r", "radius", {"c1"}, "5mm"));
        add(p, con("c2_y", "horizontal", {"c2.centre", "origin"}));
        try { add(p, con("c2_x", "distance", {"origin", "c2.centre"}, "20mm")); } catch (const ProposalAbort&) { add(p, con("c2_x", "distance", {"origin", "c2.centre"}, "20mm"), A); }
        add(p, con("c2_r", "radius", {"c2"}, "5mm"));
        add(p, con("on_c1", "point_on_curve", {"pt", "c1"}));
        auto m = msgOf([&] { add(p, con("on_c2", "point_on_curve", {"pt", "c2"})); });
        QVERIFY2(m.contains("no solution found") && m.contains("does not prove"), qPrintable(m));
    }

    void moveFreeElementAndRefuseDetermined() {
        Project p = baseProject();
        addEntity(p, "a", EntityKind::Point, {0, 0});
        add(p, con("a_level", "horizontal", {"a", "origin"}));
        moveUnknown(p, "Main", "section.a.x", 7.5, {});
        QCOMPARE(val(p, "section.a.x"), 7.5);
        auto m = msgOf([&] { moveUnknown(p, "Main", "section.a.y", 3, {}); });
        QVERIFY2(m.contains("determined"), qPrintable(m));
    }

    void coupledFreedomIsAGroup() {
        Project p = baseProject();
        addDimension(p, "a", 10);
        addDimension(p, "b", 20);
        Component& c = p.editComponent("Main");
        (void)c;
        auto out = addConstraint(p, "Main", "", con("total", "equation", {}, "a + b = 100mm"), {});
        QCOMPARE(out.dof.designDof, 1);
        QCOMPARE(int(out.dof.groups.size()), 1);
        QVERIFY2(QString::fromStdString(out.dof.groups[0].text).contains("1 free DOF among `a`, `b`"),
                 out.dof.groups[0].text.c_str());
        QCOMPARE(val(p, "a") + val(p, "b"), 100.0);
    }

    void freeDimensionMovedNeedsConfirmation() {
        // [AMB-6] Moving a free dimension that the edit did not target.
        Project p = baseProject();
        addDimension(p, "a", 10);
        addDimension(p, "b", 20);
        addDimension(p, "c", 5);
        addConstraint(p, "Main", "", con("total", "equation", {}, "a + b + c = 100mm"), {});
        // b = 150 mm cannot hold with a and c where they are: a (free, not targeted) moves.
        auto m = msgOf([&] { addConstraint(p, "Main", "", con("link", "equation", {}, "b = 150mm"), {}); });
        QVERIFY2(m.startsWith("PROPOSAL") && m.contains("`a` moved"), qPrintable(m));
    }

    void untargetedDimensionStaysWhenPossible() {
        Project p = baseProject();
        addDimension(p, "a", 10);
        addDimension(p, "b", 20);
        addDimension(p, "c", 5);
        addConstraint(p, "Main", "", con("total", "equation", {}, "a + b = 100mm"), {});
        double a0 = val(p, "a"), b0 = val(p, "b");
        // c * 2 = b can hold by moving c alone: a stays exactly where it is.
        addConstraint(p, "Main", "", con("link", "equation", {}, "c * 2 = b"), {});
        QVERIFY(val(p, "a") == a0);                       // not named by the change: bit for bit
        QVERIFY(std::fabs(val(p, "b") - b0) < 1e-9);       // named: may be polished by the solve
        QVERIFY(std::fabs(val(p, "c") - b0 / 2) < 1e-9);
    }

    void definitionIsOneWay() {
        Project p = baseProject();
        addDimension(p, "a", 10);
        addDimension(p, "b", 20);
        addDimension(p, "c", 0);
        auto out = addConstraint(p, "Main", "", con("c_def", "equation", {}, "c := a + b"), {});
        QCOMPARE(out.dof.designDof, 2);   // a and b still free; c is defined
    }

    void parameterCannotDependOnDimension() {
        Project p = baseProject();
        addDimension(p, "length", 100);
        Component& c = p.editComponent("Main");
        Parameter par;
        par.name = "count";
        par.type = "number";
        par.defaultText = "length / 10mm";
        c.parameters.push_back(par);
        auto m = msgOf([&] { bindParameters(*p.component("Main")); });
        QVERIFY2(m.contains("EVAL-2"), qPrintable(m));
    }
};

QTEST_GUILESS_MAIN(TestSolver)
#include "test_solver.moc"
