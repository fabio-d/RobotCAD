// Scripts and sandbox [SCR-*, SBX-*], replies and documentation tools.
#include "api/Registry.h"
#include "io/ProjectIO.h"
#include "script/Session.h"

#include <QDir>
#include <QJsonArray>
#include <QSignalSpy>
#include <QtTest>

using namespace rc;
using namespace rc::script;

namespace {
QJsonObject s(const char* text) { return QJsonObject{{"script", QString::fromUtf8(text)}}; }

std::map<std::string, std::string> files(Session& ses) { return io::projectFiles(*ses.revisions().current().project); }

QString txt(const ToolReply& r) { return QString::fromStdString(r.text); }
} // namespace

class TestSandbox : public QObject {
    Q_OBJECT
private slots:
    void editIsAllOrNothing() {
        Session ses(Project::newProject(""), {});
        auto before = files(ses);
        auto r = ses.call("edit", s("create_component(\"shapes::A\", \"A test Component\");\n"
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
            "create_component(\"shapes::Peg\", \"A peg\");\n"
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
        r = ses.call("edit", s("set_constraint_value(\"Main\", \"fix_lift\", \"lift = 5mm\");"));
        if (r.isError) r = ses.call("edit", s("remove_member(\"Main\", \"constraint\", \"fix_lift\");\n"
                                              "add_constraint(\"Main\", equation(\"lift = 5mm\", {name: \"fix_lift\"}));"));
        QVERIFY2(!r.isError, r.text.c_str());
        r = ses.call("query", s("return check_design(\"Main\").problems.filter(p => p.code == \"interference\").length;"));
        QCOMPARE(txt(r), QString("0"));
    }

    void mutatingFunctionsDoNotExistInQuery() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("query", s("create_component(\"X\", \"doc\");"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("create_component is not defined") && txt(r).contains("only in `edit`"), qPrintable(txt(r)));
        r = ses.call("query", s("return typeof add_constraint + typeof get_outline;"));
        QCOMPARE(txt(r), QString("undefinedfunction"));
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
                                    "try { create_component(\"Main\", \"duplicate\"); } catch (e) { code = e.code; }\n"
                                    "declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");\nreturn code;"));
        QVERIFY2(!r.isError, qPrintable(txt(r)));
        QVERIFY2(txt(r).contains("caught at line 2") && txt(r).contains("already exists"), qPrintable(txt(r)));
        QVERIFY(ses.revisions().current().project->component("Main")->dimension("a"));
        QCOMPARE(int(ses.revisions().all().size()), 2);
        // Not caught: the script is aborted as before.
        r = ses.call("edit", s("declare_dimension(\"Main\", \"b\", \"mm\", 1, \"B\");\n"
                               "create_component(\"Main\", \"duplicate\");"));
        QVERIFY(r.isError);
        QVERIFY2(txt(r).contains("line 2") && txt(r).contains("nothing applied"), qPrintable(txt(r)));
        QVERIFY(!ses.revisions().current().project->component("Main")->dimension("b"));
        // Caught, then the script fails on its own: the rejection is not reported as the cause.
        r = ses.call("edit", s("try { create_component(\"Main\", \"x\"); } catch (e) {}\nthrow \"mine\";"));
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

    void jointRangeCanBeChanged() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_component(\"Arm\", \"A plate. Origin at its pivot, Z up.\");\n"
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
            "create_component(\"shapes::Plate\", \"Plate, origin at a corner\");\n"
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
                                    "create_component(\"parts::Plate\", \"A plate\");\n"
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
        QVERIFY(!QDir(dir.filePath("parts")).exists());               // emptied, gone
        QVERIFY(!QDir(dir.filePath("hardware/fasteners")).exists());
        QVERIFY(QFile::exists(dir.filePath("hardware/Plate.component.xml")));
    }

    // A child's error is listed once, not again for the Component that contains it (both edited).
    void childErrorsListedOnce() {
        Session ses(Project::newProject(""), {});
        auto r = ses.call("edit", s(
            "create_material(\"m::Al\", \"#C0C0C0\", \"Aluminium\");\n"
            "create_component(\"p::Plate\", \"A plate\");\n"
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
