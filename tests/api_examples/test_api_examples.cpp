// [TEST-4] Every describe_api example runs on every build, from a fresh project.
#include "api/Registry.h"
#include "script/Session.h"

#include <QtTest>

using namespace rc;

class TestApiExamples : public QObject {
    Q_OBJECT
private slots:
    void everyExampleRuns() {
        int count = 0;
        for (auto& f : api::Registry::instance().all()) {
            script::Session ses(Project::newProject(""), {});
            if (!f.setup.empty()) {
                auto r = ses.call("edit", {{"script", QString::fromStdString(f.setup)}});
                QVERIFY2(!r.isError, (f.name + " setup failed:\n" + r.text).c_str());
            }
            auto r = ses.call(f.readOnly ? "query" : "edit", {{"script", QString::fromStdString(f.example)}});
            QVERIFY2(!r.isError, (f.name + " example failed:\n" + r.text).c_str());
            ++count;
        }
        QVERIFY(count > 70);
    }
};

QTEST_MAIN(TestApiExamples)
#include "test_api_examples.moc"
