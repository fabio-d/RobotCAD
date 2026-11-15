// MCP protocol: initialize, tools/list, tools/call with images, errors, serial application.
#include "mcp/McpServer.h"

#include <QJsonArray>
#include <QtTest>

using namespace rc;

namespace {
QJsonObject wait(QFuture<QJsonObject> f) {
    while (!f.isFinished()) QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
    return f.result();
}
QJsonObject req(int id, const char* method, QJsonObject params = {}) {
    return {{"jsonrpc", "2.0"}, {"id", id}, {"method", method}, {"params", params}};
}
} // namespace

class TestMcp : public QObject {
    Q_OBJECT
private slots:
    void initializeAndList() {
        script::Session ses(Project::newProject(""), {});
        mcp::McpServer srv(&ses);
        auto r = wait(srv.handle(req(1, "initialize", {{"protocolVersion", "2025-03-26"}})));
        QCOMPARE(r["result"].toObject()["protocolVersion"].toString(), QString("2025-03-26"));
        QVERIFY(r["result"].toObject()["instructions"].toString().contains("VOCABULARY"));
        r = wait(srv.handle(req(2, "tools/list")));
        auto tools = r["result"].toObject()["tools"].toArray();
        QCOMPARE(tools.size(), 15);   // ... export_mesh [EXM-1], update_bom [BOM-8], edit_print_plan, set_part_note [PLAN-2], export_print_plan [PLAN-5], export_laser [LASER-1]
        for (auto t : tools) {
            auto o = t.toObject();
            QVERIFY(!o["description"].toString().isEmpty());
            if (o["name"] == "query") QVERIFY(o["annotations"].toObject()["readOnlyHint"].toBool());
            if (o["name"] == "edit") QVERIFY(!o["annotations"].toObject()["readOnlyHint"].toBool());
        }
        // Notifications get no response.
        QVERIFY(wait(srv.handle({{"jsonrpc", "2.0"}, {"method", "notifications/initialized"}})).isEmpty());
        r = wait(srv.handle(req(3, "nonsense")));
        QCOMPARE(r["error"].toObject()["code"].toInt(), -32601);
    }

    void callsAndImages() {
        script::Session ses(Project::newProject(""), {});
        mcp::McpServer srv(&ses);
        auto r = wait(srv.handle(req(1, "tools/call", {{"name", "edit"}, {"arguments", QJsonObject{{"script",
            "create_sketch(\"Main\", \"p\", \"origin.xy\");\nadd_sketch_entity(\"Main\", \"p\", circle(\"rim\", {radius: 4}));"}}}})));
        auto res = r["result"].toObject();
        QVERIFY(!res["isError"].toBool());
        r = wait(srv.handle(req(2, "tools/call", {{"name", "query"}, {"arguments", QJsonObject{{"script",
            "attach(render_sketch(\"Main\", \"p\"), \"rim\"); return 'done';"}}}})));
        auto content = r["result"].toObject()["content"].toArray();
        QCOMPARE(content[0].toObject()["text"].toString(), QString("done"));
        QCOMPARE(content[2].toObject()["type"].toString(), QString("image"));
        QCOMPARE(content[2].toObject()["mimeType"].toString(), QString("image/png"));
        // A failing script is a tool result with isError, not a protocol error.
        r = wait(srv.handle(req(3, "tools/call", {{"name", "query"}, {"arguments", QJsonObject{{"script", "throw 1;"}}}})));
        QVERIFY(r["result"].toObject()["isError"].toBool());
        r = wait(srv.handle(req(4, "tools/call", {{"name", "commit_revision"}, {"arguments", QJsonObject{}}})));
        QCOMPARE(r["error"].toObject()["code"].toInt(), -32602);
        // Every call is in the monitor [MCP-3].
        QCOMPARE(int(ses.monitor().size()), 3);
        QCOMPARE(ses.monitor()[0].revisionId, 2);
    }

    void parallelCallsAreSerial() {
        // [MCP-2] Calls sent together are applied one at a time.
        script::Session ses(Project::newProject(""), {});
        mcp::McpServer srv(&ses);
        QList<QFuture<QJsonObject>> fs;
        for (int i = 0; i < 6; ++i)
            fs.push_back(srv.handle(req(i, "tools/call", {{"name", "edit"}, {"arguments", QJsonObject{{"script",
                QString("declare_dimension(\"Main\", \"d%1\", \"mm\", 1, \"Test %1\");").arg(i)}}}})));
        // [MCP-5] Only two are taken (one running, one waiting); the rest are refused at once.
        int applied = 0, busy = 0;
        for (auto& f : fs) {
            QJsonObject r = wait(f)["result"].toObject();
            if (!r["isError"].toBool()) ++applied;
            else if (r["content"].toArray()[0].toObject()["text"].toString().contains("Try again in 30 seconds")) ++busy;
        }
        QCOMPARE(applied, script::Session::kMaxPendingMcp);
        QCOMPARE(busy, 6 - script::Session::kMaxPendingMcp);
        QCOMPARE(int(ses.revisions().all().size()), 1 + script::Session::kMaxPendingMcp);
        QCOMPARE(int(ses.revisions().current().project->component("Main")->dimensions.size()), script::Session::kMaxPendingMcp);
    }

    void cancellation() {
        // [MCP-4] A cancellation that arrives after an edit was applied is reported in
        // the next reply, with the revision; a cancelled call that has not run is skipped.
        script::Session ses(Project::newProject(""), {});
        mcp::McpServer srv(&ses);
        auto r = wait(srv.handle(req(7, "tools/call", {{"name", "edit"}, {"arguments", QJsonObject{{"script",
            "declare_dimension(\"Main\", \"a\", \"mm\", 1, \"A\");"}}}})));
        QVERIFY(!r["result"].toObject()["isError"].toBool());
        QVERIFY(wait(srv.handle({{"jsonrpc", "2.0"}, {"method", "notifications/cancelled"},
                                 {"params", QJsonObject{{"requestId", 7}}}})).isEmpty());
        r = wait(srv.handle(req(8, "tools/call", {{"name", "query"}, {"arguments", QJsonObject{{"script", "return 1;"}}}})));
        QString text = r["result"].toObject()["content"].toArray()[0].toObject()["text"].toString();
        QVERIFY2(text.contains("notice: the call you cancelled (request 7)") && text.contains("revision #2"), qPrintable(text));
        // Only once.
        r = wait(srv.handle(req(9, "tools/call", {{"name", "query"}, {"arguments", QJsonObject{{"script", "return 1;"}}}})));
        QVERIFY(!r["result"].toObject()["content"].toArray()[0].toObject()["text"].toString().contains("notice"));
        // Cancelled before running: skipped, nothing applied.
        ses.noteCancelled("10");
        r = wait(srv.handle(req(10, "tools/call", {{"name", "edit"}, {"arguments", QJsonObject{{"script",
            "declare_dimension(\"Main\", \"b\", \"mm\", 1, \"B\");"}}}})));
        QVERIFY(r["result"].toObject()["content"].toArray()[0].toObject()["text"].toString().contains("Cancelled"));
        QVERIFY(!ses.revisions().current().project->component("Main")->dimension("b"));
    }
};

QTEST_MAIN(TestMcp)
#include "test_mcp.moc"
