#include "mcp/McpServer.h"

#include <QHttpServerRequest>
#include <QHttpServerResponse>
#include <QJsonArray>
#include <QJsonDocument>
#include <QUrl>
#include <QtConcurrent/QtConcurrent>

namespace rc::mcp {

namespace {

const char* kSupportedVersions[] = {"2025-06-18", "2025-03-26", "2024-11-05"};

QJsonObject rpcResult(const QJsonValue& id, const QJsonObject& result) {
    return {{"jsonrpc", "2.0"}, {"id", id}, {"result", result}};
}

QJsonObject rpcError(const QJsonValue& id, int code, const QString& message) {
    return {{"jsonrpc", "2.0"}, {"id", id}, {"error", QJsonObject{{"code", code}, {"message", message}}}};
}

QHttpServerResponse jsonResponse(const QJsonDocument& doc, QHttpServerResponder::StatusCode status = QHttpServerResponder::StatusCode::Ok) {
    return QHttpServerResponse("application/json", doc.toJson(QJsonDocument::Compact), status);
}

bool originAllowed(const QHttpServerRequest& req) {
    // Guard against DNS rebinding: browsers send Origin; only local origins may talk to us.
    QByteArray origin = req.value("Origin");
    if (origin.isEmpty()) return true;
    QString host = QUrl(QString::fromUtf8(origin)).host();
    return host == "localhost" || host == "127.0.0.1" || host == "::1" || host == "[::1]";
}

} // namespace

McpServer::McpServer(script::Session* session, QObject* parent) : QObject(parent), session_(session) {
    http_.route("/mcp", QHttpServerRequest::Method::Post, [this](const QHttpServerRequest& req) -> QFuture<QHttpServerResponse> {
        if (!insecure_ && !originAllowed(req))
            return QtFuture::makeReadyValueFuture(QHttpServerResponse("text/plain", "forbidden origin",
                                                                      QHttpServerResponder::StatusCode::Forbidden));
        QJsonParseError err;
        QJsonDocument doc = QJsonDocument::fromJson(req.body(), &err);
        if (err.error != QJsonParseError::NoError)
            return QtFuture::makeReadyValueFuture(
                jsonResponse(QJsonDocument(rpcError(QJsonValue::Null, -32700, "parse error: " + err.errorString())),
                             QHttpServerResponder::StatusCode::BadRequest));
        if (doc.isObject()) {
            QJsonObject msg = doc.object();
            return handle(msg).then([](const QJsonObject& resp) {
                if (resp.isEmpty()) return QHttpServerResponse(QHttpServerResponder::StatusCode::Accepted);
                return jsonResponse(QJsonDocument(resp));
            });
        }
        if (doc.isArray()) {
            // Batches (older protocol versions): answered in order, calls still applied serially.
            QList<QFuture<QJsonObject>> futures;
            for (auto v : doc.array()) futures.push_back(handle(v.toObject()));
            return QtFuture::whenAll(futures.begin(), futures.end()).then([](const QList<QFuture<QJsonObject>>& done) {
                QJsonArray out;
                for (auto& f : done)
                    if (!f.result().isEmpty()) out.append(f.result());
                if (out.isEmpty()) return QHttpServerResponse(QHttpServerResponder::StatusCode::Accepted);
                return jsonResponse(QJsonDocument(out));
            });
        }
        return QtFuture::makeReadyValueFuture(jsonResponse(QJsonDocument(rpcError(QJsonValue::Null, -32600, "invalid request")),
                                                           QHttpServerResponder::StatusCode::BadRequest));
    });
    http_.route("/mcp", QHttpServerRequest::Method::Get, [](const QHttpServerRequest&) {
        // No server-initiated stream.
        return QHttpServerResponse(QHttpServerResponder::StatusCode::MethodNotAllowed);
    });
    http_.route("/mcp", QHttpServerRequest::Method::Delete, [](const QHttpServerRequest&) {
        return QHttpServerResponse(QHttpServerResponder::StatusCode::Ok);
    });
}

bool McpServer::listen(quint16 port, bool anyAddress) {
    insecure_ = anyAddress;
    tcp_ = new QTcpServer(this);
    if (!tcp_->listen(anyAddress ? QHostAddress::Any : QHostAddress::LocalHost, port)) return false;
    return http_.bind(tcp_);
}

quint16 McpServer::port() const { return tcp_ ? tcp_->serverPort() : 0; }

QString McpServer::url() const {
    return QString("http://%1:%2/mcp").arg(insecure_ ? "0.0.0.0" : "127.0.0.1").arg(port());
}

QJsonObject McpServer::initializeResult(const QJsonObject& params) const {
    QString requested = params.value("protocolVersion").toString();
    QString version = kSupportedVersions[0];
    for (auto v : kSupportedVersions)
        if (requested == v) version = v;
    return {{"protocolVersion", version},
            {"capabilities", QJsonObject{{"tools", QJsonObject{{"listChanged", false}}}}},
            {"serverInfo", QJsonObject{{"name", "robotcad"}, {"title", "RobotCAD"}, {"version", "0.1.0"}}},
            {"instructions", QString::fromStdString(script::Session::serverInstructions())}};
}

QJsonObject McpServer::toolsList() const {
    QJsonArray tools;
    for (auto& t : script::Session::tools()) {
        QJsonObject o{{"name", QString::fromStdString(t.name)},
                      {"description", QString::fromStdString(t.description)},
                      {"inputSchema", t.inputSchema}};
        // Read-only tools can be auto-approved by clients [TOOL-1, TOOL-3].
        o["annotations"] = QJsonObject{{"readOnlyHint", t.readOnly}, {"destructiveHint", false},
                                       {"idempotentHint", t.readOnly}, {"openWorldHint", false}};
        tools.append(o);
    }
    return {{"tools", tools}};
}

QJsonObject McpServer::toolResult(const script::ToolReply& reply) {
    QJsonArray content;
    content.append(QJsonObject{{"type", "text"}, {"text", QString::fromStdString(reply.text)}});
    for (auto& img : reply.images) {
        if (!img.label.empty())
            content.append(QJsonObject{{"type", "text"}, {"text", QString::fromStdString("Image: " + img.label)}});
        content.append(QJsonObject{{"type", "image"},
                                   {"data", QString::fromLatin1(img.png.toBase64())},
                                   {"mimeType", "image/png"}});
    }
    return {{"content", content}, {"isError", reply.isError}};
}

QFuture<QJsonObject> McpServer::handle(const QJsonObject& msg) {
    QJsonValue id = msg.value("id");
    QString method = msg.value("method").toString();
    QJsonObject params = msg.value("params").toObject();
    bool notification = !msg.contains("id");
    auto ready = [](QJsonObject o) { return QtFuture::makeReadyValueFuture(o); };

    if (msg.value("jsonrpc").toString() != "2.0") return ready(rpcError(id, -32600, "jsonrpc must be \"2.0\""));
    if (!session_) return ready(notification ? QJsonObject{} : rpcError(id, -32603, "no project is open yet"));
    if (notification) {
        if (method == "notifications/cancelled") {
            QJsonValue rid = params.value("requestId");
            session_->noteCancelled(rid.isString() ? rid.toString().toStdString()
                                                   : QString::number(rid.toVariant().toLongLong()).toStdString());
        }
        return ready({});   // notifications/initialized, ...
    }
    if (method == "initialize") return ready(rpcResult(id, initializeResult(params)));
    if (method == "ping") return ready(rpcResult(id, {}));
    if (method == "tools/list") return ready(rpcResult(id, toolsList()));
    if (method == "tools/call") {
        std::string name = params.value("name").toString().toStdString();
        bool known = false;
        for (auto& t : script::Session::tools()) known |= t.name == name;
        if (!known) return ready(rpcError(id, -32602, "unknown tool: " + QString::fromStdString(name)));
        QJsonObject args = params.value("arguments").toObject();
        std::string key = id.isString() ? id.toString().toStdString() : QString::number(id.toVariant().toLongLong()).toStdString();
        return session_->submit(name, args, "mcp", key).then([id](const script::ToolReply& r) { return rpcResult(id, toolResult(r)); });
    }
    if (method == "resources/list") return ready(rpcResult(id, {{"resources", QJsonArray{}}}));
    if (method == "prompts/list") return ready(rpcResult(id, {{"prompts", QJsonArray{}}}));
    return ready(rpcError(id, -32601, "method not found: " + method));
}

} // namespace rc::mcp
