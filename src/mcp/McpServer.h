// The MCP server, served over local HTTP by the running application [MCP-1].
// Streamable HTTP transport: JSON-RPC 2.0 requests are POSTed to /mcp and
// answered with application/json. Tool calls are applied one at a time, in
// arrival order, on the session thread [MCP-2], and every call is recorded in
// the monitor [MCP-3].
#pragma once

#include "script/Session.h"

#include <QFuture>
#include <QHttpServer>
#include <QJsonObject>
#include <QObject>
#include <QTcpServer>

namespace rc::mcp {

inline constexpr quint16 kDefaultPort = 8765;

class McpServer : public QObject {
    Q_OBJECT
public:
    explicit McpServer(script::Session* session, QObject* parent = nullptr);
    // [PRJ-11] The project the user opened (File > New Project, Open Project): later calls go to its session.
    void setSession(script::Session* session) { session_ = session; }

    // anyAddress (--insecure-bind-any): listen on every interface and accept any Origin. No authentication: anyone
    // who can reach the port can edit and save the project.
    bool listen(quint16 port, bool anyAddress = false);
    QString url() const;
    quint16 port() const;

    // One JSON-RPC message; the future yields the response (or an empty object for notifications).
    QFuture<QJsonObject> handle(const QJsonObject& message);

    static QJsonObject toolResult(const script::ToolReply& reply);

private:
    QJsonObject initializeResult(const QJsonObject& params) const;
    QJsonObject toolsList() const;

    script::Session* session_;
    QHttpServer http_;
    QTcpServer* tcp_ = nullptr;
    bool insecure_ = false;
};

} // namespace rc::mcp
