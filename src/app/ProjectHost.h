// [PRJ-11] The open project: its session and its window. File > New Project and Open Project switch it in the
// running program: a new Session and a new window for the new project (nothing of the old one carries over), the
// MCP server answers for it on the same port, and the old window and session go.
#pragma once

#include "mcp/McpServer.h"
#include "script/Session.h"

#include <QObject>
#include <QString>

#include <memory>

namespace rc::app {

class MainWindow;

class ProjectHost : public QObject {
    Q_OBJECT
public:
    ProjectHost(mcp::McpServer* server, bool keepStaleFiles, QObject* parent = nullptr);
    ~ProjectHost() override;

    // Opens the project in `dir` (made if missing) with a new session and window, shown where the old window was.
    // Empty when done; else why not, and nothing changed (the project is busy, or its files did not load as they are).
    QString open(const QString& dir);
    MainWindow* window() const { return window_; }
    script::Session* session() const { return session_.get(); }

    // Why a folder cannot be a new project (it is not empty), or opened (it has no project.xml); empty if it can.
    static QString newProjectRefusal(const QString& dir);
    static QString openProjectRefusal(const QString& dir);
    // The folder dialogs: asked again after a refused folder; empty when cancelled.
    static QString askNewProject(QWidget* parent);
    static QString askOpenProject(QWidget* parent);
    // Started without a folder: New Project or Open Project (a cancelled folder dialog asks again); empty on Quit.
    static QString askAtStart();

private:
    mcp::McpServer* server_;
    bool keepStaleFiles_;
    std::unique_ptr<script::Session> session_;
    MainWindow* window_ = nullptr;
};

} // namespace rc::app
