// The MCP monitor: every MCP call, in memory only [UI-MON*].
#pragma once

#include "script/Session.h"

#include <QListWidget>
#include <QWidget>

namespace rc::app {

class MonitorWindow : public QWidget {
    Q_OBJECT
public:
    explicit MonitorWindow(script::Session* session, QWidget* parent = nullptr);

signals:
    // The user wants to see the design as it was after a call.
    void openRevision(int revisionId);

private slots:
    void refresh();
    void showDetails(QListWidgetItem* item);

private:
    script::Session* session_;
    QListWidget* list_;
};

} // namespace rc::app
