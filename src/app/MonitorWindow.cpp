#include "app/MonitorWindow.h"

#include <QDialog>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSplitter>
#include <QTabWidget>
#include <QTreeWidget>
#include <QVBoxLayout>

namespace rc::app {

MonitorWindow::MonitorWindow(script::Session* session, QWidget* parent)
    : QWidget(parent, Qt::Window), session_(session) {
    setWindowTitle("RobotCAD - MCP Monitor");
    resize(760, 520);
    auto* layout = new QVBoxLayout(this);
    auto* note = new QLabel("Every MCP call and UI action that changed the project, in order. The history lives in "
                            "memory only and is lost when the project is closed. Double-click a call for details.");
    note->setWordWrap(true);
    layout->addWidget(note);
    list_ = new QListWidget;
    list_->setIconSize(QSize(64, 48));
    layout->addWidget(list_);
    connect(list_, &QListWidget::itemDoubleClicked, this, &MonitorWindow::showDetails);
    connect(session_, &script::Session::monitorChanged, this, &MonitorWindow::refresh, Qt::QueuedConnection);
    refresh();
}

void MonitorWindow::refresh() {
    auto entries = session_->monitor();
    list_->clear();
    for (auto& e : entries) {
        std::string first = e.reply.text.substr(0, e.reply.text.find('\n'));
        if (first.size() > 90) first = first.substr(0, 87) + "...";
        QString text = QString("#%1  %2  %3%4  %5%6")
                           .arg(e.callId)
                           .arg(e.time.toString("HH:mm:ss"))
                           .arg(QString::fromStdString(e.tool))
                           .arg(e.source == "ui" ? " (UI)" : "")
                           .arg(e.reply.isError ? "FAILED: " : "")
                           .arg(QString::fromStdString(first));
        if (e.revisionId) text += QString("  -> revision #%1").arg(e.revisionId);
        auto* item = new QListWidgetItem(text);
        item->setData(Qt::UserRole, e.callId);
        if (!e.reply.images.empty()) {
            QPixmap pm;
            pm.loadFromData(e.reply.images.front().png, "PNG");
            item->setIcon(QIcon(pm));
        }
        if (e.reply.isError) item->setForeground(QColor("#B02020"));
        list_->addItem(item);
    }
    list_->scrollToBottom();
}

void MonitorWindow::showDetails(QListWidgetItem* item) {
    int id = item->data(Qt::UserRole).toInt();
    script::MonitorEntry entry;
    for (auto& e : session_->monitor())
        if (e.callId == id) entry = e;
    auto* dlg = new QDialog(this);
    dlg->setAttribute(Qt::WA_DeleteOnClose);
    dlg->setWindowTitle(QString("Call #%1: %2").arg(id).arg(QString::fromStdString(entry.tool)));
    dlg->resize(820, 620);
    auto* layout = new QVBoxLayout(dlg);
    auto* tabs = new QTabWidget;
    auto mono = [](const std::string& s) {
        auto* t = new QPlainTextEdit(QString::fromStdString(s));
        t->setReadOnly(true);
        t->setFont(QFont("monospace"));
        return t;
    };
    tabs->addTab(mono(entry.input), entry.tool == "query" || entry.tool == "edit" ? "Script" : "Arguments");
    // The trace: one row per function call; the selected row's full arguments
    // and result appear below.
    auto* split = new QSplitter(Qt::Vertical);
    auto* trace = new QTreeWidget;
    trace->setHeaderLabels({"Function", "Arguments", "Result"});
    trace->header()->setSectionResizeMode(QHeaderView::Interactive);
    trace->setRootIsDecorated(false);
    for (size_t i = 0; i < entry.trace.size(); ++i) {
        auto& t = entry.trace[i];
        auto* it = new QTreeWidgetItem({QString::fromStdString(t.function), QString::fromStdString(t.args),
                                         QString::fromStdString(t.result)});
        it->setData(0, Qt::UserRole, int(i));
        if (t.failed) for (int c = 0; c < 3; ++c) it->setForeground(c, QColor("#B02020"));
        trace->addTopLevelItem(it);
    }
    trace->setColumnWidth(0, 160);
    trace->setColumnWidth(1, 300);
    auto* detail = mono("Select a call to see its full arguments and result.");
    auto traceCopy = entry.trace;
    connect(trace, &QTreeWidget::currentItemChanged, detail, [detail, traceCopy](QTreeWidgetItem* cur) {
        if (!cur) return;
        auto& t = traceCopy[size_t(cur->data(0, Qt::UserRole).toInt())];
        std::string text = t.function + "(\n" + (t.argsFull.empty() ? t.args : t.argsFull) + "\n)\n\n" +
                           (t.failed ? "Failed:\n" : "Result:\n") + (t.resultFull.empty() ? t.result : t.resultFull);
        detail->setPlainText(QString::fromStdString(text));
    });
    split->addWidget(trace);
    split->addWidget(detail);
    split->setStretchFactor(0, 1);
    split->setStretchFactor(1, 1);
    tabs->addTab(split, QString("Trace (%1)").arg(entry.trace.size()));
    tabs->addTab(mono(entry.reply.text), "Reply");
    if (!entry.reply.images.empty()) {
        auto* area = new QScrollArea;
        auto* box = new QWidget;
        auto* v = new QVBoxLayout(box);
        for (auto& img : entry.reply.images) {
            v->addWidget(new QLabel(QString::fromStdString(img.label)));
            QPixmap pm;
            pm.loadFromData(img.png, "PNG");
            auto* l = new QLabel;
            l->setPixmap(pm);
            v->addWidget(l);
        }
        area->setWidget(box);
        tabs->addTab(area, QString("Images (%1)").arg(entry.reply.images.size()));
    }
    layout->addWidget(tabs);
    auto* row = new QHBoxLayout;
    int rev = entry.revisionId ? entry.revisionId : entry.revisionBefore;
    auto* open = new QPushButton(QString("Open the design at revision #%1").arg(rev));
    open->setToolTip(entry.revisionId ? "The design as this call left it" : "This call changed nothing; the design it saw");
    connect(open, &QPushButton::clicked, this, [this, rev] { emit openRevision(rev); });
    row->addWidget(open);
    row->addStretch();
    auto* close = new QDialogButtonBox(QDialogButtonBox::Close);
    connect(close, &QDialogButtonBox::rejected, dlg, &QDialog::close);
    row->addWidget(close);
    layout->addLayout(row);
    dlg->show();
}

} // namespace rc::app
