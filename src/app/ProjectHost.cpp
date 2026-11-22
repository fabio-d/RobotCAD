#include "app/ProjectHost.h"

#include "app/MainWindow.h"
#include "io/ProjectIO.h"

#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QPushButton>

namespace rc::app {

ProjectHost::ProjectHost(mcp::McpServer* server, bool keepStaleFiles, QObject* parent)
    : QObject(parent), server_(server), keepStaleFiles_(keepStaleFiles) {}

ProjectHost::~ProjectHost() {
    delete window_;   // before its session
    window_ = nullptr;
}

QString ProjectHost::open(const QString& dirIn) {
    if (session_ && session_->busy()) return "A call is running (from the model or the window). Try again when it has finished.";
    if (window_ && window_->slicing()) return "A print group is being sliced. Cancel the slicing or wait for it to finish.";
    const QString dir = QDir(dirIn).absolutePath();
    QDir().mkpath(dir);
    std::vector<Problem> problems;
    Project project = io::loadProject(dir.toStdString(), problems);
    // [PRJ-10] A file that did not load as it is: the project does not open, so nothing can save over it.
    if (std::string why = io::openRefusal(problems); !why.empty())
        return QString("The project %1 cannot be opened: some of its files did not load as they are. Opening it anyway "
                       "could lose or overwrite them on the next save. Fix them and open the project again.\n\n%2")
            .arg(dir, QString::fromStdString(why));

    auto session = std::make_unique<script::Session>(std::move(project), problems);
    auto* w = new MainWindow(session.get(), server_);
    w->setKeepStaleFiles(keepStaleFiles_);
    w->setProjectSwitcher([this](const QString& d) { return open(d); });
    if (window_) w->takeLayoutFrom(*window_);
    server_->setSession(session.get());
    w->show();

    if (window_) {   // the old window goes after the call that asked for this returns; its session after it
        MainWindow* old = window_;
        script::Session* oldSession = session_.release();
        connect(old, &QObject::destroyed, [oldSession] { delete oldSession; });
        old->hide();
        old->deleteLater();
    }
    window_ = w;
    session_ = std::move(session);
    return {};
}

QString ProjectHost::newProjectRefusal(const QString& dir) {
    QDir d(dir);
    if (!d.exists()) return {};
    if (!d.isEmpty(QDir::AllEntries | QDir::NoDotAndDotDot | QDir::Hidden | QDir::System))
        return QString("%1 is not empty. A new project needs an empty folder (or a new one).").arg(d.absolutePath());
    return {};
}

QString ProjectHost::openProjectRefusal(const QString& dir) {
    QDir d(dir);
    if (!d.exists()) return QString("%1 does not exist.").arg(d.absolutePath());
    if (!QFileInfo(d.filePath("project.xml")).isFile())
        return QString("%1 is not a RobotCAD project: it has no project.xml.").arg(d.absolutePath());
    return {};
}

namespace {
QString askFolder(QWidget* parent, const QString& title, QString (*refusal)(const QString&)) {
    QString start = QDir::homePath();
    for (;;) {
        QString dir = QFileDialog::getExistingDirectory(parent, title, start);
        if (dir.isEmpty()) return {};
        if (QString why = refusal(dir); !why.isEmpty()) {
            QMessageBox::warning(parent, title, why);
            start = dir;
            continue;
        }
        return dir;
    }
}
} // namespace

QString ProjectHost::askNewProject(QWidget* parent) { return askFolder(parent, "New Project: choose an empty folder", newProjectRefusal); }
QString ProjectHost::askOpenProject(QWidget* parent) { return askFolder(parent, "Open Project", openProjectRefusal); }

QString ProjectHost::askAtStart() {
    for (;;) {
        QMessageBox box(QMessageBox::Question, "RobotCAD", "Create a new project or open an existing one?");
        auto* create = box.addButton("New Project...", QMessageBox::AcceptRole);
        auto* open = box.addButton("Open Project...", QMessageBox::AcceptRole);
        box.addButton("Quit", QMessageBox::RejectRole);
        box.setDefaultButton(open);
        box.exec();
        QString dir;
        if (box.clickedButton() == create) dir = askNewProject(nullptr);
        else if (box.clickedButton() == open) dir = askOpenProject(nullptr);
        else return {};
        if (!dir.isEmpty()) return dir;
    }
}

} // namespace rc::app
