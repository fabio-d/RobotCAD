// RobotCAD: a parametric CAD program authored by an AI model through MCP.
// The MCP server exists while this GUI application runs [MCP-1]; there is no
// headless mode.
//
// Usage: robotcad [project-directory] [--port N] [--no-delete-stale-files] (see --help)
#include "app/MainWindow.h"
#include "app/View3D.h"
#include "io/ProjectIO.h"
#include "mcp/McpServer.h"
#include "script/Session.h"
#include "solver/Profile.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QMessageBox>
#include <QSurfaceFormat>
#include <QTimer>
#include <QFile>
#include <QFileInfo>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <cstdio>

int main(int argc, char** argv) {
    rc::solver::timing::start();
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(24);
    fmt.setSamples(4);
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication app(argc, argv);
    QApplication::setApplicationName("RobotCAD");
    QApplication::setApplicationVersion("0.1.0");

    QCommandLineParser parser;
    parser.setApplicationDescription("RobotCAD: parametric CAD driven by an AI model over MCP.");
    parser.addHelpOption();
    parser.addVersionOption();
    parser.addPositionalArgument("project", "Project directory (created as a new project if empty).");
    QCommandLineOption portOpt("port", "MCP port on 127.0.0.1 (default 8765).", "port", QString::number(rc::mcp::kDefaultPort));
    parser.addOption(portOpt);
    QCommandLineOption anyOpt("insecure-bind-any", "Listen for MCP on every network interface instead of 127.0.0.1 only, "
                                                   "and accept requests from any Origin. INSECURE: there is no "
                                                   "authentication; anyone who can reach the port can edit the project.");
    parser.addOption(anyOpt);
    QCommandLineOption shotOpt("screenshot", "Save a picture of the main window to <file> shortly after start, then quit "
                                             "(for checking the UI without a screenshot tool).", "file");
    parser.addOption(shotOpt);
    QCommandLineOption shotDelayOpt("screenshot-delay", "Milliseconds before --screenshot (default 2500).", "ms", "2500");
    parser.addOption(shotDelayOpt);
    QCommandLineOption planOpt("print-plan", "Show View > Print Plan at start.");
    parser.addOption(planOpt);
    QCommandLineOption printedOpt("as-printed", "Start with View > As printed on.");
    parser.addOption(printedOpt);
    QCommandLineOption massOpt("centre-of-mass", "Start with View > Centre of mass on.");
    parser.addOption(massOpt);
    QCommandLineOption openOpt("open", "Open this Component in a view at start.", "component");
    parser.addOption(openOpt);
    QCommandLineOption xrayOpt("xray", "Start with X-ray on (View > X-ray).");
    parser.addOption(xrayOpt);
    QCommandLineOption hlOpt("highlight", "Highlight this item id in the opened view, as hovering its outline row does "
                                          "(for checking the UI, e.g. \"layer:shell\").", "id");
    parser.addOption(hlOpt);
    QCommandLineOption staleOpt("no-delete-stale-files", "[SAVE-7] Keep the files of elements that no longer exist on disk "
                                                         "without asking (by default a save asks whether to delete them). "
                                                         "Implied with -platform offscreen.");
    parser.addOption(staleOpt);
    parser.process(app);
    QString dir = parser.positionalArguments().value(0, QDir::currentPath());
    QDir().mkpath(dir);
    std::vector<rc::Problem> problems;
    rc::Project project = rc::io::loadProject(QDir(dir).absolutePath().toStdString(), problems);
    // [PRJ-10] A file that did not load as it is: the project does not open, so nothing can save over it.
    if (std::string why = rc::io::openRefusal(problems); !why.empty()) {
        std::fprintf(stderr, "RobotCAD: %s\n", why.c_str());
        QMessageBox box(QMessageBox::Critical, "RobotCAD", QString("The project %1 cannot be opened.").arg(QDir(dir).absolutePath()));
        box.setInformativeText("Some of its files did not load as they are. Opening it anyway could lose or overwrite "
                               "them on the next save. Fix them and open the project again.");
        box.setDetailedText(QString::fromStdString(why));
        if (QGuiApplication::platformName() != "offscreen") box.exec();
        return 2;
    }

    rc::script::Session session(std::move(project), problems);
    rc::mcp::McpServer server(&session);
    quint16 port = quint16(parser.value(portOpt).toUInt());
    bool anyAddress = parser.isSet(anyOpt);
    if (!server.listen(port, anyAddress)) {
        QMessageBox::critical(nullptr, "RobotCAD", QString("Cannot listen for MCP on %1:%2. Is another RobotCAD "
                                                           "running? Use --port.").arg(anyAddress ? "0.0.0.0" : "127.0.0.1").arg(port));
        return 1;
    }
    std::printf("RobotCAD: project %s\nRobotCAD: MCP server at %s\n", qPrintable(QDir(dir).absolutePath()),
                qPrintable(server.url()));
    if (anyAddress)
        std::fprintf(stderr, "RobotCAD: WARNING: --insecure-bind-any: the MCP server accepts unauthenticated requests "
                             "from any address and Origin.\n");
    std::fflush(stdout);

    rc::solver::timing::mark("loaded");
    rc::app::MainWindow window(&session, &server);
    window.setKeepStaleFiles(parser.isSet(staleOpt) || QGuiApplication::platformName() == "offscreen");
    window.show();
    if (parser.isSet(openOpt)) window.openComponent(parser.value(openOpt));
    if (parser.isSet(xrayOpt)) window.setXRay(true);
    if (parser.isSet(hlOpt)) window.highlightInView(parser.value(hlOpt).toStdString());
    if (parser.isSet(printedOpt)) window.setAsPrinted(true);
    if (parser.isSet(massOpt)) window.setCentreOfMass(true);
    if (parser.isSet(planOpt)) window.showPrintPlan();
    if (parser.isSet(shotOpt)) {
        QString file = parser.value(shotOpt);
        QTimer::singleShot(parser.value(shotDelayOpt).toInt(), &window, [&window, file] {
            window.grab().save(file);
            // The 3D view's own picture too (with its painted overlay, which a window grab may leave out).
            for (auto* v : window.findChildren<rc::app::View3D*>())
                if (v->isVisible()) v->grabFramebuffer().save(QFileInfo(file).dir().filePath(QFileInfo(file).completeBaseName() + "_view.png"));
            QApplication::quit();
        });
    }
    return app.exec();
}
