// RobotCAD: a parametric CAD program authored by an AI model through MCP.
// The MCP server exists while this GUI application runs [MCP-1]; there is no
// headless mode.
//
// Usage: robotcad [project-directory] [--port N]
#include "app/MainWindow.h"
#include "io/ProjectIO.h"
#include "mcp/McpServer.h"
#include "script/Session.h"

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
#include "script/Blueprints.h"
#include <cstdio>

int main(int argc, char** argv) {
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
    QCommandLineOption shotOpt("screenshot", "Save a picture of the main window to <file> shortly after start, then quit "
                                             "(for checking the UI without a screenshot tool).", "file");
    parser.addOption(shotOpt);
    QCommandLineOption openOpt("open", "Open this Component in a view at start.", "component");
    parser.addOption(openOpt);
    QCommandLineOption xrayOpt("xray", "Start with X-ray on (View > X-ray).");
    parser.addOption(xrayOpt);
    QCommandLineOption hlOpt("highlight", "Highlight this item id in the opened view, as hovering its outline row does "
                                          "(for checking the UI, e.g. \"layer:shell\").", "id");
    parser.addOption(hlOpt);
    QCommandLineOption bpOpt("blueprints", "EXPERIMENTAL: load blueprints from a JSON file: [{component, view, image, "
                                           "width (mm), centre: [right, up] (mm), opacity?, crop?: [x, y, w, h] (pixels)}]. "
                                           "Cropped images are written next to the JSON file.", "file");
    parser.addOption(bpOpt);
    parser.process(app);
    if (parser.isSet(bpOpt)) {
        // [BP-1] As View > Blueprints > Add would place them, without the dialog.
        QFile f(parser.value(bpOpt));
        if (!f.open(QIODevice::ReadOnly)) {
            std::fprintf(stderr, "RobotCAD: cannot read %s\n", qPrintable(parser.value(bpOpt)));
            return 1;
        }
        QDir base = QFileInfo(f.fileName()).absoluteDir();
        std::vector<rc::script::Blueprint> list;
        for (auto v : QJsonDocument::fromJson(f.readAll()).array()) {
            QJsonObject o = v.toObject();
            rc::script::Blueprint b;
            b.id = "bp" + std::to_string(list.size() + 1);
            b.component = o["component"].toString().toStdString();
            b.view = o["view"].toString().toStdString();
            QString image = base.absoluteFilePath(o["image"].toString());
            if (o.contains("crop")) {
                QJsonArray c = o["crop"].toArray();
                QString out = base.absoluteFilePath(QString::fromStdString(b.id + "_" + b.view) + ".png");
                QImage(image).copy(c[0].toInt(), c[1].toInt(), c[2].toInt(), c[3].toInt()).save(out);
                image = out;
            }
            b.image = image.toStdString();
            b.width = o["width"].toDouble(100);
            b.centre[0] = o["centre"].toArray()[0].toDouble();
            b.centre[1] = o["centre"].toArray()[1].toDouble();
            b.opacity = o["opacity"].toDouble(0.6);
            list.push_back(b);
        }
        rc::script::setBlueprints(list);
        std::printf("RobotCAD: %zu blueprints loaded\n", list.size());
    }

    QString dir = parser.positionalArguments().value(0, QDir::currentPath());
    QDir().mkpath(dir);
    std::vector<rc::Problem> problems;
    rc::Project project = rc::io::loadProject(QDir(dir).absolutePath().toStdString(), problems);

    rc::script::Session session(std::move(project), problems);
    rc::mcp::McpServer server(&session);
    quint16 port = quint16(parser.value(portOpt).toUInt());
    if (!server.listen(port)) {
        QMessageBox::critical(nullptr, "RobotCAD", QString("Cannot listen for MCP on 127.0.0.1:%1. Is another RobotCAD "
                                                           "running? Use --port.").arg(port));
        return 1;
    }
    std::printf("RobotCAD: project %s\nRobotCAD: MCP server at %s\n", qPrintable(QDir(dir).absolutePath()),
                qPrintable(server.url()));
    std::fflush(stdout);

    rc::app::MainWindow window(&session, &server);
    window.show();
    if (parser.isSet(openOpt)) window.openComponent(parser.value(openOpt));
    if (parser.isSet(xrayOpt)) window.setXRay(true);
    if (parser.isSet(hlOpt)) window.highlightInView(parser.value(hlOpt).toStdString());
    if (parser.isSet(shotOpt)) {
        QString file = parser.value(shotOpt);
        QTimer::singleShot(2500, &window, [&window, file] {
            window.grab().save(file);
            QApplication::quit();
        });
    }
    return app.exec();
}
