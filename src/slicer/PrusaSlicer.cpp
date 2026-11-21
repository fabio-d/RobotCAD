#include "slicer/PrusaSlicer.h"

#include "io/Zip.h"

#include <QFileInfo>
#include <QProcess>
#include <QStandardPaths>
#include <QString>
#include <QStringList>

#include <map>
#include <mutex>

namespace rc::slicer {

namespace {

QString qs(const std::string& s) { return QString::fromStdString(s); }

// "; key = value" lines of a Slic3r_PE.config.
std::map<std::string, std::string> configValues(const std::string& text) {
    std::map<std::string, std::string> out;
    for (const QString& line : qs(text).split('\n')) {
        if (!line.startsWith("; ")) continue;
        const qsizetype eq = line.indexOf(" = ");
        if (eq < 0) continue;
        QString v = line.mid(eq + 3).trimmed();
        if (v.size() >= 2 && v.startsWith('"') && v.endsWith('"')) v = v.mid(1, v.size() - 2);
        out[line.mid(2, eq - 2).trimmed().toStdString()] = v.toStdString();
    }
    return out;
}

} // namespace

std::optional<TemplateInfo> PrusaSlicer::templateInfo(const std::string& file, std::string& why) const {
    if (QFileInfo(qs(file)).suffix().compare("3mf", Qt::CaseInsensitive) != 0) {
        why = file + " is not a .3mf file";
        return std::nullopt;
    }
    std::string config;
    if (!io::readZipEntry(file, "Metadata/Slic3r_PE.config", config)) {
        why = file + " is not a PrusaSlicer project: it has no Metadata/Slic3r_PE.config (save it from PrusaSlicer "
                     "with File > Save Project)";
        return std::nullopt;
    }
    const auto v = configValues(config);
    auto get = [&](const char* key) {
        auto it = v.find(key);
        return it == v.end() ? std::string() : it->second;
    };
    TemplateInfo info;
    info.printer = get("printer_settings_id");
    info.print = get("print_settings_id");
    info.filament = QString::fromStdString(get("filament_settings_id")).replace("\";\"", ", ").toStdString();
    info.nozzle = get("nozzle_diameter");
    info.infill = get("fill_density");
    if (!get("fill_pattern").empty()) info.infill += (info.infill.empty() ? "" : " ") + get("fill_pattern");
    // The plater's Supports choice, from the three settings behind it; then the style.
    if (get("support_material") == "1") {
        if (get("support_material_auto") == "0") info.supports = "Support enforcers only";
        else if (get("support_material_buildplate_only") == "1") info.supports = "Build plate only";
        else info.supports = "Everywhere";
        if (!get("support_material_style").empty()) info.supports += " (" + get("support_material_style") + ")";
    } else if (v.count("support_material")) {
        info.supports = "None";
    }
    // bed_shape = 0x0,250x0,250x210,0x210 (the bed's outline); max_print_height = 220
    const QStringList corners = qs(get("bed_shape")).split(',', Qt::SkipEmptyParts);
    if (corners.size() >= 3) {
        double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
        bool ok = true;
        for (const QString& c : corners) {
            const QStringList xy = c.split('x');
            bool okx = false, oky = false;
            const double x = xy.value(0).toDouble(&okx), y = xy.value(1).toDouble(&oky);
            ok = ok && okx && oky;
            x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
        }
        bool okh = false;
        const double h = qs(get("max_print_height")).toDouble(&okh);
        if (ok && okh) info.bed = std::array<double, 3>{x1 - x0, y1 - y0, h};
    }
    return info;
}

Command PrusaSlicer::defaultCommand() const {
    // Found once per run: the Flatpak check runs a program.
    static std::once_flag once;
    static Command found;
    std::call_once(once, [] {
        for (const char* name : {"prusa-slicer", "PrusaSlicer", "prusaslicer"}) {
            const QString p = QStandardPaths::findExecutable(name);
            if (!p.isEmpty()) {
                found = {p.toStdString(), {}};
                return;
            }
        }
        const QString flatpak = QStandardPaths::findExecutable("flatpak");
        if (!flatpak.isEmpty()) {
            QProcess pr;
            pr.start(flatpak, {"info", "com.prusa3d.PrusaSlicer"});
            if (pr.waitForFinished(5000) && pr.exitStatus() == QProcess::NormalExit && pr.exitCode() == 0)
                found = {flatpak.toStdString(), {"run", "com.prusa3d.PrusaSlicer"}};
        }
    });
    return found;
}

std::string PrusaSlicer::probeVersion(const Command& command, std::string& why) const {
    if (command.empty()) {
        why = "PrusaSlicer was not found: install it, or give the path to its executable";
        return {};
    }
    QStringList args;
    for (auto& a : command.args) args << qs(a);
    args << "--help";
    QProcess pr;
    pr.setProcessChannelMode(QProcess::MergedChannels);
    pr.start(qs(command.program), args);
    if (!pr.waitForStarted(5000)) {
        why = "cannot run " + command.text() + ": " + pr.errorString().toStdString();
        return {};
    }
    if (!pr.waitForFinished(20000)) {
        pr.kill();
        why = command.text() + " did not finish within 20 s";
        return {};
    }
    for (const QString& line : QString::fromLocal8Bit(pr.readAll()).split('\n')) {
        const QString t = line.trimmed();
        if (t.startsWith("PrusaSlicer-")) return t.section(' ', 0, 0).toStdString();
    }
    why = command.text() + " ran, but it does not look like PrusaSlicer (no \"PrusaSlicer-<version>\" in its --help)";
    return {};
}

} // namespace rc::slicer
