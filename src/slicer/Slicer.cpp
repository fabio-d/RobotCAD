#include "slicer/Slicer.h"
#include "slicer/PrusaSlicer.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QStandardPaths>

#include <algorithm>
#include <cstdio>
#include <cctype>
#include <mutex>

namespace rc::slicer {

namespace {

QString qs(const std::string& s) { return QString::fromStdString(s); }

// [SLC-3] Per-user settings: <config>/RobotCAD/slicers.json, { "<slicer id>": { "executable", "default_template" } }.
QString settingsFile() {
    return QStandardPaths::writableLocation(QStandardPaths::GenericConfigLocation) + "/RobotCAD/slicers.json";
}
std::mutex settingsMutex;
QJsonObject readSettings() {
    QFile f(settingsFile());
    if (!f.open(QIODevice::ReadOnly)) return {};
    return QJsonDocument::fromJson(f.readAll()).object();
}
void writeSettings(const QJsonObject& o) {
    QDir().mkpath(QFileInfo(settingsFile()).absolutePath());
    QSaveFile f(settingsFile());
    if (!f.open(QIODevice::WriteOnly)) return;
    f.write(QJsonDocument(o).toJson());
    f.commit();
}
QString setting(const std::string& slicerId, const char* key) {
    std::lock_guard lock(settingsMutex);
    return readSettings().value(qs(slicerId)).toObject().value(key).toString();
}
void setSetting(const std::string& slicerId, const char* key, const QString& value) {
    std::lock_guard lock(settingsMutex);
    QJsonObject all = readSettings();
    QJsonObject mine = all.value(qs(slicerId)).toObject();
    if (value.isEmpty()) mine.remove(key);
    else mine[key] = value;
    all[qs(slicerId)] = mine;
    writeSettings(all);
}

std::string lower(std::string s) {
    for (auto& c : s) c = char(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

} // namespace

std::string TemplateInfo::summary() const {
    std::string s;
    for (const std::string* part : {&printer, &print, &filament})
        if (!part->empty()) s += (s.empty() ? "" : " · ") + *part;
    return s;
}

std::string Command::text() const {
    std::string s = program;
    for (auto& a : args) s += " " + a;
    return s;
}

const std::vector<const Slicer*>& slicers() {
    static const PrusaSlicer prusa;
    static const std::vector<const Slicer*> all{&prusa};
    return all;
}

const Slicer* slicer(const std::string& id) {
    for (auto* s : slicers())
        if (s->id() == id) return s;
    return nullptr;
}

const char* featureName(Feature f) {
    static const char* names[] = {"outer wall", "inner wall", "overhang wall", "infill", "solid infill", "top surface",
                                  "bridge", "support", "support interface", "skirt and brim", "wipe tower", "other"};
    return names[int(f)];
}

// [PLAN-12] The colours of the toolpaths, by feature (close to the slicer's own preview).
std::array<float, 3> featureColour(Feature f) {
    switch (f) {
    case Feature::OuterWall: return {1.00f, 0.49f, 0.22f};
    case Feature::InnerWall: return {1.00f, 0.90f, 0.30f};
    case Feature::Overhang: return {0.15f, 0.25f, 0.95f};
    case Feature::Infill: return {0.69f, 0.19f, 0.16f};
    case Feature::SolidInfill: return {0.59f, 0.33f, 0.80f};
    case Feature::TopSurface: return {0.94f, 0.25f, 0.25f};
    case Feature::Bridge: return {0.30f, 0.50f, 0.73f};
    case Feature::Support: return {0.10f, 0.80f, 0.10f};
    case Feature::SupportInterface: return {0.00f, 0.50f, 0.00f};
    case Feature::Skirt: return {0.00f, 0.53f, 0.43f};
    case Feature::WipeTower: return {0.70f, 0.89f, 0.67f};
    default: return {0.50f, 0.50f, 0.50f};
    }
}

std::string OutputSummary::text() const {
    std::string out = time;
    char buf[64];
    if (grams) {
        std::snprintf(buf, sizeof buf, "%.2f g", *grams);
        out += (out.empty() ? "" : " \u00b7 ") + std::string(buf);
    }
    if (millimetres) {
        std::snprintf(buf, sizeof buf, "%.2f m", *millimetres / 1000);
        out += (out.empty() ? "" : " \u00b7 ") + std::string(buf) + " of filament";
    }
    return out;
}

const Slicer& current() { return *slicers().front(); }

std::string executableOverride(const std::string& slicerId) { return setting(slicerId, "executable").toStdString(); }

void setExecutableOverride(const std::string& slicerId, const std::string& path) {
    setSetting(slicerId, "executable", qs(path).trimmed());
}

Command command(const std::string& slicerId) {
    const std::string mine = executableOverride(slicerId);
    if (!mine.empty()) return {mine, {}};
    if (auto* s = slicer(slicerId)) return s->defaultCommand();
    return {};
}

bool validFileName(const std::string& name, std::string& why) {
    if (name.empty()) {
        why = "the name is empty";
        return false;
    }
    if (name.size() > 100) {
        why = "the name is longer than 100 characters";
        return false;
    }
    for (unsigned char c : name) {
        if (c < 32) {
            why = "the name contains a control character";
            return false;
        }
        if (std::string("/\\:*?\"<>|").find(char(c)) != std::string::npos) {
            why = std::string("the name contains `") + char(c) + "`, which is not allowed in file names (/ \\ : * ? \" < > |)";
            return false;
        }
    }
    if (name.front() == ' ' || name.back() == ' ' || name.front() == '.' || name.back() == '.') {
        why = "the name starts or ends with a space or a dot";
        return false;
    }
    // Windows reserves these device names, also with an extension ("con.txt").
    const std::string base = lower(name.substr(0, name.find('.')));
    static const char* reserved[] = {"con", "prn", "aux", "nul", "com1", "com2", "com3", "com4", "com5", "com6", "com7",
                                     "com8", "com9", "lpt1", "lpt2", "lpt3", "lpt4", "lpt5", "lpt6", "lpt7", "lpt8", "lpt9"};
    for (const char* r : reserved)
        if (base == r) {
            why = "`" + name + "` is a reserved device name on Windows";
            return false;
        }
    return true;
}

std::string templateDirectory(const std::string& slicerId) {
    return (QStandardPaths::writableLocation(QStandardPaths::GenericDataLocation) + "/RobotCAD/slicers/" + qs(slicerId) +
            "/templates")
        .toStdString();
}

std::vector<TemplateEntry> templates(const std::string& slicerId) {
    std::vector<TemplateEntry> out;
    const Slicer* s = slicer(slicerId);
    if (!s) return out;
    const QString def = setting(slicerId, "default_template");
    QDir dir(qs(templateDirectory(slicerId)));
    for (const QFileInfo& f : dir.entryInfoList({"*." + qs(s->projectExtension())}, QDir::Files)) {
        TemplateEntry e;
        e.name = f.completeBaseName().toStdString();
        e.file = f.absoluteFilePath().toStdString();
        e.isDefault = f.completeBaseName() == def;
        out.push_back(std::move(e));
    }
    std::sort(out.begin(), out.end(), [](const TemplateEntry& a, const TemplateEntry& b) { return lower(a.name) < lower(b.name); });
    return out;
}

std::optional<TemplateEntry> defaultTemplate(const std::string& slicerId) {
    for (auto& e : templates(slicerId))
        if (e.isDefault) return e;
    return std::nullopt;
}

namespace {
const TemplateEntry* findTemplate(const std::vector<TemplateEntry>& all, const std::string& name) {
    for (auto& e : all)
        if (lower(e.name) == lower(name)) return &e;
    return nullptr;
}
} // namespace

bool addTemplate(const std::string& slicerId, const std::string& source, std::string name, std::string& why) {
    const Slicer* s = slicer(slicerId);
    if (!s) {
        why = "unknown slicer `" + slicerId + "`";
        return false;
    }
    if (!QFileInfo(qs(source)).isFile()) {
        why = "there is no file " + source;
        return false;
    }
    if (!s->templateInfo(source, why)) return false;
    if (name.empty()) name = QFileInfo(qs(source)).completeBaseName().toStdString();
    if (!validFileName(name, why)) return false;
    const auto all = templates(slicerId);
    if (findTemplate(all, name)) {
        why = "there is already a template named `" + name + "`";
        return false;
    }
    QDir().mkpath(qs(templateDirectory(slicerId)));
    const QString target = qs(templateDirectory(slicerId)) + "/" + qs(name) + "." + qs(s->projectExtension());
    if (!QFile::copy(qs(source), target)) {
        why = "cannot copy " + source + " to " + target.toStdString();
        return false;
    }
    QFile::setPermissions(target, QFile::ReadOwner | QFile::WriteOwner | QFile::ReadGroup | QFile::ReadOther);
    if (all.empty() || !defaultTemplate(slicerId)) setSetting(slicerId, "default_template", qs(name));
    return true;
}

bool renameTemplate(const std::string& slicerId, const std::string& from, const std::string& to, std::string& why) {
    const auto all = templates(slicerId);
    const TemplateEntry* e = findTemplate(all, from);
    if (!e) {
        why = "there is no template named `" + from + "`";
        return false;
    }
    if (!validFileName(to, why)) return false;
    const TemplateEntry* other = findTemplate(all, to);
    if (other && other != e) {
        why = "there is already a template named `" + to + "`";
        return false;
    }
    const QFileInfo f(qs(e->file));
    const QString target = f.absolutePath() + "/" + qs(to) + "." + f.suffix();
    if (target != f.absoluteFilePath()) {
        // A change of case only: through a temporary name, for file systems that ignore case.
        const QString tmp = target + ".renaming";
        if (!QFile::rename(f.absoluteFilePath(), tmp) || !QFile::rename(tmp, target)) {
            why = "cannot rename " + e->file;
            return false;
        }
    }
    if (e->isDefault) setSetting(slicerId, "default_template", qs(to));
    return true;
}

bool removeTemplate(const std::string& slicerId, const std::string& name, std::string& why) {
    const auto all = templates(slicerId);
    const TemplateEntry* e = findTemplate(all, name);
    if (!e) {
        why = "there is no template named `" + name + "`";
        return false;
    }
    const bool wasDefault = e->isDefault;
    if (!QFile::remove(qs(e->file))) {
        why = "cannot remove " + e->file;
        return false;
    }
    if (wasDefault) {
        const auto rest = templates(slicerId);
        setSetting(slicerId, "default_template", rest.empty() ? QString() : qs(rest.front().name));
    }
    return true;
}

bool setDefaultTemplate(const std::string& slicerId, const std::string& name, std::string& why) {
    const auto all = templates(slicerId);
    const TemplateEntry* e = findTemplate(all, name);
    if (!e) {
        why = "there is no template named `" + name + "`";
        return false;
    }
    setSetting(slicerId, "default_template", qs(e->name));
    return true;
}

std::string bedOutputFile(const std::string& output, int bed) {
    if (bed <= 0) return output;
    const auto dot = output.rfind('.');
    const auto slash = output.find_last_of("/\\");
    const bool hasExt = dot != std::string::npos && (slash == std::string::npos || dot > slash);
    const std::string tag = ".bed" + std::to_string(bed + 1);
    return hasExt ? output.substr(0, dot) + tag + output.substr(dot) : output + tag;
}

} // namespace rc::slicer
