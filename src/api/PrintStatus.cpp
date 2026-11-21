#include "api/PrintStatus.h"

#include "api/PrintExport.h"
#include "slicer/Slicer.h"

#include <QCryptographicHash>
#include <QDir>
#include <QFileInfo>
#include <QStandardPaths>

namespace rc::bom {

const char* fileStateName(FileState s) {
    switch (s) {
    case FileState::NotExported: return "not exported";
    case FileState::OutOfDate: return "out of date";
    case FileState::Ready: return "ready";
    case FileState::Checking: return "checking...";
    case FileState::Unknown: return "unknown";
    }
    return "";
}

FileState outputState(const std::string& projectFile, FileState project, const std::string& outputFile) {
    const QFileInfo out(QString::fromStdString(outputFile)), in(QString::fromStdString(projectFile));
    if (!out.exists()) return FileState::NotExported;
    if (!in.exists() || out.lastModified() < in.lastModified()) return FileState::OutOfDate;
    if (project == FileState::Checking) return FileState::Checking;
    return project == FileState::Ready ? FileState::Ready : FileState::OutOfDate;
}

std::vector<GroupStatus> quickStatus(const Project& project, const RootData& data, const std::string& root) {
    std::vector<GroupStatus> out;
    const slicer::Slicer& sl = slicer::current();
    for (auto& g : data.plan.groups) {
        GroupStatus s;
        s.group = g.name;
        if (!project.root.empty()) {
            s.projectFile = groupFile(project, root, g.name, sl.projectExtension());
            s.outputFile = groupFile(project, root, g.name, sl.outputExtension());
        }
        s.project = QFileInfo::exists(QString::fromStdString(s.projectFile)) ? FileState::Checking : FileState::NotExported;
        s.output = outputState(s.projectFile, s.project, s.outputFile);
        out.push_back(std::move(s));
    }
    return out;
}

std::vector<GroupStatus> checkStatus(const Project& project, const RootData& data, const std::string& root,
                                     std::vector<GroupStatus> quick) {
    if (quick.empty()) return quick;
    // Existing files: the dry run of an export (one build of the product for every group).
    ExportOptions dry;
    dry.dryRun = true;
    PrintExportResult r = exportPrintGroups(project, data, root, dry);
    // Not exported: our own layout, written anew into a cache folder for the bed view.
    const QString cache = QStandardPaths::writableLocation(QStandardPaths::GenericCacheLocation) + "/RobotCAD/previews/" +
                          QCryptographicHash::hash(QByteArray::fromStdString(project.root + "|" + root), QCryptographicHash::Sha1).toHex();
    bool anyMissing = false;
    for (auto& s : quick) anyMissing |= s.project == FileState::NotExported;
    PrintExportResult pr;
    if (anyMissing && r.groups.size() == quick.size()) {
        QDir(cache).removeRecursively();
        ExportOptions prev;
        prev.directory = cache.toStdString();
        prev.templateName = "";
        pr = exportPrintGroups(project, data, root, prev);
    }
    for (auto& s : quick) {
        const GroupExport* ge = nullptr;
        for (auto& x : r.groups)
            if (x.group == s.group) ge = &x;
        if (!ge) {
            if (s.project != FileState::NotExported) {
                s.project = FileState::Unknown;
                s.detail = r.text;   // refused: the BOM is out of date, the product does not build...
            }
        } else if (s.project != FileState::NotExported) {
            if (!ge->result.ok) {
                s.project = FileState::Unknown;
                s.detail = ge->result.error;
            } else {
                s.project = ge->result.changed ? FileState::OutOfDate : FileState::Ready;
                s.detail = ge->result.line;
            }
        }
        for (auto& x : pr.groups)
            if (x.group == s.group && x.result.ok) s.previewFile = x.file;
        s.output = outputState(s.projectFile, s.project, s.outputFile);
    }
    return quick;
}

} // namespace rc::bom
