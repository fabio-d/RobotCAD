// [PLAN-11] The state of a print plan's files, never saved: per group, its slicer project (3MF) and its output
// (G-code). A file that is not there is "not exported". The project file is "out of date" when an export would
// change it (a dry run of the update: meshes to 1 micron, parts added or removed, copies, renamed parts); that
// needs the product built, so it runs in the background ("checking..." meanwhile). The output goes by file times,
// like make: ready when newer than its project file and that one is ready.
#pragma once

#include "api/Bom.h"
#include "core/Model.h"
#include "slicer/Slicer.h"

#include <memory>

#include <string>
#include <vector>

namespace rc::bom {

enum class FileState { NotExported, OutOfDate, Ready, Checking, Unknown };
const char* fileStateName(FileState s);   // "not exported", "out of date", "ready", "checking...", "unknown"

struct GroupStatus {
    std::string group;
    std::string projectFile, outputFile;   // absolute paths (they may not exist)
    FileState project = FileState::Checking, output = FileState::Checking;
    std::string detail;                    // why out of date, or why unknown
    // Not exported: the layout an export would write, for the bed view (written to a temporary folder, read back,
    // kept in memory only).
    std::shared_ptr<const slicer::ProjectContents> preview;
};

// The quick part (GUI thread): file paths, which exist; the project state stays Checking where a file exists.
std::vector<GroupStatus> quickStatus(const Project& project, const RootData& data, const std::string& root);
// The slow part (background): the dry run for existing files, previews for the others. `quick` from quickStatus.
std::vector<GroupStatus> checkStatus(const Project& project, const RootData& data, const std::string& root,
                                     std::vector<GroupStatus> quick);
// The output's state by file times.
// [SLC-14] `beds`: how many the project has (-1: not known, then only the beds' G-codes that are there count).
FileState outputState(const std::string& projectFile, FileState project, const std::string& outputFile, int beds = -1);

} // namespace rc::bom
