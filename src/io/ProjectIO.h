// Reading and writing the project files [PRJ-*, XML-*].
//
// Layout on disk:
//   project.xml                       project settings, libraries, notes
//   <folders>/<Name>.component.xml    one Component per file (design intent)
//   <folders>/<Name>.resolved.xml     its resolved values (sidecar) [PRJ-3]
//   <folders>/<Name>.material.xml     one material per file [PRJ-8]
//
// Output is deterministic: the same design always produces the same bytes
// [XML-2]. Every member is one element, normally one line [XML-3].
// Loading validates against the format and reports problems naming the file,
// the line, the element and the reason [XML-6]; the project still opens.
#pragma once

#include "core/Model.h"
#include "core/Problem.h"

#include <map>
#include <set>
#include <optional>
#include <string>
#include <vector>

namespace rc::io {

inline constexpr int kFormatVersion = 1;

std::string componentToXml(const Component& c);
std::string resolvedToXml(const std::string& qn, const ResolvedValues& r);
std::string materialToXml(const Material& m);
std::string projectSettingsToXml(const ProjectSettings& s);

std::optional<Component> componentFromXml(const std::string& text, const std::string& file,
                                          std::vector<Problem>& problems);
std::optional<ResolvedValues> resolvedFromXml(const std::string& text, const std::string& file,
                                              std::vector<Problem>& problems);
std::optional<Material> materialFromXml(const std::string& text, const std::string& file,
                                        std::vector<Problem>& problems);
ProjectSettings projectSettingsFromXml(const std::string& text, const std::string& file,
                                       std::vector<Problem>& problems);

// [BLD-C1] The definition as the caches key it: without docs, notes and blueprints.
std::string componentGeometryText(const Component& c);

// Relative path of an element's file: "a/b/Name.component.xml".
std::string componentPath(const std::string& qn);
std::string resolvedPath(const std::string& qn);
std::string materialPath(const std::string& qn);
// [BP-1] Where a blueprint's image is saved, relative to the project root.
std::string blueprintPath(const std::string& qn, const Blueprint& b);

// All files of the project as relative path -> content. Used by save and,
// later.
std::map<std::string, std::string> projectFiles(const Project& p);

// Loads a project directory. A directory with no project files gives a new
// project with one empty Component "Main" [PRJ-5]. Load-time problems are
// appended: every one means something on disk was not read as it is (a file
// skipped, renamed, partly read, or unreadable), so the project must not open
// [PRJ-10]: see openRefusal.
Project loadProject(const std::string& dir, std::vector<Problem>& problems);

// [PRJ-10] Why a loaded project must not open (empty: it may). Any load problem refuses: a project that
// opened without a file would lose it on the next save, or overwrite it with what was read.
std::string openRefusal(const std::vector<Problem>& loadProblems);

// Writes all project files atomically (temporary file + rename) [SAVE-5] and
// removes element files of elements that no longer exist [SAVE-6]: only files in
// `known` (read at load or written by an earlier save of this session), never one
// (`extra`: more files to write with them, e.g. print plans)
// that appeared on disk meanwhile. `known` becomes the files written. Throws Rejection.
// With `stale`, those files are not removed but listed there (relative paths), for the caller to ask first.
void saveProject(const Project& p, std::set<std::string>& known, const std::map<std::string, std::string>& extra = {},
                 std::vector<std::string>* stale = nullptr);
// Removes these files (relative to root) and the directories they leave empty; returns the ones it could not remove.
std::vector<std::string> removeProjectFiles(const std::string& root, const std::vector<std::string>& rels);

// Writes one file atomically.
void writeFileAtomic(const std::string& path, const std::string& content);

} // namespace rc::io
