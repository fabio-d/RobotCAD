// [SLC-*] Slicers, behind an interface: the core (print plan, statuses, views) knows no particular slicer.
//
// A Slicer describes one slicer program (PrusaSlicer for now): its files, how to read a template's settings, and
// how to find the program. The interface grows with the print plan rework (CHECKPOINT.md, "Print plan rework"):
// writing and reading a group's project file, the out-of-date check, slicing and reading toolpaths come later.
//
// Global, per-user settings (not per project): each slicer's templates (PrusaSlicer project files copied into the
// user's data folder) and how to launch it, in QStandardPaths' generic config and data folders (on Linux
// $XDG_CONFIG_HOME/RobotCAD and $XDG_DATA_HOME/RobotCAD: tests point those at temporary folders).
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace rc::slicer {

// [SLC-2] What a template sets, as read from it: shown next to the template, and the bed for the size check.
struct TemplateInfo {
    std::string printer, print, filament;   // the slicer's profile names
    std::string nozzle;                     // mm, as the slicer writes it ("0.4")
    std::string infill;                     // density and pattern: "30% grid"
    std::string supports;                   // as the slicer's plater says it: "Build plate only (snug)", "None"
    std::optional<std::array<double, 3>> bed;   // width, depth, height in mm, when the template says
    std::string summary() const;            // "Original Prusa MK4S HF0.4 nozzle · 0.25mm SPEED · Prusament PLA"
};

// How to run a program: the executable and the arguments that come before the slicer's own.
struct Command {
    std::string program;
    std::vector<std::string> args;
    bool empty() const { return program.empty(); }
    std::string text() const;   // for showing ("flatpak run com.prusa3d.PrusaSlicer")
};

class Slicer {
public:
    virtual ~Slicer() = default;
    virtual std::string id() const = 0;              // stable, for settings and folders: "prusa-slicer"
    virtual std::string name() const = 0;            // for people: "PrusaSlicer"
    virtual std::string projectExtension() const = 0;   // "3mf"
    virtual std::string outputExtension() const = 0;    // "gcode"

    // [SLC-2] The settings a template sets; nullopt with `why` when the file is not one of this slicer's projects.
    virtual std::optional<TemplateInfo> templateInfo(const std::string& file, std::string& why) const = 0;

    // [SLC-3] How the slicer is found when the user has not set it: empty when it is not installed.
    virtual Command defaultCommand() const = 0;
    // The program's version line ("PrusaSlicer-2.9.6+..."), by running it; "" with `why` when it does not run.
    virtual std::string probeVersion(const Command& command, std::string& why) const = 0;
};

// The slicers this build knows, in the order the Preferences show them.
const std::vector<const Slicer*>& slicers();
const Slicer* slicer(const std::string& id);

// [SLC-3] How to launch a slicer: the user's executable (Preferences), else the slicer's default.
std::string executableOverride(const std::string& slicerId);   // "" = use the default
void setExecutableOverride(const std::string& slicerId, const std::string& path);
Command command(const std::string& slicerId);                   // empty when neither finds it

// [SLC-1] A name that is a valid file name on Linux, macOS and Windows; false with `why` otherwise.
// Used for template names (and, later, print group names).
bool validFileName(const std::string& name, std::string& why);

// [SLC-4] The user's templates for one slicer: project files copied into the user's data folder, named by their
// file name (without the extension). One of them may be the default.
struct TemplateEntry {
    std::string name;
    std::string file;       // absolute path of the copy
    bool isDefault = false;
};
std::string templateDirectory(const std::string& slicerId);
std::vector<TemplateEntry> templates(const std::string& slicerId);   // sorted by name, ignoring case
std::optional<TemplateEntry> defaultTemplate(const std::string& slicerId);
// Copies `source` in as `name` (its base name when empty); refuses a file that is not one of the slicer's projects,
// an invalid name or one already taken (ignoring case). The first template becomes the default.
bool addTemplate(const std::string& slicerId, const std::string& source, std::string name, std::string& why);
bool renameTemplate(const std::string& slicerId, const std::string& from, const std::string& to, std::string& why);
bool removeTemplate(const std::string& slicerId, const std::string& name, std::string& why);
bool setDefaultTemplate(const std::string& slicerId, const std::string& name, std::string& why);

} // namespace rc::slicer
