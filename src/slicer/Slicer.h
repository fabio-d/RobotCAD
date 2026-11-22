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
#include <map>
#include <optional>
#include <set>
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

// [SLC-6] A part's mesh, ready to print: welded, outward winding, resting on z = 0 and centred in x and y (mm).
struct Mesh {
    std::vector<std::array<float, 3>> vertices;
    std::vector<std::array<unsigned, 3>> triangles;
    std::array<double, 3> size{};   // its box
};

// [SLC-6] One part of a print group's project file: an object named by the part id, with `copies` instances.
struct ProjectPart {
    std::string id;
    std::string material, colour;   // the material's name and colour "#RRGGBB" ("" = none)
    const Mesh* mesh = nullptr;
    int copies = 0;
};
struct ProjectRequest {
    std::string file;                    // the project file to write or update
    std::string title;                   // "Main - Legs"
    std::vector<ProjectPart> parts;
    std::set<std::string> ownIds;        // every part id of the product: other objects are the user's (kept)
    std::map<std::string, std::string> aliases;   // updateProject: renamed parts, old id -> id (objects renamed in place)
    std::array<double, 3> bed{250, 210, 220};
    std::string templateFile;            // newProject: the settings come from this template ("" = none)
};
struct ProjectResult {
    bool ok = false;
    bool changed = false;                // updateProject: it changed (or, dry run, would change) the file
    std::string line;                    // what happened, for the reply
    std::string error;                   // !ok: why (the file is left as it was)
    std::vector<std::string> warnings;
};

// [SLC-9] What a group's project file holds, read back for the bed preview: its objects (the printed volumes only,
// in object coordinates) and their copies on the bed.
struct ProjectObject {
    std::string name;                    // our part id, or the user's own object's name
    std::vector<std::array<float, 3>> vertices;
    std::vector<std::array<unsigned, 3>> triangles;
};
struct ProjectItem {
    size_t object = 0;
    std::array<double, 12> transform{1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0};   // 3MF order: m00 m01 m02 m10 ... m32
    // [SLC-14] Which bed it is on (0 = the first), and where that bed is from the first one (the transform is in
    // the first bed's coordinates; the bed's own G-code is in its own: subtract this).
    int bed = 0;
    std::array<double, 2> bedOffset{0, 0};
    bool printable = true;
};
struct ProjectContents {
    std::vector<ProjectObject> objects;
    std::vector<ProjectItem> items;
    int beds = 1;                        // [SLC-14] how many beds have items (PrusaSlicer 2.9: several side by side)
    // [SLC-14] Where bed `i` is from the first one (the slicer's layout), for drawing the plates.
    std::vector<std::array<double, 2>> bedOffsets{{0, 0}};
    std::string thumbnail;               // PNG bytes ("" = none)
    std::optional<std::array<double, 3>> bed;   // from the file's settings
};

// [SLC-10] One line the slicer printed while slicing.
struct OutputLine {
    enum Kind { Progress, Done, Message } kind = Message;
    int percent = -1;         // Progress
    std::string text;         // Progress: the step; Message: the line as printed
    bool error = false;       // Message: an error (else a warning or a note): every message is shown, none dropped
};
// [SLC-11] The figures of a sliced file.
struct OutputSummary {
    std::optional<double> grams, millimetres;   // filament used
    std::string time;                           // estimated print time as the slicer says it ("1h 13m 13s")
    std::string text() const;                   // "1h 13m 13s · 42.06 g · 14.10 m of filament"
};

// [SLC-13] The toolpaths of a sliced file, in bed coordinates (mm): extrusion segments by object and feature.
enum class Feature : unsigned char {
    OuterWall, InnerWall, Overhang, Infill, SolidInfill, TopSurface, Bridge, Support, SupportInterface, Skirt, WipeTower, Other
};
const char* featureName(Feature f);   // "outer wall", ...
// [SLC-14] A bed's own output file: the first bed's is `output` itself, bed i's "<name>.bed<i+1>.<ext>".
std::string bedOutputFile(const std::string& output, int bed);
std::array<float, 3> featureColour(Feature f);   // r g b 0..1, close to the slicer's own preview
constexpr int kFeatureCount = 12;
struct Segment {
    float a[3], b[3];
    float e = 0;            // filament fed, mm
    Feature feature = Feature::Other;
    int object = -1;        // index in Toolpaths::objects; -1 = none (skirt, wipe tower)
};
struct ToolpathObject {
    std::string name;       // as labelled: our part id
    int copy = 0;           // which copy of that name (in label order)
};
struct Toolpaths {
    std::vector<ToolpathObject> objects;
    std::vector<Segment> segments;
    double filamentDiameter = 1.75, filamentDensity = 1.24;   // mm, g/cm3
    double gramsPerMm() const { return 3.14159265358979 * filamentDiameter * filamentDiameter / 4 * filamentDensity / 1000; }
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

    // [SLC-6] A group's project file written anew (first export, or a reset): the parts laid out on the bed, the
    // template's settings. Replaces the file.
    virtual ProjectResult newProject(const ProjectRequest& r) const = 0;
    // [SLC-7] The project file updated in place, keeping what the user did in the slicer: parts matched by name, a
    // changed part's mesh replaced where it lies, copies added beside the bed or taken away, parts that left the
    // group removed, objects that are not ours kept; everything else byte for byte. Unchanged parts (to 1 micron)
    // leave the file untouched. `dryRun`: nothing is written; `changed` says whether it would be (the "out of
    // date" check).
    virtual ProjectResult updateProject(const ProjectRequest& r, bool dryRun) const = 0;
    // [SLC-8] After a group's project file was renamed (from "<old>.<ext>" to `file`): the names it keeps of itself
    // follow (PrusaSlicer: the model's title and description, each volume's source file). The output's name is not
    // in it. False with `why` when it could not be patched (the file still works).
    // [SLC-10] Slicing: the arguments (after the command's own) that slice `project` into `output`, and how to read
    // what the slicer prints meanwhile (stdout and stderr, line by line).
    virtual std::vector<std::string> sliceArguments(const std::string& project, const std::string& output) const = 0;
    virtual OutputLine parseOutputLine(const std::string& line, bool fromStderr) const = 0;
    // [SLC-11] Print time and filament from a sliced file; nullopt when it does not say.
    virtual std::optional<OutputSummary> readSummary(const std::string& output) const = 0;
    // [SLC-13] The toolpaths of a sliced file; nullopt with `why` when it cannot be read.
    virtual std::optional<Toolpaths> readToolpaths(const std::string& output, std::string& why) const = 0;
    // [SLC-12] The arguments that open a project in the slicer's window, and a sliced file in its viewer.
    virtual std::vector<std::string> openArguments(const std::string& project) const = 0;
    virtual std::vector<std::string> viewerArguments(const std::string& output) const = 0;
    // [SLC-9] The project file read back; nullopt with `why` when it cannot be read.
    virtual std::optional<ProjectContents> readProject(const std::string& file, std::string& why) const = 0;
    // [SLC-14] The slicer's command line slices the first bed only: a copy of `project` at `file` where only bed
    // `bed`'s items are printed, moved onto the first bed. False and `why` when it cannot.
    virtual bool bedProject(const std::string& project, int bed, const std::string& file, std::string& why) const = 0;
    virtual bool projectRenamed(const std::string& file, const std::string& oldName, const std::string& newName,
                                std::string& why) const = 0;
};

// The slicers this build knows, in the order the Preferences show them.
const std::vector<const Slicer*>& slicers();
const Slicer* slicer(const std::string& id);
// The slicer the print plan uses (PrusaSlicer, the only one for now).
const Slicer& current();

// [SLC-3] How to launch a slicer: the user's executable (Preferences), else the slicer's default.
std::string executableOverride(const std::string& slicerId);   // "" = use the default
void setExecutableOverride(const std::string& slicerId, const std::string& path);
Command command(const std::string& slicerId);                   // empty when neither finds it

// [SLC-1] A name that is a valid file name on Linux, macOS and Windows; false with `why` otherwise.
// Used for template names and print group names.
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
