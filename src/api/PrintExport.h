// [PLAN-5] 3MF export of print groups (PLAN_BOM.md, section 8): one 3MF per group, for PrusaSlicer. Each part
// of the group is an object named by its part id, turned onto its print face (the layer's print_face anchor, or
// the largest planar face it can stand on), with its material's colour and `robotcad:part` metadata; its copies
// are build items laid out in a grid on the bed. A group's template (a PrusaSlicer project 3MF saved from the
// GUI) gives its Metadata/Slic3r_PE.config: printer, filament and print settings. Writes files only: not a design
// or plan edit.
#pragma once

#include "api/Bom.h"
#include "core/Model.h"
#include "io/Zip.h"
#include "geom/Congruence.h"
#include "slicer/Slicer.h"

#include <array>
#include <string>
#include <vector>

namespace rc::bom {

struct GroupExport {
    std::string group, file;
    slicer::ProjectResult result;   // its warnings are in the reply too: never dropped
};
struct PrintExportResult {
    bool ok = false;
    std::string text;                 // the reply (files written, warnings, how to open them)
    std::vector<std::string> files;   // absolute paths written
    std::vector<GroupExport> groups;  // per group
};

// [PLAN-8] The print plan's fixed folder: "<project>/print_plan/<Product path>" (a top-level project folder of
// that name is reserved), holding plan.json and per group "<group>.<project extension>" and its slicer output.
std::string printPlanDirectory(const Project& project, const std::string& root);
std::string groupFile(const Project& project, const std::string& root, const std::string& group, const std::string& extension);

// "<project>/exports/<Product leaf>": where the laser export goes when no directory is given.
std::string defaultExportDirectory(const Project& project, const std::string& root);

struct ExportOptions {
    std::string group;          // "" = every group
    std::string templateName;   // a file written anew takes its settings from this template; "" = the default
    bool reset = false;         // write existing files anew from the template (the old one goes to the trash)
    bool dryRun = false;        // write nothing; each group's result says whether it would change (out of date)
    std::string directory;      // [PLAN-11] previews only: write into this folder instead (files there are written anew)
};
// Exports one group (or every group) of a product's print plan into its print plan folder, through the current
// slicer. Refused when there is no snapshot, it is out of date, or the group is unknown. A group without a file
// gets one written anew from the template [SLC-6]; an existing file is updated in place [PLAN-7, SLC-7].
PrintExportResult exportPrintGroups(const Project& project, const RootData& data, const std::string& root,
                                    const ExportOptions& options);

// [LASER-1] The product's laser parts (manufacturing_process "laser") as DXF and SVG, one file each per part
// ("<part id>_x<quantity>"), in `directory` (empty: "<default>/laser"): the outline (outer and inner loops) of the
// face it lies on (the print face, or its largest planar face), the sheet's corner at (0, 0), mm. `format`: "dxf",
// "svg" or "both" (empty: both). Warns when a part is not a plain plate.
PrintExportResult exportLaser(const Project& project, const RootData& data, const std::string& root,
                              const std::string& directory, const std::string& format);

// --- Exposed for tests ---
// A part's mesh, ready to print: welded vertices, outward winding, resting on z = 0 and centred in x and y.
struct PrintMesh : slicer::Mesh {
    std::string face;   // how it was turned: the anchor, "largest planar face", or "as modelled"
    // How (rest = rotation * home - offset, row-major): from the product's world at home to the bed's frame.
    std::array<double, 9> rotation{1, 0, 0, 0, 1, 0, 0, 0, 1};
    std::array<double, 3> offset{};
    std::array<double, 3> down{0, 0, -1};   // the outward normal put down, world at home
    // The first copy's instance frame at home (world = instanceR * own + instanceT): the part's own frame.
    std::array<double, 9> instanceR{1, 0, 0, 0, 1, 0, 0, 0, 1};
    std::array<double, 3> instanceT{};
    double contactArea = 0;   // mm2 on the bed
};
// [PLAN-12] As printed: each sliced part's toolpaths in its own frame (its Component's), mapped back from the bed
// through the 3MF item, the object's box, and how the export turned it; the first group and copy that print it.
struct PrintedPart {
    std::string part, group;
    int bed = 0, beds = 1;                   // [SLC-14] which bed of its group it was sliced on (0 = the first), of how many
    std::vector<slicer::Segment> segments;   // in the part's own frame; object = -1
    std::vector<float> bedZ;                 // per segment: its height above the bed (for "printed up to")
    std::array<double, 3> up{0, 0, 1};       // the bed's +Z (build direction) in the part's frame
    double height = 0;                       // its print height, mm
    double filamentMm = 0, grams = 0;        // fed for one copy: the part itself (no supports, skirt, wipe tower);
                                             // grams -1: unknown (the filament profile has no density)
    double supportMm = 0;                    // fed for its supports
    std::array<double, 3> centre{};          // [MASS-2] centre of mass (filament-weighted), in its own frame
    bool stale = false;                      // its G-code is out of date
    // [BOM-10] The copies that are the sliced shape now (product paths); the others (a stale bill of materials) are
    // noted. The shape itself, for slicedShape(): views and the mass use the toolpaths only on a body of that shape.
    std::vector<std::string> copies;
    std::shared_ptr<const geom::SolidMesh> slicedMesh;
    geom::ShapeFrame slicedFrame;
};
// [BOM-10] Whether a body is the shape that was sliced for this part (up to a rotation and a move): false for its
// mirror image, or for a copy that has changed since. Only then may its toolpaths, mass or centre stand for the body.
bool slicedShape(const PrintedPart& pp, const geom::Mesh& body);
struct AsPrinted {
    std::map<std::string, PrintedPart> parts;                     // by part id
    std::map<std::string, slicer::Toolpaths> beds;                // by group: the toolpaths as on the bed
    std::map<std::string, slicer::OutputSummary> summaries;       // by group
    std::vector<std::string> notes;                               // groups that could not be read, and why
};
// Reads every group's G-code (those that exist). Builds the product at home (seconds): run it in the background.
AsPrinted asPrinted(const Project& project, const RootData& data, const std::string& root);

// [BOM-*] Where each printed part lies when printed (for agents): the face, the down direction in its own frame,
// the area it stands on, its footprint and height. Builds the product at home.
struct PrintFace {
    std::string face;                        // the anchor, "largest planar face" or "as modelled"
    std::array<double, 3> down{};            // in the part's own frame
    double area = 0;                         // mm2 standing on the bed
    std::array<double, 3> size{};            // footprint (x, y) and height on the bed, mm
    std::vector<std::array<std::array<double, 3>, 2>> outline;   // the face's boundary edges, in the part's own frame
};
std::map<std::string, PrintFace> printFaces(const Project& project, const RootData& data, const std::string& root);

// Welds coincident vertices (to 1e-4 mm), drops degenerate triangles, and turns the winding outward.
PrintMesh weldMesh(const std::vector<float>& positions, const std::vector<unsigned>& indices);
// The rotation (row-major 3 x 3) that puts the outward normal `n` straight down, then turns about Z for the
// smallest footprint.
std::array<double, 9> restOn(const std::array<double, 3>& n, const std::vector<std::array<float, 3>>& vertices);
// Reads one file from a zip archive (a template 3MF); false when it is not there or not a zip.
using io::readZipEntry;

} // namespace rc::bom
