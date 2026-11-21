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
};
// Welds coincident vertices (to 1e-4 mm), drops degenerate triangles, and turns the winding outward.
PrintMesh weldMesh(const std::vector<float>& positions, const std::vector<unsigned>& indices);
// The rotation (row-major 3 x 3) that puts the outward normal `n` straight down, then turns about Z for the
// smallest footprint.
std::array<double, 9> restOn(const std::array<double, 3>& n, const std::vector<std::array<float, 3>>& vertices);
// Reads one file from a zip archive (a template 3MF); false when it is not there or not a zip.
using io::readZipEntry;

} // namespace rc::bom
