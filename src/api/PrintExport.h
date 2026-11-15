// [PLAN-5] 3MF export of print groups (PLAN_BOM.md, section 8): one 3MF per group, for PrusaSlicer. Each part
// of the group is an object named by its part id, turned onto its print face (the layer's print_face anchor, or
// the largest planar face it can stand on), with its material's colour and `robotcad:part` metadata; its copies
// are build items laid out in a grid on the bed. A group's template (a PrusaSlicer project 3MF saved from the
// GUI) gives its Metadata/Slic3r_PE.config: printer, filament and print settings. Writes files only: not a design
// or plan edit.
#pragma once

#include "api/Bom.h"
#include "core/Model.h"

#include <array>
#include <string>
#include <vector>

namespace rc::bom {

struct PrintExportResult {
    bool ok = false;
    std::string text;                 // the reply (files written, warnings, how to open them)
    std::vector<std::string> files;   // absolute paths written
};

// "<project>/exports/<Product leaf>": where exports go when no directory is given.
std::string defaultExportDirectory(const Project& project, const std::string& root);

// Exports one group (`group` empty: every group) of a product's print plan into `directory` (empty: the
// default), "<group>.3mf" each. Refused when there is no snapshot, it is out of date, or the group is unknown.
// [PLAN-7] A group's file that PrusaSlicer saved is updated in place (unless `fresh`): parts matched by name, a
// changed part's mesh replaced where it lies (its placement and paint elsewhere kept), copies added beside the bed
// or taken away, parts that left the group removed, objects that are not ours kept; every other file in it
// (settings, thumbnail) byte for byte.
PrintExportResult exportPrintGroups(const Project& project, const RootData& data, const std::string& root,
                                    const std::string& group, const std::string& directory, bool fresh = false);

// [LASER-1] The product's laser parts (manufacturing_process "laser") as DXF and SVG, one file each per part
// ("<part id>_x<quantity>"), in `directory` (empty: "<default>/laser"): the outline (outer and inner loops) of the
// face it lies on (the print face, or its largest planar face), the sheet's corner at (0, 0), mm. `format`: "dxf",
// "svg" or "both" (empty: both). Warns when a part is not a plain plate.
PrintExportResult exportLaser(const Project& project, const RootData& data, const std::string& root,
                              const std::string& directory, const std::string& format);

// --- Exposed for tests ---
// A part's mesh, ready to print: welded vertices, outward winding, resting on z = 0 and centred in x and y.
struct PrintMesh {
    std::vector<std::array<float, 3>> vertices;
    std::vector<std::array<unsigned, 3>> triangles;
    std::array<double, 3> size{};   // its box, mm
    std::string face;               // how it was turned: the anchor, "largest planar face", or "as modelled"
};
// Welds coincident vertices (to 1e-4 mm), drops degenerate triangles, and turns the winding outward.
PrintMesh weldMesh(const std::vector<float>& positions, const std::vector<unsigned>& indices);
// The rotation (row-major 3 x 3) that puts the outward normal `n` straight down, then turns about Z for the
// smallest footprint.
std::array<double, 9> restOn(const std::array<double, 3>& n, const std::vector<std::array<float, 3>>& vertices);
// Reads one file from a zip archive (a template 3MF); false when it is not there or not a zip.
bool readZipEntry(const std::string& zipPath, const std::string& entry, std::string& out);

} // namespace rc::bom
