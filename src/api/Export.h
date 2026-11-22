// [EXM-1..7] Mesh export (STL, OBJ, HTML): a direct tool and a UI action, never a script function
// [TOOL-2]. Files are written outside the design: nothing here changes the project.
#pragma once

#include "core/Model.h"

#include <map>
#include <string>
#include <vector>

namespace rc::api {

struct MeshExportRequest {
    std::string component;
    std::string path;                        // .stl, .obj or .html; relative to the project directory
    double tolerance = 0;                    // mm, chordal deviation for every part [EXM-3]; 0 = each part's own [MESH-1]
    std::map<std::string, double> pose;      // canonical path -> internal value; empty = home [EXM-6]
    std::string poseLabel = "home";          // for the reply
};

struct MeshExportResult {
    bool ok = false;
    std::string text;                        // the reply: files, parts, triangles, warnings
    std::vector<std::string> files;          // absolute paths written
    std::vector<std::string> warnings;
};

// Builds the Component at the pose and writes its material parts. STL has no names or materials,
// so each part is its own file ("<stem>_<part>.stl" when there are several) [EXM-4]; OBJ writes one
// file with a named object per part, each using its material (name and colour, in a .mtl beside it).
// Construction layers and reference instances are left out [EXM-5]. Free design DOF give a
// warning, and the current values are used [EXM-2].
// [EXM-7] HTML: one standalone page (WebGL, no libraries) with the parts, a slider per joint, the named poses,
// and the cables laid again at every pose (api/ExportHtml.cpp, template in src/export/webgl).
MeshExportResult exportMesh(const Project& project, const MeshExportRequest& req);

} // namespace rc::api

#include <QByteArray>
#include <QJsonObject>
#include <QString>

namespace rc::eval { class ComponentSystem; }
namespace rc::geom { struct BuildResult; }

namespace rc::api::detail {
// [EXM-7] The page's model (JSON) of a Component built at `cs`'s pose, and the page made from it. htmlScript: one
// of the page's scripts as shipped (the WebGL test runs them).
QJsonObject htmlModel(const Project& project, const Component& comp, eval::ComponentSystem& cs, const geom::BuildResult& built,
                      const std::string& poseLabel, int& meshCount, int& cableCount);
bool htmlPage(const QJsonObject& model, QByteArray& out, std::string& error);
QString htmlScript(const QString& name, std::string& error);

} // namespace rc::api
