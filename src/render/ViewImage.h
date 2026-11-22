// 3D views as images [RV-*]. Bodies are drawn with OpenGL into an offscreen
// framebuffer on the GUI thread (GlSurface); anchors, rulers and labels are
// painted on top with QPainter. Needs a display; scripts on the worker thread
// hand the drawing to the GUI thread.
#pragma once

#include <array>
#include <optional>
#include "core/Model.h"
#include "geom/Build.h"

#include <Eigen/Dense>
#include <QByteArray>
#include <QColor>
#include <QImage>
#include <optional>
#include <string>
#include <vector>

namespace rc::render {

// [RV-3] How one item is drawn.
struct ItemStyle {
    std::optional<QColor> colour;
    std::string style = "solid";       // solid | contour
    bool occlude = true;               // false: drawn on top of everything
    double transparency = 0.0;         // 0 opaque .. 1 invisible
    bool highlight = false;
    bool hidden = false;
};

struct ViewBody {
    std::string key;                   // "<instance path>/<body>" or "<body>"
    const geom::Mesh* mesh = nullptr;
    QColor colour;
    ItemStyle style;
};

struct ViewAnchor {
    std::string label;
    std::string type;                  // point | axis | plane | frame
    Eigen::Vector3d origin, x, y, z;
};

// [RV-6] A ruler between two points. projected/trueDistance are filled in.
struct Ruler {
    std::string label;
    Eigen::Vector3d a, b;
    QColor colour = QColor(220, 30, 30);
    double projected = 0.0, trueDistance = 0.0;
};

struct Camera {
    std::string name;                  // shown in the image
    bool perspective = false;
    Eigen::Vector3d forward = Eigen::Vector3d(-1, 1, -1).normalized();
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d eye = Eigen::Vector3d::Zero();   // perspective only
    double fovDeg = 50.0;
    // Orthographic only: frame exactly this window (along right: min, max; along up: min, max, in mm) instead of
    // fitting the scene [BP-7].
    std::optional<std::array<double, 4>> window;
    // [RV-11] Zoom on part of the image as it would be framed without it: [u0, v0, u1, v1], normalised (0, 0 top left).
    std::optional<std::array<double, 4>> zoom;
};

// Standard views: iso, front, back, top, bottom, left, right. nullopt if unknown.
std::optional<Camera> standardCamera(const std::string& view);
std::vector<std::string> standardViewNames();

struct SectionPlane {
    Eigen::Vector3d point, normal;     // geometry on the +normal side is cut away
};

// [QRY-6] A highlighted query: its edges drawn as thick lines (on top), a letter at each match.
struct Overlay {
    std::string label;
    QColor colour;
    std::vector<std::vector<Eigen::Vector3d>> lines;
    std::vector<Eigen::Vector3d> marks;
};

// [BP-4] A blueprint's shown image on its plane, in the plane's right/up coordinates (mm).
// Drawn only by an orthographic camera looking straight at it (the same right and up).
struct BlueprintDraw {
    std::string id;                    // the blueprint's name
    std::string key;                   // identifies the image and crop (texture caches)
    QImage image;                      // the shown part (cropped)
    Eigen::Vector3d right, up, back;   // back: towards the viewer
    double centreRight = 0, centreUp = 0, width = 100, height = 100;   // mm
    double depth = 0;                  // the plane's position along `back`
    double opacity = 0.6;
};

struct ViewOptions {
    int width = 640, height = 480;
    std::vector<Overlay> overlays;
    std::string title;
    std::optional<SectionPlane> section;
    bool scaleBar = true;
    std::vector<BlueprintDraw> blueprints;
    double sceneOpacity = 1.0;         // the scene over the blueprints (1 opaque)
    bool blueprintsOver = false;       // the blueprints over the scene instead of under it
    std::vector<std::string>* blueprintsDrawn = nullptr;   // ids of the blueprints this camera drew
};

// Renders one camera. Rulers get their projected and true distances.
QImage renderView(const std::vector<ViewBody>& bodies, const std::vector<ViewAnchor>& anchors, std::vector<Ruler>& rulers,
                  const Camera& camera, const ViewOptions& options);

QByteArray toPng(const QImage& img);

// Several images side by side (one row, or a grid for more than three).
QImage tile(const std::vector<QImage>& images);

} // namespace rc::render
