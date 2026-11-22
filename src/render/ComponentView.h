// Rendering a whole Component (its bodies and those of its instances) for
// render_view and for candidate previews [RV-*, AMB-3].
#pragma once

#include <array>
#include <optional>
#include <optional>

#include "core/Problem.h"
#include "eval/ComponentSystem.h"
#include "render/ViewImage.h"

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace rc::render {

struct CameraSpec {
    std::string view;                  // a standard view, or empty when `anchor` is set
    std::string anchor;                // [RV-2] a frame anchor: eye at its origin, looking along +z, +y up
    Eigen::Vector3d offset = Eigen::Vector3d::Zero();   // moves the eye along the anchor's axes
    double fovDeg = 50.0;
    // [RV-10] The eye at a point (instead of a frame), and/or looking at a point: an anchor expression (its origin)
    // or coordinates in mm in the Component's frame.
    std::string eye, lookAt;
    std::optional<Eigen::Vector3d> eyeAt, lookAtPoint;
    std::optional<Eigen::Vector3d> up;   // with look_at: the image's up (default the anchor's +y, else +Z)
};

struct RulerSpec {
    std::string from, to;              // point anchors (expressions in the anchor vocabulary)
    std::string label;
    std::optional<QColor> colour;
};

// [QRY-6] A query anchor to highlight, in a colour the caller chooses.
struct HighlightSpec {
    std::string query;
    QColor colour;
    std::string label;                 // default A, B, ... after the rulers
};

struct HighlightInfo {
    std::string label, query, kind, expected;
    QColor colour;
    std::vector<std::string> matches;  // labels of what it found
    std::string atStep;                // the fillet/chamfer whose step it was found at [QRY-11]
};

struct ViewRequest {
    std::vector<HighlightSpec> highlights;
    std::vector<CameraSpec> cameras;
    std::optional<std::array<double, 4>> region;   // [BP-7] blueprint views: [u0, v0, u1, v1] of the image to frame
    int width = 640, height = 480;
    std::map<std::string, ItemStyle> items;   // by instance path, layer, or "instance/layer"
    std::vector<std::string> anchors;         // anchors to draw (with labels)
    std::vector<RulerSpec> rulers;
    std::string section;                      // a plane anchor; empty for none
    std::string title;
    // [RV-7] More poses of the same Component, drawn ghosted over the first.
    std::vector<eval::ComponentSystem*> ghostPoses;
    bool showConstruction = false;   // construction layers: hidden unless asked for or named in items
    // [BP-4] Blueprints behind the orthographic views looking straight at them.
    bool blueprints = true;
    std::optional<double> blueprintOpacity;   // overrides each blueprint's own
    double sceneOpacity = 1.0;
    bool blueprintsOver = false;
    // [PLAN-12] Bodies drawn as something else, given in their Component's own frame (the renderer places them where
    // the body's instance is): `replace` returns coloured meshes instead of the body (nullptr: the body as it is), and
    // `outline` lines drawn on top of everything (a print face), by the body's Component, layer, name and instance;
    // `mesh` is the body's own (to check its shape: [BOM-10]).
    struct Replacement {
        std::vector<std::pair<QColor, geom::Mesh>> pieces;
        std::vector<std::vector<Eigen::Vector3d>> outline;
        QColor outlineColour;
    };
    std::function<const Replacement*(const std::string& owner, const std::string& layer, const std::string& body,
                                     const std::string& instance, const geom::Mesh& mesh)>
        replace;
};

struct ViewResult {
    QImage image;
    // One table per camera, in order.
    std::vector<std::vector<Ruler>> rulers;
    std::vector<Problem> problems;
    std::vector<HighlightInfo> highlights;
    std::vector<std::string> blueprintsDrawn;   // ids, once each
};

// Throws Rejection for unknown anchors, items or views.
ViewResult renderComponent(const Project& project, eval::ComponentSystem& cs, const ViewRequest& request);

} // namespace rc::render
