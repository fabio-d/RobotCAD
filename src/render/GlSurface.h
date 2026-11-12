// OpenGL drawing of bodies for render_view: an offscreen framebuffer on the
// GUI thread (OpenGL contexts and offscreen surfaces belong there). Calls from
// another thread (scripts run on the session's worker) are handed to the GUI
// thread and wait for the image.
#pragma once

#include "render/ViewImage.h"

#include <QImage>
#include <QMatrix4x4>
#include <optional>
#include <string>
#include <vector>

namespace rc::render {

struct SurfaceRequest {
    const std::vector<ViewBody>* bodies = nullptr;
    int width = 640, height = 480;
    QMatrix4x4 viewProjection;         // world (mm) to clip space
    QVector3D forward;                 // view direction, for shading
    std::optional<SectionPlane> section;
    QColor background = QColor(248, 248, 246);
};

// The shaded bodies with their edges, or nullopt with `error` when no OpenGL
// context can be made (no display, or no QGuiApplication).
std::optional<QImage> renderSurface(const SurfaceRequest& request, std::string* error);

} // namespace rc::render
