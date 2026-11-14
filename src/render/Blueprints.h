// [BP-*] Blueprints: where a Component's reference images lie, and their pixels.
// Shared by the window, render_view and list_blueprints.
#pragma once

#include "core/Model.h"
#include "render/ViewImage.h"

#include <Eigen/Dense>
#include <QImage>

#include <optional>
#include <string>
#include <vector>

namespace rc::eval {
class AnchorEvaluator;
}

namespace rc::render {

// A standard view's right, up and towards-the-viewer axes, as render_view's and the window's
// standard views show them (front: X right, Z up; top: X right, Y up; ...). False if unknown.
bool standardViewAxes(const std::string& view, Eigen::Vector3d& right, Eigen::Vector3d& up, Eigen::Vector3d& back);
bool isStandardSide(const std::string& view);   // front, back, left, right, top, bottom

// The plane a blueprint lies on, in the Component's frame: the image's right and up directions,
// the side it is seen from (`back`, towards the viewer) and the point the image's origin sits on.
struct BlueprintPlane {
    Eigen::Vector3d origin = Eigen::Vector3d::Zero(), right, up, back;
};
// A view: the plane through the Component's origin facing that view. A frame anchor: its XY
// plane seen from +Z, image right = X, up = Y. Throws Rejection for anything else.
BlueprintPlane blueprintPlane(const Blueprint& b, eval::AnchorEvaluator& anchors);

// Where an image point (normalised, (0,0) top-left of the whole file) lies on the plane.
Eigen::Vector3d blueprintPoint(const Blueprint& b, const BlueprintPlane& pl, double u, double v);

// The shown part of the image (the crop), decoded once per image and crop. Null if undecodable.
QImage blueprintImage(const Blueprint& b);

// What render_view and the window draw: one entry per blueprint whose plane resolves (the
// others are skipped; `problems` gets why, when given).
std::vector<BlueprintDraw> blueprintDraws(const Component& c, eval::AnchorEvaluator& anchors,
                                          std::vector<std::string>* problems = nullptr);

} // namespace rc::render
