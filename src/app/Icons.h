// [UI-L1, UI-L2] Icons for the project tree and the outline: one drawn picture per kind of element
// or member (no letters), so a row says what it is at a glance.
#pragma once

#include <QColor>
#include <QIcon>
#include <string>

namespace rc::app::icons {

// A member kind as the outline names it: instance, material, construction, anchor, sketch, query,
// parameter, dimension, feature, modifier, constraint, check, joint, pose, blueprint.
QIcon kind(const std::string& kind);
// Elements: a Component (a template one, with parameters, carries a tag), a material (its colour).
QIcon component(bool isTemplate);
QIcon material(const QColor& colour);
// An instance of a Component; a mirrored one carries the mirror mark.
QIcon instance(bool isTemplate, bool mirrored);
QIcon unknownFile();

} // namespace rc::app::icons
