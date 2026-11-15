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
// [BOM-1] With how it is obtained (bottom left: a cart for purchased, the process for manufactured, a red
// mark when undeclared, nothing for none) and a factory for a product (top right).
QIcon component(bool isTemplate, const std::string& supply, const std::string& process, bool product);
QIcon material(const QColor& colour);
// An instance of a Component; a mirrored one carries the mirror mark.
QIcon instance(bool isTemplate, bool mirrored);
QIcon unknownFile();
// [UI-V9] Tool bar actions: save, select, measure, screenshot, back, home, xray, ortho, fit, and the standard
// views "view:iso", "view:front", "view:back", "view:left", "view:right", "view:top", "view:bottom".
QIcon tool(const std::string& name);

} // namespace rc::app::icons
