// [BP-2] add_blueprint: a direct tool, never a script function, because it reads an image file
// [TOOL-2]. It changes the design (a blueprint member), so a successful call is one revision.
#pragma once

#include "core/Model.h"

#include <QJsonObject>

#include <string>

namespace rc::api {

struct AddBlueprintResult {
    Project project;      // the new revision's project
    std::string text;     // the reply
};

// Throws Rejection (with the reason and a hint) when the request is wrong.
AddBlueprintResult addBlueprint(const Project& project, const QJsonObject& args);

} // namespace rc::api
