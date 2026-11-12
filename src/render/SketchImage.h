// 2D images of sketches, for candidate previews [AMB-3] and render_sketch.
// The model sees through images; numbers establish correctness [PRI-5].
#pragma once

#include "eval/ComponentSystem.h"

#include <QByteArray>
#include <map>
#include <string>
#include <vector>

namespace rc::render {

struct SketchImageOptions {
    int width = 640;
    int height = 480;
    bool labels = true;                       // entity names drawn into the image
    std::vector<std::string> highlight;       // entity names drawn in the highlight colour
    std::string title;
};

// PNG bytes of one sketch's geometry, in sketch coordinates (X right, Y up).
QByteArray renderSketch(const std::vector<eval::EntityGeometry>& entities, const SketchImageOptions& opt);

} // namespace rc::render
