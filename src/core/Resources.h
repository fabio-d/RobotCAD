// Qt resources compiled into the engine library (a static library: each must be registered once before use).
#pragma once

namespace rc {
void initIconResources();    // :/icons/*.svg, the View tool bar's icons (the app and the HTML export) [UI-V9, EXM-7]
void initWebglResources();   // :/webgl/*, the HTML export's page template [EXM-7]
} // namespace rc
