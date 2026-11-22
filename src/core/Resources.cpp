#include "core/Resources.h"

#include <QtCore/qglobal.h>
#include <mutex>

static void registerIcons() { Q_INIT_RESOURCE(icons); }
static void registerWebgl() { Q_INIT_RESOURCE(webgl); }

namespace rc {
void initIconResources() {
    static std::once_flag once;
    std::call_once(once, registerIcons);
}
void initWebglResources() {
    static std::once_flag once;
    std::call_once(once, registerWebgl);
}
} // namespace rc
