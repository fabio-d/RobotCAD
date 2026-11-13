// [BP-1..6] EXPERIMENTAL. Blueprints: reference images (technical drawings) placed behind a
// Component in one standard view, for tracing. View state like the slider pose: never part of the
// design, not saved; the window adds them, the window and render_view draw them.
#pragma once

#include <QImage>
#include <QString>

#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace rc::script {

struct Blueprint {
    std::string id;           // "bp1", "bp2", ...
    std::string component;    // the Component it is drawn behind
    std::string image;        // file path
    std::string view;         // front | back | left | right | top | bottom
    double centre[2] = {0, 0};// mm: where the image's centre is, along the view's right and up axes
    double width = 100;       // mm: the image's width in the world (height follows its aspect)
    double opacity = 0.6;
};

// The view's right, up and towards-the-viewer axes (as the window's and render_view's standard views).
inline bool blueprintAxes(const std::string& view, double right[3], double up[3], double back[3]) {
    auto set = [](double* d, double x, double y, double z) { d[0] = x; d[1] = y; d[2] = z; };
    if (view == "front") { set(right, 1, 0, 0); set(up, 0, 0, 1); set(back, 0, -1, 0); }
    else if (view == "back") { set(right, -1, 0, 0); set(up, 0, 0, 1); set(back, 0, 1, 0); }
    else if (view == "right") { set(right, 0, 1, 0); set(up, 0, 0, 1); set(back, 1, 0, 0); }
    else if (view == "left") { set(right, 0, -1, 0); set(up, 0, 0, 1); set(back, -1, 0, 0); }
    else if (view == "top") { set(right, 1, 0, 0); set(up, 0, 1, 0); set(back, 0, 0, 1); }
    else if (view == "bottom") { set(right, 1, 0, 0); set(up, 0, -1, 0); set(back, 0, 0, -1); }
    else return false;
    return true;
}

inline std::mutex& blueprintMutex() {
    static std::mutex m;
    return m;
}
inline std::vector<Blueprint>& blueprintStorage() {
    static std::vector<Blueprint> b;
    return b;
}
inline std::vector<Blueprint> blueprints(const std::string& component = {}) {
    std::lock_guard l(blueprintMutex());
    std::vector<Blueprint> out;
    for (auto& b : blueprintStorage())
        if (component.empty() || b.component == component) out.push_back(b);
    return out;
}
inline void setBlueprints(std::vector<Blueprint> list) {
    std::lock_guard l(blueprintMutex());
    blueprintStorage() = std::move(list);
}

// The image, loaded once per path (null when it cannot be read).
inline QImage blueprintImage(const std::string& path) {
    static std::mutex m;
    static std::map<std::string, QImage> cache;
    std::lock_guard l(m);
    auto it = cache.find(path);
    if (it == cache.end()) it = cache.emplace(path, QImage(QString::fromStdString(path)).convertToFormat(QImage::Format_ARGB32)).first;
    return it->second;
}

} // namespace rc::script
