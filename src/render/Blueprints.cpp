#include "render/Blueprints.h"

#include "core/Problem.h"
#include "eval/Anchors.h"

#include <QByteArray>

#include <map>
#include <mutex>

namespace rc::render {

bool standardViewAxes(const std::string& view, Eigen::Vector3d& right, Eigen::Vector3d& up, Eigen::Vector3d& back) {
    auto c = standardCamera(view);
    if (!c || view == "iso") return false;
    back = -c->forward.normalized();
    right = c->forward.cross(c->up).normalized();
    up = right.cross(c->forward).normalized();
    return true;
}

bool isStandardSide(const std::string& view) {
    Eigen::Vector3d r, u, b;
    return standardViewAxes(view, r, u, b);
}

BlueprintPlane blueprintPlane(const Blueprint& b, eval::AnchorEvaluator& anchors) {
    BlueprintPlane pl;
    if (standardViewAxes(b.on, pl.right, pl.up, pl.back)) return pl;
    auto a = anchors.evaluate(b.on, "blueprint " + b.name + " on " + b.on);
    if (a.type != "frame")
        throw reject("invalid_argument",
                     "blueprint `" + b.name + "`: `" + b.on + "` is a " + a.type +
                         "; a blueprint lies on a standard view (front, back, left, right, top, bottom) or a frame anchor",
                     {}, "views");
    if (a.x.dot(a.y.cross(a.z)) < 0)
        throw reject("invalid_argument",
                     "blueprint `" + b.name + "`: `" + b.on + "` is a mirrored (left-handed) frame; the image would be "
                     "drawn mirrored",
                     "use an ordinary frame, e.g. mirror() it back", "mirroring");
    pl.origin = a.origin;
    pl.right = a.x.normalized();
    pl.up = a.y.normalized();
    pl.back = a.z.normalized();
    return pl;
}

Eigen::Vector3d blueprintPoint(const Blueprint& b, const BlueprintPlane& pl, double u, double v) {
    const double s = b.mmPerPixel();
    return pl.origin + pl.right * ((u - b.originU) * b.pixelWidth * s) - pl.up * ((v - b.originV) * b.pixelHeight * s);
}

QImage blueprintImage(const Blueprint& b) {
    if (!b.bytes) return {};
    static std::mutex m;
    static std::map<std::pair<const std::string*, std::string>, QImage> cache;
    const std::string key = std::to_string(b.crop[0]) + " " + std::to_string(b.crop[1]) + " " +
                            std::to_string(b.crop[2]) + " " + std::to_string(b.crop[3]);
    std::lock_guard l(m);
    // Keep the bytes alive while cached: the pointer is the key.
    static std::vector<std::shared_ptr<const std::string>> keepAlive;
    auto k = std::make_pair(b.bytes.get(), key);
    auto it = cache.find(k);
    if (it != cache.end()) return it->second;
    if (cache.size() > 64) { cache.clear(); keepAlive.clear(); }
    QImage im;
    im.loadFromData(QByteArray::fromRawData(b.bytes->data(), qsizetype(b.bytes->size())));
    if (!im.isNull()) {
        const int x0 = int(std::lround(b.crop[0] * im.width())), y0 = int(std::lround(b.crop[1] * im.height()));
        const int x1 = int(std::lround(b.crop[2] * im.width())), y1 = int(std::lround(b.crop[3] * im.height()));
        if (x0 != 0 || y0 != 0 || x1 != im.width() || y1 != im.height())
            im = im.copy(x0, y0, std::max(1, x1 - x0), std::max(1, y1 - y0));
        im = im.convertToFormat(QImage::Format_ARGB32);
    }
    keepAlive.push_back(b.bytes);
    cache.emplace(k, im);
    return im;
}

std::vector<BlueprintDraw> blueprintDraws(const Component& c, eval::AnchorEvaluator& anchors,
                                          std::vector<std::string>* problems) {
    std::vector<BlueprintDraw> out;
    for (auto& b : c.blueprints) {
        BlueprintPlane pl;
        try {
            pl = blueprintPlane(b, anchors);
        } catch (const Rejection& r) {
            if (problems) problems->push_back(r.problem.message);
            continue;
        } catch (const std::exception& e) {
            if (problems) problems->push_back("blueprint `" + b.name + "`: " + e.what());
            continue;
        }
        BlueprintDraw d;
        d.id = b.name;
        d.image = blueprintImage(b);
        if (d.image.isNull()) {
            if (problems) problems->push_back("blueprint `" + b.name + "`: the image cannot be decoded");
            continue;
        }
        d.key = std::to_string(reinterpret_cast<std::uintptr_t>(b.bytes.get())) + "/" + std::to_string(b.crop[0]) +
                " " + std::to_string(b.crop[1]) + " " + std::to_string(b.crop[2]) + " " + std::to_string(b.crop[3]);
        d.right = pl.right;
        d.up = pl.up;
        d.back = pl.back;
        const Eigen::Vector3d centre = blueprintPoint(b, pl, (b.crop[0] + b.crop[2]) / 2, (b.crop[1] + b.crop[3]) / 2);
        d.centreRight = centre.dot(pl.right);
        d.centreUp = centre.dot(pl.up);
        d.depth = centre.dot(pl.back);
        const double s = b.mmPerPixel();
        d.width = (b.crop[2] - b.crop[0]) * b.pixelWidth * s;
        d.height = (b.crop[3] - b.crop[1]) * b.pixelHeight * s;
        d.opacity = b.opacity;
        out.push_back(d);
    }
    return out;
}

} // namespace rc::render
