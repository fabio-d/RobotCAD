#include "render/ViewImage.h"

#include <QBuffer>
#include <QFont>
#include <QImage>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>
#include <limits>

namespace rc::render {

namespace {

struct Projector {
    Camera cam;
    Eigen::Vector3d right, up;
    double scale = 1.0;                // ortho: pixels per mm
    Eigen::Vector2d centre{0, 0};      // ortho: world (right, up) at the image centre
    double focal = 1.0;                // perspective: pixels at unit depth
    int w = 640, h = 480;

    // Screen x, y and depth (distance along the view direction). false if behind the camera.
    bool project(const Eigen::Vector3d& p, double& sx, double& sy, double& depth) const {
        if (cam.perspective) {
            Eigen::Vector3d v = p - cam.eye;
            depth = v.dot(cam.forward);
            if (depth < 1e-3) return false;
            sx = w / 2.0 + focal * v.dot(right) / depth;
            sy = h / 2.0 - focal * v.dot(up) / depth;
            return true;
        }
        depth = p.dot(cam.forward);
        sx = w / 2.0 + scale * (p.dot(right) - centre.x());
        sy = h / 2.0 - scale * (p.dot(up) - centre.y());
        return true;
    }
};

double niceLength(double approx) {
    double p = std::pow(10.0, std::floor(std::log10(approx)));
    for (double m : {1.0, 2.0, 5.0, 10.0})
        if (m * p >= approx) return m * p;
    return 10 * p;
}

QString fmt(double v) { return QString::number(v, 'g', 5); }

} // namespace

std::vector<std::string> standardViewNames() { return {"iso", "front", "back", "top", "bottom", "left", "right"}; }

std::optional<Camera> standardCamera(const std::string& view) {
    Camera c;
    c.name = view;
    Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
    if (view == "iso") { c.forward = Eigen::Vector3d(-1, 1, -1).normalized(); c.up = z; }
    else if (view == "front") { c.forward = Eigen::Vector3d(0, 1, 0); c.up = z; }
    else if (view == "back") { c.forward = Eigen::Vector3d(0, -1, 0); c.up = z; }
    else if (view == "top") { c.forward = Eigen::Vector3d(0, 0, -1); c.up = Eigen::Vector3d::UnitY(); }
    else if (view == "bottom") { c.forward = Eigen::Vector3d(0, 0, 1); c.up = Eigen::Vector3d::UnitY(); }
    else if (view == "left") { c.forward = Eigen::Vector3d(1, 0, 0); c.up = z; }
    else if (view == "right") { c.forward = Eigen::Vector3d(-1, 0, 0); c.up = z; }
    else return std::nullopt;
    return c;
}

QImage renderView(const std::vector<ViewBody>& bodies, const std::vector<ViewAnchor>& anchors, std::vector<Ruler>& rulers,
                  const Camera& camera, const ViewOptions& opt) {
    const int W = opt.width, H = opt.height;
    QImage img(W, H, QImage::Format_RGB32);
    img.fill(QColor(248, 248, 246));
    Projector pr;
    pr.cam = camera;
    pr.cam.forward.normalize();
    pr.w = W;
    pr.h = H;
    pr.right = pr.cam.forward.cross(pr.cam.up);
    if (pr.right.norm() < 1e-9) pr.right = pr.cam.forward.cross(Eigen::Vector3d::UnitX());
    pr.right.normalize();
    pr.up = pr.right.cross(pr.cam.forward).normalized();

    // Scene extent, for framing and sizes.
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e300), hi = Eigen::Vector3d::Constant(-1e300);
    auto grow = [&](const Eigen::Vector3d& p) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); };
    for (auto& b : bodies) {
        if (b.style.hidden || !b.mesh) continue;
        for (size_t i = 0; i + 2 < b.mesh->positions.size(); i += 3)
            grow(Eigen::Vector3d(b.mesh->positions[i], b.mesh->positions[i + 1], b.mesh->positions[i + 2]));
    }
    for (auto& a : anchors) grow(a.origin);
    for (auto& r : rulers) { grow(r.a); grow(r.b); }
    if (lo.x() > hi.x()) { lo.setConstant(-10); hi.setConstant(10); }
    double size = std::max((hi - lo).norm(), 1.0);

    if (!pr.cam.perspective) {
        double minR = 1e300, maxR = -1e300, minU = 1e300, maxU = -1e300;
        for (int i = 0; i < 8; ++i) {
            Eigen::Vector3d c((i & 1) ? hi.x() : lo.x(), (i & 2) ? hi.y() : lo.y(), (i & 4) ? hi.z() : lo.z());
            minR = std::min(minR, c.dot(pr.right)); maxR = std::max(maxR, c.dot(pr.right));
            minU = std::min(minU, c.dot(pr.up)); maxU = std::max(maxU, c.dot(pr.up));
        }
        double spanR = std::max(maxR - minR, 1e-3), spanU = std::max(maxU - minU, 1e-3);
        pr.scale = std::min(W * 0.8 / spanR, (H - 60) * 0.8 / spanU);
        pr.centre = Eigen::Vector2d((minR + maxR) / 2, (minU + maxU) / 2);
    } else {
        pr.focal = (H / 2.0) / std::tan(pr.cam.fovDeg * M_PI / 360.0);
    }

    std::vector<float> zbuf(size_t(W) * size_t(H), std::numeric_limits<float>::infinity());
    auto px = [&](int x, int y) -> QRgb& { return reinterpret_cast<QRgb*>(img.scanLine(y))[x]; };

    struct V { double x, y, d; Eigen::Vector3d p, n; };
    auto rasterize = [&](const ViewBody& b, bool transparentPass, std::vector<float>& zb) {
        const geom::Mesh& m = *b.mesh;
        QColor base = b.style.colour.value_or(b.colour);
        if (b.style.highlight) base = QColor((base.red() + 255) / 2, (base.green() + 140) / 2, base.blue() / 2);
        double alpha = 1.0 - std::clamp(b.style.transparency, 0.0, 1.0);
        for (size_t t = 0; t + 2 < m.indices.size(); t += 3) {
            V v[3];
            bool ok = true;
            for (int k = 0; k < 3; ++k) {
                size_t i = size_t(m.indices[t + size_t(k)]) * 3;
                v[k].p = Eigen::Vector3d(m.positions[i], m.positions[i + 1], m.positions[i + 2]);
                v[k].n = Eigen::Vector3d(m.normals[i], m.normals[i + 1], m.normals[i + 2]);
                ok &= pr.project(v[k].p, v[k].x, v[k].y, v[k].d);
            }
            if (!ok) continue;
            double area = (v[1].x - v[0].x) * (v[2].y - v[0].y) - (v[2].x - v[0].x) * (v[1].y - v[0].y);
            if (std::fabs(area) < 1e-12) continue;
            int x0 = std::max(0, int(std::floor(std::min({v[0].x, v[1].x, v[2].x}))));
            int x1 = std::min(W - 1, int(std::ceil(std::max({v[0].x, v[1].x, v[2].x}))));
            int y0 = std::max(0, int(std::floor(std::min({v[0].y, v[1].y, v[2].y}))));
            int y1 = std::min(H - 1, int(std::ceil(std::max({v[0].y, v[1].y, v[2].y}))));
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x) {
                    double sx = x + 0.5, sy = y + 0.5;
                    double w0 = ((v[1].x - sx) * (v[2].y - sy) - (v[2].x - sx) * (v[1].y - sy)) / area;
                    double w1 = ((v[2].x - sx) * (v[0].y - sy) - (v[0].x - sx) * (v[2].y - sy)) / area;
                    double w2 = 1 - w0 - w1;
                    if (w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9) continue;
                    double d = w0 * v[0].d + w1 * v[1].d + w2 * v[2].d;
                    float& z = zb[size_t(y) * size_t(W) + size_t(x)];
                    if (d >= z) continue;
                    Eigen::Vector3d wp = w0 * v[0].p + w1 * v[1].p + w2 * v[2].p;
                    if (opt.section && (wp - opt.section->point).dot(opt.section->normal) > 0) continue;
                    Eigen::Vector3d n = (w0 * v[0].n + w1 * v[1].n + w2 * v[2].n);
                    double nn = n.norm();
                    double light = nn > 0 ? std::fabs(n.dot(pr.cam.forward)) / nn : 1.0;
                    double I = 0.32 + 0.68 * light;
                    int r = std::min(255, int(base.red() * I)), g = std::min(255, int(base.green() * I)),
                        bl = std::min(255, int(base.blue() * I));
                    QRgb& out = px(x, y);
                    if (transparentPass) {
                        r = int(r * alpha + qRed(out) * (1 - alpha));
                        g = int(g * alpha + qGreen(out) * (1 - alpha));
                        bl = int(bl * alpha + qBlue(out) * (1 - alpha));
                    } else z = float(d);
                    out = qRgb(r, g, bl);
                }
        }
    };
    auto drawEdges = [&](const ViewBody& b, std::vector<float>* zb, QColor colour, int thick) {
        const geom::Mesh& m = *b.mesh;
        double eps = 2e-3 * size + 1e-6;
        for (auto& line : m.edges)
            for (size_t i = 0; i + 5 < line.size(); i += 3) {
                Eigen::Vector3d a(line[i], line[i + 1], line[i + 2]), c(line[i + 3], line[i + 4], line[i + 5]);
                double ax, ay, ad, cx, cy, cd;
                if (!pr.project(a, ax, ay, ad) || !pr.project(c, cx, cy, cd)) continue;
                int steps = std::max(1, int(std::ceil(std::max(std::fabs(cx - ax), std::fabs(cy - ay)))));
                for (int s = 0; s <= steps; ++s) {
                    double t = double(s) / steps;
                    Eigen::Vector3d wp = a + t * (c - a);
                    if (opt.section && (wp - opt.section->point).dot(opt.section->normal) > 0) continue;
                    double x = ax + t * (cx - ax), y = ay + t * (cy - ay), d = ad + t * (cd - ad);
                    for (int oy = 0; oy < thick; ++oy)
                        for (int ox = 0; ox < thick; ++ox) {
                            int ix = int(x) + ox - thick / 2, iy = int(y) + oy - thick / 2;
                            if (ix < 0 || iy < 0 || ix >= W || iy >= H) continue;
                            if (zb && d > (*zb)[size_t(iy) * size_t(W) + size_t(ix)] + eps) continue;
                            px(ix, iy) = colour.rgb();
                        }
                }
            }
    };

    // Opaque solids, then their edges, then transparent ones, then items drawn on top.
    std::vector<const ViewBody*> opaque, transparent, onTop;
    for (auto& b : bodies) {
        if (b.style.hidden || !b.mesh) continue;
        if (!b.style.occlude) onTop.push_back(&b);
        else if (b.style.transparency > 0.0) transparent.push_back(&b);
        else opaque.push_back(&b);
    }
    for (auto* b : opaque)
        if (b->style.style != "contour") rasterize(*b, false, zbuf);
    for (auto* b : opaque) {
        QColor c = b->style.style == "contour" ? b->style.colour.value_or(b->colour).darker(150) : QColor(45, 45, 45);
        if (b->style.highlight) c = QColor(230, 110, 0);
        drawEdges(*b, &zbuf, c, b->style.highlight ? 2 : 1);
    }
    for (auto* b : transparent) {
        if (b->style.style != "contour") rasterize(*b, true, zbuf);
        drawEdges(*b, &zbuf, b->style.colour.value_or(b->colour).darker(170), 1);
    }
    if (!onTop.empty()) {
        std::vector<float> topZ(size_t(W) * size_t(H), std::numeric_limits<float>::infinity());
        for (auto* b : onTop)
            if (b->style.style != "contour") rasterize(*b, b->style.transparency > 0, topZ);
        for (auto* b : onTop) drawEdges(*b, nullptr, b->style.highlight ? QColor(230, 110, 0) : QColor(45, 45, 45), b->style.highlight ? 2 : 1);
    }

    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);
    QFont font = p.font();
    font.setPixelSize(12);
    p.setFont(font);
    auto toPt = [&](const Eigen::Vector3d& w, bool& ok) {
        double x, y, d;
        ok = pr.project(w, x, y, d);
        return QPointF(x, y);
    };
    // [RV-5] Anchors.
    double L = 0.08 * size;
    for (auto& a : anchors) {
        bool ok;
        QPointF o = toPt(a.origin, ok);
        if (!ok) continue;
        auto arrow = [&](const Eigen::Vector3d& dir, QColor c) {
            bool ok2;
            QPointF e = toPt(a.origin + dir * L, ok2);
            if (!ok2) return;
            p.setPen(QPen(c, 2));
            p.drawLine(o, e);
        };
        if (a.type == "frame") {
            arrow(a.x, QColor(210, 40, 40));
            arrow(a.y, QColor(40, 160, 40));
            arrow(a.z, QColor(40, 70, 220));
        } else if (a.type == "axis") {
            bool ok2, ok3;
            QPointF s = toPt(a.origin - a.z * L * 1.5, ok2), e = toPt(a.origin + a.z * L * 1.5, ok3);
            p.setPen(QPen(QColor(40, 70, 220), 1.5, Qt::DashDotLine));
            if (ok2 && ok3) p.drawLine(s, e);
            arrow(a.z, QColor(40, 70, 220));
        } else if (a.type == "plane") {
            QPolygonF poly;
            for (auto [u, v] : {std::pair{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}) {
                bool ok2;
                poly << toPt(a.origin + (a.x * u + a.y * v) * L, ok2);
            }
            p.setPen(QPen(QColor(120, 60, 180), 1.5));
            p.setBrush(Qt::NoBrush);
            p.drawPolygon(poly);
            arrow(a.z, QColor(120, 60, 180));
        }
        p.setPen(QPen(QColor(20, 20, 20), 1));
        p.setBrush(QColor(255, 255, 255));
        p.drawEllipse(o, 3, 3);
        if (!a.label.empty()) {
            p.setPen(QColor(20, 20, 90));
            p.drawText(o + QPointF(6, -6), QString::fromStdString(a.label));
        }
    }
    // [RV-6] Rulers: projected (parallel to the image plane) and true distances.
    for (auto& r : rulers) {
        Eigen::Vector3d d = r.b - r.a;
        r.trueDistance = d.norm();
        r.projected = (d - pr.cam.forward * d.dot(pr.cam.forward)).norm();
        bool ok1, ok2;
        QPointF a = toPt(r.a, ok1), b = toPt(r.b, ok2);
        if (!ok1 || !ok2) continue;
        p.setPen(QPen(r.colour, 2));
        p.drawLine(a, b);
        p.setBrush(r.colour);
        p.drawEllipse(a, 3, 3);
        p.drawEllipse(b, 3, 3);
        QString text = QString::fromStdString(r.label) + ": " + fmt(r.projected) + " mm";
        if (std::fabs(r.projected - r.trueDistance) > 1e-6 * std::max(1.0, r.trueDistance))
            text += " (true " + fmt(r.trueDistance) + ")";
        QPointF mid = (a + b) / 2 + QPointF(6, -6);
        QRectF box = p.fontMetrics().boundingRect(text);
        box.moveBottomLeft(mid);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255, 255, 255, 220));
        p.drawRect(box.adjusted(-2, -1, 2, 1));
        p.setPen(r.colour.darker(130));
        p.drawText(mid, text);
    }
    // Title and scale.
    p.setPen(QColor(30, 30, 30));
    QString title = QString::fromStdString(opt.title);
    if (!camera.name.empty()) title += (title.isEmpty() ? "" : " - ") + QString::fromStdString(camera.name);
    p.drawText(8, 16, title);
    if (opt.scaleBar && !pr.cam.perspective) {
        double len = niceLength(W / 5.0 / pr.scale);
        double pix = len * pr.scale;
        p.setPen(QPen(QColor(30, 30, 30), 2));
        p.drawLine(QPointF(10, H - 12), QPointF(10 + pix, H - 12));
        p.drawLine(QPointF(10, H - 16), QPointF(10, H - 8));
        p.drawLine(QPointF(10 + pix, H - 16), QPointF(10 + pix, H - 8));
        p.drawText(QPointF(16 + pix, H - 8), fmt(len) + " mm");
    }
    if (opt.section) p.drawText(8, 32, "section view");
    p.end();
    return img;
}

QByteArray toPng(const QImage& img) {
    QByteArray bytes;
    QBuffer buf(&bytes);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "PNG");
    return bytes;
}

QImage tile(const std::vector<QImage>& images) {
    if (images.size() == 1) return images[0];
    int cols = images.size() <= 3 ? int(images.size()) : 2;
    int rows = int((images.size() + size_t(cols) - 1) / size_t(cols));
    int w = images[0].width(), h = images[0].height();
    QImage out(w * cols, h * rows, QImage::Format_RGB32);
    out.fill(QColor(200, 200, 200));
    QPainter p(&out);
    for (size_t i = 0; i < images.size(); ++i) {
        int c = int(i) % cols, r = int(i) / cols;
        p.drawImage(c * w, r * h, images[i]);
        p.setPen(QColor(160, 160, 160));
        p.drawRect(c * w, r * h, w - 1, h - 1);
    }
    return out;
}

} // namespace rc::render
