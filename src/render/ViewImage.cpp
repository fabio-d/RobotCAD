#include "render/ViewImage.h"

#include "core/Problem.h"
#include "render/GlSurface.h"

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
    double zoomK = 1.0;                // perspective [RV-11]: magnification about zoomC (pixels of the unzoomed image)
    Eigen::Vector2d zoomC{320, 240};

    // Screen x, y and depth (distance along the view direction). false if behind the camera.
    bool project(const Eigen::Vector3d& p, double& sx, double& sy, double& depth) const {
        if (cam.perspective) {
            Eigen::Vector3d v = p - cam.eye;
            depth = v.dot(cam.forward);
            if (depth < 1e-3) return false;
            sx = w / 2.0 + zoomK * (w / 2.0 + focal * v.dot(right) / depth - zoomC.x());
            sy = h / 2.0 + zoomK * (h / 2.0 - focal * v.dot(up) / depth - zoomC.y());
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

// Anchor axis colours; rulers should not use them.
const QColor kAxisX(210, 40, 40), kAxisY(40, 160, 40), kAxisZ(40, 70, 220);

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
    // From below as if the object were tipped towards you: X stays to the right, Y points down.
    else if (view == "bottom") { c.forward = Eigen::Vector3d(0, 0, 1); c.up = -Eigen::Vector3d::UnitY(); }
    else if (view == "left") { c.forward = Eigen::Vector3d(1, 0, 0); c.up = z; }
    else if (view == "right") { c.forward = Eigen::Vector3d(-1, 0, 0); c.up = z; }
    else return std::nullopt;
    return c;
}

QImage renderView(const std::vector<ViewBody>& bodies, const std::vector<ViewAnchor>& anchors, std::vector<Ruler>& rulers,
                  const Camera& camera, const ViewOptions& opt) {
    const int W = opt.width, H = opt.height;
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
    for (auto& o : opt.overlays)
        for (auto& m : o.marks) grow(m);
    // [BP-4] Blueprints this camera shows: orthographic and looking the same way. They count for framing.
    std::vector<const BlueprintDraw*> bps;
    if (!pr.cam.perspective)
        for (auto& b : opt.blueprints)
            if (!b.image.isNull() && b.right.dot(pr.right) > 0.9999 && b.up.dot(pr.up) > 0.9999) {
                bps.push_back(&b);
                for (double sx : {-0.5, 0.5})
                    for (double sy : {-0.5, 0.5})
                        grow(b.right * (b.centreRight + sx * b.width) + b.up * (b.centreUp + sy * b.height));
                if (opt.blueprintsDrawn) opt.blueprintsDrawn->push_back(b.id);
            }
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
        if (auto& w = pr.cam.window) {   // [BP-7] an explicit window (a region of a blueprint)
            const double wr = std::max((*w)[1] - (*w)[0], 1e-3), wu = std::max((*w)[3] - (*w)[2], 1e-3);
            pr.scale = std::min(W / wr, (H - 60) / wu);
            pr.centre = Eigen::Vector2d(((*w)[0] + (*w)[1]) / 2, ((*w)[2] + (*w)[3]) / 2);
        } else if (auto& z = pr.cam.zoom) {   // [RV-11] the window of that part of the image as fitted
            auto r = [&](double px) { return pr.centre.x() + (px - W / 2.0) / pr.scale; };
            auto u = [&](double py) { return pr.centre.y() - (py - H / 2.0) / pr.scale; };
            const double r0 = r((*z)[0] * W), r1 = r((*z)[2] * W), u0 = u((*z)[3] * H), u1 = u((*z)[1] * H);
            const double wr = std::max(r1 - r0, 1e-3), wu = std::max(u1 - u0, 1e-3);
            pr.scale = std::min(W / wr, H / wu);
            pr.centre = Eigen::Vector2d((r0 + r1) / 2, (u0 + u1) / 2);
        }
    } else {
        pr.focal = (H / 2.0) / std::tan(pr.cam.fovDeg * M_PI / 360.0);
        pr.zoomC = Eigen::Vector2d(W / 2.0, H / 2.0);
        if (auto& z = pr.cam.zoom) {
            pr.zoomK = std::min(1.0 / std::max((*z)[2] - (*z)[0], 1e-3), 1.0 / std::max((*z)[3] - (*z)[1], 1e-3));
            pr.zoomC = Eigen::Vector2d(((*z)[0] + (*z)[2]) / 2 * W, ((*z)[1] + (*z)[3]) / 2 * H);
        }
    }

    // Shaded bodies and edges: OpenGL, offscreen, on the GUI thread.
    QMatrix4x4 view, proj;
    QVector3D f(float(pr.cam.forward.x()), float(pr.cam.forward.y()), float(pr.cam.forward.z()));
    QVector3D u(float(pr.up.x()), float(pr.up.y()), float(pr.up.z()));
    if (pr.cam.perspective) {
        QVector3D eye(float(pr.cam.eye.x()), float(pr.cam.eye.y()), float(pr.cam.eye.z()));
        view.lookAt(eye, eye + f, u);
        double far = 0;
        for (int i = 0; i < 8; ++i) {
            Eigen::Vector3d c((i & 1) ? hi.x() : lo.x(), (i & 2) ? hi.y() : lo.y(), (i & 4) ? hi.z() : lo.z());
            far = std::max(far, (c - pr.cam.eye).dot(pr.cam.forward));
        }
        proj.perspective(float(pr.cam.fovDeg), float(W) / float(H), float(std::max(1e-3 * size, 0.01)),
                         float(std::max(far, 0.0) + size));
        if (pr.zoomK != 1.0) {   // [RV-11] the same magnification in normalised device coordinates
            const float k = float(pr.zoomK), cx = float(2 * pr.zoomC.x() / W - 1), cy = float(1 - 2 * pr.zoomC.y() / H);
            QMatrix4x4 z;
            z(0, 0) = k;
            z(0, 3) = -k * cx;
            z(1, 1) = k;
            z(1, 3) = -k * cy;
            proj = z * proj;
        }
    } else {
        view.lookAt(QVector3D(0, 0, 0), f, u);
        double dmin = 1e300, dmax = -1e300;
        for (int i = 0; i < 8; ++i) {
            Eigen::Vector3d c((i & 1) ? hi.x() : lo.x(), (i & 2) ? hi.y() : lo.y(), (i & 4) ? hi.z() : lo.z());
            dmin = std::min(dmin, c.dot(pr.cam.forward));
            dmax = std::max(dmax, c.dot(pr.cam.forward));
        }
        double halfW = W / (2.0 * pr.scale), halfH = H / (2.0 * pr.scale);
        proj.ortho(float(pr.centre.x() - halfW), float(pr.centre.x() + halfW), float(pr.centre.y() - halfH),
                   float(pr.centre.y() + halfH), float(dmin - 0.1 * size), float(dmax + 0.1 * size));
    }
    SurfaceRequest sr;
    sr.bodies = &bodies;
    sr.width = W;
    sr.height = H;
    sr.viewProjection = proj * view;
    sr.forward = f;
    sr.section = opt.section;
    std::string error;
    auto surface = renderSurface(sr, &error);
    if (!surface)
        throw reject("no_opengl", "render_view: " + error,
                     "3D views are drawn with OpenGL and need a display; run RobotCAD in a desktop session", "views");
    QImage img = *surface;
    if (!bps.empty()) {
        // Under (default): the drawing first, then the scene with its background keyed out, at
        // sceneOpacity. Over: the drawing on top of the scene at its opacity.
        const QColor bg = SurfaceRequest{}.background;
        QImage out(img.size(), QImage::Format_ARGB32_Premultiplied);
        out.fill(bg);
        QPainter c(&out);
        c.setRenderHint(QPainter::SmoothPixmapTransform);
        auto drawBlueprints = [&] {
            for (auto* b : bps) {
                double x0, y0, x1, y1, d;
                Eigen::Vector3d tl = b->right * (b->centreRight - b->width / 2) + b->up * (b->centreUp + b->height / 2);
                Eigen::Vector3d br = b->right * (b->centreRight + b->width / 2) + b->up * (b->centreUp - b->height / 2);
                pr.project(tl, x0, y0, d);
                pr.project(br, x1, y1, d);
                c.setOpacity(std::clamp(b->opacity, 0.0, 1.0));
                c.drawImage(QRectF(QPointF(x0, y0), QPointF(x1, y1)), b->image);
            }
            c.setOpacity(1.0);
        };
        if (opt.blueprintsOver) {
            c.drawImage(0, 0, img);
            drawBlueprints();
        } else {
            drawBlueprints();
            QImage keyed = img.convertToFormat(QImage::Format_ARGB32);
            for (int y = 0; y < keyed.height(); ++y) {
                QRgb* row = reinterpret_cast<QRgb*>(keyed.scanLine(y));
                for (int x = 0; x < keyed.width(); ++x)
                    if (std::abs(qRed(row[x]) - bg.red()) <= 3 && std::abs(qGreen(row[x]) - bg.green()) <= 3 &&
                        std::abs(qBlue(row[x]) - bg.blue()) <= 3)
                        row[x] = 0;
            }
            c.setOpacity(std::clamp(opt.sceneOpacity, 0.0, 1.0));
            c.drawImage(0, 0, keyed);
            c.setOpacity(1.0);
        }
        c.end();
        img = out.convertToFormat(img.format());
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
    // Labels are placed after all lines are drawn, each where it overlaps no
    // other label (trying positions around its point), so none hides another.
    struct Label {
        QPointF at;
        QString text;
        QColor fg, bg;
        bool bold = false;
    };
    std::vector<Label> labels;
    auto contrastBackground = [](const QColor& fg) {
        double lum = 0.2126 * fg.red() + 0.7152 * fg.green() + 0.0722 * fg.blue();
        return lum > 140 ? QColor(28, 28, 28, 235) : QColor(255, 255, 255, 235);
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
            arrow(a.x, kAxisX);
            arrow(a.y, kAxisY);
            arrow(a.z, kAxisZ);
        } else if (a.type == "axis") {
            bool ok2, ok3;
            QPointF s = toPt(a.origin - a.z * L * 1.5, ok2), e = toPt(a.origin + a.z * L * 1.5, ok3);
            p.setPen(QPen(kAxisZ, 1.5, Qt::DashDotLine));
            if (ok2 && ok3) p.drawLine(s, e);
            arrow(a.z, kAxisZ);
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
        if (!a.label.empty()) labels.push_back({o, QString::fromStdString(a.label), QColor(20, 20, 90), QColor(255, 255, 255, 215), false});
    }
    // [RV-6] Rulers, in the colour the caller chose; their numbers are in the reply's
    // table, where no geometry can hide them. Only the label is drawn.
    for (auto& r : rulers) {
        Eigen::Vector3d d = r.b - r.a;
        r.trueDistance = d.norm();
        r.projected = (d - pr.cam.forward * d.dot(pr.cam.forward)).norm();
        bool ok1, ok2;
        QPointF a = toPt(r.a, ok1), b = toPt(r.b, ok2);
        if (!ok1 || !ok2) continue;
        p.setPen(QPen(r.colour, 2.5));
        p.drawLine(a, b);
        p.setPen(QPen(r.colour.darker(150), 1));
        p.setBrush(r.colour);
        p.drawEllipse(a, 3.5, 3.5);
        p.drawEllipse(b, 3.5, 3.5);
        labels.push_back({(a + b) / 2, QString::fromStdString(r.label), r.colour, contrastBackground(r.colour), true});
    }
    // [QRY-6] Highlighted queries: edges as thick lines in the chosen colour, a letter at each match.
    for (auto& o : opt.overlays) {
        p.setPen(QPen(o.colour, 3.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        for (auto& line : o.lines) {
            QPolygonF poly;
            for (auto& pt : line) {
                bool ok;
                QPointF q2 = toPt(pt, ok);
                if (ok) poly << q2;
            }
            p.drawPolyline(poly);
        }
        for (auto& m : o.marks) {
            bool ok;
            QPointF at = toPt(m, ok);
            if (!ok) continue;
            p.setPen(QPen(o.colour.darker(150), 1));
            p.setBrush(o.colour);
            p.drawEllipse(at, 3, 3);
            labels.push_back({at, QString::fromStdString(o.label), o.colour, contrastBackground(o.colour), true});
        }
    }
    {
        std::vector<QRectF> placed;
        QFont bold = font;
        bold.setBold(true);
        bold.setPixelSize(13);
        for (auto& l : labels) {
            p.setFont(l.bold ? bold : font);
            QRectF box = p.fontMetrics().boundingRect(l.text).adjusted(-3, -1, 3, 1);
            QRectF chosen;
            bool found = false;
            // Positions around the point, nearest first, then further out.
            for (double ring : {1.0, 2.0, 3.0}) {
                for (auto [dx, dy] : {std::pair{8.0, -8.0}, {8.0, 8.0}, {-8.0, -8.0}, {-8.0, 8.0}, {12.0, 0.0}, {-12.0, 0.0}, {0.0, -14.0}, {0.0, 14.0}}) {
                    QRectF r = box;
                    QPointF off(dx * ring, dy * ring);
                    if (dx < 0) r.moveRight(l.at.x() + off.x());
                    else if (dx > 0) r.moveLeft(l.at.x() + off.x());
                    else r.moveLeft(l.at.x() - r.width() / 2);
                    if (dy < 0) r.moveBottom(l.at.y() + off.y());
                    else if (dy > 0) r.moveTop(l.at.y() + off.y());
                    else r.moveTop(l.at.y() - r.height() / 2);
                    if (r.left() < 2 || r.top() < 34 || r.right() > W - 2 || r.bottom() > H - 22) continue;
                    bool clash = false;
                    for (auto& q : placed) clash |= q.intersects(r);
                    if (!clash) { chosen = r; found = true; break; }
                }
                if (found) break;
            }
            if (!found) {   // crowded: keep the first position
                chosen = box;
                chosen.moveBottomLeft(l.at + QPointF(8, -8));
            }
            placed.push_back(chosen);
            if (QLineF(l.at, chosen.center()).length() > 22) {
                p.setPen(QPen(l.fg, 1, Qt::DotLine));
                p.drawLine(l.at, chosen.center());
            }
            p.setPen(Qt::NoPen);
            p.setBrush(l.bg);
            p.drawRoundedRect(chosen, 2, 2);
            p.setPen(l.fg);
            p.drawText(chosen, Qt::AlignCenter, l.text);
        }
        p.setFont(font);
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
