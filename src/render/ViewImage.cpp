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
